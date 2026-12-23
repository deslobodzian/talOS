// Decoupled read-only pit telemetry overlay client (`/telemetry` WebSocket +
// injectable mock/replay stream).
//
// Design guarantees:
//   - High-rate pose trail lives in a fixed-capacity ring buffer OUTSIDE React
//     state so canvas frames animate at 60 Hz with zero GC/re-render churn.
//   - Decodes both talOS `TLM3` FlatBuffers frames (via Studio's shared
//     TelemetryDecoder) and JSON pose frames for lightweight testing/replay.
//   - Enforces the strict 500 ms freshness threshold (`Connected` -> `Stale`),
//     auto-reconnects with exponential backoff via `@shared/ws_client`, and
//     cleans up every timer and socket on disconnect/unmount.

import {poseValid, TelemetryDecoder} from '@shared/core';
import {
  DEFAULT_BACKOFF_FACTOR,
  DEFAULT_INITIAL_BACKOFF_MS,
  DEFAULT_MAX_BACKOFF_MS,
  normalizeTelemetryWsUrl,
  ReconnectingWsClient,
  type WebSocketFactory,
  type WebSocketLike,
} from '@shared/ws_client';
import type {LivePoseSample, TelemetryConnectionState} from './types';

export {
  normalizeTelemetryWsUrl,
  type WebSocketFactory,
  type WebSocketLike,
};

export const POSE_STALE_THRESHOLD_MS = 500;
const TRAIL_CAPACITY = 600;
const STATE_EMIT_THROTTLE_MS = 120;
const FRESHNESS_WATCHDOG_MS = 150;
const REPLAY_TICK_MS = 50;
const DEFAULT_POSE_STD_M = 0.02;

export interface PoseTrailPoint {
  x_m: number;
  y_m: number;
  yaw_rad: number;
  received_at_ms: number;
}

// Fixed-capacity circular buffer of poses (never copied into React state).
export class PoseRingBuffer {
  private readonly x: Float64Array;
  private readonly y: Float64Array;
  private readonly yaw: Float64Array;
  private readonly ts: Float64Array;
  private head = 0;
  private count = 0;
  readonly capacity: number;

  constructor(capacity = TRAIL_CAPACITY) {
    this.capacity = capacity;
    this.x = new Float64Array(capacity);
    this.y = new Float64Array(capacity);
    this.yaw = new Float64Array(capacity);
    this.ts = new Float64Array(capacity);
  }

  push(x_m: number, y_m: number, yaw_rad: number, received_at_ms: number): void {
    this.x[this.head] = x_m;
    this.y[this.head] = y_m;
    this.yaw[this.head] = yaw_rad;
    this.ts[this.head] = received_at_ms;
    this.head = (this.head + 1) % this.capacity;
    if (this.count < this.capacity) this.count++;
  }

  clear(): void {
    this.head = 0;
    this.count = 0;
  }

  size(): number {
    return this.count;
  }

  forEach(cb: (pt: PoseTrailPoint, index: number) => void): void {
    const start = (this.head - this.count + this.capacity) % this.capacity;
    for (let i = 0; i < this.count; i++) {
      const idx = (start + i) % this.capacity;
      cb(
        {
          x_m: this.x[idx],
          y_m: this.y[idx],
          yaw_rad: this.yaw[idx],
          received_at_ms: this.ts[idx],
        },
        i,
      );
    }
  }
}

export interface StampEligibility {
  allowed: boolean;
  reason: string;
}

export function evaluateStampEligibility(
  state: TelemetryConnectionState,
  nowMs: number,
): StampEligibility {
  if (state.status === 'offline' || state.status === 'connecting' || state.status === 'error') {
    return {
      allowed: false,
      reason: 'Connect to live robot telemetry to stamp at robot pose.',
    };
  }
  const pose = state.latest_pose;
  if (!pose) {
    return {
      allowed: false,
      reason: 'Waiting for first valid robot pose frame.',
    };
  }
  if (!pose.valid) {
    return {
      allowed: false,
      reason: 'Robot pose is unlocalized (pose/valid = false).',
    };
  }
  const age = Math.max(0, nowMs - pose.received_at_ms);
  if (state.status === 'stale' || age >= POSE_STALE_THRESHOLD_MS) {
    return {
      allowed: false,
      reason: `Robot pose is stale (${Math.round(age)} ms old; must be < ${POSE_STALE_THRESHOLD_MS} ms).`,
    };
  }
  if (!Number.isFinite(pose.x_m) || !Number.isFinite(pose.y_m) || !Number.isFinite(pose.yaw_rad)) {
    return {
      allowed: false,
      reason: 'Robot pose contains non-finite coordinates.',
    };
  }
  return {
    allowed: true,
    reason: `Live pose fresh (${Math.round(age)} ms old, ±${pose.pose_std_m.toFixed(3)} m).`,
  };
}

export type TelemetryStateListener = (state: TelemetryConnectionState) => void;
export type TelemetryFrameListener = () => void;

export class PitTelemetryClient {
  readonly trail = new PoseRingBuffer(TRAIL_CAPACITY);
  private state: TelemetryConnectionState = {
    status: 'offline',
    target: '',
    age_ms: null,
    latest_pose: null,
    error: null,
    mode: 'live',
  };
  private readonly stateListeners = new Set<TelemetryStateListener>();
  private readonly frameListeners = new Set<TelemetryFrameListener>();
  private readonly decoder = new TelemetryDecoder();
  private readonly wsFactory?: WebSocketFactory;
  private readonly nowFn: () => number;

  private wsClient: ReconnectingWsClient | null = null;
  private activeSocket: (WebSocketLike & {readyState?: number}) | null = null;
  private socketOpen = false;
  private freshnessTimer: ReturnType<typeof setInterval> | null = null;
  private replayTimer: ReturnType<typeof setInterval> | null = null;
  private lastEmitMs = 0;

  constructor(
    wsFactory?: WebSocketFactory,
    nowFn: () => number = () => Date.now(),
  ) {
    this.wsFactory = wsFactory;
    this.nowFn = nowFn;
  }

  getState(): TelemetryConnectionState {
    return this.state;
  }

  subscribeState(listener: TelemetryStateListener): () => void {
    this.stateListeners.add(listener);
    listener(this.state);
    return () => this.stateListeners.delete(listener);
  }

  subscribeFrames(listener: TelemetryFrameListener): () => void {
    this.frameListeners.add(listener);
    return () => this.frameListeners.delete(listener);
  }

  private emitState(force = false): void {
    const now = this.nowFn();
    if (!force && now - this.lastEmitMs < STATE_EMIT_THROTTLE_MS) return;
    this.lastEmitMs = now;
    const snap = {...this.state};
    for (const cb of this.stateListeners) cb(snap);
  }

  private emitFrame(): void {
    for (const cb of this.frameListeners) cb();
  }

  connect(target: string): void {
    const cleaned = target.trim();
    if (!cleaned) {
      this.disconnect();
      return;
    }
    this.stopTimersAndSocket();
    this.trail.clear();
    this.decoder.reset();
    this.state = {
      status: 'connecting',
      target: cleaned,
      age_ms: null,
      latest_pose: null,
      error: null,
      mode: 'live',
    };
    this.emitState(true);
    const baseFactory: WebSocketFactory =
      this.wsFactory ??
      (url => new WebSocket(url) as unknown as WebSocketLike);
    const trackingFactory: WebSocketFactory = url => {
      const ws = baseFactory(url);
      this.activeSocket = ws as WebSocketLike & {readyState?: number};
      return ws;
    };
    const client = new ReconnectingWsClient({
      wsFactory: trackingFactory,
      initialBackoffMs: DEFAULT_INITIAL_BACKOFF_MS,
      maxBackoffMs: DEFAULT_MAX_BACKOFF_MS,
      backoffFactor: DEFAULT_BACKOFF_FACTOR,
      reconnectOnConstructError: true,
      onOpen: () => {
        this.socketOpen = true;
        this.state = {
          ...this.state,
          status: 'connected',
          error: null,
        };
        this.emitState(true);
      },
      onText: text => this.handleTextFrame(text, cleaned),
      onBinary: bytes => this.handleBinaryFrame(bytes, cleaned),
      onError: () => {
        this.socketOpen = false;
        this.state = {
          ...this.state,
          status: 'error',
          error: `Telemetry link error on ${cleaned}`,
        };
        this.emitState(true);
      },
      onClose: () => {
        this.socketOpen = false;
        this.activeSocket = null;
        this.state = {
          ...this.state,
          status: 'stale',
          error: `Telemetry socket closed on ${cleaned}; reconnecting…`,
        };
        this.emitState(true);
      },
      onConstructError: err => {
        this.socketOpen = false;
        this.activeSocket = null;
        this.state = {
          ...this.state,
          status: 'error',
          error: err instanceof Error ? err.message : String(err),
        };
        this.emitState(true);
      },
    });
    this.wsClient = client;
    client.connect(normalizeTelemetryWsUrl(cleaned));
    this.startFreshnessWatchdog();
  }

  // Built-in deterministic replay stream so Pit Overlay works completely offline.
  startReplay(
    waypoints: ReadonlyArray<{x_m: number; y_m: number; heading_rad: number}>,
    options?: {freezeAfterMs?: number},
  ): void {
    this.stopTimersAndSocket();
    this.trail.clear();
    const startMs = this.nowFn();
    const pts =
      waypoints.length >= 2
        ? waypoints
        : [
            {x_m: 1.8, y_m: 4.1, heading_rad: 0},
            {x_m: 5.0, y_m: 5.5, heading_rad: 0.3},
            {x_m: 7.4, y_m: 5.7, heading_rad: 0},
          ];
    let phase = 0;
    this.state = {
      status: 'connected',
      target: 'replay://pit-sample',
      age_ms: 0,
      latest_pose: null,
      error: null,
      mode: 'replay',
    };
    this.emitState(true);
    this.startFreshnessWatchdog();

    const tick = () => {
      const now = this.nowFn();
      if (options?.freezeAfterMs !== undefined && now - startMs > options.freezeAfterMs) {
        return;
      }
      phase = (phase + 0.015) % (pts.length - 1);
      const seg = Math.floor(phase);
      const t = phase - seg;
      const a = pts[seg];
      const b = pts[seg + 1];
      const jitterX = Math.sin(phase * 17) * 0.012;
      const jitterY = Math.cos(phase * 13) * 0.012;
      this.ingestPose({
        x_m: a.x_m + (b.x_m - a.x_m) * t + jitterX,
        y_m: a.y_m + (b.y_m - a.y_m) * t + jitterY,
        yaw_rad: a.heading_rad + (b.heading_rad - a.heading_rad) * t,
        valid: true,
        pose_std_m: 0.018,
        received_at_ms: now,
        source: 'replay://pit-sample',
      });
    };
    tick();
    this.replayTimer = setInterval(tick, REPLAY_TICK_MS);
  }

  disconnect(): void {
    this.stopTimersAndSocket();
    this.state = {
      status: 'offline',
      target: this.state.target,
      age_ms: null,
      latest_pose: null,
      error: null,
      mode: 'live',
    };
    this.emitState(true);
  }

  // A live WebSocket must both have fired `onOpen` and (when readyState is
  // exposed by the socket) report OPEN (1) before freshness checks may mark
  // telemetry `connected`. Closed or closing sockets must stay `stale`.
  private isLiveTransportReady(): boolean {
    if (this.state.mode === 'replay' || this.wsClient === null) return true;
    if (!this.socketOpen) return false;
    if (
      this.activeSocket &&
      typeof this.activeSocket.readyState === 'number' &&
      this.activeSocket.readyState !== 1
    ) {
      return false;
    }
    return true;
  }

  // Test & deterministic-replay hook to push a pose sample directly.
  ingestPose(sample: LivePoseSample): void {
    if (sample.valid && Number.isFinite(sample.x_m) && Number.isFinite(sample.y_m)) {
      this.trail.push(sample.x_m, sample.y_m, sample.yaw_rad, sample.received_at_ms);
    }
    const age = Math.max(0, this.nowFn() - sample.received_at_ms);
    const transportReady = this.isLiveTransportReady();
    const nextStatus =
      !transportReady || age >= POSE_STALE_THRESHOLD_MS ? 'stale' : 'connected';
    const statusChanged = this.state.status !== nextStatus || this.state.latest_pose === null;
    this.state = {
      ...this.state,
      status: nextStatus,
      age_ms: age,
      latest_pose: sample,
      error: transportReady ? null : this.state.error,
    };
    this.emitFrame();
    this.emitState(statusChanged);
  }

  // Refresh freshness check (called by watchdog interval and directly in tests).
  checkFreshness(): void {
    if (this.state.status !== 'connected' && this.state.status !== 'stale') {
      return;
    }
    const transportReady = this.isLiveTransportReady();
    const pose = this.state.latest_pose;
    if (!pose) {
      if (!transportReady && this.state.status === 'connected') {
        this.state = {...this.state, status: 'stale'};
        this.emitState(true);
      }
      return;
    }
    const age = Math.max(0, this.nowFn() - pose.received_at_ms);
    const nextStatus =
      !transportReady || age >= POSE_STALE_THRESHOLD_MS ? 'stale' : 'connected';
    const changed = nextStatus !== this.state.status;
    this.state = {
      ...this.state,
      status: nextStatus,
      age_ms: age,
    };
    this.emitState(changed || nextStatus === 'stale');
  }

  private handleTextFrame(data: string, target: string): void {
    const now = this.nowFn();
    try {
      const parsed = JSON.parse(data) as Record<string, unknown>;
      if (
        typeof parsed.x_m === 'number' &&
        typeof parsed.y_m === 'number' &&
        typeof parsed.yaw_rad === 'number'
      ) {
        this.ingestPose({
          x_m: parsed.x_m,
          y_m: parsed.y_m,
          yaw_rad: parsed.yaw_rad,
          valid: parsed.valid !== false,
          pose_std_m:
            typeof parsed.pose_std_m === 'number' &&
            Number.isFinite(parsed.pose_std_m)
              ? parsed.pose_std_m
              : DEFAULT_POSE_STD_M,
          received_at_ms:
            typeof parsed.received_at_ms === 'number' &&
            Number.isFinite(parsed.received_at_ms)
              ? parsed.received_at_ms
              : now,
          source: target,
        });
      }
    } catch {
      // Ignore malformed text frames without crashing stream.
    }
  }

  private handleBinaryFrame(bytes: Uint8Array, target: string): void {
    const now = this.nowFn();
    try {
      const snapshots = this.decoder.decodeAll(bytes);
      const snap = snapshots.at(-1);
      if (snap) {
        const xStd = snap.channels['pose/x_std_m'] ?? DEFAULT_POSE_STD_M;
        const yStd = snap.channels['pose/y_std_m'] ?? DEFAULT_POSE_STD_M;
        this.ingestPose({
          x_m: snap.chassis.x,
          y_m: snap.chassis.y,
          yaw_rad: snap.chassis.yaw,
          valid: poseValid(snap),
          pose_std_m: Math.hypot(xStd, yStd) / Math.SQRT2,
          received_at_ms: now,
          source: target,
        });
      }
    } catch {
      // Ignore malformed binary telemetry frames.
    }
  }

  private startFreshnessWatchdog(): void {
    if (this.freshnessTimer) clearInterval(this.freshnessTimer);
    this.freshnessTimer = setInterval(
      () => this.checkFreshness(),
      FRESHNESS_WATCHDOG_MS,
    );
  }

  private stopTimersAndSocket(): void {
    this.socketOpen = false;
    this.activeSocket = null;
    if (this.freshnessTimer) {
      clearInterval(this.freshnessTimer);
      this.freshnessTimer = null;
    }
    if (this.replayTimer) {
      clearInterval(this.replayTimer);
      this.replayTimer = null;
    }
    if (this.wsClient) {
      this.wsClient.close();
      this.wsClient = null;
    }
  }

  dispose(): void {
    this.stopTimersAndSocket();
    this.stateListeners.clear();
    this.frameListeners.clear();
  }
}
