// Shared live telemetry, system-graph, and declared-graph ingestion primitives
// used by Studio's browser worker (`src/worker.ts`) and the headless JSON-RPC
// agent (`agent/server.ts`) (REQ-OPS-23).
//
// Zero Node-only imports so the exact same keyframe unknown-age tracking,
// system-graph delta/rate pipeline, and bounded `/declared.json` fetch run in
// both browser Web Workers and Node.js.

import {type Dictionary, type Snapshot, TelemetryDecoder, type Timeline} from '../core';
import {type HistoryHooks, TelemetryHistory} from '../history';
import {
  type DeclaredGraph,
  declaredUrl,
  GraphVersionMismatch,
  MAX_DECLARED_BYTES,
  parseDeclaredGraph,
  RateWindow,
  type SystemGraph,
  SystemGraphStream,
} from '../system';

import {PayloadTooLargeError, readBoundedText} from './http';

export const DEFAULT_RECONNECT_MS = 1000;

// Stream and sequence key used to identify snapshots whose arrival age is
// unknown (the bridge's connect-time keyframe carries the latest tick it holds,
// which may predate this connection if telemetry has stopped).
export function ageKey(frame: Snapshot): string {
  return `${frame.stream_id}:${frame.sequence_id}`;
}

// Computes the next exponential reconnect backoff delay capped at `maxMs`.
export function nextReconnectDelayMs(
    currentMs: number, maxMs: number, factor = 1.8): number {
  return Math.min(maxMs, Math.round(currentMs * factor));
}

export type GraphStats = {
  received: number;
  deferred: number;
  invalid: number;
};

export type LiveIngestHooks = {
  // Invoked when a frame is appended to `history.timeline` with its recorded
  // arrival timestamp (0 means unknown arrival age).
  appended?(frame: Snapshot, arrivalMs: number): void;
  // Invoked when `history.timeline` is replaced by a new launcher session.
  replaced?(kept: Snapshot[]): void;
  // Invoked for each decoded frame accepted by `history.push(...)`.
  onFrame?(frame: Snapshot, nowMs: number): void;
};

export type FetchDeclaredOptions = {
  // Caller-managed AbortSignal (e.g. worker's shared per-open AbortController).
  // When omitted, `LiveSessionIngest` creates and tracks an internal
  // AbortController so `abortDeclaredFetch()` and `timeoutMs` cancel in-flight
  // requests cleanly.
  signal?: AbortSignal;
  timeoutMs?: number;
  // Returns true once the caller's connection/generation has moved on.
  isStale?: () => boolean;
  // When true, HTTP 404 clears any previously cached declared graph & error.
  clearOnNotFound?: boolean;
};

export type FetchDeclaredOutcome =
    'applied'|'not_found'|'error'|'stale'|'network_error';

export class LiveSessionIngest {
  history: TelemetryHistory;
  decoder = new TelemetryDecoder();
  readonly rateWindow = new RateWindow();
  readonly graphStream = new SystemGraphStream();
  readonly graphs: GraphStats = {received: 0, deferred: 0, invalid: 0};

  system: SystemGraph|null = null;
  previousSystem: SystemGraph|null = null;
  systemArrivalMs: number|null = null;
  systemError = '';
  systemMismatch: GraphVersionMismatch|null = null;

  declared: DeclaredGraph|null = null;
  declaredError = '';

  private readonly unknownAge = new Set<string>();
  private firstUpdate = false;
  private declaredFetch: AbortController|null = null;
  private readonly hooks: LiveIngestHooks;
  private readonly historyHooks: HistoryHooks;

  constructor(hooks: LiveIngestHooks = {}) {
    this.hooks = hooks;
    this.historyHooks = {
      // An arrival of 0 is Timeline's "no known arrival", so get_latest and
      // the live clock report the connect-time keyframe's age as unknown.
      arrival: f => this.unknownAge.delete(ageKey(f)) ? 0 : Date.now(),
      appended: hooks.appended,
      replaced: hooks.replaced,
    };
    this.history = new TelemetryHistory(this.historyHooks);
  }

  // Installs a fresh (or imported replay) TelemetryHistory sharing this
  // session's unknown-age & lifecycle hooks.
  replaceHistory(timeline?: Timeline,
                 dictionaries?: Map<string, Dictionary>): void {
    this.history = new TelemetryHistory(this.historyHooks, timeline,
                                        dictionaries);
  }

  // Called when an upstream telemetry WebSocket opens. The first decoded
  // telemetry update on each open is the bridge's cached keyframe whose age is
  // unknown.
  onSocketOpen(resetDecoder = true): void {
    if (resetDecoder) this.decoder.reset();
    this.firstUpdate = true;
    this.unknownAge.clear();
  }

  // Called when an upstream telemetry WebSocket closes. `clearGraph: true`
  // blanks the held graph (headless agent), while `clearGraph: false` keeps the
  // last good graph inspectable as stale while clearing any version mismatch
  // (browser worker).
  onSocketClose(options: {clearGraph: boolean; resetDecoder?: boolean}): void {
    this.graphStream.reset();
    if (options.clearGraph) {
      this.system = null;
      this.previousSystem = null;
      this.systemArrivalMs = null;
      this.systemMismatch = null;
      this.systemError = '';
      this.rateWindow.reset();
    } else {
      if (this.systemMismatch) this.systemError = '';
      this.systemMismatch = null;
    }
    if (options.resetDecoder) this.decoder.reset();
  }

  // Resets every telemetry, graph, and declared-graph field for a new target
  // connection, demo run, or replay import.
  resetAll(): void {
    this.abortDeclaredFetch();
    this.replaceHistory();
    this.decoder = new TelemetryDecoder();
    this.unknownAge.clear();
    this.firstUpdate = false;
    this.system = null;
    this.previousSystem = null;
    this.rateWindow.reset();
    this.graphStream.reset();
    this.systemArrivalMs = null;
    this.systemError = '';
    this.systemMismatch = null;
    this.declared = null;
    this.declaredError = '';
    this.graphs.received = 0;
    this.graphs.deferred = 0;
    this.graphs.invalid = 0;
  }

  // Decodes one binary telemetry WebSocket message and feeds accepted frames
  // into `history`, marking the first update after open as unknown-age.
  ingestTelemetry(bytes: Uint8Array, nowMs: number): void {
    try {
      for (const frame of this.decoder.decodeAll(bytes)) {
        if (!this.history.push(frame, this.decoder.currentDictionary(), nowMs)) {
          continue;
        }
        this.hooks.onFrame?.(frame, nowMs);
        if (this.firstUpdate) this.unknownAge.add(ageKey(frame));
        this.firstUpdate = false;
      }
    } catch {
      this.history.jitter.stats.invalid++;
    }
  }

  // Ingests one JSON system-graph document (whole graph, delta update, or
  // radio-budget deferral notice). Malformed documents keep the last good graph
  // and record `systemError`; version mismatches blank the graph so no node is
  // shown from an incompatible schema.
  ingestSystemGraph(text: string, nowMs = performance.now()): SystemGraph|null {
    try {
      const parsed = this.graphStream.ingest(text, nowMs);
      this.systemArrivalMs = this.graphStream.arrival;
      this.systemError = '';
      this.systemMismatch = null;
      if (!parsed) {
        this.graphs.deferred++;
        return null;
      }
      this.graphs.received++;
      this.previousSystem = this.system;
      this.system = parsed;
      this.rateWindow.push(parsed);
      this.history.observe(parsed);
      return parsed;
    } catch (e) {
      this.graphs.invalid++;
      this.systemError = String(e);
      if (e instanceof GraphVersionMismatch) {
        this.systemMismatch = e;
        this.system = null;
        this.previousSystem = null;
        this.rateWindow.reset();
        this.systemArrivalMs = null;
      }
      return null;
    }
  }

  // Parses and stores a `/declared.json` payload, keeping the last good
  // declared graph if a malformed document arrives.
  ingestDeclaredGraph(text: string): boolean {
    try {
      this.declared = parseDeclaredGraph(text);
      this.declaredError = '';
      return true;
    } catch (e) {
      this.declaredError = String(e);
      return false;
    }
  }

  // Aborts any internally owned in-flight `/declared.json` fetch.
  abortDeclaredFetch(): void {
    this.declaredFetch?.abort();
    this.declaredFetch = null;
  }

  // Fetches `/declared.json` from the HTTP origin matching `wsUrl` with a hard
  // `MAX_DECLARED_BYTES` streaming cap. 404 and network errors are quiet
  // (`--declared` is optional; socket status reports reachability).
  async fetchDeclaredGraph(
      wsUrl: string,
      options: FetchDeclaredOptions = {}): Promise<FetchDeclaredOutcome> {
    const useInternalController = !options.signal;
    if (useInternalController) this.abortDeclaredFetch();
    const target = declaredUrl(wsUrl);
    if (!target || options.isStale?.()) return 'stale';

    let controller: AbortController|null = null;
    let signal = options.signal;
    if (useInternalController && typeof AbortController === 'function') {
      controller = new AbortController();
      this.declaredFetch = controller;
      signal = controller.signal;
    }

    const isStale = () =>
        !!(options.isStale?.()) ||
        (controller !== null &&
         (controller.signal.aborted || this.declaredFetch !== controller));

    const timer =
        controller !== null && options.timeoutMs !== undefined ?
            setTimeout(() => controller?.abort(), options.timeoutMs) :
            undefined;

    try {
      const response = await fetch(target, {cache: 'no-store', signal});
      if (isStale()) {
        void response.body?.cancel().catch(() => {});
        return 'stale';
      }
      if (response.status === 404) {
        void response.body?.cancel().catch(() => {});
        if (options.clearOnNotFound) {
          this.declared = null;
          this.declaredError = '';
        }
        return 'not_found';
      }
      if (!response.ok) {
        void response.body?.cancel().catch(() => {});
        this.declaredError =
            `Declared graph unavailable: HTTP ${response.status}`;
        return 'error';
      }
      const text = await readBoundedText(
          response, MAX_DECLARED_BYTES, 'declared graph', {
            signal,
            onLimitExceeded: controller ? () => controller?.abort() : undefined,
          });
      if (isStale()) return 'stale';
      this.ingestDeclaredGraph(text);
      return 'applied';
    } catch (e) {
      // Note: `onLimitExceeded` aborts `controller` right before throwing
      // `PayloadTooLargeError`, so check caller staleness and controller
      // ownership (not `controller.signal.aborted`) before recording the error.
      const stillOwned = !(options.isStale?.()) &&
          (controller === null || this.declaredFetch === controller);
      if (stillOwned && e instanceof PayloadTooLargeError) {
        this.declaredError = e.message;
        return 'error';
      }
      return 'network_error';
    } finally {
      if (timer !== undefined) clearTimeout(timer);
      if (controller !== null && this.declaredFetch === controller) {
        this.declaredFetch = null;
      }
    }
  }

  // Plain object copy of current per-topic rates for structured-clone posting.
  rateMap(): Record<string, number> {
    const rates: Record<string, number> = {};
    for (const [key, value] of this.rateWindow.rates()) {
      rates[key] = value;
    }
    return rates;
  }

  // Structural RPC context snapshot shared by Studio's Agent tab and the
  // headless JSON-RPC server.
  rpcContext(connected: boolean) {
    return {
      timeline: this.history.timeline,
      system: this.system,
      previousSystem: this.previousSystem,
      declared: this.declared,
      rateWindow: this.rateWindow,
      systemArrivalMs: this.systemArrivalMs,
      systemMismatch: this.systemMismatch,
      connected,
    };
  }
}
