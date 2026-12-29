// React bindings over the Studio object. Every hook reads through
// `useSyncExternalStore` with a narrow getter, so a panel re-renders only when
// its own data changes: `useChannelValue` returns a primitive, `useDictionary`
// and friends return a stable array reference replaced only on change, and
// `useSeries` memoises on the source version plus its arguments. The third
// argument is the server snapshot, so the same hooks render under
// react-dom/server in tests. Data hooks read `studio.source` (source.ts), so
// the same panel renders a live stream or a recorded session.

import {useCallback, useMemo, useSyncExternalStore} from 'react';

import type {Pose, Snapshot} from '../core';
import {activeAlerts, type ActiveAlert, type AlertLatch} from './alerts';
import type {RecordedSource} from './recorded';
import type {DataSource, SourceKind} from './source';
import {useStudio} from './studio';
import type {RobotStatus} from './robot';
import {robotStatus} from './robot';
import {readingClock, sampleStale, STALE_AFTER_NS} from './freshness';
import type {SessionManifest} from './manifest';
import type {PiecesSnapshot} from './pieces';
import type {SimSceneState} from './sim_scene';
import type {
  ChannelInfo,
  ModeBand,
  PlaybackState,
  RobotEvent,
  Series,
  SeriesWindow,
  StudioActions,
  SystemState
} from './types';
import {NO_ANSWER_STATUS, VIEWER_LIMIT_PREFIX} from './types';

export function useSource(): DataSource {
  const studio = useStudio();
  return useSyncExternalStore(studio.subscribe, () => studio.source, () => studio.source);
}

export function useSourceKind(): SourceKind {
  return useSource().kind;
}

// Shared source/connection/playback presentation contract (Ticket #1) so
// Header, Shell, Timeline, RecordedTransport, StatusStrip, Robot, and Events
// derive unambiguous source and transport capabilities from one source of truth.
export type SourceBadgeKind =
  | 'disconnected'  // connection === 'idle'
  | 'connecting'    // connection === 'connecting' && !hasData
  | 'error'         // connection === 'error' && !hasData && sourceKind === 'live'
  | 'lost'          // (connection === 'connecting' | 'error') && hasData && sourceKind === 'live'
  | 'demo'          // connection === 'demo'
  | 'live'          // connection === 'live'
  | 'replay'        // connection === 'replay' && sourceKind === 'live' (imported .tlog)
  | 'recorded';     // sourceKind === 'recorded'

export type SourceTone = 'idle' | 'live' | 'demo' | 'recorded' | 'warn' | 'error';

export type SourceState = {
  kind: SourceBadgeKind;
  sourceLabel: string;
  playbackLabel: string;
  tone: SourceTone;
  detail: string;           // playback.status
  hasData: boolean;         // playback.bounds !== null
  isLive: boolean;          // kind === 'live'
  isLiveActive: boolean;    // kind === 'live' && hasData && playback.mode === 'LIVE_STREAMING'
  isSimulated: boolean;     // kind === 'demo'
  isDisconnected: boolean;  // kind === 'disconnected' || kind === 'connecting' || kind === 'error'
  isLost: boolean;          // kind === 'lost'
  isError: boolean;         // playback.connection === 'error'
  isPlaying: boolean;       // hasData && (isLiveActive || playback.mode === 'REPLAY_PLAYING' || (kind === 'demo' && playback.mode === 'LIVE_STREAMING'))
  isUnanswered: boolean;    // kind === 'connecting' and attempts are getting no answer
  isViewerLimit: boolean;   // kind === 'connecting' and the bridge has no viewer slot free
  canPlayPause: boolean;    // hasData
  canStep: boolean;         // hasData
  canSeek: boolean;         // hasData
  canGoLive: boolean;       // kind === 'live'
  canFollowDemo: boolean;   // kind === 'demo' && hasData && playback.mode !== 'LIVE_STREAMING'
  canExport: boolean;       // hasData && sourceKind !== 'recorded'
};

export function deriveSourceState(
    playback: PlaybackState, sourceKind: SourceKind): SourceState {
  const hasData = playback.bounds !== null;
  let kind: SourceBadgeKind;
  let sourceLabel: string;
  let playbackLabel: string;
  let tone: SourceTone;

  if (sourceKind === 'recorded') {
    kind = 'recorded';
    sourceLabel = 'Recorded';
    tone = playback.connection === 'error' ? 'error' : 'recorded';
    playbackLabel = !hasData ? 'Recorded · Empty' :
        playback.mode === 'REPLAY_PLAYING' ? 'Recorded · Replaying' : 'Recorded · Paused';
  } else if (playback.connection === 'idle') {
    kind = 'disconnected';
    sourceLabel = 'Disconnected';
    tone = 'idle';
    playbackLabel = 'Disconnected';
  } else if (playback.connection === 'connecting') {
    if (hasData) {
      kind = 'lost';
      sourceLabel = 'Lost connection';
      tone = 'warn';
      playbackLabel = playback.mode === 'REPLAY_PLAYING' ?
          'Lost connection · Replaying' : 'Lost connection · Paused';
    } else {
      kind = 'connecting';
      sourceLabel = 'Connecting';
      tone = 'warn';
      playbackLabel = 'Connecting';
    }
  } else if (playback.connection === 'error') {
    if (hasData) {
      kind = 'lost';
      sourceLabel = 'Lost connection';
      tone = 'error';
      playbackLabel = playback.mode === 'REPLAY_PLAYING' ?
          'Lost connection · Replaying' : 'Lost connection · Paused';
    } else {
      kind = 'error';
      sourceLabel = 'Connection error';
      tone = 'error';
      playbackLabel = 'Connection error';
    }
  } else if (playback.connection === 'demo') {
    kind = 'demo';
    sourceLabel = 'Simulated demo';
    tone = 'demo';
    playbackLabel = !hasData ? 'Simulated demo · Starting' :
        playback.mode === 'LIVE_STREAMING' ? 'Simulated demo' :
        playback.mode === 'REPLAY_PLAYING' ? 'Simulated demo · Replaying' :
        'Simulated demo · Paused';
  } else if (playback.connection === 'replay') {
    kind = 'replay';
    sourceLabel = 'Imported log';
    tone = 'recorded';
    playbackLabel = !hasData ? 'Imported log · Empty' :
        playback.mode === 'REPLAY_PLAYING' ? 'Replay · Replaying' : 'Replay · Paused';
  } else {
    kind = 'live';
    sourceLabel = 'Live';
    tone = 'live';
    playbackLabel = !hasData ? 'Waiting for data' :
        playback.mode === 'LIVE_STREAMING' ? 'Live' :
        playback.mode === 'REPLAY_PLAYING' ? 'Replaying' : 'Paused';
  }

  const isLive = kind === 'live';
  const isLiveActive = isLive && hasData && playback.mode === 'LIVE_STREAMING';
  const isSimulated = kind === 'demo';
  const isDisconnected =
      kind === 'disconnected' || kind === 'connecting' || kind === 'error';
  const isLost = kind === 'lost';
  const isError = playback.connection === 'error';
  const isPlaying = hasData && (
      isLiveActive ||
      playback.mode === 'REPLAY_PLAYING' ||
      (isSimulated && playback.mode === 'LIVE_STREAMING'));

  return {
    kind,
    sourceLabel,
    playbackLabel,
    tone,
    detail: playback.status,
    hasData,
    isLive,
    isLiveActive,
    isSimulated,
    isDisconnected,
    isLost,
    isError,
    isPlaying,
    isUnanswered: kind === 'connecting' && playback.status === NO_ANSWER_STATUS,
    isViewerLimit: kind === 'connecting' && playback.status.startsWith(VIEWER_LIMIT_PREFIX),
    canPlayPause: hasData,
    canStep: hasData,
    canSeek: hasData,
    canGoLive: isLive,
    canFollowDemo: isSimulated && hasData && playback.mode !== 'LIVE_STREAMING',
    canExport: hasData && sourceKind !== 'recorded'
  };
}

export function useSourceState(): SourceState {
  const playback = usePlayback();
  const sourceKind = useSourceKind();
  return useMemo(() => deriveSourceState(playback, sourceKind), [playback, sourceKind]);
}

export function useRecorded(): RecordedSource|null {
  const studio = useStudio();
  return useSyncExternalStore(studio.subscribe, () => studio.recorded, () => studio.recorded);
}

export function useSourceVersion(): number {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.version, () => studio.source.version);
}

export function usePlayback(): PlaybackState {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.playback, () => studio.source.playback);
}

export function useSystem(): SystemState {
  const studio = useStudio();
  return useSyncExternalStore(studio.subscribe, () => studio.system, () => studio.system);
}

// HTTP(S) base origin of the connected live bridge (`http://host:port`), or
// null when disconnected, in demo/replay mode, or while viewing a recording.
export function useBridgeHttpUrl(): string|null {
  const studio = useStudio();
  const get = () => studio.recorded ? null : studio.bridgeHttpBaseUrl();
  return useSyncExternalStore(studio.subscribe, get, get);
}

// The game pieces at the playhead, the latest while live (data/pieces.ts);
// null while a recorded session is shown, which carries none.
export function usePieces(): PiecesSnapshot|null {
  const studio = useStudio();
  const get = () => studio.recorded ? null : studio.pieces;
  return useSyncExternalStore(studio.subscribe, get, get);
}

// While a recorded session is open, transport drives its playhead, and going
// live (or connecting) closes it.
export function useActions(): StudioActions {
  const studio = useStudio();
  const recorded = useRecorded();
  return useMemo(() => recorded ? {
    ...studio.actions,
    connect(url: string) {
      studio.closeRecorded();
      studio.actions.connect(url);
    },
    demo() {
      studio.closeRecorded();
      studio.actions.demo();
    },
    setMode: mode => recorded.setMode(mode),
    live: () => studio.closeRecorded(),
    seek: t => recorded.seek(t),
    step: dt => recorded.step(dt),
    reloadSimScene: () => { void recorded.loadSimScene(); }
  } : studio.actions, [studio, studio.actions, recorded]);
}

export function useSnapshot(): Snapshot|null {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.snapshotAtCursor(),
      () => studio.source.snapshotAtCursor());
}

export function useChannelValue(name: string): number|undefined {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.channelValue(name),
      () => studio.source.channelValue(name));
}

// Four-state telemetry freshness model (REQ-OPS-23, Ticket #2):
//   - waiting: never received (no dictionary yet, or declared in dictionary with no sample at/before cursor)
//   - absent:  dictionary is present, channel is not declared in it, and no sample exists
//   - current: sample exists and is younger than STALE_AFTER_NS against the session clock
//   - stale:   sample exists and is at least STALE_AFTER_NS old, or session clock is unknown (fail-closed)
export type ChannelFreshnessState = 'waiting' | 'absent' | 'current' | 'stale';

export type ChannelFreshness = {
  state: ChannelFreshnessState;
  sample_ns: string | null;
  // Age in nanoseconds when both sample_ns and readingClock are known; null when
  // no sample exists or when the session clock is unknown (stale with unknown age).
  age_ns: bigint | null;
};

export function channelFreshness(source: DataSource, name: string): ChannelFreshness {
  const dict = source.dictionary();
  if (!name) {
    return {
      state: dict.length === 0 ? 'waiting' : 'absent',
      sample_ns: null,
      age_ns: null
    };
  }
  const sample = source.channelSample(name, source.playback.cursor_ns);
  if (sample === null) {
    if (dict.length === 0 || source.channelInfo(name) !== undefined) {
      return {state: 'waiting', sample_ns: null, age_ns: null};
    }
    return {state: 'absent', sample_ns: null, age_ns: null};
  }
  const clock = readingClock(source.playback);
  if (clock === null) {
    return {state: 'stale', sample_ns: sample.timestamp_ns, age_ns: null};
  }
  const age = BigInt(clock) - BigInt(sample.timestamp_ns);
  const clampedAge = age < 0n ? 0n : age;
  return {
    state: sampleStale(sample.timestamp_ns, clock) || age >= STALE_AFTER_NS ? 'stale' : 'current',
    sample_ns: sample.timestamp_ns,
    age_ns: clampedAge
  };
}

export function useChannelFreshness(name: string): ChannelFreshness {
  const studio = useStudio();
  // Only include age_ns in the subscription key when stale so current channels
  // do not re-render on every 30 Hz session-clock tick.
  const readKey = () => {
    const f = channelFreshness(studio.source, name);
    if (f.state !== 'stale') return f.state;
    return `stale|${f.sample_ns ?? ''}|${f.age_ns === null ? '' : f.age_ns.toString()}`;
  };
  const key = useSyncExternalStore(studio.subscribe, readKey, readKey);
  return useMemo(() => {
    if (!key.startsWith('stale|')) {
      return {state: key as ChannelFreshnessState, sample_ns: null, age_ns: null};
    }
    const [, sample_ns, age] = key.split('|');
    return {
      state: 'stale',
      sample_ns: sample_ns || null,
      age_ns: age === '' ? null : BigInt(age)
    };
  }, [key]);
}

export function useChannelStale(name: string): boolean {
  const studio = useStudio();
  const read = () => channelFreshness(studio.source, name).state === 'stale';
  return useSyncExternalStore(studio.subscribe, read, read);
}

export function useChannelInfo(name: string): ChannelInfo|undefined {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.channelInfo(name),
      () => studio.source.channelInfo(name));
}

export function useDictionary(): ChannelInfo[] {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.dictionary(), () => studio.source.dictionary());
}

export function useEvents(): RobotEvent[] {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.events(), () => studio.source.events());
}

export function useModeBands(): ModeBand[] {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.modeBands(), () => studio.source.modeBands());
}

// Every alert raised since the current match began (data/alerts.ts); null for
// a source that cannot know it.
export function useAlertLatch(): AlertLatch|null {
  const studio = useStudio();
  return useSyncExternalStore(
      studio.subscribe, () => studio.source.alertLatch(),
      () => studio.source.alertLatch());
}

// Fail-closed alert availability derived from dictionary + per-channel
// freshness (Ticket #2, REQ-OPS-23, REQ-OPS-37): never claim "0 active alerts"
// when alert channels are absent from the dictionary, never received, or stale.
export type AlertAvailability = 'waiting' | 'absent' | 'current' | 'stale';

export type AlertSummary = {
  availability: AlertAvailability;
  active: ActiveAlert[];
  declaredCount: number;
  currentCount: number;
  waitingCount: number;
  staleCount: number;
  maxStaleAge_ns: bigint | null;
};

export function deriveAlertStatus(
    source: DataSource,
    snapshot: Snapshot|null,
    dictionary: readonly ChannelInfo[]): AlertSummary {
  const names = new Set<string>();
  for (const ch of dictionary) {
    if (ch.alert) names.add(ch.name);
  }
  if (snapshot?.alerts) {
    for (const [name, level] of Object.entries(snapshot.alerts)) {
      if (level) names.add(name);
    }
  }
  const active = activeAlerts(snapshot);
  if (names.size === 0) {
    return {
      availability: dictionary.length === 0 && snapshot === null ? 'waiting' : 'absent',
      active,
      declaredCount: 0,
      currentCount: 0,
      waitingCount: 0,
      staleCount: 0,
      maxStaleAge_ns: null
    };
  }
  let currentCount = 0;
  let waitingCount = 0;
  let staleCount = 0;
  let maxStaleAge_ns: bigint | null = null;
  for (const name of names) {
    const f = channelFreshness(source, name);
    if (f.state === 'current') {
      currentCount++;
    } else if (f.state === 'stale') {
      staleCount++;
      if (f.age_ns !== null && (maxStaleAge_ns === null || f.age_ns > maxStaleAge_ns)) {
        maxStaleAge_ns = f.age_ns;
      }
    } else {
      waitingCount++;
    }
  }
  const availability: AlertAvailability =
      staleCount > 0 ? 'stale' :
      currentCount === 0 ? 'waiting' :
      'current';
  return {
    availability,
    active,
    declaredCount: names.size,
    currentCount,
    waitingCount,
    staleCount,
    maxStaleAge_ns
  };
}

export function useAlertStatus(): AlertSummary {
  const source = useSource();
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const playback = usePlayback();
  const version = useSourceVersion();
  return useMemo(
      () => deriveAlertStatus(source, snapshot, dictionary),
      [source, snapshot, dictionary, playback.clock_ns, playback.cursor_ns, version]);
}

export function useManifest(): {manifest: SessionManifest|null; error: string} {
  const studio = useStudio();
  const manifest = useSyncExternalStore(
      studio.subscribe,
      () => studio.recorded ? studio.recorded.manifest : studio.manifest,
      () => studio.recorded ? studio.recorded.manifest : studio.manifest);
  const error = useSyncExternalStore(
      studio.subscribe,
      () => studio.recorded ? studio.recorded.manifestError : studio.manifestError,
      () => studio.recorded ? studio.recorded.manifestError : studio.manifestError);
  return useMemo(() => ({manifest, error}), [manifest, error]);
}

// Static 3D simulation scene state: live GET /sim/scene.json or recorded
// GET /review/<id>/sim/scene.json (REQ-DEV-56).
export function useSimScene(): SimSceneState {
  const studio = useStudio();
  const get = () => studio.recorded ? studio.recorded.simScene : studio.simScene;
  return useSyncExternalStore(studio.subscribe, get, get);
}

export function useRobotStatus(): RobotStatus {
  const snapshot = useSnapshot();
  const system = useSystem();
  const recorded = useRecorded();
  return useMemo(
      () => robotStatus(
          snapshot,
          recorded ?
              {graph: null, stale: false, rates: {}, error: '',
               declared: recorded.declared, declaredError: ''} :
              system),
      [snapshot, system, recorded]);
}

// `points` is the consumer's width in pixels, the resolution a recorded
// source decimates to; the live store returns every retained sample.
export function useSeries(channels: string[], window: SeriesWindow,
                          points?: number): Series {
  const source = useSource();
  const playback = usePlayback();
  const version = useSourceVersion();
  const key = channels.join('\u0000') + '|' +
      (typeof window === 'string' ? window : `s:${window.seconds}`);
  return useMemo(
      () => source.series(channels, window, playback.cursor_ns, points),
      [source, version, key, playback.cursor_ns, points]);
}

// Live-throttled view of source/version/playback/snapshot: coalesces rapid
// LIVE_STREAMING updates to at most once every `liveIntervalMs` while passing
// through non-live modes (PAUSED, REPLAY_PLAYING, recorded), mode transitions,
// dictionary changes, and first-frame arrival immediately.
export function useThrottledLiveTick(liveIntervalMs: number): {
  source: DataSource;
  version: number;
  playback: PlaybackState;
  snapshot: Snapshot|null;
  dictionary: ChannelInfo[];
} {
  const studio = useStudio();
  const subscribe = useCallback((onStoreChange: () => void) => {
    let timer: ReturnType<typeof setTimeout>|null = null;
    let lastNotify = 0;
    let lastSource = studio.source;
    let lastMode = studio.source.playback.mode;
    let lastDict = studio.source.dictionary();
    let lastCursor = studio.source.playback.cursor_ns;
    const fire = () => {
      timer = null;
      lastNotify = Date.now();
      lastSource = studio.source;
      lastMode = studio.source.playback.mode;
      lastDict = studio.source.dictionary();
      lastCursor = studio.source.playback.cursor_ns;
      onStoreChange();
    };
    const unsub = studio.subscribe(() => {
      const src = studio.source;
      const mode = src.playback.mode;
      const dict = src.dictionary();
      if (src !== lastSource || src.kind !== 'live' ||
          mode !== 'LIVE_STREAMING' || mode !== lastMode || dict !== lastDict ||
          (lastCursor === null && src.playback.cursor_ns !== null)) {
        if (timer !== null) { clearTimeout(timer); timer = null; }
        fire();
        return;
      }
      const elapsed = Date.now() - lastNotify;
      if (elapsed >= liveIntervalMs) {
        if (timer !== null) { clearTimeout(timer); timer = null; }
        fire();
      } else if (timer === null) {
        timer = setTimeout(fire, liveIntervalMs - elapsed);
      }
    });
    return () => {
      if (timer !== null) clearTimeout(timer);
      unsub();
    };
  }, [studio, liveIntervalMs]);

  const readKey = () => {
    const src = studio.source;
    const p = src.playback;
    return `${src.kind}|${src.version}|${p.mode}|${p.cursor_ns ?? ''}|${p.clock_ns ?? ''}|${src.dictionary().length}`;
  };
  useSyncExternalStore(subscribe, readKey, readKey);
  const source = studio.source;
  return {
    source,
    version: source.version,
    playback: source.playback,
    snapshot: source.snapshotAtCursor(),
    dictionary: source.dictionary()
  };
}

// The chassis pose at the cursor, and whether it is stale by the reading
// clock: the frame-level pose live, the estimator's pose in a recording.
export function useChassis(): {pose: Pose; stale: boolean}|null {
  const source = useSource();
  const playback = usePlayback();
  const snapshot = useSnapshot();
  return useMemo(() => {
    const reading = source.chassis();
    return reading && {
      pose: reading.pose,
      stale: sampleStale(reading.sample_ns, readingClock(playback))
    };
  }, [source, snapshot, playback]);
}
