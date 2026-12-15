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
import type {AlertLatch} from './alerts';
import type {RecordedSource} from './recorded';
import type {DataSource, SourceKind} from './source';
import {useStudio} from './studio';
import type {RobotStatus} from './robot';
import {robotStatus} from './robot';
import {readingClock, sampleStale} from './freshness';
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

export function useSource(): DataSource {
  const studio = useStudio();
  return useSyncExternalStore(studio.subscribe, () => studio.source, () => studio.source);
}

export function useSourceKind(): SourceKind {
  return useSource().kind;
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

export function useChannelStale(name: string): boolean {
  const studio = useStudio();
  const read = () => {
    const source = studio.source;
    return sampleStale(
        source.channelSample(name, source.playback.cursor_ns)?.timestamp_ns ?? null,
        readingClock(source.playback));
  };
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
