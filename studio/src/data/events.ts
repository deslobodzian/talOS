// Runs the built-in detectors over incoming frames and system graphs and
// retains the events they produce. Frames run in order; each detector sees the
// previous frame of the same stream, so it reports edges and never a steady
// state. System detectors are stamped with the newest telemetry timestamp
// because a graph carries no telemetry time of its own.

import {isDictionaryChannels, type Snapshot} from '../core';
import type {SystemGraph} from '../system';
import type {SessionManifest} from './manifest';
import type {EventDraft, FrameDetector, RobotEvent, SystemDetector} from './types';
import {createFrameDetectors, MANIFEST_DETECTORS, type StampedDraft, SYSTEM_DETECTORS} from './detectors';

// A detector with per-engine state (the counter run trackers), which an engine
// must clear when its timeline is replaced.
type StatefulFrameDetector = FrameDetector & {reset?: () => void};

export class EventEngine {
  private readonly frameDetectors: readonly FrameDetector[];
  private readonly systemDetectors: readonly SystemDetector[];
  private readonly allSupportWatched: boolean;
  private useWatchedFastPath: boolean;
  private prev: Snapshot|null = null;
  private prevSystem: SystemGraph|null = null;
  private prevManifest: SessionManifest|null = null;
  private lastStreamId: string|null = null;
  private lastTime: string|null = null;
  private seq = new Map<string, number>();
  private lastValues = new Map<string, number>();
  private lastLabels = new Map<string, string[]>();
  private lastUnitsRef: object|null = null;
  private lastLabelsRef: object|null = null;
  private watchedList: readonly string[] = [];
  private watchedChannels: Record<string, number> = Object.create(null);
  private watchedLabels: Record<string, string[]> = Object.create(null);
  private multiLabelsInStream = false;
  private prevView: Snapshot|null = null;
  // Retained events in ascending t_ns order live in `buffer[start..]`; trim
  // advances `start` and compacts only once half the buffer is dead, so append
  // and trim are amortized O(1). `view` is the immutable array handed to
  // readers, rebuilt on first read after a change, so React sees a new
  // identity exactly when the events changed.
  private buffer: RobotEvent[] = [];
  private start = 0;
  private view: RobotEvent[]|null = null;

  constructor(frameDetectors: readonly FrameDetector[] = createFrameDetectors(),
              systemDetectors: readonly SystemDetector[] = SYSTEM_DETECTORS) {
    this.frameDetectors = frameDetectors;
    this.systemDetectors = systemDetectors;
    this.allSupportWatched =
        frameDetectors.every(d => typeof d.watchedChannels === 'function');
    this.useWatchedFastPath = this.allSupportWatched;
  }

  // Returns the deduplicated value-watched channel names for a frozen
  // dictionary when every registered detector supports watched-channel
  // filtering, or null.
  watchedChannelsFor(units: Readonly<Record<string, string>>,
                     labels: Readonly<Record<string, string[]>>): readonly string[]|null {
    if (!this.allSupportWatched || !Object.isFrozen(units) || !Object.isFrozen(labels)) {
      return null;
    }
    const seen = new Set<string>();
    for (let i = 0; i < this.frameDetectors.length; i++) {
      const list = this.frameDetectors[i].watchedChannels!(units, labels);
      if (list === null) return null;
      for (let j = 0; j < list.length; j++) seen.add(list[j]);
    }
    return [...seen];
  }

  // Returns channels for which registered detectors only check presence on
  // `next` (not value), or null if full scanning is required.
  watchedPresenceChannelsFor(units: Readonly<Record<string, string>>): readonly string[]|null {
    if (!this.allSupportWatched || !Object.isFrozen(units)) return null;
    const seen = new Set<string>();
    for (let i = 0; i < this.frameDetectors.length; i++) {
      const fn = this.frameDetectors[i].watchedPresenceChannels;
      if (!fn) continue;
      const list = fn(units);
      if (list === null) return null;
      for (let j = 0; j < list.length; j++) seen.add(list[j]);
    }
    return [...seen];
  }

  // True while any stateful detector (e.g. counter run tracker) has an open
  // time-windowed run that must still observe timestamps on steady frames.
  hasActiveRuns(): boolean {
    for (let i = 0; i < this.frameDetectors.length; i++) {
      if (this.frameDetectors[i].hasActiveRuns?.()) return true;
    }
    return false;
  }

  get events(): RobotEvent[] {
    if (this.view === null) this.view = this.buffer.slice(this.start);
    return this.view;
  }

  pushFrame(frame: Snapshot) {
    // A new stream is a producer restart. `lastStreamId` survives a reset, so
    // the first frame after a timeline replacement still reveals the change.
    // History continues across it, so this event is the boundary plots mark;
    // value detectors start over, since their state is about the old stream.
    if (this.lastStreamId !== null && this.lastStreamId !== frame.stream_id) {
      this.emit('stream', frame.timestamp_ns, {
        severity: 'info',
        category: 'stream',
        title: 'Producer restarted',
        detail: `stream ${frame.stream_id}`
      });
      this.resetFrames();
    }
    if (this.useWatchedFastPath && !isDictionaryChannels(frame.channels)) {
      this.downgradeFromWatched();
    } else if (this.useWatchedFastPath &&
        (frame.units !== this.lastUnitsRef || frame.labels !== this.lastLabelsRef)) {
      const watched = this.watchedChannelsFor(frame.units, frame.labels);
      if (watched === null) {
        this.downgradeFromWatched();
      } else {
        if (this.prev !== null) {
          if (frame.labels !== this.lastLabelsRef && !this.multiLabelsInStream) {
            const pl = this.prev.labels;
            for (const name in pl) this.watchedLabels[name] = pl[name];
            this.multiLabelsInStream = true;
          }
          const prevCh = this.prev.channels;
          for (let i = 0; i < watched.length; i++) {
            const name = watched[i];
            if (!(name in this.watchedChannels)) {
              const v = prevCh[name];
              if (v !== undefined) this.watchedChannels[name] = v;
            }
          }
        }
        this.watchedList = watched;
        this.lastUnitsRef = frame.units;
        this.lastLabelsRef = frame.labels;
      }
    }

    if (this.useWatchedFastPath) {
      const prev = this.prev === null ? null : this.buildWatchedPrev();
      const detectors = this.frameDetectors;
      for (let i = 0; i < detectors.length; i++) {
        const detector = detectors[i];
        const drafts = detector.detect(prev, frame);
        if (drafts.length === 0) continue;
        for (let j = 0; j < drafts.length; j++) {
          const draft = drafts[j];
          const stamp = (draft as StampedDraft).t0_ns ?? frame.timestamp_ns;
          this.emit(detector.id, stamp, draft);
        }
      }
      const ch = frame.channels;
      const watched = this.watchedList;
      const dst = this.watchedChannels;
      for (let i = 0; i < watched.length; i++) {
        const name = watched[i];
        const v = ch[name];
        if (v !== undefined) dst[name] = v;
      }
      if (this.multiLabelsInStream) {
        const fl = frame.labels;
        for (const name in fl) this.watchedLabels[name] = fl[name];
      }
      this.prev = frame;
      this.lastStreamId = frame.stream_id;
      this.lastTime = frame.timestamp_ns;
      return;
    }

    const prev = this.carriedPrev();
    for (const detector of this.frameDetectors) {
      const drafts = detector.detect(prev, frame);
      if (drafts.length === 0) continue;
      for (const draft of drafts) {
        // A deferred start draft carries its own stamp (see StampedDraft): it
        // is classified after the run began but belongs at the run's true
        // start time.
        const stamp = (draft as StampedDraft).t0_ns ?? frame.timestamp_ns;
        this.emit(detector.id, stamp, draft);
      }
    }
    const ch = frame.channels;
    for (const name in ch) this.lastValues.set(name, ch[name]);
    if (frame.labels !== this.lastLabelsRef) {
      const fl = frame.labels;
      for (const name in fl) this.lastLabels.set(name, fl[name]);
      this.lastLabelsRef = frame.labels;
    }
    this.prev = frame;
    this.lastStreamId = frame.stream_id;
    this.lastTime = frame.timestamp_ns;
  }

  private buildWatchedPrev(): Snapshot {
    const p = this.prev!;
    const labels = this.multiLabelsInStream ? this.watchedLabels : p.labels;
    if (this.prevView === null) {
      this.prevView = {
        stream_id: p.stream_id,
        sequence_id: p.sequence_id,
        timestamp_ns: p.timestamp_ns,
        dictionary_id: p.dictionary_id,
        chassis: p.chassis,
        channels: this.watchedChannels,
        units: p.units,
        labels,
        kinds: p.kinds,
        alerts: p.alerts,
      };
    } else {
      this.prevView.stream_id = p.stream_id;
      this.prevView.sequence_id = p.sequence_id;
      this.prevView.timestamp_ns = p.timestamp_ns;
      this.prevView.dictionary_id = p.dictionary_id;
      this.prevView.chassis = p.chassis;
      this.prevView.channels = this.watchedChannels;
      this.prevView.units = p.units;
      this.prevView.labels = labels;
      this.prevView.kinds = p.kinds;
      this.prevView.alerts = p.alerts;
    }
    return this.prevView;
  }

  private downgradeFromWatched() {
    this.useWatchedFastPath = false;
    this.lastValues.clear();
    this.lastLabels.clear();
    for (const name in this.watchedChannels) {
      this.lastValues.set(name, this.watchedChannels[name]);
    }
    if (this.prev !== null) {
      for (const name in this.prev.channels) {
        this.lastValues.set(name, this.prev.channels[name]);
      }
      const srcLabels = this.multiLabelsInStream ? this.watchedLabels : this.prev.labels;
      for (const name in srcLabels) this.lastLabels.set(name, srcLabels[name]);
    }
    this.lastUnitsRef = null;
    this.lastLabelsRef = null;
  }

  // The previous frame, with the last known value (and labels) of every
  // channel it does not carry overlaid on top. A change that happens while a
  // channel is absent or stale is still detected as an edge when the channel
  // returns with its new value. When nothing is missing it returns `prev`
  // unchanged, so a fully-populated stream allocates nothing per frame.
  private carriedPrev(): Snapshot|null {
    const prev = this.prev;
    if (prev === null) return null;
    let missing = false;
    for (const name of this.lastValues.keys())
      if (!(name in prev.channels)) {
        missing = true;
        break;
      }
    if (!missing)
      for (const name of this.lastLabels.keys())
        if (!(name in prev.labels)) {
          missing = true;
          break;
        }
    if (!missing) return prev;

    const channels = Object.assign(Object.create(null), prev.channels);
    for (const [name, value] of this.lastValues)
      if (!(name in prev.channels)) channels[name] = value;
    const labels = Object.assign(Object.create(null), prev.labels);
    for (const [name, entry] of this.lastLabels)
      if (!(name in prev.labels)) labels[name] = entry;
    return {...prev, channels, labels};
  }

  pushSystem(graph: SystemGraph) {
    // No telemetry yet means there is no time to stamp a system event at, and
    // "not measured yet" is not "now". The graph is still remembered as the
    // baseline, so the first graph after telemetry starts detects real edges.
    if (this.lastTime !== null) {
      for (const detector of this.systemDetectors) {
        for (const draft of detector.detect(this.prevSystem, graph))
          this.emit(detector.id, this.lastTime, draft);
      }
    }
    this.prevSystem = graph;
  }

  // A new session manifest (arrives at 1 Hz from the bridge). Stamped like the
  // system graph: with the newest telemetry time, since the manifest carries no
  // telemetry time of its own.
  pushManifest(manifest: SessionManifest) {
    if (this.lastTime !== null) {
      for (const detector of MANIFEST_DETECTORS) {
        for (const draft of detector.detect(this.prevManifest, manifest))
          this.emit(detector.id, this.lastTime, draft);
      }
    }
    this.prevManifest = manifest;
  }

  // Timeline replaced (connect, demo, a new launcher session, import): value
  // detectors must not compare across it, so `prev`, `prevSystem` and
  // `prevManifest` reset. Events clear with the history they were read off.
  // `lastStreamId` is kept so the stream detector can still report a producer
  // restart. A producer restart within a session does not come here: see
  // pushFrame.
  clear() {
    this.resetFrames();
    this.prevSystem = null;
    this.prevManifest = null;
    this.lastTime = null;
    this.replace([]);
    this.seq.clear();
  }

  private resetFrames() {
    this.prev = null;
    this.lastValues.clear();
    this.lastLabels.clear();
    this.useWatchedFastPath = this.allSupportWatched;
    this.lastUnitsRef = null;
    this.lastLabelsRef = null;
    this.watchedList = [];
    this.watchedChannels = Object.create(null);
    this.watchedLabels = Object.create(null);
    this.multiLabelsInStream = false;
    this.prevView = null;
    for (const detector of this.frameDetectors)
      (detector as StatefulFrameDetector).reset?.();
  }

  resetSystem() {
    this.prevSystem = null;
  }

  // Replace the retained events wholesale (used by createStaticStudio to
  // inject a prepared event list without replaying the frames). The list is
  // expected in ascending t_ns order, as the engine itself keeps it.
  setEvents(events: RobotEvent[]) {
    this.replace([...events]);
  }

  // Drop events whose time is no longer within the retained bounds.
  trim(start_ns: string|null) {
    if (start_ns === null) {
      this.replace([]);
      return;
    }
    const bound = BigInt(start_ns);
    const from = this.start;
    while (this.start < this.buffer.length &&
           BigInt(this.buffer[this.start].t_ns) < bound)
      this.start++;
    if (this.start === from) return;
    if (this.start * 2 >= this.buffer.length) {
      this.buffer.splice(0, this.start);
      this.start = 0;
    }
    this.view = null;
  }

  private replace(events: RobotEvent[]) {
    this.buffer = events;
    this.start = 0;
    this.view = null;
  }

  private emit(detector: string, t_ns: string, draft: EventDraft) {
    const n = (this.seq.get(detector) ?? 0) + 1;
    this.seq.set(detector, n);
    const event: RobotEvent = {
      id: `${detector}:${t_ns}:${n}`,
      t_ns,
      severity: draft.severity,
      category: draft.category,
      title: draft.title
    };
    if (draft.detail !== undefined) event.detail = draft.detail;
    if (draft.channel !== undefined) event.channel = draft.channel;

    const key = BigInt(t_ns);
    const end = this.buffer.length;
    this.view = null;
    if (end === this.start || BigInt(this.buffer[end - 1].t_ns) <= key) {
      this.buffer.push(event);
      return;
    }
    // Late insert (a deferred start carries the run's true start time, which
    // predates events emitted while it was being classified). Keep ascending
    // t_ns order; equal timestamps append after existing ones.
    let lo = this.start, hi = end;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (BigInt(this.buffer[mid].t_ns) <= key) lo = mid + 1;
      else hi = mid;
    }
    this.buffer.splice(lo, 0, event);
  }
}
