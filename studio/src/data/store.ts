// The main thread's columnar render cache. The worker keeps decoding, the
// jitter buffer, the timeline and the cursor; this store is fed the frames it
// has already ordered, so panels can plot the whole retained history without
// the worker re-posting it.
//
// Memory: one Float64Array per channel plus one for times and six for the
// chassis pose, each `STORE_CAPACITY` wide -- `(channels + 7) × capacity × 8 B`
// for the numeric columns, a presence byte per channel and frame, a handful of
// per-frame strings (timestamp, stream, sequence) kept only for exact lookup
// and snapshot reconstruction, and the exact decimal of an integer reading
// only where its number is not exact (past 2^53). At the default capacity of
// 30,000 that is 270 KB per channel.
//
// A value column holds every reading as it is, NaN and infinities included;
// whether the channel had a reading in a frame is the presence column's, so a
// NaN reading is never confused with absence.

import {dictionaryKey, type Snapshot} from '../core';
import {ChannelKind} from '../generated/talos/telemetry/channel-kind';
import type {SystemGraph} from '../system';
import type {ColumnarImportBatch} from './columnar';
import type {SessionManifest} from './manifest';
import {driverStationMode} from './robot';
import type {
  ChannelInfo,
  DriverStationMode,
  ModeBand,
  RobotEvent,
  Series,
  SeriesWindow
} from './types';
import {EventEngine} from './events';
import {type AlertLatch, AlertTracker} from './alerts';
import type {AlertLevel} from '../generated/talos/telemetry/alert-level';

// The worker's Timeline capacity (core.ts Timeline defaults to 30000); the
// cache never holds more frames than the timeline it mirrors.
export const STORE_CAPACITY = 30000;

const defaultScheduler = (cb: () => void): void => {
  if (typeof requestAnimationFrame === 'function') requestAnimationFrame(() => cb());
  else setTimeout(cb, 0);
};

// `column` with a sample inserted before each index in `breaks` (ascending):
// `fill(i)` for the one before index i, NaN by default.
function withBreaks(column: Float64Array, breaks: number[],
                    fill: (i: number) => number = () => NaN): Float64Array {
  if (!breaks.length) return column;
  const out = new Float64Array(column.length + breaks.length);
  let k = 0, from = 0;
  for (const at of breaks) {
    out.set(column.subarray(from, at), k);
    k += at - from;
    out[k++] = fill(at);
    from = at;
  }
  out.set(column.subarray(from), k);
  return out;
}

type ColumnEntry = {
  values: Float64Array;
  // 1 where the channel had a reading in that frame, beside its value column.
  present: Uint8Array;
  // Exact decimal of integer readings whose number is rounded (|value| > 2^53),
  // by ring slot.
  exact: Map<number, string>|null;
};

export class TelemetryStore {
  // Numeric ring columns. `head` indexes the oldest frame; a frame's logical
  // index i in [0, count) lives at physical index (head + i) % bufCapacity.
  private readonly capacity: number;
  private bufCapacity: number;
  private times: Float64Array;
  private timestamps: (string|null)[];
  private streamIds: (string|null)[];
  private sequenceIds: (string|null)[];
  // Telemetry dictionary ids are uint32: an Int32Array turned ids at or above
  // 2^31 negative, so no dictionary matched and the first snapshot threw.
  private dictionaryIds: Float64Array;
  // Each frame's `dictionaryKey`: the wire contract caches a dictionary by
  // stream_id and dictionary_id, so the pair, not the id, names it.
  private dictionaryKeys: (string|null)[];
  // 1 where a frame's stream differs from the frame before it: a producer
  // restart, where series and mode bands break.
  private streamStarts: Uint8Array;
  private chassisX: Float64Array;
  private chassisY: Float64Array;
  private chassisZ: Float64Array;
  private chassisRoll: Float64Array;
  private chassisPitch: Float64Array;
  private chassisYaw: Float64Array;
  private readonly columns = new Map<string, ColumnEntry>();
  private readonly infos = new Map<string, ChannelInfo>();
  private readonly dictionaries = new Map<string, {
    infos: Map<string, ChannelInfo>;
    kinds: Readonly<Record<string, ChannelKind>>|undefined;
    alerts: Readonly<Record<string, AlertLevel>>|undefined;
    seenUnitsRef: object|null;
    frames: number;
  }>();
  private readonly channelReferences = new Map<string, number>();
  private dictionaryCache: ChannelInfo[]|null = null;
  private memo: (Snapshot|null)[];

  private head = 0;
  private count = 0;
  private origin: bigint|null = null;
  private bandsClonedThisBatch = false;

  private readonly eventEngine: EventEngine;
  // Fed every frame in order, so its latch spans more than the retained
  // history; replaced with the history (a reset). When the worker owns the
  // tracker ahead of WorkerUpdateStream, `externalAlertLatch` holds its
  // authoritative latch so frames dropped on UI stall never lose activations.
  private readonly alertTracker = new AlertTracker();
  private externalAlertLatch: AlertLatch|null = null;
  private bands: ModeBand[] = [];
  private bandMode: DriverStationMode|null = null;

  private cursor: string|null = null;

  version = 0;

  private readonly listeners = new Set<() => void>();
  private notifyScheduled = false;
  private readonly scheduler: (cb: () => void) => void;

  constructor(scheduler: (cb: () => void) => void = defaultScheduler,
              capacity: number = STORE_CAPACITY) {
    if (!Number.isInteger(capacity) || capacity < 1)
      throw Error('Invalid capacity');
    this.capacity = capacity;
    this.bufCapacity = capacity;
    this.times = new Float64Array(capacity);
    this.timestamps = new Array<string|null>(capacity).fill(null);
    this.streamIds = new Array<string|null>(capacity).fill(null);
    this.sequenceIds = new Array<string|null>(capacity).fill(null);
    this.dictionaryIds = new Float64Array(capacity).fill(-1);
    this.dictionaryKeys = new Array<string|null>(capacity).fill(null);
    this.streamStarts = new Uint8Array(capacity);
    this.chassisX = new Float64Array(capacity);
    this.chassisY = new Float64Array(capacity);
    this.chassisZ = new Float64Array(capacity);
    this.chassisRoll = new Float64Array(capacity);
    this.chassisPitch = new Float64Array(capacity);
    this.chassisYaw = new Float64Array(capacity);
    this.memo = new Array<Snapshot|null>(capacity).fill(null);
    this.scheduler = scheduler;
    this.eventEngine = new EventEngine();
  }

  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  private scheduleNotify() {
    if (this.notifyScheduled || this.listeners.size === 0) return;
    this.notifyScheduled = true;
    this.scheduler(() => {
      this.notifyScheduled = false;
      for (const listener of this.listeners) listener();
    });
  }

  ingest(frames: Snapshot[], reset: boolean) {
    if (reset) this.clear();
    this.bandsClonedThisBatch = false;
    for (let i = 0; i < frames.length; i++) this.append(frames[i]);
    this.bandsClonedThisBatch = false;
    this.version++;
    this.scheduleNotify();
  }

  // Installs a pre-decoded columnar replay batch transferred zero-copy from the
  // worker in O(channels), avoiding per-frame Snapshot reconstruction and
  // main-thread long tasks during `.tlog` import.
  ingestColumnar(batch: ColumnarImportBatch) {
    this.columns.clear();
    this.infos.clear();
    this.dictionaries.clear();
    this.channelReferences.clear();
    this.dictionaryCache = null;
    this.eventEngine.clear();
    this.alertTracker.reset();

    const n = batch.count;
    if (n === 0) {
      this.allocateEmptyBuffers(this.capacity);
      this.head = 0;
      this.count = 0;
      this.origin = null;
      this.bands = [];
      this.bandMode = null;
      this.externalAlertLatch = batch.alertLatch;
      this.version++;
      this.scheduleNotify();
      return;
    }

    this.bufCapacity = n;
    this.head = 0;
    this.count = n;
    this.origin = batch.origin_ns !== null ? BigInt(batch.origin_ns) : null;
    this.times = batch.times;
    this.timestamps = batch.timestamps;
    this.streamIds = batch.streamIds;
    this.sequenceIds = batch.sequenceIds;
    this.dictionaryIds = batch.dictionaryIds;
    this.dictionaryKeys = batch.dictionaryKeys;
    this.streamStarts = batch.streamStarts;
    this.chassisX = batch.chassisX;
    this.chassisY = batch.chassisY;
    this.chassisZ = batch.chassisZ;
    this.chassisRoll = batch.chassisRoll;
    this.chassisPitch = batch.chassisPitch;
    this.chassisYaw = batch.chassisYaw;
    this.memo = new Array<Snapshot|null>(n).fill(null);

    const names = batch.columnNames;
    const valuesSlab = batch.valuesSlab;
    const presenceSlab = batch.presenceSlab;
    for (let c = 0; c < names.length; c++) {
      const start = c * n;
      const end = start + n;
      this.columns.set(names[c], {
        values: valuesSlab.subarray(start, end),
        present: presenceSlab.subarray(start, end),
        exact: null,
      });
    }
    for (let i = 0; i < batch.exacts.length; i++) {
      const ex = batch.exacts[i];
      const col = this.columns.get(ex.name);
      if (!col) continue;
      const side = new Map<number, string>();
      for (let j = 0; j < ex.slots.length; j++) side.set(ex.slots[j], ex.values[j]);
      col.exact = side;
    }
    for (let i = 0; i < batch.dictionaries.length; i++) {
      const entry = batch.dictionaries[i];
      const infoMap = new Map<string, ChannelInfo>();
      for (let j = 0; j < entry.infos.length; j++) {
        const info = entry.infos[j];
        infoMap.set(info.name, info);
        this.channelReferences.set(
            info.name, (this.channelReferences.get(info.name) ?? 0) + 1);
        this.infos.set(info.name, info);
      }
      const kinds = entry.kinds ? Object.freeze(entry.kinds) : undefined;
      const alerts = entry.alerts ? Object.freeze(entry.alerts) : undefined;
      this.dictionaries.set(entry.key, {
        infos: infoMap,
        kinds,
        alerts,
        seenUnitsRef: null,
        frames: entry.frames,
      });
    }

    this.eventEngine.setEvents(batch.events);
    this.bands = batch.bands;
    this.bandMode = batch.bandMode;
    this.externalAlertLatch = batch.alertLatch;
    this.version++;
    this.scheduleNotify();
  }

  setCursor(ns: string|null) {
    if (this.cursor === ns) return;
    this.cursor = ns;
    this.scheduleNotify();
  }

  pushSystem(graph: SystemGraph|null) {
    if (graph) this.eventEngine.pushSystem(graph);
    else this.eventEngine.resetSystem();
    this.scheduleNotify();
  }

  pushManifest(manifest: SessionManifest) {
    this.eventEngine.pushManifest(manifest);
    this.scheduleNotify();
  }

  // --- frame access ---------------------------------------------------------

  snapshotAt(ns: string|null): Snapshot|null {
    if (ns === null || this.count === 0) return null;
    const index = this.indexOf(BigInt(ns));
    if (index < 0) return null;
    const slot = this.phys(index);
    const cached = this.memo[slot];
    if (cached) return cached;
    const snapshot = this.reconstruct(slot);
    this.memo[slot] = snapshot;
    return snapshot;
  }

  snapshotAtCursor(): Snapshot|null {
    return this.snapshotAt(this.cursor);
  }

  channelValue(name: string): number|undefined {
    return this.snapshotAtCursor()?.channels[name];
  }

  // The channel's newest reading at or before the cursor, whatever its value
  // (a NaN or infinite reading is a reading), or null if it has none.
  channelSample(name: string, cursor_ns: string|null = this.cursor) {
    if (cursor_ns === null) return null;
    const col = this.columns.get(name);
    if (!col) return null;
    const column = col.values;
    const present = col.present;
    for (let i = this.indexOf(BigInt(cursor_ns)); i >= 0; i--) {
      const slot = this.phys(i);
      if (present[slot])
        return {value: column[slot], timestamp_ns: this.timestamps[slot]!};
    }
    return null;
  }

  channelInfo(name: string): ChannelInfo|undefined {
    return this.infos.get(name);
  }

  dictionary(): ChannelInfo[] {
    if (this.dictionaryCache === null)
      this.dictionaryCache = [...this.infos.values()].sort(
          (a, b) => a.name < b.name ? -1 : a.name > b.name ? 1 : 0);
    return this.dictionaryCache;
  }

  series(channels: string[], window: SeriesWindow,
         cursor_ns: string|null = this.cursor): Series {
    const empty: Series = {
      t0_ns: this.origin?.toString() ?? '0',
      times: new Float64Array(0),
      values: {}
    };
    if (this.count === 0 || cursor_ns === null) return empty;
    const end = this.indexOf(BigInt(cursor_ns));
    if (end < 0) return empty;

    let start = 0;
    if (window !== 'all') {
      const threshold = this.times[this.phys(end)] - window.seconds;
      let lo = 0, hi = end + 1;
      while (lo < hi) {
        const mid = (lo + hi) >>> 1;
        if (this.times[this.phys(mid)] < threshold) lo = mid + 1;
        else hi = mid;
      }
      start = Math.min(lo, end);
    }

    const breaks: number[] = [];
    for (let i = start + 1; i <= end; i++)
      if (this.streamStarts[this.phys(i)]) breaks.push(i - start);
    const values: Record<string, Float64Array> = Object.create(null);
    for (const name of channels) {
      const col = this.columns.get(name);
      values[name] = col ?
          withBreaks(this.sliceColumn(col.values, start, end), breaks) :
          new Float64Array(end - start + 1 + breaks.length).fill(NaN);
    }
    const times = this.sliceColumn(this.times, start, end);
    return {
      t0_ns: this.origin!.toString(),
      times: withBreaks(times, breaks, i => (times[i - 1] + times[i]) / 2),
      values
    };
  }

  events(): RobotEvent[] {
    return this.eventEngine.events;
  }

  setEvents(events: RobotEvent[]) {
    this.eventEngine.setEvents(events);
    this.scheduleNotify();
  }

  modeBands(): ModeBand[] {
    return this.bands;
  }

  // Every alert raised since the current match began, as of the newest frame
  // (data/alerts.ts), whatever the cursor.
  alertLatch(): AlertLatch {
    return this.externalAlertLatch ?? this.alertTracker.latch();
  }

  // Installs the worker's authoritative alert latch (computed before
  // WorkerUpdateStream can drop frames during a UI stall; REQ-OPS-37).
  setAlertLatch(latch: AlertLatch) {
    this.externalAlertLatch = latch;
    this.scheduleNotify();
  }

  // --- internals ------------------------------------------------------------

  private phys(index: number): number {
    return (this.head + index) % this.bufCapacity;
  }

  // at_or_before: the newest frame whose timestamp is <= t, matching Timeline.at.
  private indexOf(t: bigint): number {
    let lo = 0, hi = this.count;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (BigInt(this.timestamps[this.phys(mid)]!) <= t) lo = mid + 1;
      else hi = mid;
    }
    return lo - 1;
  }

  private sliceColumn(column: Float64Array, start: number, end: number): Float64Array {
    const ps = this.phys(start), pe = this.phys(end);
    if (ps <= pe) return column.subarray(ps, pe + 1);
    const out = new Float64Array(end - start + 1);
    let k = 0;
    for (let i = ps; i < this.bufCapacity; i++) out[k++] = column[i];
    for (let i = 0; i <= pe; i++) out[k++] = column[i];
    return out;
  }

  private reconstruct(slot: number): Snapshot {
    const dictionary = this.dictionaries.get(this.dictionaryKeys[slot]!)!;
    const channels: Record<string, number> = Object.create(null);
    const exact: Record<string, string> = Object.create(null);
    for (const [name, col] of this.columns) {
      if (!col.present[slot]) continue;
      const value = col.values[slot];
      channels[name] = value;
      // Integer kinds carry their exact decimal, as the decoded frame did.
      const storedExact = col.exact?.get(slot);
      const kind = dictionary.kinds?.[name];
      if (storedExact !== undefined) {
        exact[name] = storedExact;
      } else if (kind !== undefined && kind !== ChannelKind.Double &&
                 kind !== ChannelKind.Bool) {
        exact[name] = Number.isInteger(value) ? BigInt(value).toString() : String(value);
      }
    }
    const units: Record<string, string> = Object.create(null);
    const labels: Record<string, string[]> = Object.create(null);
    for (const [name, info] of dictionary.infos) {
      units[name] = info.unit;
      if (info.labels.length) labels[name] = info.labels;
    }
    const hasExact = dictionary.kinds !== undefined || Object.keys(exact).length > 0;
    return {
      stream_id: this.streamIds[slot]!,
      sequence_id: this.sequenceIds[slot]!,
      timestamp_ns: this.timestamps[slot]!,
      dictionary_id: this.dictionaryIds[slot],
      chassis: {
        x: this.chassisX[slot], y: this.chassisY[slot], z: this.chassisZ[slot],
        roll: this.chassisRoll[slot], pitch: this.chassisPitch[slot],
        yaw: this.chassisYaw[slot]
      },
      channels,
      ...(hasExact ? {exact} : {}),
      ...(dictionary.kinds ? {kinds: dictionary.kinds} : {}),
      units,
      labels,
      ...(dictionary.alerts ? {alerts: dictionary.alerts} : {})
    };
  }

  private ensureFullCapacity() {
    if (this.bufCapacity >= this.capacity) return;
    const cap = this.capacity;
    const growF64 = (src: Float64Array, fill?: number) => {
      const dst = new Float64Array(cap);
      if (fill !== undefined) dst.fill(fill, src.length);
      dst.set(src, 0);
      return dst;
    };
    const growU8 = (src: Uint8Array) => {
      const dst = new Uint8Array(cap);
      dst.set(src, 0);
      return dst;
    };
    const growNullable = <T>(src: (T|null)[]) => {
      const dst = new Array<T|null>(cap).fill(null);
      for (let i = 0; i < src.length; i++) dst[i] = src[i];
      return dst;
    };
    this.times = growF64(this.times);
    this.timestamps = growNullable(this.timestamps);
    this.streamIds = growNullable(this.streamIds);
    this.sequenceIds = growNullable(this.sequenceIds);
    this.dictionaryIds = growF64(this.dictionaryIds, -1);
    this.dictionaryKeys = growNullable(this.dictionaryKeys);
    this.streamStarts = growU8(this.streamStarts);
    this.chassisX = growF64(this.chassisX);
    this.chassisY = growF64(this.chassisY);
    this.chassisZ = growF64(this.chassisZ);
    this.chassisRoll = growF64(this.chassisRoll);
    this.chassisPitch = growF64(this.chassisPitch);
    this.chassisYaw = growF64(this.chassisYaw);
    this.memo = growNullable(this.memo);
    for (const col of this.columns.values()) {
      col.values = growF64(col.values, NaN);
      col.present = growU8(col.present);
    }
    this.bufCapacity = cap;
  }

  private registerChannelInfo(
      dictionary: {infos: Map<string, ChannelInfo>}, name: string,
      frame: Snapshot) {
    const alert = frame.alerts?.[name];
    const kind = frame.kinds?.[name];
    const info: ChannelInfo = {
      name,
      unit: frame.units[name] ?? '',
      labels: frame.labels[name] ?? [],
      ...(alert ? {alert} : {}),
      ...(kind !== undefined ? {kind} : {}),
    };
    dictionary.infos.set(name, info);
    this.channelReferences.set(name, (this.channelReferences.get(name) ?? 0) + 1);
    this.infos.set(name, info);
    this.dictionaryCache = null;
  }

  private append(frame: Snapshot) {
    const ts = BigInt(frame.timestamp_ns);
    // The worker already rejects out-of-order frames; guard here too so the
    // cache can be fed an unsanitised list (a static studio) without breaking.
    if (this.count > 0 &&
        ts <= BigInt(this.timestamps[this.phys(this.count - 1)]!))
      return;
    if (this.count === this.bufCapacity && this.bufCapacity < this.capacity) {
      this.ensureFullCapacity();
    }
    if (this.origin === null) this.origin = ts;

    const reusingSlot = this.count === this.bufCapacity;
    const slot = (this.head + this.count) % this.bufCapacity;
    const evictedDictionary = reusingSlot ? this.dictionaryKeys[slot] : null;
    const key = dictionaryKey(frame);
    let dictionary = this.dictionaries.get(key);
    if (!dictionary) {
      dictionary = {
        infos: new Map(),
        kinds: frame.kinds,
        alerts: frame.alerts,
        seenUnitsRef: null,
        frames: 0,
      };
      this.dictionaries.set(key, dictionary);
    }
    dictionary.frames++;
    // Units declare channels even when their current reading is absent.
    // Skip re-scanning when the frozen units reference is unchanged.
    if (frame.units !== dictionary.seenUnitsRef) {
      const units = frame.units;
      for (const name in units) {
        if (!Object.hasOwn(units, name) || dictionary.infos.has(name)) continue;
        this.registerChannelInfo(dictionary, name, frame);
      }
      if (Object.isFrozen(units)) dictionary.seenUnitsRef = units;
    }
    if (evictedDictionary !== null) this.releaseDictionary(evictedDictionary);
    this.timestamps[slot] = frame.timestamp_ns;
    this.times[slot] = Number(ts - this.origin) / 1e9;
    this.streamIds[slot] = frame.stream_id;
    this.sequenceIds[slot] = frame.sequence_id;
    this.dictionaryIds[slot] = frame.dictionary_id;
    this.dictionaryKeys[slot] = key;
    const previous = this.count > 0 ? this.phys(this.count - 1) : -1;
    this.streamStarts[slot] =
        previous >= 0 && this.streamIds[previous] !== frame.stream_id ? 1 : 0;
    this.chassisX[slot] = frame.chassis.x;
    this.chassisY[slot] = frame.chassis.y;
    this.chassisZ[slot] = frame.chassis.z;
    this.chassisRoll[slot] = frame.chassis.roll;
    this.chassisPitch[slot] = frame.chassis.pitch;
    this.chassisYaw[slot] = frame.chassis.yaw;
    this.memo[slot] = null;

    // A reused ring slot must not keep the overwritten frame's reading for a
    // channel this frame does not carry (its topic was not published). Fresh
    // slots (count < bufCapacity, head === 0) are already initialized to NaN/0.
    if (reusingSlot) {
      for (const col of this.columns.values()) {
        col.values[slot] = NaN;
        col.present[slot] = 0;
        col.exact?.delete(slot);
      }
    }
    const ch = frame.channels;
    const exactMap = frame.exact;
    for (const name in ch) {
      if (!Object.hasOwn(ch, name)) continue;
      if (!dictionary.infos.has(name)) {
        this.registerChannelInfo(dictionary, name, frame);
      }
      const value = ch[name];
      let col = this.columns.get(name);
      if (col === undefined) {
        col = {
          values: new Float64Array(this.bufCapacity).fill(NaN),
          present: new Uint8Array(this.bufCapacity),
          exact: null,
        };
        this.columns.set(name, col);
      }
      col.values[slot] = value;
      col.present[slot] = 1;
      if (exactMap !== undefined) {
        const exact = exactMap[name];
        if (exact !== undefined && exact !== String(value)) {
          if (col.exact === null) col.exact = new Map();
          col.exact.set(slot, exact);
        }
      }
    }

    if (this.count < this.bufCapacity) {
      this.count++;
    } else {
      this.head = (this.head + 1) % this.bufCapacity;
      this.trimHistory();
    }

    this.eventEngine.pushFrame(frame);
    if (this.externalAlertLatch === null) this.alertTracker.push(frame);
    this.updateBands(frame, this.streamStarts[slot] === 1);
  }

  private releaseDictionary(key: string) {
    const dictionary = this.dictionaries.get(key)!;
    if (--dictionary.frames > 0) return;
    this.dictionaries.delete(key);
    for (const name of dictionary.infos.keys()) {
      const references = this.channelReferences.get(name)! - 1;
      if (references > 0) {
        this.channelReferences.set(name, references);
      } else {
        this.channelReferences.delete(name);
        this.columns.delete(name);
        this.infos.delete(name);
        this.dictionaryCache = null;
      }
    }
  }

  private allocateEmptyBuffers(cap: number) {
    this.bufCapacity = cap;
    this.times = new Float64Array(cap);
    this.timestamps = new Array<string|null>(cap).fill(null);
    this.streamIds = new Array<string|null>(cap).fill(null);
    this.sequenceIds = new Array<string|null>(cap).fill(null);
    this.dictionaryIds = new Float64Array(cap).fill(-1);
    this.dictionaryKeys = new Array<string|null>(cap).fill(null);
    this.streamStarts = new Uint8Array(cap);
    this.chassisX = new Float64Array(cap);
    this.chassisY = new Float64Array(cap);
    this.chassisZ = new Float64Array(cap);
    this.chassisRoll = new Float64Array(cap);
    this.chassisPitch = new Float64Array(cap);
    this.chassisYaw = new Float64Array(cap);
    this.memo = new Array<Snapshot|null>(cap).fill(null);
  }

  private clear() {
    this.head = 0;
    this.count = 0;
    this.origin = null;
    this.columns.clear();
    this.infos.clear();
    this.dictionaries.clear();
    this.channelReferences.clear();
    this.dictionaryCache = null;
    if (this.bufCapacity !== this.capacity) {
      this.allocateEmptyBuffers(this.capacity);
    } else {
      this.memo.fill(null);
    }
    this.bands = [];
    this.bandMode = null;
    this.eventEngine.clear();
    this.alertTracker.reset();
    this.externalAlertLatch = null;
  }

  private trimHistory() {
    const oldest = this.count > 0 ? this.timestamps[this.head] : null;
    this.eventEngine.trim(oldest);
    if (oldest === null) {
      this.bands = [];
      return;
    }
    const bound = BigInt(oldest);
    let i = 0;
    while (i < this.bands.length && BigInt(this.bands[i].end_ns) < bound) i++;
    if (i > 0) {
      this.bands = this.bands.slice(i);
      this.bandsClonedThisBatch = true;
    }
    if (this.bands.length && BigInt(this.bands[0].start_ns) < bound) {
      this.bands = [{...this.bands[0], start_ns: oldest}, ...this.bands.slice(1)];
      this.bandsClonedThisBatch = true;
    }
  }

  private updateBands(frame: Snapshot, streamStart: boolean) {
    const mode = driverStationMode(frame);
    const ts = frame.timestamp_ns;
    // A producer restart ends the band: nothing was observed in between.
    if (streamStart) this.bandMode = null;
    if (mode === this.bandMode) {
      if (mode !== null && this.bands.length) {
        const lastIdx = this.bands.length - 1;
        if (!this.bandsClonedThisBatch) {
          this.bands = this.bands.slice();
          this.bands[lastIdx] = {...this.bands[lastIdx], end_ns: ts};
          this.bandsClonedThisBatch = true;
        } else {
          this.bands[lastIdx].end_ns = ts;
        }
      }
    } else {
      if (mode !== null) {
        if (!this.bandsClonedThisBatch) {
          this.bands = [...this.bands, {start_ns: ts, end_ns: ts, mode}];
          this.bandsClonedThisBatch = true;
        } else {
          this.bands.push({start_ns: ts, end_ns: ts, mode});
        }
      }
      this.bandMode = mode;
    }
  }
}
