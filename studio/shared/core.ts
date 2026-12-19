import {ByteBuffer} from 'flatbuffers';

import {AlertLevel} from '../src/generated/talos/telemetry/alert-level';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {Frame} from '../src/generated/talos/telemetry/frame';

import {
  MAX_CHANNELS,
  MAX_DICTIONARY_PAGES,
  MAX_DICTIONARY_STRING_BYTES,
  MAX_ENUM_LABELS,
  MAX_FRAME_BYTES,
  verifyFrameAt,
} from './verify';

export {
  MAX_CHANNELS,
  MAX_DICTIONARY_PAGES,
  MAX_DICTIONARY_STRING_BYTES,
  MAX_ENUM_LABELS,
  MAX_FRAME_BYTES,
  verifyFrameAt,
};

export type Pose = {
  x: number; y: number; z: number; roll: number; pitch: number; yaw: number
};
export type Snapshot = {
  stream_id: string;
  sequence_id: string;
  timestamp_ns: string;
  dictionary_id: number;
  chassis: Pose;
  // Every present channel as a number (an integer past 2^53 rounded, for
  // plotting; a NaN or infinite reading as itself, which plots as a gap);
  // `exact` holds every integer channel's exact decimal value. An absent
  // channel (its topic was not published) has no entry.
  channels: Record<string, number>;
  exact?: Record<string, string>;
  units: Record<string, string>;
  labels: Record<string, string[]>;
  kinds?: Readonly<Record<string, ChannelKind>>;
  // The level of each alert channel the dictionary declares (none other has
  // an entry), whether or not it has a reading in this snapshot.
  alerts?: Readonly<Record<string, AlertLevel>>
};

export type PlanarPose = Pick<Pose, 'x'|'y'|'yaw'>;

// Mechanism-only frames have a required zero chassis and pose/valid = 0.
// Older recordings without this flag always carried a real pose.
export function poseValid(s: Snapshot|null|undefined): boolean {
  if (!s) return false;
  const v: number|undefined = s.channels['pose/valid'];
  return v === undefined || v === 1;
}

// Telemetry removes the topic's leading slash and joins nested struct fields
// with slashes (talOS/telemetry/channels.h, FlattenTopic).
// Missing or stale samples are absent from Snapshot.channels, not zero poses.
export function simTruthPose(s: Snapshot|null|undefined): PlanarPose|null {
  if (!s) return null;
  const x = s.channels['sim/state/pose/x_m'],
        y = s.channels['sim/state/pose/y_m'],
        yaw = s.channels['sim/state/pose/yaw_rad'];
  if (![x, y, yaw].every(Number.isFinite)) return null;
  return {x, y, yaw};
}

export function poseError(estimate: PlanarPose, truth: PlanarPose):
    {position_m: number; heading_deg: number} {
  const yaw = estimate.yaw - truth.yaw;
  return {
    position_m: Math.hypot(estimate.x - truth.x, estimate.y - truth.y),
    heading_deg: Math.atan2(Math.sin(yaw), Math.cos(yaw)) * 180 / Math.PI
  };
}
export type Mode = 'PAUSED'|'LIVE_STREAMING'|'REPLAY_PLAYING';

// The display string for a channel value: the enum label when the channel
// declared labels and the value is a valid index, else the exact value.
export function channelDisplay(s: Snapshot, name: string): string {
  const value = s.channels[name];
  if (value === undefined) return '';
  const labels = s.labels[name];
  if (labels && labels.length && Number.isInteger(value) && value >= 0 &&
      value < labels.length)
    return labels[value];
  return s.exact?.[name] ?? String(value);
}

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;
const scratchRootFields = new Int32Array(14);
// Tracks `Snapshot.channels` objects whose keys are guaranteed to be a subset
// of `Snapshot.units` (decoded from a wire dictionary or built from one), so
// detectors can safely cache channel-name regex matches per frozen `units`
// while synthetic `{...decoded, channels: {...}}` test overrides fall back to
// scanning `Object.keys(channels)`.
const trustedChannelMaps = new WeakSet<object>();
export function markDictionaryChannels(channels: object): void {
  trustedChannelMaps.add(channels);
}
export function isDictionaryChannels(channels: object): boolean {
  return trustedChannelMaps.has(channels);
}
const finite = (n: number) => {
  if (!Number.isFinite(n)) throw Error('Non-finite telemetry');
  return n;
};

// A decoded dictionary: channel names and kinds in channel order, and units,
// labels, kinds and alert levels (alert channels only) frozen and shared by
// every snapshot decoded against it, so
// a long timeline holds one copy per dictionary rather than one per sample.
// `derivedUnits` adds the units of Studio's derived/ channels, for the
// snapshots that carry them.
export type Dictionary = {
  id: number;
  names: string[];
  kindList: ChannelKind[];
  units: Readonly<Record<string, string>>;
  labels: Readonly<Record<string, string[]>>;
  kinds: Readonly<Record<string, ChannelKind>>;
  alerts: Readonly<Record<string, AlertLevel>>;
  derivedUnits?: Readonly<Record<string, string>>;
};

// Splits a buffer of one or more size-prefixed pages (a WebSocket message
// holds one; the demo, tests and log files hold several back to back).
// The telemetry format this Studio reads, live and in exports. An export is
// readable only by a Studio of the same format version; a match recorded
// before a format change stays readable through the nodes' event logs
// (log_dump), which are the complete record.
export const TELEMETRY_FORMAT = 'TLM3';

// Refuses an export of another telemetry format by name, before decoding
// fails on it with a less useful error.
export function checkExportFormat(bytes: Uint8Array) {
  if (bytes.length < 12) return;
  const found = String.fromCharCode(...bytes.subarray(8, 12));
  if (found !== TELEMETRY_FORMAT && /^TLM\d$/.test(found))
    throw Error(`telemetry export format ${found} is no longer supported; ` +
                `this Studio reads ${TELEMETRY_FORMAT}`);
}

export function splitPages(bytes: Uint8Array): Uint8Array[] {
  if (!bytes.length) throw Error('Empty message');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const pages: Uint8Array[] = [];
  for (let p = 0; p < bytes.length;) {
    if (p + 4 > bytes.length) throw Error('Truncated page');
    const size = view.getUint32(p, true) + 4;
    if (size < 16 || p + size > bytes.length) throw Error('Truncated page');
    pages.push(bytes.subarray(p, p + size));
    p += size;
  }
  return pages;
}

function sameDictionary(
    existing: Dictionary,
    names: string[],
    kindList: ChannelKind[],
    units: Record<string, string>,
    labels: Record<string, string[]>,
    alerts: Record<string, AlertLevel>): boolean {
  if (existing.names.length !== names.length) return false;
  for (let i = 0; i < names.length; i++) {
    const name = names[i];
    if (existing.names[i] !== name ||
        existing.kindList[i] !== kindList[i] ||
        existing.units[name] !== units[name] ||
        existing.alerts[name] !== alerts[name])
      return false;
    const a = existing.labels[name], b = labels[name];
    if ((a?.length ?? 0) !== (b?.length ?? 0)) return false;
    if (a && b) {
      for (let j = 0; j < a.length; j++) if (a[j] !== b[j]) return false;
    }
  }
  return true;
}

export type DecodedFrameMeta = {
  streamId: bigint;
  streamIdStr: string;
  sequenceId: bigint;
  timestampNs: bigint;
  dictionary: Dictionary;
  chassisX: number;
  chassisY: number;
  chassisZ: number;
  chassisRoll: number;
  chassisPitch: number;
  chassisYaw: number;
};

// Stateful v3 decoder (talOS/telemetry/README.md). Dictionary pages complete a
// dictionary; multi-page value updates stage into copies and commit atomically
// at their last page, a keyframe starting from every channel absent. The bridge
// sends the dictionary and a keyframe before any change-only update, so a value
// page with no dictionary or no keyframe before it is refused, and the caller
// counts it. Dictionaries are per stream: a new stream_id discards the old one.
export class TelemetryDecoder {
  private stream: string|null = null;
  private streamBig = 0n;
  private dictionary: Dictionary|null = null;
  private pending: {stream: string; id: number; pageCount: number;
                    count: number; pages: Frame[]}|null = null;
  private pendingValues: {
    stream: string;
    dictionaryId: number;
    sequenceId: bigint;
    timestampNs: bigint;
    keyframe: boolean;
    pageCount: number;
    nextPage: number;
  }|null = null;
  private rawBuf = new ArrayBuffer(0);
  private raw = new BigUint64Array(this.rawBuf);
  private rawF64 = new Float64Array(this.rawBuf);
  private rawU32 = new Uint32Array(this.rawBuf);
  private rawDv = new DataView(this.rawBuf);
  private present = new Uint8Array(0);
  private stagedBuf = new ArrayBuffer(0);
  private stagedU32 = new Uint32Array(this.stagedBuf);
  private stagedPresent = new Uint8Array(0);
  private hasValues = false;

  reset() {
    this.stream = null;
    this.streamBig = 0n;
    this.dictionary = null;
    this.pending = null;
    this.pendingValues = null;
    this.rawBuf = new ArrayBuffer(0);
    this.raw = new BigUint64Array(this.rawBuf);
    this.rawF64 = new Float64Array(this.rawBuf);
    this.rawU32 = new Uint32Array(this.rawBuf);
    this.rawDv = new DataView(this.rawBuf);
    this.present = new Uint8Array(0);
    this.stagedBuf = new ArrayBuffer(0);
    this.stagedU32 = new Uint32Array(this.stagedBuf);
    this.stagedPresent = new Uint8Array(0);
    this.hasValues = false;
  }

  // The dictionary snapshots currently decode against.
  currentDictionary(): Dictionary|null {
    return this.dictionary;
  }

  // Direct read-only typed views into the committed channel values for
  // zero-Snapshot columnar bulk decoders (studio/shared/columnar.ts).
  currentPresent(): Uint8Array { return this.present; }
  currentF64(): Float64Array { return this.rawF64; }
  currentU32(): Uint32Array { return this.rawU32; }
  currentRaw(): BigUint64Array { return this.raw; }
  currentRawDataView(): DataView { return this.rawDv; }

  // Whether an incomplete multi-page value update is currently staged.
  hasPendingValues(): boolean {
    return this.pendingValues !== null;
  }

  // Streams every completed frame in `bytes` to `onFrame` without allocating
  // per-frame Snapshot objects when the caller ingests directly into columns.
  decodeAllTo(bytes: Uint8Array,
              onFrame: (meta: DecodedFrameMeta, decoder: TelemetryDecoder) => void): void {
    if (!bytes.length) throw Error('Empty message');
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const meta: DecodedFrameMeta = {
      streamId: 0n,
      streamIdStr: '',
      sequenceId: 0n,
      timestampNs: 0n,
      dictionary: null as unknown as Dictionary,
      chassisX: 0,
      chassisY: 0,
      chassisZ: 0,
      chassisRoll: 0,
      chassisPitch: 0,
      chassisYaw: 0,
    };
    for (let p = 0; p < bytes.length;) {
      if (p + 4 > bytes.length) throw Error('Truncated page');
      const size = view.getUint32(p, true) + 4;
      if (size < 16 || p + size > bytes.length) throw Error('Truncated page');
      if (this.decodePageSlice(bytes, view, p, size, meta)) {
        onFrame(meta, this);
      }
      p += size;
    }
  }

  // Every snapshot the pages in `bytes` complete, in order.
  decodeAll(bytes: Uint8Array): Snapshot[] {
    const out: Snapshot[] = [];
    this.decodeAllTo(bytes, (meta, dec) => {
      out.push(dec.buildSnapshot(meta));
    });
    return out;
  }

  // The last snapshot the pages in `bytes` complete, or null.
  decode(bytes: Uint8Array): Snapshot|null {
    let last: Snapshot|null = null;
    this.decodeAllTo(bytes, (meta, dec) => {
      last = dec.buildSnapshot(meta);
    });
    return last;
  }

  private decodePageSlice(bytes: Uint8Array, view: DataView, base: number,
                          len: number, metaOut: DecodedFrameMeta): boolean {
    const fields = scratchRootFields;
    verifyFrameAt(bytes, view, base, len, fields);
    const streamBig = fields[0] ? view.getBigUint64(base + fields[0], true) : 0n;
    const streamId =
        this.stream !== null && streamBig === this.streamBig ?
            this.stream :
            streamBig.toString();
    const page = fields[5] ? view.getUint16(base + fields[5], true) : 0;
    const pageCount = fields[6] ? view.getUint16(base + fields[6], true) : 0;
    if (pageCount === 0 || page >= pageCount) throw Error('Invalid page');
    if (fields[13] !== 0) {
      const f = Frame.getSizePrefixedRootAsFrame(
          new ByteBuffer(bytes.subarray(base, base + len)));
      this.dictionaryPage(f, streamId, streamBig, page, pageCount);
      return false;
    }
    const dictionary = this.dictionary;
    const dictionaryId = fields[3] ? view.getUint32(base + fields[3], true) : 0;
    const channelCount = fields[7] ? view.getUint32(base + fields[7], true) : 0;
    if (!dictionary || streamId !== this.stream ||
        dictionaryId !== dictionary.id ||
        channelCount !== dictionary.names.length)
      throw Error('Value page before its dictionary');
    const keyframe = fields[8] ? view.getUint8(base + fields[8]) !== 0 : false;
    if (!keyframe && !this.hasValues) throw Error('Update before a keyframe');
    const sequenceId = fields[1] ? view.getBigUint64(base + fields[1], true) : 0n;
    const timestampNs = fields[2] ? view.getBigUint64(base + fields[2], true) : 0n;
    const pending = this.pendingValues;
    const matchesPending = page > 0 && pending !== null &&
        pending.stream === streamId &&
        pending.dictionaryId === dictionary.id &&
        pending.sequenceId === sequenceId &&
        pending.timestampNs === timestampNs &&
        pending.keyframe === keyframe &&
        pending.pageCount === pageCount &&
        pending.nextPage === page;
    if (page > 0 && !matchesPending) {
      this.pendingValues = null;
      throw Error('Value page out of order');
    }

    // Validate the whole page before it changes anything.
    const chPos = fields[9] ? base + fields[9] + view.getUint32(base + fields[9], true) : 0;
    const count = chPos ? view.getUint32(chPos, true) : 0;
    const chData = chPos + 4;
    const valPos = fields[10] ? base + fields[10] + view.getUint32(base + fields[10], true) : 0;
    const valCount = valPos ? view.getUint32(valPos, true) : 0;
    const valData = valPos + 4;
    const absPos = fields[11] ? base + fields[11] + view.getUint32(base + fields[11], true) : 0;
    const absCount = absPos ? view.getUint32(absPos, true) : 0;
    const absData = absPos + 4;
    const nChannels = dictionary.names.length;
    const kindList = dictionary.kindList;

    let cx = 0, cy = 0, cz = 0, croll = 0, cpitch = 0, cyaw = 0;
    try {
      const cp = base + fields[4];
      cx = finite(view.getFloat64(cp, true));
      cy = finite(view.getFloat64(cp + 8, true));
      cz = finite(view.getFloat64(cp + 16, true));
      croll = finite(view.getFloat64(cp + 24, true));
      cpitch = finite(view.getFloat64(cp + 32, true));
      cyaw = finite(view.getFloat64(cp + 40, true));
      if (valCount !== count) throw Error('Channels and values differ');
      for (let i = 0; i < count; i++) {
        const channel = view.getUint32(chData + i * 4, true);
        if (channel >= nChannels) throw Error('Unknown channel');
        // Any double is a reading, NaN and the infinities included.
        if (kindList[channel] === ChannelKind.Bool) {
          const lo = view.getUint32(valData + i * 8, true);
          const hi = view.getUint32(valData + i * 8 + 4, true);
          if (hi !== 0 || lo > 1) throw Error('Invalid bool');
        }
      }
      for (let i = 0; i < absCount; i++) {
        if (view.getUint32(absData + i * 4, true) >= nChannels)
          throw Error('Unknown channel');
      }
    } catch (e) {
      if (matchesPending) this.pendingValues = null;
      throw e;
    }

    if (pageCount === 1) {
      this.pendingValues = null;
      if (keyframe) {
        this.present.fill(0);
        this.hasValues = true;
      }
      const dstU32 = this.rawU32;
      const dstPresent = this.present;
      if (IS_LITTLE_ENDIAN) {
        for (let i = 0; i < count; i++) {
          const ch = view.getUint32(chData + i * 4, true);
          const vo = valData + i * 8;
          dstU32[ch * 2] = view.getUint32(vo, true);
          dstU32[ch * 2 + 1] = view.getUint32(vo + 4, true);
          dstPresent[ch] = 1;
        }
      } else {
        const dv = this.rawDv;
        for (let i = 0; i < count; i++) {
          const ch = view.getUint32(chData + i * 4, true);
          const vo = valData + i * 8;
          dv.setUint32(ch * 8, view.getUint32(vo, true), true);
          dv.setUint32(ch * 8 + 4, view.getUint32(vo + 4, true), true);
          dstPresent[ch] = 1;
        }
      }
      for (let i = 0; i < absCount; i++) {
        dstPresent[view.getUint32(absData + i * 4, true)] = 0;
      }
      metaOut.streamId = streamBig;
      metaOut.streamIdStr = streamId;
      metaOut.sequenceId = sequenceId;
      metaOut.timestampNs = timestampNs;
      metaOut.dictionary = dictionary;
      metaOut.chassisX = cx;
      metaOut.chassisY = cy;
      metaOut.chassisZ = cz;
      metaOut.chassisRoll = croll;
      metaOut.chassisPitch = cpitch;
      metaOut.chassisYaw = cyaw;
      return true;
    }

    // Multi-page update: stage into pre-allocated buffers and commit atomically
    // on the last page.
    let staged: NonNullable<TelemetryDecoder['pendingValues']>;
    if (page === 0) {
      if (keyframe) {
        this.stagedPresent.fill(0);
      } else {
        this.stagedU32.set(this.rawU32);
        this.stagedPresent.set(this.present);
      }
      staged = {
        stream: streamId,
        dictionaryId: dictionary.id,
        sequenceId,
        timestampNs,
        keyframe,
        pageCount,
        nextPage: 0,
      };
      this.pendingValues = staged;
    } else {
      staged = pending!;
    }
    const dstU32 = this.stagedU32;
    const dstPresent = this.stagedPresent;
    if (IS_LITTLE_ENDIAN) {
      for (let i = 0; i < count; i++) {
        const ch = view.getUint32(chData + i * 4, true);
        const vo = valData + i * 8;
        dstU32[ch * 2] = view.getUint32(vo, true);
        dstU32[ch * 2 + 1] = view.getUint32(vo + 4, true);
        dstPresent[ch] = 1;
      }
    } else {
      const dv = new DataView(this.stagedBuf);
      for (let i = 0; i < count; i++) {
        const ch = view.getUint32(chData + i * 4, true);
        const vo = valData + i * 8;
        dv.setUint32(ch * 8, view.getUint32(vo, true), true);
        dv.setUint32(ch * 8 + 4, view.getUint32(vo + 4, true), true);
        dstPresent[ch] = 1;
      }
    }
    for (let i = 0; i < absCount; i++) {
      dstPresent[view.getUint32(absData + i * 4, true)] = 0;
    }
    staged.nextPage = page + 1;
    if (staged.nextPage !== pageCount) return false;
    // Commit staged buffers atomically by swapping with active buffers.
    const prevBuf = this.rawBuf;
    const prevU32 = this.rawU32;
    const prevPresent = this.present;
    this.rawBuf = this.stagedBuf;
    this.raw = new BigUint64Array(this.rawBuf);
    this.rawF64 = new Float64Array(this.rawBuf);
    this.rawU32 = this.stagedU32;
    this.rawDv = new DataView(this.rawBuf);
    this.present = this.stagedPresent;
    this.stagedBuf = prevBuf;
    this.stagedU32 = prevU32;
    this.stagedPresent = prevPresent;
    this.hasValues = true;
    this.pendingValues = null;
    metaOut.streamId = streamBig;
    metaOut.streamIdStr = streamId;
    metaOut.sequenceId = sequenceId;
    metaOut.timestampNs = timestampNs;
    metaOut.dictionary = dictionary;
    metaOut.chassisX = cx;
    metaOut.chassisY = cy;
    metaOut.chassisZ = cz;
    metaOut.chassisRoll = croll;
    metaOut.chassisPitch = cpitch;
    metaOut.chassisYaw = cyaw;
    return true;
  }

  private dictionaryPage(f: Frame, streamId: string, streamBig: bigint,
                         page: number, pageCount: number) {
    if (f.channelsLength() || f.valuesLength() || f.absentLength())
      throw Error('Dictionary page with values');
    if (pageCount > MAX_DICTIONARY_PAGES) {
      this.pending = null;
      throw Error('Too many dictionary pages');
    }
    if (f.channelCount() > MAX_CHANNELS) {
      this.pending = null;
      throw Error('Too many channels');
    }
    if (pageCount > 1 && f.dictionaryLength() === 0) {
      this.pending = null;
      throw Error('Empty dictionary page');
    }
    const pending = this.pending;
    if (page === 0) {
      this.pending = {stream: streamId, id: f.dictionaryId(), pageCount,
                      count: f.channelCount(), pages: [f]};
    } else if (pending && pending.stream === streamId &&
               pending.id === f.dictionaryId() &&
               pending.pageCount === pageCount &&
               pending.count === f.channelCount() &&
               pending.pages.length === page) {
      pending.pages.push(f);
    } else {
      this.pending = null;
      throw Error('Dictionary page out of order');
    }
    const complete = this.pending!;
    if (complete.pages.length < complete.pageCount) return;
    this.pending = null;
    const names: string[] = [], kindList: ChannelKind[] = [];
    const units: Record<string, string> = Object.create(null),
          labels: Record<string, string[]> = Object.create(null),
          kinds: Record<string, ChannelKind> = Object.create(null),
          alerts: Record<string, AlertLevel> = Object.create(null);
    const seen = new Set<string>();
    for (const part of complete.pages) {
      if (part.firstChannel() !== names.length)
        throw Error('Dictionary pages do not join');
      for (let i = 0; i < part.dictionaryLength(); i++) {
        const info = part.dictionary(i)!;
        const name = info.name()!;
        if (!name.length) throw Error('Empty channel name');
        if (seen.has(name)) throw Error('Duplicate channel');
        // Studio owns this namespace; never silently overwrite a wire channel.
        if (name.startsWith('derived/'))
          throw Error('Reserved derived/ channel namespace');
        const kind = info.kind();
        if (!(kind in ChannelKind)) throw Error('Unknown channel kind');
        const alert = info.alert();
        if (!(alert in AlertLevel)) throw Error('Unknown alert level');
        seen.add(name);
        names.push(name);
        kindList.push(kind);
        kinds[name] = kind;
        units[name] = info.unit() ?? '';
        if (alert !== AlertLevel.None) alerts[name] = alert;
        if (info.labelsLength()) {
          const channelLabels: string[] = [];
          for (let j = 0; j < info.labelsLength(); j++)
            channelLabels.push(info.labels(j) as string);
          Object.freeze(channelLabels);
          labels[name] = channelLabels;
        }
      }
    }
    if (names.length !== complete.count) throw Error('Dictionary is incomplete');
    const same = this.dictionary !== null && this.stream === streamId &&
        this.dictionary.id === complete.id;
    if (same) {
      if (!sameDictionary(this.dictionary!, names, kindList, units, labels, alerts))
        throw Error('Conflicting dictionary for id');
      return;
    }
    this.stream = streamId;
    this.streamBig = streamBig;
    this.dictionary = {
      id: complete.id, names, kindList, units: Object.freeze(units),
      labels: Object.freeze(labels), kinds: Object.freeze(kinds),
      alerts: Object.freeze(alerts)
    };
    const byteLen = names.length * 8;
    this.rawBuf = new ArrayBuffer(byteLen);
    this.raw = new BigUint64Array(this.rawBuf);
    this.rawF64 = new Float64Array(this.rawBuf);
    this.rawU32 = new Uint32Array(this.rawBuf);
    this.rawDv = new DataView(this.rawBuf);
    this.present = new Uint8Array(names.length);
    this.stagedBuf = new ArrayBuffer(byteLen);
    this.stagedU32 = new Uint32Array(this.stagedBuf);
    this.stagedPresent = new Uint8Array(names.length);
    this.hasValues = false;
    this.pendingValues = null;
  }

  buildSnapshot(meta: DecodedFrameMeta): Snapshot {
    const dictionary = meta.dictionary;
    const channels: Record<string, number> = Object.create(null);
    const exact: Record<string, string> = Object.create(null);
    const names = dictionary.names;
    const kindList = dictionary.kindList;
    const present = this.present;
    const f64 = this.rawF64;
    const u32 = this.rawU32;
    const rawArr = this.raw;
    const dv = this.rawDv;
    for (let i = 0; i < names.length; i++) {
      // An absent channel has no reading this tick: omitted, so plots and
      // agents see absence, not a fake zero.
      if (!present[i]) continue;
      const name = names[i];
      switch (kindList[i]) {
        case ChannelKind.Double:
          channels[name] = IS_LITTLE_ENDIAN ? f64[i] : dv.getFloat64(i * 8, true);
          break;
        case ChannelKind.Int: {
          const lo = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
          const hi = IS_LITTLE_ENDIAN ? u32[i * 2 + 1] : dv.getUint32(i * 8 + 4, true);
          const sHi = hi | 0;
          if ((sHi >= 0 && sHi < 0x200000) ||
              (sHi < 0 && (sHi > -0x200000 || (sHi === -0x200000 && lo > 0)))) {
            const num = sHi * 4294967296 + lo;
            channels[name] = num;
            exact[name] = String(num);
          } else {
            const value = BigInt.asIntN(64, IS_LITTLE_ENDIAN ? rawArr[i] : dv.getBigUint64(i * 8, true));
            channels[name] = Number(value);
            exact[name] = value.toString();
          }
          break;
        }
        case ChannelKind.UInt: {
          const lo = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
          const hi = IS_LITTLE_ENDIAN ? u32[i * 2 + 1] : dv.getUint32(i * 8 + 4, true);
          if (hi < 0x200000) {
            const num = hi * 4294967296 + lo;
            channels[name] = num;
            exact[name] = String(num);
          } else {
            const raw = IS_LITTLE_ENDIAN ? rawArr[i] : dv.getBigUint64(i * 8, true);
            channels[name] = Number(raw);
            exact[name] = raw.toString();
          }
          break;
        }
        default:
          channels[name] = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
      }
    }
    const chassis: Pose = {
      x: meta.chassisX,
      y: meta.chassisY,
      z: meta.chassisZ,
      roll: meta.chassisRoll,
      pitch: meta.chassisPitch,
      yaw: meta.chassisYaw,
    };
    const snapshot: Snapshot = {
      stream_id: meta.streamIdStr,
      sequence_id: meta.sequenceId.toString(),
      timestamp_ns: meta.timestampNs.toString(),
      dictionary_id: dictionary.id,
      chassis,
      channels,
      exact,
      units: dictionary.units,
      labels: dictionary.labels,
      kinds: dictionary.kinds,
      alerts: dictionary.alerts
    };
    // Derive once, before history/UI/RPC consume the snapshot. Missing inputs
    // leave no reading (or unit) rather than inventing a zero-error sample.
    const truth = simTruthPose(snapshot);
    if (truth && poseValid(snapshot)) {
      const error = poseError(chassis, truth);
      channels['derived/pose_error_m'] = error.position_m;
      channels['derived/heading_error_deg'] = error.heading_deg;
      snapshot.units = dictionary.derivedUnits ??= Object.freeze(Object.assign(
          Object.create(null), dictionary.units,
          {'derived/pose_error_m': 'm', 'derived/heading_error_deg': 'deg'}));
    }
    markDictionaryChannels(channels);
    return snapshot;
  }
}

// The dictionary a snapshot was decoded against. The wire contract caches a
// dictionary by stream_id and dictionary_id (talOS/telemetry/README.md), so
// the pair names it.
export function dictionaryKey(frame: Pick<Snapshot, 'stream_id'|'dictionary_id'>):
    string {
  return `${frame.stream_id}:${frame.dictionary_id}`;
}

export type LazyLogBacking = {
  readonly timestamps: readonly string[];
  readonly timestampsBig: BigUint64Array;
  readonly latestSnapshot: Snapshot|null;
  readonly rawBytes: Uint8Array;
  readonly dropPrefix: number;
};

export class JitterBuffer {
  private pending = new Map<bigint, {
    frame: Snapshot;
    arrival: number
  }>();
  private last: bigint|null = null;
  stats = {skipped: 0, late: 0, invalid: 0};
  constructor(public delayMs = 10) {
    if (!Number.isFinite(delayMs) || delayMs < 0 || delayMs > 1000)
      throw Error('Invalid jitter delay');
  }
  push(frame: Snapshot, now: number) {
    const seq = BigInt(frame.sequence_id);
    // The bridge's heartbeat repeats the tick already held: not late.
    if (seq === this.last) return;
    if (this.last !== null && seq < this.last) {
      this.stats.late++;
      return;
    }
    if (this.pending.has(seq)) return;
    if (this.pending.size >= 4096) {
      this.stats.invalid++;
      return;
    }
    this.pending.set(seq, {frame, arrival: now});
  }
  // The frames waiting to be released.
  held(): Snapshot[] {
    return [...this.pending.values()].map(entry => entry.frame);
  }
  flush(now: number): Snapshot[] {
    const out: Snapshot[] = [];
    // Release an entire sequence prefix only after each candidate has aged.
    // A mature later packet expires the wait for missing earlier packets.
    const entries = [...this.pending].sort(([a], [b]) => a < b ? -1 : 1);
    let end = -1;
    for (let i = 0; i < entries.length; i++)
      if (now - entries[i][1].arrival >= this.delayMs) end = i;
    for (let i = 0; i <= end; i++) {
      const [seq, {frame}] = entries[i];
      this.pending.delete(seq);
      if (this.last !== null)
        this.stats.skipped += Number(seq - this.last - 1n);
      this.last = seq;
      out.push(frame);
    }
    return out;
  }
}

export class Timeline {
  private _frames: Snapshot[] = [];
  private backing: LazyLogBacking|null = null;
  lastArrivalMs = 0;
  constructor(public capacity = 30000) {
    if (!Number.isInteger(capacity) || capacity < 1)
      throw Error('Invalid capacity');
  }
  static fromLazyBacking(backing: LazyLogBacking, capacity = 30000): Timeline {
    const timeline = new Timeline(capacity);
    timeline.backing = backing;
    return timeline;
  }
  lazyBacking(): LazyLogBacking|null {
    return this.backing;
  }
  get frames(): Snapshot[] {
    if (this.backing !== null) this.materialize();
    return this._frames;
  }
  set frames(value: Snapshot[]) {
    this.backing = null;
    this._frames = value;
  }
  get length(): number {
    return this.backing !== null ? this.backing.timestamps.length : this._frames.length;
  }
  clear() {
    this.backing = null;
    this._frames = [];
    this.lastArrivalMs = 0;
  }
  latest(): Snapshot|null {
    if (this.backing !== null) return this.backing.latestSnapshot;
    return this._frames.at(-1) ?? null;
  }
  append(frame: Snapshot, nowMs = Date.now()): boolean {
    if (this.backing !== null) this.materialize();
    const last = this._frames.at(-1);
    // A new stream (a restarted producer) continues the timeline only if its
    // clock does; its sequence restarts, so sequence order holds per stream.
    if (last &&
        (BigInt(frame.timestamp_ns) <= BigInt(last.timestamp_ns) ||
         (frame.stream_id === last.stream_id &&
          BigInt(frame.sequence_id) <= BigInt(last.sequence_id))))
      return false;
    this._frames.push(frame);
    this.lastArrivalMs = nowMs;
    if (this._frames.length > this.capacity)
      this._frames.splice(0, this._frames.length - this.capacity);
    return true;
  }
  // Timestamp of the newest frame at or before `t`, without materializing
  // per-frame Snapshot objects on a lazy-backed replay timeline.
  timestampAt(t: bigint): string|null {
    if (this.backing !== null) {
      const ts = this.backing.timestampsBig;
      let lo = 0, hi = ts.length;
      while (lo < hi) {
        const mid = (lo + hi) >>> 1;
        if (ts[mid] <= t) lo = mid + 1;
        else hi = mid;
      }
      return lo > 0 ? this.backing.timestamps[lo - 1] : null;
    }
    return this.at(t)?.timestamp_ns ?? null;
  }
  at(t: bigint): Snapshot|null {
    if (this.backing !== null) {
      const ts = this.backing.timestampsBig;
      let lo = 0, hi = ts.length;
      while (lo < hi) {
        const mid = (lo + hi) >>> 1;
        if (ts[mid] <= t) lo = mid + 1;
        else hi = mid;
      }
      const idx = lo - 1;
      if (idx < 0) return null;
      if (idx === ts.length - 1) return this.backing.latestSnapshot;
      this.materialize();
      return this._frames[idx] ?? null;
    }
    let lo = 0, hi = this._frames.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (BigInt(this._frames[mid].timestamp_ns) <= t)
        lo = mid + 1;
      else
        hi = mid;
    }
    return this._frames[lo - 1] ?? null;
  }
  exact(t: bigint): Snapshot|null {
    const f = this.at(t);
    return f && BigInt(f.timestamp_ns) === t ? f : null;
  }
  bounds() {
    if (this.backing !== null) {
      const n = this.backing.timestamps.length;
      return n ? {
        start: this.backing.timestamps[0],
        end: this.backing.timestamps[n - 1]
      } : null;
    }
    return this._frames.length ? {
      start: this._frames[0].timestamp_ns,
      end: this._frames.at(-1)!.timestamp_ns
    } :
                                null;
  }
  private materialize() {
    const backing = this.backing;
    if (!backing) return;
    this.backing = null;
    const decoder = new TelemetryDecoder();
    const out: Snapshot[] = [];
    let seen = 0;
    decoder.decodeAllTo(backing.rawBytes, (meta, dec) => {
      if (seen++ < backing.dropPrefix) return;
      out.push(dec.buildSnapshot(meta));
    });
    this._frames = out;
  }
}

export class Coordinator {
  mode: Mode = 'LIVE_STREAMING';
  cursor = 0n;
  constructor(public timeline = new Timeline()) {}
  private clampCursor() {
    const b = this.timeline.bounds();
    if (!b) return;
    const first = BigInt(b.start);
    const last = BigInt(b.end);
    if (this.cursor < first) this.cursor = first;
    if (this.mode === 'REPLAY_PLAYING' && this.cursor > last)
      this.cursor = last;
  }
  snapshot() {
    this.clampCursor();
    return this.timeline.at(this.cursor);
  }
  cursorTimestamp(): string|null {
    this.clampCursor();
    return this.timeline.timestampAt(this.cursor);
  }
  seek(t: bigint) {
    const b = this.timeline.bounds();
    if (!b) return;
    this.mode = 'PAUSED';
    this.cursor = t < BigInt(b.start) ? BigInt(b.start) :
        t > BigInt(b.end)             ? BigInt(b.end) :
                                        t;
  }
  step(dt: bigint) {
    this.seek(this.cursor + dt);
  }
  tick(dt: bigint) {
    const b = this.timeline.bounds();
    if (!b) return;
    const first = BigInt(b.start);
    const last = BigInt(b.end);
    if (this.cursor < first) this.cursor = first;
    if (this.mode === 'REPLAY_PLAYING' && this.cursor > last)
      this.cursor = last;
    if (this.mode === 'LIVE_STREAMING')
      this.cursor = BigInt(b.end);
    else if (this.mode === 'REPLAY_PLAYING') {
      this.cursor += dt;
      if (this.cursor >= BigInt(b.end)) {
        this.cursor = BigInt(b.end);
        this.mode = 'PAUSED';
      }
    }
  }
}
