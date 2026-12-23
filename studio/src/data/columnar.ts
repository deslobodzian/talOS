// Direct zero-Snapshot columnar bulk decoder for TLM3 replay logs.
//
// Streams a `.tlog` byte buffer through `TelemetryDecoder.decodeAllTo` straight
// into contiguous typed-array slabs (`valuesSlab`, `presenceSlab`) plus
// pre-computed events, alert latch, and mode bands, so the worker can transfer
// the entire replay history to the main thread's `TelemetryStore` in O(1)
// without allocating or structured-cloning tens of thousands of per-frame
// Snapshot objects.

import {
  type DecodedFrameMeta,
  type Dictionary,
  type LazyLogBacking,
  markDictionaryChannels,
  type Pose,
  poseError,
  type Snapshot,
  TelemetryDecoder,
} from '../core';
import type {AlertLevel} from '../generated/talos/telemetry/alert-level';
import {ChannelKind} from '../generated/talos/telemetry/channel-kind';

import {type AlertLatch, AlertTracker} from './alerts';
import {DS_MODE_CHANNELS} from './detectors';
import {EventEngine} from './events';
import {driverStationMode} from './robot';
import type {
  ChannelInfo,
  DriverStationMode,
  ModeBand,
  RobotEvent,
} from './types';

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;
const INITIAL_CAPACITY_MIN = 256;
const INITIAL_CAPACITY_DEFAULT = 2048;
const NS_PER_S = 1e9;
const DS = 'hw/state/driver_station/';
const POSE_VALID_CHANNEL = 'pose/valid';
const SIM_POSE_X_CHANNEL = 'sim/state/pose/x_m';
const SIM_POSE_Y_CHANNEL = 'sim/state/pose/y_m';
const SIM_POSE_YAW_CHANNEL = 'sim/state/pose/yaw_rad';
const DERIVED_POSE_ERROR_CHANNEL = 'derived/pose_error_m';
const DERIVED_HEADING_ERROR_CHANNEL = 'derived/heading_error_deg';

export type ColumnarDictionaryEntry = {
  key: string;
  frames: number;
  infos: ChannelInfo[];
  kinds?: Readonly<Record<string, ChannelKind>>;
  alerts?: Readonly<Record<string, AlertLevel>>;
};

export type ColumnarExactEntry = {
  name: string;
  slots: number[];
  values: string[];
};

export type ColumnarImportBatch = {
  count: number;
  origin_ns: string|null;
  times: Float64Array;
  timestamps: string[];
  streamIds: string[];
  sequenceIds: string[];
  dictionaryIds: Float64Array;
  dictionaryKeys: string[];
  streamStarts: Uint8Array;
  chassisX: Float64Array;
  chassisY: Float64Array;
  chassisZ: Float64Array;
  chassisRoll: Float64Array;
  chassisPitch: Float64Array;
  chassisYaw: Float64Array;
  columnNames: string[];
  // Packed row-by-channel slabs: column `c` occupies `[c * count, (c + 1) * count)`.
  valuesSlab: Float64Array;
  presenceSlab: Uint8Array;
  exacts: ColumnarExactEntry[];
  dictionaries: ColumnarDictionaryEntry[];
  events: RobotEvent[];
  bands: ModeBand[];
  bandMode: DriverStationMode|null;
  alertLatch: AlertLatch;
};

export type DecodedColumnarLog = {
  batch: ColumnarImportBatch;
  transfer: Transferable[];
  backing: LazyLogBacking;
  dictionaries: Map<string, Dictionary>;
  alertLatch: AlertLatch;
};

type ColumnBuilder = {
  name: string;
  values: Float64Array;
  present: Uint8Array;
  exact: Map<number, string>|null;
};

type DictSideEntry = {
  name: string;
  idx: number;
  kind: ChannelKind;
  presenceOnly: boolean;
};

type DictDecodePlan = {
  key: string;
  dict: Dictionary;
  frames: number;
  hasDerived: boolean;
  cols: (ColumnBuilder|null)[];
  idxPoseValid: number;
  idxSimX: number;
  idxSimY: number;
  idxSimYaw: number;
  sideEntries: DictSideEntry[];
};

function readChannelNumber(
    idx: number, kind: ChannelKind, f64: Float64Array, u32: Uint32Array,
    rawArr: BigUint64Array, dv: DataView): number {
  switch (kind) {
    case ChannelKind.Double:
      return IS_LITTLE_ENDIAN ? f64[idx] : dv.getFloat64(idx * 8, true);
    case ChannelKind.Int: {
      const lo = IS_LITTLE_ENDIAN ? u32[idx * 2] : dv.getUint32(idx * 8, true);
      const hi = IS_LITTLE_ENDIAN ? u32[idx * 2 + 1] : dv.getUint32(idx * 8 + 4, true);
      const sHi = hi | 0;
      if ((sHi >= 0 && sHi < 0x200000) ||
          (sHi < 0 && (sHi > -0x200000 || (sHi === -0x200000 && lo > 0)))) {
        return sHi * 4294967296 + lo;
      }
      return Number(BigInt.asIntN(
          64, IS_LITTLE_ENDIAN ? rawArr[idx] : dv.getBigUint64(idx * 8, true)));
    }
    case ChannelKind.UInt: {
      const lo = IS_LITTLE_ENDIAN ? u32[idx * 2] : dv.getUint32(idx * 8, true);
      const hi = IS_LITTLE_ENDIAN ? u32[idx * 2 + 1] : dv.getUint32(idx * 8 + 4, true);
      if (hi < 0x200000) return hi * 4294967296 + lo;
      return Number(IS_LITTLE_ENDIAN ? rawArr[idx] : dv.getBigUint64(idx * 8, true));
    }
    default:
      return IS_LITTLE_ENDIAN ? u32[idx * 2] : dv.getUint32(idx * 8, true);
  }
}

function growFloat64(
    src: Float64Array, nextCap: number, fillNaN: boolean): Float64Array<ArrayBuffer> {
  const dst = new Float64Array(nextCap);
  if (fillNaN) dst.fill(NaN, src.length);
  dst.set(src, 0);
  return dst;
}

function growUint8(src: Uint8Array, nextCap: number): Uint8Array<ArrayBuffer> {
  const dst = new Uint8Array(nextCap);
  dst.set(src, 0);
  return dst;
}

function growBigUint64(src: BigUint64Array, nextCap: number): BigUint64Array<ArrayBuffer> {
  const dst = new BigUint64Array(nextCap);
  dst.set(src, 0);
  return dst;
}

function trimBandsToStart(bands: ModeBand[], oldestStr: string): ModeBand[] {
  const bound = BigInt(oldestStr);
  let i = 0;
  while (i < bands.length && BigInt(bands[i].end_ns) < bound) i++;
  if (i > 0) bands = bands.slice(i);
  if (bands.length > 0 && BigInt(bands[0].start_ns) < bound) {
    bands[0] = {...bands[0], start_ns: oldestStr};
  }
  return bands;
}

// Decodes a complete TLM3 log directly into transferable columnar slabs and a
// lazy worker Timeline backing. Throws on any wire violation or non-monotonic
// timestamp/sequence (matching `TelemetryDecoder` + `Timeline.append`).
export function decodeColumnarLog(
    rawBytes: Uint8Array, capacity: number): DecodedColumnarLog {
  if (!Number.isInteger(capacity) || capacity < 1) {
    throw Error('Invalid capacity');
  }
  let bufCap = Math.min(capacity, Math.max(INITIAL_CAPACITY_MIN, INITIAL_CAPACITY_DEFAULT));
  let timestampsBig = new BigUint64Array(bufCap);
  const timestamps = new Array<string>(bufCap);
  const streamIds = new Array<string>(bufCap);
  const sequenceIds = new Array<string>(bufCap);
  let dictionaryIds = new Float64Array(bufCap);
  const dictionaryKeys = new Array<string>(bufCap);
  let streamStarts = new Uint8Array(bufCap);
  let chassisX = new Float64Array(bufCap);
  let chassisY = new Float64Array(bufCap);
  let chassisZ = new Float64Array(bufCap);
  let chassisRoll = new Float64Array(bufCap);
  let chassisPitch = new Float64Array(bufCap);
  let chassisYaw = new Float64Array(bufCap);

  const columnsByName = new Map<string, ColumnBuilder>();
  const allColumns: ColumnBuilder[] = [];
  const dictPlans = new Map<string, DictDecodePlan>();
  const retainedDictionaries = new Map<string, Dictionary>();

  const eventEngine = new EventEngine();
  const alertTracker = new AlertTracker();
  let bands: ModeBand[] = [];
  let bandMode: DriverStationMode|null = null;

  const ensureColumn = (name: string): ColumnBuilder => {
    let col = columnsByName.get(name);
    if (col === undefined) {
      col = {
        name,
        values: new Float64Array(bufCap).fill(NaN),
        present: new Uint8Array(bufCap),
        exact: null,
      };
      columnsByName.set(name, col);
      allColumns.push(col);
    }
    return col;
  };

  const growAll = (nextCap: number) => {
    timestampsBig = growBigUint64(timestampsBig, nextCap);
    timestamps.length = nextCap;
    streamIds.length = nextCap;
    sequenceIds.length = nextCap;
    dictionaryIds = growFloat64(dictionaryIds, nextCap, false);
    dictionaryKeys.length = nextCap;
    streamStarts = growUint8(streamStarts, nextCap);
    chassisX = growFloat64(chassisX, nextCap, false);
    chassisY = growFloat64(chassisY, nextCap, false);
    chassisZ = growFloat64(chassisZ, nextCap, false);
    chassisRoll = growFloat64(chassisRoll, nextCap, false);
    chassisPitch = growFloat64(chassisPitch, nextCap, false);
    chassisYaw = growFloat64(chassisYaw, nextCap, false);
    for (let i = 0; i < allColumns.length; i++) {
      const col = allColumns[i];
      col.values = growFloat64(col.values, nextCap, true);
      col.present = growUint8(col.present, nextCap);
    }
    bufCap = nextCap;
  };

  const getOrCreatePlan = (streamIdStr: string, dict: Dictionary): DictDecodePlan => {
    const key = `${streamIdStr}:${dict.id}`;
    let plan = dictPlans.get(key);
    if (plan !== undefined) return plan;
    const names = dict.names;
    const kindList = dict.kindList;
    const nameToIdx = new Map<string, number>();
    for (let i = 0; i < names.length; i++) nameToIdx.set(names[i], i);

    const sideValueSet = new Set<string>();
    const sidePresenceSet = new Set<string>();
    const watched = eventEngine.watchedChannelsFor(dict.units, dict.labels);
    const watchedPresence = eventEngine.watchedPresenceChannelsFor(dict.units);
    if (watched !== null) {
      for (let i = 0; i < watched.length; i++) sideValueSet.add(watched[i]);
      if (watchedPresence !== null) {
        for (let i = 0; i < watchedPresence.length; i++) {
          sidePresenceSet.add(watchedPresence[i]);
        }
      }
    } else {
      for (let i = 0; i < names.length; i++) sideValueSet.add(names[i]);
    }
    for (let i = 0; i < DS_MODE_CHANNELS.length; i++) {
      sideValueSet.add(DS_MODE_CHANNELS[i]);
    }
    sideValueSet.add(DS + 'match_number');
    sideValueSet.add(DS + 'match_type');
    for (const alertName in dict.alerts) {
      if (Object.hasOwn(dict.alerts, alertName)) sideValueSet.add(alertName);
    }

    const sideEntries: DictSideEntry[] = [];
    for (const name of sideValueSet) {
      const idx = nameToIdx.get(name);
      if (idx !== undefined) {
        sideEntries.push({name, idx, kind: kindList[idx], presenceOnly: false});
      }
    }
    for (const name of sidePresenceSet) {
      if (sideValueSet.has(name)) continue;
      const idx = nameToIdx.get(name);
      if (idx !== undefined) {
        sideEntries.push({name, idx, kind: kindList[idx], presenceOnly: true});
      }
    }

    const cols = new Array<ColumnBuilder|null>(names.length).fill(null);
    for (let i = 0; i < names.length; i++) {
      cols[i] = columnsByName.get(names[i]) ?? null;
    }

    plan = {
      key,
      dict,
      frames: 0,
      hasDerived: false,
      cols,
      idxPoseValid: nameToIdx.get(POSE_VALID_CHANNEL) ?? -1,
      idxSimX: nameToIdx.get(SIM_POSE_X_CHANNEL) ?? -1,
      idxSimY: nameToIdx.get(SIM_POSE_Y_CHANNEL) ?? -1,
      idxSimYaw: nameToIdx.get(SIM_POSE_YAW_CHANNEL) ?? -1,
      sideEntries,
    };
    dictPlans.set(key, plan);
    return plan;
  };

  let derivedPoseErrCol: ColumnBuilder|null = null;
  let derivedHeadingErrCol: ColumnBuilder|null = null;

  let totalFrames = 0;
  let head = 0;
  let count = 0;
  let lastTs = 0n;
  let lastSeq = 0n;
  let lastStream = '';
  let lastMeta: DecodedFrameMeta|null = null;

  const makeScratchSnap = (): Snapshot => ({
    stream_id: '',
    sequence_id: '',
    timestamp_ns: '',
    dictionary_id: 0,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: Object.create(null),
    units: Object.create(null),
    labels: Object.create(null),
  });
  const scratchViews = [makeScratchSnap(), makeScratchSnap()];
  let scratchParity = 0;
  let cachedPlan: DictDecodePlan|null = null;
  let prevSideLo = new Uint32Array(0);
  let prevSideHi = new Uint32Array(0);
  let prevSidePresent = new Uint8Array(0);
  let sideInitialized = false;

  const decoder = new TelemetryDecoder();
  decoder.decodeAllTo(rawBytes, (meta, dec) => {
    if (totalFrames > 0) {
      if (meta.timestampNs <= lastTs ||
          (meta.streamIdStr === lastStream && meta.sequenceId <= lastSeq)) {
        throw Error('Log sequence/timestamps must strictly increase');
      }
    }
    const streamStart = totalFrames > 0 && meta.streamIdStr !== lastStream;
    lastTs = meta.timestampNs;
    lastSeq = meta.sequenceId;
    lastStream = meta.streamIdStr;
    lastMeta = {
      streamId: meta.streamId,
      streamIdStr: meta.streamIdStr,
      sequenceId: meta.sequenceId,
      timestampNs: meta.timestampNs,
      dictionary: meta.dictionary,
      chassisX: meta.chassisX,
      chassisY: meta.chassisY,
      chassisZ: meta.chassisZ,
      chassisRoll: meta.chassisRoll,
      chassisPitch: meta.chassisPitch,
      chassisYaw: meta.chassisYaw,
    };

    if (count === bufCap && bufCap < capacity) {
      growAll(Math.min(capacity, bufCap * 2));
    }

    let slot: number;
    if (count < bufCap) {
      slot = count;
      count++;
    } else {
      // Ring wrap: evict oldest slot and clear reused cells across columns.
      slot = head;
      head = (head + 1) % bufCap;
      const evictedKey = dictionaryKeys[slot];
      const evictedPlan = dictPlans.get(evictedKey);
      if (evictedPlan !== undefined) evictedPlan.frames--;
      for (let c = 0; c < allColumns.length; c++) {
        const col = allColumns[c];
        col.values[slot] = NaN;
        col.present[slot] = 0;
        col.exact?.delete(slot);
      }
    }
    totalFrames++;

    const dict = meta.dictionary;
    const samePlan = cachedPlan !== null && cachedPlan.dict === dict &&
        cachedPlan.key === `${meta.streamIdStr}:${dict.id}`;
    const plan = samePlan ?
        cachedPlan! :
        (cachedPlan = getOrCreatePlan(meta.streamIdStr, dict));
    if (!samePlan) {
      const sLen = plan.sideEntries.length;
      prevSideLo = new Uint32Array(sLen);
      prevSideHi = new Uint32Array(sLen);
      prevSidePresent = new Uint8Array(sLen);
      sideInitialized = false;
    }
    plan.frames++;

    const tsStr = meta.timestampNs.toString();
    const seqStr = meta.sequenceId.toString();
    timestampsBig[slot] = meta.timestampNs;
    timestamps[slot] = tsStr;
    streamIds[slot] = meta.streamIdStr;
    sequenceIds[slot] = seqStr;
    dictionaryIds[slot] = dict.id;
    dictionaryKeys[slot] = plan.key;
    streamStarts[slot] = streamStart ? 1 : 0;
    chassisX[slot] = meta.chassisX;
    chassisY[slot] = meta.chassisY;
    chassisZ[slot] = meta.chassisZ;
    chassisRoll[slot] = meta.chassisRoll;
    chassisPitch[slot] = meta.chassisPitch;
    chassisYaw[slot] = meta.chassisYaw;

    const names = dict.names;
    const kindList = dict.kindList;
    const present = dec.currentPresent();
    const f64 = dec.currentF64();
    const u32 = dec.currentU32();
    const rawArr = dec.currentRaw();
    const dv = dec.currentRawDataView();
    const cols = plan.cols;

    for (let i = 0; i < names.length; i++) {
      if (!present[i]) continue;
      let col = cols[i];
      if (col === null) {
        col = ensureColumn(names[i]);
        cols[i] = col;
      }
      col.present[slot] = 1;
      const kind = kindList[i];
      if (kind === ChannelKind.Double) {
        col.values[slot] = IS_LITTLE_ENDIAN ? f64[i] : dv.getFloat64(i * 8, true);
      } else if (kind === ChannelKind.Int) {
        const lo = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
        const hi = IS_LITTLE_ENDIAN ? u32[i * 2 + 1] : dv.getUint32(i * 8 + 4, true);
        const sHi = hi | 0;
        if ((sHi >= 0 && sHi < 0x200000) ||
            (sHi < 0 && (sHi > -0x200000 || (sHi === -0x200000 && lo > 0)))) {
          col.values[slot] = sHi * 4294967296 + lo;
        } else {
          const big = BigInt.asIntN(
              64, IS_LITTLE_ENDIAN ? rawArr[i] : dv.getBigUint64(i * 8, true));
          const num = Number(big);
          const exactStr = big.toString();
          col.values[slot] = num;
          if (exactStr !== String(num)) {
            if (col.exact === null) col.exact = new Map();
            col.exact.set(slot, exactStr);
          }
        }
      } else if (kind === ChannelKind.UInt) {
        const lo = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
        const hi = IS_LITTLE_ENDIAN ? u32[i * 2 + 1] : dv.getUint32(i * 8 + 4, true);
        if (hi < 0x200000) {
          col.values[slot] = hi * 4294967296 + lo;
        } else {
          const big = IS_LITTLE_ENDIAN ? rawArr[i] : dv.getBigUint64(i * 8, true);
          const num = Number(big);
          const exactStr = big.toString();
          col.values[slot] = num;
          if (exactStr !== String(num)) {
            if (col.exact === null) col.exact = new Map();
            col.exact.set(slot, exactStr);
          }
        }
      } else {
        col.values[slot] = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
      }
    }

    // Derived pose/heading error channels, matching TelemetryDecoder.buildSnapshot.
    if (plan.idxSimX >= 0 && plan.idxSimY >= 0 && plan.idxSimYaw >= 0 &&
        present[plan.idxSimX] && present[plan.idxSimY] && present[plan.idxSimYaw]) {
      const validOk = plan.idxPoseValid < 0 || !present[plan.idxPoseValid] ||
          readChannelNumber(plan.idxPoseValid, kindList[plan.idxPoseValid],
                            f64, u32, rawArr, dv) === 1;
      if (validOk) {
        const tx = readChannelNumber(plan.idxSimX, kindList[plan.idxSimX],
                                     f64, u32, rawArr, dv);
        const ty = readChannelNumber(plan.idxSimY, kindList[plan.idxSimY],
                                     f64, u32, rawArr, dv);
        const tyaw = readChannelNumber(plan.idxSimYaw, kindList[plan.idxSimYaw],
                                       f64, u32, rawArr, dv);
        if (Number.isFinite(tx) && Number.isFinite(ty) && Number.isFinite(tyaw)) {
          const err = poseError(
              {x: meta.chassisX, y: meta.chassisY, yaw: meta.chassisYaw},
              {x: tx, y: ty, yaw: tyaw});
          if (derivedPoseErrCol === null) {
            derivedPoseErrCol = ensureColumn(DERIVED_POSE_ERROR_CHANNEL);
            derivedHeadingErrCol = ensureColumn(DERIVED_HEADING_ERROR_CHANNEL);
          }
          derivedPoseErrCol.values[slot] = err.position_m;
          derivedPoseErrCol.present[slot] = 1;
          derivedHeadingErrCol!.values[slot] = err.heading_deg;
          derivedHeadingErrCol!.present[slot] = 1;
          plan.hasDerived = true;
        }
      }
    }

    // Check whether any watched detector, alert, or DS mode channel changed
    // raw bits or presence since the previous frame. Steady frames skip
    // per-frame side-channel object construction unless a counter run is open.
    const side = plan.sideEntries;
    const sLen = side.length;
    let sideChanged = !sideInitialized || streamStart || !samePlan;
    if (IS_LITTLE_ENDIAN) {
      for (let i = 0; i < sLen; i++) {
        const entry = side[i];
        const idx = entry.idx;
        const pr = present[idx];
        if (entry.presenceOnly) {
          if (pr !== prevSidePresent[i]) {
            sideChanged = true;
            prevSidePresent[i] = pr;
          }
          continue;
        }
        const lo = pr ? u32[idx * 2] : 0;
        const hi = pr ? u32[idx * 2 + 1] : 0;
        if (pr !== prevSidePresent[i] || lo !== prevSideLo[i] || hi !== prevSideHi[i]) {
          sideChanged = true;
          prevSidePresent[i] = pr;
          prevSideLo[i] = lo;
          prevSideHi[i] = hi;
        }
      }
    } else {
      for (let i = 0; i < sLen; i++) {
        const entry = side[i];
        const idx = entry.idx;
        const pr = present[idx];
        if (entry.presenceOnly) {
          if (pr !== prevSidePresent[i]) {
            sideChanged = true;
            prevSidePresent[i] = pr;
          }
          continue;
        }
        const lo = pr ? dv.getUint32(idx * 8, true) : 0;
        const hi = pr ? dv.getUint32(idx * 8 + 4, true) : 0;
        if (pr !== prevSidePresent[i] || lo !== prevSideLo[i] || hi !== prevSideHi[i]) {
          sideChanged = true;
          prevSidePresent[i] = pr;
          prevSideLo[i] = lo;
          prevSideHi[i] = hi;
        }
      }
    }
    sideInitialized = true;

    if (sideChanged || eventEngine.hasActiveRuns()) {
      const view = scratchViews[scratchParity];
      scratchParity ^= 1;
      view.stream_id = meta.streamIdStr;
      view.sequence_id = seqStr;
      view.timestamp_ns = tsStr;
      view.dictionary_id = dict.id;
      const chObj: Pose = view.chassis;
      chObj.x = meta.chassisX;
      chObj.y = meta.chassisY;
      chObj.z = meta.chassisZ;
      chObj.roll = meta.chassisRoll;
      chObj.pitch = meta.chassisPitch;
      chObj.yaw = meta.chassisYaw;
      const sideChannels: Record<string, number> = Object.create(null);
      for (let i = 0; i < sLen; i++) {
        const entry = side[i];
        if (!present[entry.idx]) continue;
        sideChannels[entry.name] =
            readChannelNumber(entry.idx, entry.kind, f64, u32, rawArr, dv);
      }
      markDictionaryChannels(sideChannels);
      view.channels = sideChannels;
      view.units = dict.units;
      view.labels = dict.labels;
      view.kinds = dict.kinds;
      view.alerts = dict.alerts;

      eventEngine.pushFrame(view);
      if (sideChanged) {
        alertTracker.push(view);
        const mode = driverStationMode(view);
        if (streamStart) bandMode = null;
        if (mode === bandMode) {
          if (mode !== null && bands.length > 0) {
            bands[bands.length - 1].end_ns = tsStr;
          }
        } else {
          if (mode !== null) bands.push({start_ns: tsStr, end_ns: tsStr, mode});
          bandMode = mode;
        }
      } else if (bandMode !== null && bands.length > 0) {
        bands[bands.length - 1].end_ns = tsStr;
      }
    } else if (bandMode !== null && bands.length > 0) {
      bands[bands.length - 1].end_ns = tsStr;
    }
  });

  const latestSnapshot = lastMeta !== null ? decoder.buildSnapshot(lastMeta) : null;
  const dropPrefix = totalFrames - count;

  // Unwrap ring (if overflowed) and pack columns into two contiguous slabs so
  // Worker -> Main transfer moves only a handful of ArrayBuffers in O(1).
  const outTimestampsBig = new BigUint64Array(count);
  const outTimestamps = new Array<string>(count);
  const outStreamIds = new Array<string>(count);
  const outSequenceIds = new Array<string>(count);
  const outDictIds = new Float64Array(count);
  const outDictKeys = new Array<string>(count);
  const outStreamStarts = new Uint8Array(count);
  const outTimes = new Float64Array(count);
  const outChassisX = new Float64Array(count);
  const outChassisY = new Float64Array(count);
  const outChassisZ = new Float64Array(count);
  const outChassisRoll = new Float64Array(count);
  const outChassisPitch = new Float64Array(count);
  const outChassisYaw = new Float64Array(count);

  const originBig = count > 0 ? timestampsBig[head] : 0n;
  const origin_ns = count > 0 ? timestamps[head] : null;

  if (count > 0) {
    if (head === 0) {
      outTimestampsBig.set(timestampsBig.subarray(0, count), 0);
      outDictIds.set(dictionaryIds.subarray(0, count), 0);
      outStreamStarts.set(streamStarts.subarray(0, count), 0);
      outChassisX.set(chassisX.subarray(0, count), 0);
      outChassisY.set(chassisY.subarray(0, count), 0);
      outChassisZ.set(chassisZ.subarray(0, count), 0);
      outChassisRoll.set(chassisRoll.subarray(0, count), 0);
      outChassisPitch.set(chassisPitch.subarray(0, count), 0);
      outChassisYaw.set(chassisYaw.subarray(0, count), 0);
      for (let i = 0; i < count; i++) {
        outTimestamps[i] = timestamps[i];
        outStreamIds[i] = streamIds[i];
        outSequenceIds[i] = sequenceIds[i];
        outDictKeys[i] = dictionaryKeys[i];
        outTimes[i] = Number(outTimestampsBig[i] - originBig) / NS_PER_S;
      }
    } else {
      const tailLen = bufCap - head;
      outTimestampsBig.set(timestampsBig.subarray(head, bufCap), 0);
      outTimestampsBig.set(timestampsBig.subarray(0, head), tailLen);
      outDictIds.set(dictionaryIds.subarray(head, bufCap), 0);
      outDictIds.set(dictionaryIds.subarray(0, head), tailLen);
      outStreamStarts.set(streamStarts.subarray(head, bufCap), 0);
      outStreamStarts.set(streamStarts.subarray(0, head), tailLen);
      outChassisX.set(chassisX.subarray(head, bufCap), 0);
      outChassisX.set(chassisX.subarray(0, head), tailLen);
      outChassisY.set(chassisY.subarray(head, bufCap), 0);
      outChassisY.set(chassisY.subarray(0, head), tailLen);
      outChassisZ.set(chassisZ.subarray(head, bufCap), 0);
      outChassisZ.set(chassisZ.subarray(0, head), tailLen);
      outChassisRoll.set(chassisRoll.subarray(head, bufCap), 0);
      outChassisRoll.set(chassisRoll.subarray(0, head), tailLen);
      outChassisPitch.set(chassisPitch.subarray(head, bufCap), 0);
      outChassisPitch.set(chassisPitch.subarray(0, head), tailLen);
      outChassisYaw.set(chassisYaw.subarray(head, bufCap), 0);
      outChassisYaw.set(chassisYaw.subarray(0, head), tailLen);
      for (let i = 0; i < count; i++) {
        const p = (head + i) % bufCap;
        outTimestamps[i] = timestamps[p];
        outStreamIds[i] = streamIds[p];
        outSequenceIds[i] = sequenceIds[p];
        outDictKeys[i] = dictionaryKeys[p];
        outTimes[i] = Number(outTimestampsBig[i] - originBig) / NS_PER_S;
      }
      // First retained frame cannot mark a producer restart from an evicted frame.
      outStreamStarts[0] = 0;
    }
  }

  // Only retain columns belonging to dictionaries that still have retained frames.
  const activeChannelNames = new Set<string>();
  const outDictionaries: ColumnarDictionaryEntry[] = [];
  for (const plan of dictPlans.values()) {
    if (plan.frames <= 0) continue;
    retainedDictionaries.set(plan.key, plan.dict);
    const dict = plan.dict;
    const infos: ChannelInfo[] = [];
    for (let i = 0; i < dict.names.length; i++) {
      const name = dict.names[i];
      const alert = dict.alerts[name];
      const kind = dict.kinds?.[name];
      infos.push({
        name,
        unit: dict.units[name] ?? '',
        labels: dict.labels[name] ?? [],
        ...(alert ? {alert} : {}),
        ...(kind !== undefined ? {kind} : {}),
      });
      activeChannelNames.add(name);
    }
    if (plan.hasDerived) {
      infos.push({name: DERIVED_POSE_ERROR_CHANNEL, unit: 'm', labels: []});
      infos.push({name: DERIVED_HEADING_ERROR_CHANNEL, unit: 'deg', labels: []});
      activeChannelNames.add(DERIVED_POSE_ERROR_CHANNEL);
      activeChannelNames.add(DERIVED_HEADING_ERROR_CHANNEL);
    }
    outDictionaries.push({
      key: plan.key,
      frames: plan.frames,
      infos,
      kinds: dict.kinds,
      alerts: dict.alerts,
    });
  }

  const keptColumns = allColumns.filter(col => activeChannelNames.has(col.name));
  const numCols = keptColumns.length;
  const columnNames = new Array<string>(numCols);
  const valuesSlab = new Float64Array(numCols * count);
  const presenceSlab = new Uint8Array(numCols * count);
  const exacts: ColumnarExactEntry[] = [];

  for (let c = 0; c < numCols; c++) {
    const col = keptColumns[c];
    columnNames[c] = col.name;
    const dstOffset = c * count;
    if (count > 0) {
      if (head === 0) {
        valuesSlab.set(col.values.subarray(0, count), dstOffset);
        presenceSlab.set(col.present.subarray(0, count), dstOffset);
      } else {
        const tailLen = bufCap - head;
        valuesSlab.set(col.values.subarray(head, bufCap), dstOffset);
        valuesSlab.set(col.values.subarray(0, head), dstOffset + tailLen);
        presenceSlab.set(col.present.subarray(head, bufCap), dstOffset);
        presenceSlab.set(col.present.subarray(0, head), dstOffset + tailLen);
      }
    }
    if (col.exact !== null && col.exact.size > 0) {
      const slots: number[] = [];
      const values: string[] = [];
      for (const [physSlot, exactStr] of col.exact) {
        const logicalSlot = head === 0 ? physSlot : (physSlot - head + bufCap) % bufCap;
        slots.push(logicalSlot);
        values.push(exactStr);
      }
      exacts.push({name: col.name, slots, values});
    }
  }

  if (dropPrefix > 0 && origin_ns !== null) {
    eventEngine.trim(origin_ns);
    bands = trimBandsToStart(bands, origin_ns);
  }

  const alertLatch = alertTracker.latch();
  const batch: ColumnarImportBatch = {
    count,
    origin_ns,
    times: outTimes,
    timestamps: outTimestamps,
    streamIds: outStreamIds,
    sequenceIds: outSequenceIds,
    dictionaryIds: outDictIds,
    dictionaryKeys: outDictKeys,
    streamStarts: outStreamStarts,
    chassisX: outChassisX,
    chassisY: outChassisY,
    chassisZ: outChassisZ,
    chassisRoll: outChassisRoll,
    chassisPitch: outChassisPitch,
    chassisYaw: outChassisYaw,
    columnNames,
    valuesSlab,
    presenceSlab,
    exacts,
    dictionaries: outDictionaries,
    events: eventEngine.events,
    bands,
    bandMode,
    alertLatch,
  };

  const transfer: Transferable[] = [
    outTimes.buffer,
    outDictIds.buffer,
    outStreamStarts.buffer,
    outChassisX.buffer,
    outChassisY.buffer,
    outChassisZ.buffer,
    outChassisRoll.buffer,
    outChassisPitch.buffer,
    outChassisYaw.buffer,
    valuesSlab.buffer,
    presenceSlab.buffer,
  ];

  // Keep a separate timestamp copy in `backing` so transferring `batch` never
  // detaches or aliases worker state.
  const backing: LazyLogBacking = {
    timestamps: outTimestamps.slice(),
    timestampsBig: outTimestampsBig,
    latestSnapshot,
    rawBytes,
    dropPrefix,
  };

  return {
    batch,
    transfer,
    backing,
    dictionaries: retainedDictionaries,
    alertLatch,
  };
}
