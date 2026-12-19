// TLM3 delta log export: writes the first frame of each dictionary as a
// keyframe and subsequent frames on the same dictionary as delta updates
// carrying only changed or newly-absent channels, preserving every bit (exact
// 64-bit integers, NaN, -0.0, and absence).

import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';

import {
  type Dictionary,
  dictionaryKey,
  type Snapshot,
  TelemetryDecoder,
} from './core';
import {
  type ChannelSpec,
  encodeDictionaryPages,
  encodeValuePagesRaw,
  rawWordsFromDouble,
  type WirePose,
} from './encode';

const IS_LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;
const INITIAL_BUFFER_BYTES = 65536;
const scratchExportWord = new Uint32Array(2);
const scratchBigView = new DataView(new ArrayBuffer(8));

class ByteWriter {
  private buf: Uint8Array;
  private len = 0;

  constructor(initialBytes = INITIAL_BUFFER_BYTES) {
    this.buf = new Uint8Array(initialBytes);
  }

  append(bytes: Uint8Array): void {
    const needed = this.len + bytes.length;
    if (needed > this.buf.length) {
      let nextCap = this.buf.length * 2;
      while (nextCap < needed) nextCap *= 2;
      const next = new Uint8Array(nextCap);
      next.set(this.buf.subarray(0, this.len), 0);
      this.buf = next;
    }
    this.buf.set(bytes, this.len);
    this.len = needed;
  }

  finish(): Uint8Array {
    return this.buf.slice(0, this.len);
  }
}

function encodeChannelWord(kind: ChannelKind, value: number,
                           exact: string|undefined, out: Uint32Array): void {
  if (kind === ChannelKind.Double) {
    rawWordsFromDouble(value, out, 0);
    return;
  }
  if (kind === ChannelKind.Bool && exact === undefined &&
      (value === 0 || value === 1)) {
    out[0] = value;
    out[1] = 0;
    return;
  }
  if (exact === undefined || exact.length <= 15) {
    const num = exact !== undefined ? Number(exact) : value;
    if (Number.isSafeInteger(num)) {
      if (kind === ChannelKind.Int || num >= 0) {
        out[0] = num >>> 0;
        out[1] = Math.floor(num / 4294967296) >>> 0;
        return;
      }
    }
  }
  const big = kind === ChannelKind.Int ?
      BigInt.asUintN(64, BigInt(exact ?? value)) :
      BigInt(exact ?? value);
  scratchBigView.setBigUint64(0, big, true);
  out[0] = scratchBigView.getUint32(0, true);
  out[1] = scratchBigView.getUint32(4, true);
}

function dictionaryChannelSpecs(dict: Dictionary): ChannelSpec[] {
  return dict.names.map((name, i) => ({
    name,
    unit: dict.units[name],
    labels: dict.labels[name],
    kind: dict.kindList[i],
    alert: dict.alerts[name],
  }));
}

function emitSnapshotsDelta(
    frames: readonly Snapshot[],
    dictionaries: ReadonlyMap<string, Dictionary>,
    emitPage: (page: Uint8Array) => void): void {
  let current: Dictionary|null = null;
  let currentKey = '';
  let prevBuf = new ArrayBuffer(0);
  let prevWords = new Uint32Array(prevBuf);
  let prevF64 = new Float64Array(prevBuf);
  let prevPresent = new Uint8Array(0);
  let sampleIds = new Uint32Array(0);
  let sampleWords = new Uint32Array(0);
  let absentIds = new Uint32Array(0);

  for (let fi = 0; fi < frames.length; fi++) {
    const f = frames[fi];
    const key = dictionaryKey(f);
    let isKeyframe = false;
    const streamId = BigInt(f.stream_id);
    const sequenceId = BigInt(f.sequence_id);
    const timestampNs = BigInt(f.timestamp_ns);
    if (current === null || key !== currentKey) {
      const next = dictionaries.get(key);
      if (!next) throw Error(`No dictionary for stream ${f.stream_id}`);
      current = next;
      currentKey = key;
      isKeyframe = true;
      const n = current.names.length;
      prevBuf = new ArrayBuffer(n * 8);
      prevWords = new Uint32Array(prevBuf);
      prevF64 = new Float64Array(prevBuf);
      prevPresent = new Uint8Array(n);
      sampleIds = new Uint32Array(n);
      sampleWords = new Uint32Array(n * 2);
      absentIds = new Uint32Array(n);
      const header = {
        streamId,
        sequenceId,
        timestampNs,
        dictionaryId: current.id,
        channelCount: n,
      };
      for (const page of encodeDictionaryPages(header, dictionaryChannelSpecs(current))) {
        emitPage(page);
      }
    }
    const dictionary = current;
    const names = dictionary.names;
    const kindList = dictionary.kindList;
    const n = names.length;
    const chMap = f.channels;
    const exactMap = f.exact;
    let sampleCount = 0;
    let absentCount = 0;
    for (let i = 0; i < n; i++) {
      const name = names[i];
      const value = chMap[name];
      if (value === undefined) {
        if (!isKeyframe && prevPresent[i] === 1) {
          absentIds[absentCount++] = i;
          prevPresent[i] = 0;
        }
        continue;
      }
      const kind = kindList[i];
      if (!isKeyframe && prevPresent[i] === 1 && kind === ChannelKind.Double &&
          IS_LITTLE_ENDIAN && value === prevF64[i] &&
          (value !== 0 || Object.is(value, prevF64[i]))) {
        continue;
      }
      encodeChannelWord(kind, value, exactMap?.[name], scratchExportWord);
      const lo = scratchExportWord[0];
      const hi = scratchExportWord[1];
      if (isKeyframe || prevPresent[i] === 0 ||
          prevWords[i * 2] !== lo || prevWords[i * 2 + 1] !== hi) {
        sampleIds[sampleCount] = i;
        sampleWords[sampleCount * 2] = lo;
        sampleWords[sampleCount * 2 + 1] = hi;
        sampleCount++;
        prevPresent[i] = 1;
        prevWords[i * 2] = lo;
        prevWords[i * 2 + 1] = hi;
      }
    }
    const header = {
      streamId,
      sequenceId,
      timestampNs,
      dictionaryId: dictionary.id,
      channelCount: n,
    };
    encodeValuePagesRaw(header, f.chassis, isKeyframe, sampleIds, sampleWords,
                        sampleCount, absentIds, absentCount, emitPage);
  }
}

// A timeline as a TLM3 log: the first snapshot after each dictionary change is
// a keyframe and subsequent snapshots on the same dictionary are delta updates.
// `dictionaries` is keyed by `dictionaryKey`. Derived channels are Studio's own
// and are derived again on import.
export function exportPages(frames: Snapshot[],
                            dictionaries: ReadonlyMap<string, Dictionary>):
    Uint8Array[] {
  const pages: Uint8Array[] = [];
  emitSnapshotsDelta(frames, dictionaries, page => pages.push(page.slice()));
  return pages;
}

// Single-buffer variant of `exportPages` for worker downloads, avoiding
// tens of thousands of intermediate per-page Uint8Array allocations.
export function exportLogBuffer(
    frames: readonly Snapshot[],
    dictionaries: ReadonlyMap<string, Dictionary>): Uint8Array {
  const writer = new ByteWriter();
  emitSnapshotsDelta(frames, dictionaries, page => writer.append(page));
  return writer.finish();
}

// Streams an existing TLM3 log directly into a compact delta-encoded TLM3
// buffer (skipping `dropPrefix` evicted leading frames) without allocating
// per-frame Snapshot objects.
export function exportRawLogBuffer(rawBytes: Uint8Array,
                                   dropPrefix = 0): Uint8Array {
  const writer = new ByteWriter();
  const decoder = new TelemetryDecoder();
  let seen = 0;
  let current: Dictionary|null = null;
  let currentStream = '';
  let prevWords = new Uint32Array(0);
  let prevPresent = new Uint8Array(0);
  let sampleIds = new Uint32Array(0);
  let sampleWords = new Uint32Array(0);
  let absentIds = new Uint32Array(0);
  const chassis: WirePose = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

  decoder.decodeAllTo(rawBytes, (meta, dec) => {
    if (seen++ < dropPrefix) return;
    const dict = meta.dictionary;
    const n = dict.names.length;
    let isKeyframe = false;
    if (current !== dict || currentStream !== meta.streamIdStr) {
      current = dict;
      currentStream = meta.streamIdStr;
      isKeyframe = true;
      prevWords = new Uint32Array(n * 2);
      prevPresent = new Uint8Array(n);
      sampleIds = new Uint32Array(n);
      sampleWords = new Uint32Array(n * 2);
      absentIds = new Uint32Array(n);
      const header = {
        streamId: meta.streamId,
        sequenceId: meta.sequenceId,
        timestampNs: meta.timestampNs,
        dictionaryId: dict.id,
        channelCount: n,
      };
      for (const page of encodeDictionaryPages(header, dictionaryChannelSpecs(dict))) {
        writer.append(page);
      }
    }
    const present = dec.currentPresent();
    const u32 = dec.currentU32();
    const dv = dec.currentRawDataView();
    let sampleCount = 0;
    let absentCount = 0;
    for (let i = 0; i < n; i++) {
      if (!present[i]) {
        if (!isKeyframe && prevPresent[i] === 1) {
          absentIds[absentCount++] = i;
          prevPresent[i] = 0;
        }
        continue;
      }
      const lo = IS_LITTLE_ENDIAN ? u32[i * 2] : dv.getUint32(i * 8, true);
      const hi = IS_LITTLE_ENDIAN ? u32[i * 2 + 1] : dv.getUint32(i * 8 + 4, true);
      if (isKeyframe || prevPresent[i] === 0 ||
          prevWords[i * 2] !== lo || prevWords[i * 2 + 1] !== hi) {
        sampleIds[sampleCount] = i;
        sampleWords[sampleCount * 2] = lo;
        sampleWords[sampleCount * 2 + 1] = hi;
        sampleCount++;
        prevPresent[i] = 1;
        prevWords[i * 2] = lo;
        prevWords[i * 2 + 1] = hi;
      }
    }
    chassis.x = meta.chassisX;
    chassis.y = meta.chassisY;
    chassis.z = meta.chassisZ;
    chassis.roll = meta.chassisRoll;
    chassis.pitch = meta.chassisPitch;
    chassis.yaw = meta.chassisYaw;
    const header = {
      streamId: meta.streamId,
      sequenceId: meta.sequenceId,
      timestampNs: meta.timestampNs,
      dictionaryId: dict.id,
      channelCount: n,
    };
    encodeValuePagesRaw(header, chassis, isKeyframe, sampleIds, sampleWords,
                        sampleCount, absentIds, absentCount,
                        page => writer.append(page));
  });
  return writer.finish();
}
