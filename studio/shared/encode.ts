import {Builder} from 'flatbuffers';

import {AlertLevel} from '../src/generated/talos/telemetry/alert-level';
import {ChannelInfo} from '../src/generated/talos/telemetry/channel-info';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {Frame} from '../src/generated/talos/telemetry/frame';
import {Pose} from '../src/generated/talos/telemetry/pose';

// TLM3 page encoding shared across Studio SPAs: the demo stream and log export
// (talOS/telemetry/README.md). The robot and the bridge encode with
// talOS/telemetry/frames.h; these pages decode the same way.

export {AlertLevel, ChannelKind};

export type ChannelSpec = {
  name: string; unit: string; labels?: string[]; kind?: ChannelKind;
  alert?: AlertLevel
};
export type PageHeader = {
  streamId: bigint; sequenceId: bigint; timestampNs: bigint;
  dictionaryId: number; channelCount: number
};
export type WirePose = {
  x: number; y: number; z: number; roll: number; pitch: number; yaw: number
};

const scratchBuf = new ArrayBuffer(8);
const scratch = new DataView(scratchBuf);
const sharedValueBuilder = new Builder(1280);

export function rawFromDouble(value: number): bigint {
  scratch.setFloat64(0, value, true);
  return scratch.getBigUint64(0, true);
}
export function doubleFromRaw(raw: bigint): number {
  scratch.setBigUint64(0, raw, true);
  return scratch.getFloat64(0, true);
}
export function rawWordsFromDouble(value: number, out: Uint32Array, index: number): void {
  scratch.setFloat64(0, value, true);
  out[index * 2] = scratch.getUint32(0, true);
  out[index * 2 + 1] = scratch.getUint32(4, true);
}

// The producer's dictionary id: FNV-1a 32 over names, units, kinds, alert
// levels and labels with the same separators (talOS/telemetry/frames.h,
// DictionaryId).
export function dictionaryId(channels: ChannelSpec[]): number {
  let hash = 2166136261;
  const byte = (b: number) => {
    hash = Math.imul(hash ^ b, 16777619) >>> 0;
  };
  const text = (s: string) => {
    for (const b of new TextEncoder().encode(s)) byte(b);
  };
  for (const channel of channels) {
    text(channel.name);
    byte(0);
    text(channel.unit);
    byte(0);
    byte(channel.kind ?? ChannelKind.Double);
    byte(0);
    byte(channel.alert ?? AlertLevel.None);
    byte(0);
    for (const label of channel.labels ?? []) {
      text(label);
      byte(0);
    }
    byte(0xff);
  }
  return hash;
}

// Upper bound on one entry's bytes in a dictionary page (frames.h,
// DictionaryEntryBytes), so pages stay under the 16384-byte slot.
const entryBytes = (c: ChannelSpec) => 64 + c.name.length * 3 +
    c.unit.length * 3 +
    (c.labels ?? []).reduce((n, label) => n + 12 + label.length * 3, 0);
const DICTIONARY_PAGE_ROOM_BYTES = 16000;

export function encodeDictionaryPages(header: PageHeader,
                                      channels: ChannelSpec[]): Uint8Array[] {
  const groups: {first: number; entries: ChannelSpec[]}[] = [];
  let bytes = Infinity;
  channels.forEach((channel, i) => {
    const size = entryBytes(channel);
    if (bytes + size > DICTIONARY_PAGE_ROOM_BYTES) {
      groups.push({first: i, entries: []});
      bytes = 0;
    }
    groups.at(-1)!.entries.push(channel);
    bytes += size;
  });
  if (!groups.length) groups.push({first: 0, entries: []});
  return groups.map(({first, entries}, page) => {
    const b = new Builder(1024);
    const offsets = entries.map(channel => {
      // Strings and vectors first: nothing may be built while a table is open.
      const name = b.createString(channel.name);
      const unit = channel.unit ? b.createString(channel.unit) : 0;
      const labels = channel.labels?.length ?
          ChannelInfo.createLabelsVector(
              b, channel.labels.map(label => b.createString(label))) :
          0;
      return ChannelInfo.createChannelInfo(
          b, name, unit, labels, channel.kind ?? ChannelKind.Double,
          channel.alert ?? AlertLevel.None);
    });
    const dictionary = Frame.createDictionaryVector(b, offsets);
    Frame.startFrame(b);
    Frame.addStreamId(b, header.streamId);
    Frame.addSequenceId(b, header.sequenceId);
    Frame.addTimestampNs(b, header.timestampNs);
    Frame.addDictionaryId(b, header.dictionaryId);
    Frame.addPage(b, page);
    Frame.addPageCount(b, groups.length);
    Frame.addChannelCount(b, header.channelCount);
    Frame.addFirstChannel(b, first);
    Frame.addDictionary(b, dictionary);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    return b.asUint8Array().slice();
  });
}

// Bytes a value page may spend on samples (12 B each) and absent channels
// (4 B each): the 1200-byte page cap less an upper bound on everything else,
// the same bound talOS/telemetry/wire.h sizes the producer's pages with.
const MAX_VALUE_PAGE_BYTES = 1200;
const VALUE_PAGE_OVERHEAD_BOUND_BYTES = 200;
const PAGE_ROOM_BYTES = MAX_VALUE_PAGE_BYTES - VALUE_PAGE_OVERHEAD_BOUND_BYTES;

const MAX_SAMPLES_PER_PAGE = Math.floor(PAGE_ROOM_BYTES / 12);

// One update as value pages: `samples` are [channel, raw] pairs; on a
// keyframe every channel not carried is absent, otherwise `absent` lists the
// channels that lost their sample. Pages fill with samples first, then
// absent channels, as the producer's do (frames.h EncodeValuePages), so no
// page outgrows the cap.
export function encodeValuePages(header: PageHeader, chassis: WirePose,
                                 keyframe: boolean,
                                 samples: [number, bigint][],
                                 absent: number[] = []): Uint8Array[] {
  const sampleCount = samples.length;
  const absentCount = absent.length;
  const spans: [number, number, number, number][] = [];
  let sample = 0, gone = 0;
  do {
    const carried = Math.min(sampleCount - sample, MAX_SAMPLES_PER_PAGE);
    const left = PAGE_ROOM_BYTES - carried * 12;
    const dropped = Math.min(absentCount - gone, Math.floor(left / 4));
    spans.push([sample, carried, gone, dropped]);
    sample += carried;
    gone += dropped;
  } while (sample < sampleCount || gone < absentCount);

  const pageCount = spans.length;
  const pages: Uint8Array[] = new Array(pageCount);
  const b = sharedValueBuilder;
  for (let page = 0; page < pageCount; page++) {
    const [sStart, carried, gStart, dropped] = spans[page];
    b.clear();
    let channels = 0;
    let values = 0;
    if (carried > 0) {
      Frame.startChannelsVector(b, carried);
      for (let i = sStart + carried - 1; i >= sStart; i--) {
        b.addInt32(samples[i][0]);
      }
      channels = b.endVector();
      Frame.startValuesVector(b, carried);
      for (let i = sStart + carried - 1; i >= sStart; i--) {
        b.addInt64(samples[i][1]);
      }
      values = b.endVector();
    }
    let absentVector = 0;
    if (dropped > 0) {
      Frame.startAbsentVector(b, dropped);
      for (let i = gStart + dropped - 1; i >= gStart; i--) {
        b.addInt32(absent[i]);
      }
      absentVector = b.endVector();
    }
    Frame.startFrame(b);
    Frame.addStreamId(b, header.streamId);
    Frame.addSequenceId(b, header.sequenceId);
    Frame.addTimestampNs(b, header.timestampNs);
    Frame.addDictionaryId(b, header.dictionaryId);
    Frame.addChassis(b, Pose.createPose(b, chassis.x, chassis.y, chassis.z,
                                        chassis.roll, chassis.pitch,
                                        chassis.yaw));
    Frame.addPage(b, page);
    Frame.addPageCount(b, pageCount);
    Frame.addChannelCount(b, header.channelCount);
    Frame.addKeyframe(b, keyframe);
    if (channels) Frame.addChannels(b, channels);
    if (values) Frame.addValues(b, values);
    if (absentVector) Frame.addAbsent(b, absentVector);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    pages[page] = b.asUint8Array().slice();
  }
  return pages;
}

// Allocation-free typed-array encoder used by bulk TLM3 export: `valuesWords`
// holds interleaved little-endian [lo, hi] uint32 words for each sample index.
// `emitPage` receives a borrowed view into the shared FlatBuffer builder and
// must copy the bytes before returning.
export function encodeValuePagesRaw(
    header: PageHeader, chassis: WirePose, keyframe: boolean,
    channelIds: Uint32Array, valuesWords: Uint32Array, sampleCount: number,
    absentIds: Uint32Array, absentCount: number,
    emitPage: (page: Uint8Array) => void): void {
  const spans: [number, number, number, number][] = [];
  let sample = 0, gone = 0;
  do {
    const carried = Math.min(sampleCount - sample, MAX_SAMPLES_PER_PAGE);
    const left = PAGE_ROOM_BYTES - carried * 12;
    const dropped = Math.min(absentCount - gone, Math.floor(left / 4));
    spans.push([sample, carried, gone, dropped]);
    sample += carried;
    gone += dropped;
  } while (sample < sampleCount || gone < absentCount);

  const pageCount = spans.length;
  const b = sharedValueBuilder;
  for (let page = 0; page < pageCount; page++) {
    const [sStart, carried, gStart, dropped] = spans[page];
    b.clear();
    let channels = 0;
    let values = 0;
    if (carried > 0) {
      Frame.startChannelsVector(b, carried);
      for (let i = sStart + carried - 1; i >= sStart; i--) {
        b.addInt32(channelIds[i]);
      }
      channels = b.endVector();
      Frame.startValuesVector(b, carried);
      for (let i = sStart + carried - 1; i >= sStart; i--) {
        b.addInt32(valuesWords[i * 2 + 1]);
        b.addInt32(valuesWords[i * 2]);
      }
      values = b.endVector();
    }
    let absentVector = 0;
    if (dropped > 0) {
      Frame.startAbsentVector(b, dropped);
      for (let i = gStart + dropped - 1; i >= gStart; i--) {
        b.addInt32(absentIds[i]);
      }
      absentVector = b.endVector();
    }
    Frame.startFrame(b);
    Frame.addStreamId(b, header.streamId);
    Frame.addSequenceId(b, header.sequenceId);
    Frame.addTimestampNs(b, header.timestampNs);
    Frame.addDictionaryId(b, header.dictionaryId);
    Frame.addChassis(b, Pose.createPose(b, chassis.x, chassis.y, chassis.z,
                                        chassis.roll, chassis.pitch,
                                        chassis.yaw));
    Frame.addPage(b, page);
    Frame.addPageCount(b, pageCount);
    Frame.addChannelCount(b, header.channelCount);
    Frame.addKeyframe(b, keyframe);
    if (channels) Frame.addChannels(b, channels);
    if (values) Frame.addValues(b, values);
    if (absentVector) Frame.addAbsent(b, absentVector);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    emitPage(b.asUint8Array());
  }
}

export function concatPages(pages: Uint8Array[]): Uint8Array {
  let total = 0;
  for (let i = 0; i < pages.length; i++) total += pages[i].length;
  const out = new Uint8Array(total);
  let p = 0;
  for (let i = 0; i < pages.length; i++) {
    const page = pages[i];
    out.set(page, p);
    p += page.length;
  }
  return out;
}
