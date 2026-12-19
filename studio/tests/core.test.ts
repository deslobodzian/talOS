import assert from 'node:assert/strict';
import {test} from 'node:test';

import {Builder, ByteBuffer} from 'flatbuffers';

import {
  channelDisplay,
  Coordinator,
  type Dictionary,
  dictionaryKey,
  exportLogBuffer,
  exportPages,
  exportRawLogBuffer,
  JitterBuffer,
  MAX_CHANNELS,
  MAX_DICTIONARY_PAGES,
  MAX_DICTIONARY_STRING_BYTES,
  MAX_ENUM_LABELS,
  MAX_FRAME_BYTES,
  poseError,
  simTruthPose,
  splitPages,
  TelemetryDecoder,
  Timeline,
} from '../src/core';
import {demoPacket, demoSystemGraph} from '../src/demo';
import {AlertLevel, ChannelKind, concatPages, encodeDictionaryPages, encodeValuePages, rawFromDouble} from '../src/encode';
import {parseChannels} from '../src/data/review';
import {TelemetryStore} from '../src/data/store';
import {ChannelInfo} from '../src/generated/talos/telemetry/channel-info';
import {Frame} from '../src/generated/talos/telemetry/frame';
import {Pose} from '../src/generated/talos/telemetry/pose';
import {createFrameDetectors, SYSTEM_DETECTORS} from '../src/data/detectors';
import {parseSystemGraph} from '../src/system';

const frame = (i: number) => {
  const decoder = new TelemetryDecoder();
  decoder.decode(demoPacket(0n));
  return decoder.decode(demoPacket(BigInt(i)))!;
};

const DEMO_CHANNEL_COUNT = 22;

// One keyframe value page for `dictionaryId` (a number is a double sample,
// NaN and the infinities included; null is absent; a bigint is an integer
// channel's raw sample), preceded by a
// dictionary page when `options.dictionary` names its channels. Options also
// support one label vector every dictionary entry shares, per-channel kinds,
// and chassis headings for decoder-level tests.
function valueFrame(sequence: bigint, dictionaryId: number,
                    values: (number|bigint|null)[], streamId = 42n,
                    options: {dictionary?: string[]; labels?: string[];
                              kinds?: ChannelKind[]; yaw?: number;
                              missingChassis?: boolean} = {}): Uint8Array {
  const count = options.dictionary?.length ??
      (dictionaryId === 1 ? DEMO_CHANNEL_COUNT : values.length);
  const b = new Builder(256);
  const header = (frameBuilder: Builder) => {
    Frame.addStreamId(frameBuilder, streamId);
    Frame.addSequenceId(frameBuilder, sequence);
    Frame.addTimestampNs(frameBuilder, 1000000000n + sequence * 20000000n);
    Frame.addDictionaryId(frameBuilder, dictionaryId);
    Frame.addPageCount(frameBuilder, 1);
    Frame.addChannelCount(frameBuilder, count);
  };
  const pages: Uint8Array[] = [];
  if (options.dictionary) {
    const labels = options.labels &&
        ChannelInfo.createLabelsVector(
            b, options.labels.map(label => b.createString(label)));
    const dictionary = Frame.createDictionaryVector(
        b, options.dictionary.map((name, i) => {
          const text = b.createString(name);
          ChannelInfo.startChannelInfo(b);
          ChannelInfo.addName(b, text);
          if (labels !== undefined) ChannelInfo.addLabels(b, labels);
          ChannelInfo.addKind(b, options.kinds?.[i] ?? ChannelKind.Double);
          return ChannelInfo.endChannelInfo(b);
        }));
    Frame.startFrame(b);
    header(b);
    Frame.addDictionary(b, dictionary);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    pages.push(b.asUint8Array().slice());
    b.clear();
  }
  const carried = values.flatMap((value, i): [number, bigint][] =>
      typeof value === 'bigint' ? [[i, value]] :
      value === null            ? [] :
                                  [[i, rawFromDouble(value)]]);
  const channels = Frame.createChannelsVector(b, carried.map(([i]) => i));
  const raws = Frame.createValuesVector(b, carried.map(([, raw]) => raw));
  Frame.startFrame(b);
  header(b);
  Frame.addKeyframe(b, true);
  Frame.addChannels(b, channels);
  Frame.addValues(b, raws);
  if (!options.missingChassis)
    Frame.addChassis(
        b, Pose.createPose(b, 1, 2, 0, 0, 0, options.yaw ?? 0));
  Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
  pages.push(b.asUint8Array().slice());
  const out = new Uint8Array(pages.reduce((n, page) => n + page.length, 0));
  let p = 0;
  for (const page of pages) {
    out.set(page, p);
    p += page.length;
  }
  return out;
}

test(
    'size-prefixed generated FlatBuffer roundtrip preserves uint64 timestamps',
    () => {
      const decoder = new TelemetryDecoder();
      assert.ok(decoder.decode(demoPacket(0n)));
      const f = decoder.decode(valueFrame(
          9007199254740993n, 1,
          [1.75, 0, 12, 2, 0, 0, 0, 1n]))!;
      assert.equal(f.sequence_id, '9007199254740993');
      assert.equal(f.stream_id, '42');
      assert.equal(f.dictionary_id, 1);
      assert.equal(
          f.timestamp_ns,
          BigInt.asUintN(64, 1000000000n + 9007199254740993n * 20000000n)
              .toString());
      assert.equal(f.channels.velocity, 1.75);
      assert.equal(f.units.velocity, 'm/s');
      assert.deepEqual(f.labels.mode, ['disabled', 'teleop', 'auto']);
      assert.equal(channelDisplay(f, 'mode'), 'teleop');
    });
// No channel cap: an update spread over several pages is one snapshot, at
// its last page, carrying every channel; integers keep every digit.
test('a paged update decodes to one snapshot with exact integers', () => {
  const channels = Array.from({length: 200}, (_, i) => ({
    name: `test/state/channel_${i}`, unit: '',
    kind: i === 0 ? ChannelKind.UInt : i === 1 ? ChannelKind.Int :
                                         ChannelKind.Double
  }));
  const header = {streamId: 7n, sequenceId: 5n, timestampNs: 9n,
                  dictionaryId: 3, channelCount: channels.length};
  const samples: [number, bigint][] = channels.map((_, i) => [
    i, i === 0 ? 2n ** 64n - 1n :
       i === 1 ? BigInt.asUintN(64, -(2n ** 63n)) :
                 rawFromDouble(i + .5)
  ]);
  const pages = encodeValuePages(
      header, {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}, true, samples);
  assert.ok(pages.length >= 3);
  const decoder = new TelemetryDecoder();
  for (const page of encodeDictionaryPages(header, channels))
    assert.equal(decoder.decode(page), null);
  for (const page of pages.slice(0, -1))
    assert.equal(decoder.decode(page), null);
  const snapshot = decoder.decode(pages.at(-1)!)!;
  assert.equal(Object.keys(snapshot.channels).length, 200);
  assert.equal(snapshot.channels['test/state/channel_199'], 199.5);
  assert.equal(snapshot.exact!['test/state/channel_0'], '18446744073709551615');
  assert.equal(channelDisplay(snapshot, 'test/state/channel_0'),
               '18446744073709551615');
  assert.equal(channelDisplay(snapshot, 'test/state/channel_1'),
               '-9223372036854775808');
});

// The bridge's change-only updates: what a page does not carry keeps its
// value, an absent channel loses it, and nothing applies before the keyframe
// it builds on.
test('change-only updates apply onto the keyframe', () => {
  const channels = [{name: 'a', unit: ''}, {name: 'b', unit: ''},
                    {name: 'c', unit: ''}];
  const header = (sequenceId: bigint) => ({
    streamId: 7n, sequenceId, timestampNs: sequenceId, dictionaryId: 3,
    channelCount: 3
  });
  const chassis = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};
  const update = encodeValuePages(header(2n), chassis, false,
                                  [[1, rawFromDouble(20)]], [2]);
  const decoder = new TelemetryDecoder();
  for (const page of encodeDictionaryPages(header(0n), channels))
    decoder.decode(page);
  assert.throws(() => decoder.decode(update[0]), /before a keyframe/);
  decoder.decode(encodeValuePages(
      header(1n), chassis, true,
      [[0, rawFromDouble(1)], [1, rawFromDouble(2)], [2, rawFromDouble(3)]])[0]);
  const snapshot = decoder.decode(update[0])!;
  assert.deepEqual({...snapshot.channels}, {a: 1, b: 20});
  assert.equal(snapshot.sequence_id, '2');
  assert.throws(() => new TelemetryDecoder().decode(update[0]),
                /before its dictionary/);
});

test('NaN and infinities are readings, absence is not, and oversize frames are refused', () => {
  const decoder = new TelemetryDecoder();
  decoder.decode(demoPacket(0n));
  for (const [reading, shown] of [[Number.NaN, 'NaN'], [Infinity, 'Infinity'],
                                  [-Infinity, '-Infinity']] as const) {
    const f = decoder.decode(
        valueFrame(1n, 1, [reading, 0, 12, 2, 0, 0, 0, 0]))!;
    assert.ok('velocity' in f.channels);
    assert.equal(channelDisplay(f, 'velocity'), shown);
  }
  const f = decoder.decode(valueFrame(2n, 1, [null, 0, 12, 2, 0, 0, 0, 0]))!;
  assert.equal('velocity' in f.channels, false);
  assert.equal(f.channels.voltage, 12);
  assert.equal(MAX_FRAME_BYTES, 16384);
  assert.throws(() => decoder.decode(new Uint8Array(16385)));
});

// Studio's own pages (demo, export) obey the producer's page cap however an
// update mixes samples and absent channels, and decode to what was encoded.
test('encoded value pages stay within the page cap with absent channels', () => {
  const header = {streamId: 5n, sequenceId: 1n, timestampNs: 2n,
                  dictionaryId: 9, channelCount: 1000};
  const chassis = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};
  for (const carried of [0, 1, 80, 83, 84, 200])
    for (const lost of [0, 1, 249, 250, 251, 700]) {
      const samples = Array.from({length: carried},
                                 (_, i): [number, bigint] => [i, 0xffffffffffffffffn]);
      const absent = Array.from({length: lost}, (_, i) => 999 - i);
      const pages = encodeValuePages(header, chassis, false, samples, absent);
      let seenSamples = 0, seenAbsent = 0;
      pages.forEach((page, i) => {
        assert.ok(page.length <= 1200, `${carried}+${lost}: page ${i} is ${page.length} B`);
        const f = Frame.getSizePrefixedRootAsFrame(new ByteBuffer(page));
        assert.equal(f.page(), i);
        assert.equal(f.pageCount(), pages.length);
        seenSamples += f.channelsLength();
        seenAbsent += f.absentLength();
      });
      assert.equal(seenSamples, carried);
      assert.equal(seenAbsent, lost);
    }
});

test('every dictionary the producer may emit decodes; one past its limits does not', () => {
  const decode = (values: bigint[], options: {dictionary: string[]; labels: string[]}) =>
      new TelemetryDecoder().decode(valueFrame(
          0n, 7, values, 42n,
          {...options, kinds: options.dictionary.map(() => ChannelKind.UInt)}));
  // Base-36 indices keep the producer's largest enum inside one frame.
  const labels = Array.from({length: MAX_ENUM_LABELS}, (_, i) => i.toString(36));
  const state = decode([BigInt(MAX_ENUM_LABELS - 1)], {dictionary: ['fault'], labels})!;
  assert.equal(channelDisplay(state, 'fault'), labels.at(-1));
  assert.throws(() => decode([0n], {dictionary: ['fault'], labels: [...labels, 'z']}),
                /Too many labels/);
  // The producer writes each string once: offsets shared to multiply a frame's
  // text past the frame itself are a decode bomb, not a dictionary.
  assert.throws(() => decode([], {dictionary: ['a', 'b', 'c', 'd', 'e', 'f'], labels}),
                /exceeds its frame/);
});

// REQ-CONTRACT-28: Studio's decoder accepts exact telemetry caps and rejects
// one past each cap (string bytes, channel count, dictionary pages, frame
// bytes).
test('TelemetryDecoder enforces exact accept/reject boundaries for every wire cap', () => {
  const buildDictPage = (opts: {
    id: number; page: number; pageCount: number; channelCount: number;
    firstChannel: number; names: string[]; unit?: string; labels?: string[];
    kinds?: ChannelKind[];
  }): Uint8Array => {
    const b = new Builder(256);
    const entries = opts.names.map((name, i) => {
      const n = b.createString(name);
      const u = opts.unit ? b.createString(opts.unit) : 0;
      const l = opts.labels?.length ?
          ChannelInfo.createLabelsVector(
              b, opts.labels.map(label => b.createString(label))) :
          0;
      ChannelInfo.startChannelInfo(b);
      ChannelInfo.addName(b, n);
      if (u) ChannelInfo.addUnit(b, u);
      if (l) ChannelInfo.addLabels(b, l);
      ChannelInfo.addKind(b, opts.kinds?.[i] ?? ChannelKind.Double);
      return ChannelInfo.endChannelInfo(b);
    });
    const dict = Frame.createDictionaryVector(b, entries);
    Frame.startFrame(b);
    Frame.addStreamId(b, 42n);
    Frame.addSequenceId(b, 0n);
    Frame.addTimestampNs(b, 1n);
    Frame.addDictionaryId(b, opts.id);
    Frame.addPage(b, opts.page);
    Frame.addPageCount(b, opts.pageCount);
    Frame.addChannelCount(b, opts.channelCount);
    Frame.addFirstChannel(b, opts.firstChannel);
    Frame.addDictionary(b, dict);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    return b.asUint8Array().slice();
  };
  const chassis = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

  // 1) MAX_DICTIONARY_STRING_BYTES: 256 accepted / 257 rejected for channel
  // name, unit, and enum label.
  {
    assert.equal(MAX_DICTIONARY_STRING_BYTES, 256);
    const okName = 'n'.repeat(MAX_DICTIONARY_STRING_BYTES);
    const okUnit = 'u'.repeat(MAX_DICTIONARY_STRING_BYTES);
    const okLabel = 'l'.repeat(MAX_DICTIONARY_STRING_BYTES);
    const d = new TelemetryDecoder();
    assert.equal(
        d.decode(buildDictPage({
          id: 101, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0,
          names: [okName], unit: okUnit, labels: [okLabel],
          kinds: [ChannelKind.UInt]
        })),
        null);
    const snap = d.decode(encodeValuePages(
        {streamId: 42n, sequenceId: 1n, timestampNs: 2n, dictionaryId: 101,
         channelCount: 1},
        chassis, true, [[0, 0n]])[0])!;
    assert.equal(snap.units[okName], okUnit);
    assert.equal(channelDisplay(snap, okName), okLabel);

    const overName = 'n'.repeat(MAX_DICTIONARY_STRING_BYTES + 1);
    const overUnit = 'u'.repeat(MAX_DICTIONARY_STRING_BYTES + 1);
    const overLabel = 'l'.repeat(MAX_DICTIONARY_STRING_BYTES + 1);
    assert.throws(
        () => new TelemetryDecoder().decode(buildDictPage({
          id: 102, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0,
          names: [overName]
        })),
        /Name too long/);
    assert.throws(
        () => new TelemetryDecoder().decode(buildDictPage({
          id: 103, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0,
          names: ['ch'], unit: overUnit
        })),
        /Name too long/);
    assert.throws(
        () => new TelemetryDecoder().decode(buildDictPage({
          id: 104, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0,
          names: ['ch'], labels: [overLabel], kinds: [ChannelKind.UInt]
        })),
        /Name too long/);
  }

  // 2) MAX_CHANNELS: 2048 accepted / 2049 rejected.
  {
    assert.equal(MAX_CHANNELS, 2048);
    const channels = Array.from(
        {length: MAX_CHANNELS}, (_, i) => ({name: `c${i}`, unit: ''}));
    const header = {
      streamId: 42n, sequenceId: 0n, timestampNs: 1n, dictionaryId: 201,
      channelCount: MAX_CHANNELS
    };
    const d = new TelemetryDecoder();
    for (const p of encodeDictionaryPages(header, channels)) {
      assert.equal(d.decode(p), null);
    }
    assert.equal(d.currentDictionary()!.names.length, MAX_CHANNELS);
    const snap = d.decode(encodeValuePages(
        {...header, sequenceId: 1n, timestampNs: 2n}, chassis, true,
        [[0, rawFromDouble(1.25)], [MAX_CHANNELS - 1, rawFromDouble(9.5)]])[0])!;
    assert.equal(snap.channels['c0'], 1.25);
    assert.equal(snap.channels[`c${MAX_CHANNELS - 1}`], 9.5);

    const overChannels = [...channels, {name: `c${MAX_CHANNELS}`, unit: ''}];
    const overPages = encodeDictionaryPages(
        {...header, dictionaryId: 202, channelCount: MAX_CHANNELS + 1},
        overChannels);
    const dOver = new TelemetryDecoder();
    assert.throws(() => {
      for (const p of overPages) dOver.decode(p);
    }, /Too many channels/);
  }

  // 3) MAX_DICTIONARY_PAGES: 2048 accepted / 2049 rejected.
  {
    assert.equal(MAX_DICTIONARY_PAGES, 2048);
    const d = new TelemetryDecoder();
    for (let page = 0; page < MAX_DICTIONARY_PAGES; page++) {
      assert.equal(
          d.decode(buildDictPage({
            id: 301, page, pageCount: MAX_DICTIONARY_PAGES,
            channelCount: MAX_DICTIONARY_PAGES, firstChannel: page,
            names: [`p${page}`]
          })),
          null);
    }
    assert.equal(d.currentDictionary()!.names.length, MAX_DICTIONARY_PAGES);
    const snap = d.decode(encodeValuePages(
        {streamId: 42n, sequenceId: 1n, timestampNs: 2n, dictionaryId: 301,
         channelCount: MAX_DICTIONARY_PAGES},
        chassis, true,
        [[0, rawFromDouble(3)], [MAX_DICTIONARY_PAGES - 1, rawFromDouble(7)]])[0])!;
    assert.equal(snap.channels['p0'], 3);
    assert.equal(snap.channels[`p${MAX_DICTIONARY_PAGES - 1}`], 7);

    assert.throws(
        () => new TelemetryDecoder().decode(buildDictPage({
          id: 302, page: 0, pageCount: MAX_DICTIONARY_PAGES + 1,
          channelCount: MAX_CHANNELS, firstChannel: 0, names: ['p0']
        })),
        /Too many dictionary pages/);
  }

  // 4) MAX_FRAME_BYTES: exact 16384-byte valid frame accepted / 16385-byte
  // otherwise-valid frame rejected.
  {
    assert.equal(MAX_FRAME_BYTES, 16384);
    const resizeValidFrame = (base: Uint8Array, targetBytes: number): Uint8Array => {
      assert.ok(base.length <= targetBytes);
      const out = new Uint8Array(targetBytes);
      out.set(base, 0);
      new DataView(out.buffer).setUint32(0, targetBytes - 4, true);
      return out;
    };
    const baseDict = buildDictPage({
      id: 401, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0,
      names: ['boundary/value']
    });
    const baseVal = encodeValuePages(
        {streamId: 42n, sequenceId: 1n, timestampNs: 2n, dictionaryId: 401,
         channelCount: 1},
        chassis, true, [[0, rawFromDouble(42.5)]])[0];

    const exactDict = resizeValidFrame(baseDict, MAX_FRAME_BYTES);
    const exactVal = resizeValidFrame(baseVal, MAX_FRAME_BYTES);
    assert.equal(exactDict.length, MAX_FRAME_BYTES);
    assert.equal(exactVal.length, MAX_FRAME_BYTES);
    const d = new TelemetryDecoder();
    assert.equal(d.decode(exactDict), null);
    const snap = d.decode(exactVal)!;
    assert.equal(snap.channels['boundary/value'], 42.5);

    const overDict = resizeValidFrame(baseDict, MAX_FRAME_BYTES + 1);
    const overVal = resizeValidFrame(baseVal, MAX_FRAME_BYTES + 1);
    assert.equal(overDict.length, MAX_FRAME_BYTES + 1);
    assert.equal(overVal.length, MAX_FRAME_BYTES + 1);
    assert.throws(() => new TelemetryDecoder().decode(overDict),
                  /Invalid size prefix/);
    assert.throws(() => d.decode(overVal), /Invalid size prefix/);
  }
});
test('a new stream invalidates the old dictionary', () => {
  const decoder = new TelemetryDecoder();
  decoder.decode(demoPacket(0n));
  assert.throws(() => decoder.decode(valueFrame(0n, 1, [1], 77n)),
                /before its dictionary/);
});

test('explicitly empty dictionaries replace cached dictionaries', () => {
  const decoder = new TelemetryDecoder();
  decoder.decode(valueFrame(0n, 9, [1], 42n, {dictionary: ['old']}));
  assert.deepEqual(Object.keys(decoder.decode(
      valueFrame(1n, 10, [], 42n, {dictionary: []}))!.channels), []);
  assert.throws(() => decoder.decode(valueFrame(2n, 9, [1])));
  assert.throws(() => decoder.decode(valueFrame(2n, 10, [1])));
});

// REQ-OPS-23, REQ-CONTRACT-28: a multi-page tick must commit atomically at its
// final page; dropped, interleaved, out-of-order or failing continuation pages
// must not tear or corrupt delta state.
test('multi-page value updates commit atomically and never tear on drop, interleave, or error', () => {
  const channels = Array.from({length: 100}, (_, i) => ({
    name: `test/state/ch_${i}`,
    unit: '',
    kind: i === 99 ? ChannelKind.Bool : ChannelKind.Double
  }));
  const chassis = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};
  const header = (sequenceId: bigint) => ({
    streamId: 7n, sequenceId, timestampNs: sequenceId * 1000n,
    dictionaryId: 3, channelCount: channels.length
  });
  const initDecoder = () => {
    const d = new TelemetryDecoder();
    for (const p of encodeDictionaryPages(header(0n), channels)) d.decode(p);
    const kf = encodeValuePages(
        header(1n), chassis, true,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 0n : rawFromDouble(i)]));
    assert.ok(kf.length >= 2);
    let snap = null;
    for (const p of kf) snap = d.decode(p);
    assert.ok(snap);
    return d;
  };

  // 1) Dropped page 1 of a 2-page keyframe must not wipe or overwrite prior values.
  {
    const d = initDecoder();
    const kf2 = encodeValuePages(
        header(2n), chassis, true,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 1n : rawFromDouble(1000 + i)]));
    assert.ok(kf2.length >= 2);
    assert.equal(d.decode(kf2[0]), null);
    // Page 1 dropped; a subsequent single-page delta arrives.
    const delta = encodeValuePages(header(3n), chassis, false, [[1, rawFromDouble(999)]]);
    assert.equal(delta.length, 1);
    const snap = d.decode(delta[0])!;
    assert.equal(snap.channels['test/state/ch_0'], 0, 'dropped keyframe page 0 must not corrupt ch_0');
    assert.equal(snap.channels['test/state/ch_1'], 999);
    assert.equal(snap.channels['test/state/ch_99'], 0, 'dropped keyframe page 0 must not wipe ch_99');
  }

  // 2) Dropped page 1 of an initial keyframe must not mark hasValues = true.
  {
    const d = new TelemetryDecoder();
    for (const p of encodeDictionaryPages(header(0n), channels)) d.decode(p);
    const kf = encodeValuePages(
        header(1n), chassis, true,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 0n : rawFromDouble(i)]));
    assert.ok(kf.length >= 2);
    assert.equal(d.decode(kf[0]), null);
    const delta = encodeValuePages(header(2n), chassis, false, [[0, rawFromDouble(5)]]);
    assert.throws(() => d.decode(delta[0]), /before a keyframe/);
  }

  // 3) Error on page 1 (invalid bool) must not commit page 0's delta changes.
  {
    const d = initDecoder();
    const badDelta = encodeValuePages(
        header(2n), chassis, false,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 2n : rawFromDouble(500 + i)]));
    assert.ok(badDelta.length >= 2);
    assert.equal(d.decode(badDelta[0]), null);
    assert.throws(() => d.decode(badDelta[1]), /Invalid bool/);
    const next = encodeValuePages(header(3n), chassis, false, [[1, rawFromDouble(777)]]);
    const snap = d.decode(next[0])!;
    assert.equal(snap.channels['test/state/ch_0'], 0, 'failed multi-page delta must not leak page 0');
    assert.equal(snap.channels['test/state/ch_1'], 777);
  }

  // 4) Interleaved / orphaned continuation pages are rejected without tearing state.
  {
    const d = initDecoder();
    const u2 = encodeValuePages(
        header(2n), chassis, false,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 1n : rawFromDouble(200 + i)]));
    const u3 = encodeValuePages(
        header(3n), chassis, false,
        channels.map((_, i): [number, bigint] => [i, i === 99 ? 0n : rawFromDouble(300 + i)]));
    assert.ok(u2.length >= 2 && u3.length >= 2);
    // Orphaned page 1 without page 0.
    assert.throws(() => d.decode(u2[1]), /out of order/);
    // Interleaved: u2 page 0, then u3 page 0, then u2 page 1 must be rejected.
    assert.equal(d.decode(u2[0]), null);
    assert.equal(d.decode(u3[0]), null);
    assert.throws(() => d.decode(u2[1]), /out of order/);
    const check = d.decode(encodeValuePages(header(4n), chassis, false, [])[0])!;
    assert.equal(check.channels['test/state/ch_0'], 0, 'interleaved pages must not mutate state');
  }
});

// REQ-OPS-23, REQ-CONTRACT-28: dictionary pages reject empty intermediate pages,
// cap buffered page count, and verify identical channels on same (streamId, id).
test('dictionaryPage rejects empty intermediate pages, huge pageCount, and same-id mismatch', () => {
  const buildDictPage = (opts: {
    streamId?: bigint; id: number; page: number; pageCount: number;
    channelCount: number; firstChannel: number; names: string[];
    kinds?: ChannelKind[];
  }): Uint8Array => {
    const b = new Builder(256);
    const entries = opts.names.map((name, i) => {
      const n = b.createString(name);
      ChannelInfo.startChannelInfo(b);
      ChannelInfo.addName(b, n);
      ChannelInfo.addKind(b, opts.kinds?.[i] ?? ChannelKind.Double);
      return ChannelInfo.endChannelInfo(b);
    });
    const dict = Frame.createDictionaryVector(b, entries);
    Frame.startFrame(b);
    Frame.addStreamId(b, opts.streamId ?? 42n);
    Frame.addSequenceId(b, 0n);
    Frame.addTimestampNs(b, 1n);
    Frame.addDictionaryId(b, opts.id);
    Frame.addPage(b, opts.page);
    Frame.addPageCount(b, opts.pageCount);
    Frame.addChannelCount(b, opts.channelCount);
    Frame.addFirstChannel(b, opts.firstChannel);
    Frame.addDictionary(b, dict);
    Frame.finishSizePrefixedFrameBuffer(b, Frame.endFrame(b));
    return b.asUint8Array().slice();
  };

  // Empty intermediate page in a multi-page dictionary is refused.
  {
    const d = new TelemetryDecoder();
    assert.throws(() => d.decode(buildDictPage({
      id: 1, page: 0, pageCount: 2, channelCount: 1, firstChannel: 0, names: []
    })), /Empty dictionary page/);
  }

  // Excessive pageCount is refused immediately without buffering.
  {
    const d = new TelemetryDecoder();
    assert.throws(() => d.decode(buildDictPage({
      id: 1, page: 0, pageCount: 5000, channelCount: 5000, firstChannel: 0, names: ['a']
    })), /Too many dictionary pages/);
  }

  // Same (streamId, id) with a different channel list must be rejected instead
  // of replacing the dictionary while keeping stale raw/present sizing.
  {
    const d = new TelemetryDecoder();
    const first = d.decode(valueFrame(0n, 9, [42], 42n, {dictionary: ['a']}))!;
    assert.equal(first.channels.a, 42);
    // Different length with same (streamId=42, id=9).
    assert.throws(() => d.decode(buildDictPage({
      id: 9, page: 0, pageCount: 1, channelCount: 2, firstChannel: 0, names: ['a', 'b']
    })), /Conflicting dictionary/);
    // Different channel name with same length and same (streamId=42, id=9).
    assert.throws(() => d.decode(buildDictPage({
      id: 9, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0, names: ['z']
    })), /Conflicting dictionary/);
    // Existing dictionary and delta state remain intact.
    const next = d.decode(encodeValuePages(
        {streamId: 42n, sequenceId: 1n, timestampNs: 2n, dictionaryId: 9, channelCount: 1},
        {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}, false, [])[0])!;
    assert.equal(next.channels.a, 42);
    // Re-sending the exact identical dictionary preserves delta state.
    assert.equal(d.decode(buildDictPage({
      id: 9, page: 0, pageCount: 1, channelCount: 1, firstChannel: 0, names: ['a']
    })), null);
    const afterResend = d.decode(encodeValuePages(
        {streamId: 42n, sequenceId: 2n, timestampNs: 3n, dictionaryId: 9, channelCount: 1},
        {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}, false, [])[0])!;
    assert.equal(afterResend.channels.a, 42);
  }
});

test('an invalid page changes neither the dictionary, the stream nor the values', () => {
  const kinds = [ChannelKind.Double, ChannelKind.Bool];
  const invalid = [
    valueFrame(2n, 9, [1, 2], 77n, {dictionary: ['duplicate', 'duplicate']}),
    valueFrame(2n, 9, [1], 77n, {dictionary: ['derived/spoof']}),
    // The chassis is a pose, never a reading: it must be finite.
    valueFrame(2n, 5, [1, null], 42n, {yaw: NaN}),
    valueFrame(2n, 5, [1, null], 42n, {missingChassis: true}),
    // A bool carries 0 or 1.
    valueFrame(2n, 5, [1, 2n])
  ];
  for (const bytes of invalid) {
    const decoder = new TelemetryDecoder();
    decoder.decode(valueFrame(0n, 5, [1, 1n], 42n,
                              {dictionary: ['old', 'flag'], kinds}));
    assert.throws(() => decoder.decode(bytes));
    const next = decoder.decode(valueFrame(3n, 5, [2, null]))!;
    assert.deepEqual({...next.channels}, {old: 2});
  }
});

test('jitter sorts, deduplicates, counts gaps and rejects late packets', () => {
  const j = new JitterBuffer(10);
  j.push(frame(2), 0);
  j.push(frame(0), 1);
  j.push(frame(1), 2);
  j.push(frame(1), 3);
  assert.equal(j.flush(9).length, 0);
  assert.deepEqual(j.flush(10).map(f => f.sequence_id), ['0', '1', '2']);
  j.push(frame(4), 11);
  assert.deepEqual(j.flush(21).map(f => f.sequence_id), ['4']);
  j.push(frame(3), 22);
  assert.equal(j.stats.skipped, 1);
  assert.equal(j.stats.late, 1);
});
test('exact lookup and held state never interpolate; bounded history', () => {
  const t = new Timeline(2);
  for (let i = 0; i < 3; i++) t.append(frame(i));
  assert.equal(t.at(0n), null);
  assert.equal(t.exact(1020000001n), null);
  assert.equal(t.at(1020000001n)?.sequence_id, '1');
  assert.equal(t.append(frame(1)), false);
  assert.equal(t.frames.length, 2);
});
test('pause survives ingestion; frame step and replay clamp at end', () => {
  const c = new Coordinator();
  c.timeline.append(frame(0));
  c.tick(0n);
  c.mode = 'PAUSED';
  c.timeline.append(frame(1));
  c.tick(1n);
  assert.equal(c.snapshot()?.sequence_id, '0');
  c.step(20000000n);
  assert.equal(c.snapshot()?.sequence_id, '1');
  c.seek(1000000000n);
  c.mode = 'REPLAY_PLAYING';
  c.tick(200000000n);
  assert.equal(c.mode, 'PAUSED');
  assert.equal(c.snapshot()?.sequence_id, '1');
});

test('paused and replay cursors recover from empty or evicted history', () => {
  for (const mode of ['PAUSED', 'REPLAY_PLAYING'] as const) {
    for (const viaTick of [false, true]) {
      const c = new Coordinator(new Timeline(1));
      c.mode = mode;
      assert.equal(c.snapshot(), null);
      c.timeline.append(frame(0));
      if (viaTick) c.tick(0n);
      assert.equal(c.snapshot()?.sequence_id, '0');
      c.timeline.append(frame(1));
      if (viaTick) c.tick(0n);
      assert.equal(c.snapshot()?.sequence_id, '1');
      assert.equal(c.cursor, 1020000000n);
    }
  }
  const c = new Coordinator();
  c.timeline.append(frame(0));
  c.mode = 'REPLAY_PLAYING';
  c.cursor = 9999999999n;
  assert.equal(c.snapshot()?.sequence_id, '0');
  assert.equal(c.cursor, 1000000000n);
});

test('target changes distinguish identical source lists by target index', () => {
  const prev = parseSystemGraph(demoSystemGraph(0n));
  const next = parseSystemGraph(demoSystemGraph(1n));
  const sources = ['driver', 'auto'];
  prev.nodes[0].selections = [
    {sources, selected: 'driver'}, {sources, selected: 'auto'}
  ];
  next.nodes[0].selections = [
    {sources, selected: 'driver'}, {sources, selected: 'auto'}
  ];
  const detector = SYSTEM_DETECTORS.find(d => d.id === 'target-selection')!;
  assert.deepEqual(detector.detect(prev, next), []);
  next.nodes[0].selections[1].selected = 'driver';
  assert.equal(detector.detect(prev, next).length, 1);
});

test('counter resets refresh the baseline instead of ending a live run', () => {
  const detector = createFrameDetectors().find(d => d.id === 'counter-clock-resets')!;
  const sample = (timestamp_ns: string, value: number) => ({
    ...frame(0), timestamp_ns,
    channels: {'hw/status/clock_resets_count': value}
  });
  const a = sample('0', 99), b = sample('100000000', 100);
  const reset = sample('1200000000', 0);
  const advancing = sample('2100000000', 1);
  assert.equal(detector.detect(a, b).length, 1);
  assert.deepEqual(detector.detect(b, reset), []);
  assert.deepEqual(detector.detect(reset, advancing), []);
  assert.deepEqual(detector.detect(advancing, sample('3000000000', 1)), []);
  assert.equal(detector.detect(
      sample('3000000000', 1), sample('3100000000', 1)).length, 1);
});
test('all truncated frames and corrupt roots fail closed', () => {
  const bytes = demoPacket(2n);
  const decoder = new TelemetryDecoder();
  for (let n = 0; n < bytes.length; n++)
    assert.throws(() => decoder.decode(bytes.slice(0, n)));
  const copy = bytes.slice();
  new DataView(copy.buffer).setUint32(4, 0xfffffff0, true);
  assert.throws(() => decoder.decode(copy));
});

test('sim truth reads flattened dictionary channels, independently of estimate validity',
     () => {
       const snapshot = frame(0);
       const truth = simTruthPose({
         ...snapshot,
         channels: {
           'sim/state/pose/x_m': 0,
           'sim/state/pose/y_m': 2,
           'sim/state/pose/yaw_rad': -.5,
           'pose/valid': 0
         }
       });
       assert.deepEqual(truth, {x: 0, y: 2, yaw: -.5});
       assert.notDeepEqual(truth, snapshot.chassis);
     });

test('sim truth is absent without all three current finite pose readings', () => {
  const snapshot = frame(0);
  assert.equal(simTruthPose(null), null);
  assert.equal(simTruthPose(undefined), null);
  assert.equal(simTruthPose({...snapshot, channels: {}}), null);
  // Units describe dictionary presence, but cannot stand in for a current
  // reading: TelemetryDecoder omits absent (stale) channels from channels.
  const decoder = new TelemetryDecoder();
  decoder.decode(demoPacket(0n));
  const missing = decoder.decode(
      valueFrame(1n, 1, [1.75, 0, 12, 2, 0, 0, 0, 1]))!;
  assert.equal(missing.units['sim/state/pose/x_m'], 'm');
  assert.equal(simTruthPose(missing), null);
  for (const name of [
         'sim/state/pose/x_m', 'sim/state/pose/y_m', 'sim/state/pose/yaw_rad'
       ]) {
    for (const value of [undefined, Number.NaN, Infinity, -Infinity]) {
      const channels = {...snapshot.channels};
      if (value === undefined) delete channels[name];
      else channels[name] = value;
      assert.equal(simTruthPose({...snapshot, channels}), null, `${name}: ${value}`);
    }
  }
});

test('pose error is planar distance and signed estimate-minus-truth heading', () => {
  const error = poseError(
      {x: 4, y: 6, yaw: Math.PI / 3}, {x: 1, y: 2, yaw: 0});
  assert.equal(error.position_m, 5);
  assert.ok(Math.abs(error.heading_deg - 60) < 1e-10);
  assert.deepEqual(
      poseError({x: 0, y: 0, yaw: 0}, {x: 0, y: 0, yaw: 0}),
      {position_m: 0, heading_deg: 0});
});

test('pose heading error wraps both directions across 180 degrees and full turns',
     () => {
       const radians = Math.PI / 180;
       for (const [estimate, truth, expected] of [
              [-179, 179, 2], [179, -179, -2], [721, -1, 2],
              [-721, 1, -2], [180, 0, 180], [-180, 0, -180]
            ]) {
         const error = poseError(
             {x: 0, y: 0, yaw: estimate * radians},
             {x: 0, y: 0, yaw: truth * radians});
         assert.ok(Math.abs(error.heading_deg - expected) < 1e-10);
         assert.ok(error.heading_deg >= -180 && error.heading_deg <= 180);
       }
     });

const simPoseChannels = [
  'sim/state/pose/x_m', 'sim/state/pose/y_m', 'sim/state/pose/yaw_rad',
  'pose/valid'
];

test('decoded snapshots derive pose-error channels with units from truth and valid estimates',
     () => {
       const snapshot = new TelemetryDecoder().decode(valueFrame(
           0n, 7, [4, 6, -Math.PI / 3, 1], 42n,
           {dictionary: simPoseChannels}))!;
       assert.equal(snapshot.channels['derived/pose_error_m'], 5);
       assert.ok(
           Math.abs(snapshot.channels['derived/heading_error_deg'] - 60) < 1e-10);
       assert.equal(snapshot.units['derived/pose_error_m'], 'm');
       assert.equal(snapshot.units['derived/heading_error_deg'], 'deg');
       assert.equal(snapshot.channels['sim/state/pose/x_m'], 4);
     });

test('derived pose-error readings are absent, not zero, when truth or a valid estimate is absent',
     () => {
       for (const {dictionary, values} of [
              {dictionary: ['pose/valid'], values: [1]},
              {dictionary: simPoseChannels, values: [4, 6, 0, 0]},
              {dictionary: simPoseChannels, values: [4, 6, 0, 2]},
              {dictionary: simPoseChannels, values: [Number.NaN, 6, 0, 1]},
              {dictionary: simPoseChannels, values: [4, Number.NaN, 0, 1]},
              {dictionary: simPoseChannels, values: [4, 6, Number.NaN, 1]},
              {dictionary: simPoseChannels, values: [4, 6]}
            ]) {
         const snapshot = new TelemetryDecoder().decode(valueFrame(
             0n, 7, values, 42n, {dictionary}))!;
         for (const name of ['derived/pose_error_m', 'derived/heading_error_deg']) {
           assert.equal(name in snapshot.channels, false);
           assert.equal(name in snapshot.units, false);
         }
       }
     });

// A long timeline holds one units/labels copy per dictionary, not one per
// sample (core.ts Dictionary), so every snapshot of a dictionary carries the
// same objects; since they are shared, a write through one snapshot must
// fail rather than change what every other snapshot shows.
test('snapshots share their dictionary\'s units and labels, and none can change them', () => {
  const decoder = new TelemetryDecoder();
  decoder.decode(demoPacket(0n));
  const [a, b] = [1n, 2n].map(n => decoder.decode(demoPacket(n))!);
  assert.equal(a.units, b.units);
  assert.equal(a.labels, b.labels);
  const [unit] = Object.keys(b.units);
  const [enumName] = Object.keys(b.labels);
  const unitBefore = b.units[unit], labelsBefore = [...b.labels[enumName]];
  assert.throws(() => { (a.units as Record<string, string>)[unit] = 'furlong'; },
                TypeError);
  assert.throws(() => { (a.labels as Record<string, string[]>)[enumName] = []; },
                TypeError);
  assert.throws(() => { a.labels[enumName][0] = 'renamed'; }, TypeError);
  assert.equal(b.units[unit], unitBefore);
  assert.deepEqual(b.labels[enumName], labelsBefore);
  // Derived units ride their own shared copy, never the dictionary's units.
  const plain = decoder.decode(valueFrame(3n, 1, [1, 0, 12, 2, 0, 0, 0, 1]))!;
  assert.equal(a.units['derived/pose_error_m'], 'm');
  assert.equal('derived/pose_error_m' in plain.units, false);
});

// REQ-OPS-37: an alert channel's level reaches the channel model from the
// live dictionary pages, from a TLM3 export of them (an imported recording)
// and from the review server's channels.json; an unknown level is refused.
test('alert levels reach ChannelInfo from dictionary pages, an export and the review server', () => {
  const channels = [
    {name: 'hw/status/alert_error_link_lost', unit: '', kind: ChannelKind.Bool,
     alert: AlertLevel.Error},
    {name: 'arm/status/alert_info_homing', unit: '', kind: ChannelKind.Bool,
     alert: AlertLevel.Info},
    {name: 'arm/status/homed', unit: '', kind: ChannelKind.Bool}
  ];
  const header = {streamId: 7n, sequenceId: 1n, timestampNs: 5n, dictionaryId: 9,
                  channelCount: channels.length};
  const pages = [...encodeDictionaryPages(header, channels),
                 ...encodeValuePages(header, {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
                                     true, [[0, 1n], [1, 0n], [2, 1n]])];
  const decoder = new TelemetryDecoder();
  const live = decoder.decodeAll(concatPages(pages))[0];
  const expected = {'hw/status/alert_error_link_lost': AlertLevel.Error,
                    'arm/status/alert_info_homing': AlertLevel.Info};
  assert.deepEqual({...live.alerts}, expected);
  const store = new TelemetryStore(() => {});
  store.ingest([live], true);
  assert.equal(store.channelInfo('hw/status/alert_error_link_lost')?.alert, AlertLevel.Error);
  assert.equal(store.channelInfo('arm/status/homed')?.alert, undefined);

  const dictionary = decoder.currentDictionary()!;
  const exported = exportPages([live], new Map([[dictionaryKey(live), dictionary]]));
  const imported = new TelemetryDecoder().decodeAll(concatPages(exported))[0];
  assert.deepEqual({...imported.alerts}, expected);

  const review = parseChannels({channels: [
    {name: 'hw/status/alert_error_link_lost', unit: '', labels: [], alert: 'error'},
    {name: 'arm/status/homed', unit: '', labels: []}
  ]});
  assert.deepEqual(review.map(c => c.alert), [AlertLevel.Error, undefined]);
  assert.throws(() => parseChannels({channels: [
    {name: 'a/status/alert_fatal_x', unit: '', labels: [], alert: 'fatal'}]}), /alert/);
});

test('wire channels cannot impersonate Studio-derived series', () => {
  assert.throws(
      () => new TelemetryDecoder().decode(valueFrame(
          0n, 7, [1], 42n, {dictionary: ['derived/pose_error_m']})),
      /Reserved derived\//);
});

// Each frame's derived pose error, against the frame's chassis estimate
// (1, 2, yaw 0), is the one its own truth gives, at every frame replay or a
// seek shows: 5 m, then 10 m and 60 degrees, then 0.
test('derived series persist in history through seek and replay', () => {
  const decoder = new TelemetryDecoder();
  const coordinator = new Coordinator();
  const truths = [[4, 6, 0], [7, 10, -Math.PI / 3], [1, 2, 0]];
  truths.forEach(([x, y, yaw], i) => coordinator.timeline.append(decoder.decode(
      valueFrame(BigInt(i), 7, [x, y, yaw, 1], 42n, {dictionary: simPoseChannels}))!));
  const shown = () => {
    const channels = coordinator.snapshot()!.channels;
    return [channels['derived/pose_error_m'],
            Math.round(channels['derived/heading_error_deg'] * 1e9) / 1e9];
  };
  coordinator.seek(1000000000n);
  const first = coordinator.snapshot()!;
  assert.deepEqual(shown(), [5, 0]);
  coordinator.mode = 'REPLAY_PLAYING';
  coordinator.tick(20000000n);
  assert.deepEqual(shown(), [10, 60]);
  coordinator.tick(20000000n);
  assert.deepEqual(shown(), [0, 0]);
  coordinator.seek(1000000000n);
  assert.deepEqual(shown(), [5, 0]);
  assert.equal(coordinator.timeline.exact(1000000000n), first);
});

// REQ-OPS-23, REQ-DEV-42: delta TLM3 export emits keyframes on dictionary
// boundaries and change-only delta pages afterward while preserving exact
// 64-bit integers, signed zero, NaN, infinities, absence, and restarts.
test('delta exportPages, exportLogBuffer, and exportRawLogBuffer preserve every bit across changes and restarts', () => {
  const specs1 = [
    {name: 'd', unit: 'm', kind: ChannelKind.Double},
    {name: 'i64', unit: '', kind: ChannelKind.Int},
    {name: 'u64', unit: '', kind: ChannelKind.UInt},
    {name: 'b', unit: '', kind: ChannelKind.Bool},
    ...Array.from({length: 120}, (_, k) => ({
      name: `steady/ch_${k}`, unit: 'V', kind: ChannelKind.Double
    }))
  ];
  const specs2 = [
    {name: 'd', unit: 'm', kind: ChannelKind.Double},
    {name: 'other', unit: '', kind: ChannelKind.Bool}
  ];
  const chassis = {x: 1, y: 2, z: 0.1, roll: 0, pitch: 0, yaw: 0.5};
  const intMinRaw = BigInt.asUintN(64, -9223372036854775808n);
  const intMaxRaw = 9223372036854775807n;
  const uintMaxRaw = 18446744073709551615n;

  const h1 = (seq: bigint, ts: bigint) => ({
    streamId: 10n, sequenceId: seq, timestampNs: ts,
    dictionaryId: 101, channelCount: specs1.length
  });
  const steadySamples: [number, bigint][] = Array.from(
      {length: 120}, (_, k) => [4 + k, rawFromDouble(k + 0.25)]);

  const rawInput = concatPages([
    ...encodeDictionaryPages(h1(1n, 1_000n), specs1),
    // Frame 1: -0.0, INT64_MIN, UINT64_MAX, Bool=1, 120 steady channels
    ...encodeValuePages(h1(1n, 1_000n), chassis, true, [
      [0, rawFromDouble(-0.0)], [1, intMinRaw], [2, uintMaxRaw], [3, 1n],
      ...steadySamples
    ]),
    // Frame 2: +0.0 (bit-distinct from -0.0!), INT64_MAX, u64 absent, b unchanged
    ...encodeValuePages(h1(2n, 2_000n), chassis, false, [
      [0, rawFromDouble(0.0)], [1, intMaxRaw]
    ], [2]),
    // Frame 3: NaN, i64 absent, u64 back to safe int 42, b=0
    ...encodeValuePages(h1(3n, 3_000n), chassis, false, [
      [0, rawFromDouble(NaN)], [2, 42n], [3, 0n]
    ], [1]),
    // Frame 4: -Infinity, completely steady otherwise
    ...encodeValuePages(h1(4n, 4_000n), chassis, false, [
      [0, rawFromDouble(-Infinity)]
    ]),
    // Frame 5: producer restart on stream 11 with a different dictionary
    ...encodeDictionaryPages(
        {streamId: 11n, sequenceId: 1n, timestampNs: 5_000n,
         dictionaryId: 202, channelCount: specs2.length}, specs2),
    ...encodeValuePages(
        {streamId: 11n, sequenceId: 1n, timestampNs: 5_000n,
         dictionaryId: 202, channelCount: specs2.length},
        chassis, true, [[0, rawFromDouble(Infinity)], [1, 1n]])
  ]);

  const dec = new TelemetryDecoder();
  const original: ReturnType<TelemetryDecoder['decodeAll']> = [];
  const dicts = new Map<string, Dictionary>();
  for (const page of splitPages(rawInput)) {
    for (const snap of dec.decodeAll(page)) {
      original.push(snap);
      dicts.set(dictionaryKey(snap), dec.currentDictionary()!);
    }
  }
  assert.equal(original.length, 5);

  const exportedPages = exportPages(original, dicts);
  const exportedFromBuf = exportLogBuffer(original, dicts);
  const exportedFromRaw = exportRawLogBuffer(rawInput, 0);
  assert.deepEqual(concatPages(exportedPages), exportedFromBuf);
  assert.deepEqual(exportedFromRaw, exportedFromBuf);

  // Delta updates on frames 2-4 must stay compact (one page each, far fewer
  // than keyframing 124 channels on every frame).
  assert.ok(exportedPages.length < 10,
            `expected compact delta export (< 10 pages), got ${exportedPages.length}`);

  // Decode exported log and verify bit-exact parity for every frame.
  const roundTripped = new TelemetryDecoder().decodeAll(exportedFromBuf);
  assert.equal(roundTripped.length, original.length);
  assert.ok(Object.is(roundTripped[0].channels.d, -0.0), 'frame 1 keeps -0.0');
  assert.ok(Object.is(roundTripped[1].channels.d, +0.0), 'frame 2 flips to +0.0');
  assert.ok(Number.isNaN(roundTripped[2].channels.d), 'frame 3 keeps NaN');
  assert.equal(roundTripped[3].channels.d, -Infinity);
  assert.equal(roundTripped[4].channels.d, Infinity);
  assert.equal(roundTripped[0].exact?.i64, '-9223372036854775808');
  assert.equal(roundTripped[0].exact?.u64, '18446744073709551615');
  assert.equal(roundTripped[1].exact?.i64, '9223372036854775807');
  assert.equal(roundTripped[1].channels.u64, undefined, 'u64 became absent on frame 2');
  assert.equal(roundTripped[2].channels.i64, undefined, 'i64 became absent on frame 3');
  assert.equal(roundTripped[2].exact?.u64, '42');
  assert.equal(roundTripped[2].channels.b, 0);
  assert.equal(roundTripped[3].channels['steady/ch_119'], 119.25);
  assert.equal(roundTripped[4].stream_id, '11');
  assert.equal(roundTripped[4].channels.other, 1);

  // dropPrefix on exportRawLogBuffer skips leading frames while emitting a
  // valid standalone keyframe at the first retained frame.
  const trimmed = exportRawLogBuffer(rawInput, 2);
  const trimmedDecoded = new TelemetryDecoder().decodeAll(trimmed);
  assert.equal(trimmedDecoded.length, 3);
  assert.equal(trimmedDecoded[0].timestamp_ns, '3000');
  assert.equal(trimmedDecoded[0].channels['steady/ch_119'], 119.25);
});
