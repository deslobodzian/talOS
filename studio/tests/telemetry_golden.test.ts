// The telemetry stream contract, browser side: TelemetryDecoder, the
// worker's live decode path, reads the two streams //talOS/telemetry:golden_test
// requires C++ to reproduce byte for byte, checked in under
// talOS/telemetry/testdata/golden/: stream.bin, which talOS/telemetry's
// channel model and page encoder wrote (dictionary, keyframe, the Studio
// bridge's change-only update), and node_stream.bin, which the telemetry
// node's own update() published from a scripted source. Every expected value
// below is a literal from that test's messages and script, never Studio's own
// encoder, so a sample or page encoding changed on one side alone (a byte
// order, a width, a field order without `pnpm generate`), or a change in what
// the node puts in a frame, fails one of the two tests.
// talOS/telemetry/README.md ("Pages") says how to regenerate the files for an
// intended change.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import {type Snapshot, TelemetryDecoder} from '../src/core';
import {AlertLevel} from '../src/generated/talos/telemetry/alert-level';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';

function golden(file: string): Uint8Array {
  return new Uint8Array(readFileSync(
      new URL(`../../talOS/telemetry/testdata/golden/${file}`, import.meta.url)));
}
const stream = golden('stream.bin');
const nodeStream = golden('node_stream.bin');

const {Double, Int, UInt, Bool} = ChannelKind;
// A channel: name, kind, unit, then its value as a number and, for an
// integer channel, its exact decimal value.
type Channel = [string, ChannelKind, string, number, string?];

// The channels of golden_test's Message(slip) on a topic, below `prefix`.
function status(prefix: string, slip: number): Channel[] {
  const P = prefix;
  return [
    [P + 'alert_error_link_lost', Bool, '', 1],
    [P + 'alert_warning_hot', Bool, '', 0],
    [P + 'ready', Bool, '', 1],
    [P + 'trim_index', Int, '', -100, '-100'],
    [P + 'step_count', Int, '', -30000, '-30000'],
    [P + 'fault_id', Int, '', -2000000000, '-2000000000'],
    [P + 'skew_ns', Int, 'ns', -4611686018427387904, '-4611686018427387907'],
    [P + 'flags_mask', UInt, '', 250, '250'],
    [P + 'port_id', UInt, '', 65000, '65000'],
    [P + 'frame_count', UInt, '', 4000000000, '4000000000'],
    // The number is the plotting value, rounded; `exact` is the value.
    [P + 'sample_time_ns', UInt, 'ns', 2 ** 64, '18446744073709551557'],
    [P + 'uptime_us', Int, 'us', 2 ** 53, '9007199254740993'],
    [P + 'supply_v', Double, 'V', 12.375],
    [P + 'current_a', Double, 'A', 1.9999999999999998],
    [P + 'zero_m', Double, 'm', -0],
    [P + 'noise_v', Double, 'V', NaN],
    [P + 'hot_degc', Double, '°C', Infinity],
    [P + 'cold_degc', Double, '°C', -Infinity],
    [P + 'gear', UInt, '', 2, '2'],
    [P + 'wheel/gear', UInt, '', 1, '1'],
    [P + 'wheel/slip_ratio', Double, '', slip],
  ];
}
const GEAR = ['LOW', 'MID', 'HIGH'];

// Each channel of `snapshot` is exactly `expected`: the same names present
// (an absent channel has no entry), each value and exact value equal.
function assertChannels(snapshot: Snapshot, expected: Channel[]) {
  assert.deepEqual(Object.keys(snapshot.channels).sort(),
                   expected.map(([name]) => name).sort());
  for (const [name, , , value, exact] of expected) {
    // Object.is: -0 is not 0, and NaN is NaN.
    assert.ok(Object.is(snapshot.channels[name], value),
              `${name}: ${snapshot.channels[name]} is not ${value}`);
    assert.equal(snapshot.exact![name], exact, name);
  }
}

// The dictionary of `snapshot` is `expected`, in order, with these labels
// and alerts.
function assertDictionary(snapshot: Snapshot, expected: Channel[],
                          prefixes: string[]) {
  assert.deepEqual(Object.keys(snapshot.kinds!), expected.map(([name]) => name));
  for (const [name, kind, unit] of expected) {
    assert.equal(snapshot.kinds![name], kind, name);
    assert.equal(snapshot.units[name], unit, name);
  }
  assert.deepEqual({...snapshot.labels}, Object.fromEntries(prefixes.flatMap(
      p => [[p + 'gear', GEAR], [p + 'wheel/gear', GEAR]])));
  assert.deepEqual({...snapshot.alerts}, Object.fromEntries(prefixes.flatMap(
      p => [[p + 'alert_error_link_lost', AlertLevel.Error],
            [p + 'alert_warning_hot', AlertLevel.Warning]])));
}

// stream.bin: the channel model and frames.h, as the Studio bridge writes.
const P = 'golden/status/';
const CHANNELS: Channel[] = [['pose/valid', Bool, '', 1], ...status(P, -1234.5678)];
const CHASSIS = {x: 1.5, y: -2.25, z: 0.125, roll: 0.0625, pitch: -0.03125, yaw: 3};
const STREAM_ID = '17297757506775570040';  // 0xF00DFACE12345678
const TIMESTAMP_NS = 1_767_225_600_123_456_789n;

function decodeGolden(): Snapshot[] {
  return new TelemetryDecoder().decodeAll(stream);
}

// REQ-CONTRACT-28
test('the C++-written dictionary decodes to every channel kind, unit, label and alert', () => {
  const [keyframe] = decodeGolden();
  assertDictionary(keyframe, CHANNELS, [P]);
  // frames.h's DictionaryId over this dictionary.
  assert.equal(keyframe.dictionary_id, 0x742c2ad2);
});

// REQ-CONTRACT-28
test('the C++-written keyframe decodes to each value exactly, 64-bit integers and NaN included', () => {
  const [keyframe] = decodeGolden();
  assert.equal(keyframe.stream_id, STREAM_ID);
  assert.equal(keyframe.sequence_id, '700');
  assert.equal(keyframe.timestamp_ns, TIMESTAMP_NS.toString());
  assert.deepEqual(keyframe.chassis, CHASSIS);
  assertChannels(keyframe, CHANNELS);
});

// REQ-CONTRACT-28
test('the C++-written change-only update changes one value and makes one channel absent', () => {
  const snapshots = decodeGolden();
  assert.equal(snapshots.length, 2);
  const update = snapshots[1];
  assert.equal(update.stream_id, STREAM_ID);
  assert.equal(update.sequence_id, '701');
  assert.equal(update.timestamp_ns, (TIMESTAMP_NS + 10_000_000n).toString());
  assertChannels(update, [
    ['pose/valid', Bool, '', 1],
    ...status(P, 0.25).filter(([name]) => name !== P + 'cold_degc'),
  ]);
});

// node_stream.bin: the telemetry node's update() over golden_test's script
// (NodeStreamEqualsTheGoldenFile): a pose estimate on /golden/state and
// Message(slip) on four status topics at 0 ms, Message(0.25) on
// /golden/status at 12 ms, ticks every 10 ms from 10 ms, stale after 25 ms.
const NODE_STREAM_ID = '81985529216486895';  // 0x0123456789ABCDEF
const S = 'golden/state/';
const POSE: Channel[] = [
  [S + 'sample_time_ns', UInt, 'ns', 4000000, '4000000'],
  [S + 'pose/x_m', Double, 'm', 1.5],
  [S + 'pose/y_m', Double, 'm', -2.25],
  [S + 'pose/yaw_rad', Double, 'rad', 3],
  [S + 'velocity/vx_mps', Double, 'm/s', 0.5],
  [S + 'velocity/vy_mps', Double, 'm/s', -0.25],
  [S + 'velocity/omega_radps', Double, 'rad/s', 0.125],
  [S + 'valid', Bool, '', 1],
  [S + 'localized', Bool, '', 1],
  [S + 'observation_accepted_count', UInt, '', 7, '7'],
  [S + 'observation_rejected_count', UInt, '', 2, '2'],
];
const STATUS_TOPICS = [P, P + 'left/', P + 'right/', P + 'rear/'];
// Every channel, with /golden/status's slip `slip`.
function everyChannel(slip: number): Channel[] {
  return [
    ['pose/valid', Bool, '', 1], ...POSE, ...status(P, slip),
    ...status(P + 'left/', 0.5), ...status(P + 'right/', -0.75),
    ...status(P + 'rear/', 1),
  ];
}
const POSE_CHASSIS = {x: 1.5, y: -2.25, z: 0, roll: 0, pitch: 0, yaw: 3};
const ZERO_CHASSIS = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

function decodeNode(): Snapshot[] {
  return new TelemetryDecoder().decodeAll(nodeStream);
}

// REQ-CONTRACT-28
test('the node-written dictionary is pose/valid, then each topic\'s channels in the graph\'s order', () => {
  const [first] = decodeNode();
  assertDictionary(first, everyChannel(-1234.5678), STATUS_TOPICS);
  // frames.h's DictionaryId over this dictionary.
  assert.equal(first.dictionary_id, 0xcda98a70);
});

// REQ-CONTRACT-28
test('the node-written ticks carry what was fresh at each tick, stamped with the tick', () => {
  const snapshots = decodeNode();
  // Four ticks: the fifth, with nothing fresh since the fourth, sent nothing.
  assert.equal(snapshots.length, 4);
  for (const [i, snapshot] of snapshots.entries()) {
    assert.equal(snapshot.stream_id, NODE_STREAM_ID);
    assert.equal(snapshot.sequence_id, String(i));
    // The tick's time, 10 ms apart from 10 ms: not a message's.
    assert.equal(snapshot.timestamp_ns, String((i + 1) * 10_000_000));
  }
  const [first, second, third, fourth] = snapshots;
  // 10 ms: every topic fresh (two value pages).
  assert.deepEqual(first.chassis, POSE_CHASSIS);
  assertChannels(first, everyChannel(-1234.5678));
  // 20 ms: /golden/status republished at 12 ms.
  assert.deepEqual(second.chassis, POSE_CHASSIS);
  assertChannels(second, everyChannel(0.25));
  // 30 ms: only /golden/status (18 ms old) is fresh; no pose.
  assert.deepEqual(third.chassis, ZERO_CHASSIS);
  assertChannels(third, [['pose/valid', Bool, '', 0], ...status(P, 0.25)]);
  // 40 ms: nothing fresh, one last keyframe.
  assert.deepEqual(fourth.chassis, ZERO_CHASSIS);
  assertChannels(fourth, [['pose/valid', Bool, '', 0]]);
});
