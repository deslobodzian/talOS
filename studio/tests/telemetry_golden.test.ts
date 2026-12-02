// The telemetry stream contract, browser side: TelemetryDecoder, the
// worker's live decode path, reads the stream talOS/telemetry's channel
// model and page encoder wrote, checked in as
// talOS/telemetry/testdata/golden/stream.bin, which
// //talOS/telemetry:golden_test requires the C++ encoder to reproduce byte
// for byte. Every expected value below is a literal from that test's
// message, never Studio's own encoder, so a sample or page encoding changed
// on one side alone (a byte order, a width, a field order without
// `pnpm generate`) fails one of the two tests. talOS/telemetry/README.md
// ("Pages") says how to regenerate the file for an intended change.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import {type Snapshot, TelemetryDecoder} from '../src/core';
import {AlertLevel} from '../src/generated/talos/telemetry/alert-level';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';

const stream = new Uint8Array(readFileSync(
    new URL('../../talOS/telemetry/testdata/golden/stream.bin', import.meta.url)));

const {Double, Int, UInt, Bool} = ChannelKind;
const P = 'golden/status/';
// Each channel in dictionary order: name, kind, unit, then the keyframe's
// value as a number and, for an integer channel, its exact decimal value.
const CHANNELS: [string, ChannelKind, string, number, string?][] = [
  ['pose/valid', Bool, '', 1],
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
  [P + 'wheel/slip_ratio', Double, '', -1234.5678],
];
const GEAR = ['LOW', 'MID', 'HIGH'];
const CHASSIS = {x: 1.5, y: -2.25, z: 0.125, roll: 0.0625, pitch: -0.03125, yaw: 3};
const STREAM_ID = '17297757506775570040';  // 0xF00DFACE12345678
const TIMESTAMP_NS = 1_767_225_600_123_456_789n;

function decodeGolden(): Snapshot[] {
  return new TelemetryDecoder().decodeAll(stream);
}

// REQ-CONTRACT-28
test('the C++-written dictionary decodes to every channel kind, unit, label and alert', () => {
  const [keyframe] = decodeGolden();
  assert.deepEqual(Object.keys(keyframe.kinds!), CHANNELS.map(([name]) => name));
  for (const [name, kind, unit] of CHANNELS) {
    assert.equal(keyframe.kinds![name], kind, name);
    assert.equal(keyframe.units[name], unit, name);
  }
  assert.deepEqual({...keyframe.labels},
                   {[P + 'gear']: GEAR, [P + 'wheel/gear']: GEAR});
  assert.deepEqual({...keyframe.alerts}, {
    [P + 'alert_error_link_lost']: AlertLevel.Error,
    [P + 'alert_warning_hot']: AlertLevel.Warning
  });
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
  for (const [name, , , value, exact] of CHANNELS) {
    // Object.is: -0 is not 0, and NaN is NaN.
    assert.ok(Object.is(keyframe.channels[name], value),
              `${name}: ${keyframe.channels[name]} is not ${value}`);
    assert.equal(keyframe.exact![name], exact, name);
  }
});

// REQ-CONTRACT-28
test('the C++-written change-only update changes one value and makes one channel absent', () => {
  const snapshots = decodeGolden();
  assert.equal(snapshots.length, 2);
  const update = snapshots[1];
  assert.equal(update.stream_id, STREAM_ID);
  assert.equal(update.sequence_id, '701');
  assert.equal(update.timestamp_ns, (TIMESTAMP_NS + 10_000_000n).toString());
  for (const [name, , , value, exact] of CHANNELS) {
    if (name === P + 'cold_degc') {
      assert.ok(!(name in update.channels), name);
      continue;
    }
    const expected = name === P + 'wheel/slip_ratio' ? 0.25 : value;
    assert.ok(Object.is(update.channels[name], expected),
              `${name}: ${update.channels[name]} is not ${expected}`);
    assert.equal(update.exact![name], exact, name);
  }
});
