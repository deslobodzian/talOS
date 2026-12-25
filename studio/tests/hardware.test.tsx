// Hardware panel: pure derivations (counter rate, bitmask history, flag bands,
// min/max decimation) and the panel's handling of undeclared counters.

import fs from 'node:fs';
import path from 'node:path';
import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {hardwarePanel} from '../src/panels/hardware';
import {canBuses, canBusReading} from '../src/data/robot';
import {
  bitHistory,
  canBusLines,
  canBusSeriesChannels,
  counterRate,
  flagBands,
} from '../src/panels/hardware/logic';
import {decimateMinMax, TimeSeriesChart} from '../src/ui/TimeSeriesChart';

// --- pure logic ------------------------------------------------------------

test('counterRate measures a counter over its samples', () => {
  // 10 units over 10 s => 1/s.
  assert.equal(counterRate([0, 2, 5, 10], [0, 2, 5, 10]), 1);
  // A flat counter is honestly 0, not absent.
  assert.equal(counterRate([0, 5], [7, 7]), 0);
  // One reading or a zero span cannot be measured.
  assert.equal(counterRate([0], [3]), null);
  assert.equal(counterRate([5, 5], [1, 2]), null);
  // A reset adds no increment: 10 -> 20, reset, 2 -> 12 is 20 units over
  // 10 s, not the first-to-last 2 units nor a negative rate.
  assert.equal(counterRate([0, 2, 5, 10], [10, 20, 2, 12]), 2);
  // NaN samples are skipped, not treated as zero.
  assert.equal(counterRate([0, 1, NaN, 5], [0, NaN, 4, 5]), 1);
  // Leading NaN timestamps and mismatched lengths are skipped cleanly; overflow
  // returns null rather than Infinity.
  assert.equal(counterRate([NaN, 1, 5], [0, 2, 10]), 2);
  assert.equal(counterRate([0, 2], [0, 4, 100]), 2);
  assert.equal(counterRate([0, 1e-308], [0, 1e308]), null);
});

test('bitHistory reports the last set edge and current state per bit', () => {
  // mask: 3 (bits 0,1), 2 (bit 1), 3 (bits 0,1). Bit 0 starts set, clears,
  // then rises again; bit 1 is set the whole time; bit 2 never sets.
  const bits = bitHistory([0, 1, 2], [3, 2, 3], 3);
  assert.equal(bits.length, 3);

  const b0 = bits[0];
  assert.equal(b0.bit, 0);
  assert.equal(b0.set, true);
  assert.equal(b0.setCount, 2);   // initial active state, then one 0→1 edge
  assert.equal(b0.lastSetAt, 2);

  const b1 = bits[1];
  assert.equal(b1.set, true);
  assert.equal(b1.setCount, 1);   // initial active state, never rose
  assert.equal(b1.lastSetAt, null);

  assert.equal(bits[2].set, false);
  assert.equal(bits[2].setCount, 0);
});

test('bitHistory distinguishes absent masks from measured clear bits', () => {
  for (const mask of [[], [NaN, Infinity]]) {
    const bits = bitHistory([0, 1], mask, 2);
    assert.deepEqual(bits.map(b => b.set), [null, null]);
  }
  assert.deepEqual(bitHistory([0], [0], 2).map(b => b.set), [false, false]);
  // Non-finite bit counts yield empty; non-finite/missing timestamps never leak
  // NaN or undefined into lastSetAt.
  assert.deepEqual(bitHistory([0, 1], [0, 1], NaN), []);
  assert.deepEqual(bitHistory([0, NaN], [0, 1], 1),
                   [{bit: 0, set: true, lastSetAt: null, setCount: 1}]);
  assert.deepEqual(bitHistory([0], [0, 1], 1),
                   [{bit: 0, set: true, lastSetAt: null, setCount: 1}]);
});

test('flagBands groups contiguous 1 runs and skips NaN', () => {
  assert.deepEqual(flagBands([0, 1, 2, 3, 4], [0, 1, 1, 0, 1]),
                   [{start: 1, end: 3}, {start: 4, end: 4}]);
  assert.deepEqual(flagBands([0, 1, 2, 3], [1, NaN, 1, 1]),
                   [{start: 0, end: 1}, {start: 2, end: 3}]);
  assert.deepEqual(flagBands([0, 1], [0, 0]), []);
  // Non-finite timestamps and mismatched array lengths never emit NaN/undefined.
  assert.deepEqual(flagBands([0, NaN, 2, NaN], [0, 1, 1, 0]),
                   [{start: 2, end: 2}]);
  assert.deepEqual(flagBands([0, 1], [1, 1, 1]), [{start: 0, end: 1}]);
});

test('decimateMinMax collapses 12k samples to O(width) spans and keeps a spike', () => {
  const values = new Float64Array(12000);
  for (let i = 0; i < values.length; i++) values[i] = Math.sin(i * 0.01);
  values[6000] = 1000;
  const spans = decimateMinMax(undefined, values, 600, 0, 11999).flat();
  assert.ok(spans.length > 0 && spans.length <= 600, `got ${spans.length} spans`);
  assert.ok(spans.some(span => span.yMax >= 1000), 'the spike was averaged away');
});

// A deterministic generator (mulberry32), so a failure names its case.
function random(seed: number) {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

test('decimateMinMax keeps every bucket\'s true minimum and maximum, in time order', () => {
  for (let seed = 1; seed <= 200; seed++) {
    const rnd = random(seed);
    const n = 1 + Math.floor(rnd() * 3000);
    const width = 1 + Math.floor(rnd() * 300);
    const withTimes = rnd() < 0.5;
    const times = new Float64Array(n), values = new Float64Array(n);
    let t = rnd() * 10;
    for (let i = 0; i < n; i++) {
      t += withTimes ? rnd() * 0.02 : 1;
      times[i] = withTimes ? t : i;
      values[i] = rnd() < 0.01 ? NaN : (rnd() - 0.5) * 20 + (rnd() < 0.005 ? -500 : 0);
    }
    const loX = times[0], hiX = times[n - 1] + (withTimes ? 0.01 : 1);
    const runs = decimateMinMax(withTimes ? times : undefined, values, width, loX, hiX);
    // The samples of each run (split at a non-finite value), by bucket.
    const expected: Map<number, number[]>[] = [];
    let current: Map<number, number[]>|null = null;
    for (let i = 0; i < n; i++) {
      if (!Number.isFinite(values[i])) {
        current = null;
        continue;
      }
      if (current === null) expected.push(current = new Map());
      const b = Math.min(width - 1, Math.floor((times[i] - loX) / (hiX - loX) * width));
      current.set(b, [...(current.get(b) ?? []), values[i]]);
    }
    const label = `seed ${seed}: n ${n}, width ${width}`;
    assert.equal(runs.length, expected.length, label);
    runs.forEach((run, r) => {
      // One span per non-empty bucket, left to right as the samples came.
      assert.deepEqual(run.map(s => s.x), [...expected[r].keys()].map(b => b + 0.5), label);
      for (const span of run) {
        const samples = expected[r].get(span.x - 0.5)!;
        assert.equal(span.yMin, Math.min(...samples), `${label}: min at ${span.x}`);
        assert.equal(span.yMax, Math.max(...samples), `${label}: max at ${span.x}`);
      }
    });
    const finite = [...values].filter(Number.isFinite);
    if (finite.length > 0) {
      const spans = runs.flat();
      assert.equal(Math.min(...spans.map(s => s.yMin)), Math.min(...finite), label);
      assert.equal(Math.max(...spans.map(s => s.yMax)), Math.max(...finite), label);
    }
  }
});

// The Hardware panel's 2-minute battery chart: 12 000 samples at 10 ms into
// 600 columns. A one-sample sag to 6.8 V, not first in its column, is drawn:
// the y domain is 6.8..12.4 V padded by 5 % (6.52..12.68), so 6.8 V lands at
// 96 - 96 * 0.28 / 6.16 = 91.6 in the 96-high viewBox.
test('a one-sample battery sag survives the battery chart\'s decimation', () => {
  const values = new Float64Array(12000).fill(12.4);
  values[3001] = 6.8;
  const html = renderToStaticMarkup(
      <TimeSeriesChart lines={[{name: 'battery_v', color: 'red', values}]} width={600}
                       height={96}/>);
  const d = /<path d="([^"]*)"/.exec(html)![1];
  assert.match(d, /,91\.6L/, 'the sag is not drawn');
  assert.match(d, /,4\.4/, 'the 12.4 V line is drawn');
});

test('decimateMinMax breaks runs at NaN gaps', () => {
  const values = new Float64Array([1, 2, 3, NaN, NaN, 4, 5, 6]);
  const runs = decimateMinMax(undefined, values, 2, 0, 7);
  assert.equal(runs.length, 2);
  assert.deepEqual(runs[0].map(s => s.yMax), [3]);
  assert.deepEqual(runs[1].map(s => s.yMax), [6]);
});

// /hw/status always carries all four can_buses slots, whatever can_bus_count
// says: a series holding every slot, as the store hands it back.
function canBusSeries(slots: Array<{state: number[]; frac: number[]}>) {
  const values: Record<string, Float64Array> = {};
  for (let i = 0; i < 4; i++) {
    const slot = slots[i] ?? {state: [0, 0, 0], frac: [0, 0, 0]};
    values[`hw/status/can_buses/${i}/read_state`] = Float64Array.from(slot.state);
    values[`hw/status/can_buses/${i}/utilization_frac`] = Float64Array.from(slot.frac);
  }
  return {times: Float64Array.from([0, 1, 2]), values};
}

// REQ-OPS-20: the utilization chart draws the can_bus_count buses in use, not
// the four fixed slots /hw/status carries.
test('the CAN utilization chart draws only the buses in use', () => {
  const series = canBusSeries([{state: [1, 1, 1], frac: [0.1, 0.2, 0.3]}]);
  const lines = canBusLines(1, series);
  assert.deepEqual(lines.map(l => l.name), ['can_s2']);
  assert.deepEqual(Array.from(lines[0].values), [0.1, 0.2, 0.3]);
  // No configuration reported yet: no bus, and no line.
  assert.deepEqual(canBusLines(0, series), []);
  assert.deepEqual(canBusLines(undefined, series), []);
  assert.deepEqual(canBusSeriesChannels(0), []);
});

// REQ-OPS-20: a bus whose read failed, went stale or never happened has no
// utilization (its figure is the last good read's, 0 before one): the chart
// breaks its line there and the bus model carries no figure, so it never
// reads as an idle bus.
test('an unread CAN bus has no utilization, in the chart or the model', () => {
  const series = canBusSeries([
    {state: [1, 3, 1], frac: [0.2, 0.2, 0.3]},  // OK, FAILED, OK
    {state: [0, 3, 4], frac: [0, 0, 0]}         // NONE, FAILED, STALE
  ]);
  const lines = canBusLines(2, series);
  assert.equal(lines.length, 2);
  assert.deepEqual(Array.from(lines[0].values), [0.2, NaN, 0.3]);
  assert.ok(Array.from(lines[1].values).every(v => Number.isNaN(v)),
            `the unread bus is drawn at ${Array.from(lines[1].values)}`);
  // Non-finite utilization on an OK read becomes a gap rather than Infinity.
  const infLines = canBusLines(1, canBusSeries([{state: [1, 1, 1], frac: [0.1, Infinity, 0.3]}]));
  assert.ok(Number.isNaN(infLines[0].values[1]));

  const B = 'hw/status/can_buses/';
  const buses = canBuses({
    'hw/status/can_bus_count': 2,
    [B + '0/read_state']: 0, [B + '0/utilization_frac']: 0,
    [B + '1/read_state']: 3, [B + '1/utilization_frac']: 0,
    [B + '1/bus_off_count']: 4
  });
  assert.deepEqual(buses.map(b => b.frac), [null, null]);
  assert.deepEqual(buses.map(canBusReading), ['not read', 'failed']);
  assert.equal(buses[1].busOff, 4);
});

// --- rendering -------------------------------------------------------------

test('the hardware panel omits counters the bridge never declared', () => {
  // A sparse studio: only battery_v exists; no counter is listed.
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'hw/status/battery_v': 12.0}, units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.ok(html.includes('12.00 V'));
  assert.ok(!html.includes('States received'));
  assert.ok(!html.includes('Commands sent'));
});

// REQ-OPS-20: a CAN bus whose read failed shows its state where an idle bus
// would show 0%, and each bus has its own row, slot 0 named "can_s2".
test('the hardware panel shows a failed CAN bus as failed, not as 0%', () => {
  const B = 'hw/status/can_buses/';
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/status/battery_v': 12.0, 'hw/status/can_bus_count': 2,
        [B + '0/read_state']: 1, [B + '0/utilization_frac']: 0.25,
        [B + '1/read_state']: 3, [B + '1/utilization_frac']: 0,
        [B + '1/bus_off_count']: 4
      },
      units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.ok(html.includes('>can_s2<'), html);
  assert.ok(html.includes('CAN bus 1'));
  assert.ok(html.includes('25%'));
  assert.ok(html.includes('can-unread">failed<'), 'the failed bus is not marked');
  assert.ok(!html.includes('>0%<'), 'the failed bus reads as an idle one');
});

// REQ-OPS-23: when the declared graph carries can_buses, the hardware panel's
// table and CAN utilization chart series label slots by configured bus name
// rather than "CAN bus N".
test('the hardware panel and chart label CAN buses from the declared graph', () => {
  const series = canBusSeries([
    {state: [1, 1, 1], frac: [0.1, 0.2, 0.3]},
    {state: [1, 1, 1], frac: [0.4, 0.5, 0.6]}
  ]);
  assert.deepEqual(
      canBusLines(2, series, ['can_s2', 'Shooter']).map(l => l.name),
      ['can_s2', 'Shooter']);
  assert.deepEqual(
      canBusLines(2, series).map(l => l.name),
      ['can_s2', 'CAN bus 1']);

  const B = 'hw/status/can_buses/';
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/status/battery_v': 12.0, 'hw/status/can_bus_count': 2,
        [B + '0/read_state']: 1, [B + '0/utilization_frac']: 0.15,
        [B + '1/read_state']: 1, [B + '1/utilization_frac']: 0.42
      },
      units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'},
    system: {
      declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'Shooter']}
    }
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.ok(html.includes('>can_s2<'), html);
  assert.ok(html.includes('>Shooter<'), html);
  assert.ok(!html.includes('CAN bus 1'), html);
});

// REQ-OPS-20 (TODO.md RT-28): the five UDP socket and incoming State loss
// counters on /hw/status appear in the Hardware panel's Counters table when
// declared by the bridge.
test('the hardware panel displays UDP socket and State loss counters', () => {
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/status/socket_send_failures_count': 3,
        'hw/status/socket_reopens_count': 1,
        'hw/status/state_sequence_gaps_count': 7,
        'hw/status/state_decode_failures_count': 2,
        'hw/status/socket_send_would_block_count': 4,
      },
      units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  for (const label of [
    'Socket send failures',
    'Socket reopens',
    'State sequence gaps',
    'State decode failures',
    'Socket send would-block',
  ]) {
    assert.ok(html.includes(label), `missing counter ${label}`);
  }
});

// REQ-OPS-20: when the bridge reports a protocol mismatch, the Hardware panel
// shows both the bridge's expected protocol_version_id and the observed
// mismatched_protocol_version_id with warning tone; when clear it shows the
// bridge's protocol version alone.
test('the hardware panel displays expected and observed mismatched protocol version', () => {
  const render = (channels: Record<string, number>) => {
    const studio = createStaticStudio({
      frames: [{
        stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels, units: {}, labels: {}
      }],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
    });
    return renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                   setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);
  };

  const mismatchHtml = render({
    'hw/status/protocol_version_id': 11,
    'hw/status/mismatched_protocol_version_id': 10,
    'hw/status/alert_error_protocol_mismatch': 1,
  });
  assert.match(mismatchHtml, /class="warn"[^>]*>.*mismatch \(expected 11, gateway 10\)/);

  const mismatchZeroHtml = render({
    'hw/status/protocol_version_id': 11,
    'hw/status/mismatched_protocol_version_id': 0,
    'hw/status/alert_error_protocol_mismatch': 1,
  });
  assert.match(mismatchZeroHtml, /class="warn"[^>]*>.*mismatch/);

  const okHtml = render({
    'hw/status/protocol_version_id': 11,
    'hw/status/mismatched_protocol_version_id': 0,
    'hw/status/alert_error_protocol_mismatch': 0,
  });
  assert.doesNotMatch(okHtml, /mismatch/);
  assert.match(okHtml, /<dt>Protocol<\/dt><dd>11<\/dd>/);
});

// REQ-OPS-36, REQ-OPS-37: non-finite /hw/status samples (NaN, +/-Infinity) must
// render as unknown ('—'), never as false-positive yes/active/mismatch/"NaN V".
test('the hardware panel treats non-finite readings as unknown, never true or NaN', () => {
  for (const bad of [NaN, Infinity, -Infinity]) {
    const studio = createStaticStudio({
      frames: [{
        stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels: {
          'hw/status/battery_v': bad,
          'hw/status/brownout': bad,
          'hw/status/health_valid': bad,
          'hw/status/configured': bad,
          'hw/status/subsystem_count': bad,
          'hw/status/protocol_version_id': 11,
          'hw/status/mismatched_protocol_version_id': bad,
          'hw/status/alert_error_protocol_mismatch': bad,
          'hw/status/state_age_us': bad,
          'hw/status/clock_offset_us': bad,
          'hw/status/clock_offset_spread_us': bad,
          'hw/status/clock_offset_valid': bad,
          'hw/status/states_received_count': bad
        },
        units: {}, labels: {}
      }],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
    });
    const html = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                   setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);
    const text = html.replace(/<[^>]*>/g, '|');
    assert.doesNotMatch(html, /NaN|Infinity/, `non-finite leaked for ${bad}: ${html}`);
    assert.doesNotMatch(html, /mismatch/, `false protocol mismatch for ${bad}`);
    assert.match(text, /Battery\|+—/, `battery for ${bad}`);
    assert.match(text, /Brownout\|+—/, `brownout for ${bad}`);
    assert.match(text, /Health valid\|+—/, `health_valid for ${bad}`);
    assert.match(text, /Config acknowledged\|+—/, `configured for ${bad}`);
    assert.match(text, /Subsystems\|+—/, `subsystem_count for ${bad}`);
    assert.match(text, /State age\|+—/, `state_age_us for ${bad}`);
    assert.match(text, /Offset\|+—/, `clock_offset_us for ${bad}`);
    assert.match(text, /Spread\|+—/, `clock_offset_spread_us for ${bad}`);
    assert.match(text, /Valid\|+—/, `clock_offset_valid for ${bad}`);
    assert.match(html, /brownout \(unknown\)/, `brownout chart note for ${bad}`);
    assert.doesNotMatch(text, /(Brownout|Health valid|Config acknowledged|Valid)\|+yes/,
                        `non-finite rendered as yes for ${bad}`);
  }
});

// REQ-OPS-20, REQ-OPS-23: Power and Link charts sit inside dedicated chart frames
// and Clock/limit notes use padded card-note containers; hardware.css prevents
// CSS Grid auto-row squishing and narrow-viewport horizontal overflow.
test('hardware panel uses dedicated chart frames, padded card notes, and non-collapsing grid CSS', () => {
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/status/battery_v': 12.2,
        'hw/status/brownout': 0,
        'hw/status/health_valid': 1,
        'hw/status/configured': 1,
        'hw/status/state_age_us': 2000,
        'hw/status/clock_offset_us': 500000,
        'hw/status/clock_offset_spread_us': 250,
        'hw/status/clock_offset_valid': 1,
      },
      units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000', clock_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  // Dedicated non-overlapping chart containers for Power and Link graphs.
  assert.ok(html.includes('class="hw-chart-frame"'), 'expected dedicated .hw-chart-frame wrappers');
  // Clock explanation note sits in a dedicated padded card-note container (never unpadded).
  assert.ok(html.includes('class="hw-card-note"'), 'expected dedicated .hw-card-note container');
  assert.ok(html.includes('maps the gateway boot clock onto the node clock'), html);

  const css = fs.readFileSync(
      path.resolve(import.meta.dirname, '../src/panels/hardware/hardware.css'), 'utf8');
  assert.match(css, /grid-auto-rows:\s*max-content/,
               'hardware grid must set grid-auto-rows: max-content so cards do not squish');
  assert.match(css, /minmax\(\s*min\(/,
               'hardware grid must clamp minmax column width to 100% for 375px viewports');
  assert.match(css, /\.hardware\s+\.stat-list[\s\S]*flex-shrink:\s*0/,
               'hardware stat-list must not shrink beneath its rows');
});

// REQ-OPS-20, REQ-OPS-23: stale /hw/status readings surface age warnings while
// absent channels remain "—" without false STALE markers.
test('hardware panel marks stale /hw/status telemetry with age and keeps absent channels clean', () => {
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'hw/status/battery_v': 11.8},
      units: {'hw/status/battery_v': 'V'},
      labels: {}
    }],
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1000000000', clock_ns: '4000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.match(html, /STALE · 1 channel/, 'expected FreshnessNotice for stale battery_v');
  assert.match(html, /3\.00 s old|3 s old/, 'expected stale age in FreshnessNotice');
  // Absent brownout channel must not be marked STALE.
  assert.match(html, /<dt>Brownout<\/dt><dd>—<\/dd>/, html);
});
