// Field panel tests: the pure geometry helpers (ellipse from stds, staleness
// fade, follow viewport, zoom), config parsing, the rendered camera layer
// when a camera's uncertainty or heading is missing, recorded channel
// filtering, and series window bounds.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {chassisReading} from '../src/data/freshness';
import {RecordedSource, type ReviewClock} from '../src/data/recorded';
import type {FetchLike, ReviewBounds} from '../src/data/review';
import {createStaticStudio, type Studio, StudioProvider} from '../src/data/studio';
import type {ChannelInfo} from '../src/data/types';
import {fieldPanel} from '../src/panels/field';
import {
  FIELD_HEIGHT_PX,
  FIELD_WIDTH_PX,
  PX_PER_M,
  followViewport,
  stalenessFade,
  uncertaintyEllipse,
  wholeFieldViewport,
  zoomViewport
} from '../src/panels/field/geometry';

// --- pure geometry ----------------------------------------------------------

test('uncertaintyEllipse scales standard deviations to radii', () => {
  assert.deepEqual(uncertaintyEllipse(0.1, 0.2), {rx: 0.1, ry: 0.2});
  assert.deepEqual(uncertaintyEllipse(0.1, 0.2, 2), {rx: 0.2, ry: 0.4});
  // Non-finite or negative stds collapse to a zero-radius dot.
  assert.deepEqual(uncertaintyEllipse(NaN, -1), {rx: 0, ry: 0});
  assert.deepEqual(uncertaintyEllipse(Infinity, 0.5), {rx: 0, ry: 0.5});
});

test('stalenessFade is 1 fresh, 0 at max age, clamps future skew', () => {
  assert.equal(stalenessFade(1000, 1000), 1);
  assert.equal(stalenessFade(0, 1e9), 0);
  assert.equal(stalenessFade(0, 5e8), 0.5);
  assert.equal(stalenessFade(0, 1.5e9), 0);
  // A future sample (clock skew) reads fresh, not over-faded.
  assert.equal(stalenessFade(2000, 1000), 1);
  // Decimal-string timestamps are accepted.
  assert.equal(stalenessFade('1000000000', '1500000000'), 0.5);
});

test('followViewport is a 4 m window centred on the robot, clamped', () => {
  const vp = followViewport({x: 8, y: 4}, 4);
  assert.equal(vp.width, 4 * PX_PER_M);
  assert.equal(vp.height, 4 * PX_PER_M);
  // Centre maps to the robot: midpoint of the viewport is the robot's pixel.
  assert.equal(vp.x + vp.width / 2, 8 * PX_PER_M);
  assert.equal(vp.y + vp.height / 2, FIELD_HEIGHT_PX - 4 * PX_PER_M);
  // At the blue-origin corner the window is clamped inside the field.
  const corner = followViewport({x: 0, y: 0}, 4);
  assert.ok(corner.x >= 0);
  assert.ok(corner.y >= 0);
  assert.ok(corner.x + corner.width <= FIELD_WIDTH_PX);
  assert.ok(corner.y + corner.height <= FIELD_HEIGHT_PX);
});

test('zoomViewport scales the viewport; non-positive factors are a no-op', () => {
  const whole = wholeFieldViewport();
  const zoomed = zoomViewport(whole, 2, 0, 0);
  assert.equal(zoomed.width, whole.width * 2);
  assert.equal(zoomed.height, whole.height * 2);
  assert.deepEqual(zoomViewport(whole, 0, 1, 1), whole);
});

// --- config -----------------------------------------------------------------

test('field config parsing falls back field by field', () => {
  assert.deepEqual(fieldPanel.parseConfig(null), fieldPanel.defaultConfig);
  assert.deepEqual(fieldPanel.parseConfig('nope'), fieldPanel.defaultConfig);
  assert.deepEqual(
      fieldPanel.parseConfig(fieldPanel.defaultConfig), fieldPanel.defaultConfig);
  const parsed = fieldPanel.parseConfig({
    layers: {trail: false, truth: true, velocity: 'x'},
    trailSeconds: -3,
    follow: true
  });
  assert.equal(parsed.layers.trail, false);
  assert.equal(parsed.layers.truth, true);
  assert.equal(parsed.layers.cameras, true);   // untouched fallback
  assert.equal(parsed.layers.velocity, true);  // non-bool falls back
  assert.equal(parsed.trailSeconds, 0.5);      // clamped to a positive floor
  assert.equal(parsed.follow, true);
  assert.equal(fieldPanel.parseConfig({trailSeconds: 1e300}).trailSeconds, 3600);
  assert.equal(fieldPanel.parseConfig({trailSeconds: Infinity}).trailSeconds,
               fieldPanel.defaultConfig.trailSeconds);
});

// --- rendering --------------------------------------------------------------

const POSE_EST = 'pose_estimator/state';
const CAM = (name: string) => `${name}/state`;
const T0 = 1000000000000000000n;

function frame(seq: number): Snapshot {
  const tNs = T0 + BigInt(seq) * 20000000n;
  const t = Number(tNs);
  const channels: Record<string, number> = {
    [`${POSE_EST}/pose/x_m`]: 2 + seq * 0.1,
    [`${POSE_EST}/pose/y_m`]: 3 + seq * 0.05,
    [`${POSE_EST}/pose/yaw_rad`]: 0.2 + seq * 0.02,
    [`${POSE_EST}/velocity/vx_mps`]: 1.0,
    [`${POSE_EST}/velocity/vy_mps`]: 0.5,
    [`${POSE_EST}/velocity/omega_radps`]: 0.1,
    [`${POSE_EST}/valid`]: 1,
    [`${POSE_EST}/observation_accepted_count`]: 10 + seq,
    [`${POSE_EST}/observation_rejected_count`]: 1,
    [`${POSE_EST}/sample_time_ns`]: t,
    'sim/state/pose/x_m': 2 + seq * 0.1 + 0.05,
    'sim/state/pose/y_m': 3 + seq * 0.05 - 0.03,
    'sim/state/pose/yaw_rad': 0.2 + seq * 0.02 + 0.01,
    'derived/pose_error_m': 0.06,
    'derived/heading_error_deg': 0.5,
    [`${CAM('front_left_camera')}/pose/x_m`]: 2.1,
    [`${CAM('front_left_camera')}/pose/y_m`]: 3.05,
    [`${CAM('front_left_camera')}/pose/yaw_rad`]: 0.22,
    [`${CAM('front_left_camera')}/x_std_m`]: 0.08,
    [`${CAM('front_left_camera')}/y_std_m`]: 0.1,
    [`${CAM('front_left_camera')}/yaw_std_rad`]: 0.05,
    [`${CAM('front_left_camera')}/tag_count`]: 4,
    [`${CAM('front_left_camera')}/valid`]: 1,
    [`${CAM('front_left_camera')}/sample_time_ns`]: t,
    [`${CAM('front_right_camera')}/pose/x_m`]: 2.0,
    [`${CAM('front_right_camera')}/pose/y_m`]: 2.95,
    [`${CAM('front_right_camera')}/pose/yaw_rad`]: 0.2,
    [`${CAM('front_right_camera')}/x_std_m`]: 0.05,
    [`${CAM('front_right_camera')}/y_std_m`]: 0.07,
    [`${CAM('front_right_camera')}/yaw_std_rad`]: 0.04,
    [`${CAM('front_right_camera')}/tag_count`]: 2,
    [`${CAM('front_right_camera')}/valid`]: 1,
    // Half a second stale: still visible, at half opacity.
    [`${CAM('front_right_camera')}/sample_time_ns`]: t - 0.5e9
  };
  return {
    stream_id: 's1',
    sequence_id: String(seq),
    timestamp_ns: tNs.toString(),
    dictionary_id: 1,
    chassis: {x: 2 + seq * 0.1, y: 3 + seq * 0.05, z: 0, roll: 0, pitch: 0,
              yaw: 0.2 + seq * 0.02},
    channels,
    units: Object.fromEntries(Object.keys(channels).map(k => [k, ''])),
    labels: {}
  };
}

test('the drawn chassis pose is stale once its frame is a second behind the clock', () => {
  const last = frame(3);
  const at = (clock_ns: string|null) =>
      chassisReading(last, {cursor_ns: last.timestamp_ns, clock_ns});
  const after = (ns: bigint) => (BigInt(last.timestamp_ns) + ns).toString();
  assert.deepEqual(at(after(999_999_999n)), {pose: last.chassis, stale: false});
  // Telemetry stopped: the cursor holds the last frame while the clock runs on.
  assert.deepEqual(at(after(1_000_000_000n)), {pose: last.chassis, stale: true});
  // No current time known: the last pose is not current either.
  assert.equal(at(null)?.stale, true);
  // A frame without a valid pose draws no chassis at all.
  const invalid = {...last, channels: {...last.channels, 'pose/valid': 0}};
  assert.equal(chassisReading(invalid, {cursor_ns: last.timestamp_ns}), null);
});

function renderField(studio: Studio): string {
  return renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <fieldPanel.component config={fieldPanel.defaultConfig}
                              setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
}

test('camera position survives missing uncertainty and heading without inventing them', () => {
  const renderCamera = (omit: string[]) => {
    const sample = frame(0);
    for (const name of Object.keys(sample.channels)) {
      if (name.startsWith('front_right_camera/')) {
        delete sample.channels[name];
        delete sample.units[name];
      } else if (omit.some(leaf => name === `front_left_camera/state/${leaf}`)) {
        sample.channels[name] = NaN;
      }
    }
    return renderField(createStaticStudio({
      frames: [sample], playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns}
    }));
  };
  // These SVG primitives are the actual uncertainty / direction visualisations,
  // not styling hooks. The observation's position marker must remain.
  const complete = renderCamera([]);
  const missing = renderCamera(['x_std_m', 'y_std_m', 'pose/yaw_rad']);
  assert.equal((complete.match(/<ellipse\b/g) ?? []).length, 1);
  assert.equal((missing.match(/<ellipse\b/g) ?? []).length, 0);
  assert.equal((complete.match(/<path\b/g) ?? []).length -
               (missing.match(/<path\b/g) ?? []).length, 1);
  assert.equal((complete.match(/<circle\b/g) ?? []).length,
               (missing.match(/<circle\b/g) ?? []).length);
});

// The field's convention: blue origin at bottom-left, +x right, +y up, yaw
// counter-clockwise from +x; SVG y grows down. A robot at (3.2 m, 4.1 m) is
// centred at (160, 403.45 - 205) = (160, 198.45) px, and its heading arrow's
// tip, 30 px out along the yaw, is hand-computed below. Each case fails if the
// yaw's sign flips (the tip mirrors about the x axis) or x and y swap.
test('the Field panel draws the chassis at its pose, pointing along its yaw', () => {
  const cases: [number, number, number][] = [
    [30, 160 + 25.981, 198.45 - 15],     // up and right
    [-120, 160 - 15, 198.45 + 25.981],   // down and left
  ];
  for (const [yawDeg, tipX, tipY] of cases) {
    const tNs = '1000000000';
    const html = renderField(createStaticStudio({
      frames: [{stream_id: 's1', sequence_id: '0', timestamp_ns: tNs, dictionary_id: 1,
                chassis: {x: 3.2, y: 4.1, z: 0, roll: 0, pitch: 0,
                          yaw: yawDeg * Math.PI / 180},
                channels: {}, units: {}, labels: {}}],
      playback: {mode: 'PAUSED', cursor_ns: tNs}
    }));
    const robots = [...html.matchAll(
        /transform="translate\(([^ ]+) ([^)]+)\) rotate\(([^)]+)\)">(.*?)<\/g>/g)];
    assert.equal(robots.length, 1, 'one robot, the chassis');
    const [, tx, ty, angle, body] = robots[0];
    assert.match(body, /<path d="M 0 0 H 30 /, 'the arrow points along local +x');
    // SVG's rotate(a) maps the local (30, 0) to (30 cos a, 30 sin a).
    const a = Number(angle) * Math.PI / 180;
    const tip = [Number(tx) + 30 * Math.cos(a), Number(ty) + 30 * Math.sin(a)];
    assert.ok(Math.abs(tip[0] - tipX) < 1e-3 && Math.abs(tip[1] - tipY) < 1e-3,
              `yaw ${yawDeg} deg: tip at ${tip}, expected ${tipX},${tipY}`);
  }
});

// A camera observation's heading tick at yaw +90 deg points up the screen.
test('a camera observation\'s heading tick points along its yaw', () => {
  const sample = frame(0);
  for (const name of Object.keys(sample.channels))
    if (name.startsWith('front_right_camera/')) delete sample.channels[name];
  sample.channels['front_left_camera/state/pose/yaw_rad'] = Math.PI / 2;
  const html = renderField(createStaticStudio({
    frames: [sample], playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns}
  }));
  // At (2.1 m, 3.05 m): (105, 403.45 - 152.5) px, the tick 11 px long.
  const tick = /<path d="M ([^ ]+) ([^ ]+) L ([^ ]+) ([^ "]+)"/.exec(html)!;
  const [x0, y0, x1, y1] = tick.slice(1).map(Number);
  assert.ok(Math.abs(x0 - 105) < 1e-9 && Math.abs(y0 - 250.95) < 1e-9);
  assert.ok(Math.abs(x1 - 105) < 1e-9 && Math.abs(y1 - 239.95) < 1e-9,
            `tick ends at ${x1},${y1}`);
});

// --- recorded playback & window bounds --------------------------------------

const REVIEW_SERVER = 'http://review.test';
const REVIEW_BOUNDS: ReviewBounds = {
  start_ns: '1000000000',
  end_ns: '11000000000',
  origin_wall_ns: '0',
  max_series_values: 262_144,
  max_series_channels: 256,
  gaps: []
};
const STATIC_CLOCK: ReviewClock = {now: () => 0, every: () => () => {}};

function seriesBuffer(columns: {
  t: number[]; min: number[]; max: number[]; last: number[]; count: number[];
}[]): ArrayBuffer {
  const buckets = columns[0]?.t.length ?? 0;
  const view = new DataView(new ArrayBuffer(8 + columns.length * buckets * 36));
  view.setUint32(0, columns.length, true);
  view.setUint32(4, buckets, true);
  let at = 8;
  for (const c of columns) {
    for (const column of [c.t, c.min, c.max, c.last])
      for (const v of column) view.setFloat64((at += 8) - 8, v, true);
    for (const v of c.count) view.setUint32((at += 4) - 4, v, true);
  }
  return view.buffer;
}

const flush = async () => {
  await new Promise<void>(resolve => setImmediate(resolve));
  await new Promise<void>(resolve => setImmediate(resolve));
};

test('recorded field panel filters absent sim/camera channels and survives minimal cameras', async () => {
  // Real-robot recording: no sim/state/pose/* channels, and a minimal camera
  // declaring only the discovery triad (pose/x_m, x_std_m, tag_count)
  // without pose/y_m or valid.
  const names = [
    `${POSE_EST}/pose/x_m`,
    `${POSE_EST}/pose/y_m`,
    `${POSE_EST}/pose/yaw_rad`,
    `${POSE_EST}/valid`,
    `${POSE_EST}/observation_accepted_count`,
    `${CAM('front_camera')}/pose/x_m`,
    `${CAM('front_camera')}/x_std_m`,
    `${CAM('front_camera')}/tag_count`
  ];
  const present = new Set(names);
  const channels: ChannelInfo[] = names.map(name => ({name, unit: '', labels: []}));
  const requestedChannels: string[] = [];

  const fetchFn: FetchLike = async url => {
    const parsed = new URL(url);
    if (parsed.pathname.endsWith('/snapshot')) {
      const tNs = parsed.searchParams.get('t_ns') ?? REVIEW_BOUNDS.start_ns;
      return new Response(JSON.stringify({
        t_ns: tNs,
        channels: {
          [`${POSE_EST}/pose/x_m`]: {value: 2, sample_ns: tNs},
          [`${POSE_EST}/pose/y_m`]: {value: 3, sample_ns: tNs},
          [`${POSE_EST}/pose/yaw_rad`]: {value: 0.2, sample_ns: tNs},
          [`${POSE_EST}/valid`]: {value: 1, sample_ns: tNs},
          [`${CAM('front_camera')}/pose/x_m`]: {value: 2.1, sample_ns: tNs}
        }
      }), {status: 200});
    }
    if (parsed.pathname.endsWith('/series')) {
      const cols = (parsed.searchParams.get('c') ?? '').split(',').filter(Boolean);
      requestedChannels.push(...cols);
      if (cols.some(c => !present.has(c))) {
        return new Response('unknown channel', {status: 404});
      }
      const t = Number(REVIEW_BOUNDS.start_ns) + 2_000_000_000;
      return new Response(seriesBuffer(cols.map(() => (
          {t: [t], min: [2], max: [2], last: [2], count: [1]}))), {status: 200});
    }
    return new Response('not found', {status: 404});
  };

  const recorded = new RecordedSource(
      REVIEW_SERVER, 'real-robot', channels, REVIEW_BOUNDS, fetchFn, STATIC_CLOCK);
  recorded.seek('3000000000');
  const studio = createStaticStudio();
  studio.openRecorded(recorded);
  try {
    // First render queues series fetches for present channels only.
    renderField(studio);
    await flush();
    // Second render reads the fetched camera series (px populated, py/valid absent).
    const html = renderField(studio);
    assert.ok(requestedChannels.length > 0);
    for (const c of requestedChannels) {
      assert.ok(present.has(c), `requested channel absent from dictionary: ${c}`);
    }
    assert.ok(requestedChannels.includes(`${POSE_EST}/pose/x_m`));
    assert.ok(requestedChannels.includes(`${CAM('front_camera')}/pose/x_m`));
    assert.equal(recorded.error, '');
    assert.match(html, /X 2\.000 m/);
  } finally {
    studio.closeRecorded();
  }
});

test('RecordedSource.series guards huge and NaN window seconds against BigInt overflow', async () => {
  const ranges: {start: bigint; end: bigint}[] = [];
  const fetchFn: FetchLike = async url => {
    const parsed = new URL(url);
    if (parsed.pathname.endsWith('/snapshot')) {
      return new Response(JSON.stringify({
        t_ns: parsed.searchParams.get('t_ns') ?? REVIEW_BOUNDS.start_ns,
        channels: {}
      }), {status: 200});
    }
    if (parsed.pathname.endsWith('/series')) {
      ranges.push({
        start: BigInt(parsed.searchParams.get('start_ns')!),
        end: BigInt(parsed.searchParams.get('end_ns')!)
      });
      return new Response(seriesBuffer([
        {t: [5_000_000_000], min: [42], max: [42], last: [42], count: [1]}
      ]), {status: 200});
    }
    return new Response('not found', {status: 404});
  };

  const recorded = new RecordedSource(
      REVIEW_SERVER, 'window-bounds', [{name: 'x', unit: '', labels: []}],
      REVIEW_BOUNDS, fetchFn, STATIC_CLOCK);
  try {
    const huge = recorded.series(['x'], {seconds: 1e300}, '6000000000');
    const nanWin = recorded.series(['x'], {seconds: NaN}, '6000000000');
    assert.equal(huge.t0_ns, REVIEW_BOUNDS.start_ns);
    assert.equal(nanWin.t0_ns, REVIEW_BOUNDS.start_ns);
    await flush();
    const hugeAfter = recorded.series(['x'], {seconds: 1e300}, '6000000000');
    assert.equal(recorded.error, '');
    assert.equal(ranges.length, 2);
    const startBound = BigInt(REVIEW_BOUNDS.start_ns);
    const endBound = BigInt(REVIEW_BOUNDS.end_ns);
    for (const r of ranges) {
      assert.ok(r.start >= startBound && r.start <= r.end && r.end <= endBound);
    }
    assert.deepEqual([...hugeAfter.values.x], [42]);
  } finally {
    recorded.close();
  }
});
