// Field panel tests: the pure geometry helpers (ellipse from stds, staleness
// fade, follow viewport, zoom), config parsing, the field's outline from the
// session manifest's field and the grid-only view without one, the rendered
// camera layer when a camera's uncertainty or heading is missing, recorded
// channel filtering, and series window bounds.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act, useState} from 'react';
import {createRoot} from 'react-dom/client';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {
  POSE_OVERLAY_PALETTE,
  type PoseOverlayConfig,
} from '../src/data/arbitrary_poses';
import {
  type EnrichedAutoStateResponse,
  getAutoOverlayStore,
  resetAutoOverlayStoresForTest,
} from '../src/data/auto_overlay';
import {chassisReading} from '../src/data/freshness';
import type {FieldSize, SessionManifest} from '../src/data/manifest';
import {RecordedSource, type ReviewClock} from '../src/data/recorded';
import type {FetchLike, ReviewBounds} from '../src/data/review';
import {createStaticStudio, type Studio, StudioProvider} from '../src/data/studio';
import type {ChannelInfo} from '../src/data/types';
import {
  bodyVelocityToField,
  type FieldConfig,
  fieldPanel,
  robotFootprintPx,
} from '../src/panels/field';
import {
  PX_PER_M,
  followViewport,
  stalenessFade,
  uncertaintyEllipse,
  wholeFieldViewport,
  zoomViewport,
  type Viewport
} from '../src/panels/field/geometry';
import {fieldShapes} from '../src/panels/field/shapes';
import {floorOf, NO_FIELD_GRID_M} from '../src/panels/pose3d/floor';
import {
  changeControlValue,
  installDomShim,
  ShimHTMLElement,
} from './dom_shim';

// A field no game has, so a size built into the panel cannot pass for it:
// 500 by 250 px.
const FIELD: FieldSize = {length_m: 10, width_m: 5};
const FIELD_W_PX = 500, FIELD_H_PX = 250;
// The field on the canvas: centred on the origin.
const FIELD_RECT_PX = {x: -FIELD_W_PX / 2, y: -FIELD_H_PX / 2, width: FIELD_W_PX, height: FIELD_H_PX};

// A session manifest carrying `field`, or none.
const sessionWith = (field: FieldSize|null): SessionManifest => ({
  session_id: '1', config_path: '/robot.toml', config_sha256: '', output_dir: '/s',
  simulation: true, start_wall_ns: '0', end_wall_ns: '0', nodes: [],
  ...(field ? {field} : {})
});

// Whether `outer` holds all of `inner`.
const encloses = (outer: Viewport, inner: Viewport) =>
    outer.x <= inner.x && outer.y <= inner.y &&
    outer.x + outer.width >= inner.x + inner.width &&
    outer.y + outer.height >= inner.y + inner.height;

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

// REQ-DEV-51
test('followViewport is a 4 m window centred on the robot, clamped to the field if any', () => {
  const vp = followViewport({x: 1, y: 0.25}, FIELD, 4);
  assert.equal(vp.width, 4 * PX_PER_M);
  assert.equal(vp.height, 4 * PX_PER_M);
  // Centre maps to the robot: midpoint of the viewport is the robot's pixel.
  assert.equal(vp.x + vp.width / 2, 1 * PX_PER_M);
  assert.equal(vp.y + vp.height / 2, -0.25 * PX_PER_M);
  // At any corner the window is clamped inside the field.
  for (const [sx, sy] of [[-1, -1], [-1, 1], [1, -1], [1, 1]]) {
    const corner = followViewport({x: sx * 5, y: sy * 2.5}, FIELD, 4);
    assert.ok(corner.x >= -FIELD_W_PX / 2);
    assert.ok(corner.y >= -FIELD_H_PX / 2);
    assert.ok(corner.x + corner.width <= FIELD_W_PX / 2);
    assert.ok(corner.y + corner.height <= FIELD_H_PX / 2);
  }
  // With no field nothing bounds it: centred on the robot wherever it is,
  // the flip about y = 0.
  const free = followViewport({x: 30, y: -12}, null, 4);
  assert.deepEqual([free.x + free.width / 2, free.y + free.height / 2],
                   [30 * PX_PER_M, 12 * PX_PER_M]);
});

// REQ-DEV-51
test('followViewport centres the window in each axis the field is smaller than it', () => {
  const centre = (vp: {x: number; y: number; width: number; height: number}) =>
      [vp.x + vp.width / 2, vp.y + vp.height / 2];
  // A 2 by 2 field inside a 4 m window: centred on the field's middle,
  // the origin, wherever the robot is.
  const small: FieldSize = {length_m: 2, width_m: 2};
  for (const robot of [{x: -1, y: -1}, {x: 1, y: 1}, {x: -0.7, y: 0.8}]) {
    assert.deepEqual(centre(followViewport(robot, small, 4)),
                     [0, 0], JSON.stringify(robot));
  }
  // A 10 by 3 field: x follows the robot, clamped to the field; y, narrower
  // than the window, is centred on 0 m.
  const long: FieldSize = {length_m: 10, width_m: 3};
  assert.deepEqual(centre(followViewport({x: 0.5, y: -1.5}, long, 4)),
                   [0.5 * PX_PER_M, 0]);
  assert.deepEqual(centre(followViewport({x: -4.5, y: 1.5}, long, 4)),
                   [-3 * PX_PER_M, 0]);
  assert.deepEqual(centre(followViewport({x: 4.9, y: -0.5}, long, 4)),
                   [3 * PX_PER_M, 0]);
});

// REQ-DEV-51
test('the 3D viewport floor is the field, orbited about its middle, or with none no slab', () => {
  assert.deepEqual(floorOf(FIELD),
                   {slab: {length_m: 10, width_m: 5}, grid_m: 10, centre: [0, 0]});
  assert.deepEqual(floorOf(null), {slab: null, grid_m: NO_FIELD_GRID_M, centre: [0, 0]});
});

// REQ-DEV-51
test('the whole view is the field and its margin, or with none the data shown', () => {
  const whole = wholeFieldViewport(FIELD);
  assert.ok(encloses(whole, FIELD_RECT_PX));
  assert.ok(whole.width < FIELD_W_PX + 100 && whole.height < FIELD_H_PX + 100,
            `the field fills its view: ${JSON.stringify(whole)}`);
  // No field: the box around the data, in canvas units (y flipped about 0).
  const data = [{x: 30, y: -12}, {x: 41, y: -3}];
  const fitted = wholeFieldViewport(null, data);
  assert.ok(encloses(fitted, {x: 1500, y: 150, width: 550, height: 450}),
            JSON.stringify(fitted));
  assert.ok(fitted.width < 550 + 100 && fitted.height < 450 + 100, JSON.stringify(fitted));
  // One pose, or none, still has a box of some metres, not a point.
  for (const few of [[{x: 30, y: -12}], []]) {
    const vp = wholeFieldViewport(null, few);
    assert.ok(vp.width >= 2 * PX_PER_M && vp.height >= 2 * PX_PER_M, JSON.stringify(vp));
    for (const p of few)
      assert.ok(encloses(vp, {x: p.x * PX_PER_M, y: -p.y * PX_PER_M, width: 0, height: 0}));
  }
});

test('zoomViewport scales the viewport; non-positive factors are a no-op', () => {
  const whole = wholeFieldViewport(FIELD);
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

function renderField(studio: Studio, config: FieldConfig = fieldPanel.defaultConfig): string {
  return renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <fieldPanel.component config={config}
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

// The field's convention: origin at the centre, +x right (blue), +y up, yaw
// counter-clockwise from +x, the same for either alliance (the panel has no
// alliance flip or mirror); SVG y grows down. `canvas` is that field-to-canvas
// map, written here rather than taken from geometry.ts, and a drawn heading
// must point from the drawn position toward canvas(x + cos yaw, y + sin yaw).
// A yaw sign flip, a lost y flip, a degrees/radians slip or a cos/sin swap
// each turns it away.
// The tests below draw on FIELD, whose far edge (y = 5 m) is canvas y 0.
const canvas = (x: number, y: number) => [x * PX_PER_M, -y * PX_PER_M];

// Headings on both sides of zero: the axes, just either side of zero, the
// +/-pi wrap, and seeded values over two turns each way.
function headings(): number[] {
  const fixed = [0, 1e-3, -1e-3, Math.PI / 2, -Math.PI / 2, Math.PI, -Math.PI,
                 Math.PI / 6, -2 * Math.PI / 3];
  let s = 0x7e5774;
  const generated = Array.from({length: 24}, () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return (s / 2 ** 32 - 0.5) * 8 * Math.PI;
  });
  return [...fixed, ...generated];
}

// The unit vector from `from` to `to`, and the distance.
function direction(from: number[], to: number[]): {u: number[]; length: number} {
  const d = [to[0] - from[0], to[1] - from[1]];
  const length = Math.hypot(d[0], d[1]);
  return {u: [d[0] / length, d[1] / length], length};
}

function assertNear(drawn: number[], expected: number[], what: string) {
  assert.ok(Math.abs(drawn[0] - expected[0]) < 1e-9 && Math.abs(drawn[1] - expected[1]) < 1e-9,
            `${what}: drawn ${drawn}, expected ${expected}`);
}

// A robot at (3.2 m, 4.1 m) is centred at (160, 250 - 205) = (160, 45)
// px; its heading arrow's tip, 30 px out along the yaw, is hand-computed for
// +30 and -120 deg, and for every heading of `headings()` the arrow points
// along the field's yaw mapped onto the canvas.
test('the Field panel draws the chassis at its pose, pointing along its yaw', () => {
  const drawnArrow = (yaw: number) => {
    const tNs = '1000000000';
    const html = renderField(createStaticStudio({
      frames: [{stream_id: 's1', sequence_id: '0', timestamp_ns: tNs, dictionary_id: 1,
                chassis: {x: 3.2, y: 4.1, z: 0, roll: 0, pitch: 0, yaw},
                channels: {}, units: {}, labels: {}}],
      playback: {mode: 'PAUSED', cursor_ns: tNs}, manifest: sessionWith(FIELD)
    }));
    const robots = [...html.matchAll(
        /transform="translate\(([^ ]+) ([^)]+)\) rotate\(([^)]+)\)">(.*?)<\/g>/g)];
    assert.equal(robots.length, 1, 'one robot, the chassis');
    const [, tx, ty, angle, body] = robots[0];
    assert.match(body, /<path d="M 0 0 H 30 /, 'the arrow points along local +x');
    // SVG's rotate(a) maps the local (30, 0) to (30 cos a, 30 sin a).
    const a = Number(angle) * Math.PI / 180;
    const centre = [Number(tx), Number(ty)];
    return {centre, tip: [centre[0] + 30 * Math.cos(a), centre[1] + 30 * Math.sin(a)]};
  };
  const cases: [number, number, number][] = [
    [30, 160 + 25.981, -205 - 15],     // up and right
    [-120, 160 - 15, -205 + 25.981],   // down and left
  ];
  for (const [yawDeg, tipX, tipY] of cases) {
    const {tip} = drawnArrow(yawDeg * Math.PI / 180);
    assert.ok(Math.abs(tip[0] - tipX) < 1e-3 && Math.abs(tip[1] - tipY) < 1e-3,
              `yaw ${yawDeg} deg: tip at ${tip}, expected ${tipX},${tipY}`);
  }
  for (const yaw of headings()) {
    const {centre, tip} = drawnArrow(yaw);
    assertNear(centre, canvas(3.2, 4.1), `yaw ${yaw} rad: centre`);
    const ahead = canvas(3.2 + Math.cos(yaw), 4.1 + Math.sin(yaw));
    assertNear(direction(centre, tip).u, direction(centre, ahead).u, `yaw ${yaw} rad: arrow`);
  }
});

// A camera observation's heading tick at yaw +90 deg points up the screen,
// and for every heading of `headings()` it runs 11 px along the field's yaw
// mapped onto the canvas.
test('a camera observation\'s heading tick points along its yaw', () => {
  const drawnTick = (yaw: number) => {
    const sample = frame(0);
    for (const name of Object.keys(sample.channels))
      if (name.startsWith('front_right_camera/')) delete sample.channels[name];
    sample.channels['front_left_camera/state/pose/yaw_rad'] = yaw;
    const html = renderField(createStaticStudio({
      frames: [sample], playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns},
      manifest: sessionWith(FIELD)
    }));
    const tick = /<path d="M ([^ ]+) ([^ ]+) L ([^ ]+) ([^ "]+)"/.exec(html)!;
    const [x0, y0, x1, y1] = tick.slice(1).map(Number);
    return {from: [x0, y0], to: [x1, y1]};
  };
  // At (2.1 m, 3.05 m): (105, -152.5) px, the tick 11 px long.
  const up = drawnTick(Math.PI / 2);
  assertNear(up.from, [105, -152.5], 'tick start');
  assertNear(up.to, [105, -163.5], 'tick end');
  for (const yaw of headings()) {
    const {from, to} = drawnTick(yaw);
    assertNear(from, canvas(2.1, 3.05), `yaw ${yaw} rad: tick start`);
    const ahead = canvas(2.1 + Math.cos(yaw), 3.05 + Math.sin(yaw));
    const drawn = direction(from, to);
    assert.ok(Math.abs(drawn.length - 11) < 1e-9, `yaw ${yaw} rad: tick ${drawn.length} px`);
    assertNear(drawn.u, direction(from, ahead).u, `yaw ${yaw} rad: tick`);
  }
});

// PoseEstimate publishes velocity.{vx_mps, vy_mps} in robot-body frame (+x
// forward, +y left); the Field panel must rotate it by chassis.yaw into
// WPILib NWU field frame before plotting the velocity arrow.
test('the Field panel rotates robot-body velocity by chassis yaw into field frame', () => {
  const drawnVelocity = (yaw: number, vx: number, vy: number) => {
    const sample = frame(0);
    sample.chassis = {x: 2.0, y: 3.0, z: 0, roll: 0, pitch: 0, yaw};
    sample.channels[`${POSE_EST}/pose/x_m`] = 2.0;
    sample.channels[`${POSE_EST}/pose/y_m`] = 3.0;
    sample.channels[`${POSE_EST}/pose/yaw_rad`] = yaw;
    sample.channels[`${POSE_EST}/velocity/vx_mps`] = vx;
    sample.channels[`${POSE_EST}/velocity/vy_mps`] = vy;
    const html = renderField(createStaticStudio({
      frames: [sample], playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns},
      manifest: sessionWith(FIELD)
    }));
    const line = /<line x1="([^"]+)" y1="([^"]+)" x2="([^"]+)" y2="([^"]+)"[^>]*marker-end="url\(#velocity-arrow\)"/
        .exec(html);
    assert.ok(line, 'expected velocity arrow line');
    const [x1, y1, x2, y2] = line.slice(1).map(Number);
    return {from: [x1, y1], to: [x2, y2]};
  };

  // At yaw = 0, body velocity (1, 0.5) maps unchanged to field delta (1, 0.5).
  const atZero = drawnVelocity(0, 1.0, 0.5);
  assertNear(atZero.from, canvas(2.0, 3.0), 'yaw 0: velocity start');
  assertNear(atZero.to, canvas(3.0, 3.5), 'yaw 0: velocity end (1, 0.5)');

  // At yaw = pi/2 (facing field +Y), robot-forward (1, 0) points along field +Y (0, 1).
  const atHalfPiForward = drawnVelocity(Math.PI / 2, 1.0, 0.0);
  assertNear(atHalfPiForward.from, canvas(2.0, 3.0), 'yaw pi/2 forward: velocity start');
  assertNear(atHalfPiForward.to, canvas(2.0, 4.0), 'yaw pi/2 forward: velocity end (0, 1)');

  // At yaw = pi/2, robot-left (0, 1) points along field -X (-1, 0).
  const atHalfPiLeft = drawnVelocity(Math.PI / 2, 0.0, 1.0);
  assertNear(atHalfPiLeft.from, canvas(2.0, 3.0), 'yaw pi/2 left: velocity start');
  assertNear(atHalfPiLeft.to, canvas(1.0, 3.0), 'yaw pi/2 left: velocity end (-1, 0)');

  // For every heading, body velocity (1, 0.5) rotates by R(yaw) into field frame.
  for (const yaw of headings()) {
    const {from, to} = drawnVelocity(yaw, 1.0, 0.5);
    const fieldVx = Math.cos(yaw) * 1.0 - Math.sin(yaw) * 0.5;
    const fieldVy = Math.sin(yaw) * 1.0 + Math.cos(yaw) * 0.5;
    assertNear(from, canvas(2.0, 3.0), `yaw ${yaw} rad: velocity start`);
    assertNear(to, canvas(2.0 + fieldVx, 3.0 + fieldVy), `yaw ${yaw} rad: velocity end`);
  }

  // Non-finite velocity or heading fails closed to null.
  assert.equal(bodyVelocityToField(NaN, 0, 0), null);
  assert.equal(bodyVelocityToField(1, Infinity, 0), null);
  assert.equal(bodyVelocityToField(1, 0, NaN), null);
});

// The panel's viewBox and its outline rectangle (class field-outline), if
// drawn.
function drawnView(html: string): {view: Viewport; outline: Viewport|null;
                                   grid: boolean; axes: boolean} {
  const box = /<svg[^>]* viewBox="([^"]+)"/.exec(html);
  assert.ok(box, 'the panel draws an svg with a viewBox');
  const [x, y, width, height] = box[1].split(' ').map(Number);
  const rect = /<rect class="field-outline" x="([^"]+)" y="([^"]+)" width="([^"]+)" height="([^"]+)"/.exec(html);
  return {
    view: {x, y, width, height},
    outline: rect ? {x: Number(rect[1]), y: Number(rect[2]),
                     width: Number(rect[3]), height: Number(rect[4])} : null,
    grid: /class="field-grid"/.test(html),
    axes: /class="field-axes"/.test(html)
  };
}

// A chassis frame at (x, y) metres.
const poseFrame = (x: number, y: number): Snapshot => ({
  stream_id: 's1', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
  chassis: {x, y, z: 0, roll: 0, pitch: 0, yaw: 0}, channels: {}, units: {}, labels: {}
});

// With the manifest's field the panel draws its outline at exactly that size
// (10 m by 5 m, 500 by 250 px) and its whole view holds it; with no field it
// draws no outline, the grid and the origin's axes, and its view holds the
// chassis however far from any field's corner it is.
// REQ-DEV-51
test('the Field panel outlines the manifest\'s field, or with none fits the grid to the pose', () => {
  const withField = drawnView(renderField(createStaticStudio({
    frames: [poseFrame(3, 2)], manifest: sessionWith(FIELD)
  })));
  assert.deepEqual(withField.outline, FIELD_RECT_PX);
  assert.ok(encloses(withField.view, FIELD_RECT_PX),
            JSON.stringify(withField.view));

  for (const manifest of [sessionWith(null), null]) {
    const far = drawnView(renderField(createStaticStudio({frames: [poseFrame(30, -12)], manifest})));
    assert.equal(far.outline, null, 'no outline without a field');
    assert.ok(far.grid && far.axes, 'the grid and the origin axes');
    assert.ok(encloses(far.view, {x: 30 * PX_PER_M, y: 12 * PX_PER_M, width: 0, height: 0}),
              `the view ${JSON.stringify(far.view)} holds the pose`);
  }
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
  const toggleCheckbox = (el: ShimHTMLElement) => {
    const setter = Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'checked')?.set;
    if (setter) setter.call(el, !el.checked);
    else el.checked = !el.checked;
    el.click();
  };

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

// From a recording the outline is the recorded session's manifest's field
// (the review server's copy of its manifest.json), not the live one's.
// REQ-DEV-51
test('a recorded session\'s Field panel outlines the field its manifest gives', () => {
  const recorded = new RecordedSource(
      REVIEW_SERVER, 'with-field', [], REVIEW_BOUNDS,
      async () => new Response('not found', {status: 404}), STATIC_CLOCK, undefined, null,
      sessionWith(FIELD));
  const studio = createStaticStudio({manifest: sessionWith(null)});
  studio.openRecorded(recorded);
  const toggleCheckbox = (el: ShimHTMLElement) => {
    const setter = Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'checked')?.set;
    if (setter) setter.call(el, !el.checked);
    else el.checked = !el.checked;
    el.click();
  };

  try {
    assert.deepEqual(drawnView(renderField(studio)).outline, FIELD_RECT_PX);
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
  const toggleCheckbox = (el: ShimHTMLElement) => {
    const setter = Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'checked')?.set;
    if (setter) setter.call(el, !el.checked);
    else el.checked = !el.checked;
    el.click();
  };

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

// REQ-DEV-56: FieldPanel aligns robot pose and trail to the same live
// store.cursor even when 30 Hz playback.cursor_ns lags behind, and wraps the
// legend/notice in non-reflowing containers so SVG height never bounces.
test('FieldPanel aligns robot pose and trail to store.cursor in LIVE_STREAMING and reserves legend/stage structure', () => {
  const f0 = frame(0);
  const f1 = frame(1);
  const f2 = frame(2);
  // Simulate live mode where store.cursor has advanced to f2 while playback.cursor_ns
  // is still at f0 (30 Hz playback throttle lag).
  const studio = createStaticStudio({
    frames: [f0, f1, f2],
    playback: {mode: 'LIVE_STREAMING', cursor_ns: f0.timestamp_ns, clock_ns: f2.timestamp_ns, connection: 'live'},
    manifest: sessionWith(FIELD)
  });
  studio.store.setCursor(f2.timestamp_ns);

  const html = renderField(studio);
  // Trail polyline must end at f2's coordinates (2.2 m, 3.1 m -> 110, -155 px),
  // matching the drawn chassis pose rather than lagging behind at f0.
  const endPx = `${f2.chassis.x * PX_PER_M},${-f2.chassis.y * PX_PER_M}`;
  assert.ok(html.includes(endPx), `expected trail to reach live cursor ${endPx}`);
  assert.match(html, /class="legend field-legend"/);
  assert.match(html, /class="field-stage"/);
  assert.match(html, /class="panel-footer field-footer"/);
});

// REQ-DEV-51, REQ-SAFE-49: FieldPanel sizes chassis, sim-truth, and
// field-auto-start-ghost rectangles from /api/auto robot_footprint
// (length_m along local +X forward, width_m along local +Y left/right),
// falling back to 40 x 34 px when absent.
test('FieldPanel renders true rectangular robot_footprint on robot, sim-truth, and start-pose ghost with 40x34 fallback', () => {
  const wideShort = {length_m: 0.753, width_m: 0.905};
  const expectedLenPx = wideShort.length_m * PX_PER_M;
  const expectedWidPx = wideShort.width_m * PX_PER_M;
  const expectedArrowTipPx = expectedLenPx * 0.5 + 10;
  assert.ok(expectedLenPx < expectedWidPx, 'wide-short robot must have SVG width < height');

  // Pure helper verifies scaling and invalid/absent fallbacks.
  assert.deepEqual(robotFootprintPx(wideShort), {
    lengthPx: expectedLenPx,
    widthPx: expectedWidPx,
    arrowTipPx: expectedArrowTipPx
  });
  assert.deepEqual(robotFootprintPx(null), {lengthPx: 40, widthPx: 34, arrowTipPx: 30});
  assert.deepEqual(robotFootprintPx(undefined), {lengthPx: 40, widthPx: 34, arrowTipPx: 30});
  assert.deepEqual(robotFootprintPx({length_m: -1, width_m: 0.9}), {lengthPx: 40, widthPx: 34, arrowTipPx: 30});

  const makeAutoData = (robot_footprint?: {length_m: number; width_m: number}): EnrichedAutoStateResponse => ({
    writes_enabled: false,
    disabled_gate: {
      allowed: false,
      reason: 'writes disabled',
      ds_connected: true,
      ds_enabled: false,
      hw_enabled: false,
      hw_fresh: true,
      ds_fresh: true
    },
    field: {length_m: FIELD.length_m, width_m: FIELD.width_m, alliance_flip: 'rotate'},
    ...(robot_footprint ? {robot_footprint} : {}),
    start_pose_tolerance_m: 0.5,
    start_heading_tolerance_rad: 0.35,
    default_index: 0,
    active_index: 0,
    active_fresh: true,
    requested_index: null,
    last_request_id: 0,
    phase: 'IDLE',
    routines: [{
      index: 0,
      name: 'center_start',
      start_pose: {x_m: 2.0, y_m: 2.5, yaw_rad: 0},
      start_pose_tolerance_m: 0.5,
      start_heading_tolerance_rad: 0.35,
      estimated_duration_s: 0,
      steps: [],
      waypoints: [{x_m: 2.0, y_m: 2.5, yaw_rad: 0, label: 'Start', kind: 'start', step_index: -1}],
      trajectory: []
    }]
  });

  const extractRobotRects = (html: string) => {
    const matches = [...html.matchAll(
        /<g[^>]*transform="translate\([^)]+\) rotate\([^)]+\)">\s*<rect x="([^"]+)" y="([^"]+)" width="([^"]+)" height="([^"]+)" rx="3"[^>]*>(?:<\/rect>)?\s*<path d="M 0 0 H ([^ ]+) /g)];
    return matches.map(m => ({
      x: Number(m[1]),
      y: Number(m[2]),
      width: Number(m[3]),
      height: Number(m[4]),
      arrowTip: Number(m[5])
    }));
  };

  const bridgeHttp = 'http://127.0.0.1:5897';
  const bridgeWs = 'ws://127.0.0.1:5897/telemetry';
  const sample = frame(0);

  resetAutoOverlayStoresForTest();
  const toggleCheckbox = (el: ShimHTMLElement) => {
    const setter = Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'checked')?.set;
    if (setter) setter.call(el, !el.checked);
    else el.checked = !el.checked;
    el.click();
  };

  try {
    const store = getAutoOverlayStore(bridgeHttp);

    // 1. Wide-short footprint renders width < height on start-ghost, sim-truth, and chassis.
    store.setSnapshotForTest({
      available: true,
      data: makeAutoData(wideShort),
      selectedIndex: 0
    });
    const wideHtml = renderField(createStaticStudio({
      frames: [sample],
      playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns},
      manifest: sessionWith(FIELD),
      bridgeUrl: bridgeWs
    }));
    const wideRects = extractRobotRects(wideHtml);
    assert.equal(wideRects.length, 3, 'expected start-pose ghost, sim-truth, and chassis rects');
    for (const r of wideRects) {
      assert.ok(Math.abs(r.x - (-expectedLenPx / 2)) < 1e-9);
      assert.ok(Math.abs(r.y - (-expectedWidPx / 2)) < 1e-9);
      assert.ok(Math.abs(r.width - expectedLenPx) < 1e-9);
      assert.ok(Math.abs(r.height - expectedWidPx) < 1e-9);
      assert.ok(r.width < r.height, `wide-short footprint must have width (${r.width}) < height (${r.height})`);
      assert.ok(Math.abs(r.arrowTip - expectedArrowTipPx) < 1e-9);
    }

    // 2. Absent footprint preserves the 40 x 34 fallback on all three robot glyphs.
    store.setSnapshotForTest({
      available: true,
      data: makeAutoData(),
      selectedIndex: 0
    });
    const fallbackHtml = renderField(createStaticStudio({
      frames: [sample],
      playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns},
      manifest: sessionWith(FIELD),
      bridgeUrl: bridgeWs
    }));
    const fallbackRects = extractRobotRects(fallbackHtml);
    assert.equal(fallbackRects.length, 3, 'expected start-pose ghost, sim-truth, and chassis rects');
    for (const r of fallbackRects) {
      assert.equal(r.x, -20);
      assert.equal(r.y, -17);
      assert.equal(r.width, 40);
      assert.equal(r.height, 34);
      assert.equal(r.arrowTip, 30);
    }
  } finally {
    resetAutoOverlayStoresForTest();
  }
});

// REQ-DEV-56: the scene's solids seen from above, without its floor.
test('fieldShapes outlines each solid where it stands and leaves out the floor', () => {
  const quarterTurn: [number, number, number, number] = [Math.SQRT1_2, 0, 0, Math.SQRT1_2];
  const geom = {quat_wxyz: quarterTurn, rgba: [1, 0, 0, 1] as [number, number, number, number]};
  const shapes = fieldShapes({
    ...FIELD,
    geoms: [
      {...geom, name: 'high', kind: 'cylinder', pos_m: [-2, 0, 1], size_m: [0.5, 0.2, 0]},
      {...geom, name: 'wall', kind: 'box', pos_m: [3, 1, 0.5], size_m: [1, 0.25, 0.5]},
      {...geom, name: 'floor', kind: 'box', pos_m: [0, 0, 0], size_m: [2.5, 5, 0.01]}
    ]
  });
  assert.deepEqual(shapes.map(s => s.name), ['wall', 'high']);
  // Turned a quarter turn, the 2 by 0.5 m wall is 0.5 m along X, 2 m along Y.
  const span = (values: number[]) =>
      [Math.min(...values), Math.max(...values)].map(v => Math.round(v * 1e6) / 1e6);
  assert.equal(shapes[0].points.length, 4);
  assert.deepEqual(span(shapes[0].points.map(p => p.x)), [2.75, 3.25]);
  assert.deepEqual(span(shapes[0].points.map(p => p.y)), [0, 2]);
  assert.deepEqual(span(shapes[1].points.map(p => p.x)), [-2.5, -1.5]);
  assert.deepEqual(fieldShapes(null), []);
});

// --- arbitrary 2D & 3D pose overlays ----------------------------------------

function arbitraryPoseFrame(
    seq: number,
    overrides: Record<string, number> = {},
    chassisOverride?: Snapshot['chassis']): Snapshot {
  const tNs = T0 + BigInt(seq) * 20_000_000n;
  const channels: Record<string, number> = {
    'target/state/x_m': 1.0 + seq * 0.5,
    'target/state/y_m': -0.5 + seq * 0.25,
    'target/state/yaw_rad': Math.PI / 6,
    'target/state/valid': 1,
    'arm/state/end_effector/x_m': 0.5,
    'arm/state/end_effector/y_m': -0.25,
    'arm/state/end_effector/z_m': 1.24,
    'arm/state/end_effector/roll_rad': 0.1,
    'arm/state/end_effector/pitch_rad': -0.2,
    'arm/state/end_effector/yaw_rad': Math.PI / 4,
    'arm/state/end_effector/valid': 1,
    ...overrides
  };
  return {
    stream_id: 's1',
    sequence_id: String(seq),
    timestamp_ns: tNs.toString(),
    dictionary_id: 1,
    chassis: chassisOverride ?? {x: 2.0, y: 3.0, z: 0, roll: 0, pitch: 0, yaw: Math.PI / 2},
    channels,
    units: Object.fromEntries(Object.keys(channels).map(k => [k, ''])),
    labels: {}
  };
}

test('field parseConfig handles valid, invalid, and missing arbitrary pose overlays', () => {
  // Legacy config omitting `poses` defaults cleanly to an empty array.
  const legacy = fieldPanel.parseConfig({layers: {trail: false}, trailSeconds: 8, follow: true});
  assert.deepEqual(legacy.poses, []);

  // Non-array `poses` falls back to empty.
  assert.deepEqual(fieldPanel.parseConfig({poses: 'bad'}).poses, []);
  assert.deepEqual(fieldPanel.parseConfig({poses: {id: 'a'}}).poses, []);

  // Valid entries preserve values and fill omitted optional fields; malformed
  // or duplicate entries are rejected fail-closed.
  const parsed = fieldPanel.parseConfig({
    poses: [
      {
        id: 'target/state',
        color: '#48e1cf',
        style: 'axes',
        frame: 'field',
        trail: true,
        visible: true
      },
      {
        id: 'arm/state/end_effector',
        style: 'ghost',
        frame: 'robot'
      },
      {id: 'target/state', color: '#ffbd69'},           // duplicate id
      {id: '', color: '#ffbd69'},                       // empty id
      {id: 'bad_color', color: 'red'},                  // non-hex color
      {id: 'bad_style', style: 'cube'},                 // unknown style
      {id: 'bad_frame', frame: 'camera'},               // unknown frame
      {id: 'bad_trail', trail: 'yes'},                  // non-boolean trail
      {id: 'bad_vis', visible: 1},                      // non-boolean visible
      {id: 'marker_pose', color: '#f59be0', style: 'marker', frame: 'field', trail: false, visible: false}
    ]
  });
  assert.deepEqual(parsed.poses, [
    {
      id: 'target/state',
      color: '#48e1cf',
      style: 'axes',
      frame: 'field',
      trail: true,
      visible: true
    },
    {
      id: 'arm/state/end_effector',
      color: POSE_OVERLAY_PALETTE[1],
      style: 'ghost',
      frame: 'robot',
      trail: false,
      visible: true
    },
    {
      id: 'marker_pose',
      color: '#f59be0',
      style: 'marker',
      frame: 'field',
      trail: false,
      visible: false
    }
  ]);
});

test('FieldPanel renders 2D and 3D arbitrary poses across styles, frames, validity, trails, legend, and viewport', () => {
  const f0 = arbitraryPoseFrame(0);
  const f1 = arbitraryPoseFrame(1);
  // Frame 2 marks target invalid on its trail sample, frame 3 returns valid.
  const f2 = arbitraryPoseFrame(2, {'target/state/valid': 0});
  const f3 = arbitraryPoseFrame(3);
  const studio = createStaticStudio({
    frames: [f0, f1, f2, f3],
    playback: {mode: 'PAUSED', cursor_ns: f3.timestamp_ns},
    manifest: sessionWith(FIELD)
  });

  const overlays: PoseOverlayConfig[] = [
    {
      id: 'target/state',
      color: '#48e1cf',
      style: 'axes',
      frame: 'field',
      trail: true,
      visible: true
    },
    {
      id: 'arm/state/end_effector',
      color: '#ffbd69',
      style: 'marker',
      frame: 'robot',
      trail: true,  // robot-frame trail must not render
      visible: true
    }
  ];
  const html = renderField(studio, {...fieldPanel.defaultConfig, poses: overlays});

  // 1. Field-frame 2D pose (`axes`) at frame 3: (2.5, 0.25) m -> (125, -12.5) px, yaw pi/6 -> -30 deg.
  const axesMatch = /<g class="field-pose-overlay" data-pose-id="target\/state" data-pose-style="axes" data-pose-frame="field" data-pose-kind="pose2d" data-pose-valid="true" opacity="1">([\s\S]*?)<\/g>\s*<g class="field-pose-overlay"/
      .exec(html);
  assert.ok(axesMatch, 'expected axes overlay for target/state');
  const axesTransform = /class="field-pose-glyph field-pose-axes" transform="translate\(([^ ]+) ([^)]+)\) rotate\(([^)]+)\)"/
      .exec(axesMatch[1]);
  assert.ok(axesTransform, 'expected axes transform');
  assertNear([Number(axesTransform[1]), Number(axesTransform[2])], canvas(2.5, 0.25),
             'field-frame 2D pose position');
  assert.ok(Math.abs(Number(axesTransform[3]) - (-30)) < 1e-6,
            `expected -30 deg rotation, got ${axesTransform[3]}`);
  assert.match(axesMatch[1], /class="field-pose-axis-x"/);
  assert.match(axesMatch[1], /class="field-pose-axis-y"/);

  // 2. Field-frame trail polyline skips the valid=0 sample (f2) and includes f0, f1, f3.
  const trailMatch = /<polyline class="field-pose-trail-line" data-pose-id="target\/state" points="([^"]+)"[^>]*stroke="#48e1cf"/
      .exec(html);
  assert.ok(trailMatch, 'expected field-frame trail polyline for target/state');
  assert.equal(trailMatch[1], '50,25 75,12.5 125,-12.5');
  assert.doesNotMatch(html, /class="field-pose-trail-line" data-pose-id="arm\/state\/end_effector"/,
                      'robot-frame pose must not draw a field-frame trail');

  // 3. Robot-frame 3D pose (`marker`): chassis (2, 3, yaw=pi/2) composed with
  //    local (0.5, -0.25, z=1.24, yaw=pi/4) -> field (2.25, 3.5) m -> (112.5, -175) px,
  //    yaw = 3*pi/4 -> -135 deg; includes z=1.24 m in title, SVG label, and legend.
  const markerMatch = /<g class="field-pose-overlay" data-pose-id="arm\/state\/end_effector" data-pose-style="marker" data-pose-frame="robot" data-pose-kind="pose3d" data-pose-valid="true" opacity="1">([\s\S]*?)<\/g><\/g>/
      .exec(html);
  assert.ok(markerMatch, 'expected marker overlay for arm/state/end_effector');
  const markerTransform = /class="field-pose-glyph field-pose-marker" transform="translate\(([^ ]+) ([^)]+)\) rotate\(([^)]+)\)"/
      .exec(markerMatch[1]);
  assert.ok(markerTransform, 'expected marker transform');
  assertNear([Number(markerTransform[1]), Number(markerTransform[2])], canvas(2.25, 3.5),
             'robot-frame composed position');
  assert.ok(Math.abs(Number(markerTransform[3]) - (-135)) < 1e-6,
            `expected -135 deg rotation, got ${markerTransform[3]}`);
  assert.match(markerMatch[1], /<title>[^<]*z=1\.24 m[^<]*<\/title>/);
  assert.match(markerMatch[1], /<tspan class="field-pose-z"> z=1\.24 m<\/tspan>/);

  // 4. Legend includes both visible overlays, with z badge only on the 3D pose.
  assert.match(html, /<span class="field-legend-pose" data-pose-id="target\/state">[\s\S]*?target\/state<\/span>/);
  assert.match(html, /<span class="field-legend-pose" data-pose-id="arm\/state\/end_effector">[\s\S]*?arm\/state\/end_effector<em class="field-legend-z">z=1\.24 m<\/em><\/span>/);

  // 5. Ghost style & valid === 0 dimming.
  const invalidFrame = arbitraryPoseFrame(0, {
    'target/state/valid': 0,
    'arm/state/end_effector/valid': 0
  });
  const invalidStudio = createStaticStudio({
    frames: [invalidFrame],
    playback: {mode: 'PAUSED', cursor_ns: invalidFrame.timestamp_ns},
    manifest: sessionWith(FIELD)
  });
  const ghostHtml = renderField(invalidStudio, {
    ...fieldPanel.defaultConfig,
    poses: [
      {
        id: 'target/state',
        color: '#f59be0',
        style: 'ghost',
        frame: 'field',
        trail: false,
        visible: true
      },
      {
        id: 'arm/state/end_effector',
        color: '#c6e06a',
        style: 'axes',
        frame: 'field',
        trail: false,
        visible: true
      }
    ]
  });
  assert.match(ghostHtml, /data-pose-id="target\/state" data-pose-style="ghost"[^>]*data-pose-valid="false" opacity="0\.28"/);
  assert.match(ghostHtml, /class="field-pose-glyph field-pose-ghost" stroke-dasharray="5 4"/);
  assert.match(ghostHtml, /data-pose-id="arm\/state\/end_effector" data-pose-style="axes"[^>]*data-pose-valid="false" opacity="0\.35"/);
  assert.match(ghostHtml, /class="field-legend-pose invalid" data-pose-id="target\/state"/);

  // 6. Elevated 2D pose (has z_m without roll/pitch) projects to 2D and displays z.
  const elevatedFrame = arbitraryPoseFrame(0, {
    'goal/target/x_m': -1.0,
    'goal/target/y_m': 2.0,
    'goal/target/z_m': 0.85,
    'goal/target/yaw_rad': 0
  });
  const elevatedStudio = createStaticStudio({
    frames: [elevatedFrame],
    playback: {mode: 'PAUSED', cursor_ns: elevatedFrame.timestamp_ns},
    manifest: sessionWith(FIELD)
  });
  const elevatedHtml = renderField(elevatedStudio, {
    ...fieldPanel.defaultConfig,
    poses: [{
      id: 'goal/target',
      color: '#b59bff',
      style: 'axes',
      frame: 'field',
      trail: false,
      visible: true
    }]
  });
  assert.match(elevatedHtml, /data-pose-id="goal\/target"[^>]*data-pose-kind="pose2d"/);
  assert.match(elevatedHtml, /<tspan class="field-pose-z"> z=0\.85 m<\/tspan>/);
  assert.match(elevatedHtml, /<em class="field-legend-z">z=0\.85 m<\/em>/);

  // 7. Fail-closed: non-finite pose and robot-frame pose without chassis are skipped;
  //    hidden overlays are skipped; visible far pose fits no-field viewport.
  const farFrame = arbitraryPoseFrame(0, {
    'target/state/x_m': 26,
    'target/state/y_m': -11,
    'pose/valid': 0,  // makes chassis unavailable
    'arm/state/end_effector/x_m': NaN
  });
  const farStudio = createStaticStudio({
    frames: [farFrame],
    playback: {mode: 'PAUSED', cursor_ns: farFrame.timestamp_ns},
    manifest: sessionWith(null)
  });
  const farHtml = renderField(farStudio, {
    ...fieldPanel.defaultConfig,
    poses: [
      {id: 'target/state', color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: true},
      {id: 'arm/state/end_effector', color: '#ffbd69', style: 'marker', frame: 'robot', trail: false, visible: true}
    ]
  });
  assert.match(farHtml, /data-pose-id="target\/state"/);
  assert.doesNotMatch(farHtml, /class="field-pose-overlay" data-pose-id="arm\/state\/end_effector"/);
  const farView = drawnView(farHtml);
  assert.ok(encloses(farView.view, {x: 26 * PX_PER_M, y: 11 * PX_PER_M, width: 0, height: 0}),
            `expected no-field view ${JSON.stringify(farView.view)} to enclose arbitrary pose`);
});

test('FieldPanel Show… popover adds, edits, toggles, and removes arbitrary pose overlays in DOM', () => {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  const sample = arbitraryPoseFrame(0);
  const studio = createStaticStudio({
    frames: [sample],
    playback: {mode: 'PAUSED', cursor_ns: sample.timestamp_ns},
    manifest: sessionWith(FIELD)
  });

  let latestConfig: FieldConfig = fieldPanel.defaultConfig;
  function Harness({initial}: {initial: FieldConfig}) {
    const [cfg, setCfg] = useState<FieldConfig>(initial);
    latestConfig = cfg;
    return (
      <StudioProvider studio={studio}>
        <fieldPanel.component config={cfg} setConfig={setCfg} instanceId="dom-field"/>
      </StudioProvider>
    );
  }

  const toggleCheckbox = (el: ShimHTMLElement) => {
    const setter = Object.getOwnPropertyDescriptor(ShimHTMLElement.prototype, 'checked')?.set;
    if (setter) setter.call(el, !el.checked);
    else el.checked = !el.checked;
    el.click();
  };

  try {
    act(() => {
      root.render(<Harness initial={{
        ...fieldPanel.defaultConfig,
        poses: [{
          id: 'ghost/missing',
          color: '#8cb8f5',
          style: 'axes',
          frame: 'field',
          trail: false,
          visible: true
        }]
      }}/>);
    });

    // Open the Show… popover.
    const showBtn = container.querySelectorAll('button')
        .find(b => b.textContent === 'Show…');
    assert.ok(showBtn, 'expected Show… button');
    const menu = container.querySelector('.field-menu');
    assert.ok(menu && menu.hasAttribute('hidden'), 'popover starts hidden');
    act(() => {
      showBtn.click();
    });
    assert.equal(menu.hasAttribute('hidden'), false, 'popover opens on click');

    // Missing pose from saved config shows the `missing` badge.
    const missingRow = container.querySelector('.field-pose-row[data-pose-id="ghost/missing"]');
    assert.ok(missingRow, 'expected row for missing pose');
    assert.match(missingRow.textContent, /missing/);

    // Picker lists both discovered poses with (2D) and (3D) labels.
    const picker = container.querySelector('.field-pose-picker') as ShimHTMLElement|null;
    assert.ok(picker, 'expected Add pose picker');
    const optionTexts = picker.options.map(o => o.textContent);
    assert.ok(optionTexts.includes('target/state (2D)'), `missing 2D option in ${optionTexts}`);
    assert.ok(optionTexts.includes('arm/state/end_effector (3D)'), `missing 3D option in ${optionTexts}`);

    // Add both discovered poses.
    act(() => {
      changeControlValue(picker, 'target/state');
    });
    assert.equal(latestConfig.poses.length, 2);
    assert.equal(latestConfig.poses[1].id, 'target/state');
    assert.ok(container.querySelector('.field-pose-overlay[data-pose-id="target/state"]'));

    const pickerAfterOne = container.querySelector('.field-pose-picker') as ShimHTMLElement|null;
    assert.ok(pickerAfterOne, 'picker remains while undiscovered poses remain');
    act(() => {
      changeControlValue(pickerAfterOne, 'arm/state/end_effector');
    });
    assert.equal(latestConfig.poses.length, 3);
    // All discovered poses are now added -> quiet hint replaces picker.
    assert.equal(container.querySelector('.field-pose-picker'), null);
    assert.match(container.querySelector('.field-poses-hint')?.textContent ?? '',
                 /All discovered poses added/);

    // Change style to ghost and frame to robot on arm/state/end_effector.
    const styleSelect = container.querySelector('select[aria-label="Style for arm/state/end_effector"]') as ShimHTMLElement|null;
    const frameSelect = container.querySelector('select[aria-label="Frame for arm/state/end_effector"]') as ShimHTMLElement|null;
    const trailCheckbox = container.querySelector('input[aria-label="Trail for arm/state/end_effector"]') as ShimHTMLElement|null;
    assert.ok(styleSelect && frameSelect && trailCheckbox);
    assert.equal(trailCheckbox.disabled, false, 'trail enabled in field frame');

    act(() => {
      changeControlValue(styleSelect, 'ghost');
    });
    assert.equal(latestConfig.poses[2].style, 'ghost');
    assert.ok(container.querySelector('.field-pose-overlay[data-pose-id="arm/state/end_effector"][data-pose-style="ghost"]'));

    act(() => {
      changeControlValue(frameSelect, 'robot');
    });
    assert.equal(latestConfig.poses[2].frame, 'robot');
    const trailAfterRobot = container.querySelector('input[aria-label="Trail for arm/state/end_effector"]') as ShimHTMLElement|null;
    assert.equal(trailAfterRobot?.disabled, true, 'trail disabled in robot frame');

    // Toggle visibility off -> overlay removed from SVG and legend.
    const visCheckbox = container.querySelector('input[aria-label="Show target/state"]') as ShimHTMLElement|null;
    assert.ok(visCheckbox);
    act(() => {
      toggleCheckbox(visCheckbox);
    });
    assert.equal(latestConfig.poses[1].visible, false);
    assert.equal(container.querySelector('.field-pose-overlay[data-pose-id="target/state"]'), null);
    assert.equal(container.querySelector('.field-legend-pose[data-pose-id="target/state"]'), null);

    // Toggle visibility back on -> overlay returns.
    act(() => {
      toggleCheckbox(visCheckbox);
    });
    assert.equal(latestConfig.poses[1].visible, true);
    assert.ok(container.querySelector('.field-pose-overlay[data-pose-id="target/state"]'));

    // Toggle trail on for field-frame target/state.
    const targetTrailCheckbox = container.querySelector('input[aria-label="Trail for target/state"]') as ShimHTMLElement|null;
    assert.ok(targetTrailCheckbox);
    assert.equal(targetTrailCheckbox.disabled, false);
    act(() => {
      toggleCheckbox(targetTrailCheckbox);
    });
    assert.equal(latestConfig.poses[1].trail, true);

    // Change color via color input.
    const colorInput = container.querySelector('input[aria-label="Color for target/state"]') as ShimHTMLElement|null;
    assert.ok(colorInput);
    act(() => {
      changeControlValue(colorInput, '#123456');
    });
    assert.equal(latestConfig.poses[1].color, '#123456');

    // Remove target/state -> row & SVG overlay vanish, picker reappears with target/state.
    const removeBtn = container.querySelector('button[aria-label="Remove target/state"]') as ShimHTMLElement|null;
    assert.ok(removeBtn);
    act(() => {
      removeBtn.click();
    });
    assert.equal(latestConfig.poses.some(p => p.id === 'target/state'), false);
    assert.equal(container.querySelector('.field-pose-overlay[data-pose-id="target/state"]'), null);
    const pickerRestored = container.querySelector('.field-pose-picker') as ShimHTMLElement|null;
    assert.ok(pickerRestored, 'picker reappears after removing a pose');
    assert.ok(pickerRestored.options.some(o => o.value === 'target/state'));
  } finally {
    act(() => {
      root.unmount();
    });
    dom.cleanup();
  }
});
