// The Swerve panel: found by channel shape, headings and speeds drawn as
// measured, corners never guessed (REQ-OPS-23).

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {byCorner, discoverSwerve, recentRate, wrappedDegrees, type CornerMap} from '../src/data/swerve';
import type {ChannelInfo, Series} from '../src/data/types';
import {swervePanel, type SwerveConfig} from '../src/panels/swerve';

const info = (name: string): ChannelInfo => ({name, unit: '', labels: []});
const DRIVE = 'chassis/state/';

function frames(count: number, at: (i: number) => Record<string, number>,
                labels: Record<string, string[]> = {}): Snapshot[] {
  return Array.from({length: count}, (_, i) => {
    const channels = at(i);
    return {
      stream_id: '1', sequence_id: String(i), timestamp_ns: String(1_000_000_000 + i * 20_000_000),
      dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels, units: Object.fromEntries(Object.keys(channels).map(n => [n, ''])), labels
    };
  });
}
function render(data: Snapshot[], config: SwerveConfig = swervePanel.defaultConfig) {
  const last = data.at(-1)!.timestamp_ns;
  const studio = createStaticStudio({frames: data, playback: {
    connection: 'live', mode: 'LIVE_STREAMING', status: '',
    bounds: {start: data[0].timestamp_ns, end: last}, cursor_ns: last, clock_ns: last}});
  const Panel = swervePanel.component;
  return renderToStaticMarkup(<StudioProvider studio={studio}>
    <Panel config={config} setConfig={() => {}} instanceId="s"/>
  </StudioProvider>);
}
// Four modules: each rolling at (i + 1) m/s with its wheel a quarter turn left.
const driving = (over: Record<string, number> = {}) => (i: number) => ({
  [`${DRIVE}vx_mps`]: 0, [`${DRIVE}vy_mps`]: 2, [`${DRIVE}omega_radps`]: 0,
  [`${DRIVE}modules_valid`]: 1,
  ...Object.fromEntries([0, 1, 2, 3].flatMap(m => [
    [`${DRIVE}module${m}/distance_m`, 10 + i * 0.02 * (m + 1)],
    [`${DRIVE}module${m}/angle_rad`, Math.PI / 2]])),
  ...over
});

test('drives are found by shape, in module order, and half a module is not one', () => {
  const found = discoverSwerve([
    'chassis/state/module1/angle_rad', 'chassis/state/module1/distance_m',
    'chassis/state/module0/angle_rad', 'chassis/state/module0/distance_m',
    'arm/state/module0/angle_rad', 'turret/state/steer_position_rot',
    'bench/state/steer_position_rot', 'bench/state/drive_velocity_rps'
  ].map(info));
  assert.deepEqual(found.map(d => [d.owner, d.modules.map(m => m.index)]),
                   [['bench', [0]], ['chassis', [0, 1]]]);
  assert.equal(found[1].chassis, null, 'no chassis velocity was published');
});

test('headings wrap to a half turn either way and a non-finite one is no heading', () => {
  assert.equal(wrappedDegrees(0.25, 'rot'), 90);
  assert.equal(wrappedDegrees(7.75, 'rot'), -90);
  assert.equal(wrappedDegrees(0.5, 'rot'), -180);
  assert.ok(Math.abs(wrappedDegrees(-3 * Math.PI / 2, 'rad')! - 90) < 1e-9);
  for (const bad of [NaN, Infinity, undefined]) assert.equal(wrappedDegrees(bad, 'rad'), null);
});

test('speed is the travel rate over the last unbroken run, not across a restart', () => {
  const series = (times: number[], values: number[]): Series =>
      ({t0_ns: '0', times: Float64Array.from(times), values: {d: Float64Array.from(values)}});
  assert.ok(Math.abs(recentRate(series([0, .05, .1], [1, 1.1, 1.2]), 'd')! - 2) < 1e-9);
  // Travel restarts from zero after the gap: -90 m in 50 ms is not a speed.
  assert.ok(Math.abs(recentRate(series([0, .05, .06, .11], [90, NaN, 0, .05]), 'd')! - 1) < 1e-9);
  assert.equal(recentRate(series([0, .1], [1, NaN]), 'd'), null);
  assert.equal(recentRate(series([0, .001], [1, 2]), 'd'), null, 'too short to be a rate');
  assert.equal(recentRate(series([], []), 'd'), null);
});

test('the panel draws each module turned left at its own speed', () => {
  const html = render(frames(20, driving()));
  for (const speed of ['1.00', '2.00', '3.00', '4.00'])
    assert.match(html, new RegExp(`90\\.0°, ${speed} m/s`));
  // Counter-clockwise from forward (up): left on screen, so SVG rotates by -90.
  assert.match(html, /swerve-wheel"[^>]*rotate\(-90\)/);
  assert.match(html, /Chassis moving at 2\.00 m\/s/);
  assert.doesNotMatch(html, /not valid/);
  assert.match(render(frames(20, driving({[`${DRIVE}modules_valid`]: 0}))),
               /module readings as not valid/);
});

test('a wheel standing still reads zero without a sign, and no arrow', () => {
  const html = render(frames(20, driving(Object.fromEntries([0, 1, 2, 3].flatMap(m => [
    [`${DRIVE}module${m}/distance_m`, 10], [`${DRIVE}module${m}/angle_rad`, -1e-5]])))));
  assert.match(html, />0\.0°</);
  assert.doesNotMatch(html, /-0\.0/);
  assert.equal(html.split('swerve-velocity').length - 1, 1, 'only the chassis moves');
});

test('corners are never guessed and place modules only when all four are set', () => {
  const modules = discoverSwerve(Object.keys(driving()(0)).map(info))[0].modules;
  const channel = (i: number) => `${DRIVE}module${i}/angle_rad`;
  const all: CornerMap = {
    [channel(0)]: 'Back left', [channel(1)]: 'Back right',
    [channel(2)]: 'Front left', [channel(3)]: 'Front right'};
  assert.equal(byCorner(modules, {}), null);
  assert.equal(byCorner(modules, {...all, [channel(3)]: 'Front left'}), null);
  assert.deepEqual(byCorner(modules, all)!.map(m => m.index), [2, 3, 0, 1]);

  const data = frames(20, driving());
  assert.match(render(data), /not by position/);
  const placed = render(data, {...swervePanel.defaultConfig, corners: all});
  assert.doesNotMatch(placed, /not by position/);
  // Up and left on screen is the front left corner of the robot.
  assert.match(placed, /translate\(-82 -82\)" aria-label="Module 2:/);
  assert.match(placed, /translate\(-82 82\)" aria-label="Module 0:/);
  assert.match(placed, /<h4>Front left<\/h4><p[^>]*>3\.00/, 'module 2 reads 3 m/s');
  assert.match(placed, />FRONT</);
  assert.doesNotMatch(render(data), />FRONT</, 'no front is claimed before corners are set');
  assert.deepEqual(swervePanel.parseConfig({corners: {a: 'Middle', b: 'Back left'}, fullScaleMps: -1}),
                   {corners: {b: 'Back left'}, fullScaleMps: 5});
});

test('a lone module shows its setpoint only while driving, and names a lost device', () => {
  const lone = (mode: number) => frames(5, () => ({
    'bench/state/steer_position_rot': 1.25, 'bench/state/drive_velocity_rps': 20,
    'bench/state/commanded_steer_position_rot': mode ? 1.3 : 0,
    'bench/state/commanded_drive_velocity_rps': mode ? 25 : 0,
    'bench/state/mode': mode, 'bench/state/encoder_connected': 0
  }), {'bench/state/mode': ['NEUTRAL', 'DRIVE']});
  const active = render(lone(1));
  assert.match(active, /108\.0°/);
  assert.match(active, /18\.0°/, 'the heading error');
  assert.match(active, /swerve-asked/);
  assert.match(active, /encoder_connected/);
  const neutral = render(lone(0));
  assert.match(neutral, /not driving/);
  assert.doesNotMatch(neutral, /swerve-asked/);
});

test('the robot turns to its yaw and each wheel measures its azimuth from forward', () => {
  const html = render(frames(20, driving({
    [`${DRIVE}yaw_rad`]: Math.PI / 2, [`${DRIVE}yaw_valid`]: 1, [`${DRIVE}omega_radps`]: 1})));
  // As on the Field: yaw zero faces right, and a quarter turn left of it faces up.
  assert.match(html, /class="swerve-robot" transform="rotate\(0\)"/);
  const at = (yaw: number) => render(frames(20, driving({[`${DRIVE}yaw_rad`]: yaw})));
  assert.match(at(0), /class="swerve-robot" transform="rotate\(90\)"/);
  assert.match(at(-Math.PI / 2), /class="swerve-robot" transform="rotate\(180\)"/);
  assert.match(html, /Robot heading 90\.0°/);
  assert.equal(html.split('class="swerve-azimuth"').length - 1, 4);
  // A quarter turn left ends the arc at screen left, drawn anticlockwise.
  assert.match(html, /class="swerve-azimuth" d="M0,-42A42,42 0 0 0 -42,/);
  assert.match(html, /class="swerve-turn"/);
  // Turning right mirrors it, and standing still draws no turning at all.
  assert.match(render(frames(20, driving({[`${DRIVE}omega_radps`]: -1}))),
               /class="line" d="M0,-58A58,58 0 0 1 /);
  assert.doesNotMatch(render(frames(20, driving())), /swerve-turn/);
});

test('a yaw that is missing or not valid turns nothing and claims no heading', () => {
  const unusable: Record<string, number>[] =
      [{}, {[`${DRIVE}yaw_rad`]: 1, [`${DRIVE}yaw_valid`]: 0}];
  for (const over of unusable) {
    const html = render(frames(20, driving(over)));
    assert.match(html, /class="swerve-robot" transform="rotate\(0\)"/);
    assert.doesNotMatch(html, /Robot heading/);
  }
});

test('the robot faces its field heading, and the gyro only without a usable estimate', () => {
  const P = `${DRIVE}pose`;
  const facing = (over: Record<string, number>) => render(frames(20, driving({
    [`${DRIVE}yaw_rad`]: 0, [`${P}/observation_accepted_count`]: 1, [`${P}/valid`]: 1,
    [`${P}/localized`]: 1, [`${P}/pose/yaw_rad`]: Math.PI / 2, ...over})));
  assert.match(facing({}), /Robot heading 90\.0°/);
  assert.match(facing({}), /Field heading/);
  assert.match(facing({}), /Gyro yaw/);
  for (const bad of [{[`${P}/valid`]: 0}, {[`${P}/localized`]: 0},
                     {[`${P}/pose/yaw_rad`]: NaN}] as Record<string, number>[]) {
    assert.match(facing(bad), /Robot heading 0\.0°/, JSON.stringify(bad));
    assert.doesNotMatch(facing(bad), /Field heading/);
  }
});
