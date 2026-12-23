// The robot verdict fails closed, an estimate on a topic below <owner>/state is
// found, and the panels lead with what matters (REQ-OPS-23, REQ-OPS-37).

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {AlertLevel} from '../src/data/alerts';
import {discoverEstimate, discoverEstimators, discoverSubsystems} from '../src/data/discovery';
import {readiness, type ReadinessInput} from '../src/data/readiness';
import {robotStatus} from '../src/data/robot';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {ChannelInfo, SystemState} from '../src/data/types';
import {fieldPanel} from '../src/panels/field';
import {hardwarePanel} from '../src/panels/hardware';
import {robotPanel} from '../src/panels/robot';
import {demoSystemGraph} from '../src/demo';
import {parseSystemGraph, type SystemGraph} from '../src/system';
import {computeGeometry} from '../src/ui/TimeSeriesChart';

const HEALTHY: Record<string, number> = {
  'hw/state/driver_station/connected': 1, 'hw/state/driver_station/enabled': 0,
  'hw/status/battery_v': 12.5, 'hw/status/brownout': 0, 'hw/status/health_valid': 1,
  'hw/status/configured': 1, 'hw/status/state_age_us': 2000,
  'hw/status/motor_fault_mask': 0, 'hw/status/timed_out_mask': 0
};
const snapshot = (channels: Record<string, number>): Snapshot => ({
  stream_id: 'a', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
  chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}, channels, units: {}, labels: {}
});
const NO_SYSTEM = {graph: null, declared: null, stale: false} as unknown as SystemState;
const nodeGraph = (alive: Record<string, boolean>) =>
    ({nodes: Object.entries(alive).map(([name, up]) => ({name, alive: up}))}) as
    unknown as SystemGraph;

function input(over: Record<string, number|undefined> = {},
               rest: Partial<ReadinessInput> = {}): ReadinessInput {
  const channels = Object.fromEntries(Object.entries({...HEALTHY, ...over})
      .filter((e): e is [string, number] => e[1] !== undefined));
  return {
    status: robotStatus(snapshot(channels), NO_SYSTEM),
    alerts: {availability: 'current', active: []}, staleReadings: [],
    nodes: {graph: nodeGraph({drivetrain: true}), stale: false, declared: null}, ...rest
  };
}

test('a healthy disabled robot is ready', () => {
  assert.deepEqual(readiness(input()), {level: 'ready', reasons: []});
});

test('a stopped or never-started node makes it not ready while no alert is active', () => {
  const stopped = readiness(input({}, {
    nodes: {graph: nodeGraph({driver: false, drivetrain: true}), stale: false, declared: null}}));
  assert.equal(stopped.level, 'not-ready');
  assert.match(stopped.reasons[0].text, /^driver stopped/);
  const missing = readiness(input({}, {nodes: {
    graph: nodeGraph({drivetrain: true}), stale: false,
    declared: {declared: 2, registered: 1, missing: [{name: 'shooter', target: '', sources: []}],
               undeclared: [], errors: 0, warnings: 0} as never}}));
  assert.equal(missing.level, 'not-ready');
  assert.match(missing.reasons[0].text, /^shooter never started/);
});

test('a missing, non-finite or stale reading is never "ready"', () => {
  const cases: ReadinessInput[] = [
    input({'hw/status/battery_v': undefined}), input({'hw/status/battery_v': NaN}),
    input({'hw/status/state_age_us': undefined}), input({'hw/state/driver_station/enabled': undefined}),
    input({}, {staleReadings: ['battery']}),
    input({}, {alerts: {availability: 'absent', active: []}}),
    input({}, {alerts: {availability: 'stale', active: []}}),
    input({}, {nodes: {graph: null, stale: false, declared: null}}),
    input({}, {nodes: {graph: nodeGraph({a: false}), stale: true, declared: null}})
  ];
  for (const [i, c] of cases.entries()) assert.equal(readiness(c).level, 'unknown', `case ${i}`);
});

test('faults outrank unknowns, which outrank warnings', () => {
  const all = readiness(input({'hw/status/battery_v': 11, 'hw/status/motor_fault_mask': 2}, {
    alerts: {availability: 'stale', active: [
      {channel: 'x/status/alert_info_y', level: AlertLevel.Info, owner: 'x', text: 'y'}]}}));
  assert.deepEqual(all.reasons.map(r => r.level), ['not-ready', 'unknown', 'caution']);
  assert.equal(readiness(input({'hw/status/battery_v': 11})).level, 'caution');
  // The same voltage while driving is ordinary sag; a brownout never is.
  const driving = {'hw/state/driver_station/enabled': 1, 'hw/state/driver_station/teleop': 1};
  assert.equal(readiness(input({...driving, 'hw/status/battery_v': 11})).level, 'ready');
  assert.equal(readiness(input({...driving, 'hw/status/brownout': 1})).level, 'not-ready');
});

test('the Robot panel says the demo is not ready and names both broken nodes', () => {
  const graph = parseSystemGraph(demoSystemGraph(500n));
  assert.ok(graph.nodes.some(n => n.name === 'driver' && !n.alive));
  const studio = createStaticStudio({
    frames: [{...snapshot({...HEALTHY, 'hw/status/alert_error_link_lost': 0}),
              alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}}],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'},
    system: {graph, stale: false, declared: {
      version: 1, diagnostics: [], can_buses: [],
      nodes: [...graph.nodes.map(n => ({name: n.name, target: n.target, sources: []})),
              {name: 'shooter', target: '//robot/shooter:node', sources: []}]}}
  });
  const html = renderToStaticMarkup(<StudioProvider studio={studio}>
    <robotPanel.component config={robotPanel.defaultConfig} setConfig={() => {}} instanceId="r"/>
  </StudioProvider>);
  const verdict = html.slice(html.indexOf('class="verdict'), html.indexOf('Driver Station, power'));
  assert.match(verdict, /<h2>Not ready<\/h2>/);
  assert.match(verdict, /shooter never started/);
  assert.match(verdict, /driver stopped responding/);
});

test('an estimate below the owner\'s state is found and its owner stays a subsystem', () => {
  const P = 'drivetrain/state/pose';
  const dictionary: ChannelInfo[] = [
    `${P}/observation_accepted_count`, `${P}/observation_rejected_count`, `${P}/valid`,
    `${P}/pose/x_m`, `${P}/pose/y_m`, `${P}/pose/yaw_rad`, 'drivetrain/state/enabled'
  ].map(name => ({name, unit: '', labels: []}));
  assert.deepEqual(discoverEstimators(dictionary).map(e => [e.name, e.state]), [['drivetrain', P]]);
  assert.equal(discoverEstimate(dictionary)?.x, `${P}/pose/x_m`);
  assert.deepEqual(discoverSubsystems(dictionary, null).map(s => s.name), ['drivetrain']);
  const status = robotStatus(snapshot({
    [`${P}/valid`]: 1, [`${P}/observation_accepted_count`]: 40,
    [`${P}/observation_rejected_count`]: 2}), NO_SYSTEM);
  assert.deepEqual(status.estimator,
                   {valid: true, accepted: 40, rejected: 2, channel: `${P}/valid`});
});

test('a chart range that must be covered keeps a small wiggle small', () => {
  const lines = [{name: 'age', color: 'x', times: [0, 1, 2], values: [2000, 3000, 2000]}];
  const height = 100;
  const swing = (g: ReturnType<typeof computeGeometry>) => Math.abs(g!.yOf(3000) - g!.yOf(2000));
  assert.ok(swing(computeGeometry(lines, 100, height, undefined, undefined)) > 0.8 * height);
  const fixed = computeGeometry(lines, 100, height, undefined, [0, 20000]);
  assert.ok(swing(fixed) < 0.1 * height);
  assert.deepEqual([fixed!.minY, fixed!.maxY], [0, 20000]);
  // A reading outside the range still widens it: never clipped out of sight.
  assert.equal(computeGeometry(lines, 100, height, undefined, [0, 2500])!.maxY, 3000);
});

test('Hardware leads with raised counters and folds the ones at zero', () => {
  const studio = createStaticStudio({
    frames: [snapshot({...HEALTHY, 'hw/status/states_received_count': 900,
                       'hw/status/identity_rejected_count': 3,
                       'hw/status/state_sequence_gaps_count': 0})],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}});
  const html = renderToStaticMarkup(<StudioProvider studio={studio}>
    <hardwarePanel.component config={hardwarePanel.defaultConfig} setConfig={() => {}} instanceId="h"/>
  </StudioProvider>);
  const problems = html.indexOf('Problems counted'), fold = html.indexOf('Traffic and other counters');
  assert.ok(problems >= 0 && problems < html.indexOf('<h2>Power</h2>'));
  assert.ok(html.indexOf('Identity rejected') > problems && html.indexOf('Identity rejected') < fold, html);
  assert.ok(html.indexOf('States received') > fold);
});

test('the Field draws a found estimate when the packet has no pose, never an unusable one', () => {
  const P = 'drivetrain/state/pose';
  const field = (over: Record<string, number>) => {
    const studio = createStaticStudio({
      frames: [snapshot({'pose/valid': 0, [`${P}/observation_accepted_count`]: 1, [`${P}/valid`]: 1,
                         [`${P}/localized`]: 1, [`${P}/pose/x_m`]: 3.4, [`${P}/pose/y_m`]: 5.3,
                         [`${P}/pose/yaw_rad`]: 0, ...over})],
      playback: {connection: 'live', mode: 'LIVE_STREAMING',
                 cursor_ns: '1000000000', clock_ns: '1000000000'}});
    return renderToStaticMarkup(<StudioProvider studio={studio}>
      <fieldPanel.component config={fieldPanel.defaultConfig} setConfig={() => {}} instanceId="f"/>
    </StudioProvider>);
  };
  assert.match(field({}), /X 3\.400 m/);
  assert.doesNotMatch(field({}), /Awaiting pose/);
  const unusable: Record<string, number>[] = [{[`${P}/valid`]: 0}, {[`${P}/localized`]: 0}, {[`${P}/pose/x_m`]: NaN}];
  for (const bad of unusable)
    assert.match(field(bad), /Awaiting pose/, JSON.stringify(bad));
});
