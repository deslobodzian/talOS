// The one-line robot condition in the header, the settings menu, and the
// places that name each thing once: auto stops on the field, wiring notes on
// the System page. REQ-OPS-23, REQ-OPS-37.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {renderToStaticMarkup} from 'react-dom/server';

import {AlertLevel} from '../src/data/alerts';
import type {AutoWaypoint} from '../src/data/auto_overlay';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {healthPanel} from '../src/panels/health';
import {placeStopLabels, routeStops, stepRanges} from '../src/panels/field/route_stops';
import {Header} from '../src/shell/Header';
import {StatusStrip} from '../src/shell/StatusStrip';

const DS = 'hw/state/driver_station/';
const HEALTHY = {
  [DS + 'connected']: 1, [DS + 'enabled']: 0, [DS + 'match_time_s']: 0,
  'hw/status/battery_v': 12.7, 'hw/status/state_age_us': 3400,
  'hw/status/brownout': 0, 'hw/status/alert_error_link_lost': 0
};

// The words of the closed line: what a person sees without opening anything.
function line(channels: Record<string, number>): string {
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}, channels, units: {}, labels: {},
      alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}
    }],
    playback: {connection: 'live', mode: 'LIVE_STREAMING',
               cursor_ns: '1000000000', clock_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}><StatusStrip/></StudioProvider>);
  const summary = /<summary title="Show every reading">(.*?)<\/summary>/.exec(html);
  assert.ok(summary, html);
  return summary[1].replace(/<[^>]*>/g, '|').replace(/\|+/g, '|');
}

test('the status line says only mode and battery while all is well', () => {
  assert.equal(line(HEALTHY), '|Disabled|12.7 V|');
});

test('the status line names each thing that is wrong', () => {
  const cases: [Record<string, number>, RegExp][] = [
    [{'hw/status/alert_error_link_lost': 1}, /\|1 alert\|/],
    [{'hw/status/brownout': 1}, /\|Brownout\|/],
    [{'hw/status/state_age_us': 250_000}, /\|Link 250[^|]* behind\|/],
    [{'hw/status/device_fault_mask': 0, [DS + 'connected']: 0}, /\|No Driver Station\|/],
    [{[DS + 'estop']: 1}, /\|E-stopped\|/]
  ];
  for (const [change, expected] of cases) assert.match(line({...HEALTHY, ...change}), expected);
});

test('missing readings are said, not left to look like good news', () => {
  const shown = line({'some/other/channel': 1});
  assert.match(shown, /Mode unknown/);
  assert.match(shown, /No battery reading/);
  assert.match(shown, /No alert data/);
});

test('the match clock shows only while the robot is enabled', () => {
  const clock = {[DS + 'match_time_s']: 95};
  assert.doesNotMatch(line({...HEALTHY, ...clock}), /1:35/);
  assert.match(line({...HEALTHY, ...clock, [DS + 'enabled']: 1, [DS + 'teleop']: 1}),
               /\|Teleop\|1:35\|/);
});

test('setup controls are in the settings menu, not on the bar', () => {
  const noop = () => {};
  const header = (connection: 'live'|'idle') => renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: {
        connection, mode: 'LIVE_STREAMING', status: '',
        bounds: connection === 'live' ? {start: '0', end: '1'} : null, cursor_ns: null}})}>
        <Header url="ws://x" onUrl={noop} onConnect={noop} onDemo={noop} onImportClick={noop}
                onExport={noop} onReset={noop} onReview={noop} onImportLogClick={noop}/>
      </StudioProvider>);
  const live = header('live');
  const menuAt = live.indexOf('role="menu"');
  assert.ok(menuAt > 0);
  for (const name of ['WebSocket URL', 'Play back a saved match', 'Import .tlog', 'Demo data',
                      'Page layout', 'Reset all pages', 'Reconnect'])
    assert.ok(live.indexOf(name) > menuAt, `${name} is in the menu`);
  assert.match(live, /role="menu" hidden=""/);
  assert.ok(header('idle').indexOf('>Connect<') < header('idle').indexOf('role="menu"'),
            'with no connection, Connect is on the bar');
});

const waypoint = (x_m: number, y_m: number, step_index: number, label: string,
                  kind: AutoWaypoint['kind'] = 'event'): AutoWaypoint =>
    ({x_m, y_m, yaw_rad: 0, step_index, label, kind});

test('steps at one place are one stop, numbered from 1 with every name kept', () => {
  assert.equal(stepRanges([1, 2, 3, 6, 8, 9]), '1–3, 6, 8–9');
  const stops = routeStops([
    waypoint(1.6, 0, -1, 'Start', 'start'),
    waypoint(2.91, 0.16, 2, 'reef_l4_a', 'waypoint'),
    waypoint(2.91, 0.16, 3, 'score_coral_l4'),
    waypoint(2.6, 0.12, 4, 'stow'),
    waypoint(NaN, 0, 5, 'nowhere'),
    waypoint(7, 1.8, 6, 'collect', 'goal')
  ]);
  assert.deepEqual(stops.map(s => [s.kind, s.steps]),
                   [['start', ''], ['event', '3–5'], ['goal', '7']]);
  assert.deepEqual(stops[1].names, ['3 reef_l4_a', '4 score_coral_l4', '5 stow']);
});

test('no two stop names are drawn over each other, however close the stops', () => {
  const crowd = Array.from({length: 12}, (_, i) =>
      ({kind: 'event' as const, steps: `${i + 1}–${i + 9}`, x: i * 8, y: 0}));
  const labels = placeStopLabels(crowd);
  // 13 px type: at most 7.5 px a character and 14 px a line.
  labels.forEach((a, i) => labels.slice(i + 1).forEach(b => {
    const apart = Math.abs(a.y - b.y) >= 14 ||
        Math.abs(a.x - b.x) >= (a.text.length + b.text.length) * 7.5 / 2;
    assert.ok(apart, `${a.text} is over ${b.text}`);
  }));
});

test('launcher warnings are folded wiring notes and launcher errors still need attention', () => {
  const html = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({system: {
        graph: null, stale: false, rates: {}, error: '', declaredError: '',
        declared: {version: 1, nodes: [], can_buses: [], diagnostics: [
          {severity: 'warning', subject: 'auto', message: 'has no unit suffix'},
          {severity: 'error', subject: 'arm', message: 'has no reader'}
        ]}
      } as never})}>
        <healthPanel.component config={healthPanel.defaultConfig as never} setConfig={() => {}}
                               instanceId="h"/>
      </StudioProvider>);
  const folded = html.indexOf('1 wiring note');
  assert.ok(folded > 0, html);
  assert.ok(html.indexOf('arm has no reader') < folded, 'an error is in the list');
  assert.ok(html.indexOf('auto has no unit suffix') > folded, 'a warning is folded');
});
