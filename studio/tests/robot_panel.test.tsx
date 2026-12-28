// Robot panel tests: the pure derivations (mask bits, window delta, phase
// history, enum highlight) and the rendered panel's FMS state and recent-event
// window.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {createStaticStudio, type Studio, StudioProvider} from '../src/data/studio';
import type {RobotEvent, Series} from '../src/data/types';
import {AlertLevel} from '../src/data/alerts';
import {hardwarePanel} from '../src/panels/hardware';
import {robotPanel, maskBits, windowDelta, phaseFromSeries, badgeFor} from '../src/panels/robot';

const renderPanel = (studio: Studio): string =>
    renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <robotPanel.component config={robotPanel.defaultConfig}
                                setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);

test('FMS distinguishes not attached from an unknown attachment state', () => {
  const text = (fms: number|undefined) => {
    const channels: Record<string, number> = {
      'hw/state/driver_station/connected': 1,
      'hw/state/driver_station/enabled': 0
    };
    if (fms !== undefined) channels['hw/state/driver_station/fms_attached'] = fms;
    const timestamp_ns = '1000000000';
    return renderPanel(createStaticStudio({
      frames: [{
        stream_id: 'a', sequence_id: '0', timestamp_ns, dictionary_id: 1,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels, units: {}, labels: {}
      }],
      playback: {mode: 'PAUSED', cursor_ns: timestamp_ns}
    })).replace(/<[^>]*>/g, '');
  };
  assert.match(text(0), /FMSnot attached/);
  assert.match(text(1), /FMSattached/);
  assert.match(text(undefined), /FMS—/);
});

// REQ-OPS-20: /hw/status `configured` means the RoboRIO acknowledged
// the configuration push, commissioned or not; the gateway State's own
// `configured` also requires `commissioned`. A label of plain "Configured"
// reads as the second, so an uncommissioned robot looked ready. The robot and
// hardware panels name it for what it is.
test('hw/status/configured is labelled as the config acknowledgement', () => {
  const timestamp_ns = '1000000000';
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '0', timestamp_ns, dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'hw/status/configured': 1, 'hw/status/commissioned': 0,
                 'hw/status/state_age_us': 5000},
      units: {}, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: timestamp_ns}
  });
  const hardware = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  for (const html of [renderPanel(studio), hardware]) {
    const text = html.replace(/<[^>]*>/g, '');
    assert.match(text, /Config acknowledgedyes/);
    assert.doesNotMatch(text, /Configuredyes/);
  }
});

// --- pure derivations -------------------------------------------------------

test('maskBits lists set bits, none when clear, null when unknown', () => {
  assert.equal(maskBits(0), 'none');
  assert.equal(maskBits(0b1010), '1, 3');
  assert.equal(maskBits(0b1), '0');
  assert.equal(maskBits(undefined), null);
  assert.equal(maskBits(NaN), null);
  assert.equal(maskBits(-1), null);
});

test('windowDelta measures the change over the trailing window', () => {
  const series: Series = {
    t0_ns: '0',
    times: new Float64Array([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    values: {c: new Float64Array([10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 25])}
  };
  const {current, delta} = windowDelta(series, 'c', 10);
  assert.equal(current, 25);
  // Ten seconds before the cursor (11 s) is 1 s, whose value was 11.
  assert.equal(delta, 14);

  // A single finite reading has no history to change against.
  const single: Series = {
    t0_ns: '0',
    times: new Float64Array([0]),
    values: {c: new Float64Array([5])}
  };
  assert.deepEqual(windowDelta(single, 'c', 10), {current: 5, delta: 0});

  // A column that is all NaN reports nothing at all.
  const empty: Series = {
    t0_ns: '0',
    times: new Float64Array([0, 1]),
    values: {c: new Float64Array([NaN, NaN])}
  };
  assert.deepEqual(windowDelta(empty, 'c', 10), {current: null, delta: null});
});

test('phaseFromSeries reads the current, previous and held duration', () => {
  const labels = ['IDLE', 'SPINUP', 'FEED', 'DRIVE', 'HOLD'];
  const series: Series = {
    t0_ns: '0',
    times: new Float64Array([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    // IDLE for 0-3, FEED from 4 onward.
    values: {p: new Float64Array([0, 0, 0, 0, 2, 2, 2, 2, 2, 2, 2, 2])}
  };
  const phase = phaseFromSeries(series, 'p', labels);
  assert.equal(phase.current, 'FEED');
  assert.equal(phase.previous, 'IDLE');
  assert.equal(phase.seconds, 7);  // 11 s cursor - 4 s change

  // One phase throughout the retained history: no previous phase, held since
  // the first sample.
  const one: Series = {
    t0_ns: '0',
    times: new Float64Array([0, 1, 2]),
    values: {p: new Float64Array([2, 2, 2])}
  };
  const single = phaseFromSeries(one, 'p', labels);
  assert.equal(single.current, 'FEED');
  assert.equal(single.previous, null);
  assert.equal(single.seconds, 2);
});

test('badgeFor highlights only the non-neutral enum label', () => {
  const labels = ['DRIVE', 'GATEWAY_NOT_READY', 'TARGET_DISABLED'];
  assert.equal(badgeFor(0, labels), null);       // neutral
  assert.equal(badgeFor(1, labels), 'GATEWAY_NOT_READY');
  assert.equal(badgeFor(undefined, labels), null);
  assert.equal(badgeFor(2, []), null);           // no labels
  assert.equal(badgeFor(9, labels), null);       // out of range
});

// --- rendering --------------------------------------------------------------

test('recent events show only the last eight', () => {
  const events: RobotEvent[] = Array.from({length: 10}, (_, i) => ({
    id: `e${i}`, t_ns: String(1735689600000000000n + BigInt(i) * 1000000000n),
    severity: 'info', category: 'hardware', title: `event-${i}`
  }));
  const html = renderPanel(createStaticStudio({events}));
  for (let i = 0; i < 10; i++)
    assert.equal(html.includes(`event-${i}<`), i >= 2, `event-${i}`);
});

// REQ-OPS-38: the Routine card names the selected routine by the label of
// <owner>/state/routine_index, and shows the index when the channel has no
// labels or the index is out of their range.
test('the routine card shows the routine label, else its index', () => {
  const text = (value: number, labels: string[]|null) => {
    const name = 'autonomous/state/routine_index';
    return renderPanel(createStaticStudio({
      frames: [{
        stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels: {[name]: value}, exact: {[name]: String(value)},
        units: {[name]: ''}, labels: labels ? {[name]: labels} : {}
      }],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
    })).replace(/<[^>]*>/g, '|');
  };
  const routine = (html: string) =>
      html.slice(html.indexOf('Routine'), html.indexOf('Pose')).match(/\|([^|]+)\|+selected while/)?.[1];
  assert.equal(routine(text(1, ['none', 'two_piece', 'four_piece_amp'])), 'two_piece');
  assert.equal(routine(text(3, ['none', 'two_piece', 'four_piece_amp'])), '3');
  assert.equal(routine(text(2, null)), '2');
});

// REQ-OPS-37: every alert of the session is on the page once, with how often it
// was raised. The verdict names active warnings and errors, with how long they
// have been on; the Alerts card holds active notices, by level word, and the
// alerts that have cleared.
test('the robot page names each alert once, active in the verdict and cleared in the card', () => {
  const alerts = {
    'hw/status/alert_error_link_lost': AlertLevel.Error,
    'drivetrain/status/alert_warning_module_offset': AlertLevel.Warning,
    'autonomous/status/alert_info_routine_not_selected': AlertLevel.Info
  };
  const frame = (ms: number, on: string[]) => ({
    stream_id: 'a', sequence_id: String(ms), timestamp_ns: String(ms * 1000000),
    dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: Object.fromEntries(Object.keys(alerts).map(n => [n, on.includes(n) ? 1 : 0])),
    units: Object.fromEntries(Object.keys(alerts).map(n => [n, ''])), labels: {}, alerts
  });
  const text = (frames: ReturnType<typeof frame>[]) => renderPanel(createStaticStudio({
    frames, playback: {mode: 'PAUSED', cursor_ns: frames.at(-1)!.timestamp_ns}
  })).replace(/<[^>]*>/g, '|');
  const html = text([
    frame(1000, ['drivetrain/status/alert_warning_module_offset']),
    frame(1100, []),
    frame(1200, ['autonomous/status/alert_info_routine_not_selected',
                 'drivetrain/status/alert_warning_module_offset',
                 'hw/status/alert_error_link_lost']),
    frame(1300, ['autonomous/status/alert_info_routine_not_selected',
                 'drivetrain/status/alert_warning_module_offset'])
  ]);
  const verdict = html.slice(0, html.indexOf('Alerts'));
  assert.match(verdict, /drivetrain: module offset\|+ ?\|*for 100[^|]* · ×2\|/);
  const active = html.slice(html.indexOf('Alerts'), html.indexOf('Cleared'));
  assert.match(active, /INFO\|+autonomous\|+routine not selected/);
  assert.doesNotMatch(active, /link lost/);
  const cleared = html.slice(html.indexOf('Cleared'), html.indexOf('Recent events'));
  assert.match(cleared, /ERROR\|+hw\|+link lost\|+first [^|]* ×1\|/);
  for (const text of ['module offset', 'routine not selected', 'link lost'])
    assert.equal(html.split(text).length - 1, 1, `${text} is on the page once`);

  const quiet = text([frame(1000, [])]);
  assert.match(quiet, /no active alerts/);
  assert.match(quiet, /no alerts raised/);
});

// REQ-OPS-23: the Power card labels each CAN bus by its declared bus name when
// present, and falls back to "CAN can_s2" / "CAN bus N" when declared is absent.
test('the power card labels CAN buses from the declared graph and falls back when absent', () => {
  const B = 'hw/status/can_buses/';
  const frame = {
    stream_id: 'a', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: {
      'hw/status/battery_v': 12.4, 'hw/status/can_bus_count': 2,
      [B + '0/read_state']: 1, [B + '0/utilization_frac']: 0.10,
      [B + '1/read_state']: 1, [B + '1/utilization_frac']: 0.35
    },
    units: {}, labels: {}
  };
  const named = renderPanel(createStaticStudio({
    frames: [frame],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'},
    system: {
      declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'Shooter']}
    }
  })).replace(/<[^>]*>/g, '|');
  assert.match(named, /CAN can_s2\|+10%/);
  assert.match(named, /CAN Shooter\|+35%/);
  assert.doesNotMatch(named, /CAN bus 1/);

  const fallback = renderPanel(createStaticStudio({
    frames: [frame],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  })).replace(/<[^>]*>/g, '|');
  assert.match(fallback, /CAN can_s2\|+10%/);
  assert.match(fallback, /CAN bus 1\|+35%/);

  // A configured bus literally starting with "CAN " keeps its "CAN " card
  // prefix rather than being misread as the unnamed fallback.
  const canPrefixed = renderPanel(createStaticStudio({
    frames: [frame],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'},
    system: {
      declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'CAN x']}
    }
  })).replace(/<[^>]*>/g, '|');
  assert.match(canPrefixed, /CAN CAN x\|+35%/);
});

// REQ-OPS-23, REQ-OPS-37 (Ticket #2): Robot panel shows one waiting state on
// disconnected startup, never claims "0 ACTIVE" alerts when alert channels are
// absent or stale, and does not mark absent Demo channels as stale.
test('robot panel separates waiting, absent, current, and stale alert states fail-closed', () => {
  // 1. Disconnected startup: single waiting message, no STALE, no "0 ACTIVE".
  const idleHtml = renderPanel(createStaticStudio({
    playback: {mode: 'LIVE_STREAMING', connection: 'idle', status: 'Disconnected',
               cursor_ns: null, bounds: null}
  }));
  assert.match(idleHtml, /Waiting for robot telemetry/);
  assert.doesNotMatch(idleHtml, /STALE/);
  assert.doesNotMatch(idleHtml, /0 ACTIVE/);

  // 2. Data present without alert channels in dictionary: NEVER "0 ACTIVE".
  const noAlertHtml = renderPanel(createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'hw/state/driver_station/connected': 1,
                 'hw/state/driver_station/enabled': 0},
      units: {}, labels: {}
    }],
    playback: {connection: 'demo', mode: 'LIVE_STREAMING',
               cursor_ns: '1000000000', clock_ns: '1000000000'}
  }));
  assert.match(noAlertHtml, /NO ALERT CHANNELS/);
  assert.doesNotMatch(noAlertHtml, /0 ACTIVE/);
  // Absent channels (battery, link, match time, etc.) are not marked STALE.
  assert.doesNotMatch(noAlertHtml, /STALE/);

  // 3. Alert channel present and current with actual 0 value -> "0 ACTIVE".
  const alertFrame = {
    stream_id: 'a', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: {'hw/status/alert_error_link_lost': 0, 'hw/status/battery_v': 0,
               'hw/status/state_age_us': 0},
    units: {}, labels: {},
    alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}
  };
  const currentZeroHtml = renderPanel(createStaticStudio({
    frames: [alertFrame],
    playback: {connection: 'live', mode: 'LIVE_STREAMING',
               cursor_ns: '1000000000', clock_ns: '1000000000'}
  }));
  assert.match(currentZeroHtml, /0 ACTIVE/);
  assert.match(currentZeroHtml, /0\.00 V/);
  assert.match(currentZeroHtml, /0 µs/);
  assert.doesNotMatch(currentZeroHtml, /STALE/);

  // 4. Stream stops (1.5 s old): alert status fails closed as STALE with age
  // instead of claiming "0 ACTIVE".
  const staleZeroHtml = renderPanel(createStaticStudio({
    frames: [alertFrame],
    playback: {connection: 'live', mode: 'LIVE_STREAMING',
               cursor_ns: '1000000000', clock_ns: '2500000000'}
  }));
  assert.doesNotMatch(staleZeroHtml, /0 ACTIVE/);
  assert.match(staleZeroHtml, /Alert telemetry stale \(1\.50 s old\)/);
  assert.match(staleZeroHtml, /active fault status unknown/);
});

// REQ-OPS-37, REQ-OPS-38 (Ticket #7): Robot panel puts robot condition
// (Driver Station, Power, Link, Alerts) ahead of Routine and Pose, and clamps
// long routine names cleanly so injected alerts stay above the fold.
// The verdict holds the active alert, ahead of everything else, so there is no
// Alerts card repeating it.
test('robot panel leads with the active alert, DS, Power and Link ahead of long routine names', () => {
  const longRoutine =
      'four_piece_source_side_with_midline_sweep_and_fallback_amp_score_competition_verified_v42';
  const html = renderPanel(createStaticStudio({
    frames: [{
      stream_id: 'a', sequence_id: '1', timestamp_ns: '2000000000', dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/state/driver_station/connected': 1,
        'hw/state/driver_station/enabled': 1,
        'hw/state/driver_station/autonomous': 1,
        'hw/status/battery_v': 12.1,
        'hw/status/state_age_us': 4000,
        'hw/status/alert_error_link_lost': 1,
        'autonomous/state/routine_index': 1,
        'autonomous/state/phase': 1
      },
      units: {},
      labels: {
        'autonomous/state/routine_index': ['none', longRoutine],
        'autonomous/state/phase': ['idle', 'running']
      },
      alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}
    }],
    playback: {connection: 'live', mode: 'LIVE_STREAMING',
               cursor_ns: '2000000000', clock_ns: '2000000000'}
  }));
  const dsIdx = html.indexOf('<h2>Driver Station</h2>');
  const powerIdx = html.indexOf('<h2>Power</h2>');
  const linkIdx = html.indexOf('<h2>Link</h2>');
  const alertIdx = html.indexOf('hw: link lost');
  const routineIdx = html.indexOf('<h2>Routine</h2>');
  const poseIdx = html.indexOf('<h2>Pose</h2>');
  assert.ok(dsIdx >= 0 && dsIdx < powerIdx, 'DS leads Power');
  assert.ok(powerIdx < linkIdx, 'Power leads Link');
  assert.ok(alertIdx >= 0 && alertIdx < dsIdx, 'the active alert leads DS');
  assert.ok(linkIdx < routineIdx, 'Link leads Routine');
  assert.ok(routineIdx < poseIdx, 'Routine leads Pose');
  assert.equal(html.split('link lost').length - 1, 1, 'named once');
  assert.doesNotMatch(html, /<h2>Alerts<\/h2>/);
  assert.match(html, new RegExp(`class="routine-label" title="${longRoutine}"`));
});
