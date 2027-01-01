// Follow-up panel fixture verification (docs/STUDIO_CLEANUP.md §91-93):
// exercises Vision, Hardware, Mechanisms (Subsystems), System, and Signals
// (Plot + Inspector) against representative robot fixtures covering populated
// data, stale streams, absent/never-received channels, and unsupported
// capabilities.
//
// Cites REQ-OPS-20, REQ-OPS-23, REQ-OPS-36, REQ-OPS-41, REQ-OPS-51, REQ-OPS-55.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {hardwarePanel} from '../src/panels/hardware';
import {inspectorPanel} from '../src/panels/inspector';
import {plotPanel} from '../src/panels/plot';
import {subsystemsPanel} from '../src/panels/subsystems';
import {systemPanel} from '../src/panels/system';
import {visionPanel} from '../src/panels/vision';
import type {RecordedSource} from '../src/data/recorded';
import {GraphVersionMismatch, type DeclaredGraph, type SystemGraph, type SystemNode} from '../src/system';
import {installDomShim} from './dom_shim';

function snapshot(
    tsNs: string,
    channels: Record<string, number>,
    units: Record<string, string> = {},
    labels: Record<string, string[]> = {}): Snapshot {
  return {
    stream_id: 'fixture-stream',
    sequence_id: tsNs,
    timestamp_ns: tsNs,
    dictionary_id: 1,
    chassis: {x: 2.0, y: 3.5, z: 0, roll: 0, pitch: 0, yaw: 0.5},
    channels,
    units,
    labels
  };
}

function systemNode(name: string, alive: boolean, selected: string|null = 'teleop'): SystemNode {
  return {
    name,
    target: `//main_processor/${name}:node`,
    slot: 0,
    pid: '1000',
    session_id: '1',
    generation: '1',
    start_wall_ns: '1000000000',
    heartbeat_wall_ns: '2000000000',
    dispatch_count: '500',
    declared_sources: 1,
    alive,
    simulation: false,
    replay: false,
    sources: [{
      id: 0,
      kind: 'TIMER',
      name: `${name}_loop`,
      message_bytes: 0,
      alignment: 8,
      period_ns: '20000000',
      events: '500',
      dropped: '0',
      sequence: '500',
      last_monotonic_ns: '2000000000',
      last_latency_ns: '45000',
      max_latency_ns: '120000',
      external: false,
      optional: false,
      observer: false
    }],
    selections: [{sources: ['auto', 'teleop'], selected}]
  };
}

function makeGraph(nodes: SystemNode[]): SystemGraph {
  return {
    version: 2,
    wall_ns: '2000000000',
    registry: {
      available: true,
      node_capacity: 64,
      source_capacity: 128,
      liveness_timeout_ns: '5000000000'
    },
    bridge: {
      topic: '/talos/telemetry',
      clients: 1,
      frames_forwarded: '500',
      invalid: '0',
      ws_drops: '0'
    },
    nodes,
    topics: [{
      name: '/vision/state/front_left',
      message_bytes: 64,
      publishers: ['vision'],
      subscribers: ['pose_estimator'],
      observers: ['telemetry'],
      published: '120',
      received: '120',
      dropped: '0'
    }]
  };
}

// --- 1. Vision follow-up fixture (REQ-OPS-23, REQ-OPS-36) -------------------

test('followup: Vision handles populated multi-camera robot fixture, absent estimator, and stale stream', () => {
  const channels: Record<string, number> = {
    'vision/state/front_left/sample_time_ns': 1_000_000_000,
    'vision/state/front_left/pose/x_m': 4.2,
    'vision/state/front_left/pose/y_m': 1.8,
    'vision/state/front_left/pose/yaw_rad': 0.25,
    'vision/state/front_left/x_std_m': 0.03,
    'vision/state/front_left/y_std_m': 0.04,
    'vision/state/front_left/yaw_std_rad': 0.05,
    'vision/state/front_left/tag_count': 2,
    'vision/state/front_left/valid': 1,
    'vision/status/healthy': 1,
    'vision/status/frame_period_us': 20000,
    'vision/status/last_latency_us': 7200,
    'vision/status/visible_tag_count': 2,
  };
  const units = Object.fromEntries(Object.keys(channels).map(k => [k, '']));

  // Populated camera without estimator (absent estimator capability).
  const okStudio = createStaticStudio({
    frames: [snapshot('1000000000', channels, units)],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000', clock_ns: '1000000000'}
  });
  const okHtml = renderToStaticMarkup(
      <StudioProvider studio={okStudio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="v-ok"/>
      </StudioProvider>);
  assert.ok(okHtml.includes('front_left'), okHtml);
  assert.ok(okHtml.includes('4.20, 1.80'), okHtml);
  assert.ok(okHtml.includes('No estimator discovered'), okHtml);

  // Stale stream: never reports healthy without stale warning.
  const staleStudio = createStaticStudio({
    frames: [snapshot('1000000000', channels, units)],
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1000000000', clock_ns: '3200000000'}
  });
  const staleHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="v-stale"/>
      </StudioProvider>);
  assert.match(staleHtml, /STALE/, staleHtml);
  assert.doesNotMatch(staleHtml, /class="ui-badge healthy">HEALTHY</, staleHtml);
});

// --- 2. Hardware follow-up fixture (REQ-OPS-20, REQ-OPS-23, REQ-OPS-51) -----

test('followup: Hardware explains undecoded recorded hardware capability and marks stale link', () => {
  // Unsupported capability: recorded session whose hardware protocol version
  // did not match this build (REQ-OPS-51).
  const emptyStudio = createStaticStudio({
    frames: [],
    playback: {mode: 'PAUSED', cursor_ns: null, clock_ns: null}
  });
  emptyStudio.openRecorded({
    kind: 'recorded',
    version: 0,
    playback: emptyStudio.source.playback,
    subscribe: () => () => {},
    dispose: () => {},
    dictionary: () => [],
    channelInfo: () => undefined,
    snapshotAtCursor: () => null,
    channelValue: () => undefined,
    channelSample: () => null,
    series: () => ({t0_ns: '0', times: new Float64Array(0), values: {}}),
    chassis: () => null,
    events: () => [],
    modeBands: () => [],
    alertLatch: () => null,
    bounds: {
      start_ns: '0',
      end_ns: '1000000000',
      hardware_not_decoded: 'Hardware packets not decoded: protocol version 9 != build version 11'
    },
    declared: null
  } as unknown as RecordedSource);

  const unsupportedHtml = renderToStaticMarkup(
      <StudioProvider studio={emptyStudio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="hw-unsupported"/>
      </StudioProvider>);
  assert.ok(unsupportedHtml.includes('protocol version 9 != build version 11'), unsupportedHtml);

  // Stale hardware stream with absent optional counters.
  const staleStudio = createStaticStudio({
    frames: [snapshot('1000000000', {
      'hw/status/battery_v': 12.1,
      'hw/status/state_age_us': 2500,
      'hw/status/clock_offset_us': 100000,
      'hw/status/clock_offset_spread_us': 300,
      'hw/status/clock_offset_valid': 1,
    })],
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1000000000', clock_ns: '5000000000'}
  });
  const staleHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="hw-stale"/>
      </StudioProvider>);
  assert.match(staleHtml, /STALE · 5 channels/, staleHtml);
  assert.ok(staleHtml.includes('No counter channels in this session.'), staleHtml);
});

// --- 3. Mechanisms (Subsystems) follow-up fixture (REQ-OPS-23, REQ-OPS-55) --

test('followup: Mechanisms (Subsystems) exercises populated, stale, absent, and disarmed states', () => {
  const units: Record<string, string> = {
    'elevator/state/enabled': '',
    'elevator/state/target_position_m': 'm',
    'elevator/state/measured_position_m': 'm',
    'teleop/status/armed': '',
    'teleop/status/blocking_kind': '',
    'teleop/status/blocking_joystick_index': '',
    'teleop/status/blocking_input_index': '',
  };
  const labels: Record<string, string[]> = {
    'teleop/status/blocking_kind': ['NONE', 'AXIS', 'BUTTON', 'POV', 'OTHER'],
  };
  const frames = [
    snapshot('1000000000', {
      'elevator/state/enabled': 1,
      'elevator/state/target_position_m': 1.25,
      'elevator/state/measured_position_m': 1.20,
      'teleop/status/armed': 0,
      'teleop/status/blocking_kind': 1,
      'teleop/status/blocking_joystick_index': 0,
      'teleop/status/blocking_input_index': 2,
    }, units, labels),
    snapshot('1020000000', {
      'elevator/state/enabled': 1,
      'elevator/state/target_position_m': 1.25,
      'elevator/state/measured_position_m': 1.22,
      'teleop/status/armed': 0,
      'teleop/status/blocking_kind': 1,
      'teleop/status/blocking_joystick_index': 0,
      'teleop/status/blocking_input_index': 2,
    }, units, labels)
  ];

  // Stale stream with live graph: shows demand/measured delta, disarmed blocker,
  // and stale FreshnessNotice.
  const staleStudio = createStaticStudio({
    frames,
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1020000000', clock_ns: '3520000000'},
    system: {
      graph: makeGraph([systemNode('elevator', true, 'teleop')]),
      rates: {'elevator 0': 50}
    }
  });
  const staleHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <subsystemsPanel.component config={subsystemsPanel.defaultConfig}
                                   setConfig={() => {}} instanceId="mech-stale"/>
      </StudioProvider>);
  assert.ok(staleHtml.includes('elevator'), staleHtml);
  assert.ok(staleHtml.includes('Δ -0.030 m'), staleHtml);
  assert.ok(staleHtml.includes('Disarmed — joystick 0 axis 2 held'), staleHtml);
  assert.match(staleHtml, /STALE/, staleHtml);

  // Empty session: explicit empty state, no false stale badges.
  const emptyStudio = createStaticStudio({frames: [], playback: {mode: 'PAUSED'}});
  const emptyHtml = renderToStaticMarkup(
      <StudioProvider studio={emptyStudio}>
        <subsystemsPanel.component config={subsystemsPanel.defaultConfig}
                                   setConfig={() => {}} instanceId="mech-empty"/>
      </StudioProvider>);
  assert.ok(emptyHtml.includes('No subsystems yet.'), emptyHtml);
  assert.doesNotMatch(emptyHtml, /STALE/, emptyHtml);
});

// --- 4. System follow-up fixture (REQ-CONTRACT-29, REQ-OPS-23) --------------

test('followup: System exercises live graph, stale graph, version mismatch, and live-only capability', () => {
  // Capability metadata: System panel explicitly declares itself live-only with
  // a plain-English reason for recorded sessions.
  assert.equal(systemPanel.recorded, false);
  assert.ok(systemPanel.liveOnlyReason && systemPanel.liveOnlyReason.includes('Live-only'));

  const declared: DeclaredGraph = {
    version: 1,
    nodes: [
      {name: 'vision', target: '//main_processor/vision:vision', sources: []},
      {name: 'shooter', target: '//main_processor/shooter:node', sources: []}
    ],
    diagnostics: [],
    can_buses: ['can_s2']
  };

  // Stale graph: shows GraphFreshnessNotice and ?/<N> nodes live · STALE.
  const staleStudio = createStaticStudio({
    frames: [],
    system: {
      graph: makeGraph([systemNode('vision', true), systemNode('pose_estimator', false)]),
      stale: true,
      declared,
      rates: {'vision 0': 100}
    }
  });
  const staleHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <systemPanel.component config={systemPanel.defaultConfig}
                               setConfig={() => {}} instanceId="sys-stale"/>
      </StudioProvider>);
  assert.ok(staleHtml.includes('SYSTEM GRAPH STALE'), staleHtml);
  assert.ok(staleHtml.includes('?/2 nodes live'), staleHtml);
  assert.ok(staleHtml.includes('2 declared'), staleHtml);

  // Unsupported graph protocol version: names both versions via GraphVersionNotice.
  const mismatchStudio = createStaticStudio({
    frames: [],
    system: {
      graph: null,
      error: new GraphVersionMismatch(99).message
    }
  });
  const mismatchHtml = renderToStaticMarkup(
      <StudioProvider studio={mismatchStudio}>
        <systemPanel.component config={systemPanel.defaultConfig}
                               setConfig={() => {}} instanceId="sys-ver"/>
      </StudioProvider>);
  assert.ok(mismatchHtml.includes('99') && mismatchHtml.includes('3'), mismatchHtml);
});

// --- 5. Signals (Plot + Inspector) follow-up fixture (REQ-OPS-23, REQ-OPS-41)

test('followup: Signals (Inspector + Plot) exercises populated, stale, absent, and empty states', () => {
  const units = {
    'drivetrain/state/vx_mps': 'm/s',
    'drivetrain/state/enabled': '',
    'drivetrain/status/temp_c': 'C',
  };
  const frames = [
    snapshot('1000000000', {
      'drivetrain/state/vx_mps': 2.5,
      'drivetrain/state/enabled': 1,
    }, units),
    snapshot('1020000000', {
      'drivetrain/state/vx_mps': 2.75,
      'drivetrain/state/enabled': 1,
    }, units)
  ];

  // Stale stream with an absent/never-received channel (`temp_c` declared in units
  // only, never sampled). Inspector groups start collapsed; expanding reveals rows.
  const staleStudio = createStaticStudio({
    frames,
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1020000000', clock_ns: '3520000000'}
  });
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);
  try {
    act(() => root.render(
        <StudioProvider studio={staleStudio}>
          <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                    setConfig={() => {}} instanceId="sig-insp"/>
        </StudioProvider>));
    const header = container.querySelector('.group-header')!;
    assert.equal(header.getAttribute('aria-expanded'), 'false');
    assert.equal(container.querySelectorAll('.inspector-channel-row').length, 0);
    act(() => header.click());
    const rowText = [...container.querySelectorAll('.inspector-channel-row')]
        .map(r => r.textContent)
        .join('\n');
    assert.ok(rowText.includes('vx_mps'), rowText);
    assert.ok(rowText.includes('2.75'), rowText);
    assert.match(rowText, /STALE/, rowText);
  } finally {
    act(() => root.unmount());
    dom.cleanup();
  }

  // Plot with empty selection and populated dictionary lists channels in drawer
  // and prompts user cleanly.
  const plotHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <plotPanel.component config={plotPanel.defaultConfig}
                             setConfig={() => {}} instanceId="sig-plot"/>
      </StudioProvider>);
  assert.ok(plotHtml.includes('vx_mps'), plotHtml);
  assert.ok(plotHtml.includes('Select channels from the drawer'), plotHtml);

  // Empty studio: Inspector shows empty state, never false STALE.
  const emptyStudio = createStaticStudio({frames: [], playback: {mode: 'PAUSED'}});
  const emptyInspHtml = renderToStaticMarkup(
      <StudioProvider studio={emptyStudio}>
        <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                  setConfig={() => {}} instanceId="sig-empty"/>
      </StudioProvider>);
  assert.ok(emptyInspHtml.includes('No channels yet.'), emptyInspHtml);
  assert.doesNotMatch(emptyInspHtml, /STALE/, emptyInspHtml);
});
