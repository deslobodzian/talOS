// Unit tests for the Auto panel, Auto workspace preset, 2D Field Auto Path
// overlay, and 3D Pose3D Auto Path geometry.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {
  type EnrichedAutoRoutine,
  type EnrichedAutoStateResponse,
  getAutoOverlayStore,
  resetAutoOverlayStoresForTest,
} from '../src/data/auto_overlay';
import type {DisabledGate} from '../src/data/disabled_writes';
import type {FieldSize, SessionManifest} from '../src/data/manifest';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {Series} from '../src/data/types';
import {
  buildPresetRoot,
  DEFAULT_PAGES,
  presetByName,
} from '../src/layout/presets';
import {listPanelIds} from '../src/layout/tree';
import {
  autoPanel,
  AutoPanelView,
  compactStepLabel,
  type AutoViewProps,
  canStageSimNow,
} from '../src/panels/auto';
import {
  classifyAutoPhase,
  computeAutoRunElapsedS,
  deriveStepStatuses,
  discoverAutoTelemetry,
} from '../src/panels/auto/model';
import {fieldPanel, samplePathChevrons} from '../src/panels/field';
import {PX_PER_M} from '../src/panels/field/geometry';
import {buildAutoPath3dGroup} from '../src/panels/pose3d/auto_path';
import {panelById} from '../src/panels/registry';

const FIELD: FieldSize = {length_m: 16.0, width_m: 8.0};

function makeGate(overrides: Partial<DisabledGate> = {}): DisabledGate {
  return {
    allowed: true,
    reason: 'Robot disabled; writes permitted',
    ds_connected: true,
    ds_enabled: false,
    hw_enabled: false,
    hw_fresh: true,
    ds_fresh: true,
    ...overrides
  };
}

function makeRoutine(overrides: Partial<EnrichedAutoRoutine> = {}): EnrichedAutoRoutine {
  return {
    index: 0,
    name: 'center_score',
    start_pose: {x_m: 2.0, y_m: 2.0, yaw_rad: 0.0},
    start_pose_tolerance_m: 0.5,
    start_heading_tolerance_rad: 0.35,
    estimated_duration_s: 7.5,
    steps: [
      {
        index: 0,
        raw: 'drive_to station_a',
        kind: 'drive',
        label: 'Drive to station_a',
        target_name: 'station_a',
        target_pose: {x_m: 4.0, y_m: 2.0, yaw_rad: 0.0},
        estimated_duration_s: 2.0
      },
      {
        index: 1,
        raw: 'follow curve_1',
        kind: 'path',
        label: 'Follow curve_1',
        target_name: 'curve_1',
        target_pose: {x_m: 6.0, y_m: 4.0, yaw_rad: Math.PI / 2},
        estimated_duration_s: 3.0
      },
      {
        index: 2,
        raw: 'action deploy_item',
        kind: 'action',
        label: 'Action deploy_item',
        target_name: 'deploy_item',
        target_pose: null,
        estimated_duration_s: 1.5
      },
      {
        index: 3,
        raw: 'wait 1.0',
        kind: 'wait',
        label: 'Wait 1.0 s',
        target_name: null,
        target_pose: null,
        estimated_duration_s: 1.0
      }
    ],
    waypoints: [
      {x_m: 2.0, y_m: 2.0, yaw_rad: 0.0, label: 'Start', kind: 'start', step_index: -1},
      {x_m: 4.0, y_m: 2.0, yaw_rad: 0.0, label: 'station_a', kind: 'waypoint', step_index: 0},
      {x_m: 6.0, y_m: 4.0, yaw_rad: Math.PI / 2, label: 'deploy_item', kind: 'event', step_index: 2},
      {x_m: 6.0, y_m: 4.0, yaw_rad: Math.PI / 2, label: 'Goal', kind: 'goal', step_index: 1}
    ],
    trajectory: [
      {x_m: 2.0, y_m: 2.0, yaw_rad: 0.0, t_s: 0.0},
      {x_m: 4.0, y_m: 2.0, yaw_rad: 0.0, t_s: 2.0},
      {x_m: 6.0, y_m: 4.0, yaw_rad: Math.PI / 2, t_s: 5.0}
    ],
    ...overrides
  };
}

function makeAutoResponse(
    overrides: Partial<EnrichedAutoStateResponse> = {}): EnrichedAutoStateResponse {
  return {
    writes_enabled: true,
    disabled_gate: makeGate(),
    field: {length_m: 16.0, width_m: 8.0, alliance_flip: 'rotate'},
    start_pose_tolerance_m: 0.5,
    start_heading_tolerance_rad: 0.35,
    default_index: 0,
    active_index: 0,
    active_fresh: true,
    requested_index: null,
    last_request_id: 2,
    phase: 'IDLE',
    routines: [
      makeRoutine(),
      makeRoutine({
        index: 1,
        name: 'do_nothing',
        start_pose: null,
        estimated_duration_s: 0,
        steps: [],
        waypoints: [],
        trajectory: []
      })
    ],
    ...overrides
  };
}

function baseViewProps(overrides: Partial<AutoViewProps> = {}): AutoViewProps {
  const data = overrides.data !== undefined ? overrides.data : makeAutoResponse();
  const selected = overrides.selectedRoutine !== undefined ?
      overrides.selectedRoutine : (data?.routines[0] ?? null);
  return {
    bridgeHttpUrl: 'http://127.0.0.1:5800',
    recorded: false,
    loading: false,
    offline: false,
    data,
    selectedRoutine: selected,
    telemetryRoutineName: selected?.name ?? '',
    phase: data?.phase ?? 'IDLE',
    phaseDurationS: 1.2,
    elapsedRunS: null,
    telemetryStepIndex: null,
    dsMode: 'disabled',
    dsEnabled: false,
    alliance: 'Blue',
    allianceRed: false,
    effectiveField: {length_m: 16.0, width_m: 8.0, alliance_flip: 'rotate'},
    effectiveStartPose: selected?.start_pose ?? null,
    robotPose: {x: 2.05, y: 2.0, yaw: 0.02},
    startPoseDelta: {
      distance_m: 0.05,
      dx_m: 0.05,
      dy_m: 0,
      heading_err_rad: 0.02,
      heading_err_deg: 1.15,
      pos_ok: true,
      heading_ok: true,
      ok: true
    },
    mismatchAlertActive: false,
    resetPoseAvailable: true,
    autoStage: true,
    busy: false,
    stagingBusy: false,
    feedbackError: '',
    feedbackNote: '',
    onSelectRoutine() {},
    onStepRoutine() {},
    onStageAtStartPose() {},
    onSeedPoseOnly() {},
    onToggleAutoStage() {},
    onRefresh() {},
    ...overrides
  };
}

// REQ-DEV-05, REQ-SAFE-49: panel registration, Auto workspace preset, and config defaults.
test('Auto panel is registered, Auto preset is in DEFAULT_PAGES, and config defaults autoStage true', () => {
  const reg = panelById('auto');
  assert.ok(reg);
  assert.equal(reg.title, 'Auto');
  assert.equal(reg.category, 'Robot');
  assert.equal(reg.recorded, true);

  assert.deepEqual(autoPanel.defaultConfig, {autoStage: true});
  assert.deepEqual(autoPanel.parseConfig(null), {autoStage: true});
  assert.deepEqual(autoPanel.parseConfig({autoStage: false}), {autoStage: false});
  assert.deepEqual(autoPanel.parseConfig({autoStage: 'nope'}), {autoStage: true});

  const autoPreset = presetByName('Auto');
  assert.ok(autoPreset);
  assert.deepEqual(listPanelIds(buildPresetRoot(autoPreset)), ['field', 'auto']);
  assert.ok(DEFAULT_PAGES.includes('Auto'), 'Auto preset must be visible in DEFAULT_PAGES');
});

test('compactStepLabel keeps only the names a step acts on', () => {
  assert.equal(
      compactStepLabel('Deadline: Drive to reef_a & Do raise_arm'), 'reef_a + raise_arm');
  assert.equal(compactStepLabel('Do stow'), 'stow');
  assert.equal(compactStepLabel('Wait 1.00 s'), 'Wait 1.00 s');
  assert.equal(compactStepLabel('Follow lap (split 2)'), 'Follow lap (split 2)');
});

test('Auto panel model classifies phases, step progress, and elapsed run duration', () => {
  assert.equal(classifyAutoPhase('IDLE').tone, 'neutral');
  assert.equal(classifyAutoPhase('DRIVE').tone, 'info');
  assert.equal(classifyAutoPhase('HOLD').tone, 'good');
  assert.equal(classifyAutoPhase('ABORTED').tone, 'bad');
  assert.equal(classifyAutoPhase('INHIBITED').tone, 'warn');

  const steps = makeRoutine().steps;
  assert.deepEqual(
      deriveStepStatuses(steps, 'IDLE', null, null).statuses,
      ['pending', 'pending', 'pending', 'pending']);
  assert.deepEqual(
      deriveStepStatuses(steps, 'HOLD', null, null).statuses,
      ['completed', 'completed', 'completed', 'completed']);
  assert.deepEqual(
      deriveStepStatuses(steps, 'DRIVE', 2, null).statuses,
      ['completed', 'completed', 'active', 'pending']);
  assert.deepEqual(
      deriveStepStatuses(steps, 'ABORTED', 1, null).statuses,
      ['completed', 'aborted', 'pending', 'pending']);
  // Elapsed run time maps cleanly across cumulative step durations (2.0 + 3.0 + 1.5 + 1.0).
  assert.deepEqual(
      deriveStepStatuses(steps, 'DRIVE', null, 3.2).statuses,
      ['completed', 'active', 'pending', 'pending']);

  const series: Series = {
    t0_ns: '0',
    times: Float64Array.from([0, 1, 2, 3.5]),
    values: {'autonomous/state/phase': Float64Array.from([0, 1, 1, 2])}
  };
  const elapsed = computeAutoRunElapsedS(
      series, 'autonomous/state/phase', ['IDLE', 'DRIVE', 'WAIT', 'HOLD']);
  assert.equal(elapsed, 2.5);

  const channels = discoverAutoTelemetry([
    {name: 'autonomous/state/phase', unit: '', labels: ['IDLE', 'DRIVE', 'HOLD']},
    {name: 'autonomous/state/routine_index', unit: '', labels: ['center_score']},
    {name: 'autonomous/status/alert_warning_start_pose_mismatch', unit: '', labels: []}
  ]);
  assert.equal(channels.phaseChannel?.name, 'autonomous/state/phase');
  assert.equal(channels.routineChannel?.name, 'autonomous/state/routine_index');
  assert.equal(
      channels.mismatchAlertChannel?.name,
      'autonomous/status/alert_warning_start_pose_mismatch');
});

// REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49: SSR coverage of sim staging, enabled
// lockout, real-robot read-only/writable modes, start-pose verification, and
// recorded review mode.
test('AutoPanelView renders sim staging, enabled lockout, real-robot read-only, mismatch alert, and steps', () => {
  // 1. Sim mode (disabled, on mark): Reset Sim enabled, Auto-stage checked,
  //    ON MARK green readout, and all step kind badges rendered.
  const simHtml = renderToStaticMarkup(<AutoPanelView {...baseViewProps()}/>);
  assert.match(simHtml, /SIM STAGING/);
  assert.match(simHtml, /Reset Sim/);
  assert.doesNotMatch(simHtml, /<button[^>]*disabled=""[^>]*>Reset Sim/);
  assert.match(simHtml, /Reset on routine change/);
  assert.match(simHtml, /ON MARK/);
  assert.match(simHtml, /0\.05 m/);
  assert.match(simHtml, />DRIVE</);
  assert.match(simHtml, />PATH</);
  assert.match(simHtml, />EVENT</);
  assert.match(simHtml, />WAIT</);

  // 2. Sim mode while enabled: Reset Sim stays available (it disables the robot
  //    first), while the routine stays locked.
  const enabledHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        dsMode: 'autonomous',
        dsEnabled: true,
        phase: 'DRIVE',
        telemetryStepIndex: 1,
        data: makeAutoResponse({
          phase: 'DRIVE',
          disabled_gate: makeGate({allowed: false, ds_enabled: true, hw_enabled: true})
        })
      })}/>);
  assert.match(enabledHtml, /<button[^>]*>Reset Sim</);
  assert.doesNotMatch(enabledHtml, /<button[^>]*disabled=""[^>]*>Reset Sim/);
  assert.match(enabledHtml, /<select[^>]*disabled=""/);
  assert.match(enabledHtml, /status-completed/);
  assert.match(enabledHtml, /status-active/);

  // 3. Real robot writable (resetPoseAvailable = false): ZERO sim staging controls,
  //    offers Seed Estimator Pose button instead.
  const realWritableHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({resetPoseAvailable: false})}/>);
  assert.doesNotMatch(realWritableHtml, /SIM STAGING|Reset Sim|Reset on routine change/);
  assert.match(realWritableHtml, /Seed Estimator Pose/);

  // 4. Real robot read-only (writes_enabled = false, resetPoseAvailable = false):
  //    READ-ONLY badge, disabled select, ZERO write/seed/staging buttons.
  const realReadOnlyHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        resetPoseAvailable: false,
        data: makeAutoResponse({writes_enabled: false, disabled_gate: makeGate({allowed: false})})
      })}/>);
  assert.match(realReadOnlyHtml, /READ-ONLY/);
  assert.doesNotMatch(realReadOnlyHtml, /SIM STAGING|Reset Sim|Seed Estimator Pose|Previous routine/);

  // 5. Start-pose mismatch alert + out-of-tolerance readout.
  const mismatchHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        mismatchAlertActive: true,
        startPoseDelta: {
          distance_m: 1.25,
          dx_m: 1.25,
          dy_m: 0,
          heading_err_rad: 0.7,
          heading_err_deg: 40.1,
          pos_ok: false,
          heading_ok: false,
          ok: false
        }
      })}/>);
  assert.match(mismatchHtml, /alert_warning_start_pose_mismatch/);
  assert.match(mismatchHtml, /MISMATCH ALERT/);
  assert.match(mismatchHtml, /1\.25 m/);
  // Never "ready" beside the alert that says it is not.
  assert.match(mismatchHtml, /NOT READY — OFF START MARK/);
  assert.doesNotMatch(mismatchHtml, />READY — DISABLED/);

  // The start-pose check belongs only before a run (hidden during held runs).
  assert.match(simHtml, /Start-Pose Check/);
  const heldRealHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        resetPoseAvailable: false,
        data: makeAutoResponse({phase: 'HOLD'})
      })}/>);
  assert.doesNotMatch(heldRealHtml, /Start-Pose Check/);
  assert.match(heldRealHtml, /LOCKED — LAST RUN/);
  assert.match(heldRealHtml, /<select[^>]*disabled=""/);
  assert.match(heldRealHtml, /<button[^>]*disabled=""[^>]*>Seed Estimator Pose/);
  assert.doesNotMatch(heldRealHtml, /SIM STAGING|Reset Sim/);

  // 6. Recorded mode renders cleanly with RECORDED pill and zero live controls.
  const recordedHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        bridgeHttpUrl: null,
        recorded: true,
        data: null,
        selectedRoutine: null,
        telemetryRoutineName: 'center_score',
        phase: 'HOLD',
        resetPoseAvailable: false
      })}/>);
  assert.match(recordedHtml, /RECORDED/);
  assert.match(recordedHtml, /center_score/);
  assert.doesNotMatch(recordedHtml, /SIM STAGING|Reset Sim/);
});

// REQ-DEV-05, REQ-SAFE-49: sim re-staging remains unlocked during HOLD/ABORTED/
// paused runs (because POST /api/sim/reset_pose increments sim_match_number to
// unlock IDLE), while real-robot and non-auto-stage selection stay strictly
// locked (LOCKED — LAST RUN).
test('AutoPanelView and AutoPanel allow sim re-staging during held runs while preserving real-robot lockout', () => {
  const twoStageableRoutines = [
    makeRoutine({index: 0, name: 'center_score'}),
    makeRoutine({
      index: 1,
      name: 'left_score',
      start_pose: {x_m: 2.0, y_m: 6.0, yaw_rad: 0.0}
    }),
    makeRoutine({
      index: 2,
      name: 'do_nothing',
      start_pose: null,
      estimated_duration_s: 0,
      steps: [],
      waypoints: [],
      trajectory: []
    })
  ];

  // canStageSimNow only requires disabled & non-e-stopped (never blocked by held run phase).
  assert.equal(canStageSimNow('disabled', false, makeGate()), true);
  assert.equal(canStageSimNow('estop', false, makeGate()), false);
  assert.equal(canStageSimNow('autonomous', true, makeGate()), false);
  assert.equal(canStageSimNow('disabled', false, makeGate({ds_enabled: true})), false);
  assert.equal(canStageSimNow('disabled', false, makeGate({hw_enabled: true})), false);

  for (const heldPhase of ['HOLD', 'ABORTED', 'DRIVE']) {
    const heldData = makeAutoResponse({phase: heldPhase, routines: twoStageableRoutines});

    // 1. Real robot (resetPoseAvailable = false): strictly locked (LOCKED — LAST RUN).
    const realHeldHtml = renderToStaticMarkup(
        <AutoPanelView {...baseViewProps({
          resetPoseAvailable: false,
          autoStage: true,
          phase: heldPhase,
          data: heldData
        })}/>);
    assert.match(realHeldHtml, /LOCKED — LAST RUN/);
    assert.match(realHeldHtml, /<select[^>]*disabled=""/);
    assert.match(realHeldHtml, /<button[^>]*disabled=""[^>]*aria-label="Previous routine"/);
    assert.match(realHeldHtml, /<button[^>]*disabled=""[^>]*aria-label="Next routine"/);
    assert.match(realHeldHtml, /<button[^>]*disabled=""[^>]*>Seed Estimator Pose/);
    assert.doesNotMatch(realHeldHtml, /SIM STAGING|Reset Sim/);

    // 2. Sim (resetPoseAvailable = true) + disabled + autoStage = true:
    //    Reset Sim AND routine dropdown are ENABLED.
    const simAutoStageHtml = renderToStaticMarkup(
        <AutoPanelView {...baseViewProps({
          resetPoseAvailable: true,
          autoStage: true,
          phase: heldPhase,
          data: heldData
        })}/>);
    assert.doesNotMatch(simAutoStageHtml, /Start-Pose Check/);
    assert.match(simAutoStageHtml, /HELD — RESET SIM/);
    assert.match(simAutoStageHtml, /Reset Sim/);
    assert.doesNotMatch(
        simAutoStageHtml,
        /<button[^>]*disabled=""[^>]*>Reset Sim/);
    assert.doesNotMatch(simAutoStageHtml, /<select[^>]*disabled=""/);
    assert.doesNotMatch(
        simAutoStageHtml,
        /<button[^>]*disabled=""[^>]*aria-label="Next routine"/);
    // Routine without start_pose cannot reset a held run, so its option is disabled.
    assert.match(simAutoStageHtml, /<option value="2" disabled="">do_nothing<\/option>/);

    // 3. Sim (resetPoseAvailable = true) + disabled + autoStage = false:
    //    Reset Sim stays ENABLED, while routine dropdown stays LOCKED.
    const simManualStageHtml = renderToStaticMarkup(
        <AutoPanelView {...baseViewProps({
          resetPoseAvailable: true,
          autoStage: false,
          phase: heldPhase,
          data: heldData
        })}/>);
    assert.match(simManualStageHtml, /LOCKED — LAST RUN/);
    assert.match(simManualStageHtml, /Reset Sim/);
    assert.doesNotMatch(
        simManualStageHtml,
        /<button[^>]*disabled=""[^>]*>Reset Sim/);
    assert.match(simManualStageHtml, /<select[^>]*disabled=""/);
    assert.match(
        simManualStageHtml,
        /<button[^>]*disabled=""[^>]*aria-label="Next routine"/);
  }

  // 4. Sim held run on a routine with no start pose (do_nothing) + autoStage = true:
  //    Stage button disabled for do_nothing, but dropdown stays enabled to switch & stage.
  const heldNoStartData = makeAutoResponse({
    phase: 'HOLD',
    active_index: 2,
    routines: twoStageableRoutines
  });
  const heldNoStartHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        resetPoseAvailable: true,
        autoStage: true,
        phase: 'HOLD',
        data: heldNoStartData,
        selectedRoutine: twoStageableRoutines[2],
        effectiveStartPose: null
      })}/>);
  assert.match(heldNoStartHtml, /Selected routine has no configured start pose/);
  assert.doesNotMatch(heldNoStartHtml, /<select[^>]*disabled=""/);

  // 5. Sim held run while E-stopped: both Stage button and dropdown stay locked.
  const estopHeldHtml = renderToStaticMarkup(
      <AutoPanelView {...baseViewProps({
        resetPoseAvailable: true,
        autoStage: true,
        dsMode: 'estop',
        phase: 'HOLD',
        data: makeAutoResponse({phase: 'HOLD', routines: twoStageableRoutines})
      })}/>);
  assert.match(estopHeldHtml, /Clear E-stop before resetting the sim/);
  assert.match(estopHeldHtml, /<button[^>]*disabled=""[^>]*>Reset Sim/);
  assert.match(estopHeldHtml, /<select[^>]*disabled=""/);

  // 6. Full AutoPanel integration inside StudioProvider confirms wiring from store -> view.
  const bridgeHttp = 'http://127.0.0.1:5898';
  const manifest: SessionManifest = {
    session_id: '1', config_path: '/robot.toml', config_sha256: '', output_dir: '/s',
    simulation: true, start_wall_ns: '0', end_wall_ns: '0', nodes: [], field: FIELD
  };
  const disabledFrame: Snapshot = {
    stream_id: 's1',
    sequence_id: '0',
    timestamp_ns: '1000000000',
    dictionary_id: 1,
    chassis: {x: 4.0, y: 2.0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: {
      'hw/state/driver_station/mode': 0,
      'hw/state/driver_station/enabled': 0,
      'hw/state/driver_station/alliance': 0
    },
    units: {},
    labels: {
      'hw/state/driver_station/mode': ['Disabled', 'Autonomous', 'Teleop', 'Test', 'E-Stop'],
      'hw/state/driver_station/alliance': ['Blue', 'Red']
    }
  };
  resetAutoOverlayStoresForTest();
  try {
    const store = getAutoOverlayStore(bridgeHttp);
    store.setSnapshotForTest({
      available: true,
      resetPoseAvailable: true,
      data: makeAutoResponse({phase: 'HOLD', routines: twoStageableRoutines}),
      selectedIndex: 0
    });
    const studio = createStaticStudio({
      frames: [disabledFrame],
      manifest,
      bridgeUrl: 'ws://127.0.0.1:5898/telemetry'
    });
    const panelSimHtml = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <autoPanel.component config={{autoStage: true}} setConfig={() => {}} instanceId="a-sim"/>
        </StudioProvider>);
    assert.match(panelSimHtml, /Reset Sim/);
    assert.doesNotMatch(panelSimHtml, /<button[^>]*disabled=""[^>]*>Reset Sim/);
    assert.doesNotMatch(panelSimHtml, /<select[^>]*disabled=""/);
  } finally {
    resetAutoOverlayStoresForTest();
  }
});

// REQ-DEV-51: FieldPanel overlays alliance-flipped planned path polyline,
// direction chevrons, start-pose ghost + tolerance ring, and waypoint/event pins.
test('FieldPanel renders alliance-flipped Auto path overlay and respects layer toggle', () => {
  const bridgeHttp = 'http://127.0.0.1:5899';
  const manifest: SessionManifest = {
    session_id: '1', config_path: '/robot.toml', config_sha256: '', output_dir: '/s',
    simulation: true, start_wall_ns: '0', end_wall_ns: '0', nodes: [], field: FIELD
  };

  resetAutoOverlayStoresForTest();
  try {
    const store = getAutoOverlayStore(bridgeHttp);
    store.setSnapshotForTest({
      available: true,
      data: makeAutoResponse(),
      selectedIndex: 0
    });

    const makeFrame = (allianceIdx: number, x: number, y: number): Snapshot => ({
      stream_id: 's1',
      sequence_id: '0',
      timestamp_ns: '1000000000',
      dictionary_id: 1,
      chassis: {x, y, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'hw/state/driver_station/alliance': allianceIdx},
      units: {},
      labels: {'hw/state/driver_station/alliance': ['Blue', 'Red']}
    });

    // Blue alliance, robot staged at (2, 2): start pose OK, polyline starts at (100, -100).
    const blueHtml = renderToStaticMarkup(
        <StudioProvider studio={createStaticStudio({
          frames: [makeFrame(0, 2.0, 2.0)],
          manifest,
          bridgeUrl: 'ws://127.0.0.1:5899/telemetry'
        })}>
          <fieldPanel.component config={fieldPanel.defaultConfig}
                                setConfig={() => {}} instanceId="f-blue"/>
        </StudioProvider>);
    assert.match(blueHtml, /class="field-auto-overlay"/);
    assert.match(blueHtml, /class="field-auto-path"/);
    assert.match(blueHtml, /class="field-auto-chevron"/);
    assert.match(blueHtml, /class="field-auto-tolerance-ring"/);
    assert.match(blueHtml, /data-start-ok="true"/);
    assert.match(blueHtml, /Auto: center_score/);
    assert.match(blueHtml, /deploy_item/);
    assert.ok(
        blueHtml.includes(`${2.0 * PX_PER_M},${-2.0 * PX_PER_M}`),
        'Blue start coordinate must map to (100, -100) px');

    // Red alliance (rotate flip: (2, 2) -> (-2, -2) => (-100, 100) px); robot still at (2, 2) => off mark.
    const redHtml = renderToStaticMarkup(
        <StudioProvider studio={createStaticStudio({
          frames: [makeFrame(1, 2.0, 2.0)],
          manifest,
          bridgeUrl: 'ws://127.0.0.1:5899/telemetry'
        })}>
          <fieldPanel.component config={fieldPanel.defaultConfig}
                                setConfig={() => {}} instanceId="f-red"/>
        </StudioProvider>);
    assert.match(redHtml, /data-start-ok="false"/);
    assert.ok(
        redHtml.includes(`${-2.0 * PX_PER_M},${2.0 * PX_PER_M}`),
        'Red start coordinate must rotate-flip to (-100, 100) px');

    // Disabling autoPath layer suppresses the overlay completely.
    const hiddenHtml = renderToStaticMarkup(
        <StudioProvider studio={createStaticStudio({
          frames: [makeFrame(0, 2.0, 2.0)],
          manifest,
          bridgeUrl: 'ws://127.0.0.1:5899/telemetry'
        })}>
          <fieldPanel.component
              config={{...fieldPanel.defaultConfig, layers: {...fieldPanel.defaultConfig.layers, autoPath: false}}}
              setConfig={() => {}} instanceId="f-off"/>
        </StudioProvider>);
    assert.doesNotMatch(hiddenHtml, /class="field-auto-overlay"/);
  } finally {
    resetAutoOverlayStoresForTest();
  }

  // samplePathChevrons produces finite, bounded direction chevrons.
  const chevrons = samplePathChevrons(makeRoutine().trajectory);
  assert.ok(chevrons.length >= 2);
  for (const c of chevrons) {
    assert.ok(Number.isFinite(c.x) && Number.isFinite(c.y) && Number.isFinite(c.angleRad));
  }
});

// REQ-DEV-42, REQ-DEV-56: 3D Auto Path builder produces trajectory line,
// tolerance ring, start heading line, and waypoint markers cleanly in Node.
test('buildAutoPath3dGroup builds trajectory line, start tolerance ring, and waypoints', () => {
  const routine = makeRoutine();
  const group = buildAutoPath3dGroup({
    trajectory: routine.trajectory,
    waypoints: routine.waypoints,
    startPose: routine.start_pose,
    toleranceM: routine.start_pose_tolerance_m,
    startStatus: 'ok'
  });
  const names = group.children.map(c => c.name);
  assert.ok(names.includes('auto-trajectory-line'));
  assert.ok(names.includes('auto-start-tolerance-ring'));
  assert.ok(names.includes('auto-start-heading'));
  // 4 waypoints minus duplicate 'start' marker = 3 waypoint meshes.
  assert.equal(names.filter(n => n.startsWith('auto-wp-')).length, 3);
});
