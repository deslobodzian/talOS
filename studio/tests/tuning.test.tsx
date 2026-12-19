// Studio Live Tuning panel tests:
// bridge HTTP URL derivation, model validation, Requested-vs-Actual hardware
// reconciliation, Saved-vs-Unsaved tracking, read-only Copy TOML Patch fallback,
// native <dialog> save confirmation, follower read-only handling, and error states.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  classifyDisabledGate,
  type DisabledGate,
  type MotorGains,
  type MotorTuningEntry,
  type MotorTuningSnapshot,
  type ParamTuningEntry,
  type TuningResponse,
} from '../src/data/disabled_writes';
import {useBridgeHttpUrl} from '../src/data/hooks';
import {RecordedSource} from '../src/data/recorded';
import {
  bridgeHttpBaseUrl,
  createStaticStudio,
  createWorkerStudio,
  StudioProvider,
} from '../src/data/studio';
import type {WorkerPort} from '../src/data/worker-client';
import {panelNode} from '../src/layout/tree';
import {panelById} from '../src/panels/registry';
import {
  tuningPanel,
  TuningPanelView,
  type TuningViewProps,
} from '../src/panels/tuning';
import {
  classifyTuningHttpError,
  countUnsavedItems,
  isMotorDraftModifiedAgainst,
  motorDraftFromEntry,
  paramDraftFromEntry,
  parseTuningResponse,
  reconcileMotorSlot,
  validateMotorDraft,
  validateParamDraft,
} from '../src/panels/tuning/model';
import {WorkspaceArea, type WorkspaceCallbacks} from '../src/shell/WorkspaceArea';

function makeGains(overrides: Partial<MotorGains> = {}): MotorGains {
  return {
    p: 0.4,
    i: 0.0,
    d: 0.01,
    s: 0.15,
    v: 0.12,
    a: 0.02,
    g: 0.35,
    gravity_type: 'elevator_static',
    ...overrides
  };
}

function makeSnapshot(overrides: Partial<MotorTuningSnapshot> = {}): MotorTuningSnapshot {
  return {
    slots: [makeGains(), makeGains({p: 0.2}), makeGains({p: 0.0})],
    cruise_velocity_rps: 40,
    acceleration_rps2: 80,
    jerk_rps3: 400,
    motion_magic_expo_kv: 0.12,
    motion_magic_expo_ka: 0.01,
    ...overrides
  };
}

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

function makeMotor(overrides: Partial<MotorTuningEntry> = {}): MotorTuningEntry {
  const saved = makeSnapshot();
  return {
    id: 1,
    name: 'elevator.left',
    motor_name: 'left',
    subsystem: 'elevator',
    controller: 'TalonFX',
    is_follower: false,
    max_velocity_rps: 100,
    saved,
    requested: null,
    actual: saved,
    last_status: 'OK',
    last_request_id: 3,
    dirty: false,
    ...overrides
  };
}

function makeFollower(overrides: Partial<MotorTuningEntry> = {}): MotorTuningEntry {
  return makeMotor({
    id: 2,
    name: 'elevator.right',
    motor_name: 'right',
    controller: 'TalonFXS',
    is_follower: true,
    dirty: false,
    ...overrides
  });
}

function makeParam(overrides: Partial<ParamTuningEntry> = {}): ParamTuningEntry {
  return {
    subsystem: 'shooter',
    key: 'target_rps',
    key_id: '12345678901234',
    saved_value: 55.0,
    requested_value: null,
    dirty: false,
    live_tunable: true,
    ...overrides
  };
}

function makeTuningResponse(overrides: Partial<TuningResponse> = {}): TuningResponse {
  return {
    writes_enabled: true,
    save_toml_supported: true,
    config_path: '/home/robot/config/robot.toml',
    config_sha256: '0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef',
    disabled_gate: makeGate(),
    motors: [makeMotor(), makeFollower()],
    params: [makeParam()],
    ...overrides
  };
}

function baseViewProps(overrides: Partial<TuningViewProps> = {}): TuningViewProps {
  const data = overrides.data !== undefined ? overrides.data : makeTuningResponse();
  const motor = data?.motors[0] ?? null;
  const param = data?.params[0] ?? null;
  return {
    bridgeHttpUrl: 'http://127.0.0.1:5800',
    loading: false,
    offline: false,
    data,
    selection: motor ? {kind: 'motor', id: motor.id} : null,
    slot: 0,
    motorDraft: motor ? motorDraftFromEntry(motor, 0) : null,
    paramDraft: param ? paramDraftFromEntry(param) : '',
    busy: false,
    error: null,
    notice: '',
    saveDialog: null,
    patchPreview: null,
    onRefresh() {},
    onSelect() {},
    onSlotChange() {},
    onMotorFieldChange() {},
    onGravityChange() {},
    onParamDraftChange() {},
    onApply() {},
    onReset() {},
    onRequestSaveDialog() {},
    onConfirmSave() {},
    onCancelSave() {},
    onCopyPatch() {},
    onDismissPatch() {},
    ...overrides
  };
}

// REQ-SAFE-49: bridge HTTP base URL converts ws/wss to http/https, strips
// /telemetry, tracks live connect/demo transitions, and masks during recordings.
test('bridgeHttpBaseUrl and useBridgeHttpUrl derive origin cleanly (REQ-SAFE-49)', () => {
  assert.equal(bridgeHttpBaseUrl('ws://127.0.0.1:5800/telemetry'), 'http://127.0.0.1:5800');
  assert.equal(bridgeHttpBaseUrl('wss://robot.local:5800/telemetry?t=1#x'), 'https://robot.local:5800');
  assert.equal(bridgeHttpBaseUrl('http://127.0.0.1:5800'), null);
  assert.equal(bridgeHttpBaseUrl('not-a-url'), null);
  assert.equal(bridgeHttpBaseUrl(null), null);

  let port: WorkerPort = {
    onmessage: null, onerror: null, onmessageerror: null, postMessage() {}, terminate() {}
  };
  const fakePort = (): WorkerPort => (port = {
    onmessage: null, onerror: null, onmessageerror: null, postMessage() {}, terminate() {}
  });
  const workerStudio = createWorkerStudio(fakePort, {now: () => 0, watch: () => {}});
  assert.equal(workerStudio.bridgeUrl, null);
  assert.equal(workerStudio.bridgeHttpBaseUrl(), null);
  workerStudio.actions.connect('ws://10.0.42.2:5800/telemetry');
  assert.equal(workerStudio.bridgeUrl, 'ws://10.0.42.2:5800/telemetry');
  assert.equal(workerStudio.bridgeHttpBaseUrl(), 'http://10.0.42.2:5800');
  workerStudio.actions.demo();
  assert.equal(workerStudio.bridgeUrl, null);
  assert.equal(workerStudio.bridgeHttpBaseUrl(), null);
  // Stop WorkerClient's heartbeat timer so Node exits immediately.
  port.onerror?.call(port as Worker, {message: 'cleanup', preventDefault() {}} as ErrorEvent);

  function Probe() {
    const url = useBridgeHttpUrl();
    return <span>{url ?? 'NONE'}</span>;
  }
  const studio = createStaticStudio({bridgeUrl: 'ws://127.0.0.1:5800/telemetry'});
  assert.equal(
      renderToStaticMarkup(<StudioProvider studio={studio}><Probe/></StudioProvider>),
      '<span>http://127.0.0.1:5800</span>');

  const recorded = new RecordedSource(
      'http://review.test', 's1', [],
      {start_ns: '0', end_ns: '1000', origin_wall_ns: '0',
       max_series_values: 16, max_series_channels: 4, gaps: []},
      async () => new Response('', {status: 404}),
      {now: () => 0, every: () => () => {}});
  studio.openRecorded(recorded);
  assert.equal(
      renderToStaticMarkup(<StudioProvider studio={studio}><Probe/></StudioProvider>),
      '<span>NONE</span>');
  studio.closeRecorded();
});

// REQ-SAFE-49: tuning panel registration and live-only recording behavior.
test('tuning panel is registered live-only and explains why in recorded mode (REQ-SAFE-49)', () => {
  const registered = panelById('tuning');
  assert.ok(registered);
  assert.equal(registered.title, 'Tuning');
  assert.equal(registered.recorded, false);
  assert.equal(
      registered.liveOnlyReason,
      'Live-only: disabled tuning requires a live robot connection');

  const studio = createStaticStudio();
  const recorded = new RecordedSource(
      'http://review.test', 's1', [],
      {start_ns: '0', end_ns: '1000', origin_wall_ns: '0',
       max_series_values: 16, max_series_channels: 4, gaps: []},
      async () => new Response('', {status: 404}),
      {now: () => 0, every: () => () => {}});
  studio.openRecorded(recorded);
  const callbacks: WorkspaceCallbacks = {
    onSplit() {}, onClose() {}, onSwitch() {}, onConfig() {},
    onResize() {}, onMaximize() {}, onFocusPanel() {}
  };
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <WorkspaceArea root={panelNode('tuning', 't1', undefined)} maximized={null}
                       callbacks={callbacks}/>
      </StudioProvider>);
  assert.match(html, /Live-only: disabled tuning requires a live robot connection/);
  studio.closeRecorded();

  // Live studio without connected bridge renders connection guidance.
  const disconnectedHtml = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio()}>
        <tuningPanel.component config={tuningPanel.defaultConfig} setConfig={() => {}}
                               instanceId="t2"/>
      </StudioProvider>);
  assert.match(disconnectedHtml, /Connect to a live robot bridge/);
});

// REQ-SAFE-49, REQ-SAFE-09, REQ-CONTRACT-03: validation matches
// talOS/hardware/config.cc and tuning.cc (finite checks, non-negative gains
// except signed kS/kG, positive MotionMagic cruise/accel/expo, unlimited 0
// jerk, cruise <= max_velocity_rps, follower block).
test('validateMotorDraft and validateParamDraft enforce hardware bounds (REQ-SAFE-49)', () => {
  const motor = makeMotor({max_velocity_rps: 90});
  const baseDraft = motorDraftFromEntry(motor, 0);

  // Valid with negative kG and negative kS (matches talOS/hardware/config.cc).
  const negKg = validateMotorDraft(motor, 0, {...baseDraft, g: '-0.25', s: '-0.15'});
  assert.equal(negKg.ok, true);
  if (negKg.ok) {
    assert.equal(negKg.gains.g, -0.25);
    assert.equal(negKg.gains.s, -0.15);
  }

  // Zero MotionMagic cruise, accel, expo_kv, expo_ka rejected, while zero jerk
  // (unlimited) is allowed.
  for (const key of [
         'cruise_velocity_rps',
         'acceleration_rps2',
         'motion_magic_expo_kv',
         'motion_magic_expo_ka',
       ] as const) {
    const zeroMm = validateMotorDraft(motor, 0, {...baseDraft, [key]: '0'});
    assert.equal(zeroMm.ok, false, `${key} = 0 must be rejected`);
    if (!zeroMm.ok) assert.ok(zeroMm.fieldErrors[key]);
  }
  const zeroJerk = validateMotorDraft(motor, 0, {...baseDraft, jerk_rps3: '0'});
  assert.equal(zeroJerk.ok, true);

  // Non-finite and empty rejected.
  const nanP = validateMotorDraft(motor, 0, {...baseDraft, p: 'NaN'});
  assert.equal(nanP.ok, false);
  const emptyD = validateMotorDraft(motor, 0, {...baseDraft, d: '   '});
  assert.equal(emptyD.ok, false);

  // Negative non-kG gain rejected.
  const negP = validateMotorDraft(motor, 0, {...baseDraft, p: '-0.1'});
  assert.equal(negP.ok, false);
  if (!negP.ok) assert.ok(negP.fieldErrors.p);

  // Negative MotionMagic field rejected.
  const negAccel = validateMotorDraft(motor, 0, {...baseDraft, acceleration_rps2: '-5'});
  assert.equal(negAccel.ok, false);
  if (!negAccel.ok) assert.ok(negAccel.fieldErrors.acceleration_rps2);

  // Cruise velocity above max_velocity_rps rejected.
  const overMax = validateMotorDraft(motor, 0, {...baseDraft, cruise_velocity_rps: '90.1'});
  assert.equal(overMax.ok, false);
  if (!overMax.ok) assert.match(overMax.fieldErrors.cruise_velocity_rps ?? '', /90 rps/);

  // Follower motor always rejected for editing.
  const follower = makeFollower();
  const followerRes = validateMotorDraft(follower, 0, baseDraft);
  assert.equal(followerRes.ok, false);
  if (!followerRes.ok) assert.match(followerRes.summary, /Follower/);

  // Param validation.
  assert.deepEqual(validateParamDraft('-12.5'), {ok: true, value: -12.5});
  assert.equal(validateParamDraft('Infinity').ok, false);
  assert.equal(validateParamDraft('').ok, false);
});

// REQ-SAFE-49: Requested-vs-Actual hardware reconciliation and dirty tracking.
test('reconcileMotorSlot and dirty helpers classify OK, PENDING, MISMATCH, and refusals (REQ-SAFE-49)', () => {
  const saved = makeSnapshot();
  const modified = makeSnapshot({
    slots: [makeGains({p: 0.8}), saved.slots[1], saved.slots[2]],
    cruise_velocity_rps: 50
  });

  // Synced OK.
  const okMotor = makeMotor({saved, requested: modified, actual: modified, last_status: 'OK', dirty: true});
  const okRec = reconcileMotorSlot(okMotor, 0);
  assert.equal(okRec.kind, 'ok');
  assert.equal(okRec.mismatchedFields.size, 0);

  // Hardware readback mismatch identifies exact differing fields.
  const mismatchMotor = makeMotor({saved, requested: modified, actual: saved, last_status: 'OK', dirty: true});
  const misRec = reconcileMotorSlot(mismatchMotor, 0);
  assert.equal(misRec.kind, 'mismatch');
  assert.equal(misRec.label, 'MISMATCH');
  assert.ok(misRec.mismatchedFields.has('p'));
  assert.ok(misRec.mismatchedFields.has('cruise_velocity_rps'));
  assert.ok(!misRec.mismatchedFields.has('d'));

  // Pending & Refused statuses.
  assert.equal(reconcileMotorSlot(makeMotor({last_status: 'PENDING'}), 0).label, 'PENDING');
  assert.equal(
      reconcileMotorSlot(makeMotor({last_status: 'REFUSED_ENABLED'}), 0).label,
      'REFUSED_ENABLED');
  assert.equal(reconcileMotorSlot(makeMotor({actual: null, last_status: 'NONE'}), 0).label, 'NO READBACK');

  // Dirty counting and draft diffing.
  const resp = makeTuningResponse({
    motors: [okMotor, makeFollower()],
    params: [makeParam({requested_value: 60, dirty: true})]
  });
  assert.equal(countUnsavedItems(resp), 2);
  assert.equal(isMotorDraftModifiedAgainst(saved, 0, motorDraftFromEntry(okMotor, 0)), true);
  assert.equal(isMotorDraftModifiedAgainst(saved, 0, motorDraftFromEntry(makeMotor(), 0)), false);

  // Parser accepts valid response and rejects malformed data.
  assert.ok(parseTuningResponse(resp) !== null);
  assert.equal(parseTuningResponse({writes_enabled: true}), null);
});

// REQ-SAFE-35, REQ-SAFE-49: SSR rendering verifies operational trust signals,
// zero dead controls on read-only/bundle modes, follower read-only, <dialog>
// save diff confirmation, and 409 disk-conflict reload prompt.
test('TuningPanelView renders all gate states, Copy TOML Patch fallback, Save dialog, and conflict UI (REQ-SAFE-35, REQ-SAFE-49)', () => {
  // 1. Disabled ready + writable + save_toml_supported = true + 1 dirty motor.
  const dirtyReq = makeSnapshot({
    slots: [makeGains({p: 0.75}), makeGains({p: 0.2}), makeGains({p: 0})]
  });
  const dirtyMotor = makeMotor({
    requested: dirtyReq,
    actual: makeSnapshot(),
    dirty: true
  });
  const writableData = makeTuningResponse({
    motors: [dirtyMotor, makeFollower()],
    save_toml_supported: true
  });
  const readyHtml = renderToStaticMarkup(<TuningPanelView {...baseViewProps({data: writableData})}/>);
  assert.match(readyHtml, /READY — DISABLED/);
  assert.match(readyHtml, /1 Unsaved/);
  assert.match(readyHtml, /robot\.toml/);
  assert.match(readyHtml, /Saved \(TOML\)/);
  assert.match(readyHtml, /Requested \(Input\)/);
  assert.match(readyHtml, /Actual \(Hardware\)/);
  assert.match(readyHtml, /MISMATCH/);
  assert.match(readyHtml, /Apply \(Disabled Only\)/);
  assert.match(readyHtml, /Save to TOML/);
  assert.doesNotMatch(readyHtml, /Copy TOML Patch/);

  // 2. Read-only installed bundle (save_toml_supported = false):
  // renders Copy TOML Patch and NO dead Save to TOML button!
  const bundleData = makeTuningResponse({save_toml_supported: false});
  const bundleHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: bundleData,
        patchPreview: {
          targetFile: '/opt/robot/robot.toml',
          tomlPatch: '[subsystems.elevator.motors.left.slot0]\np = 0.75\n',
          copied: true
        }
      })}/>);
  assert.match(bundleHtml, /Copy TOML Patch/);
  assert.doesNotMatch(bundleHtml, /Save to TOML/);
  assert.match(bundleHtml, /Copied to clipboard/);
  assert.match(bundleHtml, /p = 0\.75/);

  // 3. Read-only bridge (writes_enabled = false): READ-ONLY pill, ZERO write buttons!
  const roData = makeTuningResponse({writes_enabled: false});
  const roHtml = renderToStaticMarkup(<TuningPanelView {...baseViewProps({data: roData})}/>);
  assert.match(roHtml, /READ-ONLY/);
  assert.doesNotMatch(roHtml, /Apply \(Disabled Only\)|Reset to Saved|Save to TOML/);

  // 4. Enabled locked state: LOCKED — ENABLED + disabled Apply button.
  const enabledData = makeTuningResponse({
    disabled_gate: makeGate({allowed: false, ds_enabled: true, hw_enabled: true, reason: 'Robot is enabled'})
  });
  const enabledHtml = renderToStaticMarkup(<TuningPanelView {...baseViewProps({data: enabledData})}/>);
  assert.match(enabledHtml, /LOCKED — ENABLED/);
  assert.match(enabledHtml, /<button[^>]*disabled=""[^>]*>Apply \(Disabled Only\)<\/button>/);

  // 5. Stale & Offline gate classifications.
  assert.equal(
      classifyDisabledGate(makeGate({allowed: false, hw_fresh: false}), {writesEnabled: true}).label,
      'STALE');
  assert.equal(
      classifyDisabledGate(makeGate(), {writesEnabled: true, offline: true}).label,
      'OFFLINE');
  const offlineHtml = renderToStaticMarkup(<TuningPanelView {...baseViewProps({offline: true})}/>);
  assert.match(offlineHtml, /OFFLINE/);

  // 6. Native <dialog> Save to TOML confirmation shows exact target file & TOML diff.
  const dialogHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: writableData,
        saveDialog: {
          targetFile: '/home/robot/config/robot.toml',
          tomlPatch: '--- robot.toml\n+++ robot.toml\n-p = 0.4\n+p = 0.75\n',
          expectedSha256: writableData.config_sha256
        }
      })}/>);
  assert.match(dialogHtml, /<dialog[^>]*open=""/);
  assert.match(dialogHtml, /Confirm Save to TOML/);
  assert.match(dialogHtml, /\/home\/robot\/config\/robot\.toml/);
  assert.match(dialogHtml, /\+p = 0\.75/);
  assert.match(dialogHtml, /Write to TOML/);

  // 7. Follower motor renders read-only notice and zero edit inputs or Apply/Save buttons.
  const followerHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: writableData,
        selection: {kind: 'motor', id: 2}
      })}/>);
  assert.match(followerHtml, /Follower motor — gains are inherited from its leader/);
  assert.doesNotMatch(followerHtml, /<input|Apply \(Disabled Only\)|Save to TOML/);

  // 8. Subsystem param editor renders Saved vs Requested + 409 disk conflict Reload button.
  const conflictErr = classifyTuningHttpError(409, 'File modified on disk (sha256 mismatch)', 'save');
  assert.equal(conflictErr.kind, 'disk_conflict');
  assert.equal(conflictErr.needsReload, true);
  const paramHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: writableData,
        selection: {kind: 'param', subsystem: 'shooter', key: 'target_rps'},
        paramDraft: '62.5',
        error: conflictErr
      })}/>);
  assert.match(paramHtml, /shooter\.target_rps/);
  assert.match(paramHtml, /Reload from disk/);
  assert.match(paramHtml, /sha256 mismatch/);

  // 9. 405, 409 gate lock, 400, 501, and network error classifications.
  assert.equal(classifyTuningHttpError(405, '', 'apply').kind, 'read_only');
  assert.equal(classifyTuningHttpError(409, 'Robot enabled', 'apply').kind, 'gate_locked');
  assert.equal(classifyTuningHttpError(409, 'Robot enabled', 'apply').needsReload, false);
  assert.equal(classifyTuningHttpError(400, 'Negative kP', 'apply').kind, 'validation');
  assert.equal(classifyTuningHttpError(501, '', 'save').kind, 'unsupported');
  assert.equal(classifyTuningHttpError(0, '', 'load').kind, 'network');
});

// REQ-SAFE-49: Studio Tuning honestly distinguishes live-tunable parameters
// from restart-required (TOML-only) parameters and fails closed when
// live_tunable is omitted or malformed.
test('TuningPanelView and parseTuningResponse distinguish live-tunable vs restart-required params (REQ-SAFE-49)', () => {
  // Parser: fails closed to false when live_tunable is omitted; rejects non-boolean.
  const base = makeTuningResponse();
  const omittedRaw = {
    ...base,
    params: [{
      subsystem: 'drivetrain',
      key: 'wheelbase_m',
      key_id: '42',
      saved_value: 0.6,
      requested_value: null,
      dirty: false
    }]
  };
  const parsedOmitted = parseTuningResponse(omittedRaw);
  assert.ok(parsedOmitted !== null);
  assert.equal(parsedOmitted.params[0].live_tunable, false);

  const malformedRaw = {
    ...base,
    params: [{...omittedRaw.params[0], live_tunable: 'yes'}]
  };
  assert.equal(parseTuningResponse(malformedRaw), null);

  // Live-tunable param renders LIVE tag, Live-tunable pill, and Apply button.
  const mixedData = makeTuningResponse({
    params: [
      makeParam({subsystem: 'elevator', key: 'lift.tolerance_rot', saved_value: 0.1, live_tunable: true}),
      makeParam({subsystem: 'elevator', key: 'lift.max_rot', saved_value: 12.0, live_tunable: false})
    ]
  });
  const liveHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: mixedData,
        selection: {kind: 'param', subsystem: 'elevator', key: 'lift.tolerance_rot'},
        paramDraft: '0.15'
      })}/>);
  assert.match(liveHtml, /Live-tunable/);
  assert.match(liveHtml, /Apply \(Disabled Only\)/);
  assert.match(liveHtml, />LIVE</);
  assert.match(liveHtml, />TOML</);

  // Restart-required (TOML-only) param renders Restart Required pill, info
  // banner, Save to TOML (Restart Required), and ZERO Apply / Applied in RAM.
  const tomlOnlyHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: mixedData,
        selection: {kind: 'param', subsystem: 'elevator', key: 'lift.max_rot'},
        paramDraft: '12.5'
      })}/>);
  assert.match(tomlOnlyHtml, /Restart Required/);
  assert.match(tomlOnlyHtml, /no running node registers live tuning/);
  assert.match(tomlOnlyHtml, /Save to TOML \(Restart Required\)/);
  assert.match(tomlOnlyHtml, /Revert Draft/);
  assert.doesNotMatch(tomlOnlyHtml, /Apply \(Disabled Only\)/);
  assert.doesNotMatch(tomlOnlyHtml, /Applied in RAM/);

  // Read-only bundle with TOML-only param offers Copy TOML Patch instead of Save.
  const bundleTomlHtml = renderToStaticMarkup(
      <TuningPanelView {...baseViewProps({
        data: makeTuningResponse({
          save_toml_supported: false,
          params: [makeParam({subsystem: 'elevator', key: 'lift.max_rot', saved_value: 12.0, live_tunable: false})]
        }),
        selection: {kind: 'param', subsystem: 'elevator', key: 'lift.max_rot'},
        paramDraft: '12.5'
      })}/>);
  assert.match(bundleTomlHtml, /Copy TOML Patch/);
  assert.doesNotMatch(bundleTomlHtml, /Save to TOML \(Restart Required\)/);
  assert.doesNotMatch(bundleTomlHtml, /Apply \(Disabled Only\)/);
});
