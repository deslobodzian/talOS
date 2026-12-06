// Unit, property, failure-mode, and SSR tests for the talOS Autonomous &
// Spatial Path Builder (`studio/auto/web/`).

import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  BackendUnavailableError,
  HttpAutoClient,
  type FetchLike,
} from '../web/src/api_client';
import {
  HeaderBar,
  resolveRobotConfigComparison,
} from '../web/src/components/HeaderBar';
import {LeftRail} from '../web/src/components/LeftRail';
import {RightInspector} from '../web/src/components/RightInspector';
import {
  createDemoProject,
  DemoAutoClient,
  DEMO_DYNAMICS,
  DEMO_FIELD,
  evaluatePathOffline,
} from '../web/src/demo_solver';
import {
  canvasToField,
  computeFieldProjection,
  fieldToCanvas,
  sampleAtArcLength,
  transformPoseForAlliance,
  wrapAngleRad,
} from '../web/src/field_math';
import {
  canonicalizePathSpec,
  parsePathJson,
  PathSchemaError,
  sha256Hex,
} from '../web/src/path_schema';
import {
  buildUnifiedDiff,
  parseRoutineStep,
  patchAutonomousTomlPreservingComments,
  validateAndDiffRoutine,
} from '../web/src/routine_grammar';
import {
  evaluateStampEligibility,
  PitTelemetryClient,
  POSE_STALE_THRESHOLD_MS,
  PoseRingBuffer,
  type WebSocketLike,
} from '../web/src/telemetry_client';
import type {SpatialPathSpec} from '../web/src/types';

const validSpec = (): SpatialPathSpec => ({
  version: 1,
  name: 'test_path',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.4,
  default_max_speed_mps: 4.5,
  default_max_accel_mps2: 4.0,
  waypoints: [
    {x_m: 1.5, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 0.2},
    {x_m: 5.0, y_m: 4.5, heading_rad: 0.5},
    {x_m: 7.2, y_m: 2.1, heading_rad: Math.PI, stop: true},
  ],
  zones: [{name: 'slow_zone', s_start_m: 1.0, s_end_m: 3.5, max_speed_mps: 2.0}],
  obstacles: [{name: 'pillar', x_m: 4.0, y_m: 2.2, radius_m: 0.4}],
  events: [{name: 'deploy', s_m: 1.2, action: 'intake_on'}],
});

test('sha256Hex matches Node crypto SHA-256 bit-for-bit', () => {
  const samples = [
    '',
    'talos',
    canonicalizePathSpec(validSpec()),
    'unicode-\u03c0-check-\u2713',
  ];
  for (const s of samples) {
    const expected = createHash('sha256').update(s, 'utf8').digest('hex');
    assert.equal(sha256Hex(s), expected);
  }
});

test('parsePathJson canonicalization round-trips and refuses invalid schemas', () => {
  const spec = validSpec();
  const canonical = canonicalizePathSpec(spec);
  const reparsed = parsePathJson(canonical);
  assert.equal(canonicalizePathSpec(reparsed), canonical);

  assert.throws(() => parsePathJson('{broken'), PathSchemaError);
  assert.throws(
    () => parsePathJson(JSON.stringify({...spec, version: 2})),
    PathSchemaError,
  );
  assert.throws(
    () => parsePathJson(JSON.stringify({...spec, waypoints: [spec.waypoints[0]]})),
    PathSchemaError,
  );
  assert.throws(
    () =>
      parsePathJson(
        JSON.stringify({
          ...spec,
          zones: [{name: 'bad', s_start_m: 4, s_end_m: 2}],
        }),
      ),
    PathSchemaError,
  );
  assert.throws(
    () =>
      parsePathJson(
        JSON.stringify({
          ...spec,
          obstacles: [{name: 'bad', x_m: 1, y_m: 1, radius_m: -0.2}],
        }),
      ),
    PathSchemaError,
  );
});

test('alliance pose transform and canvas projection are exact self-inverses', () => {
  const poses = [
    {x_m: 0.5, y_m: 0.5, yaw_rad: 0},
    {x_m: 4.25, y_m: 6.1, yaw_rad: 1.23},
    {x_m: 12.8, y_m: 1.9, yaw_rad: -2.75},
  ];
  for (const p of poses) {
    const red = transformPoseForAlliance(p, 'red', DEMO_FIELD);
    const back = transformPoseForAlliance(red, 'red', DEMO_FIELD);
    assert.ok(Math.abs(back.x_m - p.x_m) < 1e-9);
    assert.ok(Math.abs(back.y_m - p.y_m) < 1e-9);
    assert.ok(Math.abs(wrapAngleRad(back.yaw_rad - p.yaw_rad)) < 1e-9);
  }

  const proj = computeFieldProjection(920, 500, DEMO_FIELD, 1.4, 24, -18);
  const px = fieldToCanvas(6.35, 3.85, proj);
  const fieldBack = canvasToField(px.x, px.y, proj);
  assert.ok(Math.abs(fieldBack.x_m - 6.35) < 1e-9);
  assert.ok(Math.abs(fieldBack.y_m - 3.85) < 1e-9);
});

test('DemoAutoClient evaluates clamping, obstacle collision, and honest demo_readonly save', async () => {
  const client = new DemoAutoClient();
  const proj = await client.getProject();
  assert.equal(proj.mode, 'demo');
  assert.ok(proj.paths.length >= 2);

  // Sharp high-speed hairpin forces dynamic speed clamping and wheel load.
  const sharp: SpatialPathSpec = {
    version: 1,
    name: 'hairpin',
    sample_spacing_m: 0.08,
    default_corridor_m: 0.35,
    default_max_speed_mps: 6.0,
    default_max_accel_mps2: 8.0,
    waypoints: [
      {x_m: 2.0, y_m: 2.0, heading_rad: 0, tangent_rad: 0, tangent_strength: 1.2},
      {x_m: 4.2, y_m: 2.4, heading_rad: 1.5, tangent_rad: 1.57, tangent_strength: 0.6},
      {x_m: 2.2, y_m: 2.9, heading_rad: Math.PI, tangent_rad: Math.PI, tangent_strength: 1.2},
    ],
    zones: [],
    obstacles: [{name: 'blocker', x_m: 4.2, y_m: 2.4, radius_m: 0.5}],
    events: [{name: 'mid', s_m: 2.0, action: 'intake_on'}],
  };

  const res = evaluatePathOffline(sharp, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(res.ok, true);
  if (res.ok) {
    assert.equal(res.solver_source, 'demo_preview');
    assert.ok(res.duration_s > 0);
    assert.ok(res.requested_vs_actual.clamped_samples > 0);
    assert.ok(
      res.requested_vs_actual.max_actual_speed_mps <
        res.requested_vs_actual.max_requested_speed_mps,
    );
    assert.equal(res.obstacles[0].collided, true);
    assert.ok(res.obstacles[0].min_clearance_m < 0);
    const mid = sampleAtArcLength(res.samples, res.total_length_m * 0.5);
    assert.ok(mid !== null);
  }

  const saveRes = await client.savePath({
    file_path: proj.paths[0].file_path,
    spec: proj.paths[0].spec,
  });
  assert.equal(saveRes.ok, false);
  if (!saveRes.ok) {
    assert.equal(saveRes.code, 'demo_readonly');
  }
});

test('routine grammar validation and comment-preserving autonomous.toml diff', () => {
  const project = createDemoProject();
  const ctx = {
    knownPaths: new Set(project.paths.map(p => p.name)),
    knownPoses: new Set(project.poses.map(p => p.name)),
    knownActions: new Set(project.actions.map(a => a.name)),
  };

  const bad = validateAndDiffRoutine(
    'center_two_cycle',
    [
      'mpcc nonexistent_path',
      'wait 99',
      'wait +1.5',
      'wait 0',
      'wait -0',
      'wait 1e-7',
      'stop Arm-1:teleop',
      'stop arm__1',
      'stop arm_',
      'follow center_cycle split -1',
      'fly_away now',
    ],
    undefined,
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(bad.ok, false);
  assert.equal(bad.errors.length, 11);

  // Empty routines, follow ... split <n>, and stop <subsystem>[:<source>] match
  // C++ RoutineGrammar parity.
  const emptyRes = validateAndDiffRoutine(
    'none',
    [],
    undefined,
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(emptyRes.ok, true);

  const grammarParity = validateAndDiffRoutine(
    'center_two_cycle',
    [
      'start intake_on',
      'follow center_cycle split 0',
      'wait 0.4',
      'do launch_piece',
      'stop drivetrain:auto',
    ],
    {x_m: 1.8, y_m: 4.1, yaw_rad: 0},
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(grammarParity.ok, true);
  assert.deepEqual(parseRoutineStep('follow center_cycle split 0'), {
    verb: 'follow',
    arg: 'center_cycle split 0',
    target: 'center_cycle',
    split_index: 0,
  });
  assert.deepEqual(parseRoutineStep('stop drivetrain:auto'), {
    verb: 'stop',
    arg: 'drivetrain:auto',
    target: 'drivetrain',
    source: 'auto',
  });

  const updated = validateAndDiffRoutine(
    'center_two_cycle',
    ['start intake_on', 'mpcc center_cycle', 'wait 0.4', 'do launch_piece', 'stop intake_on'],
    {x_m: 1.8, y_m: 4.1, yaw_rad: 0},
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(updated.ok, true);
  assert.ok(updated.toml_snippet.includes('start_x_m = 1.800'));
  assert.ok(updated.toml_snippet.includes('start_y_m = 4.100'));
  assert.ok(updated.toml_snippet.includes('start_yaw_rad = 0.0000'));
  assert.ok(!updated.toml_snippet.includes('start_pose = {'));
  assert.ok(updated.unified_diff.includes('+  "wait 0.4",'));

  const patched = patchAutonomousTomlPreservingComments(
    project.autonomous_toml_text,
    'center_two_cycle',
    updated.toml_snippet,
  );
  assert.ok(patched.includes('# Comments in this file are preserved verbatim'));
  assert.ok(patched.includes('# Fast lane routine for tight cycle time budgets.'));
  const unchangedDiff = buildUnifiedDiff('autonomous.toml', patched, patched);
  assert.ok(unchangedDiff.includes('no changes against disk'));
});

test('HttpAutoClient distinguishes static 404 from unreachable 503 backend', async () => {
  const fetch404: FetchLike = async () => ({
    ok: false,
    status: 404,
    headers: {get: () => 'text/html'},
    json: async () => ({}),
    text: async () => '<html>Not Found</html>',
  });
  const c404 = new HttpAutoClient('', fetch404);
  await assert.rejects(
    () => c404.getProject(),
    (err: unknown) =>
      err instanceof BackendUnavailableError && err.isStaticNotFound === true,
  );

  const fetch503: FetchLike = async () => ({
    ok: false,
    status: 503,
    headers: {get: () => 'application/json'},
    json: async () => ({error: 'down'}),
    text: async () => 'service unavailable',
  });
  const c503 = new HttpAutoClient('', fetch503);
  await assert.rejects(
    () => c503.getProject(),
    (err: unknown) =>
      err instanceof BackendUnavailableError && err.isStaticNotFound === false,
  );
});

// REQ-SAFE-35
test('PitTelemetryClient enforces 500 ms freshness threshold and bounded ring buffer', () => {
  const ring = new PoseRingBuffer(4);
  for (let i = 0; i < 7; i++) ring.push(i, i * 2, 0, i * 10);
  assert.equal(ring.size(), 4);
  const xs: number[] = [];
  ring.forEach(p => xs.push(p.x_m));
  assert.deepEqual(xs, [3, 4, 5, 6]);

  let fakeNow = 10_000;
  let fakeSocket: WebSocketLike | null = null;
  const client = new PitTelemetryClient(
    () => {
      fakeSocket = {
        binaryType: 'arraybuffer',
        onopen: null,
        onclose: null,
        onerror: null,
        onmessage: null,
        close() {},
      };
      return fakeSocket;
    },
    () => fakeNow,
  );

  // Offline -> stamp blocked.
  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, false);

  client.connect('10.0.0.2:5800');
  fakeSocket!.onopen?.();
  fakeSocket!.onmessage?.({
    data: JSON.stringify({x_m: 3.1, y_m: 4.2, yaw_rad: 0.25, valid: true, pose_std_m: 0.015}),
  });
  assert.equal(client.getState().status, 'connected');
  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, true);

  // Advance clock past 500 ms -> transitions to stale and blocks stamping.
  fakeNow += POSE_STALE_THRESHOLD_MS + 120;
  client.checkFreshness();
  assert.equal(client.getState().status, 'stale');
  const staleCheck = evaluateStampEligibility(client.getState(), fakeNow);
  assert.equal(staleCheck.allowed, false);
  assert.ok(staleCheck.reason.includes('stale'));

  // Fresh but unlocalized pose -> blocks stamping.
  fakeSocket!.onmessage?.({
    data: JSON.stringify({x_m: 3.1, y_m: 4.2, yaw_rad: 0.25, valid: false}),
  });
  const unlocCheck = evaluateStampEligibility(client.getState(), fakeNow);
  assert.equal(unlocCheck.allowed, false);
  assert.ok(unlocCheck.reason.includes('unlocalized'));

  client.dispose();
});

// REQ-SAFE-35
test('SSR renders header trust states, single-item inspector with provenance, and left rail tabs', () => {
  const project = createDemoProject();
  const spec = structuredClone(project.paths[0].spec);
  spec.waypoints[0].provenance = {
    source: '10.0.0.2:5800',
    timestamp_iso: '2026-04-01T15:30:00Z',
    pose_std_m: 0.014,
  };
  const evaluation = evaluatePathOffline(spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(evaluation.ok, true);
  if (!evaluation.ok) return;

  // Three-state whole-config hash comparison (matches / differs / unknown).
  assert.equal(
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'a'.repeat(64),
        config_status: 'matches',
        fetched_at_ms: 1000,
      },
      'a'.repeat(64),
    )?.label,
    'Config matches robot',
  );
  const differsRes = resolveRobotConfigComparison(
    {
      ok: true,
      target: '10.0.0.2:5800',
      config_sha256: 'b'.repeat(64),
      config_status: 'differs',
      fetched_at_ms: 1000,
    },
    'a'.repeat(64),
  );
  assert.equal(differsRes?.label, 'Config differs from robot');
  assert.equal(differsRes?.tone, 'warn');
  assert.ok(differsRes?.detail.includes('full bundle config_sha256'));

  // Live recomputation: local saves updating localConfigSha256 immediately flip
  // matches <-> differs regardless of any stale manifest.config_status field.
  assert.equal(
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'a'.repeat(64),
        config_status: 'matches',
        fetched_at_ms: 1000,
      },
      'c'.repeat(64),
    )?.status,
    'differs',
  );
  assert.equal(
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'a'.repeat(64),
        config_status: 'differs',
        fetched_at_ms: 1000,
      },
      'a'.repeat(64),
    )?.status,
    'matches',
  );

  // Empty robot config_sha256 (//:sim or source launch) or failed fetch MUST be unknown.
  for (const unknownCase of [
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '127.0.0.1:5800',
        config_sha256: '',
        config_status: 'matches', // even if server misreports, empty hash is unknown!
        fetched_at_ms: 1000,
      },
      'a'.repeat(64),
    ),
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'a'.repeat(64),
        config_status: 'matches',
        fetched_at_ms: 1000,
      },
      '',
    ),
    resolveRobotConfigComparison(
      {ok: false, error: 'HTTP 504 timeout'},
      'a'.repeat(64),
    ),
  ]) {
    assert.equal(unknownCase?.status, 'unknown');
    assert.equal(unknownCase?.label, 'Config hash unknown');
    assert.equal(unknownCase?.tone, 'neutral');
  }

  const headerHtml = renderToStaticMarkup(
    React.createElement(HeaderBar, {
      routineName: 'center_two_cycle',
      pathName: 'center_cycle',
      filePath: 'paths/center_cycle.path.json',
      mode: 'workspace',
      hasProject: true,
      hasBackendError: false,
      isDirty: true,
      isSaving: false,
      cycleDurationS: 12.84,
      telemetry: {
        status: 'stale',
        target: '10.0.0.2:5800',
        age_ms: 650,
        latest_pose: null,
        error: null,
        mode: 'live',
      },
      robotManifest: {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'deadbeef'.repeat(8),
        config_status: 'differs',
        fetched_at_ms: 1000,
      },
      localConfigSha256: 'cafebabe'.repeat(8),
      alliance: 'blue',
      theme: 'light',
      onSave: () => {},
      onAllianceChange: () => {},
      onThemeToggle: () => {},
      onOpenPitDialog: () => {},
    }),
  );
  assert.ok(headerHtml.includes('12.84'));
  assert.ok(headerHtml.includes('of 15.00 s'));
  assert.ok(headerHtml.includes('Unsaved'));
  assert.ok(headerHtml.includes('Stale (650 ms)'));
  assert.ok(headerHtml.includes('Config differs from robot'));

  // Demo mode must never imply the buffer is saved to disk.
  const demoCleanHtml = renderToStaticMarkup(
    React.createElement(HeaderBar, {
      routineName: 'center_two_cycle',
      pathName: 'center_cycle',
      filePath: 'paths/center_cycle.path.json',
      mode: 'demo',
      hasProject: true,
      hasBackendError: false,
      isDirty: false,
      isSaving: false,
      cycleDurationS: 11.12,
      telemetry: {
        status: 'offline',
        target: '',
        age_ms: null,
        latest_pose: null,
        error: null,
        mode: 'live',
      },
      robotManifest: null,
      localConfigSha256: '',
      alliance: 'blue',
      theme: 'light',
      onSave: () => {},
      onAllianceChange: () => {},
      onThemeToggle: () => {},
      onOpenPitDialog: () => {},
    }),
  );
  assert.ok(demoCleanHtml.includes('Demo (read-only)'));
  assert.ok(!demoCleanHtml.includes('>Saved<'));

  const demoDirtyHtml = renderToStaticMarkup(
    React.createElement(HeaderBar, {
      routineName: 'center_two_cycle',
      pathName: 'center_cycle',
      filePath: 'paths/center_cycle.path.json',
      mode: 'demo',
      hasProject: true,
      hasBackendError: false,
      isDirty: true,
      isSaving: false,
      cycleDurationS: 11.12,
      telemetry: {
        status: 'offline',
        target: '',
        age_ms: null,
        latest_pose: null,
        error: null,
        mode: 'live',
      },
      robotManifest: null,
      localConfigSha256: '',
      alliance: 'blue',
      theme: 'light',
      onSave: () => {},
      onAllianceChange: () => {},
      onThemeToggle: () => {},
      onOpenPitDialog: () => {},
    }),
  );
  assert.ok(demoDirtyHtml.includes('Demo (unsaved locally)'));

  // Backend-offline header must never show a healthy "Saved" badge.
  const offlineHeaderHtml = renderToStaticMarkup(
    React.createElement(HeaderBar, {
      routineName: 'No routine',
      pathName: 'No path',
      filePath: '—',
      mode: 'workspace',
      hasProject: false,
      hasBackendError: true,
      isDirty: false,
      isSaving: false,
      cycleDurationS: null,
      telemetry: {
        status: 'offline',
        target: '',
        age_ms: null,
        latest_pose: null,
        error: null,
        mode: 'live',
      },
      robotManifest: null,
      localConfigSha256: '',
      alliance: 'blue',
      theme: 'light',
      onSave: () => {},
      onAllianceChange: () => {},
      onThemeToggle: () => {},
      onOpenPitDialog: () => {},
    }),
  );
  assert.ok(offlineHeaderHtml.includes('Backend offline'));
  assert.ok(!offlineHeaderHtml.includes('>Saved<'));

  const emptyInspectorHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation,
      routine: project.routines[0],
      routineValidation: null,
      actions: project.actions,
      alliance: 'blue',
      selection: null,
      isViewerMode: false,
      onMutateSpec: () => {},
      onUpdateStep: () => {},
      onRequestDeleteSelection: () => {},
    }),
  );
  assert.ok(emptyInspectorHtml.includes('Select a waypoint'));

  const wpInspectorHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation,
      routine: project.routines[0],
      routineValidation: null,
      actions: project.actions,
      alliance: 'blue',
      selection: {kind: 'waypoint', index: 0},
      isViewerMode: false,
      onMutateSpec: () => {},
      onUpdateStep: () => {},
      onRequestDeleteSelection: () => {},
    }),
  );
  assert.ok(wpInspectorHtml.includes('Waypoint W1'));
  assert.ok(wpInspectorHtml.includes('Live-stamp provenance'));
  assert.ok(wpInspectorHtml.includes('10.0.0.2:5800'));

  const obsInspectorHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation,
      routine: project.routines[0],
      routineValidation: null,
      actions: project.actions,
      alliance: 'blue',
      selection: {kind: 'obstacle', index: 0},
      isViewerMode: false,
      onMutateSpec: () => {},
      onUpdateStep: () => {},
      onRequestDeleteSelection: () => {},
    }),
  );
  assert.ok(obsInspectorHtml.includes('Soft MPCC avoidance preference'));
  assert.ok(obsInspectorHtml.includes('max_path_error_m'));

  const railHtml = renderToStaticMarkup(
    React.createElement(LeftRail, {
      activeTab: 'routine',
      routines: project.routines,
      activeRoutineIndex: 0,
      routineValidation: null,
      paths: project.paths,
      activePathIndex: 0,
      dirtyPathIndices: new Set([0]),
      zones: spec.zones,
      poses: project.poses,
      actions: project.actions,
      selection: null,
      importError: null,
      onTabChange: () => {},
      onSelectRoutine: () => {},
      onSelectStep: () => {},
      onReorderStep: () => {},
      onAddStep: () => {},
      onRequestDeleteStep: () => {},
      onSelectPath: () => {},
      onCreatePath: () => {},
      onImportPathText: () => {},
      onExportActivePath: () => {},
      onSelectZone: () => {},
      onAddZone: () => {},
      onAppendPoseWaypoint: () => {},
    }),
  );
  assert.ok(railHtml.includes('Ordered steps'));
  assert.ok(railHtml.includes('mpcc center_cycle'));
});
