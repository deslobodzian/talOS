// Unit, property, failure-mode, and SSR tests for the talOS Autonomous &
// Spatial Path Builder (`studio/auto/web/`).

import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  FRC_FIELD_PRESETS,
  fieldPresetDimensionsM,
  selectMatchingFrcYear,
} from '../web/src/frc_fields';
import {buildActionCatalog,
  extractActionFromEvent,
  generateCppActionSnippet,
} from '../web/src/action_catalog';
import {
  BackendUnavailableError,
  HttpAutoClient,
  type FetchLike,
} from '../web/src/api_client';
import {App} from '../web/src/App';
import {ActionsTab} from '../web/src/components/ActionsTab';
import {
  findInsertAfterIndex,
  hitTestFieldCanvas,
} from '../web/src/components/canvas_hit';
import {FieldCanvas} from '../web/src/components/FieldCanvas';
import {
  HeaderBar,
  type HeaderBarProps,
  resolveRobotConfigComparison,
} from '../web/src/components/HeaderBar';
import {LeftRail} from '../web/src/components/LeftRail';
import {PathsTab} from '../web/src/components/PathsTab';
import {
  RightInspector,
  type RightInspectorProps,
} from '../web/src/components/RightInspector';
import {
  formatStepDraft,
  parseStepDraft,
  StepInspector,
  switchStepDraftVerb,
} from '../web/src/components/StepInspector';
import {TractionStrip} from '../web/src/components/TractionStrip';
import {WarningsPanel} from '../web/src/components/WarningsPanel';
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
  computeModuleKinematics,
  DEFAULT_ROBOT_FOOTPRINT,
  fieldToCanvas,
  reversePathSpec,
  sampleAtArcLength,
  sampleAtTime,
  snapAngleRad,
  snapToGrid,
  transformPoseForAlliance,
  wrapAngleRad,
} from '../web/src/field_math';
import {
  applyWaypointStopToggle,
  computeRoutineHash,
  formatDemoBannerCopy,
  insertEventSorted,
  isValidBareRoutineName,
  normalizeManifestTarget,
  resolveEventMarkers,
  sanitizeIdentifier,
  sanitizePathStem,
  serializePathForExport,
  uniqueTrajectoryFilePath,
  updateEventSorted,
} from '../web/src/path_helpers';
import {
  canonicalizePathSpec,
  parsePathJson,
  PathSchemaError,
  pathSpecHash,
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
import type {
  ProjectResponse,
  SpatialPathSpec,
  TelemetryConnectionState,
} from '../web/src/types';
import {computePathsValidationSignature} from '../web/src/useAutoEvaluators';
import {
  computeRenamedSavedHash,
  renameUnsavedPathEntry,
} from '../web/src/usePathController';
import {mergeSavedRoutines} from '../web/src/useRoutineController';

const noop = () => {};

const OFFLINE_TELEMETRY: TelemetryConnectionState = {
  status: 'offline',
  target: '',
  age_ms: null,
  latest_pose: null,
  error: null,
  mode: 'live',
};

const makeHeaderProps = (
  overrides: Partial<HeaderBarProps> = {},
): HeaderBarProps => ({
  routineName: 'center_two_cycle',
  pathName: 'center_cycle',
  filePath: 'trajectories/center_cycle.path.json',
  mode: 'workspace',
  hasProject: true,
  hasBackendError: false,
  isDirty: false,
  isSaving: false,
  cycleDurationS: 5.0,
  telemetry: OFFLINE_TELEMETRY,
  robotManifest: null,
  localConfigSha256: '',
  alliance: 'blue',
  theme: 'light',
  onSave: noop,
  onAllianceChange: noop,
  onThemeToggle: noop,
  onOpenPitDialog: noop,
  ...overrides,
});

const makeInspectorProps = (
  project: ProjectResponse,
  spec: SpatialPathSpec,
  overrides: Partial<RightInspectorProps> = {},
): RightInspectorProps => ({
  spec,
  evaluation: null,
  routine: project.routines[0],
  routineValidation: null,
  routineEval: null,
  paths: project.paths,
  poses: project.poses,
  actions: project.actions,
  subsystems: project.subsystems,
  baseDynamics: project.dynamics,
  dynamicsOverride: {},
  alliance: 'blue',
  selection: null,
  isViewerMode: false,
  onMutateSpec: noop,
  onDynamicsOverrideChange: noop,
  onInsertWaypointAfter: noop,
  onUpdateStep: noop,
  onRequestDeleteSelection: noop,
  ...overrides,
});

const validSpec = (): SpatialPathSpec => ({
  version: 1,
  name: 'test_path',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.4,
  default_max_speed_mps: 4.5,
  default_max_accel_mps2: 4.0,
  waypoints: [
    {
      x_m: 1.5,
      y_m: 2.0,
      heading_rad: 0,
      corridor_m: 0.18,
      stop: true,
      stop_dwell_s: 0.25,
    },
    {x_m: 5.0, y_m: 4.5, heading_rad: 0.5},
    {
      x_m: 7.2,
      y_m: 2.1,
      heading_rad: Math.PI,
      corridor_m: 0.22,
      stop: true,
      stop_dwell_s: 0,
    },
  ],
  zones: [
    {name: 'slow_zone', s_start_m: 1.0, s_end_m: 3.5, max_speed_mps: 2.0},
  ],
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

// REQ-DEV-13
test('parsePathJson preserves corridor_m & stop_dwell_s losslessly and uses server canonical_json when clean', () => {
  const spec = validSpec();
  const canonical = canonicalizePathSpec(spec);
  assert.ok(canonical.includes('"corridor_m": 0.18'));
  assert.ok(canonical.includes('"stop_dwell_s": 0.25'));
  assert.ok(canonical.includes('"stop_dwell_s": 0'));
  assert.ok(canonical.includes('"yaw_rad":'));
  assert.ok(canonical.includes('"max_linear_mps": 2'));

  const reparsed = parsePathJson(canonical);
  assert.equal(reparsed.waypoints[0].corridor_m, 0.18);
  assert.equal(reparsed.waypoints[0].stop_dwell_s, 0.25);
  assert.equal(reparsed.waypoints[2].corridor_m, 0.22);
  assert.equal(reparsed.waypoints[2].stop_dwell_s, 0);
  assert.equal(canonicalizePathSpec(reparsed), canonical);

  // Clean export prefers authoritative server canonical_json; dirty falls back to TS canonicalizer.
  const serverJson = '{"server":"verbatim"}\n';
  const entry = {
    name: spec.name,
    file_path: 'trajectories/test_path.path.json',
    sha256: sha256Hex(serverJson),
    canonical_json: serverJson,
    spec,
  };
  assert.equal(serializePathForExport(entry, false), serverJson);
  assert.equal(serializePathForExport(entry, true), canonical);

  assert.throws(() => parsePathJson('{broken'), PathSchemaError);
  assert.throws(
    () => parsePathJson(JSON.stringify({...spec, version: 2})),
    PathSchemaError,
  );
  assert.throws(
    () =>
      parsePathJson(JSON.stringify({...spec, waypoints: [spec.waypoints[0]]})),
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

test('alliance rotate & mirror transforms, snapping, path reversal, and projection are self-consistent', () => {
  const poses = [
    {x_m: 0.5, y_m: 0.5, yaw_rad: 0},
    {x_m: 4.25, y_m: 6.1, yaw_rad: 1.23},
    {x_m: 12.8, y_m: 1.9, yaw_rad: -2.75},
  ];
  for (const flip of ['rotate', 'mirror'] as const) {
    for (const p of poses) {
      const red = transformPoseForAlliance(p, 'red', DEMO_FIELD, flip);
      const back = transformPoseForAlliance(red, 'red', DEMO_FIELD, flip);
      assert.ok(Math.abs(back.x_m - p.x_m) < 1e-9);
      assert.ok(Math.abs(back.y_m - p.y_m) < 1e-9);
      assert.ok(Math.abs(wrapAngleRad(back.yaw_rad - p.yaw_rad)) < 1e-9);
    }
  }
  const mirrored = transformPoseForAlliance(
    {x_m: 2.0, y_m: 6.0, yaw_rad: 0.4},
    'red',
    DEMO_FIELD,
    'mirror',
  );
  assert.equal(mirrored.x_m, DEMO_FIELD.length_m - 2.0);
  assert.equal(mirrored.y_m, 6.0);
  assert.ok(Math.abs(mirrored.yaw_rad - wrapAngleRad(Math.PI - 0.4)) < 1e-9);

  assert.equal(snapToGrid(1.37, 0.25), 1.25);
  assert.equal(snapToGrid(1.37, 0), 1.37);
  assert.ok(Math.abs(snapAngleRad(0.28, true, 15) - (15 * Math.PI) / 180) < 1e-9);

  const spec = validSpec();
  const rev = reversePathSpec(spec, 10.0);
  assert.equal(rev.waypoints[0].x_m, spec.waypoints[2].x_m);
  assert.equal(rev.events[0].s_m, 8.8);
  assert.equal(rev.zones[0].s_start_m, 6.5);
  assert.equal(rev.zones[0].s_end_m, 9.0);
  assert.equal(findInsertAfterIndex(spec.waypoints, {x_m: 3.2, y_m: 3.2}), 0);
  assert.equal(findInsertAfterIndex(spec.waypoints, {x_m: 6.1, y_m: 3.3}), 1);

  const proj = computeFieldProjection(920, 500, DEMO_FIELD, 1.4, 24, -18);
  const px = fieldToCanvas(6.35, 3.85, proj);
  const fieldBack = canvasToField(px.x, px.y, proj);
  assert.ok(Math.abs(fieldBack.x_m - 6.35) < 1e-9);
  assert.ok(Math.abs(fieldBack.y_m - 3.85) < 1e-9);
});

// REQ-DEV-13
test('sampleAtTime interpolates monotonically and holds stationary during start & interior stop dwells', () => {
  const dwellSpec: SpatialPathSpec = {
    version: 1,
    name: 'dwell_check',
    sample_spacing_m: 0.2,
    default_corridor_m: 0.4,
    default_max_speed_mps: 3.0,
    default_max_accel_mps2: 3.0,
    waypoints: [
      {x_m: 1.0, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 0.5},
      {x_m: 4.0, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 0.6},
      {x_m: 7.0, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 0.4},
    ],
    zones: [],
    obstacles: [],
    events: [],
  };
  const res = evaluatePathOffline(dwellSpec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(res.ok, true);
  if (!res.ok) return;

  // During start dwell (t = 0.25 s < 0.5 s), robot remains at start waypoint with v = 0.
  const atStartDwell = sampleAtTime(res.samples, 0.25);
  assert.ok(atStartDwell !== null);
  assert.ok(Math.abs(atStartDwell.x_m - 1.0) < 1e-3);
  assert.equal(atStartDwell.speed_mps, 0);

  // Find interior stop sample around x = 4.0 m and confirm robot holds during its 0.6 s dwell.
  const midStopIdx = res.samples.findIndex(
    (s, i) => i > 0 && i < res.samples.length - 1 && s.speed_mps === 0,
  );
  assert.ok(midStopIdx > 0);
  const stopSample = res.samples[midStopIdx];
  const duringMidDwell = sampleAtTime(res.samples, stopSample.t_s - 0.15);
  assert.ok(duringMidDwell !== null);
  assert.ok(Math.abs(duringMidDwell.x_m - stopSample.x_m) < 1e-3);
  assert.equal(duringMidDwell.speed_mps, 0);

  // Near end of path, t_s approaches duration_s monotonically.
  const atEnd = sampleAtTime(res.samples, res.duration_s);
  assert.ok(atEnd !== null);
  assert.ok(Math.abs(atEnd.x_m - 7.0) < 1e-2);
});

// REQ-DEV-14, REQ-DEV-15
test('DemoAutoClient supports Choreo .traj import, routine evaluation, and honest demo_readonly refusals', async () => {
  const client = new DemoAutoClient();
  const proj = await client.getProject();
  assert.equal(proj.mode, 'demo');
  assert.ok(proj.paths.length >= 2);
  assert.ok(proj.robot_footprint.modules.length === 4);
  assert.ok(proj.subsystems.includes('drivetrain'));

  // Demo default routine must validate with 0 errors.
  const valRes = await client.validateRoutine({
    name: proj.routines[0].name,
    steps: proj.routines[0].steps,
    start_pose: proj.routines[0].start_pose,
    allow_unregistered_actions: true,
  });
  assert.equal(valRes.ok, true);
  assert.equal(valRes.errors.length, 0);

  // Routine evaluation computes total duration, segments, step timings, and discontinuities.
  const rEval = await client.evaluateRoutine({
    name: 'compound_demo',
    steps: [
      'parallel mpcc center_cycle & do launch_piece timeout 1.0',
      'wait 0.25',
      'mpcc side_sprint',
    ],
    start_pose: {x_m: 1.8, y_m: 4.1, yaw_rad: 0},
    alliance: 'blue',
    flip: 'rotate',
  });
  assert.equal(rEval.ok, true);
  if (rEval.ok) {
    assert.ok(rEval.total_duration_s > 0);
    assert.equal(rEval.step_timings.length, 3);
    assert.equal(rEval.step_timings[0].kind, 'parallel');
    assert.equal(rEval.step_timings[0].branches?.length, 2);
    assert.equal(rEval.segments.length, 2);
    // center_cycle ends near (2.1, 2.2), side_sprint starts at (1.7, 6.6) -> discontinuity!
    assert.ok(rEval.discontinuities.length >= 1);
    assert.ok(rEval.discontinuities[0].gap_m > 0.25);
  }

  // Offline Choreo .traj import converts splits & events into editable SpatialPathSpec.
  const choreoDoc = {
    name: 'choreo_split_path',
    version: 1,
    trajectory: {
      sampleType: 'Swerve',
      samples: Array.from({length: 11}, (_, i) => ({
        t: i * 0.2,
        x: 1.5 + 0.5 * i,
        y: 2.0 + 0.3 * Math.sin(0.5 * i),
        heading: 0.1 * i,
        vx: i === 0 || i === 5 || i === 10 ? 0 : 2.5,
        vy: 0,
        omega: 0,
      })),
      splits: [0, 5],
    },
    events: [
      {name: 'intake_on', from: {targetTimestamp: 0.4, offset: {val: 0}}},
      {name: 'launch_piece', from: {targetTimestamp: 1.6, offset: {val: 0}}},
    ],
  };
  const choreoRes = await client.importChoreo({
    choreo_json: JSON.stringify(choreoDoc),
  });
  assert.equal(choreoRes.ok, true);
  if (choreoRes.ok) {
    assert.equal(choreoRes.spec.name, 'choreo_split_path');
    assert.ok(choreoRes.spec.waypoints.length >= 3);
    assert.equal(choreoRes.event_count, 2);
    assert.equal(choreoRes.split_count, 2);
    assert.equal(choreoRes.source_duration_s, 2.0);
  }

  // Sharp high-speed hairpin forces dynamic speed clamping and collision detection.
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
  const evalRes = evaluatePathOffline(sharp, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(evalRes.ok, true);
  if (evalRes.ok) {
    assert.equal(evalRes.solver_source, 'demo_preview');
    assert.ok(evalRes.requested_vs_actual.clamped_samples > 0);
    assert.equal(evalRes.obstacles[0].collided, true);
    assert.ok(sampleAtArcLength(evalRes.samples, evalRes.total_length_m * 0.5) !== null);
  }

  // Every disk-mutating operation in Demo mode returns honest `demo_readonly`.
  const saveRes = await client.savePath({
    file_path: proj.paths[0].file_path,
    spec: proj.paths[0].spec,
  });
  assert.equal(saveRes.ok, false);
  if (!saveRes.ok) assert.equal(saveRes.code, 'demo_readonly');

  const delRes = await client.deletePath({file_path: proj.paths[0].file_path});
  assert.equal(delRes.ok, false);
  if (!delRes.ok) assert.equal(delRes.code, 'demo_readonly');

  const renRes = await client.renamePath({
    from_file_path: proj.paths[0].file_path,
    to_file_path: 'trajectories/renamed.path.json',
  });
  assert.equal(renRes.ok, false);
  if (!renRes.ok) assert.equal(renRes.code, 'demo_readonly');

  const saveRoutRes = await client.saveRoutine({
    name: proj.routines[0].name,
    steps: proj.routines[0].steps,
    op: 'upsert',
  });
  assert.equal(saveRoutRes.ok, false);
  if (!saveRoutRes.ok) assert.equal(saveRoutRes.code, 'demo_readonly');
});

// REQ-DEV-15, REQ-RT-06
test('routine grammar supports do timeout, parallel/deadline/race, stop action|subsystem:source, and unbound warnings', () => {
  const project = createDemoProject();
  const ctx = {
    knownPaths: new Set(project.paths.map(p => p.name)),
    knownPoses: new Set(project.poses.map(p => p.name)),
    knownActions: new Set(project.actions.map(a => a.name)),
    knownSubsystems: new Set(project.subsystems),
    allowUnregisteredActions: false,
  };

  const bad = validateAndDiffRoutine(
    'center_two_cycle',
    [
      'mpcc nonexistent_path',
      'wait 3601',
      'wait +1.5',
      'wait 0',
      'wait -0',
      'wait 1e-7',
      'stop Arm-1:teleop',
      'follow center_cycle split -1',
      'fly_away now',
      'parallel mpcc center_cycle',
      'parallel mpcc center_cycle & drive_to start_center',
      'deadline parallel do launch_piece & wait 0.5 & wait 1.0',
      'do launch_piece timeout 0',
    ],
    undefined,
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(bad.ok, false);
  assert.equal(bad.errors.length, 13);

  // Valid compound & timeout grammar parity with C++ `routine_grammar.cc`.
  const grammarParity = validateAndDiffRoutine(
    'center_two_cycle',
    [
      'start intake_on',
      'parallel mpcc center_cycle & do arm_ready timeout 0.8',
      'deadline follow side_sprint split 0 & start intake_on',
      'race do launch_piece timeout 1.5 & wait 2.0',
      'stop intake_on',
      'stop drivetrain:auto',
    ],
    {x_m: 1.8, y_m: 4.1, yaw_rad: 0},
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    ctx,
  );
  assert.equal(grammarParity.ok, true);
  assert.equal(grammarParity.errors.length, 0);

  const parsedDo = parseRoutineStep('do launch_piece timeout 1.5');
  assert.equal(parsedDo?.verb, 'do');
  assert.equal(parsedDo?.target, 'launch_piece');
  assert.equal(parsedDo?.timeout_s, 1.5);

  const parsedPar = parseRoutineStep('parallel mpcc center_cycle & do arm_ready');
  assert.equal(parsedPar?.verb, 'parallel');
  assert.equal(parsedPar?.branches?.length, 2);

  // allowUnregisteredActions turns unknown actions into warnings rather than errors.
  const unboundRes = validateAndDiffRoutine(
    'center_two_cycle',
    ['do custom_student_action timeout 0.75', 'stop custom_student_action'],
    undefined,
    project.autonomous_toml_path,
    project.autonomous_toml_text,
    {...ctx, allowUnregisteredActions: true},
  );
  assert.equal(unboundRes.ok, true);
  assert.equal(unboundRes.warnings.length, 2);
  assert.equal(unboundRes.warnings[0].kind, 'unregistered_action');

  const patched = patchAutonomousTomlPreservingComments(
    project.autonomous_toml_text,
    'center_two_cycle',
    grammarParity.toml_snippet,
  );
  assert.ok(patched.includes('# Comments are preserved verbatim'));
  const unchangedDiff = buildUnifiedDiff('autonomous.toml', patched, patched);
  assert.ok(unchangedDiff.includes('no changes against disk'));
});

test('HttpAutoClient routes all endpoints and distinguishes static 404 from 503', async () => {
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

  const seenUrls: string[] = [];
  const fetchEcho: FetchLike = async url => {
    seenUrls.push(url);
    return {
      ok: true,
      status: 200,
      headers: {get: () => 'application/json'},
      json: async () => ({ok: true}),
      text: async () => '{"ok":true}',
    };
  };
  const client = new HttpAutoClient('http://127.0.0.1:5806', fetchEcho);
  await client.deletePath({file_path: 'trajectories/a.path.json'});
  await client.renamePath({
    from_file_path: 'trajectories/a.path.json',
    to_file_path: 'trajectories/b.path.json',
  });
  await client.importChoreo({choreo_json: '{}'});
  await client.saveRoutine({name: 'r', steps: [], op: 'upsert'});
  await client.evaluateRoutine({steps: []});
  assert.deepEqual(seenUrls, [
    'http://127.0.0.1:5806/api/path/delete',
    'http://127.0.0.1:5806/api/path/rename',
    'http://127.0.0.1:5806/api/path/import-choreo',
    'http://127.0.0.1:5806/api/routine/save',
    'http://127.0.0.1:5806/api/routine/evaluate',
  ]);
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

  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, false);

  client.connect('10.0.0.2:5800');
  fakeSocket!.onopen?.();
  fakeSocket!.onmessage?.({
    data: JSON.stringify({
      x_m: 3.1,
      y_m: 4.2,
      yaw_rad: 0.25,
      valid: true,
      pose_std_m: 0.015,
    }),
  });
  assert.equal(client.getState().status, 'connected');
  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, true);

  fakeNow += POSE_STALE_THRESHOLD_MS + 120;
  client.checkFreshness();
  assert.equal(client.getState().status, 'stale');
  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, false);

  fakeSocket!.onmessage?.({
    data: JSON.stringify({x_m: 3.1, y_m: 4.2, yaw_rad: 0.25, valid: false}),
  });
  assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, false);

  client.dispose();
});

// REQ-DEV-15
test('action catalog discovers C++/TOML/unbound actions and renders ActionRegistry C++ snippet', () => {
  const project = createDemoProject();
  project.routines[0].steps.push('parallel do student_score_high & wait 0.2');
  project.paths[0].spec.events.push({
    name: 'pre_spin',
    s_m: 3.0,
    action: 'student_score_high',
  });
  const catalog = buildActionCatalog(
    project.actions,
    project.paths,
    project.routines,
    project.subsystems,
  );
  const unbound = catalog.find(a => a.name === 'student_score_high');
  assert.ok(unbound);
  assert.equal(unbound.unbound, true);
  assert.equal(unbound.kind, 'unbound');
  assert.equal(unbound.pathUsages.length, 1);
  assert.equal(unbound.routineUsages.length, 1);

  const snippet = generateCppActionSnippet('student_score_high', 'Score high', 'arm', 1.2);
  assert.ok(snippet.includes('actions.RegisterFn('));
  assert.ok(snippet.includes('"student_score_high"'));
  assert.ok(snippet.includes('frc::autonomous::ActionStatus::kSucceeded'));

  const actionsHtml = renderToStaticMarkup(
    React.createElement(ActionsTab, {
      catalog,
      isViewerMode: false,
      onAddActionToRoutine: () => {},
      onPlaceActionOnPath: () => {},
    }),
  );
  assert.ok(actionsHtml.includes('student_score_high'));
  assert.ok(actionsHtml.includes('1 unbound'));
  assert.ok(actionsHtml.includes('C++ snippet'));
  assert.ok(actionsHtml.includes('launch_piece'));
});

// REQ-SAFE-35
test('SSR renders HeaderBar, WarningsPanel, TractionStrip, LeftRail, RightInspector, and full App', async () => {
  const project = createDemoProject();
  const spec = structuredClone(project.paths[0].spec);
  spec.waypoints[0].corridor_m = 0.2;
  spec.waypoints[0].provenance = {
    source: '10.0.0.2:5800',
    timestamp_iso: '2026-04-01T15:30:00Z',
    pose_std_m: 0.014,
  };
  const evaluation = evaluatePathOffline(spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(evaluation.ok, true);
  if (!evaluation.ok) return;

  const client = new DemoAutoClient(project);
  const rEval = await client.evaluateRoutine({
    name: project.routines[0].name,
    steps: project.routines[0].steps,
    start_pose: project.routines[0].start_pose,
  });
  assert.equal(rEval.ok, true);
  if (!rEval.ok) return;

  // Whole-config hash comparison states (matches / differs / unknown).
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
  assert.equal(
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '10.0.0.2:5800',
        config_sha256: 'b'.repeat(64),
        config_status: 'differs',
        fetched_at_ms: 1000,
      },
      'a'.repeat(64),
    )?.status,
    'differs',
  );
  assert.equal(
    resolveRobotConfigComparison(
      {
        ok: true,
        target: '127.0.0.1:5800',
        config_sha256: '',
        config_status: 'matches',
        fetched_at_ms: 1000,
      },
      'a'.repeat(64),
    )?.status,
    'unknown',
  );

  // HeaderBar with routine duration, Path sub-readout, TOML Unsaved, and Flip symmetry.
  const headerHtml = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({
        isDirty: true,
        isRoutineDirty: true,
        cycleDurationS: 9.42,
        routineDurationS: 12.84,
        routineEstimated: true,
        telemetry: {
          ...OFFLINE_TELEMETRY,
          status: 'stale',
          target: '10.0.0.2:5800',
          age_ms: 650,
        },
        robotManifest: {
          ok: true,
          target: '10.0.0.2:5800',
          config_sha256: 'deadbeef'.repeat(8),
          config_status: 'differs',
          fetched_at_ms: 1000,
        },
        localConfigSha256: 'cafebabe'.repeat(8),
        flip: 'mirror',
        onSaveRoutine: noop,
        onFlipChange: noop,
      }),
    ),
  );
  assert.ok(headerHtml.includes('12.84'));
  assert.ok(headerHtml.includes('of 15.00 s (est.)'));
  assert.ok(headerHtml.includes('Path 9.42 s'));
  assert.ok(headerHtml.includes('Unsaved'));
  assert.ok(headerHtml.includes('TOML Unsaved'));
  assert.ok(headerHtml.includes('Mirror'));
  assert.ok(headerHtml.includes('Stale (650 ms)'));
  assert.ok(headerHtml.includes('Config differs from robot'));

  // Demo mode must never imply disk persistence.
  const demoCleanHtml = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({mode: 'demo', cycleDurationS: 11.12}),
    ),
  );
  assert.ok(demoCleanHtml.includes('Demo (read-only)'));
  assert.ok(!demoCleanHtml.includes('>Saved<'));

  // WarningsPanel surfaces load_warnings, eval warnings, and discontinuities.
  const warningsHtml = renderToStaticMarkup(
    React.createElement(WarningsPanel, {
      loadWarnings: ['AprilTag layout missing'],
      evaluation: {
        ...evaluation,
        warnings: [
          {kind: 'wheel_grip_exceeded', s_m: 3.4, message: 'Peak wheel grip 112%'},
        ],
      },
      routineEval: {
        ...rEval,
        warnings: [
          {
            step_index: 2,
            kind: 'unregistered_action',
            message: 'Action "custom_spin" is not registered',
          },
        ],
        discontinuities: [
          {
            step_index: 1,
            path_name: 'side_sprint',
            gap_m: 1.45,
            from_pose: {x_m: 1, y_m: 1, yaw_rad: 0},
            to_pose: {x_m: 2.45, y_m: 1, yaw_rad: 0},
            message: 'Step 2 (side_sprint) starts 1.45 m from prior end pose',
          },
        ],
      },
      onScrubToS: () => {},
      onSelectStep: () => {},
    }),
  );
  assert.ok(warningsHtml.includes('4 notices'));
  assert.ok(warningsHtml.includes('AprilTag layout missing'));
  assert.ok(warningsHtml.includes('Peak wheel grip 112%'));
  assert.ok(warningsHtml.includes('+2 more'));

  // TractionStrip renders real-time t, s, v/v_lim, a, omega, heading, grip, voltage.
  const stripHtml = renderToStaticMarkup(
    React.createElement(TractionStrip, {
      evaluation,
      scrubS: 2.0,
      scrubT: 1.15,
      theme: 'light',
      onScrubSChange: () => {},
    }),
  );
  assert.ok(stripHtml.includes('t = 1.15 s'));
  assert.ok(stripHtml.includes('m/s²'));
  assert.ok(stripHtml.includes('rad/s'));
  assert.ok(stripHtml.includes('hdg ='));
  assert.ok(stripHtml.includes(' V'));

  // RightInspector renders Path Settings when selection is null, plus Waypoint corridor & provenance.
  const settingsHtml = renderToStaticMarkup(
    React.createElement(
      RightInspector,
      makeInspectorProps(project, spec, {
        evaluation,
        routineEval: rEval,
        dynamicsOverride: {mass_kg: 62},
      }),
    ),
  );
  assert.ok(settingsHtml.includes('Path Settings'));
  assert.ok(settingsHtml.includes('Dynamics override'));
  assert.ok(settingsHtml.includes('Reset to robot config'));

  const wpHtml = renderToStaticMarkup(
    React.createElement(
      RightInspector,
      makeInspectorProps(project, spec, {
        evaluation,
        routineEval: rEval,
        selection: {kind: 'waypoint', index: 0},
      }),
    ),
  );
  assert.ok(wpHtml.includes('Waypoint W1'));
  assert.ok(wpHtml.includes('Insert waypoint after W1'));
  assert.ok(wpHtml.includes('Live-stamp provenance'));
  assert.ok(wpHtml.includes('10.0.0.2:5800'));

  const catalog = buildActionCatalog(
    project.actions,
    project.paths,
    project.routines,
    project.subsystems,
  );
  const railHtml = renderToStaticMarkup(
    React.createElement(LeftRail, {
      activeTab: 'routine', routines: project.routines, activeRoutineIndex: 0,
      isRoutineDirty: false, isDemo: true, isViewerMode: false,
      routineValidation: null, routineEval: rEval, paths: project.paths,
      activePathIndex: 0, dirtyPathIndices: new Set([0]), zones: spec.zones,
      poses: project.poses, actions: project.actions, actionCatalog: catalog,
      subsystems: project.subsystems, autonomousTomlPath: project.autonomous_toml_path,
      selection: null, importError: null,
      onTabChange: noop, onSelectRoutine: noop, onCreateRoutine: noop,
      onDuplicateRoutine: noop, onRenameRoutine: noop, onDeleteRoutine: noop,
      onSaveRoutine: noop, onUpdateStartPose: noop, onMatchFirstPathStart: noop,
      onSelectStep: noop, onReorderStep: noop, onAddStep: noop,
      onRequestDeleteStep: noop, onSelectPath: noop, onCreatePath: noop,
      onDuplicatePath: noop, onRenamePath: noop, onDeletePath: noop,
      onImportPathText: noop, onImportChoreoText: noop, onExportActivePath: noop,
      onSelectZone: noop, onAddZone: noop, onAppendPoseWaypoint: noop,
      onAddActionToRoutine: noop, onPlaceActionOnPath: noop,
    }),
  );
  assert.ok(railHtml.includes('Ordered steps'));
  assert.ok(railHtml.includes('mpcc center_cycle'));
  assert.ok(railHtml.includes('Actions'));
  assert.ok(railHtml.includes('aria-label="Delete active routine"'));

  // Full App SSR mounts cleanly without window/DOM crashes.
  const appHtml = renderToStaticMarkup(
    React.createElement(App, {apiClient: client}),
  );
  assert.ok(appHtml.includes('app-shell'));
  assert.ok(appHtml.includes('Loading autonomous workspace'));
});

// REQ-DEV-13, REQ-DEV-15 — Bugs #1 & #3: bare TOML routine names, lowercase path stems, and stop_dwell_s clear.
test('bare TOML routine naming, lowercase path stems, and clearing stop_dwell_s on uncheck', () => {
  assert.equal(isValidBareRoutineName('center_two_cycle'), true);
  assert.equal(isValidBareRoutineName('evil.dotted'), false);
  assert.equal(isValidBareRoutineName('-leading'), false);
  assert.equal(sanitizeIdentifier('evil.dotted', 'fallback'), 'evil_dotted');
  assert.equal(sanitizeIdentifier('...', 'fallback'), 'fallback');
  assert.equal(parseRoutineStep('wait\n1.0'), null);

  const project = createDemoProject();
  const dottedVal = validateAndDiffRoutine(
    'evil.dotted', ['wait 0.5'], undefined,
    project.autonomous_toml_path, project.autonomous_toml_text,
    {
      knownPaths: new Set(project.paths.map(p => p.name)),
      knownPoses: new Set(project.poses.map(p => p.name)),
      knownActions: new Set(project.actions.map(a => a.name)),
      knownSubsystems: new Set(project.subsystems),
    },
  );
  assert.equal(dottedVal.ok, false);
  assert.ok(dottedVal.errors.some(e => e.step_index === -1));

  assert.equal(sanitizePathStem('Score-Left.2.path.json'), 'score_left_2');
  assert.equal(sanitizePathStem('123__Bad__'), 'bad');
  const unique = uniqueTrajectoryFilePath('Center_Cycle', project.paths);
  assert.equal(unique.name, 'center_cycle_2');
  assert.equal(unique.filePath, 'trajectories/center_cycle_2.path.json');

  // Bug #3: unchecking Full stop clears stop_dwell_s so canonical JSON omits it.
  const spec = validSpec();
  assert.equal(spec.waypoints[0].stop_dwell_s, 0.25);
  spec.waypoints[0] = applyWaypointStopToggle(spec.waypoints[0], false);
  assert.equal(spec.waypoints[0].stop, false);
  assert.equal(spec.waypoints[0].stop_dwell_s, undefined);
  const canonical = canonicalizePathSpec(spec);
  assert.ok(!canonical.includes('"stop_dwell_s": 0.25'));
});

// REQ-DEV-13 — Bug #4: s_m-sorted spec.events and stable specIndex hit-testing.
test('event markers remain stably sorted and hit-test to exact spec.events indices', () => {
  const baseEvents = [{name: 'trigger_score', s_m: 3.5, action: 'launch_piece'}];
  const inserted = insertEventSorted(baseEvents, {
    name: 'early_intake', s_m: 0.0, action: 'intake_on',
  });
  assert.equal(inserted.index, 0);
  assert.deepEqual(inserted.events.map(e => e.name), ['early_intake', 'trigger_score']);

  // Dragging index 0 past trigger_score (3.5) moves it to index 1 and follows it.
  const dragged = updateEventSorted(inserted.events, 0, {s_m: 4.2});
  assert.equal(dragged.index, 1);
  assert.deepEqual(dragged.events.map(e => e.name), ['trigger_score', 'early_intake']);

  // Even if on-disk spec.events is unsorted while evaluation.markers is s_m-sorted,
  // resolveEventMarkers and hitTestFieldCanvas return exact spec.events indices.
  const spec = validSpec();
  spec.events = [
    {name: 'trigger_score', s_m: 3.5, action: 'launch_piece'},
    {name: 'early_intake', s_m: 0.0, action: 'intake_on'},
  ];
  const evaluation = evaluatePathOffline(spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(evaluation.ok, true);
  if (!evaluation.ok) return;
  assert.equal(evaluation.markers[0].name, 'early_intake');
  assert.equal(evaluation.markers[1].name, 'trigger_score');

  const resolved = resolveEventMarkers(spec.events, evaluation);
  assert.equal(resolved[0].specIndex, 0);
  assert.equal(resolved[0].name, 'trigger_score');
  assert.equal(resolved[1].specIndex, 1);
  assert.equal(resolved[1].name, 'early_intake');

  const proj = computeFieldProjection(920, 500, DEMO_FIELD);
  const earlyPx = fieldToCanvas(resolved[1].x_m, resolved[1].y_m, proj);
  // Move W1 slightly away from s=0 so waypoint hit doesn't shadow event hit.
  const hitSpec: SpatialPathSpec = {
    ...spec,
    waypoints: spec.waypoints.map((w, i) =>
      i === 0 ? {...w, x_m: w.x_m + 3.0} : w,
    ),
  };
  const hit = hitTestFieldCanvas({
    px: earlyPx.x, py: earlyPx.y,
    displayPt: {x_m: resolved[1].x_m, y_m: resolved[1].y_m},
    proj, spec: hitSpec, evaluation, alliance: 'blue', flip: 'rotate',
    field: DEMO_FIELD, selection: null, isViewerMode: false,
  });
  assert.equal(hit.kind, 'event');
  if (hit.kind === 'event') assert.equal(hit.index, 1);
});

// REQ-DEV-14, REQ-DEV-15 — Bug #5: preserve unsaved routines on save and dirty status on path rename.
test('routine save preserves other unsaved routines and path rename never silently marks dirty edits Saved', () => {
  const rA = {name: 'auto_a', steps: ['wait 0.5']};
  const rBDisk = {name: 'auto_b', steps: ['wait 1.0']};
  const rBEdited = {name: 'auto_b', steps: ['wait 1.0', 'do launch_piece']};
  const rCNew = {name: 'auto_c_unsaved', steps: ['wait 0.25']};
  const prevSaved = {
    auto_a: computeRoutineHash(rA),
    auto_b: computeRoutineHash(rBDisk),
  };
  const rASaved = {name: 'auto_a', steps: ['wait 0.5', 'do intake_on']};

  const merged = mergeSavedRoutines(
    [rASaved, rBEdited, rCNew], prevSaved, [rASaved, rBDisk],
    {kind: 'upsert', savedName: 'auto_a'},
  );
  assert.deepEqual(merged.routines.map(r => r.name), ['auto_a', 'auto_b', 'auto_c_unsaved']);
  assert.deepEqual(merged.routines[1].steps, rBEdited.steps);
  assert.equal(merged.savedHashes.auto_a, computeRoutineHash(rASaved));
  assert.notEqual(merged.savedHashes.auto_b, computeRoutineHash(merged.routines[1]));
  assert.equal(merged.savedHashes.auto_c_unsaved, undefined);

  // Rename and delete also preserve dirty and newly created routines.
  const renamed = mergeSavedRoutines(
    [rASaved, rBEdited, rCNew], prevSaved, [{...rASaved, name: 'auto_a_v2'}, rBDisk],
    {kind: 'upsert', savedName: 'auto_a_v2', renameFrom: 'auto_a'},
  );
  assert.deepEqual(renamed.routines.map(r => r.name), ['auto_a_v2', 'auto_b', 'auto_c_unsaved']);
  assert.deepEqual(renamed.routines[1].steps, rBEdited.steps);

  // Unsaved path renames purely in-memory with lowercase stem and rejects collisions.
  const project = createDemoProject();
  const unsavedSpec = validSpec();
  const paths = [
    ...project.paths,
    {
      name: unsavedSpec.name,
      file_path: 'trajectories/test_path.path.json',
      sha256: pathSpecHash(unsavedSpec),
      spec: unsavedSpec,
    },
  ];
  const inMem = renameUnsavedPathEntry(paths, 2, 'New.Fancy-Path');
  assert.equal(inMem.ok, true);
  if (inMem.ok) {
    assert.equal(inMem.paths[2].name, 'new_fancy_path');
    assert.equal(inMem.paths[2].file_path, 'trajectories/new_fancy_path.path.json');
  }
  const collision = renameUnsavedPathEntry(paths, 2, 'center_cycle');
  assert.equal(collision.ok, false);

  // Dirty on-disk path rename keeps saved hash equal to server's on-disk JSON (not unsaved edits).
  const diskSpec = structuredClone(project.paths[0].spec);
  const dirtySpec = structuredClone(diskSpec);
  dirtySpec.default_max_speed_mps = 1.25;
  const renamedDiskJson = canonicalizePathSpec({...diskSpec, name: 'renamed_cycle'});
  const renamedSavedHash = computeRenamedSavedHash(
    true,
    {...dirtySpec, name: 'renamed_cycle'},
    {
      ok: true,
      from_file_path: 'trajectories/center_cycle.path.json',
      to_file_path: 'trajectories/renamed_cycle.path.json',
      name: 'renamed_cycle',
      canonical_json: renamedDiskJson,
      sha256: sha256Hex(renamedDiskJson),
    },
  );
  assert.notEqual(
    renamedSavedHash,
    pathSpecHash({...dirtySpec, name: 'renamed_cycle'}),
  );
  assert.equal(
    renamedSavedHash,
    pathSpecHash({...diskSpec, name: 'renamed_cycle'}),
  );
});

// REQ-SAFE-35, REQ-DEV-14 — Bugs #6 & #8: stale visual indicators on backend loss & honest Demo banner.
test('stale evaluation indicators appear when backend is offline and Demo banner reflects solver_source', () => {
  const project = createDemoProject();
  const spec = project.paths[0].spec;
  const evaluation = evaluatePathOffline(spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(evaluation.ok, true);
  if (!evaluation.ok) return;

  const staleHeader = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({hasBackendError: true, cycleDurationS: 4.0}),
    ),
  );
  assert.ok(staleHeader.includes('data-stale="true"'));
  assert.ok(staleHeader.includes('cycle-time-stale'));

  const staleStrip = renderToStaticMarkup(
    React.createElement(TractionStrip, {
      evaluation,
      events: spec.events,
      isStale: true,
      scrubS: 1.0,
      scrubT: 0.5,
      theme: 'light',
      onScrubSChange: () => {},
    }),
  );
  assert.ok(staleStrip.includes('strip-stale-badge'));
  assert.ok(staleStrip.includes('data-stale="true"'));

  const cppDemo = formatDemoBannerCopy('cpp');
  assert.ok(cppDemo.lead.includes('Demo mode (read-only)'));
  assert.ok(cppDemo.detail.includes('local C++ physics solver active'));
  assert.ok(!cppDemo.detail.includes('offline preview'));

  const previewDemo = formatDemoBannerCopy('demo_preview');
  assert.ok(previewDemo.lead.includes('local C++ solver not attached'));
});

// REQ-DEV-15 — Bug #7: StepInspector never unmounts #step-target, swaps defaults on verb change, supports compound timeout/split.
test('StepInspector keeps #step-target mounted when cleared, switches defaults cleanly, and edits compound timeout/split', () => {
  const project = createDemoProject();
  const ctx = {
    paths: project.paths,
    poses: project.poses,
    actions: project.actions,
    subsystems: project.subsystems,
  };

  // Clearing target (`rawStep = 'start'`) still renders `#step-target`.
  const clearedHtml = renderToStaticMarkup(
    React.createElement(StepInspector, {
      stepIndex: 0,
      rawStep: 'start',
      routineValidation: null,
      routineEval: null,
      ...ctx,
      onUpdateStep: () => {},
    }),
  );
  assert.ok(clearedHtml.includes('id="step-target"'));

  // Switching verb substitutes valid default targets per domain.
  const fromMpcc = parseStepDraft('mpcc center_cycle');
  assert.equal(formatStepDraft(switchStepDraftVerb(fromMpcc, 'wait', ctx)), 'wait 0.5');
  assert.equal(formatStepDraft(switchStepDraftVerb(fromMpcc, 'drive_to', ctx)), 'drive_to start_center');
  assert.equal(formatStepDraft(switchStepDraftVerb(fromMpcc, 'do', ctx)), 'do intake_on');
  assert.equal(formatStepDraft(switchStepDraftVerb(fromMpcc, 'stop', ctx)), 'stop arm');
  assert.equal(
    formatStepDraft(switchStepDraftVerb(parseStepDraft('wait 0.5'), 'mpcc', ctx)),
    'mpcc center_cycle',
  );

  // Compound branch timeout & split round-trip and render inline inputs even with cleared branch target.
  const compoundDraft = parseStepDraft(
    'deadline mpcc center_cycle & do launch_piece timeout 1.5 & follow side_sprint split 1',
  );
  assert.equal(compoundDraft.branches.length, 3);
  assert.equal(compoundDraft.branches[1].timeout, '1.5');
  assert.equal(compoundDraft.branches[2].split, '1');
  assert.equal(
    formatStepDraft(compoundDraft),
    'deadline mpcc center_cycle & do launch_piece timeout 1.5 & follow side_sprint split 1',
  );

  const compoundHtml = renderToStaticMarkup(
    React.createElement(StepInspector, {
      stepIndex: 0,
      rawStep: 'deadline mpcc center_cycle & do & follow side_sprint split 0',
      routineValidation: null,
      routineEval: null,
      ...ctx,
      onUpdateStep: () => {},
    }),
  );
  assert.ok(compoundHtml.includes('Edit branch 2 target'));
  assert.ok(compoundHtml.includes('Edit branch 2 timeout (s)'));
  assert.ok(compoundHtml.includes('Edit branch 3 split index'));
});

// REQ-DEV-15 — Bug #9: actionless markers, step-syntax event parsing, subsystem exclusion, clean C++ snippets.
test('event markers handle empty informational action, step syntax, and stop subsystem without false Unbound', () => {
  const project = createDemoProject();
  assert.equal(extractActionFromEvent('', project.subsystems), null);
  assert.equal(extractActionFromEvent('start intake_on', project.subsystems), 'intake_on');
  assert.equal(
    extractActionFromEvent('do launch_piece timeout 1.5', project.subsystems),
    'launch_piece',
  );
  assert.equal(extractActionFromEvent('stop intake', project.subsystems), null);
  assert.equal(extractActionFromEvent('stop intake:auto', project.subsystems), null);
  assert.equal(
    extractActionFromEvent('start unregistered_claw', project.subsystems),
    'unregistered_claw',
  );

  const spec = structuredClone(project.paths[0].spec);
  spec.events = [
    {name: 'info_only', s_m: 1.0, action: ''},
    {name: 'step_start', s_m: 2.0, action: 'start intake_on'},
    {name: 'stop_sub', s_m: 3.0, action: 'stop intake'},
    {name: 'unbound_step', s_m: 4.0, action: 'start unregistered_claw'},
  ];
  const catalog = buildActionCatalog(
    project.actions,
    [{...project.paths[0], spec}],
    project.routines,
    project.subsystems,
  );
  const unboundNames = catalog.filter(a => a.unbound).map(a => a.name);
  assert.deepEqual(unboundNames, ['unregistered_claw']);

  const renderEv = (index: number) =>
    renderToStaticMarkup(
      React.createElement(
        RightInspector,
        makeInspectorProps(project, spec, {selection: {kind: 'event', index}}),
      ),
    );

  assert.ok(renderEv(0).includes('event-informational-note'));
  assert.ok(!renderEv(0).includes('event-unbound-notice'));
  assert.ok(!renderEv(1).includes('event-unbound-notice'));
  assert.ok(!renderEv(2).includes('event-unbound-notice'));
  const unboundHtml = renderEv(3);
  assert.ok(unboundHtml.includes('event-unbound-notice'));
  assert.ok(unboundHtml.includes('>unregistered_claw<'));
  assert.ok(!unboundHtml.includes('>start unregistered_claw<'));
  const cleanSnippet = generateCppActionSnippet(
    extractActionFromEvent('start unregistered_claw', project.subsystems)!,
  );
  assert.ok(cleanSnippet.includes('"unregistered_claw"'));
  assert.ok(!cleanSnippet.includes('"start unregistered_claw"'));
});

// REQ-SAFE-35, REQ-DEV-15 — Bugs #10 & #11: manifest normalization, path-sig revalidation, Save TOML disable, a11y & viewer toolbar.
test('manifest normalization, path validation signature, Header Save TOML disable, delete aria-labels, and viewer toolbar', () => {
  assert.equal(normalizeManifestTarget('ws://10.0.0.2:5800/telemetry'), '10.0.0.2:5800');
  assert.equal(normalizeManifestTarget('wss://robot.local:5800/a?b=1'), 'robot.local:5800');
  assert.equal(normalizeManifestTarget('http://127.0.0.1:5800/manifest.json'), '127.0.0.1:5800');
  assert.equal(normalizeManifestTarget('https://[::1]:5800/telemetry'), '[::1]:5800');
  assert.equal(normalizeManifestTarget('10.0.0.2:5800'), '10.0.0.2:5800');

  const project = createDemoProject();
  const sig1 = computePathsValidationSignature(project.paths);
  const sig2 = computePathsValidationSignature([
    ...project.paths,
    {...project.paths[0], name: 'new_p', file_path: 'trajectories/new_p.path.json', canonical_json: undefined},
  ]);
  const sig3 = computePathsValidationSignature([
    ...project.paths,
    {...project.paths[0], name: 'new_p', file_path: 'trajectories/new_p.path.json', canonical_json: '{}'},
  ]);
  assert.notEqual(sig1, sig2);
  assert.notEqual(sig2, sig3);

  const errHeader = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({
        isRoutineDirty: true,
        hasRoutineErrors: true,
        onSaveRoutine: noop,
      }),
    ),
  );
  assert.ok(/disabled=""[^>]*data-testid="header-save-routine-button"|data-testid="header-save-routine-button"[^>]*disabled/.test(errHeader));

  const pathsHtml = renderToStaticMarkup(
    React.createElement(PathsTab, {
      paths: project.paths, activePathIndex: 0, dirtyPathIndices: new Set<number>(),
      isDemo: false, zones: [], poses: project.poses, selection: null,
      importError: null, onSelectPath: noop, onCreatePath: noop,
      onDuplicatePath: noop, onRenamePath: noop, onDeletePath: noop,
      onImportPathText: noop, onImportChoreoText: noop, onExportActivePath: noop,
      onSelectZone: noop, onAddZone: noop, onAppendPoseWaypoint: noop,
    }),
  );
  assert.ok(pathsHtml.includes('aria-label="Delete active path"'));

  const viewerCanvasHtml = renderToStaticMarkup(
    React.createElement(FieldCanvas, {
      field: DEMO_FIELD, spec: project.paths[0].spec, evaluation: null,
      routineEval: null, robotFootprint: DEFAULT_ROBOT_FOOTPRINT, apriltags: [],
      alliance: 'blue', flip: 'rotate', theme: 'light', tool: 'select',
      selection: null, scrubS: 0, isPlaying: false, playbackSpeed: 1,
      gridSnapM: 0, angleSnap: false, showAprilTags: false, canUndo: false,
      canRedo: false, isViewerMode: true, isEvalStale: true, showLiveTrail: false,
      telemetry: OFFLINE_TELEMETRY, telemetryClient: new PitTelemetryClient(),
      defaultActionName: 'intake_on', onToolChange: noop, onSelect: noop,
      onScrubSChange: noop, onTogglePlay: noop, onPlaybackSpeedChange: noop,
      onGridSnapChange: noop, onToggleAngleSnap: noop, onToggleAprilTags: noop,
      onReversePath: noop, onUndo: noop, onRedo: noop, onMutateSpec: noop,
      onRequestStampPose: noop,
    }),
  );
  assert.ok(viewerCanvasHtml.includes('data-testid="play-toggle"'));
  assert.ok(viewerCanvasHtml.includes('data-testid="playback-speed-select"'));
  assert.ok(viewerCanvasHtml.includes('aria-label="Fit field to view"'));
  assert.ok(!viewerCanvasHtml.includes('data-testid="insert-waypoint-tool"'));
  assert.ok(!viewerCanvasHtml.includes('data-testid="reverse-path-button"'));
  assert.ok(viewerCanvasHtml.includes('data-testid="frc-year-select"'));
  assert.ok(viewerCanvasHtml.includes('FRC 2026'));
  assert.ok(viewerCanvasHtml.includes('FRC 2022'));
  assert.ok(viewerCanvasHtml.includes('Stale (backend offline)'));
});

test('swerve module kinematics and FRC year field presets align accurately', () => {
  // Pure left strafe (heading 0, tangent +pi/2): all 4 wheels steer to +90 deg.
  const strafe = computeModuleKinematics(0, Math.PI / 2, 2.0, 0, 0);
  for (let i = 0; i < 4; i++) {
    assert.ok(Math.abs(strafe.angles_rad[i] - Math.PI / 2) < 1e-6);
    assert.ok(Math.abs(strafe.speeds_mps[i] - 2.0) < 1e-6);
  }
  // Pure CCW spin in place: FL (+x,+y) steers to +3pi/4, FR (+x,-y) to +pi/4.
  const spin = computeModuleKinematics(0, 0, 0, 2.0, 0);
  assert.ok(Math.abs(spin.angles_rad[0] - (3 * Math.PI) / 4) < 1e-6);
  assert.ok(Math.abs(spin.angles_rad[1] - Math.PI / 4) < 1e-6);
  assert.ok(Math.abs(spin.angles_rad[2] + (3 * Math.PI) / 4) < 1e-6);
  assert.ok(Math.abs(spin.angles_rad[3] + Math.PI / 4) < 1e-6);
  // Offline demo solver populates module_angles_rad & TractionStrip displays them.
  const proj = createDemoProject();
  const ev = evaluatePathOffline(proj.paths[0].spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(ev.ok, true);
  if (ev.ok) {
    assert.ok(ev.samples[0].module_angles_rad?.length === 4);
    const stripHtml = renderToStaticMarkup(
      React.createElement(TractionStrip, {
        evaluation: ev,
        events: proj.paths[0].spec.events,
        scrubS: ev.total_length_m * 0.5,
        scrubT: ev.duration_s * 0.5,
        theme: 'light',
        onScrubSChange: () => {},
      }),
    );
    assert.ok(stripHtml.includes('data-testid="strip-module-angles"'));
  }
  // FRC year presets cover 2022-2026 and match field dimensions cleanly.
  assert.deepEqual(
    FRC_FIELD_PRESETS.map(p => p.year),
    [2026, 2025, 2024, 2023, 2022],
  );
  for (const preset of FRC_FIELD_PRESETS) {
    const dims = fieldPresetDimensionsM(preset);
    assert.equal(selectMatchingFrcYear(dims), preset.year);
  }
});

// REQ-DEV-13, REQ-DEV-14: hardware module speed limits, collapsible override, centered header & decluttered rails.
test('hardware speed limits, dynamics override parity, header 3-col layout, and collapsed inspector defaults', () => {
  assert.equal(DEMO_DYNAMICS.motor_type, 'kraken_x60');
  assert.equal(DEMO_DYNAMICS.max_wheel_rps, 0);
  assert.ok((DEMO_DYNAMICS.max_module_speed_mps ?? 0) > 4.0);

  const proj = createDemoProject();
  const baseEv = evaluatePathOffline(proj.paths[0].spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS);
  assert.equal(baseEv.ok, true);
  if (!baseEv.ok) return;
  assert.ok((baseEv.peak_module_speed_mps ?? 0) > 0);
  assert.ok((baseEv.hardware_max_module_speed_mps ?? 0) > 4.0);

  const cappedEv = evaluatePathOffline(
    proj.paths[0].spec, 'blue', DEMO_FIELD, DEMO_DYNAMICS,
    {max_module_speed_mps: 2.2},
  );
  assert.equal(cappedEv.ok, true);
  if (!cappedEv.ok) return;
  assert.equal(cappedEv.hardware_max_module_speed_mps, 2.2);
  assert.ok(cappedEv.requested_vs_actual.max_actual_speed_mps <= 2.201);

  const headerHtml = renderToStaticMarkup(
    React.createElement(HeaderBar, makeHeaderProps({mode: 'demo', solverSource: 'cpp'})),
  );
  assert.ok(headerHtml.includes('class="header-right"'));
  assert.ok(headerHtml.includes('local C++ physics solver active'));

  const stripHtml = renderToStaticMarkup(
    React.createElement(TractionStrip, {
      evaluation: cappedEv, events: proj.paths[0].spec.events,
      scrubS: cappedEv.total_length_m * 0.4, scrubT: cappedEv.duration_s * 0.4,
      theme: 'light', onScrubSChange: noop,
    }),
  );
  assert.ok(stripHtml.includes('data-testid="strip-peak-wheel"'));
  assert.ok(stripHtml.includes('/ 2.20 m/s'));

  const collapsedSettingsHtml = renderToStaticMarkup(
    React.createElement(
      RightInspector,
      makeInspectorProps(proj, proj.paths[0].spec, {
        evaluation: baseEv,
        baseDynamics: {...DEMO_DYNAMICS, auto_max_linear_mps: 3.8},
        dynamicsOverride: {},
      }),
    ),
  );
  assert.ok(collapsedSettingsHtml.includes('Robot cap:'));
  assert.ok(collapsedSettingsHtml.includes('Auto cap: 3.80 m/s'));
  assert.ok(collapsedSettingsHtml.includes('data-testid="speed-preset-75"'));
  assert.ok(collapsedSettingsHtml.includes('data-testid="dyn-max-module-speed"'));
  assert.ok(!/<details[^>]*data-testid="dynamics-override-disclosure"[^>]*open/.test(collapsedSettingsHtml));
});
