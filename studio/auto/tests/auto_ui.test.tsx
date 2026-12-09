// Unit, property, failure-mode, and SSR tests for the talOS Autonomous &
// Spatial Path Builder (`studio/auto/web/`).

import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  buildActionCatalog,
  generateCppActionSnippet,
} from '../web/src/action_catalog';
import {
  BackendUnavailableError,
  HttpAutoClient,
  type FetchLike,
} from '../web/src/api_client';
import {App} from '../web/src/App';
import {ActionsTab} from '../web/src/components/ActionsTab';
import {findInsertAfterIndex} from '../web/src/components/canvas_hit';
import {
  HeaderBar,
  resolveRobotConfigComparison,
} from '../web/src/components/HeaderBar';
import {LeftRail} from '../web/src/components/LeftRail';
import {RightInspector} from '../web/src/components/RightInspector';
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
  fieldToCanvas,
  reversePathSpec,
  sampleAtArcLength,
  sampleAtTime,
  snapAngleRad,
  snapToGrid,
  transformPoseForAlliance,
  wrapAngleRad,
} from '../web/src/field_math';
import {serializePathForExport} from '../web/src/path_helpers';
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
    React.createElement(HeaderBar, {
      routineName: 'center_two_cycle',
      pathName: 'center_cycle',
      filePath: 'trajectories/center_cycle.path.json',
      mode: 'workspace',
      hasProject: true,
      hasBackendError: false,
      isDirty: true,
      isRoutineDirty: true,
      isSaving: false,
      cycleDurationS: 9.42,
      routineDurationS: 12.84,
      routineEstimated: true,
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
      flip: 'mirror',
      theme: 'light',
      onSave: () => {},
      onSaveRoutine: () => {},
      onAllianceChange: () => {},
      onFlipChange: () => {},
      onThemeToggle: () => {},
      onOpenPitDialog: () => {},
    }),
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
    React.createElement(HeaderBar, {
      routineName: 'center_two_cycle',
      pathName: 'center_cycle',
      filePath: 'trajectories/center_cycle.path.json',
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
    React.createElement(RightInspector, {
      spec,
      evaluation,
      routine: project.routines[0],
      routineValidation: null,
      routineEval: rEval,
      paths: project.paths,
      poses: project.poses,
      actions: project.actions,
      subsystems: project.subsystems,
      baseDynamics: project.dynamics,
      dynamicsOverride: {mass_kg: 62},
      alliance: 'blue',
      selection: null,
      isViewerMode: false,
      onMutateSpec: () => {},
      onDynamicsOverrideChange: () => {},
      onInsertWaypointAfter: () => {},
      onUpdateStep: () => {},
      onRequestDeleteSelection: () => {},
    }),
  );
  assert.ok(settingsHtml.includes('Path Settings'));
  assert.ok(settingsHtml.includes('Dynamics preview override'));
  assert.ok(settingsHtml.includes('Reset to robot config'));

  const wpHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation,
      routine: project.routines[0],
      routineValidation: null,
      routineEval: rEval,
      paths: project.paths,
      poses: project.poses,
      actions: project.actions,
      subsystems: project.subsystems,
      baseDynamics: project.dynamics,
      dynamicsOverride: {},
      alliance: 'blue',
      selection: {kind: 'waypoint', index: 0},
      isViewerMode: false,
      onMutateSpec: () => {},
      onDynamicsOverrideChange: () => {},
      onInsertWaypointAfter: () => {},
      onUpdateStep: () => {},
      onRequestDeleteSelection: () => {},
    }),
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
      activeTab: 'routine',
      routines: project.routines,
      activeRoutineIndex: 0,
      isRoutineDirty: false,
      isDemo: true,
      isViewerMode: false,
      routineValidation: null,
      routineEval: rEval,
      paths: project.paths,
      activePathIndex: 0,
      dirtyPathIndices: new Set([0]),
      zones: spec.zones,
      poses: project.poses,
      actions: project.actions,
      actionCatalog: catalog,
      subsystems: project.subsystems,
      autonomousTomlPath: project.autonomous_toml_path,
      selection: null,
      importError: null,
      onTabChange: () => {},
      onSelectRoutine: () => {},
      onCreateRoutine: () => {},
      onDuplicateRoutine: () => {},
      onRenameRoutine: () => {},
      onDeleteRoutine: () => {},
      onSaveRoutine: () => {},
      onUpdateStartPose: () => {},
      onMatchFirstPathStart: () => {},
      onSelectStep: () => {},
      onReorderStep: () => {},
      onAddStep: () => {},
      onRequestDeleteStep: () => {},
      onSelectPath: () => {},
      onCreatePath: () => {},
      onDuplicatePath: () => {},
      onRenamePath: () => {},
      onDeletePath: () => {},
      onImportPathText: () => {},
      onImportChoreoText: () => {},
      onExportActivePath: () => {},
      onSelectZone: () => {},
      onAddZone: () => {},
      onAppendPoseWaypoint: () => {},
      onAddActionToRoutine: () => {},
      onPlaceActionOnPath: () => {},
    }),
  );
  assert.ok(railHtml.includes('Ordered steps'));
  assert.ok(railHtml.includes('mpcc center_cycle'));
  assert.ok(railHtml.includes('Actions'));

  // Full App SSR mounts cleanly without window/DOM crashes.
  const appHtml = renderToStaticMarkup(
    React.createElement(App, {apiClient: client}),
  );
  assert.ok(appHtml.includes('app-shell'));
  assert.ok(appHtml.includes('Loading autonomous workspace'));
});
