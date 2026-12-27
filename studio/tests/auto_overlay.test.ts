// Unit tests for studio/src/data/auto_overlay.ts:
// enriched GET /api/auto parsing (and legacy backward compatibility),
// GET /api/sim/ds reset_pose_available capability parsing, alliance-flip
// geometry (rotate & mirror), start-pose delta math, and AutoOverlayStore
// staging/selection workflows including HOLD/ABORTED -> IDLE polling.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import {
  activeRoutineFromOverlay,
  AutoOverlayStore,
  computeStartPoseDelta,
  DEFAULT_START_HEADING_TOLERANCE_RAD,
  DEFAULT_START_POSE_TOLERANCE_M,
  type EnrichedAutoRoutine,
  flipPoseForAlliance,
  flipTrajectoryForAlliance,
  flipWaypointsForAlliance,
  getAutoOverlayStore,
  isRedAlliance,
  parseAutoFieldConfig,
  parseEnrichedAutoResponse,
  parseRobotFootprint,
  parseSimDsCapability,
  parseSimResetPoseSuccess,
  resetAutoOverlayStoresForTest,
  resolveAutoField,
  wrapAngleRad,
} from '../src/data/auto_overlay';
import {registerSimDisableHandler} from '../src/data/sim_ds';

function makeGate(overrides: Record<string, unknown> = {}) {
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

function makeEnrichedPayload(overrides: Record<string, unknown> = {}) {
  return {
    writes_enabled: true,
    disabled_gate: makeGate(),
    field: {
      length_m: 16.25,
      width_m: 8.25,
      alliance_flip: 'rotate'
    },
    start_pose_tolerance_m: 0.5,
    start_heading_tolerance_rad: 0.35,
    default_index: 0,
    active_index: 0,
    active_fresh: true,
    requested_index: null,
    last_request_id: 0,
    phase: 'IDLE',
    routines: [
      {
        index: 0,
        name: 'center_score',
        start_pose: {x_m: 2.0, y_m: 3.0, yaw_rad: 0.0},
        start_pose_tolerance_m: 0.4,
        start_heading_tolerance_rad: 0.25,
        estimated_duration_s: 6.5,
        steps: [
          {
            index: 0,
            raw: 'drive_to zone_a',
            kind: 'drive',
            label: 'Drive to zone_a',
            target_name: 'zone_a',
            target_pose: {x_m: 4.5, y_m: 3.0, yaw_rad: 0.0},
            estimated_duration_s: 2.5
          },
          {
            index: 1,
            raw: 'action deploy_item',
            kind: 'action',
            label: 'Action deploy_item',
            target_name: 'deploy_item',
            target_pose: null,
            estimated_duration_s: 1.0
          },
          {
            index: 2,
            raw: 'wait 3.0',
            kind: 'wait',
            label: 'Wait 3.0 s',
            target_name: null,
            target_pose: null,
            estimated_duration_s: 3.0
          }
        ],
        waypoints: [
          {x_m: 2.0, y_m: 3.0, yaw_rad: 0.0, label: 'Start', kind: 'start', step_index: -1},
          {x_m: 4.5, y_m: 3.0, yaw_rad: 0.0, label: 'zone_a', kind: 'goal', step_index: 0},
          {x_m: 4.5, y_m: 3.0, yaw_rad: 0.0, label: 'deploy_item', kind: 'event', step_index: 1}
        ],
        trajectory: [
          {x_m: 2.0, y_m: 3.0, yaw_rad: 0.0, t_s: 0.0},
          {x_m: 3.25, y_m: 3.0, yaw_rad: 0.0, t_s: 1.25},
          {x_m: 4.5, y_m: 3.0, yaw_rad: 0.0, t_s: 2.5}
        ]
      },
      {
        index: 1,
        name: 'do_nothing',
        start_pose: null,
        start_pose_tolerance_m: 0.5,
        start_heading_tolerance_rad: 0.35,
        estimated_duration_s: 0.0,
        steps: [],
        waypoints: [],
        trajectory: []
      }
    ],
    ...overrides
  };
}

function jsonResponse(body: unknown, status = 200): Response {
  return new Response(JSON.stringify(body), {
    status,
    headers: {'Content-Type': 'application/json'}
  });
}

// REQ-SAFE-49: enriched GET /api/auto parses additive fields cleanly and stays
// 100% backward-compatible with legacy bridges omitting them.
test('parseEnrichedAutoResponse parses enriched and legacy payloads and rejects malformed ones', () => {
  const enriched = parseEnrichedAutoResponse(makeEnrichedPayload());
  assert.ok(enriched !== null);
  assert.deepEqual(enriched.field, {length_m: 16.25, width_m: 8.25, alliance_flip: 'rotate'});
  assert.equal(enriched.start_pose_tolerance_m, 0.5);
  assert.equal(enriched.start_heading_tolerance_rad, 0.35);
  assert.equal(enriched.routines.length, 2);
  assert.equal(enriched.routines[0].start_pose_tolerance_m, 0.4);
  assert.equal(enriched.routines[0].start_heading_tolerance_rad, 0.25);
  assert.equal(enriched.routines[0].steps.length, 3);
  assert.equal(enriched.routines[0].waypoints.length, 3);
  assert.equal(enriched.routines[0].trajectory.length, 3);
  assert.equal(enriched.routines[1].start_pose, null);
  assert.equal(enriched.routines[1].steps.length, 0);

  // Legacy bridge without field, tolerances, steps, waypoints, trajectory.
  const legacy = parseEnrichedAutoResponse({
    writes_enabled: false,
    disabled_gate: makeGate({allowed: false}),
    default_index: 0,
    active_index: 0,
    active_fresh: true,
    requested_index: null,
    last_request_id: 0,
    phase: 'IDLE',
    routines: [{index: 0, name: 'legacy_auto', start_pose: {x_m: 1, y_m: 2, yaw_rad: 0}}]
  });
  assert.ok(legacy !== null);
  assert.equal(legacy.field, null);
  assert.equal(legacy.start_pose_tolerance_m, DEFAULT_START_POSE_TOLERANCE_M);
  assert.equal(legacy.start_heading_tolerance_rad, DEFAULT_START_HEADING_TOLERANCE_RAD);
  assert.deepEqual(legacy.routines[0].steps, []);
  assert.deepEqual(legacy.routines[0].waypoints, []);
  assert.deepEqual(legacy.routines[0].trajectory, []);

  // Malformed payloads rejected.
  assert.equal(parseEnrichedAutoResponse(null), null);
  assert.equal(parseEnrichedAutoResponse({writes_enabled: true}), null);
  assert.equal(parseEnrichedAutoResponse(makeEnrichedPayload({active_index: 1.5})), null);
  assert.equal(parseAutoFieldConfig({length_m: -1, width_m: 8, alliance_flip: 'rotate'}), null);
  assert.deepEqual(
      parseAutoFieldConfig({length_m: 16, width_m: 8, alliance_flip: 'mirror'}),
      {length_m: 16, width_m: 8, alliance_flip: 'mirror'});

  // Additive robot_footprint: positive finite length_m & width_m are parsed;
  // absent or invalid values omit robot_footprint without rejecting /api/auto.
  assert.equal(enriched.robot_footprint, undefined);
  assert.equal(legacy.robot_footprint, undefined);
  const withFootprint = parseEnrichedAutoResponse(
      makeEnrichedPayload({robot_footprint: {length_m: 0.753, width_m: 0.905}}));
  assert.ok(withFootprint !== null);
  assert.deepEqual(withFootprint.robot_footprint, {length_m: 0.753, width_m: 0.905});

  const withInvalidFootprint = parseEnrichedAutoResponse(
      makeEnrichedPayload({robot_footprint: {length_m: -0.5, width_m: 0.905}}));
  assert.ok(withInvalidFootprint !== null);
  assert.equal(withInvalidFootprint.robot_footprint, undefined);

  assert.deepEqual(parseRobotFootprint({length_m: 0.753, width_m: 0.905}), {length_m: 0.753, width_m: 0.905});
  assert.equal(parseRobotFootprint(null), null);
  assert.equal(parseRobotFootprint({length_m: 0, width_m: 0.9}), null);
  assert.equal(parseRobotFootprint({length_m: 0.75, width_m: -0.9}), null);
  assert.equal(parseRobotFootprint({length_m: NaN, width_m: 0.9}), null);
  assert.equal(parseRobotFootprint({length_m: 0.75, width_m: Infinity}), null);
  assert.equal(parseRobotFootprint({length_m: '0.75', width_m: 0.9}), null);
});

// REQ-DEV-05, REQ-SAFE-35: reset_pose_available fails closed unless simulation,
// sim_ds_enabled, port_ready, and reset_pose_available are all true.
test('parseSimDsCapability and parseSimResetPoseSuccess enforce strict sim-only contracts', () => {
  assert.deepEqual(
      parseSimDsCapability({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 12,
        last_sent_age_ms: 5
      }),
      {simulation: true, sim_ds_enabled: true, port_ready: true, reset_pose_available: true});

  // Real robot or unready port fails closed even if a stale flag were true.
  assert.equal(
      parseSimDsCapability({
        simulation: false,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true
      })?.reset_pose_available,
      false);
  assert.equal(
      parseSimDsCapability({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: false,
        reset_pose_available: true
      })?.reset_pose_available,
      false);
  assert.equal(
      parseSimDsCapability({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true
      })?.reset_pose_available,
      false);

  assert.deepEqual(
      parseSimResetPoseSuccess({
        ok: true,
        reset_nonce: 4,
        sequence: 9,
        port: 41234,
        pose: {x_m: 2.0, y_m: 3.0, yaw_rad: 0.5}
      }),
      {ok: true, reset_nonce: 4, sequence: 9, port: 41234, pose: {x_m: 2.0, y_m: 3.0, yaw_rad: 0.5}});
  assert.equal(parseSimResetPoseSuccess({ok: false, error: 'enabled'}), null);
  assert.equal(parseSimResetPoseSuccess({ok: true, reset_nonce: 1}), null);
});

// REQ-DEV-51: alliance flip matches frc/autonomous/field_mirror.h exactly for
// both rotational (180 deg) and mirror reflection symmetries.
test('alliance flip transforms poses, trajectories, and waypoints for rotate and mirror', () => {
  const rotateField = {length_m: 16.0, width_m: 8.0, alliance_flip: 'rotate' as const};
  const mirrorField = {length_m: 16.0, width_m: 8.0, alliance_flip: 'mirror' as const};

  assert.equal(isRedAlliance('Red'), true);
  assert.equal(isRedAlliance('red 2'), true);
  assert.equal(isRedAlliance('Blue'), false);
  assert.equal(isRedAlliance(null), false);

  // Angle wrap maps into (-pi, pi].
  assert.equal(wrapAngleRad(0), 0);
  assert.ok(Math.abs(wrapAngleRad(Math.PI) - Math.PI) < 1e-12);
  assert.ok(Math.abs(wrapAngleRad(-Math.PI) - Math.PI) < 1e-12);
  assert.ok(Math.abs(wrapAngleRad(3 * Math.PI / 2) - (-Math.PI / 2)) < 1e-12);

  // Blue leaves pose unchanged.
  const bluePose = flipPoseForAlliance({x_m: 2.0, y_m: 1.5, yaw_rad: 0.25}, false, rotateField);
  assert.deepEqual(bluePose, {x_m: 2.0, y_m: 1.5, yaw_rad: 0.25});

  // Red rotate: (-x, -y, wrap(yaw + pi)), about the field centre.
  const rotPose = flipPoseForAlliance({x_m: 2.0, y_m: 1.5, yaw_rad: Math.PI / 4}, true, rotateField);
  assert.ok(Math.abs(rotPose.x_m + 2.0) < 1e-12);
  assert.ok(Math.abs(rotPose.y_m + 1.5) < 1e-12);
  assert.ok(Math.abs(rotPose.yaw_rad - (-3 * Math.PI / 4)) < 1e-12);

  // Red mirror: (-x, y, wrap(pi - yaw)).
  const mirPose = flipPoseForAlliance({x_m: 2.0, y_m: 1.5, yaw_rad: Math.PI / 4}, true, mirrorField);
  assert.ok(Math.abs(mirPose.x_m + 2.0) < 1e-12);
  assert.ok(Math.abs(mirPose.y_m - 1.5) < 1e-12);
  assert.ok(Math.abs(mirPose.yaw_rad - (3 * Math.PI / 4)) < 1e-12);

  // Trajectory & waypoints preserve timestamps/labels while flipping coordinates.
  const traj = flipTrajectoryForAlliance(
      [{x_m: 2.0, y_m: 1.0, yaw_rad: 0.0, t_s: 0.5}], true, rotateField);
  assert.equal(traj[0].x_m, -2.0);
  assert.equal(traj[0].y_m, -1.0);
  assert.equal(traj[0].t_s, 0.5);

  const wps = flipWaypointsForAlliance(
      [{x_m: 2.0, y_m: 1.0, yaw_rad: 0.0, label: 'wp1', kind: 'event', step_index: 2}],
      true, mirrorField);
  assert.equal(wps[0].x_m, -2.0);
  assert.equal(wps[0].y_m, 1.0);
  assert.equal(wps[0].label, 'wp1');
  assert.equal(wps[0].kind, 'event');

  // resolveAutoField falls back to manifest field when /api/auto omits field.
  assert.deepEqual(
      resolveAutoField(null, {length_m: 12, width_m: 6}),
      {length_m: 12, width_m: 6, alliance_flip: 'rotate'});
});

test('computeStartPoseDelta computes shortest-arc heading error and tolerance verdict', () => {
  // Within tolerances across +/-pi wrap (+179 deg vs -179 deg => -2 deg delta).
  const onMark = computeStartPoseDelta(
      {x: 2.1, y: 3.0, yaw: (179 * Math.PI) / 180},
      {x_m: 2.0, y_m: 3.0, yaw_rad: (-179 * Math.PI) / 180},
      0.5, 0.35);
  assert.ok(onMark !== null);
  assert.ok(Math.abs(onMark.distance_m - 0.1) < 1e-12);
  assert.ok(Math.abs(Math.abs(onMark.heading_err_deg) - 2.0) < 1e-9);
  assert.equal(onMark.pos_ok, true);
  assert.equal(onMark.heading_ok, true);
  assert.equal(onMark.ok, true);

  // Outside position tolerance.
  const offPos = computeStartPoseDelta(
      {x: 3.0, y: 3.0, yaw: 0},
      {x_m: 2.0, y_m: 3.0, yaw_rad: 0},
      0.5, 0.35);
  assert.equal(offPos?.pos_ok, false);
  assert.equal(offPos?.heading_ok, true);
  assert.equal(offPos?.ok, false);

  // Outside heading tolerance.
  const offYaw = computeStartPoseDelta(
      {x: 2.0, y: 3.0, yaw: 0.6},
      {x_m: 2.0, y_m: 3.0, yaw_rad: 0},
      0.5, 0.35);
  assert.equal(offYaw?.pos_ok, true);
  assert.equal(offYaw?.heading_ok, false);
  assert.equal(offYaw?.ok, false);

  // Non-finite pose fails closed to null.
  assert.equal(computeStartPoseDelta({x: NaN, y: 0, yaw: 0}, {x_m: 0, y_m: 0, yaw_rad: 0}, 0.5, 0.35), null);
});

// REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49: staging in sim sends flipped pose to
// POST /api/sim/reset_pose, polls HOLD -> IDLE before calling POST /api/auto/select
// with seed_pose: true, and refuses cleanly when robot is enabled (409).
test('AutoOverlayStore stageAtStartPose teleports (alliance-flipped), waits for IDLE after HOLD, then seeds', async () => {
  const calls: Array<{url: string; method: string; body: unknown}> = [];
  let autoPhase = 'HOLD';
  let holdProbes = 0;

  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const method = init?.method ?? 'GET';
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : null;
    calls.push({url, method, body});

    if (url.endsWith('/api/auto') && method === 'GET') {
      if (calls.some(c => c.url.endsWith('/api/sim/reset_pose'))) {
        holdProbes++;
        if (holdProbes >= 2) autoPhase = 'IDLE';
      }
      return jsonResponse(makeEnrichedPayload({phase: autoPhase}));
    }
    if (url.endsWith('/api/sim/ds') && method === 'GET') {
      return jsonResponse({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 1,
        last_sent_age_ms: 10
      });
    }
    if (url.endsWith('/api/sim/reset_pose') && method === 'POST') {
      return jsonResponse({
        ok: true,
        reset_nonce: 7,
        sequence: 8,
        port: 40000,
        pose: body
      });
    }
    if (url.endsWith('/api/auto/select') && method === 'POST') {
      return jsonResponse({
        ok: true,
        requested_index: (body as {routine_index: number}).routine_index,
        request_id: 3,
        seed_pose: (body as {seed_pose: boolean}).seed_pose,
        disabled_gate: makeGate()
      });
    }
    return jsonResponse({ok: false, error: 'not found'}, 404);
  };

  let sleepCalls = 0;
  const store = new AutoOverlayStore(
      'http://127.0.0.1:5800', fakeFetch, 500, async () => { sleepCalls++; });
  await store.refresh();

  assert.equal(store.getSnapshot().resetPoseAvailable, true);
  assert.equal(store.getSnapshot().data?.phase, 'HOLD');
  const routine = activeRoutineFromOverlay(store.getSnapshot()) as EnrichedAutoRoutine;
  assert.equal(routine.name, 'center_score');

  // Stage on Red alliance (rotate flip: (2.0, 3.0, 0) -> (-2.0, -3.0, pi)).
  const ok = await store.stageAtStartPose(routine, 'Red');
  assert.equal(ok, true);

  const resetIdx = calls.findIndex(c => c.url.endsWith('/api/sim/reset_pose'));
  const selectIdx = calls.findIndex(c => c.url.endsWith('/api/auto/select'));
  assert.ok(resetIdx >= 0 && selectIdx > resetIdx, 'reset_pose must precede auto/select');
  assert.ok(sleepCalls >= 2, 'must wait for HOLD -> IDLE transition before auto/select');

  const resetBody = calls[resetIdx].body as {x_m: number; y_m: number; yaw_rad: number};
  assert.ok(Math.abs(resetBody.x_m + 2.0) < 1e-9);
  assert.ok(Math.abs(resetBody.y_m + 3.0) < 1e-9);
  assert.ok(Math.abs(resetBody.yaw_rad - Math.PI) < 1e-9);

  assert.deepEqual(calls[selectIdx].body, {routine_index: 0, seed_pose: true});
  assert.match(store.getSnapshot().feedbackNote, /Sim reset for center_score \(#7\)/);
  assert.equal(store.getSnapshot().feedbackError, '');
});

// REQ-DEV-05, REQ-SAFE-35: resetting while a run is enabled disables the robot
// first, keeps the alliance, and resets only once the bridge sees it disabled.
test('AutoOverlayStore stageAtStartPose disables an enabled robot before resetting', async () => {
  const posts: Array<{url: string; body: Record<string, unknown>}> = [];
  let refusals = 0;
  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const post = init?.method === 'POST';
    if (post) posts.push({url, body: JSON.parse(String(init?.body))});
    if (url.endsWith('/api/sim/ds')) {
      return jsonResponse(post ? {ok: true, sequence: 2, port: 40000} : {
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 1,
        last_sent_age_ms: 10
      });
    }
    if (url.endsWith('/api/sim/reset_pose')) {
      if (refusals < 2) {
        refusals++;
        return jsonResponse({ok: false, error: 'robot enabled'}, 409);
      }
      return jsonResponse(
          {ok: true, reset_nonce: 9, sequence: 3, port: 40000, pose: posts.at(-1)?.body});
    }
    if (url.endsWith('/api/auto/select')) {
      return jsonResponse({
        ok: true, requested_index: 0, request_id: 4, seed_pose: true, disabled_gate: makeGate()
      });
    }
    return jsonResponse(makeEnrichedPayload({phase: 'IDLE'}));
  };

  const store = new AutoOverlayStore('http://127.0.0.1:5800', fakeFetch, 500, async () => {});
  await store.refresh();
  const routine = activeRoutineFromOverlay(store.getSnapshot()) as EnrichedAutoRoutine;
  assert.equal(await store.stageAtStartPose(routine, 'Red', null, true), true);

  assert.deepEqual(
      posts.map(p => p.url.replace(/^.*\/api/, '')),
      ['/sim/ds', '/sim/reset_pose', '/sim/reset_pose', '/sim/reset_pose', '/auto/select']);
  assert.equal(posts[0].body.mode, 'disabled');
  assert.equal(posts[0].body.enabled, false);
  assert.equal(posts[0].body.alliance, 'red');
  assert.equal(store.getSnapshot().feedbackError, '');

  // Without the request to disable, a refusal is final.
  refusals = 0;
  posts.length = 0;
  assert.equal(await store.stageAtStartPose(routine, 'Red'), false);
  assert.equal(posts.length, 1);
});

// REQ-DEV-05, REQ-SAFE-35: 409 "robot e-stopped" fails fast without spinning
// the 2 s retry loop, disable failures surface immediately, and stagingBusy
// always clears via try/finally even if a disable handler throws.
test('AutoOverlayStore stageAtStartPose fast-fails on 409 robot e-stopped, surfaces disable failure, and clears stagingBusy on throw', async () => {
  let resetPosts = 0;
  let sleepCalls = 0;
  let simDsStatus = 200;
  let resetError = 'robot e-stopped';

  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const post = init?.method === 'POST';
    if (url.endsWith('/api/sim/ds')) {
      if (post) {
        return jsonResponse(
            simDsStatus === 200 ? {ok: true, sequence: 2, port: 40000} :
                                  {ok: false, error: 'sim_gateway virtual DS port not ready'},
            simDsStatus);
      }
      return jsonResponse({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 1,
        last_sent_age_ms: 10
      });
    }
    if (url.endsWith('/api/sim/reset_pose')) {
      resetPosts++;
      return jsonResponse({ok: false, error: resetError}, 409);
    }
    return jsonResponse(makeEnrichedPayload({phase: 'IDLE'}));
  };

  const store = new AutoOverlayStore(
      'http://127.0.0.1:5800', fakeFetch, 500, async () => { sleepCalls++; });
  await store.refresh();
  const routine = activeRoutineFromOverlay(store.getSnapshot()) as EnrichedAutoRoutine;

  // 1. 409 "robot e-stopped" does NOT sleep or retry.
  assert.equal(await store.stageAtStartPose(routine, 'Blue', null, true), false);
  assert.equal(resetPosts, 1);
  assert.equal(sleepCalls, 0);
  assert.equal(store.getSnapshot().stagingBusy, false);
  assert.match(store.getSnapshot().feedbackError, /robot e-stopped/);

  // 2. Disable failure surfaces immediately without calling /api/sim/reset_pose.
  resetPosts = 0;
  sleepCalls = 0;
  simDsStatus = 503;
  assert.equal(await store.stageAtStartPose(routine, 'Blue', null, true), false);
  assert.equal(resetPosts, 0);
  assert.equal(sleepCalls, 0);
  assert.equal(store.getSnapshot().stagingBusy, false);
  assert.match(store.getSnapshot().feedbackError, /port not ready/);

  // 3. Thrown exception from a registered disable handler clears stagingBusy cleanly.
  const unregThrow = registerSimDisableHandler(async () => {
    throw new Error('boom');
  });
  try {
    await assert.rejects(
        () => store.stageAtStartPose(routine, 'Blue', null, true), /boom/);
    assert.equal(store.getSnapshot().stagingBusy, false);
  } finally {
    unregThrow();
  }
});

// REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49: even when the cached poll still shows
// phase 'IDLE' right after disabling, stageAtStartPose must probe live /api/auto
// after POST /api/sim/reset_pose so a live HOLD settles to IDLE before
// POST /api/auto/select fires (and return on the first probe when already IDLE).
test('AutoOverlayStore stageAtStartPose probes live /api/auto even when cached phase is stale IDLE', async () => {
  const calls: Array<{url: string; method: string; body: unknown}> = [];
  let postResetProbes = 0;
  let livePhase = 'IDLE';
  let phaseAtSelect = '';

  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const method = init?.method ?? 'GET';
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : null;
    calls.push({url, method, body});

    if (url.endsWith('/api/auto') && method === 'GET') {
      if (calls.some(c => c.url.endsWith('/api/sim/reset_pose'))) {
        postResetProbes++;
        // First live probe still reports HOLD; second settles to IDLE.
        livePhase = postResetProbes === 1 ? 'HOLD' : 'IDLE';
      }
      return jsonResponse(makeEnrichedPayload({phase: livePhase}));
    }
    if (url.endsWith('/api/sim/ds') && method === 'GET') {
      return jsonResponse({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 1,
        last_sent_age_ms: 5
      });
    }
    if (url.endsWith('/api/sim/reset_pose') && method === 'POST') {
      return jsonResponse({
        ok: true,
        reset_nonce: 11,
        sequence: 12,
        port: 40000,
        pose: body
      });
    }
    if (url.endsWith('/api/auto/select') && method === 'POST') {
      phaseAtSelect = livePhase;
      return jsonResponse({
        ok: true,
        requested_index: (body as {routine_index: number}).routine_index,
        request_id: 4,
        seed_pose: (body as {seed_pose: boolean}).seed_pose,
        disabled_gate: makeGate()
      });
    }
    return jsonResponse({ok: false, error: 'not found'}, 404);
  };

  let sleepCalls = 0;
  const store = new AutoOverlayStore(
      'http://127.0.0.1:5800', fakeFetch, 500, async () => { sleepCalls++; });
  await store.refresh();

  // Cached snapshot is stale IDLE (before poll could observe HOLD).
  assert.equal(store.getSnapshot().data?.phase, 'IDLE');
  const routine = activeRoutineFromOverlay(store.getSnapshot()) as EnrichedAutoRoutine;

  const ok = await store.stageAtStartPose(routine, 'Blue');
  assert.equal(ok, true);

  const resetIdx = calls.findIndex(c => c.url.endsWith('/api/sim/reset_pose'));
  const selectIdx = calls.findIndex(c => c.url.endsWith('/api/auto/select'));
  assert.ok(resetIdx >= 0 && selectIdx > resetIdx);

  const probesBetween = calls
      .slice(resetIdx + 1, selectIdx)
      .filter(c => c.url.endsWith('/api/auto') && c.method === 'GET');
  assert.equal(probesBetween.length, 2, 'must probe past live HOLD until IDLE');
  assert.equal(phaseAtSelect, 'IDLE', 'auto/select must only fire after live phase settles to IDLE');
  assert.ok(sleepCalls >= 2, 'must wait while live phase is HOLD');

  // Fast path: when live /api/auto is already IDLE, return on the first probe.
  calls.length = 0;
  sleepCalls = 0;
  const fastFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const method = init?.method ?? 'GET';
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : null;
    calls.push({url, method, body});
    if (url.endsWith('/api/auto') && method === 'GET') {
      return jsonResponse(makeEnrichedPayload({phase: 'IDLE'}));
    }
    if (url.endsWith('/api/sim/ds') && method === 'GET') {
      return jsonResponse({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 2,
        last_sent_age_ms: 5
      });
    }
    if (url.endsWith('/api/sim/reset_pose') && method === 'POST') {
      return jsonResponse({ok: true, reset_nonce: 12, sequence: 13, port: 40000, pose: body});
    }
    if (url.endsWith('/api/auto/select') && method === 'POST') {
      return jsonResponse({
        ok: true,
        requested_index: (body as {routine_index: number}).routine_index,
        request_id: 5,
        seed_pose: (body as {seed_pose: boolean}).seed_pose,
        disabled_gate: makeGate()
      });
    }
    return jsonResponse({}, 404);
  };
  const fastStore = new AutoOverlayStore(
      'http://127.0.0.1:5800', fastFetch, 500, async () => { sleepCalls++; });
  await fastStore.refresh();
  calls.length = 0;
  sleepCalls = 0;
  assert.equal(await fastStore.stageAtStartPose(routine, 'Blue'), true);
  const fastResetIdx = calls.findIndex(c => c.url.endsWith('/api/sim/reset_pose'));
  const fastSelectIdx = calls.findIndex(c => c.url.endsWith('/api/auto/select'));
  const fastProbes = calls
      .slice(fastResetIdx + 1, fastSelectIdx)
      .filter(c => c.url.endsWith('/api/auto') && c.method === 'GET');
  assert.equal(fastProbes.length, 1, 'already-IDLE fast path must return on the first probe');
});

test('AutoOverlayStore handles 409 enabled refusal and selectAndMaybeStage gating cleanly', async () => {
  const calls: string[] = [];
  let resetStatus = 409;

  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    calls.push(`${init?.method ?? 'GET'} ${new URL(url).pathname}`);
    if (url.endsWith('/api/auto')) {
      return jsonResponse(makeEnrichedPayload({phase: 'IDLE'}));
    }
    if (url.endsWith('/api/sim/ds')) {
      return jsonResponse({
        simulation: true,
        sim_ds_enabled: true,
        port_ready: true,
        reset_pose_available: true,
        last_sequence: 1,
        last_sent_age_ms: 0
      });
    }
    if (url.endsWith('/api/sim/reset_pose')) {
      if (resetStatus === 200) {
        return jsonResponse({
          ok: true,
          reset_nonce: 9,
          sequence: 10,
          port: 40000,
          pose: JSON.parse(String(init?.body))
        });
      }
      return jsonResponse({ok: false, error: 'Robot is enabled'}, resetStatus);
    }
    if (url.endsWith('/api/auto/select')) {
      const body = JSON.parse(String(init?.body)) as {routine_index: number; seed_pose: boolean};
      return jsonResponse({
        ok: true,
        requested_index: body.routine_index,
        request_id: 5,
        seed_pose: body.seed_pose,
        disabled_gate: makeGate()
      });
    }
    return jsonResponse({}, 404);
  };

  const store = new AutoOverlayStore('http://127.0.0.1:5800', fakeFetch, 500, async () => {});
  await store.refresh();

  // 409 from reset_pose does NOT call /api/auto/select and surfaces clear error.
  const routine = store.getSnapshot().data!.routines[0];
  const staged = await store.stageAtStartPose(routine, 'Blue');
  assert.equal(staged, false);
  assert.match(store.getSnapshot().feedbackError, /Robot is enabled/);
  assert.ok(!calls.includes('POST /api/auto/select'));

  // With autoStage = false, selectAndMaybeStage calls selectRoutine without reset_pose.
  calls.length = 0;
  resetStatus = 200;
  const selected = await store.selectAndMaybeStage(1, {
    autoStage: false,
    canStageNow: true,
    alliance: 'Blue'
  });
  assert.equal(selected, true);
  assert.ok(calls.includes('POST /api/auto/select'));
  assert.ok(!calls.includes('POST /api/sim/reset_pose'));

  // With autoStage = true on a routine WITH start_pose: stages + seeds atomically.
  calls.length = 0;
  const autoStaged = await store.selectAndMaybeStage(0, {
    autoStage: true,
    canStageNow: true,
    alliance: 'Blue'
  });
  assert.equal(autoStaged, true);
  assert.ok(calls.includes('POST /api/sim/reset_pose'));
  assert.ok(calls.includes('POST /api/auto/select'));

  // With autoStage = true on a routine WITHOUT start_pose: selects without reset_pose.
  calls.length = 0;
  const noStartSelected = await store.selectAndMaybeStage(1, {
    autoStage: true,
    canStageNow: true,
    alliance: 'Blue'
  });
  assert.equal(noStartSelected, true);
  assert.ok(!calls.includes('POST /api/sim/reset_pose'));
  assert.ok(calls.includes('POST /api/auto/select'));
});

// REQ-DEV-05, REQ-SAFE-49: in --sim during a paused mid-run (DRIVE/ACTION) or
// HOLD, stageAtStartPose polls past all held phases (!autoRunHoldsSelection)
// until IDLE before calling POST /api/auto/select, and selectAndMaybeStage
// routes auto-stage switches through stageAtStartPose while refusing unlocked
// plain selects when autoStage is off or on real hardware.
test('AutoOverlayStore stageAtStartPose polls past paused DRIVE/ACTION to IDLE and selectAndMaybeStage unlocks sim auto-stage during held runs', async () => {
  const calls: Array<{url: string; method: string; body: unknown}> = [];
  let livePhase = 'DRIVE';
  let postResetProbes = 0;
  let phaseAtSelect = '';
  let resetPoseAvailable = true;

  const twoRoutinesPayload = () => makeEnrichedPayload({
    phase: livePhase,
    routines: [
      makeEnrichedPayload().routines[0],
      {
        index: 1,
        name: 'left_score',
        start_pose: {x_m: 1.5, y_m: 6.0, yaw_rad: 0.5},
        start_pose_tolerance_m: 0.5,
        start_heading_tolerance_rad: 0.35,
        estimated_duration_s: 5.0,
        steps: [],
        waypoints: [],
        trajectory: []
      },
      {
        index: 2,
        name: 'do_nothing',
        start_pose: null,
        start_pose_tolerance_m: 0.5,
        start_heading_tolerance_rad: 0.35,
        estimated_duration_s: 0.0,
        steps: [],
        waypoints: [],
        trajectory: []
      }
    ]
  });

  const fakeFetch = async (url: string, init?: RequestInit): Promise<Response> => {
    const method = init?.method ?? 'GET';
    const body = typeof init?.body === 'string' ? JSON.parse(init.body) : null;
    calls.push({url, method, body});

    if (url.endsWith('/api/auto') && method === 'GET') {
      if (calls.some(c => c.url.endsWith('/api/sim/reset_pose'))) {
        postResetProbes++;
        // First probe still in paused DRIVE, second in ACTION, third settles to IDLE.
        if (postResetProbes === 1) livePhase = 'DRIVE';
        else if (postResetProbes === 2) livePhase = 'ACTION';
        else livePhase = 'IDLE';
      }
      return jsonResponse(twoRoutinesPayload());
    }
    if (url.endsWith('/api/sim/ds') && method === 'GET') {
      return jsonResponse({
        simulation: resetPoseAvailable,
        sim_ds_enabled: resetPoseAvailable,
        port_ready: resetPoseAvailable,
        reset_pose_available: resetPoseAvailable,
        last_sequence: 1,
        last_sent_age_ms: 5
      });
    }
    if (url.endsWith('/api/sim/reset_pose') && method === 'POST') {
      return jsonResponse({
        ok: true,
        reset_nonce: 21,
        sequence: 22,
        port: 40000,
        pose: body
      });
    }
    if (url.endsWith('/api/auto/select') && method === 'POST') {
      phaseAtSelect = livePhase;
      const req = body as {routine_index: number; seed_pose: boolean};
      return jsonResponse({
        ok: true,
        requested_index: req.routine_index,
        request_id: 9,
        seed_pose: req.seed_pose,
        disabled_gate: makeGate()
      });
    }
    return jsonResponse({}, 404);
  };

  let sleepCalls = 0;
  const store = new AutoOverlayStore(
      'http://127.0.0.1:5800', fakeFetch, 500, async () => { sleepCalls++; });
  await store.refresh();
  assert.equal(store.getSnapshot().data?.phase, 'DRIVE');

  // 1. With autoStage = false during paused DRIVE: refuses without POSTing.
  calls.length = 0;
  assert.equal(
      await store.selectAndMaybeStage(1, {autoStage: false, canStageNow: true, alliance: 'Blue'}),
      false);
  assert.equal(calls.length, 0);
  assert.match(store.getSnapshot().feedbackError, /Last run still held/);

  // 2. With autoStage = true for routine without start_pose during paused DRIVE: refuses cleanly.
  calls.length = 0;
  assert.equal(
      await store.selectAndMaybeStage(2, {autoStage: true, canStageNow: true, alliance: 'Blue'}),
      false);
  assert.equal(calls.length, 0);
  assert.match(store.getSnapshot().feedbackError, /has no start pose/);

  // 3. With autoStage = true for routine WITH start_pose during paused DRIVE:
  //    calls reset_pose for new routine, polls past DRIVE -> ACTION -> IDLE, then selects & seeds.
  calls.length = 0;
  sleepCalls = 0;
  postResetProbes = 0;
  const ok = await store.selectAndMaybeStage(1, {
    autoStage: true,
    canStageNow: true,
    alliance: 'Blue'
  });
  assert.equal(ok, true);
  const resetIdx = calls.findIndex(c => c.url.endsWith('/api/sim/reset_pose'));
  const selectIdx = calls.findIndex(c => c.url.endsWith('/api/auto/select'));
  assert.ok(resetIdx >= 0 && selectIdx > resetIdx);
  assert.deepEqual(calls[resetIdx].body, {x_m: 1.5, y_m: 6.0, yaw_rad: 0.5});
  assert.deepEqual(calls[selectIdx].body, {routine_index: 1, seed_pose: true});
  const probesBetween = calls
      .slice(resetIdx + 1, selectIdx)
      .filter(c => c.url.endsWith('/api/auto') && c.method === 'GET');
  assert.equal(probesBetween.length, 3, 'must poll past DRIVE and ACTION until IDLE');
  assert.equal(phaseAtSelect, 'IDLE');
  assert.ok(sleepCalls >= 3);

  // 4. On real robot (resetPoseAvailable = false) during HOLD: refuses even with autoStage = true.
  resetPoseAvailable = false;
  livePhase = 'HOLD';
  calls.length = 0;
  await store.refresh();
  assert.equal(store.getSnapshot().resetPoseAvailable, false);
  assert.equal(store.getSnapshot().data?.phase, 'HOLD');
  calls.length = 0;
  assert.equal(
      await store.selectAndMaybeStage(1, {autoStage: true, canStageNow: true, alliance: 'Blue'}),
      false);
  assert.equal(calls.length, 0);
  assert.match(store.getSnapshot().feedbackError, /Last run still held/);
});

test('getAutoOverlayStore shares one reactive store instance per bridge URL across panels', () => {
  resetAutoOverlayStoresForTest();
  try {
    const a = getAutoOverlayStore('http://127.0.0.1:5804');
    const b = getAutoOverlayStore('http://127.0.0.1:5804');
    const c = getAutoOverlayStore('http://127.0.0.1:5805');
    assert.strictEqual(a, b);
    assert.notStrictEqual(a, c);

    let hitsA = 0;
    let hitsB = 0;
    const unsubA = a.subscribe(() => { hitsA++; });
    const unsubB = b.subscribe(() => { hitsB++; });
    a.setSnapshotForTest({available: true, selectedIndex: 1});
    assert.equal(hitsA, 1);
    assert.equal(hitsB, 1);
    assert.equal(b.getSnapshot().selectedIndex, 1);
    unsubA();
    unsubB();
  } finally {
    resetAutoOverlayStoresForTest();
  }
});
