// Unit tests for shape-based `/world/state` and `/ego_pose3d/state` decoding,
// fail-closed non-finite rejection, and 6-DoF `resolveViewportPoses` priority
// across live and `.tlog`-style recorded snapshots.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import type {Snapshot} from '../src/core';
import {resolveViewportPoses} from '../src/data/sim_scene';
import type {ChannelInfo} from '../src/data/types';
import {
  discoverEgoPose3dOwner,
  discoverWorldStateOwner,
  readEgoPose3d,
  readWorldState,
  WORLD_DEPTH_SOURCE,
  WORLD_OBJECT_CLASS,
  WORLD_TRACKING_STATE
} from '../src/data/world_state';

function makeSnapshot(
    channels: Record<string, number>,
    exact: Record<string, string> = {}): Snapshot {
  return {
    stream_id: '1',
    sequence_id: '42',
    timestamp_ns: '5000000000',
    dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels,
    exact,
    units: {},
    labels: {}
  };
}

function makeDictionary(names: string[]): ChannelInfo[] {
  return names.map(name => ({name, unit: '', labels: []}));
}

// REQ-DEV-56
test('discoverWorldStateOwner prefers world, falls back to sorted owner, and rejects incomplete shapes', () => {
  assert.equal(discoverWorldStateOwner(null, []), null);
  assert.equal(
      discoverWorldStateOwner(
          makeSnapshot({'world/state/object_count': 1}),
          []),
      null);

  const twoOwnersDict = makeDictionary([
    'z_tracker/state/object_count',
    'z_tracker/state/objects/0/track_id',
    'z_tracker/state/objects/0/object_class',
    'world/state/object_count',
    'world/state/objects/0/track_id',
    'world/state/objects/0/object_class',
    'alpha_tracker/state/object_count',
    'alpha_tracker/state/objects/0/track_id',
    'alpha_tracker/state/objects/0/object_class'
  ]);
  assert.equal(discoverWorldStateOwner(null, twoOwnersDict), 'world');

  const remappedDict = makeDictionary([
    'zeta_world/state/object_count',
    'zeta_world/state/objects/0/track_id',
    'zeta_world/state/objects/0/object_class',
    'beta_world/state/object_count',
    'beta_world/state/objects/0/track_id',
    'beta_world/state/objects/0/object_class'
  ]);
  assert.equal(discoverWorldStateOwner(null, remappedDict), 'beta_world');
});

// REQ-DEV-56
test('discoverEgoPose3dOwner prefers matching poseTopic owner, then ego_pose3d, ignoring 2D pose_topic', () => {
  const dict = makeDictionary([
    'pose_estimator/state/pose/x_m',
    'pose_estimator/state/pose/y_m',
    'pose_estimator/state/pose/yaw_rad',
    'pose_estimator/state/valid',
    'custom_pose3d/state/attitude_valid',
    'custom_pose3d/state/altitude_valid',
    'custom_pose3d/state/roll_rad',
    'custom_pose3d/state/pitch_rad',
    'ego_pose3d/state/attitude_valid',
    'ego_pose3d/state/altitude_valid',
    'ego_pose3d/state/roll_rad',
    'ego_pose3d/state/pitch_rad'
  ]);

  assert.equal(
      discoverEgoPose3dOwner(null, dict, '/custom_pose3d/state'),
      'custom_pose3d');
  // 2D SE(2) pose_topic does not match 6-DoF shape, so ego_pose3d is preferred.
  assert.equal(
      discoverEgoPose3dOwner(null, dict, '/pose_estimator/state'),
      'ego_pose3d');
  assert.equal(discoverEgoPose3dOwner(null, dict), 'ego_pose3d');
});

// REQ-DEV-56, REQ-SAFE-35
test('readWorldState decodes all WorldObjectEntry fields and discards non-finite or invalid entries fail-closed', () => {
  const snap = makeSnapshot(
      {
        'world/state/valid': 1,
        'world/state/pose_valid': 1,
        'world/state/sample_time_ns': 5000000000,
        'world/state/object_count': 4,

        // Entry 0: Confirmed GamePiece with velocity & MonocularDepth
        'world/state/objects/0/track_id': 12,
        'world/state/objects/0/class_id': 7,
        'world/state/objects/0/object_class': WORLD_OBJECT_CLASS.GamePiece,
        'world/state/objects/0/tracking_state': WORLD_TRACKING_STATE.Confirmed,
        'world/state/objects/0/depth_source': WORLD_DEPTH_SOURCE.MonocularDepth,
        'world/state/objects/0/x_m': 3.25,
        'world/state/objects/0/y_m': 1.5,
        'world/state/objects/0/z_m': 0.08,
        'world/state/objects/0/vx_mps': 1.2,
        'world/state/objects/0/vy_mps': -0.4,
        'world/state/objects/0/vz_mps': 0.0,
        'world/state/objects/0/yaw_rad': 0.1,
        'world/state/objects/0/radius_m': 0.075,
        'world/state/objects/0/confidence_frac': 0.92,
        'world/state/objects/0/last_seen_ns': 4990000000,
        'world/state/objects/0/source_mask': 3,

        // Entry 1: Non-finite x_m -> discarded fail-closed
        'world/state/objects/1/track_id': 13,
        'world/state/objects/1/object_class': WORLD_OBJECT_CLASS.RobotRed,
        'world/state/objects/1/tracking_state': WORLD_TRACKING_STATE.Confirmed,
        'world/state/objects/1/x_m': Number.NaN,
        'world/state/objects/1/y_m': 2.0,
        'world/state/objects/1/z_m': 0.25,

        // Entry 2: Non-finite velocity -> discarded fail-closed
        'world/state/objects/2/track_id': 14,
        'world/state/objects/2/object_class': WORLD_OBJECT_CLASS.RobotBlue,
        'world/state/objects/2/tracking_state': WORLD_TRACKING_STATE.Coasted,
        'world/state/objects/2/x_m': 4.0,
        'world/state/objects/2/y_m': 2.5,
        'world/state/objects/2/z_m': 0.25,
        'world/state/objects/2/vx_mps': Number.POSITIVE_INFINITY,

        // Entry 3: Valid FieldObjective
        'world/state/objects/3/track_id': 15,
        'world/state/objects/3/class_id': 2,
        'world/state/objects/3/object_class': WORLD_OBJECT_CLASS.FieldObjective,
        'world/state/objects/3/tracking_state': WORLD_TRACKING_STATE.Tentative,
        'world/state/objects/3/depth_source': WORLD_DEPTH_SOURCE.MultiCameraTriangulation,
        'world/state/objects/3/x_m': 8.1,
        'world/state/objects/3/y_m': 4.0,
        'world/state/objects/3/z_m': 1.4,
        'world/state/objects/3/vx_mps': 0.0,
        'world/state/objects/3/vy_mps': 0.0,
        'world/state/objects/3/vz_mps': 0.0,
        'world/state/objects/3/yaw_rad': 1.57,
        'world/state/objects/3/radius_m': 0.35,
        'world/state/objects/3/confidence_frac': 0.78,
        'world/state/objects/3/last_seen_ns': 4980000000,
        'world/state/objects/3/source_mask': 5
      },
      {
        'world/state/sample_time_ns': '5000000000123',
        'world/state/objects/0/last_seen_ns': '4990000000111',
        'world/state/objects/3/last_seen_ns': '4980000000222'
      });

  const view = readWorldState(snap);
  assert.equal(view.available, true);
  assert.equal(view.owner, 'world');
  assert.equal(view.valid, true);
  assert.equal(view.pose_valid, true);
  assert.equal(view.sample_time_ns, '5000000000123');
  assert.equal(view.object_count, 4);
  assert.equal(view.objects.length, 2);

  assert.deepEqual(view.objects[0], {
    track_id: 12,
    class_id: 7,
    object_class: WORLD_OBJECT_CLASS.GamePiece,
    tracking_state: WORLD_TRACKING_STATE.Confirmed,
    depth_source: WORLD_DEPTH_SOURCE.MonocularDepth,
    x_m: 3.25,
    y_m: 1.5,
    z_m: 0.08,
    vx_mps: 1.2,
    vy_mps: -0.4,
    vz_mps: 0.0,
    yaw_rad: 0.1,
    radius_m: 0.075,
    confidence_frac: 0.92,
    last_seen_ns: '4990000000111',
    source_mask: 3
  });
  assert.equal(view.objects[1].track_id, 15);
  assert.equal(view.objects[1].object_class, WORLD_OBJECT_CLASS.FieldObjective);
  assert.equal(view.objects[1].last_seen_ns, '4980000000222');
});

// REQ-DEV-56
test('readEgoPose3d rejects absent, invalid, and non-finite Pose3d samples fail-closed', () => {
  assert.equal(readEgoPose3d(null), null);

  const valid = readEgoPose3d(makeSnapshot({
    'ego_pose3d/state/valid': 1,
    'ego_pose3d/state/attitude_valid': 1,
    'ego_pose3d/state/altitude_valid': 1,
    'ego_pose3d/state/x_m': 2.5,
    'ego_pose3d/state/y_m': 3.1,
    'ego_pose3d/state/z_m': 0.22,
    'ego_pose3d/state/roll_rad': 0.14,
    'ego_pose3d/state/pitch_rad': -0.09,
    'ego_pose3d/state/yaw_rad': 1.1
  }));
  assert.deepEqual(valid, {
    owner: 'ego_pose3d',
    valid: true,
    x_m: 2.5,
    y_m: 3.1,
    z_m: 0.22,
    roll_rad: 0.14,
    pitch_rad: -0.09,
    yaw_rad: 1.1,
    attitude_valid: true,
    altitude_valid: true
  });

  assert.equal(
      readEgoPose3d(makeSnapshot({
        'ego_pose3d/state/valid': 0,
        'ego_pose3d/state/attitude_valid': 0,
        'ego_pose3d/state/altitude_valid': 0,
        'ego_pose3d/state/x_m': 2.5,
        'ego_pose3d/state/y_m': 3.1,
        'ego_pose3d/state/z_m': 0,
        'ego_pose3d/state/roll_rad': 0,
        'ego_pose3d/state/pitch_rad': 0,
        'ego_pose3d/state/yaw_rad': 1.1
      })),
      null);

  assert.equal(
      readEgoPose3d(makeSnapshot({
        'ego_pose3d/state/valid': 1,
        'ego_pose3d/state/attitude_valid': 1,
        'ego_pose3d/state/altitude_valid': 0,
        'ego_pose3d/state/x_m': 2.5,
        'ego_pose3d/state/y_m': 3.1,
        'ego_pose3d/state/z_m': 0,
        'ego_pose3d/state/roll_rad': Number.NaN,
        'ego_pose3d/state/pitch_rad': -0.09,
        'ego_pose3d/state/yaw_rad': 1.1
      })),
      null);
});

// REQ-DEV-56
test('resolveViewportPoses prioritizes /sim/state/chassis, then 6-DoF Pose3d ahead of 2D validChassis or null chassis', () => {
  const egoOnlySnap = makeSnapshot({
    'ego_pose3d/state/valid': 1,
    'ego_pose3d/state/attitude_valid': 1,
    'ego_pose3d/state/altitude_valid': 1,
    'ego_pose3d/state/x_m': 4.0,
    'ego_pose3d/state/y_m': 2.5,
    'ego_pose3d/state/z_m': 0.19,
    'ego_pose3d/state/roll_rad': 0.18,
    'ego_pose3d/state/pitch_rad': -0.11,
    'ego_pose3d/state/yaw_rad': 0.75,
    'pose_estimator/state/pose/x_m': 4.0,
    'pose_estimator/state/pose/y_m': 2.5,
    'pose_estimator/state/pose/yaw_rad': 0.75,
    'pose_estimator/state/valid': 1
  });

  // 1. Even with 2D chassisReading and poseTopic=/pose_estimator/state, 6-DoF tilt wins.
  const flatChassis = {
    pose: {x: 4.0, y: 2.5, z: 0, roll: 0, pitch: 0, yaw: 0.75},
    stale: false
  };
  const with2dTopic = resolveViewportPoses(
      flatChassis, egoOnlySnap, [], '/pose_estimator/state', false, false);
  assert.ok(with2dTopic.primary);
  assert.equal(with2dTopic.primary.pose.z, 0.19);
  assert.equal(with2dTopic.primary.pose.roll, 0.18);
  assert.equal(with2dTopic.primary.pose.pitch, -0.11);
  assert.equal(with2dTopic.ghost, null);

  // 2. Even when chassisReading is null (e.g. unconfigured pose_topic in .tlog), Pose3d renders.
  const withoutChassis = resolveViewportPoses(null, egoOnlySnap, [], undefined, false, false);
  assert.ok(withoutChassis.primary);
  assert.equal(withoutChassis.primary.pose.roll, 0.18);
  assert.equal(withoutChassis.primary.pose.pitch, -0.11);
  assert.equal(withoutChassis.primary.pose.z, 0.19);

  // 3. When 6-DoF /sim/state/chassis is present alongside /ego_pose3d/state, sim truth still wins.
  const simAndEgoSnap = makeSnapshot({
    ...egoOnlySnap.channels,
    'sim/state/chassis/x_m': 4.3,
    'sim/state/chassis/y_m': 2.9,
    'sim/state/chassis/z_m': 0.05,
    'sim/state/chassis/roll_rad': 0.02,
    'sim/state/chassis/pitch_rad': -0.03,
    'sim/state/chassis/yaw_rad': 0.8
  });
  const simWins = resolveViewportPoses(
      flatChassis, simAndEgoSnap, [], '/pose_estimator/state', false, false);
  assert.equal(simWins.primary?.source, 'truth');
  assert.equal(simWins.primary?.pose.x, 4.3);
  assert.equal(simWins.ghost?.kind, 'estimate');
  assert.ok(simWins.delta && Math.abs(simWins.delta.position_m - 0.5) < 1e-6);

  // 4. Distinct 2D estimator ghost is preserved when Pose3d differs from estimator.
  const divergedSnap = makeSnapshot({
    ...egoOnlySnap.channels,
    'pose_estimator/state/pose/x_m': 4.3,
    'pose_estimator/state/pose/y_m': 2.9
  });
  const withGhost = resolveViewportPoses(
      flatChassis, divergedSnap, [], '/pose_estimator/state', false, false);
  assert.equal(withGhost.primary?.pose.roll, 0.18);
  assert.equal(withGhost.ghost?.kind, 'estimate');
  assert.ok(withGhost.delta && Math.abs(withGhost.delta.position_m - 0.5) < 1e-6);
});
