import assert from 'node:assert/strict';
import {test} from 'node:test';

import type {Pose, Snapshot} from '../src/core';
import {
  composePose3d,
  createPoseOverlay,
  discoverArbitraryPoses,
  MAX_POSE_OVERLAYS,
  nextPoseOverlayColor,
  parsePoseOverlays,
  POSE_OVERLAY_PALETTE,
  readArbitraryPose,
  readArbitraryPoseTrail,
  type DiscoveredPose,
  type PoseOverlayConfig
} from '../src/data/arbitrary_poses';
import type {ChannelInfo, Series} from '../src/data/types';

const EPS = 1e-9;
const HALF_PI_RAD = Math.PI / 2;
const QUARTER_PI_RAD = Math.PI / 4;

const ch = (name: string): ChannelInfo => ({name, unit: '', labels: []});

function makeSnapshot(channels: Record<string, number>): Snapshot {
  return {
    stream_id: '1',
    sequence_id: '1',
    timestamp_ns: '1000000000',
    dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels,
    units: {},
    labels: {}
  };
}

function assertPoseClose(actual: Pose|null, expected: Pose, eps = EPS): void {
  assert.ok(actual !== null, 'expected finite composed pose');
  assert.ok(Math.abs(actual.x - expected.x) <= eps, `x: ${actual.x} vs ${expected.x}`);
  assert.ok(Math.abs(actual.y - expected.y) <= eps, `y: ${actual.y} vs ${expected.y}`);
  assert.ok(Math.abs(actual.z - expected.z) <= eps, `z: ${actual.z} vs ${expected.z}`);
  assert.ok(
      Math.abs(actual.roll - expected.roll) <= eps,
      `roll: ${actual.roll} vs ${expected.roll}`);
  assert.ok(
      Math.abs(actual.pitch - expected.pitch) <= eps,
      `pitch: ${actual.pitch} vs ${expected.pitch}`);
  assert.ok(
      Math.abs(actual.yaw - expected.yaw) <= eps,
      `yaw: ${actual.yaw} vs ${expected.yaw}`);
}

// Helper: rotate a 3D vector by intrinsic Z-Y'-X'' Euler angles to verify
// rotation matrix equivalence independently of Euler angle branch cuts.
function rotateVecZYX(
    pose: Pose,
    v: readonly [number, number, number]): [number, number, number] {
  const cr = Math.cos(pose.roll);
  const sr = Math.sin(pose.roll);
  const cp = Math.cos(pose.pitch);
  const sp = Math.sin(pose.pitch);
  const cy = Math.cos(pose.yaw);
  const sy = Math.sin(pose.yaw);
  // Rx(roll) * v
  const x1 = v[0];
  const y1 = cr * v[1] - sr * v[2];
  const z1 = sr * v[1] + cr * v[2];
  // Ry(pitch) * v1
  const x2 = cp * x1 + sp * z1;
  const y2 = y1;
  const z2 = -sp * x1 + cp * z1;
  // Rz(yaw) * v2
  return [cy * x2 - sy * y2, sy * x2 + cy * y2, z2];
}

test('discoverArbitraryPoses finds flat/nested Pose2d, Pose3d, indexed arrays, and root poses deterministically', () => {
  const dictionary: ChannelInfo[] = [
    // Nested Pose2d with parent valid channel (PoseEstimate / PoseObservation shape).
    ch('pose_estimator/state/pose/x_m'),
    ch('pose_estimator/state/pose/y_m'),
    ch('pose_estimator/state/pose/yaw_rad'),
    ch('pose_estimator/state/valid'),

    // Flat geometry::Pose3d with direct valid channel.
    ch('arm/target/x_m'),
    ch('arm/target/y_m'),
    ch('arm/target/z_m'),
    ch('arm/target/roll_rad'),
    ch('arm/target/pitch_rad'),
    ch('arm/target/yaw_rad'),
    ch('arm/target/valid'),

    // Flat world::Pose3d (has extra twist/validity channels).
    ch('ego_pose3d/state/x_m'),
    ch('ego_pose3d/state/y_m'),
    ch('ego_pose3d/state/z_m'),
    ch('ego_pose3d/state/roll_rad'),
    ch('ego_pose3d/state/pitch_rad'),
    ch('ego_pose3d/state/yaw_rad'),
    ch('ego_pose3d/state/vx_mps'),
    ch('ego_pose3d/state/valid'),

    // Direct valid takes precedence over parent valid on .../pose.
    ch('planner/goal/pose/x_m'),
    ch('planner/goal/pose/y_m'),
    ch('planner/goal/pose/yaw_rad'),
    ch('planner/goal/pose/valid'),
    ch('planner/goal/valid'),

    // Indexed array pose with z_m but no roll/pitch -> pose2d with z populated.
    ch('world/state/objects/0/x_m'),
    ch('world/state/objects/0/y_m'),
    ch('world/state/objects/0/z_m'),
    ch('world/state/objects/0/yaw_rad'),

    // Indexed array full 3D pose.
    ch('targets/state/poses/1/x_m'),
    ch('targets/state/poses/1/y_m'),
    ch('targets/state/poses/1/z_m'),
    ch('targets/state/poses/1/roll_rad'),
    ch('targets/state/poses/1/pitch_rad'),
    ch('targets/state/poses/1/yaw_rad'),

    // Flat Pose2d without valid channel.
    ch('drive/setpoint/x_m'),
    ch('drive/setpoint/y_m'),
    ch('drive/setpoint/yaw_rad'),

    // Root-level Pose2d.
    ch('x_m'),
    ch('y_m'),
    ch('yaw_rad'),
    ch('valid'),

    // Duplicate entry should not duplicate output.
    ch('drive/setpoint/x_m'),

    // Partial / non-pose channels that must be ignored.
    ch('incomplete/only_xy/x_m'),
    ch('incomplete/only_xy/y_m'),
    ch('incomplete/no_y/x_m'),
    ch('incomplete/no_y/yaw_rad'),
    ch('trap/max_m'),
    ch('trap/y_m'),
    ch('trap/yaw_rad'),
    ch('/x_m'),
    ch('/y_m'),
    ch('/yaw_rad')
  ];

  const discovered = discoverArbitraryPoses(dictionary);
  assert.deepEqual(
      discovered.map(p => p.id),
      [
        '/',
        'arm/target',
        'drive/setpoint',
        'ego_pose3d/state',
        'planner/goal/pose',
        'pose_estimator/state/pose',
        'targets/state/poses/1',
        'world/state/objects/0'
      ]);

  const byId = new Map(discovered.map(p => [p.id, p]));

  assert.deepEqual(byId.get('/'), {
    id: '/',
    label: '/',
    kind: 'pose2d',
    x: 'x_m',
    y: 'y_m',
    z: null,
    roll: null,
    pitch: null,
    yaw: 'yaw_rad',
    valid: 'valid'
  });

  assert.deepEqual(byId.get('arm/target'), {
    id: 'arm/target',
    label: 'arm/target',
    kind: 'pose3d',
    x: 'arm/target/x_m',
    y: 'arm/target/y_m',
    z: 'arm/target/z_m',
    roll: 'arm/target/roll_rad',
    pitch: 'arm/target/pitch_rad',
    yaw: 'arm/target/yaw_rad',
    valid: 'arm/target/valid'
  });

  assert.equal(byId.get('ego_pose3d/state')?.kind, 'pose3d');
  assert.equal(byId.get('ego_pose3d/state')?.valid, 'ego_pose3d/state/valid');

  assert.equal(byId.get('pose_estimator/state/pose')?.kind, 'pose2d');
  assert.equal(
      byId.get('pose_estimator/state/pose')?.valid,
      'pose_estimator/state/valid');

  assert.equal(
      byId.get('planner/goal/pose')?.valid,
      'planner/goal/pose/valid');

  assert.deepEqual(byId.get('world/state/objects/0'), {
    id: 'world/state/objects/0',
    label: 'world/state/objects/0',
    kind: 'pose2d',
    x: 'world/state/objects/0/x_m',
    y: 'world/state/objects/0/y_m',
    z: 'world/state/objects/0/z_m',
    roll: null,
    pitch: null,
    yaw: 'world/state/objects/0/yaw_rad',
    valid: null
  });

  assert.equal(byId.get('targets/state/poses/1')?.kind, 'pose3d');
  assert.equal(byId.get('drive/setpoint')?.valid, null);
});

test('discoverArbitraryPoses requires z_m, roll_rad, and pitch_rad for pose3d classification', () => {
  const dictionary: ChannelInfo[] = [
    // Has roll and z but missing pitch -> pose2d with z populated, roll/pitch null.
    ch('partial3d/x_m'),
    ch('partial3d/y_m'),
    ch('partial3d/z_m'),
    ch('partial3d/roll_rad'),
    ch('partial3d/yaw_rad')
  ];
  const [pose] = discoverArbitraryPoses(dictionary);
  assert.equal(pose.kind, 'pose2d');
  assert.equal(pose.z, 'partial3d/z_m');
  assert.equal(pose.roll, null);
  assert.equal(pose.pitch, null);
});

test('nextPoseOverlayColor and createPoseOverlay cycle palette cleanly', () => {
  const existing: PoseOverlayConfig[] = [];
  const fakePose = (id: string): DiscoveredPose => ({
    id,
    label: id,
    kind: 'pose2d',
    x: `${id}/x_m`,
    y: `${id}/y_m`,
    z: null,
    roll: null,
    pitch: null,
    yaw: `${id}/yaw_rad`,
    valid: null
  });

  for (let i = 0; i < POSE_OVERLAY_PALETTE.length; i++) {
    const overlay = createPoseOverlay(fakePose(`p${i}`), existing);
    assert.equal(overlay.color, POSE_OVERLAY_PALETTE[i]);
    assert.equal(overlay.style, 'axes');
    assert.equal(overlay.frame, 'field');
    assert.equal(overlay.trail, false);
    assert.equal(overlay.visible, true);
    existing.push(overlay);
  }
  // Once every color is used once, wraps to index 0.
  assert.equal(nextPoseOverlayColor(existing), POSE_OVERLAY_PALETTE[0]);
  // Removing one entry makes that freed color the next choice.
  const withoutThird = existing.filter((_, idx) => idx !== 2);
  assert.equal(nextPoseOverlayColor(withoutThird), POSE_OVERLAY_PALETTE[2]);
});

test('parsePoseOverlays validates strictly, deduplicates, applies defaults, and caps length', () => {
  assert.deepEqual(parsePoseOverlays(null), []);
  assert.deepEqual(parsePoseOverlays('nope'), []);
  assert.deepEqual(parsePoseOverlays({id: 'not-array'}), []);

  const parsed = parsePoseOverlays([
    null,
    42,
    [],
    {id: '', color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: true},
    {id: '   ', color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: true},
    {id: 'a'.repeat(300), color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: true},
    // Valid full entry.
    {id: 'target/state', color: '#ffbd69', style: 'ghost', frame: 'robot', trail: true, visible: false},
    // Duplicate id must be dropped (first valid wins).
    {id: 'target/state', color: '#48e1cf', style: 'marker', frame: 'field', trail: false, visible: true},
    // Minimal entry with omitted optional fields gets safe defaults.
    {id: 'arm/end_effector'},
    // Invalid hex color -> rejected.
    {id: 'bad/color1', color: 'red', style: 'axes', frame: 'field', trail: false, visible: true},
    {id: 'bad/color2', color: '#fff', style: 'axes', frame: 'field', trail: false, visible: true},
    {id: 'bad/color3', color: '#zzzzzz', style: 'axes', frame: 'field', trail: false, visible: true},
    // Invalid enum / boolean values -> rejected.
    {id: 'bad/style', color: '#48e1cf', style: 'arrow', frame: 'field', trail: false, visible: true},
    {id: 'bad/frame', color: '#48e1cf', style: 'axes', frame: 'camera', trail: false, visible: true},
    {id: 'bad/trail', color: '#48e1cf', style: 'axes', frame: 'field', trail: 'yes', visible: true},
    {id: 'bad/visible', color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: 1}
  ]);

  assert.deepEqual(parsed, [
    {
      id: 'target/state',
      color: '#ffbd69',
      style: 'ghost',
      frame: 'robot',
      trail: true,
      visible: false
    },
    {
      id: 'arm/end_effector',
      color: POSE_OVERLAY_PALETTE[0],
      style: 'axes',
      frame: 'field',
      trail: false,
      visible: true
    }
  ]);

  // Enforces MAX_POSE_OVERLAYS cap.
  const many = Array.from({length: MAX_POSE_OVERLAYS + 10}, (_, i) => ({
    id: `pose/${i}`,
    color: '#48e1cf',
    style: 'marker',
    frame: 'field',
    trail: false,
    visible: true
  }));
  const capped = parsePoseOverlays(many);
  assert.equal(capped.length, MAX_POSE_OVERLAYS);
  assert.equal(capped[0].id, 'pose/0');
  assert.equal(capped[MAX_POSE_OVERLAYS - 1].id, `pose/${MAX_POSE_OVERLAYS - 1}`);
});

test('composePose3d handles identity, pure yaw, full 3D roll/pitch/yaw, gimbal lock, and non-finite inputs', () => {
  const zero: Pose = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};
  const sample: Pose = {x: 1.5, y: -2.25, z: 0.75, roll: 0.2, pitch: -0.35, yaw: 1.1};

  // Identity on left and right.
  assertPoseClose(composePose3d(zero, sample), sample);
  assertPoseClose(composePose3d(sample, zero), sample);

  // Pure yaw rotation: parent at (2, 3, 0.5) facing +Y (yaw = +pi/2);
  // child at (1, 0, 0.25) with yaw = +pi/4 -> field (2, 4, 0.75), yaw = 3*pi/4.
  const yawParent: Pose = {x: 2, y: 3, z: 0.5, roll: 0, pitch: 0, yaw: HALF_PI_RAD};
  const yawChild: Pose = {x: 1, y: 0, z: 0.25, roll: 0, pitch: 0, yaw: QUARTER_PI_RAD};
  assertPoseClose(composePose3d(yawParent, yawChild), {
    x: 2,
    y: 4,
    z: 0.75,
    roll: 0,
    pitch: 0,
    yaw: HALF_PI_RAD + QUARTER_PI_RAD
  });

  // General 3D roll/pitch/yaw composition verified by action on basis vectors
  // and point transformation.
  const p3d: Pose = {x: 3.2, y: -1.4, z: 0.6, roll: 0.3, pitch: -0.4, yaw: 0.9};
  const c3d: Pose = {x: 0.5, y: -0.25, z: 0.8, roll: -0.5, pitch: 0.25, yaw: -0.7};
  const composed = composePose3d(p3d, c3d);
  assert.ok(composed !== null);

  // Verify translation: p_parent + R_parent * p_child.
  const rotatedChildPos = rotateVecZYX(p3d, [c3d.x, c3d.y, c3d.z]);
  assert.ok(Math.abs(composed.x - (p3d.x + rotatedChildPos[0])) <= EPS);
  assert.ok(Math.abs(composed.y - (p3d.y + rotatedChildPos[1])) <= EPS);
  assert.ok(Math.abs(composed.z - (p3d.z + rotatedChildPos[2])) <= EPS);

  // Verify orientation: R_composed * e_i == R_parent * (R_child * e_i) for all axes.
  const basis: readonly (readonly [number, number, number])[] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1]
  ];
  for (const e of basis) {
    const expected = rotateVecZYX(p3d, rotateVecZYX(c3d, e));
    const actual = rotateVecZYX(composed, e);
    assert.ok(Math.abs(actual[0] - expected[0]) <= EPS);
    assert.ok(Math.abs(actual[1] - expected[1]) <= EPS);
    assert.ok(Math.abs(actual[2] - expected[2]) <= EPS);
  }

  // Gimbal lock (+pi/2 and -pi/2 pitch): composed rotation still reproduces exact basis action.
  for (const pitchLock of [HALF_PI_RAD, -HALF_PI_RAD]) {
    const lockParent: Pose = {x: 1, y: 2, z: 3, roll: 0.2, pitch: pitchLock, yaw: 0.6};
    const lockChild: Pose = {x: 0, y: 0, z: 0, roll: 0.3, pitch: 0, yaw: 0.4};
    const locked = composePose3d(lockParent, lockChild);
    assert.ok(locked !== null);
    for (const e of basis) {
      const expected = rotateVecZYX(lockParent, rotateVecZYX(lockChild, e));
      const actual = rotateVecZYX(locked, e);
      assert.ok(Math.abs(actual[0] - expected[0]) <= EPS);
      assert.ok(Math.abs(actual[1] - expected[1]) <= EPS);
      assert.ok(Math.abs(actual[2] - expected[2]) <= EPS);
    }
  }

  // Fail-closed on non-finite inputs or overflow.
  assert.equal(composePose3d({...zero, x: Number.NaN}, zero), null);
  assert.equal(composePose3d(zero, {...zero, yaw: Number.POSITIVE_INFINITY}), null);
  assert.equal(composePose3d({...zero, pitch: Number.NEGATIVE_INFINITY}, sample), null);
  assert.equal(composePose3d({...zero, x: 1e308}, {...zero, x: 1e308}), null);
});

test('readArbitraryPose resolves field/robot frames, valid flag, and fails closed on missing or NaN channels', () => {
  const pose2d: DiscoveredPose = {
    id: 'target/state',
    label: 'target/state',
    kind: 'pose2d',
    x: 'target/state/x_m',
    y: 'target/state/y_m',
    z: null,
    roll: null,
    pitch: null,
    yaw: 'target/state/yaw_rad',
    valid: 'target/state/valid'
  };

  const pose3d: DiscoveredPose = {
    id: 'arm/end_effector',
    label: 'arm/end_effector',
    kind: 'pose3d',
    x: 'arm/end_effector/x_m',
    y: 'arm/end_effector/y_m',
    z: 'arm/end_effector/z_m',
    roll: 'arm/end_effector/roll_rad',
    pitch: 'arm/end_effector/pitch_rad',
    yaw: 'arm/end_effector/yaw_rad',
    valid: null
  };

  // Null / undefined snapshot fails closed.
  assert.equal(readArbitraryPose(null, pose2d, 'field'), null);
  assert.equal(readArbitraryPose(undefined, pose2d, 'field'), null);

  // Field frame with valid === 1.
  const snap = makeSnapshot({
    'target/state/x_m': 2.5,
    'target/state/y_m': -1.0,
    'target/state/yaw_rad': 0.5,
    'target/state/valid': 1,
    'arm/end_effector/x_m': 0.4,
    'arm/end_effector/y_m': 0.0,
    'arm/end_effector/z_m': 1.2,
    'arm/end_effector/roll_rad': 0.1,
    'arm/end_effector/pitch_rad': -0.2,
    'arm/end_effector/yaw_rad': 0.3
  });

  const resolved2d = readArbitraryPose(snap, pose2d, 'field');
  assert.deepEqual(resolved2d, {
    id: 'target/state',
    label: 'target/state',
    kind: 'pose2d',
    x: 2.5,
    y: -1.0,
    z: 0,
    roll: 0,
    pitch: 0,
    yaw: 0.5,
    valid: true,
    hasValidChannel: true
  });

  // valid === 0, NaN, or absent returns pose with valid: false so viewers can dim or hide it.
  for (const rawValid of [0, Number.NaN, undefined]) {
    const chMap: Record<string, number> = {
      'target/state/x_m': 2.5,
      'target/state/y_m': -1.0,
      'target/state/yaw_rad': 0.5
    };
    if (rawValid !== undefined) chMap['target/state/valid'] = rawValid;
    const resolvedInvalid = readArbitraryPose(makeSnapshot(chMap), pose2d, 'field');
    assert.ok(resolvedInvalid !== null);
    assert.equal(resolvedInvalid.valid, false);
    assert.equal(resolvedInvalid.hasValidChannel, true);
  }

  // Elevated pose2d (z_m present without roll/pitch): reads finite z_m, fails closed on NaN z_m.
  const elevatedPose2d: DiscoveredPose = {
    id: 'world/state/objects/0',
    label: 'world/state/objects/0',
    kind: 'pose2d',
    x: 'world/state/objects/0/x_m',
    y: 'world/state/objects/0/y_m',
    z: 'world/state/objects/0/z_m',
    roll: null,
    pitch: null,
    yaw: 'world/state/objects/0/yaw_rad',
    valid: null
  };
  const elevatedSnap = makeSnapshot({
    'world/state/objects/0/x_m': 3.0,
    'world/state/objects/0/y_m': 1.0,
    'world/state/objects/0/z_m': 0.45,
    'world/state/objects/0/yaw_rad': 0.2
  });
  const resolvedElevated = readArbitraryPose(elevatedSnap, elevatedPose2d, 'field');
  assert.ok(resolvedElevated !== null);
  assert.equal(resolvedElevated.z, 0.45);
  assert.equal(resolvedElevated.roll, 0);
  assert.equal(resolvedElevated.pitch, 0);
  assert.equal(
      readArbitraryPose(
          makeSnapshot({...elevatedSnap.channels, 'world/state/objects/0/z_m': Number.NaN}),
          elevatedPose2d,
          'field'),
      null);

  // Robot-relative frame requires finite chassisPose.
  assert.equal(readArbitraryPose(snap, pose3d, 'robot'), null);
  assert.equal(readArbitraryPose(snap, pose3d, 'robot', null), null);
  assert.equal(
      readArbitraryPose(
          snap,
          pose3d,
          'robot',
          {x: Number.NaN, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0}),
      null);

  const chassis: Pose = {x: 1.0, y: 2.0, z: 0.1, roll: 0, pitch: 0, yaw: HALF_PI_RAD};
  const resolvedRobot3d = readArbitraryPose(snap, pose3d, 'robot', chassis);
  assert.ok(resolvedRobot3d !== null);
  assert.equal(resolvedRobot3d.valid, true);
  assert.equal(resolvedRobot3d.hasValidChannel, false);
  assertPoseClose(resolvedRobot3d, {
    x: 1.0,
    y: 2.4,
    z: 1.3,
    roll: 0.1,
    pitch: -0.2,
    yaw: HALF_PI_RAD + 0.3
  });

  // Missing required channels or NaN/Infinity fail closed.
  const missingY = makeSnapshot({'target/state/x_m': 1, 'target/state/yaw_rad': 0});
  assert.equal(readArbitraryPose(missingY, pose2d, 'field'), null);

  const nanYaw = makeSnapshot({
    'target/state/x_m': 1,
    'target/state/y_m': 2,
    'target/state/yaw_rad': Number.NaN,
    'target/state/valid': 1
  });
  assert.equal(readArbitraryPose(nanYaw, pose2d, 'field'), null);

  const missingPitch = makeSnapshot({
    'arm/end_effector/x_m': 1,
    'arm/end_effector/y_m': 2,
    'arm/end_effector/z_m': 3,
    'arm/end_effector/roll_rad': 0,
    'arm/end_effector/yaw_rad': 0
  });
  assert.equal(readArbitraryPose(missingPitch, pose3d, 'field'), null);
});

test('readArbitraryPoseTrail filters non-finite and invalid points and preserves nanosecond timestamps', () => {
  const pose3d: DiscoveredPose = {
    id: 'arm/target',
    label: 'arm/target',
    kind: 'pose3d',
    x: 'arm/target/x_m',
    y: 'arm/target/y_m',
    z: 'arm/target/z_m',
    roll: 'arm/target/roll_rad',
    pitch: 'arm/target/pitch_rad',
    yaw: 'arm/target/yaw_rad',
    valid: 'arm/target/valid'
  };

  const series: Series = {
    t0_ns: '1000000000000',
    times: new Float64Array([0, 0.25, 0.5, 0.75, 1.0, 1.25, Number.NaN]),
    values: {
      'arm/target/x_m': new Float64Array([1.0, Number.NaN, 2.0, 3.0, 4.0, 4.5, 5.0]),
      'arm/target/y_m': new Float64Array([0.5, 1.0, 1.5, Number.POSITIVE_INFINITY, 2.5, 2.75, 3.0]),
      'arm/target/z_m': new Float64Array([0.2, 0.3, 0.4, 0.5, 0.6, Number.NaN, 0.7]),
      'arm/target/valid': new Float64Array([1, 1, 0, 1, 1, 1, 1])
    }
  };

  assert.deepEqual(readArbitraryPoseTrail(series, pose3d), [
    {x: 1.0, y: 0.5, z: 0.2, tNs: '1000000000000'},
    {x: 4.0, y: 2.5, z: 0.6, tNs: '1001000000000'}
  ]);

  // Works when the caller only fetched x/y (e.g. 2D field panel): z defaults to 0.
  const series2dOnly: Series = {
    t0_ns: '5000000000',
    times: new Float64Array([0.1, 0.2]),
    values: {
      'arm/target/x_m': new Float64Array([1.5, 2.5]),
      'arm/target/y_m': new Float64Array([-0.5, -1.5])
    }
  };
  assert.deepEqual(readArbitraryPoseTrail(series2dOnly, pose3d), [
    {x: 1.5, y: -0.5, z: 0, tNs: '5100000000'},
    {x: 2.5, y: -1.5, z: 0, tNs: '5200000000'}
  ]);

  // Malformed t0_ns or missing columns fail closed to empty trail.
  assert.deepEqual(
      readArbitraryPoseTrail({...series2dOnly, t0_ns: 'not-a-bigint'}, pose3d),
      []);
  assert.deepEqual(
      readArbitraryPoseTrail({t0_ns: '0', times: new Float64Array([0]), values: {}}, pose3d),
      []);
});
