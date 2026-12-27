import assert from 'node:assert/strict';
import test from 'node:test';

import * as THREE from 'three';

import {PieceShape, type PiecesSnapshot} from '../src/data/pieces';
import {
  WORLD_DEPTH_SOURCE,
  WORLD_OBJECT_CLASS,
  WORLD_TRACKING_STATE,
  type WorldObjectEntry,
  type WorldStateView
} from '../src/data/world_state';
import {PIECE_HALO_RADIUS_SCALE, WorldObjectsPool} from '../src/panels/pose3d/world_objects';

const TUBE = {shape: PieceShape.Tube, radius_m: 0.057, half_length_m: 0.15, rgba: 0xf0f0f0ff};
const BALL = {shape: PieceShape.Sphere, radius_m: 0.203, half_length_m: 0, rgba: 0x14b8a6ff};

function track(track_id: number, class_id: number, x_m: number): WorldObjectEntry {
  return {
    track_id, class_id, object_class: WORLD_OBJECT_CLASS.GamePiece,
    tracking_state: WORLD_TRACKING_STATE.Confirmed,
    depth_source: WORLD_DEPTH_SOURCE.MonocularDepth,
    x_m, y_m: 0, z_m: 1, vx_mps: 0, vy_mps: 0, vz_mps: 0, yaw_rad: 0,
    // The tracker's one radius for every piece, wrong for the ball.
    radius_m: 0.057, confidence_frac: 1, last_seen_ns: '1', source_mask: 1
  };
}

function worldOf(...objects: WorldObjectEntry[]): WorldStateView {
  return {
    available: true, owner: 'world', valid: true, pose_valid: true, sample_time_ns: '1',
    object_count: objects.length, objects
  };
}

// One tube, standing up, 0.1 m from the origin.
const PIECES: PiecesSnapshot = {
  count: 1, radius_m: 0.057, sample_time_ns: '1',
  positions: new Float32Array([0.1, 0, 1]), in_play: new Uint8Array([1]),
  classes: [TUBE, BALL], class_ids: new Uint8Array([0]), quats: new Float32Array([1, 0, 0, 0])
};

function mesh(pool: WorldObjectsPool, name: string): THREE.InstancedMesh {
  return pool.group.getObjectByName(name) as THREE.InstancedMesh;
}

function instance(from: THREE.InstancedMesh, index: number) {
  const matrix = new THREE.Matrix4();
  const scale = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const color = new THREE.Color();
  from.getMatrixAt(index, matrix);
  matrix.decompose(new THREE.Vector3(), quat, scale);
  from.getColorAt(index, color);
  return {scale, color, axis: new THREE.Vector3(0, 1, 0).applyQuaternion(quat)};
}

const near = (a: number, b: number) => assert.ok(Math.abs(a - b) < 1e-5, `${a} is not ${b}`);
const options = {showMeta: false, simPiecesActive: true, pieces: PIECES};

// REQ-DEV-56
test('a tracked piece takes the shape, size and color of its simulated type', () => {
  const pool = new WorldObjectsPool();
  const world = worldOf(track(1, 1, 0), track(2, 2, 3), track(3, 1, 6));
  assert.equal(pool.update(world, options), true);

  const tubes = mesh(pool, 'world-typed-pieces-confirmed-tubes');
  const balls = mesh(pool, 'world-typed-pieces-confirmed-spheres');
  assert.equal(tubes.count, 2);
  assert.equal(balls.count, 1);
  assert.equal(mesh(pool, 'world-game-pieces-confirmed').count, 0);

  const ball = instance(balls, 0);
  near(ball.scale.x, BALL.radius_m * PIECE_HALO_RADIUS_SCALE);
  assert.equal(ball.color.getHexString(), '14b8a6');

  const beside = instance(tubes, 0);
  near(beside.scale.x, TUBE.radius_m * PIECE_HALO_RADIUS_SCALE);
  near(Math.abs(beside.axis.z), 1);  // as the real one beside it stands
  const alone = instance(tubes, 1);
  near(alone.axis.z, 0);  // no real one near: on its side

  assert.equal(pool.update(world, options), false, 'an unchanged tick redraws nothing');
  assert.equal(pool.update(worldOf(track(1, 1, 0)), options), true);
  assert.equal(balls.count, 0);
  pool.dispose();
});

// REQ-DEV-56
test('a tracked piece of no simulated type stays a plain ball', () => {
  const pool = new WorldObjectsPool();
  const world = worldOf(track(1, 0, 0), track(2, 9, 3));
  pool.update(world, options);
  assert.equal(mesh(pool, 'world-game-pieces-confirmed').count, 2);
  pool.update(worldOf(track(1, 1, 0)), {showMeta: false});  // a real robot
  assert.equal(mesh(pool, 'world-game-pieces-confirmed').count, 1);
  assert.equal(mesh(pool, 'world-typed-pieces-confirmed-tubes').count, 0);
  pool.dispose();
});

// REQ-DEV-56: empty-world early return clears confirmed/tentative typed piece
// meshes and dispose() removes both typed shape groups from the pool root.
test('WorldObjectsPool clears typed piece shapes on empty world and detaches their groups on dispose', () => {
  const pool = new WorldObjectsPool();
  const tentativeBall: WorldObjectEntry = {
    ...track(2, 2, 3),
    tracking_state: WORLD_TRACKING_STATE.Tentative
  };
  assert.equal(pool.update(worldOf(track(1, 1, 0), tentativeBall), options), true);

  const confirmedTubes = mesh(pool, 'world-typed-pieces-confirmed-tubes');
  const tentativeBalls = mesh(pool, 'world-typed-pieces-tentative-spheres');
  assert.equal(confirmedTubes.count, 1);
  assert.equal(confirmedTubes.visible, true);
  assert.equal(tentativeBalls.count, 1);
  assert.equal(tentativeBalls.visible, true);

  // Empty world clears both confirmed and tentative typed meshes.
  const emptyWorld: WorldStateView = {
    available: false, owner: null, valid: false, pose_valid: false,
    sample_time_ns: '2', object_count: 0, objects: []
  };
  assert.equal(pool.update(emptyWorld, options), true);
  assert.equal(pool.group.visible, false);
  assert.equal(confirmedTubes.count, 0);
  assert.equal(confirmedTubes.visible, false);
  assert.equal(tentativeBalls.count, 0);
  assert.equal(tentativeBalls.visible, false);

  // Repeat empty-world update is a zero-dirty no-op.
  assert.equal(pool.update(emptyWorld, options), false);

  // dispose() removes confirmedShapes.group and tentativeShapes.group from pool.group.
  pool.dispose();
  assert.equal(pool.group.getObjectByName('world-typed-pieces-confirmed'), undefined);
  assert.equal(pool.group.getObjectByName('world-typed-pieces-tentative'), undefined);
  assert.equal(pool.group.children.length, 0);
});
