// Unit tests for zero-allocation real-time 3D live interpolation across
// 10–25 Hz FRC radio cadences rendered at 60/120+ Hz (REQ-DEV-42, REQ-DEV-43,
// REQ-DEV-56).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import * as THREE from 'three';

import type {Pose} from '../src/core';
import {MAX_PIECES, PieceShape, type PiecesSnapshot} from '../src/data/pieces';
import type {WheelContactsState} from '../src/data/sim_scene';
import {
  AdaptiveCadence,
  Ghost2DInterpolator,
  Pose6DInterpolator,
  shortestAngleDelta,
  SwerveSmoothState
} from '../src/panels/pose3d/live_interpolator';
import {PiecesInterpolator} from '../src/panels/pose3d/pieces_interpolator';
import {
  bindRobotMechanisms,
  MECHANISM_ABSENT_GRACE_SEC,
  setRobotMechanismTargets,
  stepRobotMechanisms
} from '../src/panels/pose3d/robot_mechanisms';
import {
  buildHollowTubeGeometry,
  HOLLOW_TUBE_HALF_HEIGHT,
  HOLLOW_TUBE_INNER_RADIUS,
  HOLLOW_TUBE_OUTER_RADIUS,
  HOLLOW_TUBE_RADIAL_SEGMENTS,
  writeChaseCameraTarget
} from '../src/panels/pose3d/scene_geometry';
import {
  buildSwerveModulesGroup,
  DEFAULT_ROBOT_GEOM,
  SWERVE_ABSENT_GRACE_SEC,
  updateSwerveModulesGroup
} from '../src/panels/pose3d/swerve_robot';
import {disposeFieldModel} from '../src/panels/pose3d/field_model';

const FRAME_60HZ_S = 1 / 60;

function near(actual: number, expected: number, tol: number, label: string): void {
  assert.ok(
      Math.abs(actual - expected) <= tol,
      `${label}: got ${actual}, expected ${expected} (tol ${tol})`);
}

function makePose(x: number, y = 0, z = 0, roll = 0, pitch = 0, yaw = 0): Pose {
  return {x, y, z, roll, pitch, yaw};
}

function makeWheels(
    steerRad: number,
    speedRps: number,
    forceN = 150,
    severity: 'neutral'|'warn'|'slip' = 'neutral'): WheelContactsState {
  return {
    available: true,
    wheel_count: 4,
    wheels: [0, 1, 2, 3].map(index => ({
      index,
      steer_rad: steerRad,
      wheel_speed_rps: speedRps,
      normal_force_n: forceN,
      slip_mps: severity === 'slip' ? 1.0 : 0.05,
      severity
    }))
  };
}

// REQ-DEV-56
test('AdaptiveCadence tracks 10 Hz, 15 Hz, and 100 Hz links and clamps bounds', () => {
  const cadence = new AdaptiveCadence();
  assert.equal(cadence.intervalSec(), 0.04);

  // 10 Hz link (100 ms packets) converges toward 0.10 s -> duration ~0.105 s.
  let t = 1.0;
  cadence.recordArrival(t);
  for (let i = 0; i < 20; i++) {
    t += 0.1;
    cadence.recordArrival(t);
  }
  near(cadence.intervalSec(), 0.1, 0.002, '10 Hz EMA');
  near(cadence.segmentDurationSec(), 0.105, 0.003, '10 Hz segment duration');

  // 15 Hz link (66.7 ms packets) converges toward 0.0667 s -> duration ~0.070 s.
  cadence.reset();
  t = 10.0;
  cadence.recordArrival(t);
  for (let i = 0; i < 25; i++) {
    t += 1 / 15;
    cadence.recordArrival(t);
  }
  near(cadence.intervalSec(), 1 / 15, 0.002, '15 Hz EMA');
  near(cadence.segmentDurationSec(), 1.05 / 15, 0.003, '15 Hz segment duration');

  // 100 Hz link (10 ms packets) tracks ~10.5 ms segment duration crisply,
  // while ultra-high-rate 200 Hz (5 ms) packets clamp to the 8 ms floor.
  cadence.reset();
  t = 20.0;
  cadence.recordArrival(t);
  for (let i = 0; i < 25; i++) {
    t += 0.01;
    cadence.recordArrival(t);
  }
  near(cadence.intervalSec(), 0.01, 0.001, '100 Hz EMA');
  near(cadence.segmentDurationSec(), 0.0105, 0.001, '100 Hz segment duration');

  cadence.reset();
  t = 30.0;
  cadence.recordArrival(t);
  for (let i = 0; i < 30; i++) {
    t += 0.005;
    cadence.recordArrival(t);
  }
  assert.equal(cadence.segmentDurationSec(), 0.008);

  // Huge 5 s stall clamps to 0.15 s max.
  cadence.recordArrival(t + 5.0);
  assert.ok(cadence.segmentDurationSec() <= 0.15);
});

// REQ-DEV-56
test('Pose6DInterpolator glides smoothly at 60 Hz across 10 Hz and 15 Hz radio packets without teleporting', () => {
  for (const packetHz of [10, 15]) {
    const interp = new Pose6DInterpolator();
    const group = new THREE.Group();
    const rendered = makePose(0);
    const speedMps = 2.0;
    const packetDt = 1 / packetHz;

    let simTime = 1.0;
    // Seed initial pose (snaps).
    assert.equal(interp.setTarget(makePose(0, 1, 0.05), simTime, true, group, rendered), false);
    assert.equal(group.position.x, 0);

    // Run 2.0 s of 60 Hz display frames while packets arrive at 10 Hz or 15 Hz.
    let nextPacketTime = simTime + packetDt;
    let packetIndex = 0;
    const frameDeltas: number[] = [];

    for (let frame = 0; frame < 120; frame++) {
      simTime += FRAME_60HZ_S;
      while (simTime >= nextPacketTime - 1e-9) {
        packetIndex++;
        const trueX = packetIndex * packetDt * speedMps;
        interp.setTarget(makePose(trueX, 1, 0.05), nextPacketTime, true, group, rendered);
        nextPacketTime += packetDt;
      }
      const prevX = group.position.x;
      const active = interp.step(FRAME_60HZ_S, group, rendered);
      const dx = group.position.x - prevX;
      // Record steady-state frames (after 1.2 s EMA convergence): every 60 Hz
      // frame stays continuously active and glides at constant velocity.
      if (frame >= 72) {
        assert.equal(active, true, `${packetHz} Hz steady-state must stay active every 60 Hz frame`);
        frameDeltas.push(dx);
      }
      // Rendered pose passed to Chase camera matches Three.js group exactly.
      near(rendered.x, group.position.x, 1e-9, 'rendered x lockstep');
      near(rendered.y, group.position.y, 1e-9, 'rendered y lockstep');
      near(rendered.z, group.position.z, 1e-9, 'rendered z lockstep');
    }

    const expectedPerFrame = speedMps * FRAME_60HZ_S;
    for (const dx of frameDeltas) {
      assert.ok(dx > expectedPerFrame * 0.85 && dx < expectedPerFrame * 1.15,
                `${packetHz} Hz frame step ${dx} deviated from constant velocity ${expectedPerFrame}`);
    }

    // Once packets stop, interpolator lands at exact target and sleeps (returns false).
    let settleFrames = 0;
    while (interp.step(FRAME_60HZ_S, group, rendered) && settleFrames < 20) {
      settleFrames++;
    }
    assert.ok(settleFrames > 0 && settleFrames < 15, `settled in ${settleFrames} frames`);
    near(group.position.x, packetIndex * packetDt * speedMps, 1e-6, 'exact final x');
    assert.equal(interp.isActive(), false);
    assert.equal(interp.step(FRAME_60HZ_S, group, rendered), false);
  }
});

// REQ-DEV-56
test('Pose6DInterpolator takes shortest-arc yaw across +-180 deg, snaps teleports > 2.5 m, and snaps when paused', () => {
  const interp = new Pose6DInterpolator();
  const group = new THREE.Group();
  const rendered = makePose(0);
  const deg = Math.PI / 180;

  // Shortest arc across +-180 deg: +170 deg -> -170 deg (+20 deg through +-180 deg).
  interp.setTarget(makePose(1, 2, 0, 0, 0, 170 * deg), 0.0, true, group, rendered);
  assert.equal(
      interp.setTarget(makePose(1, 2, 0, 0, 0, -170 * deg), 0.1, true, group, rendered),
      true);
  // Step halfway through the segment (~28 ms of ~57.75 ms duration).
  interp.step(0.028, group, rendered);
  assert.ok(
      Math.abs(rendered.yaw) > 170 * deg,
      `expected shortest arc near +-180 deg, got ${(rendered.yaw / deg).toFixed(1)} deg`);

  // Teleport > 2.5 m snaps immediately with zero interpolation.
  assert.equal(
      interp.setTarget(makePose(6.0, 2, 0, 0, 0, 0), 0.2, true, group, rendered),
      false);
  assert.equal(group.position.x, 6.0);
  assert.equal(rendered.x, 6.0);
  assert.equal(interp.isActive(), false);

  // Mid-interpolation transition to paused/replay (`smooth = false`) snaps immediately.
  assert.equal(
      interp.setTarget(makePose(7.0, 2, 0, 0, 0, 0.5), 0.3, true, group, rendered),
      true);
  interp.step(0.01, group, rendered);
  assert.ok(group.position.x > 6.0 && group.position.x < 7.0);
  assert.equal(
      interp.setTarget(makePose(7.0, 2, 0, 0, 0, 0.5), 0.31, false, group, rendered),
      false);
  assert.equal(group.position.x, 7.0);
  near(rendered.yaw, 0.5, 1e-6, 'snapped yaw on pause');
  assert.equal(interp.step(FRAME_60HZ_S, group, rendered), false);

  // Zero-allocation Chase camera helper matches rendered pose.
  const camPos = new THREE.Vector3();
  const camTgt = new THREE.Vector3();
  writeChaseCameraTarget(rendered, camPos, camTgt);
  assert.ok(Number.isFinite(camPos.x) && camPos.z > 1.5);
  assert.ok(camTgt.distanceTo(new THREE.Vector3(7.0, 2, 0.22)) > 0.5);
});

// REQ-DEV-56
test('Ghost2DInterpolator wraps yaw across +-180 deg, snaps teleports and paused mode, and settles cleanly', () => {
  const ghost = new Ghost2DInterpolator();
  const group = new THREE.Group();
  const deg = Math.PI / 180;

  assert.equal(shortestAngleDelta(170 * deg, -170 * deg) > 0, true);
  near(shortestAngleDelta(170 * deg, -170 * deg), 20 * deg, 1e-6, 'shortest wrap +20 deg');
  near(shortestAngleDelta(-170 * deg, 170 * deg), -20 * deg, 1e-6, 'shortest wrap -20 deg');

  assert.equal(ghost.setTarget({x: 2, y: 1, yaw: 170 * deg}, 0.0, true, group), false);
  assert.equal(ghost.setTarget({x: 2.5, y: 1.5, yaw: -170 * deg}, 0.08, true, group), true);

  assert.equal(ghost.step(0.025, group), true);
  assert.ok(group.position.x > 2 && group.position.x < 2.5);
  assert.ok(Math.abs(group.rotation.z) > 170 * deg);

  let steps = 0;
  while (ghost.step(FRAME_60HZ_S, group) && steps < 20) steps++;
  assert.equal(ghost.isActive(), false);
  near(group.position.x, 2.5, 1e-6, 'ghost final x');
  near(group.rotation.z, -170 * deg, 1e-6, 'ghost final yaw');

  // Teleport > 2.5 m snaps immediately.
  assert.equal(ghost.setTarget({x: 8.0, y: 1.5, yaw: 0}, 0.16, true, group), false);
  assert.equal(group.position.x, 8.0);

  // Non-live snap (`smooth = false`).
  assert.equal(ghost.setTarget({x: 8.5, y: 1.5, yaw: 1.0}, 0.24, false, group), false);
  assert.equal(group.position.x, 8.5);
  near(group.rotation.z, 1.0, 1e-6, 'paused ghost yaw');
});

// REQ-DEV-56
test('SwerveSmoothState smoothly interpolates steer and continuously spins wheels in live mode, then sleeps when idle', () => {
  const swerve = new SwerveSmoothState();
  const group = buildSwerveModulesGroup(DEFAULT_ROBOT_GEOM);
  const flSteer = group.getObjectByName('steer-fl')!;
  const flWheel = group.getObjectByName('wheel-fl')!;

  // Initial live sample snaps steer and starts continuous wheel spin at 2.0 rps.
  assert.equal(
      swerve.applyTelemetry(group, makeWheels(0.0, 2.0), '1000000000', false, 0.0, true),
      true);
  near(flSteer.rotation.z, 0.0, 1e-6, 'initial steer');

  // Second sample at +0.08 s commands steer = 0.8 rad and slip severity = 'slip'.
  // Load bars/slip color update immediately while steer smoothly starts from 0.0.
  assert.equal(
      swerve.applyTelemetry(group, makeWheels(0.8, 2.0, 260, 'slip'), '1080000000', false, 0.08, true),
      true);
  near(flSteer.rotation.z, 0.0, 1e-6, 'steer does not teleport on packet arrival');

  // Step 60 Hz display frames: steer glides smoothly AND wheel spins continuously every frame.
  let prevSpin = flWheel.rotation.y;
  for (let i = 0; i < 6; i++) {
    assert.equal(swerve.step(FRAME_60HZ_S, group), true);
    const spinDiff = (flWheel.rotation.y - prevSpin + Math.PI * 2) % (Math.PI * 2);
    near(spinDiff, 2.0 * Math.PI * 2 * FRAME_60HZ_S, 1e-4, `frame ${i} spin delta`);
    prevSpin = flWheel.rotation.y;
  }
  near(flSteer.rotation.z, 0.8, 1e-5, 'steer converged smoothly');

  // Once wheel speed drops <= 1e-3 rps and steer is settled, step() returns false (0% GPU idle).
  assert.equal(
      swerve.applyTelemetry(group, makeWheels(0.8, 0.0005), '1200000000', false, 0.2, true),
      false);
  assert.equal(swerve.step(FRAME_60HZ_S, group), false);

  // Stale telemetry stops continuous spinning cleanly.
  assert.equal(
      swerve.applyTelemetry(group, makeWheels(0.8, 5.0), '1300000000', true, 0.3, true),
      false);
  assert.equal(swerve.step(FRAME_60HZ_S, group), false);

  // Paused/replay mode (`smooth = false`) snaps steer immediately and integrates exact timestamp dt.
  const spinBeforeReplay = flWheel.rotation.y;
  assert.equal(
      swerve.applyTelemetry(group, makeWheels(-0.6, 1.0), '1400000000', false, 0.4, false),
      false);
  near(flSteer.rotation.z, -0.6, 1e-6, 'replay steer snap');
  const expectedReplaySpin = (spinBeforeReplay + 1.0 * Math.PI * 2 * 0.1) % (Math.PI * 2);
  near(flWheel.rotation.y, expectedReplaySpin, 1e-4, 'replay deterministic spin');
  assert.equal(swerve.step(FRAME_60HZ_S, group), false);

  disposeFieldModel(group);
});

// REQ-DEV-43, REQ-DEV-56
test('PiecesInterpolator glides moving pieces at 60 Hz, snaps respawns/jumps > 1.5 m/replay, and sleeps when converged', () => {
  const interp = new PiecesInterpolator();
  const mesh = new THREE.InstancedMesh(
      new THREE.SphereGeometry(1, 8, 6),
      new THREE.MeshBasicMaterial(),
      MAX_PIECES);

  const makeSnap = (
      p0: [number, number, number], in0: number,
      p1: [number, number, number], in1: number,
      ts: string): PiecesSnapshot => ({
    count: 2,
    radius_m: 0.075,
    sample_time_ns: ts,
    positions: new Float32Array([...p0, ...p1]),
    in_play: new Uint8Array([in0, in1])
  });

  const readX = (instanceIdx: number) => (mesh.instanceMatrix.array as Float32Array)[16 * instanceIdx + 12];

  // First snapshot snaps immediately.
  assert.equal(
      interp.setTarget(makeSnap([1.0, 2.0, 0.075], 1, [4.0, 2.0, 0.075], 0, '1000'), 0.0, true, mesh),
      false);
  assert.equal(mesh.count, 1);
  near(readX(0), 1.0, 1e-6, 'initial piece 0 x');

  // Second snapshot: piece 0 moves +0.3 m (smoothly interpolated); piece 1 spawns (snaps immediately!).
  assert.equal(
      interp.setTarget(makeSnap([1.3, 2.0, 0.075], 1, [5.0, 2.0, 0.075], 1, '1067'), 0.067, true, mesh),
      true);
  assert.equal(mesh.count, 2);
  near(readX(0), 1.0, 1e-6, 'moving piece 0 starts at previous x');
  near(readX(1), 5.0, 1e-6, 'respawned piece 1 snaps immediately');

  // Step 60 Hz frames until converged.
  assert.equal(interp.step(FRAME_60HZ_S, mesh), true);
  assert.ok(readX(0) > 1.0 && readX(0) < 1.3, `piece 0 interpolated smoothly: x=${readX(0)}`);
  near(readX(1), 5.0, 1e-6, 'piece 1 stays put');

  let steps = 0;
  while (interp.step(FRAME_60HZ_S, mesh) && steps < 20) steps++;
  assert.equal(interp.isActive(), false);
  near(readX(0), 1.3, 1e-6, 'piece 0 converged');
  assert.equal(interp.step(FRAME_60HZ_S, mesh), false);

  // Piece jump > 1.5 m snaps immediately without streaking across the field.
  assert.equal(
      interp.setTarget(makeSnap([4.0, 2.0, 0.075], 1, [5.0, 2.0, 0.075], 1, '1134'), 0.134, true, mesh),
      false);
  near(readX(0), 4.0, 1e-6, 'teleported piece snaps');

  // Replay/paused mode (`smooth = false`) snaps immediately.
  assert.equal(
      interp.setTarget(makeSnap([4.2, 2.0, 0.075], 1, [5.2, 2.0, 0.075], 1, '1200'), 0.2, false, mesh),
      false);
  near(readX(0), 4.2, 1e-6, 'paused piece 0 snap');
  near(readX(1), 5.2, 1e-6, 'paused piece 1 snap');
  assert.equal(interp.step(FRAME_60HZ_S, mesh), false);

  mesh.geometry.dispose();
  (mesh.material as THREE.Material).dispose();
  mesh.dispose();
});

// REQ-DEV-43: dual sphere+cylinder instanced rendering, cylinder +X pi/2 axis
// alignment with MuJoCo +Z, per-instance colors, and shortest-arc quat nlerp.
test('PiecesInterpolator renders dual sphere/cylinder pools with orientation and color', () => {
  const interp = new PiecesInterpolator();
  const spheres = new THREE.InstancedMesh(
      new THREE.SphereGeometry(1, 8, 6), new THREE.MeshBasicMaterial(), MAX_PIECES);
  const cylinders = new THREE.InstancedMesh(
      new THREE.CylinderGeometry(1, 1, 1, 12), new THREE.MeshBasicMaterial(), MAX_PIECES);
  const targets = {spheres, cylinders, tubes: null};

  const classes = [
    {shape: PieceShape.Cylinder, radius_m: 0.057, half_length_m: 0.151, rgba: 0xf0f5faff},
    {shape: PieceShape.Sphere, radius_m: 0.206, half_length_m: 0, rgba: 0x14b8a6ff}
  ];
  const makeDual = (q0: [number, number, number, number], ts: string): PiecesSnapshot => ({
    count: 2,
    radius_m: 0.16,
    sample_time_ns: ts,
    positions: new Float32Array([1, 2, 0.3, 4, 5, 0.206]),
    in_play: new Uint8Array([1, 1]),
    classes,
    class_ids: new Uint8Array([0, 1]),
    quats: new Float32Array([...q0, 1, 0, 0, 0])
  });

  // Identity cylinder has local +Y axis rotated +pi/2 around +X -> world +Z.
  assert.equal(interp.setTarget(makeDual([1, 0, 0, 0], '1000'), 0.0, true, targets), false);
  assert.equal(cylinders.count, 1);
  assert.equal(spheres.count, 1);
  const mat = new THREE.Matrix4().fromArray(cylinders.instanceMatrix.array as Float32Array, 0);
  const tip = new THREE.Vector3(0, 0.5, 0).applyMatrix4(mat);  // top cap of unit CylinderGeometry
  near(tip.x, 1.0, 1e-5, 'cylinder top x');
  near(tip.y, 2.0, 1e-5, 'cylinder top y');
  near(tip.z, 0.3 + 0.151, 1e-5, 'cylinder top z along MuJoCo +Z');

  // Verify per-instance colors were populated.
  const cColor = new THREE.Color();
  const sColor = new THREE.Color();
  cylinders.getColorAt(0, cColor);
  spheres.getColorAt(0, sColor);
  assert.ok(cColor.r > 0.8 && cColor.g > 0.8 && cColor.b > 0.8, 'white Coral');
  assert.ok(sColor.g > sColor.r && sColor.b > sColor.r, 'teal Algae');

  // Rotate cylinder 90 deg about +Z using antipodal sign (-w, -x, -y, -z) -> must nlerp smoothly!
  const s = Math.SQRT1_2;
  assert.equal(interp.setTarget(makeDual([-s, 0, 0, -s], '1040'), 0.04, true, targets), true);
  assert.equal(interp.step(FRAME_60HZ_S, targets), true);
  let steps = 0;
  while (interp.step(FRAME_60HZ_S, targets) && steps < 20) steps++;
  assert.equal(interp.isActive(), false);

  spheres.geometry.dispose();
  (spheres.material as THREE.Material).dispose();
  spheres.dispose();
  cylinders.geometry.dispose();
  (cylinders.material as THREE.Material).dispose();
  cylinders.dispose();
});

// REQ-DEV-43: hollow tube pool renders PieceShape.Tube with open-ended PVC
// LatheGeometry (outer radius 1.0, inner bore 0.888, height [-0.5, +0.5], 24
// radial segments, crisp outward/inward/end-cap normals) and CYLINDER_X_ROT
// orientation + (radius, 2 * halfLength, radius) scaling.
test('PiecesInterpolator renders PieceShape.Tube pool with open-bore hollow LatheGeometry', () => {
  const tubeGeom = buildHollowTubeGeometry();
  assert.equal(tubeGeom.parameters.segments, HOLLOW_TUBE_RADIAL_SEGMENTS);
  assert.equal(HOLLOW_TUBE_RADIAL_SEGMENTS, 24);
  const posAttr = tubeGeom.getAttribute('position');
  const normAttr = tubeGeom.getAttribute('normal');
  assert.ok(posAttr.count > 0 && posAttr.count === normAttr.count);

  let minR = Infinity;
  let maxR = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  let outerWallCount = 0;
  let innerWallCount = 0;
  let topRingCount = 0;
  let bottomRingCount = 0;

  // Profile has 8 vertices per radial column:
  // [0..1] outer wall, [2..3] top ring, [4..5] inner bore, [6..7] bottom ring.
  const PROFILE_LEN = 8;
  assert.equal(posAttr.count % PROFILE_LEN, 0);
  for (let i = 0; i < posAttr.count; i++) {
    const x = posAttr.getX(i);
    const y = posAttr.getY(i);
    const z = posAttr.getZ(i);
    const r = Math.hypot(x, z);
    minR = Math.min(minR, r);
    maxR = Math.max(maxR, r);
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);

    const nx = normAttr.getX(i);
    const ny = normAttr.getY(i);
    const nz = normAttr.getZ(i);
    assert.ok(Number.isFinite(nx) && Number.isFinite(ny) && Number.isFinite(nz));
    near(Math.hypot(nx, ny, nz), 1.0, 1e-4, `unit normal at v${i}`);

    const slot = i % PROFILE_LEN;
    const radDot = (nx * x + nz * z) / r;
    if (slot === 0 || slot === 1) {
      assert.ok(radDot > 0.99, `outer wall normal outward at v${i}: ${radDot}`);
      assert.ok(Math.abs(ny) < 1e-4, `outer wall normal horizontal at v${i}`);
      outerWallCount++;
    } else if (slot === 2 || slot === 3) {
      assert.ok(ny > 0.99, `top annular ring normal +Y at v${i}: ${ny}`);
      topRingCount++;
    } else if (slot === 4 || slot === 5) {
      assert.ok(radDot < -0.99, `inner bore normal inward at v${i}: ${radDot}`);
      assert.ok(Math.abs(ny) < 1e-4, `inner bore normal horizontal at v${i}`);
      innerWallCount++;
    } else {
      assert.ok(ny < -0.99, `bottom annular ring normal -Y at v${i}: ${ny}`);
      bottomRingCount++;
    }
  }
  near(minR, HOLLOW_TUBE_INNER_RADIUS, 1e-5, 'inner bore radius');
  near(maxR, HOLLOW_TUBE_OUTER_RADIUS, 1e-5, 'outer radius');
  near(minY, -HOLLOW_TUBE_HALF_HEIGHT, 1e-5, 'bottom y');
  near(maxY, HOLLOW_TUBE_HALF_HEIGHT, 1e-5, 'top y');
  assert.ok(outerWallCount > 0 && innerWallCount > 0 && topRingCount > 0 && bottomRingCount > 0);

  const interp = new PiecesInterpolator();
  const spheres = new THREE.InstancedMesh(
      new THREE.SphereGeometry(1, 8, 6), new THREE.MeshBasicMaterial(), MAX_PIECES);
  const cylinders = new THREE.InstancedMesh(
      new THREE.CylinderGeometry(1, 1, 1, 12), new THREE.MeshBasicMaterial(), MAX_PIECES);
  const tubes = new THREE.InstancedMesh(tubeGeom, new THREE.MeshBasicMaterial(), MAX_PIECES);
  const targets = {spheres, cylinders, tubes};

  const classes = [
    {shape: PieceShape.Tube, radius_m: 0.05715, half_length_m: 0.1508125, rgba: 0xf0f5faff},
    {shape: PieceShape.Cylinder, radius_m: 0.04, half_length_m: 0.10, rgba: 0x336699ff},
    {shape: PieceShape.Sphere, radius_m: 0.2032, half_length_m: 0, rgba: 0x14b8a6ff}
  ];
  const makeTriple = (qTube: [number, number, number, number], ts: string): PiecesSnapshot => ({
    count: 3,
    radius_m: 0.16,
    sample_time_ns: ts,
    positions: new Float32Array([2, 3, 0.2, 4, 3, 0.2, 6, 3, 0.2]),
    in_play: new Uint8Array([1, 1, 1]),
    classes,
    class_ids: new Uint8Array([0, 1, 2]),
    quats: new Float32Array([...qTube, 1, 0, 0, 0, 1, 0, 0, 0])
  });

  assert.equal(interp.setTarget(makeTriple([1, 0, 0, 0], '1000'), 0.0, true, targets), false);
  assert.equal(tubes.count, 1);
  assert.equal(cylinders.count, 1);
  assert.equal(spheres.count, 1);

  const tubeMat = new THREE.Matrix4().fromArray(tubes.instanceMatrix.array as Float32Array, 0);
  const topRim = new THREE.Vector3(0, 0.5, 0).applyMatrix4(tubeMat);
  near(topRim.x, 2.0, 1e-5, 'tube top x');
  near(topRim.y, 3.0, 1e-5, 'tube top y');
  near(topRim.z, 0.2 + 0.1508125, 1e-5, 'tube top z along MuJoCo +Z');
  const outerWallPt = new THREE.Vector3(1, 0, 0).applyMatrix4(tubeMat);
  near(outerWallPt.x, 2.0 + 0.05715, 1e-5, 'tube outer radius scale');

  const tColor = new THREE.Color();
  tubes.getColorAt(0, tColor);
  assert.ok(tColor.r > 0.8 && tColor.g > 0.8 && tColor.b > 0.8, 'tube white RGBA color');

  // Smooth rotation interpolation for PieceShape.Tube.
  const s = Math.SQRT1_2;
  assert.equal(interp.setTarget(makeTriple([s, 0, s, 0], '1040'), 0.04, true, targets), true);
  let steps = 0;
  while (interp.step(FRAME_60HZ_S, targets) && steps < 20) steps++;
  assert.equal(interp.isActive(), false);
  const tiltedMat = new THREE.Matrix4().fromArray(tubes.instanceMatrix.array as Float32Array, 0);
  const tiltedTip = new THREE.Vector3(0, 0.5, 0).applyMatrix4(tiltedMat);
  near(tiltedTip.x, 2.0 + 0.1508125, 1e-5, '90 deg Y-rotated tube top maps along +X');
  near(tiltedTip.z, 0.2, 1e-5, '90 deg Y-rotated tube top z');

  // Clearing snapshot resets tubes pool cleanly.
  assert.equal(interp.setTarget(null, 0.1, false, targets), false);
  assert.equal(tubes.count, 0);
  assert.equal(cylinders.count, 0);
  assert.equal(spheres.count, 0);

  spheres.geometry.dispose();
  (spheres.material as THREE.Material).dispose();
  spheres.dispose();
  cylinders.geometry.dispose();
  (cylinders.material as THREE.Material).dispose();
  cylinders.dispose();
  tubes.geometry.dispose();
  (tubes.material as THREE.Material).dispose();
  tubes.dispose();
});

// REQ-DEV-42, REQ-DEV-56
test('robot mechanisms interpolate position joints smoothly and spin velocity_rps continuously in live mode, stopping cleanly at <= 1e-3 rps', () => {
  const root = new THREE.Group();

  const slideNode = new THREE.Group();
  slideNode.position.set(0.3, 0, 0.1);
  slideNode.userData.talos_joint = {
    name: 'deployer',
    type: 'slide',
    axis: [1, 0, 0],
    channel: 'mech/deploy_m',
    mode: 'position_m',
    scale: 1,
    range: [0, 0.30]
  };
  root.add(slideNode);

  const hoodNode = new THREE.Group();
  hoodNode.userData.talos_joint = {
    name: 'hood',
    type: 'hinge',
    axis: [0, 1, 0],
    channel: 'mech/hood_rad',
    mode: 'position_rad',
    scale: 1,
    range: [0, 1.0]
  };
  root.add(hoodNode);

  const flywheelNode = new THREE.Group();
  flywheelNode.userData.talos_joint = {
    name: 'flywheel',
    type: 'hinge',
    axis: [0, 1, 0],
    channel: 'mech/flywheel_rps',
    mode: 'velocity_rps',
    scale: 1
  };
  root.add(flywheelNode);

  const rig = bindRobotMechanisms(root);

  // First live sample snaps position joints and starts flywheel spinning at 3.0 rps.
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'mech/deploy_m': 0.0, 'mech/hood_rad': 0.0, 'mech/flywheel_rps': 3.0},
          '1000000000', true, 0.0, true),
      true);
  near(slideNode.position.x, 0.3, 1e-6, 'initial slide rest');

  // Second live sample commands slide = 0.24 m, hood = 0.6 rad, flywheel = 3.0 rps.
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'mech/deploy_m': 0.24, 'mech/hood_rad': 0.6, 'mech/flywheel_rps': 3.0},
          '1080000000', true, 0.08, true),
      true);
  near(slideNode.position.x, 0.3, 1e-6, 'slide starts smoothly from current pos');

  // Step 1 frame (16.67 ms): slide & hood advance partially, flywheel spins continuously.
  assert.equal(stepRobotMechanisms(rig, FRAME_60HZ_S), true);
  assert.ok(slideNode.position.x > 0.3 && slideNode.position.x < 0.54);
  near(rig.bindings[2].spinAngleRad, 3.0 * Math.PI * 2 * FRAME_60HZ_S, 1e-5, 'flywheel 1-frame spin');

  // Step remaining frames so position joints finish while flywheel keeps spinning.
  for (let i = 0; i < 6; i++) {
    assert.equal(stepRobotMechanisms(rig, FRAME_60HZ_S), true);
  }
  near(slideNode.position.x, 0.54, 1e-5, 'slide converged');
  near(rig.bindings[1].currentValue, 0.6, 1e-5, 'hood converged');

  // Flywheel stops (<= 1e-3 rps) and position joints unchanged -> returns false (0% GPU idle).
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'mech/deploy_m': 0.24, 'mech/hood_rad': 0.6, 'mech/flywheel_rps': 1e-3},
          '1200000000', true, 0.20, true),
      false);
  assert.equal(stepRobotMechanisms(rig, FRAME_60HZ_S), false);

  // Replay/paused mode (`smooth = false`) snaps immediately.
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'mech/deploy_m': 0.10, 'mech/hood_rad': 0.2, 'mech/flywheel_rps': 5.0},
          '1300000000', true, 0.30, false),
      false);
  near(slideNode.position.x, 0.40, 1e-6, 'paused slide exact snap');
  assert.equal(stepRobotMechanisms(rig, FRAME_60HZ_S), false);

  // Disabled layer resets to rest and sleeps.
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'mech/deploy_m': 0.20, 'mech/flywheel_rps': 10.0},
          '1400000000', false, 0.40, true),
      false);
  near(slideNode.position.x, 0.30, 1e-6, 'disabled slide reset');
  assert.equal(stepRobotMechanisms(rig, FRAME_60HZ_S), false);
});

// REQ-DEV-42, REQ-DEV-56: Mechanisms and swerve modules hold last pose across
// transient < 250 ms absent channels, reset after >= 250 ms or on explicit NaN,
// and wrap unbounded `position_rad` joints across +-pi via shortest arc.
test('mechanisms wrap position_rad shortest-arc and hold last pose across 250 ms absent grace along with swerve', () => {
  assert.equal(MECHANISM_ABSENT_GRACE_SEC, 0.25);
  assert.equal(SWERVE_ABSENT_GRACE_SEC, 0.25);

  const root = new THREE.Group();
  const steerNode = new THREE.Group();
  steerNode.userData.talos_joint = {
    name: 'front_left_steer_joint',
    type: 'hinge',
    axis: [0, 0, 1],
    channel: 'drivetrain/state/module0/angle_rad',
    mode: 'position_rad',
    scale: 1
  };
  root.add(steerNode);

  const slideNode = new THREE.Group();
  slideNode.position.set(0.3, 0, 0.1);
  slideNode.userData.talos_joint = {
    name: 'intake_slide_joint',
    type: 'slide',
    axis: [1, 0, 0],
    channel: 'intake_deployer/state/extension_m',
    mode: 'position_m',
    scale: 1,
    range: [0, 0.3]
  };
  root.add(slideNode);

  const rig = bindRobotMechanisms(root);
  const deg = Math.PI / 180;

  // Shortest-arc wrap across +-180 deg: +170 deg -> -170 deg goes through +-180 deg.
  setRobotMechanismTargets(
      rig,
      {'drivetrain/state/module0/angle_rad': 170 * deg, 'intake_deployer/state/extension_m': 0.22},
      '1000000000', true, 1.0, true);
  assert.equal(
      setRobotMechanismTargets(
          rig,
          {'drivetrain/state/module0/angle_rad': -170 * deg, 'intake_deployer/state/extension_m': 0.22},
          '1040000000', true, 1.04, true),
      true);
  stepRobotMechanisms(rig, 0.021);
  assert.ok(
      Math.abs(rig.bindings[0].currentValue) > 170 * deg,
      `expected shortest-arc across +-180 deg, got ${(rig.bindings[0].currentValue / deg).toFixed(1)} deg`);
  // Converge to -170 deg.
  stepRobotMechanisms(rig, 0.05);
  near(rig.bindings[0].currentValue, -170 * deg, 1e-5, 'converged wrapped steer');
  near(slideNode.position.x, 0.52, 1e-5, 'slide at 0.22 m');

  // Transient 1-tick absent channel (< 250 ms) holds last slide & steer pose!
  setRobotMechanismTargets(rig, {}, '1080000000', true, 1.08, true);
  setRobotMechanismTargets(rig, {}, '1280000000', true, 1.28, true);
  near(slideNode.position.x, 0.52, 1e-5, 'slide held during < 250 ms absence');
  near(rig.bindings[0].currentValue, -170 * deg, 1e-5, 'steer held during < 250 ms absence');

  // Sustained absence >= 250 ms (1.08 -> 1.34 s) resets cleanly to rest pose.
  setRobotMechanismTargets(rig, {}, '1340000000', true, 1.34, true);
  near(slideNode.position.x, 0.30, 1e-5, 'slide reset after >= 250 ms absence');
  near(rig.bindings[0].currentValue, 0, 1e-5, 'steer reset after >= 250 ms absence');

  // Explicit NaN resets immediately even inside grace window (fail-closed).
  setRobotMechanismTargets(
      rig, {'intake_deployer/state/extension_m': 0.2}, '1400000000', true, 1.40, true);
  near(slideNode.position.x, 0.50, 1e-5, 'slide restored');
  setRobotMechanismTargets(
      rig, {'intake_deployer/state/extension_m': Number.NaN}, '1420000000', true, 1.42, true);
  near(slideNode.position.x, 0.30, 1e-5, 'explicit NaN resets immediately');

  // SwerveSmoothState & updateSwerveModulesGroup hold steer/force across < 250 ms absence.
  const swerve = new SwerveSmoothState();
  const swerveGroup = buildSwerveModulesGroup(DEFAULT_ROBOT_GEOM);
  const flSteer = swerveGroup.getObjectByName('steer-fl')!;
  const flForce = swerveGroup.getObjectByName('force-fl')!;
  const emptyWheels: WheelContactsState = {available: false, wheel_count: 0, wheels: []};

  swerve.applyTelemetry(swerveGroup, makeWheels(0.7, 1.5), '2000000000', false, 2.0, true);
  near(flSteer.rotation.z, 0.7, 1e-6, 'swerve initial steer');
  assert.equal(flForce.visible, true);

  swerve.applyTelemetry(swerveGroup, emptyWheels, '2040000000', false, 2.04, true);
  swerve.applyTelemetry(swerveGroup, emptyWheels, '2240000000', false, 2.24, true);
  near(flSteer.rotation.z, 0.7, 1e-6, 'swerve held during < 250 ms absence');
  assert.equal(flForce.visible, true, 'force bar held during < 250 ms absence');

  swerve.applyTelemetry(swerveGroup, emptyWheels, '2300000000', false, 2.30, true);
  near(flSteer.rotation.z, 0.0, 1e-6, 'swerve reset after >= 250 ms absence');
  assert.equal(flForce.visible, false);

  // Direct unmanaged updateSwerveModulesGroup also honors 250 ms grace when nowSec supplied.
  updateSwerveModulesGroup(swerveGroup, makeWheels(-0.5, 0), [0, 0, 0, 0], false, true, undefined, 3.0);
  updateSwerveModulesGroup(swerveGroup, emptyWheels, [0, 0, 0, 0], false, true, undefined, 3.10);
  near(flSteer.rotation.z, -0.5, 1e-6, 'direct update holds steer < 250 ms');
  updateSwerveModulesGroup(swerveGroup, emptyWheels, [0, 0, 0, 0], false, true, undefined, 3.36);
  near(flSteer.rotation.z, 0.0, 1e-6, 'direct update resets steer >= 250 ms');

  disposeFieldModel(swerveGroup);
});
