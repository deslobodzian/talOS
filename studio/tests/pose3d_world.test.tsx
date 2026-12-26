// Unit and SSR tests for Three.js `/world/state` rendering, velocity vectors,
// Canvas2D Track ID sprites, GPU resource disposal, Pose3dPanel layer toggles,
// HUD readout, and 6-DoF Pose3d playback/SSR rendering.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {createElement} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';
import * as THREE from 'three';

import type {Snapshot} from '../src/core';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {
  readWorldState,
  WORLD_DEPTH_SOURCE,
  WORLD_OBJECT_CLASS,
  WORLD_TRACKING_STATE,
  type WorldStateView
} from '../src/data/world_state';
import {parsePose3dConfig, pose3dPanel} from '../src/panels/pose3d';
import {
  buildWorldObjectsGroup,
  disposeObject3D,
  PIECE_HALO_CONFIRMED_OPACITY,
  PIECE_HALO_RADIUS_SCALE,
  TrackBadgePool,
  WORLD_ABSENT_GRACE_MS,
  WORLD_COAST_HYSTERESIS_MS,
  WORLD_COLORS,
  WorldObjectsPool
} from '../src/panels/pose3d/world_objects';

function makeWorldSnapshot(
    extraChannels: Record<string, number> = {},
    valid = 1): Snapshot {
  return {
    stream_id: '1',
    sequence_id: '100',
    timestamp_ns: '2000000000',
    dictionary_id: 1,
    chassis: {x: 2.0, y: 1.5, z: 0, roll: 0, pitch: 0, yaw: 0.4},
    channels: {
      'world/state/valid': valid,
      'world/state/pose_valid': 1,
      'world/state/sample_time_ns': 2000000000,
      'world/state/object_count': 4,

      'world/state/objects/0/track_id': 10,
      'world/state/objects/0/object_class': WORLD_OBJECT_CLASS.GamePiece,
      'world/state/objects/0/tracking_state': WORLD_TRACKING_STATE.Confirmed,
      'world/state/objects/0/depth_source': WORLD_DEPTH_SOURCE.GeometryPrior,
      'world/state/objects/0/x_m': 3.5,
      'world/state/objects/0/y_m': 2.0,
      'world/state/objects/0/z_m': 0.08,
      'world/state/objects/0/vx_mps': 1.2,
      'world/state/objects/0/vy_mps': 0.0,
      'world/state/objects/0/vz_mps': 0.0,
      'world/state/objects/0/yaw_rad': 0.0,
      'world/state/objects/0/radius_m': 0.075,
      'world/state/objects/0/confidence_frac': 0.95,

      'world/state/objects/1/track_id': 11,
      'world/state/objects/1/object_class': WORLD_OBJECT_CLASS.RobotBlue,
      'world/state/objects/1/tracking_state': WORLD_TRACKING_STATE.Confirmed,
      'world/state/objects/1/depth_source': WORLD_DEPTH_SOURCE.GeometryPrior,
      'world/state/objects/1/x_m': 5.0,
      'world/state/objects/1/y_m': 3.0,
      'world/state/objects/1/z_m': 0.25,
      'world/state/objects/1/vx_mps': 0.02,
      'world/state/objects/1/vy_mps': 0.01,
      'world/state/objects/1/vz_mps': 0.0,
      'world/state/objects/1/yaw_rad': 0.75,
      'world/state/objects/1/radius_m': 0.45,
      'world/state/objects/1/confidence_frac': 0.9,

      'world/state/objects/2/track_id': 12,
      'world/state/objects/2/object_class': WORLD_OBJECT_CLASS.RobotRed,
      'world/state/objects/2/tracking_state': WORLD_TRACKING_STATE.Tentative,
      'world/state/objects/2/depth_source': WORLD_DEPTH_SOURCE.MonocularDepth,
      'world/state/objects/2/x_m': 9.0,
      'world/state/objects/2/y_m': 4.5,
      'world/state/objects/2/z_m': 0.25,
      'world/state/objects/2/vx_mps': -0.8,
      'world/state/objects/2/vy_mps': 0.6,
      'world/state/objects/2/vz_mps': 0.0,
      'world/state/objects/2/yaw_rad': -1.2,
      'world/state/objects/2/radius_m': 0.45,
      'world/state/objects/2/confidence_frac': 0.65,

      'world/state/objects/3/track_id': 15,
      'world/state/objects/3/object_class': WORLD_OBJECT_CLASS.FieldObjective,
      'world/state/objects/3/tracking_state': WORLD_TRACKING_STATE.Confirmed,
      'world/state/objects/3/depth_source': WORLD_DEPTH_SOURCE.MultiCameraTriangulation,
      'world/state/objects/3/x_m': 11.5,
      'world/state/objects/3/y_m': 4.0,
      'world/state/objects/3/z_m': 1.5,
      'world/state/objects/3/vx_mps': 0.0,
      'world/state/objects/3/vy_mps': 0.0,
      'world/state/objects/3/vz_mps': 0.0,
      'world/state/objects/3/yaw_rad': 0.0,
      'world/state/objects/3/radius_m': 0.35,
      'world/state/objects/3/confidence_frac': 0.99,
      ...extraChannels
    },
    exact: {},
    units: {},
    labels: {}
  };
}

// REQ-DEV-56
test('buildWorldObjectsGroup builds GamePiece, RobotBlue, RobotRed, FieldObjective, velocity arrows, and Track ID sprites', () => {
  const world: WorldStateView = readWorldState(makeWorldSnapshot());
  const withMeta = buildWorldObjectsGroup(world, {showMeta: true, stale: false});

  const pieces = withMeta.getObjectByName('world-game-pieces-confirmed') as THREE.InstancedMesh;
  assert.ok(pieces instanceof THREE.InstancedMesh);
  assert.equal(pieces.count, 1);
  assert.equal('#' + (pieces.material as THREE.MeshStandardMaterial).color.getHexString(),
               WORLD_COLORS.pieceConfirmed);
  const mat = new THREE.Matrix4();
  pieces.getMatrixAt(0, mat);
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  mat.decompose(pos, quat, scale);
  assert.ok(Math.abs(pos.x - 3.5) < 1e-5);
  assert.ok(Math.abs(pos.y - 2.0) < 1e-5);
  assert.ok(Math.abs(scale.x - 0.075) < 1e-5);

  const blueRobot = withMeta.getObjectByName('world-robot-11') as THREE.Group;
  assert.ok(blueRobot);
  assert.ok(Math.abs(blueRobot.rotation.z - 0.75) < 1e-6);
  assert.ok(blueRobot.getObjectByName('world-robot-chevron-11'));

  const redRobot = withMeta.getObjectByName('world-robot-12') as THREE.Group;
  assert.ok(redRobot);
  assert.ok(Math.abs(redRobot.rotation.z - (-1.2)) < 1e-6);

  const objective = withMeta.getObjectByName('world-objective-15') as THREE.Group;
  assert.ok(objective);
  assert.ok(Math.abs(objective.position.z - 1.5) < 1e-6);

  // Velocity vectors exist only when speed > 0.05 m/s (tracks 10 and 12, not 11 or 15).
  assert.ok(withMeta.getObjectByName('world-velocity-10'));
  assert.equal(withMeta.getObjectByName('world-velocity-11'), undefined);
  assert.ok(withMeta.getObjectByName('world-velocity-12'));
  assert.equal(withMeta.getObjectByName('world-velocity-15'), undefined);

  // Track ID sprites exist for all 4 objects.
  for (const id of [10, 11, 12, 15]) {
    const sprite = withMeta.getObjectByName(`track-id-${id}`) as THREE.Sprite;
    assert.ok(sprite instanceof THREE.Sprite);
    assert.equal(sprite.userData.label, `#${id}`);
  }
  disposeObject3D(withMeta);

  // When showMeta is false, velocity arrows and Track ID sprites are omitted.
  const withoutMeta = buildWorldObjectsGroup(world, {showMeta: false, stale: false});
  assert.equal(withoutMeta.getObjectByName('world-velocity-10'), undefined);
  assert.equal(withoutMeta.getObjectByName('track-id-10'), undefined);
  disposeObject3D(withoutMeta);
});

// REQ-DEV-56
test('disposeObject3D and TrackBadgePool dispose all Three.js geometries, materials, and textures without leaks', () => {
  const world = readWorldState(makeWorldSnapshot());
  const group = buildWorldObjectsGroup(world, {showMeta: true, stale: false});

  const geos = new Set<THREE.BufferGeometry>();
  const mats = new Set<THREE.Material>();
  const texs = new Set<THREE.Texture>();
  const instanced = new Set<THREE.InstancedMesh>();
  let geoDisposeCount = 0;
  let matDisposeCount = 0;
  let texDisposeCount = 0;
  let instDisposeCount = 0;

  group.traverse(o => {
    if (o instanceof THREE.InstancedMesh) {
      instanced.add(o);
      const orig = o.dispose.bind(o);
      o.dispose = () => { instDisposeCount++; return orig(); };
    }
    if (o instanceof THREE.Mesh || o instanceof THREE.LineSegments) {
      if (!geos.has(o.geometry)) {
        geos.add(o.geometry);
        const orig = o.geometry.dispose.bind(o.geometry);
        o.geometry.dispose = () => { geoDisposeCount++; orig(); };
      }
      const m = o.material as THREE.Material;
      if (!mats.has(m)) {
        mats.add(m);
        const orig = m.dispose.bind(m);
        m.dispose = () => { matDisposeCount++; orig(); };
      }
    }
    if (o instanceof THREE.Sprite) {
      const m = o.material;
      if (!mats.has(m)) {
        mats.add(m);
        const orig = m.dispose.bind(m);
        m.dispose = () => { matDisposeCount++; orig(); };
      }
      if (m.map && !texs.has(m.map)) {
        texs.add(m.map);
        const orig = m.map.dispose.bind(m.map);
        m.map.dispose = () => { texDisposeCount++; orig(); };
      }
    }
  });

  disposeObject3D(group);
  assert.equal(geoDisposeCount, geos.size);
  assert.equal(matDisposeCount, mats.size);
  assert.equal(texDisposeCount, texs.size);
  assert.equal(instDisposeCount, instanced.size);

  // TrackBadgePool reuses textures for steady IDs and disposes retired IDs.
  const pool = new TrackBadgePool();
  const t10a = pool.acquire(10);
  const t10b = pool.acquire(10);
  assert.equal(t10a, t10b);
  let retiredDisposed = 0;
  const t99 = pool.acquire(99);
  const origT99Dispose = t99.dispose.bind(t99);
  t99.dispose = () => { retiredDisposed++; origT99Dispose(); };
  pool.prune(new Set([10]));
  assert.equal(retiredDisposed, 1);
  assert.equal(pool.size, 1);

  const gPooled = buildWorldObjectsGroup(world, {showMeta: true, badgePool: pool});
  disposeObject3D(gPooled);
  assert.equal(pool.size, 4);
  pool.dispose();
  assert.equal(pool.size, 0);
});

// REQ-DEV-56, REQ-SAFE-35
test('Pose3dPanel renders World and IDs & Vel toggles, World tracked HUD pill, and 6-DoF Pose3d RPY', () => {
  const parsedDefaults = parsePose3dConfig({});
  assert.deepEqual(parsedDefaults, pose3dPanel.defaultConfig);
  assert.equal(parsedDefaults.layers.world, true);
  // Labels and camera cones start off so they do not cover the robot.
  assert.equal(parsedDefaults.layers.worldMeta, false);
  assert.equal(parsedDefaults.layers.vision, false);

  const parsedCustom = parsePose3dConfig({layers: {world: false, worldMeta: true}});
  assert.equal(parsedCustom.layers.world, false);
  assert.equal(parsedCustom.layers.worldMeta, true);

  const renderWithSnap = (snap: Snapshot, clock_ns: string) => renderToStaticMarkup(
      createElement(StudioProvider, {
        studio: createStaticStudio({
          frames: [snap],
          playback: {cursor_ns: snap.timestamp_ns, clock_ns, connection: 'live'}
        }),
        children: createElement(pose3dPanel.component, {
          config: pose3dPanel.defaultConfig,
          setConfig: () => {},
          instanceId: 'pose3d-world-test'
        })
      }));

  // Valid fresh world state + 6-DoF EgoPose3d tilt (with flat 2D frame chassis).
  const okHtml = renderWithSnap(
      makeWorldSnapshot({
        'ego_pose3d/state/valid': 1,
        'ego_pose3d/state/attitude_valid': 1,
        'ego_pose3d/state/altitude_valid': 1,
        'ego_pose3d/state/x_m': 2.0,
        'ego_pose3d/state/y_m': 1.5,
        'ego_pose3d/state/z_m': 0.24,
        'ego_pose3d/state/roll_rad': 0.1745329,
        'ego_pose3d/state/pitch_rad': -0.0872665,
        'ego_pose3d/state/yaw_rad': 0.4
      }),
      '2000000000');

  assert.match(okHtml, />World<\/button>/);
  assert.match(okHtml, />IDs &amp; Vel<\/button>/);
  assert.match(okHtml, /World: 4 tracked/);
  assert.match(okHtml, /data-tone="good"/);
  assert.match(okHtml, /\+0\.24 m/);
  assert.match(okHtml, /\+10\.0° \/ -5\.0°/);

  // Invalid world state (`valid = 0`) renders stale HUD pill.
  const invalidWorldHtml = renderWithSnap(makeWorldSnapshot({}, 0), '2000000000');
  assert.match(invalidWorldHtml, /World: 4 tracked · stale/);
  assert.match(invalidWorldHtml, /data-tone="warn"/);

  // Timed-out snapshot clock renders stale HUD pill even when valid = 1.
  const staleClockHtml = renderWithSnap(makeWorldSnapshot({}, 1), '6000000000');
  assert.match(staleClockHtml, /World: 4 tracked · stale/);
  assert.match(staleClockHtml, /data-tone="warn"/);
});

// REQ-DEV-56
test('WorldObjectsPool reuses Three.js objects across ticks, skips unchanged updates, and disposes retired/unmounted entries', () => {
  const pool = new WorldObjectsPool();
  const snap1 = makeWorldSnapshot();
  const world1 = readWorldState(snap1);

  assert.equal(pool.update(world1, {showMeta: true, stale: false}), true);
  assert.equal(pool.group.visible, true);

  // Calling again with identical values is a zero-dirty no-op.
  assert.equal(pool.update(readWorldState(snap1), {showMeta: true, stale: false}), false);

  const blueRobot1 = pool.group.getObjectByName('world-robot-11') as THREE.Group;
  const vel10_1 = pool.group.getObjectByName('world-velocity-10') as THREE.Group;
  const sprite11_1 = pool.group.getObjectByName('track-id-11') as THREE.Sprite;
  const pieces1 = pool.group.getObjectByName('world-game-pieces-confirmed') as THREE.InstancedMesh;
  const tex11_1 = sprite11_1.material.map;
  assert.ok(blueRobot1 && vel10_1 && sprite11_1 && pieces1 && tex11_1);

  // Update positions, yaw, and velocity on tick 2: exact same Three.js objects & textures reused.
  const snap2 = makeWorldSnapshot({
    'world/state/objects/0/x_m': 4.1,
    'world/state/objects/0/vx_mps': 2.0,
    'world/state/objects/1/x_m': 5.5,
    'world/state/objects/1/yaw_rad': 1.25
  });
  assert.equal(pool.update(readWorldState(snap2), {showMeta: true, stale: false}), true);
  assert.equal(pool.group.getObjectByName('world-robot-11'), blueRobot1);
  assert.equal(pool.group.getObjectByName('world-velocity-10'), vel10_1);
  assert.equal(pool.group.getObjectByName('track-id-11'), sprite11_1);
  assert.equal(pool.group.getObjectByName('world-game-pieces-confirmed'), pieces1);
  assert.equal(sprite11_1.material.map, tex11_1);
  assert.ok(Math.abs(blueRobot1.position.x - 5.5) < 1e-6);
  assert.ok(Math.abs(blueRobot1.rotation.z - 1.25) < 1e-6);

  // Toggling showMeta hides velocity arrows and badges without reallocating them.
  assert.equal(pool.update(readWorldState(snap2), {showMeta: false, stale: false}), true);
  assert.equal(vel10_1.visible, false);
  assert.equal(sprite11_1.visible, false);
  assert.equal(pool.update(readWorldState(snap2), {showMeta: true, stale: false}), true);
  assert.equal(vel10_1.visible, true);
  assert.equal(sprite11_1.visible, true);
  assert.equal(pool.group.getObjectByName('track-id-11'), sprite11_1);

  // Removing a track disposes its retired texture and velocity geometry immediately.
  let retiredTexDisposed = 0;
  const origTexDispose = tex11_1.dispose.bind(tex11_1);
  tex11_1.dispose = () => { retiredTexDisposed++; origTexDispose(); };
  const snapOnlyPiece = makeWorldSnapshot({'world/state/object_count': 1});
  assert.equal(pool.update(readWorldState(snapOnlyPiece), {showMeta: true, stale: false}), true);
  assert.equal(retiredTexDisposed, 1);
  assert.equal(pool.group.getObjectByName('world-robot-11'), undefined);
  assert.equal(pool.group.getObjectByName('track-id-11'), undefined);
  assert.equal(pool.badgePool.size, 1);

  // TrackBadgePool recreates texture only when label or color actually changes.
  const t10Default = pool.badgePool.acquire(10);
  const t10Same = pool.badgePool.acquire(10, '#10', '#48e1cf');
  assert.equal(t10Same, t10Default);
  let oldT10Disposed = 0;
  const origT10Dispose = t10Default.dispose.bind(t10Default);
  t10Default.dispose = () => { oldT10Disposed++; origT10Dispose(); };
  const t10Renamed = pool.badgePool.acquire(10, '#10*', '#f59e0b');
  assert.notEqual(t10Renamed, t10Default);
  assert.equal(oldT10Disposed, 1);

  // Unavailable world hides root group and clears active entries.
  assert.equal(pool.update(readWorldState(null), {showMeta: true, stale: false}), true);
  assert.equal(pool.group.visible, false);
  assert.equal(pool.activeEntryCount, 0);
  assert.equal(pool.badgePool.size, 0);

  pool.dispose();
  // Calling update after dispose is a safe no-op.
  assert.equal(pool.update(world1, {showMeta: true, stale: false}), false);
});

// REQ-DEV-56: When live MuJoCo GamePiecesMesh is active, WorldObjectsMesh
// renders tracked game pieces as a translucent outer halo (radius * 1.12,
// depthWrite: false) so perceived tracks never Z-fight with sim-truth balls.
test('WorldObjectsPool and buildWorldObjectsGroup render translucent 1.12x halo when simPiecesActive is true', () => {
  const world = readWorldState(makeWorldSnapshot());
  const built = buildWorldObjectsGroup(world, {
    showMeta: false,
    stale: false,
    simPiecesActive: true
  });
  const builtMesh = built.getObjectByName('world-game-pieces-confirmed') as THREE.InstancedMesh;
  const builtMat = builtMesh.material as THREE.MeshStandardMaterial;
  assert.equal(builtMat.transparent, true);
  assert.equal(builtMat.depthWrite, false);
  assert.equal(builtMat.opacity, PIECE_HALO_CONFIRMED_OPACITY);
  const mat = new THREE.Matrix4();
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  builtMesh.getMatrixAt(0, mat);
  mat.decompose(pos, quat, scale);
  assert.ok(Math.abs(scale.x - 0.075 * PIECE_HALO_RADIUS_SCALE) < 1e-5);
  disposeObject3D(built);

  const pool = new WorldObjectsPool();
  assert.equal(pool.update(world, {showMeta: false, stale: false, simPiecesActive: true}), true);
  const poolMesh = pool.group.getObjectByName('world-game-pieces-confirmed') as THREE.InstancedMesh;
  const poolMat = poolMesh.material as THREE.MeshStandardMaterial;
  assert.equal(poolMat.transparent, true);
  assert.equal(poolMat.depthWrite, false);
  poolMesh.getMatrixAt(0, mat);
  mat.decompose(pos, quat, scale);
  assert.ok(Math.abs(scale.x - 0.075 * PIECE_HALO_RADIUS_SCALE) < 1e-5);
  pool.dispose();
});

// REQ-DEV-56: WorldObjectsPool applies 250 ms Confirmed->Coasted hysteresis
// (preventing opacity strobing) and 250 ms transient-absence grace (preventing
// Canvas2D texture/pool teardown on a 1-tick absent channel).
test('WorldObjectsPool applies 250 ms coasting hysteresis and absent-channel grace without disposing pools', () => {
  assert.equal(WORLD_COAST_HYSTERESIS_MS, 250);
  assert.equal(WORLD_ABSENT_GRACE_MS, 250);
  const pool = new WorldObjectsPool();
  const confirmedSnap = makeWorldSnapshot();
  const coastedSnap = makeWorldSnapshot({
    'world/state/objects/0/tracking_state': WORLD_TRACKING_STATE.Coasted
  });

  // t = 1000 ms: Confirmed piece #10 enters confirmed mesh.
  assert.equal(pool.update(readWorldState(confirmedSnap), {showMeta: true, nowMs: 1000}), true);
  const confirmedMesh = pool.group.getObjectByName('world-game-pieces-confirmed') as THREE.InstancedMesh;
  const tentativeMesh = pool.group.getObjectByName('world-game-pieces-tentative') as THREE.InstancedMesh;
  const robot11 = pool.group.getObjectByName('world-robot-11');
  const sprite11 = pool.group.getObjectByName('track-id-11') as THREE.Sprite;
  const tex11 = sprite11.material.map!;
  assert.equal(confirmedMesh.count, 1);
  assert.equal(tentativeMesh.count, 0);

  // t = 1050 ms and t = 1200 ms (< 250 ms): Coasted piece stays confirmed (zero strobing).
  pool.update(readWorldState(coastedSnap), {showMeta: true, nowMs: 1050});
  assert.equal(confirmedMesh.count, 1);
  assert.equal(tentativeMesh.count, 0);
  pool.update(readWorldState(coastedSnap), {showMeta: true, nowMs: 1200});
  assert.equal(confirmedMesh.count, 1);
  assert.equal(tentativeMesh.count, 0);

  // Brief recovery to Confirmed resets coast timer.
  pool.update(readWorldState(confirmedSnap), {showMeta: true, nowMs: 1220});
  pool.update(readWorldState(coastedSnap), {showMeta: true, nowMs: 1240});
  pool.update(readWorldState(coastedSnap), {showMeta: true, nowMs: 1450});
  assert.equal(confirmedMesh.count, 1, 'coasted < 250 ms after re-confirmation stays confirmed');

  // Sustained Coasted >= 250 ms (1240 -> 1500 ms) transitions cleanly to tentative mesh.
  pool.update(readWorldState(coastedSnap), {showMeta: true, nowMs: 1500});
  assert.equal(confirmedMesh.count, 0);
  assert.equal(tentativeMesh.count, 1);

  // Transient absent `/world/state` (< 250 ms) holds pool & Canvas2D textures intact.
  let texDisposed = 0;
  const origDispose = tex11.dispose.bind(tex11);
  tex11.dispose = () => { texDisposed++; origDispose(); };
  assert.equal(pool.update(readWorldState(null), {showMeta: true, nowMs: 1520}), false);
  assert.equal(pool.update(readWorldState(null), {showMeta: true, nowMs: 1720}), false);
  assert.equal(pool.group.visible, true);
  assert.equal(pool.group.getObjectByName('world-robot-11'), robot11);
  assert.equal(texDisposed, 0);

  // Sustained absence >= 250 ms (1520 -> 1780 ms) hides and prunes cleanly.
  assert.equal(pool.update(readWorldState(null), {showMeta: true, nowMs: 1780}), true);
  assert.equal(pool.group.visible, false);
  assert.equal(pool.activeEntryCount, 0);
  assert.equal(texDisposed, 1);
  pool.dispose();
});
