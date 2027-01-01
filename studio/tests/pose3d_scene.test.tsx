// Unit and SSR tests for Studio's 3D Viewport scene, 6-DoF pose, swerve wheel
// contacts, vision FOV/AprilTag overlays, and recorded `/sim/scene.json`
// loading (REQ-DEV-56, REQ-SAFE-35).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {createElement} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';
import * as THREE from 'three';

import type {Snapshot} from '../src/core';
import {
  createPoseOverlay,
  discoverArbitraryPoses,
  POSE_OVERLAY_PALETTE,
  type PoseOverlayConfig
} from '../src/data/arbitrary_poses';
import type {ChannelInfo, Series} from '../src/data/types';
import {EMPTY_TIMELINE, RecordedSource} from '../src/data/recorded';
import {fetchSimScene, type FetchLike, type ReviewBounds} from '../src/data/review';
import {
  countVisibleTags,
  decodeTagMask,
  isTagVisibleInMask,
  MAX_SIM_SCENE_BYTES,
  normalForceHeightM,
  parseSimScene,
  POSE_SOURCE_GRACE_SEC,
  readVisionVisibility,
  readWheelContacts,
  resolveViewportPoses,
  simChassisPose,
  simSceneUrl,
  tagVisibleCameraIds,
  ViewportPoseStabilizer,
  wheelSlipColor,
  wheelSlipSeverity,
  type SimScene
} from '../src/data/sim_scene';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {
  CANVAS_GL_OPTIONS,
  createCoalescedInvalidator,
  parsePose3dConfig,
  pose3dPanel,
  SCENE_REDRAW_INTERVAL_MS,
  stepChaseCamera,
  structuralSceneRevision,
  syncStructuralRedraw,
  type Pose3dLayers,
  type StructuralSceneInput
} from '../src/panels/pose3d';
import {
  ARBITRARY_POSE_TRAIL_MAX_POINTS,
  ARBITRARY_POSE_TRAIL_SECONDS,
  ArbitraryPosesPool,
  collectTrailChannels,
  FLAT_OVERLAY_Z_LIFT_M,
  INVALID_OPACITY_SCALE
} from '../src/panels/pose3d/arbitrary_poses_3d';
import {
  FLOOR_SLAB_CENTER_Z_M,
  FLOOR_SLAB_HEIGHT_M,
  FLOOR_SLAB_TOP_OFFSET_M
} from '../src/panels/pose3d/floor';
import {
  bindRobotMechanisms,
  hasArticulatedWheelBindings
} from '../src/panels/pose3d/robot_mechanisms';
import {SwerveSmoothState} from '../src/panels/pose3d/live_interpolator';
import {cameraRigSnapKey} from '../src/panels/pose3d/scene_controller';
import {shouldRenderProceduralSwerveWheels} from '../src/panels/pose3d/robot_model';
import {
  autoLoadBridgeFieldGlb,
  disposeFieldModel,
  FIELD_MODEL_ROTATION_X,
  FieldModelLoader,
  shouldRenderSimFieldScene
} from '../src/panels/pose3d/field_model';
import {
  buildFieldSceneGroup,
  buildGeomGeometry,
  cameraPresetView,
  robotCameraView,
  quatFromWxyz
} from '../src/panels/pose3d/scene_geometry';
import {
  advanceWheelSpins,
  buildPoseGhostGroup,
  buildRobotBodyGroup,
  buildSwerveModulesGroup,
  resolveRobotGeometry,
  setSwerveWheelMeshesVisible,
  updatePoseGhostKind,
  updateRobotBodyStale,
  updateSwerveModulesGroup
} from '../src/panels/pose3d/swerve_robot';
import {
  buildCameraFrustumGeometry,
  buildCamerasGroup,
  buildTagsGroup,
  TAG_PLATE_NORMAL_OFFSET_M,
  TAG_PLATE_THICKNESS_M,
  TAG_TONE_COLORS,
  tagVisualTone,
  updateCamerasVisibility,
  updateTagsVisibility
} from '../src/panels/pose3d/vision_overlay';

const SAMPLE_SCENE_JSON = JSON.stringify({
  version: 1,
  field: {
    length_m: 12.0,
    width_m: 6.0,
    geoms: [
      {
        name: 'wall_north',
        kind: 'box',
        pos_m: [6.0, 6.0, 0.5],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        size_m: [6.0, 0.05, 0.5],
        rgba: [0.35, 0.42, 0.48, 0.85]
      },
      {
        name: 'post_cyl',
        kind: 'cylinder',
        pos_m: [4.0, 4.0, 0.6],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        size_m: [0.15, 0.6, 0.0],
        rgba: [0.5, 0.5, 0.5, 1.0]
      },
      {
        name: 'bumper_cap',
        kind: 'capsule',
        pos_m: [5.0, 2.0, 0.5],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        size_m: [0.1, 0.4, 0.0],
        rgba: [0.6, 0.4, 0.3, 1.0]
      },
      {
        name: 'marker_ball',
        kind: 'sphere',
        pos_m: [6.0, 3.0, 0.2],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        size_m: [0.2, 0.0, 0.0],
        rgba: [0.9, 0.7, 0.2, 1.0]
      }
    ]
  },
  robot: {
    frame_m: [0.6858, 0.6858, 0.12],
    bumper_m: [0.85, 0.85, 0.14],
    bumper_z_m: 0.10,
    wheel_radius_m: 0.0508,
    wheel_width_m: 0.038,
    modules: [
      {name: 'fl', pos_m: [0.273, 0.273, 0.0508]},
      {name: 'fr', pos_m: [0.273, -0.273, 0.0508]},
      {name: 'bl', pos_m: [-0.273, 0.273, 0.0508]},
      {name: 'br', pos_m: [-0.273, -0.273, 0.0508]}
    ]
  },
  cameras: [
    {
      name: 'front_left_camera',
      camera_id: 0,
      pos_m: [0.30, 0.25, 0.28],
      rpy_rad: [0.0, -0.26, 0.0],
      hfov_rad: 1.35,
      vfov_rad: 0.90,
      max_range_m: 5.5
    }
  ],
  tags: [
    {
      id: 1,
      pos_m: [11.95, 3.0, 1.3],
      quat_wxyz: [0.0, 0.0, 0.0, 1.0],
      size_m: 0.1651
    },
    {
      id: 54,
      pos_m: [0.04, 3.0, 1.3],
      quat_wxyz: [1.0, 0.0, 0.0, 0.0],
      size_m: 0.1651
    },
    {
      id: 64,
      pos_m: [6.0, 0.04, 1.3],
      quat_wxyz: [0.7071068, 0.0, 0.0, 0.7071068],
      size_m: 0.1651
    }
  ]
});

function makeSnapshot(
    channels: Record<string, number>,
    exact: Record<string, string> = {},
    chassis = {x: 4, y: 3, z: 0.05, roll: 0.04, pitch: -0.06, yaw: 0.5}): Snapshot {
  const kinds: Record<string, ChannelKind> = {};
  for (const k of Object.keys(exact)) kinds[k] = ChannelKind.UInt;
  return {
    stream_id: '1',
    sequence_id: '10',
    timestamp_ns: '2000000000',
    dictionary_id: 1,
    chassis,
    channels,
    exact,
    kinds,
    units: {},
    labels: {}
  };
}

// REQ-DEV-56
test('parseSimScene parses valid full and partial scenes and rejects malformed/oversized input', () => {
  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  assert.equal(scene.version, 1);
  assert.equal(scene.field.length_m, 12.0);
  assert.equal(scene.field.geoms.length, 4);
  assert.equal(scene.robot?.modules.length, 4);
  assert.equal(scene.cameras.length, 1);
  assert.equal(scene.tags.length, 3);

  // Partial scene with optional robot/cameras/tags/geoms omitted succeeds cleanly.
  const minimal = parseSimScene(JSON.stringify({
    version: 1,
    field: {length_m: 12, width_m: 6}
  }));
  assert.equal(minimal.robot, null);
  assert.deepEqual(minimal.field.geoms, []);
  assert.deepEqual(minimal.cameras, []);
  assert.deepEqual(minimal.tags, []);

  // Oversized (> 256 KiB) rejected before JSON parse.
  assert.throws(
      () => parseSimScene(' '.repeat(MAX_SIM_SCENE_BYTES + 1)),
      /document too large/);

  // Malformed payloads fail cleanly with descriptive errors.
  for (const bad of [
    '{not json',
    JSON.stringify({version: 2, field: {length_m: 10, width_m: 5}}),
    JSON.stringify({version: 1, field: {length_m: 0, width_m: 5}}),
    JSON.stringify({
      version: 1,
      field: {
        length_m: 10, width_m: 5,
        geoms: [{name: 'x', kind: 'cone', pos_m: [0, 0, 0], quat_wxyz: [1, 0, 0, 0], size_m: [1, 1, 1], rgba: [1, 1, 1, 1]}]
      }
    }),
    JSON.stringify({
      version: 1,
      field: {
        length_m: 10, width_m: 5,
        geoms: [{name: 'x', kind: 'box', pos_m: [0, 0, 0], quat_wxyz: [0, 0, 0, 0], size_m: [1, 1, 1], rgba: [1, 1, 1, 1]}]
      }
    }),
    JSON.stringify({
      version: 1,
      field: {length_m: 10, width_m: 5},
      cameras: [{name: 'c', camera_id: 0, pos_m: [0, 0, 0], rpy_rad: [0, 0, 0], hfov_rad: 3.5, vfov_rad: 1, max_range_m: 4}]
    }),
    JSON.stringify({
      version: 1,
      field: {length_m: 10, width_m: 5},
      tags: [{id: 0, pos_m: [1, 1, 1], quat_wxyz: [1, 0, 0, 0], size_m: 0.16}]
    })
  ]) {
    assert.throws(() => parseSimScene(bad), /Invalid sim scene/);
  }

  assert.equal(simSceneUrl('ws://127.0.0.1:5800/telemetry'), 'http://127.0.0.1:5800/sim/scene.json');
  assert.equal(simSceneUrl('wss://robot.local:5800/telemetry'), 'https://robot.local:5800/sim/scene.json');
  assert.equal(simSceneUrl('http://127.0.0.1:5800'), null);
});

// REQ-DEV-56
test('scene geometry transforms MuJoCo Z-up primitives and wxyz quaternions accurately and disposes cleanly', () => {
  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  // 90 deg CCW about +Z: w = cos(45), z = sin(45) -> rotates +X to +Y.
  const qz90 = quatFromWxyz([Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
  const rotated = new THREE.Vector3(1, 0, 0).applyQuaternion(qz90);
  assert.ok(Math.abs(rotated.x) < 1e-6);
  assert.ok(Math.abs(rotated.y - 1) < 1e-6);
  assert.ok(Math.abs(rotated.z) < 1e-6);

  // MuJoCo cylinder [radius=0.15, half_len=0.6] aligns its long axis with +Z, not +Y.
  const cylGeo = buildGeomGeometry(scene.field.geoms[1]);
  cylGeo.computeBoundingBox();
  const cylSize = new THREE.Vector3();
  cylGeo.boundingBox!.getSize(cylSize);
  assert.ok(Math.abs(cylSize.z - 1.2) < 1e-4, `cylinder Z extent=${cylSize.z}`);
  assert.ok(Math.abs(cylSize.x - 0.3) < 1e-4, `cylinder X extent=${cylSize.x}`);
  assert.ok(Math.abs(cylSize.y - 0.3) < 1e-4, `cylinder Y extent=${cylSize.y}`);
  cylGeo.dispose();

  // MuJoCo capsule [radius=0.1, half_len=0.4] aligns total 1.0 m height along +Z.
  const capGeo = buildGeomGeometry(scene.field.geoms[2]);
  capGeo.computeBoundingBox();
  const capSize = new THREE.Vector3();
  capGeo.boundingBox!.getSize(capSize);
  assert.ok(Math.abs(capSize.z - 1.0) < 1e-3, `capsule Z extent=${capSize.z}`);
  assert.ok(Math.abs(capSize.x - 0.2) < 1e-3, `capsule X extent=${capSize.x}`);
  capGeo.dispose();

  // Field scene group disposes every mesh/line geometry and material once.
  const group = buildFieldSceneGroup(scene.field);
  assert.equal(group.children.length, 4);
  let disposedGeos = 0;
  let disposedMats = 0;
  group.traverse(o => {
    if (o instanceof THREE.Mesh || o instanceof THREE.LineSegments) {
      const g = o.geometry;
      const origG = g.dispose.bind(g);
      g.dispose = () => { disposedGeos++; origG(); };
      const m = o.material as THREE.Material;
      const origM = m.dispose.bind(m);
      m.dispose = () => { disposedMats++; origM(); };
    }
  });
  disposeFieldModel(group);
  assert.equal(disposedGeos, 5);  // 4 geoms + 1 box EdgesGeometry
  assert.equal(disposedMats, 5);

  // Camera presets place Chase behind robot heading +X.
  const chase = cameraPresetView('chase', [8, 4], 16, {x: 5, y: 2, z: 0.1, roll: 0, pitch: 0, yaw: 0});
  assert.ok(chase.position[0] < 5 && chase.target[0] > 5);
  assert.ok(chase.position[2] > 1.5);

  // The robot view frames the origin at arm's length, whatever the field size.
  const side = robotCameraView('side');
  assert.deepEqual(side.target.slice(0, 2), [0, 0]);
  assert.ok(side.position[1] < -1 && side.position[0] === 0, 'side looks along +Y');
  assert.ok(robotCameraView('front').position[0] > 1, 'front faces the robot');
});

// REQ-DEV-56
test('wheel contact telemetry decodes slash-flattened channels, slip severity, spin integration, and load bars', () => {
  assert.equal(readWheelContacts(null).available, false);
  assert.equal(readWheelContacts(makeSnapshot({})).available, false);

  const snap = makeSnapshot({
    'sim/state/wheels/wheel_count': 4,
    'sim/state/wheels/steer_rad/0': 0.5,
    'sim/state/wheels/wheel_speed_rps/0': 2.0,
    'sim/state/wheels/normal_force_n/0': 160,
    'sim/state/wheels/slip_mps/0': 0.1,
    'sim/state/wheels/steer_rad/1': -0.5,
    'sim/state/wheels/wheel_speed_rps/1': 2.0,
    'sim/state/wheels/normal_force_n/1': 260,
    'sim/state/wheels/slip_mps/1': 0.45,
    'sim/state/wheels/steer_rad/2': 0.25,
    'sim/state/wheels/wheel_speed_rps/2': -1.0,
    'sim/state/wheels/normal_force_n/2': 2.0,
    'sim/state/wheels/slip_mps/2': -1.1,
    'sim/state/wheels/steer_rad/3': 0.0,
    'sim/state/wheels/wheel_speed_rps/3': 0.0,
    'sim/state/wheels/normal_force_n/3': 140,
    'sim/state/wheels/slip_mps/3': 0.0
  });
  const wheels = readWheelContacts(snap);
  assert.equal(wheels.available, true);
  assert.equal(wheels.wheel_count, 4);
  assert.equal(wheels.wheels[0].severity, 'neutral');
  assert.equal(wheels.wheels[1].severity, 'warn');
  assert.equal(wheels.wheels[2].severity, 'slip');
  assert.equal(wheelSlipSeverity(0.24), 'neutral');
  assert.equal(wheelSlipSeverity(0.25), 'warn');
  assert.equal(wheelSlipSeverity(0.75), 'slip');
  assert.ok(normalForceHeightM(150) > 0.2);
  assert.equal(normalForceHeightM(0), 0);

  // Spin integration advances smoothly and clamps huge timeline jumps.
  const spins = advanceWheelSpins([0, 0, 0, 0], wheels.wheels, 0.1);
  assert.ok(Math.abs(spins[0] - 2.0 * 2 * Math.PI * 0.1) < 1e-6);

  // Swerve Three.js group mutates in place and disposes cleanly.
  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  const robotGeom = resolveRobotGeometry(scene.robot);
  const modGroup = buildSwerveModulesGroup(robotGeom);
  updateSwerveModulesGroup(modGroup, wheels, spins, false, true);
  const flSteer = modGroup.getObjectByName('steer-fl')!;
  const flWheel = modGroup.getObjectByName('wheel-fl')!;
  assert.ok(Math.abs(flSteer.rotation.z - 0.5) < 1e-6);
  assert.ok(Math.abs(flWheel.rotation.y - spins[0]) < 1e-6);
  const blForce = modGroup.getObjectByName('force-bl') as THREE.Mesh;
  assert.equal(blForce.visible, true);
  assert.equal('#' + (blForce.material as THREE.MeshStandardMaterial).color.getHexString(), '#ff778b');
  assert.equal(wheelSlipColor('slip'), '#ff5c72');

  disposeFieldModel(modGroup);
  const body = buildRobotBodyGroup(robotGeom, false);
  const ghost = buildPoseGhostGroup(robotGeom, 'estimate');
  disposeFieldModel(body);
  disposeFieldModel(ghost);
});

// REQ-DEV-56
test('vision visibility decodes full 64-bit u64 bitmasks (tag IDs 1..64) losslessly and colors frustums/tags', () => {
  // Bit 0 (tag 1), bit 52 (tag 53), bit 53 (tag 54, past 2^53!), bit 63 (tag 64).
  const highMask = (1n << 0n) | (1n << 52n) | (1n << 53n) | (1n << 63n);
  const snap = makeSnapshot(
      {
        'sim/state/vision/camera_count': 2,
        'sim/state/vision/tag_count': 64,
        'sim/state/vision/camera_id/0': 0,
        'sim/state/vision/visible_tag_mask/0': Number(highMask),
        'sim/state/vision/camera_id/1': 1,
        'sim/state/vision/visible_tag_mask/1': 2  // bit 1 -> tag 2 (safe integer fallback, no exact)
      },
      {
        'sim/state/vision/visible_tag_mask/0': highMask.toString()
      });

  assert.equal(decodeTagMask(snap, 'sim/state/vision/visible_tag_mask/0'), highMask);
  assert.equal(decodeTagMask(snap, 'sim/state/vision/visible_tag_mask/1'), 2n);

  const vision = readVisionVisibility(snap);
  assert.equal(vision.available, true);
  assert.equal(vision.camera_count, 2);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 1), true);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 2), true);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 3), false);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 53), true);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 54), true);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 64), true);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 0), false);
  assert.equal(isTagVisibleInMask(vision.any_visible_mask, 65), false);
  assert.deepEqual(tagVisibleCameraIds(vision, 54), [0]);
  assert.deepEqual(tagVisibleCameraIds(vision, 2), [1]);

  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  assert.equal(countVisibleTags(vision, scene.tags), 3);  // tags 1, 54, 64
  assert.equal(tagVisualTone(1, vision), 'visible');
  assert.equal(tagVisualTone(7, vision), 'occluded');
  assert.equal(tagVisualTone(1, readVisionVisibility(null)), 'unknown');

  // Camera frustum geometry places far plane at +max_range_m with expected tan(fov/2).
  const frustum = buildCameraFrustumGeometry(scene.cameras[0]);
  frustum.computeBoundingBox();
  assert.ok(Math.abs(frustum.boundingBox!.max.x - 5.5) < 1e-4);
  assert.ok(Math.abs(frustum.boundingBox!.max.y - 5.5 * Math.tan(1.35 / 2)) < 1e-4);
  assert.ok(Math.abs(frustum.boundingBox!.max.z - 5.5 * Math.tan(0.90 / 2)) < 1e-4);
  frustum.dispose();

  // Cameras and tags update materials in place without rebuilding geometry.
  const camGroup = buildCamerasGroup(scene.cameras, readVisionVisibility(null));
  const tagGroup = buildTagsGroup(scene.tags, readVisionVisibility(null));
  updateCamerasVisibility(camGroup, vision);
  updateTagsVisibility(tagGroup, vision);
  const tag1 = tagGroup.getObjectByName('tag-1')!;
  const plate1 = tag1.children[0] as THREE.Mesh;
  assert.equal('#' + (plate1.material as THREE.MeshStandardMaterial).color.getHexString(),
               TAG_TONE_COLORS.visible.face);
  disposeFieldModel(camGroup);
  disposeFieldModel(tagGroup);
});

// REQ-DEV-56
test('resolveViewportPoses resolves 6-DoF /sim/state/chassis + 2D estimator ghost and computes pose delta', () => {
  const snap = makeSnapshot({
    'sim/state/chassis/x_m': 5.0,
    'sim/state/chassis/y_m': 3.0,
    'sim/state/chassis/z_m': 0.18,
    'sim/state/chassis/roll_rad': 0.08,
    'sim/state/chassis/pitch_rad': -0.12,
    'sim/state/chassis/yaw_rad': 0.5,
    'pose_estimator/state/pose/x_m': 5.3,
    'pose_estimator/state/pose/y_m': 3.4,
    'pose_estimator/state/pose/yaw_rad': 0.55,
    'pose_estimator/state/valid': 1
  });
  const truth = simChassisPose(snap);
  assert.ok(truth && truth.has3d);
  assert.equal(truth.pose.z, 0.18);

  const poses = resolveViewportPoses(
      {pose: {x: 5.3, y: 3.4, z: 0, roll: 0, pitch: 0, yaw: 0.55}, stale: false},
      snap);
  assert.equal(poses.primary?.source, 'truth');
  assert.equal(poses.primary?.pose.z, 0.18);
  assert.equal(poses.ghost?.kind, 'estimate');
  assert.ok(poses.delta && Math.abs(poses.delta.position_m - 0.5) < 1e-6);
});

// REQ-DEV-56, REQ-SAFE-35
test('fetchSimScene and RecordedSource load /review/<id>/sim/scene.json and 6-DoF recorded chassis pose', async () => {
  const bounds: ReviewBounds = {
    start_ns: '1000000000',
    end_ns: '5000000000',
    origin_wall_ns: '0',
    max_series_values: 262144,
    max_series_channels: 256,
    gaps: [],
    pose_topic: '/sim/state/chassis'
  };

  // Check 200, 404, 413, and malformed JSON status transitions in fetchSimScene.
  const okFetch: FetchLike = async () => new Response(SAMPLE_SCENE_JSON, {status: 200});
  const okRes = await fetchSimScene('http://127.0.0.1:5805', 's1', okFetch);
  assert.equal(okRes.status, 'ready');
  assert.equal(okRes.scene?.tags.length, 3);

  const absentRes = await fetchSimScene('http://127.0.0.1:5805', 's1', async () => new Response('', {status: 404}));
  assert.equal(absentRes.status, 'absent');

  const bigRes = await fetchSimScene('http://127.0.0.1:5805', 's1', async () => new Response('', {status: 413}));
  assert.equal(bigRes.status, 'too_large');

  const badRes = await fetchSimScene('http://127.0.0.1:5805', 's1', async () => new Response('{bad', {status: 200}));
  assert.equal(badRes.status, 'error');
  assert.match(badRes.error, /Invalid sim scene/);

  // RecordedSource.open loads sim/scene.json asynchronously and extracts 6-DoF chassis pose.
  const serverFetch: FetchLike = async (url) => {
    const p = new URL(url).pathname;
    if (p.endsWith('/channels.json')) {
      return new Response(JSON.stringify({
        channels: [
          {name: 'sim/state/chassis/x_m', unit: 'm'},
          {name: 'sim/state/chassis/y_m', unit: 'm'},
          {name: 'sim/state/chassis/z_m', unit: 'm'},
          {name: 'sim/state/chassis/roll_rad', unit: 'rad'},
          {name: 'sim/state/chassis/pitch_rad', unit: 'rad'},
          {name: 'sim/state/chassis/yaw_rad', unit: 'rad'}
        ]
      }), {status: 200});
    }
    if (p.endsWith('/bounds.json')) return new Response(JSON.stringify(bounds), {status: 200});
    if (p.endsWith('/timeline.json')) return new Response(JSON.stringify(EMPTY_TIMELINE), {status: 200});
    if (p.endsWith('/declared.json') || p.endsWith('/manifest.json')) return new Response('', {status: 404});
    if (p.endsWith('/sim/scene.json')) return new Response(SAMPLE_SCENE_JSON, {status: 200});
    if (p.endsWith('/snapshot')) {
      return new Response(JSON.stringify({
        t_ns: '1000000000',
        channels: {
          'sim/state/chassis/x_m': {value: 3.25, sample_ns: '1000000000'},
          'sim/state/chassis/y_m': {value: 2.5, sample_ns: '1000000000'},
          'sim/state/chassis/z_m': {value: 0.14, sample_ns: '1000000000'},
          'sim/state/chassis/roll_rad': {value: 0.05, sample_ns: '1000000000'},
          'sim/state/chassis/pitch_rad': {value: -0.09, sample_ns: '1000000000'},
          'sim/state/chassis/yaw_rad': {value: 1.2, sample_ns: '1000000000'}
        }
      }), {status: 200});
    }
    return new Response('', {status: 404});
  };
  const rec = await RecordedSource.open('http://127.0.0.1:5805', 's1', {fetch: serverFetch});
  // Wait deterministically on source updates (no wall-clock sleep).
  await new Promise<void>(resolve => {
    const check = () => {
      if (rec.simScene.status === 'ready' && rec.chassis() !== null) {
        unsub();
        resolve();
      }
    };
    const unsub = rec.subscribe(check);
    check();
  });
  assert.equal(rec.simScene.status, 'ready');
  assert.equal(rec.simScene.scene?.field.length_m, 12.0);
  const chassis = rec.chassis();
  assert.ok(chassis);
  assert.equal(chassis.pose.x, 3.25);
  assert.equal(chassis.pose.z, 0.14);
  assert.equal(chassis.pose.roll, 0.05);
  assert.equal(chassis.pose.pitch, -0.09);
  assert.equal(chassis.pose.yaw, 1.2);
  rec.close();
});

// REQ-DEV-56
test('Pose3dPanel renders SSR-safely with honest HUD readouts and failure states', () => {
  const scene: SimScene = parseSimScene(SAMPLE_SCENE_JSON);
  assert.deepEqual(parsePose3dConfig({}), pose3dPanel.defaultConfig);
  assert.equal(parsePose3dConfig({camera: 'invalid'}).camera, 'iso');
  assert.equal(parsePose3dConfig({}).view, 'field');
  assert.equal(parsePose3dConfig({view: 'robot'}).view, 'robot');
  assert.equal(parsePose3dConfig({robotCamera: 'chase'}).robotCamera, 'iso');

  const renderPanel = (input: Parameters<typeof createStaticStudio>[0]) =>
      renderToStaticMarkup(createElement(StudioProvider, {
        studio: createStaticStudio(input),
        children: createElement(pose3dPanel.component, {
          config: pose3dPanel.defaultConfig,
          setConfig: () => {},
          instanceId: 'p3d-test'
        })
      }));

  // Healthy 6-DoF + wheels + vision + ready scene.
  const mask1And54 = ((1n << 0n) | (1n << 53n)).toString();
  const okHtml = renderPanel({
    frames: [makeSnapshot(
        {
          'sim/state/chassis/x_m': 4.12,
          'sim/state/chassis/y_m': 2.34,
          'sim/state/chassis/z_m': 0.11,
          'sim/state/chassis/roll_rad': 0.05,
          'sim/state/chassis/pitch_rad': -0.10,
          'sim/state/chassis/yaw_rad': 0.50,
          'pose_estimator/state/pose/x_m': 4.32,
          'pose_estimator/state/pose/y_m': 2.34,
          'pose_estimator/state/pose/yaw_rad': 0.55,
          'pose_estimator/state/valid': 1,
          'sim/state/wheels/wheel_count': 4,
          'sim/state/wheels/slip_mps/0': 0.82,
          'sim/state/vision/camera_count': 1,
          'sim/state/vision/camera_id/0': 0,
          'sim/state/vision/visible_tag_mask/0': Number(mask1And54)
        },
        {'sim/state/vision/visible_tag_mask/0': mask1And54})],
    playback: {cursor_ns: '2000000000', clock_ns: '2000000000', connection: 'live'},
    simScene: {scene, status: 'ready', error: ''}
  });
  assert.match(okHtml, /3D viewport needs a browser/);
  assert.match(okHtml, /4\.12, 2\.34, \+0\.11 m/);
  assert.match(okHtml, /0\.20 m/);
  assert.match(okHtml, /0\.82 m\/s/);
  assert.match(okHtml, /2\/3/);
  assert.match(okHtml, /Scene 4g · 1c · 3t/);

  // The robot view needs no pose or field, but still says when its data is old.
  const renderRobotView = (clock_ns: string) => renderToStaticMarkup(createElement(StudioProvider, {
    studio: createStaticStudio({
      frames: [makeSnapshot({})],
      playback: {cursor_ns: '2000000000', clock_ns, connection: 'live'}
    }),
    children: createElement(pose3dPanel.component, {
      config: parsePose3dConfig({view: 'robot'}),
      setConfig: () => {},
      instanceId: 'p3d-robot'
    })
  }));
  const robotHtml = renderRobotView('2000000000');
  assert.match(robotHtml, /Held in place/);
  assert.doesNotMatch(robotHtml, /Pose unavailable|Robot data STALE|Field Scene|Chase/);
  assert.match(renderRobotView('6000000000'), /Robot data STALE/);

  // 404 absent scene + stale pose never looks healthy.
  const absentStaleHtml = renderPanel({
    frames: [makeSnapshot({})],
    playback: {cursor_ns: '2000000000', clock_ns: '6000000000', connection: 'live'},
    simScene: {scene: null, status: 'absent', error: ''}
  });
  assert.match(absentStaleHtml, /Pose STALE/);
  assert.match(absentStaleHtml, /No sim scene \(404\)/);
  assert.match(absentStaleHtml, /Retry scene/);

  // 413 oversized scene reports explicit alert.
  const bigHtml = renderPanel({
    frames: [],
    playback: {connection: 'live'},
    simScene: {scene: null, status: 'too_large', error: 'Sim scene exceeds 256 KiB limit'}
  });
  assert.match(bigHtml, /Pose unavailable/);
  assert.match(bigHtml, /role="alert"[^>]*>Sim scene exceeds 256 KiB limit/);

  // 6-DoF /sim/state/chassis truth stays live when chassisReading (e.g.
  // /pose_estimator/state) is null/unlocalized or stale.
  const truthOnlySnap = makeSnapshot({
    'sim/state/chassis/x_m': 3.5,
    'sim/state/chassis/y_m': 2.0,
    'sim/state/chassis/z_m': 0.08,
    'sim/state/chassis/roll_rad': 0.04,
    'sim/state/chassis/pitch_rad': -0.05,
    'sim/state/chassis/yaw_rad': 0.25
  });
  const unlocalized = resolveViewportPoses(null, truthOnlySnap, [], '/pose_estimator/state', false);
  assert.ok(unlocalized.primary);
  assert.equal(unlocalized.primary.source, 'truth');
  assert.equal(unlocalized.primary.stale, false);
  assert.equal(unlocalized.primary.pose.z, 0.08);
  assert.equal(unlocalized.ghost, null);

  const staleEst = resolveViewportPoses(
      {pose: {x: 3.4, y: 2.0, z: 0, roll: 0, pitch: 0, yaw: 0.2}, stale: true},
      truthOnlySnap, [], '/pose_estimator/state', false);
  assert.ok(staleEst.primary);
  assert.equal(staleEst.primary.stale, false);
  assert.ok(staleEst.ghost);
});

// REQ-DEV-42, REQ-DEV-56
test('autoLoadBridgeFieldGlb auto-loads /field.glb when advertised, skips when null, and suppresses z-fighting primitives', async () => {
  // Build a minimal valid self-contained GLB 2.0 binary (1 triangle).
  const rawJson = new TextEncoder().encode(JSON.stringify({
    asset: {version: '2.0'},
    scene: 0,
    scenes: [{nodes: [0]}],
    nodes: [{name: 'field_tri', mesh: 0}],
    meshes: [{primitives: [{attributes: {POSITION: 0}}]}],
    accessors: [{
      bufferView: 0, componentType: 5126, count: 3, type: 'VEC3',
      min: [0, 0, 0], max: [1, 1, 0]
    }],
    bufferViews: [{buffer: 0, byteOffset: 0, byteLength: 36, target: 34962}],
    buffers: [{byteLength: 36}]
  }));
  const jsonPad = (4 - (rawJson.length % 4)) % 4;
  const jsonLen = rawJson.length + jsonPad;
  const bin = new Uint8Array(36);
  const binView = new DataView(bin.buffer);
  [0, 0, 0, 1, 0, 0, 0, 1, 0].forEach((v, i) => binView.setFloat32(i * 4, v, true));
  const total = 12 + 8 + jsonLen + 8 + bin.length;
  const glb = new Uint8Array(total);
  const view = new DataView(glb.buffer);
  view.setUint32(0, 0x46546c67, true);
  view.setUint32(4, 2, true);
  view.setUint32(8, total, true);
  view.setUint32(12, jsonLen, true);
  view.setUint32(16, 0x4e4f534a, true);
  glb.set(rawJson, 20);
  glb.fill(0x20, 20 + rawJson.length, 20 + jsonLen);
  const binAt = 20 + jsonLen;
  view.setUint32(binAt, bin.length, true);
  view.setUint32(binAt + 4, 0x004e4942, true);
  glb.set(bin, binAt + 8);

  // 1. Advertised "/field.glb" -> fetches /api/capabilities then /field.glb and loads rotated scene.
  const fetchedUrls: string[] = [];
  let loadedScene: THREE.Group|null = null;
  let loadError = '';
  const loader = new FieldModelLoader({
    onLoad(scene) { loadedScene = scene; },
    onError(msg) { loadError = msg; }
  });
  const okResult = await autoLoadBridgeFieldGlb('http://127.0.0.1:5800', loader, {
    fetchFn: async (url) => {
      fetchedUrls.push(url);
      if (url.endsWith('/api/capabilities')) {
        return new Response(JSON.stringify({field_glb: '/field.glb'}), {status: 200});
      }
      if (url.endsWith('/field.glb')) {
        return new Response(glb, {
          status: 200,
          headers: {'Content-Type': 'model/gltf-binary'}
        });
      }
      return new Response('', {status: 404});
    }
  });
  assert.deepEqual(fetchedUrls, [
    'http://127.0.0.1:5800/api/capabilities',
    'http://127.0.0.1:5800/field.glb'
  ]);
  assert.deepEqual(okResult, {availableUrl: 'http://127.0.0.1:5800/field.glb', loaded: true});
  assert.equal(loadError, '');
  assert.ok(loadedScene);
  assert.ok(Math.abs((loadedScene as THREE.Group).rotation.x - FIELD_MODEL_ROTATION_X) < 1e-6);
  loader.destroy();

  // 2. Unconfigured (field_glb: null) -> skips /field.glb completely (zero 404 console spam).
  const nullUrls: string[] = [];
  let nullLoads = 0;
  const nullResult = await autoLoadBridgeFieldGlb('http://127.0.0.1:5800', {
    async load() { nullLoads++; }
  }, {
    fetchFn: async (url) => {
      nullUrls.push(url);
      return new Response(JSON.stringify({field_glb: null}), {status: 200});
    }
  });
  assert.deepEqual(nullUrls, ['http://127.0.0.1:5800/api/capabilities']);
  assert.deepEqual(nullResult, {availableUrl: null, loaded: false});
  assert.equal(nullLoads, 0);

  // 3. External/non-relative URL in field_glb is refused (zero CDN).
  const extUrls: string[] = [];
  const extResult = await autoLoadBridgeFieldGlb('http://127.0.0.1:5800', {
    async load() { assert.fail('must never load external field_glb'); }
  }, {
    fetchFn: async (url) => {
      extUrls.push(url);
      return new Response(JSON.stringify({field_glb: 'https://evil.example/field.glb'}), {status: 200});
    }
  });
  assert.deepEqual(extUrls, ['http://127.0.0.1:5800/api/capabilities']);
  assert.deepEqual(extResult, {availableUrl: null, loaded: false});

  // 4. Zero z-fighting: suppress SimFieldSceneMesh while a GLB model is loaded.
  assert.equal(shouldRenderSimFieldScene(true, true, false), true);
  assert.equal(shouldRenderSimFieldScene(true, true, true), false);
  assert.equal(shouldRenderSimFieldScene(false, true, false), false);
  assert.equal(shouldRenderSimFieldScene(true, false, false), false);
});

// REQ-DEV-56
test('createCoalescedInvalidator throttles bursts, delivers trailing redraws, and cancels cleanly on dispose', () => {
  let calls = 0;
  let clockMs = 100;
  let nextHandle = 1;
  const scheduled = new Map<number, {dueMs: number; fn: () => void}>();
  const fakeTimers = {
    schedule: (fn: () => void, delayMs: number) => {
      const handle = nextHandle++;
      scheduled.set(handle, {dueMs: clockMs + delayMs, fn});
      return handle as unknown as ReturnType<typeof setTimeout>;
    },
    cancel: (handle: ReturnType<typeof setTimeout>) => {
      scheduled.delete(handle as unknown as number);
    }
  };
  const advanceTo = (targetMs: number) => {
    while (true) {
      let earliestKey: number|null = null;
      let earliestDue = Infinity;
      for (const [k, entry] of scheduled) {
        if (entry.dueMs <= targetMs && entry.dueMs < earliestDue) {
          earliestDue = entry.dueMs;
          earliestKey = k;
        }
      }
      if (earliestKey === null) break;
      const entry = scheduled.get(earliestKey)!;
      scheduled.delete(earliestKey);
      clockMs = entry.dueMs;
      entry.fn();
    }
    clockMs = targetMs;
  };
  const inv = createCoalescedInvalidator(() => { calls++; }, 33, () => clockMs, fakeTimers);

  // First request fires asynchronously once; burst requests coalesce.
  inv.request();
  inv.request();
  inv.request();
  advanceTo(110);
  assert.equal(calls, 1);

  // Subsequent burst inside the 33 ms window coalesces into a single trailing redraw.
  inv.request();
  inv.request();
  advanceTo(115);
  assert.equal(calls, 1);
  advanceTo(145);
  assert.equal(calls, 2);

  // requestImmediate fires synchronously and cancels any queued request.
  inv.request();
  inv.requestImmediate();
  assert.equal(calls, 3);
  advanceTo(190);
  assert.equal(calls, 3);

  // dispose cancels pending requests without firing after unmount.
  inv.request();
  inv.dispose();
  advanceTo(240);
  assert.equal(calls, 3);
});

// REQ-DEV-42, REQ-DEV-56
test('toggling layers true -> false or clearing fieldGlb/robotGlb triggers demand-mode invalidate()', () => {
  let invalidateCalls = 0;
  const inv = createCoalescedInvalidator(() => { invalidateCalls++; }, 33, () => 0);

  const base: StructuralSceneInput = {
    layers: {...pose3dPanel.defaultConfig.layers, vision: true, worldMeta: true},
    simSceneStatus: 'ready',
    hasSimScene: true,
    fieldGlbRevision: 1,
    robotGlbRevision: 1,
    robotVisible: true,
    robotStale: false,
    ghostKind: 'estimate',
    hasSlab: true,
    slabLengthM: 16.0,
    slabWidthM: 8.0,
    gridM: 18,
    centreX: 8.0,
    centreY: 4.0
  };

  // Initial mount triggers one demand redraw.
  let rev: string|null = null;
  let res = syncStructuralRedraw(rev, structuralSceneRevision(base), inv);
  rev = res.revision;
  assert.equal(res.changed, true);
  assert.equal(invalidateCalls, 1);

  // Unchanged structural state (e.g. telemetry ticks while paused/live) does not redraw.
  res = syncStructuralRedraw(rev, structuralSceneRevision({...base, layers: {...base.layers}}), inv);
  assert.equal(res.changed, false);
  assert.equal(invalidateCalls, 1);

  // Toggling each layer true -> false triggers invalidate() immediately.
  const layerKeys: Array<keyof Pose3dLayers> = [
    'world', 'wheels', 'vision', 'scene', 'ghost', 'worldMeta', 'mechanisms'
  ];
  let expectedCalls = 1;
  let current = base;
  for (const key of layerKeys) {
    current = {...current, layers: {...current.layers, [key]: false}};
    res = syncStructuralRedraw(rev, structuralSceneRevision(current), inv);
    rev = res.revision;
    expectedCalls++;
    assert.equal(res.changed, true, `layer ${key} true -> false must invalidate`);
    assert.equal(invalidateCalls, expectedCalls);
  }

  // Clearing fieldGlb (fieldGlbRevision: 1 -> null) triggers invalidate() even with no simScene fallback.
  current = {...current, hasSimScene: false, simSceneStatus: 'absent', fieldGlbRevision: null};
  res = syncStructuralRedraw(rev, structuralSceneRevision(current), inv);
  rev = res.revision;
  expectedCalls++;
  assert.equal(res.changed, true);
  assert.equal(invalidateCalls, expectedCalls);

  // Clearing robotGlb (robotGlbRevision: 1 -> null) triggers invalidate().
  current = {...current, robotGlbRevision: null};
  res = syncStructuralRedraw(rev, structuralSceneRevision(current), inv);
  rev = res.revision;
  expectedCalls++;
  assert.equal(res.changed, true);
  assert.equal(invalidateCalls, expectedCalls);

  inv.dispose();
});

// REQ-DEV-56
test('createCoalescedInvalidator defaults to uncapped direct invalidate (0 ms, no double-rAF hop) and supports explicit pacing', () => {
  assert.equal(SCENE_REDRAW_INTERVAL_MS, 0);
  const origRaf = globalThis.requestAnimationFrame;
  const origCancel = globalThis.cancelAnimationFrame;
  const queued = new Map<number, FrameRequestCallback>();
  let nextId = 1;
  globalThis.requestAnimationFrame = ((cb: FrameRequestCallback) => {
    const id = nextId++;
    queued.set(id, cb);
    return id;
  }) as typeof requestAnimationFrame;
  globalThis.cancelAnimationFrame = ((id: number) => {
    queued.delete(id);
  }) as typeof cancelAnimationFrame;

  try {
    let calls = 0;
    let clockMs = 100;
    const inv = createCoalescedInvalidator(() => { calls++; }, undefined, () => clockMs);

    // Default 0 ms forwards directly to R3F's invalidate() without adding an
    // extra rAF hop (which would halve 60 Hz refresh to 30 Hz).
    inv.request();
    assert.equal(calls, 1);
    assert.equal(queued.size, 0);

    clockMs += 8;
    inv.request();
    assert.equal(calls, 2);

    inv.dispose();
    inv.request();
    assert.equal(calls, 2);

    // Explicit positive interval still coalesces bursts onto a single rAF.
    let pacedCalls = 0;
    const paced = createCoalescedInvalidator(() => { pacedCalls++; }, 16, () => clockMs);
    paced.request();
    paced.request();
    assert.equal(queued.size, 1);
    assert.equal(pacedCalls, 0);
    const first = queued.entries().next();
    assert.ok(!first.done);
    queued.delete(first.value[0]);
    first.value[1](clockMs);
    assert.equal(pacedCalls, 1);
    paced.dispose();
  } finally {
    globalThis.requestAnimationFrame = origRaf;
    globalThis.cancelAnimationFrame = origCancel;
  }
});

// REQ-DEV-56
test('stepChaseCamera applies frame-rate-independent exponential damping and settles cleanly', () => {
  const desiredPos = new THREE.Vector3(5, 2, 1.55);
  const desiredTarget = new THREE.Vector3(8, 2, 0.22);

  // Single 1/60 s step matches two 1/120 s steps (exponential smoothing invariant).
  const pos60 = new THREE.Vector3(0, 0, 1.55);
  const tgt60 = new THREE.Vector3(3, 0, 0.22);
  assert.equal(stepChaseCamera(pos60, tgt60, desiredPos, desiredTarget, 1 / 60), true);

  const pos120 = new THREE.Vector3(0, 0, 1.55);
  const tgt120 = new THREE.Vector3(3, 0, 0.22);
  assert.equal(stepChaseCamera(pos120, tgt120, desiredPos, desiredTarget, 1 / 120), true);
  assert.equal(stepChaseCamera(pos120, tgt120, desiredPos, desiredTarget, 1 / 120), true);

  assert.ok(pos60.distanceTo(pos120) < 1e-6);
  assert.ok(tgt60.distanceTo(tgt120) < 1e-6);
  assert.ok(pos60.x > 0 && pos60.x < desiredPos.x);

  // Huge delta after idle pause is clamped (50 ms max dt -> ~66.7% at 22 /s)
  // rather than jumping straight to target.
  const idlePos = new THREE.Vector3(0, 0, 1.55);
  const idleTgt = new THREE.Vector3(3, 0, 0.22);
  assert.equal(stepChaseCamera(idlePos, idleTgt, desiredPos, desiredTarget, 5.0), true);
  assert.ok(idlePos.x < desiredPos.x * 0.75, `expected clamped step, got x=${idlePos.x}`);

  // Repeated frames converge cleanly to exact target and stop returning true.
  let steps = 0;
  while (stepChaseCamera(pos60, tgt60, desiredPos, desiredTarget, 1 / 60) && steps < 200) {
    steps++;
  }
  assert.ok(steps > 10 && steps < 120, `converged in ${steps} frames`);
  assert.equal(pos60.distanceTo(desiredPos), 0);
  assert.equal(tgt60.distanceTo(desiredTarget), 0);
  assert.equal(stepChaseCamera(pos60, tgt60, desiredPos, desiredTarget, 1 / 60), false);
});

// REQ-DEV-56: Floor slab offset, thin polygonOffset AprilTags, GLB wheel
// suppression, preserveDrawingBuffer, in-place material updates, and 250 ms
// ViewportPoseStabilizer prevent Z-fighting, blank flashes, and pose teleports.
test('Z-fighting offsets, GLB wheel suppression, preserveDrawingBuffer, and ViewportPoseStabilizer hold steady', () => {
  // 1. Floor slab sits 2 mm below z = 0; WebGL canvas preserves drawing buffer.
  assert.ok(Math.abs(FLOOR_SLAB_CENTER_Z_M - (-0.042)) < 1e-9);
  assert.ok(Math.abs((FLOOR_SLAB_CENTER_Z_M + FLOOR_SLAB_HEIGHT_M / 2) - FLOOR_SLAB_TOP_OFFSET_M) < 1e-9);
  assert.equal(CANVAS_GL_OPTIONS.antialias, true);
  assert.equal(CANVAS_GL_OPTIONS.preserveDrawingBuffer, true);

  // 2. AprilTags use a crisp 2 mm plate shifted +3 mm along +X with polygonOffset.
  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  const tagGroup = buildTagsGroup(scene.tags, readVisionVisibility(null));
  const tag1 = tagGroup.getObjectByName('tag-1')!;
  const plate1 = tag1.children[0] as THREE.Mesh;
  const plateMat = plate1.material as THREE.MeshStandardMaterial;
  plate1.geometry.computeBoundingBox();
  const plateSize = new THREE.Vector3();
  plate1.geometry.boundingBox!.getSize(plateSize);
  assert.ok(Math.abs(plateSize.x - TAG_PLATE_THICKNESS_M) < 1e-6);
  assert.ok(Math.abs(plate1.position.x - TAG_PLATE_NORMAL_OFFSET_M) < 1e-6);
  assert.equal(plateMat.polygonOffset, true);
  disposeFieldModel(tagGroup);

  // 3. Articulated swerve wheel bindings in robot GLB suppress procedural wheel
  // tires/spokes while leaving non-wheel joints (flywheel) and force bars intact.
  const flywheelOnly = new THREE.Group();
  const fwNode = new THREE.Group();
  fwNode.userData.talos_joint = {
    name: 'flywheel_joint', type: 'hinge', axis: [0, 1, 0],
    channel: 'shooter/state/flywheel_velocity_rps', mode: 'velocity_rps', scale: 1
  };
  flywheelOnly.add(fwNode);
  assert.equal(hasArticulatedWheelBindings(bindRobotMechanisms(flywheelOnly)), false);
  assert.equal(shouldRenderProceduralSwerveWheels(true, false), true);

  const swerveGlb = new THREE.Group();
  const steerNode = new THREE.Group();
  steerNode.userData.talos_joint = {
    name: 'front_right_steer_joint', type: 'hinge', axis: [0, 0, 1],
    channel: 'drivetrain/state/module0/angle_rad', mode: 'position_rad', scale: 1
  };
  swerveGlb.add(steerNode);
  assert.equal(hasArticulatedWheelBindings(bindRobotMechanisms(swerveGlb)), true);
  assert.equal(shouldRenderProceduralSwerveWheels(true, true), false);
  assert.equal(shouldRenderProceduralSwerveWheels(false, true), true);

  const robotGeom = resolveRobotGeometry(scene.robot);
  const modGroup = buildSwerveModulesGroup(robotGeom, {showWheelMeshes: false});
  const flSteer = modGroup.getObjectByName('steer-fl')!;
  const flForce = modGroup.getObjectByName('force-fl')!;
  assert.equal(flSteer.visible, false);
  updateSwerveModulesGroup(modGroup, {
    available: true,
    wheel_count: 4,
    wheels: [0, 1, 2, 3].map(index => ({
      index, steer_rad: 0.3, wheel_speed_rps: 1.0, normal_force_n: 150,
      slip_mps: 0.1, severity: 'neutral'
    }))
  }, [0, 0, 0, 0], false, true);
  assert.equal(flSteer.visible, false, 'procedural wheel stays hidden when GLB owns wheels');
  assert.equal(flForce.visible, true, 'normal-force overlay stays visible');
  assert.equal(setSwerveWheelMeshesVisible(modGroup, true), true);
  assert.equal(flSteer.visible, true);
  disposeFieldModel(modGroup);

  // 4. RobotBodyGroup & PoseGhostGroup update materials in place without rebuild.
  const body = buildRobotBodyGroup(robotGeom, false);
  const frameMesh = body.getObjectByName('frame') as THREE.Mesh;
  assert.equal(updateRobotBodyStale(body, true), true);
  assert.equal(updateRobotBodyStale(body, true), false);
  assert.equal((frameMesh.material as THREE.MeshStandardMaterial).opacity, 0.32);
  disposeFieldModel(body);

  const ghost = buildPoseGhostGroup(robotGeom, 'estimate');
  assert.equal(updatePoseGhostKind(ghost, 'truth'), true);
  assert.equal(ghost.name, 'pose-ghost-truth');
  assert.equal(updatePoseGhostKind(ghost, 'truth'), false);
  disposeFieldModel(ghost);

  // 5. ViewportPoseStabilizer holds 6-DoF truth primary & estimate ghost across
  // transient < 250 ms dropouts instead of teleporting truth -> estimate -> truth.
  assert.equal(POSE_SOURCE_GRACE_SEC, 0.25);
  const stab = new ViewportPoseStabilizer();
  const truthSnap = makeSnapshot({
    'sim/state/chassis/x_m': 5.0, 'sim/state/chassis/y_m': 3.0, 'sim/state/chassis/z_m': 0.18,
    'sim/state/chassis/roll_rad': 0.05, 'sim/state/chassis/pitch_rad': -0.05, 'sim/state/chassis/yaw_rad': 0.4,
    'pose_estimator/state/pose/x_m': 5.3, 'pose_estimator/state/pose/y_m': 3.4,
    'pose_estimator/state/pose/yaw_rad': 0.45, 'pose_estimator/state/valid': 1
  });
  const estOnlySnap = makeSnapshot({
    'pose_estimator/state/pose/x_m': 5.3, 'pose_estimator/state/pose/y_m': 3.4,
    'pose_estimator/state/pose/yaw_rad': 0.45, 'pose_estimator/state/valid': 1
  });
  const estReading = {pose: {x: 5.3, y: 3.4, z: 0, roll: 0, pitch: 0, yaw: 0.45}, stale: false};

  const p0 = stab.stabilize(resolveViewportPoses(estReading, truthSnap), 1.0, true);
  assert.equal(p0.primary?.source, 'truth');
  assert.equal(p0.primary?.pose.z, 0.18);
  assert.equal(p0.ghost?.kind, 'estimate');

  // 1-tick absence of /sim/state/chassis at +0.05 s (< 0.25 s): holds truth primary!
  const p1 = stab.stabilize(resolveViewportPoses(estReading, estOnlySnap), 1.05, true);
  assert.equal(p1.primary?.source, 'truth');
  assert.equal(p1.primary?.pose.x, 5.0);
  assert.equal(p1.ghost?.kind, 'estimate');

  // Sustained absence >= 0.25 s falls back cleanly to chassis estimate.
  const p2 = stab.stabilize(resolveViewportPoses(estReading, estOnlySnap), 1.30, true);
  assert.equal(p2.primary?.source, 'chassis');
  assert.equal(p2.primary?.pose.x, 5.3);
});

// REQ-DEV-56: Robot-only view suppresses swerve load bars and slip color cues
// while still articulating procedural wheels, and keeps the user's robot orbit
// intact when field metadata changes.
test('robot-only swerve showForces=false hides load bars & slip cues and cameraRigSnapKey ignores field metadata changes', () => {
  const scene = parseSimScene(SAMPLE_SCENE_JSON);
  const robotGeom = resolveRobotGeometry(scene.robot);
  const modGroup = buildSwerveModulesGroup(robotGeom, {showWheelMeshes: true});
  const flSteer = modGroup.getObjectByName('steer-fl')!;
  const flForce = modGroup.getObjectByName('force-fl')!;
  const flWheel = modGroup.getObjectByName('wheel-fl')!;
  const tireMat = (flWheel.children[0] as THREE.Mesh).material as THREE.MeshStandardMaterial;

  const slippingWheels = {
    available: true,
    wheel_count: 4,
    wheels: [0, 1, 2, 3].map(index => ({
      index, steer_rad: 0.45, wheel_speed_rps: 2.0, normal_force_n: 260,
      slip_mps: 1.5, severity: 'slip' as const
    }))
  };

  const swerve = new SwerveSmoothState();
  // In robotOnly mode (`showForces = false`), steer updates cleanly while load
  // bars remain hidden and tire stays neutral (no slip highlight).
  swerve.applyTelemetry(modGroup, slippingWheels, '1000000000', false, 0.0, false, undefined, false);
  assert.ok(Math.abs(flSteer.rotation.z - 0.45) < 1e-6);
  assert.equal(flForce.visible, false);
  assert.equal('#' + tireMat.color.getHexString(), wheelSlipColor('neutral'));

  // Switching to Field mode (`showForces = true`) shows load bar and slip color.
  swerve.applyTelemetry(modGroup, slippingWheels, '1050000000', false, 0.05, false, undefined, true);
  assert.equal(flForce.visible, true);
  assert.equal('#' + tireMat.color.getHexString(), wheelSlipColor('slip'));
  disposeFieldModel(modGroup);

  // Robot view snap key ignores field centre/span metadata changes.
  const robotKey1 = cameraRigSnapKey('iso', 'iso', 1, [8.27, 4.02], 18);
  const robotKey2 = cameraRigSnapKey('iso', 'iso', 1, [0, 0], 12);
  assert.equal(robotKey1, robotKey2);
  // Changing robot preset or version still snaps.
  assert.notEqual(robotKey1, cameraRigSnapKey('iso', 'side', 1, [8.27, 4.02], 18));
  assert.notEqual(robotKey1, cameraRigSnapKey('iso', 'iso', 2, [8.27, 4.02], 18));
  // Field view snap key DOES respond to field metadata changes.
  assert.notEqual(
      cameraRigSnapKey('iso', null, 1, [8.27, 4.02], 18),
      cameraRigSnapKey('iso', null, 1, [0, 0], 18));
  assert.notEqual(
      cameraRigSnapKey('iso', null, 1, [8.27, 4.02], 18),
      cameraRigSnapKey('iso', null, 1, [8.27, 4.02], 20));
});

// REQ-DEV-56: Persisted arbitrary pose overlay config and demand-mode revision key.
test('parsePose3dConfig parses poses backwards-compatibly and structuralSceneRevision reacts to overlay edits', () => {
  assert.deepEqual(parsePose3dConfig({}).poses, []);
  const parsed = parsePose3dConfig({
    poses: [
      {id: 'target/pose', color: '#48e1cf', style: 'marker', frame: 'field', trail: true, visible: true},
      {id: 'arm/ee', color: '#ffbd69', style: 'axes', frame: 'robot', trail: false, visible: false},
      {id: 'bad/color', color: 'red', style: 'axes', frame: 'field', trail: false, visible: true},
      {id: 'bad/style', color: '#48e1cf', style: 'cone', frame: 'field', trail: false, visible: true}
    ]
  });
  assert.equal(parsed.poses.length, 2);
  assert.equal(parsed.poses[0].id, 'target/pose');
  assert.equal(parsed.poses[0].style, 'marker');
  assert.equal(parsed.poses[0].trail, true);
  assert.equal(parsed.poses[1].id, 'arm/ee');
  assert.equal(parsed.poses[1].frame, 'robot');
  assert.equal(parsed.poses[1].visible, false);

  const base: StructuralSceneInput = {
    layers: {...pose3dPanel.defaultConfig.layers},
    simSceneStatus: 'ready',
    hasSimScene: true,
    fieldGlbRevision: null,
    robotGlbRevision: null,
    robotVisible: true,
    robotStale: false,
    ghostKind: null,
    hasSlab: true,
    slabLengthM: 16,
    slabWidthM: 8,
    gridM: 18,
    centreX: 8,
    centreY: 4,
    poses: []
  };
  const rev0 = structuralSceneRevision(base);
  const ov: PoseOverlayConfig = {
    id: 'target/pose', color: '#48e1cf', style: 'axes', frame: 'field', trail: false, visible: true
  };
  const revAdded = structuralSceneRevision({...base, poses: [ov]});
  assert.notEqual(revAdded, rev0);
  assert.equal(revAdded, structuralSceneRevision({...base, poses: [{...ov}]}));
  assert.notEqual(revAdded, structuralSceneRevision({...base, poses: [{...ov, color: '#ffbd69'}]}));
  assert.notEqual(revAdded, structuralSceneRevision({...base, poses: [{...ov, style: 'ghost'}]}));
  assert.notEqual(revAdded, structuralSceneRevision({...base, poses: [{...ov, frame: 'robot'}]}));
  assert.notEqual(revAdded, structuralSceneRevision({...base, poses: [{...ov, trail: true}]}));
  assert.notEqual(revAdded, structuralSceneRevision({...base, poses: [{...ov, visible: false}]}));
  assert.equal(structuralSceneRevision({...base, poses: []}), rev0);
});

// REQ-DEV-56: Imperative ArbitraryPosesPool renders axes/ghost/marker styles,
// field & robot frames (including Robot view), valid dimming, fail-closed hiding,
// and pre-allocated 3D trails with clean disposal.
test('ArbitraryPosesPool updates transforms, styles, robotOnly mode, dimming, trails, and disposes cleanly', () => {
  const dict: ChannelInfo[] = [
    'target2d/x_m', 'target2d/y_m', 'target2d/yaw_rad', 'target2d/valid',
    'arm/ee/x_m', 'arm/ee/y_m', 'arm/ee/z_m',
    'arm/ee/roll_rad', 'arm/ee/pitch_rad', 'arm/ee/yaw_rad', 'arm/ee/valid',
    'ghost3d/x_m', 'ghost3d/y_m', 'ghost3d/z_m',
    'ghost3d/roll_rad', 'ghost3d/pitch_rad', 'ghost3d/yaw_rad'
  ].map(name => ({name, unit: '', labels: []}));
  const discovered = discoverArbitraryPoses(dict);
  const discoveredMap = new Map(discovered.map(p => [p.id, p]));
  const robotGeom = resolveRobotGeometry(parseSimScene(SAMPLE_SCENE_JSON).robot);

  const pool = new ArbitraryPosesPool(robotGeom);
  const overlays: PoseOverlayConfig[] = [
    {id: 'arm/ee', color: POSE_OVERLAY_PALETTE[0], style: 'axes', frame: 'robot', trail: false, visible: true},
    {id: 'ghost3d', color: POSE_OVERLAY_PALETTE[1], style: 'ghost', frame: 'field', trail: false, visible: true},
    {id: 'target2d', color: POSE_OVERLAY_PALETTE[2], style: 'marker', frame: 'field', trail: true, visible: true}
  ];
  const chassisPose = {x: 2.0, y: 1.0, z: 0.1, roll: 0, pitch: 0, yaw: Math.PI / 2};
  const snap = makeSnapshot({
    'arm/ee/x_m': 0.5, 'arm/ee/y_m': 0.0, 'arm/ee/z_m': 0.7,
    'arm/ee/roll_rad': 0.1, 'arm/ee/pitch_rad': -0.2, 'arm/ee/yaw_rad': 0.3, 'arm/ee/valid': 1,
    'ghost3d/x_m': 5.0, 'ghost3d/y_m': 3.0, 'ghost3d/z_m': 0.4,
    'ghost3d/roll_rad': 0.15, 'ghost3d/pitch_rad': -0.25, 'ghost3d/yaw_rad': 0.6,
    'target2d/x_m': 6.0, 'target2d/y_m': 2.5, 'target2d/yaw_rad': 1.0, 'target2d/valid': 1
  });
  const trailSeries: Series = {
    t0_ns: '1000000000',
    times: new Float64Array([0, 1, 2]),
    values: {
      'target2d/x_m': new Float64Array([4.0, 5.0, 6.0]),
      'target2d/y_m': new Float64Array([1.5, 2.0, 2.5]),
      'target2d/valid': new Float64Array([1, 1, 1])
    }
  };

  assert.equal(ARBITRARY_POSE_TRAIL_SECONDS, 5);
  assert.deepEqual(
      collectTrailChannels(overlays, discoveredMap, false),
      ['target2d/x_m', 'target2d/y_m', 'target2d/valid']);
  assert.deepEqual(collectTrailChannels(overlays, discoveredMap, true), []);

  assert.equal(pool.update({
    overlays, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), true);
  // Steady identical tick returns dirty = false (zero unnecessary redraws).
  assert.equal(pool.update({
    overlays, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), false);

  // 1. Robot-frame 3D axes composed with chassis (+pi/2 yaw maps local +0.5 X -> +0.5 Y).
  const eeGroup = pool.group.getObjectByName('arbitrary-pose-arm/ee') as THREE.Group;
  assert.ok(eeGroup && eeGroup.visible);
  assert.ok(Math.abs(eeGroup.position.x - 2.0) < 1e-6);
  assert.ok(Math.abs(eeGroup.position.y - 1.5) < 1e-6);
  assert.ok(Math.abs(eeGroup.position.z - 0.8) < 1e-6);
  assert.equal(eeGroup.rotation.order, 'ZYX');
  assert.ok(eeGroup.getObjectByName('axis-x-shaft'));
  assert.ok(eeGroup.getObjectByName('axes-origin'));

  // 2. Field-frame ghost uses exact intrinsic ZYX Euler & robotGeom bumper sizing.
  const ghostGroup = pool.group.getObjectByName('arbitrary-pose-ghost3d') as THREE.Group;
  assert.ok(ghostGroup && ghostGroup.visible);
  const expectedQuat = new THREE.Quaternion().setFromEuler(
      new THREE.Euler(0.15, -0.25, 0.6, 'ZYX'));
  assert.ok(Math.abs(ghostGroup.quaternion.dot(expectedQuat)) > 0.999999);
  const ghostBody = ghostGroup.getObjectByName('ghost-body') as THREE.Mesh;
  assert.ok(Math.abs(ghostBody.scale.x - robotGeom.bumper_m[0]) < 1e-6);

  // 3. Field-frame marker + pre-allocated 3D trail buffer with Z lift for 2D poses.
  const markerGroup = pool.group.getObjectByName('arbitrary-pose-target2d') as THREE.Group;
  assert.ok(markerGroup && markerGroup.visible);
  const markerSphere = markerGroup.getObjectByName('marker-sphere') as THREE.Mesh;
  const markerSphereMat = markerSphere.material as THREE.MeshStandardMaterial;
  const baseSphereOpacity = markerSphereMat.opacity;
  const trailLine = pool.group.getObjectByName('arbitrary-pose-trail-target2d') as THREE.Line;
  assert.ok(trailLine && trailLine.visible);
  const trailPosAttr = trailLine.geometry.getAttribute('position') as THREE.BufferAttribute;
  assert.equal(trailPosAttr.count, ARBITRARY_POSE_TRAIL_MAX_POINTS);
  assert.equal(trailLine.geometry.drawRange.count, 3);
  assert.ok(Math.abs(trailPosAttr.getX(2) - 6.0) < 1e-5);
  assert.ok(Math.abs(trailPosAttr.getZ(2) - FLAT_OVERLAY_Z_LIFT_M) < 1e-5);

  // 4. valid === 0 dims opacity; non-finite NaN hides overlay fail-closed.
  const invalidSnap = makeSnapshot({
    ...snap.channels,
    'target2d/valid': 0,
    'ghost3d/x_m': Number.NaN
  });
  assert.equal(pool.update({
    overlays, discovered, snapshot: invalidSnap, chassisPose, robotOnly: false, trailSeries
  }), true);
  assert.equal(markerGroup.visible, true);
  assert.ok(Math.abs(markerSphereMat.opacity - baseSphereOpacity * INVALID_OPACITY_SCALE) < 1e-6);
  assert.equal(ghostGroup.visible, false);

  // 5. Robot view (`robotOnly: true`) renders robot-frame poses at origin & hides field overlays/trails.
  assert.equal(pool.update({
    overlays, discovered, snapshot: snap, chassisPose, robotOnly: true, trailSeries
  }), true);
  assert.equal(eeGroup.visible, true);
  assert.ok(Math.abs(eeGroup.position.x - 0.5) < 1e-6);
  assert.ok(Math.abs(eeGroup.position.y - 0.0) < 1e-6);
  assert.ok(Math.abs(eeGroup.position.z - 0.7) < 1e-6);
  assert.equal(ghostGroup.visible, false);
  assert.equal(markerGroup.visible, false);
  assert.equal(trailLine.visible, false);

  // 6. Live smooth chassis update moves active robot-frame overlay in Field view.
  assert.equal(pool.update({
    overlays, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), true);
  assert.equal(pool.hasActiveRobotFrameOverlays(), true);
  assert.equal(pool.updateRobotFrameChassis({x: 3.0, y: 2.0, z: 0.1, roll: 0, pitch: 0, yaw: 0}), true);
  assert.ok(Math.abs(eeGroup.position.x - 3.5) < 1e-6);
  assert.ok(Math.abs(eeGroup.position.y - 2.0) < 1e-6);

  // 7. Color change updates in place; style switch & removal clean up cleanly; dispose is idempotent.
  const recolored = overlays.map(o => o.id === 'target2d' ? {...o, color: '#ff778b'} : o);
  assert.equal(pool.update({
    overlays: recolored, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), true);
  assert.equal('#' + markerSphereMat.color.getHexString(), '#ff778b');
  assert.equal(pool.group.getObjectByName('arbitrary-pose-target2d'), markerGroup);

  const restyled = recolored.filter(o => o.id !== 'ghost3d').map(
      o => o.id === 'target2d' ? {...o, style: 'axes' as const, trail: false} : o);
  assert.equal(pool.update({
    overlays: restyled, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), true);
  assert.equal(pool.group.getObjectByName('arbitrary-pose-ghost3d'), undefined);
  assert.equal(pool.group.getObjectByName('arbitrary-pose-trail-target2d'), undefined);
  assert.ok(pool.group.getObjectByName('arbitrary-pose-target2d')?.getObjectByName('axis-x-shaft'));

  pool.dispose();
  assert.equal(pool.group.children.length, 0);
  assert.equal(pool.update({
    overlays: restyled, discovered, snapshot: snap, chassisPose, robotOnly: false, trailSeries
  }), false);
});

// REQ-DEV-56: Pose3dToolbar / Pose3dPanel SSR renders Poses controls in Field and Robot views.
test('Pose3dPanel SSR renders Poses overlay controls in both Field and Robot views', () => {
  const poseChannels: Record<string, number> = {
    'vision/target/x_m': 1.2,
    'vision/target/y_m': 0.4,
    'vision/target/z_m': 0.8,
    'vision/target/roll_rad': 0,
    'vision/target/pitch_rad': 0.1,
    'vision/target/yaw_rad': 0.5,
    'goal2d/x_m': 5.0,
    'goal2d/y_m': 2.0,
    'goal2d/yaw_rad': 1.5
  };
  const dict: ChannelInfo[] = Object.keys(poseChannels).map(name => ({name, unit: '', labels: []}));
  const discovered = discoverArbitraryPoses(dict);
  const existing = [createPoseOverlay(discovered[1], [])];
  existing[0].style = 'marker';
  existing[0].frame = 'robot';

  for (const view of ['field', 'robot'] as const) {
    const html = renderToStaticMarkup(createElement(StudioProvider, {
      studio: createStaticStudio({
        frames: [makeSnapshot(poseChannels)],
        playback: {cursor_ns: '2000000000', clock_ns: '2000000000', connection: 'live'}
      }),
      children: createElement(pose3dPanel.component, {
        config: parsePose3dConfig({view, poses: existing}),
        setConfig: () => {},
        instanceId: `p3d-poses-${view}`
      })
    }));
    assert.match(html, /Pose overlays/);
    assert.match(html, /Add pose…/);
    assert.match(html, /goal2d \(2D\)/);
    assert.match(html, /vision\/target/);
    assert.match(html, /\(3D\)/);
    assert.doesNotMatch(html, /<option value="vision\/target">/);
    assert.match(html, /Axes/);
    assert.match(html, /Ghost/);
    assert.match(html, /Marker/);
    assert.match(html, /Field/);
    assert.match(html, /Robot/);
    assert.match(html, /Trail/);
  }
});
