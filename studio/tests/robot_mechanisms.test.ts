// Unit and GLB integration tests for Studio's 3D viewport mechanism joint
// articulation (REQ-DEV-42, REQ-DEV-56).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {createElement} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';
import * as THREE from 'three';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {parsePose3dConfig, pose3dPanel} from '../src/panels/pose3d';
import {
  bindRobotMechanisms,
  clampIntegrationDtSec,
  countActiveMechanisms,
  formatMechanismTooltip,
  mechanismReadings,
  MAX_INTEGRATION_DT_S,
  parseTalosJointSpec,
  resetRobotMechanisms,
  updateRobotMechanisms,
  wrapAngleRad
} from '../src/panels/pose3d/robot_mechanisms';
import {disposeRobotModel, loadRobotModel} from '../src/panels/pose3d/robot_model';

const POS_TOL_M = 1e-5;
const ANGLE_TOL_RAD = 1e-5;
// -90 deg about +X in glTF (x, y, z, w) order, matching field_glb.GLTF_ROOT_ROTATION.
const GLTF_ROOT_ROTATION = [-Math.SQRT1_2, 0, 0, Math.SQRT1_2];

function near(actual: number, expected: number, tol: number, label: string): void {
  assert.ok(
      Math.abs(actual - expected) <= tol,
      `${label}: got ${actual}, expected ${expected}`);
}

function nearVec3(
    actual: THREE.Vector3,
    expected: readonly [number, number, number],
    label: string): void {
  near(actual.x, expected[0], POS_TOL_M, `${label}.x`);
  near(actual.y, expected[1], POS_TOL_M, `${label}.y`);
  near(actual.z, expected[2], POS_TOL_M, `${label}.z`);
}

function makeGlb(doc: unknown, bin?: Uint8Array): ArrayBuffer {
  const rawJson = new TextEncoder().encode(JSON.stringify(doc));
  const jsonPad = (4 - (rawJson.length % 4)) % 4;
  const jsonLen = rawJson.length + jsonPad;
  const binPad = bin ? (4 - (bin.length % 4)) % 4 : 0;
  const binLen = bin ? bin.length + binPad : 0;
  const total = 12 + 8 + jsonLen + (bin ? 8 + binLen : 0);
  const out = new Uint8Array(total);
  const view = new DataView(out.buffer);
  view.setUint32(0, 0x46546c67, true);
  view.setUint32(4, 2, true);
  view.setUint32(8, total, true);
  view.setUint32(12, jsonLen, true);
  view.setUint32(16, 0x4e4f534a, true);
  out.set(rawJson, 20);
  out.fill(0x20, 20 + rawJson.length, 20 + jsonLen);
  if (bin) {
    const at = 20 + jsonLen;
    view.setUint32(at, binLen, true);
    view.setUint32(at + 4, 0x004e4942, true);
    out.set(bin, at + 8);
  }
  return out.buffer;
}

// REQ-DEV-42, REQ-DEV-56
test('parseTalosJointSpec validates fields, normalizes axis, and rejects malformed descriptors', () => {
  const slide = parseTalosJointSpec({
    name: 'deploy',
    type: 'slide',
    axis: [3, 0, 4],
    channel: 'mech/deploy_m',
    mode: 'position_m',
    range: [0, 0.25]
  });
  assert.ok(slide);
  assert.equal(slide.scale, 1);
  near(slide.axis[0], 0.6, POS_TOL_M, 'axis.x');
  near(slide.axis[2], 0.8, POS_TOL_M, 'axis.z');
  assert.deepEqual(slide.range, [0, 0.25]);

  const spin = parseTalosJointSpec({
    name: 'roller',
    type: 'hinge',
    axis: [0, 1, 0],
    channel: 'mech/roller_rps',
    mode: 'velocity_rps',
    scale: -1.5
  });
  assert.ok(spin);
  assert.equal(spin.scale, -1.5);
  assert.equal(spin.range, undefined);

  for (const bad of [
    null,
    [],
    {},
    {name: '', type: 'slide', axis: [1, 0, 0], channel: 'c', mode: 'position_m'},
    {name: 'j', type: 'free', axis: [1, 0, 0], channel: 'c', mode: 'position_m'},
    {name: 'j', type: 'slide', axis: [1, 0, 0], channel: 'c', mode: 'velocity_rps'},
    {name: 'j', type: 'hinge', axis: [1, 0, 0], channel: 'c', mode: 'position_m'},
    {name: 'j', type: 'slide', axis: [0, 0, 0], channel: 'c', mode: 'position_m'},
    {name: 'j', type: 'slide', axis: [NaN, 0, 0], channel: 'c', mode: 'position_m'},
    {name: 'j', type: 'slide', axis: [1, 0, 0], channel: '', mode: 'position_m'},
    {name: 'j', type: 'slide', axis: [1, 0, 0], channel: 'c', mode: 'position_m', scale: Infinity},
    {name: 'j', type: 'slide', axis: [1, 0, 0], channel: 'c', mode: 'position_m', range: [0.5, 0.1]},
    {name: 'j', type: 'slide', axis: [1, 0, 0], channel: 'c', mode: 'position_m', range: [0, NaN]}
  ]) {
    assert.equal(parseTalosJointSpec(bad), null);
  }
});

// REQ-DEV-42, REQ-DEV-56
test('updateRobotMechanisms drives slide, hinge rad/rot, and velocity_rps joints with clamping and reset', () => {
  const root = new THREE.Group();

  const slideNode = new THREE.Group();
  slideNode.position.set(0.3, 0, 0.1);
  slideNode.userData.talos_joint = {
    name: 'slide_j',
    type: 'slide',
    axis: [1, 0, 0],
    channel: 'mech/slide_m',
    mode: 'position_m',
    scale: 1,
    range: [0, 0.25]
  };
  root.add(slideNode);

  const radNode = new THREE.Group();
  radNode.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
  radNode.userData.talos_joint = {
    name: 'hood_j',
    type: 'hinge',
    axis: [0, 1, 0],
    channel: 'mech/hood_rad',
    mode: 'position_rad',
    scale: 1,
    range: [0, 0.6]
  };
  root.add(radNode);

  const rotNode = new THREE.Group();
  rotNode.userData.talos_joint = {
    name: 'arm_j',
    type: 'hinge',
    axis: [0, 0, 1],
    channel: 'mech/arm_rot',
    mode: 'position_rot',
    scale: 0.5
  };
  root.add(rotNode);

  const spinNode = new THREE.Group();
  spinNode.userData.talos_joint = {
    name: 'wheel_j',
    type: 'hinge',
    axis: [0, 1, 0],
    channel: 'mech/wheel_rps',
    mode: 'velocity_rps',
    scale: 1
  };
  root.add(spinNode);

  // Invalid userData.talos_joint must be ignored safely.
  const badNode = new THREE.Group();
  badNode.userData.talos_joint = {name: 'broken', type: 'slide', axis: [0, 0, 0]};
  root.add(badNode);

  const rig = bindRobotMechanisms(root);
  assert.equal(rig.bindings.length, 4);

  // First frame establishes timestamp (dt = 0) and applies position joints.
  const s1 = updateRobotMechanisms(rig, {
    'mech/slide_m': 0.50,  // clamped to 0.25
    'mech/hood_rad': 0.4,
    'mech/arm_rot': 0.5,   // 0.5 rot * 0.5 scale = 0.25 rot = pi/2 rad
    'mech/wheel_rps': 2.0
  }, '1000000000', true);
  assert.deepEqual(s1, {total: 4, active: 4});
  nearVec3(slideNode.position, [0.55, 0, 0.1], 'clamped slide');

  const expectedHood = new THREE.Quaternion()
      .setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2)
      .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), 0.4));
  near(radNode.quaternion.angleTo(expectedHood), 0, ANGLE_TOL_RAD, 'hood quat');

  const armTip = new THREE.Vector3(1, 0, 0).applyQuaternion(rotNode.quaternion);
  nearVec3(armTip, [0, 1, 0], 'arm +90 deg about +Z');

  // Velocity spin angle is 0 on first frame (dt = 0).
  near(rig.bindings[3].spinAngleRad, 0, ANGLE_TOL_RAD, 'spin t0');

  // Step forward 0.1 s at 2.0 rps -> +0.4*pi rad.
  updateRobotMechanisms(rig, {
    'mech/slide_m': 0.10,
    'mech/hood_rad': 0.4,
    'mech/arm_rot': 0.5,
    'mech/wheel_rps': 2.0
  }, '1100000000', true);
  nearVec3(slideNode.position, [0.40, 0, 0.1], 'slide 0.10 m');
  near(rig.bindings[3].spinAngleRad, 0.4 * Math.PI, ANGLE_TOL_RAD, 'spin t1');

  // Huge 10 s jump clamps dt to MAX_INTEGRATION_DT_S (0.25 s):
  // +2.0 rps * 2*pi * 0.25 s = +pi rad -> 0.4*pi + pi = 1.4*pi -> wrapped to -0.6*pi.
  updateRobotMechanisms(rig, {'mech/wheel_rps': 2.0}, '11100000000', true);
  near(rig.bindings[3].spinAngleRad, -0.6 * Math.PI, ANGLE_TOL_RAD, 'spin wrapped');
  // Missing channels on slide/hood/arm reset cleanly back to rest pose.
  nearVec3(slideNode.position, [0.3, 0, 0.1], 'slide reset on missing channel');

  // Non-finite channel value resets wheel back to rest.
  updateRobotMechanisms(rig, {'mech/wheel_rps': Number.NaN}, '11200000000', true);
  near(rig.bindings[3].spinAngleRad, 0, ANGLE_TOL_RAD, 'spin reset on NaN');

  // Prototype keys are ignored safely.
  const protoNode = new THREE.Group();
  protoNode.userData.talos_joint = {
    name: 'proto_j',
    type: 'slide',
    axis: [1, 0, 0],
    channel: 'toString',
    mode: 'position_m'
  };
  const protoRig = bindRobotMechanisms(protoNode);
  assert.deepEqual(countActiveMechanisms(protoRig, {}), {total: 1, active: 0});

  // Disabling mechanisms layer resets every joint and clears timestamp history.
  updateRobotMechanisms(rig, {'mech/slide_m': 0.2}, '11300000000', true);
  nearVec3(slideNode.position, [0.5, 0, 0.1], 'slide active');
  const off = updateRobotMechanisms(rig, {'mech/slide_m': 0.2}, '11400000000', false);
  assert.deepEqual(off, {total: 4, active: 0});
  nearVec3(slideNode.position, [0.3, 0, 0.1], 'slide reset when disabled');
  assert.equal(rig.lastTimestampNs, null);

  // Tooltip and active count helpers.
  assert.deepEqual(
      countActiveMechanisms(rig, {'mech/slide_m': 0.12, 'mech/wheel_rps': 5}),
      {total: 4, active: 2});
  assert.match(formatMechanismTooltip(rig, {'mech/slide_m': 0.12}, true), /slide_j: 0\.12 m/);
  assert.match(formatMechanismTooltip(rig, {}, false), /Mechanisms off/);

  // Robot-view readings: one row per channel, no drive wheels, angles in degrees.
  const robot = new THREE.Group();
  const joint = (name: string, channel: string, mode: string) => {
    const node = new THREE.Group();
    node.userData.talos_joint = {
      name, channel, mode, axis: [1, 0, 0], type: mode === 'position_m' ? 'slide' : 'hinge'
    };
    robot.add(node);
  };
  joint('front_left_steer_joint', 'drivetrain/state/module0/angle_rad', 'position_rad');
  joint('shoulder_hinge', 'shoulder/state/angle_rad', 'position_rad');
  joint('stage1_slide', 'extension/state/length_m', 'position_m');
  joint('carriage_slide', 'extension/state/length_m', 'position_m');
  assert.deepEqual(
      mechanismReadings(bindRobotMechanisms(robot), {
        'shoulder/state/angle_rad': Math.PI / 2, 'extension/state/length_m': -0.001
      }),
      [
        {channel: 'shoulder/state/angle_rad', label: 'shoulder angle', value: '90.0°'},
        {channel: 'extension/state/length_m', label: 'extension length', value: '0.00 m'}
      ]);
  assert.equal(mechanismReadings(bindRobotMechanisms(robot), {})[0].value, '—');

  // Direct dt clamp and angle wrap boundaries.
  assert.equal(clampIntegrationDtSec(Number.NaN), 0);
  assert.equal(clampIntegrationDtSec(10), MAX_INTEGRATION_DT_S);
  assert.equal(clampIntegrationDtSec(-10), -MAX_INTEGRATION_DT_S);
  near(wrapAngleRad(3 * Math.PI / 2), -Math.PI / 2, ANGLE_TOL_RAD, 'wrap +3pi/2');
  near(wrapAngleRad(-3 * Math.PI / 2), Math.PI / 2, ANGLE_TOL_RAD, 'wrap -3pi/2');
  assert.equal(Object.is(wrapAngleRad(2 * Math.PI), 0), true);
  resetRobotMechanisms(rig);
});

// REQ-DEV-42, REQ-DEV-56
test('loadRobotModel preserves glTF extras.talos_joint and nested joints propagate transforms in Z-up chassis frame', async () => {
  // Single point/triangle in roller local frame: v0=(0,0,0), v1=(0.1,0,0), v2=(0,0,0.1).
  const bin = new Uint8Array(36);
  const dv = new DataView(bin.buffer);
  [0, 0, 0, 0.1, 0, 0, 0, 0, 0.1].forEach((v, i) => dv.setFloat32(i * 4, v, true));

  const glb = makeGlb({
    asset: {version: '2.0'},
    scene: 0,
    scenes: [{nodes: [0]}],
    nodes: [
      {
        name: 'robot',
        rotation: GLTF_ROOT_ROTATION,
        children: [1]
      },
      {
        name: 'deployer_slide',
        translation: [0.3, 0, 0.1],
        rotation: [0, 0, 0, 1],
        children: [2],
        extras: {
          talos_joint: {
            name: 'deployer_slide',
            type: 'slide',
            axis: [1, 0, 0],
            channel: 'mech/deploy_m',
            mode: 'position_m',
            scale: 1,
            range: [0, 0.25]
          }
        }
      },
      {
        name: 'roller_hinge',
        translation: [0.2, 0, 0.05],
        rotation: [0, 0, 0, 1],
        children: [3],
        extras: {
          talos_joint: {
            name: 'roller_hinge',
            type: 'hinge',
            axis: [0, 1, 0],
            channel: 'mech/roller_rot',
            mode: 'position_rot',
            scale: 1
          }
        }
      },
      {
        name: 'roller_mesh',
        mesh: 0,
        translation: [0, 0, 0],
        rotation: [0, 0, 0, 1],
        scale: [1, 1, 1]
      }
    ],
    meshes: [{primitives: [{attributes: {POSITION: 0}}]}],
    accessors: [{
      bufferView: 0, componentType: 5126, count: 3, type: 'VEC3',
      min: [0, 0, 0], max: [0.1, 0, 0.1]
    }],
    bufferViews: [{buffer: 0, byteOffset: 0, byteLength: 36, target: 34962}],
    buffers: [{byteLength: 36}]
  }, bin);

  const scene = await loadRobotModel(glb);
  const rig = bindRobotMechanisms(scene);
  assert.equal(rig.bindings.length, 2);

  const mesh = scene.getObjectByName('roller_mesh') as THREE.Mesh;
  assert.ok(mesh instanceof THREE.Mesh);
  const posAttr = mesh.geometry.getAttribute('position');

  // Rest pose: roller origin at (0.5, 0, 0.15), v1=(0.6, 0, 0.15), v2=(0.5, 0, 0.25).
  scene.updateMatrixWorld(true);
  nearVec3(
      new THREE.Vector3().fromBufferAttribute(posAttr, 1).applyMatrix4(mesh.matrixWorld),
      [0.6, 0, 0.15], 'rest v1');

  // Slide deployer +0.20 m along +X AND rotate roller +0.25 rot (+90 deg about +Y:
  // local +X -> -Z, local +Z -> +X).
  // Roller pivot moves to (0.7, 0, 0.15); v1=(0.1,0,0) -> (0.7, 0, 0.05);
  // v2=(0,0,0.1) -> (0.8, 0, 0.15).
  updateRobotMechanisms(rig, {
    'mech/deploy_m': 0.20,
    'mech/roller_rot': 0.25
  }, '2000000000', true);
  scene.updateMatrixWorld(true);
  nearVec3(
      new THREE.Vector3().fromBufferAttribute(posAttr, 0).applyMatrix4(mesh.matrixWorld),
      [0.7, 0, 0.15], 'articulated origin');
  nearVec3(
      new THREE.Vector3().fromBufferAttribute(posAttr, 1).applyMatrix4(mesh.matrixWorld),
      [0.7, 0, 0.05], 'articulated v1');
  nearVec3(
      new THREE.Vector3().fromBufferAttribute(posAttr, 2).applyMatrix4(mesh.matrixWorld),
      [0.8, 0, 0.15], 'articulated v2');

  disposeRobotModel(scene);
});

// REQ-DEV-42, REQ-DEV-56
test('Pose3dConfig and SSR toolbar support mechanisms layer toggle with backward-compatible default', () => {
  assert.equal(parsePose3dConfig({}).layers.mechanisms, true);
  assert.equal(parsePose3dConfig({layers: {mechanisms: false}}).layers.mechanisms, false);
  assert.equal(parsePose3dConfig({layers: {mechanisms: 'yes'}}).layers.mechanisms, true);

  const html = renderToStaticMarkup(createElement(StudioProvider, {
    studio: createStaticStudio({frames: [], playback: {connection: 'idle'}}),
    children: createElement(pose3dPanel.component, {
      config: pose3dPanel.defaultConfig,
      setConfig: () => {},
      instanceId: 'p3d-mech'
    })
  }));
  assert.match(html, /aria-pressed="true"[^>]*>.*Mechanisms/);
});
