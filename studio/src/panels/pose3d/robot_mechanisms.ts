// Live mechanism articulation for glTF robot models carrying `extras.talos_joint`
// metadata (REQ-DEV-42, REQ-DEV-56).
//
// Three.js `GLTFLoader` copies glTF node `extras` onto `Object3D.userData`, so
// `bindRobotMechanisms` discovers articulated joint nodes, captures each node's
// rest pose once at model load, and `updateRobotMechanisms` mutates transforms
// in place with zero per-frame allocations.

import * as THREE from 'three';

export type MechanismJointType = 'slide'|'hinge';
export type MechanismJointMode =
    'position_m'|'position_rad'|'position_rot'|'velocity_rps';

export type TalosJointSpec = {
  readonly name: string;
  readonly type: MechanismJointType;
  readonly axis: readonly [number, number, number];
  readonly channel: string;
  readonly mode: MechanismJointMode;
  readonly scale: number;
  readonly range?: readonly [number, number];
};

export type MechanismBinding = {
  readonly node: THREE.Object3D;
  readonly spec: TalosJointSpec;
  readonly restPosition: THREE.Vector3;
  readonly restQuaternion: THREE.Quaternion;
  readonly axisVec: THREE.Vector3;
  spinAngleRad: number;
};

export type MechanismRig = {
  readonly bindings: readonly MechanismBinding[];
  lastTimestampNs: bigint|null;
};

export type MechanismUpdateSummary = {
  readonly total: number;
  readonly active: number;
};

export const TWO_PI_RAD = Math.PI * 2;
export const NS_PER_SEC = 1e9;
// Matches `advanceWheelSpins` so timeline seeks/jumps never spin uncontrollably.
export const MAX_INTEGRATION_DT_S = 0.25;

const MIN_AXIS_NORM = 1e-12;
const DEFAULT_JOINT_SCALE = 1;
const VEC3_COMPONENTS = 3;
const RANGE_COMPONENTS = 2;

const _scratchDeltaQuat = new THREE.Quaternion();

function isValidModeForType(
    type: MechanismJointType, mode: unknown): mode is MechanismJointMode {
  if (type === 'slide') return mode === 'position_m';
  return mode === 'position_rad' || mode === 'position_rot' ||
      mode === 'velocity_rps';
}

function ownFiniteNumber(
    channels: Readonly<Record<string, number>>|null|undefined,
    key: string): number|null {
  if (!channels || !Object.prototype.hasOwnProperty.call(channels, key)) {
    return null;
  }
  const value = channels[key];
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

function clampRange(value: number, range: readonly [number, number]): number {
  return Math.max(range[0], Math.min(range[1], value));
}

// Clamps a telemetry timestamp step to [-MAX_INTEGRATION_DT_S, +MAX_INTEGRATION_DT_S]
// so timeline seeks, disconnects, or non-finite steps never cause wild spin jumps.
export function clampIntegrationDtSec(dtSec: number): number {
  if (!Number.isFinite(dtSec)) return 0;
  return Math.max(-MAX_INTEGRATION_DT_S, Math.min(MAX_INTEGRATION_DT_S, dtSec));
}

// Wraps an angle in radians cleanly into [-pi, pi].
export function wrapAngleRad(angleRad: number): number {
  if (!Number.isFinite(angleRad)) return 0;
  let wrapped = (angleRad + Math.PI) % TWO_PI_RAD;
  if (wrapped < 0) wrapped += TWO_PI_RAD;
  wrapped -= Math.PI;
  return wrapped === 0 ? 0 : wrapped;
}

// Validates and normalizes a glTF `extras.talos_joint` descriptor, returning
// null when any required field is missing, non-finite, or inconsistent.
export function parseTalosJointSpec(raw: unknown): TalosJointSpec|null {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) return null;
  const obj = raw as Record<string, unknown>;

  if (typeof obj.name !== 'string' || obj.name.length === 0) return null;
  if (obj.type !== 'slide' && obj.type !== 'hinge') return null;
  if (!isValidModeForType(obj.type, obj.mode)) return null;
  if (typeof obj.channel !== 'string' || obj.channel.length === 0) return null;

  if (!Array.isArray(obj.axis) || obj.axis.length !== VEC3_COMPONENTS) return null;
  const ax = obj.axis[0];
  const ay = obj.axis[1];
  const az = obj.axis[2];
  if (typeof ax !== 'number' || typeof ay !== 'number' || typeof az !== 'number' ||
      !Number.isFinite(ax) || !Number.isFinite(ay) || !Number.isFinite(az)) {
    return null;
  }
  const norm = Math.hypot(ax, ay, az);
  if (!Number.isFinite(norm) || norm <= MIN_AXIS_NORM) return null;
  const axis: readonly [number, number, number] = [ax / norm, ay / norm, az / norm];

  let scale = DEFAULT_JOINT_SCALE;
  if (obj.scale !== undefined) {
    if (typeof obj.scale !== 'number' || !Number.isFinite(obj.scale)) return null;
    scale = obj.scale;
  }

  let range: readonly [number, number]|undefined;
  if (obj.range !== undefined) {
    if (!Array.isArray(obj.range) || obj.range.length !== RANGE_COMPONENTS) {
      return null;
    }
    const min = obj.range[0];
    const max = obj.range[1];
    if (typeof min !== 'number' || typeof max !== 'number' ||
        !Number.isFinite(min) || !Number.isFinite(max) || min > max) {
      return null;
    }
    range = [min, max];
  }

  return range ?
      {name: obj.name, type: obj.type, axis, channel: obj.channel, mode: obj.mode, scale, range} :
      {name: obj.name, type: obj.type, axis, channel: obj.channel, mode: obj.mode, scale};
}

// Traverses a loaded robot GLB scene and captures rest transforms for every
// node carrying a valid `userData.talos_joint` descriptor.
export function bindRobotMechanisms(root: THREE.Object3D): MechanismRig {
  const bindings: MechanismBinding[] = [];
  root.traverse(obj => {
    const userData = obj.userData as Record<string, unknown>|undefined;
    if (!userData || !Object.prototype.hasOwnProperty.call(userData, 'talos_joint')) {
      return;
    }
    const spec = parseTalosJointSpec(userData.talos_joint);
    if (!spec) return;
    bindings.push({
      node: obj,
      spec,
      restPosition: obj.position.clone(),
      restQuaternion: obj.quaternion.clone(),
      axisVec: new THREE.Vector3(spec.axis[0], spec.axis[1], spec.axis[2]),
      spinAngleRad: 0
    });
  });
  return {bindings, lastTimestampNs: null};
}

function resetBinding(binding: MechanismBinding): void {
  binding.node.position.copy(binding.restPosition);
  binding.node.quaternion.copy(binding.restQuaternion);
  binding.spinAngleRad = 0;
}

// Restores every bound joint node to its captured rest pose and clears
// velocity-integration history.
export function resetRobotMechanisms(rig: MechanismRig): void {
  for (const binding of rig.bindings) resetBinding(binding);
  rig.lastTimestampNs = null;
}

// Pure count of bound joints currently backed by a finite telemetry channel,
// safe to call during React render for HUD status display.
export function countActiveMechanisms(
    rig: MechanismRig|null,
    channels: Readonly<Record<string, number>>|null|undefined): MechanismUpdateSummary {
  if (!rig) return {total: 0, active: 0};
  let active = 0;
  for (const binding of rig.bindings) {
    if (ownFiniteNumber(channels, binding.spec.channel) !== null) active++;
  }
  return {total: rig.bindings.length, active};
}

function modeUnit(mode: MechanismJointMode): string {
  switch (mode) {
    case 'position_m': return 'm';
    case 'position_rad': return 'rad';
    case 'position_rot': return 'rot';
    case 'velocity_rps': return 'rps';
  }
}

// Formats a concise multi-line tooltip summarizing each bound joint's current
// live reading for the 3D viewport HUD badge.
export function formatMechanismTooltip(
    rig: MechanismRig|null,
    channels: Readonly<Record<string, number>>|null|undefined,
    enabled: boolean): string {
  if (!rig || rig.bindings.length === 0) return '';
  if (!enabled) {
    return `Mechanisms off (${rig.bindings.length} bound at rest pose)`;
  }
  return rig.bindings
      .map(binding => {
        const value = ownFiniteNumber(channels, binding.spec.channel);
        const reading = value === null ?
            '—' :
            `${value.toFixed(2)} ${modeUnit(binding.spec.mode)}`;
        return `${binding.spec.name}: ${reading}`;
      })
      .join('\n');
}

// Updates every bound joint node's local position/quaternion in place from the
// latest telemetry snapshot channels and nanosecond timestamp.
export function updateRobotMechanisms(
    rig: MechanismRig,
    channels: Readonly<Record<string, number>>|null|undefined,
    timestampNs: string|null|undefined,
    enabled: boolean): MechanismUpdateSummary {
  const total = rig.bindings.length;
  if (!enabled || !channels) {
    resetRobotMechanisms(rig);
    return {total, active: 0};
  }

  let dtSec = 0;
  if (timestampNs !== null && timestampNs !== undefined) {
    try {
      const nextTs = BigInt(timestampNs);
      if (rig.lastTimestampNs !== null) {
        dtSec = clampIntegrationDtSec(
            Number(nextTs - rig.lastTimestampNs) / NS_PER_SEC);
      }
      rig.lastTimestampNs = nextTs;
    } catch {
      dtSec = 0;
    }
  }

  let active = 0;
  for (const binding of rig.bindings) {
    const value = ownFiniteNumber(channels, binding.spec.channel);
    if (value === null) {
      resetBinding(binding);
      continue;
    }
    active++;
    const {spec, node, restPosition, restQuaternion, axisVec} = binding;
    if (spec.mode === 'position_m') {
      let dispM = value * spec.scale;
      if (spec.range) dispM = clampRange(dispM, spec.range);
      node.position.copy(restPosition).addScaledVector(axisVec, dispM);
      node.quaternion.copy(restQuaternion);
    } else if (spec.mode === 'position_rad') {
      let angleRad = value * spec.scale;
      if (spec.range) angleRad = clampRange(angleRad, spec.range);
      _scratchDeltaQuat.setFromAxisAngle(axisVec, angleRad);
      node.position.copy(restPosition);
      node.quaternion.copy(restQuaternion).multiply(_scratchDeltaQuat);
    } else if (spec.mode === 'position_rot') {
      let angleRad = value * TWO_PI_RAD * spec.scale;
      if (spec.range) angleRad = clampRange(angleRad, spec.range);
      _scratchDeltaQuat.setFromAxisAngle(axisVec, angleRad);
      node.position.copy(restPosition);
      node.quaternion.copy(restQuaternion).multiply(_scratchDeltaQuat);
    } else {
      binding.spinAngleRad = wrapAngleRad(
          binding.spinAngleRad + value * TWO_PI_RAD * spec.scale * dtSec);
      _scratchDeltaQuat.setFromAxisAngle(axisVec, binding.spinAngleRad);
      node.position.copy(restPosition);
      node.quaternion.copy(restQuaternion).multiply(_scratchDeltaQuat);
    }
  }
  return {total, active};
}
