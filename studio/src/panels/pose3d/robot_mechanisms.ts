// Live mechanism articulation for glTF robot models carrying `extras.talos_joint`
// metadata (REQ-DEV-42, REQ-DEV-56).
//
// Three.js `GLTFLoader` copies glTF node `extras` onto `Object3D.userData`, so
// `bindRobotMechanisms` discovers articulated joint nodes, captures each node's
// rest pose once at model load, and `updateRobotMechanisms` mutates transforms
// in place with zero per-frame allocations.

import * as THREE from 'three';

import {
  AdaptiveCadence,
  CADENCE_DEFAULT_INTERVAL_S,
  LIVE_MAX_FRAME_DT_S,
  shortestAngleDelta
} from './live_interpolator';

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
  currentValue: number;
  startValue: number;
  targetValue: number;
  deltaValue: number;
  velocityRps: number;
  hasValue: boolean;
  livePosActive: boolean;
  absentSinceSec: number|null;
};

export type MechanismRig = {
  readonly bindings: readonly MechanismBinding[];
  lastTimestampNs: bigint|null;
  readonly liveCadence: AdaptiveCadence;
  liveElapsedSec: number;
  liveDurationSec: number;
  liveActive: boolean;
};

export type MechanismUpdateSummary = {
  readonly total: number;
  readonly active: number;
};

export const TWO_PI_RAD = Math.PI * 2;
export const NS_PER_SEC = 1e9;
// Matches `advanceWheelSpins` so timeline seeks/jumps never spin uncontrollably.
export const MAX_INTEGRATION_DT_S = 0.25;
export const MECHANISM_SPIN_EPSILON_RPS = 1e-3;
// Hold-last-value grace window before resetting a joint to rest pose on a
// transient absent channel during live streaming.
export const MECHANISM_ABSENT_GRACE_SEC = 0.25;

const SWERVE_WHEEL_CHANNEL_RE =
    /(?:^|\/)(?:sim\/state\/wheels\/|(?:drivetrain\/.*)?module\d+\/(?:angle_rad|steer_rad|distance_m|velocity_mps|wheel_speed_rps))/i;
const SWERVE_WHEEL_NAME_RE =
    /(?:^|[_-])(?:steer|swerve)(?:$|[_-])|(?:front|back|rear|fl|fr|bl|br)[_-](?:left|right)?[_-]?(?:wheel|drive|steer)/i;

// Returns true when a loaded robot GLB carries articulated swerve wheel/steer
// joint bindings so Studio can suppress duplicate procedural tire/spoke meshes.
export function hasArticulatedWheelBindings(rig: MechanismRig|null): boolean {
  return rig !== null && rig.bindings.some(({spec}) => isWheelJoint(spec));
}

function isWheelJoint(spec: TalosJointSpec): boolean {
  return SWERVE_WHEEL_CHANNEL_RE.test(spec.channel) || SWERVE_WHEEL_NAME_RE.test(spec.name);
}

// Continuous/unbounded (or full-circle) `position_rad` hinge joints wrap across
// +-pi and must interpolate along the shortest angular arc.
function shouldWrapAngleInterpolation(spec: TalosJointSpec): boolean {
  if (spec.mode !== 'position_rad') return false;
  if (!spec.range) return true;
  return (spec.range[1] - spec.range[0]) >= TWO_PI_RAD - 1e-3;
}

const DEG_PER_RAD = 180 / Math.PI;
const MIN_AXIS_NORM = 1e-12;
const DEFAULT_JOINT_SCALE = 1;
const VEC3_COMPONENTS = 3;
const RANGE_COMPONENTS = 2;
const LIVE_POS_EPSILON = 1e-6;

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
      spinAngleRad: 0,
      currentValue: 0,
      startValue: 0,
      targetValue: 0,
      deltaValue: 0,
      velocityRps: 0,
      hasValue: false,
      livePosActive: false,
      absentSinceSec: null
    });
  });
  return {
    bindings,
    lastTimestampNs: null,
    liveCadence: new AdaptiveCadence(),
    liveElapsedSec: 0,
    liveDurationSec: CADENCE_DEFAULT_INTERVAL_S,
    liveActive: false
  };
}

function resetBinding(binding: MechanismBinding): void {
  binding.node.position.copy(binding.restPosition);
  binding.node.quaternion.copy(binding.restQuaternion);
  binding.spinAngleRad = 0;
  binding.currentValue = 0;
  binding.startValue = 0;
  binding.targetValue = 0;
  binding.deltaValue = 0;
  binding.velocityRps = 0;
  binding.hasValue = false;
  binding.livePosActive = false;
  binding.absentSinceSec = null;
}

// Restores every bound joint node to its captured rest pose and clears
// velocity-integration and live interpolation history.
export function resetRobotMechanisms(rig: MechanismRig): void {
  for (const binding of rig.bindings) resetBinding(binding);
  rig.lastTimestampNs = null;
  rig.liveCadence.reset();
  rig.liveElapsedSec = 0;
  rig.liveDurationSec = CADENCE_DEFAULT_INTERVAL_S;
  rig.liveActive = false;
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

// `toFixed` without a sign that flickers while a still joint reads just below 0.
function fixedNoNegativeZero(value: number, digits: number): string {
  return value.toFixed(digits).replace(/^-(0\.?0*)$/, '$1');
}

export type MechanismReading = {channel: string; label: string; value: string};

// The live measurement behind each mechanism, for the robot view: one row per
// channel (a telescope's stages share one) and none for the drive wheels.
// Angles read in degrees, which are easier to check against the robot by eye.
export function mechanismReadings(
    rig: MechanismRig|null,
    channels: Readonly<Record<string, number>>|null|undefined): MechanismReading[] {
  const out: MechanismReading[] = [];
  for (const {spec} of rig?.bindings ?? []) {
    if (isWheelJoint(spec) || out.some(r => r.channel === spec.channel)) continue;
    const value = ownFiniteNumber(channels, spec.channel);
    out.push({
      channel: spec.channel,
      // `shoulder/state/angle_rad` -> `shoulder angle`
      label: spec.channel
          .replace('/state/', ' ')
          .replace(/_(rad|rot|rps|m)$/, '')
          .replace(/[_/]/g, ' '),
      value: value === null ? '—' :
          spec.mode === 'position_rad' ? `${fixedNoNegativeZero(value * DEG_PER_RAD, 1)}°` :
          `${fixedNoNegativeZero(value, 2)} ${modeUnit(spec.mode)}`
    });
  }
  return out;
}

function positionTargetScalar(spec: TalosJointSpec, value: number): number {
  let out = spec.mode === 'position_rot' ? value * TWO_PI_RAD * spec.scale : value * spec.scale;
  if (spec.range) out = clampRange(out, spec.range);
  return out;
}

function applyBindingTransform(binding: MechanismBinding): void {
  const {spec, node, restPosition, restQuaternion, axisVec} = binding;
  if (spec.mode === 'position_m') {
    node.position.copy(restPosition).addScaledVector(axisVec, binding.currentValue);
    node.quaternion.copy(restQuaternion);
  } else if (spec.mode === 'velocity_rps') {
    _scratchDeltaQuat.setFromAxisAngle(axisVec, binding.spinAngleRad);
    node.position.copy(restPosition);
    node.quaternion.copy(restQuaternion).multiply(_scratchDeltaQuat);
  } else {
    _scratchDeltaQuat.setFromAxisAngle(axisVec, binding.currentValue);
    node.position.copy(restPosition);
    node.quaternion.copy(restQuaternion).multiply(_scratchDeltaQuat);
  }
}

function isLiveVelocityActive(binding: MechanismBinding): boolean {
  return Math.abs(binding.velocityRps) > MECHANISM_SPIN_EPSILON_RPS &&
      Math.abs(binding.velocityRps * binding.spec.scale) > 1e-9;
}

// Updates every bound joint node's local position/quaternion in place from the
// latest telemetry snapshot channels and nanosecond timestamp (exact snap for
// replay, paused, and unit-test usage).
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

  rig.liveActive = false;
  let active = 0;
  for (const binding of rig.bindings) {
    const value = ownFiniteNumber(channels, binding.spec.channel);
    if (value === null) {
      resetBinding(binding);
      continue;
    }
    active++;
    binding.hasValue = true;
    binding.livePosActive = false;
    binding.absentSinceSec = null;
    if (binding.spec.mode === 'velocity_rps') {
      binding.velocityRps = 0;
      binding.spinAngleRad = wrapAngleRad(
          binding.spinAngleRad + value * TWO_PI_RAD * binding.spec.scale * dtSec);
    } else {
      const target = positionTargetScalar(binding.spec, value);
      binding.startValue = target;
      binding.targetValue = target;
      binding.deltaValue = 0;
      binding.currentValue = target;
    }
    applyBindingTransform(binding);
  }
  return {total, active};
}

// Sets live interpolation targets for position joints (`position_m`,
// `position_rad`, `position_rot`) and live spin velocities for `velocity_rps`
// joints. When `smooth` is false (paused/replay/recorded), snaps immediately
// via `updateRobotMechanisms` and returns false. In live smooth mode, absent
// channels hold their last pose for `absentGraceSec` (250 ms) instead of
// snapping to zero on a single-tick dropout, and wrapping `position_rad`
// joints interpolate along the shortest angular arc.
export function setRobotMechanismTargets(
    rig: MechanismRig,
    channels: Readonly<Record<string, number>>|null|undefined,
    timestampNs: string|null|undefined,
    enabled: boolean,
    nowSec: number,
    smooth: boolean,
    absentGraceSec = MECHANISM_ABSENT_GRACE_SEC): boolean {
  if (!enabled) {
    resetRobotMechanisms(rig);
    return false;
  }
  if (!smooth) {
    updateRobotMechanisms(rig, channels, timestampNs, enabled);
    rig.liveCadence.reset();
    return false;
  }

  if (timestampNs !== null && timestampNs !== undefined) {
    try {
      rig.lastTimestampNs = BigInt(timestampNs);
    } catch {
      // Ignore malformed timestamp strings.
    }
  }

  rig.liveDurationSec = rig.liveCadence.recordArrival(nowSec);
  rig.liveElapsedSec = 0;

  let anyActive = false;
  for (const binding of rig.bindings) {
    const hasChannel = Boolean(
        channels && Object.prototype.hasOwnProperty.call(channels, binding.spec.channel));
    if (!hasChannel) {
      if (binding.hasValue && absentGraceSec > 0 && Number.isFinite(nowSec)) {
        if (binding.absentSinceSec === null) binding.absentSinceSec = nowSec;
        if (nowSec - binding.absentSinceSec < absentGraceSec) {
          binding.livePosActive = false;
          if (binding.spec.mode === 'velocity_rps' && isLiveVelocityActive(binding)) {
            anyActive = true;
          }
          continue;
        }
      }
      resetBinding(binding);
      continue;
    }

    const value = channels![binding.spec.channel];
    if (typeof value !== 'number' || !Number.isFinite(value)) {
      resetBinding(binding);
      continue;
    }
    binding.absentSinceSec = null;

    if (binding.spec.mode === 'velocity_rps') {
      binding.velocityRps = value;
      binding.hasValue = true;
      binding.livePosActive = false;
      applyBindingTransform(binding);
      if (isLiveVelocityActive(binding)) anyActive = true;
    } else {
      const rawTarget = positionTargetScalar(binding.spec, value);
      const wrap = shouldWrapAngleInterpolation(binding.spec);
      const target = wrap ? wrapAngleRad(rawTarget) : rawTarget;
      const delta = !binding.hasValue ?
          0 :
          (wrap ? shortestAngleDelta(binding.currentValue, target) :
                  target - binding.currentValue);
      if (!binding.hasValue || Math.abs(delta) <= LIVE_POS_EPSILON) {
        binding.startValue = target;
        binding.targetValue = target;
        binding.deltaValue = 0;
        binding.currentValue = target;
        binding.hasValue = true;
        binding.livePosActive = false;
        applyBindingTransform(binding);
      } else {
        binding.startValue = binding.currentValue;
        binding.targetValue = target;
        binding.deltaValue = delta;
        binding.livePosActive = true;
        anyActive = true;
      }
    }
  }
  rig.liveActive = anyActive;
  return anyActive;
}

// Advances live position interpolation and continuous velocity_rps spin in
// place with zero allocations per `useFrame` tick. Returns true while any
// joint is still interpolating or spinning above MECHANISM_SPIN_EPSILON_RPS.
export function stepRobotMechanisms(rig: MechanismRig, dtSec: number): boolean {
  if (!rig.liveActive) return false;
  const dt = Number.isFinite(dtSec) && dtSec > 0 ?
      Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
      0;
  rig.liveElapsedSec += dt;
  const alpha = rig.liveDurationSec > 0 ?
      Math.min(1, rig.liveElapsedSec / rig.liveDurationSec) :
      1;

  let anyStillActive = false;
  for (const binding of rig.bindings) {
    if (!binding.hasValue) continue;
    if (binding.spec.mode === 'velocity_rps') {
      if (isLiveVelocityActive(binding)) {
        binding.spinAngleRad = wrapAngleRad(
            binding.spinAngleRad + binding.velocityRps * TWO_PI_RAD * binding.spec.scale * dt);
        applyBindingTransform(binding);
        anyStillActive = true;
      }
    } else if (binding.livePosActive) {
      if (alpha >= 1) {
        binding.currentValue = binding.targetValue;
        binding.livePosActive = false;
      } else {
        const nextVal = binding.startValue + binding.deltaValue * alpha;
        binding.currentValue = shouldWrapAngleInterpolation(binding.spec) ?
            wrapAngleRad(nextVal) :
            nextVal;
        anyStillActive = true;
      }
      applyBindingTransform(binding);
    }
  }
  rig.liveActive = anyStillActive;
  return anyStillActive;
}
