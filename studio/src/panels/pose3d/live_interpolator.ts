// Zero-allocation live 3D interpolation for real-time telemetry playback
// (REQ-DEV-42, REQ-DEV-43, REQ-DEV-56).
//
// Adapts segment duration to the incoming packet cadence (10–100+ Hz) so the
// 3D viewport glides at constant velocity across 60/120+ Hz display frames with
// zero inchworming. Inactive in paused/replay/recorded modes (instant exact
// snap) and settles cleanly to 0% idle GPU usage once all targets converge.

import * as THREE from 'three';

import type {Pose} from '../../core';
import {MAX_PIECES, type PiecesSnapshot} from '../../data/pieces';
import type {WheelContactsState} from '../../data/sim_scene';
import {
  SWERVE_ABSENT_GRACE_SEC,
  updateSwerveModuleAngles,
  updateSwerveModulesGroup
} from './swerve_robot';

const TWO_PI = Math.PI * 2;
const GHOST_Z_M = 0.002;
const MAX_SWERVE_MODULES = 8;

export const CADENCE_DEFAULT_INTERVAL_S = 0.04;
export const CADENCE_MIN_SAMPLE_DT_S = 0.005;
export const CADENCE_MAX_SAMPLE_DT_S = 0.15;
export const CADENCE_EMA_ALPHA = 0.25;
export const CADENCE_DURATION_MARGIN = 1.05;
export const CADENCE_MIN_DURATION_S = 0.008;
export const CADENCE_MAX_DURATION_S = 0.15;

export const LIVE_MAX_FRAME_DT_S = 0.05;
export const TELEPORT_SNAP_DIST_M = 2.5;
export const PIECE_SNAP_DIST_M = 1.5;
export const WHEEL_SPIN_EPSILON_RPS = 1e-3;

const TELEPORT_SNAP_DIST_SQ = TELEPORT_SNAP_DIST_M * TELEPORT_SNAP_DIST_M;
const PIECE_SNAP_DIST_SQ = PIECE_SNAP_DIST_M * PIECE_SNAP_DIST_M;
const POS_EPSILON_SQ = 1e-12;
const QUAT_DOT_EPSILON = 1e-12;
const ANGLE_EPSILON_RAD = 1e-7;
const PIECE_MOVE_EPSILON_SQ = 1e-10;
const WHEEL_REPLAY_MAX_DT_S = 0.25;

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : (v > max ? max : v);
}

// Wraps an angle in radians into [-pi, pi].
export function wrapSignedAngleRad(rad: number): number {
  if (!Number.isFinite(rad)) return 0;
  let wrapped = (rad + Math.PI) % TWO_PI;
  if (wrapped < 0) wrapped += TWO_PI;
  wrapped -= Math.PI;
  return wrapped === 0 ? 0 : wrapped;
}

// Wraps a wheel spin angle into [0, 2*pi).
function wrapSpinAngleRad(rad: number): number {
  if (!Number.isFinite(rad)) return 0;
  const wrapped = ((rad % TWO_PI) + TWO_PI) % TWO_PI;
  return wrapped === 0 ? 0 : wrapped;
}

// Shortest signed angular delta from `fromRad` to `toRad` in [-pi, pi].
export function shortestAngleDelta(fromRad: number, toRad: number): number {
  if (!Number.isFinite(fromRad) || !Number.isFinite(toRad)) return 0;
  return wrapSignedAngleRad(toRad - fromRad);
}

// Tracks packet inter-arrival cadence via an exponential moving average so
// linear interpolation segments span ~1.05x the real link interval (10–100 Hz).
export class AdaptiveCadence {
  private lastArrivalSec: number|null = null;
  private emaIntervalSec = CADENCE_DEFAULT_INTERVAL_S;

  recordArrival(nowSec: number): number {
    if (Number.isFinite(nowSec)) {
      if (this.lastArrivalSec !== null) {
        const dt = nowSec - this.lastArrivalSec;
        if (dt > 0) {
          const clamped = clamp(dt, CADENCE_MIN_SAMPLE_DT_S, CADENCE_MAX_SAMPLE_DT_S);
          this.emaIntervalSec += CADENCE_EMA_ALPHA * (clamped - this.emaIntervalSec);
        }
      }
      this.lastArrivalSec = nowSec;
    }
    return this.segmentDurationSec();
  }

  segmentDurationSec(): number {
    return clamp(
        this.emaIntervalSec * CADENCE_DURATION_MARGIN,
        CADENCE_MIN_DURATION_S,
        CADENCE_MAX_DURATION_S);
  }

  intervalSec(): number {
    return this.emaIntervalSec;
  }

  reset(): void {
    this.lastArrivalSec = null;
    this.emaIntervalSec = CADENCE_DEFAULT_INTERVAL_S;
  }
}

// Smooth 6-DoF segment interpolator for the primary robot chassis group.
// Pre-allocates all Three.js scratch math objects for zero per-frame garbage.
export class Pose6DInterpolator {
  private initialized = false;
  private active = false;
  private elapsedSec = 0;
  private durationSec = CADENCE_DEFAULT_INTERVAL_S;
  private readonly cadence = new AdaptiveCadence();

  private readonly startPos = new THREE.Vector3();
  private readonly targetPos = new THREE.Vector3();
  private readonly currentPos = new THREE.Vector3();
  private readonly startQuat = new THREE.Quaternion();
  private readonly targetQuat = new THREE.Quaternion();
  private readonly currentQuat = new THREE.Quaternion();
  private readonly scratchEuler = new THREE.Euler(0, 0, 0, 'ZYX');
  private readonly scratchTargetPos = new THREE.Vector3();
  private readonly scratchTargetQuat = new THREE.Quaternion();

  reset(): void {
    this.initialized = false;
    this.active = false;
    this.elapsedSec = 0;
    this.durationSec = CADENCE_DEFAULT_INTERVAL_S;
    this.cadence.reset();
  }

  isActive(): boolean {
    return this.active;
  }

  isInitialized(): boolean {
    return this.initialized;
  }

  private writeOutputs(outGroup?: THREE.Object3D|null, outPose?: Pose|null): void {
    if (outGroup) {
      outGroup.position.copy(this.currentPos);
      outGroup.quaternion.copy(this.currentQuat);
    }
    if (outPose) {
      this.scratchEuler.setFromQuaternion(this.currentQuat, 'ZYX');
      outPose.x = this.currentPos.x;
      outPose.y = this.currentPos.y;
      outPose.z = this.currentPos.z;
      outPose.roll = this.scratchEuler.x;
      outPose.pitch = this.scratchEuler.y;
      outPose.yaw = this.scratchEuler.z;
    }
  }

  flush(outGroup?: THREE.Object3D|null, outPose?: Pose|null): void {
    if (!this.initialized) return;
    this.writeOutputs(outGroup, outPose);
  }

  // Updates the target 6-DoF pose. Snaps immediately when `!smooth`, on the
  // first sample, or on teleports > 2.5 m; otherwise starts a linear+slerp
  // segment across the adaptive arrival cadence. Returns true while active.
  setTarget(
      pose: Pose,
      nowSec: number,
      smooth: boolean,
      outGroup?: THREE.Object3D|null,
      outPose?: Pose|null): boolean {
    this.scratchTargetPos.set(pose.x, pose.y, pose.z);
    this.scratchEuler.set(pose.roll, pose.pitch, pose.yaw, 'ZYX');
    this.scratchTargetQuat.setFromEuler(this.scratchEuler);

    const shouldSnap = !smooth || !this.initialized ||
        this.currentPos.distanceToSquared(this.scratchTargetPos) > TELEPORT_SNAP_DIST_SQ;

    if (shouldSnap) {
      this.startPos.copy(this.scratchTargetPos);
      this.targetPos.copy(this.scratchTargetPos);
      this.currentPos.copy(this.scratchTargetPos);
      this.startQuat.copy(this.scratchTargetQuat);
      this.targetQuat.copy(this.scratchTargetQuat);
      this.currentQuat.copy(this.scratchTargetQuat);
      this.initialized = true;
      this.active = false;
      this.elapsedSec = 0;
      if (!smooth) this.cadence.reset();
      else this.cadence.recordArrival(nowSec);
      if (outGroup) {
        outGroup.position.copy(this.currentPos);
        outGroup.quaternion.copy(this.currentQuat);
      }
      if (outPose) {
        outPose.x = pose.x;
        outPose.y = pose.y;
        outPose.z = pose.z;
        outPose.roll = pose.roll;
        outPose.pitch = pose.pitch;
        outPose.yaw = pose.yaw;
      }
      return false;
    }

    const duration = this.cadence.recordArrival(nowSec);
    // Shortest-arc hemisphere alignment prior to slerp.
    let dot = this.currentQuat.dot(this.scratchTargetQuat);
    if (dot < 0) {
      this.scratchTargetQuat.set(
          -this.scratchTargetQuat.x,
          -this.scratchTargetQuat.y,
          -this.scratchTargetQuat.z,
          -this.scratchTargetQuat.w);
      dot = -dot;
    }

    const posDiffSq = this.currentPos.distanceToSquared(this.scratchTargetPos);
    if (posDiffSq <= POS_EPSILON_SQ && 1 - dot <= QUAT_DOT_EPSILON) {
      this.startPos.copy(this.scratchTargetPos);
      this.targetPos.copy(this.scratchTargetPos);
      this.currentPos.copy(this.scratchTargetPos);
      this.startQuat.copy(this.scratchTargetQuat);
      this.targetQuat.copy(this.scratchTargetQuat);
      this.currentQuat.copy(this.scratchTargetQuat);
      this.active = false;
      this.elapsedSec = 0;
      this.writeOutputs(outGroup, outPose);
      return false;
    }

    this.startPos.copy(this.currentPos);
    this.targetPos.copy(this.scratchTargetPos);
    this.startQuat.copy(this.currentQuat);
    this.targetQuat.copy(this.scratchTargetQuat);
    this.elapsedSec = 0;
    this.durationSec = duration;
    this.active = true;
    return true;
  }

  // Advances interpolation by `dtSec` (clamped to 50 ms) and writes rendered
  // transforms directly to `outGroup` and `outPose`. Returns true while moving.
  step(dtSec: number, outGroup?: THREE.Object3D|null, outPose?: Pose|null): boolean {
    if (!this.active) return false;
    const dt = Number.isFinite(dtSec) && dtSec > 0 ?
        Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
        0;
    this.elapsedSec += dt;
    const alpha = this.durationSec > 0 ? Math.min(1, this.elapsedSec / this.durationSec) : 1;

    if (alpha >= 1) {
      this.currentPos.copy(this.targetPos);
      this.currentQuat.copy(this.targetQuat);
      this.active = false;
    } else {
      this.currentPos.lerpVectors(this.startPos, this.targetPos, alpha);
      this.currentQuat.slerpQuaternions(this.startQuat, this.targetQuat, alpha);
    }

    this.writeOutputs(outGroup, outPose);
    return this.active;
  }
}

// Smooth 2D (x, y, yaw) segment interpolator for the pose comparison ghost.
export class Ghost2DInterpolator {
  private initialized = false;
  private active = false;
  private elapsedSec = 0;
  private durationSec = CADENCE_DEFAULT_INTERVAL_S;
  private readonly cadence = new AdaptiveCadence();

  private startX = 0;
  private startY = 0;
  private startYaw = 0;
  private targetX = 0;
  private targetY = 0;
  private targetYaw = 0;
  private deltaYaw = 0;
  private currentX = 0;
  private currentY = 0;
  private currentYaw = 0;

  reset(): void {
    this.initialized = false;
    this.active = false;
    this.elapsedSec = 0;
    this.durationSec = CADENCE_DEFAULT_INTERVAL_S;
    this.cadence.reset();
  }

  isActive(): boolean {
    return this.active;
  }

  flush(outGroup?: THREE.Object3D|null): void {
    if (!this.initialized || !outGroup) return;
    outGroup.position.set(this.currentX, this.currentY, GHOST_Z_M);
    outGroup.rotation.set(0, 0, this.currentYaw, 'ZYX');
  }

  setTarget(
      pose: {x: number; y: number; yaw: number},
      nowSec: number,
      smooth: boolean,
      outGroup?: THREE.Object3D|null): boolean {
    const dx = pose.x - this.currentX;
    const dy = pose.y - this.currentY;
    const distSq = dx * dx + dy * dy;
    const wrappedYaw = wrapSignedAngleRad(pose.yaw);

    if (!smooth || !this.initialized || distSq > TELEPORT_SNAP_DIST_SQ) {
      this.startX = this.targetX = this.currentX = pose.x;
      this.startY = this.targetY = this.currentY = pose.y;
      this.startYaw = this.targetYaw = this.currentYaw = wrappedYaw;
      this.deltaYaw = 0;
      this.initialized = true;
      this.active = false;
      this.elapsedSec = 0;
      if (!smooth) this.cadence.reset();
      else this.cadence.recordArrival(nowSec);
      this.flush(outGroup);
      return false;
    }

    const duration = this.cadence.recordArrival(nowSec);
    const dYaw = shortestAngleDelta(this.currentYaw, wrappedYaw);
    if (distSq <= POS_EPSILON_SQ && Math.abs(dYaw) <= ANGLE_EPSILON_RAD) {
      this.startX = this.targetX = this.currentX = pose.x;
      this.startY = this.targetY = this.currentY = pose.y;
      this.startYaw = this.targetYaw = this.currentYaw = wrappedYaw;
      this.deltaYaw = 0;
      this.active = false;
      this.elapsedSec = 0;
      this.flush(outGroup);
      return false;
    }

    this.startX = this.currentX;
    this.startY = this.currentY;
    this.startYaw = this.currentYaw;
    this.targetX = pose.x;
    this.targetY = pose.y;
    this.targetYaw = wrappedYaw;
    this.deltaYaw = dYaw;
    this.elapsedSec = 0;
    this.durationSec = duration;
    this.active = true;
    return true;
  }

  step(dtSec: number, outGroup?: THREE.Object3D|null): boolean {
    if (!this.active) return false;
    const dt = Number.isFinite(dtSec) && dtSec > 0 ?
        Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
        0;
    this.elapsedSec += dt;
    const alpha = this.durationSec > 0 ? Math.min(1, this.elapsedSec / this.durationSec) : 1;

    if (alpha >= 1) {
      this.currentX = this.targetX;
      this.currentY = this.targetY;
      this.currentYaw = this.targetYaw;
      this.active = false;
    } else {
      this.currentX = this.startX + (this.targetX - this.startX) * alpha;
      this.currentY = this.startY + (this.targetY - this.startY) * alpha;
      this.currentYaw = wrapSignedAngleRad(this.startYaw + this.deltaYaw * alpha);
    }

    if (outGroup) {
      outGroup.position.set(this.currentX, this.currentY, GHOST_Z_M);
      outGroup.rotation.set(0, 0, this.currentYaw, 'ZYX');
    }
    return this.active;
  }
}

// Smooth live swerve steer interpolation + continuous 60/120+ FPS wheel spin
// integration, with exact deterministic timestamp-step spin in paused/replay.
export class SwerveSmoothState {
  private readonly startSteer = new Float32Array(MAX_SWERVE_MODULES);
  private readonly deltaSteer = new Float32Array(MAX_SWERVE_MODULES);
  private readonly targetSteer = new Float32Array(MAX_SWERVE_MODULES);
  private readonly currentSteer = new Float32Array(MAX_SWERVE_MODULES);
  private readonly wheelSpeedRps = new Float32Array(MAX_SWERVE_MODULES);
  private readonly spins = new Float32Array(MAX_SWERVE_MODULES);
  private readonly cadence = new AdaptiveCadence();

  private count = 0;
  private initialized = false;
  private steerActive = false;
  private liveSmooth = false;
  private elapsedSec = 0;
  private durationSec = CADENCE_DEFAULT_INTERVAL_S;
  private lastTimestampNs: bigint|null = null;
  private absentSinceSec: number|null = null;

  reset(): void {
    this.startSteer.fill(0);
    this.deltaSteer.fill(0);
    this.targetSteer.fill(0);
    this.currentSteer.fill(0);
    this.wheelSpeedRps.fill(0);
    this.spins.fill(0);
    this.count = 0;
    this.initialized = false;
    this.steerActive = false;
    this.liveSmooth = false;
    this.elapsedSec = 0;
    this.durationSec = CADENCE_DEFAULT_INTERVAL_S;
    this.lastTimestampNs = null;
    this.absentSinceSec = null;
    this.cadence.reset();
  }

  stopLive(): void {
    this.steerActive = false;
    this.liveSmooth = false;
    this.absentSinceSec = null;
    this.wheelSpeedRps.fill(0);
  }

  private hasActiveSpin(): boolean {
    if (!this.liveSmooth) return false;
    for (let i = 0; i < this.count; i++) {
      if (Math.abs(this.wheelSpeedRps[i]) > WHEEL_SPIN_EPSILON_RPS) return true;
    }
    return false;
  }

  isActive(): boolean {
    return this.steerActive || this.hasActiveSpin();
  }

  applyTelemetry(
      root: THREE.Group|null,
      wheels: WheelContactsState,
      timestampNs: string|null,
      stale: boolean,
      nowSec: number,
      smooth: boolean,
      absentGraceSec = SWERVE_ABSENT_GRACE_SEC): boolean {
    if (!wheels.available) {
      if (smooth && this.initialized && Number.isFinite(nowSec) && absentGraceSec > 0) {
        if (this.absentSinceSec === null) this.absentSinceSec = nowSec;
        if (nowSec - this.absentSinceSec < absentGraceSec) {
          return this.isActive();
        }
      }
      this.absentSinceSec = null;
      this.steerActive = false;
      this.liveSmooth = false;
      this.initialized = false;
      this.count = 0;
      this.wheelSpeedRps.fill(0);
      if (root) {
        updateSwerveModulesGroup(root, wheels, this.spins, stale, false);
      }
      return false;
    }
    this.absentSinceSec = null;

    const n = Math.min(wheels.wheels.length, MAX_SWERVE_MODULES);

    let replayDtSec = 0;
    if (timestampNs !== null) {
      try {
        const nextTs = BigInt(timestampNs);
        if (this.lastTimestampNs !== null && nextTs !== this.lastTimestampNs) {
          replayDtSec = clamp(
              Number(nextTs - this.lastTimestampNs) / 1e9,
              -WHEEL_REPLAY_MAX_DT_S,
              WHEEL_REPLAY_MAX_DT_S);
        }
        this.lastTimestampNs = nextTs;
      } catch {
        replayDtSec = 0;
      }
    }

    if (!smooth) {
      for (let i = 0; i < n; i++) {
        const w = wheels.wheels[i];
        const steer = Number.isFinite(w.steer_rad) ? w.steer_rad : 0;
        const speed = Number.isFinite(w.wheel_speed_rps) ? w.wheel_speed_rps : 0;
        this.startSteer[i] = this.targetSteer[i] = this.currentSteer[i] = steer;
        this.deltaSteer[i] = 0;
        this.wheelSpeedRps[i] = 0;
        if (replayDtSec !== 0) {
          this.spins[i] = wrapSpinAngleRad(this.spins[i] + speed * TWO_PI * replayDtSec);
        }
      }
      this.count = n;
      this.initialized = true;
      this.steerActive = false;
      this.liveSmooth = false;
      this.elapsedSec = 0;
      this.cadence.reset();
      if (root) {
        updateSwerveModulesGroup(root, wheels, this.spins, stale, true);
      }
      return false;
    }

    const duration = this.cadence.recordArrival(nowSec);
    this.liveSmooth = !stale;

    if (!this.initialized || this.count !== n) {
      for (let i = 0; i < n; i++) {
        const w = wheels.wheels[i];
        const steer = Number.isFinite(w.steer_rad) ? w.steer_rad : 0;
        const speed = !stale && Number.isFinite(w.wheel_speed_rps) ? w.wheel_speed_rps : 0;
        this.startSteer[i] = this.targetSteer[i] = this.currentSteer[i] = steer;
        this.deltaSteer[i] = 0;
        this.wheelSpeedRps[i] = speed;
      }
      this.count = n;
      this.initialized = true;
      this.steerActive = false;
      this.elapsedSec = 0;
      this.durationSec = duration;
      if (root) {
        updateSwerveModulesGroup(root, wheels, this.spins, stale, true, this.currentSteer);
      }
      return this.hasActiveSpin();
    }

    let anySteerMoved = false;
    for (let i = 0; i < n; i++) {
      const w = wheels.wheels[i];
      const target = Number.isFinite(w.steer_rad) ? w.steer_rad : 0;
      const d = shortestAngleDelta(this.currentSteer[i], target);
      this.startSteer[i] = this.currentSteer[i];
      this.targetSteer[i] = target;
      this.deltaSteer[i] = d;
      if (Math.abs(d) > ANGLE_EPSILON_RAD) anySteerMoved = true;
      this.wheelSpeedRps[i] = !stale && Number.isFinite(w.wheel_speed_rps) ?
          w.wheel_speed_rps :
          0;
    }
    this.elapsedSec = 0;
    this.durationSec = duration;
    this.steerActive = anySteerMoved;

    if (root) {
      // Update slip colors, opacity, and load bars immediately while preserving
      // smoothly interpolated steer & wheel spin angles.
      updateSwerveModulesGroup(root, wheels, this.spins, stale, true, this.currentSteer);
    }
    return this.isActive();
  }

  step(dtSec: number, root?: THREE.Group|null): boolean {
    if (!this.steerActive && !this.hasActiveSpin()) return false;
    const dt = Number.isFinite(dtSec) && dtSec > 0 ?
        Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
        0;

    if (this.steerActive) {
      this.elapsedSec += dt;
      const alpha = this.durationSec > 0 ? Math.min(1, this.elapsedSec / this.durationSec) : 1;
      if (alpha >= 1) {
        for (let i = 0; i < this.count; i++) {
          this.currentSteer[i] = this.targetSteer[i];
        }
        this.steerActive = false;
      } else {
        for (let i = 0; i < this.count; i++) {
          this.currentSteer[i] = wrapSignedAngleRad(
              this.startSteer[i] + this.deltaSteer[i] * alpha);
        }
      }
    }

    let anySpinning = false;
    if (this.liveSmooth) {
      for (let i = 0; i < this.count; i++) {
        const speed = this.wheelSpeedRps[i];
        if (Math.abs(speed) > WHEEL_SPIN_EPSILON_RPS) {
          this.spins[i] = wrapSpinAngleRad(this.spins[i] + speed * TWO_PI * dt);
          anySpinning = true;
        }
      }
    }

    if (root) {
      updateSwerveModuleAngles(root, this.currentSteer, this.spins, this.count);
    }
    return this.steerActive || anySpinning;
  }
}

// Zero-allocation instanced-mesh interpolator for up to MAX_PIECES (640)
// MuJoCo game pieces. Snaps respawns, teleports (> 1.5 m), count/radius
// changes, and non-live modes immediately; smoothly glides moving pieces in
// live streaming and stops cleanly at alpha = 1.
export class PiecesInterpolator {
  private readonly startXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly targetXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly currentXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly inPlay = new Uint8Array(MAX_PIECES);
  private readonly moving = new Uint8Array(MAX_PIECES);
  private readonly cadence = new AdaptiveCadence();

  private count = 0;
  private radiusM = 0;
  private initialized = false;
  private active = false;
  private elapsedSec = 0;
  private durationSec = CADENCE_DEFAULT_INTERVAL_S;

  reset(): void {
    this.count = 0;
    this.radiusM = 0;
    this.initialized = false;
    this.active = false;
    this.elapsedSec = 0;
    this.durationSec = CADENCE_DEFAULT_INTERVAL_S;
    this.inPlay.fill(0);
    this.moving.fill(0);
    this.cadence.reset();
  }

  isActive(): boolean {
    return this.active;
  }

  private writeMatrices(out: Float32Array): number {
    const r = this.radiusM;
    if (!Number.isFinite(r) || r < 0) return 0;
    const capacity = Math.floor(out.length / 16);
    let n = 0;
    for (let i = 0; i < this.count && n < capacity; i++) {
      if (!this.inPlay[i]) continue;
      const b = 3 * i;
      const x = this.currentXYZ[b];
      const y = this.currentXYZ[b + 1];
      const z = this.currentXYZ[b + 2];
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      const m = 16 * n++;
      out.fill(0, m, m + 16);
      out[m] = r;
      out[m + 5] = r;
      out[m + 10] = r;
      out[m + 12] = x;
      out[m + 13] = y;
      out[m + 14] = z;
      out[m + 15] = 1;
    }
    return n;
  }

  flush(mesh: THREE.InstancedMesh): void {
    mesh.count = this.initialized ?
        this.writeMatrices(mesh.instanceMatrix.array as Float32Array) :
        0;
    mesh.instanceMatrix.needsUpdate = true;
  }

  setTarget(
      snapshot: PiecesSnapshot|null,
      nowSec: number,
      smooth: boolean,
      mesh?: THREE.InstancedMesh|null): boolean {
    if (!snapshot) {
      this.reset();
      if (mesh) {
        mesh.count = 0;
        mesh.instanceMatrix.needsUpdate = true;
      }
      return false;
    }

    const rawRadius = snapshot.radius_m;
    const validRadius = Number.isFinite(rawRadius) && rawRadius >= 0;
    const r = validRadius ? (rawRadius === 0 ? 0 : rawRadius) : -1;
    const rawCount = Number.isInteger(snapshot.count) && snapshot.count > 0 ?
        snapshot.count :
        0;
    const count = validRadius ?
        Math.min(
            rawCount, MAX_PIECES, snapshot.in_play.length,
            Math.floor(snapshot.positions.length / 3)) :
        0;

    const snapAll = !smooth || !this.initialized || count !== this.count || r !== this.radiusM;
    if (snapAll) {
      for (let i = 0; i < count; i++) {
        this.inPlay[i] = snapshot.in_play[i] ? 1 : 0;
        this.moving[i] = 0;
        const b = 3 * i;
        const x = snapshot.positions[b];
        const y = snapshot.positions[b + 1];
        const z = snapshot.positions[b + 2];
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = x;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = y;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = z;
      }
      this.count = count;
      this.radiusM = r;
      this.initialized = true;
      this.active = false;
      this.elapsedSec = 0;
      if (!smooth) this.cadence.reset();
      else this.cadence.recordArrival(nowSec);
      if (mesh) this.flush(mesh);
      return false;
    }

    const duration = this.cadence.recordArrival(nowSec);
    let anyMoving = false;
    let needsImmediateFlush = false;

    for (let i = 0; i < count; i++) {
      const wasInPlay = this.inPlay[i] !== 0;
      const nowInPlay = snapshot.in_play[i] !== 0;
      this.inPlay[i] = nowInPlay ? 1 : 0;
      const b = 3 * i;
      const nx = snapshot.positions[b];
      const ny = snapshot.positions[b + 1];
      const nz = snapshot.positions[b + 2];

      if (!nowInPlay) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.moving[i] = 0;
        if (wasInPlay) needsImmediateFlush = true;
        continue;
      }

      const cx = this.currentXYZ[b];
      const cy = this.currentXYZ[b + 1];
      const cz = this.currentXYZ[b + 2];
      const dx = nx - cx;
      const dy = ny - cy;
      const dz = nz - cz;
      const distSq = dx * dx + dy * dy + dz * dz;

      if (!wasInPlay || !Number.isFinite(distSq) || distSq > PIECE_SNAP_DIST_SQ) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.moving[i] = 0;
        needsImmediateFlush = true;
      } else if (distSq <= PIECE_MOVE_EPSILON_SQ) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.moving[i] = 0;
      } else {
        this.startXYZ[b] = cx;
        this.startXYZ[b + 1] = cy;
        this.startXYZ[b + 2] = cz;
        this.targetXYZ[b] = nx;
        this.targetXYZ[b + 1] = ny;
        this.targetXYZ[b + 2] = nz;
        this.moving[i] = 1;
        anyMoving = true;
      }
    }

    this.elapsedSec = 0;
    this.durationSec = duration;
    this.active = anyMoving;
    if (mesh && (needsImmediateFlush || !anyMoving)) {
      this.flush(mesh);
    }
    return this.active;
  }

  step(dtSec: number, mesh?: THREE.InstancedMesh|null): boolean {
    if (!this.active) return false;
    const dt = Number.isFinite(dtSec) && dtSec > 0 ?
        Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
        0;
    this.elapsedSec += dt;
    const alpha = this.durationSec > 0 ? Math.min(1, this.elapsedSec / this.durationSec) : 1;

    if (alpha >= 1) {
      for (let i = 0; i < this.count; i++) {
        if (!this.moving[i]) continue;
        const b = 3 * i;
        this.currentXYZ[b] = this.targetXYZ[b];
        this.currentXYZ[b + 1] = this.targetXYZ[b + 1];
        this.currentXYZ[b + 2] = this.targetXYZ[b + 2];
        this.moving[i] = 0;
      }
      this.active = false;
    } else {
      for (let i = 0; i < this.count; i++) {
        if (!this.moving[i]) continue;
        const b = 3 * i;
        this.currentXYZ[b] = this.startXYZ[b] + (this.targetXYZ[b] - this.startXYZ[b]) * alpha;
        this.currentXYZ[b + 1] =
            this.startXYZ[b + 1] + (this.targetXYZ[b + 1] - this.startXYZ[b + 1]) * alpha;
        this.currentXYZ[b + 2] =
            this.startXYZ[b + 2] + (this.targetXYZ[b + 2] - this.startXYZ[b + 2]) * alpha;
      }
    }

    if (mesh) this.flush(mesh);
    return this.active;
  }
}
