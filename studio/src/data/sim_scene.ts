// Static 3D simulation scene schema (`GET /sim/scene.json` live,
// `GET /review/<id>/sim/scene.json` recorded) plus pure readers for 6-DoF
// chassis pose, 2D estimator overlay, swerve wheel contacts (`/sim/state/wheels`),
// and camera/AprilTag visibility masks (`/sim/state/vision`) (REQ-DEV-56).
//
// Zero React or WebGL imports: unit tests exercise every parser, pose resolver,
// wheel cue, and 64-bit visibility mask directly under Node.

import {poseError, type PlanarPose, type Pose, type Snapshot} from '../core';
import {discoverEstimators, discoverPoseTopic} from './discovery';
import {bridgeHttpUrl} from './http';
import type {ChannelInfo} from './types';
import {boundedString, fail, list, nonNegInt, parsing, record} from './validate';
import {readEgoPose3d} from './world_state';

// Matches studio/bridge/main.cc kMaxSimSceneBytes and
// studio/review/review.h kMaxSimSceneBytes (256 KiB).
export const MAX_SIM_SCENE_BYTES = 256 * 1024;

export const MAX_SCENE_GEOMS = 1024;
export const MAX_SCENE_MODULES = 8;
export const MAX_SCENE_CAMERAS = 16;
export const MAX_SCENE_TAGS = 256;
export const MAX_WHEEL_MODULES = 8;
export const MAX_VISION_CAMERAS = 8;

const MAX_NAME_CHARS = 256;
const MAX_U64 = 0xffffffffffffffffn;

export type SimSceneGeomKind = 'box'|'cylinder'|'sphere'|'capsule';
export type Vec3 = [number, number, number];
export type QuatWxyz = [number, number, number, number];
export type Rgba = [number, number, number, number];

export type SimSceneGeom = {
  name: string;
  kind: SimSceneGeomKind;
  pos_m: Vec3;
  quat_wxyz: QuatWxyz;
  size_m: Vec3;
  rgba: Rgba;
};

export type SimSceneField = {
  length_m: number;
  width_m: number;
  geoms: SimSceneGeom[];
};

export type SimSceneModule = {
  name: string;
  pos_m: Vec3;
};

export type SimSceneRobot = {
  frame_m: Vec3;
  bumper_m: Vec3;
  bumper_z_m: number;
  wheel_radius_m: number;
  wheel_width_m: number;
  modules: SimSceneModule[];
};

export type SimSceneCamera = {
  name: string;
  camera_id: number;
  pos_m: Vec3;
  rpy_rad: Vec3;
  hfov_rad: number;
  vfov_rad: number;
  max_range_m: number;
};

export type SimSceneTag = {
  id: number;
  pos_m: Vec3;
  quat_wxyz: QuatWxyz;
  size_m: number;
};

export type SimScene = {
  version: 1;
  field: SimSceneField;
  robot: SimSceneRobot|null;
  cameras: SimSceneCamera[];
  tags: SimSceneTag[];
};

export type SimSceneStatus = 'idle'|'loading'|'ready'|'absent'|'too_large'|'error';

export type SimSceneState = {
  scene: SimScene|null;
  status: SimSceneStatus;
  error: string;
};

export const EMPTY_SIM_SCENE_STATE: SimSceneState = {
  scene: null,
  status: 'idle',
  error: ''
};

const GEOM_KINDS: ReadonlySet<string> = new Set(['box', 'cylinder', 'sphere', 'capsule']);

function finiteNumber(value: unknown, where: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value))
    fail(`${where} must be a finite number`);
  return value as number;
}

function positiveNumber(value: unknown, where: string): number {
  const n = finiteNumber(value, where);
  if (n <= 0) fail(`${where} must be greater than 0`);
  return n;
}

function vec3(value: unknown, where: string): Vec3 {
  if (!Array.isArray(value) || value.length !== 3)
    fail(`${where} must be a 3-element array`);
  return [
    finiteNumber(value[0], `${where}[0]`),
    finiteNumber(value[1], `${where}[1]`),
    finiteNumber(value[2], `${where}[2]`)
  ];
}

function positiveVec3(value: unknown, where: string): Vec3 {
  const v = vec3(value, where);
  if (v[0] <= 0 || v[1] <= 0 || v[2] <= 0)
    fail(`${where} elements must be greater than 0`);
  return v;
}

function quatWxyz(value: unknown, where: string): QuatWxyz {
  if (!Array.isArray(value) || value.length !== 4)
    fail(`${where} must be a 4-element quaternion [w, x, y, z]`);
  const w = finiteNumber(value[0], `${where}[0]`);
  const x = finiteNumber(value[1], `${where}[1]`);
  const y = finiteNumber(value[2], `${where}[2]`);
  const z = finiteNumber(value[3], `${where}[3]`);
  const norm = Math.hypot(w, x, y, z);
  if (!(norm > 1e-9)) fail(`${where} must have non-zero norm`);
  return [w / norm, x / norm, y / norm, z / norm];
}

function rgba(value: unknown, where: string): Rgba {
  if (!Array.isArray(value) || value.length !== 4)
    fail(`${where} must be a 4-element RGBA array`);
  const clamp01 = (n: number) => n < 0 ? 0 : n > 1 ? 1 : n;
  return [
    clamp01(finiteNumber(value[0], `${where}[0]`)),
    clamp01(finiteNumber(value[1], `${where}[1]`)),
    clamp01(finiteNumber(value[2], `${where}[2]`)),
    clamp01(finiteNumber(value[3], `${where}[3]`))
  ];
}

function parseGeom(raw: unknown, where: string): SimSceneGeom {
  const obj = record(raw, where);
  const kind = obj.kind;
  if (typeof kind !== 'string' || !GEOM_KINDS.has(kind))
    fail(`${where}.kind must be box, cylinder, sphere or capsule`);
  const size = vec3(obj.size_m, `${where}.size_m`);
  if (kind === 'box') {
    if (size[0] <= 0 || size[1] <= 0 || size[2] <= 0)
      fail(`${where}.size_m box half-extents must be > 0`);
  } else if (kind === 'cylinder' || kind === 'capsule') {
    if (size[0] <= 0 || size[1] <= 0)
      fail(`${where}.size_m radius and half-length must be > 0`);
  } else if (size[0] <= 0) {
    fail(`${where}.size_m sphere radius must be > 0`);
  }
  return {
    name: boundedString(obj, 'name', MAX_NAME_CHARS),
    kind: kind as SimSceneGeomKind,
    pos_m: vec3(obj.pos_m, `${where}.pos_m`),
    quat_wxyz: quatWxyz(obj.quat_wxyz, `${where}.quat_wxyz`),
    size_m: size,
    rgba: rgba(obj.rgba, `${where}.rgba`)
  };
}

function parseField(raw: unknown): SimSceneField {
  const obj = record(raw, 'field');
  const geomsRaw = obj.geoms === undefined ? [] : list(obj, 'geoms', MAX_SCENE_GEOMS);
  return {
    length_m: positiveNumber(obj.length_m, 'field.length_m'),
    width_m: positiveNumber(obj.width_m, 'field.width_m'),
    geoms: geomsRaw.map((entry, i) => parseGeom(entry, `field.geoms[${i}]`))
  };
}

function parseRobot(raw: unknown): SimSceneRobot {
  const obj = record(raw, 'robot');
  const modulesRaw = obj.modules === undefined ? [] : list(obj, 'modules', MAX_SCENE_MODULES);
  const modules: SimSceneModule[] = modulesRaw.map((entry, i) => {
    const m = record(entry, `robot.modules[${i}]`);
    return {
      name: boundedString(m, 'name', MAX_NAME_CHARS),
      pos_m: vec3(m.pos_m, `robot.modules[${i}].pos_m`)
    };
  });
  return {
    frame_m: positiveVec3(obj.frame_m, 'robot.frame_m'),
    bumper_m: positiveVec3(obj.bumper_m, 'robot.bumper_m'),
    bumper_z_m: finiteNumber(obj.bumper_z_m, 'robot.bumper_z_m'),
    wheel_radius_m: positiveNumber(obj.wheel_radius_m, 'robot.wheel_radius_m'),
    wheel_width_m: positiveNumber(obj.wheel_width_m, 'robot.wheel_width_m'),
    modules
  };
}

function parseCamera(raw: unknown, where: string): SimSceneCamera {
  const obj = record(raw, where);
  const hfov = positiveNumber(obj.hfov_rad, `${where}.hfov_rad`);
  const vfov = positiveNumber(obj.vfov_rad, `${where}.vfov_rad`);
  if (hfov >= Math.PI) fail(`${where}.hfov_rad must be less than pi`);
  if (vfov >= Math.PI) fail(`${where}.vfov_rad must be less than pi`);
  return {
    name: boundedString(obj, 'name', MAX_NAME_CHARS),
    camera_id: nonNegInt(obj.camera_id, `${where}.camera_id`),
    pos_m: vec3(obj.pos_m, `${where}.pos_m`),
    rpy_rad: vec3(obj.rpy_rad, `${where}.rpy_rad`),
    hfov_rad: hfov,
    vfov_rad: vfov,
    max_range_m: positiveNumber(obj.max_range_m, `${where}.max_range_m`)
  };
}

function parseTag(raw: unknown, where: string): SimSceneTag {
  const obj = record(raw, where);
  const id = nonNegInt(obj.id, `${where}.id`);
  if (id < 1) fail(`${where}.id must be >= 1`);
  return {
    id,
    pos_m: vec3(obj.pos_m, `${where}.pos_m`),
    quat_wxyz: quatWxyz(obj.quat_wxyz, `${where}.quat_wxyz`),
    size_m: positiveNumber(obj.size_m, `${where}.size_m`)
  };
}

export function parseSimScene(raw: string): SimScene {
  if (raw.length > MAX_SIM_SCENE_BYTES) fail('Invalid sim scene: document too large');
  return parsing('sim scene', () => {
    const doc = record(JSON.parse(raw), 'sim scene');
    if (doc.version !== 1) fail('version must be 1');
    const field = parseField(doc.field);
    const robot = doc.robot === undefined || doc.robot === null ? null : parseRobot(doc.robot);
    const camerasRaw = doc.cameras === undefined ? [] : list(doc, 'cameras', MAX_SCENE_CAMERAS);
    const tagsRaw = doc.tags === undefined ? [] : list(doc, 'tags', MAX_SCENE_TAGS);
    return {
      version: 1,
      field,
      robot,
      cameras: camerasRaw.map((entry, i) => parseCamera(entry, `cameras[${i}]`)),
      tags: tagsRaw.map((entry, i) => parseTag(entry, `tags[${i}]`))
    };
  });
}

// Where to fetch GET /sim/scene.json given the live telemetry WebSocket URL.
export function simSceneUrl(socketUrl: string): string|null {
  return bridgeHttpUrl(socketUrl, '/sim/scene.json');
}

// --- 6-DoF truth & 2D estimate pose readers ---------------------------------

export type SimTruthReading = {
  pose: Pose;
  has3d: boolean;
};

// Reads 6-DoF simulation ground truth from `/sim/state/chassis`
// (`sim/state/chassis/{x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad}`), falling back
// to 2D `/sim/state` (`sim/state/pose/{x_m,y_m,yaw_rad}`) when absent.
export function simChassisPose(snapshot: Snapshot|null|undefined): SimTruthReading|null {
  if (!snapshot) return null;
  const ch = snapshot.channels;
  const cx = ch['sim/state/chassis/x_m'];
  const cy = ch['sim/state/chassis/y_m'];
  const cz = ch['sim/state/chassis/z_m'];
  const croll = ch['sim/state/chassis/roll_rad'];
  const cpitch = ch['sim/state/chassis/pitch_rad'];
  const cyaw = ch['sim/state/chassis/yaw_rad'];
  if ([cx, cy, cz, croll, cpitch, cyaw].every(Number.isFinite)) {
    return {
      pose: {x: cx, y: cy, z: cz, roll: croll, pitch: cpitch, yaw: cyaw},
      has3d: true
    };
  }
  const px = ch['sim/state/pose/x_m'];
  const py = ch['sim/state/pose/y_m'];
  const pyaw = ch['sim/state/pose/yaw_rad'];
  if ([px, py, pyaw].every(Number.isFinite)) {
    const pz = ch['sim/state/pose/z_m'];
    const proll = ch['sim/state/pose/roll_rad'];
    const ppitch = ch['sim/state/pose/pitch_rad'];
    const has3d = [pz, proll, ppitch].every(Number.isFinite);
    return {
      pose: {
        x: px,
        y: py,
        z: has3d ? pz : 0,
        roll: has3d ? proll : 0,
        pitch: has3d ? ppitch : 0,
        yaw: pyaw
      },
      has3d
    };
  }
  return null;
}

function readPlanarAtPrefix(ch: Record<string, number>,
                            xKey: string, yKey: string, yawKey: string,
                            validKey?: string): PlanarPose|null {
  const x = ch[xKey], y = ch[yKey], yaw = ch[yawKey];
  if (![x, y, yaw].every(Number.isFinite)) return null;
  if (validKey !== undefined && ch[validKey] !== undefined && ch[validKey] !== 1)
    return null;
  return {x, y, yaw};
}

// Reads the 2D pose estimator state from a snapshot: discovered estimator
// (`<owner>/state/pose/{x_m,y_m,yaw_rad}`), configured non-sim `poseTopic`, or
// direct `/pose_estimator/state` channels (`pose/x_m` or flat `x_m`).
export function estimatedPose2d(snapshot: Snapshot|null|undefined,
                                dictionary: readonly ChannelInfo[] = [],
                                poseTopic?: string): PlanarPose|null {
  if (!snapshot) return null;
  const ch = snapshot.channels;

  // 1. Explicit non-sim pose_topic (e.g. `/pose_estimator/state`).
  if (poseTopic && !poseTopic.replace(/^\/+/, '').startsWith('sim/')) {
    const discovered = discoverPoseTopic(dictionary as ChannelInfo[], poseTopic);
    if (discovered) {
      const reading = readPlanarAtPrefix(ch, discovered.x, discovered.y, discovered.yaw, discovered.valid);
      if (reading) return reading;
    }
  }

  // 2. Discovered estimator by observation_accepted_count.
  for (const est of discoverEstimators(dictionary as ChannelInfo[])) {
    const nested = readPlanarAtPrefix(
        ch, `${est.name}/state/pose/x_m`, `${est.name}/state/pose/y_m`,
        `${est.name}/state/pose/yaw_rad`, `${est.name}/state/valid`);
    if (nested) return nested;
    const flat = readPlanarAtPrefix(
        ch, `${est.name}/state/x_m`, `${est.name}/state/y_m`,
        `${est.name}/state/yaw_rad`, `${est.name}/state/valid`);
    if (flat) return flat;
  }

  // 3. Direct fallback on conventional `/pose_estimator/state` channel names.
  return readPlanarAtPrefix(
             ch, 'pose_estimator/state/pose/x_m', 'pose_estimator/state/pose/y_m',
             'pose_estimator/state/pose/yaw_rad', 'pose_estimator/state/valid') ??
      readPlanarAtPrefix(
          ch, 'pose_estimator/state/x_m', 'pose_estimator/state/y_m',
          'pose_estimator/state/yaw_rad', 'pose_estimator/state/valid');
}

export type GhostKind = 'estimate'|'truth';

export type ViewportPoses = {
  // Primary 6-DoF chassis pose to render solidly (null when pose unavailable).
  primary: {pose: Pose; stale: boolean; source: 'truth'|'chassis'}|null;
  // Optional 2D overlay ghost when both truth and estimate exist.
  ghost: {pose: PlanarPose; kind: GhostKind}|null;
  // Truth-vs-estimate error when both poses are present and finite.
  delta: {position_m: number; heading_deg: number}|null;
};

const DISTINCT_POSE_EPS_M = 1e-6;
const DISTINCT_POSE_EPS_RAD = 1e-6;

function isFinitePoseValue(pose: Pose): boolean {
  return Number.isFinite(pose.x) && Number.isFinite(pose.y) &&
      Number.isFinite(pose.z) && Number.isFinite(pose.roll) &&
      Number.isFinite(pose.pitch) && Number.isFinite(pose.yaw);
}

function isDistinctPlanarPose(a: PlanarPose, b: PlanarPose): boolean {
  return Math.hypot(a.x - b.x, a.y - b.y) > DISTINCT_POSE_EPS_M ||
      Math.abs(a.yaw - b.yaw) > DISTINCT_POSE_EPS_RAD;
}

// Resolves the primary 6-DoF chassis, optional 2D comparison ghost, and pose
// delta cleanly across all configurations:
//   - /sim/state/chassis (6-DoF)                              -> primary truth (6-DoF), ghost estimate
//   - /ego_pose3d/state (6-DoF Pose3d, live or .tlog replay)  -> primary 6-DoF chassis, optional distinct ghost
//   - pose_topic = /pose_estimator/state + 2D /sim/state      -> primary chassis (estimate), ghost truth
//   - real robot (no sim or Pose3d channels)                  -> primary chassis, no ghost
export function resolveViewportPoses(
    chassisReading: {pose: Pose; stale: boolean}|null,
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[] = [],
    poseTopic?: string,
    truthStale?: boolean,
    egoPose3dStale?: boolean): ViewportPoses {
  const validChassis = chassisReading && isFinitePoseValue(chassisReading.pose) ?
      chassisReading : null;
  const truth = simChassisPose(snapshot);
  const estimate = estimatedPose2d(snapshot, dictionary, poseTopic);

  // Case A: Full 6-DoF sim truth channel is present -> render it as the 6-DoF
  // primary robot even if [studio] pose_topic (e.g. /pose_estimator/state) is
  // currently invalid or absent, and overlay the 2D estimate when available.
  if (truth && truth.has3d) {
    const estFromChassis = validChassis &&
            !(poseTopic && poseTopic.replace(/^\/+/, '').startsWith('sim/')) ?
        {x: validChassis.pose.x, y: validChassis.pose.y, yaw: validChassis.pose.yaw} :
        null;
    const est = estimate ?? estFromChassis;
    // Avoid duplicating identical pose as a ghost if pose_topic was already
    // `/sim/state/chassis` and no separate estimator exists.
    const distinctEstimate = est && (estimate !== null ||
        isDistinctPlanarPose(est, truth.pose));
    const ghostPose = distinctEstimate ? est : null;
    const isTruthStale = truthStale ?? (validChassis ? validChassis.stale : false);
    return {
      primary: {pose: truth.pose, stale: isTruthStale, source: 'truth'},
      ghost: ghostPose ? {pose: ghostPose, kind: 'estimate'} : null,
      delta: ghostPose ? poseError(ghostPose, truth.pose) : null
    };
  }

  // Case A2: Decoupled 6-DoF Pose3d (/ego_pose3d/state) is present -> render
  // 3D roll/pitch/z ahead of 2D validChassis (and even when validChassis is
  // null) so 2D [studio] pose_topic never masks real-robot 3D tilt.
  const egoPose = readEgoPose3d(snapshot, dictionary, poseTopic);
  if (egoPose) {
    const primaryPose: Pose = {
      x: egoPose.x_m,
      y: egoPose.y_m,
      z: egoPose.z_m,
      roll: egoPose.roll_rad,
      pitch: egoPose.pitch_rad,
      yaw: egoPose.yaw_rad
    };
    const normalizedTopic = poseTopic ? poseTopic.replace(/^\/+/, '').replace(/\/+$/, '') : '';
    const topicIsEgo = normalizedTopic === `${egoPose.owner}/state` ||
        normalizedTopic === egoPose.owner;
    const isEgoStale = egoPose3dStale ?? (topicIsEgo && validChassis ? validChassis.stale : false);
    if (truth && isDistinctPlanarPose(primaryPose, truth.pose)) {
      const truthPlanar: PlanarPose = {x: truth.pose.x, y: truth.pose.y, yaw: truth.pose.yaw};
      return {
        primary: {pose: primaryPose, stale: isEgoStale, source: 'chassis'},
        ghost: {pose: truthPlanar, kind: 'truth'},
        delta: poseError(primaryPose, truthPlanar)
      };
    }
    const estFromChassis = validChassis && !topicIsEgo &&
            !(poseTopic && poseTopic.replace(/^\/+/, '').startsWith('sim/')) ?
        {x: validChassis.pose.x, y: validChassis.pose.y, yaw: validChassis.pose.yaw} :
        null;
    const est = estimate ?? estFromChassis;
    if (est && isDistinctPlanarPose(est, primaryPose)) {
      return {
        primary: {pose: primaryPose, stale: isEgoStale, source: 'chassis'},
        ghost: {pose: est, kind: 'estimate'},
        delta: poseError(est, primaryPose)
      };
    }
    return {
      primary: {pose: primaryPose, stale: isEgoStale, source: 'chassis'},
      ghost: null,
      delta: null
    };
  }

  if (!validChassis) {
    return {primary: null, ghost: null, delta: null};
  }

  // Case B: 2D sim truth is present alongside a chassis pose (e.g. demo or 2D sim).
  if (truth) {
    // If explicit estimator channels exist and differ from chassisReading,
    // treat chassisReading as primary (likely 6-DoF Frame.chassis) and estimate
    // as ghost; otherwise chassisReading is the estimate and truth is the ghost.
    const primaryIsSim =
        poseTopic !== undefined && poseTopic.replace(/^\/+/, '').startsWith('sim/');
    if (primaryIsSim && estimate) {
      return {
        primary: {pose: validChassis.pose, stale: validChassis.stale, source: 'truth'},
        ghost: {pose: estimate, kind: 'estimate'},
        delta: poseError(estimate, validChassis.pose)
      };
    }
    return {
      primary: {pose: validChassis.pose, stale: validChassis.stale, source: 'chassis'},
      ghost: {pose: {x: truth.pose.x, y: truth.pose.y, yaw: truth.pose.yaw}, kind: 'truth'},
      delta: poseError(validChassis.pose, truth.pose)
    };
  }

  // Case C: Real robot or standalone frame without sim truth channels.
  return {
    primary: {pose: validChassis.pose, stale: validChassis.stale, source: 'chassis'},
    ghost: null,
    delta: null
  };
}

// Grace window holding the active live pose source/ghost across transient
// 1-tick channel absences so the viewport never teleports `truth -> estimate ->
// truth` or unmounts/rebuilds the ghost mesh on a single dropped tick.
export const POSE_SOURCE_GRACE_SEC = 0.25;

export class ViewportPoseStabilizer {
  private lastPrimary: ViewportPoses['primary'] = null;
  private lastGhost: ViewportPoses['ghost'] = null;
  private lastDelta: ViewportPoses['delta'] = null;
  private lastTruthSec: number|null = null;
  private lastPrimarySec: number|null = null;
  private lastGhostSec: number|null = null;

  reset(): void {
    this.lastPrimary = null;
    this.lastGhost = null;
    this.lastDelta = null;
    this.lastTruthSec = null;
    this.lastPrimarySec = null;
    this.lastGhostSec = null;
  }

  stabilize(
      raw: ViewportPoses,
      nowSec: number,
      liveSmooth: boolean,
      graceSec = POSE_SOURCE_GRACE_SEC): ViewportPoses {
    if (!liveSmooth || !Number.isFinite(nowSec) || graceSec <= 0) {
      this.reset();
      return raw;
    }

    let primary = raw.primary;
    let ghost = raw.ghost;
    let delta = raw.delta;

    // 1. Protect 6-DoF truth primary from falling back to 2D estimate or null
    // on a transient < 250 ms absence of `/sim/state/chassis`.
    if (primary?.source === 'truth') {
      this.lastTruthSec = nowSec;
      this.lastPrimary = primary;
      this.lastPrimarySec = nowSec;
    } else if (this.lastTruthSec !== null &&
        this.lastPrimary?.source === 'truth' &&
        nowSec - this.lastTruthSec < graceSec) {
      // If fallback produced a chassis (estimate) pose, preserve it as the
      // estimate ghost while holding the last 6-DoF truth primary.
      if (ghost === null && primary !== null) {
        const est = {x: primary.pose.x, y: primary.pose.y, yaw: primary.pose.yaw};
        if (isDistinctPlanarPose(est, this.lastPrimary.pose)) {
          ghost = {pose: est, kind: 'estimate'};
          delta = poseError(est, this.lastPrimary.pose);
        }
      }
      primary = this.lastPrimary;
    } else if (primary !== null) {
      this.lastTruthSec = null;
      this.lastPrimary = primary;
      this.lastPrimarySec = nowSec;
    } else if (this.lastPrimary !== null &&
        this.lastPrimarySec !== null &&
        nowSec - this.lastPrimarySec < graceSec) {
      primary = this.lastPrimary;
    } else {
      this.lastTruthSec = null;
      this.lastPrimary = null;
      this.lastPrimarySec = null;
    }

    // 2. Hold ghost across transient < 250 ms absences so PoseGhostMesh is not
    // unmounted/disposed and recreated on a single missed estimator tick.
    if (ghost !== null) {
      this.lastGhost = ghost;
      this.lastDelta = delta;
      this.lastGhostSec = nowSec;
    } else if (this.lastGhost !== null &&
        this.lastGhostSec !== null &&
        nowSec - this.lastGhostSec < graceSec) {
      ghost = this.lastGhost;
      delta = this.lastDelta;
    } else {
      this.lastGhost = null;
      this.lastDelta = null;
      this.lastGhostSec = null;
    }

    return {primary, ghost, delta};
  }
}

// --- Swerve wheel contact telemetry (`/sim/state/wheels`) -------------------

export type WheelSlipSeverity = 'neutral'|'warn'|'slip';

export type WheelContactSample = {
  index: number;
  steer_rad: number;
  wheel_speed_rps: number;
  normal_force_n: number;
  slip_mps: number;
  severity: WheelSlipSeverity;
};

export type WheelContactsState = {
  available: boolean;
  wheel_count: number;
  wheels: WheelContactSample[];
};

export const SLIP_WARN_MPS = 0.25;
export const SLIP_SEVERE_MPS = 0.75;
export const NOMINAL_WHEEL_LOAD_N = 150;
export const MAX_FORCE_BAR_HEIGHT_M = 0.48;

export function wheelSlipSeverity(slipMps: number): WheelSlipSeverity {
  const mag = Math.abs(slipMps);
  if (!Number.isFinite(mag) || mag < SLIP_WARN_MPS) return 'neutral';
  if (mag < SLIP_SEVERE_MPS) return 'warn';
  return 'slip';
}

export function wheelSlipColor(severity: WheelSlipSeverity): string {
  switch (severity) {
    case 'slip':
      return '#ff5c72';
    case 'warn':
      return '#f2b84b';
    default:
      return '#5c7a8d';
  }
}

export function normalForceHeightM(forceN: number, nominalN = NOMINAL_WHEEL_LOAD_N): number {
  if (!Number.isFinite(forceN) || forceN <= 0 || nominalN <= 0) return 0;
  // Nominal static load maps to ~0.24 m; peaks saturate cleanly at MAX_FORCE_BAR_HEIGHT_M.
  const scaled = (forceN / nominalN) * 0.24;
  return Math.min(MAX_FORCE_BAR_HEIGHT_M, Math.max(0.015, scaled));
}

// Reads `/sim/state/wheels` channels flattened by talOS/telemetry/channels.cc
// (`sim/state/wheels/<field>/<index>`).
export function readWheelContacts(snapshot: Snapshot|null|undefined): WheelContactsState {
  if (!snapshot) return {available: false, wheel_count: 0, wheels: []};
  const ch = snapshot.channels;
  const rawCount = ch['sim/state/wheels/wheel_count'];
  if (rawCount === undefined || !Number.isFinite(rawCount)) {
    return {available: false, wheel_count: 0, wheels: []};
  }
  const count = Math.max(0, Math.min(MAX_WHEEL_MODULES, Math.trunc(rawCount)));
  const wheels: WheelContactSample[] = [];
  const finiteOrZero = (value: number|undefined) =>
      value !== undefined && Number.isFinite(value) ? value : 0;
  for (let i = 0; i < count; i++) {
    const steer = finiteOrZero(ch[`sim/state/wheels/steer_rad/${i}`]);
    const speed = finiteOrZero(ch[`sim/state/wheels/wheel_speed_rps/${i}`]);
    const force = Math.max(0, finiteOrZero(ch[`sim/state/wheels/normal_force_n/${i}`]));
    const slip = finiteOrZero(ch[`sim/state/wheels/slip_mps/${i}`]);
    wheels.push({
      index: i,
      steer_rad: steer,
      wheel_speed_rps: speed,
      normal_force_n: force,
      slip_mps: slip,
      severity: wheelSlipSeverity(slip)
    });
  }
  return {available: true, wheel_count: count, wheels};
}

// --- Vision visibility telemetry (`/sim/state/vision`) ----------------------

export type CameraVisibility = {
  camera_id: number;
  visible_tag_mask: bigint;
};

export type VisionVisibilityState = {
  available: boolean;
  camera_count: number;
  tag_count: number;
  cameras: CameraVisibility[];
  any_visible_mask: bigint;
};

// Decodes a 64-bit unsigned tag visibility mask losslessly from `Snapshot.exact`
// (for all 64 bits: tag IDs 1..64), falling back to safe integer `Number` values.
export function decodeTagMask(snapshot: Snapshot, channelName: string): bigint {
  const exact = snapshot.exact?.[channelName];
  if (typeof exact === 'string' && /^\d{1,20}$/.test(exact)) {
    const parsed = BigInt(exact);
    if (parsed >= 0n && parsed <= MAX_U64) return parsed;
  }
  const value = snapshot.channels[channelName];
  if (typeof value === 'number' && Number.isFinite(value) && value >= 0 &&
      value <= Number.MAX_SAFE_INTEGER) {
    return BigInt(Math.trunc(value));
  }
  return 0n;
}

// 1-based AprilTag IDs 1..64 map to bit `tagId - 1` (0..63).
export function isTagVisibleInMask(mask: bigint, tagId: number): boolean {
  if (!Number.isInteger(tagId) || tagId < 1 || tagId > 64) return false;
  return ((mask >> BigInt(tagId - 1)) & 1n) !== 0n;
}

export function readVisionVisibility(snapshot: Snapshot|null|undefined): VisionVisibilityState {
  if (!snapshot) {
    return {
      available: false,
      camera_count: 0,
      tag_count: 0,
      cameras: [],
      any_visible_mask: 0n
    };
  }
  const ch = snapshot.channels;
  const rawCamCount = ch['sim/state/vision/camera_count'];
  if (rawCamCount === undefined || !Number.isFinite(rawCamCount)) {
    return {
      available: false,
      camera_count: 0,
      tag_count: 0,
      cameras: [],
      any_visible_mask: 0n
    };
  }
  const cameraCount = Math.max(0, Math.min(MAX_VISION_CAMERAS, Math.trunc(rawCamCount)));
  const rawTagCount = ch['sim/state/vision/tag_count'];
  const tagCount = rawTagCount !== undefined && Number.isFinite(rawTagCount) && rawTagCount >= 0 ?
      Math.trunc(rawTagCount) : 0;

  const cameras: CameraVisibility[] = [];
  let anyVisible = 0n;
  for (let i = 0; i < cameraCount; i++) {
    const rawId = ch[`sim/state/vision/camera_id/${i}`];
    const cameraId = rawId !== undefined && Number.isFinite(rawId) && rawId >= 0 ?
        Math.trunc(rawId) : i;
    const mask = decodeTagMask(snapshot, `sim/state/vision/visible_tag_mask/${i}`);
    anyVisible |= mask;
    cameras.push({camera_id: cameraId, visible_tag_mask: mask});
  }
  return {
    available: true,
    camera_count: cameraCount,
    tag_count: tagCount,
    cameras,
    any_visible_mask: anyVisible
  };
}

export function tagVisibleCameraIds(vision: VisionVisibilityState, tagId: number): number[] {
  if (!vision.available) return [];
  const out: number[] = [];
  for (const cam of vision.cameras) {
    if (isTagVisibleInMask(cam.visible_tag_mask, tagId)) out.push(cam.camera_id);
  }
  return out;
}

export function countVisibleTags(vision: VisionVisibilityState,
                                 tags: readonly SimSceneTag[]): number {
  if (!vision.available || tags.length === 0) return 0;
  let count = 0;
  for (const tag of tags) {
    if (isTagVisibleInMask(vision.any_visible_mask, tag.id)) count++;
  }
  return count;
}

// Whether a snapshot carries simulation-specific 3D/wheel/vision channels.
export function hasSimTelemetry(snapshot: Snapshot|null|undefined): boolean {
  if (!snapshot) return false;
  const ch = snapshot.channels;
  return ch['sim/state/chassis/x_m'] !== undefined ||
      ch['sim/state/wheels/wheel_count'] !== undefined ||
      ch['sim/state/vision/camera_count'] !== undefined;
}
