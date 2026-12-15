// Pure shape-based decoders for `/world/state` (`world::WorldState`) and
// `/ego_pose3d/state` (`world::Pose3d`) telemetry channels.
//
// Works identically across live `TelemetryStore`, simulation, and `.tlog`
// `RecordedSource` snapshots because both live TLM3 and `studio_review`
// flatten structs into `<owner>/state/<field>` channels.
//
// Zero React or Three.js imports: Node.js unit tests run without WebGL.

import type {Snapshot} from '../core';
import type {ChannelInfo} from './types';

export const MAX_WORLD_OBJECTS = 32;

export const WORLD_OBJECT_CLASS = {
  Unknown: 0,
  GamePiece: 1,
  RobotBlue: 2,
  RobotRed: 3,
  FieldObjective: 4
} as const;

export type WorldObjectClass =
    typeof WORLD_OBJECT_CLASS[keyof typeof WORLD_OBJECT_CLASS];

export const WORLD_TRACKING_STATE = {
  Empty: 0,
  Tentative: 1,
  Confirmed: 2,
  Coasted: 3
} as const;

export type WorldTrackingState =
    typeof WORLD_TRACKING_STATE[keyof typeof WORLD_TRACKING_STATE];

export const WORLD_DEPTH_SOURCE = {
  None: 0,
  GeometryPrior: 1,
  MonocularDepth: 2,
  StereoOrLidar: 3,
  MultiCameraTriangulation: 4
} as const;

export type WorldDepthSource =
    typeof WORLD_DEPTH_SOURCE[keyof typeof WORLD_DEPTH_SOURCE];

export const DEFAULT_PIECE_RADIUS_M = 0.075;
export const DEFAULT_ROBOT_RADIUS_M = 0.45;
export const DEFAULT_OBJECTIVE_RADIUS_M = 0.35;

const MAX_U64_DIGITS_RE = /^\d{1,20}$/;

export type WorldObjectEntry = {
  track_id: number;
  class_id: number;
  object_class: WorldObjectClass;
  tracking_state: WorldTrackingState;
  depth_source: WorldDepthSource;
  x_m: number;
  y_m: number;
  z_m: number;
  vx_mps: number;
  vy_mps: number;
  vz_mps: number;
  yaw_rad: number;
  radius_m: number;
  confidence_frac: number;
  last_seen_ns: string;
  source_mask: number;
};

export type WorldStateView = {
  available: boolean;
  owner: string|null;
  valid: boolean;
  pose_valid: boolean;
  sample_time_ns: string;
  object_count: number;
  objects: WorldObjectEntry[];
};

export type EgoPose3dView = {
  owner: string;
  valid: boolean;
  x_m: number;
  y_m: number;
  z_m: number;
  roll_rad: number;
  pitch_rad: number;
  yaw_rad: number;
  attitude_valid: boolean;
  altitude_valid: boolean;
};

const EMPTY_WORLD_STATE: WorldStateView = {
  available: false,
  owner: null,
  valid: false,
  pose_valid: false,
  sample_time_ns: '0',
  object_count: 0,
  objects: []
};

function collectChannelNames(
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[]): Set<string> {
  const names = new Set<string>();
  for (const c of dictionary) {
    names.add(c.name);
  }
  if (snapshot) {
    for (const k of Object.keys(snapshot.channels)) {
      names.add(k);
    }
  }
  return names;
}

function collectCandidateOwners(names: ReadonlySet<string>): string[] {
  const owners = new Set<string>();
  for (const name of names) {
    const slash = name.indexOf('/');
    if (slash <= 0) continue;
    if (name.slice(slash + 1, slash + 7) !== 'state/') continue;
    owners.add(name.slice(0, slash));
  }
  return [...owners].sort((a, b) => (a < b ? -1 : a > b ? 1 : 0));
}

function defaultRadiusForClass(objectClass: WorldObjectClass): number {
  switch (objectClass) {
    case WORLD_OBJECT_CLASS.RobotBlue:
    case WORLD_OBJECT_CLASS.RobotRed:
      return DEFAULT_ROBOT_RADIUS_M;
    case WORLD_OBJECT_CLASS.FieldObjective:
      return DEFAULT_OBJECTIVE_RADIUS_M;
    default:
      return DEFAULT_PIECE_RADIUS_M;
  }
}

function readOptionalFinite(value: number|undefined, fallback: number): number|null {
  if (value === undefined) return fallback;
  return Number.isFinite(value) ? value : null;
}

function readUint64String(
    snapshot: Snapshot,
    channelName: string): string|null {
  const exact = snapshot.exact?.[channelName];
  if (typeof exact === 'string') {
    return MAX_U64_DIGITS_RE.test(exact) ? exact : null;
  }
  const value = snapshot.channels[channelName];
  if (value === undefined) return '0';
  if (!Number.isFinite(value) || value < 0) return null;
  return Math.trunc(value).toString();
}

function isValidObjectClass(v: number): v is WorldObjectClass {
  return Number.isInteger(v) &&
      v >= WORLD_OBJECT_CLASS.Unknown &&
      v <= WORLD_OBJECT_CLASS.FieldObjective;
}

function isValidTrackingState(v: number): v is WorldTrackingState {
  return Number.isInteger(v) &&
      v >= WORLD_TRACKING_STATE.Empty &&
      v <= WORLD_TRACKING_STATE.Coasted;
}

function isValidDepthSource(v: number): v is WorldDepthSource {
  return Number.isInteger(v) &&
      v >= WORLD_DEPTH_SOURCE.None &&
      v <= WORLD_DEPTH_SOURCE.MultiCameraTriangulation;
}

// Discovers the world-state telemetry owner by channel shape:
// `<owner>/state/{object_count, objects/0/track_id, objects/0/object_class}`,
// preferring `"world"` when present, else sorted first.
export function discoverWorldStateOwner(
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[] = []): string|null {
  const names = collectChannelNames(snapshot, dictionary);
  const matches: string[] = [];
  for (const owner of collectCandidateOwners(names)) {
    if (names.has(`${owner}/state/object_count`) &&
        names.has(`${owner}/state/objects/0/track_id`) &&
        names.has(`${owner}/state/objects/0/object_class`)) {
      matches.push(owner);
    }
  }
  if (matches.length === 0) return null;
  if (matches.includes('world')) return 'world';
  return matches[0];
}

// Discovers the 6-DoF ego pose owner by channel shape:
// `<owner>/state/{attitude_valid, altitude_valid, roll_rad, pitch_rad}`,
// preferring the normalized `poseTopic` owner if matching, else `"ego_pose3d"`,
// else sorted first.
export function discoverEgoPose3dOwner(
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[] = [],
    poseTopic?: string): string|null {
  const names = collectChannelNames(snapshot, dictionary);
  const matches: string[] = [];
  for (const owner of collectCandidateOwners(names)) {
    if (names.has(`${owner}/state/attitude_valid`) &&
        names.has(`${owner}/state/altitude_valid`) &&
        names.has(`${owner}/state/roll_rad`) &&
        names.has(`${owner}/state/pitch_rad`)) {
      matches.push(owner);
    }
  }
  if (matches.length === 0) return null;
  if (poseTopic) {
    const trimmed = poseTopic.replace(/^\/+/, '').replace(/\/+$/, '');
    const slash = trimmed.indexOf('/');
    const topicOwner = slash === -1 ? trimmed : trimmed.slice(0, slash);
    if (topicOwner && matches.includes(topicOwner)) return topicOwner;
  }
  if (matches.includes('ego_pose3d')) return 'ego_pose3d';
  return matches[0];
}

// Decodes `/world/state` (or remapped `<owner>/state`) from a live, sim, or
// recorded `.tlog` snapshot, discarding any object entry with non-finite fields
// fail-closed.
export function readWorldState(
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[] = []): WorldStateView {
  if (!snapshot) return EMPTY_WORLD_STATE;
  const owner = discoverWorldStateOwner(snapshot, dictionary);
  if (!owner) return EMPTY_WORLD_STATE;

  const ch = snapshot.channels;
  const rawCount = ch[`${owner}/state/object_count`];
  if (rawCount === undefined) return EMPTY_WORLD_STATE;
  if (!Number.isFinite(rawCount) || rawCount < 0) {
    return {
      available: true,
      owner,
      valid: false,
      pose_valid: false,
      sample_time_ns: '0',
      object_count: 0,
      objects: []
    };
  }

  const sampleTimeNs = readUint64String(snapshot, `${owner}/state/sample_time_ns`);
  if (sampleTimeNs === null) {
    return {
      available: true,
      owner,
      valid: false,
      pose_valid: false,
      sample_time_ns: '0',
      object_count: 0,
      objects: []
    };
  }

  const count = Math.min(MAX_WORLD_OBJECTS, Math.trunc(rawCount));
  const valid = ch[`${owner}/state/valid`] === 1;
  const poseValid = ch[`${owner}/state/pose_valid`] === 1;
  const objects: WorldObjectEntry[] = [];

  for (let i = 0; i < count; i++) {
    const prefix = `${owner}/state/objects/${i}`;
    const trackId = ch[`${prefix}/track_id`];
    const objectClassRaw = ch[`${prefix}/object_class`];
    const xM = ch[`${prefix}/x_m`];
    const yM = ch[`${prefix}/y_m`];
    const zM = ch[`${prefix}/z_m`];
    if (trackId === undefined || !Number.isFinite(trackId) ||
        !Number.isInteger(trackId) || trackId < 0) {
      continue;
    }
    if (objectClassRaw === undefined || !Number.isFinite(objectClassRaw) ||
        !isValidObjectClass(objectClassRaw)) {
      continue;
    }
    if (xM === undefined || yM === undefined || zM === undefined ||
        !Number.isFinite(xM) || !Number.isFinite(yM) || !Number.isFinite(zM)) {
      continue;
    }

    const trackingStateRaw = readOptionalFinite(
        ch[`${prefix}/tracking_state`], WORLD_TRACKING_STATE.Confirmed);
    if (trackingStateRaw === null || !isValidTrackingState(trackingStateRaw)) {
      continue;
    }
    if (trackingStateRaw === WORLD_TRACKING_STATE.Empty) {
      continue;
    }

    const depthSourceRaw = readOptionalFinite(
        ch[`${prefix}/depth_source`], WORLD_DEPTH_SOURCE.None);
    if (depthSourceRaw === null || !isValidDepthSource(depthSourceRaw)) {
      continue;
    }

    const classId = readOptionalFinite(ch[`${prefix}/class_id`], 0);
    const sourceMask = readOptionalFinite(ch[`${prefix}/source_mask`], 0);
    const vxMps = readOptionalFinite(ch[`${prefix}/vx_mps`], 0);
    const vyMps = readOptionalFinite(ch[`${prefix}/vy_mps`], 0);
    const vzMps = readOptionalFinite(ch[`${prefix}/vz_mps`], 0);
    const yawRad = readOptionalFinite(ch[`${prefix}/yaw_rad`], 0);
    const radiusM = readOptionalFinite(
        ch[`${prefix}/radius_m`], defaultRadiusForClass(objectClassRaw));
    const confidenceFrac = readOptionalFinite(ch[`${prefix}/confidence_frac`], 1);
    const lastSeenNs = readUint64String(snapshot, `${prefix}/last_seen_ns`);

    if (classId === null || !Number.isInteger(classId) || classId < 0 ||
        sourceMask === null || !Number.isInteger(sourceMask) || sourceMask < 0 ||
        vxMps === null || vyMps === null || vzMps === null || yawRad === null ||
        radiusM === null || radiusM < 0 ||
        confidenceFrac === null || confidenceFrac < 0 || confidenceFrac > 1 ||
        lastSeenNs === null) {
      continue;
    }

    objects.push({
      track_id: trackId,
      class_id: classId,
      object_class: objectClassRaw,
      tracking_state: trackingStateRaw,
      depth_source: depthSourceRaw,
      x_m: xM,
      y_m: yM,
      z_m: zM,
      vx_mps: vxMps,
      vy_mps: vyMps,
      vz_mps: vzMps,
      yaw_rad: yawRad,
      radius_m: radiusM,
      confidence_frac: confidenceFrac,
      last_seen_ns: lastSeenNs,
      source_mask: sourceMask
    });
  }

  return {
    available: true,
    owner,
    valid,
    pose_valid: poseValid,
    sample_time_ns: sampleTimeNs,
    object_count: count,
    objects
  };
}

// Decodes 6-DoF `world::Pose3d` from `<owner>/state/*`, returning null when
// absent, invalid (`valid !== 1`), or non-finite.
export function readEgoPose3d(
    snapshot: Snapshot|null|undefined,
    dictionary: readonly ChannelInfo[] = [],
    poseTopic?: string): EgoPose3dView|null {
  if (!snapshot) return null;
  const owner = discoverEgoPose3dOwner(snapshot, dictionary, poseTopic);
  if (!owner) return null;

  const ch = snapshot.channels;
  if (ch[`${owner}/state/valid`] !== 1) return null;

  const xM = ch[`${owner}/state/x_m`];
  const yM = ch[`${owner}/state/y_m`];
  const zM = ch[`${owner}/state/z_m`];
  const rollRad = ch[`${owner}/state/roll_rad`];
  const pitchRad = ch[`${owner}/state/pitch_rad`];
  const yawRad = ch[`${owner}/state/yaw_rad`];
  if (xM === undefined || yM === undefined || zM === undefined ||
      rollRad === undefined || pitchRad === undefined || yawRad === undefined ||
      !Number.isFinite(xM) || !Number.isFinite(yM) || !Number.isFinite(zM) ||
      !Number.isFinite(rollRad) || !Number.isFinite(pitchRad) || !Number.isFinite(yawRad)) {
    return null;
  }

  return {
    owner,
    valid: true,
    x_m: xM,
    y_m: yM,
    z_m: zM,
    roll_rad: rollRad,
    pitch_rad: pitchRad,
    yaw_rad: yawRad,
    attitude_valid: ch[`${owner}/state/attitude_valid`] === 1,
    altitude_valid: ch[`${owner}/state/altitude_valid`] === 1
  };
}
