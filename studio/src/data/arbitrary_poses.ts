// Pure discovery, overlay configuration, rigid-body 3D composition, and
// snapshot/series readers for arbitrary 2D and 3D telemetry poses.
//
// Consumed by both Studio's 2D Field panel and 3D Pose3d viewport. Zero React
// or Three.js imports so Node.js unit tests run cleanly without WebGL or DOM.
//
// Coordinate frame convention (matching talOS geometry::Pose2d/Pose3d and
// world::Pose3d): right-handed Z-up (+X forward, +Y left, +Z up) with
// intrinsic Z-Y'-X'' Euler angles (yaw about +Z, pitch about +Y', roll about
// +X''; rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll)).

import type {Pose, Snapshot} from '../core';
import type {ChannelInfo, Series} from './types';

export type ArbitraryPoseKind = 'pose2d'|'pose3d';

export type DiscoveredPose = {
  id: string;
  label: string;
  kind: ArbitraryPoseKind;
  x: string;
  y: string;
  z: string|null;
  roll: string|null;
  pitch: string|null;
  yaw: string;
  valid: string|null;
};

export type PoseOverlayStyle = 'axes'|'ghost'|'marker';
export type PoseOverlayFrame = 'field'|'robot';

export type PoseOverlayConfig = {
  id: string;
  color: string;
  style: PoseOverlayStyle;
  frame: PoseOverlayFrame;
  trail: boolean;
  visible: boolean;
};

export type ResolvedArbitraryPose = {
  id: string;
  label: string;
  kind: ArbitraryPoseKind;
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
  valid: boolean;
  hasValidChannel: boolean;
};

export type ArbitraryPoseTrailPoint = {
  x: number;
  y: number;
  z: number;
  tNs: string;
};

// Maximum number of simultaneous arbitrary pose overlays persisted in panel
// config so untrusted/corrupted layouts cannot allocate unbounded visuals.
export const MAX_POSE_OVERLAYS = 32;
export const MAX_POSE_OVERLAY_ID_LENGTH = 256;

// High-contrast hues chosen for legibility over Studio's dark field and 3D
// floor surfaces.
export const POSE_OVERLAY_PALETTE: readonly string[] = [
  '#48e1cf',
  '#ffbd69',
  '#f59be0',
  '#c6e06a',
  '#b59bff',
  '#ff778b',
  '#8cb8f5',
  '#ffd95a'
];

const DEFAULT_OVERLAY_STYLE: PoseOverlayStyle = 'axes';
const DEFAULT_OVERLAY_FRAME: PoseOverlayFrame = 'field';
const HEX_COLOR_RE = /^#[0-9a-fA-F]{6}$/;
const INT_STRING_RE = /^-?\d+$/;

const X_LEAF = 'x_m';
const Y_LEAF = 'y_m';
const Z_LEAF = 'z_m';
const ROLL_LEAF = 'roll_rad';
const PITCH_LEAF = 'pitch_rad';
const YAW_LEAF = 'yaw_rad';
const VALID_LEAF = 'valid';
const X_SUFFIX = `/${X_LEAF}`;
const POSE_SUFFIX = '/pose';
const ROOT_POSE_ID = '/';

// Threshold on |sin(pitch)| above which cos(pitch) approaches zero and
// intrinsic Z-Y'-X'' Euler extraction enters gimbal lock (matches Three.js
// Euler.setFromRotationMatrix 'ZYX').
const GIMBAL_LOCK_SIN_THRESHOLD = 0.9999999;
const NS_PER_S = 1e9;

function normalizeZero(v: number): number {
  return v === 0 ? 0 : v;
}

function clampUnit(v: number): number {
  if (v > 1) return 1;
  if (v < -1) return -1;
  return v;
}

function isFinitePose(p: Pose|null|undefined): p is Pose {
  if (!p) return false;
  return Number.isFinite(p.x) && Number.isFinite(p.y) && Number.isFinite(p.z) &&
      Number.isFinite(p.roll) && Number.isFinite(p.pitch) &&
      Number.isFinite(p.yaw);
}

function isPoseOverlayStyle(v: unknown): v is PoseOverlayStyle {
  return v === 'axes' || v === 'ghost' || v === 'marker';
}

function isPoseOverlayFrame(v: unknown): v is PoseOverlayFrame {
  return v === 'field' || v === 'robot';
}

function resolveValidChannel(stem: string, names: ReadonlySet<string>): string|null {
  if (stem === '') {
    return names.has(VALID_LEAF) ? VALID_LEAF : null;
  }
  const direct = `${stem}/${VALID_LEAF}`;
  if (names.has(direct)) return direct;
  if (stem.endsWith(POSE_SUFFIX)) {
    const parent = stem.slice(0, -POSE_SUFFIX.length);
    if (parent.length > 0) {
      const parentValid = `${parent}/${VALID_LEAF}`;
      if (names.has(parentValid)) return parentValid;
    }
  }
  return null;
}

// Discovers every 2D or 3D pose published in the telemetry channel dictionary
// by shape: every unique prefix `<stem>` that has `<stem>/x_m`, `<stem>/y_m`,
// and `<stem>/yaw_rad` (plus root-level `x_m`/`y_m`/`yaw_rad` if present).
//
// Classification:
// - `'pose3d'` when `<stem>/z_m`, `<stem>/roll_rad`, and `<stem>/pitch_rad`
//   all exist alongside `x_m`/`y_m`/`yaw_rad`.
// - `'pose2d'` otherwise; if `z_m` exists alone without roll/pitch (e.g. an
//   elevated target or WorldObject entry), `z` is populated while keeping
//   `kind: 'pose2d'` so 3D viewers can still place it at `z_m`.
export function discoverArbitraryPoses(
    dictionary: readonly ChannelInfo[]): DiscoveredPose[] {
  const names = new Set<string>();
  for (const ch of dictionary) {
    names.add(ch.name);
  }

  const seenStems = new Set<string>();
  const out: DiscoveredPose[] = [];

  for (const name of names) {
    let stem: string;
    if (name === X_LEAF) {
      stem = '';
    } else if (name.endsWith(X_SUFFIX)) {
      stem = name.slice(0, -X_SUFFIX.length);
      if (stem.length === 0) continue;
    } else {
      continue;
    }

    if (seenStems.has(stem)) continue;

    const prefix = stem === '' ? '' : `${stem}/`;
    const x = `${prefix}${X_LEAF}`;
    const y = `${prefix}${Y_LEAF}`;
    const yaw = `${prefix}${YAW_LEAF}`;
    if (!names.has(y) || !names.has(yaw)) continue;

    seenStems.add(stem);

    const zCh = `${prefix}${Z_LEAF}`;
    const rollCh = `${prefix}${ROLL_LEAF}`;
    const pitchCh = `${prefix}${PITCH_LEAF}`;
    const hasZ = names.has(zCh);
    const hasRoll = names.has(rollCh);
    const hasPitch = names.has(pitchCh);
    const is3d = hasZ && hasRoll && hasPitch;
    const id = stem === '' ? ROOT_POSE_ID : stem;

    out.push({
      id,
      label: id,
      kind: is3d ? 'pose3d' : 'pose2d',
      x,
      y,
      z: hasZ ? zCh : null,
      roll: is3d ? rollCh : null,
      pitch: is3d ? pitchCh : null,
      yaw,
      valid: resolveValidChannel(stem, names)
    });
  }

  return out.sort((a, b) => (a.id < b.id ? -1 : a.id > b.id ? 1 : 0));
}

// Picks the first unused color from POSE_OVERLAY_PALETTE (or the least-used
// palette color once all entries are taken, breaking ties by palette order).
export function nextPoseOverlayColor(
    existing: readonly PoseOverlayConfig[]): string {
  const counts = new Map<string, number>();
  for (const hex of POSE_OVERLAY_PALETTE) {
    counts.set(hex.toLowerCase(), 0);
  }
  for (const item of existing) {
    if (typeof item?.color !== 'string') continue;
    const key = item.color.toLowerCase();
    const prev = counts.get(key);
    if (prev !== undefined) counts.set(key, prev + 1);
  }

  let chosen = POSE_OVERLAY_PALETTE[0];
  let bestCount = Number.POSITIVE_INFINITY;
  for (const hex of POSE_OVERLAY_PALETTE) {
    const count = counts.get(hex.toLowerCase()) ?? 0;
    if (count < bestCount) {
      bestCount = count;
      chosen = hex;
      if (count === 0) break;
    }
  }
  return chosen;
}

export function createPoseOverlay(
    pose: DiscoveredPose,
    existing: readonly PoseOverlayConfig[]): PoseOverlayConfig {
  return {
    id: pose.id,
    color: nextPoseOverlayColor(existing),
    style: DEFAULT_OVERLAY_STYLE,
    frame: DEFAULT_OVERLAY_FRAME,
    trail: false,
    visible: true
  };
}

// Strictly validates persisted arbitrary-pose overlay configs. Caps the list
// at MAX_POSE_OVERLAYS, deduplicates by `id` (first valid entry wins), fills
// omitted (`undefined`) optional fields with safe defaults, and drops entries
// with malformed structure, invalid ids, non-hex colors, unknown enums, or
// non-boolean flags.
export function parsePoseOverlays(raw: unknown): PoseOverlayConfig[] {
  if (!Array.isArray(raw)) return [];
  const out: PoseOverlayConfig[] = [];
  const seen = new Set<string>();

  for (const entry of raw) {
    if (out.length >= MAX_POSE_OVERLAYS) break;
    if (!entry || typeof entry !== 'object' || Array.isArray(entry)) continue;
    const rec = entry as Record<string, unknown>;

    const id = rec.id;
    if (typeof id !== 'string' || id.trim().length === 0 ||
        id.length > MAX_POSE_OVERLAY_ID_LENGTH || seen.has(id)) {
      continue;
    }

    let color: string;
    if (rec.color === undefined) {
      color = nextPoseOverlayColor(out);
    } else if (typeof rec.color === 'string' && HEX_COLOR_RE.test(rec.color)) {
      color = rec.color;
    } else {
      continue;
    }

    let style: PoseOverlayStyle;
    if (rec.style === undefined) {
      style = DEFAULT_OVERLAY_STYLE;
    } else if (isPoseOverlayStyle(rec.style)) {
      style = rec.style;
    } else {
      continue;
    }

    let frame: PoseOverlayFrame;
    if (rec.frame === undefined) {
      frame = DEFAULT_OVERLAY_FRAME;
    } else if (isPoseOverlayFrame(rec.frame)) {
      frame = rec.frame;
    } else {
      continue;
    }

    let trail: boolean;
    if (rec.trail === undefined) {
      trail = false;
    } else if (typeof rec.trail === 'boolean') {
      trail = rec.trail;
    } else {
      continue;
    }

    let visible: boolean;
    if (rec.visible === undefined) {
      visible = true;
    } else if (typeof rec.visible === 'boolean') {
      visible = rec.visible;
    } else {
      continue;
    }

    seen.add(id);
    out.push({id, color, style, frame, trail, visible});
  }

  return out;
}

type Mat3 = readonly [
  number, number, number,
  number, number, number,
  number, number, number
];

// Builds the 3x3 rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll) in
// row-major order for intrinsic Z-Y'-X'' Euler angles.
function rotationFromEulerZYX(roll: number, pitch: number, yaw: number): Mat3 {
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);

  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp,     cp * sr,                cp * cr
  ];
}

// Composes two 6-DoF rigid-body poses (`parent` followed by `child` expressed
// in `parent`'s local frame) using exact intrinsic Z-Y'-X'' 3x3 rotation
// matrices:
//   p = p_parent + R_parent * p_child
//   R = R_parent * R_child
//
// Fail-closed: returns null if any input or output component is non-finite.
export function composePose3d(parent: Pose, child: Pose): Pose|null {
  if (!isFinitePose(parent) || !isFinitePose(child)) return null;

  const rp = rotationFromEulerZYX(parent.roll, parent.pitch, parent.yaw);
  const rc = rotationFromEulerZYX(child.roll, child.pitch, child.yaw);

  const x = parent.x + rp[0] * child.x + rp[1] * child.y + rp[2] * child.z;
  const y = parent.y + rp[3] * child.x + rp[4] * child.y + rp[5] * child.z;
  const z = parent.z + rp[6] * child.x + rp[7] * child.y + rp[8] * child.z;

  // Row-major 3x3 matrix product R = R_parent * R_child.
  const r00 = rp[0] * rc[0] + rp[1] * rc[3] + rp[2] * rc[6];
  const r01 = rp[0] * rc[1] + rp[1] * rc[4] + rp[2] * rc[7];
  const r10 = rp[3] * rc[0] + rp[4] * rc[3] + rp[5] * rc[6];
  const r11 = rp[3] * rc[1] + rp[4] * rc[4] + rp[5] * rc[7];
  const r20 = rp[6] * rc[0] + rp[7] * rc[3] + rp[8] * rc[6];
  const r21 = rp[6] * rc[1] + rp[7] * rc[4] + rp[8] * rc[7];
  const r22 = rp[6] * rc[2] + rp[7] * rc[5] + rp[8] * rc[8];

  const sinPitch = clampUnit(-r20);
  const pitch = Math.asin(sinPitch);
  let roll: number;
  let yaw: number;
  if (Math.abs(r20) < GIMBAL_LOCK_SIN_THRESHOLD) {
    roll = Math.atan2(r21, r22);
    yaw = Math.atan2(r10, r00);
  } else {
    // At pitch = +/-pi/2, roll and yaw collapse onto a single axis about Z;
    // fix roll = 0 and absorb the combined spin into yaw (matching Three.js).
    roll = 0;
    yaw = Math.atan2(-r01, r11);
  }

  const out: Pose = {
    x: normalizeZero(x),
    y: normalizeZero(y),
    z: normalizeZero(z),
    roll: normalizeZero(roll),
    pitch: normalizeZero(pitch),
    yaw: normalizeZero(yaw)
  };
  return isFinitePose(out) ? out : null;
}

// Reads one discovered arbitrary pose from `snapshot`, transforming from the
// robot frame into the field frame via `composePose3d` when `frame === 'robot'`.
//
// Fail-closed: returns null when the snapshot or any required channel is
// missing, any numeric reading is non-finite, or a robot-frame pose has no
// finite `chassisPose`. When a `valid` channel is present and reads `0`, the
// pose is still returned with `valid: false` so viewers can dim or hide it.
export function readArbitraryPose(
    snapshot: Snapshot|null|undefined,
    pose: DiscoveredPose,
    frame: PoseOverlayFrame,
    chassisPose?: Pose|null): ResolvedArbitraryPose|null {
  if (!snapshot) return null;
  const ch = snapshot.channels;

  const x = ch[pose.x];
  const y = ch[pose.y];
  const yaw = ch[pose.yaw];
  if (x === undefined || y === undefined || yaw === undefined ||
      !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yaw)) {
    return null;
  }

  let z = 0;
  if (pose.z !== null) {
    const rawZ = ch[pose.z];
    if (rawZ === undefined) {
      if (pose.kind === 'pose3d') return null;
    } else if (!Number.isFinite(rawZ)) {
      return null;
    } else {
      z = rawZ;
    }
  } else if (pose.kind === 'pose3d') {
    return null;
  }

  let roll = 0;
  if (pose.roll !== null) {
    const rawRoll = ch[pose.roll];
    if (rawRoll === undefined || !Number.isFinite(rawRoll)) return null;
    roll = rawRoll;
  } else if (pose.kind === 'pose3d') {
    return null;
  }

  let pitch = 0;
  if (pose.pitch !== null) {
    const rawPitch = ch[pose.pitch];
    if (rawPitch === undefined || !Number.isFinite(rawPitch)) return null;
    pitch = rawPitch;
  } else if (pose.kind === 'pose3d') {
    return null;
  }

  let valid = true;
  const hasValidChannel = pose.valid !== null;
  if (pose.valid !== null) {
    const rawValid = ch[pose.valid];
    valid = rawValid !== undefined && Number.isFinite(rawValid) && rawValid !== 0;
  }

  let outPose: Pose = {x, y, z, roll, pitch, yaw};
  if (frame === 'robot') {
    if (!chassisPose) return null;
    const composed = composePose3d(chassisPose, outPose);
    if (!composed) return null;
    outPose = composed;
  }

  return {
    id: pose.id,
    label: pose.label,
    kind: pose.kind,
    x: normalizeZero(outPose.x),
    y: normalizeZero(outPose.y),
    z: normalizeZero(outPose.z),
    roll: normalizeZero(outPose.roll),
    pitch: normalizeZero(outPose.pitch),
    yaw: normalizeZero(outPose.yaw),
    valid,
    hasValidChannel
  };
}

// Extracts finite field-frame trail points from a `source.series(...)` result.
// Skips any sample with non-finite time/x/y (or non-finite z when the z column
// is included in `series.values`), and skips samples marked explicitly invalid
// (`valid === 0`) when the valid column is included in `series.values`.
export function readArbitraryPoseTrail(
    series: Series|null|undefined,
    pose: DiscoveredPose): ArbitraryPoseTrailPoint[] {
  if (!series || !series.times || !series.values) return [];
  if (typeof series.t0_ns !== 'string' || !INT_STRING_RE.test(series.t0_ns)) {
    return [];
  }

  const xs = series.values[pose.x];
  const ys = series.values[pose.y];
  if (!xs || !ys) return [];

  const zs = pose.z !== null ? series.values[pose.z] : undefined;
  const valids = pose.valid !== null ? series.values[pose.valid] : undefined;
  const t0 = BigInt(series.t0_ns);
  const count = Math.min(
      series.times.length,
      xs.length,
      ys.length,
      zs ? zs.length : Number.POSITIVE_INFINITY);

  const out: ArbitraryPoseTrailPoint[] = [];
  for (let i = 0; i < count; i++) {
    const tS = series.times[i];
    const x = xs[i];
    const y = ys[i];
    if (!Number.isFinite(tS) || !Number.isFinite(x) || !Number.isFinite(y)) {
      continue;
    }
    const z = zs ? zs[i] : 0;
    if (!Number.isFinite(z)) continue;
    if (valids && i < valids.length && Number.isFinite(valids[i]) &&
        valids[i] === 0) {
      continue;
    }
    out.push({
      x: normalizeZero(x),
      y: normalizeZero(y),
      z: normalizeZero(z),
      tNs: (t0 + BigInt(Math.round(tS * NS_PER_S))).toString()
    });
  }
  return out;
}
