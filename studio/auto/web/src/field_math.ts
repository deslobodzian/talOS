// Pure field geometry, alliance transforms (Blue-origin <-> Red 180-degree
// rotational symmetry matching talOS AllianceFlip::kRotate), spline sampling,
// and world <-> canvas pixel projection. Zero DOM dependencies so every
// transform is unit-testable directly under Node.

import type {
  Alliance,
  EvaluatedSample,
  FieldDimensions,
  Pose2D,
  SpatialWaypoint,
} from './types';

export const RAD_TO_DEG = 180 / Math.PI;
export const DEG_TO_RAD = Math.PI / 180;
export const ROBOT_HALF_LENGTH_M = 0.42;
export const ROBOT_HALF_WIDTH_M = 0.42;
export const WHEEL_OFFSETS_M: ReadonlyArray<readonly [number, number, string]> = [
  [0.29, 0.29, 'FL'],
  [0.29, -0.29, 'FR'],
  [-0.29, 0.29, 'RL'],
  [-0.29, -0.29, 'RR'],
];

export function clamp(v: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, v));
}

export function wrapAngleRad(rad: number): number {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function shortestAngleDelta(fromRad: number, toRad: number): number {
  return wrapAngleRad(toRad - fromRad);
}

export function lerpAngleRad(a: number, b: number, t: number): number {
  return wrapAngleRad(a + shortestAngleDelta(a, b) * t);
}

// AllianceFlip::kRotate — exact self-inverse mapping between Blue-origin
// coordinates and Red-alliance field view.
export function transformPoseForAlliance(
  pose: Pose2D,
  alliance: Alliance,
  field: FieldDimensions,
): Pose2D {
  if (alliance === 'blue') return {...pose};
  return {
    x_m: field.length_m - pose.x_m,
    y_m: field.width_m - pose.y_m,
    yaw_rad: wrapAngleRad(pose.yaw_rad + Math.PI),
  };
}

export function transformPointForAlliance(
  x_m: number,
  y_m: number,
  alliance: Alliance,
  field: FieldDimensions,
): {x_m: number; y_m: number} {
  if (alliance === 'blue') return {x_m, y_m};
  return {x_m: field.length_m - x_m, y_m: field.width_m - y_m};
}

export function transformAngleForAlliance(
  rad: number,
  alliance: Alliance,
): number {
  if (alliance === 'blue') return wrapAngleRad(rad);
  return wrapAngleRad(rad + Math.PI);
}

// Compute effective outgoing/incoming tangent angle and handle strength for a
// waypoint when explicit `tangent_rad` / `tangent_strength` are omitted.
export function effectiveWaypointTangent(
  waypoints: readonly SpatialWaypoint[],
  index: number,
): {angleRad: number; strengthM: number} {
  const wp = waypoints[index];
  const prev = index > 0 ? waypoints[index - 1] : null;
  const next = index < waypoints.length - 1 ? waypoints[index + 1] : null;

  let defaultAngle = wp.heading_rad;
  let chord = 1.0;
  if (prev && next) {
    defaultAngle = Math.atan2(next.y_m - prev.y_m, next.x_m - prev.x_m);
    const d1 = Math.hypot(wp.x_m - prev.x_m, wp.y_m - prev.y_m);
    const d2 = Math.hypot(next.x_m - wp.x_m, next.y_m - wp.y_m);
    chord = Math.min(d1, d2);
  } else if (next) {
    defaultAngle = Math.atan2(next.y_m - wp.y_m, next.x_m - wp.x_m);
    chord = Math.hypot(next.x_m - wp.x_m, next.y_m - wp.y_m);
  } else if (prev) {
    defaultAngle = Math.atan2(wp.y_m - prev.y_m, wp.x_m - prev.x_m);
    chord = Math.hypot(wp.x_m - prev.x_m, wp.y_m - prev.y_m);
  }

  return {
    angleRad: wp.tangent_rad ?? defaultAngle,
    strengthM: wp.tangent_strength ?? clamp(chord * 0.45, 0.35, 2.8),
  };
}

// Interpolate an evaluated sample at arbitrary arc-length `s_m`.
export function sampleAtArcLength(
  samples: readonly EvaluatedSample[],
  s_m: number,
): EvaluatedSample | null {
  if (samples.length === 0) return null;
  if (samples.length === 1 || s_m <= samples[0].s_m) return samples[0];
  const last = samples[samples.length - 1];
  if (s_m >= last.s_m) return last;

  let lo = 0;
  let hi = samples.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].s_m <= s_m) lo = mid;
    else hi = mid;
  }
  const a = samples[lo];
  const b = samples[hi];
  const span = Math.max(1e-9, b.s_m - a.s_m);
  const t = clamp((s_m - a.s_m) / span, 0, 1);
  return {
    s_m,
    x_m: a.x_m + (b.x_m - a.x_m) * t,
    y_m: a.y_m + (b.y_m - a.y_m) * t,
    heading_rad: lerpAngleRad(a.heading_rad, b.heading_rad, t),
    curvature_radpm: a.curvature_radpm + (b.curvature_radpm - a.curvature_radpm) * t,
    speed_mps: a.speed_mps + (b.speed_mps - a.speed_mps) * t,
    speed_limit_mps: a.speed_limit_mps + (b.speed_limit_mps - a.speed_limit_mps) * t,
    wheel_grip: [
      a.wheel_grip[0] + (b.wheel_grip[0] - a.wheel_grip[0]) * t,
      a.wheel_grip[1] + (b.wheel_grip[1] - a.wheel_grip[1]) * t,
      a.wheel_grip[2] + (b.wheel_grip[2] - a.wheel_grip[2]) * t,
      a.wheel_grip[3] + (b.wheel_grip[3] - a.wheel_grip[3]) * t,
    ],
    voltage_v: a.voltage_v + (b.voltage_v - a.voltage_v) * t,
  };
}

export function nearestArcLengthForPoint(
  samples: readonly EvaluatedSample[],
  x_m: number,
  y_m: number,
): number {
  if (samples.length === 0) return 0;
  let bestS = samples[0].s_m;
  let bestD2 = Infinity;
  for (const s of samples) {
    const dx = s.x_m - x_m;
    const dy = s.y_m - y_m;
    const d2 = dx * dx + dy * dy;
    if (d2 < bestD2) {
      bestD2 = d2;
      bestS = s.s_m;
    }
  }
  return bestS;
}

export interface CanvasProjection {
  scale: number; // px per meter
  originX: number; // px of field x=0
  originY: number; // px of field y=0 (bottom-left of field)
}

export function computeFieldProjection(
  canvasWidth: number,
  canvasHeight: number,
  field: FieldDimensions,
  zoom = 1,
  panX = 0,
  panY = 0,
  padPx = 28,
): CanvasProjection {
  const availW = Math.max(40, canvasWidth - padPx * 2);
  const availH = Math.max(40, canvasHeight - padPx * 2);
  const baseScale = Math.min(availW / field.length_m, availH / field.width_m);
  const scale = baseScale * clamp(zoom, 0.5, 6);
  const fieldW = field.length_m * scale;
  const fieldH = field.width_m * scale;
  const originX = (canvasWidth - fieldW) / 2 + panX;
  const originY = (canvasHeight + fieldH) / 2 + panY;
  return {scale, originX, originY};
}

export function fieldToCanvas(
  x_m: number,
  y_m: number,
  proj: CanvasProjection,
): {x: number; y: number} {
  return {
    x: proj.originX + x_m * proj.scale,
    y: proj.originY - y_m * proj.scale,
  };
}

export function canvasToField(
  px: number,
  py: number,
  proj: CanvasProjection,
): {x_m: number; y_m: number} {
  return {
    x_m: (px - proj.originX) / proj.scale,
    y_m: (proj.originY - py) / proj.scale,
  };
}
