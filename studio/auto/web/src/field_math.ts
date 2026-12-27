// Pure field geometry, alliance transforms (Blue <-> Red rotational
// `rotate` and mirrored `mirror` symmetry matching talOS AllianceFlip),
// time-accurate & arc-length sampling, snapping, path reversal, and
// world <-> canvas pixel projection. Zero DOM dependencies so every transform
// is unit-testable directly under Node.

import type {
  Alliance,
  AllianceFlip,
  EvaluatedSample,
  FieldDimensions,
  GridSnapM,
  Pose2D,
  RobotFootprint,
  RobotFootprintOverride,
  SpatialGate,
  SpatialPathSpec,
  SpatialWaypoint,
} from './types';

export const RAD_TO_DEG = 180 / Math.PI;
export const DEG_TO_RAD = Math.PI / 180;
export const ROBOT_HALF_LENGTH_M = 0.44;
export const ROBOT_HALF_WIDTH_M = 0.44;
export const ANGLE_SNAP_DEG = 15;
const MIN_EVAL_SPEED_MPS = 0.15;
const DWELL_DETECT_EPS_S = 1e-3;
const STOP_SPEED_EPS_MPS = 1e-4;
const MIN_MODULE_SPEED_EPS_MPS = 1e-4;
const MIN_MODULE_DIR_EPS = 1e-9;
const MIN_SEGMENT_EPS = 1e-9;
const MIN_REVERSED_ZONE_SPAN_M = 0.05;
const DEFAULT_FIELD_LENGTH_M = 16.5;
const DEFAULT_FIELD_WIDTH_M = 8.2;
const MIN_PROJECTION_AVAIL_PX = 40;
const DEFAULT_PROJECTION_PAD_PX = 28;
const MIN_PROJECTION_ZOOM = 0.5;
const MAX_PROJECTION_ZOOM = 6.0;

export interface ModuleKinematicsResult {
  angles_rad: [number, number, number, number];
  speeds_mps: [number, number, number, number];
}

// Exact robot-frame swerve inverse kinematics (matches C++ `spatial_path_eval.cc`):
// v_i = (vx_b - omega * y_i, vy_b + omega * x_i). At rest, falls back to the
// limiting departure/arrival direction u_i = (tx_b - dheading_ds * y_i,
// ty_b + dheading_ds * x_i) so wheels stay aligned rather than snapping to 0.
export function computeModuleKinematics(
  headingRad: number,
  tangentRad: number,
  speedMps: number,
  omegaRadps: number,
  dheadingDs: number,
  modules: ReadonlyArray<{x_m: number; y_m: number}> = DEFAULT_ROBOT_FOOTPRINT.modules,
): ModuleKinematicsResult {
  const c = Math.cos(headingRad);
  const s = Math.sin(headingRad);
  const tx = Math.cos(tangentRad);
  const ty = Math.sin(tangentRad);
  const txB = c * tx + s * ty;
  const tyB = -s * tx + c * ty;
  const vxB = speedMps * txB;
  const vyB = speedMps * tyB;

  const angles: [number, number, number, number] = [0, 0, 0, 0];
  const speeds: [number, number, number, number] = [0, 0, 0, 0];
  const count = Math.min(4, modules.length);
  for (let i = 0; i < count; i++) {
    const mx = modules[i].x_m;
    const my = modules[i].y_m;
    const vxI = vxB - omegaRadps * my;
    const vyI = vyB + omegaRadps * mx;
    const spI = Math.hypot(vxI, vyI);
    speeds[i] = Number.isFinite(spI) ? spI : 0;
    if (spI > MIN_MODULE_SPEED_EPS_MPS) {
      angles[i] = Math.atan2(vyI, vxI);
    } else {
      const uxI = txB - dheadingDs * my;
      const uyI = tyB + dheadingDs * mx;
      const uMag = Math.hypot(uxI, uyI);
      angles[i] = uMag > MIN_MODULE_DIR_EPS ? Math.atan2(uyI, uxI) : 0;
    }
  }
  return {angles_rad: angles, speeds_mps: speeds};
}

export const WHEEL_OFFSETS_M: ReadonlyArray<readonly [number, number, string]> = [
  [0.3, 0.3, 'FL'],
  [0.3, -0.3, 'FR'],
  [-0.3, 0.3, 'RL'],
  [-0.3, -0.3, 'RR'],
];

export const DEFAULT_ROBOT_FOOTPRINT: RobotFootprint = {
  length_m: ROBOT_HALF_LENGTH_M * 2,
  width_m: ROBOT_HALF_WIDTH_M * 2,
  modules: [
    {name: 'front_left', x_m: 0.3, y_m: 0.3},
    {name: 'front_right', x_m: 0.3, y_m: -0.3},
    {name: 'rear_left', x_m: -0.3, y_m: 0.3},
    {name: 'rear_right', x_m: -0.3, y_m: -0.3},
  ],
};

// Combines discovered robot footprint dimensions with optional UI preview
// length/width overrides, scaling module draw coordinates proportionally when
// dimensions are overridden so swerve pods stay inset inside the bumper box.
export function resolveEffectiveRobotFootprint(
  base?: RobotFootprint | null,
  override?: RobotFootprintOverride | null,
): RobotFootprint {
  const safeBase =
    base &&
    Number.isFinite(base.length_m) &&
    base.length_m > 0 &&
    Number.isFinite(base.width_m) &&
    base.width_m > 0
      ? base
      : DEFAULT_ROBOT_FOOTPRINT;
  const length_m =
    override?.length_m !== undefined &&
    Number.isFinite(override.length_m) &&
    override.length_m > 0
      ? override.length_m
      : safeBase.length_m;
  const width_m =
    override?.width_m !== undefined &&
    Number.isFinite(override.width_m) &&
    override.width_m > 0
      ? override.width_m
      : safeBase.width_m;
  const baseModules =
    safeBase.modules.length > 0
      ? safeBase.modules
      : DEFAULT_ROBOT_FOOTPRINT.modules;
  const scaleX = length_m / safeBase.length_m;
  const scaleY = width_m / safeBase.width_m;
  if (Math.abs(scaleX - 1) <= 1e-9 && Math.abs(scaleY - 1) <= 1e-9) {
    return {length_m, width_m, modules: baseModules};
  }
  return {
    length_m,
    width_m,
    modules: baseModules.map(m => ({
      ...m,
      x_m: m.x_m * scaleX,
      y_m: m.y_m * scaleY,
    })),
  };
}

// Exact signed clearance (m) from an oriented rectangular robot footprint
// (`length_m` along heading +X, `width_m` along +Y) to a circular obstacle
// (matches C++ `OrientedBoxCircleClearanceM` in `studio/auto/auto_eval.cc`).
export function orientedBoxCircleClearanceM(
  robotXM: number,
  robotYM: number,
  headingRad: number,
  lengthM: number,
  widthM: number,
  obsXM: number,
  obsYM: number,
  obsRadiusM: number,
): number {
  const dx = obsXM - robotXM;
  const dy = obsYM - robotYM;
  const c = Math.cos(headingRad);
  const s = Math.sin(headingRad);
  const localX = c * dx + s * dy;
  const localY = -s * dx + c * dy;
  const halfL = Number.isFinite(lengthM) && lengthM > 0 ? lengthM * 0.5 : 0;
  const halfW = Number.isFinite(widthM) && widthM > 0 ? widthM * 0.5 : 0;
  const qx = Math.abs(localX) - halfL;
  const qy = Math.abs(localY) - halfW;
  const outside = Math.hypot(Math.max(qx, 0), Math.max(qy, 0));
  const inside = Math.min(Math.max(qx, qy), 0);
  const r = Number.isFinite(obsRadiusM) && obsRadiusM > 0 ? obsRadiusM : 0;
  return outside + inside - r;
}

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

export function snapToGrid(value_m: number, step_m: GridSnapM): number {
  if (step_m <= 0) return value_m;
  return Math.round(value_m / step_m) * step_m;
}

export function snapAngleRad(
  rad: number,
  enabled: boolean,
  stepDeg = ANGLE_SNAP_DEG,
): number {
  if (!enabled || stepDeg <= 0) return wrapAngleRad(rad);
  const stepRad = stepDeg * DEG_TO_RAD;
  return wrapAngleRad(Math.round(rad / stepRad) * stepRad);
}

// AllianceFlip::kRotate / AllianceFlip::kMirror — exact self-inverse mappings
// between a Blue-alliance path and its Red counterpart (matches
// `frc/trajectory/alliance_flip.h`). The field frame is WPILib 2027's: origin at
// the field centre, +X toward the Blue wall, so both flips are about the origin.
// `0 - v` rather than `-v` keeps a zero coordinate from becoming -0.
export function transformPoseForAlliance(
  pose: Pose2D,
  alliance: Alliance,
  flip: AllianceFlip = 'rotate',
): Pose2D {
  if (alliance === 'blue') return {...pose};
  if (flip === 'mirror') {
    return {
      x_m: 0 - pose.x_m,
      y_m: pose.y_m,
      yaw_rad: wrapAngleRad(Math.PI - pose.yaw_rad),
    };
  }
  return {
    x_m: 0 - pose.x_m,
    y_m: 0 - pose.y_m,
    yaw_rad: wrapAngleRad(pose.yaw_rad + Math.PI),
  };
}

export function transformPointForAlliance(
  x_m: number,
  y_m: number,
  alliance: Alliance,
  flip: AllianceFlip = 'rotate',
): {x_m: number; y_m: number} {
  if (alliance === 'blue') return {x_m, y_m};
  if (flip === 'mirror') {
    return {x_m: 0 - x_m, y_m};
  }
  return {x_m: 0 - x_m, y_m: 0 - y_m};
}

export function transformAngleForAlliance(
  rad: number,
  alliance: Alliance,
  flip: AllianceFlip = 'rotate',
): number {
  if (alliance === 'blue') return wrapAngleRad(rad);
  if (flip === 'mirror') return wrapAngleRad(Math.PI - rad);
  return wrapAngleRad(rad + Math.PI);
}

// Rotated rectangular bumper corners in CCW order:
//   [FL (+L/2, +W/2), RL (-L/2, +W/2), RR (-L/2, -W/2), FR (+L/2, -W/2)].
// Matches `talos::geometry::ComputeFootprintCorners` (REQ-DEV-57).
export function computeFootprintCorners2D(
  pose: Pose2D,
  lengthM: number,
  widthM: number,
): [
  {x_m: number; y_m: number},
  {x_m: number; y_m: number},
  {x_m: number; y_m: number},
  {x_m: number; y_m: number},
] {
  const hl = Number.isFinite(lengthM) && lengthM > 0 ? lengthM * 0.5 : 0;
  const hw = Number.isFinite(widthM) && widthM > 0 ? widthM * 0.5 : 0;
  const c = Math.cos(pose.yaw_rad);
  const s = Math.sin(pose.yaw_rad);
  const corner = (lx: number, ly: number) => ({
    x_m: pose.x_m + c * lx - s * ly,
    y_m: pose.y_m + s * lx + c * ly,
  });
  return [
    corner(hl, hw),
    corner(-hl, hw),
    corner(-hl, -hw),
    corner(hl, -hw),
  ];
}

export interface TransformedGateGeometry {
  entry: {x_m: number; y_m: number};
  exit: {x_m: number; y_m: number};
  corridor_left_m: number;
  corridor_right_m: number;
  allowed_headings_rad: number[];
}

// Transforms a Blue-alliance `SpatialGate` into active alliance full-field display
// coordinates, swapping left/right walls under `AllianceFlip::kMirror` to match
// `SpatialPath::flipped()` in `frc/trajectory/spatial_path.cc`.
export function transformGateForAlliance(
  gate: SpatialGate,
  alliance: Alliance,
  flip: AllianceFlip = 'rotate',
): TransformedGateGeometry {
  const entry = transformPointForAlliance(
    gate.entry_x_m,
    gate.entry_y_m,
    alliance,
    flip,
  );
  const exit = transformPointForAlliance(
    gate.exit_x_m,
    gate.exit_y_m,
    alliance,
    flip,
  );
  const swapSides = alliance === 'red' && flip === 'mirror';
  return {
    entry,
    exit,
    corridor_left_m: swapSides ? gate.corridor_right_m : gate.corridor_left_m,
    corridor_right_m: swapSides ? gate.corridor_left_m : gate.corridor_right_m,
    allowed_headings_rad: gate.allowed_headings_rad.map(h =>
      transformAngleForAlliance(h, alliance, flip),
    ),
  };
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

function interpolateSamples(
  a: EvaluatedSample,
  b: EvaluatedSample,
  alpha: number,
  sOverride?: number,
  tOverride?: number,
): EvaluatedSample {
  const t = clamp(alpha, 0, 1);
  return {
    s_m: sOverride ?? a.s_m + (b.s_m - a.s_m) * t,
    t_s: tOverride ?? a.t_s + (b.t_s - a.t_s) * t,
    x_m: a.x_m + (b.x_m - a.x_m) * t,
    y_m: a.y_m + (b.y_m - a.y_m) * t,
    heading_rad: lerpAngleRad(a.heading_rad, b.heading_rad, t),
    curvature_radpm:
      a.curvature_radpm + (b.curvature_radpm - a.curvature_radpm) * t,
    speed_mps: a.speed_mps + (b.speed_mps - a.speed_mps) * t,
    speed_limit_mps:
      a.speed_limit_mps + (b.speed_limit_mps - a.speed_limit_mps) * t,
    accel_mps2: a.accel_mps2 + (b.accel_mps2 - a.accel_mps2) * t,
    omega_radps: a.omega_radps + (b.omega_radps - a.omega_radps) * t,
    wheel_grip: [
      a.wheel_grip[0] + (b.wheel_grip[0] - a.wheel_grip[0]) * t,
      a.wheel_grip[1] + (b.wheel_grip[1] - a.wheel_grip[1]) * t,
      a.wheel_grip[2] + (b.wheel_grip[2] - a.wheel_grip[2]) * t,
      a.wheel_grip[3] + (b.wheel_grip[3] - a.wheel_grip[3]) * t,
    ],
    module_angles_rad:
      a.module_angles_rad && b.module_angles_rad
        ? [
            lerpAngleRad(a.module_angles_rad[0], b.module_angles_rad[0], t),
            lerpAngleRad(a.module_angles_rad[1], b.module_angles_rad[1], t),
            lerpAngleRad(a.module_angles_rad[2], b.module_angles_rad[2], t),
            lerpAngleRad(a.module_angles_rad[3], b.module_angles_rad[3], t),
          ]
        : (a.module_angles_rad ?? b.module_angles_rad),
    module_speeds_mps:
      a.module_speeds_mps && b.module_speeds_mps
        ? [
            a.module_speeds_mps[0] +
              (b.module_speeds_mps[0] - a.module_speeds_mps[0]) * t,
            a.module_speeds_mps[1] +
              (b.module_speeds_mps[1] - a.module_speeds_mps[1]) * t,
            a.module_speeds_mps[2] +
              (b.module_speeds_mps[2] - a.module_speeds_mps[2]) * t,
            a.module_speeds_mps[3] +
              (b.module_speeds_mps[3] - a.module_speeds_mps[3]) * t,
          ]
        : (a.module_speeds_mps ?? b.module_speeds_mps),
    voltage_v: a.voltage_v + (b.voltage_v - a.voltage_v) * t,
    ...(a.corridor_left_m !== undefined && b.corridor_left_m !== undefined
      ? {
          corridor_left_m:
            a.corridor_left_m + (b.corridor_left_m - a.corridor_left_m) * t,
        }
      : {}),
    ...(a.corridor_right_m !== undefined && b.corridor_right_m !== undefined
      ? {
          corridor_right_m:
            a.corridor_right_m + (b.corridor_right_m - a.corridor_right_m) * t,
        }
      : {}),
  };
}

function segmentTravelTimeS(a: EvaluatedSample, b: EvaluatedSample): number {
  const ds = Math.max(0, b.s_m - a.s_m);
  return (2 * ds) / Math.max(a.speed_mps + b.speed_mps, MIN_EVAL_SPEED_MPS);
}

// Interpolate an evaluated sample at arbitrary arc-length `s_m`, inverting the
// exact piecewise stop-dwell + travel time mapping used by `sampleAtTime` so
// scrubbing near start or interior/final stop dwells yields matching `t_s` and
// non-zero moving velocity.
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
  const span = Math.max(MIN_SEGMENT_EPS, b.s_m - a.s_m);
  const alpha = clamp((s_m - a.s_m) / span, 0, 1);

  const dt = b.t_s - a.t_s;
  const travelS = segmentTravelTimeS(a, b);
  let tOverride: number | undefined;
  if (
    lo === 0 &&
    a.speed_mps <= STOP_SPEED_EPS_MPS &&
    dt > travelS + DWELL_DETECT_EPS_S
  ) {
    const startDwellS = dt - travelS;
    tOverride = a.t_s + startDwellS + alpha * travelS;
  } else if (
    b.speed_mps <= STOP_SPEED_EPS_MPS &&
    dt > travelS + DWELL_DETECT_EPS_S
  ) {
    tOverride = a.t_s + alpha * travelS;
  }

  return interpolateSamples(a, b, alpha, s_m, tOverride);
}

// Interpolate an evaluated sample at real playback time `t_s`, faithfully
// pausing at start and interior/end stop dwells (matching `spatial_path_eval.cc`
// where dwell time is embedded into the adjacent sample's `t_s`).
export function sampleAtTime(
  samples: readonly EvaluatedSample[],
  t_s: number,
): EvaluatedSample | null {
  if (samples.length === 0) return null;
  if (samples.length === 1 || t_s <= samples[0].t_s) return samples[0];
  const last = samples[samples.length - 1];
  if (t_s >= last.t_s) return last;

  let lo = 0;
  let hi = samples.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].t_s <= t_s) lo = mid;
    else hi = mid;
  }
  const a = samples[lo];
  const b = samples[hi];
  const dt = b.t_s - a.t_s;
  if (dt <= MIN_SEGMENT_EPS) return {...b, t_s};

  const travelS = segmentTravelTimeS(a, b);
  const elapsed = t_s - a.t_s;

  // Start waypoint dwell: robot waits at sample 0 before accelerating to sample 1.
  if (lo === 0 && a.speed_mps <= STOP_SPEED_EPS_MPS && dt > travelS + DWELL_DETECT_EPS_S) {
    const startDwellS = dt - travelS;
    if (elapsed <= startDwellS) {
      return {...a, t_s, speed_mps: 0, accel_mps2: 0, omega_radps: 0};
    }
    const alpha = clamp((elapsed - startDwellS) / Math.max(MIN_SEGMENT_EPS, travelS), 0, 1);
    return interpolateSamples(a, b, alpha, undefined, t_s);
  }

  // Interior / final stop dwell: robot arrives at `b` after `travelS`, then holds.
  if (b.speed_mps <= STOP_SPEED_EPS_MPS && dt > travelS + DWELL_DETECT_EPS_S) {
    if (elapsed >= travelS) {
      return {...b, t_s, speed_mps: 0, accel_mps2: 0, omega_radps: 0};
    }
    const alpha = clamp(elapsed / Math.max(MIN_SEGMENT_EPS, travelS), 0, 1);
    return interpolateSamples(a, b, alpha, undefined, t_s);
  }

  const alpha = clamp(elapsed / dt, 0, 1);
  return interpolateSamples(a, b, alpha, undefined, t_s);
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

// Reverses waypoints (flipping explicit tangent angles by +pi) and remaps
// arc-length-anchored zones and event markers across `totalLengthM`.
export function reversePathSpec(
  spec: SpatialPathSpec,
  totalLengthM: number,
): SpatialPathSpec {
  const waypoints = [...spec.waypoints].reverse().map(wp => {
    const next: SpatialWaypoint = {...wp};
    if (next.tangent_rad !== undefined) {
      next.tangent_rad = Number(wrapAngleRad(next.tangent_rad + Math.PI).toFixed(4));
    }
    return next;
  });

  let len = Number.isFinite(totalLengthM) && totalLengthM > 0 ? totalLengthM : 0;
  if (len <= 0 && spec.waypoints.length >= 2) {
    let chordLengthM = 0;
    for (let i = 1; i < spec.waypoints.length; i++) {
      const prev = spec.waypoints[i - 1];
      const cur = spec.waypoints[i];
      const segM = Math.hypot(cur.x_m - prev.x_m, cur.y_m - prev.y_m);
      if (Number.isFinite(segM) && segM > 0) chordLengthM += segM;
    }
    len = chordLengthM;
  }

  const zones = spec.zones
    .map(z => {
      const sStart = clamp(len - z.s_end_m, 0, len);
      const sEnd = clamp(len - z.s_start_m, 0, len);
      return {
        ...z,
        s_start_m: Number(sStart.toFixed(3)),
        s_end_m: Number(Math.max(sStart + MIN_REVERSED_ZONE_SPAN_M, sEnd).toFixed(3)),
      };
    })
    .sort((a, b) => a.s_start_m - b.s_start_m);

  const events = spec.events
    .map(ev => ({
      ...ev,
      s_m: Number(clamp(len - ev.s_m, 0, len).toFixed(3)),
    }))
    .sort((a, b) => a.s_m - b.s_m);

  return {
    ...spec,
    waypoints,
    zones,
    events,
  };
}

// Clamps a coordinate along a field axis `spanM` long to at least `marginM`
// inside both edges.
export function clampToField(v: number, spanM: number, marginM: number): number {
  const limit = spanM / 2 - marginM;
  return clamp(v, -limit, limit);
}

export interface CanvasProjection {
  scale: number; // px per meter
  originX: number; // px of field x=0 (the field centre)
  originY: number; // px of field y=0 (the field centre)
}

export function computeFieldProjection(
  canvasWidth: number,
  canvasHeight: number,
  field: FieldDimensions,
  zoom = 1,
  panX = 0,
  panY = 0,
  padPx = DEFAULT_PROJECTION_PAD_PX,
): CanvasProjection {
  const safeW =
    Number.isFinite(canvasWidth) && canvasWidth > 0
      ? canvasWidth
      : MIN_PROJECTION_AVAIL_PX;
  const safeH =
    Number.isFinite(canvasHeight) && canvasHeight > 0
      ? canvasHeight
      : MIN_PROJECTION_AVAIL_PX;
  const safePadPx =
    Number.isFinite(padPx) && padPx >= 0 ? padPx : DEFAULT_PROJECTION_PAD_PX;
  const safeFieldLengthM =
    Number.isFinite(field.length_m) && field.length_m > 0
      ? field.length_m
      : DEFAULT_FIELD_LENGTH_M;
  const safeFieldWidthM =
    Number.isFinite(field.width_m) && field.width_m > 0
      ? field.width_m
      : DEFAULT_FIELD_WIDTH_M;
  const safeZoom = Number.isFinite(zoom)
    ? clamp(zoom, MIN_PROJECTION_ZOOM, MAX_PROJECTION_ZOOM)
    : 1;
  const safePanX = Number.isFinite(panX) ? panX : 0;
  const safePanY = Number.isFinite(panY) ? panY : 0;

  const availW = Math.max(MIN_PROJECTION_AVAIL_PX, safeW - safePadPx * 2);
  const availH = Math.max(MIN_PROJECTION_AVAIL_PX, safeH - safePadPx * 2);
  const baseScale = Math.min(availW / safeFieldLengthM, availH / safeFieldWidthM);
  const scale = baseScale * safeZoom;
  const originX = safeW / 2 + safePanX;
  const originY = safeH / 2 + safePanY;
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
