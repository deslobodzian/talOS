// Deterministic offline solver and demo workspace (`DemoAutoClient`).
//
// Evaluates cubic Hermite spatial paths, forward/backward curvature & traction
// speed limits, per-wheel grip utilization (FL/FR/RL/RR) with load transfer,
// monotonic timestamps `t_s` including stop dwells, obstacle clearances,
// spatial action markers, offline Choreo import, and multi-step routine
// evaluation so the UI works cleanly without a live C++ backend — always
// labeled `Demo mode — local C++ solver not attached`.

import type {AutoApiClient} from './api_client';
import {
  evaluateRoutineOffline,
  importChoreoOffline,
} from './demo_routine_eval';
import {
  clamp,
  computeModuleKinematics,
  DEFAULT_ROBOT_FOOTPRINT,
  effectiveWaypointTangent,
  lerpAngleRad,
  ROBOT_HALF_LENGTH_M,
  sampleAtArcLength,
  shortestAngleDelta,
  transformAngleForAlliance,
  transformPointForAlliance,
  WHEEL_OFFSETS_M,
} from './field_math';
import {
  DEFAULT_AUTONOMOUS_PERIOD_S,
  estimateElectricalMaxModuleSpeedMps,
  resolveAutonomousPeriodS,
} from './path_helpers';
import {canonicalizePathSpec, sha256Hex} from './path_schema';
import {validateAndDiffRoutine} from './routine_grammar';
import type {
  Alliance,
  AllianceFlip,
  DynamicsOverride,
  DynamicsSummary,
  EvaluateRequest,
  EvaluateResponse,
  EvaluatedMarker,
  EvaluatedObstacle,
  EvaluatedSample,
  EvaluationWarning,
  FieldDimensions,
  ImportChoreoRequest,
  ImportChoreoResponse,
  PathDeleteRequest,
  PathDeleteResponse,
  PathRenameRequest,
  PathRenameResponse,
  PathSaveRequest,
  PathSaveResponse,
  ProjectResponse,
  ReloadResponse,
  RobotManifestResponse,
  RoutineEvaluateRequest,
  RoutineEvaluateResponse,
  RoutineSaveRequest,
  RoutineSaveResponse,
  RoutineValidateRequest,
  RoutineValidateResponse,
  SpatialPathSpec,
} from './types';

const GRAVITY_MPS2 = 9.80665;
const MIN_EVAL_SPEED_MPS = 0.15;

export const DEMO_FIELD: FieldDimensions = {
  length_m: 16.5,
  width_m: 8.2,
};

const DEMO_DYNAMICS_BASE: DynamicsSummary = {
  mass_kg: 58.5,
  moment_of_inertia_kg_m2: 6.2,
  traction_coefficient: 1.05,
  cg_height_m: 0.28,
  wheel_radius_m: 0.0508,
  drive_gear_ratio: 6.12,
  stator_limit_a: 80.0,
  supply_limit_a: 60.0,
  nominal_voltage_v: 12.2,
  internal_resistance_ohm: 0.022,
  non_drive_current_a: 18.0,
  motor_type: 'kraken_x60',
  max_wheel_rps: 0,
};

export const DEMO_DYNAMICS: DynamicsSummary = {
  ...DEMO_DYNAMICS_BASE,
  max_module_speed_mps: Number(
    estimateElectricalMaxModuleSpeedMps(DEMO_DYNAMICS_BASE).toFixed(3),
  ),
};

const DEMO_CYCLE_PATH: SpatialPathSpec = {
  version: 1,
  name: 'center_cycle',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.42,
  default_max_speed_mps: 3.2,
  default_max_accel_mps2: 3.0,
  waypoints: [
    {
      x_m: 1.8,
      y_m: 4.1,
      heading_rad: 0.0,
      tangent_rad: 0.55,
      tangent_strength: 1.5,
      stop: true,
      stop_dwell_s: 0.35,
    },
    {
      x_m: 4.8,
      y_m: 6.1,
      heading_rad: 0.15,
      tangent_rad: 0.18,
      tangent_strength: 1.6,
    },
    {
      x_m: 8.6,
      y_m: 6.2,
      heading_rad: 0.0,
      tangent_rad: -0.35,
      tangent_strength: 1.6,
      stop: true,
      stop_dwell_s: 0.45,
    },
    {
      x_m: 11.4,
      y_m: 3.9,
      heading_rad: -1.8,
      tangent_rad: -1.85,
      tangent_strength: 1.6,
    },
    {
      x_m: 7.4,
      y_m: 1.9,
      heading_rad: Math.PI,
      tangent_rad: 2.95,
      tangent_strength: 1.7,
    },
    {
      x_m: 2.1,
      y_m: 2.2,
      heading_rad: Math.PI,
      tangent_rad: Math.PI,
      tangent_strength: 1.4,
      stop: true,
      stop_dwell_s: 0.4,
    },
  ],
  zones: [
    {
      name: 'pickup_approach',
      s_start_m: 5.5,
      s_end_m: 8.2,
      max_speed_mps: 2.2,
      corridor_m: 0.28,
    },
  ],
  obstacles: [
    {name: 'center_pillar', x_m: 6.1, y_m: 4.1, radius_m: 0.48},
    {name: 'mid_barrier', x_m: 9.0, y_m: 4.1, radius_m: 0.42},
  ],
  events: [
    {name: 'intake_deploy', s_m: 2.2, action: 'intake_on'},
    {name: 'arm_stage', s_m: 7.4, action: 'arm_ready'},
    {name: 'score_release', s_m: 17.5, action: 'launch_piece'},
  ],
};

const DEMO_SPRINT_PATH: SpatialPathSpec = {
  version: 1,
  name: 'side_sprint',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.4,
  default_max_speed_mps: 4.8,
  default_max_accel_mps2: 6.0,
  waypoints: [
    {
      x_m: 1.7,
      y_m: 6.6,
      heading_rad: 0.0,
      tangent_rad: 0.0,
      tangent_strength: 1.3,
      stop: true,
      stop_dwell_s: 0.15,
    },
    {
      x_m: 5.8,
      y_m: 6.8,
      heading_rad: 0.0,
      tangent_rad: -0.1,
      tangent_strength: 1.2,
    },
    {
      x_m: 6.7,
      y_m: 5.2,
      heading_rad: -1.4,
      tangent_rad: -1.6,
      tangent_strength: 0.85,
    },
    {
      x_m: 4.4,
      y_m: 4.7,
      heading_rad: Math.PI,
      tangent_rad: Math.PI,
      tangent_strength: 1.1,
      stop: true,
      stop_dwell_s: 0.3,
    },
  ],
  zones: [],
  obstacles: [{name: 'center_pillar', x_m: 5.6, y_m: 5.6, radius_m: 0.42}],
  events: [
    {name: 'intake_open', s_m: 2.2, action: 'intake_on'},
    {name: 'launch_now', s_m: 7.4, action: 'launch_piece'},
  ],
};

const DEMO_AUTONOMOUS_TOML = `# Demo autonomous routine table.
# Comments are preserved verbatim in unified diffs.

[subsystem]
name = "autonomous"
default_routine = "center_two_cycle"
routines = ["center_two_cycle", "side_fast_lane"]

[subsystem.routine.center_two_cycle]
start_x_m = 1.800
start_y_m = 4.100
start_yaw_rad = 0.0000
steps = [
  "start intake_on",
  "mpcc center_cycle",
  "do launch_piece",
  "stop intake_on",
]

[subsystem.routine.side_fast_lane]
start_x_m = 1.700
start_y_m = 6.600
start_yaw_rad = 0.0000
steps = [
  "mpcc side_sprint",
  "wait 0.25",
  "do launch_piece",
]
`;

export function createDemoProject(): ProjectResponse {
  const cycleJson = canonicalizePathSpec(DEMO_CYCLE_PATH);
  const sprintJson = canonicalizePathSpec(DEMO_SPRINT_PATH);
  return {
    mode: 'demo',
    robot_dir: 'demo://offline-workspace',
    config_path: 'demo://configuration/robot.toml',
    config_sha256: '',
    field: {...DEMO_FIELD},
    dynamics: {...DEMO_DYNAMICS},
    robot_footprint: structuredClone(DEFAULT_ROBOT_FOOTPRINT),
    subsystems: ['arm', 'autonomous', 'drivetrain', 'intake', 'launcher'],
    apriltags: [],
    load_warnings: [],
    paths: [
      {
        name: DEMO_CYCLE_PATH.name,
        file_path: 'trajectories/center_cycle.path.json',
        sha256: sha256Hex(cycleJson),
        canonical_json: cycleJson,
        spec: structuredClone(DEMO_CYCLE_PATH),
      },
      {
        name: DEMO_SPRINT_PATH.name,
        file_path: 'trajectories/side_sprint.path.json',
        sha256: sha256Hex(sprintJson),
        canonical_json: sprintJson,
        spec: structuredClone(DEMO_SPRINT_PATH),
      },
    ],
    routines: [
      {
        name: 'center_two_cycle',
        start_pose: {x_m: 1.8, y_m: 4.1, yaw_rad: 0.0},
        steps: [
          'start intake_on',
          'mpcc center_cycle',
          'do launch_piece',
          'stop intake_on',
        ],
      },
      {
        name: 'side_fast_lane',
        start_pose: {x_m: 1.7, y_m: 6.6, yaw_rad: 0.0},
        steps: ['mpcc side_sprint', 'wait 0.25', 'do launch_piece'],
      },
    ],
    poses: [
      {name: 'start_center', x_m: 1.8, y_m: 4.1, yaw_rad: 0.0},
      {name: 'start_north', x_m: 1.7, y_m: 6.6, yaw_rad: 0.0},
      {name: 'pickup_north', x_m: 8.6, y_m: 6.2, yaw_rad: 0.0},
      {name: 'score_south', x_m: 2.1, y_m: 2.2, yaw_rad: Math.PI},
    ],
    actions: [
      {
        name: 'intake_on',
        kind: 'toml',
        subsystem: 'intake',
        source: 'auto',
        summary: 'Run intake roller at capture speed',
        requirements: ['intake'],
      },
      {
        name: 'intake_off',
        kind: 'toml',
        subsystem: 'intake',
        source: 'auto',
        summary: 'Coast intake roller to neutral',
        requirements: ['intake'],
      },
      {
        name: 'arm_ready',
        kind: 'toml',
        subsystem: 'arm',
        source: 'auto',
        summary: 'Move arm to launch elevation',
        default_timeout_s: 0.6,
        requirements: ['arm'],
      },
      {
        name: 'launch_piece',
        kind: 'cpp',
        subsystem: 'launcher',
        source: 'auto',
        summary: 'Spin flywheel and feed piece',
        default_timeout_s: 1.2,
        requirements: ['launcher'],
      },
    ],
    autonomous_toml_path: 'subsystems/autonomous.toml',
    autonomous_toml_text: DEMO_AUTONOMOUS_TOML,
    autonomous_toml_sha256: sha256Hex(DEMO_AUTONOMOUS_TOML),
    autonomous_period_s: DEFAULT_AUTONOMOUS_PERIOD_S,
  };
}

interface RawPoint {
  s_m: number;
  x_m: number;
  y_m: number;
  heading_rad: number;
  curvature_radpm: number;
  stop: boolean;
  dwell_s: number;
}

function evalCubicHermite(
  p0: number,
  m0: number,
  p1: number,
  m1: number,
  t: number,
): {p: number; dp: number; ddp: number} {
  const t2 = t * t;
  const t3 = t2 * t;
  const h00 = 2 * t3 - 3 * t2 + 1;
  const h10 = t3 - 2 * t2 + t;
  const h01 = -2 * t3 + 3 * t2;
  const h11 = t3 - t2;

  const dh00 = 6 * t2 - 6 * t;
  const dh10 = 3 * t2 - 4 * t + 1;
  const dh01 = -6 * t2 + 6 * t;
  const dh11 = 3 * t2 - 2 * t;

  const ddh00 = 12 * t - 6;
  const ddh10 = 6 * t - 4;
  const ddh01 = -12 * t + 6;
  const ddh11 = 6 * t - 2;

  return {
    p: h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1,
    dp: dh00 * p0 + dh10 * m0 + dh01 * p1 + dh11 * m1,
    ddp: ddh00 * p0 + ddh10 * m0 + ddh01 * p1 + ddh11 * m1,
  };
}

export function evaluatePathOffline(
  spec: SpatialPathSpec,
  alliance: Alliance,
  field: FieldDimensions,
  baseDynamics: DynamicsSummary,
  dynamicsOverride?: DynamicsOverride,
  flip: AllianceFlip = 'rotate',
  autonomousPeriodS: number = DEFAULT_AUTONOMOUS_PERIOD_S,
): EvaluateResponse {
  if (!spec.waypoints || spec.waypoints.length < 2) {
    return {
      ok: false,
      error: 'Path requires at least 2 waypoints to evaluate.',
    };
  }
  const dyn: DynamicsSummary = {...baseDynamics, ...dynamicsOverride};
  const spacing = clamp(spec.sample_spacing_m || 0.1, 0.02, 1.0);

  const raw: RawPoint[] = [];
  let cumulativeS = 0;

  for (let seg = 0; seg < spec.waypoints.length - 1; seg++) {
    const w0 = spec.waypoints[seg];
    const w1 = spec.waypoints[seg + 1];
    const t0 = effectiveWaypointTangent(spec.waypoints, seg);
    const t1 = effectiveWaypointTangent(spec.waypoints, seg + 1);
    const chord = Math.hypot(w1.x_m - w0.x_m, w1.y_m - w0.y_m);
    const scale0 = Math.min(t0.strengthM * 2.2, Math.max(0.4, chord * 1.6));
    const scale1 = Math.min(t1.strengthM * 2.2, Math.max(0.4, chord * 1.6));

    const mx0 = Math.cos(t0.angleRad) * scale0;
    const my0 = Math.sin(t0.angleRad) * scale0;
    const mx1 = Math.cos(t1.angleRad) * scale1;
    const my1 = Math.sin(t1.angleRad) * scale1;

    const steps = Math.max(6, Math.ceil(Math.max(chord, 0.1) / spacing));
    const startK = seg === 0 ? 0 : 1;

    for (let k = startK; k <= steps; k++) {
      const u = k / steps;
      const ex = evalCubicHermite(w0.x_m, mx0, w1.x_m, mx1, u);
      const ey = evalCubicHermite(w0.y_m, my0, w1.y_m, my1, u);
      const speedParam = Math.hypot(ex.dp, ey.dp);
      const rawCurv =
        speedParam > 1e-4
          ? (ex.dp * ey.ddp - ey.dp * ex.ddp) /
            (speedParam * speedParam * speedParam)
          : 0;
      const curvature = alliance === 'red' && flip === 'mirror' ? -rawCurv : rawCurv;
      const heading = lerpAngleRad(w0.heading_rad, w1.heading_rad, u);
      const pt = transformPointForAlliance(ex.p, ey.p, alliance, field, flip);
      const alignedHeading = transformAngleForAlliance(heading, alliance, flip);

      if (raw.length > 0) {
        const prev = raw[raw.length - 1];
        cumulativeS += Math.hypot(pt.x_m - prev.x_m, pt.y_m - prev.y_m);
      }

      const isStartWp = seg === 0 && k === 0;
      const isEndWp = k === steps;
      const stopHere =
        (isStartWp && Boolean(w0.stop)) ||
        (isEndWp && (Boolean(w1.stop) || seg === spec.waypoints.length - 2));
      const dwell = isStartWp
        ? w0.stop_dwell_s ?? 0
        : isEndWp
          ? w1.stop_dwell_s ?? 0
          : 0;

      raw.push({
        s_m: cumulativeS,
        x_m: pt.x_m,
        y_m: pt.y_m,
        heading_rad: alignedHeading,
        curvature_radpm: clamp(curvature, -8, 8),
        stop: stopHere,
        dwell_s: dwell,
      });
    }
  }

  const n = raw.length;
  const totalLength = raw[n - 1]?.s_m ?? 0;

  const mu = clamp(dyn.traction_coefficient, 0.2, 2.0);
  const tractionAccelMax = mu * GRAVITY_MPS2;
  const electricalMaxSpeed = estimateElectricalMaxModuleSpeedMps(dyn);
  const overrideCapMps = dynamicsOverride?.max_module_speed_mps;
  const hasOverrideCap =
    overrideCapMps !== undefined &&
    Number.isFinite(overrideCapMps) &&
    overrideCapMps > 0;
  const baseCapMps =
    dyn.max_module_speed_mps !== undefined &&
    Number.isFinite(dyn.max_module_speed_mps) &&
    dyn.max_module_speed_mps > 0
      ? dyn.max_module_speed_mps
      : null;
  const electricalInputsOverridden =
    dynamicsOverride !== undefined &&
    (dynamicsOverride.nominal_voltage_v !== undefined ||
      dynamicsOverride.internal_resistance_ohm !== undefined ||
      dynamicsOverride.non_drive_current_a !== undefined ||
      dynamicsOverride.drive_gear_ratio !== undefined ||
      dynamicsOverride.wheel_radius_m !== undefined ||
      dynamicsOverride.max_wheel_rps !== undefined ||
      dynamicsOverride.motor_type !== undefined);
  const physicalMaxSpeed = hasOverrideCap
    ? overrideCapMps
    : baseCapMps !== null && !electricalInputsOverridden
      ? Math.min(electricalMaxSpeed, baseCapMps)
      : electricalMaxSpeed;

  const reqSpeed = new Float64Array(n);
  const dynLimit = new Float64Array(n);
  const accelCap = new Float64Array(n);

  for (let i = 0; i < n; i++) {
    const s = raw[i].s_m;
    let zoneSpeed = spec.default_max_speed_mps;
    let zoneAccel = spec.default_max_accel_mps2;
    for (const z of spec.zones) {
      if (s >= z.s_start_m && s <= z.s_end_m) {
        if (z.max_speed_mps !== undefined) {
          zoneSpeed = Math.min(zoneSpeed, z.max_speed_mps);
        }
        if (z.max_accel_mps2 !== undefined) {
          zoneAccel = Math.min(zoneAccel, z.max_accel_mps2);
        }
      }
    }
    reqSpeed[i] = zoneSpeed;
    const absK = Math.abs(raw[i].curvature_radpm);
    const curveLimit =
      absK > 1e-4 ? Math.sqrt((0.88 * tractionAccelMax) / absK) : physicalMaxSpeed;
    dynLimit[i] = Math.min(physicalMaxSpeed, curveLimit);
    accelCap[i] = Math.min(zoneAccel, tractionAccelMax * 0.92);
  }

  const speed = new Float64Array(n);
  let clampedSamples = 0;
  for (let i = 0; i < n; i++) {
    const target = reqSpeed[i];
    const limit = dynLimit[i];
    if (target > limit + 1e-3) clampedSamples++;
    speed[i] = raw[i].stop ? 0 : Math.min(target, limit);
  }
  speed[0] = 0;
  speed[n - 1] = 0;

  for (let i = 1; i < n; i++) {
    const ds = Math.max(1e-5, raw[i].s_m - raw[i - 1].s_m);
    const vReach = Math.sqrt(speed[i - 1] * speed[i - 1] + 2 * accelCap[i] * ds);
    if (vReach < speed[i]) speed[i] = vReach;
  }
  for (let i = n - 2; i >= 0; i--) {
    const ds = Math.max(1e-5, raw[i + 1].s_m - raw[i].s_m);
    const vReach = Math.sqrt(speed[i + 1] * speed[i + 1] + 2 * accelCap[i] * ds);
    if (vReach < speed[i]) speed[i] = vReach;
  }

  const samples: EvaluatedSample[] = [];
  const warnings: EvaluationWarning[] = [];
  let tCursorS = 0;
  let maxRequested = 0;
  let maxActual = 0;
  let maxGrip = 0;
  let peakModuleSpeedMps = 0;
  let gripWarnEmitted = false;
  let clampWarnEmitted = false;

  const wheelbaseHalf = 0.3;
  const trackHalf = 0.3;
  const cgH = clamp(dyn.cg_height_m, 0.05, 0.8);

  for (let i = 0; i < n; i++) {
    const p = raw[i];
    const v = speed[i];
    maxRequested = Math.max(maxRequested, reqSpeed[i]);
    maxActual = Math.max(maxActual, v);

    let aLong = 0;
    let omegaRadps = 0;
    let dheadingDs = 0;
    const iPrev = i > 0 ? i - 1 : 0;
    const iNext = i + 1 < n ? i + 1 : n - 1;
    const tangentRad =
      iNext > iPrev
        ? Math.atan2(raw[iNext].y_m - raw[iPrev].y_m, raw[iNext].x_m - raw[iPrev].x_m)
        : p.heading_rad;
    if (iNext > iPrev) {
      const dsSpan = Math.max(1e-5, raw[iNext].s_m - raw[iPrev].s_m);
      dheadingDs = shortestAngleDelta(raw[iPrev].heading_rad, raw[iNext].heading_rad) / dsSpan;
    }
    if (i > 0) {
      const ds = Math.max(1e-5, p.s_m - raw[i - 1].s_m);
      const travelDt = (2 * ds) / Math.max(speed[i - 1] + v, MIN_EVAL_SPEED_MPS);
      tCursorS += travelDt;
      if (p.dwell_s > 0) tCursorS += p.dwell_s;
      aLong = (v * v - speed[i - 1] * speed[i - 1]) / (2 * ds);
      const dPsi = shortestAngleDelta(raw[i - 1].heading_rad, p.heading_rad);
      omegaRadps = (dPsi / ds) * v;
    }
    const modKin = computeModuleKinematics(
      p.heading_rad,
      tangentRad,
      v,
      omegaRadps,
      dheadingDs,
      DEFAULT_ROBOT_FOOTPRINT.modules,
    );
    for (let w = 0; w < 4; w++) {
      if (modKin.speeds_mps[w] > peakModuleSpeedMps) {
        peakModuleSpeedMps = modKin.speeds_mps[w];
      }
    }

    const vForGrip = Math.min(
      reqSpeed[i],
      v * 1.06 + (reqSpeed[i] > dynLimit[i] ? 0.35 : 0),
    );
    const aLat = vForGrip * vForGrip * p.curvature_radpm;
    const totalAcc = Math.hypot(aLong, aLat);
    const baseUtil = totalAcc / tractionAccelMax;

    const wheelGrip: [number, number, number, number] = [0, 0, 0, 0];
    for (let w = 0; w < 4; w++) {
      const [wx, wy] = WHEEL_OFFSETS_M[w];
      const signX = wx >= 0 ? 1 : -1;
      const signY = wy >= 0 ? 1 : -1;
      const normalFactor = clamp(
        1.0 -
          (signX * aLong * cgH) / (2 * wheelbaseHalf * GRAVITY_MPS2) -
          (signY * aLat * cgH) / (2 * trackHalf * GRAVITY_MPS2),
        0.48,
        1.45,
      );
      const util = clamp(baseUtil / normalFactor, 0, 1.45);
      wheelGrip[w] = Number(util.toFixed(3));
      if (util > maxGrip) maxGrip = util;
    }

    const totalCurrent =
      dyn.non_drive_current_a +
      Math.min(
        4 * dyn.supply_limit_a,
        (Math.abs(aLong) * dyn.mass_kg * v) / Math.max(6, dyn.nominal_voltage_v) +
          12,
      );
    const voltageV = Number(
      clamp(
        dyn.nominal_voltage_v - totalCurrent * dyn.internal_resistance_ohm,
        7.5,
        dyn.nominal_voltage_v,
      ).toFixed(2),
    );

    if (!gripWarnEmitted && maxGrip > 1.0) {
      gripWarnEmitted = true;
      warnings.push({
        kind: 'wheel_grip_exceeded',
        s_m: Number(p.s_m.toFixed(2)),
        message: `Wheel grip reaches ${(maxGrip * 100).toFixed(0)}% at s = ${p.s_m.toFixed(2)} m`,
      });
    }
    if (!clampWarnEmitted && reqSpeed[i] > dynLimit[i] + 0.05) {
      clampWarnEmitted = true;
      const limitSource =
        Math.abs(dynLimit[i] - physicalMaxSpeed) < 1e-3
          ? 'hardware module speed cap'
          : 'lateral traction';
      warnings.push({
        kind: 'speed_clamped',
        s_m: Number(p.s_m.toFixed(2)),
        message: `Requested ${reqSpeed[i].toFixed(2)} m/s clamped to ${dynLimit[i].toFixed(2)} m/s by ${limitSource}`,
      });
    }

    samples.push({
      s_m: Number(p.s_m.toFixed(4)),
      t_s: Number(tCursorS.toFixed(4)),
      x_m: Number(p.x_m.toFixed(4)),
      y_m: Number(p.y_m.toFixed(4)),
      heading_rad: Number(p.heading_rad.toFixed(5)),
      curvature_radpm: Number(p.curvature_radpm.toFixed(4)),
      speed_mps: Number(v.toFixed(3)),
      speed_limit_mps: Number(dynLimit[i].toFixed(3)),
      accel_mps2: Number(aLong.toFixed(3)),
      omega_radps: Number(omegaRadps.toFixed(3)),
      wheel_grip: wheelGrip,
      module_angles_rad: [
        Number(modKin.angles_rad[0].toFixed(4)),
        Number(modKin.angles_rad[1].toFixed(4)),
        Number(modKin.angles_rad[2].toFixed(4)),
        Number(modKin.angles_rad[3].toFixed(4)),
      ],
      module_speeds_mps: [
        Number(modKin.speeds_mps[0].toFixed(3)),
        Number(modKin.speeds_mps[1].toFixed(3)),
        Number(modKin.speeds_mps[2].toFixed(3)),
        Number(modKin.speeds_mps[3].toFixed(3)),
      ],
      voltage_v: voltageV,
    });

    // Match C++ `spatial_path_eval.cc`: sample 0 stays at t_s = 0 while start
    // dwell delays departure to sample 1.
    if (i === 0 && n > 1 && p.dwell_s > 0) {
      tCursorS += p.dwell_s;
    }
  }

  const markers: EvaluatedMarker[] = spec.events
    .map((ev, origIdx) => {
      const clampedS = clamp(ev.s_m, 0, totalLength);
      const s = sampleAtArcLength(samples, clampedS);
      return {
        origIdx,
        marker: {
          name: ev.name,
          s_m: clampedS,
          t_s: s?.t_s ?? 0,
          x_m: s?.x_m ?? 0,
          y_m: s?.y_m ?? 0,
          action: ev.action,
        },
      };
    })
    .sort((a, b) => a.marker.s_m - b.marker.s_m || a.origIdx - b.origIdx)
    .map(entry => entry.marker);

  const robotRadius = ROBOT_HALF_LENGTH_M * Math.SQRT2 * 0.88;
  const obstacles: EvaluatedObstacle[] = spec.obstacles.map(obs => {
    const obsPt = transformPointForAlliance(
      obs.x_m,
      obs.y_m,
      alliance,
      field,
      flip,
    );
    let minClear = Infinity;
    let worstS = 0;
    for (const s of samples) {
      const dist =
        Math.hypot(s.x_m - obsPt.x_m, s.y_m - obsPt.y_m) -
        obs.radius_m -
        robotRadius;
      if (dist < minClear) {
        minClear = dist;
        worstS = s.s_m;
      }
    }
    const collided = minClear < 0;
    if (collided) {
      warnings.push({
        kind: 'obstacle_collision',
        s_m: Number(worstS.toFixed(2)),
        message: `Obstacle "${obs.name}" overlaps robot footprint by ${Math.abs(minClear).toFixed(2)} m`,
      });
    }
    return {
      name: obs.name,
      min_clearance_m: Number(
        (Number.isFinite(minClear) ? minClear : 0).toFixed(3),
      ),
      collided,
    };
  });

  const budgetS = resolveAutonomousPeriodS(autonomousPeriodS);
  if (tCursorS > budgetS) {
    warnings.push({
      kind: 'cycle_over_budget',
      s_m: Number(totalLength.toFixed(2)),
      message: `Cycle time ${tCursorS.toFixed(2)} s exceeds ${budgetS.toFixed(2)} s autonomous period`,
    });
  }

  return {
    ok: true,
    duration_s: Number(tCursorS.toFixed(3)),
    total_length_m: Number(totalLength.toFixed(3)),
    samples,
    markers,
    obstacles,
    warnings,
    requested_vs_actual: {
      max_requested_speed_mps: Number(maxRequested.toFixed(3)),
      max_actual_speed_mps: Number(maxActual.toFixed(3)),
      max_wheel_grip: Number(maxGrip.toFixed(3)),
      clamped_samples: clampedSamples,
    },
    peak_module_speed_mps: Number(peakModuleSpeedMps.toFixed(3)),
    hardware_max_module_speed_mps: Number(physicalMaxSpeed.toFixed(3)),
    solver_source: 'demo_preview',
  };
}

export class DemoAutoClient implements AutoApiClient {
  private project: ProjectResponse;

  constructor(seed?: ProjectResponse) {
    this.project = seed ? structuredClone(seed) : createDemoProject();
  }

  async getProject(): Promise<ProjectResponse> {
    return structuredClone(this.project);
  }

  async reload(): Promise<ReloadResponse> {
    return {ok: true, ...structuredClone(this.project)};
  }

  async evaluate(req: EvaluateRequest): Promise<EvaluateResponse> {
    return evaluatePathOffline(
      req.spec,
      req.alliance,
      this.project.field,
      this.project.dynamics,
      req.dynamics_override,
      req.flip ?? 'rotate',
      this.project.autonomous_period_s,
    );
  }

  async savePath(_req: PathSaveRequest): Promise<PathSaveResponse> {
    return {
      ok: false,
      code: 'demo_readonly',
      error:
        'Demo mode cannot write to disk because the local C++ auto_builder server is not attached. Use Export JSON to save a copy locally.',
    };
  }

  async deletePath(_req: PathDeleteRequest): Promise<PathDeleteResponse> {
    return {
      ok: false,
      code: 'demo_readonly',
      error: 'Demo mode cannot delete files on disk.',
    };
  }

  async renamePath(_req: PathRenameRequest): Promise<PathRenameResponse> {
    return {
      ok: false,
      code: 'demo_readonly',
      error: 'Demo mode cannot rename files on disk.',
    };
  }

  async importChoreo(req: ImportChoreoRequest): Promise<ImportChoreoResponse> {
    return importChoreoOffline(req);
  }

  async validateRoutine(
    req: RoutineValidateRequest,
  ): Promise<RoutineValidateResponse> {
    const actionRequirements = new Map<string, readonly string[]>();
    for (const a of this.project.actions) {
      actionRequirements.set(
        a.name,
        a.requirements !== undefined
          ? a.requirements
          : a.subsystem
            ? [a.subsystem]
            : [],
      );
    }
    const ctx = {
      knownPaths: new Set(this.project.paths.map(p => p.name)),
      knownPoses: new Set(this.project.poses.map(p => p.name)),
      knownActions: new Set(this.project.actions.map(a => a.name)),
      knownSubsystems: new Set(this.project.subsystems),
      actionRequirements,
      allowUnregisteredActions: req.allow_unregistered_actions,
    };
    return validateAndDiffRoutine(
      req.name,
      req.steps,
      req.start_pose,
      this.project.autonomous_toml_path,
      this.project.autonomous_toml_text,
      ctx,
    );
  }

  async saveRoutine(_req: RoutineSaveRequest): Promise<RoutineSaveResponse> {
    return {
      ok: false,
      code: 'demo_readonly',
      error: 'Demo mode cannot write autonomous.toml to disk.',
    };
  }

  async evaluateRoutine(
    req: RoutineEvaluateRequest,
  ): Promise<RoutineEvaluateResponse> {
    return evaluateRoutineOffline(this.project, req, evaluatePathOffline);
  }

  async getRobotManifest(target: string): Promise<RobotManifestResponse> {
    if (!target.trim()) {
      return {ok: false, error: 'Robot target address is empty.'};
    }
    const hashes: Record<string, string> = {};
    for (const p of this.project.paths) {
      hashes[p.file_path] = p.sha256;
    }
    return {
      ok: true,
      target: target.trim(),
      config_sha256: '',
      config_status: 'unknown',
      reason:
        'Demo mode has no local robot bundle config_sha256; attach the local C++ auto_builder server and a deployed bundle to compare.',
      autonomous_sha256: this.project.autonomous_toml_sha256,
      path_hashes: hashes,
      declared_subsystems: [...this.project.subsystems],
      fetched_at_ms: Date.now(),
    };
  }
}
