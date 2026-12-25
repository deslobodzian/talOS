// Compact shared mock `AutoApiClient` and static fixtures for `studio/auto`
// UI/safety/Python-action/rollout/gate unit & SSR tests (zero client-side
// physics solver).

import type {AutoApiClient} from '../web/src/api_client';
import {
  computeFootprintCorners2D,
  DEFAULT_ROBOT_FOOTPRINT,
  orientedBoxCircleClearanceM,
  resolveEffectiveRobotFootprint,
  sampleAtArcLength,
  transformGateForAlliance,
  transformPoseForAlliance,
} from '../web/src/field_math';
import {
  DEFAULT_AUTONOMOUS_PERIOD_S,
  DEFAULT_CLEARANCE_MARGIN_M,
  estimateElectricalMaxModuleSpeedMps,
} from '../web/src/path_helpers';
import {canonicalizePathSpec, sha256Hex} from '../web/src/path_schema';
import {formatRoutineTomlSnippet} from '../web/src/routine_grammar';
import type * as T from '../web/src/types';

export const MOCK_FIELD: T.FieldDimensions = {length_m: 16.5, width_m: 8.2};

export const MOCK_FIELD_KEEPOUTS: T.FieldKeepout[] = [
  {
    name: 'north_barrier',
    kind: 'box',
    x_m: 0,
    y_m: 3.35,
    length_m: 1.6,
    width_m: 0.4,
    yaw_rad: 0,
  },
  {
    name: 'south_divider',
    kind: 'polygon',
    vertices: [
      [-0.65, -3.6],
      [0.65, -3.6],
      [0.65, -3.1],
      [-0.65, -3.1],
    ],
  },
];

const BASE_DYNAMICS: T.DynamicsSummary = {
  mass_kg: 58.5,
  moment_of_inertia_kg_m2: 6.2,
  traction_coefficient: 1.05,
  cg_height_m: 0.28,
  wheel_radius_m: 0.0508,
  drive_gear_ratio: 6.12,
  stator_limit_a: 80,
  supply_limit_a: 60,
  nominal_voltage_v: 12.2,
  internal_resistance_ohm: 0.022,
  non_drive_current_a: 18,
  motor_type: 'kraken_x60',
  max_wheel_rps: 0,
};

export const MOCK_DYNAMICS: T.DynamicsSummary = {
  ...BASE_DYNAMICS,
  max_module_speed_mps: Number(
    estimateElectricalMaxModuleSpeedMps(BASE_DYNAMICS).toFixed(3),
  ),
};

const CYCLE_PATH: T.SpatialPathSpec = {
  version: 2,
  name: 'center_cycle',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.42,
  default_max_speed_mps: 3.2,
  default_max_accel_mps2: 3.0,
  waypoints: [
    {x_m: -6.45, y_m: 0, heading_rad: 0, stop: true, stop_dwell_s: 0.35},
    {x_m: -2.25, y_m: 1.4, heading_rad: 0.15},
    {x_m: 0.35, y_m: 0, heading_rad: Math.PI, stop: true, stop_dwell_s: 0.4},
  ],
  zones: [
    {name: 'pickup_approach', s_start_m: 2.0, s_end_m: 5.0, max_speed_mps: 2.2},
  ],
  obstacles: [{name: 'center_pillar', x_m: -2.15, y_m: 0, radius_m: 0.48}],
  events: [
    {name: 'intake_deploy', s_m: 1.5, action: 'intake_on'},
    {name: 'arm_stage', s_m: 4.0, action: 'arm_ready'},
    {name: 'score_release', s_m: 6.5, action: 'launch_piece'},
  ],
};

const SPRINT_PATH: T.SpatialPathSpec = {
  version: 2,
  name: 'side_sprint',
  sample_spacing_m: 0.1,
  default_corridor_m: 0.4,
  default_max_speed_mps: 4.5,
  default_max_accel_mps2: 5.0,
  waypoints: [
    {x_m: -6.55, y_m: 2.5, heading_rad: 0, stop: true},
    {x_m: -2.45, y_m: 2.7, heading_rad: 0, stop: true},
  ],
  zones: [],
  obstacles: [],
  events: [{name: 'launch_now', s_m: 3.0, action: 'launch_piece'}],
};

const MOCK_TOML = `[subsystem]
name = "autonomous"
default_routine = "center_two_cycle"
routines = ["center_two_cycle", "side_fast_lane"]

[subsystem.routine.center_two_cycle]
steps = ["start intake_on", "mpcc center_cycle", "do launch_piece", "stop intake_on"]
`;

// Simple bounding clearance against perimeter + axis-aligned keep-out bounds
// for deterministic test fixtures (production uses exact C++ SAT/GJK in
// `talOS/geometry/footprint_clearance.cc`).
function mockPoseWallClearance(
  pose: T.Pose2D,
  footprint: T.RobotFootprint,
  field: T.FieldDimensions,
  keepouts: readonly T.FieldKeepout[],
): {clearance_m: number; structure_name: string} {
  const corners = computeFootprintCorners2D(
    pose,
    footprint.length_m,
    footprint.width_m,
  );
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const c of corners) {
    if (c.x_m < minX) minX = c.x_m;
    if (c.x_m > maxX) maxX = c.x_m;
    if (c.y_m < minY) minY = c.y_m;
    if (c.y_m > maxY) maxY = c.y_m;
  }

  const halfLengthM = field.length_m / 2;
  const halfWidthM = field.width_m / 2;
  let bestClr = minX + halfLengthM;
  let bestName = 'field_perimeter_x_min';
  const check = (clr: number, name: string) => {
    if (clr < bestClr) {
      bestClr = clr;
      bestName = name;
    }
  };
  check(halfLengthM - maxX, 'field_perimeter_x_max');
  check(minY + halfWidthM, 'field_perimeter_y_min');
  check(halfWidthM - maxY, 'field_perimeter_y_max');

  for (const ko of keepouts) {
    let kMinX = Infinity;
    let kMaxX = -Infinity;
    let kMinY = Infinity;
    let kMaxY = -Infinity;
    if (ko.kind === 'box') {
      const kCorners = computeFootprintCorners2D(
        {x_m: ko.x_m, y_m: ko.y_m, yaw_rad: ko.yaw_rad},
        ko.length_m,
        ko.width_m,
      );
      for (const p of kCorners) {
        if (p.x_m < kMinX) kMinX = p.x_m;
        if (p.x_m > kMaxX) kMaxX = p.x_m;
        if (p.y_m < kMinY) kMinY = p.y_m;
        if (p.y_m > kMaxY) kMaxY = p.y_m;
      }
    } else {
      for (const [vx, vy] of ko.vertices) {
        if (vx < kMinX) kMinX = vx;
        if (vx > kMaxX) kMaxX = vx;
        if (vy < kMinY) kMinY = vy;
        if (vy > kMaxY) kMaxY = vy;
      }
    }
    const dx = Math.max(kMinX - maxX, minX - kMaxX, 0);
    const dy = Math.max(kMinY - maxY, minY - kMaxY, 0);
    let clr: number;
    if (dx > 0 || dy > 0) {
      clr = Math.hypot(dx, dy);
    } else {
      const penX = Math.min(maxX - kMinX, kMaxX - minX);
      const penY = Math.min(maxY - kMinY, kMaxY - minY);
      clr = -Math.min(penX, penY);
    }
    check(clr, ko.name);
  }
  return {clearance_m: bestClr, structure_name: bestName};
}

function buildMockWallClearance(
  poses: readonly T.Pose2D[],
  footprint: T.RobotFootprint,
  field: T.FieldDimensions,
  keepouts: readonly T.FieldKeepout[],
  marginM: number,
): {
  wallClearance: T.WallClearanceEvaluation;
  perSample: Array<{clearance_m: number; collided: boolean; below_margin: boolean}>;
} {
  let worstClr = Infinity;
  let worstIdx = 0;
  let worstName = 'field_perimeter_x_min';
  const perSample: Array<{
    clearance_m: number;
    collided: boolean;
    below_margin: boolean;
    structure_name: string;
  }> = [];

  poses.forEach((pose, idx) => {
    const r = mockPoseWallClearance(pose, footprint, field, keepouts);
    const collided = r.clearance_m < 0;
    const belowMargin = r.clearance_m < marginM;
    perSample.push({
      clearance_m: r.clearance_m,
      collided,
      below_margin: belowMargin,
      structure_name: r.structure_name,
    });
    if (r.clearance_m < worstClr) {
      worstClr = r.clearance_m;
      worstIdx = idx;
      worstName = r.structure_name;
    }
  });

  if (!Number.isFinite(worstClr)) worstClr = 0;
  const spans: T.WallClearanceLowSpan[] = [];
  let spanStart = -1;
  let spanWorstClr = Infinity;
  let spanWorstIdx = 0;
  let spanName = '';
  for (let i = 0; i < perSample.length; i++) {
    const s = perSample[i];
    if (s.below_margin) {
      if (spanStart < 0) {
        spanStart = i;
        spanWorstClr = s.clearance_m;
        spanWorstIdx = i;
        spanName = s.structure_name;
      } else if (s.clearance_m < spanWorstClr) {
        spanWorstClr = s.clearance_m;
        spanWorstIdx = i;
        spanName = s.structure_name;
      }
    } else if (spanStart >= 0) {
      spans.push({
        start_index: spanStart,
        end_index: i - 1,
        min_clearance_m: spanWorstClr,
        collided: spanWorstClr < 0,
        worst_sample_index: spanWorstIdx,
        structure_name: spanName,
      });
      spanStart = -1;
    }
  }
  if (spanStart >= 0) {
    spans.push({
      start_index: spanStart,
      end_index: perSample.length - 1,
      min_clearance_m: spanWorstClr,
      collided: spanWorstClr < 0,
      worst_sample_index: spanWorstIdx,
      structure_name: spanName,
    });
  }

  const worstPose = poses[worstIdx] ?? {x_m: 0, y_m: 0, yaw_rad: 0};
  return {
    wallClearance: {
      min_clearance_m: worstClr,
      collided: worstClr < 0,
      below_margin: worstClr < marginM,
      margin_m: marginM,
      structure_name: worstName,
      worst_sample_index: worstIdx,
      worst_pose: worstPose,
      low_clearance_spans: spans,
      alliance_checks: {
        blue: {
          min_clearance_m: worstClr,
          collided: worstClr < 0,
          below_margin: worstClr < marginM,
          structure_name: worstName,
        },
        red: {
          min_clearance_m: worstClr,
          collided: worstClr < 0,
          below_margin: worstClr < marginM,
          structure_name: worstName,
        },
      },
    },
    perSample: perSample.map(({clearance_m, collided, below_margin}) => ({
      clearance_m,
      collided,
      below_margin,
    })),
  };
}

export function createMockProject(): T.ProjectResponse {
  const pathEntry = (spec: T.SpatialPathSpec): T.ProjectPathEntry => {
    const json = canonicalizePathSpec(spec);
    return {
      name: spec.name,
      file_path: `trajectories/${spec.name}.path.json`,
      sha256: sha256Hex(json),
      canonical_json: json,
      spec: structuredClone(spec),
    };
  };
  return {
    mode: 'demo',
    robot_dir: 'demo://mock',
    config_path: 'demo://robot.toml',
    config_sha256: '',
    field: {...MOCK_FIELD},
    dynamics: {...MOCK_DYNAMICS},
    robot_footprint: structuredClone(DEFAULT_ROBOT_FOOTPRINT),
    subsystems: ['arm', 'autonomous', 'drivetrain', 'intake', 'launcher'],
    apriltags: [],
    field_keepouts: structuredClone(MOCK_FIELD_KEEPOUTS),
    load_warnings: [],
    paths: [pathEntry(CYCLE_PATH), pathEntry(SPRINT_PATH)],
    routines: [
      {
        name: 'center_two_cycle',
        start_pose: {x_m: -6.45, y_m: 0, yaw_rad: 0},
        steps: [
          'start intake_on',
          'mpcc center_cycle',
          'do launch_piece',
          'stop intake_on',
        ],
      },
      {
        name: 'side_fast_lane',
        start_pose: {x_m: -6.55, y_m: 2.5, yaw_rad: 0},
        steps: ['mpcc side_sprint', 'wait 0.25', 'do launch_piece'],
      },
    ],
    poses: [
      {name: 'start_center', x_m: -6.45, y_m: 0, yaw_rad: 0},
      {name: 'start_north', x_m: -6.55, y_m: 2.5, yaw_rad: 0},
    ],
    actions: [
      {
        name: 'intake_on',
        kind: 'toml',
        subsystem: 'intake',
        source: 'auto',
        summary: 'Run intake',
        requirements: ['intake'],
      },
      {
        name: 'intake_off',
        kind: 'toml',
        subsystem: 'intake',
        source: 'auto',
        summary: 'Stop intake',
        requirements: ['intake'],
      },
      {
        name: 'arm_ready',
        kind: 'toml',
        subsystem: 'arm',
        source: 'auto',
        summary: 'Stage arm',
        default_timeout_s: 0.6,
        requirements: ['arm'],
      },
      {
        name: 'launch_piece',
        kind: 'cpp',
        subsystem: 'launcher',
        source: 'auto',
        summary: 'Launch piece',
        default_timeout_s: 1.2,
        requirements: ['launcher'],
      },
    ],
    autonomous_toml_path: 'subsystems/autonomous.toml',
    autonomous_toml_text: MOCK_TOML,
    autonomous_toml_sha256: sha256Hex(MOCK_TOML),
    autonomous_period_s: DEFAULT_AUTONOMOUS_PERIOD_S,
  };
}

export function createMockPathEvaluation(
  spec: T.SpatialPathSpec,
  hardwareCapMps = MOCK_DYNAMICS.max_module_speed_mps ?? 4.8,
  footprintOverride?: T.RobotFootprintOverride,
  options?: {
    alliance?: T.Alliance;
    flip?: T.AllianceFlip;
    clearanceMarginM?: number;
    fieldKeepouts?: readonly T.FieldKeepout[];
    field?: T.FieldDimensions;
  },
): T.EvaluateSuccessResponse {
  const alliance = options?.alliance ?? 'blue';
  const flip = options?.flip ?? 'rotate';
  const field = options?.field ?? MOCK_FIELD;
  const keepouts = options?.fieldKeepouts ?? MOCK_FIELD_KEEPOUTS;
  const marginM = options?.clearanceMarginM ?? DEFAULT_CLEARANCE_MARGIN_M;
  const footprint = resolveEffectiveRobotFootprint(
    DEFAULT_ROBOT_FOOTPRINT,
    footprintOverride,
  );
  const speed = Math.min(spec.default_max_speed_mps, hardwareCapMps);
  const samples: T.EvaluatedSample[] = [];
  const mk = (
    s_m: number,
    t_s: number,
    x_m: number,
    y_m: number,
    heading_rad: number,
    v: number,
    cL: number,
    cR: number,
  ): T.EvaluatedSample => ({
    s_m,
    t_s,
    x_m,
    y_m,
    heading_rad,
    curvature_radpm: 0,
    speed_mps: v,
    speed_limit_mps: spec.default_max_speed_mps,
    accel_mps2: 0,
    omega_radps: 0,
    wheel_grip: [0.4, 0.4, 0.4, 0.4],
    module_angles_rad: [0, 0, 0, 0],
    module_speeds_mps: [v, v, v, v],
    voltage_v: 11.8,
    corridor_left_m: cL,
    corridor_right_m: cR,
  });

  const transformedWps = spec.waypoints.map(wp => {
    const p = transformPoseForAlliance(
      {x_m: wp.x_m, y_m: wp.y_m, yaw_rad: wp.heading_rad},
      alliance,
      flip,
    );
    return {...wp, x_m: p.x_m, y_m: p.y_m, heading_rad: p.yaw_rad};
  });

  const transformedGates = (spec.gates ?? []).map((g, gi) => ({
    index: gi,
    name: g.name,
    ...transformGateForAlliance(g, alliance, flip),
  }));

  const corridorAt = (sM: number, xM: number, yM: number): [number, number] => {
    let cL = spec.default_corridor_m;
    let cR = spec.default_corridor_m;
    for (const z of spec.zones) {
      if (z.corridor_m && sM >= z.s_start_m && sM <= z.s_end_m) {
        cL = Math.min(cL, z.corridor_m);
        cR = Math.min(cR, z.corridor_m);
      }
    }
    for (const g of transformedGates) {
      const gx = g.exit.x_m - g.entry.x_m;
      const gy = g.exit.y_m - g.entry.y_m;
      const len2 = gx * gx + gy * gy;
      if (len2 <= 1e-6) continue;
      const t = ((xM - g.entry.x_m) * gx + (yM - g.entry.y_m) * gy) / len2;
      if (t >= 0 && t <= 1) {
        const px = g.entry.x_m + gx * t;
        const py = g.entry.y_m + gy * t;
        if (Math.hypot(xM - px, yM - py) <= Math.max(g.corridor_left_m, g.corridor_right_m) + 0.5) {
          cL = Math.min(cL, g.corridor_left_m);
          cR = Math.min(cR, g.corridor_right_m);
        }
      }
    }
    return [cL, cR];
  };

  let s = 0;
  let t = 0;
  transformedWps.forEach((wp, i) => {
    if (i > 0) {
      const prev = transformedWps[i - 1];
      const seg = Math.hypot(wp.x_m - prev.x_m, wp.y_m - prev.y_m);
      const dt = seg / Math.max(0.5, speed);
      const midX = (prev.x_m + wp.x_m) * 0.5;
      const midY = (prev.y_m + wp.y_m) * 0.5;
      const [mcL, mcR] = corridorAt(s + seg * 0.5, midX, midY);
      samples.push(
        mk(s + seg * 0.5, t + dt * 0.5, midX, midY, wp.heading_rad, speed, mcL, mcR),
      );
      s += seg;
      t += dt;
    }
    const v = i === 0 || i === transformedWps.length - 1 ? 0 : speed;
    const [cL, cR] = corridorAt(s, wp.x_m, wp.y_m);
    const wpC = wp.corridor_m;
    samples.push(
      mk(
        s,
        t,
        wp.x_m,
        wp.y_m,
        wp.heading_rad,
        v,
        wpC !== undefined ? Math.min(cL, wpC) : cL,
        wpC !== undefined ? Math.min(cR, wpC) : cR,
      ),
    );
  });

  const markers = [...spec.events]
    .sort((a, b) => a.s_m - b.s_m)
    .map(ev => {
      const sp =
        sampleAtArcLength(samples, Math.min(s, Math.max(0, ev.s_m))) ??
        samples[0];
      return {
        name: ev.name,
        s_m: ev.s_m,
        t_s: sp.t_s,
        x_m: sp.x_m,
        y_m: sp.y_m,
        action: ev.action,
      };
    });

  const obstacles = spec.obstacles.map(o => {
    let minClear = Number.POSITIVE_INFINITY;
    for (const sp of samples) {
      const clr = orientedBoxCircleClearanceM(
        sp.x_m,
        sp.y_m,
        sp.heading_rad,
        footprint.length_m,
        footprint.width_m,
        o.x_m,
        o.y_m,
        o.radius_m,
      );
      if (clr < minClear) minClear = clr;
    }
    if (!Number.isFinite(minClear)) minClear = 0;
    return {name: o.name, min_clearance_m: minClear, collided: minClear < 0};
  });

  const gateTraversals: T.GateTraversal[] = [];
  for (const g of transformedGates) {
    const insideS: number[] = [];
    const gx = g.exit.x_m - g.entry.x_m;
    const gy = g.exit.y_m - g.entry.y_m;
    const len2 = gx * gx + gy * gy;
    if (len2 <= 1e-6) continue;
    for (const sp of samples) {
      const u = ((sp.x_m - g.entry.x_m) * gx + (sp.y_m - g.entry.y_m) * gy) / len2;
      if (u >= 0 && u <= 1) {
        const px = g.entry.x_m + gx * u;
        const py = g.entry.y_m + gy * u;
        if (Math.hypot(sp.x_m - px, sp.y_m - py) <= Math.max(g.corridor_left_m, g.corridor_right_m) + 0.5) {
          insideS.push(sp.s_m);
        }
      }
    }
    if (insideS.length > 0) {
      gateTraversals.push({
        gate_index: g.index,
        name: g.name,
        s_enter_m: insideS[0],
        s_exit_m: insideS[insideS.length - 1],
        forward: true,
        selected_heading_rad: g.allowed_headings_rad[0] ?? 0,
      });
    }
  }

  const {wallClearance} = buildMockWallClearance(
    samples.map(sp => ({x_m: sp.x_m, y_m: sp.y_m, yaw_rad: sp.heading_rad})),
    footprint,
    field,
    keepouts,
    marginM,
  );

  const warnings: T.EvaluationWarning[] = [];
  if (wallClearance.collided) {
    const worstS = samples[wallClearance.worst_sample_index]?.s_m ?? 0;
    warnings.push({
      kind: 'wall_collision',
      s_m: worstS,
      clearance_m: wallClearance.min_clearance_m,
      structure_name: wallClearance.structure_name,
      message: `Wall collision with ${wallClearance.structure_name} (${(wallClearance.min_clearance_m * 100).toFixed(1)} cm)`,
    });
  } else if (wallClearance.below_margin) {
    const worstS = samples[wallClearance.worst_sample_index]?.s_m ?? 0;
    warnings.push({
      kind: 'wall_low_clearance',
      s_m: worstS,
      clearance_m: wallClearance.min_clearance_m,
      structure_name: wallClearance.structure_name,
      message: `Low clearance to ${wallClearance.structure_name} (${(wallClearance.min_clearance_m * 100).toFixed(1)} cm < ${(marginM * 100).toFixed(0)} cm)`,
    });
  }

  return {
    ok: true,
    duration_s: t,
    total_length_m: s,
    samples,
    markers,
    obstacles,
    gate_traversals: gateTraversals,
    wall_clearance: wallClearance,
    warnings,
    requested_vs_actual: {
      max_requested_speed_mps: spec.default_max_speed_mps,
      max_actual_speed_mps: speed,
      max_wheel_grip: 0.4,
      clamped_samples: 0,
    },
    peak_module_speed_mps: speed,
    hardware_max_module_speed_mps: hardwareCapMps,
    robot_footprint: {length_m: footprint.length_m, width_m: footprint.width_m},
    solver_source: 'cpp',
  };
}

export function createMockRollout(
  req: T.RolloutRequest,
  field = MOCK_FIELD,
  keepouts: readonly T.FieldKeepout[] = MOCK_FIELD_KEEPOUTS,
): T.RolloutSuccessResponse {
  const evalRes = createMockPathEvaluation(
    req.spec,
    req.dynamics_override?.max_module_speed_mps,
    req.robot_footprint,
    {
      alliance: req.alliance,
      flip: req.flip,
      clearanceMarginM: req.clearance_margin_m,
      fieldKeepouts: keepouts,
      field,
    },
  );
  const footprint = resolveEffectiveRobotFootprint(
    DEFAULT_ROBOT_FOOTPRINT,
    req.robot_footprint,
  );
  const lagPenaltyS = req.velocity_lag_s * 1.5 + req.delay_s * 2.0;
  const contourScaleM = 0.015 + req.velocity_lag_s * 0.4 + req.delay_s * 0.6;
  const rawPoses: T.Pose2D[] = evalRes.samples.map((sp, i) => {
    const offset =
      i === 0 || i === evalRes.samples.length - 1 ? 0 : contourScaleM;
    return {x_m: sp.x_m, y_m: sp.y_m + offset, yaw_rad: sp.heading_rad};
  });
  const {wallClearance, perSample} = buildMockWallClearance(
    rawPoses,
    footprint,
    field,
    keepouts,
    req.clearance_margin_m,
  );
  const samples: T.RolloutSample[] = evalRes.samples.map((sp, i) => ({
    t_s: sp.t_s + (i === 0 ? 0 : lagPenaltyS * (i / Math.max(1, evalRes.samples.length - 1))),
    x_m: rawPoses[i].x_m,
    y_m: rawPoses[i].y_m,
    heading_rad: rawPoses[i].yaw_rad,
    vx_mps: sp.speed_mps,
    vy_mps: 0,
    omega_radps: sp.omega_radps,
    progress_s_m: sp.s_m,
    contour_error_m: i === 0 || i === evalRes.samples.length - 1 ? 0 : contourScaleM,
    heading_error_rad: 0.01,
    clearance_m: perSample[i].clearance_m,
    collided: perSample[i].collided,
    below_margin: perSample[i].below_margin,
  }));

  const warnings: T.EvaluationWarning[] = [];
  if (wallClearance.collided) {
    const worstS = samples[wallClearance.worst_sample_index]?.progress_s_m ?? 0;
    warnings.push({
      kind: 'rollout_wall_collision',
      s_m: worstS,
      clearance_m: wallClearance.min_clearance_m,
      structure_name: wallClearance.structure_name,
      message: `MPCC rollout collides with ${wallClearance.structure_name} (${(wallClearance.min_clearance_m * 100).toFixed(1)} cm)`,
    });
  } else if (wallClearance.below_margin) {
    const worstS = samples[wallClearance.worst_sample_index]?.progress_s_m ?? 0;
    warnings.push({
      kind: 'rollout_wall_low_clearance',
      s_m: worstS,
      clearance_m: wallClearance.min_clearance_m,
      structure_name: wallClearance.structure_name,
      message: `MPCC rollout clearance to ${wallClearance.structure_name} below margin (${(wallClearance.min_clearance_m * 100).toFixed(1)} cm)`,
    });
  }

  return {
    ok: true,
    duration_s: evalRes.duration_s + lagPenaltyS,
    finished: true,
    any_fallback: false,
    ticks: Math.max(1, Math.round((evalRes.duration_s + lagPenaltyS) / 0.02)),
    max_abs_contour_m: contourScaleM,
    max_abs_heading_error_rad: 0.01,
    max_linear_speed_mps: evalRes.requested_vs_actual.max_actual_speed_mps,
    final_pos_err_m: 0.01,
    final_yaw_err_rad: 0.005,
    delay_s: req.delay_s,
    velocity_lag_s: req.velocity_lag_s,
    lag_is_assumption: true,
    samples,
    wall_clearance: wallClearance,
    warnings,
  };
}

export class MockAutoClient implements AutoApiClient {
  private readonly project: T.ProjectResponse;
  constructor(seed?: T.ProjectResponse) {
    this.project = seed ? structuredClone(seed) : createMockProject();
  }
  getProject = async () => structuredClone(this.project);
  reload = async (): Promise<T.ReloadResponse> => ({
    ok: true,
    ...structuredClone(this.project),
  });
  evaluate = async (req: T.EvaluateRequest): Promise<T.EvaluateResponse> =>
    createMockPathEvaluation(
      req.spec,
      req.dynamics_override?.max_module_speed_mps,
      req.robot_footprint,
      {
        alliance: req.alliance,
        flip: req.flip,
        clearanceMarginM: req.clearance_margin_m,
        fieldKeepouts: this.project.field_keepouts ?? [],
        field: this.project.field,
      },
    );
  rollout = async (req: T.RolloutRequest): Promise<T.RolloutResponse> =>
    createMockRollout(req, this.project.field, this.project.field_keepouts ?? []);
  savePath = async (): Promise<T.PathSaveResponse> => ({
    ok: false,
    code: 'demo_readonly',
    error: 'Demo mode is read-only.',
  });
  deletePath = async (): Promise<T.PathDeleteResponse> => ({
    ok: false,
    code: 'demo_readonly',
    error: 'Demo mode is read-only.',
  });
  renamePath = async (): Promise<T.PathRenameResponse> => ({
    ok: false,
    code: 'demo_readonly',
    error: 'Demo mode is read-only.',
  });
  importChoreo = async (): Promise<T.ImportChoreoResponse> => ({
    ok: false,
    error: 'Unsupported in mock client.',
  });
  validateRoutine = async (
    req: T.RoutineValidateRequest,
  ): Promise<T.RoutineValidateResponse> => ({
    ok: true,
    errors: [],
    warnings: [],
    toml_snippet: formatRoutineTomlSnippet(
      req.name,
      req.steps,
      req.start_pose,
    ),
    unified_diff: '',
  });
  saveRoutine = async (): Promise<T.RoutineSaveResponse> => ({
    ok: false,
    code: 'demo_readonly',
    error: 'Demo mode is read-only.',
  });
  evaluateRoutine = async (
    req: T.RoutineEvaluateRequest,
  ): Promise<T.RoutineEvaluateResponse> => ({
    ok: true,
    name: req.name ?? 'routine',
    alliance: req.alliance ?? 'blue',
    flip: req.flip ?? 'rotate',
    total_duration_s: req.steps.length,
    step_timings: req.steps.map((text, idx) => ({
      step_index: idx,
      text,
      kind: text.split(/\s+/)[0] ?? 'wait',
      target: text.split(/\s+/)[1] ?? '',
      t_start_s: idx,
      t_end_s: idx + 1,
      duration_s: 1,
      estimated: false,
    })),
    segments: [],
    discontinuities: [],
    warnings: [],
  });
  getRobotManifest = async (
    target: string,
  ): Promise<T.RobotManifestResponse> => ({
    ok: true,
    target,
    config_sha256: '',
    config_status: 'unknown',
    fetched_at_ms: 0,
  });
}
