// Compact shared mock `AutoApiClient` and static fixtures for `studio/auto`
// UI/safety/Python-action unit & SSR tests (zero client-side physics solver).

import type {AutoApiClient} from '../web/src/api_client';
import {
  DEFAULT_ROBOT_FOOTPRINT,
  orientedBoxCircleClearanceM,
  resolveEffectiveRobotFootprint,
  sampleAtArcLength,
} from '../web/src/field_math';
import {
  DEFAULT_AUTONOMOUS_PERIOD_S,
  estimateElectricalMaxModuleSpeedMps,
} from '../web/src/path_helpers';
import {canonicalizePathSpec, sha256Hex} from '../web/src/path_schema';
import {formatRoutineTomlSnippet} from '../web/src/routine_grammar';
import type * as T from '../web/src/types';

export const MOCK_FIELD: T.FieldDimensions = {length_m: 16.5, width_m: 8.2};

const BASE_DYNAMICS: T.DynamicsSummary = {
  mass_kg: 58.5, moment_of_inertia_kg_m2: 6.2, traction_coefficient: 1.05,
  cg_height_m: 0.28, wheel_radius_m: 0.0508, drive_gear_ratio: 6.12,
  stator_limit_a: 80, supply_limit_a: 60, nominal_voltage_v: 12.2,
  internal_resistance_ohm: 0.022, non_drive_current_a: 18,
  motor_type: 'kraken_x60', max_wheel_rps: 0,
};

export const MOCK_DYNAMICS: T.DynamicsSummary = {
  ...BASE_DYNAMICS,
  max_module_speed_mps: Number(estimateElectricalMaxModuleSpeedMps(BASE_DYNAMICS).toFixed(3)),
};

const CYCLE_PATH: T.SpatialPathSpec = {
  version: 1, name: 'center_cycle', sample_spacing_m: 0.1,
  default_corridor_m: 0.42, default_max_speed_mps: 3.2, default_max_accel_mps2: 3.0,
  waypoints: [
    {x_m: 1.8, y_m: 4.1, heading_rad: 0, stop: true, stop_dwell_s: 0.35},
    {x_m: 6.0, y_m: 5.5, heading_rad: 0.15},
    {x_m: 8.6, y_m: 4.1, heading_rad: Math.PI, stop: true, stop_dwell_s: 0.4},
  ],
  zones: [{name: 'pickup_approach', s_start_m: 2.0, s_end_m: 5.0, max_speed_mps: 2.2}],
  obstacles: [{name: 'center_pillar', x_m: 6.1, y_m: 4.1, radius_m: 0.48}],
  events: [
    {name: 'intake_deploy', s_m: 1.5, action: 'intake_on'},
    {name: 'arm_stage', s_m: 4.0, action: 'arm_ready'},
    {name: 'score_release', s_m: 6.5, action: 'launch_piece'},
  ],
};

const SPRINT_PATH: T.SpatialPathSpec = {
  version: 1, name: 'side_sprint', sample_spacing_m: 0.1,
  default_corridor_m: 0.4, default_max_speed_mps: 4.5, default_max_accel_mps2: 5.0,
  waypoints: [
    {x_m: 1.7, y_m: 6.6, heading_rad: 0, stop: true},
    {x_m: 5.8, y_m: 6.8, heading_rad: 0, stop: true},
  ],
  zones: [], obstacles: [],
  events: [{name: 'launch_now', s_m: 3.0, action: 'launch_piece'}],
};

const MOCK_TOML = `[subsystem]
name = "autonomous"
default_routine = "center_two_cycle"
routines = ["center_two_cycle", "side_fast_lane"]

[subsystem.routine.center_two_cycle]
steps = ["start intake_on", "mpcc center_cycle", "do launch_piece", "stop intake_on"]
`;

export function createMockProject(): T.ProjectResponse {
  const pathEntry = (spec: T.SpatialPathSpec): T.ProjectPathEntry => {
    const json = canonicalizePathSpec(spec);
    return {
      name: spec.name, file_path: `trajectories/${spec.name}.path.json`,
      sha256: sha256Hex(json), canonical_json: json, spec: structuredClone(spec),
    };
  };
  return {
    mode: 'demo', robot_dir: 'demo://mock', config_path: 'demo://robot.toml',
    config_sha256: '', field: {...MOCK_FIELD}, dynamics: {...MOCK_DYNAMICS},
    robot_footprint: structuredClone(DEFAULT_ROBOT_FOOTPRINT),
    subsystems: ['arm', 'autonomous', 'drivetrain', 'intake', 'launcher'],
    apriltags: [], load_warnings: [],
    paths: [pathEntry(CYCLE_PATH), pathEntry(SPRINT_PATH)],
    routines: [
      {
        name: 'center_two_cycle', start_pose: {x_m: 1.8, y_m: 4.1, yaw_rad: 0},
        steps: ['start intake_on', 'mpcc center_cycle', 'do launch_piece', 'stop intake_on'],
      },
      {
        name: 'side_fast_lane', start_pose: {x_m: 1.7, y_m: 6.6, yaw_rad: 0},
        steps: ['mpcc side_sprint', 'wait 0.25', 'do launch_piece'],
      },
    ],
    poses: [
      {name: 'start_center', x_m: 1.8, y_m: 4.1, yaw_rad: 0},
      {name: 'start_north', x_m: 1.7, y_m: 6.6, yaw_rad: 0},
    ],
    actions: [
      {name: 'intake_on', kind: 'toml', subsystem: 'intake', source: 'auto', summary: 'Run intake', requirements: ['intake']},
      {name: 'intake_off', kind: 'toml', subsystem: 'intake', source: 'auto', summary: 'Stop intake', requirements: ['intake']},
      {name: 'arm_ready', kind: 'toml', subsystem: 'arm', source: 'auto', summary: 'Stage arm', default_timeout_s: 0.6, requirements: ['arm']},
      {name: 'launch_piece', kind: 'cpp', subsystem: 'launcher', source: 'auto', summary: 'Launch piece', default_timeout_s: 1.2, requirements: ['launcher']},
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
): T.EvaluateSuccessResponse {
  const footprint = resolveEffectiveRobotFootprint(
    DEFAULT_ROBOT_FOOTPRINT,
    footprintOverride,
  );
  const speed = Math.min(spec.default_max_speed_mps, hardwareCapMps);
  const samples: T.EvaluatedSample[] = [];
  const mk = (s_m: number, t_s: number, x_m: number, y_m: number, heading_rad: number, v: number): T.EvaluatedSample => ({
    s_m, t_s, x_m, y_m, heading_rad, curvature_radpm: 0, speed_mps: v,
    speed_limit_mps: spec.default_max_speed_mps, accel_mps2: 0, omega_radps: 0,
    wheel_grip: [0.4, 0.4, 0.4, 0.4], module_angles_rad: [0, 0, 0, 0],
    module_speeds_mps: [v, v, v, v], voltage_v: 11.8,
  });
  let s = 0;
  let t = 0;
  spec.waypoints.forEach((wp, i) => {
    if (i > 0) {
      const prev = spec.waypoints[i - 1];
      const seg = Math.hypot(wp.x_m - prev.x_m, wp.y_m - prev.y_m);
      const dt = seg / Math.max(0.5, speed);
      samples.push(mk(s + seg * 0.5, t + dt * 0.5, (prev.x_m + wp.x_m) * 0.5, (prev.y_m + wp.y_m) * 0.5, wp.heading_rad, speed));
      s += seg;
      t += dt;
    }
    const v = i === 0 || i === spec.waypoints.length - 1 ? 0 : speed;
    samples.push(mk(s, t, wp.x_m, wp.y_m, wp.heading_rad, v));
  });
  const markers = [...spec.events]
    .sort((a, b) => a.s_m - b.s_m)
    .map(ev => {
      const sp = sampleAtArcLength(samples, Math.min(s, Math.max(0, ev.s_m))) ?? samples[0];
      return {name: ev.name, s_m: ev.s_m, t_s: sp.t_s, x_m: sp.x_m, y_m: sp.y_m, action: ev.action};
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
  return {
    ok: true, duration_s: t, total_length_m: s, samples, markers,
    obstacles,
    warnings: [],
    requested_vs_actual: {max_requested_speed_mps: spec.default_max_speed_mps, max_actual_speed_mps: speed, max_wheel_grip: 0.4, clamped_samples: 0},
    peak_module_speed_mps: speed, hardware_max_module_speed_mps: hardwareCapMps,
    robot_footprint: {length_m: footprint.length_m, width_m: footprint.width_m},
    solver_source: 'cpp',
  };
}

export class MockAutoClient implements AutoApiClient {
  private readonly project: T.ProjectResponse;
  constructor(seed?: T.ProjectResponse) {
    this.project = seed ? structuredClone(seed) : createMockProject();
  }
  getProject = async () => structuredClone(this.project);
  reload = async (): Promise<T.ReloadResponse> => ({ok: true, ...structuredClone(this.project)});
  evaluate = async (req: T.EvaluateRequest): Promise<T.EvaluateResponse> =>
    createMockPathEvaluation(
      req.spec,
      req.dynamics_override?.max_module_speed_mps,
      req.robot_footprint,
    );
  savePath = async (): Promise<T.PathSaveResponse> => ({ok: false, code: 'demo_readonly', error: 'Demo mode is read-only.'});
  deletePath = async (): Promise<T.PathDeleteResponse> => ({ok: false, code: 'demo_readonly', error: 'Demo mode is read-only.'});
  renamePath = async (): Promise<T.PathRenameResponse> => ({ok: false, code: 'demo_readonly', error: 'Demo mode is read-only.'});
  importChoreo = async (): Promise<T.ImportChoreoResponse> => ({ok: false, error: 'Unsupported in mock client.'});
  validateRoutine = async (req: T.RoutineValidateRequest): Promise<T.RoutineValidateResponse> => ({
    ok: true, errors: [], warnings: [],
    toml_snippet: formatRoutineTomlSnippet(req.name, req.steps, req.start_pose), unified_diff: '',
  });
  saveRoutine = async (): Promise<T.RoutineSaveResponse> => ({ok: false, code: 'demo_readonly', error: 'Demo mode is read-only.'});
  evaluateRoutine = async (req: T.RoutineEvaluateRequest): Promise<T.RoutineEvaluateResponse> => ({
    ok: true, name: req.name ?? 'routine', alliance: req.alliance ?? 'blue', flip: req.flip ?? 'rotate',
    total_duration_s: req.steps.length,
    step_timings: req.steps.map((text, idx) => ({
      step_index: idx, text, kind: text.split(/\s+/)[0] ?? 'wait',
      target: text.split(/\s+/)[1] ?? '', t_start_s: idx, t_end_s: idx + 1, duration_s: 1, estimated: false,
    })),
    segments: [], discontinuities: [], warnings: [],
  });
  getRobotManifest = async (target: string): Promise<T.RobotManifestResponse> => ({
    ok: true, target, config_sha256: '', config_status: 'unknown', fetched_at_ms: 0,
  });
}
