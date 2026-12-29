// Exact typed JSON API & `.path.json` v1 contract for `//studio/auto:auto_builder`.

import type {
  AllianceFlip,
  FieldDimensions,
  FrcFieldPreset,
} from '@shared/frc_fields';

export type {AllianceFlip, FieldDimensions, FrcFieldPreset};

export type Alliance = 'blue' | 'red';
export type ThemeMode = 'light' | 'dark';
export type PlaybackSpeed = 0.25 | 0.5 | 1;
export type GridSnapM = 0 | 0.1 | 0.25 | 0.5;

export type FieldBackgroundChoice =
  | {kind: 'frc'; year: number}
  | {kind: 'none'}
  | {kind: 'custom'; label: string; url: string; margin_m: number};
export type ToolMode =
  | 'select'
  | 'add_waypoint'
  | 'insert_waypoint'
  | 'add_obstacle'
  | 'add_event'
  | 'add_gate'
  | 'add_zone';
export type LeftRailTab = 'routine' | 'paths' | 'actions' | 'diff';
export type ActionKind = 'cpp' | 'python' | 'toml' | 'manifest';

export interface Pose2D {
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface NamedPose extends Pose2D {
  name: string;
}

export interface RobotModuleFootprint {
  name: string;
  x_m: number;
  y_m: number;
}

export interface RobotFootprint {
  length_m: number;
  width_m: number;
  modules: RobotModuleFootprint[];
}

export interface RobotFootprintOverride {
  length_m?: number;
  width_m?: number;
}

export interface AprilTagMarker {
  id: number;
  x_m: number;
  y_m: number;
  z_m: number;
  yaw_rad: number;
}

export interface FieldKeepoutBox {
  name: string;
  kind: 'box';
  x_m: number;
  y_m: number;
  length_m: number;
  width_m: number;
  yaw_rad: number;
}

export interface FieldKeepoutPolygon {
  name: string;
  kind: 'polygon';
  vertices: [number, number][];
}

export type FieldKeepout = FieldKeepoutBox | FieldKeepoutPolygon;

export interface DynamicsSummary {
  mass_kg: number;
  moment_of_inertia_kg_m2: number;
  traction_coefficient: number;
  cg_height_m: number;
  wheel_radius_m: number;
  drive_gear_ratio: number;
  stator_limit_a: number;
  supply_limit_a: number;
  nominal_voltage_v: number;
  internal_resistance_ohm: number;
  non_drive_current_a: number;
  motor_type?: string;
  max_wheel_rps?: number;
  max_module_speed_mps?: number;
  auto_max_linear_mps?: number;
  auto_max_angular_radps?: number;
}

export interface DynamicsOverride extends Partial<DynamicsSummary> {
  max_module_speed_mps?: number;
}

export interface WaypointProvenance {
  source: string;
  timestamp_iso: string;
  pose_std_m: number;
}

export interface SpatialWaypoint {
  x_m: number;
  y_m: number;
  heading_rad: number;
  corridor_m?: number;
  tangent_rad?: number;
  tangent_strength?: number;
  stop?: boolean;
  stop_dwell_s?: number;
  provenance?: WaypointProvenance;
}

export interface SpatialZone {
  name: string;
  s_start_m: number;
  s_end_m: number;
  max_speed_mps?: number;
  max_accel_mps2?: number;
  corridor_m?: number;
}

export interface SpatialObstacle {
  name: string;
  x_m: number;
  y_m: number;
  radius_m: number;
}

export interface SpatialEventMarker {
  name: string;
  s_m: number;
  action: string;
}

export interface SpatialGate {
  name: string;
  entry_x_m: number;
  entry_y_m: number;
  exit_x_m: number;
  exit_y_m: number;
  corridor_left_m: number;
  corridor_right_m: number;
  allowed_headings_rad: number[];
  heading_tolerance_rad?: number;
  max_linear_mps?: number;
  pre_entry_align_m?: number;
}

export interface SpatialPathSpec {
  version: 2;
  name: string;
  sample_spacing_m: number;
  default_corridor_m: number;
  default_max_speed_mps: number;
  default_max_accel_mps2: number;
  waypoints: SpatialWaypoint[];
  zones: SpatialZone[];
  obstacles: SpatialObstacle[];
  events: SpatialEventMarker[];
  gates?: SpatialGate[];
}

export interface ProjectPathEntry {
  name: string;
  file_path: string;
  sha256: string;
  canonical_json?: string;
  spec: SpatialPathSpec;
}

export interface RoutineSpec {
  name: string;
  steps: string[];
  start_pose?: Pose2D;
}

export interface ActionSummary {
  name: string;
  kind: ActionKind;
  subsystem: string;
  source: string;
  summary: string;
  default_timeout_s?: number;
  requirements?: string[];
  file_path?: string;
  line?: number;
}

export interface AutoDriveLimitsSummary {
  max_linear_mps: number;
  max_linear_accel_mps2: number;
  max_angular_radps: number;
  max_angular_accel_radps2: number;
  position_tolerance_m: number;
  yaw_tolerance_rad: number;
  period_s: number;
  delay_compensation_s: number;
  velocity_lag_compensation_s: number;
}

export interface ProjectResponse {
  mode: 'workspace' | 'demo';
  robot_dir: string;
  config_path: string;
  config_sha256: string;
  field: FieldDimensions;
  dynamics: DynamicsSummary;
  auto_drive_limits?: AutoDriveLimitsSummary;
  robot_footprint: RobotFootprint;
  subsystems: string[];
  apriltags: AprilTagMarker[];
  field_keepouts?: FieldKeepout[];
  load_warnings: string[];
  paths: ProjectPathEntry[];
  routines: RoutineSpec[];
  poses: NamedPose[];
  actions: ActionSummary[];
  autonomous_toml_path: string;
  autonomous_toml_text: string;
  autonomous_toml_sha256: string;
  autonomous_period_s?: number;
  // The routine the robot starts on; empty when autonomous.toml names none.
  default_routine?: string;
}

export interface ReloadSuccessResponse extends ProjectResponse {
  ok: true;
}

export interface ReloadErrorResponse {
  ok: false;
  error: string;
  code?: string;
}

export type ReloadResponse = ReloadSuccessResponse | ReloadErrorResponse;

export interface DiskConflictDetail {
  kind: 'path' | 'routine';
  path: string;
  error: string;
  expected_sha256: string;
  actual_sha256: string;
}

export interface EvaluateRequest {
  spec: SpatialPathSpec;
  alliance: Alliance;
  flip?: AllianceFlip;
  dynamics_override?: DynamicsOverride;
  robot_footprint?: RobotFootprintOverride;
  clearance_margin_m?: number;
}

export interface EvaluatedSample {
  s_m: number;
  t_s: number;
  x_m: number;
  y_m: number;
  heading_rad: number;
  curvature_radpm: number;
  speed_mps: number;
  speed_limit_mps: number;
  accel_mps2: number;
  omega_radps: number;
  wheel_grip: [number, number, number, number]; // [FL, FR, RL, RR]
  module_angles_rad?: [number, number, number, number]; // robot-frame CCW+ rad
  module_speeds_mps?: [number, number, number, number]; // wheel ground speed m/s
  voltage_v: number;
  routine_t_s?: number;
  corridor_left_m?: number;
  corridor_right_m?: number;
}

export interface GateTraversal {
  gate_index: number;
  name: string;
  s_enter_m: number;
  s_exit_m: number;
  forward: boolean;
  selected_heading_rad: number;
}

export interface WallClearanceLowSpan {
  start_index: number;
  end_index: number;
  min_clearance_m: number;
  collided: boolean;
  worst_sample_index: number;
  structure_name: string;
}

export interface AllianceWallCheck {
  min_clearance_m: number;
  collided: boolean;
  below_margin: boolean;
  structure_name: string;
}

export interface WallClearanceEvaluation {
  min_clearance_m: number;
  collided: boolean;
  below_margin: boolean;
  margin_m: number;
  structure_name: string;
  worst_sample_index: number;
  worst_pose: Pose2D;
  low_clearance_spans: WallClearanceLowSpan[];
  alliance_checks?: {
    blue: AllianceWallCheck;
    red: AllianceWallCheck;
  };
}

export interface EvaluatedMarker {
  name: string;
  s_m: number;
  t_s: number;
  x_m: number;
  y_m: number;
  action: string;
  routine_t_s?: number;
}

export interface EvaluatedObstacle {
  name: string;
  min_clearance_m: number;
  collided: boolean;
}

export interface EvaluationWarning {
  kind: string;
  s_m: number;
  message: string;
  step_index?: number;
  clearance_m?: number;
  structure_name?: string;
  alliance?: Alliance;
  opposite_alliance?: boolean;
}

export type EvalWarning = EvaluationWarning;

export interface RequestedVsActualSummary {
  max_requested_speed_mps: number;
  max_actual_speed_mps: number;
  max_wheel_grip: number;
  clamped_samples: number;
}

export interface EvaluateSuccessResponse {
  ok: true;
  duration_s: number;
  total_length_m: number;
  samples: EvaluatedSample[];
  markers: EvaluatedMarker[];
  obstacles: EvaluatedObstacle[];
  gate_traversals?: GateTraversal[];
  wall_clearance?: WallClearanceEvaluation;
  warnings: EvaluationWarning[];
  requested_vs_actual: RequestedVsActualSummary;
  peak_module_speed_mps?: number;
  hardware_max_module_speed_mps?: number;
  robot_footprint?: {length_m: number; width_m: number};
  solver_source: 'cpp';
}

export interface EvaluateErrorResponse {
  ok: false;
  error: string;
}

export type EvaluateResponse = EvaluateSuccessResponse | EvaluateErrorResponse;

export interface RolloutSettings {
  velocity_lag_s: number;
  delay_s: number;
  clearance_margin_m: number;
}

export interface RolloutRequest {
  spec: SpatialPathSpec;
  alliance: Alliance;
  flip?: AllianceFlip;
  dynamics_override?: DynamicsOverride;
  robot_footprint?: RobotFootprintOverride;
  clearance_margin_m: number;
  delay_s: number;
  velocity_lag_s: number;
  cmd_dt_s?: number;
  max_ticks?: number;
}

export interface RolloutSample {
  t_s: number;
  x_m: number;
  y_m: number;
  heading_rad: number;
  vx_mps: number;
  vy_mps: number;
  omega_radps: number;
  progress_s_m: number;
  contour_error_m: number;
  heading_error_rad: number;
  clearance_m?: number;
  collided?: boolean;
  below_margin?: boolean;
}

export interface RolloutSuccessResponse {
  ok: true;
  duration_s: number;
  finished: boolean;
  any_fallback: boolean;
  ticks: number;
  max_abs_contour_m: number;
  max_abs_heading_error_rad: number;
  max_linear_speed_mps: number;
  final_pos_err_m: number;
  final_yaw_err_rad: number;
  delay_s: number;
  velocity_lag_s: number;
  lag_is_assumption: boolean;
  samples: RolloutSample[];
  wall_clearance?: WallClearanceEvaluation;
  warnings: EvaluationWarning[];
}

export interface RolloutErrorResponse {
  ok: false;
  error: string;
}

export type RolloutResponse = RolloutSuccessResponse | RolloutErrorResponse;

export type PathErrorCode =
  | 'permission_denied'
  | 'invalid_path'
  | 'demo_readonly'
  | 'not_found'
  | 'conflict'
  | 'disk_conflict';

export interface PathSaveRequest {
  file_path: string;
  spec: SpatialPathSpec;
  force?: boolean;
}

export interface PathSaveSuccessResponse {
  ok: true;
  file_path: string;
  canonical_json: string;
  sha256: string;
  config_sha256?: string;
}

export interface PathSaveErrorResponse {
  ok: false;
  error: string;
  code?: PathErrorCode;
  path?: string;
  expected_sha256?: string;
  actual_sha256?: string;
}

export type PathSaveResponse = PathSaveSuccessResponse | PathSaveErrorResponse;

export interface PathDeleteRequest {
  file_path: string;
}

export interface PathDeleteSuccessResponse {
  ok: true;
  file_path: string;
  config_sha256?: string;
}

export interface PathDeleteErrorResponse {
  ok: false;
  error: string;
  code?: PathErrorCode;
}

export type PathDeleteResponse =
  | PathDeleteSuccessResponse
  | PathDeleteErrorResponse;

export interface PathRenameRequest {
  from_file_path: string;
  to_file_path: string;
  name?: string;
}

export interface PathRenameSuccessResponse {
  ok: true;
  from_file_path: string;
  to_file_path: string;
  name: string;
  canonical_json: string;
  sha256: string;
  config_sha256?: string;
}

export interface PathRenameErrorResponse {
  ok: false;
  error: string;
  code?: PathErrorCode;
}

export type PathRenameResponse =
  | PathRenameSuccessResponse
  | PathRenameErrorResponse;

export interface ImportChoreoRequest {
  choreo_json: string | Record<string, unknown>;
  name?: string;
  max_waypoint_spacing_m?: number;
  corridor_m?: number;
}

export interface ImportChoreoSuccessResponse {
  ok: true;
  spec: SpatialPathSpec;
  canonical_json: string;
  sha256: string;
  source_duration_s: number;
  split_count: number;
  event_count: number;
}

export interface ImportChoreoErrorResponse {
  ok: false;
  error: string;
}

export type ImportChoreoResponse =
  | ImportChoreoSuccessResponse
  | ImportChoreoErrorResponse;

export interface RoutineValidateRequest {
  name: string;
  steps: string[];
  start_pose?: Pose2D;
  allow_unregistered_actions?: boolean;
}

export interface RoutineStepError {
  step_index: number;
  message: string;
  kind?: string;
  subsystem?: string;
  actions?: string[];
}

export interface RoutineValidationWarning {
  step_index: number;
  kind: string;
  message: string;
}

export interface RoutineValidateResponse {
  ok: boolean;
  errors: RoutineStepError[];
  warnings: RoutineValidationWarning[];
  toml_snippet: string;
  unified_diff: string;
  error?: string;
}

export type RoutineSaveErrorCode =
  | 'demo_readonly'
  | 'invalid_routine'
  | 'invalid_step'
  | 'invalid_start_pose'
  | 'invalid_path'
  | 'not_found'
  | 'conflict'
  | 'disk_conflict'
  | 'permission_denied'
  | 'toml_parse_error';

export interface RoutineSaveRequest {
  name: string;
  steps?: string[];
  start_pose?: Pose2D;
  op?: 'upsert' | 'delete';
  rename_from?: string;
  force?: boolean;
}

export interface RoutineSaveSuccessResponse {
  ok: true;
  routines: RoutineSpec[];
  autonomous_toml_text: string;
  autonomous_toml_sha256: string;
  config_sha256: string;
}

export interface RoutineSaveErrorResponse {
  ok: false;
  error: string;
  code?: RoutineSaveErrorCode;
  errors?: RoutineStepError[];
  path?: string;
  expected_sha256?: string;
  actual_sha256?: string;
}

export type RoutineSaveResponse =
  | RoutineSaveSuccessResponse
  | RoutineSaveErrorResponse;

export interface RoutineEvaluateRequest {
  name?: string;
  steps: string[];
  start_pose?: Pose2D;
  alliance?: Alliance;
  flip?: AllianceFlip;
  dynamics_override?: DynamicsOverride;
  robot_footprint?: RobotFootprintOverride;
  path_overrides?: Record<string, SpatialPathSpec>;
  // Time each `mpcc` drive by running the controller instead of by the plan.
  predict_drives?: {delay_s: number; velocity_lag_s: number};
}

export interface RoutineStepBranchTiming {
  kind: string;
  target: string;
  t_start_s: number;
  t_end_s: number;
  duration_s: number;
  estimated: boolean;
  predicted?: boolean;
}

export interface RoutineStepTiming {
  step_index: number;
  text: string;
  kind: string;
  target: string;
  t_start_s: number;
  t_end_s: number;
  duration_s: number;
  estimated: boolean;
  predicted?: boolean;
  branches?: RoutineStepBranchTiming[];
}

export interface RoutineSegment {
  step_index: number;
  kind: string;
  target: string;
  t_start_s: number;
  t_end_s: number;
  duration_s: number;
  total_length_m: number;
  samples: EvaluatedSample[];
  markers: EvaluatedMarker[];
}

export interface RoutineDiscontinuity {
  step_index: number;
  path_name: string;
  gap_m: number;
  from_pose: Pose2D;
  to_pose: Pose2D;
  message: string;
}

export interface RoutineEvalWarning {
  step_index?: number;
  kind: string;
  s_m?: number;
  message: string;
}

export interface RoutineEvaluateSuccessResponse {
  ok: true;
  name: string;
  alliance: Alliance;
  flip: AllianceFlip;
  total_duration_s: number;
  step_timings: RoutineStepTiming[];
  segments: RoutineSegment[];
  discontinuities: RoutineDiscontinuity[];
  warnings: RoutineEvalWarning[];
}

export interface RoutineEvaluateErrorResponse {
  ok: false;
  error: string;
  step_index?: number;
}

export type RoutineEvaluateResponse =
  | RoutineEvaluateSuccessResponse
  | RoutineEvaluateErrorResponse;

export type RobotConfigStatus = 'matches' | 'differs' | 'unknown';

export interface RobotManifestSuccessResponse {
  ok: true;
  target: string;
  config_sha256: string;
  config_status: RobotConfigStatus;
  reason?: string;
  declared_subsystems?: string[];
  fetched_at_ms: number;
}

export interface RobotManifestErrorResponse {
  ok: false;
  error: string;
}

export type RobotManifestResponse =
  | RobotManifestSuccessResponse
  | RobotManifestErrorResponse;

export type Selection =
  | {kind: 'waypoint'; index: number}
  | {kind: 'zone'; index: number}
  | {kind: 'gate'; index: number}
  | {kind: 'obstacle'; index: number}
  | {kind: 'event'; index: number}
  | {kind: 'step'; index: number}
  | null;

export interface LivePoseSample {
  x_m: number;
  y_m: number;
  yaw_rad: number;
  valid: boolean;
  pose_std_m: number;
  received_at_ms: number;
  source: string;
}

export type TelemetryLinkStatus =
  | 'offline'
  | 'connecting'
  | 'connected'
  | 'stale'
  | 'error';

export interface TelemetryConnectionState {
  status: TelemetryLinkStatus;
  target: string;
  age_ms: number | null;
  latest_pose: LivePoseSample | null;
  error: string | null;
  mode: 'live' | 'replay';
}
