// Exact typed JSON API & `.path.json` v1 contract for `//studio/auto:auto_builder`
// and the offline `DemoAutoClient` fallback.

export type Alliance = 'blue' | 'red';
export type ThemeMode = 'light' | 'dark';
export type ToolMode = 'select' | 'add_waypoint' | 'add_obstacle' | 'add_event';
export type LeftRailTab = 'routine' | 'paths' | 'diff';

export interface FieldDimensions {
  length_m: number;
  width_m: number;
}

export interface Pose2D {
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface NamedPose extends Pose2D {
  name: string;
}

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

export interface SpatialPathSpec {
  version: 1;
  name: string;
  sample_spacing_m: number;
  default_corridor_m: number;
  default_max_speed_mps: number;
  default_max_accel_mps2: number;
  waypoints: SpatialWaypoint[];
  zones: SpatialZone[];
  obstacles: SpatialObstacle[];
  events: SpatialEventMarker[];
}

export interface ProjectPathEntry {
  name: string;
  file_path: string;
  sha256: string;
  spec: SpatialPathSpec;
}

export interface RoutineSpec {
  name: string;
  steps: string[];
  start_pose?: Pose2D;
}

export interface ActionSummary {
  name: string;
  subsystem: string;
  source: string;
  summary: string;
}

export interface ProjectResponse {
  mode: 'workspace' | 'demo';
  robot_dir: string;
  config_path: string;
  config_sha256: string;
  field: FieldDimensions;
  dynamics: DynamicsSummary;
  paths: ProjectPathEntry[];
  routines: RoutineSpec[];
  poses: NamedPose[];
  actions: ActionSummary[];
  autonomous_toml_path: string;
  autonomous_toml_text: string;
  autonomous_toml_sha256: string;
}

export interface EvaluateRequest {
  spec: SpatialPathSpec;
  alliance: Alliance;
  dynamics_override?: Partial<DynamicsSummary>;
}

export interface EvaluatedSample {
  s_m: number;
  x_m: number;
  y_m: number;
  heading_rad: number;
  curvature_radpm: number;
  speed_mps: number;
  speed_limit_mps: number;
  wheel_grip: [number, number, number, number]; // [FL, FR, RL, RR]
  voltage_v: number;
}

export interface EvaluatedMarker {
  name: string;
  s_m: number;
  x_m: number;
  y_m: number;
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
}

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
  warnings: EvaluationWarning[];
  requested_vs_actual: RequestedVsActualSummary;
  solver_source: 'cpp' | 'demo_preview';
}

export interface EvaluateErrorResponse {
  ok: false;
  error: string;
}

export type EvaluateResponse = EvaluateSuccessResponse | EvaluateErrorResponse;

export interface PathSaveRequest {
  file_path: string;
  spec: SpatialPathSpec;
}

export interface PathSaveSuccessResponse {
  ok: true;
  file_path: string;
  canonical_json: string;
  sha256: string;
  config_sha256?: string;
}

export type PathSaveErrorCode =
  | 'permission_denied'
  | 'invalid_path'
  | 'demo_readonly';

export interface PathSaveErrorResponse {
  ok: false;
  error: string;
  code?: PathSaveErrorCode;
}

export type PathSaveResponse = PathSaveSuccessResponse | PathSaveErrorResponse;

export interface RoutineValidateRequest {
  name: string;
  steps: string[];
  start_pose?: Pose2D;
}

export interface RoutineStepError {
  step_index: number;
  message: string;
}

export interface RoutineValidateResponse {
  ok: boolean;
  errors: RoutineStepError[];
  toml_snippet: string;
  unified_diff: string;
}

export type RobotConfigStatus = 'matches' | 'differs' | 'unknown';

export interface RobotManifestSuccessResponse {
  ok: true;
  target: string;
  config_sha256: string;
  config_status: RobotConfigStatus;
  reason?: string;
  autonomous_sha256?: string;
  path_hashes?: Record<string, string>;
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

export type TelemetryLinkStatus = 'offline' | 'connecting' | 'connected' | 'stale' | 'error';

export interface TelemetryConnectionState {
  status: TelemetryLinkStatus;
  target: string;
  age_ms: number | null;
  latest_pose: LivePoseSample | null;
  error: string | null;
  mode: 'live' | 'replay';
}
