// Shared REST types and Disabled-Gate classification for opt-in disabled-only
// Studio writes (/api/capabilities, /api/auto, /api/tuning) (REQ-SAFE-35,
// REQ-SAFE-49). Pure TypeScript with zero DOM or React imports so both /drive
// and Studio panels consume the exact same contract.

export interface DisabledGate {
  allowed: boolean;
  reason: string;
  ds_connected: boolean;
  ds_enabled: boolean;
  hw_enabled: boolean;
  hw_fresh: boolean;
  ds_fresh: boolean;
}

// Capability wire value advertised by `/api/capabilities` for optional 3D GLB
// models: either a same-origin relative path (`"/field.glb"`), boolean `true`
// (resolving to the endpoint's default relative path), `false`, or `null`.
export type GlbCapabilityValue = boolean|string|null;

export const DEFAULT_BRIDGE_FIELD_GLB_PATH = '/field.glb';
export const DEFAULT_BRIDGE_ROBOT_GLB_PATH = '/robot.glb';

export interface CapabilitiesResponse {
  writes_enabled: boolean;
  auto_selector_available: boolean;
  tuning_available: boolean;
  save_toml_supported: boolean;
  disabled_gate: DisabledGate;
  simulation?: boolean;
  sim_ds_enabled?: boolean;
  field_glb?: GlbCapabilityValue;
  robot_glb?: GlbCapabilityValue;
}

export interface StartPose {
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface AutoRoutineInfo {
  index: number;
  name: string;
  start_pose: StartPose|null;
}

export interface AutoStateResponse {
  writes_enabled: boolean;
  disabled_gate: DisabledGate;
  routines: AutoRoutineInfo[];
  default_index: number;
  active_index: number;
  active_fresh: boolean;
  requested_index: number|null;
  last_request_id: number;
  phase: string;
}

export interface AutoSelectSuccess {
  ok: true;
  requested_index: number;
  request_id: number;
  seed_pose: boolean;
  disabled_gate: DisabledGate;
}

export interface WriteErrorResponse {
  ok: false;
  error: string;
  disabled_gate?: DisabledGate;
}

export type GravityType = 'elevator_static'|'arm_cosine';

export interface MotorGains {
  p: number;
  i: number;
  d: number;
  s: number;
  v: number;
  a: number;
  g: number;
  gravity_type: GravityType;
}

export interface MotorTuningSnapshot {
  slots: [MotorGains, MotorGains, MotorGains];
  cruise_velocity_rps: number;
  acceleration_rps2: number;
  jerk_rps3: number;
  motion_magic_expo_kv: number;
  motion_magic_expo_ka: number;
}

export type MotorTuningStatus =
    'NONE'|'PENDING'|'OK'|'REFUSED_ENABLED'|'REFUSED_IDENTITY'|
    'UNKNOWN_MOTOR'|'INVALID_VALUE'|'BACKEND_FAILED'|'BUSY_CONFIGURING';

export interface MotorTuningEntry {
  id: number;
  name: string;
  motor_name: string;
  subsystem: string;
  controller: 'TalonFX'|'TalonFXS';
  is_follower: boolean;
  max_velocity_rps: number;
  saved: MotorTuningSnapshot;
  requested: MotorTuningSnapshot|null;
  actual: MotorTuningSnapshot|null;
  last_status: MotorTuningStatus;
  last_request_id: number;
  dirty: boolean;
}

export interface ParamTuningEntry {
  subsystem: string;
  key: string;
  key_id: string;
  saved_value: number;
  requested_value: number|null;
  dirty: boolean;
  live_tunable: boolean;
}

export interface TuningResponse {
  writes_enabled: boolean;
  save_toml_supported: boolean;
  config_path: string;
  config_sha256: string;
  disabled_gate: DisabledGate;
  motors: MotorTuningEntry[];
  params: ParamTuningEntry[];
}

export interface TuningApplySuccess {
  ok: true;
  request_id: number;
  disabled_gate: DisabledGate;
}

export interface TuningPatchSuccess {
  ok: true;
  target_file: string;
  toml_patch: string;
}

export interface TuningSaveSuccess {
  ok: true;
  path: string;
  sha256: string;
  toml_patch: string;
}

export type GateKind = 'ready'|'enabled'|'stale'|'offline'|'readonly'|'locked';
export type GateTone = 'good'|'bad'|'warn'|'neutral';

export interface GatePresentation {
  kind: GateKind;
  label: string;
  detail: string;
  tone: GateTone;
  canWrite: boolean;
}

// Maps authoritative bridge DisabledGate + link status to one unambiguous
// operational trust state shared by /drive and the Studio Tuning panel.
export function classifyDisabledGate(
    gate: DisabledGate|null,
    options: {writesEnabled: boolean; offline?: boolean}): GatePresentation {
  if (options.offline) {
    return {
      kind: 'offline',
      label: 'OFFLINE',
      detail: 'Bridge HTTP API unreachable',
      tone: 'bad',
      canWrite: false
    };
  }
  if (!options.writesEnabled) {
    return {
      kind: 'readonly',
      label: 'READ-ONLY',
      detail: 'Disabled writes are off in robot.toml',
      tone: 'neutral',
      canWrite: false
    };
  }
  if (!gate) {
    return {
      kind: 'stale',
      label: 'STALE',
      detail: 'Waiting for hardware and Driver Station state',
      tone: 'warn',
      canWrite: false
    };
  }
  if (gate.allowed) {
    return {
      kind: 'ready',
      label: 'READY — DISABLED',
      detail: gate.reason || 'Robot disabled; writes permitted',
      tone: 'good',
      canWrite: true
    };
  }
  if (gate.ds_enabled || gate.hw_enabled) {
    return {
      kind: 'enabled',
      label: 'LOCKED — ENABLED',
      detail: gate.reason || 'Disable the robot to apply changes',
      tone: 'bad',
      canWrite: false
    };
  }
  if (!gate.hw_fresh || !gate.ds_fresh) {
    return {
      kind: 'stale',
      label: 'STALE',
      detail: gate.reason || 'Hardware or Driver Station state is stale',
      tone: 'warn',
      canWrite: false
    };
  }
  return {
    kind: 'locked',
    label: gate.ds_connected ? 'LOCKED' : 'LOCKED — NO DS',
    detail: gate.reason || 'Disabled gate blocked writes',
    tone: 'warn',
    canWrite: false
  };
}

export interface AutoRunState {
  active_fresh: boolean;
  phase: string;
}

// The robot takes a routine selection or pose seed only while its autonomous
// phase is IDLE. After a run is disabled partway it keeps that run latched (so a
// brief disable can resume) and drops selections without an answer.
export function autoRunHoldsSelection(run: AutoRunState|null|undefined): boolean {
  return Boolean(run?.active_fresh) && run?.phase !== 'IDLE' && run?.phase !== 'UNKNOWN';
}

export function classifyAutoGate(
    gate: DisabledGate|null,
    options: {writesEnabled: boolean; offline?: boolean; run: AutoRunState|null}):
    GatePresentation {
  const base = classifyDisabledGate(gate, options);
  if (!base.canWrite || !autoRunHoldsSelection(options.run)) return base;
  return {
    kind: 'locked',
    label: 'LOCKED — LAST RUN',
    detail: `Last run still held (${options.run?.phase}) until IDLE`,
    tone: 'warn',
    canWrite: false
  };
}

export function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === 'object' && v !== null && !Array.isArray(v);
}

// Returns true for same-origin relative paths like `/field.glb` or `/robot.glb`,
// rejecting protocol-relative (`//...`) and absolute URLs (zero CDN).
export function isSafeRelativeBridgePath(value: unknown): value is string {
  return typeof value === 'string' && value.startsWith('/') &&
      !value.startsWith('//');
}

// Parses a GLB capability field (`field_glb` or `robot_glb`) from a raw
// `/api/capabilities` payload. Accepts either boolean `true` (resolving to
// `defaultPath`) or a safe same-origin relative path (`"/..."`), rejecting
// external/protocol-relative URLs (zero CDN) and returning null otherwise.
export function parseGlbCapabilityPath(
    raw: unknown, key: string, defaultPath: string): string|null {
  if (!isRecord(raw)) return null;
  const value = raw[key];
  if (value === true) return defaultPath;
  if (isSafeRelativeBridgePath(value)) return value;
  return null;
}

export function parseDisabledGate(raw: unknown): DisabledGate|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.allowed !== 'boolean' || typeof raw.reason !== 'string' ||
      typeof raw.ds_connected !== 'boolean' || typeof raw.ds_enabled !== 'boolean' ||
      typeof raw.hw_enabled !== 'boolean' || typeof raw.hw_fresh !== 'boolean' ||
      typeof raw.ds_fresh !== 'boolean') {
    return null;
  }
  return {
    allowed: raw.allowed,
    reason: raw.reason,
    ds_connected: raw.ds_connected,
    ds_enabled: raw.ds_enabled,
    hw_enabled: raw.hw_enabled,
    hw_fresh: raw.hw_fresh,
    ds_fresh: raw.ds_fresh
  };
}

// Extracts the bridge error string and optional updated DisabledGate from any
// non-2xx write response JSON body.
export function parseWriteErrorPayload(
    body: unknown): {error: string; gate: DisabledGate|null} {
  if (!isRecord(body)) return {error: '', gate: null};
  const error = typeof body.error === 'string' ? body.error : '';
  const gate = body.disabled_gate !== undefined ?
      parseDisabledGate(body.disabled_gate) : null;
  return {error, gate};
}
