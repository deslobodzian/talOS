// Pure state, validation, Requested-vs-Actual reconciliation, Saved-vs-Unsaved
// tracking, and HTTP error classification for the Studio Tuning panel
// (REQ-SAFE-35, REQ-SAFE-49). Zero React or DOM imports.

import {
  type DisabledGate,
  type GravityType,
  isRecord,
  type MotorGains,
  type MotorTuningEntry,
  type MotorTuningSnapshot,
  type MotorTuningStatus,
  type ParamTuningEntry,
  parseDisabledGate,
  type TuningResponse,
} from '../../data/disabled_writes';

export type MotorSlotIndex = 0|1|2;
export type MotorGainFieldKey = 'p'|'i'|'d'|'s'|'v'|'a'|'g';
export type MotionMagicFieldKey =
    'cruise_velocity_rps'|'acceleration_rps2'|'jerk_rps3'|
    'motion_magic_expo_kv'|'motion_magic_expo_ka';
export type MotorFieldKey = MotorGainFieldKey|MotionMagicFieldKey;

export interface FieldSpec<K extends string = string> {
  key: K;
  label: string;
  unit: string;
  nonNegative: boolean;
  positive?: boolean;
  maxVelocityBounded?: boolean;
}

export const MOTOR_GAIN_FIELDS: readonly FieldSpec<MotorGainFieldKey>[] = [
  {key: 'p', label: 'kP', unit: '', nonNegative: true},
  {key: 'i', label: 'kI', unit: '', nonNegative: true},
  {key: 'd', label: 'kD', unit: '', nonNegative: true},
  // kS and kG may be negative (matches talOS/hardware/config.cc and tuning.cc).
  {key: 's', label: 'kS', unit: 'V / A', nonNegative: false},
  {key: 'v', label: 'kV', unit: 'V·s/rot', nonNegative: true},
  {key: 'a', label: 'kA', unit: 'V·s²/rot', nonNegative: true},
  {key: 'g', label: 'kG', unit: 'V / A', nonNegative: false}
];

export const MOTION_MAGIC_FIELDS: readonly FieldSpec<MotionMagicFieldKey>[] = [
  {
    key: 'cruise_velocity_rps',
    label: 'Cruise velocity',
    unit: 'rps',
    nonNegative: true,
    positive: true,
    maxVelocityBounded: true
  },
  {key: 'acceleration_rps2', label: 'Acceleration', unit: 'rps²', nonNegative: true, positive: true},
  {key: 'jerk_rps3', label: 'Jerk', unit: 'rps³', nonNegative: true},
  {key: 'motion_magic_expo_kv', label: 'Expo kV', unit: 'V·s/rot', nonNegative: true, positive: true},
  {key: 'motion_magic_expo_ka', label: 'Expo kA', unit: 'V·s²/rot', nonNegative: true, positive: true}
];

export const GRAVITY_TYPE_LABELS: Readonly<Record<GravityType, string>> = {
  elevator_static: 'Elevator static',
  arm_cosine: 'Arm cosine'
};

export const TUNING_POLL_INTERVAL_MS = 1000;

const FLOAT_COMPARE_EPS = 1e-9;

const VALID_STATUSES = new Set<MotorTuningStatus>([
  'NONE', 'PENDING', 'OK', 'REFUSED_ENABLED', 'REFUSED_IDENTITY',
  'UNKNOWN_MOTOR', 'INVALID_VALUE', 'BACKEND_FAILED', 'BUSY_CONFIGURING'
]);

const STATUS_DESCRIPTIONS: Readonly<Record<MotorTuningStatus, string>> = {
  NONE: 'No tuning command sent since startup',
  PENDING: 'Command sent; awaiting RoboRIO hardware readback',
  OK: 'Applied and confirmed by RoboRIO hardware',
  REFUSED_ENABLED: 'Refused by RoboRIO: robot is enabled',
  REFUSED_IDENTITY: 'Refused by RoboRIO: config or boot identity mismatch',
  UNKNOWN_MOTOR: 'Refused by RoboRIO: motor ID not found',
  INVALID_VALUE: 'Refused by RoboRIO: value out of bounds',
  BACKEND_FAILED: 'Refused by RoboRIO: motor controller rejected config',
  BUSY_CONFIGURING: 'Refused by RoboRIO: gateway is configuring hardware'
};

export interface MotorSlotDraft {
  p: string;
  i: string;
  d: string;
  s: string;
  v: string;
  a: string;
  g: string;
  gravity_type: GravityType;
  cruise_velocity_rps: string;
  acceleration_rps2: string;
  jerk_rps3: string;
  motion_magic_expo_kv: string;
  motion_magic_expo_ka: string;
}

export type MotorDraftValidation =
    {
      ok: true;
      gains: MotorGains;
      cruise_velocity_rps: number;
      acceleration_rps2: number;
      jerk_rps3: number;
      motion_magic_expo_kv: number;
      motion_magic_expo_ka: number;
    }|
    {
      ok: false;
      fieldErrors: Partial<Record<MotorFieldKey|'gravity_type', string>>;
      summary: string;
    };

export type ParamDraftValidation =
    {ok: true; value: number}|
    {ok: false; error: string};

export interface MotorReconciliation {
  kind: 'ok'|'pending'|'mismatch'|'refused'|'no_readback';
  label: string;
  tone: 'good'|'warn'|'bad'|'neutral';
  detail: string;
  mismatchedFields: Set<MotorFieldKey|'gravity_type'>;
}

export type TuningErrorKind =
    'read_only'|'gate_locked'|'disk_conflict'|'validation'|
    'forbidden'|'unsupported'|'network'|'http';

export interface TuningErrorBanner {
  kind: TuningErrorKind;
  message: string;
  needsReload: boolean;
}

export type SelectionTarget =
    {kind: 'motor'; id: number}|
    {kind: 'param'; subsystem: string; key: string};

export function valuesDiffer(a: number, b: number): boolean {
  if (!Number.isFinite(a) || !Number.isFinite(b)) return true;
  const scale = Math.max(1, Math.abs(a), Math.abs(b));
  return Math.abs(a - b) > FLOAT_COMPARE_EPS * scale;
}

export function formatTuningNumber(value: number|null|undefined): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return '—';
  if (Object.is(value, -0)) return '0';
  const rounded = Number(value.toPrecision(6));
  return String(rounded);
}

export function parseFiniteNumber(raw: string): number|null {
  const trimmed = raw.trim();
  if (trimmed === '') return null;
  const parsed = Number(trimmed);
  return Number.isFinite(parsed) ? parsed : null;
}

export function motorFieldValue(
    snapshot: MotorTuningSnapshot, slot: MotorSlotIndex, key: MotorFieldKey): number {
  if (key === 'cruise_velocity_rps' || key === 'acceleration_rps2' ||
      key === 'jerk_rps3' || key === 'motion_magic_expo_kv' ||
      key === 'motion_magic_expo_ka') {
    return snapshot[key];
  }
  return snapshot.slots[slot][key];
}

export function motorDraftFromSnapshot(
    snapshot: MotorTuningSnapshot, slot: MotorSlotIndex): MotorSlotDraft {
  const gains = snapshot.slots[slot];
  return {
    p: formatTuningNumber(gains.p),
    i: formatTuningNumber(gains.i),
    d: formatTuningNumber(gains.d),
    s: formatTuningNumber(gains.s),
    v: formatTuningNumber(gains.v),
    a: formatTuningNumber(gains.a),
    g: formatTuningNumber(gains.g),
    gravity_type: gains.gravity_type,
    cruise_velocity_rps: formatTuningNumber(snapshot.cruise_velocity_rps),
    acceleration_rps2: formatTuningNumber(snapshot.acceleration_rps2),
    jerk_rps3: formatTuningNumber(snapshot.jerk_rps3),
    motion_magic_expo_kv: formatTuningNumber(snapshot.motion_magic_expo_kv),
    motion_magic_expo_ka: formatTuningNumber(snapshot.motion_magic_expo_ka)
  };
}

export function motorDraftFromEntry(
    motor: MotorTuningEntry, slot: MotorSlotIndex): MotorSlotDraft {
  return motorDraftFromSnapshot(motor.requested ?? motor.saved, slot);
}

export function paramDraftFromEntry(param: ParamTuningEntry): string {
  return formatTuningNumber(param.requested_value ?? param.saved_value);
}

// Validates a motor slot draft against the exact hardware bounds enforced by
// talOS/hardware/tuning.cc::ValidateMotorTuning.
export function validateMotorDraft(
    motor: MotorTuningEntry, slot: MotorSlotIndex,
    draft: MotorSlotDraft): MotorDraftValidation {
  if (motor.is_follower) {
    return {
      ok: false,
      fieldErrors: {},
      summary: 'Follower motor gains are inherited from leader and read-only'
    };
  }
  if (slot !== 0 && slot !== 1 && slot !== 2) {
    return {ok: false, fieldErrors: {}, summary: 'Slot must be 0, 1, or 2'};
  }
  const fieldErrors: Partial<Record<MotorFieldKey|'gravity_type', string>> = {};
  if (draft.gravity_type !== 'elevator_static' && draft.gravity_type !== 'arm_cosine') {
    fieldErrors.gravity_type = 'Invalid gravity type';
  }
  const parsed: Partial<Record<MotorFieldKey, number>> = {};
  const allFields: readonly FieldSpec<MotorFieldKey>[] = [
    ...MOTOR_GAIN_FIELDS,
    ...MOTION_MAGIC_FIELDS
  ];
  for (const field of allFields) {
    const val = parseFiniteNumber(draft[field.key]);
    if (val === null) {
      fieldErrors[field.key] = `${field.label} must be a finite number`;
      continue;
    }
    if (field.positive && val <= 0) {
      fieldErrors[field.key] = `${field.label} must be > 0`;
      continue;
    }
    if (field.nonNegative && val < 0) {
      fieldErrors[field.key] = `${field.label} must be >= 0`;
      continue;
    }
    if (field.maxVelocityBounded && Number.isFinite(motor.max_velocity_rps) &&
        val > motor.max_velocity_rps) {
      fieldErrors[field.key] =
          `${field.label} exceeds max velocity (${formatTuningNumber(motor.max_velocity_rps)} rps)`;
      continue;
    }
    parsed[field.key] = val;
  }
  const errorKeys = Object.keys(fieldErrors) as Array<MotorFieldKey|'gravity_type'>;
  if (errorKeys.length > 0) {
    return {
      ok: false,
      fieldErrors,
      summary: fieldErrors[errorKeys[0]] ?? 'Invalid motor tuning value'
    };
  }
  return {
    ok: true,
    gains: {
      p: parsed.p!,
      i: parsed.i!,
      d: parsed.d!,
      s: parsed.s!,
      v: parsed.v!,
      a: parsed.a!,
      g: parsed.g!,
      gravity_type: draft.gravity_type
    },
    cruise_velocity_rps: parsed.cruise_velocity_rps!,
    acceleration_rps2: parsed.acceleration_rps2!,
    jerk_rps3: parsed.jerk_rps3!,
    motion_magic_expo_kv: parsed.motion_magic_expo_kv!,
    motion_magic_expo_ka: parsed.motion_magic_expo_ka!
  };
}

export function validateParamDraft(raw: string): ParamDraftValidation {
  const value = parseFiniteNumber(raw);
  if (value === null) return {ok: false, error: 'Parameter value must be a finite number'};
  return {ok: true, value};
}

// Reconciles requested (or saved) values against authoritative hardware
// readback (`motor.actual`) and `motor.last_status`.
export function reconcileMotorSlot(
    motor: MotorTuningEntry, slot: MotorSlotIndex): MotorReconciliation {
  const mismatchedFields = new Set<MotorFieldKey|'gravity_type'>();
  const target = motor.requested ?? motor.saved;
  if (motor.actual !== null) {
    if (motor.actual.slots[slot].gravity_type !== target.slots[slot].gravity_type) {
      mismatchedFields.add('gravity_type');
    }
    for (const field of [...MOTOR_GAIN_FIELDS, ...MOTION_MAGIC_FIELDS]) {
      const want = motorFieldValue(target, slot, field.key);
      const got = motorFieldValue(motor.actual, slot, field.key);
      if (valuesDiffer(want, got)) mismatchedFields.add(field.key);
    }
  }

  if (motor.last_status === 'PENDING') {
    return {
      kind: 'pending',
      label: 'PENDING',
      tone: 'warn',
      detail: STATUS_DESCRIPTIONS.PENDING,
      mismatchedFields
    };
  }
  if (motor.last_status !== 'NONE' && motor.last_status !== 'OK') {
    return {
      kind: 'refused',
      label: motor.last_status,
      tone: 'bad',
      detail: STATUS_DESCRIPTIONS[motor.last_status],
      mismatchedFields
    };
  }
  if (motor.actual === null) {
    return {
      kind: 'no_readback',
      label: 'NO READBACK',
      tone: 'neutral',
      detail: 'No hardware readback received yet',
      mismatchedFields
    };
  }
  if (mismatchedFields.size > 0) {
    return {
      kind: 'mismatch',
      label: 'MISMATCH',
      tone: 'warn',
      detail: `${mismatchedFields.size} field(s) differ between requested and hardware`,
      mismatchedFields
    };
  }
  return {
    kind: 'ok',
    label: 'OK',
    tone: 'good',
    detail: STATUS_DESCRIPTIONS.OK,
    mismatchedFields
  };
}

export function isMotorDraftModifiedAgainst(
    reference: MotorTuningSnapshot, slot: MotorSlotIndex,
    draft: MotorSlotDraft): boolean {
  if (draft.gravity_type !== reference.slots[slot].gravity_type) return true;
  for (const field of [...MOTOR_GAIN_FIELDS, ...MOTION_MAGIC_FIELDS]) {
    const val = parseFiniteNumber(draft[field.key]);
    if (val === null) return true;
    if (valuesDiffer(val, motorFieldValue(reference, slot, field.key))) return true;
  }
  return false;
}

export function isParamDraftModifiedAgainst(reference: number, draft: string): boolean {
  const val = parseFiniteNumber(draft);
  return val === null || valuesDiffer(val, reference);
}

export function countUnsavedItems(data: TuningResponse): number {
  let dirty = 0;
  for (const motor of data.motors) if (motor.dirty) dirty++;
  for (const param of data.params) if (param.dirty) dirty++;
  return dirty;
}

export function groupMotorsBySubsystem(
    motors: readonly MotorTuningEntry[]): Array<{subsystem: string; motors: MotorTuningEntry[]}> {
  const bySubsystem = new Map<string, MotorTuningEntry[]>();
  for (const motor of motors) {
    const key = motor.subsystem || 'unassigned';
    let list = bySubsystem.get(key);
    if (!list) bySubsystem.set(key, list = []);
    list.push(motor);
  }
  return [...bySubsystem.entries()].map(([subsystem, items]) => ({subsystem, motors: items}));
}

export function configBasename(configPath: string): string {
  const trimmed = configPath.trim();
  if (!trimmed) return 'robot.toml';
  const slash = Math.max(trimmed.lastIndexOf('/'), trimmed.lastIndexOf('\\'));
  return slash >= 0 ? trimmed.slice(slash + 1) : trimmed;
}

export function classifyTuningHttpError(
    status: number, errorText: string,
    action: 'load'|'apply'|'reset'|'patch'|'save'): TuningErrorBanner {
  const clean = errorText.trim();
  if (status === 0) {
    return {
      kind: 'network',
      message: clean || 'Cannot reach bridge HTTP API; check robot connection.',
      needsReload: false
    };
  }
  if (status === 405) {
    return {
      kind: 'read_only',
      message: clean || 'Bridge is read-only; enable [studio] allow_disabled_writes = true to tune.',
      needsReload: false
    };
  }
  if (status === 409) {
    const diskConflict = action === 'save' &&
        /sha256|modified|disk|conflict|changed/i.test(clean);
    if (diskConflict) {
      return {
        kind: 'disk_conflict',
        message: clean || 'Config file changed on disk since last load. Reload before saving.',
        needsReload: true
      };
    }
    return {
      kind: 'gate_locked',
      message: clean || 'Robot is enabled or hardware state is stale; disable robot before applying.',
      needsReload: false
    };
  }
  if (status === 400) {
    return {
      kind: 'validation',
      message: clean || 'Tuning value failed validation.',
      needsReload: false
    };
  }
  if (status === 403) {
    return {
      kind: 'forbidden',
      message: clean || 'Write refused by config write policy.',
      needsReload: false
    };
  }
  if (status === 501) {
    return {
      kind: 'unsupported',
      message: clean || 'Direct TOML save is unavailable in this read-only bundle; use Copy TOML Patch.',
      needsReload: false
    };
  }
  return {
    kind: 'http',
    message: clean || `Bridge request failed (HTTP ${status}).`,
    needsReload: false
  };
}

function parseFiniteField(obj: Record<string, unknown>, key: string): number|null {
  const v = obj[key];
  return typeof v === 'number' && Number.isFinite(v) ? v : null;
}

function parseMotorGains(raw: unknown): MotorGains|null {
  if (!isRecord(raw)) return null;
  const p = parseFiniteField(raw, 'p');
  const i = parseFiniteField(raw, 'i');
  const d = parseFiniteField(raw, 'd');
  const s = parseFiniteField(raw, 's');
  const v = parseFiniteField(raw, 'v');
  const a = parseFiniteField(raw, 'a');
  const g = parseFiniteField(raw, 'g');
  const gravity = raw.gravity_type;
  if (p === null || i === null || d === null || s === null || v === null ||
      a === null || g === null ||
      (gravity !== 'elevator_static' && gravity !== 'arm_cosine')) {
    return null;
  }
  return {p, i, d, s, v, a, g, gravity_type: gravity};
}

function parseMotorSnapshot(raw: unknown): MotorTuningSnapshot|null {
  if (!isRecord(raw) || !Array.isArray(raw.slots) || raw.slots.length !== 3) return null;
  const s0 = parseMotorGains(raw.slots[0]);
  const s1 = parseMotorGains(raw.slots[1]);
  const s2 = parseMotorGains(raw.slots[2]);
  const cruise = parseFiniteField(raw, 'cruise_velocity_rps');
  const accel = parseFiniteField(raw, 'acceleration_rps2');
  const jerk = parseFiniteField(raw, 'jerk_rps3');
  const expoKv = parseFiniteField(raw, 'motion_magic_expo_kv');
  const expoKa = parseFiniteField(raw, 'motion_magic_expo_ka');
  if (!s0 || !s1 || !s2 || cruise === null || accel === null || jerk === null ||
      expoKv === null || expoKa === null) {
    return null;
  }
  return {
    slots: [s0, s1, s2],
    cruise_velocity_rps: cruise,
    acceleration_rps2: accel,
    jerk_rps3: jerk,
    motion_magic_expo_kv: expoKv,
    motion_magic_expo_ka: expoKa
  };
}

function parseMotorEntry(raw: unknown): MotorTuningEntry|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.id !== 'number' || !Number.isInteger(raw.id) ||
      typeof raw.name !== 'string' || typeof raw.motor_name !== 'string' ||
      typeof raw.subsystem !== 'string' ||
      (raw.controller !== 'TalonFX' && raw.controller !== 'TalonFXS') ||
      typeof raw.is_follower !== 'boolean' ||
      typeof raw.max_velocity_rps !== 'number' || !Number.isFinite(raw.max_velocity_rps) ||
      typeof raw.last_status !== 'string' ||
      !VALID_STATUSES.has(raw.last_status as MotorTuningStatus) ||
      typeof raw.last_request_id !== 'number' || !Number.isInteger(raw.last_request_id) ||
      typeof raw.dirty !== 'boolean') {
    return null;
  }
  const saved = parseMotorSnapshot(raw.saved);
  if (!saved) return null;
  const requested = raw.requested === null ? null : parseMotorSnapshot(raw.requested);
  if (raw.requested !== null && requested === null) return null;
  const actual = raw.actual === null ? null : parseMotorSnapshot(raw.actual);
  if (raw.actual !== null && actual === null) return null;
  return {
    id: raw.id,
    name: raw.name,
    motor_name: raw.motor_name,
    subsystem: raw.subsystem,
    controller: raw.controller,
    is_follower: raw.is_follower,
    max_velocity_rps: raw.max_velocity_rps,
    saved,
    requested,
    actual,
    last_status: raw.last_status as MotorTuningStatus,
    last_request_id: raw.last_request_id,
    dirty: raw.dirty
  };
}

function parseParamEntry(raw: unknown): ParamTuningEntry|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.subsystem !== 'string' || typeof raw.key !== 'string' ||
      typeof raw.key_id !== 'string' || typeof raw.dirty !== 'boolean') {
    return null;
  }
  if (raw.live_tunable !== undefined && typeof raw.live_tunable !== 'boolean') {
    return null;
  }
  const savedValue = parseFiniteField(raw, 'saved_value');
  if (savedValue === null) return null;
  let requestedValue: number|null = null;
  if (raw.requested_value !== null) {
    requestedValue = parseFiniteField(raw, 'requested_value');
    if (requestedValue === null) return null;
  }
  return {
    subsystem: raw.subsystem,
    key: raw.key,
    key_id: raw.key_id,
    saved_value: savedValue,
    requested_value: requestedValue,
    dirty: raw.dirty,
    live_tunable: raw.live_tunable === true
  };
}

export function parseTuningResponse(raw: unknown): TuningResponse|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.writes_enabled !== 'boolean' ||
      typeof raw.save_toml_supported !== 'boolean' ||
      typeof raw.config_path !== 'string' ||
      typeof raw.config_sha256 !== 'string') {
    return null;
  }
  const gate: DisabledGate|null = parseDisabledGate(raw.disabled_gate);
  if (!gate || !Array.isArray(raw.motors) || !Array.isArray(raw.params)) return null;
  const motors: MotorTuningEntry[] = [];
  for (const item of raw.motors) {
    const parsed = parseMotorEntry(item);
    if (!parsed) return null;
    motors.push(parsed);
  }
  const params: ParamTuningEntry[] = [];
  for (const item of raw.params) {
    const parsed = parseParamEntry(item);
    if (!parsed) return null;
    params.push(parsed);
  }
  return {
    writes_enabled: raw.writes_enabled,
    save_toml_supported: raw.save_toml_supported,
    config_path: raw.config_path,
    config_sha256: raw.config_sha256,
    disabled_gate: gate,
    motors,
    params
  };
}

export function defaultSelection(data: TuningResponse): SelectionTarget|null {
  if (data.motors.length > 0) return {kind: 'motor', id: data.motors[0].id};
  if (data.params.length > 0) {
    return {kind: 'param', subsystem: data.params[0].subsystem, key: data.params[0].key};
  }
  return null;
}

export function selectionStillValid(
    data: TuningResponse, selection: SelectionTarget|null): boolean {
  if (!selection) return false;
  if (selection.kind === 'motor') return data.motors.some(m => m.id === selection.id);
  return data.params.some(
      p => p.subsystem === selection.subsystem && p.key === selection.key);
}
