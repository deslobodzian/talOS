// Shared reactive store, React hook, REST parsers, alliance-flip geometry,
// and simulation staging actions for Studio's Auto panel and Field/3D overlays
// (REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49).
//
// Multiple panels (Auto, Field, Pose3D) subscribe to the same per-bridge store
// via `useAutoOverlay(bridgeHttpUrl)`, guaranteeing a single /api/auto +
// /api/sim/ds poll loop per bridge origin with zero duplicate HTTP traffic.

import {useSyncExternalStore} from 'react';

import {
  type AutoRoutineInfo,
  autoRunHoldsSelection,
  type AutoStateResponse,
  type DisabledGate,
  isRecord,
  parseDisabledGate,
  parseWriteErrorPayload,
  type StartPose,
} from './disabled_writes';
import {fetchJsonResult} from './http';
import type {FieldSize} from './manifest';
import {requestSimDisable} from './sim_ds';

export const AUTO_OVERLAY_POLL_INTERVAL_MS = 500;
export const RESET_IDLE_POLL_INTERVAL_MS = 25;
export const RESET_IDLE_MAX_ATTEMPTS = 8;
// How long the bridge may take to see that the robot has been disabled.
export const SIM_DISABLE_POLL_INTERVAL_MS = 50;
export const SIM_DISABLE_MAX_ATTEMPTS = 40;
export const DEFAULT_FIELD_LENGTH_M = 16.0;
export const DEFAULT_FIELD_WIDTH_M = 8.0;
export const DEFAULT_START_POSE_TOLERANCE_M = 0.5;
export const DEFAULT_START_HEADING_TOLERANCE_RAD = 0.35;
export const MAX_RESET_POSE_COORD_M = 100.0;
export const RAD_TO_DEG = 180 / Math.PI;
const TWO_PI_RAD = 2 * Math.PI;

export type AutoOverlayFetchFn = (url: string, init?: RequestInit) => Promise<Response>;
export type AutoOverlaySleepFn = (ms: number) => Promise<void>;

const defaultSleep: AutoOverlaySleepFn = ms =>
    new Promise(resolve => setTimeout(resolve, ms));

// Retries a 409 conflict after requesting disable only when telemetry has not
// yet reflected the disable ("robot enabled"). E-Stop conflicts cannot clear
// without an explicit Clear E-Stop, so fail fast instead of spinning 2 s.
function isRetryableResetConflict(
    res: {ok: boolean; status: number; body: unknown}): boolean {
  if (res.ok || res.status !== 409) return false;
  const {error: errText} = parseWriteErrorPayload(res.body);
  const normalized = errText.toLowerCase();
  if (normalized.includes('e-stop') || normalized.includes('estop')) return false;
  return normalized === '' || normalized.includes('enabled');
}

export type AllianceFlipMode = 'rotate'|'mirror';

export interface AutoFieldConfig {
  length_m: number;
  width_m: number;
  alliance_flip: AllianceFlipMode;
}

export interface RobotFootprint {
  length_m: number;
  width_m: number;
}

export type AutoStepKind = 'drive'|'path'|'action'|'wait'|'other';

export interface AutoStepInfo {
  index: number;
  raw: string;
  kind: AutoStepKind;
  label: string;
  target_name: string|null;
  target_pose: StartPose|null;
  estimated_duration_s: number|null;
}

export type AutoWaypointKind = 'start'|'waypoint'|'event'|'goal';

export interface AutoWaypoint {
  x_m: number;
  y_m: number;
  yaw_rad: number;
  label: string;
  kind: AutoWaypointKind;
  step_index: number;
}

export interface AutoTrajectoryPoint {
  x_m: number;
  y_m: number;
  yaw_rad: number;
  t_s: number;
}

export interface EnrichedAutoRoutine extends AutoRoutineInfo {
  start_pose_tolerance_m: number;
  start_heading_tolerance_rad: number;
  estimated_duration_s: number;
  steps: AutoStepInfo[];
  waypoints: AutoWaypoint[];
  trajectory: AutoTrajectoryPoint[];
}

export interface EnrichedAutoStateResponse extends Omit<AutoStateResponse, 'routines'> {
  field: AutoFieldConfig|null;
  robot_footprint?: RobotFootprint|null;
  start_pose_tolerance_m: number;
  start_heading_tolerance_rad: number;
  routines: EnrichedAutoRoutine[];
}

export interface SimResetPoseRequest {
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface SimResetPoseSuccess {
  ok: true;
  reset_nonce: number;
  sequence: number;
  port: number;
  pose: StartPose;
}

export interface SimDsCapabilityInfo {
  simulation: boolean;
  sim_ds_enabled: boolean;
  port_ready: boolean;
  reset_pose_available: boolean;
}

export interface StartPoseDelta {
  distance_m: number;
  dx_m: number;
  dy_m: number;
  heading_err_rad: number;
  heading_err_deg: number;
  pos_ok: boolean;
  heading_ok: boolean;
  ok: boolean;
}

export interface AutoOverlaySnapshot {
  bridgeHttpUrl: string|null;
  loading: boolean;
  offline: boolean;
  available: boolean;
  data: EnrichedAutoStateResponse|null;
  simDs: SimDsCapabilityInfo|null;
  resetPoseAvailable: boolean;
  busy: boolean;
  stagingBusy: boolean;
  selectedIndex: number|null;
  feedbackError: string;
  feedbackNote: string;
}

export interface AutoOverlayActions {
  refresh: () => Promise<void>;
  selectRoutine: (routineIndex: number, seedPose?: boolean) => Promise<boolean>;
  stageAtStartPose: (
      routine: EnrichedAutoRoutine,
      alliance: string|null|undefined,
      fallbackField?: FieldSize|null,
      disableFirst?: boolean) => Promise<boolean>;
  selectAndMaybeStage: (
      routineIndex: number,
      options: {
        autoStage: boolean;
        canStageNow: boolean;
        alliance: string|null|undefined;
        fallbackField?: FieldSize|null;
      }) => Promise<boolean>;
  clearFeedback: () => void;
}

const VALID_STEP_KINDS = new Set<string>(['drive', 'path', 'action', 'wait', 'other']);
const VALID_WAYPOINT_KINDS = new Set<string>(['start', 'waypoint', 'event', 'goal']);

function parseFiniteNumber(v: unknown): number|null {
  return typeof v === 'number' && Number.isFinite(v) ? v : null;
}

function parsePositiveNumber(v: unknown, fallback: number): number {
  return typeof v === 'number' && Number.isFinite(v) && v > 0 ? v : fallback;
}

function parseNonNegativeNumber(v: unknown, fallback: number): number {
  return typeof v === 'number' && Number.isFinite(v) && v >= 0 ? v : fallback;
}

export function parseStartPose(raw: unknown): StartPose|null {
  if (raw === null || raw === undefined || !isRecord(raw)) return null;
  const x_m = parseFiniteNumber(raw.x_m);
  const y_m = parseFiniteNumber(raw.y_m);
  const yaw_rad = parseFiniteNumber(raw.yaw_rad);
  if (x_m === null || y_m === null || yaw_rad === null) return null;
  return {x_m, y_m, yaw_rad};
}

export function parseAutoFieldConfig(raw: unknown): AutoFieldConfig|null {
  if (!isRecord(raw)) return null;
  const length_m = parseFiniteNumber(raw.length_m);
  const width_m = parseFiniteNumber(raw.width_m);
  if (length_m === null || width_m === null || length_m <= 0 || width_m <= 0) {
    return null;
  }
  const flip: AllianceFlipMode = raw.alliance_flip === 'mirror' ? 'mirror' : 'rotate';
  return {length_m, width_m, alliance_flip: flip};
}

export function parseRobotFootprint(raw: unknown): RobotFootprint|null {
  if (!isRecord(raw)) return null;
  const length_m = parseFiniteNumber(raw.length_m);
  const width_m = parseFiniteNumber(raw.width_m);
  if (length_m === null || width_m === null || length_m <= 0 || width_m <= 0) {
    return null;
  }
  return {length_m, width_m};
}

function parseStep(raw: unknown, fallbackIndex: number): AutoStepInfo|null {
  if (!isRecord(raw)) return null;
  const index = typeof raw.index === 'number' && Number.isInteger(raw.index) && raw.index >= 0 ?
      raw.index : fallbackIndex;
  if (typeof raw.raw !== 'string' || typeof raw.label !== 'string') return null;
  const kind: AutoStepKind = typeof raw.kind === 'string' && VALID_STEP_KINDS.has(raw.kind) ?
      raw.kind as AutoStepKind : 'other';
  const target_name = typeof raw.target_name === 'string' ? raw.target_name : null;
  const target_pose = raw.target_pose !== null && raw.target_pose !== undefined ?
      parseStartPose(raw.target_pose) : null;
  const estimated_duration_s =
      typeof raw.estimated_duration_s === 'number' &&
      Number.isFinite(raw.estimated_duration_s) &&
      raw.estimated_duration_s >= 0 ?
      raw.estimated_duration_s : null;
  return {index, raw: raw.raw, kind, label: raw.label, target_name, target_pose, estimated_duration_s};
}

function parseWaypoint(raw: unknown): AutoWaypoint|null {
  if (!isRecord(raw)) return null;
  const pose = parseStartPose(raw);
  if (!pose || typeof raw.label !== 'string') return null;
  const kind: AutoWaypointKind =
      typeof raw.kind === 'string' && VALID_WAYPOINT_KINDS.has(raw.kind) ?
      raw.kind as AutoWaypointKind : 'waypoint';
  const step_index = typeof raw.step_index === 'number' && Number.isInteger(raw.step_index) ?
      raw.step_index : -1;
  return {...pose, label: raw.label, kind, step_index};
}

function parseTrajectoryPoint(raw: unknown): AutoTrajectoryPoint|null {
  if (!isRecord(raw)) return null;
  const pose = parseStartPose(raw);
  const t_s = parseFiniteNumber(raw.t_s);
  if (!pose || t_s === null || t_s < 0) return null;
  return {...pose, t_s};
}

function parseEnrichedRoutine(
    raw: unknown,
    defaultPosTolM: number,
    defaultHeadingTolRad: number): EnrichedAutoRoutine|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.index !== 'number' || !Number.isInteger(raw.index) || raw.index < 0 ||
      typeof raw.name !== 'string') {
    return null;
  }
  let start_pose: StartPose|null = null;
  if (raw.start_pose !== null && raw.start_pose !== undefined) {
    start_pose = parseStartPose(raw.start_pose);
    if (!start_pose) return null;
  }

  const steps: AutoStepInfo[] = [];
  if (Array.isArray(raw.steps)) {
    for (let i = 0; i < raw.steps.length; i++) {
      const parsed = parseStep(raw.steps[i], i);
      if (parsed) steps.push(parsed);
    }
  }

  const waypoints: AutoWaypoint[] = [];
  if (Array.isArray(raw.waypoints)) {
    for (const item of raw.waypoints) {
      const parsed = parseWaypoint(item);
      if (parsed) waypoints.push(parsed);
    }
  }

  const trajectory: AutoTrajectoryPoint[] = [];
  if (Array.isArray(raw.trajectory)) {
    for (const item of raw.trajectory) {
      const parsed = parseTrajectoryPoint(item);
      if (parsed) trajectory.push(parsed);
    }
  }

  return {
    index: raw.index,
    name: raw.name,
    start_pose,
    start_pose_tolerance_m: parsePositiveNumber(raw.start_pose_tolerance_m, defaultPosTolM),
    start_heading_tolerance_rad:
        parsePositiveNumber(raw.start_heading_tolerance_rad, defaultHeadingTolRad),
    estimated_duration_s: parseNonNegativeNumber(raw.estimated_duration_s, 0),
    steps,
    waypoints,
    trajectory
  };
}

// Parses enriched `GET /api/auto` while staying 100% backward-compatible with
// legacy bridges that omit `field`, tolerances, `steps`, `waypoints`, or
// `trajectory`.
export function parseEnrichedAutoResponse(raw: unknown): EnrichedAutoStateResponse|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.writes_enabled !== 'boolean') return null;
  const gate = parseDisabledGate(raw.disabled_gate);
  if (!gate || !Array.isArray(raw.routines)) return null;

  if (typeof raw.default_index !== 'number' || !Number.isInteger(raw.default_index) ||
      typeof raw.active_index !== 'number' || !Number.isInteger(raw.active_index) ||
      typeof raw.active_fresh !== 'boolean' ||
      typeof raw.last_request_id !== 'number' || !Number.isInteger(raw.last_request_id) ||
      typeof raw.phase !== 'string') {
    return null;
  }
  const requested = raw.requested_index;
  if (requested !== null && (typeof requested !== 'number' || !Number.isInteger(requested))) {
    return null;
  }

  const field = raw.field !== undefined && raw.field !== null ?
      parseAutoFieldConfig(raw.field) : null;
  const robot_footprint =
      raw.robot_footprint !== undefined && raw.robot_footprint !== null ?
      parseRobotFootprint(raw.robot_footprint) : null;
  const start_pose_tolerance_m = parsePositiveNumber(
      raw.start_pose_tolerance_m, DEFAULT_START_POSE_TOLERANCE_M);
  const start_heading_tolerance_rad = parsePositiveNumber(
      raw.start_heading_tolerance_rad, DEFAULT_START_HEADING_TOLERANCE_RAD);

  const routines: EnrichedAutoRoutine[] = [];
  for (const item of raw.routines) {
    const parsed = parseEnrichedRoutine(item, start_pose_tolerance_m, start_heading_tolerance_rad);
    if (!parsed) return null;
    routines.push(parsed);
  }

  return {
    writes_enabled: raw.writes_enabled,
    disabled_gate: gate,
    routines,
    default_index: raw.default_index,
    active_index: raw.active_index,
    active_fresh: raw.active_fresh,
    requested_index: requested,
    last_request_id: raw.last_request_id,
    phase: raw.phase,
    field,
    ...(robot_footprint ? {robot_footprint} : {}),
    start_pose_tolerance_m,
    start_heading_tolerance_rad
  };
}

export function parseSimDsCapability(raw: unknown): SimDsCapabilityInfo|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.simulation !== 'boolean' ||
      typeof raw.sim_ds_enabled !== 'boolean' ||
      typeof raw.port_ready !== 'boolean') {
    return null;
  }
  return {
    simulation: raw.simulation,
    sim_ds_enabled: raw.sim_ds_enabled,
    port_ready: raw.port_ready,
    reset_pose_available: raw.reset_pose_available === true &&
        raw.simulation && raw.sim_ds_enabled && raw.port_ready
  };
}

export function parseSimResetPoseSuccess(raw: unknown): SimResetPoseSuccess|null {
  if (!isRecord(raw) || raw.ok !== true) return null;
  const reset_nonce = parseFiniteNumber(raw.reset_nonce);
  const sequence = parseFiniteNumber(raw.sequence);
  const port = parseFiniteNumber(raw.port);
  const pose = parseStartPose(raw.pose);
  if (reset_nonce === null || sequence === null || port === null || !pose) {
    return null;
  }
  return {ok: true, reset_nonce, sequence, port, pose};
}

function parseAutoSelectAck(raw: unknown): {
  requested_index: number;
  request_id: number;
  seed_pose: boolean;
  disabled_gate: DisabledGate;
}|null {
  if (!isRecord(raw) || raw.ok !== true) return null;
  const gate = parseDisabledGate(raw.disabled_gate);
  if (!gate) return null;
  if (typeof raw.requested_index !== 'number' || !Number.isInteger(raw.requested_index) ||
      typeof raw.request_id !== 'number' || !Number.isInteger(raw.request_id) ||
      typeof raw.seed_pose !== 'boolean') {
    return null;
  }
  return {
    requested_index: raw.requested_index,
    request_id: raw.request_id,
    seed_pose: raw.seed_pose,
    disabled_gate: gate
  };
}

// --- Alliance flip & start-pose geometry ------------------------------------

// Wraps an angle in radians into (-pi, pi], matching talos::geometry::TryWrapAngle.
export function wrapAngleRad(rad: number): number {
  if (!Number.isFinite(rad)) return NaN;
  let wrapped = ((rad + Math.PI) % TWO_PI_RAD + TWO_PI_RAD) % TWO_PI_RAD - Math.PI;
  if (wrapped <= -Math.PI) wrapped += TWO_PI_RAD;
  return Object.is(wrapped, -0) ? 0 : wrapped;
}

export function isRedAlliance(alliance: string|null|undefined): boolean {
  if (typeof alliance !== 'string') return false;
  return alliance.trim().toLowerCase().startsWith('red');
}

export function resolveAutoField(
    autoField: AutoFieldConfig|null|undefined,
    manifestField: FieldSize|null|undefined): AutoFieldConfig|null {
  if (autoField) return autoField;
  if (manifestField &&
      Number.isFinite(manifestField.length_m) && manifestField.length_m > 0 &&
      Number.isFinite(manifestField.width_m) && manifestField.width_m > 0) {
    return {
      length_m: manifestField.length_m,
      width_m: manifestField.width_m,
      alliance_flip: 'rotate'
    };
  }
  return null;
}

// Transforms a Blue-alliance pose into the active alliance's field frame,
// matching frc/autonomous/field_mirror.h:
//   - rotate (180° about field center): (-x, -y, wrap(yaw + pi))
//   - mirror (reflection across midline): (-x, y, wrap(pi - yaw))
export function flipPoseForAlliance(
    pose: StartPose,
    allianceRed: boolean,
    field: AutoFieldConfig|null): StartPose {
  if (!allianceRed || !field ||
      !Number.isFinite(field.length_m) || !Number.isFinite(field.width_m)) {
    return {x_m: pose.x_m, y_m: pose.y_m, yaw_rad: wrapAngleRad(pose.yaw_rad)};
  }
  if (field.alliance_flip === 'mirror') {
    return {
      x_m: 0 - pose.x_m,
      y_m: pose.y_m,
      yaw_rad: wrapAngleRad(Math.PI - pose.yaw_rad)
    };
  }
  return {
    x_m: 0 - pose.x_m,
    y_m: 0 - pose.y_m,
    yaw_rad: wrapAngleRad(pose.yaw_rad + Math.PI)
  };
}

export function flipTrajectoryForAlliance(
    trajectory: readonly AutoTrajectoryPoint[],
    allianceRed: boolean,
    field: AutoFieldConfig|null): AutoTrajectoryPoint[] {
  if (!allianceRed || !field) return [...trajectory];
  return trajectory.map(pt => {
    const flipped = flipPoseForAlliance(pt, true, field);
    return {...flipped, t_s: pt.t_s};
  });
}

export function flipWaypointsForAlliance(
    waypoints: readonly AutoWaypoint[],
    allianceRed: boolean,
    field: AutoFieldConfig|null): AutoWaypoint[] {
  if (!allianceRed || !field) return [...waypoints];
  return waypoints.map(wp => {
    const flipped = flipPoseForAlliance(wp, true, field);
    return {...wp, ...flipped};
  });
}

export function computeStartPoseDelta(
    robotPose: {x: number; y: number; yaw: number}|null,
    effectiveStart: StartPose|null,
    posToleranceM: number,
    headingToleranceRad: number): StartPoseDelta|null {
  if (!robotPose || !effectiveStart) return null;
  if (!Number.isFinite(robotPose.x) || !Number.isFinite(robotPose.y) ||
      !Number.isFinite(robotPose.yaw) || !Number.isFinite(effectiveStart.x_m) ||
      !Number.isFinite(effectiveStart.y_m) || !Number.isFinite(effectiveStart.yaw_rad)) {
    return null;
  }
  const dx_m = robotPose.x - effectiveStart.x_m;
  const dy_m = robotPose.y - effectiveStart.y_m;
  const distance_m = Math.hypot(dx_m, dy_m);
  const heading_err_rad = wrapAngleRad(robotPose.yaw - effectiveStart.yaw_rad);
  const heading_err_deg = heading_err_rad * RAD_TO_DEG;
  const pos_ok = distance_m <= posToleranceM;
  const heading_ok = Math.abs(heading_err_rad) <= headingToleranceRad;
  return {
    distance_m,
    dx_m,
    dy_m,
    heading_err_rad,
    heading_err_deg,
    pos_ok,
    heading_ok,
    ok: pos_ok && heading_ok
  };
}

export function activeRoutineFromOverlay(
    snapshot: AutoOverlaySnapshot,
    telemetryRoutineIndex?: number|null): EnrichedAutoRoutine|null {
  const data = snapshot.data;
  if (!data || data.routines.length === 0) return null;
  const target = snapshot.selectedIndex ??
      data.requested_index ??
      (data.active_fresh ? data.active_index :
          (telemetryRoutineIndex !== null && telemetryRoutineIndex !== undefined &&
           Number.isInteger(telemetryRoutineIndex) ? telemetryRoutineIndex : data.default_index));
  return data.routines.find(r => r.index === target) ?? data.routines[0] ?? null;
}

// --- Shared reactive store --------------------------------------------------

export function emptyAutoOverlaySnapshot(bridgeHttpUrl: string|null = null): AutoOverlaySnapshot {
  return {
    bridgeHttpUrl,
    loading: false,
    offline: false,
    available: false,
    data: null,
    simDs: null,
    resetPoseAvailable: false,
    busy: false,
    stagingBusy: false,
    selectedIndex: null,
    feedbackError: '',
    feedbackNote: ''
  };
}

export class AutoOverlayStore {
  private snapshot: AutoOverlaySnapshot;
  private readonly listeners = new Set<() => void>();
  private pollTimer: ReturnType<typeof setInterval>|null = null;
  private pollSeq = 0;
  private inFlight = false;
  readonly actions: AutoOverlayActions;

  constructor(
      readonly bridgeHttpUrl: string,
      private readonly fetchFn: AutoOverlayFetchFn = globalThis.fetch,
      private readonly pollIntervalMs = AUTO_OVERLAY_POLL_INTERVAL_MS,
      private readonly sleepFn: AutoOverlaySleepFn = defaultSleep) {
    this.snapshot = emptyAutoOverlaySnapshot(bridgeHttpUrl);
    this.actions = {
      refresh: () => this.refresh(),
      selectRoutine: (idx, seedPose = false) => this.selectRoutine(idx, seedPose),
      stageAtStartPose: (routine, alliance, fallbackField, disableFirst) =>
          this.stageAtStartPose(routine, alliance, fallbackField, disableFirst),
      selectAndMaybeStage: (idx, options) => this.selectAndMaybeStage(idx, options),
      clearFeedback: () => this.clearFeedback()
    };
  }

  getSnapshot = (): AutoOverlaySnapshot => this.snapshot;

  subscribe = (listener: () => void): () => void => {
    this.listeners.add(listener);
    if (this.listeners.size === 1) this.startPolling();
    return () => {
      this.listeners.delete(listener);
      if (this.listeners.size === 0) this.stopPolling();
    };
  };

  setSnapshotForTest(next: Partial<AutoOverlaySnapshot>) {
    this.patchState(next);
  }

  private setState(next: AutoOverlaySnapshot) {
    this.snapshot = next;
    for (const listener of this.listeners) listener();
  }

  private patchState(patch: Partial<AutoOverlaySnapshot>) {
    this.setState({...this.snapshot, ...patch});
  }

  private setError(feedbackError: string, extra?: Partial<AutoOverlaySnapshot>) {
    this.patchState({feedbackError, feedbackNote: '', ...extra});
  }

  private startPolling() {
    if (this.pollTimer !== null) return;
    if (typeof window === 'undefined') return;
    if (!this.snapshot.available) {
      this.setState({...this.snapshot, loading: true});
    }
    void this.refresh();
    this.pollTimer = setInterval(() => {
      if (typeof document !== 'undefined' && document.visibilityState === 'hidden') return;
      if (!this.inFlight) void this.refresh();
    }, this.pollIntervalMs);
  }

  stopPolling() {
    if (this.pollTimer !== null) {
      clearInterval(this.pollTimer);
      this.pollTimer = null;
    }
  }

  clearFeedback() {
    if (!this.snapshot.feedbackError && !this.snapshot.feedbackNote) return;
    this.patchState({feedbackError: '', feedbackNote: ''});
  }

  async refresh(): Promise<void> {
    this.inFlight = true;
    const seq = ++this.pollSeq;
    try {
      const [autoRes, simRes] = await Promise.all([
        fetchJsonResult(`${this.bridgeHttpUrl}/api/auto`, {
          cache: 'no-store',
          fetchFn: this.fetchFn
        }),
        fetchJsonResult(`${this.bridgeHttpUrl}/api/sim/ds`, {
          cache: 'no-store',
          fetchFn: this.fetchFn
        })
      ]);
      if (seq !== this.pollSeq) return;

      const simDs = simRes.ok ? parseSimDsCapability(simRes.body) : null;
      const resetPoseAvailable = simDs?.reset_pose_available === true;

      if (!autoRes.ok) {
        this.patchState({
          loading: false,
          offline: autoRes.networkError,
          available: autoRes.networkError ? this.snapshot.available : false,
          simDs,
          resetPoseAvailable
        });
        return;
      }

      const parsed = parseEnrichedAutoResponse(autoRes.body);
      if (!parsed) {
        this.patchState({
          loading: false,
          offline: true,
          simDs,
          resetPoseAvailable,
          feedbackError: 'Malformed /api/auto payload from bridge'
        });
        return;
      }

      const selectedIndex = this.snapshot.busy || this.snapshot.stagingBusy ?
          this.snapshot.selectedIndex :
          (parsed.requested_index ??
              (parsed.active_fresh ? parsed.active_index : parsed.default_index));

      this.patchState({
        loading: false,
        offline: false,
        available: true,
        data: parsed,
        simDs,
        resetPoseAvailable,
        selectedIndex
      });
    } finally {
      if (seq === this.pollSeq) this.inFlight = false;
    }
  }

  async selectRoutine(routineIndex: number, seedPose = false): Promise<boolean> {
    const data = this.snapshot.data;
    if (!data || !data.writes_enabled) {
      this.setError('Disabled writes are off in robot.toml');
      return false;
    }
    if (this.snapshot.busy || this.snapshot.stagingBusy) return false;
    const target = data.routines.find(r => r.index === routineIndex);
    if (!target) {
      this.setError(`Unknown routine index ${routineIndex}`);
      return false;
    }
    if (seedPose && target.start_pose === null) {
      this.setError(`${target.name} has no start pose to seed`);
      return false;
    }

    this.patchState({selectedIndex: routineIndex, busy: true, feedbackError: '', feedbackNote: ''});

    const res = await fetchJsonResult(`${this.bridgeHttpUrl}/api/auto/select`, {
      jsonBody: {routine_index: routineIndex, seed_pose: seedPose},
      fetchFn: this.fetchFn
    });

    if (res.ok) {
      const ack = parseAutoSelectAck(res.body);
      if (!ack) {
        this.setError('Unexpected /api/auto/select response', {busy: false});
        return false;
      }
      const current = this.snapshot.data ?? data;
      this.patchState({
        offline: false,
        busy: false,
        selectedIndex: ack.requested_index,
        feedbackError: '',
        feedbackNote: ack.seed_pose ?
            `Seeded pose for ${target.name} (#${ack.request_id})` :
            `Selected ${target.name} (#${ack.request_id})`,
        data: {
          ...current,
          disabled_gate: ack.disabled_gate,
          requested_index: ack.requested_index,
          last_request_id: ack.request_id
        }
      });
      void this.refresh();
      return true;
    }

    if (res.networkError) {
      this.setError('Cannot reach bridge to select routine', {offline: true, busy: false});
      return false;
    }

    const {error: errText, gate} = parseWriteErrorPayload(res.body);
    const current = this.snapshot.data ?? data;
    this.setError(errText || `Routine selection refused (HTTP ${res.status})`, {
      busy: false,
      data: gate ? {...current, disabled_gate: gate} : current
    });
    return false;
  }

  // Starts a new simulated match via POST /api/sim/reset_pose, with the robot at
  // the alliance-flipped start pose and every game piece back in place, then calls POST /api/auto/select with
  // seed_pose: true so both MuJoCo and the pose estimator lock onto the mark.
  async stageAtStartPose(
      routine: EnrichedAutoRoutine,
      alliance: string|null|undefined,
      fallbackField?: FieldSize|null,
      disableFirst = false): Promise<boolean> {
    if (!this.snapshot.resetPoseAvailable) {
      this.setError('Sim staging is unavailable on this connection');
      return false;
    }
    if (routine.start_pose === null) {
      this.setError(`${routine.name} has no configured start pose`);
      return false;
    }
    if (this.snapshot.busy || this.snapshot.stagingBusy) return false;

    const effectiveField = resolveAutoField(this.snapshot.data?.field ?? null, fallbackField);
    const targetPose = flipPoseForAlliance(
        routine.start_pose, isRedAlliance(alliance), effectiveField);
    if (!Number.isFinite(targetPose.x_m) || !Number.isFinite(targetPose.y_m) ||
        !Number.isFinite(targetPose.yaw_rad) ||
        Math.abs(targetPose.x_m) > MAX_RESET_POSE_COORD_M ||
        Math.abs(targetPose.y_m) > MAX_RESET_POSE_COORD_M) {
      this.setError('Start pose coordinates are out of valid bounds');
      return false;
    }

    this.patchState({
      selectedIndex: routine.index,
      stagingBusy: true,
      feedbackError: '',
      feedbackNote: ''
    });

    try {
      const resetPayload: SimResetPoseRequest = {
        x_m: targetPose.x_m,
        y_m: targetPose.y_m,
        yaw_rad: targetPose.yaw_rad
      };
      const postReset = () => fetchJsonResult(`${this.bridgeHttpUrl}/api/sim/reset_pose`, {
        jsonBody: resetPayload,
        fetchFn: this.fetchFn
      });
      if (disableFirst) {
        const disableRes = await requestSimDisable(
            this.bridgeHttpUrl, isRedAlliance(alliance) ? 'red' : 'blue', this.fetchFn);
        if (!disableRes.ok) {
          this.setError(disableRes.error, {
            offline: disableRes.networkError === true ? true : this.snapshot.offline,
            stagingBusy: false
          });
          return false;
        }
      }
      let resetRes = await postReset();
      // The bridge refuses (409 "robot enabled") until telemetry shows the robot disabled.
      for (let attempt = 1; disableFirst && isRetryableResetConflict(resetRes) &&
               attempt < SIM_DISABLE_MAX_ATTEMPTS; attempt++) {
        await this.sleepFn(SIM_DISABLE_POLL_INTERVAL_MS);
        resetRes = await postReset();
      }

      if (!resetRes.ok) {
        if (resetRes.networkError) {
          this.setError('Cannot reach bridge to stage sim chassis', {offline: true, stagingBusy: false});
          return false;
        }
        const {error: errText} = parseWriteErrorPayload(resetRes.body);
        const fallbackMsg = resetRes.status === 409 ?
            'Disable the robot (and clear E-stop) before resetting the sim' :
            resetRes.status === 405 ?
            'Sim staging is only available in --sim mode' :
            `Sim reset pose failed (HTTP ${resetRes.status})`;
        this.setError(errText || fallbackMsg, {stagingBusy: false});
        return false;
      }

      const resetOk = parseSimResetPoseSuccess(resetRes.body);
      if (!resetOk) {
        this.setError('Unexpected /api/sim/reset_pose response', {stagingBusy: false});
        return false;
      }

      const data = this.snapshot.data;
      if (!data || !data.writes_enabled) {
        this.patchState({
          offline: false,
          stagingBusy: false,
          feedbackError: '',
          feedbackNote: `Sim reset for ${routine.name} (#${resetOk.reset_nonce})`
        });
        void this.refresh();
        return true;
      }

      // After a completed, aborted, or paused mid-run auto (HOLD/ABORTED/DRIVE/…),
      // POST /api/sim/reset_pose advances the simulated match number on
      // sim_gateway's next tick so autonomous resets back to IDLE (~10-25 ms).
      // Always probe /api/auto briefly (never trusting the cached poll snapshot,
      // which may still show IDLE right after disabling) until autonomous no
      // longer holds a prior run (!autoRunHoldsSelection) before issuing
      // POST /api/auto/select so the autonomous node accepts the new selection &
      // pose seed cleanly.
      for (let attempt = 0; attempt < RESET_IDLE_MAX_ATTEMPTS; attempt++) {
        await this.sleepFn(RESET_IDLE_POLL_INTERVAL_MS);
        const probe = await fetchJsonResult(`${this.bridgeHttpUrl}/api/auto`, {
          cache: 'no-store',
          fetchFn: this.fetchFn
        });
        if (!probe.ok) continue;
        const parsedProbe = parseEnrichedAutoResponse(probe.body);
        if (parsedProbe && !autoRunHoldsSelection(parsedProbe)) {
          this.patchState({data: parsedProbe});
          break;
        }
      }

      const selectRes = await fetchJsonResult(`${this.bridgeHttpUrl}/api/auto/select`, {
        jsonBody: {routine_index: routine.index, seed_pose: true},
        fetchFn: this.fetchFn
      });

      if (selectRes.ok) {
        const ack = parseAutoSelectAck(selectRes.body);
        const current = this.snapshot.data ?? data;
        this.patchState({
          offline: false,
          stagingBusy: false,
          selectedIndex: ack ? ack.requested_index : routine.index,
          feedbackError: '',
          feedbackNote: `Sim reset for ${routine.name} (#${resetOk.reset_nonce})`,
          data: ack ? {
            ...current,
            disabled_gate: ack.disabled_gate,
            requested_index: ack.requested_index,
            last_request_id: ack.request_id
          } : current
        });
        void this.refresh();
        return true;
      }

      const {error: selectErr, gate} = parseWriteErrorPayload(selectRes.body);
      const current = this.snapshot.data ?? data;
      this.setError(
          selectRes.networkError ?
              'Staged chassis, but bridge became unreachable while seeding pose' :
              `Staged chassis, but auto select/seed failed: ${selectErr || `HTTP ${selectRes.status}`}`,
          {stagingBusy: false, data: gate ? {...current, disabled_gate: gate} : current});
      void this.refresh();
      return false;
    } finally {
      if (this.snapshot.stagingBusy) {
        this.patchState({stagingBusy: false});
      }
    }
  }

  async selectAndMaybeStage(
      routineIndex: number,
      options: {
        autoStage: boolean;
        canStageNow: boolean;
        alliance: string|null|undefined;
        fallbackField?: FieldSize|null;
      }): Promise<boolean> {
    const routine = this.snapshot.data?.routines.find(r => r.index === routineIndex) ?? null;
    if (options.autoStage && options.canStageNow &&
        this.snapshot.resetPoseAvailable && routine && routine.start_pose !== null) {
      return this.stageAtStartPose(routine, options.alliance, options.fallbackField);
    }
    if (autoRunHoldsSelection(this.snapshot.data)) {
      this.setError(
          routine && routine.start_pose === null &&
              options.autoStage && options.canStageNow && this.snapshot.resetPoseAvailable ?
              `${routine.name} has no start pose — stage a routine with a start pose to reset the held run` :
              `Last run still held (${this.snapshot.data?.phase ?? 'active'}); cannot select routine until IDLE`);
      return false;
    }
    return this.selectRoutine(routineIndex, false);
  }
}

const storesByUrl = new Map<string, AutoOverlayStore>();
const EMPTY_SNAPSHOT = emptyAutoOverlaySnapshot(null);
const NOOP_ACTIONS: AutoOverlayActions = {
  async refresh() {},
  async selectRoutine() { return false; },
  async stageAtStartPose() { return false; },
  async selectAndMaybeStage() { return false; },
  clearFeedback() {}
};
const NOOP_SUBSCRIBE = () => () => {};

export function getAutoOverlayStore(bridgeHttpUrl: string): AutoOverlayStore {
  let store = storesByUrl.get(bridgeHttpUrl);
  if (!store) {
    store = new AutoOverlayStore(bridgeHttpUrl);
    storesByUrl.set(bridgeHttpUrl, store);
  }
  return store;
}

export function resetAutoOverlayStoresForTest() {
  for (const store of storesByUrl.values()) store.stopPolling();
  storesByUrl.clear();
}

export function useAutoOverlay(bridgeHttpUrl: string|null): {
  snapshot: AutoOverlaySnapshot;
  actions: AutoOverlayActions;
} {
  const store = bridgeHttpUrl ? getAutoOverlayStore(bridgeHttpUrl) : null;
  const snapshot = useSyncExternalStore(
      store ? store.subscribe : NOOP_SUBSCRIBE,
      store ? store.getSnapshot : () => EMPTY_SNAPSHOT,
      store ? store.getSnapshot : () => EMPTY_SNAPSHOT);
  return {snapshot, actions: store ? store.actions : NOOP_ACTIONS};
}
