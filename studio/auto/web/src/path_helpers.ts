// Pure workspace path & routine helpers shared by App and inspector controls.

import {clamp, lerpAngleRad, sampleAtArcLength} from './field_math';
import {PATH_SCHEMA_VERSION, canonicalizePathSpec, sha256Hex} from './path_schema';
import {formatRoutineTomlSnippet} from './routine_grammar';
import type {
  DynamicsOverride,
  DynamicsSummary,
  EvaluateSuccessResponse,
  ProjectPathEntry,
  RoutineSpec,
  SpatialEventMarker,
  SpatialPathSpec,
  SpatialWaypoint,
} from './types';

const BARE_TOML_KEY_RE = /^[A-Za-z0-9_][A-Za-z0-9_-]*$/;
const MAX_PATH_STEM_LEN = 24;
const EVENT_MATCH_EPS_M = 1e-2;
const NOMINAL_MOTOR_VOLTAGE_V = 12.0;
const MIN_RESTING_SUPPLY_V = 6.0;
const KRAKEN_X60_FREE_SPEED_RPS = 6000.0 / 60.0;
const KRAKEN_X44_FREE_SPEED_RPS = 7530.0 / 60.0;
const FALCON_500_FREE_SPEED_RPS = 6380.0 / 60.0;
const STARTER_SAMPLE_SPACING_M = 0.1;
const STARTER_CORRIDOR_M = 0.4;
const STARTER_MAX_SPEED_MPS = 3.5;
const STARTER_MAX_ACCEL_MPS2 = 3.5;
const STARTER_START_X_M = -6.0;
const STARTER_END_X_M = -2.5;
const STARTER_Y_M = 0.0;

export const DEFAULT_AUTONOMOUS_PERIOD_S = 15.0;
export const MAX_AUTONOMOUS_PERIOD_S = 120.0;
export const DEFAULT_ROLLOUT_VELOCITY_LAG_S = 0.03;
export const DEFAULT_ROLLOUT_DELAY_S = 0.0;
export const DEFAULT_CLEARANCE_MARGIN_M = 0.05;
export const MAX_ROLLOUT_LAG_S = 0.5;
export const MAX_CLEARANCE_MARGIN_M = 2.0;

export function resolveAutonomousPeriodS(periodS?: number | null): number {
  if (
    typeof periodS === 'number' &&
    Number.isFinite(periodS) &&
    periodS > 0 &&
    periodS <= MAX_AUTONOMOUS_PERIOD_S
  ) {
    return periodS;
  }
  return DEFAULT_AUTONOMOUS_PERIOD_S;
}

export function isValidBareRoutineName(name: string): boolean {
  return BARE_TOML_KEY_RE.test(name);
}

// Sanitizes a bare TOML routine identifier (`[A-Za-z0-9_][A-Za-z0-9_-]*`, no `.`).
export function sanitizeIdentifier(raw: string, fallback: string): string {
  const cleaned = raw
    .trim()
    .replace(/\.path\.json$/i, '')
    .replace(/\.traj$/i, '')
    .replace(/[^A-Za-z0-9_-]+/g, '_')
    .replace(/^[^A-Za-z0-9_]+/, '');
  if (!cleaned || !/[A-Za-z0-9]/.test(cleaned)) return fallback;
  return cleaned;
}

// Sanitizes a trajectory path stem to lowercase `NAMING.md`-compatible
// `[a-z](?:[a-z0-9]|_(?=[a-z0-9]))*` (max 24 chars) so `[trajectories]`
// registration succeeds under `CheckSegmentName`.
export function sanitizePathStem(
  raw: string,
  fallback = 'custom_path',
): string {
  const cleaned = raw
    .trim()
    .replace(/\.path\.json$/i, '')
    .replace(/\.traj$/i, '')
    .toLowerCase()
    .replace(/[^a-z0-9_]+/g, '_')
    .replace(/_+/g, '_')
    .replace(/^[^a-z]+/, '')
    .replace(/_+$/, '')
    .slice(0, MAX_PATH_STEM_LEN)
    .replace(/_+$/, '');
  return cleaned || fallback;
}

export function uniqueTrajectoryFilePath(
  baseStem: string,
  existing: readonly ProjectPathEntry[],
): {name: string; filePath: string} {
  const takenFiles = new Set(existing.map(p => p.file_path));
  const takenNames = new Set(existing.map(p => p.spec.name));
  const cleanStem = sanitizePathStem(baseStem, 'custom_path');
  let candidateName = cleanStem;
  let candidatePath = `trajectories/${candidateName}.path.json`;
  let suffix = 2;
  while (takenFiles.has(candidatePath) || takenNames.has(candidateName)) {
    const suffixText = `_${suffix++}`;
    const prefix = cleanStem
      .slice(0, Math.max(1, MAX_PATH_STEM_LEN - suffixText.length))
      .replace(/_+$/, '');
    candidateName = `${prefix || 'p'}${suffixText}`;
    candidatePath = `trajectories/${candidateName}.path.json`;
  }
  return {name: candidateName, filePath: candidatePath};
}

export function uniqueRoutineName(
  baseName: string,
  existing: readonly RoutineSpec[],
): string {
  const taken = new Set(existing.map(r => r.name));
  const clean = sanitizeIdentifier(baseName, 'custom_auto');
  let candidate = clean;
  let suffix = 2;
  while (taken.has(candidate)) {
    candidate = `${clean}_${suffix++}`;
  }
  return candidate;
}

export function applyWaypointStopToggle(
  wp: SpatialWaypoint,
  stop: boolean,
): SpatialWaypoint {
  return stop
    ? {...wp, stop: true}
    : {...wp, stop: false, stop_dwell_s: undefined};
}

export function insertEventSorted(
  events: readonly SpatialEventMarker[],
  nextEvent: SpatialEventMarker,
): {events: SpatialEventMarker[]; index: number} {
  const tagged = [
    ...events.map((ev, origIdx) => ({ev, origIdx, isTarget: false})),
    {ev: nextEvent, origIdx: events.length, isTarget: true},
  ];
  tagged.sort((a, b) => a.ev.s_m - b.ev.s_m || a.origIdx - b.origIdx);
  return {
    events: tagged.map(t => t.ev),
    index: tagged.findIndex(t => t.isTarget),
  };
}

export function updateEventSorted(
  events: readonly SpatialEventMarker[],
  index: number,
  patch: Partial<SpatialEventMarker>,
): {events: SpatialEventMarker[]; index: number} {
  if (index < 0 || index >= events.length) {
    return {events: events.slice(), index};
  }
  const tagged = events.map((ev, origIdx) => ({
    ev: origIdx === index ? {...ev, ...patch} : ev,
    origIdx,
    isTarget: origIdx === index,
  }));
  tagged.sort((a, b) => a.ev.s_m - b.ev.s_m || a.origIdx - b.origIdx);
  return {
    events: tagged.map(t => t.ev),
    index: tagged.findIndex(t => t.isTarget),
  };
}

export interface ResolvedEventMarker {
  specIndex: number;
  name: string;
  action: string;
  s_m: number;
  t_s: number;
  x_m: number;
  y_m: number;
}

// Resolves each `spec.events[i]` to its exact evaluated field pose & timestamp
// while preserving its stable `specIndex` into `spec.events`, even when
// `evaluation.markers` is `s_m`-sorted or lags behind during live drag.
export function resolveEventMarkers(
  events: readonly SpatialEventMarker[],
  evaluation: EvaluateSuccessResponse | null,
): ResolvedEventMarker[] {
  if (!evaluation || events.length === 0) return [];
  const totalLen = Math.max(0, evaluation.total_length_m);
  const samples = evaluation.samples;
  const evalMarkers = evaluation.markers;
  const usedEval = new Set<number>();
  const resolved: ResolvedEventMarker[] = [];

  for (let i = 0; i < events.length; i++) {
    const ev = events[i];
    const clampedS = totalLen > 0 ? clamp(ev.s_m, 0, totalLen) : Math.max(0, ev.s_m);

    let matchedIdx = -1;
    let bestDiff = Infinity;
    for (let j = 0; j < evalMarkers.length; j++) {
      if (usedEval.has(j)) continue;
      const m = evalMarkers[j];
      if (m.name !== ev.name || m.action !== ev.action) continue;
      const diff = Math.abs(m.s_m - clampedS);
      if (diff <= EVENT_MATCH_EPS_M && diff < bestDiff) {
        bestDiff = diff;
        matchedIdx = j;
      }
    }

    if (matchedIdx >= 0) {
      usedEval.add(matchedIdx);
      const m = evalMarkers[matchedIdx];
      resolved.push({
        specIndex: i,
        name: ev.name,
        action: ev.action,
        s_m: m.s_m,
        t_s: m.t_s,
        x_m: m.x_m,
        y_m: m.y_m,
      });
      continue;
    }

    const sp = sampleAtArcLength(samples, clampedS);
    if (!sp) continue;
    resolved.push({
      specIndex: i,
      name: ev.name,
      action: ev.action,
      s_m: clampedS,
      t_s: sp.t_s,
      x_m: sp.x_m,
      y_m: sp.y_m,
    });
  }

  return resolved;
}

// Normalizes `ws://host:port/...`, `wss://...`, `http://...`, `https://...`,
// or `host:port/path` down to bare `host:port` required by `/api/robot/manifest`.
export function normalizeManifestTarget(raw: string): string {
  let s = raw.trim();
  if (!s) return '';
  s = s.replace(/^(?:wss?|https?):\/\//i, '');
  const cut = s.search(/[/?#]/);
  if (cut >= 0) s = s.slice(0, cut);
  return s.trim();
}

export function formatDemoBannerCopy(
  solverSource: 'cpp' | undefined,
): {lead: string; detail: string} {
  if (solverSource === 'cpp') {
    return {
      lead: 'Demo mode (read-only)',
      detail:
        '— local C++ physics solver active. Run auto_builder with --robot-dir to save paths and routines.',
    };
  }
  return {
    lead: 'Demo mode (read-only)',
    detail:
      '— connected to local C++ auto_builder (--demo). Run with --robot-dir to save files to disk.',
  };
}

export function createStarterPathSpec(name: string): SpatialPathSpec {
  return {
    version: PATH_SCHEMA_VERSION,
    name,
    sample_spacing_m: STARTER_SAMPLE_SPACING_M,
    default_corridor_m: STARTER_CORRIDOR_M,
    default_max_speed_mps: STARTER_MAX_SPEED_MPS,
    default_max_accel_mps2: STARTER_MAX_ACCEL_MPS2,
    waypoints: [
      {x_m: STARTER_START_X_M, y_m: STARTER_Y_M, heading_rad: 0, stop: true},
      {x_m: STARTER_END_X_M, y_m: STARTER_Y_M, heading_rad: 0, stop: true},
    ],
    zones: [],
    obstacles: [],
    events: [],
  };
}

// Inserts a waypoint immediately after `afterIndex` at the geometric midpoint
// (or explicit coordinates if supplied), returning the new waypoint index.
export function insertWaypointAfter(
  spec: SpatialPathSpec,
  afterIndex: number,
  point?: {x_m: number; y_m: number},
): {nextSpec: SpatialPathSpec; insertedIndex: number} {
  const wps = spec.waypoints;
  if (wps.length === 0) return {nextSpec: spec, insertedIndex: 0};
  const clampedIdx = Math.max(0, Math.min(afterIndex, wps.length - 1));
  const a = wps[clampedIdx];
  const b = wps[clampedIdx + 1];

  const wp: SpatialWaypoint = b
    ? {
        x_m: Number((point ? point.x_m : 0.5 * (a.x_m + b.x_m)).toFixed(3)),
        y_m: Number((point ? point.y_m : 0.5 * (a.y_m + b.y_m)).toFixed(3)),
        heading_rad: Number(lerpAngleRad(a.heading_rad, b.heading_rad, 0.5).toFixed(4)),
      }
    : {
        x_m: Number((point ? point.x_m : a.x_m + 1.0).toFixed(3)),
        y_m: Number((point ? point.y_m : a.y_m).toFixed(3)),
        heading_rad: a.heading_rad,
      };

  const insertedIndex = clampedIdx + 1;
  const nextWaypoints = [
    ...wps.slice(0, insertedIndex),
    wp,
    ...wps.slice(insertedIndex),
  ];
  return {
    nextSpec: {...spec, waypoints: nextWaypoints},
    insertedIndex,
  };
}

export function computeRoutineHash(routine: RoutineSpec): string {
  return sha256Hex(
    formatRoutineTomlSnippet(routine.name, routine.steps, routine.start_pose),
  );
}

// Export uses the server's authoritative `canonical_json` whenever the path is
// unmodified and `canonical_json` is available; falls back to C++-aligned TS
// canonicalization when edited locally or in Demo mode.
export function serializePathForExport(
  entry: ProjectPathEntry,
  isDirty: boolean,
): string {
  if (!isDirty && entry.canonical_json && entry.canonical_json.length > 0) {
    return entry.canonical_json;
  }
  return canonicalizePathSpec(entry.spec);
}

function motorFreeSpeedRpsAt12V(motorType?: string): number {
  const norm = (motorType ?? 'kraken_x60').trim().toLowerCase();
  if (norm === 'kraken_x44') return KRAKEN_X44_FREE_SPEED_RPS;
  if (norm === 'falcon_500' || norm === 'falcon500') {
    return FALCON_500_FREE_SPEED_RPS;
  }
  return KRAKEN_X60_FREE_SPEED_RPS;
}

// Estimates free wheel ground speed from drive motor, gearing, resting battery
// voltage, and optional `max_wheel_rps`, matching `swerve_dynamics.cc`.
// `dyn.non_drive_current_a` from `/api/project` already equals
// `BatterySpec::total_non_drive_current_a()` (base + mechanism headroom).
export function estimateElectricalMaxModuleSpeedMps(
  dyn: DynamicsSummary,
): number {
  const totalNonDriveA = Math.max(0, dyn.non_drive_current_a);
  const restingV = clamp(
    dyn.nominal_voltage_v - dyn.internal_resistance_ohm * totalNonDriveA,
    MIN_RESTING_SUPPLY_V,
    NOMINAL_MOTOR_VOLTAGE_V,
  );
  const freeRps =
    (restingV / NOMINAL_MOTOR_VOLTAGE_V) *
    motorFreeSpeedRpsAt12V(dyn.motor_type);
  const wheelCircM = 2 * Math.PI * Math.max(0.01, dyn.wheel_radius_m);
  const gearRatio = Math.max(1.0, dyn.drive_gear_ratio);
  const electricalMps = (freeRps / gearRatio) * wheelCircM;
  if (
    dyn.max_wheel_rps !== undefined &&
    Number.isFinite(dyn.max_wheel_rps) &&
    dyn.max_wheel_rps > 0
  ) {
    return Math.min(electricalMps, dyn.max_wheel_rps * wheelCircM);
  }
  return electricalMps;
}

export function resolveHardwareMaxModuleSpeedMps(
  baseDynamics: DynamicsSummary,
  override?: DynamicsOverride,
  evaluation?: EvaluateSuccessResponse | null,
): {robotCapMps: number; effectiveCapMps: number} {
  const overrideCap = override?.max_module_speed_mps;
  const hasOverrideCap =
    overrideCap !== undefined && Number.isFinite(overrideCap) && overrideCap > 0;
  const baseCapFromToml =
    baseDynamics.max_module_speed_mps !== undefined &&
    Number.isFinite(baseDynamics.max_module_speed_mps) &&
    baseDynamics.max_module_speed_mps > 0
      ? baseDynamics.max_module_speed_mps
      : null;
  const evalCap =
    evaluation?.hardware_max_module_speed_mps !== undefined &&
    Number.isFinite(evaluation.hardware_max_module_speed_mps) &&
    evaluation.hardware_max_module_speed_mps > 0
      ? evaluation.hardware_max_module_speed_mps
      : null;

  const robotCapMps =
    baseCapFromToml ??
    (!hasOverrideCap && evalCap !== null ? evalCap : null) ??
    estimateElectricalMaxModuleSpeedMps(baseDynamics);

  const effectiveCapMps = hasOverrideCap
    ? overrideCap
    : evalCap ??
      (override && Object.keys(override).length > 0
        ? estimateElectricalMaxModuleSpeedMps({...baseDynamics, ...override})
        : robotCapMps);

  return {robotCapMps, effectiveCapMps};
}

// Keep-out ids such as `blue_trench_hub_block` as readable text.
export function formatStructureName(name: string): string {
  const words = name.replace(/[_\s]+/g, ' ').trim();
  return words.charAt(0).toUpperCase() + words.slice(1);
}
