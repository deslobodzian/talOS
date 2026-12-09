// Pure workspace path & routine helpers shared by App and inspector controls.

import {lerpAngleRad} from './field_math';
import {canonicalizePathSpec, sha256Hex} from './path_schema';
import {formatRoutineTomlSnippet} from './routine_grammar';
import type {
  ProjectPathEntry,
  RoutineSpec,
  SpatialPathSpec,
  SpatialWaypoint,
} from './types';

export function sanitizeIdentifier(raw: string, fallback: string): string {
  const cleaned = raw
    .trim()
    .replace(/\.path\.json$/i, '')
    .replace(/\.traj$/i, '')
    .replace(/[^A-Za-z0-9_.-]+/g, '_')
    .replace(/^[^A-Za-z0-9_]+/, '');
  return cleaned || fallback;
}

export function uniqueTrajectoryFilePath(
  baseStem: string,
  existing: readonly ProjectPathEntry[],
): {name: string; filePath: string} {
  const takenFiles = new Set(existing.map(p => p.file_path));
  const takenNames = new Set(existing.map(p => p.spec.name));
  const cleanStem = sanitizeIdentifier(baseStem, 'custom_path');
  let candidateName = cleanStem;
  let candidatePath = `trajectories/${candidateName}.path.json`;
  let suffix = 2;
  while (takenFiles.has(candidatePath) || takenNames.has(candidateName)) {
    candidateName = `${cleanStem}_${suffix++}`;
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

export function createStarterPathSpec(name: string): SpatialPathSpec {
  return {
    version: 1,
    name,
    sample_spacing_m: 0.1,
    default_corridor_m: 0.4,
    default_max_speed_mps: 3.5,
    default_max_accel_mps2: 3.5,
    waypoints: [
      {x_m: 1.8, y_m: 4.1, heading_rad: 0, stop: true},
      {x_m: 5.2, y_m: 4.1, heading_rad: 0, stop: true},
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
