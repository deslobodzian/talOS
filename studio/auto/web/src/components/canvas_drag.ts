// Pure canvas placement and drag mutation helpers for `FieldCanvas`:
// gate/zone creation, gate endpoint & body dragging, and zone arc-length handle
// dragging (REQ-DEV-51, REQ-DEV-57).

import {clamp, nearestArcLengthForPoint} from '../field_math';
import {DEFAULT_GATE_HEADING_TOLERANCE_RAD} from '../path_schema';
import type {
  EvaluateSuccessResponse,
  FieldDimensions,
  SpatialGate,
  SpatialPathSpec,
} from '../types';

const MIN_GATE_ENDPOINT_DIST_M = 0.2;
const DEFAULT_PLACED_GATE_HALF_LEN_M = 0.75;
const DEFAULT_PLACED_GATE_CORRIDOR_M = 0.25;
const MIN_ZONE_SPAN_M = 0.1;
const DEFAULT_PLACED_ZONE_HALF_SPAN_M = 0.75;
const GATE_EDGE_MARGIN_M = 0.15;

export function buildPlacedGate(
  spec: SpatialPathSpec,
  bluePt: {x_m: number; y_m: number},
  field: FieldDimensions,
): {gate: SpatialGate; index: number} {
  const existingGates = spec.gates ?? [];
  const index = existingGates.length;
  const entryX = clamp(
    bluePt.x_m - DEFAULT_PLACED_GATE_HALF_LEN_M,
    GATE_EDGE_MARGIN_M,
    field.length_m - GATE_EDGE_MARGIN_M - DEFAULT_PLACED_GATE_HALF_LEN_M * 2,
  );
  const exitX = clamp(
    entryX + DEFAULT_PLACED_GATE_HALF_LEN_M * 2,
    GATE_EDGE_MARGIN_M,
    field.length_m - GATE_EDGE_MARGIN_M,
  );
  return {
    index,
    gate: {
      name: `gate_${index + 1}`,
      entry_x_m: Number(entryX.toFixed(3)),
      entry_y_m: bluePt.y_m,
      exit_x_m: Number(exitX.toFixed(3)),
      exit_y_m: bluePt.y_m,
      corridor_left_m: DEFAULT_PLACED_GATE_CORRIDOR_M,
      corridor_right_m: DEFAULT_PLACED_GATE_CORRIDOR_M,
      allowed_headings_rad: [0, Math.PI],
      heading_tolerance_rad: DEFAULT_GATE_HEADING_TOLERANCE_RAD,
    },
  };
}

export function buildPlacedZone(
  spec: SpatialPathSpec,
  displayPt: {x_m: number; y_m: number},
  evaluation: EvaluateSuccessResponse | null,
): {nextSpec: SpatialPathSpec; index: number} {
  const samples = evaluation?.samples ?? [];
  const totalLen = Math.max(
    MIN_ZONE_SPAN_M * 2,
    evaluation?.total_length_m ?? 6,
  );
  const centerS =
    samples.length > 0
      ? nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m)
      : totalLen * 0.5;
  const sStart = clamp(
    centerS - DEFAULT_PLACED_ZONE_HALF_SPAN_M,
    0,
    Math.max(0, totalLen - MIN_ZONE_SPAN_M),
  );
  const sEnd = clamp(
    Math.max(
      sStart + MIN_ZONE_SPAN_M,
      centerS + DEFAULT_PLACED_ZONE_HALF_SPAN_M,
    ),
    MIN_ZONE_SPAN_M,
    totalLen,
  );
  const index = spec.zones.length;
  return {
    index,
    nextSpec: {
      ...spec,
      zones: [
        ...spec.zones,
        {
          name: `zone_${index + 1}`,
          s_start_m: Number(sStart.toFixed(2)),
          s_end_m: Number(sEnd.toFixed(2)),
          max_speed_mps: 2.5,
        },
      ],
    },
  };
}

export function applyZoneHandleDrag(
  prev: SpatialPathSpec,
  index: number,
  which: 'zone_start' | 'zone_end',
  nextS: number,
): SpatialPathSpec {
  const nextZones = prev.zones.slice();
  const cur = nextZones[index];
  if (!cur) return prev;
  if (which === 'zone_start') {
    const clampedStart = Math.min(nextS, cur.s_end_m - MIN_ZONE_SPAN_M);
    if (clampedStart < 0) return prev;
    nextZones[index] = {
      ...cur,
      s_start_m: Number(clampedStart.toFixed(2)),
    };
  } else {
    const clampedEnd = Math.max(nextS, cur.s_start_m + MIN_ZONE_SPAN_M);
    nextZones[index] = {
      ...cur,
      s_end_m: Number(clampedEnd.toFixed(2)),
    };
  }
  return {...prev, zones: nextZones};
}

export function applyGateEndpointDrag(
  prev: SpatialPathSpec,
  index: number,
  which: 'gate_entry' | 'gate_exit',
  bluePt: {x_m: number; y_m: number},
): SpatialPathSpec {
  const nextGates = (prev.gates ?? []).slice();
  const cur = nextGates[index];
  if (!cur) return prev;
  const otherX = which === 'gate_entry' ? cur.exit_x_m : cur.entry_x_m;
  const otherY = which === 'gate_entry' ? cur.exit_y_m : cur.entry_y_m;
  if (Math.hypot(bluePt.x_m - otherX, bluePt.y_m - otherY) < MIN_GATE_ENDPOINT_DIST_M) {
    return prev;
  }
  nextGates[index] =
    which === 'gate_entry'
      ? {...cur, entry_x_m: bluePt.x_m, entry_y_m: bluePt.y_m}
      : {...cur, exit_x_m: bluePt.x_m, exit_y_m: bluePt.y_m};
  return {...prev, gates: nextGates};
}

export function applyGateBodyDrag(
  prev: SpatialPathSpec,
  index: number,
  dragOrigin: {
    startBlueX: number;
    startBlueY: number;
    origEntryX: number;
    origEntryY: number;
    origExitX: number;
    origExitY: number;
  },
  bluePt: {x_m: number; y_m: number},
  field: FieldDimensions,
): SpatialPathSpec {
  const dx = bluePt.x_m - dragOrigin.startBlueX;
  const dy = bluePt.y_m - dragOrigin.startBlueY;
  const nextGates = (prev.gates ?? []).slice();
  const cur = nextGates[index];
  if (!cur) return prev;
  const nextEntryX = clamp(
    dragOrigin.origEntryX + dx,
    GATE_EDGE_MARGIN_M,
    field.length_m - GATE_EDGE_MARGIN_M,
  );
  const nextEntryY = clamp(
    dragOrigin.origEntryY + dy,
    GATE_EDGE_MARGIN_M,
    field.width_m - GATE_EDGE_MARGIN_M,
  );
  const appliedDx = nextEntryX - dragOrigin.origEntryX;
  const appliedDy = nextEntryY - dragOrigin.origEntryY;
  const nextExitX = clamp(
    dragOrigin.origExitX + appliedDx,
    GATE_EDGE_MARGIN_M,
    field.length_m - GATE_EDGE_MARGIN_M,
  );
  const nextExitY = clamp(
    dragOrigin.origExitY + appliedDy,
    GATE_EDGE_MARGIN_M,
    field.width_m - GATE_EDGE_MARGIN_M,
  );
  if (
    Math.hypot(nextExitX - nextEntryX, nextExitY - nextEntryY) <
    MIN_GATE_ENDPOINT_DIST_M
  ) {
    return prev;
  }
  nextGates[index] = {
    ...cur,
    entry_x_m: Number(nextEntryX.toFixed(3)),
    entry_y_m: Number(nextEntryY.toFixed(3)),
    exit_x_m: Number(nextExitX.toFixed(3)),
    exit_y_m: Number(nextExitY.toFixed(3)),
  };
  return {...prev, gates: nextGates};
}
