// Pure canvas placement and drag mutation helpers for `FieldCanvas`:
// gate/zone creation, gate endpoint & body dragging, and zone arc-length handle
// dragging (REQ-DEV-51, REQ-DEV-57).

import {
  clamp,
  computeFieldProjection,
  nearestArcLengthForPoint,
  snapAngleRad,
  transformAngleForAlliance,
  transformPointForAlliance,
  wrapAngleRad,
} from '../field_math';
import {
  insertEventSorted,
  insertWaypointAfter,
} from '../path_helpers';
import {DEFAULT_GATE_HEADING_TOLERANCE_RAD} from '../path_schema';
import type {
  Alliance,
  AllianceFlip,
  EvaluateSuccessResponse,
  FieldDimensions,
  Selection,
  SpatialEventMarker,
  SpatialGate,
  SpatialPathSpec,
  ToolMode,
} from '../types';
import {findInsertAfterIndex} from './canvas_hit';

export const MIN_ZOOM = 0.7;
export const MAX_ZOOM = 4.5;
export const DRAG_DEADBAND_PX = 4;

const WHEEL_LINE_PX = 16;
const WHEEL_PAGE_PX = 240;
const WHEEL_DELTA_CLAMP_PX = 120;
const WHEEL_ZOOM_SENSITIVITY_PER_PX = 0.002;
const MIN_VISIBLE_FIELD_MARGIN_PX = 48;
const TANGENT_STRENGTH_DIVISOR_M = 0.55;
const MIN_TANGENT_STRENGTH_M = 0.25;
const MAX_TANGENT_STRENGTH_M = 4.0;
const MIN_GATE_ENDPOINT_DIST_M = 0.2;
const DEFAULT_PLACED_GATE_HALF_LEN_M = 0.75;
const DEFAULT_PLACED_GATE_CORRIDOR_M = 0.25;
const MIN_ZONE_SPAN_M = 0.1;
const DEFAULT_PLACED_ZONE_HALF_SPAN_M = 0.75;
const GATE_EDGE_MARGIN_M = 0.15;

export interface CanvasViewState {
  zoom: number;
  panX: number;
  panY: number;
}

export type DragTarget =
  | {
      kind: 'waypoint' | 'heading' | 'gate_entry' | 'gate_exit' | 'zone_start' | 'zone_end' | 'obstacle';
      index: number;
      startClientX: number;
      startClientY: number;
      activated: boolean;
      recorded: boolean;
    }
  | {
      kind: 'tangent';
      index: number;
      sign: 1 | -1;
      startClientX: number;
      startClientY: number;
      activated: boolean;
      recorded: boolean;
    }
  | {
      kind: 'gate_body';
      index: number;
      startBlueX: number;
      startBlueY: number;
      origEntryX: number;
      origEntryY: number;
      origExitX: number;
      origExitY: number;
      startClientX: number;
      startClientY: number;
      activated: boolean;
      recorded: boolean;
    }
  | {
      kind: 'event';
      index: number;
      events: SpatialEventMarker[];
      startClientX: number;
      startClientY: number;
      activated: boolean;
      recorded: boolean;
    }
  | {
      kind: 'pan';
      startX: number;
      startY: number;
      origPanX: number;
      origPanY: number;
    };

export function clampPanToViewport(
  panX: number,
  panY: number,
  widthPx: number,
  heightPx: number,
  field: FieldDimensions,
  zoom: number,
): {x: number; y: number} {
  const baseProj = computeFieldProjection(widthPx, heightPx, field, zoom, 0, 0);
  const halfFieldW = (field.length_m * baseProj.scale) / 2;
  const halfFieldH = (field.width_m * baseProj.scale) / 2;
  const maxPanX = Math.max(
    0,
    widthPx / 2 + halfFieldW - MIN_VISIBLE_FIELD_MARGIN_PX,
  );
  const maxPanY = Math.max(
    0,
    heightPx / 2 + halfFieldH - MIN_VISIBLE_FIELD_MARGIN_PX,
  );
  return {
    x: clamp(panX, -maxPanX, maxPanX),
    y: clamp(panY, -maxPanY, maxPanY),
  };
}

export function computeWheelZoomView(
  prev: CanvasViewState,
  deltaY: number,
  deltaMode: number,
  cursorPx: number,
  cursorPy: number,
  widthPx: number,
  heightPx: number,
  field: FieldDimensions,
): CanvasViewState {
  if (!Number.isFinite(deltaY) || deltaY === 0) return prev;
  const modeScale =
    deltaMode === 1 ? WHEEL_LINE_PX : deltaMode === 2 ? WHEEL_PAGE_PX : 1;
  const normDeltaY = clamp(
    deltaY * modeScale,
    -WHEEL_DELTA_CLAMP_PX,
    WHEEL_DELTA_CLAMP_PX,
  );
  const factor = Math.exp(-normDeltaY * WHEEL_ZOOM_SENSITIVITY_PER_PX);
  const nextZoom = clamp(
    Number((prev.zoom * factor).toFixed(4)),
    MIN_ZOOM,
    MAX_ZOOM,
  );
  if (nextZoom === prev.zoom) return prev;
  const oldProj = computeFieldProjection(
    widthPx,
    heightPx,
    field,
    prev.zoom,
    prev.panX,
    prev.panY,
  );
  const newBaseProj = computeFieldProjection(
    widthPx,
    heightPx,
    field,
    nextZoom,
    0,
    0,
  );
  const scaleRatio = newBaseProj.scale / oldProj.scale;
  const rawPanX =
    cursorPx - widthPx / 2 - (cursorPx - widthPx / 2 - prev.panX) * scaleRatio;
  const rawPanY =
    cursorPy - heightPx / 2 - (cursorPy - heightPx / 2 - prev.panY) * scaleRatio;
  const clamped = clampPanToViewport(
    rawPanX,
    rawPanY,
    widthPx,
    heightPx,
    field,
    nextZoom,
  );
  return {zoom: nextZoom, panX: clamped.x, panY: clamped.y};
}

export function buildPlacedGate(
  spec: SpatialPathSpec,
  bluePt: {x_m: number; y_m: number},
  field: FieldDimensions,
): {gate: SpatialGate; index: number} {
  const existingGates = spec.gates ?? [];
  const index = existingGates.length;
  // Entered from the Blue side: Blue drives toward -X.
  const maxX = field.length_m / 2 - GATE_EDGE_MARGIN_M;
  const entryX = clamp(
    bluePt.x_m + DEFAULT_PLACED_GATE_HALF_LEN_M,
    -maxX + DEFAULT_PLACED_GATE_HALF_LEN_M * 2,
    maxX,
  );
  const exitX = clamp(
    entryX - DEFAULT_PLACED_GATE_HALF_LEN_M * 2,
    -maxX,
    maxX,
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
  if (!Number.isFinite(nextS)) return prev;
  const nextZones = prev.zones.slice();
  const cur = nextZones[index];
  if (!cur) return prev;
  if (which === 'zone_start') {
    const clampedStart = Math.min(nextS, cur.s_end_m - MIN_ZONE_SPAN_M);
    if (clampedStart < 0) return prev;
    const roundedStart = Number(clampedStart.toFixed(2));
    if (roundedStart === cur.s_start_m) return prev;
    nextZones[index] = {
      ...cur,
      s_start_m: roundedStart,
    };
  } else {
    const clampedEnd = Math.max(nextS, cur.s_start_m + MIN_ZONE_SPAN_M);
    const roundedEnd = Number(clampedEnd.toFixed(2));
    if (roundedEnd === cur.s_end_m) return prev;
    nextZones[index] = {
      ...cur,
      s_end_m: roundedEnd,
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
  if (!Number.isFinite(bluePt.x_m) || !Number.isFinite(bluePt.y_m)) {
    return prev;
  }
  const nextGates = (prev.gates ?? []).slice();
  const cur = nextGates[index];
  if (!cur) return prev;
  const otherX = which === 'gate_entry' ? cur.exit_x_m : cur.entry_x_m;
  const otherY = which === 'gate_entry' ? cur.exit_y_m : cur.entry_y_m;
  if (
    Math.hypot(bluePt.x_m - otherX, bluePt.y_m - otherY) <
    MIN_GATE_ENDPOINT_DIST_M
  ) {
    return prev;
  }
  if (
    which === 'gate_entry' &&
    bluePt.x_m === cur.entry_x_m &&
    bluePt.y_m === cur.entry_y_m
  ) {
    return prev;
  }
  if (
    which === 'gate_exit' &&
    bluePt.x_m === cur.exit_x_m &&
    bluePt.y_m === cur.exit_y_m
  ) {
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
  if (
    !Number.isFinite(bluePt.x_m) ||
    !Number.isFinite(bluePt.y_m) ||
    !Number.isFinite(field.length_m) ||
    !Number.isFinite(field.width_m)
  ) {
    return prev;
  }
  const dx = bluePt.x_m - dragOrigin.startBlueX;
  const dy = bluePt.y_m - dragOrigin.startBlueY;
  const nextGates = (prev.gates ?? []).slice();
  const cur = nextGates[index];
  if (!cur) return prev;

  // Clamp translation jointly against both entry and exit perimeter limits so
  // dragging a gate body into any wall translates rigidly without crushing
  // length or warping angle.
  const limitX = Math.max(0, field.length_m / 2 - GATE_EDGE_MARGIN_M);
  const limitY = Math.max(0, field.width_m / 2 - GATE_EDGE_MARGIN_M);
  const minDx = Math.max(
    -limitX - dragOrigin.origEntryX,
    -limitX - dragOrigin.origExitX,
  );
  const maxDx = Math.min(
    limitX - dragOrigin.origEntryX,
    limitX - dragOrigin.origExitX,
  );
  const minDy = Math.max(
    -limitY - dragOrigin.origEntryY,
    -limitY - dragOrigin.origExitY,
  );
  const maxDy = Math.min(
    limitY - dragOrigin.origEntryY,
    limitY - dragOrigin.origExitY,
  );
  const appliedDx = minDx <= maxDx ? clamp(dx, minDx, maxDx) : 0;
  const appliedDy = minDy <= maxDy ? clamp(dy, minDy, maxDy) : 0;

  const nextEntryX = Number((dragOrigin.origEntryX + appliedDx).toFixed(3));
  const nextEntryY = Number((dragOrigin.origEntryY + appliedDy).toFixed(3));
  const nextExitX = Number((dragOrigin.origExitX + appliedDx).toFixed(3));
  const nextExitY = Number((dragOrigin.origExitY + appliedDy).toFixed(3));
  if (
    Math.hypot(nextExitX - nextEntryX, nextExitY - nextEntryY) <
    MIN_GATE_ENDPOINT_DIST_M
  ) {
    return prev;
  }
  if (
    nextEntryX === cur.entry_x_m &&
    nextEntryY === cur.entry_y_m &&
    nextExitX === cur.exit_x_m &&
    nextExitY === cur.exit_y_m
  ) {
    return prev;
  }
  nextGates[index] = {
    ...cur,
    entry_x_m: nextEntryX,
    entry_y_m: nextEntryY,
    exit_x_m: nextExitX,
    exit_y_m: nextExitY,
  };
  return {...prev, gates: nextGates};
}

export function applyWaypointDrag(
  prev: SpatialPathSpec,
  index: number,
  bluePt: {x_m: number; y_m: number},
): SpatialPathSpec {
  const cur = prev.waypoints[index];
  if (!cur || (cur.x_m === bluePt.x_m && cur.y_m === bluePt.y_m)) return prev;
  const nextWps = prev.waypoints.slice();
  nextWps[index] = {...cur, x_m: bluePt.x_m, y_m: bluePt.y_m};
  return {...prev, waypoints: nextWps};
}

export function applyTangentDrag(
  prev: SpatialPathSpec,
  index: number,
  sign: 1 | -1,
  displayPt: {x_m: number; y_m: number},
  alliance: Alliance,
  flip: AllianceFlip,
  angleSnap: boolean,
): SpatialPathSpec {
  const cur = prev.waypoints[index];
  if (!cur) return prev;
  const wpDisplay = transformPointForAlliance(cur.x_m, cur.y_m, alliance, flip);
  const dx = (displayPt.x_m - wpDisplay.x_m) * sign;
  const dy = (displayPt.y_m - wpDisplay.y_m) * sign;
  const dist = Math.hypot(dx, dy);
  const displayAngle = snapAngleRad(Math.atan2(dy, dx), angleSnap);
  const blueAngle = transformAngleForAlliance(displayAngle, alliance, flip);
  const nextTangentRad = Number(wrapAngleRad(blueAngle).toFixed(4));
  const nextStrength = Number(
    clamp(
      dist / TANGENT_STRENGTH_DIVISOR_M,
      MIN_TANGENT_STRENGTH_M,
      MAX_TANGENT_STRENGTH_M,
    ).toFixed(3),
  );
  if (
    cur.tangent_rad === nextTangentRad &&
    cur.tangent_strength === nextStrength
  ) {
    return prev;
  }
  const nextWps = prev.waypoints.slice();
  nextWps[index] = {
    ...cur,
    tangent_rad: nextTangentRad,
    tangent_strength: nextStrength,
  };
  return {...prev, waypoints: nextWps};
}

export function applyHeadingDrag(
  prev: SpatialPathSpec,
  index: number,
  displayPt: {x_m: number; y_m: number},
  alliance: Alliance,
  flip: AllianceFlip,
  angleSnap: boolean,
): SpatialPathSpec {
  const cur = prev.waypoints[index];
  if (!cur) return prev;
  const wpDisplay = transformPointForAlliance(cur.x_m, cur.y_m, alliance, flip);
  const displayAngle = snapAngleRad(
    Math.atan2(displayPt.y_m - wpDisplay.y_m, displayPt.x_m - wpDisplay.x_m),
    angleSnap,
  );
  const blueAngle = transformAngleForAlliance(displayAngle, alliance, flip);
  const nextHeadingRad = Number(wrapAngleRad(blueAngle).toFixed(4));
  if (cur.heading_rad === nextHeadingRad) return prev;
  const nextWps = prev.waypoints.slice();
  nextWps[index] = {...cur, heading_rad: nextHeadingRad};
  return {...prev, waypoints: nextWps};
}

const DEFAULT_PLACED_OBSTACLE_RADIUS_M = 0.4;

export function applyPlacementTool(params: {
  tool: ToolMode;
  spec: SpatialPathSpec;
  bluePt: {x_m: number; y_m: number};
  displayPt: {x_m: number; y_m: number};
  field: FieldDimensions;
  evaluation: EvaluateSuccessResponse | null;
  defaultActionName: string;
}): {nextSpec: SpatialPathSpec; selection: Selection} | null {
  const {
    tool,
    spec,
    bluePt,
    displayPt,
    field,
    evaluation,
    defaultActionName,
  } = params;
  if (tool === 'add_waypoint') {
    const nextIdx = spec.waypoints.length;
    return {
      nextSpec: {
        ...spec,
        waypoints: [
          ...spec.waypoints,
          {x_m: bluePt.x_m, y_m: bluePt.y_m, heading_rad: 0},
        ],
      },
      selection: {kind: 'waypoint', index: nextIdx},
    };
  }
  if (tool === 'insert_waypoint') {
    const afterIdx = findInsertAfterIndex(spec.waypoints, bluePt);
    const {nextSpec, insertedIndex} = insertWaypointAfter(
      spec,
      afterIdx,
      bluePt,
    );
    return {nextSpec, selection: {kind: 'waypoint', index: insertedIndex}};
  }
  if (tool === 'add_obstacle') {
    const nextIdx = spec.obstacles.length;
    return {
      nextSpec: {
        ...spec,
        obstacles: [
          ...spec.obstacles,
          {
            name: `obstacle_${nextIdx + 1}`,
            x_m: bluePt.x_m,
            y_m: bluePt.y_m,
            radius_m: DEFAULT_PLACED_OBSTACLE_RADIUS_M,
          },
        ],
      },
      selection: {kind: 'obstacle', index: nextIdx},
    };
  }
  if (tool === 'add_gate') {
    const {gate, index} = buildPlacedGate(spec, bluePt, field);
    return {
      nextSpec: {...spec, gates: [...(spec.gates ?? []), gate]},
      selection: {kind: 'gate', index},
    };
  }
  if (tool === 'add_zone') {
    const {nextSpec, index} = buildPlacedZone(spec, displayPt, evaluation);
    return {nextSpec, selection: {kind: 'zone', index}};
  }
  if (tool === 'add_event') {
    const samples = evaluation?.samples ?? [];
    const nearestS = nearestArcLengthForPoint(
      samples,
      displayPt.x_m,
      displayPt.y_m,
    );
    const newEvent: SpatialEventMarker = {
      name: `event_${spec.events.length + 1}`,
      s_m: Number(nearestS.toFixed(2)),
      action: defaultActionName || 'intake_on',
    };
    const {events, index} = insertEventSorted(spec.events, newEvent);
    return {nextSpec: {...spec, events}, selection: {kind: 'event', index}};
  }
  return null;
}

export function applyObstacleDrag(
  prev: SpatialPathSpec,
  index: number,
  bluePt: {x_m: number; y_m: number},
): SpatialPathSpec {
  const cur = prev.obstacles[index];
  if (!cur || (cur.x_m === bluePt.x_m && cur.y_m === bluePt.y_m)) return prev;
  const nextObs = prev.obstacles.slice();
  nextObs[index] = {...cur, x_m: bluePt.x_m, y_m: bluePt.y_m};
  return {...prev, obstacles: nextObs};
}
