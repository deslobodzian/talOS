// Pure hit-testing, mid-path segment insertion lookup, and snap helpers for
// `FieldCanvas`. Zero React or DOM dependencies so geometry interactions are
// directly unit-testable.

import {
  type CanvasProjection,
  clamp,
  effectiveWaypointTangent,
  fieldToCanvas,
  nearestArcLengthForPoint,
  sampleAtArcLength,
  snapToGrid,
  transformAngleForAlliance,
  transformPointForAlliance,
} from '../field_math';
import {resolveEventMarkers} from '../path_helpers';
import type {
  Alliance,
  AllianceFlip,
  EvaluateSuccessResponse,
  FieldDimensions,
  GridSnapM,
  Selection,
  SpatialPathSpec,
  SpatialWaypoint,
} from '../types';

import {computeGateLaneGeometry, pointInConvexQuad} from './canvas_geometry';

const HANDLE_HIT_RADIUS_PX = 13;
const HEADING_HIT_RADIUS_PX = 12;
const WAYPOINT_HIT_RADIUS_PX = 15;
const EVENT_HIT_RADIUS_PX = 15;
const GATE_HANDLE_HIT_RADIUS_PX = 14;
const ZONE_HANDLE_HIT_RADIUS_PX = 13;
const PATH_SCRUB_HIT_RADIUS_PX = 18;
const FIELD_MARGIN_M = 0.1;

export type CanvasHitResult =
  | {kind: 'tangent'; index: number; sign: 1 | -1}
  | {kind: 'heading'; index: number}
  | {kind: 'gate_entry'; index: number}
  | {kind: 'gate_exit'; index: number}
  | {kind: 'gate_body'; index: number}
  | {kind: 'zone_start'; index: number}
  | {kind: 'zone_end'; index: number}
  | {kind: 'waypoint'; index: number}
  | {kind: 'event'; index: number; s_m: number}
  | {kind: 'obstacle'; index: number}
  | {kind: 'path'; s_m: number}
  | {kind: 'none'};

export function snapBluePoint(
  displayPt: {x_m: number; y_m: number},
  alliance: Alliance,
  flip: AllianceFlip,
  field: FieldDimensions,
  gridSnapM: GridSnapM,
): {x_m: number; y_m: number} {
  const snappedDisplayX = clamp(
    snapToGrid(displayPt.x_m, gridSnapM),
    FIELD_MARGIN_M,
    field.length_m - FIELD_MARGIN_M,
  );
  const snappedDisplayY = clamp(
    snapToGrid(displayPt.y_m, gridSnapM),
    FIELD_MARGIN_M,
    field.width_m - FIELD_MARGIN_M,
  );
  const blue = transformPointForAlliance(
    snappedDisplayX,
    snappedDisplayY,
    alliance,
    field,
    flip,
  );
  return {
    x_m: Number(blue.x_m.toFixed(3)),
    y_m: Number(blue.y_m.toFixed(3)),
  };
}

export function hitTestFieldCanvas(params: {
  px: number;
  py: number;
  displayPt: {x_m: number; y_m: number};
  proj: CanvasProjection;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  alliance: Alliance;
  flip: AllianceFlip;
  field: FieldDimensions;
  selection: Selection;
  isViewerMode: boolean;
}): CanvasHitResult {
  const {
    px,
    py,
    displayPt,
    proj,
    spec,
    evaluation,
    alliance,
    flip,
    field,
    selection,
    isViewerMode,
  } = params;

  // 1. Selected waypoint tangent & heading handles (desktop only).
  if (
    !isViewerMode &&
    selection?.kind === 'waypoint' &&
    spec.waypoints[selection.index]
  ) {
    const i = selection.index;
    const wp = spec.waypoints[i];
    const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const tang = effectiveWaypointTangent(spec.waypoints, i);
    const tangAngle = transformAngleForAlliance(tang.angleRad, alliance, flip);
    const hLen = clamp(tang.strengthM * proj.scale * 0.55, 24, 90);
    const outX = c.x + Math.cos(tangAngle) * hLen;
    const outY = c.y - Math.sin(tangAngle) * hLen;
    const inX = c.x - Math.cos(tangAngle) * hLen;
    const inY = c.y + Math.sin(tangAngle) * hLen;

    if (Math.hypot(px - outX, py - outY) <= HANDLE_HIT_RADIUS_PX) {
      return {kind: 'tangent', index: i, sign: 1};
    }
    if (Math.hypot(px - inX, py - inY) <= HANDLE_HIT_RADIUS_PX) {
      return {kind: 'tangent', index: i, sign: -1};
    }
    const heading = transformAngleForAlliance(wp.heading_rad, alliance, flip);
    const headX = c.x + Math.cos(heading) * 26;
    const headY = c.y - Math.sin(heading) * 26;
    if (Math.hypot(px - headX, py - headY) <= HEADING_HIT_RADIUS_PX) {
      return {kind: 'heading', index: i};
    }
  }

  // 1b. Gate entry/exit handles (selected gate first, then all gates).
  const gates = spec.gates ?? [];
  if (gates.length > 0) {
    const gateOrder: number[] = [];
    if (selection?.kind === 'gate' && selection.index < gates.length) {
      gateOrder.push(selection.index);
    }
    for (let i = 0; i < gates.length; i++) {
      if (i !== (selection?.kind === 'gate' ? selection.index : -1)) {
        gateOrder.push(i);
      }
    }
    for (const i of gateOrder) {
      const geom = computeGateLaneGeometry(gates[i], alliance, field, flip);
      if (!geom) continue;
      const cEntry = fieldToCanvas(geom.entry.x_m, geom.entry.y_m, proj);
      const cExit = fieldToCanvas(geom.exit.x_m, geom.exit.y_m, proj);
      if (Math.hypot(px - cEntry.x, py - cEntry.y) <= GATE_HANDLE_HIT_RADIUS_PX) {
        return {kind: 'gate_entry', index: i};
      }
      if (Math.hypot(px - cExit.x, py - cExit.y) <= GATE_HANDLE_HIT_RADIUS_PX) {
        return {kind: 'gate_exit', index: i};
      }
    }
  }

  // 1c. Draggable Zone start/end handles along evaluated path.
  const samples = evaluation?.samples ?? [];
  if (spec.zones.length > 0 && samples.length >= 2) {
    const zoneOrder: number[] = [];
    if (selection?.kind === 'zone' && selection.index < spec.zones.length) {
      zoneOrder.push(selection.index);
    }
    for (let i = 0; i < spec.zones.length; i++) {
      if (i !== (selection?.kind === 'zone' ? selection.index : -1)) {
        zoneOrder.push(i);
      }
    }
    for (const i of zoneOrder) {
      const z = spec.zones[i];
      const spStart = sampleAtArcLength(samples, z.s_start_m);
      const spEnd = sampleAtArcLength(samples, z.s_end_m);
      if (spStart) {
        const c = fieldToCanvas(spStart.x_m, spStart.y_m, proj);
        if (Math.hypot(px - c.x, py - c.y) <= ZONE_HANDLE_HIT_RADIUS_PX) {
          return {kind: 'zone_start', index: i};
        }
      }
      if (spEnd) {
        const c = fieldToCanvas(spEnd.x_m, spEnd.y_m, proj);
        if (Math.hypot(px - c.x, py - c.y) <= ZONE_HANDLE_HIT_RADIUS_PX) {
          return {kind: 'zone_end', index: i};
        }
      }
    }
  }

  // 2. Waypoints.
  for (let i = 0; i < spec.waypoints.length; i++) {
    const wp = spec.waypoints[i];
    const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    if (Math.hypot(px - c.x, py - c.y) <= WAYPOINT_HIT_RADIUS_PX) {
      return {kind: 'waypoint', index: i};
    }
  }

  // 3. Draggable spatial event markers (matched to `spec.events` index).
  const markers = resolveEventMarkers(spec.events, evaluation);
  for (const m of markers) {
    const c = fieldToCanvas(m.x_m, m.y_m, proj);
    if (Math.hypot(px - c.x, py - c.y) <= EVENT_HIT_RADIUS_PX) {
      return {kind: 'event', index: m.specIndex, s_m: m.s_m};
    }
  }

  // 4. Obstacles.
  for (let i = 0; i < spec.obstacles.length; i++) {
    const obs = spec.obstacles[i];
    const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const rPx = Math.max(12, obs.radius_m * proj.scale);
    if (Math.hypot(px - c.x, py - c.y) <= rPx) {
      return {kind: 'obstacle', index: i};
    }
  }

  // 4b. Gate lane interior (select or drag whole gate).
  for (let i = 0; i < gates.length; i++) {
    const geom = computeGateLaneGeometry(gates[i], alliance, field, flip);
    if (!geom) continue;
    const quad = [
      geom.entry_left,
      geom.exit_left,
      geom.exit_right,
      geom.entry_right,
    ] as const;
    if (pointInConvexQuad(displayPt, quad)) {
      return {kind: 'gate_body', index: i};
    }
  }

  // 5. Click near evaluated path scrubs ghost position.
  if (samples.length > 0) {
    const nearestS = nearestArcLengthForPoint(
      samples,
      displayPt.x_m,
      displayPt.y_m,
    );
    const nearSample = sampleAtArcLength(samples, nearestS);
    if (nearSample) {
      const nc = fieldToCanvas(nearSample.x_m, nearSample.y_m, proj);
      if (Math.hypot(px - nc.x, py - nc.y) <= PATH_SCRUB_HIT_RADIUS_PX) {
        return {kind: 'path', s_m: nearestS};
      }
    }
  }

  return {kind: 'none'};
}

// Finds which waypoint segment `[i, i + 1]` is closest to a clicked point so
// mid-path waypoint insertion lands in the exact right spline span.
export function findInsertAfterIndex(
  waypoints: readonly SpatialWaypoint[],
  bluePt: {x_m: number; y_m: number},
): number {
  if (waypoints.length <= 1) return 0;
  let bestIdx = 0;
  let bestD2 = Infinity;
  for (let i = 0; i < waypoints.length - 1; i++) {
    const a = waypoints[i];
    const b = waypoints[i + 1];
    const dx = b.x_m - a.x_m;
    const dy = b.y_m - a.y_m;
    const len2 = dx * dx + dy * dy;
    const t =
      len2 > 1e-9
        ? clamp(((bluePt.x_m - a.x_m) * dx + (bluePt.y_m - a.y_m) * dy) / len2, 0, 1)
        : 0;
    const projX = a.x_m + dx * t;
    const projY = a.y_m + dy * t;
    const d2 = (bluePt.x_m - projX) ** 2 + (bluePt.y_m - projY) ** 2;
    if (d2 < bestD2) {
      bestD2 = d2;
      bestIdx = i;
    }
  }
  return bestIdx;
}
