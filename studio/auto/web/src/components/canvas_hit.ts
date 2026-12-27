// Pure hit-testing, mid-path segment insertion lookup, and snap helpers for
// `FieldCanvas`. Zero React or DOM dependencies so geometry interactions are
// directly unit-testable.

import {
  type CanvasProjection,
  clamp,
  clampToField,
  effectiveWaypointTangent,
  fieldToCanvas,
  sampleAtArcLength,
  snapToGrid,
  transformAngleForAlliance,
  transformPointForAlliance,
} from '../field_math';
import {resolveEventMarkers} from '../path_helpers';
import type {
  Alliance,
  AllianceFlip,
  EvaluatedSample,
  EvaluateSuccessResponse,
  FieldDimensions,
  GridSnapM,
  Selection,
  SpatialPathSpec,
  SpatialWaypoint,
} from '../types';

import {computeGateLaneGeometry, pointInConvexQuad} from './canvas_geometry';

export const WAYPOINT_HEADING_SELECTED_LEN_PX = 26;
export const WAYPOINT_HEADING_UNSELECTED_LEN_PX = 18;
export const TANGENT_HANDLE_SCALE = 0.55;
export const TANGENT_HANDLE_MIN_LEN_PX = 42;
export const TANGENT_HANDLE_MAX_LEN_PX = 96;

const HANDLE_HIT_RADIUS_PX = 13;
const HEADING_HIT_RADIUS_PX = 12;
const WAYPOINT_HIT_RADIUS_PX = 15;
const EVENT_HIT_RADIUS_PX = 15;
const GATE_HANDLE_HIT_RADIUS_PX = 14;
const ZONE_HANDLE_HIT_RADIUS_PX = 13;
const MIN_OBSTACLE_HIT_RADIUS_PX = 12;
const PATH_SCRUB_HIT_RADIUS_PX = 18;
const FIELD_MARGIN_M = 0.1;
const MIN_SEGMENT_LEN2_M2 = 1e-12;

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

function reversePaintIndices(
  length: number,
  selectedIndex: number | null,
): number[] {
  const order: number[] = [];
  if (selectedIndex !== null && selectedIndex >= 0 && selectedIndex < length) {
    order.push(selectedIndex);
  }
  for (let i = length - 1; i >= 0; i--) {
    if (i !== selectedIndex) order.push(i);
  }
  return order;
}

function nearestPointOnEvaluatedSegments(
  samples: readonly EvaluatedSample[],
  x_m: number,
  y_m: number,
): {s_m: number; x_m: number; y_m: number} | null {
  if (samples.length === 0) return null;
  if (samples.length === 1) {
    return {s_m: samples[0].s_m, x_m: samples[0].x_m, y_m: samples[0].y_m};
  }
  let bestD2 = Infinity;
  let best = {s_m: samples[0].s_m, x_m: samples[0].x_m, y_m: samples[0].y_m};
  for (let i = 0; i < samples.length - 1; i++) {
    const a = samples[i];
    const b = samples[i + 1];
    const dx = b.x_m - a.x_m;
    const dy = b.y_m - a.y_m;
    const len2 = dx * dx + dy * dy;
    const t =
      len2 > MIN_SEGMENT_LEN2_M2
        ? clamp(((x_m - a.x_m) * dx + (y_m - a.y_m) * dy) / len2, 0, 1)
        : 0;
    const px = a.x_m + dx * t;
    const py = a.y_m + dy * t;
    const d2 = (x_m - px) * (x_m - px) + (y_m - py) * (y_m - py);
    if (d2 < bestD2) {
      bestD2 = d2;
      best = {s_m: a.s_m + (b.s_m - a.s_m) * t, x_m: px, y_m: py};
    }
  }
  return best;
}

export function snapBluePoint(
  displayPt: {x_m: number; y_m: number},
  alliance: Alliance,
  flip: AllianceFlip,
  field: FieldDimensions,
  gridSnapM: GridSnapM,
): {x_m: number; y_m: number} {
  const snappedDisplayX = clampToField(
    snapToGrid(displayPt.x_m, gridSnapM),
    field.length_m,
    FIELD_MARGIN_M,
  );
  const snappedDisplayY = clampToField(
    snapToGrid(displayPt.y_m, gridSnapM),
    field.width_m,
    FIELD_MARGIN_M,
  );
  const blue = transformPointForAlliance(
    snappedDisplayX,
    snappedDisplayY,
    alliance,
    flip,
  );
  return {
    x_m: Number(blue.x_m.toFixed(3)),
    y_m: Number(blue.y_m.toFixed(3)),
  };
}

function hitTestGateHandles(
  px: number,
  py: number,
  proj: CanvasProjection,
  gates: readonly NonNullable<SpatialPathSpec['gates']>[number][],
  indices: readonly number[],
  alliance: Alliance,
  flip: AllianceFlip,
): CanvasHitResult | null {
  for (const i of indices) {
    const geom = computeGateLaneGeometry(gates[i], alliance, flip);
    if (!geom) continue;
    const cEntry = fieldToCanvas(geom.entry.x_m, geom.entry.y_m, proj);
    const cExit = fieldToCanvas(geom.exit.x_m, geom.exit.y_m, proj);
    const dEntry = Math.hypot(px - cEntry.x, py - cEntry.y);
    const dExit = Math.hypot(px - cExit.x, py - cExit.y);
    const hitEntry = dEntry <= GATE_HANDLE_HIT_RADIUS_PX;
    const hitExit = dExit <= GATE_HANDLE_HIT_RADIUS_PX;
    if (hitEntry && hitExit) {
      return dEntry <= dExit
        ? {kind: 'gate_entry', index: i}
        : {kind: 'gate_exit', index: i};
    }
    if (hitEntry) return {kind: 'gate_entry', index: i};
    if (hitExit) return {kind: 'gate_exit', index: i};
  }
  return null;
}

function hitTestZoneHandles(
  px: number,
  py: number,
  proj: CanvasProjection,
  spec: SpatialPathSpec,
  samples: readonly EvaluatedSample[],
  indices: readonly number[],
): CanvasHitResult | null {
  if (samples.length < 2) return null;
  for (const i of indices) {
    const z = spec.zones[i];
    const spStart = sampleAtArcLength(samples, z.s_start_m);
    const spEnd = sampleAtArcLength(samples, z.s_end_m);
    const dStart = spStart
      ? Math.hypot(
          px - fieldToCanvas(spStart.x_m, spStart.y_m, proj).x,
          py - fieldToCanvas(spStart.x_m, spStart.y_m, proj).y,
        )
      : Infinity;
    const dEnd = spEnd
      ? Math.hypot(
          px - fieldToCanvas(spEnd.x_m, spEnd.y_m, proj).x,
          py - fieldToCanvas(spEnd.x_m, spEnd.y_m, proj).y,
        )
      : Infinity;
    const hitStart = dStart <= ZONE_HANDLE_HIT_RADIUS_PX;
    const hitEnd = dEnd <= ZONE_HANDLE_HIT_RADIUS_PX;
    if (hitStart && hitEnd) {
      return dStart <= dEnd
        ? {kind: 'zone_start', index: i}
        : {kind: 'zone_end', index: i};
    }
    if (hitStart) return {kind: 'zone_start', index: i};
    if (hitEnd) return {kind: 'zone_end', index: i};
  }
  return null;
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
    selection,
    isViewerMode,
  } = params;

  const gates = spec.gates ?? [];
  const samples = evaluation?.samples ?? [];

  // 1. Edit handles of the CURRENTLY SELECTED entity only (desktop mode),
  //    so unselected zone/gate handles never shadow waypoints drawn on top.
  if (!isViewerMode) {
    if (selection?.kind === 'waypoint' && spec.waypoints[selection.index]) {
      const i = selection.index;
      const wp = spec.waypoints[i];
      const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, flip);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const tang = effectiveWaypointTangent(spec.waypoints, i);
      const tangAngle = transformAngleForAlliance(
        tang.angleRad,
        alliance,
        flip,
      );
      const hLen = clamp(
        tang.strengthM * proj.scale * TANGENT_HANDLE_SCALE,
        TANGENT_HANDLE_MIN_LEN_PX,
        TANGENT_HANDLE_MAX_LEN_PX,
      );
      const outX = c.x + Math.cos(tangAngle) * hLen;
      const outY = c.y - Math.sin(tangAngle) * hLen;
      const inX = c.x - Math.cos(tangAngle) * hLen;
      const inY = c.y + Math.sin(tangAngle) * hLen;
      const heading = transformAngleForAlliance(wp.heading_rad, alliance, flip);
      const headX = c.x + Math.cos(heading) * WAYPOINT_HEADING_SELECTED_LEN_PX;
      const headY = c.y - Math.sin(heading) * WAYPOINT_HEADING_SELECTED_LEN_PX;

      // Pick the closest handle center when tangent and heading radii overlap.
      const candidates: Array<{dist: number; result: CanvasHitResult}> = [];
      const dOut = Math.hypot(px - outX, py - outY);
      if (dOut <= HANDLE_HIT_RADIUS_PX) {
        candidates.push({dist: dOut, result: {kind: 'tangent', index: i, sign: 1}});
      }
      const dIn = Math.hypot(px - inX, py - inY);
      if (dIn <= HANDLE_HIT_RADIUS_PX) {
        candidates.push({dist: dIn, result: {kind: 'tangent', index: i, sign: -1}});
      }
      const dHead = Math.hypot(px - headX, py - headY);
      if (dHead <= HEADING_HIT_RADIUS_PX) {
        candidates.push({dist: dHead, result: {kind: 'heading', index: i}});
      }
      if (candidates.length > 0) {
        candidates.sort((a, b) => a.dist - b.dist);
        return candidates[0].result;
      }
    }

    if (selection?.kind === 'gate' && selection.index < gates.length) {
      const hitSelGate = hitTestGateHandles(
        px,
        py,
        proj,
        gates,
        [selection.index],
        alliance,
        flip,
      );
      if (hitSelGate) return hitSelGate;
    }

    if (selection?.kind === 'zone' && selection.index < spec.zones.length) {
      const hitSelZone = hitTestZoneHandles(
        px,
        py,
        proj,
        spec,
        samples,
        [selection.index],
      );
      if (hitSelZone) return hitSelZone;
    }
  }

  // 2. Waypoints (topmost visual layer: reverse paint order, selected first).
  const wpOrder = reversePaintIndices(
    spec.waypoints.length,
    selection?.kind === 'waypoint' ? selection.index : null,
  );
  for (const i of wpOrder) {
    const wp = spec.waypoints[i];
    const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    if (Math.hypot(px - c.x, py - c.y) <= WAYPOINT_HIT_RADIUS_PX) {
      return {kind: 'waypoint', index: i};
    }
  }

  // 3. Spatial event markers (reverse paint order, selected first).
  const markers = resolveEventMarkers(spec.events, evaluation);
  const selectedMarkerPos =
    selection?.kind === 'event'
      ? markers.findIndex(m => m.specIndex === selection.index)
      : -1;
  const eventOrder = reversePaintIndices(
    markers.length,
    selectedMarkerPos >= 0 ? selectedMarkerPos : null,
  );
  for (const pos of eventOrder) {
    const m = markers[pos];
    const c = fieldToCanvas(m.x_m, m.y_m, proj);
    if (Math.hypot(px - c.x, py - c.y) <= EVENT_HIT_RADIUS_PX) {
      return {kind: 'event', index: m.specIndex, s_m: m.s_m};
    }
  }

  // 4. Obstacles (reverse paint order, selected first).
  const obsOrder = reversePaintIndices(
    spec.obstacles.length,
    selection?.kind === 'obstacle' ? selection.index : null,
  );
  for (const i of obsOrder) {
    const obs = spec.obstacles[i];
    const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const rPx = Math.max(MIN_OBSTACLE_HIT_RADIUS_PX, obs.radius_m * proj.scale);
    if (Math.hypot(px - c.x, py - c.y) <= rPx) {
      return {kind: 'obstacle', index: i};
    }
  }

  // 5. Gate handles (unselected) & gate lane interiors (reverse paint order).
  if (gates.length > 0) {
    const gateOrder = reversePaintIndices(
      gates.length,
      selection?.kind === 'gate' ? selection.index : null,
    );
    const unselectedGateIndices =
      selection?.kind === 'gate' && !isViewerMode
        ? gateOrder.filter(i => i !== selection.index)
        : gateOrder;
    const hitGateHandle = hitTestGateHandles(
      px,
      py,
      proj,
      gates,
      unselectedGateIndices,
      alliance,
      flip,
    );
    if (hitGateHandle) return hitGateHandle;

    for (const i of gateOrder) {
      const geom = computeGateLaneGeometry(gates[i], alliance, flip);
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
  }

  // 6. Unselected zone handles along evaluated path (reverse paint order).
  if (spec.zones.length > 0 && samples.length >= 2) {
    const zoneOrder = reversePaintIndices(
      spec.zones.length,
      selection?.kind === 'zone' ? selection.index : null,
    );
    const unselectedZoneIndices =
      selection?.kind === 'zone' && !isViewerMode
        ? zoneOrder.filter(i => i !== selection.index)
        : zoneOrder;
    const hitZone = hitTestZoneHandles(
      px,
      py,
      proj,
      spec,
      samples,
      unselectedZoneIndices,
    );
    if (hitZone) return hitZone;
  }

  // 7. Click near evaluated path segments scrubs ghost position smoothly even
  //    at sparse spacings when zoomed in.
  const near = nearestPointOnEvaluatedSegments(
    samples,
    displayPt.x_m,
    displayPt.y_m,
  );
  if (near) {
    const nc = fieldToCanvas(near.x_m, near.y_m, proj);
    if (Math.hypot(px - nc.x, py - nc.y) <= PATH_SCRUB_HIT_RADIUS_PX) {
      return {kind: 'path', s_m: near.s_m};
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
