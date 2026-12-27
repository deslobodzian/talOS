// Canvas 2D overlay renderers for field keep-outs, true variable-width corridor
// ribbons + draggable zone handles, swept rectangular bumper envelopes with
// collision/low-clearance highlights, solid MPCC rollout tracks, and
// field-anchored spatial gates (REQ-DEV-51, REQ-DEV-57).

import {
  type CanvasProjection,
  computeFootprintCorners2D,
  fieldToCanvas,
  RAD_TO_DEG,
  sampleAtArcLength,
  wrapAngleRad,
} from '../field_math';
import type {
  Alliance,
  AllianceFlip,
  EvaluatedSample,
  FieldKeepout,
  GateTraversal,
  RolloutSuccessResponse,
  Selection,
  SpatialPathSpec,
  WallClearanceEvaluation,
} from '../types';
import {formatStructureName} from '../path_helpers';
import {type CanvasPalette, drawLabel, type LabelBox} from './canvas_field';
import {
  type BumperClearanceStatus,
  classifyTrackSampleStatus,
  computeCorridorRibbonPolygon,
  computeEnvelopeOutline,
  computeGateLaneGeometry,
  computeSweptBumperEnvelope,
  type EnvelopeOutlineEdge,
  keepoutToPolygonPoints,
  type Point2D,
  polygonCentroid,
  sliceCorridorRibbon,
  type SweptBumperEnvelope,
} from './canvas_geometry';

const STALE_OVERLAY_ALPHA = 0.35;
const ROLLOUT_LOADING_ALPHA = 0.45;
const KEEPOUT_HATCH_STEP_PX = 10;
const GATE_HANDLE_RADIUS_PX = 6.5;
const GATE_HANDLE_SELECTED_RADIUS_PX = 8;
const GATE_HEADING_TICK_PX = 14;
const GATE_ARROW_HEAD_PX = 8;
const ZONE_HANDLE_RADIUS_PX = 6;
const ZONE_HANDLE_SELECTED_RADIUS_PX = 7.5;
const CM_PER_M = 100;

function traceFieldPolygon(
  ctx: CanvasRenderingContext2D,
  pts: readonly Point2D[],
  proj: CanvasProjection,
): void {
  if (pts.length < 3) return;
  ctx.beginPath();
  appendFieldPolygon(ctx, pts, proj);
}

function appendFieldPolygon(
  ctx: CanvasRenderingContext2D,
  pts: readonly Point2D[],
  proj: CanvasProjection,
): void {
  pts.forEach((p, idx) => {
    const c = fieldToCanvas(p.x_m, p.y_m, proj);
    if (idx === 0) ctx.moveTo(c.x, c.y);
    else ctx.lineTo(c.x, c.y);
  });
  ctx.closePath();
}

interface SweptShape {
  segments: SweptBumperEnvelope['segments'];
  outline: EnvelopeOutlineEdge[];
  lengthM: number;
  widthM: number;
  wallClearance: WallClearanceEvaluation | null;
}

// The canvas redraws on every scrub tick and pointer move, but the shape only
// changes with a new evaluation.
const sweptShapeCache = new WeakMap<object, SweptShape>();

function sweptShape(
  track: Parameters<typeof computeSweptBumperEnvelope>[0],
  lengthM: number,
  widthM: number,
  wallClearance: WallClearanceEvaluation | null,
): SweptShape {
  const hit = sweptShapeCache.get(track);
  if (
    hit &&
    hit.lengthM === lengthM &&
    hit.widthM === widthM &&
    hit.wallClearance === wallClearance
  ) {
    return hit;
  }
  const {segments} = computeSweptBumperEnvelope(
    track,
    lengthM,
    widthM,
    wallClearance,
  );
  const outline = computeEnvelopeOutline(segments);
  const shape = {segments, outline, lengthM, widthM, wallClearance};
  sweptShapeCache.set(track, shape);
  return shape;
}

// Draws architectural field-frame keep-out structures (boxes and
// polygons) with crisp diagonal hatching and labels. Keep-outs remain in their
// native field-frame coordinates to align 1:1 with `fieldImage`,
// evaluated/rollout samples, and `wall_clearance.worst_pose` on both alliances.
export function drawFieldKeepouts(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  keepouts: readonly FieldKeepout[];
  wallClearance?: WallClearanceEvaluation | null;
  viewportWidth?: number;
  viewportHeight?: number;
  placedLabels: LabelBox[];
}): void {
  const {
    ctx,
    proj,
    pal,
    keepouts,
    wallClearance,
    viewportWidth,
    viewportHeight,
    placedLabels,
  } = params;
  if (keepouts.length === 0) return;

  for (const ko of keepouts) {
    const pts = keepoutToPolygonPoints(ko);
    if (pts.length < 3) continue;

    let isOffending = false;
    let isCollided = false;
    if (wallClearance) {
      if (
        wallClearance.structure_name === ko.name &&
        (wallClearance.collided || wallClearance.below_margin)
      ) {
        isOffending = true;
        if (wallClearance.collided) isCollided = true;
      }
      for (const span of wallClearance.low_clearance_spans) {
        if (span.structure_name === ko.name) {
          isOffending = true;
          if (span.collided) isCollided = true;
        }
      }
    }

    const canvasPts = pts.map(p => fieldToCanvas(p.x_m, p.y_m, proj));
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const c of canvasPts) {
      if (c.x < minX) minX = c.x;
      if (c.x > maxX) maxX = c.x;
      if (c.y < minY) minY = c.y;
      if (c.y > maxY) maxY = c.y;
    }
    if (
      !Number.isFinite(minX) ||
      !Number.isFinite(maxX) ||
      !Number.isFinite(minY) ||
      !Number.isFinite(maxY)
    ) {
      continue;
    }

    ctx.save();
    traceFieldPolygon(ctx, pts, proj);
    ctx.fillStyle = isCollided
      ? pal.envelopeErrorFill
      : isOffending
        ? pal.envelopeWarnFill
        : pal.keepoutFill;
    ctx.fill();

    // Clip architectural diagonal hatch inside the keep-out footprint, clamped
    // to visible canvas bounds so huge zoomed-in boxes stay bounded.
    ctx.save();
    ctx.clip();
    ctx.strokeStyle = isCollided
      ? pal.envelopeErrorStroke
      : isOffending
        ? pal.envelopeWarnStroke
        : pal.keepoutHatch;
    ctx.lineWidth = 1;
    const clampMinX =
      viewportWidth !== undefined && Number.isFinite(viewportWidth)
        ? Math.max(minX, 0)
        : minX;
    const clampMaxX =
      viewportWidth !== undefined && Number.isFinite(viewportWidth)
        ? Math.min(maxX, viewportWidth)
        : maxX;
    const clampMinY =
      viewportHeight !== undefined && Number.isFinite(viewportHeight)
        ? Math.max(minY, 0)
        : minY;
    const clampMaxY =
      viewportHeight !== undefined && Number.isFinite(viewportHeight)
        ? Math.min(maxY, viewportHeight)
        : maxY;
    if (clampMaxX > clampMinX && clampMaxY > clampMinY) {
      const spanY = clampMaxY - clampMinY;
      const startX =
        Math.floor((clampMinX - spanY) / KEEPOUT_HATCH_STEP_PX) *
        KEEPOUT_HATCH_STEP_PX;
      ctx.beginPath();
      for (
        let x = startX;
        x <= clampMaxX + spanY;
        x += KEEPOUT_HATCH_STEP_PX
      ) {
        ctx.moveTo(x, clampMinY);
        ctx.lineTo(x + spanY, clampMaxY);
      }
      ctx.stroke();
    }
    ctx.restore();

    traceFieldPolygon(ctx, pts, proj);
    ctx.strokeStyle = isCollided
      ? pal.envelopeErrorStroke
      : isOffending
        ? pal.envelopeWarnStroke
        : pal.keepoutStroke;
    ctx.lineWidth = isOffending ? 2.25 : 1.5;
    ctx.stroke();
    ctx.restore();

    // The field art already shows what these are; name one only when it is the
    // problem.
    if (ko.name && isOffending) {
      const center = polygonCentroid(pts);
      const cc = fieldToCanvas(center.x_m, center.y_m, proj);
      drawLabel(
        ctx,
        pal,
        formatStructureName(ko.name),
        cc.x,
        cc.y + 4,
        isCollided ? pal.envelopeErrorStroke : pal.envelopeWarnStroke,
        'center',
        placedLabels,
      );
    }
  }
}

// Draws the real variable-width corridor as a filled polygon ribbon using
// per-sample `corridor_left_m` and `corridor_right_m` (with zone & waypoint
// fallback), plus highlighted zone slices and draggable start/end handles.
export function drawVariableCorridorAndZones(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  spec: SpatialPathSpec;
  samples: readonly EvaluatedSample[];
  selection: Selection;
  isEvalStale: boolean;
  placedLabels: LabelBox[];
}): void {
  const {
    ctx,
    proj,
    pal,
    spec,
    samples,
    selection,
    isEvalStale,
    placedLabels,
  } = params;
  if (samples.length < 2) return;

  const ribbon = computeCorridorRibbonPolygon(spec, samples);
  if (ribbon.left.length >= 2) {
    ctx.save();
    if (isEvalStale) ctx.globalAlpha = STALE_OVERLAY_ALPHA;
    const poly = [...ribbon.left, ...ribbon.right.slice().reverse()];
    traceFieldPolygon(ctx, poly, proj);
    ctx.fillStyle = pal.corridor;
    ctx.fill();

    // Crisp left & right boundary walls so asymmetric / narrow corridors show clearly.
    ctx.strokeStyle = pal.corridorStroke;
    ctx.lineWidth = 1.25;
    for (const edge of [ribbon.left, ribbon.right]) {
      ctx.beginPath();
      edge.forEach((p, idx) => {
        const c = fieldToCanvas(p.x_m, p.y_m, proj);
        if (idx === 0) ctx.moveTo(c.x, c.y);
        else ctx.lineTo(c.x, c.y);
      });
      ctx.stroke();
    }
    ctx.restore();
  }

  // Highlight individual zones by slicing the already-computed ribbon, and draw
  // draggable start/end handles on path.
  for (let zi = 0; zi < spec.zones.length; zi++) {
    const z = spec.zones[zi];
    const isSel = selection?.kind === 'zone' && selection.index === zi;
    const slice = sliceCorridorRibbon(ribbon, samples, z.s_start_m, z.s_end_m);
    if (slice.left.length >= 2) {
      ctx.save();
      if (isEvalStale) ctx.globalAlpha = STALE_OVERLAY_ALPHA;
      const poly = [...slice.left, ...slice.right.slice().reverse()];
      traceFieldPolygon(ctx, poly, proj);
      ctx.fillStyle = pal.zoneFill;
      ctx.fill();
      ctx.strokeStyle = isSel ? pal.pathClamped : pal.zoneHandle;
      ctx.lineWidth = isSel ? 2 : 1.25;
      for (const edge of [slice.left, slice.right]) {
        ctx.beginPath();
        edge.forEach((p, idx) => {
          const c = fieldToCanvas(p.x_m, p.y_m, proj);
          if (idx === 0) ctx.moveTo(c.x, c.y);
          else ctx.lineTo(c.x, c.y);
        });
        ctx.stroke();
      }
      ctx.restore();
    }

    const startSp = sampleAtArcLength(samples, z.s_start_m);
    const endSp = sampleAtArcLength(samples, z.s_end_m);
    const midSp = sampleAtArcLength(samples, 0.5 * (z.s_start_m + z.s_end_m));
    const r = isSel ? ZONE_HANDLE_SELECTED_RADIUS_PX : ZONE_HANDLE_RADIUS_PX;

    for (const [sp, tag] of [
      [startSp, 'S'],
      [endSp, 'E'],
    ] as const) {
      if (!sp) continue;
      const c = fieldToCanvas(sp.x_m, sp.y_m, proj);
      ctx.save();
      ctx.fillStyle = isSel ? pal.pathClamped : pal.waypoint;
      ctx.strokeStyle = isSel ? pal.waypointSelected : pal.zoneHandle;
      ctx.lineWidth = isSel ? 2 : 1.5;
      ctx.beginPath();
      ctx.arc(c.x, c.y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = isSel ? pal.waypoint : pal.zoneHandle;
      ctx.font = `bold 8px ${pal.fontMono}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tag, c.x, c.y + 0.5);
      ctx.restore();
    }

    if (midSp) {
      const mc = fieldToCanvas(midSp.x_m, midSp.y_m, proj);
      const speedText =
        z.max_speed_mps !== undefined ? ` ${z.max_speed_mps.toFixed(1)}m/s` : '';
      drawLabel(
        ctx,
        pal,
        `${z.name}${speedText}`,
        mc.x,
        mc.y - 12,
        isSel ? pal.pathClamped : pal.zoneHandle,
        'center',
        placedLabels,
      );
    }
  }
}

// Draws the swept rectangular bumper envelope along the active track (MPCC
// rollout when available, else ideal path), coloring low-clearance spans amber
// and collisions red.
export function drawSweptBumperEnvelope(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  samples: readonly EvaluatedSample[];
  rollout: RolloutSuccessResponse | null;
  showRollout: boolean;
  footprintLengthM: number;
  footprintWidthM: number;
  wallClearance?: WallClearanceEvaluation | null;
  isEvalStale: boolean;
  isRolloutLoading?: boolean;
}): void {
  const {
    ctx,
    proj,
    pal,
    samples,
    rollout,
    showRollout,
    footprintLengthM,
    footprintWidthM,
    wallClearance,
    isEvalStale,
    isRolloutLoading = false,
  } = params;

  const useRollout = Boolean(showRollout && rollout && rollout.samples.length >= 2);
  const track = useRollout ? rollout!.samples : samples;
  if (track.length < 2) return;

  const {segments, outline} = sweptShape(
    track,
    footprintLengthM,
    footprintWidthM,
    wallClearance ?? null,
  );

  ctx.save();
  if (isEvalStale) {
    ctx.globalAlpha = STALE_OVERLAY_ALPHA;
  } else if (useRollout && isRolloutLoading) {
    ctx.globalAlpha = ROLLOUT_LOADING_ALPHA;
  }

  // One path per status: hulls share a winding, so the nonzero fill paints
  // their union once instead of darkening where consecutive poses overlap.
  for (const pass of ['clear', 'below_margin', 'collided'] as const) {
    ctx.beginPath();
    let any = false;
    for (const seg of segments) {
      if (seg.status !== pass || seg.hull.length < 3) continue;
      any = true;
      appendFieldPolygon(ctx, seg.hull, proj);
    }
    if (any) {
      ctx.fillStyle =
        pass === 'collided'
          ? pal.envelopeErrorFill
          : pass === 'below_margin'
            ? pal.envelopeWarnFill
            : pal.envelopeFill;
      ctx.fill();
    }

    ctx.beginPath();
    for (const edge of outline) {
      if (edge.status !== pass) continue;
      const p0 = fieldToCanvas(edge.a.x_m, edge.a.y_m, proj);
      const p1 = fieldToCanvas(edge.b.x_m, edge.b.y_m, proj);
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p1.x, p1.y);
    }
    ctx.lineCap = 'round';
    ctx.lineWidth = pass === 'clear' ? 1.25 : 2.25;
    ctx.strokeStyle =
      pass === 'collided'
        ? pal.envelopeErrorStroke
        : pass === 'below_margin'
          ? pal.envelopeWarnStroke
          : pal.envelopeStroke;
    ctx.stroke();
  }
  ctx.restore();
}

// Draws the solid closed-loop MPCC rollout track on top of the dashed ideal
// centerline, batching consecutive same-status runs for clean stroke joins.
export function drawRolloutTrack(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  rollout: RolloutSuccessResponse;
  isEvalStale: boolean;
  isRolloutLoading?: boolean;
}): void {
  const {
    ctx,
    proj,
    pal,
    rollout,
    isEvalStale,
    isRolloutLoading = false,
  } = params;
  const samples = rollout.samples;
  if (samples.length < 2) return;

  ctx.save();
  if (isEvalStale) {
    ctx.globalAlpha = STALE_OVERLAY_ALPHA;
  } else if (isRolloutLoading) {
    ctx.globalAlpha = ROLLOUT_LOADING_ALPHA;
  }
  ctx.setLineDash([]);
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.lineWidth = 2.75;

  const statusColor = (status: BumperClearanceStatus) =>
    status === 'collided'
      ? pal.rolloutError
      : status === 'below_margin'
        ? pal.rolloutWarn
        : pal.rolloutTrack;

  for (let i = 1; i < samples.length; ) {
    const color = statusColor(
      classifyTrackSampleStatus(i, samples[i], rollout.wall_clearance),
    );
    const p0 = fieldToCanvas(samples[i - 1].x_m, samples[i - 1].y_m, proj);
    ctx.strokeStyle = color;
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    for (
      ;
      i < samples.length &&
      statusColor(
        classifyTrackSampleStatus(i, samples[i], rollout.wall_clearance),
      ) === color;
      i++
    ) {
      const p = fieldToCanvas(samples[i].x_m, samples[i].y_m, proj);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
  }
  ctx.restore();
}

// Outlines the robot at `wall_clearance.worst_pose` with the gap in cm: a quiet
// callout when there is room, amber below the margin, red on a collision.
export function drawWorstWallClearanceMarker(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  wallClearance: WallClearanceEvaluation | null | undefined;
  footprintLengthM: number;
  footprintWidthM: number;
  isEvalStale?: boolean;
  isRolloutLoading?: boolean;
  placedLabels: LabelBox[];
}): void {
  const {
    ctx,
    proj,
    pal,
    wallClearance,
    footprintLengthM,
    footprintWidthM,
    isEvalStale = false,
    isRolloutLoading = false,
    placedLabels,
  } = params;
  if (!wallClearance || !Number.isFinite(wallClearance.min_clearance_m)) return;
  const isClear = !wallClearance.collided && !wallClearance.below_margin;
  const pose = wallClearance.worst_pose;
  if (
    !Number.isFinite(pose.x_m) ||
    !Number.isFinite(pose.y_m) ||
    !Number.isFinite(pose.yaw_rad)
  ) {
    return;
  }

  const corners = computeFootprintCorners2D(
    pose,
    footprintLengthM,
    footprintWidthM,
  );
  const stroke = wallClearance.collided
    ? pal.envelopeErrorStroke
    : isClear
      ? pal.rolloutTrack
      : pal.envelopeWarnStroke;

  ctx.save();
  if (isEvalStale) {
    ctx.globalAlpha = STALE_OVERLAY_ALPHA;
  } else if (isRolloutLoading) {
    ctx.globalAlpha = ROLLOUT_LOADING_ALPHA;
  }
  traceFieldPolygon(ctx, corners, proj);
  if (!isClear) {
    ctx.fillStyle = wallClearance.collided
      ? pal.envelopeErrorFill
      : pal.envelopeWarnFill;
    ctx.fill();
  }
  ctx.strokeStyle = stroke;
  ctx.lineWidth = isClear ? 1.5 : 2.5;
  ctx.stroke();
  ctx.restore();

  const cc = fieldToCanvas(pose.x_m, pose.y_m, proj);
  const top = Math.min(
    ...corners.map(c => fieldToCanvas(c.x_m, c.y_m, proj).y),
  );
  const cm = (Math.abs(wallClearance.min_clearance_m) * CM_PER_M).toFixed(1);
  const tag = wallClearance.collided
    ? `Hits by ${cm} cm`
    : isClear
      ? `Tightest ${cm} cm`
      : `Only ${cm} cm`;
  drawLabel(ctx, pal, tag, cc.x, top - 6, stroke, 'center', placedLabels);
}

// Draws field-anchored `SpatialGate` lanes: asymmetric left/right wall strokes,
// dashed portal ends, directional centerline arrow, allowed-heading indicators,
// and draggable IN/OUT handles.
export function drawSpatialGates(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  spec: SpatialPathSpec;
  gateTraversals?: readonly GateTraversal[];
  alliance: Alliance;
  flip: AllianceFlip;
  selection: Selection;
  placedLabels: LabelBox[];
}): void {
  const {
    ctx,
    proj,
    pal,
    spec,
    gateTraversals = [],
    alliance,
    flip,
    selection,
    placedLabels,
  } = params;
  const gates = spec.gates ?? [];
  if (gates.length === 0) return;

  gates.forEach((gate, i) => {
    const geom = computeGateLaneGeometry(gate, alliance, flip);
    if (!geom) return;
    const isSel = selection?.kind === 'gate' && selection.index === i;
    const wallColor = isSel ? pal.gateSelected : pal.gateWall;
    const quad = [
      geom.entry_left,
      geom.exit_left,
      geom.exit_right,
      geom.entry_right,
    ];

    ctx.save();
    // 1. Filled lane rectangle
    traceFieldPolygon(ctx, quad, proj);
    ctx.fillStyle = pal.gateFill;
    ctx.fill();

    // 2. Dashed entry & exit portal lines
    const el = fieldToCanvas(geom.entry_left.x_m, geom.entry_left.y_m, proj);
    const xl = fieldToCanvas(geom.exit_left.x_m, geom.exit_left.y_m, proj);
    const xr = fieldToCanvas(geom.exit_right.x_m, geom.exit_right.y_m, proj);
    const er = fieldToCanvas(geom.entry_right.x_m, geom.entry_right.y_m, proj);

    ctx.strokeStyle = wallColor;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(el.x, el.y);
    ctx.lineTo(er.x, er.y);
    ctx.moveTo(xl.x, xl.y);
    ctx.lineTo(xr.x, xr.y);
    ctx.stroke();
    ctx.setLineDash([]);

    // 3. Solid bold asymmetric left & right wall boundaries
    ctx.strokeStyle = wallColor;
    ctx.lineWidth = isSel ? 3 : 2.25;
    ctx.beginPath();
    ctx.moveTo(el.x, el.y);
    ctx.lineTo(xl.x, xl.y);
    ctx.moveTo(er.x, er.y);
    ctx.lineTo(xr.x, xr.y);
    ctx.stroke();

    // 4. Directional centerline arrow (entry -> exit)
    const cEntry = fieldToCanvas(geom.entry.x_m, geom.entry.y_m, proj);
    const cExit = fieldToCanvas(geom.exit.x_m, geom.exit.y_m, proj);
    ctx.strokeStyle = wallColor;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(cEntry.x, cEntry.y);
    ctx.lineTo(cExit.x, cExit.y);
    ctx.stroke();

    const arrowAngle = Math.atan2(cExit.y - cEntry.y, cExit.x - cEntry.x);
    ctx.fillStyle = wallColor;
    ctx.beginPath();
    ctx.moveTo(cExit.x, cExit.y);
    ctx.lineTo(
      cExit.x - Math.cos(arrowAngle - 0.45) * GATE_ARROW_HEAD_PX,
      cExit.y - Math.sin(arrowAngle - 0.45) * GATE_ARROW_HEAD_PX,
    );
    ctx.lineTo(
      cExit.x - Math.cos(arrowAngle + 0.45) * GATE_ARROW_HEAD_PX,
      cExit.y - Math.sin(arrowAngle + 0.45) * GATE_ARROW_HEAD_PX,
    );
    ctx.closePath();
    ctx.fill();

    // 5. Allowed-heading indicators at gate center
    const cMid = fieldToCanvas(geom.center.x_m, geom.center.y_m, proj);
    const tolRad = gate.heading_tolerance_rad ?? 0.08;
    for (const h of geom.allowed_headings_rad) {
      if (isSel && tolRad > 0.005) {
        ctx.fillStyle = pal.gateFill;
        ctx.beginPath();
        ctx.moveTo(cMid.x, cMid.y);
        ctx.arc(
          cMid.x,
          cMid.y,
          GATE_HEADING_TICK_PX + 4,
          -h - tolRad,
          -h + tolRad,
        );
        ctx.closePath();
        ctx.fill();
      }
      ctx.strokeStyle = pal.gateHeading;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cMid.x, cMid.y);
      ctx.lineTo(
        cMid.x + Math.cos(h) * GATE_HEADING_TICK_PX,
        cMid.y - Math.sin(h) * GATE_HEADING_TICK_PX,
      );
      ctx.stroke();
    }

    // 6. Draggable Entry (IN) & Exit (OUT) handles
    const handleR = isSel
      ? GATE_HANDLE_SELECTED_RADIUS_PX
      : GATE_HANDLE_RADIUS_PX;
    for (const [pt, glyph] of [
      [cEntry, 'I'],
      [cExit, 'O'],
    ] as const) {
      ctx.fillStyle = isSel ? wallColor : pal.waypoint;
      ctx.strokeStyle = isSel ? pal.waypointSelected : wallColor;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(pt.x, pt.y, handleR, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = isSel ? pal.waypoint : wallColor;
      ctx.font = `bold 8px ${pal.fontMono}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(glyph, pt.x, pt.y + 0.5);
    }
    ctx.restore();

    const traversal = gateTraversals.find(tr => tr.gate_index === i);
    const wrappedDeg =
      traversal && Number.isFinite(traversal.selected_heading_rad)
        ? Math.round(wrapAngleRad(traversal.selected_heading_rad) * RAD_TO_DEG)
        : null;
    const normalizedDeg =
      wrappedDeg === null ? null : Object.is(wrappedDeg, -0) ? 0 : wrappedDeg;
    const trSuffix = normalizedDeg !== null ? ` (${normalizedDeg}°)` : '';
    drawLabel(
      ctx,
      pal,
      `${gate.name || `gate_${i + 1}`}${trSuffix}`,
      cMid.x,
      cMid.y - Math.max(14, Math.max(geom.corridor_left_m, geom.corridor_right_m) * proj.scale + 8),
      wallColor,
      'center',
      placedLabels,
    );
  });
}
