// Pure Canvas 2D renderer for the true-scale autonomous field editor.
// Delegates static field/grid/AprilTag/corridor/obstacle layers to
// `canvas_field.ts` and live telemetry + scrubbed swerve ghost rendering to
// `canvas_robot.ts`, while drawing routine overlays, grip centerlines,
// event markers, and waypoints here.

import {
  type CanvasProjection,
  clamp,
  DEFAULT_ROBOT_FOOTPRINT,
  effectiveWaypointTangent,
  fieldToCanvas,
  transformAngleForAlliance,
  transformPointForAlliance,
} from '../field_math';
import {resolveEventMarkers} from '../path_helpers';
import type {PoseRingBuffer} from '../telemetry_client';
import type {
  Alliance,
  AllianceFlip,
  AprilTagMarker,
  EvaluateSuccessResponse,
  FieldDimensions,
  GridSnapM,
  Pose2D,
  RobotFootprint,
  RoutineEvaluateSuccessResponse,
  Selection,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  EvaluatedSample,
} from '../types';
import {
  type CanvasPalette,
  drawAprilTags,
  drawFieldBackground,
  drawLabel,
  drawObstacles,
  drawPathCorridorAndZones,
  type LabelBox,
  readCanvasPalette,
} from './canvas_field';
import {drawLiveTelemetryOverlay, drawScrubbedRobotGhost} from './canvas_robot';

export {type CanvasPalette, readCanvasPalette};

export interface DrawFieldParams {
  ctx: CanvasRenderingContext2D;
  width: number;
  height: number;
  proj: CanvasProjection;
  pal: CanvasPalette;
  field: FieldDimensions;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  routineStartPose?: Pose2D;
  robotFootprint: RobotFootprint;
  apriltags: readonly AprilTagMarker[];
  showAprilTags: boolean;
  gridSnapM: GridSnapM;
  alliance: Alliance;
  flip: AllianceFlip;
  selection: Selection;
  scrubS: number;
  isEvalStale?: boolean;
  fieldImage?: HTMLImageElement | null;
  fieldImageMarginM?: number;
  theme?: ThemeMode;
  showLiveTrail: boolean;
  telemetry: TelemetryConnectionState;
  trail: PoseRingBuffer;
}

const START_OVERLAP_DIST_M = 0.6;
const GRIP_WARN_THRESHOLD = 0.85;
const GRIP_OVER_THRESHOLD = 1.0;
const STALE_ROUTINE_ALPHA = 0.35;
const STALE_SPLINE_ALPHA = 0.4;

function drawRoutineOverlay(
  params: DrawFieldParams,
  halfWidM: number,
  isEvalStale: boolean,
  placedLabels: LabelBox[],
): void {
  const {ctx, proj, pal, field, spec, routineEval, routineStartPose, alliance, flip} = params;

  if (routineEval && routineEval.segments.length > 0) {
    ctx.save();
    if (isEvalStale) ctx.globalAlpha = STALE_ROUTINE_ALPHA;
    ctx.strokeStyle = pal.routineGhost;
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    for (const seg of routineEval.segments) {
      if (seg.target === spec.name || seg.samples.length < 2) continue;
      ctx.beginPath();
      seg.samples.forEach((s, idx) => {
        const pt = fieldToCanvas(s.x_m, s.y_m, proj);
        if (idx === 0) ctx.moveTo(pt.x, pt.y);
        else ctx.lineTo(pt.x, pt.y);
      });
      ctx.stroke();
      const mid = seg.samples[Math.floor(seg.samples.length / 2)];
      if (mid) {
        const mp = fieldToCanvas(mid.x_m, mid.y_m, proj);
        drawLabel(ctx, pal, seg.target, mp.x, mp.y - 6, pal.routineGhost, 'center');
      }
    }
    ctx.restore();

    if (routineEval.discontinuities.length > 0) {
      ctx.save();
      ctx.strokeStyle = pal.discontinuity;
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 3]);
      for (const d of routineEval.discontinuities) {
        const a = fieldToCanvas(d.from_pose.x_m, d.from_pose.y_m, proj);
        const b = fieldToCanvas(d.to_pose.x_m, d.to_pose.y_m, proj);
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
        drawLabel(
          ctx,
          pal,
          `gap ${d.gap_m.toFixed(2)} m`,
          (a.x + b.x) * 0.5,
          (a.y + b.y) * 0.5 - 6,
          pal.discontinuity,
          'center',
        );
      }
      ctx.restore();
    }
  }

  if (routineStartPose) {
    const sp = transformPointForAlliance(
      routineStartPose.x_m,
      routineStartPose.y_m,
      alliance,
      field,
      flip,
    );
    const syaw = transformAngleForAlliance(routineStartPose.yaw_rad, alliance, flip);
    const sc = fieldToCanvas(sp.x_m, sp.y_m, proj);
    ctx.save();
    ctx.translate(sc.x, sc.y);
    ctx.rotate(-syaw);
    ctx.strokeStyle = pal.startPose;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(12, 0);
    ctx.lineTo(-7, -7);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 7);
    ctx.closePath();
    ctx.stroke();
    ctx.restore();
    const startLabelOffsetPx = Math.max(24, halfWidM * proj.scale + 10);
    drawLabel(
      ctx,
      pal,
      'START',
      sc.x,
      sc.y - startLabelOffsetPx,
      pal.startPose,
      'center',
      placedLabels,
    );
  }
}

function drawGripCenterline(
  params: DrawFieldParams,
  samples: readonly EvaluatedSample[],
  isEvalStale: boolean,
): void {
  const {ctx, proj, pal} = params;
  ctx.save();
  if (isEvalStale) {
    ctx.globalAlpha = STALE_SPLINE_ALPHA;
    ctx.setLineDash([6, 4]);
  }
  ctx.lineWidth = 2.5;
  for (let i = 1; i < samples.length; i++) {
    const prev = samples[i - 1];
    const cur = samples[i];
    const p0 = fieldToCanvas(prev.x_m, prev.y_m, proj);
    const p1 = fieldToCanvas(cur.x_m, cur.y_m, proj);
    const peakGrip = Math.max(...cur.wheel_grip);
    ctx.strokeStyle =
      peakGrip > GRIP_OVER_THRESHOLD
        ? pal.gripOver
        : peakGrip >= GRIP_WARN_THRESHOLD
          ? pal.gripWarn
          : pal.path;
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    ctx.lineTo(p1.x, p1.y);
    ctx.stroke();
  }
  ctx.restore();
}

function drawEventMarkers(
  params: DrawFieldParams,
  placedLabels: LabelBox[],
): void {
  const {ctx, proj, pal, spec, evaluation, selection} = params;
  const markers = resolveEventMarkers(spec.events, evaluation);
  markers.forEach((m, i) => {
    const c = fieldToCanvas(m.x_m, m.y_m, proj);
    const isSel = selection?.kind === 'event' && selection.index === m.specIndex;
    ctx.save();
    ctx.translate(c.x, c.y);
    ctx.fillStyle = pal.event;
    ctx.strokeStyle = isSel ? pal.waypointSelected : pal.waypoint;
    ctx.lineWidth = isSel ? 2.5 : 1.5;
    const d = isSel ? 8.5 : 7;
    ctx.beginPath();
    ctx.moveTo(0, -d);
    ctx.lineTo(d, 0);
    ctx.lineTo(0, d);
    ctx.lineTo(-d, 0);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
    const evY = i % 2 === 0 ? c.y - 12 : c.y + 19;
    drawLabel(ctx, pal, m.name, c.x, evY, pal.event, 'center', placedLabels);
  });
}

function drawWaypoints(
  params: DrawFieldParams,
  halfWidM: number,
  placedLabels: LabelBox[],
): void {
  const {ctx, proj, pal, field, spec, routineStartPose, alliance, flip, selection} = params;

  spec.waypoints.forEach((wp, i) => {
    const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const heading = transformAngleForAlliance(wp.heading_rad, alliance, flip);
    const isSel = selection?.kind === 'waypoint' && selection.index === i;

    if (wp.corridor_m !== undefined) {
      ctx.save();
      ctx.strokeStyle = pal.corridorStroke;
      ctx.setLineDash([2, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(c.x, c.y, Math.max(8, wp.corridor_m * proj.scale), 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
    }

    if (isSel) {
      const tang = effectiveWaypointTangent(spec.waypoints, i);
      const tangAngle = transformAngleForAlliance(tang.angleRad, alliance, flip);
      const hLen = clamp(tang.strengthM * proj.scale * 0.55, 24, 90);
      const outX = c.x + Math.cos(tangAngle) * hLen;
      const outY = c.y - Math.sin(tangAngle) * hLen;
      const inX = c.x - Math.cos(tangAngle) * hLen;
      const inY = c.y + Math.sin(tangAngle) * hLen;

      ctx.strokeStyle = pal.handle;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(inX, inY);
      ctx.lineTo(outX, outY);
      ctx.stroke();

      for (const [hx, hy] of [
        [outX, outY],
        [inX, inY],
      ]) {
        ctx.fillStyle = pal.waypoint;
        ctx.strokeStyle = pal.handle;
        ctx.lineWidth = 1.75;
        ctx.beginPath();
        ctx.arc(hx, hy, 5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
    }

    const headLen = isSel ? 26 : 18;
    const hx = c.x + Math.cos(heading) * headLen;
    const hy = c.y - Math.sin(heading) * headLen;
    ctx.strokeStyle = isSel ? pal.waypointSelected : pal.waypointStroke;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(c.x, c.y);
    ctx.lineTo(hx, hy);
    ctx.stroke();

    const r = isSel ? 8 : 6.5;
    ctx.fillStyle = wp.stop ? pal.stopFill : pal.waypoint;
    ctx.strokeStyle = isSel ? pal.waypointSelected : pal.waypointStroke;
    ctx.lineWidth = isSel ? 2.5 : 2;
    ctx.beginPath();
    if (wp.stop) {
      ctx.rect(c.x - r, c.y - r, r * 2, r * 2);
    } else {
      ctx.arc(c.x, c.y, r, 0, Math.PI * 2);
    }
    ctx.fill();
    ctx.stroke();

    const dwellSuffix =
      wp.stop && wp.stop_dwell_s && wp.stop_dwell_s > 0
        ? ` (${wp.stop_dwell_s.toFixed(2)}s)`
        : '';
    const nearStart =
      i === 0 &&
      routineStartPose !== undefined &&
      Math.hypot(
        wp.x_m - routineStartPose.x_m,
        wp.y_m - routineStartPose.y_m,
      ) < START_OVERLAP_DIST_M;
    if (nearStart) {
      const belowOffsetPx = Math.max(24, halfWidM * proj.scale + 16);
      drawLabel(
        ctx,
        pal,
        `W${i + 1}${dwellSuffix}`,
        c.x,
        c.y + belowOffsetPx,
        pal.axisLabel,
        'center',
        placedLabels,
      );
    } else {
      const arrowPointsRight =
        Math.cos(heading) > 0.65 && Math.abs(Math.sin(heading)) < 0.55;
      drawLabel(
        ctx,
        pal,
        `W${i + 1}${dwellSuffix}`,
        c.x + 11,
        arrowPointsRight ? c.y + 16 : c.y + 4,
        pal.axisLabel,
        'left',
        placedLabels,
      );
    }
  });
}

export function drawFieldScene(params: DrawFieldParams): void {
  const {
    ctx,
    width,
    height,
    proj,
    pal,
    field,
    spec,
    evaluation,
    robotFootprint,
    apriltags,
    showAprilTags,
    gridSnapM,
    alliance,
    flip,
    selection,
    scrubS,
    isEvalStale = false,
    fieldImage = null,
    fieldImageMarginM = 0,
    theme = 'light',
    showLiveTrail,
    telemetry,
    trail,
  } = params;

  const fp =
    robotFootprint.length_m > 0 && robotFootprint.width_m > 0
      ? robotFootprint
      : DEFAULT_ROBOT_FOOTPRINT;
  const halfLenM = fp.length_m * 0.5;
  const halfWidM = fp.width_m * 0.5;
  const modules =
    fp.modules.length > 0 ? fp.modules : DEFAULT_ROBOT_FOOTPRINT.modules;
  const placedLabels: LabelBox[] = [];

  // 1–2. Ground, field surface, field image, metric grid, borders, axis labels
  const fieldRect = drawFieldBackground({
    ctx,
    width,
    height,
    proj,
    pal,
    field,
    gridSnapM,
    alliance,
    flip,
    fieldImage,
    fieldImageMarginM,
    theme,
  });

  // 3. Optional AprilTag overlay
  if (showAprilTags && apriltags.length > 0) {
    drawAprilTags({ctx, proj, pal, field, apriltags, alliance, flip});
  }

  const maxHalfDimM = Math.max(halfLenM, halfWidM);

  // 4. Multi-path routine ghost segments, start_pose & discontinuity bridges
  drawRoutineOverlay(params, maxHalfDimM, isEvalStale, placedLabels);

  // 5. Active path corridor band, zone highlights & grip-colored centerline
  const samples = evaluation?.samples ?? [];
  if (samples.length >= 2) {
    drawPathCorridorAndZones({
      ctx,
      proj,
      pal,
      spec,
      samples,
      selection,
      isEvalStale,
    });
    drawGripCenterline(params, samples, isEvalStale);
  }

  // 6. Obstacles & clearances
  drawObstacles({
    ctx,
    proj,
    pal,
    field,
    spec,
    evaluation,
    alliance,
    flip,
    selection,
    placedLabels,
  });

  // 7. Spatial event markers (draggable along path, indexed by `spec.events`)
  drawEventMarkers(params, placedLabels);

  // 8. Waypoints, per-waypoint corridor hints, heading arrows, tangent handles
  drawWaypoints(params, maxHalfDimM, placedLabels);

  // 9. Live / recorded pit pose trail & robot pose reticle
  drawLiveTelemetryOverlay({
    ctx,
    proj,
    pal,
    field,
    fp,
    halfLenM,
    halfWidM,
    alliance,
    flip,
    showLiveTrail,
    telemetry,
    trail,
  });

  // 10. Scrubbed robot ghost with real footprint & actual swerve module positions
  drawScrubbedRobotGhost({
    ctx,
    proj,
    pal,
    samples,
    scrubS,
    halfLenM,
    halfWidM,
    modules,
    isEvalStale,
  });

  // 11. Explicit stale evaluation overlay while backend is unreachable
  if (isEvalStale) {
    drawLabel(
      ctx,
      pal,
      'STALE SPLINE — solver offline',
      fieldRect.topLeftX + fieldRect.fieldW * 0.5,
      fieldRect.topLeftY + 18,
      pal.liveStale,
      'center',
    );
  }
}
