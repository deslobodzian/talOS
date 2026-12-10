// Pure Canvas 2D renderer for the true-scale autonomous field editor.
// Reads exact CSS custom properties from `:root` via `getComputedStyle` on
// every frame so Light and Dark themes share a single token source of truth.

import {
  type CanvasProjection,
  clamp,
  computeModuleKinematics,
  DEFAULT_ROBOT_FOOTPRINT,
  effectiveWaypointTangent,
  fieldToCanvas,
  sampleAtArcLength,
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
} from '../types';

export interface CanvasPalette {
  bg: string;
  field: string;
  grid: string;
  gridMajor: string;
  snapDot: string;
  border: string;
  axisLabel: string;
  corridor: string;
  corridorStroke: string;
  path: string;
  pathClamped: string;
  routineGhost: string;
  discontinuity: string;
  startPose: string;
  apriltag: string;
  waypoint: string;
  waypointStroke: string;
  waypointSelected: string;
  stopFill: string;
  handle: string;
  obstacleFill: string;
  obstacleStroke: string;
  obstacleClear: string;
  event: string;
  ghostFill: string;
  ghostStroke: string;
  liveTrail: string;
  livePose: string;
  liveStale: string;
  gripCalm: string;
  gripWarn: string;
  gripOver: string;
  allianceBlue: string;
  allianceRed: string;
  fontMono: string;
}

export function readCanvasPalette(): CanvasPalette {
  const s = getComputedStyle(document.documentElement);
  const g = (name: string) => s.getPropertyValue(name).trim();
  return {
    bg: g('--canvas-bg'),
    field: g('--canvas-field'),
    grid: g('--canvas-grid'),
    gridMajor: g('--canvas-grid-major'),
    snapDot: g('--canvas-snap-dot'),
    border: g('--canvas-border'),
    axisLabel: g('--canvas-axis-label'),
    corridor: g('--canvas-corridor'),
    corridorStroke: g('--canvas-corridor-stroke'),
    path: g('--canvas-path'),
    pathClamped: g('--canvas-path-clamped'),
    routineGhost: g('--canvas-routine-ghost'),
    discontinuity: g('--canvas-discontinuity'),
    startPose: g('--canvas-start-pose'),
    apriltag: g('--canvas-apriltag'),
    waypoint: g('--canvas-waypoint'),
    waypointStroke: g('--canvas-waypoint-stroke'),
    waypointSelected: g('--canvas-waypoint-selected'),
    stopFill: g('--canvas-stop-fill'),
    handle: g('--canvas-handle'),
    obstacleFill: g('--canvas-obstacle-fill'),
    obstacleStroke: g('--canvas-obstacle-stroke'),
    obstacleClear: g('--canvas-obstacle-clear'),
    event: g('--canvas-event'),
    ghostFill: g('--canvas-ghost-fill'),
    ghostStroke: g('--canvas-ghost-stroke'),
    liveTrail: g('--canvas-live-trail'),
    livePose: g('--canvas-live-pose'),
    liveStale: g('--canvas-live-stale'),
    gripCalm: g('--strip-grip-calm'),
    gripWarn: g('--strip-grip-warn'),
    gripOver: g('--strip-grip-over'),
    allianceBlue: g('--alliance-blue'),
    allianceRed: g('--alliance-red'),
    fontMono: g('--font-mono'),
  };
}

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

const LABEL_BACKING_ALPHA = 0.82;
const LABEL_PAD_X_PX = 4;
const LABEL_PAD_Y_PX = 2;
const LABEL_TEXT_HEIGHT_PX = 11;
const LABEL_RADIUS_PX = 3;
const START_OVERLAP_DIST_M = 0.6;

function fillRoundedRect(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  r: number,
): void {
  const rad = Math.min(r, w * 0.5, h * 0.5);
  ctx.beginPath();
  ctx.moveTo(x + rad, y);
  ctx.lineTo(x + w - rad, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + rad);
  ctx.lineTo(x + w, y + h - rad);
  ctx.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
  ctx.lineTo(x + rad, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - rad);
  ctx.lineTo(x, y + rad);
  ctx.quadraticCurveTo(x, y, x + rad, y);
  ctx.closePath();
  ctx.fill();
}

interface LabelBox {
  x: number;
  y: number;
  w: number;
  h: number;
}

function boxesOverlap(a: LabelBox, b: LabelBox): boolean {
  const pad = 2;
  return (
    a.x < b.x + b.w + pad &&
    a.x + a.w + pad > b.x &&
    a.y < b.y + b.h + pad &&
    a.y + a.h + pad > b.y
  );
}

function drawLabel(
  ctx: CanvasRenderingContext2D,
  pal: CanvasPalette,
  text: string,
  x: number,
  y: number,
  color: string,
  align: CanvasTextAlign = 'left',
  placed?: LabelBox[],
): void {
  ctx.save();
  ctx.font = `11px ${pal.fontMono}`;
  ctx.textAlign = align;
  const textW = ctx.measureText(text).width;
  const rx =
    align === 'center'
      ? x - textW * 0.5 - LABEL_PAD_X_PX
      : align === 'right'
        ? x - textW - LABEL_PAD_X_PX
        : x - LABEL_PAD_X_PX;
  const rw = textW + LABEL_PAD_X_PX * 2;
  const rh = LABEL_TEXT_HEIGHT_PX + LABEL_PAD_Y_PX * 2 + 1;

  let drawY = y;
  let ry = drawY - LABEL_TEXT_HEIGHT_PX + 1 - LABEL_PAD_Y_PX;
  if (placed) {
    const offsets = [0, -24, 18, -38, 34, -52, 50];
    for (const dy of offsets) {
      const candY = y + dy;
      const candRy = candY - LABEL_TEXT_HEIGHT_PX + 1 - LABEL_PAD_Y_PX;
      const cand: LabelBox = {x: rx, y: candRy, w: rw, h: rh};
      if (!placed.some(p => boxesOverlap(p, cand))) {
        drawY = candY;
        ry = candRy;
        break;
      }
    }
    placed.push({x: rx, y: ry, w: rw, h: rh});
  }

  ctx.save();
  ctx.globalAlpha = LABEL_BACKING_ALPHA;
  ctx.fillStyle = pal.field;
  fillRoundedRect(ctx, rx, ry, rw, rh, LABEL_RADIUS_PX);
  ctx.restore();

  ctx.lineWidth = 2.5;
  ctx.lineJoin = 'round';
  ctx.strokeStyle = pal.field;
  ctx.strokeText(text, x, drawY);
  ctx.fillStyle = color;
  ctx.fillText(text, x, drawY);
  ctx.restore();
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
    routineEval,
    routineStartPose,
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

  // 1. Canvas ground & field surface
  ctx.fillStyle = pal.bg;
  ctx.fillRect(0, 0, width, height);

  const topLeft = fieldToCanvas(0, field.width_m, proj);
  const fieldW = field.length_m * proj.scale;
  const fieldH = field.width_m * proj.scale;

  ctx.fillStyle = pal.field;
  ctx.fillRect(topLeft.x, topLeft.y, fieldW, fieldH);

  // 1b. Official FRC season year (or custom) field image aligned by `margin_m`
  if (fieldImage && fieldImage.complete && fieldImage.naturalWidth > 0) {
    const imgTL = fieldToCanvas(
      -fieldImageMarginM,
      field.width_m + fieldImageMarginM,
      proj,
    );
    const imgBR = fieldToCanvas(
      field.length_m + fieldImageMarginM,
      -fieldImageMarginM,
      proj,
    );
    ctx.save();
    ctx.globalAlpha = theme === 'dark' ? 0.78 : 0.9;
    ctx.drawImage(
      fieldImage,
      imgTL.x,
      imgTL.y,
      imgBR.x - imgTL.x,
      imgBR.y - imgTL.y,
    );
    ctx.restore();
  }

  // 2. Metric grid (1 m minor, 2 m major) + snap grid dots when enabled
  ctx.save();
  if (fieldImage) ctx.globalAlpha = 0.38;
  ctx.lineWidth = 1;
  for (let x = 0; x <= Math.floor(field.length_m); x++) {
    const p = fieldToCanvas(x, 0, proj);
    ctx.strokeStyle = x % 2 === 0 ? pal.gridMajor : pal.grid;
    ctx.beginPath();
    ctx.moveTo(p.x, topLeft.y);
    ctx.lineTo(p.x, topLeft.y + fieldH);
    ctx.stroke();
  }
  for (let y = 0; y <= Math.floor(field.width_m); y++) {
    const p = fieldToCanvas(0, y, proj);
    ctx.strokeStyle = y % 2 === 0 ? pal.gridMajor : pal.grid;
    ctx.beginPath();
    ctx.moveTo(topLeft.x, p.y);
    ctx.lineTo(topLeft.x + fieldW, p.y);
    ctx.stroke();
  }
  ctx.restore();

  if (gridSnapM > 0 && gridSnapM * proj.scale >= 12) {
    ctx.fillStyle = pal.snapDot;
    const step = gridSnapM;
    for (let x = step; x < field.length_m; x += step) {
      for (let y = step; y < field.width_m; y += step) {
        const p = fieldToCanvas(x, y, proj);
        ctx.fillRect(p.x - 1, p.y - 1, 2, 2);
      }
    }
  }

  // Center line
  const midX = fieldToCanvas(field.length_m / 2, 0, proj).x;
  ctx.save();
  ctx.strokeStyle = pal.border;
  ctx.setLineDash([5, 5]);
  ctx.beginPath();
  ctx.moveTo(midX, topLeft.y);
  ctx.lineTo(midX, topLeft.y + fieldH);
  ctx.stroke();
  ctx.restore();

  // Alliance end-wall strips
  const leftWallColor = alliance === 'blue' ? pal.allianceBlue : pal.allianceRed;
  const rightWallColor = alliance === 'blue' ? pal.allianceRed : pal.allianceBlue;
  ctx.fillStyle = leftWallColor;
  ctx.fillRect(topLeft.x - 4, topLeft.y, 4, fieldH);
  ctx.fillStyle = rightWallColor;
  ctx.fillRect(topLeft.x + fieldW, topLeft.y, 4, fieldH);

  ctx.strokeStyle = pal.border;
  ctx.lineWidth = 1.5;
  ctx.strokeRect(topLeft.x, topLeft.y, fieldW, fieldH);

  // Axis annotations
  ctx.font = `11px ${pal.fontMono}`;
  ctx.fillStyle = pal.axisLabel;
  ctx.textAlign = 'left';
  ctx.fillText(
    alliance === 'blue'
      ? 'BLUE WALL (0, 0)'
      : `RED WALL (${flip === 'mirror' ? 'mirror' : 'rotate 180°'})`,
    topLeft.x,
    topLeft.y - 7,
  );
  ctx.textAlign = 'right';
  ctx.fillText(
    `${field.length_m.toFixed(1)} m × ${field.width_m.toFixed(1)} m`,
    topLeft.x + fieldW,
    topLeft.y - 7,
  );
  ctx.textAlign = 'left';

  // 3. Optional AprilTag overlay
  if (showAprilTags && apriltags.length > 0) {
    for (const tag of apriltags) {
      const pt = transformPointForAlliance(tag.x_m, tag.y_m, alliance, field, flip);
      const yaw = transformAngleForAlliance(tag.yaw_rad, alliance, flip);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      ctx.save();
      ctx.translate(c.x, c.y);
      ctx.rotate(-yaw);
      ctx.fillStyle = pal.apriltag;
      ctx.strokeStyle = pal.apriltag;
      ctx.lineWidth = 2;
      ctx.fillRect(-3, -6, 6, 12);
      ctx.beginPath();
      ctx.moveTo(3, 0);
      ctx.lineTo(12, 0);
      ctx.stroke();
      ctx.restore();
      drawLabel(ctx, pal, `#${tag.id}`, c.x, c.y - 9, pal.apriltag, 'center');
    }
  }

  // 4. Multi-path routine ghost segments, start_pose & discontinuity bridges
  if (routineEval && routineEval.segments.length > 0) {
    ctx.save();
    if (isEvalStale) ctx.globalAlpha = 0.35;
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

  // 5. Active path corridor band & spline curve (dimmed & dashed when stale)
  const samples = evaluation?.samples ?? [];
  if (samples.length >= 2) {
    ctx.save();
    if (isEvalStale) ctx.globalAlpha = 0.35;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.strokeStyle = pal.corridor;
    ctx.lineWidth = Math.max(4, spec.default_corridor_m * 2 * proj.scale);
    ctx.beginPath();
    samples.forEach((s, idx) => {
      const pt = fieldToCanvas(s.x_m, s.y_m, proj);
      if (idx === 0) ctx.moveTo(pt.x, pt.y);
      else ctx.lineTo(pt.x, pt.y);
    });
    ctx.stroke();

    for (let zi = 0; zi < spec.zones.length; zi++) {
      const z = spec.zones[zi];
      const isSel = selection?.kind === 'zone' && selection.index === zi;
      const zonePts = samples.filter(
        s => s.s_m >= z.s_start_m && s.s_m <= z.s_end_m,
      );
      if (zonePts.length >= 2) {
        ctx.strokeStyle = isSel ? pal.pathClamped : pal.corridorStroke;
        ctx.lineWidth = Math.max(
          4,
          (z.corridor_m ?? spec.default_corridor_m) * 2 * proj.scale,
        );
        ctx.beginPath();
        zonePts.forEach((s, idx) => {
          const pt = fieldToCanvas(s.x_m, s.y_m, proj);
          if (idx === 0) ctx.moveTo(pt.x, pt.y);
          else ctx.lineTo(pt.x, pt.y);
        });
        ctx.stroke();
      }
    }
    ctx.restore();

    // Centerline colored by wheel grip
    ctx.save();
    if (isEvalStale) {
      ctx.globalAlpha = 0.4;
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
        peakGrip > 1.0
          ? pal.gripOver
          : peakGrip >= 0.85
            ? pal.gripWarn
            : pal.path;
      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p1.x, p1.y);
      ctx.stroke();
    }
    ctx.restore();
  }

  // 6. Obstacles & clearances
  spec.obstacles.forEach((obs, i) => {
    const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const rPx = Math.max(6, obs.radius_m * proj.scale);
    const evalObs = evaluation?.obstacles[i];
    const isSel = selection?.kind === 'obstacle' && selection.index === i;

    if (evalObs && evalObs.min_clearance_m > 0) {
      ctx.save();
      ctx.strokeStyle = pal.obstacleClear;
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(c.x, c.y, rPx + evalObs.min_clearance_m * proj.scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
    }

    ctx.fillStyle = pal.obstacleFill;
    ctx.strokeStyle = pal.obstacleStroke;
    ctx.lineWidth = isSel || evalObs?.collided ? 2.5 : 1.5;
    ctx.beginPath();
    ctx.arc(c.x, c.y, rPx, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    const clrText =
      evalObs !== undefined ? ` (${evalObs.min_clearance_m.toFixed(2)}m)` : '';
    const labelY = i % 2 === 0 ? c.y - rPx - 6 : c.y + rPx + 14;
    drawLabel(
      ctx,
      pal,
      `${obs.name}${clrText}`,
      c.x,
      labelY,
      evalObs?.collided ? pal.obstacleStroke : pal.axisLabel,
      'center',
      placedLabels,
    );
  });

  // 7. Spatial event markers (draggable along path, indexed by `spec.events`)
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

  // 8. Waypoints, per-waypoint corridor hints, heading arrows, tangent handles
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

  // 9. Live / recorded pit pose trail & robot pose reticle
  if (showLiveTrail && trail.size() > 0) {
    ctx.save();
    ctx.strokeStyle =
      telemetry.status === 'stale' ? pal.liveStale : pal.liveTrail;
    ctx.lineWidth = 2;
    ctx.beginPath();
    let started = false;
    trail.forEach(rawPt => {
      const pt = transformPointForAlliance(rawPt.x_m, rawPt.y_m, alliance, field, flip);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      if (!started) {
        ctx.moveTo(c.x, c.y);
        started = true;
      } else {
        ctx.lineTo(c.x, c.y);
      }
    });
    ctx.stroke();
    ctx.restore();
  }

  if (telemetry.latest_pose && telemetry.status !== 'offline') {
    const lp = telemetry.latest_pose;
    const pt = transformPointForAlliance(lp.x_m, lp.y_m, alliance, field, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const yaw = transformAngleForAlliance(lp.yaw_rad, alliance, flip);
    const color =
      telemetry.status === 'stale' || !lp.valid ? pal.liveStale : pal.livePose;
    ctx.save();
    ctx.translate(c.x, c.y);
    ctx.rotate(-yaw);
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.strokeRect(
      -halfLenM * proj.scale,
      -halfWidM * proj.scale,
      fp.length_m * proj.scale,
      fp.width_m * proj.scale,
    );
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(halfLenM * proj.scale * 1.15, 0);
    ctx.stroke();
    ctx.restore();
  }

  // 10. Scrubbed robot ghost with real footprint & actual swerve module positions
  const ghost = sampleAtArcLength(samples, scrubS);
  if (ghost) {
    const gc = fieldToCanvas(ghost.x_m, ghost.y_m, proj);
    ctx.save();
    if (isEvalStale) ctx.globalAlpha = 0.4;
    ctx.translate(gc.x, gc.y);
    ctx.rotate(-ghost.heading_rad);

    const hl = halfLenM * proj.scale;
    const hw = halfWidM * proj.scale;
    ctx.fillStyle = pal.ghostFill;
    ctx.strokeStyle = pal.ghostStroke;
    ctx.lineWidth = 1.75;
    ctx.fillRect(-hl, -hw, hl * 2, hw * 2);
    ctx.strokeRect(-hl, -hw, hl * 2, hw * 2);

    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(hl, 0);
    ctx.stroke();

    // Compute fallback module kinematics if a fixture omitted module_angles_rad.
    let fallbackKin: {
      angles_rad: [number, number, number, number];
      speeds_mps: [number, number, number, number];
    } | null = null;
    if (!ghost.module_angles_rad) {
      const idxNearest = samples.findIndex(s => s.s_m >= ghost.s_m);
      const i0 = Math.max(0, (idxNearest < 0 ? samples.length - 1 : idxNearest) - 1);
      const i1 = Math.min(samples.length - 1, i0 + 1);
      const tangentRad =
        i1 > i0
          ? Math.atan2(
              samples[i1].y_m - samples[i0].y_m,
              samples[i1].x_m - samples[i0].x_m,
            )
          : ghost.heading_rad;
      const dheadingDs =
        ghost.speed_mps > 1e-3 ? ghost.omega_radps / ghost.speed_mps : 0;
      fallbackKin = computeModuleKinematics(
        ghost.heading_rad,
        tangentRad,
        ghost.speed_mps,
        ghost.omega_radps,
        dheadingDs,
        modules,
      );
    }

    const podLen = clamp(0.16 * proj.scale, 9, 18);
    const podWid = clamp(0.08 * proj.scale, 4.5, 9);
    modules.forEach((mod, idx) => {
      const px = mod.x_m * proj.scale;
      const py = -mod.y_m * proj.scale;
      const grip = ghost.wheel_grip[idx] ?? 0;
      const modAngleRad =
        ghost.module_angles_rad?.[idx] ?? fallbackKin?.angles_rad[idx] ?? 0;
      const modSpeedMps =
        ghost.module_speeds_mps?.[idx] ??
        fallbackKin?.speeds_mps[idx] ??
        ghost.speed_mps;
      const gripColor =
        grip > 1.0 ? pal.gripOver : grip >= 0.85 ? pal.gripWarn : pal.gripCalm;
      const vecLen =
        modSpeedMps > 0.05
          ? clamp(podLen * 0.7 + modSpeedMps * 3.4 + grip * 7, podLen * 0.9, 28)
          : 0;

      ctx.save();
      ctx.translate(px, py);
      // Robot-frame +Y is left, canvas-local +Y is down -> CCW+ angle is -rad.
      ctx.rotate(-modAngleRad);

      // Steered swerve wheel pod rectangle (high-contrast casing + direction cap)
      ctx.fillStyle = pal.field;
      ctx.strokeStyle = gripColor;
      ctx.lineWidth = 2;
      ctx.fillRect(-podLen * 0.5, -podWid * 0.5, podLen, podWid);
      ctx.strokeRect(-podLen * 0.5, -podWid * 0.5, podLen, podWid);

      // Forward-edge cap showing steering direction clearly even at rest
      ctx.fillStyle = gripColor;
      ctx.fillRect(podLen * 0.18, -podWid * 0.5, podLen * 0.32, podWid);

      // Directional wheel velocity / grip vector while moving
      if (vecLen > 0) {
        ctx.strokeStyle = gripColor;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(podLen * 0.5, 0);
        ctx.lineTo(vecLen, 0);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(vecLen + 4, 0);
        ctx.lineTo(vecLen - 1.5, -3.2);
        ctx.lineTo(vecLen - 1.5, 3.2);
        ctx.closePath();
        ctx.fill();
      }
      ctx.restore();
    });

    ctx.restore();
  }

  // 11. Explicit stale evaluation overlay while backend is unreachable
  if (isEvalStale) {
    drawLabel(
      ctx,
      pal,
      'STALE SPLINE — solver offline',
      topLeft.x + fieldW * 0.5,
      topLeft.y + 18,
      pal.liveStale,
      'center',
    );
  }
}
