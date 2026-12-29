// Static field & spatial-environment Canvas 2D primitives for the autonomous
// field editor: CSS token palette reading, collision-avoiding canvas labels,
// field surface/image/metric grid, AprilTags, corridor/zone bands, and
// obstacles.

import {
  type CanvasProjection,
  fieldToCanvas,
  transformPointForAlliance,
} from '../field_math';
import type {
  Alliance,
  AllianceFlip,
  AprilTagMarker,
  EvaluateSuccessResponse,
  FieldDimensions,
  GridSnapM,
  Selection,
  SpatialPathSpec,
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
  keepoutFill: string;
  keepoutStroke: string;
  keepoutHatch: string;
  rolloutTrack: string;
  rolloutWarn: string;
  rolloutError: string;
  envelopeFill: string;
  envelopeStroke: string;
  envelopeWarnFill: string;
  envelopeWarnStroke: string;
  envelopeErrorFill: string;
  envelopeErrorStroke: string;
  gateFill: string;
  gateWall: string;
  gateSelected: string;
  gateHeading: string;
  zoneFill: string;
  zoneHandle: string;
  fontLabel: string;
}

export function readCanvasPalette(): CanvasPalette {
  const s = getComputedStyle(document.documentElement);
  const g = (name: string, fallback = '') =>
    s.getPropertyValue(name).trim() || fallback;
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
    keepoutFill: g('--canvas-keepout-fill', 'rgba(52, 64, 80, 0.14)'),
    keepoutStroke: g('--canvas-keepout-stroke', '#475569'),
    keepoutHatch: g('--canvas-keepout-hatch', 'rgba(52, 64, 80, 0.24)'),
    rolloutTrack: g('--canvas-rollout-track', '#0b5ed7'),
    rolloutWarn: g('--canvas-rollout-warn', '#c47400'),
    rolloutError: g('--canvas-rollout-error', '#c2252b'),
    envelopeFill: g('--canvas-envelope-fill', 'rgba(20, 86, 184, 0.08)'),
    envelopeStroke: g('--canvas-envelope-stroke', 'rgba(52, 64, 80, 0.28)'),
    envelopeWarnFill: g('--canvas-envelope-warn-fill', 'rgba(196, 116, 0, 0.22)'),
    envelopeWarnStroke: g('--canvas-envelope-warn-stroke', '#c47400'),
    envelopeErrorFill: g('--canvas-envelope-error-fill', 'rgba(194, 37, 43, 0.26)'),
    envelopeErrorStroke: g('--canvas-envelope-error-stroke', '#c2252b'),
    gateFill: g('--canvas-gate-fill', 'rgba(92, 51, 153, 0.12)'),
    gateWall: g('--canvas-gate-wall', '#5c3399'),
    gateSelected: g('--canvas-gate-selected', '#131820'),
    gateHeading: g('--canvas-gate-heading', '#0f6e3d'),
    zoneFill: g('--canvas-zone-fill', 'rgba(196, 116, 0, 0.12)'),
    zoneHandle: g('--canvas-zone-handle', '#8a4b00'),
    fontLabel: g('--font-sans'),
  };
}

const LABEL_BACKING_ALPHA = 0.82;
const LABEL_PAD_X_PX = 4;
const LABEL_PAD_Y_PX = 2;
const LABEL_TEXT_HEIGHT_PX = 11;
const LABEL_RADIUS_PX = 3;
const LABEL_OVERLAP_PAD_PX = 2;
const LABEL_CANDIDATE_OFFSETS_PX = [
  0, -24, 18, -38, 34, -52, 50, -66, 64, -80, 78,
] as const;
const FIELD_IMAGE_ALPHA_DARK = 0.78;
const FIELD_IMAGE_ALPHA_LIGHT = 0.9;
const GRID_OVERLAY_ALPHA = 0.38;
const SNAP_DOT_MIN_SPACING_PX = 12;
const ALLIANCE_WALL_WIDTH_PX = 4;
const AXIS_LABEL_OFFSET_PX = 7;
const MIN_OBSTACLE_RADIUS_PX = 6;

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

export interface LabelBox {
  x: number;
  y: number;
  w: number;
  h: number;
}

function boxesOverlap(a: LabelBox, b: LabelBox): boolean {
  return (
    a.x < b.x + b.w + LABEL_OVERLAP_PAD_PX &&
    a.x + a.w + LABEL_OVERLAP_PAD_PX > b.x &&
    a.y < b.y + b.h + LABEL_OVERLAP_PAD_PX &&
    a.y + a.h + LABEL_OVERLAP_PAD_PX > b.y
  );
}

// Space a label keeps clear of on each side of a point on the path.
const PATH_CLEAR_RADIUS_PX = 7;

// Boxes along a path, for `drawLabel` to keep its text off the line being
// edited. The moving robot preview is left out: labels would jump as it plays.
export function reservePathSpace(
  points: ReadonlyArray<{x: number; y: number}>,
  placed: LabelBox[],
): void {
  let last: {x: number; y: number} | null = null;
  for (const p of points) {
    if (last && Math.hypot(p.x - last.x, p.y - last.y) < PATH_CLEAR_RADIUS_PX) {
      continue;
    }
    last = p;
    placed.push({
      x: p.x - PATH_CLEAR_RADIUS_PX,
      y: p.y - PATH_CLEAR_RADIUS_PX,
      w: PATH_CLEAR_RADIUS_PX * 2,
      h: PATH_CLEAR_RADIUS_PX * 2,
    });
  }
}

export function drawLabel(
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
  ctx.font = `11px ${pal.fontLabel}`;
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
    for (const dy of LABEL_CANDIDATE_OFFSETS_PX) {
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

export interface FieldRect {
  topLeftX: number;
  topLeftY: number;
  fieldW: number;
  fieldH: number;
}

export function drawFieldBackground(params: {
  ctx: CanvasRenderingContext2D;
  width: number;
  height: number;
  proj: CanvasProjection;
  pal: CanvasPalette;
  field: FieldDimensions;
  gridSnapM: GridSnapM;
  fieldImage: HTMLImageElement | null;
  fieldImageMarginM: number;
  fieldImageIsCustom?: boolean;
  fieldImageDimensionsM?: FieldDimensions | null;
  theme: ThemeMode;
}): FieldRect {
  const {
    ctx,
    width,
    height,
    proj,
    pal,
    field,
    gridSnapM,
    fieldImage,
    fieldImageMarginM,
    fieldImageIsCustom = false,
    fieldImageDimensionsM = null,
    theme,
  } = params;

  // 1. Canvas ground & field surface
  ctx.fillStyle = pal.bg;
  ctx.fillRect(0, 0, width, height);

  const halfLengthM = field.length_m / 2;
  const halfWidthM = field.width_m / 2;
  const topLeft = fieldToCanvas(-halfLengthM, halfWidthM, proj);
  const fieldW = field.length_m * proj.scale;
  const fieldH = field.width_m * proj.scale;

  ctx.fillStyle = pal.field;
  ctx.fillRect(topLeft.x, topLeft.y, fieldW, fieldH);

  // 1b. Official FRC season year (or custom) field image aligned by `margin_m`
  if (fieldImage && fieldImage.complete && fieldImage.naturalWidth > 0) {
    const centre = fieldToCanvas(0, 0, proj);
    const alpha =
      theme === 'dark' ? FIELD_IMAGE_ALPHA_DARK : FIELD_IMAGE_ALPHA_LIGHT;
    if (fieldImageIsCustom) {
      // Keep user-uploaded images upright and preserve their natural aspect ratio.
      const boxW = (field.length_m + 2 * fieldImageMarginM) * proj.scale;
      const boxH = (field.width_m + 2 * fieldImageMarginM) * proj.scale;
      let drawW = boxW;
      let drawH = boxH;
      if (fieldImage.naturalHeight > 0 && boxH > 0) {
        const imgAspect = fieldImage.naturalWidth / fieldImage.naturalHeight;
        const boxAspect = boxW / boxH;
        if (imgAspect > boxAspect) {
          drawH = boxW / imgAspect;
        } else {
          drawW = boxH * imgAspect;
        }
      }
      ctx.save();
      ctx.translate(centre.x, centre.y);
      ctx.globalAlpha = alpha;
      ctx.drawImage(fieldImage, -drawW / 2, -drawH / 2, drawW, drawH);
      ctx.restore();
    } else {
      // Built-in season PNGs show Blue on the left; the center-origin field
      // frame puts Blue at +X on the right, so built-in presets rotate 180 deg
      // around the field centre and render at their native metric dimensions.
      const baseLenM =
        fieldImageDimensionsM &&
        Number.isFinite(fieldImageDimensionsM.length_m) &&
        fieldImageDimensionsM.length_m > 0
          ? fieldImageDimensionsM.length_m
          : field.length_m;
      const baseWidM =
        fieldImageDimensionsM &&
        Number.isFinite(fieldImageDimensionsM.width_m) &&
        fieldImageDimensionsM.width_m > 0
          ? fieldImageDimensionsM.width_m
          : field.width_m;
      const imageW = (baseLenM + 2 * fieldImageMarginM) * proj.scale;
      const imageH = (baseWidM + 2 * fieldImageMarginM) * proj.scale;
      ctx.save();
      ctx.translate(centre.x, centre.y);
      ctx.rotate(Math.PI);
      ctx.globalAlpha = alpha;
      ctx.drawImage(fieldImage, -imageW / 2, -imageH / 2, imageW, imageH);
      ctx.restore();
    }
  }

  // 2. Metric grid (1 m minor, 2 m major) + viewport-culled snap grid dots
  ctx.save();
  if (fieldImage) ctx.globalAlpha = GRID_OVERLAY_ALPHA;
  ctx.lineWidth = 1;
  for (let x = -Math.floor(halfLengthM); x <= halfLengthM; x++) {
    const p = fieldToCanvas(x, 0, proj);
    ctx.strokeStyle = x % 2 === 0 ? pal.gridMajor : pal.grid;
    ctx.beginPath();
    ctx.moveTo(p.x, topLeft.y);
    ctx.lineTo(p.x, topLeft.y + fieldH);
    ctx.stroke();
  }
  for (let y = -Math.floor(halfWidthM); y <= halfWidthM; y++) {
    const p = fieldToCanvas(0, y, proj);
    ctx.strokeStyle = y % 2 === 0 ? pal.gridMajor : pal.grid;
    ctx.beginPath();
    ctx.moveTo(topLeft.x, p.y);
    ctx.lineTo(topLeft.x + fieldW, p.y);
    ctx.stroke();
  }
  ctx.restore();

  if (gridSnapM > 0 && gridSnapM * proj.scale >= SNAP_DOT_MIN_SPACING_PX) {
    ctx.fillStyle = pal.snapDot;
    const step = gridSnapM;
    const minVisX = Math.max(-halfLengthM, (0 - proj.originX) / proj.scale);
    const maxVisX = Math.min(halfLengthM, (width - proj.originX) / proj.scale);
    const minVisY = Math.max(-halfWidthM, (proj.originY - height) / proj.scale);
    const maxVisY = Math.min(halfWidthM, (proj.originY - 0) / proj.scale);
    const ixMin = Math.ceil(minVisX / step);
    const ixMax = Math.floor(maxVisX / step);
    const iyMin = Math.ceil(minVisY / step);
    const iyMax = Math.floor(maxVisY / step);
    for (let ix = ixMin; ix <= ixMax; ix++) {
      const px = proj.originX + ix * step * proj.scale;
      for (let iy = iyMin; iy <= iyMax; iy++) {
        const py = proj.originY - iy * step * proj.scale;
        ctx.fillRect(px - 1, py - 1, 2, 2);
      }
    }
  }

  // Center line
  const midX = fieldToCanvas(0, 0, proj).x;
  ctx.save();
  ctx.strokeStyle = pal.border;
  ctx.setLineDash([5, 5]);
  ctx.beginPath();
  ctx.moveTo(midX, topLeft.y);
  ctx.lineTo(midX, topLeft.y + fieldH);
  ctx.stroke();
  ctx.restore();

  // Alliance end-wall strips. The canvas shows the field frame whichever
  // alliance is selected (a Red path is drawn flipped), so Blue is always at +X.
  ctx.fillStyle = pal.allianceRed;
  ctx.fillRect(
    topLeft.x - ALLIANCE_WALL_WIDTH_PX,
    topLeft.y,
    ALLIANCE_WALL_WIDTH_PX,
    fieldH,
  );
  ctx.fillStyle = pal.allianceBlue;
  ctx.fillRect(topLeft.x + fieldW, topLeft.y, ALLIANCE_WALL_WIDTH_PX, fieldH);

  ctx.strokeStyle = pal.border;
  ctx.lineWidth = 1.5;
  ctx.strokeRect(topLeft.x, topLeft.y, fieldW, fieldH);

  // Backed axis annotations stay legible over season PNG outer margins.
  drawLabel(
    ctx,
    pal,
    'Blue wall, +X',
    topLeft.x + fieldW,
    topLeft.y - AXIS_LABEL_OFFSET_PX,
    pal.axisLabel,
    'right',
  );
  return {topLeftX: topLeft.x, topLeftY: topLeft.y, fieldW, fieldH};
}

// Physical AprilTags are fixed to the physical field frame on both alliances.
export function drawAprilTags(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  apriltags: readonly AprilTagMarker[];
  placedLabels?: LabelBox[];
}): void {
  const {ctx, proj, pal, apriltags, placedLabels} = params;
  for (const tag of apriltags) {
    if (
      !Number.isFinite(tag.x_m) ||
      !Number.isFinite(tag.y_m) ||
      !Number.isFinite(tag.yaw_rad)
    ) {
      continue;
    }
    const c = fieldToCanvas(tag.x_m, tag.y_m, proj);
    ctx.save();
    ctx.translate(c.x, c.y);
    ctx.rotate(-tag.yaw_rad);
    ctx.fillStyle = pal.apriltag;
    ctx.strokeStyle = pal.apriltag;
    ctx.lineWidth = 2;
    ctx.fillRect(-3, -6, 6, 12);
    ctx.beginPath();
    ctx.moveTo(3, 0);
    ctx.lineTo(12, 0);
    ctx.stroke();
    ctx.restore();
    drawLabel(
      ctx,
      pal,
      `#${tag.id}`,
      c.x,
      c.y - 9,
      pal.apriltag,
      'center',
      placedLabels,
    );
  }
}

export function drawObstacles(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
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
    evaluation,
    alliance,
    flip,
    selection,
    placedLabels,
  } = params;
  spec.obstacles.forEach((obs, i) => {
    const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, flip);
    const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
    const rPx = Math.max(MIN_OBSTACLE_RADIUS_PX, obs.radius_m * proj.scale);
    const evalObs = evaluation?.obstacles[i];
    const isSel = selection?.kind === 'obstacle' && selection.index === i;

    if (evalObs && evalObs.min_clearance_m > 0) {
      ctx.save();
      ctx.strokeStyle = pal.obstacleClear;
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(
        c.x,
        c.y,
        rPx + evalObs.min_clearance_m * proj.scale,
        0,
        Math.PI * 2,
      );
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
}
