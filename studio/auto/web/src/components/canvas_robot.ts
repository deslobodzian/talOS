// Live pit telemetry overlay & scrubbed swerve robot ghost Canvas 2D renderers
// for the autonomous field editor (`canvas_draw.ts`).

import {
  type CanvasProjection,
  clamp,
  computeModuleKinematics,
  fieldToCanvas,
  sampleAtArcLength,
  transformAngleForAlliance,
  transformPointForAlliance,
} from '../field_math';
import type {PoseRingBuffer} from '../telemetry_client';
import type {
  Alliance,
  AllianceFlip,
  RobotFootprint,
  TelemetryConnectionState,
  EvaluatedSample,
} from '../types';
import type {CanvasPalette} from './canvas_field';

const GRIP_WARN_THRESHOLD = 0.85;
const GRIP_OVER_THRESHOLD = 1.0;
const STALE_SPLINE_ALPHA = 0.4;
const MIN_MODULE_SPEED_EPS_MPS = 0.05;
const FALLBACK_SPEED_EPS_MPS = 1e-3;
const SWERVE_POD_LENGTH_M = 0.16;
const SWERVE_POD_WIDTH_M = 0.08;
const FRONT_CHEVRON_MIN_PX = 5;
const FRONT_CHEVRON_MAX_PX = 9;

function drawFrontIndicator(
  ctx: CanvasRenderingContext2D,
  hl: number,
  hw: number,
  color: string,
  tipExtensionRatio = 1.0,
): void {
  const arrowTipX = hl * tipExtensionRatio;
  const chevronPx = clamp(
    Math.min(hl, hw) * 0.42,
    FRONT_CHEVRON_MIN_PX,
    FRONT_CHEVRON_MAX_PX,
  );
  // Emphasize the +X front bumper edge so length vs width orientation is clear.
  ctx.strokeStyle = color;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(hl, -hw);
  ctx.lineTo(hl, hw);
  ctx.stroke();

  // Centerline heading shaft + forward chevron pointing along +X.
  ctx.lineWidth = 1.75;
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(arrowTipX, 0);
  ctx.stroke();

  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(arrowTipX, 0);
  ctx.lineTo(arrowTipX - chevronPx, -chevronPx * 0.65);
  ctx.lineTo(arrowTipX - chevronPx, chevronPx * 0.65);
  ctx.closePath();
  ctx.fill();
}

export function drawLiveTelemetryOverlay(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  fp: RobotFootprint;
  halfLenM: number;
  halfWidM: number;
  alliance: Alliance;
  flip: AllianceFlip;
  showLiveTrail: boolean;
  telemetry: TelemetryConnectionState;
  trail: PoseRingBuffer;
}): void {
  const {
    ctx,
    proj,
    pal,
    fp,
    halfLenM,
    halfWidM,
    alliance,
    flip,
    showLiveTrail,
    telemetry,
    trail,
  } = params;

  // Live `/telemetry` publishes poses in native physical WPILib field coordinates
  // (+X Blue wall, -X Red wall) and must never be alliance-flipped. Offline
  // `replay` streams Blue-origin waypoints, so only replay transforms for Red.
  const shouldFlipForAlliance = telemetry.mode === 'replay';

  if (showLiveTrail && trail.size() > 0) {
    ctx.save();
    ctx.strokeStyle =
      telemetry.status === 'stale' ? pal.liveStale : pal.liveTrail;
    ctx.lineWidth = 2;
    ctx.beginPath();
    let started = false;
    trail.forEach(rawPt => {
      if (!Number.isFinite(rawPt.x_m) || !Number.isFinite(rawPt.y_m)) {
        started = false;
        return;
      }
      const pt = shouldFlipForAlliance
        ? transformPointForAlliance(rawPt.x_m, rawPt.y_m, alliance, flip)
        : rawPt;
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
    if (
      Number.isFinite(lp.x_m) &&
      Number.isFinite(lp.y_m) &&
      Number.isFinite(lp.yaw_rad)
    ) {
      const pt = shouldFlipForAlliance
        ? transformPointForAlliance(lp.x_m, lp.y_m, alliance, flip)
        : {x_m: lp.x_m, y_m: lp.y_m};
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const yaw = shouldFlipForAlliance
        ? transformAngleForAlliance(lp.yaw_rad, alliance, flip)
        : lp.yaw_rad;
      const color =
        telemetry.status === 'stale' || !lp.valid
          ? pal.liveStale
          : pal.livePose;
      ctx.save();
      ctx.translate(c.x, c.y);
      ctx.rotate(-yaw);
      const hl = halfLenM * proj.scale;
      const hw = halfWidM * proj.scale;
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 3]);
      ctx.strokeRect(
        -hl,
        -hw,
        fp.length_m * proj.scale,
        fp.width_m * proj.scale,
      );
      ctx.setLineDash([]);
      drawFrontIndicator(ctx, hl, hw, color, 1.15);
      ctx.restore();
    }
  }
}

export function drawScrubbedRobotGhost(params: {
  ctx: CanvasRenderingContext2D;
  proj: CanvasProjection;
  pal: CanvasPalette;
  samples: readonly EvaluatedSample[];
  scrubS: number;
  halfLenM: number;
  halfWidM: number;
  modules: RobotFootprint['modules'];
  isEvalStale: boolean;
}): void {
  const {
    ctx,
    proj,
    pal,
    samples,
    scrubS,
    halfLenM,
    halfWidM,
    modules,
    isEvalStale,
  } = params;
  const ghost = sampleAtArcLength(samples, scrubS);
  if (
    !ghost ||
    !Number.isFinite(ghost.x_m) ||
    !Number.isFinite(ghost.y_m) ||
    !Number.isFinite(ghost.heading_rad)
  ) {
    return;
  }

  const gc = fieldToCanvas(ghost.x_m, ghost.y_m, proj);
  ctx.save();
  if (isEvalStale) ctx.globalAlpha = STALE_SPLINE_ALPHA;
  ctx.translate(gc.x, gc.y);
  ctx.rotate(-ghost.heading_rad);

  const hl = halfLenM * proj.scale;
  const hw = halfWidM * proj.scale;
  ctx.fillStyle = pal.ghostFill;
  ctx.strokeStyle = pal.ghostStroke;
  ctx.lineWidth = 1.75;
  ctx.fillRect(-hl, -hw, hl * 2, hw * 2);
  ctx.strokeRect(-hl, -hw, hl * 2, hw * 2);

  drawFrontIndicator(ctx, hl, hw, pal.ghostStroke);

  // Compute fallback module kinematics if a fixture omitted module_angles_rad.
  let fallbackKin: {
    angles_rad: [number, number, number, number];
    speeds_mps: [number, number, number, number];
  } | null = null;
  if (!ghost.module_angles_rad) {
    const idxNearest = samples.findIndex(s => s.s_m >= ghost.s_m);
    const i0 = Math.max(
      0,
      (idxNearest < 0 ? samples.length - 1 : idxNearest) - 1,
    );
    const i1 = Math.min(samples.length - 1, i0 + 1);
    const tangentRad =
      i1 > i0
        ? Math.atan2(
            samples[i1].y_m - samples[i0].y_m,
            samples[i1].x_m - samples[i0].x_m,
          )
        : ghost.heading_rad;
    const dheadingDs =
      ghost.speed_mps > FALLBACK_SPEED_EPS_MPS
        ? ghost.omega_radps / ghost.speed_mps
        : 0;
    fallbackKin = computeModuleKinematics(
      ghost.heading_rad,
      tangentRad,
      ghost.speed_mps,
      ghost.omega_radps,
      dheadingDs,
      modules,
    );
  }

  const podLen = clamp(SWERVE_POD_LENGTH_M * proj.scale, 9, 18);
  const podWid = clamp(SWERVE_POD_WIDTH_M * proj.scale, 4.5, 9);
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
      grip > GRIP_OVER_THRESHOLD
        ? pal.gripOver
        : grip >= GRIP_WARN_THRESHOLD
          ? pal.gripWarn
          : pal.gripCalm;
    const vecLen =
      modSpeedMps > MIN_MODULE_SPEED_EPS_MPS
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
