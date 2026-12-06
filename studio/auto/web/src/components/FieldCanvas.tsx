// Center focal point: High-DPI true-scale field <canvas> editor + direct tool
// bar. Reads exact CSS custom properties via `getComputedStyle` on every draw
// and keeps high-rate pit pose trails in a ref/ring buffer rendered via
// `requestAnimationFrame` (zero React state churn per telemetry frame).

import React, {useCallback, useEffect, useRef, useState} from 'react';
import {
  canvasToField,
  clamp,
  computeFieldProjection,
  effectiveWaypointTangent,
  fieldToCanvas,
  nearestArcLengthForPoint,
  ROBOT_HALF_LENGTH_M,
  ROBOT_HALF_WIDTH_M,
  sampleAtArcLength,
  transformAngleForAlliance,
  transformPointForAlliance,
  WHEEL_OFFSETS_M,
  wrapAngleRad,
} from '../field_math';
import {
  evaluateStampEligibility,
  type PitTelemetryClient,
} from '../telemetry_client';
import type {
  Alliance,
  EvaluateSuccessResponse,
  FieldDimensions,
  Selection,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from '../types';
import {
  IconCursor,
  IconFit,
  IconFlag,
  IconObstacle,
  IconPause,
  IconPlay,
  IconRedo,
  IconStamp,
  IconUndo,
  IconWaypoint,
} from './Icons';

export interface FieldCanvasProps {
  field: FieldDimensions;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  alliance: Alliance;
  theme: ThemeMode;
  tool: ToolMode;
  selection: Selection;
  scrubS: number;
  isPlaying: boolean;
  canUndo: boolean;
  canRedo: boolean;
  isViewerMode: boolean;
  showLiveTrail: boolean;
  telemetry: TelemetryConnectionState;
  telemetryClient: PitTelemetryClient;
  onToolChange: (tool: ToolMode) => void;
  onSelect: (sel: Selection) => void;
  onScrubChange: (s_m: number) => void;
  onTogglePlay: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onRequestStampPose: () => void;
}

interface CanvasPalette {
  bg: string;
  field: string;
  grid: string;
  gridMajor: string;
  border: string;
  axisLabel: string;
  corridor: string;
  corridorStroke: string;
  path: string;
  pathClamped: string;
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

function readCanvasPalette(): CanvasPalette {
  const s = getComputedStyle(document.documentElement);
  const g = (name: string, fallback: string) =>
    s.getPropertyValue(name).trim() || fallback;
  return {
    bg: g('--canvas-bg', '#e6ebf1'),
    field: g('--canvas-field', '#f9fafb'),
    grid: g('--canvas-grid', '#d6dde6'),
    gridMajor: g('--canvas-grid-major', '#b8c3d1'),
    border: g('--canvas-border', '#68778a'),
    axisLabel: g('--canvas-axis-label', '#344050'),
    corridor: g('--canvas-corridor', 'rgba(20, 86, 184, 0.14)'),
    corridorStroke: g('--canvas-corridor-stroke', 'rgba(20, 86, 184, 0.4)'),
    path: g('--canvas-path', '#1456b8'),
    pathClamped: g('--canvas-path-clamped', '#8a4b00'),
    waypoint: g('--canvas-waypoint', '#ffffff'),
    waypointStroke: g('--canvas-waypoint-stroke', '#1456b8'),
    waypointSelected: g('--canvas-waypoint-selected', '#131820'),
    stopFill: g('--canvas-stop-fill', '#8a4b00'),
    handle: g('--canvas-handle', '#505e70'),
    obstacleFill: g('--canvas-obstacle-fill', 'rgba(179, 30, 36, 0.14)'),
    obstacleStroke: g('--canvas-obstacle-stroke', '#b31e24'),
    obstacleClear: g('--canvas-obstacle-clear', '#505e70'),
    event: g('--canvas-event', '#0f6e3d'),
    ghostFill: g('--canvas-ghost-fill', 'rgba(20, 86, 184, 0.18)'),
    ghostStroke: g('--canvas-ghost-stroke', '#131820'),
    liveTrail: g('--canvas-live-trail', '#0f6e3d'),
    livePose: g('--canvas-live-pose', '#0f6e3d'),
    liveStale: g('--canvas-live-stale', '#8a4b00'),
    gripCalm: g('--strip-grip-calm', '#9aa6b5'),
    gripWarn: g('--strip-grip-warn', '#c47400'),
    gripOver: g('--strip-grip-over', '#c2252b'),
    allianceBlue: g('--alliance-blue', '#1456b8'),
    allianceRed: g('--alliance-red', '#b32420'),
    fontMono: g('--font-mono', 'ui-monospace, monospace'),
  };
}

type DragTarget =
  | {kind: 'waypoint'; index: number; recorded: boolean}
  | {kind: 'tangent'; index: number; sign: 1 | -1; recorded: boolean}
  | {kind: 'heading'; index: number; recorded: boolean}
  | {kind: 'obstacle'; index: number; recorded: boolean}
  | {kind: 'pan'; startX: number; startY: number; origPanX: number; origPanY: number};

export const FieldCanvas: React.FC<FieldCanvasProps> = ({
  field,
  spec,
  evaluation,
  alliance,
  theme,
  tool,
  selection,
  scrubS,
  isPlaying,
  canUndo,
  canRedo,
  isViewerMode,
  showLiveTrail,
  telemetry,
  telemetryClient,
  onToolChange,
  onSelect,
  onScrubChange,
  onTogglePlay,
  onUndo,
  onRedo,
  onMutateSpec,
  onRequestStampPose,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [size, setSize] = useState({width: 760, height: 420});
  const [zoom, setZoom] = useState(1);
  const [pan, setPan] = useState({x: 0, y: 0});
  const [cursorField, setCursorField] = useState<{x_m: number; y_m: number} | null>(null);

  const dragRef = useRef<DragTarget | null>(null);
  const rafRef = useRef<number>(0);

  // Measure container size via ResizeObserver.
  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(entries => {
      const rect = entries[0]?.contentRect;
      if (!rect) return;
      const w = Math.max(200, Math.floor(rect.width));
      const h = Math.max(200, Math.floor(rect.height));
      setSize(prev => (prev.width === w && prev.height === h ? prev : {width: w, height: h}));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.round(size.width * dpr);
    const targetH = Math.round(size.height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(dpr, dpr);

    const pal = readCanvasPalette();
    const proj = computeFieldProjection(size.width, size.height, field, zoom, pan.x, pan.y);

    // 1. Canvas ground
    ctx.fillStyle = pal.bg;
    ctx.fillRect(0, 0, size.width, size.height);

    const topLeft = fieldToCanvas(0, field.width_m, proj);
    const fieldW = field.length_m * proj.scale;
    const fieldH = field.width_m * proj.scale;

    // 2. True-scale field surface
    ctx.fillStyle = pal.field;
    ctx.fillRect(topLeft.x, topLeft.y, fieldW, fieldH);

    // 3. Metric grid (1 m minor, 2 m major)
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

    // Alliance end-wall strips (flips with Blue / Red perspective)
    const leftWallColor = alliance === 'blue' ? pal.allianceBlue : pal.allianceRed;
    const rightWallColor = alliance === 'blue' ? pal.allianceRed : pal.allianceBlue;
    ctx.fillStyle = leftWallColor;
    ctx.fillRect(topLeft.x - 4, topLeft.y, 4, fieldH);
    ctx.fillStyle = rightWallColor;
    ctx.fillRect(topLeft.x + fieldW, topLeft.y, 4, fieldH);

    // Field border
    ctx.strokeStyle = pal.border;
    ctx.lineWidth = 1.5;
    ctx.strokeRect(topLeft.x, topLeft.y, fieldW, fieldH);

    // Helper: crisp halo-backed label so canvas annotations never tangle with grid/path lines
    const drawLabel = (
      text: string,
      x: number,
      y: number,
      color: string,
      align: CanvasTextAlign = 'left',
    ) => {
      ctx.save();
      ctx.font = `11px ${pal.fontMono}`;
      ctx.textAlign = align;
      ctx.lineWidth = 3.5;
      ctx.lineJoin = 'round';
      ctx.strokeStyle = pal.field;
      ctx.strokeText(text, x, y);
      ctx.fillStyle = color;
      ctx.fillText(text, x, y);
      ctx.restore();
    };

    // Axis & scale annotations (top corners so bottom HUD never collides)
    ctx.font = `11px ${pal.fontMono}`;
    ctx.fillStyle = pal.axisLabel;
    ctx.textAlign = 'left';
    ctx.fillText(
      alliance === 'blue' ? 'BLUE WALL (0, 0)' : 'RED WALL (flipped view)',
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

    // 4. Evaluated corridor band & spline curve
    const samples = evaluation?.samples ?? [];
    if (samples.length >= 2) {
      // Corridor fill ribbon
      ctx.save();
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

      // Zone highlights along path
      for (let zi = 0; zi < spec.zones.length; zi++) {
        const z = spec.zones[zi];
        const isSel = selection?.kind === 'zone' && selection.index === zi;
        const zonePts = samples.filter(s => s.s_m >= z.s_start_m && s.s_m <= z.s_end_m);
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

      // Centerline path colored by traction/speed clamping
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
    }

    // 5. Obstacles & clearances
    spec.obstacles.forEach((obs, i) => {
      const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const rPx = Math.max(6, obs.radius_m * proj.scale);
      const evalObs = evaluation?.obstacles[i];
      const isSel = selection?.kind === 'obstacle' && selection.index === i;

      // Clearance ring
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

      // Halo-backed label offset cleanly above/below obstacle to prevent overlap
      const clrText =
        evalObs !== undefined ? ` (${evalObs.min_clearance_m.toFixed(2)}m)` : '';
      const labelY = i % 2 === 0 ? c.y - rPx - 6 : c.y + rPx + 14;
      drawLabel(
        `${obs.name}${clrText}`,
        c.x,
        labelY,
        evalObs?.collided ? pal.obstacleStroke : pal.axisLabel,
        'center',
      );
    });

    // 6. Spatial event markers
    const markers = evaluation?.markers ?? [];
    markers.forEach((m, i) => {
      const c = fieldToCanvas(m.x_m, m.y_m, proj);
      const isSel = selection?.kind === 'event' && selection.index === i;
      ctx.save();
      ctx.translate(c.x, c.y);
      ctx.fillStyle = pal.event;
      ctx.strokeStyle = isSel ? pal.waypointSelected : pal.waypoint;
      ctx.lineWidth = isSel ? 2.5 : 1.5;
      ctx.beginPath();
      ctx.moveTo(0, -7);
      ctx.lineTo(7, 0);
      ctx.lineTo(0, 7);
      ctx.lineTo(-7, 0);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
      const evY = i % 2 === 0 ? c.y - 11 : c.y + 18;
      drawLabel(m.name, c.x, evY, pal.event, 'center');
    });

    // 7. Waypoints, heading arrows, and tangent handles
    spec.waypoints.forEach((wp, i) => {
      const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const heading = transformAngleForAlliance(wp.heading_rad, alliance);
      const isSel = selection?.kind === 'waypoint' && selection.index === i;

      // Tangent handles for selected waypoint
      if (isSel) {
        const tang = effectiveWaypointTangent(spec.waypoints, i);
        const tangAngle = transformAngleForAlliance(tang.angleRad, alliance);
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

      // Heading vector
      const headLen = isSel ? 26 : 18;
      const hx = c.x + Math.cos(heading) * headLen;
      const hy = c.y - Math.sin(heading) * headLen;
      ctx.strokeStyle = isSel ? pal.waypointSelected : pal.waypointStroke;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(c.x, c.y);
      ctx.lineTo(hx, hy);
      ctx.stroke();

      // Waypoint marker (square for stop, circle otherwise)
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

      // Waypoint index with clean halo
      drawLabel(`W${i + 1}`, c.x + 11, c.y + 4, pal.axisLabel, 'left');
    });

    // 8. Live / recorded pit pose trail (read directly from ring buffer)
    if (showLiveTrail && telemetryClient.trail.size() > 0) {
      ctx.save();
      ctx.strokeStyle =
        telemetry.status === 'stale' ? pal.liveStale : pal.liveTrail;
      ctx.lineWidth = 2;
      ctx.beginPath();
      let started = false;
      telemetryClient.trail.forEach(rawPt => {
        const pt = transformPointForAlliance(rawPt.x_m, rawPt.y_m, alliance, field);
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

    // Live robot pose reticle
    if (telemetry.latest_pose && telemetry.status !== 'offline') {
      const lp = telemetry.latest_pose;
      const pt = transformPointForAlliance(lp.x_m, lp.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const yaw = transformAngleForAlliance(lp.yaw_rad, alliance);
      const color =
        telemetry.status === 'stale' || !lp.valid ? pal.liveStale : pal.livePose;
      ctx.save();
      ctx.translate(c.x, c.y);
      ctx.rotate(-yaw);
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 3]);
      ctx.strokeRect(
        -ROBOT_HALF_LENGTH_M * proj.scale,
        -ROBOT_HALF_WIDTH_M * proj.scale,
        ROBOT_HALF_LENGTH_M * 2 * proj.scale,
        ROBOT_HALF_WIDTH_M * 2 * proj.scale,
      );
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(ROBOT_HALF_LENGTH_M * proj.scale * 1.15, 0);
      ctx.stroke();
      ctx.restore();
    }

    // 9. Robot footprint ghost at scrubS with 4 wheel grip vectors
    const ghost = sampleAtArcLength(samples, scrubS);
    if (ghost) {
      const gc = fieldToCanvas(ghost.x_m, ghost.y_m, proj);
      ctx.save();
      ctx.translate(gc.x, gc.y);
      ctx.rotate(-ghost.heading_rad);

      const hl = ROBOT_HALF_LENGTH_M * proj.scale;
      const hw = ROBOT_HALF_WIDTH_M * proj.scale;
      ctx.fillStyle = pal.ghostFill;
      ctx.strokeStyle = pal.ghostStroke;
      ctx.lineWidth = 1.75;
      ctx.fillRect(-hl, -hw, hl * 2, hw * 2);
      ctx.strokeRect(-hl, -hw, hl * 2, hw * 2);

      // Front indicator
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(hl, 0);
      ctx.stroke();

      // 4 swerve wheel vectors (FL, FR, RL, RR)
      WHEEL_OFFSETS_M.forEach(([wx, wy], idx) => {
        const px = wx * proj.scale;
        const py = -wy * proj.scale;
        const grip = ghost.wheel_grip[idx] ?? 0;
        const vecLen = clamp(6 + grip * 14, 6, 22);
        ctx.strokeStyle =
          grip > 1.0 ? pal.gripOver : grip >= 0.85 ? pal.gripWarn : pal.gripCalm;
        ctx.fillStyle = ctx.strokeStyle;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(px, py);
        ctx.lineTo(px + vecLen, py);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(px, py, 2.5, 0, Math.PI * 2);
        ctx.fill();
      });

      ctx.restore();
    }

    ctx.restore();
  }, [
    alliance,
    evaluation,
    field,
    pan.x,
    pan.y,
    scrubS,
    selection,
    showLiveTrail,
    size.height,
    size.width,
    spec.default_corridor_m,
    spec.obstacles,
    spec.waypoints,
    spec.zones,
    telemetry.latest_pose,
    telemetry.status,
    telemetryClient.trail,
    theme,
    zoom,
  ]);

  // Schedule draw via requestAnimationFrame on prop updates or live telemetry frames.
  useEffect(() => {
    const schedule = () => {
      if (rafRef.current) cancelAnimationFrame(rafRef.current);
      rafRef.current = requestAnimationFrame(draw);
    };
    schedule();
    const unsub = telemetryClient.subscribeFrames(schedule);
    return () => {
      unsub();
      if (rafRef.current) cancelAnimationFrame(rafRef.current);
    };
  }, [draw, telemetryClient]);

  const getLocalCoords = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    return {px: e.clientX - rect.left, py: e.clientY - rect.top};
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const {px, py} = getLocalCoords(e);
    const proj = computeFieldProjection(size.width, size.height, field, zoom, pan.x, pan.y);
    const displayPt = canvasToField(px, py, proj);
    const bluePt = transformPointForAlliance(
      clamp(displayPt.x_m, 0.2, field.length_m - 0.2),
      clamp(displayPt.y_m, 0.2, field.width_m - 0.2),
      alliance,
      field,
    );

    // Middle-click or Shift+click pans canvas.
    if (e.button === 1 || e.shiftKey) {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {
        kind: 'pan',
        startX: e.clientX,
        startY: e.clientY,
        origPanX: pan.x,
        origPanY: pan.y,
      };
      return;
    }

    // Insertion tools (desktop only)
    if (!isViewerMode && tool === 'add_waypoint') {
      const nextIdx = spec.waypoints.length;
      onMutateSpec(prev => ({
        ...prev,
        waypoints: [
          ...prev.waypoints,
          {
            x_m: Number(bluePt.x_m.toFixed(3)),
            y_m: Number(bluePt.y_m.toFixed(3)),
            heading_rad: 0,
          },
        ],
      }));
      onSelect({kind: 'waypoint', index: nextIdx});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'add_obstacle') {
      const nextIdx = spec.obstacles.length;
      onMutateSpec(prev => ({
        ...prev,
        obstacles: [
          ...prev.obstacles,
          {
            name: `obstacle_${nextIdx + 1}`,
            x_m: Number(bluePt.x_m.toFixed(3)),
            y_m: Number(bluePt.y_m.toFixed(3)),
            radius_m: 0.4,
          },
        ],
      }));
      onSelect({kind: 'obstacle', index: nextIdx});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'add_event') {
      const samples = evaluation?.samples ?? [];
      const nearestS = nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m);
      const nextIdx = spec.events.length;
      onMutateSpec(prev => ({
        ...prev,
        events: [
          ...prev.events,
          {
            name: `event_${nextIdx + 1}`,
            s_m: Number(nearestS.toFixed(2)),
            action: 'intake_on',
          },
        ],
      }));
      onSelect({kind: 'event', index: nextIdx});
      onToolChange('select');
      return;
    }

    // Hit-test tangent & heading handles on selected waypoint first (desktop only).
    if (!isViewerMode && selection?.kind === 'waypoint' && spec.waypoints[selection.index]) {
      const i = selection.index;
      const wp = spec.waypoints[i];
      const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const tang = effectiveWaypointTangent(spec.waypoints, i);
      const tangAngle = transformAngleForAlliance(tang.angleRad, alliance);
      const hLen = clamp(tang.strengthM * proj.scale * 0.55, 24, 90);
      const outX = c.x + Math.cos(tangAngle) * hLen;
      const outY = c.y - Math.sin(tangAngle) * hLen;
      const inX = c.x - Math.cos(tangAngle) * hLen;
      const inY = c.y + Math.sin(tangAngle) * hLen;

      if (Math.hypot(px - outX, py - outY) <= 13) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'tangent', index: i, sign: 1, recorded: false};
        return;
      }
      if (Math.hypot(px - inX, py - inY) <= 13) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'tangent', index: i, sign: -1, recorded: false};
        return;
      }
      const heading = transformAngleForAlliance(wp.heading_rad, alliance);
      const headX = c.x + Math.cos(heading) * 26;
      const headY = c.y - Math.sin(heading) * 26;
      if (Math.hypot(px - headX, py - headY) <= 12) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'heading', index: i, recorded: false};
        return;
      }
    }

    // Hit-test waypoints
    for (let i = 0; i < spec.waypoints.length; i++) {
      const wp = spec.waypoints[i];
      const pt = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      if (Math.hypot(px - c.x, py - c.y) <= 15) {
        onSelect({kind: 'waypoint', index: i});
        if (!isViewerMode) {
          e.currentTarget.setPointerCapture(e.pointerId);
          dragRef.current = {kind: 'waypoint', index: i, recorded: false};
        }
        return;
      }
    }

    // Hit-test event markers
    const markers = evaluation?.markers ?? [];
    for (let i = 0; i < markers.length; i++) {
      const c = fieldToCanvas(markers[i].x_m, markers[i].y_m, proj);
      if (Math.hypot(px - c.x, py - c.y) <= 14) {
        onSelect({kind: 'event', index: i});
        onScrubChange(markers[i].s_m);
        return;
      }
    }

    // Hit-test obstacles
    for (let i = 0; i < spec.obstacles.length; i++) {
      const obs = spec.obstacles[i];
      const pt = transformPointForAlliance(obs.x_m, obs.y_m, alliance, field);
      const c = fieldToCanvas(pt.x_m, pt.y_m, proj);
      const rPx = Math.max(12, obs.radius_m * proj.scale);
      if (Math.hypot(px - c.x, py - c.y) <= rPx) {
        onSelect({kind: 'obstacle', index: i});
        if (!isViewerMode) {
          e.currentTarget.setPointerCapture(e.pointerId);
          dragRef.current = {kind: 'obstacle', index: i, recorded: false};
        }
        return;
      }
    }

    // Click near evaluated path scrubs ghost position
    const samples = evaluation?.samples ?? [];
    if (samples.length > 0) {
      const nearestS = nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m);
      const nearSample = sampleAtArcLength(samples, nearestS);
      if (nearSample) {
        const nc = fieldToCanvas(nearSample.x_m, nearSample.y_m, proj);
        if (Math.hypot(px - nc.x, py - nc.y) <= 18) {
          onScrubChange(nearestS);
          return;
        }
      }
    }

    onSelect(null);
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const {px, py} = getLocalCoords(e);
    const proj = computeFieldProjection(size.width, size.height, field, zoom, pan.x, pan.y);
    const displayPt = canvasToField(px, py, proj);
    setCursorField(displayPt);

    const drag = dragRef.current;
    if (!drag) return;

    if (drag.kind === 'pan') {
      setPan({
        x: drag.origPanX + (e.clientX - drag.startX),
        y: drag.origPanY + (e.clientY - drag.startY),
      });
      return;
    }

    if (isViewerMode) return;

    const clampedDisplay = {
      x_m: clamp(displayPt.x_m, 0.1, field.length_m - 0.1),
      y_m: clamp(displayPt.y_m, 0.1, field.width_m - 0.1),
    };
    const bluePt = transformPointForAlliance(
      clampedDisplay.x_m,
      clampedDisplay.y_m,
      alliance,
      field,
    );

    const shouldRecord = !drag.recorded;
    if (shouldRecord) drag.recorded = true;

    if (drag.kind === 'waypoint') {
      onMutateSpec(prev => {
        const nextWps = prev.waypoints.slice();
        const cur = nextWps[drag.index];
        if (!cur) return prev;
        nextWps[drag.index] = {
          ...cur,
          x_m: Number(bluePt.x_m.toFixed(3)),
          y_m: Number(bluePt.y_m.toFixed(3)),
        };
        return {...prev, waypoints: nextWps};
      }, shouldRecord);
    } else if (drag.kind === 'tangent') {
      const wp = spec.waypoints[drag.index];
      if (!wp) return;
      const wpDisplay = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field);
      const dx = (clampedDisplay.x_m - wpDisplay.x_m) * drag.sign;
      const dy = (clampedDisplay.y_m - wpDisplay.y_m) * drag.sign;
      const dist = Math.hypot(dx, dy);
      const displayAngle = Math.atan2(dy, dx);
      const blueAngle = transformAngleForAlliance(displayAngle, alliance);
      onMutateSpec(prev => {
        const nextWps = prev.waypoints.slice();
        const cur = nextWps[drag.index];
        if (!cur) return prev;
        nextWps[drag.index] = {
          ...cur,
          tangent_rad: Number(wrapAngleRad(blueAngle).toFixed(4)),
          tangent_strength: Number(clamp(dist / 0.55, 0.25, 4.0).toFixed(3)),
        };
        return {...prev, waypoints: nextWps};
      }, shouldRecord);
    } else if (drag.kind === 'heading') {
      const wp = spec.waypoints[drag.index];
      if (!wp) return;
      const wpDisplay = transformPointForAlliance(wp.x_m, wp.y_m, alliance, field);
      const displayAngle = Math.atan2(
        clampedDisplay.y_m - wpDisplay.y_m,
        clampedDisplay.x_m - wpDisplay.x_m,
      );
      const blueAngle = transformAngleForAlliance(displayAngle, alliance);
      onMutateSpec(prev => {
        const nextWps = prev.waypoints.slice();
        const cur = nextWps[drag.index];
        if (!cur) return prev;
        nextWps[drag.index] = {
          ...cur,
          heading_rad: Number(wrapAngleRad(blueAngle).toFixed(4)),
        };
        return {...prev, waypoints: nextWps};
      }, shouldRecord);
    } else if (drag.kind === 'obstacle') {
      onMutateSpec(prev => {
        const nextObs = prev.obstacles.slice();
        const cur = nextObs[drag.index];
        if (!cur) return prev;
        nextObs[drag.index] = {
          ...cur,
          x_m: Number(bluePt.x_m.toFixed(3)),
          y_m: Number(bluePt.y_m.toFixed(3)),
        };
        return {...prev, obstacles: nextObs};
      }, shouldRecord);
    }
  };

  const handlePointerUp = () => {
    dragRef.current = null;
  };

  const handleWheel = (e: React.WheelEvent<HTMLCanvasElement>) => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    setZoom(z => clamp(Number((z * factor).toFixed(3)), 0.7, 4.5));
  };

  const stampEligibility = evaluateStampEligibility(telemetry, Date.now());
  const stampDisabled = isViewerMode || !stampEligibility.allowed;
  const stampTitle = isViewerMode
    ? 'Geometry editing is disabled below 768px.'
    : stampEligibility.reason;

  return (
    <>
      <div className="stage-toolbar" role="toolbar" aria-label="Field editor tools">
        <div className="toolbar-group">
          <button
            type="button"
            className={`btn ${tool === 'select' ? 'btn-active' : ''}`}
            aria-pressed={tool === 'select'}
            onClick={() => onToolChange('select')}
            title="Select and drag waypoints or obstacles"
          >
            <IconCursor />
            <span>Select</span>
          </button>
          <button
            type="button"
            className={`btn ${tool === 'add_waypoint' ? 'btn-active' : ''}`}
            aria-pressed={tool === 'add_waypoint'}
            disabled={isViewerMode}
            onClick={() => onToolChange('add_waypoint')}
            title={
              isViewerMode
                ? 'Geometry editing is disabled below 768px'
                : 'Click on field to append a waypoint'
            }
          >
            <IconWaypoint />
            <span>Waypoint</span>
          </button>
          <button
            type="button"
            className={`btn ${tool === 'add_obstacle' ? 'btn-active' : ''}`}
            aria-pressed={tool === 'add_obstacle'}
            disabled={isViewerMode}
            onClick={() => onToolChange('add_obstacle')}
            title={
              isViewerMode
                ? 'Geometry editing is disabled below 768px'
                : 'Click on field to place an obstacle'
            }
          >
            <IconObstacle />
            <span>Obstacle</span>
          </button>
          <button
            type="button"
            className={`btn ${tool === 'add_event' ? 'btn-active' : ''}`}
            aria-pressed={tool === 'add_event'}
            disabled={isViewerMode}
            onClick={() => onToolChange('add_event')}
            title={
              isViewerMode
                ? 'Geometry editing is disabled below 768px'
                : 'Click near path to add an action trigger'
            }
          >
            <IconFlag />
            <span>Event</span>
          </button>
        </div>

        <div className="toolbar-group">
          <button
            type="button"
            className="btn"
            onClick={onTogglePlay}
            aria-label={isPlaying ? 'Pause ghost preview' : 'Play ghost preview'}
            data-testid="play-toggle"
          >
            {isPlaying ? <IconPause /> : <IconPlay />}
            <span>{isPlaying ? 'Pause' : 'Play'}</span>
          </button>

          <button
            type="button"
            className="btn btn-icon"
            onClick={onUndo}
            disabled={!canUndo || isViewerMode}
            aria-label="Undo"
            title="Undo (Ctrl+Z)"
          >
            <IconUndo />
          </button>
          <button
            type="button"
            className="btn btn-icon"
            onClick={onRedo}
            disabled={!canRedo || isViewerMode}
            aria-label="Redo"
            title="Redo (Ctrl+Shift+Z)"
          >
            <IconRedo />
          </button>
          <button
            type="button"
            className="btn btn-icon"
            onClick={() => {
              setZoom(1);
              setPan({x: 0, y: 0});
            }}
            aria-label="Fit field to view"
            title="Fit field to view"
          >
            <IconFit />
          </button>

          <button
            type="button"
            className="btn"
            disabled={stampDisabled}
            onClick={onRequestStampPose}
            title={stampTitle}
            aria-label={`Stamp at robot pose. ${stampTitle}`}
            data-testid="stamp-pose-button"
          >
            <IconStamp />
            <span>Stamp pose</span>
          </button>
        </div>
      </div>

      <div className="field-wrap" ref={wrapRef}>
        <canvas
          ref={canvasRef}
          className="field-canvas"
          aria-label={`True-scale ${alliance} alliance field canvas for path ${spec.name}`}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={handlePointerUp}
          onPointerLeave={() => {
            dragRef.current = null;
            setCursorField(null);
          }}
          onWheel={handleWheel}
          data-testid="field-canvas"
        />
        <div className="field-hud" aria-hidden="true">
          <span>
            {alliance === 'blue' ? 'Blue origin' : 'Red view (stored Blue)'}
          </span>
          <span>
            {cursorField
              ? `${cursorField.x_m.toFixed(2)} m, ${cursorField.y_m.toFixed(2)} m`
              : `${(evaluation?.total_length_m ?? 0).toFixed(2)} m path`}
          </span>
          <span>
            {evaluation?.solver_source === 'cpp' ? 'C++ solver' : 'Demo preview'}
          </span>
        </div>
      </div>
    </>
  );
};
