// Center focal point: High-DPI true-scale field <canvas> editor + direct tool
// bar. Delegates Canvas 2D rendering to `canvas_draw.ts` and hit-testing/snap
// to `canvas_hit.ts` so every module stays focused and leak-free.

import React, {useCallback, useEffect, useRef, useState} from 'react';
import {
  canvasToField,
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
  updateEventSorted,
} from '../path_helpers';
import {useFieldBackground} from '../useFieldBackground';
import {
  evaluateStampEligibility,
  type PitTelemetryClient,
} from '../telemetry_client';
import type {
  Alliance,
  AllianceFlip,
  AprilTagMarker,
  EvaluateSuccessResponse,
  FieldDimensions,
  FieldKeepout,
  GridSnapM,
  PlaybackSpeed,
  Pose2D,
  RobotFootprint,
  RolloutSuccessResponse,
  RoutineEvaluateSuccessResponse,
  Selection,
  SpatialEventMarker,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from '../types';
import {
  applyGateBodyDrag,
  applyGateEndpointDrag,
  applyZoneHandleDrag,
  buildPlacedGate,
  buildPlacedZone,
} from './canvas_drag';
import {drawFieldScene, readCanvasPalette} from './canvas_draw';
import {
  findInsertAfterIndex,
  hitTestFieldCanvas,
  snapBluePoint,
} from './canvas_hit';
import {FieldToolbar} from './FieldToolbar';
import {IconClose, IconStamp} from './Icons';

const CM_PER_M = 100;

export interface FieldCanvasProps {
  field: FieldDimensions;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  rollout?: RolloutSuccessResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  routineStartPose?: Pose2D;
  robotFootprint: RobotFootprint;
  apriltags: readonly AprilTagMarker[];
  fieldKeepouts?: readonly FieldKeepout[];
  alliance: Alliance;
  flip: AllianceFlip;
  theme: ThemeMode;
  tool: ToolMode;
  selection: Selection;
  scrubS: number;
  isPlaying: boolean;
  playbackSpeed: PlaybackSpeed;
  gridSnapM: GridSnapM;
  angleSnap: boolean;
  showAprilTags: boolean;
  showRollout?: boolean;
  showSweptEnvelope?: boolean;
  showKeepouts?: boolean;
  canUndo: boolean;
  canRedo: boolean;
  isViewerMode: boolean;
  isEvalStale?: boolean;
  showLiveTrail: boolean;
  telemetry: TelemetryConnectionState;
  telemetryClient: PitTelemetryClient;
  defaultActionName: string;
  onToolChange: (tool: ToolMode) => void;
  onSelect: (sel: Selection) => void;
  onScrubSChange: (s_m: number) => void;
  onTogglePlay: () => void;
  onPlaybackSpeedChange: (speed: PlaybackSpeed) => void;
  onGridSnapChange: (snapM: GridSnapM) => void;
  onToggleAngleSnap: () => void;
  onToggleAprilTags: () => void;
  onToggleRollout?: () => void;
  onToggleSweptEnvelope?: () => void;
  onToggleKeepouts?: () => void;
  onReversePath: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onRequestStampPose: () => void;
}

type DragTarget =
  | {kind: 'waypoint'; index: number; recorded: boolean}
  | {kind: 'tangent'; index: number; sign: 1 | -1; recorded: boolean}
  | {kind: 'heading'; index: number; recorded: boolean}
  | {kind: 'gate_entry'; index: number; recorded: boolean}
  | {kind: 'gate_exit'; index: number; recorded: boolean}
  | {
      kind: 'gate_body';
      index: number;
      startBlueX: number;
      startBlueY: number;
      origEntryX: number;
      origEntryY: number;
      origExitX: number;
      origExitY: number;
      recorded: boolean;
    }
  | {kind: 'zone_start'; index: number; recorded: boolean}
  | {kind: 'zone_end'; index: number; recorded: boolean}
  | {kind: 'obstacle'; index: number; recorded: boolean}
  | {
      kind: 'event';
      index: number;
      events: SpatialEventMarker[];
      recorded: boolean;
    }
  | {
      kind: 'pan';
      startX: number;
      startY: number;
      origPanX: number;
      origPanY: number;
    };

export const FieldCanvas: React.FC<FieldCanvasProps> = ({
  field,
  spec,
  evaluation,
  rollout = null,
  routineEval,
  routineStartPose,
  robotFootprint,
  apriltags,
  fieldKeepouts = [],
  alliance,
  flip,
  theme,
  tool,
  selection,
  scrubS,
  isPlaying,
  playbackSpeed,
  gridSnapM,
  angleSnap,
  showAprilTags,
  showRollout = true,
  showSweptEnvelope = true,
  showKeepouts = true,
  canUndo,
  canRedo,
  isViewerMode,
  isEvalStale = false,
  showLiveTrail,
  telemetry,
  telemetryClient,
  defaultActionName,
  onToolChange,
  onSelect,
  onScrubSChange,
  onTogglePlay,
  onPlaybackSpeedChange,
  onGridSnapChange,
  onToggleAngleSnap,
  onToggleAprilTags,
  onToggleRollout,
  onToggleSweptEnvelope,
  onToggleKeepouts,
  onReversePath,
  onUndo,
  onRedo,
  onMutateSpec,
  onRequestStampPose,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const fieldBg = useFieldBackground(field);
  const [size, setSize] = useState({width: 760, height: 420});
  const [zoom, setZoom] = useState(1);
  const [pan, setPan] = useState({x: 0, y: 0});
  const [hintDismissed, setHintDismissed] = useState(false);
  const [cursorField, setCursorField] = useState<{
    x_m: number;
    y_m: number;
  } | null>(null);

  const dragRef = useRef<DragTarget | null>(null);
  const rafRef = useRef<number>(0);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(entries => {
      const rect = entries[0]?.contentRect;
      if (!rect) return;
      const w = Math.max(200, Math.floor(rect.width));
      const h = Math.max(200, Math.floor(rect.height));
      setSize(prev =>
        prev.width === w && prev.height === h ? prev : {width: w, height: h},
      );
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
    const proj = computeFieldProjection(
      size.width,
      size.height,
      field,
      zoom,
      pan.x,
      pan.y,
    );
    drawFieldScene({
      ctx,
      width: size.width,
      height: size.height,
      proj,
      pal,
      field,
      spec,
      evaluation,
      rollout,
      routineEval,
      routineStartPose,
      robotFootprint,
      apriltags,
      fieldKeepouts,
      showAprilTags,
      showRollout,
      showSweptEnvelope,
      showKeepouts,
      gridSnapM,
      alliance,
      flip,
      selection,
      scrubS,
      isEvalStale,
      fieldImage: fieldBg.image,
      fieldImageMarginM: fieldBg.marginM,
      theme,
      showLiveTrail,
      telemetry,
      trail: telemetryClient.trail,
    });
    ctx.restore();
  }, [
    alliance,
    apriltags,
    evaluation,
    field,
    fieldBg.image,
    fieldBg.marginM,
    fieldKeepouts,
    flip,
    gridSnapM,
    isEvalStale,
    pan.x,
    pan.y,
    robotFootprint,
    rollout,
    routineEval,
    routineStartPose,
    scrubS,
    selection,
    showAprilTags,
    showKeepouts,
    showLiveTrail,
    showRollout,
    showSweptEnvelope,
    size.height,
    size.width,
    spec,
    telemetry,
    telemetryClient.trail,
    theme,
    zoom,
  ]);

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
    const proj = computeFieldProjection(
      size.width,
      size.height,
      field,
      zoom,
      pan.x,
      pan.y,
    );
    const displayPt = canvasToField(px, py, proj);
    const bluePt = snapBluePoint(displayPt, alliance, flip, field, gridSnapM);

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

    if (!isViewerMode && tool === 'add_waypoint') {
      const nextIdx = spec.waypoints.length;
      onMutateSpec(prev => ({
        ...prev,
        waypoints: [
          ...prev.waypoints,
          {x_m: bluePt.x_m, y_m: bluePt.y_m, heading_rad: 0},
        ],
      }));
      onSelect({kind: 'waypoint', index: nextIdx});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'insert_waypoint') {
      const afterIdx = findInsertAfterIndex(spec.waypoints, bluePt);
      const {nextSpec, insertedIndex} = insertWaypointAfter(
        spec,
        afterIdx,
        bluePt,
      );
      onMutateSpec(() => nextSpec);
      onSelect({kind: 'waypoint', index: insertedIndex});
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
            x_m: bluePt.x_m,
            y_m: bluePt.y_m,
            radius_m: 0.4,
          },
        ],
      }));
      onSelect({kind: 'obstacle', index: nextIdx});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'add_gate') {
      const {gate, index} = buildPlacedGate(spec, bluePt, field);
      onMutateSpec(prev => ({
        ...prev,
        gates: [...(prev.gates ?? []), gate],
      }));
      onSelect({kind: 'gate', index});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'add_zone') {
      const {nextSpec, index} = buildPlacedZone(spec, displayPt, evaluation);
      onMutateSpec(() => nextSpec);
      onSelect({kind: 'zone', index});
      onToolChange('select');
      return;
    }

    if (!isViewerMode && tool === 'add_event') {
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
      const {index: sortedIdx} = insertEventSorted(spec.events, newEvent);
      onMutateSpec(prev => ({
        ...prev,
        events: insertEventSorted(prev.events, newEvent).events,
      }));
      onSelect({kind: 'event', index: sortedIdx});
      onToolChange('select');
      return;
    }

    const hit = hitTestFieldCanvas({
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
    });

    if (hit.kind === 'tangent') {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {
        kind: 'tangent',
        index: hit.index,
        sign: hit.sign,
        recorded: false,
      };
      return;
    }
    if (hit.kind === 'heading') {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {kind: 'heading', index: hit.index, recorded: false};
      return;
    }
    if (hit.kind === 'gate_entry' || hit.kind === 'gate_exit') {
      onSelect({kind: 'gate', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: hit.kind, index: hit.index, recorded: false};
      }
      return;
    }
    if (hit.kind === 'gate_body') {
      onSelect({kind: 'gate', index: hit.index});
      const gate = (spec.gates ?? [])[hit.index];
      if (!isViewerMode && gate) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {
          kind: 'gate_body',
          index: hit.index,
          startBlueX: bluePt.x_m,
          startBlueY: bluePt.y_m,
          origEntryX: gate.entry_x_m,
          origEntryY: gate.entry_y_m,
          origExitX: gate.exit_x_m,
          origExitY: gate.exit_y_m,
          recorded: false,
        };
      }
      return;
    }
    if (hit.kind === 'zone_start' || hit.kind === 'zone_end') {
      onSelect({kind: 'zone', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: hit.kind, index: hit.index, recorded: false};
      }
      return;
    }
    if (hit.kind === 'waypoint') {
      onSelect({kind: 'waypoint', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'waypoint', index: hit.index, recorded: false};
      }
      return;
    }
    if (hit.kind === 'event') {
      onSelect({kind: 'event', index: hit.index});
      onScrubSChange(hit.s_m);
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {
          kind: 'event',
          index: hit.index,
          events: spec.events.slice(),
          recorded: false,
        };
      }
      return;
    }
    if (hit.kind === 'obstacle') {
      onSelect({kind: 'obstacle', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'obstacle', index: hit.index, recorded: false};
      }
      return;
    }
    if (hit.kind === 'path') {
      onScrubSChange(hit.s_m);
      return;
    }
    onSelect(null);
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const {px, py} = getLocalCoords(e);
    const proj = computeFieldProjection(
      size.width,
      size.height,
      field,
      zoom,
      pan.x,
      pan.y,
    );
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

    const shouldRecord = !drag.recorded;
    if (shouldRecord) drag.recorded = true;

    if (drag.kind === 'event') {
      const samples = evaluation?.samples ?? [];
      if (samples.length === 0) return;
      const nextS = Number(
        nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m).toFixed(2),
      );
      onScrubSChange(nextS);
      const {events: nextEvs, index: nextIdx} = updateEventSorted(
        drag.events,
        drag.index,
        {s_m: nextS},
      );
      drag.events = nextEvs;
      if (nextIdx !== drag.index) {
        drag.index = nextIdx;
        onSelect({kind: 'event', index: nextIdx});
      }
      onMutateSpec(prev => ({...prev, events: nextEvs}), shouldRecord);
      return;
    }

    if (drag.kind === 'zone_start' || drag.kind === 'zone_end') {
      const samples = evaluation?.samples ?? [];
      if (samples.length === 0) return;
      const totalLen = Math.max(0, evaluation?.total_length_m ?? 0);
      const nextS = Number(
        clamp(
          nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m),
          0,
          totalLen,
        ).toFixed(2),
      );
      onScrubSChange(nextS);
      onMutateSpec(
        prev => applyZoneHandleDrag(prev, drag.index, drag.kind, nextS),
        shouldRecord,
      );
      return;
    }

    const bluePt = snapBluePoint(displayPt, alliance, flip, field, gridSnapM);

    if (drag.kind === 'gate_entry' || drag.kind === 'gate_exit') {
      onMutateSpec(
        prev => applyGateEndpointDrag(prev, drag.index, drag.kind, bluePt),
        shouldRecord,
      );
      return;
    }

    if (drag.kind === 'gate_body') {
      onMutateSpec(
        prev => applyGateBodyDrag(prev, drag.index, drag, bluePt, field),
        shouldRecord,
      );
      return;
    }

    if (drag.kind === 'waypoint') {
      onMutateSpec(prev => {
        const nextWps = prev.waypoints.slice();
        const cur = nextWps[drag.index];
        if (!cur) return prev;
        nextWps[drag.index] = {...cur, x_m: bluePt.x_m, y_m: bluePt.y_m};
        return {...prev, waypoints: nextWps};
      }, shouldRecord);
    } else if (drag.kind === 'tangent') {
      const wp = spec.waypoints[drag.index];
      if (!wp) return;
      const wpDisplay = transformPointForAlliance(
        wp.x_m,
        wp.y_m,
        alliance,
        field,
        flip,
      );
      const dx = (displayPt.x_m - wpDisplay.x_m) * drag.sign;
      const dy = (displayPt.y_m - wpDisplay.y_m) * drag.sign;
      const dist = Math.hypot(dx, dy);
      const displayAngle = snapAngleRad(Math.atan2(dy, dx), angleSnap);
      const blueAngle = transformAngleForAlliance(displayAngle, alliance, flip);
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
      const wpDisplay = transformPointForAlliance(
        wp.x_m,
        wp.y_m,
        alliance,
        field,
        flip,
      );
      const displayAngle = snapAngleRad(
        Math.atan2(displayPt.y_m - wpDisplay.y_m, displayPt.x_m - wpDisplay.x_m),
        angleSnap,
      );
      const blueAngle = transformAngleForAlliance(displayAngle, alliance, flip);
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
        nextObs[drag.index] = {...cur, x_m: bluePt.x_m, y_m: bluePt.y_m};
        return {...prev, obstacles: nextObs};
      }, shouldRecord);
    }
  };

  // Attach non-passive wheel listener directly on the canvas so zoom prevents
  // page scroll without triggering browser passive-event-listener warnings.
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      setZoom(z => clamp(Number((z * factor).toFixed(3)), 0.7, 4.5));
    };
    canvas.addEventListener('wheel', onWheel, {passive: false});
    return () => canvas.removeEventListener('wheel', onWheel);
  }, []);

  const stampEligibility = evaluateStampEligibility(telemetry, Date.now());
  const stampDisabled = isViewerMode || !stampEligibility.allowed;
  const stampTitle = isViewerMode
    ? 'Geometry editing is disabled below 768px.'
    : stampEligibility.reason;

  const isStarterPath = spec.waypoints.length <= 2;
  const showGuidanceStrip = !isViewerMode && !hintDismissed;
  const guidanceCopy = isStarterPath
    ? 'Starter path: pick Waypoint above to add points, drag orange/blue handles to shape curves, then press Play to preview.'
    : 'Tip: Drag waypoints or tangent handles to reshape · Shift+drag to pan · Scroll to zoom · Press Space to play.';

  return (
    <>
      <FieldToolbar
        tool={tool}
        isPlaying={isPlaying}
        playbackSpeed={playbackSpeed}
        scrubS={scrubS}
        totalLengthM={evaluation?.total_length_m ?? 0}
        gridSnapM={gridSnapM}
        angleSnap={angleSnap}
        showAprilTags={showAprilTags}
        showRollout={showRollout}
        showSweptEnvelope={showSweptEnvelope}
        showKeepouts={showKeepouts}
        hasKeepouts={fieldKeepouts.length > 0}
        apriltags={apriltags}
        fieldBgSelectValue={fieldBg.selectValue}
        fieldBgCustomLabel={fieldBg.customLabel}
        canUndo={canUndo}
        canRedo={canRedo}
        isViewerMode={isViewerMode}
        onToolChange={onToolChange}
        onScrubSChange={onScrubSChange}
        onTogglePlay={onTogglePlay}
        onPlaybackSpeedChange={onPlaybackSpeedChange}
        onGridSnapChange={onGridSnapChange}
        onToggleAngleSnap={onToggleAngleSnap}
        onToggleAprilTags={onToggleAprilTags}
        onToggleRollout={onToggleRollout}
        onToggleSweptEnvelope={onToggleSweptEnvelope}
        onToggleKeepouts={onToggleKeepouts}
        onSelectFrcOption={fieldBg.selectFrcOption}
        onCustomFieldFile={fieldBg.setCustomFile}
        onReversePath={onReversePath}
        onUndo={onUndo}
        onRedo={onRedo}
        onFitView={() => {
          setZoom(1);
          setPan({x: 0, y: 0});
        }}
      />

      {showGuidanceStrip && (
        <div
          className="canvas-tip-bar"
          data-testid="canvas-guidance-bar"
        >
          <span className="canvas-tip-text">{guidanceCopy}</span>
          <button
            type="button"
            className="canvas-tip-close"
            onClick={() => setHintDismissed(true)}
            aria-label="Dismiss tip"
            title="Dismiss tip"
          >
            <IconClose size={13} />
          </button>
        </div>
      )}

      <div className="field-wrap" ref={wrapRef}>
        <canvas
          ref={canvasRef}
          className="field-canvas"
          aria-label={`True-scale ${alliance} alliance field canvas for path ${spec.name}`}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={() => {
            dragRef.current = null;
          }}
          onPointerLeave={() => {
            dragRef.current = null;
            setCursorField(null);
          }}
          data-testid="field-canvas"
        />
        {!isViewerMode && (
          <div className="field-overlay-controls">
            <button
              type="button"
              className="btn btn-icon toolbar-edit-only"
              disabled={stampDisabled}
              onClick={onRequestStampPose}
              title={stampTitle}
              aria-label={`Stamp at robot pose. ${stampTitle}`}
              data-testid="stamp-pose-button"
            >
              <IconStamp />
            </button>
          </div>
        )}
        {(rollout || evaluation?.wall_clearance) && (
          <div className="field-legend mono" data-testid="field-rollout-legend">
            {evaluation && (
              <span className="field-legend-item">
                <span className="legend-line legend-line-dashed" aria-hidden="true" />
                <span>Planned {evaluation.duration_s.toFixed(2)}s</span>
              </span>
            )}
            {rollout && showRollout && (
              <span className="field-legend-item">
                <span className="legend-line legend-line-solid" aria-hidden="true" />
                <span>
                  Predicted {rollout.duration_s.toFixed(2)}s
                  {!rollout.finished
                    ? ' · Incomplete'
                    : rollout.any_fallback
                      ? ' · Fallback'
                      : ''}
                </span>
              </span>
            )}
            {(() => {
              const wc =
                (showRollout ? rollout?.wall_clearance : undefined) ??
                evaluation?.wall_clearance;
              if (!wc) return null;
              const tone = wc.collided
                ? 'error'
                : wc.below_margin
                  ? 'warn'
                  : 'ok';
              return (
                <span
                  className="field-legend-item field-legend-clearance"
                  data-tone={tone}
                  data-testid="field-legend-clearance"
                >
                  <span>
                    {wc.collided ? 'Hits by' : 'Tightest'}{' '}
                    {Math.abs(wc.min_clearance_m * CM_PER_M).toFixed(1)} cm
                  </span>
                </span>
              );
            })()}
          </div>
        )}
        <div className="field-hud" aria-hidden="true">
          <span>
            {alliance === 'blue'
              ? 'Blue origin'
              : `Red ${flip === 'mirror' ? 'mirror' : 'rotate 180°'} (stored Blue)`}
          </span>
          <span>
            {cursorField
              ? `${cursorField.x_m.toFixed(2)} m, ${cursorField.y_m.toFixed(2)} m`
              : `${(evaluation?.total_length_m ?? 0).toFixed(2)} m · ${robotFootprint.length_m.toFixed(2)}×${robotFootprint.width_m.toFixed(2)} m`}
          </span>
          <span
            className={isEvalStale ? 'field-hud-stale' : undefined}
            data-testid="field-hud-solver"
          >
            {isEvalStale
              ? 'Stale (backend offline)'
              : evaluation?.solver_source === 'cpp'
                ? 'C++ solver'
                : 'Awaiting solver'}
          </span>
        </div>
      </div>
    </>
  );
};
