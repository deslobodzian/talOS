// Center focal point: High-DPI true-scale field <canvas> editor + direct tool
// bar. Delegates Canvas 2D rendering to `canvas_draw.ts` and hit-testing/snap
// to `canvas_hit.ts` so every module stays focused and leak-free.

import React, {useCallback, useEffect, useRef, useState} from 'react';
import {
  canvasToField,
  clamp,
  computeFieldProjection,
  nearestArcLengthForPoint,
} from '../field_math';
import {updateEventSorted} from '../path_helpers';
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
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from '../types';
import {
  applyGateBodyDrag,
  applyGateEndpointDrag,
  applyHeadingDrag,
  applyObstacleDrag,
  applyPlacementTool,
  applyTangentDrag,
  applyWaypointDrag,
  applyZoneHandleDrag,
  type CanvasViewState,
  clampPanToViewport,
  computeWheelZoomView,
  DRAG_DEADBAND_PX,
  type DragTarget,
} from './canvas_drag';
import {drawFieldScene, readCanvasPalette} from './canvas_draw';
import {hitTestFieldCanvas, snapBluePoint} from './canvas_hit';
import {FieldToolbar} from './FieldToolbar';
import {IconClose, IconStamp} from './Icons';

const CM_PER_M = 100;

export interface FieldCanvasProps {
  field: FieldDimensions;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  rollout?: RolloutSuccessResponse | null;
  rolloutLoading?: boolean;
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

export const FieldCanvas: React.FC<FieldCanvasProps> = ({
  field,
  spec,
  evaluation,
  rollout = null,
  rolloutLoading = false,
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
  const [view, setView] = useState<CanvasViewState>({
    zoom: 1,
    panX: 0,
    panY: 0,
  });
  const [dpr, setDpr] = useState(() =>
    typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1,
  );
  const [hintDismissed, setHintDismissed] = useState(false);
  const [cursorField, setCursorField] = useState<{
    x_m: number;
    y_m: number;
  } | null>(null);
  const [hoverCursor, setHoverCursor] = useState<
    'default' | 'grab' | 'pointer'
  >('default');
  const [isDragging, setIsDragging] = useState(false);

  const sizeRef = useRef(size);
  sizeRef.current = size;
  const fieldRef = useRef(field);
  fieldRef.current = field;
  const dragRef = useRef<DragTarget | null>(null);
  const rafRef = useRef<number>(0);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(entries => {
      const rect = entries[0]?.contentRect;
      if (!rect || rect.width <= 0 || rect.height <= 0) return;
      const w = Math.max(1, Math.floor(rect.width));
      const h = Math.max(1, Math.floor(rect.height));
      setSize(prev =>
        prev.width === w && prev.height === h ? prev : {width: w, height: h},
      );
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  // Re-render crisply when moving the window between Retina and 1x displays.
  useEffect(() => {
    if (
      typeof window === 'undefined' ||
      typeof window.matchMedia !== 'function'
    ) {
      return;
    }
    let mql: MediaQueryList | null = null;
    const onDprChange = () => {
      listen();
    };
    const listen = () => {
      const nextDpr = window.devicePixelRatio || 1;
      setDpr(prev => (prev === nextDpr ? prev : nextDpr));
      mql = window.matchMedia(`(resolution: ${nextDpr}dppx)`);
      if (typeof mql.addEventListener === 'function') {
        mql.addEventListener('change', onDprChange, {once: true});
      }
    };
    listen();
    return () => {
      if (mql && typeof mql.removeEventListener === 'function') {
        mql.removeEventListener('change', onDprChange);
      }
    };
  }, []);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const activeDpr =
      typeof window !== 'undefined' ? window.devicePixelRatio || dpr : dpr;
    const targetW = Math.round(size.width * activeDpr);
    const targetH = Math.round(size.height * activeDpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(activeDpr, activeDpr);
    const pal = readCanvasPalette();
    const proj = computeFieldProjection(
      size.width,
      size.height,
      field,
      view.zoom,
      view.panX,
      view.panY,
    );
    // Read live telemetry directly from telemetryClient so the robot reticle
    // renders at 60 Hz in lockstep with `telemetryClient.trail`.
    const liveTelemetry = telemetryClient.getState();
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
      rolloutLoading,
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
      fieldImageIsCustom: fieldBg.isCustom,
      fieldImageDimensionsM: fieldBg.presetDimensionsM,
      theme,
      showLiveTrail,
      telemetry: liveTelemetry,
      trail: telemetryClient.trail,
    });
    ctx.restore();
  }, [
    alliance,
    apriltags,
    dpr,
    evaluation,
    field,
    fieldBg.image,
    fieldBg.isCustom,
    fieldBg.marginM,
    fieldBg.presetDimensionsM,
    fieldKeepouts,
    flip,
    gridSnapM,
    isEvalStale,
    robotFootprint,
    rollout,
    rolloutLoading,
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
    telemetryClient,
    theme,
    view.panX,
    view.panY,
    view.zoom,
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
    return {
      px: e.clientX - rect.left,
      py: e.clientY - rect.top,
      width: rect.width > 0 ? rect.width : size.width,
      height: rect.height > 0 ? rect.height : size.height,
    };
  };

  const clearDrag = () => {
    dragRef.current = null;
    setIsDragging(false);
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const {px, py, width, height} = getLocalCoords(e);
    const proj = computeFieldProjection(
      width,
      height,
      field,
      view.zoom,
      view.panX,
      view.panY,
    );
    const displayPt = canvasToField(px, py, proj);
    const bluePt = snapBluePoint(displayPt, alliance, flip, field, gridSnapM);

    if (e.button === 1 || (e.button === 0 && e.shiftKey)) {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {
        kind: 'pan',
        startX: e.clientX,
        startY: e.clientY,
        origPanX: view.panX,
        origPanY: view.panY,
      };
      setIsDragging(true);
      return;
    }

    if (e.button !== 0) return;

    if (!isViewerMode && tool !== 'select') {
      const placed = applyPlacementTool({
        tool,
        spec,
        bluePt,
        displayPt,
        field,
        evaluation,
        defaultActionName,
      });
      if (placed) {
        onMutateSpec(() => placed.nextSpec);
        onSelect(placed.selection);
        onToolChange('select');
        return;
      }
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
      selection,
      isViewerMode,
    });

    const baseDrag = {
      startClientX: e.clientX,
      startClientY: e.clientY,
      activated: false,
      recorded: false,
    };

    if (hit.kind === 'tangent') {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {
        kind: 'tangent',
        index: hit.index,
        sign: hit.sign,
        ...baseDrag,
      };
      setIsDragging(true);
      return;
    }
    if (hit.kind === 'heading') {
      e.currentTarget.setPointerCapture(e.pointerId);
      dragRef.current = {kind: 'heading', index: hit.index, ...baseDrag};
      setIsDragging(true);
      return;
    }
    if (hit.kind === 'gate_entry' || hit.kind === 'gate_exit') {
      onSelect({kind: 'gate', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: hit.kind, index: hit.index, ...baseDrag};
        setIsDragging(true);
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
          ...baseDrag,
        };
        setIsDragging(true);
      }
      return;
    }
    if (hit.kind === 'zone_start' || hit.kind === 'zone_end') {
      onSelect({kind: 'zone', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: hit.kind, index: hit.index, ...baseDrag};
        setIsDragging(true);
      }
      return;
    }
    if (hit.kind === 'waypoint') {
      onSelect({kind: 'waypoint', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'waypoint', index: hit.index, ...baseDrag};
        setIsDragging(true);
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
          ...baseDrag,
        };
        setIsDragging(true);
      }
      return;
    }
    if (hit.kind === 'obstacle') {
      onSelect({kind: 'obstacle', index: hit.index});
      if (!isViewerMode) {
        e.currentTarget.setPointerCapture(e.pointerId);
        dragRef.current = {kind: 'obstacle', index: hit.index, ...baseDrag};
        setIsDragging(true);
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
    const {px, py, width, height} = getLocalCoords(e);
    const proj = computeFieldProjection(
      width,
      height,
      field,
      view.zoom,
      view.panX,
      view.panY,
    );
    const displayPt = canvasToField(px, py, proj);
    setCursorField(displayPt);

    const drag = dragRef.current;
    if (!drag) {
      if (tool === 'select') {
        const hit = hitTestFieldCanvas({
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
        });
        const nextCursor =
          hit.kind === 'none'
            ? 'default'
            : hit.kind === 'path' || isViewerMode
              ? 'pointer'
              : 'grab';
        setHoverCursor(prev => (prev === nextCursor ? prev : nextCursor));
      }
      return;
    }

    if (e.pointerType === 'mouse' && e.buttons === 0) {
      clearDrag();
      return;
    }

    if (drag.kind === 'pan') {
      const clamped = clampPanToViewport(
        drag.origPanX + (e.clientX - drag.startX),
        drag.origPanY + (e.clientY - drag.startY),
        width,
        height,
        field,
        view.zoom,
      );
      setView(prev =>
        prev.panX === clamped.x && prev.panY === clamped.y
          ? prev
          : {...prev, panX: clamped.x, panY: clamped.y},
      );
      return;
    }
    if (isViewerMode) return;

    // Require >= 4 px pointer movement before mutating so click-to-select
    // tremor never snaps off-grid waypoints onto the grid.
    if (!drag.activated) {
      if (
        Math.hypot(
          e.clientX - drag.startClientX,
          e.clientY - drag.startClientY,
        ) < DRAG_DEADBAND_PX
      ) {
        return;
      }
      drag.activated = true;
    }

    const commitDragMutation = (
      updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    ) => {
      const preview = updater(spec);
      if (preview === spec) return;
      const shouldRecord = !drag.recorded;
      if (shouldRecord) drag.recorded = true;
      onMutateSpec(updater, shouldRecord);
    };

    if (drag.kind === 'event') {
      const samples = evaluation?.samples ?? [];
      if (samples.length === 0) return;
      const nextS = Number(
        nearestArcLengthForPoint(samples, displayPt.x_m, displayPt.y_m).toFixed(
          2,
        ),
      );
      onScrubSChange(nextS);
      if (drag.events[drag.index]?.s_m === nextS) return;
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
      const shouldRecord = !drag.recorded;
      if (shouldRecord) drag.recorded = true;
      onMutateSpec(prev => ({...prev, events: nextEvs}), shouldRecord);
      return;
    }

    if (drag.kind === 'zone_start' || drag.kind === 'zone_end') {
      const zoneWhich = drag.kind;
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
      commitDragMutation(prev =>
        applyZoneHandleDrag(prev, drag.index, zoneWhich, nextS),
      );
      return;
    }

    const bluePt = snapBluePoint(displayPt, alliance, flip, field, gridSnapM);

    if (drag.kind === 'gate_entry' || drag.kind === 'gate_exit') {
      const gateWhich = drag.kind;
      commitDragMutation(prev =>
        applyGateEndpointDrag(prev, drag.index, gateWhich, bluePt),
      );
      return;
    }

    if (drag.kind === 'gate_body') {
      commitDragMutation(prev =>
        applyGateBodyDrag(prev, drag.index, drag, bluePt, field),
      );
      return;
    }

    if (drag.kind === 'waypoint') {
      commitDragMutation(prev => applyWaypointDrag(prev, drag.index, bluePt));
    } else if (drag.kind === 'tangent') {
      commitDragMutation(prev =>
        applyTangentDrag(
          prev,
          drag.index,
          drag.sign,
          displayPt,
          alliance,
          flip,
          angleSnap,
        ),
      );
    } else if (drag.kind === 'heading') {
      commitDragMutation(prev =>
        applyHeadingDrag(
          prev,
          drag.index,
          displayPt,
          alliance,
          flip,
          angleSnap,
        ),
      );
    } else if (drag.kind === 'obstacle') {
      commitDragMutation(prev => applyObstacleDrag(prev, drag.index, bluePt));
    }
  };

  // Attach non-passive wheel listener directly on the canvas so cursor-anchored
  // continuous zoom prevents page scroll without passive-listener warnings.
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const onWheel = (e: WheelEvent) => {
      if (e.deltaY === 0) return;
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const width = rect.width > 0 ? rect.width : sizeRef.current.width;
      const height = rect.height > 0 ? rect.height : sizeRef.current.height;
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      setView(prev =>
        computeWheelZoomView(
          prev,
          e.deltaY,
          e.deltaMode,
          px,
          py,
          width,
          height,
          fieldRef.current,
        ),
      );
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
    ? 'Starter path: pick Waypoint above to add points, drag grey tangent handles or the heading knob to shape curves, then press Play to preview.'
    : 'Tip: Drag waypoints, grey tangent handles, or the heading knob to reshape · Shift+drag to pan · Scroll to zoom · Press Space to play.';

  const canvasCursor = isDragging
    ? 'grabbing'
    : !isViewerMode && tool !== 'select'
      ? 'crosshair'
      : hoverCursor;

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
          setView({zoom: 1, panX: 0, panY: 0});
        }}
      />

      {fieldBg.loadError && (
        <div
          className="canvas-tip-bar"
          role="status"
          data-testid="field-bg-error"
        >
          <span
            className="canvas-tip-text field-hud-stale"
            title={fieldBg.loadError}
          >
            {fieldBg.loadError}
          </span>
        </div>
      )}

      {showGuidanceStrip && (
        <div
          className="canvas-tip-bar"
          data-testid="canvas-guidance-bar"
        >
          <span className="canvas-tip-text" title={guidanceCopy}>
            {guidanceCopy}
          </span>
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
          style={{cursor: canvasCursor}}
          aria-label={`True-scale ${alliance} alliance field canvas for path ${spec.name}`}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={clearDrag}
          onPointerCancel={clearDrag}
          onLostPointerCapture={clearDrag}
          onPointerLeave={() => {
            setCursorField(null);
            setHoverCursor('default');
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
              ? 'Blue path · origin at centre'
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
