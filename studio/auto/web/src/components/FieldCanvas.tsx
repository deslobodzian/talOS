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
import {FRC_FIELD_PRESETS} from '../frc_fields';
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
  GridSnapM,
  PlaybackSpeed,
  Pose2D,
  RobotFootprint,
  RoutineEvaluateSuccessResponse,
  Selection,
  SpatialEventMarker,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from '../types';
import {drawFieldScene, readCanvasPalette} from './canvas_draw';
import {
  findInsertAfterIndex,
  hitTestFieldCanvas,
  snapBluePoint,
} from './canvas_hit';
import {
  IconCursor,
  IconFit,
  IconFlag,
  IconInsert,
  IconObstacle,
  IconPause,
  IconPlay,
  IconRedo,
  IconReverse,
  IconStamp,
  IconTag,
  IconUndo,
  IconWaypoint,
} from './Icons';

export interface FieldCanvasProps {
  field: FieldDimensions;
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  routineStartPose?: Pose2D;
  robotFootprint: RobotFootprint;
  apriltags: readonly AprilTagMarker[];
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

const PLAYBACK_SPEEDS: readonly PlaybackSpeed[] = [0.25, 0.5, 1];
const GRID_SNAP_OPTIONS: readonly GridSnapM[] = [0, 0.1, 0.25, 0.5];

export const FieldCanvas: React.FC<FieldCanvasProps> = ({
  field,
  spec,
  evaluation,
  routineEval,
  routineStartPose,
  robotFootprint,
  apriltags,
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
  onReversePath,
  onUndo,
  onRedo,
  onMutateSpec,
  onRequestStampPose,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const customBgInputRef = useRef<HTMLInputElement | null>(null);
  const fieldBg = useFieldBackground(field);
  const [size, setSize] = useState({width: 760, height: 420});
  const [zoom, setZoom] = useState(1);
  const [pan, setPan] = useState({x: 0, y: 0});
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
    flip,
    gridSnapM,
    isEvalStale,
    pan.x,
    pan.y,
    robotFootprint,
    routineEval,
    routineStartPose,
    scrubS,
    selection,
    showAprilTags,
    showLiveTrail,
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

    const bluePt = snapBluePoint(displayPt, alliance, flip, field, gridSnapM);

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
      <div
        className="stage-toolbar"
        role="toolbar"
        aria-label="Field editor tools"
        data-viewer-mode={isViewerMode || undefined}
      >
        {!isViewerMode && (
          <div className="toolbar-group toolbar-edit-only">
            <button
              type="button"
              className={`btn ${tool === 'select' ? 'btn-active' : ''}`}
              aria-pressed={tool === 'select'}
              aria-label="Select"
              onClick={() => onToolChange('select')}
              title="Select and drag waypoints, event markers, or obstacles"
            >
              <IconCursor />
              <span className="toolbar-btn-label">Select</span>
            </button>
            <button
              type="button"
              className={`btn ${tool === 'add_waypoint' ? 'btn-active' : ''}`}
              aria-pressed={tool === 'add_waypoint'}
              aria-label="Waypoint"
              onClick={() => onToolChange('add_waypoint')}
              title="Click on field to append a waypoint"
            >
              <IconWaypoint />
              <span className="toolbar-btn-label">Waypoint</span>
            </button>
            <button
              type="button"
              className={`btn ${tool === 'insert_waypoint' ? 'btn-active' : ''}`}
              aria-pressed={tool === 'insert_waypoint'}
              aria-label="Insert"
              onClick={() => onToolChange('insert_waypoint')}
              title="Click on a path segment to insert a waypoint mid-path"
              data-testid="insert-waypoint-tool"
            >
              <IconInsert />
              <span className="toolbar-btn-label">Insert</span>
            </button>
            <button
              type="button"
              className={`btn ${tool === 'add_obstacle' ? 'btn-active' : ''}`}
              aria-pressed={tool === 'add_obstacle'}
              aria-label="Obstacle"
              onClick={() => onToolChange('add_obstacle')}
              title="Click on field to place an obstacle"
            >
              <IconObstacle />
              <span className="toolbar-btn-label">Obstacle</span>
            </button>
            <button
              type="button"
              className={`btn ${tool === 'add_event' ? 'btn-active' : ''}`}
              aria-pressed={tool === 'add_event'}
              aria-label="Event"
              onClick={() => onToolChange('add_event')}
              title="Click near path to add a draggable action marker"
            >
              <IconFlag />
              <span className="toolbar-btn-label">Event</span>
            </button>
            <button
              type="button"
              className="btn"
              aria-label="Reverse"
              onClick={onReversePath}
              title="Reverse waypoint order, tangents, zones, and event positions"
              data-testid="reverse-path-button"
            >
              <IconReverse />
              <span className="toolbar-btn-label">Reverse</span>
            </button>
          </div>
        )}

        <div className="toolbar-group">
          {!isViewerMode && (
            <>
              <label className="sr-only" htmlFor="grid-snap-select">
                Grid snap spacing
              </label>
              <select
                id="grid-snap-select"
                className="select toolbar-select toolbar-edit-only mono"
                value={gridSnapM}
                onChange={e =>
                  onGridSnapChange(Number(e.target.value) as GridSnapM)
                }
                title="Grid snap increment (meters)"
                data-testid="grid-snap-select"
              >
                {GRID_SNAP_OPTIONS.map(opt => (
                  <option key={opt} value={opt}>
                    {opt === 0 ? 'Snap: Off' : `Snap: ${opt.toFixed(2)} m`}
                  </option>
                ))}
              </select>

              <button
                type="button"
                className={`btn toolbar-edit-only ${angleSnap ? 'btn-active' : ''}`}
                aria-pressed={angleSnap}
                aria-label="15 degree angle snap"
                onClick={onToggleAngleSnap}
                title="Snap heading & tangent drags to 15° increments"
                data-testid="angle-snap-toggle"
              >
                <span className="mono">15°</span>
              </button>
            </>
          )}

          <label className="sr-only" htmlFor="frc-year-select">
            FRC field image year
          </label>
          <select
            id="frc-year-select"
            className="select toolbar-select mono"
            value={fieldBg.selectValue}
            onChange={e => {
              const val = e.target.value;
              if (val === 'upload') {
                customBgInputRef.current?.click();
                return;
              }
              fieldBg.selectFrcOption(val);
            }}
            title="Select FRC season year field background image"
            data-testid="frc-year-select"
          >
            {FRC_FIELD_PRESETS.map(p => (
              <option key={p.year} value={String(p.year)}>
                {p.label}
              </option>
            ))}
            <option value="none">Grid only</option>
            {fieldBg.customLabel && (
              <option value="custom">Custom: {fieldBg.customLabel}</option>
            )}
            <option value="upload">Custom image…</option>
          </select>
          <input
            ref={customBgInputRef}
            type="file"
            accept="image/png,image/jpeg,image/webp,image/svg+xml"
            style={{display: 'none'}}
            onChange={e => {
              const file = e.target.files?.[0];
              if (file) fieldBg.setCustomFile(file);
              e.target.value = '';
            }}
            data-testid="custom-field-image-input"
          />

          {apriltags.length > 0 && (
            <button
              type="button"
              className={`btn ${showAprilTags ? 'btn-active' : ''}`}
              aria-pressed={showAprilTags}
              aria-label="Toggle AprilTag overlay"
              onClick={onToggleAprilTags}
              title={`Toggle AprilTag field overlay (${apriltags.length} tags)`}
              data-testid="apriltag-toggle"
            >
              <IconTag />
              <span className="toolbar-btn-label">Tags</span>
            </button>
          )}

          <button
            type="button"
            className="btn"
            onClick={onTogglePlay}
            aria-label={isPlaying ? 'Pause ghost preview' : 'Play ghost preview'}
            data-testid="play-toggle"
          >
            {isPlaying ? <IconPause /> : <IconPlay />}
            <span className="toolbar-play-label">
              {isPlaying ? 'Pause' : 'Play'}
            </span>
          </button>

          <label className="sr-only" htmlFor="playback-speed-select">
            Playback speed
          </label>
          <select
            id="playback-speed-select"
            className="select toolbar-select mono"
            value={playbackSpeed}
            onChange={e =>
              onPlaybackSpeedChange(Number(e.target.value) as PlaybackSpeed)
            }
            title="Ghost playback speed"
            data-testid="playback-speed-select"
          >
            {PLAYBACK_SPEEDS.map(sp => (
              <option key={sp} value={sp}>
                {sp}x
              </option>
            ))}
          </select>

          {!isViewerMode && (
            <>
              <button
                type="button"
                className="btn btn-icon toolbar-edit-only"
                onClick={onUndo}
                disabled={!canUndo}
                aria-label="Undo"
                title="Undo (Ctrl+Z)"
              >
                <IconUndo />
              </button>
              <button
                type="button"
                className="btn btn-icon toolbar-edit-only"
                onClick={onRedo}
                disabled={!canRedo}
                aria-label="Redo"
                title="Redo (Ctrl+Shift+Z)"
              >
                <IconRedo />
              </button>
            </>
          )}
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

          {!isViewerMode && (
            <button
              type="button"
              className="btn toolbar-edit-only"
              disabled={stampDisabled}
              onClick={onRequestStampPose}
              title={stampTitle}
              aria-label={`Stamp at robot pose. ${stampTitle}`}
              data-testid="stamp-pose-button"
            >
              <IconStamp />
              <span className="toolbar-btn-label">Stamp pose</span>
            </button>
          )}
        </div>
      </div>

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
          onWheel={handleWheel}
          data-testid="field-canvas"
        />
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
                : 'Demo preview'}
          </span>
        </div>
      </div>
    </>
  );
};
