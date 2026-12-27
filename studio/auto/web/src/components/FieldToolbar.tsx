// Uncluttered field editor toolbar organized into clear `role="group"`
// clusters: core drawing tools, playback + timeline scrubber, history/fit,
// and a native `<details>` popover tucking secondary Field & Snap settings.

import React, {useEffect, useRef} from 'react';
import {FRC_FIELD_PRESETS} from '@shared/frc_fields';
import type {
  AprilTagMarker,
  GridSnapM,
  PlaybackSpeed,
  ToolMode,
} from '../types';
import {
  hasOpenNativeDialog,
  primaryModLabel,
} from '../useAutoKeyboardShortcuts';
import {
  IconCursor,
  IconFit,
  IconFlag,
  IconGate,
  IconInsert,
  IconObstacle,
  IconPause,
  IconPlay,
  IconRedo,
  IconReverse,
  IconSliders,
  IconTag,
  IconUndo,
  IconWaypoint,
  IconZone,
} from './Icons';

export interface FieldToolbarProps {
  tool: ToolMode;
  isPlaying: boolean;
  playbackSpeed: PlaybackSpeed;
  scrubS: number;
  totalLengthM: number;
  gridSnapM: GridSnapM;
  angleSnap: boolean;
  showAprilTags: boolean;
  showRollout?: boolean;
  showSweptEnvelope?: boolean;
  showKeepouts?: boolean;
  hasKeepouts?: boolean;
  apriltags: readonly AprilTagMarker[];
  fieldBgSelectValue: string;
  fieldBgCustomLabel: string | null;
  canUndo: boolean;
  canRedo: boolean;
  isViewerMode: boolean;
  onToolChange: (tool: ToolMode) => void;
  onScrubSChange: (sM: number) => void;
  onTogglePlay: () => void;
  onPlaybackSpeedChange: (speed: PlaybackSpeed) => void;
  onGridSnapChange: (snapM: GridSnapM) => void;
  onToggleAngleSnap: () => void;
  onToggleAprilTags: () => void;
  onToggleRollout?: () => void;
  onToggleSweptEnvelope?: () => void;
  onToggleKeepouts?: () => void;
  onSelectFrcOption: (val: string) => void;
  onCustomFieldFile: (file: File) => void;
  onReversePath: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onFitView: () => void;
}

const PLAYBACK_SPEEDS: readonly PlaybackSpeed[] = [0.25, 0.5, 1];
const GRID_SNAP_OPTIONS: readonly GridSnapM[] = [0, 0.1, 0.25, 0.5];

const TOOL_BUTTONS: ReadonlyArray<{
  id: ToolMode;
  label: string;
  title: string;
  icon: React.FC<{size?: number}>;
  testId?: string;
}> = [
  {
    id: 'select',
    label: 'Select',
    title: 'Select and drag waypoints, event markers, or obstacles (1)',
    icon: IconCursor,
  },
  {
    id: 'add_waypoint',
    label: 'Waypoint',
    title: 'Click on field to append a waypoint (2)',
    icon: IconWaypoint,
  },
  {
    id: 'insert_waypoint',
    label: 'Insert',
    title: 'Click on a path segment to insert a waypoint mid-path (3)',
    icon: IconInsert,
    testId: 'insert-waypoint-tool',
  },
  {
    id: 'add_obstacle',
    label: 'Obstacle',
    title: 'Click on field to place an obstacle (4)',
    icon: IconObstacle,
  },
  {
    id: 'add_gate',
    label: 'Gate',
    title: 'Click or drag on field to place a corridor/heading gate (5)',
    icon: IconGate,
    testId: 'add-gate-tool',
  },
  {
    id: 'add_zone',
    label: 'Zone',
    title: 'Click near path to place a draggable speed/corridor zone (6)',
    icon: IconZone,
    testId: 'add-zone-tool',
  },
  {
    id: 'add_event',
    label: 'Event',
    title: 'Click near path to add a draggable action marker (7)',
    icon: IconFlag,
  },
];

export const FieldToolbar: React.FC<FieldToolbarProps> = ({
  tool,
  isPlaying,
  playbackSpeed,
  scrubS,
  totalLengthM,
  gridSnapM,
  angleSnap,
  showAprilTags,
  showRollout = true,
  showSweptEnvelope = true,
  showKeepouts = true,
  hasKeepouts = false,
  apriltags,
  fieldBgSelectValue,
  fieldBgCustomLabel,
  canUndo,
  canRedo,
  isViewerMode,
  onToolChange,
  onScrubSChange,
  onTogglePlay,
  onPlaybackSpeedChange,
  onGridSnapChange,
  onToggleAngleSnap,
  onToggleAprilTags,
  onToggleRollout,
  onToggleSweptEnvelope,
  onToggleKeepouts,
  onSelectFrcOption,
  onCustomFieldFile,
  onReversePath,
  onUndo,
  onRedo,
  onFitView,
}) => {
  const customBgInputRef = useRef<HTMLInputElement | null>(null);
  const popoverRef = useRef<HTMLDetailsElement | null>(null);

  useEffect(() => {
    const closeOnOutsideClick = (e: MouseEvent) => {
      const el = popoverRef.current;
      if (!el || !el.open) return;
      if (e.target instanceof Node && !el.contains(e.target)) {
        el.open = false;
      }
    };
    const closeOnEscape = (e: KeyboardEvent) => {
      const el = popoverRef.current;
      if (el && el.open && e.key === 'Escape' && !hasOpenNativeDialog()) {
        e.preventDefault();
        e.stopPropagation();
        el.open = false;
        el.querySelector('summary')?.focus();
      }
    };
    document.addEventListener('pointerdown', closeOnOutsideClick);
    document.addEventListener('keydown', closeOnEscape, true);
    return () => {
      document.removeEventListener('pointerdown', closeOnOutsideClick);
      document.removeEventListener('keydown', closeOnEscape, true);
    };
  }, []);

  const modKey = primaryModLabel();
  const hasActiveFieldSettings = gridSnapM > 0 || angleSnap;
  const safeMaxLen =
    Number.isFinite(totalLengthM) && totalLengthM > 0 ? totalLengthM : 0;
  const safeScrubS = Number.isFinite(scrubS)
    ? Math.max(0, Math.min(safeMaxLen, scrubS))
    : 0;

  return (
    <div
      className="stage-toolbar"
      role="toolbar"
      aria-label="Field editor tools"
      data-viewer-mode={isViewerMode || undefined}
    >
      {!isViewerMode && (
        <div
          className="toolbar-group toolbar-edit-only"
          role="group"
          aria-label="Drawing tools"
        >
          {TOOL_BUTTONS.map(({id, label, title, icon: Icon, testId}) => (
            <button
              key={id}
              type="button"
              className={`btn btn-compact ${tool === id ? 'btn-active' : ''}`}
              aria-pressed={tool === id}
              aria-label={label}
              onClick={() => onToolChange(id)}
              title={title}
              data-testid={testId}
            >
              <Icon size={15} />
              <span className="toolbar-btn-label">{label}</span>
            </button>
          ))}
        </div>
      )}

      <div className="toolbar-right-clusters">
        <div
          className="toolbar-group"
          role="group"
          aria-label="Playback controls"
        >
          <button
            type="button"
            className={`btn btn-compact ${isPlaying ? 'btn-active' : ''}`}
            onClick={onTogglePlay}
            aria-label={isPlaying ? 'Pause ghost preview' : 'Play ghost preview'}
            data-testid="play-toggle"
          >
            {isPlaying ? <IconPause size={15} /> : <IconPlay size={15} />}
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

          {safeMaxLen > 0 && (
            <label
              className="toolbar-scrubber-wrap"
              htmlFor="toolbar-scrubber-input"
              title="Scrub path preview"
            >
              <span className="sr-only">Preview timeline distance</span>
              <input
                id="toolbar-scrubber-input"
                type="range"
                className="toolbar-scrubber"
                min={0}
                max={Number(safeMaxLen.toFixed(2))}
                step={0.05}
                value={Number(safeScrubS.toFixed(2))}
                onChange={e => {
                  const v = Number(e.target.value);
                  if (Number.isFinite(v)) onScrubSChange(v);
                }}
                aria-label="Scrub preview position along path"
                data-testid="toolbar-scrubber"
              />
            </label>
          )}
        </div>

        <div
          className="toolbar-group"
          role="group"
          aria-label="History and field view"
        >
          {!isViewerMode && (
            <>
              <button
                type="button"
                className="btn btn-icon toolbar-edit-only"
                onClick={onUndo}
                disabled={!canUndo}
                aria-label="Undo"
                title={`Undo (${modKey}+Z)`}
              >
                <IconUndo size={15} />
              </button>
              <button
                type="button"
                className="btn btn-icon toolbar-edit-only"
                onClick={onRedo}
                disabled={!canRedo}
                aria-label="Redo"
                title={`Redo (${modKey}+Shift+Z)`}
              >
                <IconRedo size={15} />
              </button>
            </>
          )}

          <button
            type="button"
            className="btn btn-icon"
            onClick={onFitView}
            aria-label="Fit field to view"
            title="Fit field to view"
          >
            <IconFit size={15} />
          </button>

          <details
            ref={popoverRef}
            className="toolbar-popover"
            data-testid="field-snap-popover"
          >
            <summary
              className="btn btn-compact toolbar-popover-trigger"
              aria-label={
                hasActiveFieldSettings
                  ? 'Field & Snap (snap active)'
                  : 'Field & Snap'
              }
              title="Field background, grid snap, angle snap, AprilTags, and path reversal"
              data-testid="field-snap-trigger"
            >
              <IconSliders size={15} />
              <span className="toolbar-popover-label">Field &amp; Snap</span>
              {hasActiveFieldSettings && (
                <span className="toolbar-active-dot" aria-hidden="true" />
              )}
            </summary>

            <div className="toolbar-popover-panel">
              <div className="field-group">
                <label className="field-label" htmlFor="frc-year-select">
                  <span>FRC season field</span>
                </label>
                <select
                  id="frc-year-select"
                  className="select mono"
                  value={fieldBgSelectValue}
                  onChange={e => {
                    const val = e.target.value;
                    if (val === 'upload') {
                      customBgInputRef.current?.click();
                      return;
                    }
                    onSelectFrcOption(val);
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
                  {fieldBgCustomLabel && (
                    <option value="custom">Custom: {fieldBgCustomLabel}</option>
                  )}
                  <option value="upload">Upload custom image…</option>
                </select>
                <input
                  ref={customBgInputRef}
                  type="file"
                  accept="image/png,image/jpeg,image/webp,image/svg+xml"
                  className="sr-only"
                  aria-label="Upload custom field background image"
                  onChange={e => {
                    const file = e.target.files?.[0];
                    if (file) onCustomFieldFile(file);
                    e.target.value = '';
                  }}
                  data-testid="custom-field-image-input"
                />
              </div>

              {!isViewerMode && (
                <>
                  <div className="field-group">
                    <label className="field-label" htmlFor="grid-snap-select">
                      <span>Grid snap</span>
                    </label>
                    <select
                      id="grid-snap-select"
                      className="select mono"
                      value={gridSnapM}
                      onChange={e =>
                        onGridSnapChange(Number(e.target.value) as GridSnapM)
                      }
                      title="Grid snap increment (meters)"
                      data-testid="grid-snap-select"
                    >
                      {GRID_SNAP_OPTIONS.map(opt => (
                        <option key={opt} value={opt}>
                          {opt === 0 ? 'Off (free drag)' : `${opt.toFixed(2)} m grid`}
                        </option>
                      ))}
                    </select>
                  </div>

                  <div className="popover-btn-row">
                    <button
                      type="button"
                      className={`btn btn-compact ${angleSnap ? 'btn-active' : ''}`}
                      aria-pressed={angleSnap}
                      aria-label="15° Angle snap"
                      onClick={onToggleAngleSnap}
                      title="Snap heading & tangent drags to 15° increments"
                      data-testid="angle-snap-toggle"
                    >
                      <span className="mono">15°</span>
                      <span>Angle snap</span>
                    </button>

                    <button
                      type="button"
                      className="btn btn-compact"
                      aria-label="Reverse path"
                      onClick={onReversePath}
                      title="Reverse waypoint order, tangents, zones, and event positions"
                      data-testid="reverse-path-button"
                    >
                      <IconReverse size={14} />
                      <span>Reverse path</span>
                    </button>
                  </div>
                </>
              )}

              {apriltags.length > 0 && (
                <button
                  type="button"
                  className={`btn btn-compact ${showAprilTags ? 'btn-active' : ''}`}
                  aria-pressed={showAprilTags}
                  aria-label={`AprilTags (${apriltags.length}) overlay`}
                  onClick={onToggleAprilTags}
                  title={`Toggle AprilTag field overlay (${apriltags.length} tags)`}
                  data-testid="apriltag-toggle"
                >
                  <IconTag size={14} />
                  <span>AprilTags ({apriltags.length})</span>
                </button>
              )}

              {(onToggleRollout || onToggleSweptEnvelope || (hasKeepouts && onToggleKeepouts)) && (
                <div className="field-group">
                  <span className="field-label">Canvas layers</span>
                  {onToggleRollout && (
                    <label
                      className="checkbox-row"
                      htmlFor="layer-rollout-checkbox"
                    >
                      <input
                        id="layer-rollout-checkbox"
                        type="checkbox"
                        checked={showRollout}
                        onChange={onToggleRollout}
                        data-testid="toggle-rollout-layer"
                      />
                      <span>MPCC rollout track</span>
                    </label>
                  )}
                  {onToggleSweptEnvelope && (
                    <label
                      className="checkbox-row"
                      htmlFor="layer-envelope-checkbox"
                    >
                      <input
                        id="layer-envelope-checkbox"
                        type="checkbox"
                        checked={showSweptEnvelope}
                        onChange={onToggleSweptEnvelope}
                        data-testid="toggle-envelope-layer"
                      />
                      <span>Swept bumper envelope</span>
                    </label>
                  )}
                  {hasKeepouts && onToggleKeepouts && (
                    <label
                      className="checkbox-row"
                      htmlFor="layer-keepouts-checkbox"
                    >
                      <input
                        id="layer-keepouts-checkbox"
                        type="checkbox"
                        checked={showKeepouts}
                        onChange={onToggleKeepouts}
                        data-testid="toggle-keepouts-layer"
                      />
                      <span>Field keep-outs</span>
                    </label>
                  )}
                </div>
              )}
            </div>
          </details>
        </div>
      </div>
    </div>
  );
};
