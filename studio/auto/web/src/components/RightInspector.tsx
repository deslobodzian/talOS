// Right Inspector: displays the single selected item (waypoint, zone,
// obstacle, event marker, or routine step) — or active Path Settings &
// Dynamics Override when nothing is selected. Every measurement carries
// explicit units and surfaces Requested vs Actual clamping and provenance.

import React, {useState} from 'react';
import {
  actionKindLabel,
  actionKindTone,
  effectiveActionRequirements,
  extractActionFromEvent,
  generateCppActionSnippet,
  generatePythonActionSnippet,
} from '../action_catalog';
import {DEG_TO_RAD, RAD_TO_DEG, wrapAngleRad} from '../field_math';
import {
  applyWaypointStopToggle,
  resolveEventMarkers,
  updateEventSorted,
} from '../path_helpers';
import type {
  ActionSummary,
  Alliance,
  DynamicsOverride,
  DynamicsSummary,
  EvaluateSuccessResponse,
  NamedPose,
  ProjectPathEntry,
  RoutineEvaluateSuccessResponse,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
  SpatialPathSpec,
} from '../types';
import {IconCopy, IconPlus, IconTrash} from './Icons';
import {PathSettingsInspector} from './PathSettingsInspector';
import {StepInspector} from './StepInspector';

export interface RightInspectorProps {
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  routine: RoutineSpec | null;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  poses: NamedPose[];
  actions: ActionSummary[];
  subsystems: string[];
  baseDynamics: DynamicsSummary;
  dynamicsOverride: DynamicsOverride;
  autonomousPeriodS?: number;
  alliance: Alliance;
  selection: Selection;
  isViewerMode: boolean;
  onSelect?: (sel: Selection) => void;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onDynamicsOverrideChange: (next: DynamicsOverride) => void;
  onInsertWaypointAfter: (index: number) => void;
  onUpdateStep: (index: number, nextValue: string) => void;
  onRequestDeleteSelection: () => void;
}

function parseFiniteInput(raw: string): number | null {
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

export const RightInspector: React.FC<RightInspectorProps> = ({
  spec,
  evaluation,
  routine,
  routineValidation,
  routineEval,
  paths,
  poses,
  actions,
  subsystems,
  baseDynamics,
  dynamicsOverride,
  autonomousPeriodS,
  alliance,
  selection,
  isViewerMode,
  onSelect,
  onMutateSpec,
  onDynamicsOverrideChange,
  onInsertWaypointAfter,
  onUpdateStep,
  onRequestDeleteSelection,
}) => {
  const [copiedEventCpp, setCopiedEventCpp] = useState(false);
  const [copiedEventPy, setCopiedEventPy] = useState(false);

  const reqVsActual = evaluation?.requested_vs_actual;
  const hasClamping =
    reqVsActual !== undefined &&
    (reqVsActual.clamped_samples > 0 || reqVsActual.max_wheel_grip > 0.85);

  let title = 'Path Settings';
  if (selection?.kind === 'waypoint') title = `Waypoint W${selection.index + 1}`;
  else if (selection?.kind === 'zone') title = 'Speed & Corridor Zone';
  else if (selection?.kind === 'obstacle') title = 'Obstacle';
  else if (selection?.kind === 'event') title = 'Action Event Marker';
  else if (selection?.kind === 'step') {
    title = `Routine Step #${selection.index + 1}`;
  }

  return (
    <aside
      className="right-inspector"
      aria-label="Selected item inspector"
      data-testid="right-inspector"
    >
      <div className="inspector-header">
        <h2 className="inspector-title">{title}</h2>
        {selection && (
          <button
            type="button"
            className="btn btn-icon btn-danger"
            disabled={
              isViewerMode ||
              (selection.kind === 'waypoint' && spec.waypoints.length <= 2)
            }
            onClick={onRequestDeleteSelection}
            aria-label={`Delete selected ${selection.kind}`}
            title={
              selection.kind === 'waypoint' && spec.waypoints.length <= 2
                ? 'A path requires at least 2 waypoints'
                : `Delete selected ${selection.kind}`
            }
          >
            <IconTrash />
          </button>
        )}
      </div>

      <div className="inspector-body">
        {!selection && (
          <PathSettingsInspector
            spec={spec}
            evaluation={evaluation}
            baseDynamics={baseDynamics}
            dynamicsOverride={dynamicsOverride}
            autonomousPeriodS={autonomousPeriodS}
            isViewerMode={isViewerMode}
            onMutateSpec={onMutateSpec}
            onDynamicsOverrideChange={onDynamicsOverrideChange}
          />
        )}

        {selection?.kind === 'waypoint' &&
          spec.waypoints[selection.index] &&
          (() => {
            const idx = selection.index;
            const wp = spec.waypoints[idx];
            const headingDeg = Number((wp.heading_rad * RAD_TO_DEG).toFixed(1));
            const tangentDeg =
              wp.tangent_rad !== undefined
                ? Number((wp.tangent_rad * RAD_TO_DEG).toFixed(1))
                : '';

            const updateWp = (patch: Partial<typeof wp>) => {
              onMutateSpec(prev => {
                const next = prev.waypoints.slice();
                if (!next[idx]) return prev;
                next[idx] = {...next[idx], ...patch};
                return {...prev, waypoints: next};
              });
            };

            return (
              <>
                {alliance === 'red' && (
                  <div className="notice-box">
                    Stored in Blue-origin coordinates inside{' '}
                    <span className="mono">.path.json</span>; rendered flipped
                    for Red alliance.
                  </div>
                )}

                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-x">
                      <span>X (Blue)</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="wp-x"
                      className="input mono"
                      type="number"
                      step="0.05"
                      value={wp.x_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) updateWp({x_m: v});
                      }}
                      data-testid="inspector-wp-x"
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-y">
                      <span>Y (Blue)</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="wp-y"
                      className="input mono"
                      type="number"
                      step="0.05"
                      value={wp.y_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) updateWp({y_m: v});
                      }}
                      data-testid="inspector-wp-y"
                    />
                  </div>
                </div>

                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-heading">
                      <span>Heading</span>
                      <span className="field-unit">deg</span>
                    </label>
                    <input
                      id="wp-heading"
                      className="input mono"
                      type="number"
                      step="1"
                      value={headingDeg}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) {
                          updateWp({
                            heading_rad: Number(
                              wrapAngleRad(v * DEG_TO_RAD).toFixed(4),
                            ),
                          });
                        }
                      }}
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-tangent">
                      <span>Tangent</span>
                      <span className="field-unit">deg</span>
                    </label>
                    <input
                      id="wp-tangent"
                      className="input mono"
                      type="number"
                      step="1"
                      placeholder="Auto"
                      value={tangentDeg}
                      disabled={isViewerMode}
                      onChange={e => {
                        if (e.target.value === '') {
                          updateWp({tangent_rad: undefined});
                          return;
                        }
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) {
                          updateWp({
                            tangent_rad: Number(
                              wrapAngleRad(v * DEG_TO_RAD).toFixed(4),
                            ),
                          });
                        }
                      }}
                    />
                  </div>
                </div>

                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-strength">
                      <span>Tangent str</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="wp-strength"
                      className="input mono"
                      type="number"
                      step="0.1"
                      min="0.1"
                      placeholder="Auto"
                      value={wp.tangent_strength ?? ''}
                      disabled={isViewerMode}
                      onChange={e => {
                        if (e.target.value === '') {
                          updateWp({tangent_strength: undefined});
                          return;
                        }
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v > 0) updateWp({tangent_strength: v});
                      }}
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-corridor">
                      <span>Corridor</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="wp-corridor"
                      className="input mono"
                      type="number"
                      step="0.05"
                      min="0.05"
                      placeholder={`${spec.default_corridor_m}`}
                      value={wp.corridor_m ?? ''}
                      disabled={isViewerMode}
                      onChange={e => {
                        if (e.target.value === '') {
                          updateWp({corridor_m: undefined});
                          return;
                        }
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v > 0) updateWp({corridor_m: v});
                      }}
                      data-testid="inspector-wp-corridor"
                    />
                  </div>
                </div>

                <label className="checkbox-row">
                  <input
                    type="checkbox"
                    checked={Boolean(wp.stop)}
                    disabled={isViewerMode}
                    onChange={e => {
                      const checked = e.target.checked;
                      onMutateSpec(prev => {
                        const next = prev.waypoints.slice();
                        if (!next[idx]) return prev;
                        next[idx] = applyWaypointStopToggle(next[idx], checked);
                        return {...prev, waypoints: next};
                      });
                    }}
                    data-testid="inspector-wp-stop"
                  />
                  <span>Full stop at waypoint</span>
                </label>

                {wp.stop && (
                  <div className="field-group">
                    <label className="field-label" htmlFor="wp-dwell">
                      <span>Stop dwell</span>
                      <span className="field-unit">s</span>
                    </label>
                    <input
                      id="wp-dwell"
                      className="input mono"
                      type="number"
                      step="0.05"
                      min="0"
                      value={wp.stop_dwell_s ?? 0}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v >= 0) updateWp({stop_dwell_s: v});
                      }}
                    />
                  </div>
                )}

                <button
                  type="button"
                  className="btn"
                  disabled={isViewerMode}
                  onClick={() => onInsertWaypointAfter(idx)}
                  data-testid="insert-waypoint-after-button"
                >
                  <IconPlus />
                  <span>Insert waypoint after W{idx + 1}</span>
                </button>

                {hasClamping && reqVsActual && (
                  <div
                    className="req-actual-summary"
                    data-tone={reqVsActual.max_wheel_grip > 1 ? 'error' : 'warn'}
                    data-testid="requested-vs-actual-notice"
                  >
                    <div className="req-actual-row">
                      <span>
                        Speed{' '}
                        <strong className="mono">
                          {reqVsActual.max_actual_speed_mps.toFixed(2)}
                        </strong>{' '}
                        <span className="req-actual-muted mono">
                          / {reqVsActual.max_requested_speed_mps.toFixed(2)} m/s
                        </span>
                      </span>
                      <span className="mono">
                        Grip {Math.round(reqVsActual.max_wheel_grip * 100)}%
                      </span>
                    </div>
                  </div>
                )}

                {wp.provenance && (
                  <div className="notice-box" data-testid="waypoint-provenance">
                    <h3 className="section-title" style={{marginBottom: 6}}>
                      Live-stamp provenance
                    </h3>
                    <dl className="kv-list">
                      <dt>Source</dt>
                      <dd>{wp.provenance.source}</dd>
                      <dt>Timestamp</dt>
                      <dd>{wp.provenance.timestamp_iso}</dd>
                      <dt>Pose std</dt>
                      <dd>±{wp.provenance.pose_std_m.toFixed(4)} m</dd>
                    </dl>
                  </div>
                )}
              </>
            );
          })()}

        {selection?.kind === 'zone' &&
          spec.zones[selection.index] &&
          (() => {
            const idx = selection.index;
            const zone = spec.zones[idx];
            const updateZone = (patch: Partial<typeof zone>) => {
              onMutateSpec(prev => {
                const next = prev.zones.slice();
                if (!next[idx]) return prev;
                next[idx] = {...next[idx], ...patch};
                return {...prev, zones: next};
              });
            };
            return (
              <>
                <div className="field-group">
                  <label className="field-label" htmlFor="zone-name">
                    <span>Zone name</span>
                  </label>
                  <input
                    id="zone-name"
                    className="input mono"
                    type="text"
                    value={zone.name}
                    disabled={isViewerMode}
                    onChange={e => updateZone({name: e.target.value})}
                  />
                </div>
                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="zone-s-start">
                      <span>Start s</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="zone-s-start"
                      className="input mono"
                      type="number"
                      step="0.1"
                      min="0"
                      value={zone.s_start_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v >= 0 && v < zone.s_end_m) {
                          updateZone({s_start_m: v});
                        }
                      }}
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="zone-s-end">
                      <span>End s</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="zone-s-end"
                      className="input mono"
                      type="number"
                      step="0.1"
                      min="0.1"
                      value={zone.s_end_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v > zone.s_start_m) {
                          updateZone({s_end_m: v});
                        }
                      }}
                    />
                  </div>
                </div>
                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="zone-speed">
                      <span>Max speed</span>
                      <span className="field-unit">m/s</span>
                    </label>
                    <input
                      id="zone-speed"
                      className="input mono"
                      type="number"
                      step="0.1"
                      min="0.2"
                      placeholder={`${spec.default_max_speed_mps}`}
                      value={zone.max_speed_mps ?? ''}
                      disabled={isViewerMode}
                      onChange={e => {
                        if (e.target.value === '') {
                          updateZone({max_speed_mps: undefined});
                          return;
                        }
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v > 0) updateZone({max_speed_mps: v});
                      }}
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="zone-accel">
                      <span>Max accel</span>
                      <span className="field-unit">m/s²</span>
                    </label>
                    <input
                      id="zone-accel"
                      className="input mono"
                      type="number"
                      step="0.2"
                      min="0.2"
                      placeholder={`${spec.default_max_accel_mps2}`}
                      value={zone.max_accel_mps2 ?? ''}
                      disabled={isViewerMode}
                      onChange={e => {
                        if (e.target.value === '') {
                          updateZone({max_accel_mps2: undefined});
                          return;
                        }
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null && v > 0) updateZone({max_accel_mps2: v});
                      }}
                    />
                  </div>
                </div>
                <div className="field-group">
                  <label className="field-label" htmlFor="zone-corridor">
                    <span>Corridor half-width</span>
                    <span className="field-unit">m</span>
                  </label>
                  <input
                    id="zone-corridor"
                    className="input mono"
                    type="number"
                    step="0.05"
                    min="0.05"
                    placeholder={`${spec.default_corridor_m}`}
                    value={zone.corridor_m ?? ''}
                    disabled={isViewerMode}
                    onChange={e => {
                      if (e.target.value === '') {
                        updateZone({corridor_m: undefined});
                        return;
                      }
                      const v = parseFiniteInput(e.target.value);
                      if (v !== null && v > 0) updateZone({corridor_m: v});
                    }}
                  />
                </div>
              </>
            );
          })()}

        {selection?.kind === 'obstacle' &&
          spec.obstacles[selection.index] &&
          (() => {
            const idx = selection.index;
            const obs = spec.obstacles[idx];
            const evalObs = evaluation?.obstacles[idx];
            const updateObs = (patch: Partial<typeof obs>) => {
              onMutateSpec(prev => {
                const next = prev.obstacles.slice();
                if (!next[idx]) return prev;
                next[idx] = {...next[idx], ...patch};
                return {...prev, obstacles: next};
              });
            };
            return (
              <>
                <div className="field-group">
                  <label className="field-label" htmlFor="obs-name">
                    <span>Name</span>
                  </label>
                  <input
                    id="obs-name"
                    className="input mono"
                    type="text"
                    value={obs.name}
                    disabled={isViewerMode}
                    onChange={e => updateObs({name: e.target.value})}
                  />
                </div>
                <div className="field-grid-2">
                  <div className="field-group">
                    <label className="field-label" htmlFor="obs-x">
                      <span>X (Blue)</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="obs-x"
                      className="input mono"
                      type="number"
                      step="0.05"
                      value={obs.x_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) updateObs({x_m: v});
                      }}
                    />
                  </div>
                  <div className="field-group">
                    <label className="field-label" htmlFor="obs-y">
                      <span>Y (Blue)</span>
                      <span className="field-unit">m</span>
                    </label>
                    <input
                      id="obs-y"
                      className="input mono"
                      type="number"
                      step="0.05"
                      value={obs.y_m}
                      disabled={isViewerMode}
                      onChange={e => {
                        const v = parseFiniteInput(e.target.value);
                        if (v !== null) updateObs({y_m: v});
                      }}
                    />
                  </div>
                </div>
                <div className="field-group">
                  <label className="field-label" htmlFor="obs-radius">
                    <span>Radius</span>
                    <span className="field-unit">m</span>
                  </label>
                  <input
                    id="obs-radius"
                    className="input mono"
                    type="number"
                    step="0.05"
                    min="0.05"
                    value={obs.radius_m}
                    disabled={isViewerMode}
                    onChange={e => {
                      const v = parseFiniteInput(e.target.value);
                      if (v !== null && v > 0) updateObs({radius_m: v});
                    }}
                  />
                </div>
                {evalObs && (
                  <div
                    className="notice-box"
                    data-tone={evalObs.collided ? 'error' : undefined}
                  >
                    Min footprint clearance:{' '}
                    <span className="mono">
                      {evalObs.min_clearance_m.toFixed(3)} m
                    </span>{' '}
                    ({evalObs.collided ? 'COLLISION' : 'Clear'})
                  </div>
                )}
                <div
                  className="notice-box"
                  data-testid="obstacle-soft-constraint-note"
                >
                  Soft MPCC avoidance preference (not a hard clearance
                  guarantee; autonomous{' '}
                  <span className="mono">max_path_error_m</span> enforces the
                  hard safety bound).
                </div>
              </>
            );
          })()}

        {selection?.kind === 'event' &&
          spec.events[selection.index] &&
          (() => {
            const idx = selection.index;
            const ev = spec.events[idx];
            const evalMarker = resolveEventMarkers(
              spec.events,
              evaluation,
            ).find(m => m.specIndex === idx);
            const subsystemSet = new Set<string>(subsystems);
            for (const a of actions) {
              if (a.subsystem) subsystemSet.add(a.subsystem);
            }
            const extractedAction = extractActionFromEvent(
              ev.action,
              subsystemSet,
            );
            const matchedAction =
              extractedAction !== null
                ? actions.find(a => a.name === extractedAction)
                : undefined;
            const matchedReqs = matchedAction
              ? effectiveActionRequirements(matchedAction)
              : [];
            const isRegistered =
              extractedAction === null || matchedAction !== undefined;
            const updateEv = (patch: Partial<typeof ev>) => {
              const {index: nextIdx} = updateEventSorted(
                spec.events,
                idx,
                patch,
              );
              onMutateSpec(prev => ({
                ...prev,
                events: updateEventSorted(prev.events, idx, patch).events,
              }));
              if (nextIdx !== idx) {
                onSelect?.({kind: 'event', index: nextIdx});
              }
            };
            return (
              <>
                <datalist id="event-actions-list">
                  {actions.map(a => (
                    <option
                      key={a.name}
                      value={a.name}
                      label={`${actionKindLabel(a.kind)} · ${a.summary}`}
                    />
                  ))}
                </datalist>

                <div className="field-group">
                  <label className="field-label" htmlFor="ev-name">
                    <span>Marker name</span>
                  </label>
                  <input
                    id="ev-name"
                    className="input mono"
                    type="text"
                    value={ev.name}
                    disabled={isViewerMode}
                    onChange={e => updateEv({name: e.target.value})}
                  />
                </div>
                <div className="field-group">
                  <label className="field-label" htmlFor="ev-s">
                    <span>Trigger arc length s</span>
                    <span className="field-unit">
                      m{evalMarker ? ` (t = ${evalMarker.t_s.toFixed(2)} s)` : ''}
                    </span>
                  </label>
                  <input
                    id="ev-s"
                    className="input mono"
                    type="number"
                    step="0.1"
                    min="0"
                    value={ev.s_m}
                    disabled={isViewerMode}
                    onChange={e => {
                      const v = parseFiniteInput(e.target.value);
                      if (v !== null && v >= 0) updateEv({s_m: v});
                    }}
                  />
                </div>
                <div className="field-group">
                  <label className="field-label" htmlFor="ev-action">
                    <span>Action (optional, or step syntax)</span>
                  </label>
                  <input
                    id="ev-action"
                    className="input mono"
                    type="text"
                    list="event-actions-list"
                    placeholder="Empty = informational marker"
                    value={ev.action}
                    disabled={isViewerMode}
                    onChange={e => updateEv({action: e.target.value})}
                  />
                </div>
                {!ev.action.trim() && (
                  <div
                    className="notice-box"
                    data-testid="event-informational-note"
                  >
                    Informational marker (no action triggered at this arc length).
                  </div>
                )}
                {matchedAction && (
                  <div
                    className="event-action-info"
                    data-testid="event-action-info"
                  >
                    <div className="action-card-head">
                      <span className="mono action-name">
                        {matchedAction.name}
                      </span>
                      <span
                        className="status-tag"
                        data-tone={actionKindTone(matchedAction.kind)}
                        data-testid="event-action-kind"
                      >
                        {actionKindLabel(matchedAction.kind)}
                      </span>
                    </div>
                    {matchedAction.summary && (
                      <p className="action-summary">{matchedAction.summary}</p>
                    )}
                    {matchedReqs.length > 0 && (
                      <div
                        className="action-req-row"
                        data-testid="event-action-requirements"
                      >
                        <span className="action-req-label">Requires</span>
                        {matchedReqs.map(req => (
                          <span key={req} className="req-tag mono">
                            {req}
                          </span>
                        ))}
                      </div>
                    )}
                  </div>
                )}
                {!isRegistered && extractedAction !== null && (
                  <div
                    className="notice-box"
                    data-tone="warn"
                    data-testid="event-unbound-notice"
                  >
                    <strong>Unbound action:</strong>{' '}
                    <span className="mono">{extractedAction}</span> is not yet
                    registered in Python, C++, or TOML.
                    <div className="event-snippet-btns">
                      <button
                        type="button"
                        className="btn btn-compact"
                        onClick={async () => {
                          try {
                            await navigator.clipboard.writeText(
                              generateCppActionSnippet(extractedAction),
                            );
                            setCopiedEventCpp(true);
                            setTimeout(() => setCopiedEventCpp(false), 1500);
                          } catch {
                            // clipboard unavailable
                          }
                        }}
                      >
                        <IconCopy size={14} />
                        <span>
                          {copiedEventCpp ? 'Copied C++' : 'Copy C++ snippet'}
                        </span>
                      </button>
                      <button
                        type="button"
                        className="btn btn-compact"
                        data-testid="event-copy-python"
                        onClick={async () => {
                          try {
                            await navigator.clipboard.writeText(
                              generatePythonActionSnippet(extractedAction),
                            );
                            setCopiedEventPy(true);
                            setTimeout(() => setCopiedEventPy(false), 1500);
                          } catch {
                            // clipboard unavailable
                          }
                        }}
                      >
                        <IconCopy size={14} />
                        <span>
                          {copiedEventPy
                            ? 'Copied Python'
                            : 'Copy Python snippet'}
                        </span>
                      </button>
                    </div>
                  </div>
                )}
              </>
            );
          })()}

        {selection?.kind === 'step' &&
          routine &&
          routine.steps[selection.index] !== undefined && (
            <StepInspector
              stepIndex={selection.index}
              rawStep={routine.steps[selection.index]}
              routineValidation={routineValidation}
              routineEval={routineEval}
              paths={paths}
              poses={poses}
              actions={actions}
              subsystems={subsystems}
              onUpdateStep={onUpdateStep}
            />
          )}
      </div>
    </aside>
  );
};
