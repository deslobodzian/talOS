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
  RobotFootprint,
  RobotFootprintOverride,
  RolloutSettings,
  RolloutSuccessResponse,
  RoutineEvaluateSuccessResponse,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
  SpatialPathSpec,
} from '../types';
import {NumberField, TextField} from './FormFields';
import {GateInspector} from './GateInspector';
import {IconCopy, IconPlus, IconTrash} from './Icons';
import {PathSettingsInspector} from './PathSettingsInspector';
import {StepInspector} from './StepInspector';

export interface RightInspectorProps {
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  rollout?: RolloutSuccessResponse | null;
  rolloutLoading?: boolean;
  rolloutError?: string | null;
  rolloutSettings?: RolloutSettings;
  routine: RoutineSpec | null;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  poses: NamedPose[];
  actions: ActionSummary[];
  subsystems: string[];
  baseDynamics: DynamicsSummary;
  dynamicsOverride: DynamicsOverride;
  baseRobotFootprint?: RobotFootprint;
  footprintOverride?: RobotFootprintOverride;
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
  onFootprintOverrideChange?: (next: RobotFootprintOverride) => void;
  onRolloutSettingsChange?: (next: RolloutSettings) => void;
  onScrubToS?: (sM: number) => void;
  onInsertWaypointAfter: (index: number) => void;
  onUpdateStep: (index: number, nextValue: string) => void;
  onRequestDeleteSelection: () => void;
}

export const RightInspector: React.FC<RightInspectorProps> = ({
  spec,
  evaluation,
  rollout,
  rolloutLoading,
  rolloutError,
  rolloutSettings,
  routine,
  routineValidation,
  routineEval,
  paths,
  poses,
  actions,
  subsystems,
  baseDynamics,
  dynamicsOverride,
  baseRobotFootprint,
  footprintOverride,
  autonomousPeriodS,
  alliance,
  selection,
  isViewerMode,
  onSelect,
  onMutateSpec,
  onDynamicsOverrideChange,
  onFootprintOverrideChange,
  onRolloutSettingsChange,
  onScrubToS,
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
  else if (selection?.kind === 'gate') title = 'Spatial Gate';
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
            rollout={rollout}
            rolloutLoading={rolloutLoading}
            rolloutError={rolloutError}
            rolloutSettings={rolloutSettings}
            baseDynamics={baseDynamics}
            dynamicsOverride={dynamicsOverride}
            baseRobotFootprint={baseRobotFootprint}
            footprintOverride={footprintOverride}
            autonomousPeriodS={autonomousPeriodS}
            isViewerMode={isViewerMode}
            onMutateSpec={onMutateSpec}
            onDynamicsOverrideChange={onDynamicsOverrideChange}
            onFootprintOverrideChange={onFootprintOverrideChange}
            onRolloutSettingsChange={onRolloutSettingsChange}
            onScrubToS={onScrubToS}
          />
        )}

        {selection?.kind === 'gate' &&
          (spec.gates ?? [])[selection.index] && (
            <GateInspector
              gate={(spec.gates ?? [])[selection.index]}
              gateIndex={selection.index}
              alliance={alliance}
              traversals={evaluation?.gate_traversals ?? []}
              isViewerMode={isViewerMode}
              onUpdateGate={patch => {
                const idx = selection.index;
                onMutateSpec(prev => {
                  const next = (prev.gates ?? []).slice();
                  if (!next[idx]) return prev;
                  next[idx] = {...next[idx], ...patch};
                  return {...prev, gates: next};
                });
              }}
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
                  <NumberField
                    id="wp-x"
                    label="X (Blue)"
                    unit="m"
                    step="0.05"
                    value={wp.x_m}
                    disabled={isViewerMode}
                    onNumber={v => updateWp({x_m: v})}
                    testId="inspector-wp-x"
                  />
                  <NumberField
                    id="wp-y"
                    label="Y (Blue)"
                    unit="m"
                    step="0.05"
                    value={wp.y_m}
                    disabled={isViewerMode}
                    onNumber={v => updateWp({y_m: v})}
                    testId="inspector-wp-y"
                  />
                </div>

                <div className="field-grid-2">
                  <NumberField
                    id="wp-heading"
                    label="Robot heading"
                    unit="deg"
                    step="1"
                    value={headingDeg}
                    disabled={isViewerMode}
                    onNumber={v =>
                      updateWp({
                        heading_rad: Number(
                          wrapAngleRad(v * DEG_TO_RAD).toFixed(4),
                        ),
                      })
                    }
                  />
                  <NumberField
                    id="wp-tangent"
                    label="Travel angle"
                    unit="deg"
                    step="1"
                    placeholder="Auto"
                    value={tangentDeg}
                    disabled={isViewerMode}
                    onClear={() => updateWp({tangent_rad: undefined})}
                    onNumber={v =>
                      updateWp({
                        tangent_rad: Number(
                          wrapAngleRad(v * DEG_TO_RAD).toFixed(4),
                        ),
                      })
                    }
                  />
                </div>

                <NumberField
                  id="wp-strength"
                  label="Curve smoothness"
                  unit="m"
                  hint="Higher values make wider, gentler turns (tangent handle length)."
                  step="0.1"
                  min="0.1"
                  placeholder="Auto"
                  value={wp.tangent_strength ?? ''}
                  disabled={isViewerMode}
                  onClear={() => updateWp({tangent_strength: undefined})}
                  onNumber={v => {
                    if (v > 0) updateWp({tangent_strength: v});
                  }}
                />
                <NumberField
                  id="wp-corridor"
                  label="Allowed drift corridor"
                  unit="m"
                  hint="How far the robot may drift from the centerline here."
                  step="0.05"
                  min="0.05"
                  placeholder={`${spec.default_corridor_m}`}
                  value={wp.corridor_m ?? ''}
                  disabled={isViewerMode}
                  onClear={() => updateWp({corridor_m: undefined})}
                  onNumber={v => {
                    if (v > 0) updateWp({corridor_m: v});
                  }}
                  testId="inspector-wp-corridor"
                />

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
                  <NumberField
                    id="wp-dwell"
                    label="Stop & hold duration"
                    unit="s"
                    hint="Seconds to pause stationary before driving onward."
                    step="0.05"
                    min="0"
                    value={wp.stop_dwell_s ?? 0}
                    disabled={isViewerMode}
                    onNumber={v => {
                      if (v >= 0) updateWp({stop_dwell_s: v});
                    }}
                  />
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
                <TextField
                  id="zone-name"
                  label="Zone name"
                  value={zone.name}
                  disabled={isViewerMode}
                  onChange={name => updateZone({name})}
                />
                <div className="field-grid-2">
                  <NumberField
                    id="zone-s-start"
                    label="Start distance"
                    unit="m"
                    step="0.1"
                    min="0"
                    value={zone.s_start_m}
                    disabled={isViewerMode}
                    onNumber={v => {
                      if (v >= 0 && v < zone.s_end_m) updateZone({s_start_m: v});
                    }}
                  />
                  <NumberField
                    id="zone-s-end"
                    label="End distance"
                    unit="m"
                    step="0.1"
                    min="0.1"
                    value={zone.s_end_m}
                    disabled={isViewerMode}
                    onNumber={v => {
                      if (v > zone.s_start_m) updateZone({s_end_m: v});
                    }}
                  />
                </div>
                <div className="field-grid-2">
                  <NumberField
                    id="zone-speed"
                    label="Max speed"
                    unit="m/s"
                    step="0.1"
                    min="0.2"
                    placeholder={`${spec.default_max_speed_mps}`}
                    value={zone.max_speed_mps ?? ''}
                    disabled={isViewerMode}
                    onClear={() => updateZone({max_speed_mps: undefined})}
                    onNumber={v => {
                      if (v > 0) updateZone({max_speed_mps: v});
                    }}
                  />
                  <NumberField
                    id="zone-accel"
                    label="Max accel"
                    unit="m/s²"
                    step="0.2"
                    min="0.2"
                    placeholder={`${spec.default_max_accel_mps2}`}
                    value={zone.max_accel_mps2 ?? ''}
                    disabled={isViewerMode}
                    onClear={() => updateZone({max_accel_mps2: undefined})}
                    onNumber={v => {
                      if (v > 0) updateZone({max_accel_mps2: v});
                    }}
                  />
                </div>
                <NumberField
                  id="zone-corridor"
                  label="Allowed drift corridor"
                  unit="m"
                  hint="Optional tighter tolerance while driving through this zone."
                  step="0.05"
                  min="0.05"
                  placeholder={`${spec.default_corridor_m}`}
                  value={zone.corridor_m ?? ''}
                  disabled={isViewerMode}
                  onClear={() => updateZone({corridor_m: undefined})}
                  onNumber={v => {
                    if (v > 0) updateZone({corridor_m: v});
                  }}
                />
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
                <TextField
                  id="obs-name"
                  label="Name"
                  value={obs.name}
                  disabled={isViewerMode}
                  onChange={name => updateObs({name})}
                />
                <div className="field-grid-2">
                  <NumberField
                    id="obs-x"
                    label="X (Blue)"
                    unit="m"
                    step="0.05"
                    value={obs.x_m}
                    disabled={isViewerMode}
                    onNumber={v => updateObs({x_m: v})}
                  />
                  <NumberField
                    id="obs-y"
                    label="Y (Blue)"
                    unit="m"
                    step="0.05"
                    value={obs.y_m}
                    disabled={isViewerMode}
                    onNumber={v => updateObs({y_m: v})}
                  />
                </div>
                <NumberField
                  id="obs-radius"
                  label="Keep-out radius"
                  unit="m"
                  hint="Circular obstacle radius the solver steers around."
                  step="0.05"
                  min="0.05"
                  value={obs.radius_m}
                  disabled={isViewerMode}
                  onNumber={v => {
                    if (v > 0) updateObs({radius_m: v});
                  }}
                />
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

                <TextField
                  id="ev-name"
                  label="Marker name"
                  value={ev.name}
                  disabled={isViewerMode}
                  onChange={name => updateEv({name})}
                />
                <NumberField
                  id="ev-s"
                  label="Trigger distance along path"
                  unit={`m${evalMarker ? ` (t = ${evalMarker.t_s.toFixed(2)} s)` : ''}`}
                  hint="Distance from path start where this action fires."
                  step="0.1"
                  min="0"
                  value={ev.s_m}
                  disabled={isViewerMode}
                  onNumber={v => {
                    if (v >= 0) updateEv({s_m: v});
                  }}
                />
                <TextField
                  id="ev-action"
                  label="Action to trigger"
                  hint="Pick a robot action or leave blank for a visual note."
                  list="event-actions-list"
                  placeholder="Empty = informational marker"
                  value={ev.action}
                  disabled={isViewerMode}
                  onChange={action => updateEv({action})}
                />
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
