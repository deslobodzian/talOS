// Pure presentational view for the Studio Auto panel (REQ-DEV-05, REQ-SAFE-35,
// REQ-SAFE-49). Decoupled from fetch, timers, and React Context hooks so unit
// tests render every operational state deterministically under SSR or DOM.

import {useId} from 'react';

import {
  type AutoFieldConfig,
  type EnrichedAutoRoutine,
  type EnrichedAutoStateResponse,
  RAD_TO_DEG,
  type StartPoseDelta,
} from '../../data/auto_overlay';
import {
  autoRunHoldsSelection,
  classifyAutoGate,
  classifyDisabledGate,
  type StartPose,
} from '../../data/disabled_writes';
import type {DriverStationMode} from '../../data/types';
import {
  classifyAutoPhase,
  deriveStepStatuses,
  formatDurationS,
  formatPoseCompact,
  formatSignedDeg,
  stepKindBadge,
} from './model';

export interface AutoViewProps {
  bridgeHttpUrl: string|null;
  recorded: boolean;
  loading: boolean;
  offline: boolean;
  data: EnrichedAutoStateResponse|null;
  selectedRoutine: EnrichedAutoRoutine|null;
  telemetryRoutineName: string;
  phase: string|null;
  phaseDurationS: number|null;
  elapsedRunS: number|null;
  telemetryStepIndex: number|null;
  dsMode: DriverStationMode|null;
  dsEnabled: boolean|null;
  alliance: string|null;
  allianceRed: boolean;
  effectiveField: AutoFieldConfig|null;
  effectiveStartPose: StartPose|null;
  robotPose: {x: number; y: number; yaw: number}|null;
  startPoseDelta: StartPoseDelta|null;
  mismatchAlertActive: boolean;
  resetPoseAvailable: boolean;
  autoStage: boolean;
  busy: boolean;
  stagingBusy: boolean;
  feedbackError: string;
  feedbackNote: string;
  onSelectRoutine: (routineIndex: number) => void;
  onStepRoutine: (delta: -1|1) => void;
  onStageAtStartPose: () => void;
  onSeedPoseOnly: () => void;
  onToggleAutoStage: (checked: boolean) => void;
  onRefresh: () => void;
}

function simResetDisabledReason(props: AutoViewProps): string|null {
  if (props.stagingBusy || props.busy) return 'Staging or selection in progress…';
  if (props.offline) return 'Bridge HTTP API unreachable';
  if (props.dsMode === 'estop') return 'Clear E-stop before staging at start pose';
  if (props.dsEnabled === true || props.data?.disabled_gate.ds_enabled ||
      props.data?.disabled_gate.hw_enabled) {
    return 'Disable the robot before staging at start pose';
  }
  return null;
}

function stageDisabledReason(props: AutoViewProps): string|null {
  const simReason = simResetDisabledReason(props);
  if (simReason !== null) return simReason;
  if (!props.selectedRoutine || props.selectedRoutine.start_pose === null) {
    return 'Selected routine has no configured start pose';
  }
  return null;
}

function startPoseStatus(
    props: AutoViewProps): {label: string; tone: 'good'|'warn'|'bad'|'neutral'} {
  if (!props.effectiveStartPose) {
    return {label: 'NO START POSE', tone: 'neutral'};
  }
  if (props.mismatchAlertActive) {
    return {label: 'MISMATCH ALERT', tone: 'bad'};
  }
  if (!props.startPoseDelta) {
    return {label: 'AWAITING POSE', tone: 'neutral'};
  }
  if (props.startPoseDelta.ok) {
    return {label: 'ON MARK', tone: 'good'};
  }
  return {label: 'OUT OF TOLERANCE', tone: 'warn'};
}

// The badge beside a step already says whether it drives or acts, so its label
// keeps only the names: "Deadline: Drive to reef_a & Do raise" reads
// "reef_a + raise". The tooltip has the full text.
export function compactStepLabel(label: string): string {
  return label
      .replace(/^(Deadline|Parallel|Race): /, '')
      .split(' & ')
      .map(part => part.replace(/^(Drive to|Do) /, ''))
      .join(' + ');
}

export function AutoPanelView(props: AutoViewProps) {
  const selectId = useId();
  const autoStageId = useId();
  const stagingLabelId = useId();

  const phaseBadge = classifyAutoPhase(props.phase);
  const beforeRun = !phaseBadge.running && phaseBadge.label !== 'HOLD' &&
      phaseBadge.label !== 'ABORTED';
  const baseGate = props.bridgeHttpUrl && !props.recorded ?
      classifyDisabledGate(props.data?.disabled_gate ?? null, {
        writesEnabled: props.data?.writes_enabled ?? false,
        offline: props.offline
      }) : null;
  const autoGate = props.bridgeHttpUrl && !props.recorded ?
      classifyAutoGate(props.data?.disabled_gate ?? null, {
        writesEnabled: props.data?.writes_enabled ?? false,
        offline: props.offline,
        run: props.data
      }) : null;

  const routines = props.data?.routines ?? [];
  const selected = props.selectedRoutine;
  const writesEnabled = props.data?.writes_enabled ?? false;
  const runHeld = autoRunHoldsSelection(props.data);
  const simResetReason = simResetDisabledReason(props);
  const stageBlockReason = stageDisabledReason(props);
  const canStage = props.resetPoseAvailable && stageBlockReason === null;
  const stageableCount = routines.filter(r => r.start_pose !== null).length;
  // On real hardware (or in sim with auto-stage off), a held run strictly locks
  // routine selection (REQ-SAFE-49). In sim with auto-stage on and disabled,
  // switching routines calls /api/sim/reset_pose first, resetting the held run
  // back to IDLE and staging in one click (REQ-DEV-05).
  const canAutoStageHeldRun = Boolean(
      runHeld && props.resetPoseAvailable && props.autoStage &&
      simResetReason === null && baseGate?.canWrite && stageableCount > 0);
  const gate = autoGate && runHeld && autoGate.kind === 'locked' &&
      autoGate.label === 'LOCKED — LAST RUN' && props.resetPoseAvailable &&
      (canStage || canAutoStageHeldRun) ? {
        ...autoGate,
        label: canAutoStageHeldRun ? 'HELD — STAGE TO RESET' : autoGate.label,
        detail: canAutoStageHeldRun ?
            `Last run still held (${props.data?.phase}) — staging or switching routine resets sim to IDLE` :
            `Last run still held (${props.data?.phase}) — stage at start pose to reset sim to IDLE`
      } : autoGate;

  const gateAllowsSelect = Boolean(autoGate?.canWrite || canAutoStageHeldRun);
  const canSelect = Boolean(
      !props.recorded && props.bridgeHttpUrl && writesEnabled && gateAllowsSelect &&
      !props.busy && !props.stagingBusy && routines.length > 0);
  const canStep = canSelect && (
      canAutoStageHeldRun ?
          (selected?.start_pose === null ? stageableCount >= 1 : stageableCount > 1) :
          routines.length > 1);

  const posTolM = selected?.start_pose_tolerance_m ??
      props.data?.start_pose_tolerance_m ?? 0.5;
  const headingTolRad = selected?.start_heading_tolerance_rad ??
      props.data?.start_heading_tolerance_rad ?? 0.35;
  const headingTolDeg = headingTolRad * RAD_TO_DEG;
  const poseStatus = startPoseStatus(props);

  const stepProgress = deriveStepStatuses(
      selected?.steps ?? [],
      props.phase,
      props.telemetryStepIndex,
      props.elapsedRunS);

  const allianceLabel = props.alliance ? props.alliance.toUpperCase() : 'BLUE (DEFAULT)';
  const flipHint = props.allianceRed && props.effectiveField ?
      `Red flipped · ${props.effectiveField.alliance_flip}` :
      'Blue path';

  return (
    <section className="auto-root" aria-label="Autonomous routine control and inspection">
      <div className="panel-topbar auto-topbar">
        <div className="auto-badges">
          <span className="pill" data-tone={phaseBadge.tone} role="status"
                aria-label={`Autonomous phase ${phaseBadge.label}`}>
            {phaseBadge.label}
          </span>
          {props.recorded ? (
            <span className="pill" data-tone="info">RECORDED</span>
          ) : gate ? (
            <span className="pill" data-tone={gate.tone} title={gate.detail}>
              {gate.label}
            </span>
          ) : (
            <span className="pill" data-tone="neutral">DISCONNECTED</span>
          )}
          <span
              className={`pill auto-alliance-pill${props.allianceRed ? ' red' : ' blue'}`}
              data-tone={props.allianceRed ? 'bad' : 'info'}>
            {allianceLabel}
          </span>
        </div>

        {props.bridgeHttpUrl && !props.recorded && (
          <button
              type="button"
              className="auto-refresh-btn"
              disabled={props.loading}
              onClick={props.onRefresh}>
            Refresh
          </button>
        )}
      </div>

      {props.mismatchAlertActive && (
        <div className="panel-banner" data-tone="error" role="alert">
          <span title="alert_warning_start_pose_mismatch">
            Robot is not on its start mark. Align it before enabling autonomous.
          </span>
        </div>
      )}

      {props.feedbackError && (
        <div className="panel-banner" data-tone="error" role="alert">
          {props.feedbackError}
        </div>
      )}

      {!props.feedbackError && props.feedbackNote && (
        <div className="panel-banner" data-tone="ok" role="status">
          {props.feedbackNote}
        </div>
      )}

      <div className="auto-body">
        {/* 1. Routine Selection & Sim Staging */}
        <div className="auto-section">
          <h3 className="sr-only">Routine</h3>
          {props.recorded ? (
            <div className="auto-readonly-routine">
              <span className="auto-routine-name">
                {props.telemetryRoutineName || 'No routine recorded'}
              </span>
              <span className="auto-hint">
                Recorded session — routine selection and trajectory plans are live-only.
              </span>
            </div>
          ) : !props.bridgeHttpUrl ? (
            <div className="auto-readonly-routine">
              <span className="auto-routine-name">
                {props.telemetryRoutineName || 'Connect to a live bridge'}
              </span>
              <span className="auto-hint">
                Connect to a robot or simulation bridge to inspect planned trajectories,
                select routines, and stage in simulation.
              </span>
            </div>
          ) : props.loading && !props.data ? (
            <div className="auto-hint" role="status">Loading /api/auto…</div>
          ) : routines.length === 0 ? (
            <div className="auto-hint">No autonomous routines configured in autonomous.toml.</div>
          ) : (
            <>
              <div className="auto-selector-row">
                <label className="sr-only" htmlFor={selectId}>Autonomous routine</label>
                {writesEnabled && (
                  <button
                      type="button"
                      className="auto-step-btn"
                      disabled={!canStep}
                      aria-label="Previous routine"
                      onClick={() => props.onStepRoutine(-1)}>
                    Prev
                  </button>
                )}
                <select
                    id={selectId}
                    className="auto-select"
                    value={selected ? String(selected.index) : ''}
                    disabled={!canSelect}
                    aria-label="Autonomous routine"
                    onChange={e => {
                      const idx = Number(e.currentTarget.value);
                      if (Number.isInteger(idx)) props.onSelectRoutine(idx);
                    }}>
                  {routines.map(r => (
                    <option
                        key={r.index}
                        value={String(r.index)}
                        disabled={canAutoStageHeldRun && r.start_pose === null}>
                      {r.name}
                    </option>
                  ))}
                </select>
                {writesEnabled && (
                  <button
                      type="button"
                      className="auto-step-btn"
                      disabled={!canStep}
                      aria-label="Next routine"
                      onClick={() => props.onStepRoutine(1)}>
                    Next
                  </button>
                )}
                {selected && (
                  <span className="auto-meta-chip" title="Estimated time for the whole routine">
                    Est. {formatDurationS(selected.estimated_duration_s)}
                  </span>
                )}
              </div>

              {!writesEnabled && (
                <div className="auto-hint">
                  Read-only — enable disabled writes in <code>robot.toml</code> to switch routines.
                </div>
              )}

              {writesEnabled && !props.resetPoseAvailable && selected?.start_pose && (
                <div className="auto-seed-row">
                  <button
                      type="button"
                      className="auto-btn"
                      disabled={!canSelect}
                      title={!canSelect && gate ? gate.detail : 'Seed pose estimator to routine start pose'}
                      onClick={props.onSeedPoseOnly}>
                    Seed Estimator Pose
                  </button>
                  <span className="auto-mono-hint">
                    {props.effectiveStartPose ? formatPoseCompact(props.effectiveStartPose) : ''}
                  </span>
                </div>
              )}
            </>
          )}

          {/* Sim-only staging controls: strictly hidden unless reset_pose_available */}
          {props.resetPoseAvailable && !props.recorded && (
            <div className="auto-sim-staging" role="group" aria-labelledby={stagingLabelId}>
              <span id={stagingLabelId} className="sr-only">SIM STAGING</span>
              <div className="auto-staging-actions">
                <button
                    type="button"
                    className="auto-btn auto-btn-stage"
                    disabled={!canStage}
                    title={stageBlockReason ?? (runHeld ?
                        'Reset held sim run to IDLE, teleport simulated chassis to start pose, and seed pose estimator' :
                        'Teleport simulated chassis to start pose and seed pose estimator')}
                    onClick={props.onStageAtStartPose}>
                  {props.stagingBusy ?
                      'Staging…' :
                      (runHeld && canStage ? 'Reset & Stage at Start Pose' : 'Stage at Start Pose')}
                </button>
                <label className="auto-checkbox" htmlFor={autoStageId}>
                  <input
                      id={autoStageId}
                      type="checkbox"
                      checked={props.autoStage}
                      onChange={e => props.onToggleAutoStage(e.currentTarget.checked)}/>
                  <span>Auto-stage on routine change</span>
                </label>
              </div>
              {stageBlockReason ? (
                <div className="auto-stage-lock-hint" role="status">
                  {stageBlockReason}
                </div>
              ) : runHeld && (
                <div className="auto-hint" role="status">
                  {canAutoStageHeldRun ?
                      `Last run held (${props.data?.phase}) — staging or switching routine resets sim to IDLE.` :
                      writesEnabled ?
                      `Last run held (${props.data?.phase}) — click Reset & Stage at Start Pose (or enable Auto-stage) to reset sim to IDLE.` :
                      `Last run held (${props.data?.phase}) — click Reset & Stage at Start Pose to reset sim to IDLE.`}
                </div>
              )}
            </div>
          )}
        </div>

        {/* 2. Start-Pose Verification: only before a run. A robot driving its
            routine has left the start on purpose. */}
        {beforeRun && (
          <div className="auto-section">
            <div className="auto-section-header">
              <h3 className="auto-section-title">Start-Pose Check</h3>
              <span className="pill" data-tone={poseStatus.tone} role="status">
                {poseStatus.label}
              </span>
            </div>

            {!props.effectiveStartPose ? (
              <div className="auto-hint">
                {selected ?
                    `${selected.name} does not define a start pose.` :
                    'Select a routine with a start pose to verify field alignment.'}
              </div>
            ) : (
              <>
                <div className="auto-pose-deltas">
                  <div className={`auto-delta-card${
                      props.startPoseDelta ?
                          (props.startPoseDelta.pos_ok && !props.mismatchAlertActive ? ' ok' : ' bad') :
                          ''}`}>
                    <span className="auto-delta-label">Position</span>
                    <span className="auto-delta-val">
                      {props.startPoseDelta ?
                          `${props.startPoseDelta.distance_m.toFixed(2)} m` :
                          '—'}
                    </span>
                    <span className="auto-delta-tol" title="Allowed">±{posTolM.toFixed(2)} m</span>
                  </div>
                  <div className={`auto-delta-card${
                      props.startPoseDelta ?
                          (props.startPoseDelta.heading_ok && !props.mismatchAlertActive ? ' ok' : ' bad') :
                          ''}`}>
                    <span className="auto-delta-label">Heading</span>
                    <span className="auto-delta-val">
                      {props.startPoseDelta ?
                          formatSignedDeg(props.startPoseDelta.heading_err_deg) :
                          '—'}
                    </span>
                    <span className="auto-delta-tol" title="Allowed">±{headingTolDeg.toFixed(1)}°</span>
                  </div>
                </div>

                <dl className="auto-pose-grid">
                  <div>
                    <dt>Target ({flipHint})</dt>
                    <dd>{formatPoseCompact(props.effectiveStartPose)}</dd>
                  </div>
                  <div>
                    <dt>Robot Pose</dt>
                    <dd>
                      {props.robotPose ?
                          formatPoseCompact({
                            x_m: props.robotPose.x,
                            y_m: props.robotPose.y,
                            yaw_rad: props.robotPose.yaw
                          }) :
                          'Awaiting pose'}
                    </dd>
                  </div>
                </dl>
              </>
            )}
          </div>
        )}

        {/* 3. Live Execution & Steps / Events Timeline */}
        <div className="auto-section auto-steps-section">
          <div className="auto-section-header">
            <h3 className="auto-section-title">Steps &amp; Events</h3>
            <div className="auto-steps-meta">
              {props.phaseDurationS !== null && Number.isFinite(props.phaseDurationS) && (
                <span className="auto-meta-chip">
                  In phase {formatDurationS(props.phaseDurationS)}
                </span>
              )}
              {selected && (
                <span className="auto-meta-chip">
                  {selected.steps.length} {selected.steps.length === 1 ? 'step' : 'steps'}
                </span>
              )}
            </div>
          </div>

          {!selected ? (
            <div className="auto-hint">
              {props.recorded ?
                  'Step breakdown is unavailable in recorded sessions.' :
                  'No routine loaded.'}
            </div>
          ) : selected.steps.length === 0 ? (
            <div className="auto-hint">
              Routine <code>{selected.name}</code> has no steps.
            </div>
          ) : (
            <ol className="auto-steps-list" aria-label="Routine steps timeline">
              {selected.steps.map((step, i) => {
                const status = stepProgress.statuses[i] ?? 'pending';
                const kind = stepKindBadge(step.kind);
                const statusGlyph =
                    status === 'completed' ? '✓' :
                    status === 'active' ? '▶' :
                    status === 'aborted' ? '✕' :
                    String(i + 1);
                return (
                  <li key={step.index}
                      className={`auto-step-row status-${status}`}
                      aria-current={status === 'active' ? 'step' : undefined}>
                    <span className="auto-step-marker" aria-hidden="true">
                      {statusGlyph}
                    </span>
                    <span className={`auto-kind-badge kind-${kind.toneClass}`}>
                      {kind.label}
                    </span>
                    <div className="auto-step-main">
                      <span className="auto-step-label" title={step.target_pose ?
                          `${step.label}\n${formatPoseCompact(step.target_pose)}` : step.label}>
                        {compactStepLabel(step.label)}
                      </span>
                      {step.target_pose && (
                        <span className="auto-step-pose">
                          {formatPoseCompact(step.target_pose)}
                        </span>
                      )}
                    </div>
                    <span className="auto-step-dur">
                      {step.estimated_duration_s !== null ?
                          formatDurationS(step.estimated_duration_s) :
                          '—'}
                    </span>
                  </li>
                );
              })}
            </ol>
          )}
        </div>
      </div>

      <div className="auto-footer">
        <span>
          {props.data ?
              `Active: ${props.data.routines.find(r => r.index === props.data?.active_index)?.name ?? `#${props.data.active_index}`}` :
              props.telemetryRoutineName ?
              `Telemetry: ${props.telemetryRoutineName}` :
              'Idle'}
        </span>
        <span>
          {props.data && props.data.last_request_id > 0 ?
              `Req #${props.data.last_request_id}` :
              props.effectiveField ?
              `Field ${props.effectiveField.length_m.toFixed(2)}×${props.effectiveField.width_m.toFixed(2)} m` :
              '—'}
        </span>
      </div>
    </section>
  );
}
