// Left Rail — Routine Tab:
//   - Routine selector & CRUD (New, Duplicate, Rename, Delete, Save routine)
//   - Collapsible `start_pose` editor
//   - Scannable plain-English step cards with semantic verb pills & durations
//   - Plain-English step builder keeping canonical `autonomous.toml` verb tokens

import React, {useRef, useState} from 'react';
import {DEG_TO_RAD, RAD_TO_DEG, wrapAngleRad} from '../field_math';
import {
  isCompoundVerb,
  MAX_COMPOUND_BRANCHES,
  ROUTINE_VERBS,
  type LeafRoutineVerb,
  type RoutineVerb,
} from '../routine_grammar';
import {
  formatHumanStep,
  getVerbMetadata,
  isUntimedStep,
} from '../step_labels';
import type {
  ActionSummary,
  NamedPose,
  Pose2D,
  ProjectPathEntry,
  RoutineEvaluateSuccessResponse,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
} from '../types';
import {useDetailsDismiss} from '../useDetailsDismiss';
import {NumberField, TextField} from './FormFields';
import {
  BranchDraftRow,
  RoutineDatalists,
  routineDatalistIdFor,
} from './StepInspector';
import {
  IconChevronDown,
  IconChevronUp,
  IconCopy,
  IconEdit,
  IconPlus,
  IconSave,
  IconTrash,
} from './Icons';

export interface RoutineTabProps {
  routines: RoutineSpec[];
  activeRoutineIndex: number;
  isRoutineDirty: boolean;
  isDemo: boolean;
  isViewerMode?: boolean;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  activePathIndex: number;
  poses: NamedPose[];
  actions: ActionSummary[];
  subsystems: string[];
  selection: Selection;
  onSelectRoutine: (index: number) => void;
  onCreateRoutine: () => void;
  onDuplicateRoutine: () => void;
  onRenameRoutine: () => void;
  onDeleteRoutine: () => void;
  onSaveRoutine: () => void;
  onUpdateStartPose: (pose: Pose2D | undefined) => void;
  onMatchFirstPathStart: () => void;
  onSelectStep: (index: number) => void;
  onReorderStep: (fromIndex: number, toIndex: number) => void;
  onAddStep: (step: string) => void;
  onRequestDeleteStep: (index: number) => void;
}

// WPILib-2027 center-origin field default when authoring a new start_pose.
const DEFAULT_START_POSE_X_M = 0;
const DEFAULT_START_POSE_Y_M = 0;
const DEFAULT_START_POSE_YAW_RAD = 0;

interface BranchDraft {
  verb: LeafRoutineVerb;
  target: string;
  extra: string;
}

function formatLeafDraft(draft: BranchDraft, fallbackTarget: string): string {
  const target = (draft.target.trim() || fallbackTarget).trim();
  if (!target) return '';
  if (draft.verb === 'do' && draft.extra.trim()) {
    return `do ${target} timeout ${draft.extra.trim()}`;
  }
  if (draft.verb === 'follow' && draft.extra.trim()) {
    return `follow ${target} split ${draft.extra.trim()}`;
  }
  return `${draft.verb} ${target}`;
}

export const RoutineTab: React.FC<RoutineTabProps> = ({
  routines,
  activeRoutineIndex,
  isRoutineDirty,
  isDemo,
  isViewerMode = false,
  routineValidation,
  routineEval,
  paths,
  activePathIndex,
  poses,
  actions,
  subsystems,
  selection,
  onSelectRoutine,
  onCreateRoutine,
  onDuplicateRoutine,
  onRenameRoutine,
  onDeleteRoutine,
  onSaveRoutine,
  onUpdateStartPose,
  onMatchFirstPathStart,
  onSelectStep,
  onReorderStep,
  onAddStep,
  onRequestDeleteStep,
}) => {
  const routineMenuRef = useRef<HTMLDetailsElement | null>(null);
  useDetailsDismiss(routineMenuRef);
  const [newVerb, setNewVerb] = useState<RoutineVerb>('mpcc');
  const [newTarget, setNewTarget] = useState('');
  const [newExtra, setNewExtra] = useState('');
  const [branches, setBranches] = useState<BranchDraft[]>([
    {verb: 'mpcc', target: '', extra: ''},
    {verb: 'do', target: '', extra: ''},
  ]);
  const [dragIdx, setDragIdx] = useState<number | null>(null);
  const [startPoseOpen, setStartPoseOpen] = useState(false);

  const routine = routines[activeRoutineIndex];
  if (!routine) {
    return (
      <div className="field-group">
        <p className="inspector-empty">No routines defined yet.</p>
        <button
          type="button"
          className="btn btn-primary"
          disabled={isViewerMode}
          onClick={onCreateRoutine}
        >
          <IconPlus />
          <span>New routine</span>
        </button>
      </div>
    );
  }

  const stepErrors = new Map<number, string>();
  const routineLevelErrors: string[] = [];
  for (const err of routineValidation?.errors ?? []) {
    if (err.step_index >= 0) stepErrors.set(err.step_index, err.message);
    else routineLevelErrors.push(err.message);
  }
  if (routineValidation && !routineValidation.ok && routineValidation.error) {
    routineLevelErrors.push(routineValidation.error);
  }
  const stepWarnings = new Map<number, string[]>();
  for (const w of routineValidation?.warnings ?? []) {
    if (w.step_index >= 0) {
      const list = stepWarnings.get(w.step_index) ?? [];
      list.push(w.message);
      stepWarnings.set(w.step_index, list);
    }
  }
  const stepTimingByIdx = new Map(
    (routineEval?.step_timings ?? []).map(st => [st.step_index, st]),
  );

  const defaultTargetForLeaf = (verb: LeafRoutineVerb): string => {
    if (verb === 'mpcc' || verb === 'follow') {
      return paths[activePathIndex]?.spec.name ?? paths[0]?.spec.name ?? 'auto_path';
    }
    if (verb === 'drive_to') return poses[0]?.name ?? 'start_center';
    if (verb === 'wait') return '0.5';
    if (verb === 'stop') return subsystems[0] ?? actions[0]?.name ?? 'intake';
    return actions[0]?.name ?? 'intake_on';
  };

  const datalistForVerb = (verb: LeafRoutineVerb) =>
    routineDatalistIdFor('routine', verb);

  const handleAddStepSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    if (isViewerMode) return;
    if (isCompoundVerb(newVerb)) {
      const formatted = branches
        .map(b => formatLeafDraft(b, defaultTargetForLeaf(b.verb)))
        .filter(Boolean);
      if (formatted.length < 2) return;
      onAddStep(`${newVerb} ${formatted.join(' & ')}`);
      setBranches([
        {verb: 'mpcc', target: '', extra: ''},
        {verb: 'do', target: '', extra: ''},
      ]);
      return;
    }
    const line = formatLeafDraft(
      {verb: newVerb, target: newTarget, extra: newExtra},
      defaultTargetForLeaf(newVerb),
    );
    if (!line) return;
    onAddStep(line);
    setNewTarget('');
    setNewExtra('');
  };

  const hasValidationErrors = Boolean(
    routineValidation && !routineValidation.ok,
  );
  const saveDisabled = isDemo || isViewerMode || hasValidationErrors;
  const saveTitle = isDemo
    ? 'Demo mode cannot write autonomous.toml to disk.'
    : isViewerMode
      ? 'Viewer mode is read-only on narrow screens.'
      : hasValidationErrors
        ? 'Fix routine errors before saving autonomous.toml.'
        : 'Preview unified diff and save autonomous.toml';

  const sp = routine.start_pose;
  const updateStartPose = (patch: Partial<Pose2D>) =>
    onUpdateStartPose({
      x_m: sp?.x_m ?? DEFAULT_START_POSE_X_M,
      y_m: sp?.y_m ?? DEFAULT_START_POSE_Y_M,
      yaw_rad: sp?.yaw_rad ?? DEFAULT_START_POSE_YAW_RAD,
      ...patch,
    });

  const newVerbMeta = getVerbMetadata(newVerb);

  return (
    <>
      <RoutineDatalists
        idPrefix="routine"
        paths={paths}
        poses={poses}
        actions={actions}
        subsystems={subsystems}
        includeActionLabels
      />

      <div className="field-group">
        <div className="field-label">
          <label htmlFor="routine-select">Active routine</label>
          {isRoutineDirty && (
            <span
              className="status-tag"
              data-tone="warn"
              data-testid="routine-save-state"
            >
              {isDemo ? 'Edited locally' : 'Unsaved'}
            </span>
          )}
        </div>
        <div className="routine-pick-row">
          <select
            id="routine-select"
            className="select mono"
            value={activeRoutineIndex}
            onChange={e => onSelectRoutine(Number(e.target.value))}
            data-testid="routine-select"
          >
            {routines.map((r, i) => (
              <option key={r.name} value={i}>
                {r.name}
              </option>
            ))}
          </select>
          <details ref={routineMenuRef} className="toolbar-popover">
            <summary
              className="btn btn-icon toolbar-popover-trigger"
              aria-label="Routine actions"
              title="New, duplicate, rename, or delete"
              data-testid="routine-menu"
            >
              <span aria-hidden="true">⋯</span>
            </summary>
            <div className="toolbar-popover-panel toolbar-tools-panel">
              <button
                type="button"
                className="btn btn-compact"
                disabled={isViewerMode}
                onClick={onCreateRoutine}
                aria-label="New routine"
                title={
                  isViewerMode
                    ? 'Viewer mode is read-only on narrow screens.'
                    : 'Create new routine'
                }
                data-testid="new-routine-button"
              >
                <IconPlus size={15} />
                <span>New</span>
              </button>
              <button
                type="button"
                className="btn btn-compact"
                disabled={isViewerMode}
                onClick={onDuplicateRoutine}
                aria-label="Duplicate active routine"
                title={
                  isViewerMode
                    ? 'Viewer mode is read-only on narrow screens.'
                    : 'Duplicate active routine'
                }
              >
                <IconCopy size={15} />
                <span>Duplicate</span>
              </button>
              <button
                type="button"
                className="btn btn-compact"
                disabled={isViewerMode}
                onClick={onRenameRoutine}
                aria-label="Rename active routine"
                title={
                  isViewerMode
                    ? 'Viewer mode is read-only on narrow screens.'
                    : 'Rename active routine'
                }
              >
                <IconEdit size={15} />
                <span>Rename</span>
              </button>
              <button
                type="button"
                className="btn btn-compact btn-danger"
                disabled={isViewerMode || routines.length <= 1}
                onClick={onDeleteRoutine}
                aria-label="Delete active routine"
                title={
                  isViewerMode
                    ? 'Viewer mode is read-only on narrow screens.'
                    : routines.length <= 1
                      ? 'At least one routine must remain'
                      : 'Delete active routine'
                }
                data-testid="delete-routine-button"
              >
                <IconTrash size={15} />
                <span>Delete</span>
              </button>
            </div>
          </details>
        </div>

        {!isDemo && (isRoutineDirty || hasValidationErrors) && (
          <button
            type="button"
            className={`btn btn-compact ${isRoutineDirty && !saveDisabled ? 'btn-primary' : ''}`}
            disabled={saveDisabled}
            onClick={onSaveRoutine}
            aria-label="Save routine to autonomous.toml"
            title={saveTitle}
            data-testid="save-routine-button"
          >
            <IconSave size={14} />
            <span>Save routine</span>
          </button>
        )}

        {routineLevelErrors.map((msg, i) => (
          <div key={i} className="notice-box" data-tone="error" role="alert">
            {msg}
          </div>
        ))}
      </div>

      <div className="collapsible-box">
        <button
          type="button"
          className="collapsible-toggle"
          aria-expanded={startPoseOpen}
          onClick={() => setStartPoseOpen(o => !o)}
          data-testid="start-pose-toggle"
        >
          <span className="section-title">Start pose</span>
          <span className="inline-badges">
            <span className="item-meta">
              {sp
                ? `${sp.x_m.toFixed(2)}, ${sp.y_m.toFixed(2)} m · ${(sp.yaw_rad * RAD_TO_DEG).toFixed(0)}°`
                : 'Not set'}
            </span>
            <span
              className="dyn-chevron"
              data-open={startPoseOpen || undefined}
              aria-hidden="true"
            >
              <IconChevronDown size={15} />
            </span>
          </span>
        </button>

        {startPoseOpen && (
          <div className="collapsible-body">
            <div className="field-grid-3">
              <NumberField
                id="sp-x"
                label="X"
                unit="m"
                step="0.05"
                value={sp?.x_m ?? ''}
                placeholder="0.00"
                disabled={isViewerMode}
                onNumber={v => updateStartPose({x_m: v})}
              />
              <NumberField
                id="sp-y"
                label="Y"
                unit="m"
                step="0.05"
                value={sp?.y_m ?? ''}
                placeholder="0.00"
                disabled={isViewerMode}
                onNumber={v => updateStartPose({y_m: v})}
              />
              <NumberField
                id="sp-yaw"
                label="Yaw"
                unit="deg"
                step="1"
                value={sp ? Number((sp.yaw_rad * RAD_TO_DEG).toFixed(1)) : ''}
                placeholder="0"
                disabled={isViewerMode}
                onNumber={v =>
                  updateStartPose({
                    yaw_rad: Number(wrapAngleRad(v * DEG_TO_RAD).toFixed(4)),
                  })
                }
              />
            </div>
            <div className="btn-row">
              <button
                type="button"
                className="btn btn-compact"
                disabled={isViewerMode}
                onClick={onMatchFirstPathStart}
              >
                Match 1st path start
              </button>
              {sp && (
                <button
                  type="button"
                  className="btn btn-compact"
                  disabled={isViewerMode}
                  onClick={() => onUpdateStartPose(undefined)}
                >
                  Clear
                </button>
              )}
            </div>
          </div>
        )}
      </div>

      <div className="section-head">
        <h2 className="section-title">Ordered steps</h2>
        <div className="inline-badges">
          {hasValidationErrors && routineValidation && (
            <span className="status-tag" data-tone="error">
              {routineValidation.errors.length} err
            </span>
          )}
          {routineValidation && routineValidation.warnings.length > 0 && (
            <span className="status-tag" data-tone="warn">
              {routineValidation.warnings.length} warn
            </span>
          )}
        </div>
      </div>

      {routine.steps.length === 0 ? (
        <p className="inspector-empty">
          No steps in this routine yet. Choose a step type below to begin.
        </p>
      ) : (
        <ol className="step-list" data-testid="routine-step-list">
          {routine.steps.map((step, i) => {
            const isSel = selection?.kind === 'step' && selection.index === i;
            const errMsg = stepErrors.get(i);
            const warnMsgs = stepWarnings.get(i);
            const timing = stepTimingByIdx.get(i);
            const human = formatHumanStep(step);
            return (
              <li
                key={i}
                className="step-row"
                data-selected={isSel}
                data-invalid={Boolean(errMsg)}
                data-warn={Boolean(!errMsg && warnMsgs && warnMsgs.length > 0)}
                draggable={!isViewerMode}
                onDragStart={() => {
                  if (!isViewerMode) setDragIdx(i);
                }}
                onDragOver={e => {
                  if (!isViewerMode) e.preventDefault();
                }}
                onDrop={() => {
                  if (!isViewerMode && dragIdx !== null && dragIdx !== i) {
                    onReorderStep(dragIdx, i);
                  }
                  setDragIdx(null);
                }}
                onDragEnd={() => setDragIdx(null)}
              >
                <button
                  type="button"
                  className="step-select-btn"
                  onClick={() => onSelectStep(i)}
                  aria-current={isSel ? 'true' : undefined}
                  title={`${human.summary} — TOML: ${step}`}
                  data-raw-step={step}
                >
                  <span className="step-index">{i + 1}.</span>
                  <span className="step-pill" data-category={human.category}>
                    {human.badge}
                  </span>
                  <span className="step-summary">{human.summary}</span>
                  {timing && (
                    <span
                      className="item-meta step-dur"
                      title={
                        isUntimedStep(timing)
                          ? 'Runs until it is done; only known on the robot'
                          : timing.estimated
                            ? 'Estimated'
                            : timing.predicted ||
                                timing.branches?.some(b => b.predicted)
                              ? 'Predicted with the MPC controller'
                              : undefined
                      }
                    >
                      {isUntimedStep(timing)
                        ? '—'
                        : `${timing.duration_s.toFixed(2)} s`}
                    </span>
                  )}
                </button>

                {isSel && !isViewerMode && (
                  <div className="step-actions">
                    <button
                      type="button"
                      className="btn btn-icon"
                      disabled={i === 0}
                      onClick={() => onReorderStep(i, i - 1)}
                      aria-label={`Move step ${i + 1} up`}
                      title="Move up"
                    >
                      <IconChevronUp size={15} />
                    </button>
                    <button
                      type="button"
                      className="btn btn-icon"
                      disabled={i === routine.steps.length - 1}
                      onClick={() => onReorderStep(i, i + 1)}
                      aria-label={`Move step ${i + 1} down`}
                      title="Move down"
                    >
                      <IconChevronDown size={15} />
                    </button>
                    <button
                      type="button"
                      className="btn btn-icon btn-danger"
                      onClick={() => onRequestDeleteStep(i)}
                      aria-label={`Delete step ${i + 1}`}
                      title="Delete step"
                    >
                      <IconTrash size={15} />
                    </button>
                  </div>
                )}

                {errMsg && (
                  <div className="step-error" role="alert">
                    {errMsg}
                  </div>
                )}
                {!errMsg && warnMsgs && warnMsgs.length > 0 && (
                  <div className="step-warn">{warnMsgs.join(' · ')}</div>
                )}
              </li>
            );
          })}
        </ol>
      )}

      <details className="add-step" data-testid="add-step-disclosure">
        <summary className="btn btn-compact">
          <IconPlus size={14} />
          <span>Add step</span>
        </summary>
        <form className="field-group add-step-form" onSubmit={handleAddStepSubmit}>
          <div className="field-group">
            <label className="field-label" htmlFor="new-step-verb">
              <span>Step type</span>
            </label>
            <select
              id="new-step-verb"
              className="select"
              value={newVerb}
              disabled={isViewerMode}
              aria-describedby="new-step-verb-hint"
              onChange={e => {
                setNewVerb(e.target.value as RoutineVerb);
                setNewTarget('');
                setNewExtra('');
              }}
              data-testid="new-step-verb"
            >
              {ROUTINE_VERBS.map(v => (
                <option key={v} value={v}>
                  {getVerbMetadata(v).title}
                </option>
              ))}
            </select>
            <p id="new-step-verb-hint" className="field-hint">
              {newVerbMeta.hint}
            </p>
          </div>

          {isCompoundVerb(newVerb) ? (
            <div className="compound-draft">
              {branches.map((br, bi) => (
                <BranchDraftRow
                  key={bi}
                  index={bi}
                  verb={br.verb}
                  target={br.target}
                  extra={br.extra}
                  placeholder={defaultTargetForLeaf(br.verb)}
                  listId={datalistForVerb(br.verb)}
                  canRemove={branches.length > 2}
                  disabled={isViewerMode}
                  idPrefix="new-branch"
                  ariaPrefix="Branch"
                  onVerbChange={verb => {
                    const next = branches.slice();
                    next[bi] = {verb, target: '', extra: ''};
                    setBranches(next);
                  }}
                  onTargetChange={target => {
                    const next = branches.slice();
                    next[bi] = {...next[bi], target};
                    setBranches(next);
                  }}
                  onExtraChange={extra => {
                    const next = branches.slice();
                    next[bi] = {...next[bi], extra};
                    setBranches(next);
                  }}
                  onRemove={() =>
                    setBranches(prev => prev.filter((_, idx) => idx !== bi))
                  }
                />
              ))}
              {branches.length < MAX_COMPOUND_BRANCHES && (
                <button
                  type="button"
                  className="btn btn-compact"
                  disabled={isViewerMode}
                  onClick={() =>
                    setBranches(prev => [...prev, {verb: 'do', target: '', extra: ''}])
                  }
                >
                  <IconPlus size={14} />
                  <span>Add branch</span>
                </button>
              )}
            </div>
          ) : (
            <>
              <TextField
                id="new-step-arg"
                label={newVerbMeta.targetLabel}
                unit={newVerb === 'wait' ? 's' : undefined}
                list={datalistForVerb(newVerb)}
                placeholder={defaultTargetForLeaf(newVerb)}
                value={newTarget}
                disabled={isViewerMode}
                onChange={setNewTarget}
                testId="new-step-arg"
              />
              {newVerb === 'do' && (
                <NumberField
                  id="new-step-timeout"
                  label="Max timeout (optional)"
                  unit="s"
                  step="0.1"
                  min="0.01"
                  placeholder="Action default"
                  value={newExtra}
                  disabled={isViewerMode}
                  onRawChange={setNewExtra}
                />
              )}
              {newVerb === 'follow' && (
                <NumberField
                  id="new-step-split"
                  label="Split index (optional)"
                  step="1"
                  min="0"
                  placeholder="Whole trajectory"
                  value={newExtra}
                  disabled={isViewerMode}
                  onRawChange={setNewExtra}
                />
              )}
            </>
          )}

          <button
            type="submit"
            className="btn"
            disabled={isViewerMode}
            data-testid="append-step-button"
          >
            <IconPlus size={15} />
            <span>Add step</span>
          </button>
        </form>
      </details>
    </>
  );
};
