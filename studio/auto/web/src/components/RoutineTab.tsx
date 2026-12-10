// Left Rail — Routine Tab:
//   - Routine CRUD (New, Duplicate, Rename, Delete, Save autonomous.toml)
//   - Editable `start_pose` (x_m, y_m, yaw_deg + "Match 1st path start" + Clear)
//   - Ordered steps with per-step durations, errors & amber warnings
//   - Structured step authoring with real target pickers & compound branch inputs

import React, {useState} from 'react';
import {DEG_TO_RAD, RAD_TO_DEG, wrapAngleRad} from '../field_math';
import {
  isCompoundVerb,
  LEAF_ROUTINE_VERBS,
  MAX_COMPOUND_BRANCHES,
  ROUTINE_VERBS,
  type LeafRoutineVerb,
  type RoutineVerb,
} from '../routine_grammar';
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
        <button type="button" className="btn btn-primary" onClick={onCreateRoutine}>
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

  const datalistForVerb = (verb: LeafRoutineVerb): string | undefined => {
    if (verb === 'mpcc' || verb === 'follow') return 'routine-paths-list';
    if (verb === 'drive_to') return 'routine-poses-list';
    if (verb === 'do' || verb === 'start') return 'routine-actions-list';
    if (verb === 'stop') return 'routine-stop-targets-list';
    return undefined;
  };

  const handleAddStepSubmit = (e: React.FormEvent) => {
    e.preventDefault();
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

  const saveDisabled = isDemo || Boolean(routineValidation && !routineValidation.ok);
  const saveTitle = isDemo
    ? 'Demo mode cannot write autonomous.toml to disk.'
    : routineValidation && !routineValidation.ok
      ? 'Fix routine errors before saving autonomous.toml.'
      : 'Preview unified diff and save autonomous.toml';

  const sp = routine.start_pose;

  return (
    <>
      <datalist id="routine-paths-list">
        {paths.map(p => (
          <option key={p.file_path} value={p.spec.name} />
        ))}
      </datalist>
      <datalist id="routine-poses-list">
        {poses.map(p => (
          <option key={p.name} value={p.name} />
        ))}
      </datalist>
      <datalist id="routine-actions-list">
        {actions.map(a => (
          <option key={a.name} value={a.name} label={`${a.kind.toUpperCase()} · ${a.summary}`} />
        ))}
      </datalist>
      <datalist id="routine-stop-targets-list">
        {actions.map(a => (
          <option key={`act-${a.name}`} value={a.name} />
        ))}
        {subsystems.map(s => (
          <option key={`sub-${s}`} value={s} />
        ))}
        {subsystems.map(s => (
          <option key={`sub-auto-${s}`} value={`${s}:auto`} />
        ))}
      </datalist>

      <div className="field-group">
        <div className="field-label">
          <label htmlFor="routine-select">Active routine</label>
          <span
            className="status-tag"
            data-tone={isDemo ? 'neutral' : isRoutineDirty ? 'warn' : 'ok'}
            data-testid="routine-save-state"
          >
            {isDemo
              ? isRoutineDirty
                ? 'Demo edited'
                : 'Demo'
              : isRoutineDirty
                ? 'Unsaved'
                : 'Saved'}
          </span>
        </div>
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

        <div className="routine-action-grid">
          <button
            type="button"
            className="btn btn-icon"
            onClick={onCreateRoutine}
            aria-label="New routine"
            title="Create new routine"
            data-testid="new-routine-button"
          >
            <IconPlus size={15} />
          </button>
          <button
            type="button"
            className="btn btn-icon"
            onClick={onDuplicateRoutine}
            aria-label="Duplicate active routine"
            title="Duplicate active routine"
          >
            <IconCopy size={15} />
          </button>
          <button
            type="button"
            className="btn btn-icon"
            onClick={onRenameRoutine}
            aria-label="Rename active routine"
            title="Rename active routine"
          >
            <IconEdit size={15} />
          </button>
          <button
            type="button"
            className="btn btn-icon btn-danger"
            disabled={routines.length <= 1}
            onClick={onDeleteRoutine}
            aria-label="Delete active routine"
            title={
              routines.length <= 1
                ? 'At least one routine must remain'
                : 'Delete active routine'
            }
            data-testid="delete-routine-button"
          >
            <IconTrash size={15} />
          </button>
          <button
            type="button"
            className={`btn btn-icon ${isRoutineDirty && !saveDisabled ? 'btn-primary' : ''}`}
            disabled={saveDisabled}
            onClick={onSaveRoutine}
            aria-label="Save autonomous.toml"
            title={saveTitle}
            data-testid="save-routine-button"
          >
            <IconSave size={15} />
          </button>
        </div>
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
          <span className="item-meta">
            {sp
              ? `${sp.x_m.toFixed(2)}, ${sp.y_m.toFixed(2)} m · ${(sp.yaw_rad * RAD_TO_DEG).toFixed(0)}°`
              : 'Not set'}
          </span>
        </button>

        {startPoseOpen && (
          <div className="collapsible-body">
            <div className="field-grid-3">
              <div className="field-group">
                <label className="field-label" htmlFor="sp-x">
                  <span>X</span>
                  <span className="field-unit">m</span>
                </label>
                <input
                  id="sp-x"
                  className="input mono"
                  type="number"
                  step="0.05"
                  value={sp?.x_m ?? ''}
                  placeholder="1.80"
                  onChange={e => {
                    const v = Number(e.target.value);
                    if (Number.isFinite(v)) {
                      onUpdateStartPose({
                        x_m: v,
                        y_m: sp?.y_m ?? 4.1,
                        yaw_rad: sp?.yaw_rad ?? 0,
                      });
                    }
                  }}
                />
              </div>
              <div className="field-group">
                <label className="field-label" htmlFor="sp-y">
                  <span>Y</span>
                  <span className="field-unit">m</span>
                </label>
                <input
                  id="sp-y"
                  className="input mono"
                  type="number"
                  step="0.05"
                  value={sp?.y_m ?? ''}
                  placeholder="4.10"
                  onChange={e => {
                    const v = Number(e.target.value);
                    if (Number.isFinite(v)) {
                      onUpdateStartPose({
                        x_m: sp?.x_m ?? 1.8,
                        y_m: v,
                        yaw_rad: sp?.yaw_rad ?? 0,
                      });
                    }
                  }}
                />
              </div>
              <div className="field-group">
                <label className="field-label" htmlFor="sp-yaw">
                  <span>Yaw</span>
                  <span className="field-unit">deg</span>
                </label>
                <input
                  id="sp-yaw"
                  className="input mono"
                  type="number"
                  step="1"
                  value={sp ? Number((sp.yaw_rad * RAD_TO_DEG).toFixed(1)) : ''}
                  placeholder="0"
                  onChange={e => {
                    const v = Number(e.target.value);
                    if (Number.isFinite(v)) {
                      onUpdateStartPose({
                        x_m: sp?.x_m ?? 1.8,
                        y_m: sp?.y_m ?? 4.1,
                        yaw_rad: Number(wrapAngleRad(v * DEG_TO_RAD).toFixed(4)),
                      });
                    }
                  }}
                />
              </div>
            </div>
            <div className="btn-row">
              <button
                type="button"
                className="btn btn-compact"
                onClick={onMatchFirstPathStart}
              >
                Match 1st path start
              </button>
              {sp && (
                <button
                  type="button"
                  className="btn btn-compact"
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
          {routineValidation && !routineValidation.ok && (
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
          No steps in this routine. Add a step below.
        </p>
      ) : (
        <ol className="step-list" data-testid="routine-step-list">
          {routine.steps.map((step, i) => {
            const isSel = selection?.kind === 'step' && selection.index === i;
            const errMsg = stepErrors.get(i);
            const warnMsgs = stepWarnings.get(i);
            const timing = stepTimingByIdx.get(i);
            return (
              <li
                key={`${i}-${step}`}
                className="step-row"
                data-selected={isSel}
                data-invalid={Boolean(errMsg)}
                data-warn={Boolean(!errMsg && warnMsgs && warnMsgs.length > 0)}
                draggable
                onDragStart={() => setDragIdx(i)}
                onDragOver={e => e.preventDefault()}
                onDrop={() => {
                  if (dragIdx !== null && dragIdx !== i) {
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
                >
                  <span className="step-index">{i + 1}.</span>
                  <span className="step-text">{step}</span>
                  {timing && (
                    <span className="item-meta step-dur">
                      {timing.duration_s.toFixed(2)}s
                      {timing.estimated ? ' est.' : ''}
                    </span>
                  )}
                </button>

                {isSel && (
                  <div className="step-actions">
                    <button
                      type="button"
                      className="btn btn-icon"
                      disabled={i === 0}
                      onClick={() => onReorderStep(i, i - 1)}
                      aria-label={`Move step ${i + 1} up`}
                      title="Move up"
                    >
                      <IconChevronUp />
                    </button>
                    <button
                      type="button"
                      className="btn btn-icon"
                      disabled={i === routine.steps.length - 1}
                      onClick={() => onReorderStep(i, i + 1)}
                      aria-label={`Move step ${i + 1} down`}
                      title="Move down"
                    >
                      <IconChevronDown />
                    </button>
                    <button
                      type="button"
                      className="btn btn-icon btn-danger"
                      onClick={() => onRequestDeleteStep(i)}
                      aria-label={`Delete step ${i + 1}`}
                      title="Delete step"
                    >
                      <IconTrash />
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

      <form className="field-group" onSubmit={handleAddStepSubmit}>
        <span className="section-title">Add step</span>
        <div className="field-group">
          <label className="sr-only" htmlFor="new-step-verb">
            Step verb
          </label>
          <select
            id="new-step-verb"
            className="select mono"
            value={newVerb}
            onChange={e => {
              setNewVerb(e.target.value as RoutineVerb);
              setNewTarget('');
              setNewExtra('');
            }}
            data-testid="new-step-verb"
          >
            {ROUTINE_VERBS.map(v => (
              <option key={v} value={v}>
                {v}
              </option>
            ))}
          </select>
        </div>

        {isCompoundVerb(newVerb) ? (
          <div className="compound-draft">
            {branches.map((br, bi) => (
              <div key={bi} className="branch-draft-item">
                <div className="branch-draft-row">
                  <select
                    aria-label={`Branch ${bi + 1} verb`}
                    className="select mono"
                    value={br.verb}
                    onChange={e => {
                      const next = branches.slice();
                      next[bi] = {
                        verb: e.target.value as LeafRoutineVerb,
                        target: '',
                        extra: '',
                      };
                      setBranches(next);
                    }}
                  >
                    {LEAF_ROUTINE_VERBS.map(v => (
                      <option key={v} value={v}>
                        {v}
                      </option>
                    ))}
                  </select>
                  <input
                    aria-label={`Branch ${bi + 1} target`}
                    className="input mono"
                    type="text"
                    list={datalistForVerb(br.verb)}
                    placeholder={defaultTargetForLeaf(br.verb)}
                    value={br.target}
                    onChange={e => {
                      const next = branches.slice();
                      next[bi] = {...next[bi], target: e.target.value};
                      setBranches(next);
                    }}
                  />
                  {branches.length > 2 && (
                    <button
                      type="button"
                      className="btn btn-icon btn-danger"
                      aria-label={`Remove branch ${bi + 1}`}
                      onClick={() =>
                        setBranches(prev => prev.filter((_, idx) => idx !== bi))
                      }
                    >
                      <IconTrash size={14} />
                    </button>
                  )}
                </div>
                {br.verb === 'do' && (
                  <div className="branch-extra-row">
                    <label
                      className="branch-extra-label"
                      htmlFor={`new-branch-${bi}-timeout`}
                    >
                      timeout (s)
                    </label>
                    <input
                      id={`new-branch-${bi}-timeout`}
                      aria-label={`Branch ${bi + 1} timeout (s)`}
                      className="input mono"
                      type="number"
                      step="0.1"
                      min="0.01"
                      placeholder="Default"
                      value={br.extra}
                      onChange={e => {
                        const next = branches.slice();
                        next[bi] = {...next[bi], extra: e.target.value};
                        setBranches(next);
                      }}
                    />
                  </div>
                )}
                {br.verb === 'follow' && (
                  <div className="branch-extra-row">
                    <label
                      className="branch-extra-label"
                      htmlFor={`new-branch-${bi}-split`}
                    >
                      split
                    </label>
                    <input
                      id={`new-branch-${bi}-split`}
                      aria-label={`Branch ${bi + 1} split index`}
                      className="input mono"
                      type="number"
                      step="1"
                      min="0"
                      placeholder="Whole"
                      value={br.extra}
                      onChange={e => {
                        const next = branches.slice();
                        next[bi] = {...next[bi], extra: e.target.value};
                        setBranches(next);
                      }}
                    />
                  </div>
                )}
              </div>
            ))}
            {branches.length < MAX_COMPOUND_BRANCHES && (
              <button
                type="button"
                className="btn btn-compact"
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
            <div className="field-group">
              <label className="sr-only" htmlFor="new-step-arg">
                Step target
              </label>
              <input
                id="new-step-arg"
                className="input mono"
                type="text"
                list={datalistForVerb(newVerb)}
                placeholder={defaultTargetForLeaf(newVerb)}
                value={newTarget}
                onChange={e => setNewTarget(e.target.value)}
                data-testid="new-step-arg"
              />
            </div>
            {newVerb === 'do' && (
              <div className="field-group">
                <label className="field-label" htmlFor="new-step-timeout">
                  <span>Optional timeout</span>
                  <span className="field-unit">s</span>
                </label>
                <input
                  id="new-step-timeout"
                  className="input mono"
                  type="number"
                  step="0.1"
                  min="0.01"
                  placeholder="Default"
                  value={newExtra}
                  onChange={e => setNewExtra(e.target.value)}
                />
              </div>
            )}
            {newVerb === 'follow' && (
              <div className="field-group">
                <label className="field-label" htmlFor="new-step-split">
                  <span>Optional split index</span>
                </label>
                <input
                  id="new-step-split"
                  className="input mono"
                  type="number"
                  step="1"
                  min="0"
                  placeholder="Whole trajectory"
                  value={newExtra}
                  onChange={e => setNewExtra(e.target.value)}
                />
              </div>
            )}
          </>
        )}

        <button type="submit" className="btn" data-testid="append-step-button">
          <IconPlus />
          <span>Append step</span>
        </button>
      </form>
    </>
  );
};
