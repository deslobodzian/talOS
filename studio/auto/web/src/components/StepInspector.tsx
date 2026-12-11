// Right Inspector — Structured Routine Step Editor supporting all leaf verbs
// (`mpcc`, `follow [split]`, `drive_to`, `wait`, `do [timeout]`, `start`,
// `stop`) and compound verbs (`parallel`, `deadline`, `race`) with real
// target pickers, inline branch timeout/split controls, and controlled draft
// state so clearing a target never unmounts inputs or steals focus.

import React, {useEffect, useRef, useState} from 'react';
import {
  actionKindLabel,
  actionKindTone,
  effectiveActionRequirements,
} from '../action_catalog';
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
  ProjectPathEntry,
  RoutineEvaluateSuccessResponse,
  RoutineValidateResponse,
} from '../types';
import {IconPlus, IconTrash} from './Icons';

export interface StepInspectorProps {
  stepIndex: number;
  rawStep: string;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  poses: NamedPose[];
  actions: ActionSummary[];
  subsystems: string[];
  onUpdateStep: (index: number, nextValue: string) => void;
}

export interface LeafBranchDraft {
  verb: LeafRoutineVerb;
  target: string;
  timeout: string;
  split: string;
}

export interface StepDraft {
  verb: RoutineVerb;
  target: string;
  timeout: string;
  split: string;
  branches: LeafBranchDraft[];
}

export interface DefaultTargetContext {
  paths: readonly ProjectPathEntry[];
  poses: readonly NamedPose[];
  actions: readonly ActionSummary[];
  subsystems: readonly string[];
}

function isLeafVerb(token: string): token is LeafRoutineVerb {
  return (LEAF_ROUTINE_VERBS as readonly string[]).includes(token);
}

export function defaultTargetForVerb(
  v: LeafRoutineVerb,
  ctx: DefaultTargetContext,
): string {
  if (v === 'mpcc' || v === 'follow') {
    return ctx.paths[0]?.spec.name ?? 'auto_path';
  }
  if (v === 'drive_to') {
    return ctx.poses[0]?.name ?? 'start_center';
  }
  if (v === 'wait') return '0.5';
  if (v === 'stop') {
    return ctx.subsystems[0] ?? ctx.actions[0]?.name ?? 'intake';
  }
  return ctx.actions[0]?.name ?? 'intake_on';
}

function areVerbsTargetCompatible(
  prevVerb: RoutineVerb,
  nextVerb: LeafRoutineVerb,
): boolean {
  if (
    (prevVerb === 'mpcc' || prevVerb === 'follow') &&
    (nextVerb === 'mpcc' || nextVerb === 'follow')
  ) {
    return true;
  }
  if (
    (prevVerb === 'do' || prevVerb === 'start') &&
    (nextVerb === 'do' || nextVerb === 'start')
  ) {
    return true;
  }
  return prevVerb === nextVerb;
}

export function parseLeafDraft(raw: string): LeafBranchDraft {
  const trimmed = raw.trim();
  const parts = trimmed ? trimmed.split(/\s+/) : [];
  const verbTok = parts[0] ?? '';
  if (!isLeafVerb(verbTok)) {
    return {verb: 'mpcc', target: trimmed, timeout: '', split: ''};
  }
  const target = parts[1] ?? '';
  let timeout = '';
  let split = '';
  if (verbTok === 'do' && parts[2] === 'timeout') {
    timeout = parts[3] ?? '';
  } else if (verbTok === 'follow' && parts[2] === 'split') {
    split = parts[3] ?? '';
  }
  return {verb: verbTok, target, timeout, split};
}

export function parseStepDraft(raw: string): StepDraft {
  const trimmed = raw.trim();
  const wsIdx = trimmed.search(/\s/);
  const verbTok = wsIdx === -1 ? trimmed : trimmed.slice(0, wsIdx);
  const rest = wsIdx === -1 ? '' : trimmed.slice(wsIdx).trim();

  if (isCompoundVerb(verbTok)) {
    const rawBranches = rest ? rest.split('&') : ['', ''];
    const branches = rawBranches.map(b => parseLeafDraft(b));
    while (branches.length < 2) {
      branches.push({verb: 'do', target: '', timeout: '', split: ''});
    }
    return {verb: verbTok, target: '', timeout: '', split: '', branches};
  }

  if (isLeafVerb(verbTok)) {
    const leaf = parseLeafDraft(trimmed);
    return {
      verb: leaf.verb,
      target: leaf.target,
      timeout: leaf.timeout,
      split: leaf.split,
      branches: [],
    };
  }

  return {verb: 'mpcc', target: trimmed, timeout: '', split: '', branches: []};
}

export function formatLeafDraftStep(leaf: LeafBranchDraft): string {
  const cleanTarget = leaf.target.trim();
  if (!cleanTarget) return leaf.verb;
  if (leaf.verb === 'do' && leaf.timeout.trim()) {
    return `do ${cleanTarget} timeout ${leaf.timeout.trim()}`;
  }
  if (leaf.verb === 'follow' && leaf.split.trim()) {
    return `follow ${cleanTarget} split ${leaf.split.trim()}`;
  }
  return `${leaf.verb} ${cleanTarget}`;
}

export function formatStepDraft(draft: StepDraft): string {
  if (isCompoundVerb(draft.verb)) {
    return `${draft.verb} ${draft.branches.map(formatLeafDraftStep).join(' & ')}`;
  }
  return formatLeafDraftStep({
    verb: draft.verb,
    target: draft.target,
    timeout: draft.timeout,
    split: draft.split,
  });
}

export function switchStepDraftVerb(
  prev: StepDraft,
  nextVerb: RoutineVerb,
  ctx: DefaultTargetContext,
): StepDraft {
  if (isCompoundVerb(nextVerb)) {
    const branches: LeafBranchDraft[] =
      prev.branches.length >= 2
        ? prev.branches.map(b => ({...b}))
        : [
            {
              verb: 'mpcc',
              target: defaultTargetForVerb('mpcc', ctx),
              timeout: '',
              split: '',
            },
            {
              verb: 'do',
              target: defaultTargetForVerb('do', ctx),
              timeout: '',
              split: '',
            },
          ];
    return {verb: nextVerb, target: '', timeout: '', split: '', branches};
  }
  const keepTarget =
    areVerbsTargetCompatible(prev.verb, nextVerb) && prev.target.trim().length > 0;
  return {
    verb: nextVerb,
    target: keepTarget ? prev.target.trim() : defaultTargetForVerb(nextVerb, ctx),
    timeout: prev.verb === nextVerb ? prev.timeout : '',
    split: prev.verb === nextVerb ? prev.split : '',
    branches: [],
  };
}

export function switchBranchDraftVerb(
  prev: LeafBranchDraft,
  nextVerb: LeafRoutineVerb,
  ctx: DefaultTargetContext,
): LeafBranchDraft {
  const keepTarget =
    areVerbsTargetCompatible(prev.verb, nextVerb) && prev.target.trim().length > 0;
  return {
    verb: nextVerb,
    target: keepTarget ? prev.target.trim() : defaultTargetForVerb(nextVerb, ctx),
    timeout: prev.verb === nextVerb ? prev.timeout : '',
    split: prev.verb === nextVerb ? prev.split : '',
  };
}

export const StepInspector: React.FC<StepInspectorProps> = ({
  stepIndex,
  rawStep,
  routineValidation,
  routineEval,
  paths,
  poses,
  actions,
  subsystems,
  onUpdateStep,
}) => {
  const [draft, setDraft] = useState<StepDraft>(() => parseStepDraft(rawStep));
  const prevIndexRef = useRef(stepIndex);
  const lastEmittedRef = useRef(rawStep);

  useEffect(() => {
    if (stepIndex !== prevIndexRef.current || rawStep !== lastEmittedRef.current) {
      prevIndexRef.current = stepIndex;
      lastEmittedRef.current = rawStep;
      setDraft(parseStepDraft(rawStep));
    }
  }, [rawStep, stepIndex]);

  const targetCtx: DefaultTargetContext = {paths, poses, actions, subsystems};

  const commitDraft = (nextDraft: StepDraft) => {
    setDraft(nextDraft);
    const nextRaw = formatStepDraft(nextDraft);
    lastEmittedRef.current = nextRaw;
    onUpdateStep(stepIndex, nextRaw);
  };

  const stepErr = routineValidation?.errors.find(
    e => e.step_index === stepIndex,
  );
  const stepWarns = (routineValidation?.warnings ?? []).filter(
    w => w.step_index === stepIndex,
  );
  const timing = routineEval?.step_timings.find(
    t => t.step_index === stepIndex,
  );

  const listIdFor = (v: LeafRoutineVerb): string | undefined => {
    if (v === 'mpcc' || v === 'follow') return 'insp-paths-list';
    if (v === 'drive_to') return 'insp-poses-list';
    if (v === 'do' || v === 'start') return 'insp-actions-list';
    if (v === 'stop') return 'insp-stop-list';
    return undefined;
  };

  const renderActionRequirements = (verb: LeafRoutineVerb, target: string) => {
    if (verb !== 'do' && verb !== 'start') return null;
    const matched = actions.find(a => a.name === target.trim());
    if (!matched) return null;
    const reqs = effectiveActionRequirements(matched);
    return (
      <div
        className="action-req-row"
        data-testid={`step-action-reqs-${matched.name}`}
      >
        <span
          className="status-tag"
          data-tone={actionKindTone(matched.kind)}
        >
          {actionKindLabel(matched.kind)}
        </span>
        {reqs.length > 0 && (
          <>
            <span className="action-req-label">Requires</span>
            {reqs.map(req => (
              <span key={req} className="req-tag mono">
                {req}
              </span>
            ))}
          </>
        )}
      </div>
    );
  };

  const updateBranch = (
    branchIdx: number,
    updater: (cur: LeafBranchDraft) => LeafBranchDraft,
  ) => {
    const nextBranches = draft.branches.slice();
    const cur = nextBranches[branchIdx];
    if (!cur) return;
    nextBranches[branchIdx] = updater(cur);
    commitDraft({...draft, branches: nextBranches});
  };

  return (
    <>
      <datalist id="insp-paths-list">
        {paths.map(p => (
          <option key={p.file_path} value={p.spec.name} />
        ))}
      </datalist>
      <datalist id="insp-poses-list">
        {poses.map(p => (
          <option key={p.name} value={p.name} />
        ))}
      </datalist>
      <datalist id="insp-actions-list">
        {actions.map(a => (
          <option key={a.name} value={a.name} />
        ))}
      </datalist>
      <datalist id="insp-stop-list">
        {actions.map(a => (
          <option key={`a-${a.name}`} value={a.name} />
        ))}
        {subsystems.map(s => (
          <option key={`s-${s}`} value={s} />
        ))}
        {subsystems.map(s => (
          <option key={`sa-${s}`} value={`${s}:auto`} />
        ))}
      </datalist>

      {timing && (
        <div className="notice-box mono">
          Window {timing.t_start_s.toFixed(2)}–{timing.t_end_s.toFixed(2)} s ·
          Δt = {timing.duration_s.toFixed(2)} s
          {timing.estimated ? ' (est.)' : ''}
        </div>
      )}

      <div className="field-group">
        <label className="field-label" htmlFor="step-verb">
          <span>Verb</span>
        </label>
        <select
          id="step-verb"
          className="select mono"
          value={draft.verb}
          onChange={e =>
            commitDraft(
              switchStepDraftVerb(
                draft,
                e.target.value as RoutineVerb,
                targetCtx,
              ),
            )
          }
        >
          {ROUTINE_VERBS.map(v => (
            <option key={v} value={v}>
              {v}
            </option>
          ))}
        </select>
      </div>

      {isCompoundVerb(draft.verb) ? (
        <div className="field-group">
          <span className="section-title">
            Branches ({draft.branches.length})
          </span>
          {draft.branches.map((br, bi) => (
            <div key={bi} className="branch-draft-item">
              <div className="branch-draft-row">
                <select
                  aria-label={`Edit branch ${bi + 1} verb`}
                  className="select mono"
                  value={br.verb}
                  onChange={e =>
                    updateBranch(bi, cur =>
                      switchBranchDraftVerb(
                        cur,
                        e.target.value as LeafRoutineVerb,
                        targetCtx,
                      ),
                    )
                  }
                >
                  {LEAF_ROUTINE_VERBS.map(v => (
                    <option key={v} value={v}>
                      {v}
                    </option>
                  ))}
                </select>
                <input
                  aria-label={`Edit branch ${bi + 1} target`}
                  className="input mono"
                  type="text"
                  list={listIdFor(br.verb)}
                  placeholder={defaultTargetForVerb(br.verb, targetCtx)}
                  value={br.target}
                  onChange={e =>
                    updateBranch(bi, cur => ({...cur, target: e.target.value}))
                  }
                />
                {draft.branches.length > 2 && (
                  <button
                    type="button"
                    className="btn btn-icon btn-danger"
                    aria-label={`Remove branch ${bi + 1}`}
                    onClick={() =>
                      commitDraft({
                        ...draft,
                        branches: draft.branches.filter((_, idx) => idx !== bi),
                      })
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
                    htmlFor={`insp-branch-${bi}-timeout`}
                  >
                    timeout (s)
                  </label>
                  <input
                    id={`insp-branch-${bi}-timeout`}
                    aria-label={`Edit branch ${bi + 1} timeout (s)`}
                    className="input mono"
                    type="number"
                    step="0.1"
                    min="0.01"
                    placeholder="Default"
                    value={br.timeout}
                    onChange={e =>
                      updateBranch(bi, cur => ({
                        ...cur,
                        timeout: e.target.value,
                      }))
                    }
                  />
                </div>
              )}
              {br.verb === 'follow' && (
                <div className="branch-extra-row">
                  <label
                    className="branch-extra-label"
                    htmlFor={`insp-branch-${bi}-split`}
                  >
                    split
                  </label>
                  <input
                    id={`insp-branch-${bi}-split`}
                    aria-label={`Edit branch ${bi + 1} split index`}
                    className="input mono"
                    type="number"
                    step="1"
                    min="0"
                    placeholder="Whole"
                    value={br.split}
                    onChange={e =>
                      updateBranch(bi, cur => ({
                        ...cur,
                        split: e.target.value,
                      }))
                    }
                  />
                </div>
              )}
              {renderActionRequirements(br.verb, br.target)}
            </div>
          ))}
          {draft.branches.length < MAX_COMPOUND_BRANCHES && (
            <button
              type="button"
              className="btn btn-compact"
              onClick={() =>
                commitDraft({
                  ...draft,
                  branches: [
                    ...draft.branches,
                    {
                      verb: 'do',
                      target: defaultTargetForVerb('do', targetCtx),
                      timeout: '',
                      split: '',
                    },
                  ],
                })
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
            <label className="field-label" htmlFor="step-target">
              <span>Target</span>
              {draft.verb === 'wait' && <span className="field-unit">s</span>}
            </label>
            <input
              id="step-target"
              className="input mono"
              type="text"
              list={listIdFor(draft.verb)}
              placeholder={defaultTargetForVerb(draft.verb, targetCtx)}
              value={draft.target}
              onChange={e => commitDraft({...draft, target: e.target.value})}
            />
            {renderActionRequirements(draft.verb, draft.target)}
          </div>

          {draft.verb === 'do' && (
            <div className="field-group">
              <label className="field-label" htmlFor="step-timeout">
                <span>Timeout</span>
                <span className="field-unit">s</span>
              </label>
              <input
                id="step-timeout"
                className="input mono"
                type="number"
                step="0.1"
                min="0.01"
                placeholder="Default"
                value={draft.timeout}
                onChange={e => commitDraft({...draft, timeout: e.target.value})}
              />
            </div>
          )}

          {draft.verb === 'follow' && (
            <div className="field-group">
              <label className="field-label" htmlFor="step-split">
                <span>Split index</span>
              </label>
              <input
                id="step-split"
                className="input mono"
                type="number"
                step="1"
                min="0"
                placeholder="Whole trajectory"
                value={draft.split}
                onChange={e => commitDraft({...draft, split: e.target.value})}
              />
            </div>
          )}
        </>
      )}

      <div className="field-group">
        <label className="field-label" htmlFor="step-raw">
          <span>Raw step expression</span>
        </label>
        <input
          id="step-raw"
          className="input mono"
          type="text"
          value={rawStep}
          onChange={e => onUpdateStep(stepIndex, e.target.value)}
        />
      </div>

      {stepErr && (
        <div className="notice-box" data-tone="error" role="alert">
          {stepErr.message}
        </div>
      )}
      {stepWarns.map((w, wi) => (
        <div key={wi} className="notice-box" data-tone="warn">
          {w.message}
        </div>
      ))}
    </>
  );
};
