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
import {getVerbMetadata, isUntimedStep} from '../step_labels';
import type {
  ActionSummary,
  NamedPose,
  ProjectPathEntry,
  RoutineEvaluateSuccessResponse,
  RoutineValidateResponse,
} from '../types';
import {NumberField, TextField} from './FormFields';
import {IconChevronDown, IconPlus, IconTrash} from './Icons';

export function routineDatalistIdFor(
  prefix: string,
  verb: LeafRoutineVerb,
): string | undefined {
  if (verb === 'mpcc' || verb === 'follow') return `${prefix}-paths-list`;
  if (verb === 'drive_to') return `${prefix}-poses-list`;
  if (verb === 'do' || verb === 'start') return `${prefix}-actions-list`;
  if (verb === 'stop') return `${prefix}-stop-list`;
  return undefined;
}

export const RoutineDatalists: React.FC<{
  idPrefix: string;
  paths: readonly ProjectPathEntry[];
  poses: readonly NamedPose[];
  actions: readonly ActionSummary[];
  subsystems: readonly string[];
  includeActionLabels?: boolean;
}> = ({idPrefix, paths, poses, actions, subsystems, includeActionLabels}) => (
  <>
    <datalist id={`${idPrefix}-paths-list`}>
      {paths.map(p => (
        <option key={p.file_path} value={p.spec.name} />
      ))}
    </datalist>
    <datalist id={`${idPrefix}-poses-list`}>
      {poses.map(p => (
        <option key={p.name} value={p.name} />
      ))}
    </datalist>
    <datalist id={`${idPrefix}-actions-list`}>
      {actions.map(a => (
        <option
          key={a.name}
          value={a.name}
          label={
            includeActionLabels
              ? `${a.kind.toUpperCase()} · ${a.summary}`
              : undefined
          }
        />
      ))}
    </datalist>
    <datalist id={`${idPrefix}-stop-list`}>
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
  </>
);

export const BranchDraftRow: React.FC<{
  index: number;
  verb: LeafRoutineVerb;
  target: string;
  extra: string;
  placeholder: string;
  listId?: string;
  canRemove: boolean;
  disabled?: boolean;
  idPrefix: string;
  ariaPrefix: string;
  onVerbChange: (verb: LeafRoutineVerb) => void;
  onTargetChange: (target: string) => void;
  onExtraChange: (extra: string) => void;
  onRemove: () => void;
  children?: React.ReactNode;
}> = ({
  index,
  verb,
  target,
  extra,
  placeholder,
  listId,
  canRemove,
  disabled = false,
  idPrefix,
  ariaPrefix,
  onVerbChange,
  onTargetChange,
  onExtraChange,
  onRemove,
  children,
}) => (
  <div className="branch-draft-item">
    <div className="branch-draft-head">
      <select
        aria-label={`${ariaPrefix} ${index + 1} verb`}
        className="select"
        value={verb}
        disabled={disabled}
        onChange={e => onVerbChange(e.target.value as LeafRoutineVerb)}
      >
        {LEAF_ROUTINE_VERBS.map(v => (
          <option key={v} value={v}>
            {getVerbMetadata(v).title}
          </option>
        ))}
      </select>
      {canRemove && (
        <button
          type="button"
          className="btn btn-icon btn-danger"
          disabled={disabled}
          aria-label={`Remove branch ${index + 1}`}
          onClick={onRemove}
        >
          <IconTrash size={14} />
        </button>
      )}
    </div>
    <input
      aria-label={`${ariaPrefix} ${index + 1} target`}
      className="input mono"
      type="text"
      list={listId}
      placeholder={placeholder}
      value={target}
      disabled={disabled}
      onChange={e => onTargetChange(e.target.value)}
    />
    {verb === 'do' && (
      <div className="branch-extra-row">
        <label
          className="branch-extra-label"
          htmlFor={`${idPrefix}-${index}-timeout`}
        >
          timeout (s)
        </label>
        <input
          id={`${idPrefix}-${index}-timeout`}
          aria-label={`${ariaPrefix} ${index + 1} timeout (s)`}
          className="input mono"
          type="number"
          step="0.1"
          min="0.01"
          placeholder="Default"
          value={extra}
          disabled={disabled}
          onChange={e => onExtraChange(e.target.value)}
        />
      </div>
    )}
    {verb === 'follow' && (
      <div className="branch-extra-row">
        <label
          className="branch-extra-label"
          htmlFor={`${idPrefix}-${index}-split`}
        >
          split
        </label>
        <input
          id={`${idPrefix}-${index}-split`}
          aria-label={`${ariaPrefix} ${index + 1} split index`}
          className="input mono"
          type="number"
          step="1"
          min="0"
          placeholder="Whole"
          value={extra}
          disabled={disabled}
          onChange={e => onExtraChange(e.target.value)}
        />
      </div>
    )}
    {children}
  </div>
);

export interface StepInspectorProps {
  stepIndex: number;
  rawStep: string;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  poses: NamedPose[];
  actions: ActionSummary[];
  subsystems: string[];
  isViewerMode?: boolean;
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
  isUnknown?: boolean;
  rawUnknown?: string;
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

  return {
    verb: 'mpcc',
    target: '',
    timeout: '',
    split: '',
    branches: [],
    isUnknown: true,
    rawUnknown: trimmed,
  };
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
  if (draft.isUnknown && draft.rawUnknown !== undefined) {
    return draft.rawUnknown;
  }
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
    !prev.isUnknown &&
    areVerbsTargetCompatible(prev.verb, nextVerb) &&
    prev.target.trim().length > 0;
  return {
    verb: nextVerb,
    target: keepTarget ? prev.target.trim() : defaultTargetForVerb(nextVerb, ctx),
    timeout: !prev.isUnknown && prev.verb === nextVerb ? prev.timeout : '',
    split: !prev.isUnknown && prev.verb === nextVerb ? prev.split : '',
    branches: [],
    isUnknown: false,
    rawUnknown: undefined,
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
  isViewerMode = false,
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

  const listIdFor = (v: LeafRoutineVerb) => routineDatalistIdFor('insp', v);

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

  const verbMeta = getVerbMetadata(draft.verb);

  return (
    <>
      <RoutineDatalists
        idPrefix="insp"
        paths={paths}
        poses={poses}
        actions={actions}
        subsystems={subsystems}
      />

      {timing && (
        <div className="notice-box mono">
          {isUntimedStep(timing)
            ? `Starts at ${timing.t_start_s.toFixed(2)} s and runs until it is done`
            : `Runs ${timing.t_start_s.toFixed(2)}–${timing.t_end_s.toFixed(2)} s · ${timing.duration_s.toFixed(2)} s${timing.estimated ? ' (est.)' : ''}`}
        </div>
      )}

      <div className="field-group">
        <label className="field-label" htmlFor="step-verb">
          <span>Step type</span>
        </label>
        <select
          id="step-verb"
          className="select"
          value={draft.isUnknown ? '__unknown__' : draft.verb}
          disabled={isViewerMode}
          aria-describedby="step-verb-hint"
          onChange={e => {
            const nextVal = e.target.value;
            if (nextVal === '__unknown__') return;
            commitDraft(
              switchStepDraftVerb(
                draft,
                nextVal as RoutineVerb,
                targetCtx,
              ),
            );
          }}
        >
          {draft.isUnknown && (
            <option value="__unknown__" disabled>
              Unrecognized syntax
            </option>
          )}
          {ROUTINE_VERBS.map(v => (
            <option key={v} value={v}>
              {getVerbMetadata(v).title}
            </option>
          ))}
        </select>
        <p id="step-verb-hint" className="field-hint">
          {draft.isUnknown
            ? 'Unrecognized step verb. Edit the raw TOML expression below or pick a step type above.'
            : verbMeta.hint}
        </p>
      </div>

      {draft.isUnknown ? (
        <div
          className="notice-box"
          data-tone="warn"
          data-testid="step-unknown-notice"
        >
          Raw step <span className="mono">{rawStep || '(empty)'}</span> does not
          match a known verb. Edit it in Raw TOML below or choose a step type to
          replace it.
        </div>
      ) : isCompoundVerb(draft.verb) ? (
        <div className="field-group">
          <h3 className="section-title">
            Branches ({draft.branches.length})
          </h3>
          {draft.branches.map((br, bi) => (
            <BranchDraftRow
              key={bi}
              index={bi}
              verb={br.verb}
              target={br.target}
              extra={br.verb === 'do' ? br.timeout : br.split}
              placeholder={defaultTargetForVerb(br.verb, targetCtx)}
              listId={listIdFor(br.verb)}
              canRemove={draft.branches.length > 2}
              disabled={isViewerMode}
              idPrefix="insp-branch"
              ariaPrefix="Edit branch"
              onVerbChange={nextVerb =>
                updateBranch(bi, cur =>
                  switchBranchDraftVerb(cur, nextVerb, targetCtx),
                )
              }
              onTargetChange={target =>
                updateBranch(bi, cur => ({...cur, target}))
              }
              onExtraChange={extra =>
                updateBranch(bi, cur =>
                  cur.verb === 'do'
                    ? {...cur, timeout: extra}
                    : {...cur, split: extra},
                )
              }
              onRemove={() =>
                commitDraft({
                  ...draft,
                  branches: draft.branches.filter((_, idx) => idx !== bi),
                })
              }
            >
              {renderActionRequirements(br.verb, br.target)}
            </BranchDraftRow>
          ))}
          {draft.branches.length < MAX_COMPOUND_BRANCHES && (
            <button
              type="button"
              className="btn btn-compact"
              disabled={isViewerMode}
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
          <TextField
            id="step-target"
            label={verbMeta.targetLabel}
            unit={draft.verb === 'wait' ? 's' : undefined}
            hint={verbMeta.targetHint}
            list={listIdFor(draft.verb)}
            placeholder={defaultTargetForVerb(draft.verb, targetCtx)}
            value={draft.target}
            disabled={isViewerMode}
            onChange={target => commitDraft({...draft, target})}
          >
            {renderActionRequirements(draft.verb, draft.target)}
          </TextField>

          {draft.verb === 'do' && (
            <NumberField
              id="step-timeout"
              label="Max timeout"
              unit="s"
              hint="Stops waiting if the action runs longer than this limit."
              step="0.1"
              min="0.01"
              placeholder="Action default"
              value={draft.timeout}
              disabled={isViewerMode}
              onRawChange={timeout => commitDraft({...draft, timeout})}
            />
          )}

          {draft.verb === 'follow' && (
            <NumberField
              id="step-split"
              label="Split index"
              hint="Leave blank to follow the entire Choreo trajectory."
              step="1"
              min="0"
              placeholder="Whole trajectory"
              value={draft.split}
              disabled={isViewerMode}
              onRawChange={split => commitDraft({...draft, split})}
            />
          )}
        </>
      )}

      <details
        className="collapsible-box dyn-disclosure"
        open={draft.isUnknown ? true : undefined}
        data-testid="raw-step-disclosure"
      >
        <summary className="collapsible-toggle">
          <span className="section-title">Advanced: Raw TOML expression</span>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={15} />
          </span>
        </summary>
        <div className="collapsible-body">
          <TextField
            id="step-raw"
            label="Raw step expression"
            hint="Direct autonomous.toml syntax. Edits sync with the fields above."
            value={rawStep}
            disabled={isViewerMode}
            onChange={val => onUpdateStep(stepIndex, val)}
          />
        </div>
      </details>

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
