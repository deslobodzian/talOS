// Right Inspector — Structured Routine Step Editor supporting all leaf verbs
// (`mpcc`, `follow [split]`, `drive_to`, `wait`, `do [timeout]`, `start`,
// `stop`) and compound verbs (`parallel`, `deadline`, `race`) with real
// target pickers and free-entry action naming.

import React from 'react';
import {
  isCompoundVerb,
  LEAF_ROUTINE_VERBS,
  MAX_COMPOUND_BRANCHES,
  parseRoutineStep,
  ROUTINE_VERBS,
  type LeafRoutineVerb,
  type ParsedRoutineStep,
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

function formatLeaf(
  verb: LeafRoutineVerb,
  target: string,
  extra?: {timeout?: string; split?: string},
): string {
  const cleanTarget = target.trim();
  if (!cleanTarget) return verb;
  if (verb === 'do' && extra?.timeout?.trim()) {
    return `do ${cleanTarget} timeout ${extra.timeout.trim()}`;
  }
  if (verb === 'follow' && extra?.split?.trim()) {
    return `follow ${cleanTarget} split ${extra.split.trim()}`;
  }
  return `${verb} ${cleanTarget}`;
}

function formatParsedBranch(br: ParsedRoutineStep): string {
  if (br.verb === 'do' && br.timeout_s !== undefined) {
    return `do ${br.target} timeout ${br.timeout_s}`;
  }
  if (br.verb === 'follow' && br.split_index !== undefined) {
    return `follow ${br.target} split ${br.split_index}`;
  }
  if (br.verb === 'stop' && br.source !== undefined) {
    return `stop ${br.target}:${br.source}`;
  }
  return `${br.verb} ${br.target || br.arg}`.trim();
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
  const parsed = parseRoutineStep(rawStep);
  const verb: RoutineVerb = parsed?.verb ?? 'mpcc';
  const stepErr = routineValidation?.errors.find(
    e => e.step_index === stepIndex,
  );
  const stepWarns = (routineValidation?.warnings ?? []).filter(
    w => w.step_index === stepIndex,
  );
  const timing = routineEval?.step_timings.find(
    t => t.step_index === stepIndex,
  );

  const defaultTarget = (v: LeafRoutineVerb): string => {
    if (v === 'mpcc' || v === 'follow') return paths[0]?.spec.name ?? 'auto_path';
    if (v === 'drive_to') return poses[0]?.name ?? 'start_center';
    if (v === 'wait') return '0.25';
    return actions[0]?.name ?? subsystems[0] ?? 'intake_on';
  };

  const listIdFor = (v: LeafRoutineVerb): string | undefined => {
    if (v === 'mpcc' || v === 'follow') return 'insp-paths-list';
    if (v === 'drive_to') return 'insp-poses-list';
    if (v === 'do' || v === 'start') return 'insp-actions-list';
    if (v === 'stop') return 'insp-stop-list';
    return undefined;
  };

  const handleVerbChange = (nextVerb: RoutineVerb) => {
    if (isCompoundVerb(nextVerb)) {
      const existing =
        parsed?.branches && parsed.branches.length >= 2
          ? parsed.branches.map(formatParsedBranch)
          : [
              `mpcc ${defaultTarget('mpcc')}`,
              `do ${defaultTarget('do')}`,
            ];
      onUpdateStep(stepIndex, `${nextVerb} ${existing.join(' & ')}`);
      return;
    }
    const target =
      parsed && !isCompoundVerb(parsed.verb) && parsed.target
        ? parsed.target
        : defaultTarget(nextVerb);
    onUpdateStep(stepIndex, `${nextVerb} ${target}`);
  };

  const updateBranch = (
    branchIdx: number,
    nextBranchStr: string,
    existingBranches: readonly ParsedRoutineStep[],
  ) => {
    const strings = existingBranches.map(formatParsedBranch);
    strings[branchIdx] = nextBranchStr;
    onUpdateStep(stepIndex, `${verb} ${strings.join(' & ')}`);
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
          value={verb}
          onChange={e => handleVerbChange(e.target.value as RoutineVerb)}
        >
          {ROUTINE_VERBS.map(v => (
            <option key={v} value={v}>
              {v}
            </option>
          ))}
        </select>
      </div>

      {parsed && isCompoundVerb(parsed.verb) && parsed.branches ? (
        <div className="field-group">
          <span className="section-title">
            Branches ({parsed.branches.length})
          </span>
          {parsed.branches.map((br, bi) => {
            const brVerb = br.verb as LeafRoutineVerb;
            const brTarget = br.source ? `${br.target}:${br.source}` : br.target;
            return (
              <div key={bi} className="branch-draft-row">
                <select
                  aria-label={`Edit branch ${bi + 1} verb`}
                  className="select mono"
                  value={brVerb}
                  onChange={e => {
                    const nv = e.target.value as LeafRoutineVerb;
                    updateBranch(
                      bi,
                      `${nv} ${defaultTarget(nv)}`,
                      parsed.branches!,
                    );
                  }}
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
                  list={listIdFor(brVerb)}
                  value={brTarget}
                  onChange={e =>
                    updateBranch(
                      bi,
                      formatLeaf(brVerb, e.target.value, {
                        timeout:
                          br.timeout_s !== undefined ? String(br.timeout_s) : '',
                        split:
                          br.split_index !== undefined
                            ? String(br.split_index)
                            : '',
                      }),
                      parsed.branches!,
                    )
                  }
                />
                {parsed.branches!.length > 2 && (
                  <button
                    type="button"
                    className="btn btn-icon btn-danger"
                    aria-label={`Remove branch ${bi + 1}`}
                    onClick={() => {
                      const next = parsed
                        .branches!.filter((_, idx) => idx !== bi)
                        .map(formatParsedBranch);
                      onUpdateStep(stepIndex, `${verb} ${next.join(' & ')}`);
                    }}
                  >
                    <IconTrash size={14} />
                  </button>
                )}
              </div>
            );
          })}
          {parsed.branches.length < MAX_COMPOUND_BRANCHES && (
            <button
              type="button"
              className="btn btn-compact"
              onClick={() => {
                const next = [
                  ...parsed.branches!.map(formatParsedBranch),
                  `do ${defaultTarget('do')}`,
                ];
                onUpdateStep(stepIndex, `${verb} ${next.join(' & ')}`);
              }}
            >
              <IconPlus size={14} />
              <span>Add branch</span>
            </button>
          )}
        </div>
      ) : (
        parsed &&
        !isCompoundVerb(parsed.verb) && (
          <>
            <div className="field-group">
              <label className="field-label" htmlFor="step-target">
                <span>Target</span>
                {parsed.verb === 'wait' && <span className="field-unit">s</span>}
              </label>
              <input
                id="step-target"
                className="input mono"
                type="text"
                list={listIdFor(parsed.verb)}
                value={
                  parsed.source
                    ? `${parsed.target}:${parsed.source}`
                    : parsed.target
                }
                onChange={e =>
                  onUpdateStep(
                    stepIndex,
                    formatLeaf(parsed.verb as LeafRoutineVerb, e.target.value, {
                      timeout:
                        parsed.timeout_s !== undefined
                          ? String(parsed.timeout_s)
                          : '',
                      split:
                        parsed.split_index !== undefined
                          ? String(parsed.split_index)
                          : '',
                    }),
                  )
                }
              />
            </div>

            {parsed.verb === 'do' && (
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
                  value={parsed.timeout_s ?? ''}
                  onChange={e =>
                    onUpdateStep(
                      stepIndex,
                      formatLeaf('do', parsed.target, {
                        timeout: e.target.value,
                      }),
                    )
                  }
                />
              </div>
            )}

            {parsed.verb === 'follow' && (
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
                  value={parsed.split_index ?? ''}
                  onChange={e =>
                    onUpdateStep(
                      stepIndex,
                      formatLeaf('follow', parsed.target, {
                        split: e.target.value,
                      }),
                    )
                  }
                />
              </div>
            )}
          </>
        )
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
