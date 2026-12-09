// Scannable operational warnings banner surfacing evaluation warnings,
// routine discontinuities, routine eval warnings, and workspace load_warnings.
// Clickable items scrub the ghost to `s_m` or select the affected routine step.

import React, {useState} from 'react';
import type {
  EvaluateSuccessResponse,
  RoutineEvaluateSuccessResponse,
} from '../types';
import {IconAlert} from './Icons';

export interface WarningsPanelProps {
  loadWarnings: readonly string[];
  evaluation: EvaluateSuccessResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  onScrubToS: (s_m: number) => void;
  onSelectStep: (stepIndex: number) => void;
}

interface WarningEntry {
  key: string;
  tone: 'error' | 'warn';
  source: string;
  message: string;
  s_m?: number;
  stepIndex?: number;
}

export const WarningsPanel: React.FC<WarningsPanelProps> = ({
  loadWarnings,
  evaluation,
  routineEval,
  onScrubToS,
  onSelectStep,
}) => {
  const [expanded, setExpanded] = useState(false);

  const items: WarningEntry[] = [];

  loadWarnings.forEach((msg, i) => {
    items.push({
      key: `load-${i}`,
      tone: 'warn',
      source: 'Workspace',
      message: msg,
    });
  });

  (evaluation?.warnings ?? []).forEach((w, i) => {
    items.push({
      key: `eval-${i}-${w.kind}`,
      tone:
        w.kind === 'obstacle_collision' ||
        w.kind === 'wheel_grip_exceeded' ||
        w.kind === 'cycle_over_budget'
          ? 'error'
          : 'warn',
      source: 'Path',
      message: w.message,
      s_m: w.s_m,
    });
  });

  (routineEval?.discontinuities ?? []).forEach((d, i) => {
    items.push({
      key: `disc-${i}-${d.step_index}`,
      tone: 'warn',
      source: `Step #${d.step_index + 1}`,
      message: d.message,
      stepIndex: d.step_index,
    });
  });

  (routineEval?.warnings ?? []).forEach((w, i) => {
    // Avoid duplicating identical path-level messages already surfaced from active path eval.
    if (items.some(existing => existing.message === w.message)) return;
    items.push({
      key: `reval-${i}-${w.kind}`,
      tone:
        w.kind === 'obstacle_collision' || w.kind === 'cycle_over_budget'
          ? 'error'
          : 'warn',
      source:
        w.step_index !== undefined && w.step_index >= 0
          ? `Step #${w.step_index + 1}`
          : 'Routine',
      message: w.message,
      s_m: w.s_m,
      stepIndex:
        w.step_index !== undefined && w.step_index >= 0
          ? w.step_index
          : undefined,
    });
  });

  if (items.length === 0) return null;

  const hasError = items.some(it => it.tone === 'error');
  const visible = expanded ? items : items.slice(0, 2);

  return (
    <section
      className="warnings-bar"
      data-tone={hasError ? 'error' : 'warn'}
      aria-label="Workspace and solver warnings"
      data-testid="warnings-panel"
    >
      <div className="warnings-summary">
        <span className="warnings-lead">
          <IconAlert size={14} />
          <strong>
            {items.length} notice{items.length === 1 ? '' : 's'}
          </strong>
        </span>
        <div className="warnings-chips">
          {visible.map(item => {
            const actionable =
              item.s_m !== undefined || item.stepIndex !== undefined;
            if (actionable) {
              return (
                <button
                  key={item.key}
                  type="button"
                  className="warning-chip"
                  data-tone={item.tone}
                  onClick={() => {
                    if (item.stepIndex !== undefined) {
                      onSelectStep(item.stepIndex);
                    }
                    if (item.s_m !== undefined) {
                      onScrubToS(item.s_m);
                    }
                  }}
                  title="Click to jump to this warning"
                >
                  <span className="mono">{item.source}:</span> {item.message}
                </button>
              );
            }
            return (
              <span
                key={item.key}
                className="warning-chip"
                data-tone={item.tone}
              >
                <span className="mono">{item.source}:</span> {item.message}
              </span>
            );
          })}
        </div>
        {items.length > 2 && (
          <button
            type="button"
            className="btn btn-compact"
            onClick={() => setExpanded(e => !e)}
            data-testid="warnings-expand-toggle"
          >
            {expanded ? 'Show fewer' : `+${items.length - 2} more`}
          </button>
        )}
      </div>
    </section>
  );
};
