// Left Rail — TOML Diff Tab:
//   - Copyable `[subsystem.routine.<name>]` snippet
//   - Comment-preserving unified diff vs. `autonomous.toml`
//   - Save `autonomous.toml` button (opens diff-preview confirmation dialog)

import React, {useState} from 'react';
import type {RoutineValidateResponse} from '../types';
import {IconCopy, IconSave} from './Icons';

export interface TomlTabProps {
  routineValidation: RoutineValidateResponse | null;
  autonomousTomlPath: string;
  isRoutineDirty: boolean;
  isDemo: boolean;
  onSaveRoutine: () => void;
}

export const TomlTab: React.FC<TomlTabProps> = ({
  routineValidation,
  autonomousTomlPath,
  isRoutineDirty,
  isDemo,
  onSaveRoutine,
}) => {
  const [copied, setCopied] = useState(false);

  const handleCopySnippet = async () => {
    const text = routineValidation?.toml_snippet ?? '';
    if (!text) return;
    try {
      await navigator.clipboard.writeText(text);
      setCopied(true);
      setTimeout(() => setCopied(false), 1600);
    } catch {
      // Clipboard may be unavailable in restricted contexts.
    }
  };

  const diffLines = (routineValidation?.unified_diff ?? '').split('\n');
  const saveDisabled =
    isDemo || Boolean(routineValidation && !routineValidation.ok);
  const saveTitle = isDemo
    ? 'Demo mode cannot write autonomous.toml to disk.'
    : routineValidation && !routineValidation.ok
      ? 'Fix routine errors before saving autonomous.toml.'
      : `Preview diff and write ${autonomousTomlPath || 'autonomous.toml'}`;

  return (
    <>
      <div className="section-head">
        <h2 className="section-title">TOML routine snippet</h2>
        <div className="btn-row">
          <button
            type="button"
            className="btn btn-compact"
            onClick={() => void handleCopySnippet()}
            data-testid="copy-toml-button"
          >
            <IconCopy size={14} />
            <span>{copied ? 'Copied' : 'Copy'}</span>
          </button>
          <button
            type="button"
            className={`btn btn-compact ${isRoutineDirty && !saveDisabled ? 'btn-primary' : ''}`}
            disabled={saveDisabled}
            onClick={onSaveRoutine}
            title={saveTitle}
            data-testid="toml-tab-save-button"
          >
            <IconSave size={14} />
            <span>Save</span>
          </button>
        </div>
      </div>
      <pre className="code-block" data-testid="toml-snippet">
        {routineValidation?.toml_snippet ?? '# Select a routine'}
      </pre>

      <div className="section-head">
        <h2 className="section-title">
          Unified diff vs. {autonomousTomlPath || 'autonomous.toml'}
        </h2>
      </div>
      <pre className="code-block" data-testid="toml-diff">
        {diffLines.map((line, i) => {
          const kind = line.startsWith('@@')
            ? 'hunk'
            : line.startsWith('+') && !line.startsWith('+++')
              ? 'add'
              : line.startsWith('-') && !line.startsWith('---')
                ? 'del'
                : 'ctx';
          return (
            <span key={i} className="diff-line" data-kind={kind}>
              {line}
            </span>
          );
        })}
      </pre>
    </>
  );
};
