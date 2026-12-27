// Left Rail — TOML Diff Tab:
//   - Copyable `[subsystem.routine.<name>]` snippet
//   - Comment-preserving unified diff vs. `autonomous.toml`
//   - Save `autonomous.toml` button (opens diff-preview confirmation dialog)

import React, {useEffect, useRef, useState} from 'react';
import type {RoutineValidateResponse} from '../types';
import {IconCopy, IconSave} from './Icons';

const CLIPBOARD_FEEDBACK_MS = 1600;

export interface TomlTabProps {
  routineValidation: RoutineValidateResponse | null;
  autonomousTomlPath: string;
  isRoutineDirty: boolean;
  isDemo: boolean;
  isViewerMode?: boolean;
  onSaveRoutine: () => void;
}

export const TomlTab: React.FC<TomlTabProps> = ({
  routineValidation,
  autonomousTomlPath,
  isRoutineDirty,
  isDemo,
  isViewerMode = false,
  onSaveRoutine,
}) => {
  const [copied, setCopied] = useState(false);
  const copyTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  useEffect(() => {
    return () => {
      if (copyTimerRef.current !== null) clearTimeout(copyTimerRef.current);
    };
  }, []);

  const handleCopySnippet = async () => {
    const text = routineValidation?.toml_snippet ?? '';
    if (!text) return;
    try {
      await navigator.clipboard.writeText(text);
      setCopied(true);
      if (copyTimerRef.current !== null) clearTimeout(copyTimerRef.current);
      copyTimerRef.current = setTimeout(() => {
        copyTimerRef.current = null;
        setCopied(false);
      }, CLIPBOARD_FEEDBACK_MS);
    } catch {
      // Clipboard may be unavailable in restricted contexts.
    }
  };

  const rawDiff = routineValidation?.unified_diff ?? '';
  const hasDiff = rawDiff.trim().length > 0;
  const diffLines = rawDiff.split('\n');
  const saveDisabled =
    isDemo || isViewerMode || Boolean(routineValidation && !routineValidation.ok);
  const saveTitle = isDemo
    ? 'Demo mode cannot write autonomous.toml to disk.'
    : isViewerMode
      ? 'Viewer mode is read-only on narrow screens.'
      : routineValidation && !routineValidation.ok
        ? 'Fix routine errors before saving autonomous.toml.'
        : `Preview diff and write ${autonomousTomlPath || 'autonomous.toml'}`;

  const diffBasename =
    (autonomousTomlPath || 'autonomous.toml').split('/').pop() ??
    'autonomous.toml';

  return (
    <>
      <div className="section-head toml-section-head">
        <h2 className="section-title">TOML snippet</h2>
        <div className="toml-head-actions">
          <button
            type="button"
            className="btn btn-compact"
            onClick={() => void handleCopySnippet()}
            data-testid="copy-toml-button"
          >
            <IconCopy size={13} />
            <span>{copied ? 'Copied' : 'Copy'}</span>
          </button>
          {!isDemo && (
            <button
              type="button"
              className={`btn btn-compact ${isRoutineDirty && !saveDisabled ? 'btn-primary' : ''}`}
              disabled={saveDisabled}
              onClick={onSaveRoutine}
              title={saveTitle}
              data-testid="toml-tab-save-button"
            >
              <IconSave size={13} />
              <span>Save routine</span>
            </button>
          )}
        </div>
      </div>
      <span className="sr-only" role="status" aria-live="polite">
        {copied ? 'Copied TOML snippet to clipboard' : ''}
      </span>
      <pre className="code-block" tabIndex={0} data-testid="toml-snippet">
        {routineValidation?.toml_snippet ?? '# Select a routine'}
      </pre>

      <div className="section-head toml-section-head">
        <h2 className="section-title">Unified diff</h2>
        <span
          className="item-meta mono toml-diff-path"
          title={autonomousTomlPath || 'autonomous.toml'}
        >
          {diffBasename}
        </span>
      </div>
      {hasDiff ? (
        <pre className="code-block" tabIndex={0} data-testid="toml-diff">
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
      ) : (
        <div className="notice-box" data-testid="toml-diff">
          No changes compared to <span className="mono">{diffBasename}</span>.
        </div>
      )}
    </>
  );
};
