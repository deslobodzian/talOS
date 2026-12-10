// Left Rail — Student Actions Tab:
//   - Lists every discovered action (C++, TOML, Manifest) plus any Unbound
//     actions referenced by paths/routines with an amber warning badge.
//   - Displays source location (`file_path:line` or `subsystem/source`),
//     default timeout, usage counts across paths and routines, quick `+ Routine`
//     / `+ Path` actions, and copyable C++ `ActionRegistry::RegisterFn(...)`
//     snippets matching `frc/autonomous/action.h`.

import React, {useState} from 'react';
import {
  type ActionCatalogEntry,
  generateCppActionSnippet,
} from '../action_catalog';
import {IconCopy, IconFlag, IconPlus} from './Icons';

export interface ActionsTabProps {
  catalog: readonly ActionCatalogEntry[];
  isViewerMode: boolean;
  onAddActionToRoutine: (actionName: string) => void;
  onPlaceActionOnPath: (actionName: string) => void;
}

function kindLabel(kind: ActionCatalogEntry['kind']): string {
  if (kind === 'cpp') return 'C++';
  if (kind === 'toml') return 'TOML';
  if (kind === 'manifest') return 'Manifest';
  return 'Unbound';
}

function kindTone(kind: ActionCatalogEntry['kind']): 'ok' | 'warn' | 'neutral' {
  if (kind === 'unbound') return 'warn';
  if (kind === 'cpp') return 'ok';
  return 'neutral';
}

export const ActionsTab: React.FC<ActionsTabProps> = ({
  catalog,
  isViewerMode,
  onAddActionToRoutine,
  onPlaceActionOnPath,
}) => {
  const [expandedName, setExpandedName] = useState<string | null>(null);
  const [copiedName, setCopiedName] = useState<string | null>(null);

  const unboundCount = catalog.filter(a => a.unbound).length;

  const handleCopyCpp = async (entry: ActionCatalogEntry) => {
    const snippet = generateCppActionSnippet(
      entry.name,
      entry.unbound ? `Implement ${entry.name}` : entry.summary,
      entry.subsystem || 'mechanism',
      entry.default_timeout_s ?? 1.5,
    );
    try {
      await navigator.clipboard.writeText(snippet);
      setCopiedName(entry.name);
      setTimeout(() => {
        setCopiedName(prev => (prev === entry.name ? null : prev));
      }, 1600);
    } catch {
      // Clipboard may be unavailable; expand inline preview so students can copy.
    }
    setExpandedName(entry.name);
  };

  return (
    <>
      <div className="section-head">
        <h2 className="section-title">Student actions</h2>
        <div className="inline-badges">
          <span className="item-meta">{catalog.length} total</span>
          {unboundCount > 0 && (
            <span className="status-tag" data-tone="warn" data-testid="unbound-actions-count">
              {unboundCount} unbound
            </span>
          )}
        </div>
      </div>

      {unboundCount > 0 && (
        <div className="notice-box" data-tone="warn" data-testid="unbound-actions-notice">
          Unbound actions are referenced by a path or routine but not yet
          registered in C++ (<span className="mono">ActionRegistry</span>) or{' '}
          <span className="mono">autonomous.toml</span>. Copy a C++ snippet
          below to bind them.
        </div>
      )}

      {catalog.length === 0 ? (
        <p className="inspector-empty">
          No actions discovered yet. Register actions with{' '}
          <span className="mono">ActionRegistry::RegisterFn</span> in your
          autonomous node or declare them in{' '}
          <span className="mono">autonomous.toml</span>.
        </p>
      ) : (
        <ul className="action-list" data-testid="actions-catalog-list">
          {catalog.map(entry => {
            const isExpanded = expandedName === entry.name;
            const locText = entry.file_path
              ? `${entry.file_path}${entry.line ? `:${entry.line}` : ''}`
              : entry.subsystem
                ? `${entry.subsystem}/${entry.source || 'auto'}`
                : entry.unbound
                  ? 'Not registered yet'
                  : entry.source;
            const snippet = isExpanded
              ? generateCppActionSnippet(
                  entry.name,
                  entry.unbound ? `Implement ${entry.name}` : entry.summary,
                  entry.subsystem || 'mechanism',
                  entry.default_timeout_s ?? 1.5,
                )
              : '';

            return (
              <li
                key={entry.name}
                className="action-card"
                data-unbound={entry.unbound}
                data-testid={`action-entry-${entry.name}`}
              >
                <div className="action-card-head">
                  <span className="mono action-name">{entry.name}</span>
                  <span
                    className="status-tag"
                    data-tone={kindTone(entry.kind)}
                  >
                    {kindLabel(entry.kind)}
                  </span>
                </div>

                <p className="action-summary">{entry.summary}</p>

                <div className="action-meta-row mono">
                  <span title={locText}>{locText}</span>
                  {entry.default_timeout_s !== undefined && (
                    <span>t_def = {entry.default_timeout_s.toFixed(2)} s</span>
                  )}
                </div>

                <div className="action-usage-row item-meta">
                  <span>
                    Used in {entry.pathUsages.length} path
                    {entry.pathUsages.length === 1 ? '' : 's'} ·{' '}
                    {entry.routineUsages.length} routine
                    {entry.routineUsages.length === 1 ? '' : 's'}
                  </span>
                </div>

                <div className="action-card-btns">
                  <button
                    type="button"
                    className="btn btn-compact"
                    onClick={() => onAddActionToRoutine(entry.name)}
                    title={`Append "do ${entry.name}" to the active routine`}
                  >
                    <IconPlus size={13} />
                    <span>Routine</span>
                  </button>
                  <button
                    type="button"
                    className="btn btn-compact"
                    disabled={isViewerMode}
                    onClick={() => onPlaceActionOnPath(entry.name)}
                    title={`Place "${entry.name}" event marker at current scrub arc length`}
                  >
                    <IconFlag size={13} />
                    <span>Path</span>
                  </button>
                  <button
                    type="button"
                    className="btn btn-compact"
                    onClick={() => void handleCopyCpp(entry)}
                    aria-label="Copy C++ snippet"
                    title="Copy C++ snippet (ActionRegistry::RegisterFn)"
                    data-testid={`copy-cpp-${entry.name}`}
                  >
                    <IconCopy size={13} />
                    <span>{copiedName === entry.name ? 'Copied' : 'C++'}</span>
                  </button>
                </div>

                {isExpanded && (
                  <pre
                    className="code-block action-snippet"
                    data-testid={`cpp-snippet-${entry.name}`}
                  >
                    {snippet}
                  </pre>
                )}
              </li>
            );
          })}
        </ul>
      )}
    </>
  );
};
