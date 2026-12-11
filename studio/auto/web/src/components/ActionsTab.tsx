// Left Rail — Student Actions Tab:
//   - Lists every discovered action (Python, C++, TOML, Manifest) plus any
//     Unbound actions referenced by paths/routines with an amber warning badge.
//   - Supports kind filtering, surfaces subsystem `requirements` tags, source
//     locations (`file_path:line` or `subsystem/source`), default timeouts,
//     path/routine usages, and copyable C++ (`ActionRegistry::RegisterFn`) and
//     Python (`talos.DynamicActionSpec`) code snippets.

import React, {useState} from 'react';
import {
  type ActionCatalogEntry,
  type CatalogActionKind,
  actionKindLabel,
  actionKindTone,
  generateCppActionSnippet,
  generatePythonActionSnippet,
} from '../action_catalog';
import {IconCopy, IconFlag, IconPlus} from './Icons';

export type ActionFilterKind = 'all' | CatalogActionKind;

export interface ActionsTabProps {
  catalog: readonly ActionCatalogEntry[];
  isViewerMode: boolean;
  onAddActionToRoutine: (actionName: string) => void;
  onPlaceActionOnPath: (actionName: string) => void;
}

type SnippetLang = 'cpp' | 'python';

interface ExpandedSnippet {
  name: string;
  lang: SnippetLang;
}

export function filterActionCatalog(
  catalog: readonly ActionCatalogEntry[],
  filter: ActionFilterKind,
): ActionCatalogEntry[] {
  if (filter === 'all') return [...catalog];
  return catalog.filter(entry => entry.kind === filter);
}

export const ActionsTab: React.FC<ActionsTabProps> = ({
  catalog,
  isViewerMode,
  onAddActionToRoutine,
  onPlaceActionOnPath,
}) => {
  const [activeFilter, setActiveFilter] = useState<ActionFilterKind>('all');
  const [expanded, setExpanded] = useState<ExpandedSnippet | null>(null);
  const [copiedKey, setCopiedKey] = useState<string | null>(null);

  const countByKind = {
    python: catalog.filter(a => a.kind === 'python').length,
    cpp: catalog.filter(a => a.kind === 'cpp').length,
    toml: catalog.filter(a => a.kind === 'toml').length,
    manifest: catalog.filter(a => a.kind === 'manifest').length,
    unbound: catalog.filter(a => a.unbound).length,
  };
  const unboundCount = countByKind.unbound;

  const filterTabs: {key: ActionFilterKind; label: string; count: number}[] = [
    {key: 'all', label: 'All', count: catalog.length},
    {key: 'python', label: 'Python', count: countByKind.python},
    {key: 'cpp', label: 'C++', count: countByKind.cpp},
    {key: 'toml', label: 'TOML', count: countByKind.toml},
  ];
  if (countByKind.manifest > 0) {
    filterTabs.push({
      key: 'manifest',
      label: 'Manifest',
      count: countByKind.manifest,
    });
  }
  if (unboundCount > 0) {
    filterTabs.push({
      key: 'unbound',
      label: 'Unbound',
      count: unboundCount,
    });
  }

  const effectiveFilter: ActionFilterKind = filterTabs.some(
    t => t.key === activeFilter,
  )
    ? activeFilter
    : 'all';
  const filteredCatalog = filterActionCatalog(catalog, effectiveFilter);

  const buildSnippet = (entry: ActionCatalogEntry, lang: SnippetLang): string =>
    lang === 'python'
      ? generatePythonActionSnippet(
          entry.name,
          entry.subsystem || 'mechanism',
          entry.unbound ? `Implement ${entry.name}` : entry.summary,
          entry.source === 'unbound' ? 'auto' : entry.source || 'auto',
        )
      : generateCppActionSnippet(
          entry.name,
          entry.unbound ? `Implement ${entry.name}` : entry.summary,
          entry.subsystem || 'mechanism',
          entry.default_timeout_s ?? 1.5,
        );

  const handleCopySnippet = async (
    entry: ActionCatalogEntry,
    lang: SnippetLang,
  ) => {
    const snippet = buildSnippet(entry, lang);
    const key = `${entry.name}:${lang}`;
    try {
      await navigator.clipboard.writeText(snippet);
      setCopiedKey(key);
      setTimeout(() => {
        setCopiedKey(prev => (prev === key ? null : prev));
      }, 1600);
    } catch {
      // Clipboard may be unavailable; expand inline preview so students can copy.
    }
    setExpanded({name: entry.name, lang});
  };

  return (
    <>
      <div className="section-head">
        <h2 className="section-title">Student actions</h2>
        <div className="inline-badges">
          <span className="item-meta">{catalog.length} total</span>
          {unboundCount > 0 && (
            <span
              className="status-tag"
              data-tone="warn"
              data-testid="unbound-actions-count"
            >
              {unboundCount} unbound
            </span>
          )}
        </div>
      </div>

      {unboundCount > 0 && (
        <div
          className="notice-box"
          data-tone="warn"
          data-testid="unbound-actions-notice"
        >
          Unbound actions are referenced by a path or routine but not yet
          registered in Python (<span className="mono">DynamicActionSpec</span>
          ), C++ (<span className="mono">ActionRegistry</span>), or{' '}
          <span className="mono">autonomous.toml</span>. Copy a C++ or Python
          snippet below to bind them.
        </div>
      )}

      {catalog.length > 0 && (
        <div
          className="action-filter-bar"
          role="group"
          aria-label="Filter actions by source kind"
          data-testid="action-filter-bar"
        >
          {filterTabs.map(tab => (
            <button
              key={tab.key}
              type="button"
              className="action-filter-btn"
              data-active={effectiveFilter === tab.key}
              aria-pressed={effectiveFilter === tab.key}
              data-testid={`action-filter-${tab.key}`}
              onClick={() => setActiveFilter(tab.key)}
            >
              <span>{tab.label}</span>
              <span className="mono action-filter-count">{tab.count}</span>
            </button>
          ))}
        </div>
      )}

      {catalog.length === 0 ? (
        <p className="inspector-empty">
          No actions discovered yet. Register actions with{' '}
          <span className="mono">DynamicActionSpec</span> in Python,{' '}
          <span className="mono">ActionRegistry::RegisterFn</span> in C++, or
          declare them in <span className="mono">autonomous.toml</span>.
        </p>
      ) : filteredCatalog.length === 0 ? (
        <p className="inspector-empty" data-testid="actions-filter-empty">
          No {actionKindLabel(effectiveFilter as CatalogActionKind)} actions
          discovered in this workspace.
        </p>
      ) : (
        <ul className="action-list" data-testid="actions-catalog-list">
          {filteredCatalog.map(entry => {
            const isExpanded = expanded?.name === entry.name;
            const expandedLang: SnippetLang =
              isExpanded && expanded ? expanded.lang : 'cpp';
            const locText = entry.file_path
              ? `${entry.file_path}${entry.line ? `:${entry.line}` : ''}`
              : entry.subsystem
                ? `${entry.subsystem}/${entry.source || 'auto'}`
                : entry.unbound
                  ? 'Not registered yet'
                  : entry.source;
            const snippet = isExpanded
              ? buildSnippet(entry, expandedLang)
              : '';
            const cppCopied = copiedKey === `${entry.name}:cpp`;
            const pyCopied = copiedKey === `${entry.name}:python`;

            return (
              <li
                key={entry.name}
                className="action-card"
                data-unbound={entry.unbound}
                data-kind={entry.kind}
                data-testid={`action-entry-${entry.name}`}
              >
                <div className="action-card-head">
                  <span className="mono action-name">{entry.name}</span>
                  <span
                    className="status-tag"
                    data-tone={actionKindTone(entry.kind)}
                    data-testid={`action-kind-${entry.name}`}
                  >
                    {actionKindLabel(entry.kind)}
                  </span>
                </div>

                <p className="action-summary">{entry.summary}</p>

                {entry.requirements.length > 0 && (
                  <div
                    className="action-req-row"
                    data-testid={`action-reqs-${entry.name}`}
                  >
                    <span className="action-req-label">Requires</span>
                    {entry.requirements.map(req => (
                      <span key={req} className="req-tag mono">
                        {req}
                      </span>
                    ))}
                  </div>
                )}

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
                    onClick={() => void handleCopySnippet(entry, 'cpp')}
                    aria-label="Copy C++ snippet"
                    title="Copy C++ snippet (ActionRegistry::RegisterFn)"
                    data-testid={`copy-cpp-${entry.name}`}
                  >
                    <IconCopy size={13} />
                    <span>{cppCopied ? 'Copied' : 'C++'}</span>
                  </button>
                  <button
                    type="button"
                    className="btn btn-compact"
                    onClick={() => void handleCopySnippet(entry, 'python')}
                    aria-label="Copy Python snippet"
                    title="Copy Python snippet (talos.DynamicActionSpec)"
                    data-testid={`copy-python-${entry.name}`}
                  >
                    <IconCopy size={13} />
                    <span>{pyCopied ? 'Copied' : 'Python'}</span>
                  </button>
                </div>

                {isExpanded && (
                  <pre
                    className="code-block action-snippet"
                    data-testid={`${expandedLang}-snippet-${entry.name}`}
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
