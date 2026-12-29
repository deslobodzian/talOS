// Left Rail — Robot Actions Tab:
//   - Lists discovered actions (Python, C++, TOML, Manifest) plus Unbound actions
//   - `<search>` landmark with text filter + kind chips
//   - Primary "Add to routine" / "Add to path" actions; C++ & Python code
//     snippet generators neatly tucked inside a native `<details>` disclosure

import React, {useEffect, useRef, useState} from 'react';
import {
  type ActionCatalogEntry,
  type CatalogActionKind,
  actionKindLabel,
  actionKindTone,
  generateCppActionSnippet,
  generatePythonActionSnippet,
} from '../action_catalog';
import {IconChevronDown, IconCopy, IconFlag, IconPlus, IconSearch} from './Icons';

const CLIPBOARD_FEEDBACK_MS = 1600;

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
  query = '',
): ActionCatalogEntry[] {
  const byKind =
    filter === 'all' ? catalog : catalog.filter(entry => entry.kind === filter);
  const q = query.trim().toLowerCase();
  if (!q) return [...byKind];
  return byKind.filter(
    entry =>
      entry.name.toLowerCase().includes(q) ||
      entry.summary.toLowerCase().includes(q) ||
      entry.subsystem.toLowerCase().includes(q),
  );
}

function formatDefaultTimeout(seconds: number): string {
  const rounded = Number(seconds.toFixed(1));
  return `Default ~${rounded} s`;
}

export const ActionsTab: React.FC<ActionsTabProps> = ({
  catalog,
  isViewerMode,
  onAddActionToRoutine,
  onPlaceActionOnPath,
}) => {
  const [activeFilter, setActiveFilter] = useState<ActionFilterKind>('all');
  const [searchQuery, setSearchQuery] = useState('');
  const [expanded, setExpanded] = useState<ExpandedSnippet | null>(null);
  const [copiedKey, setCopiedKey] = useState<string | null>(null);
  const [copyStatus, setCopyStatus] = useState('');
  const copyTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  useEffect(() => {
    return () => {
      if (copyTimerRef.current !== null) clearTimeout(copyTimerRef.current);
    };
  }, []);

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

  // With one kind of action there is nothing to filter or tell apart.
  const shownTabs = filterTabs.filter(t => t.key === 'all' || t.count > 0);
  const isSingleKind = shownTabs.length <= 2 && unboundCount === 0;

  const effectiveFilter: ActionFilterKind = filterTabs.some(
    t => t.key === activeFilter,
  )
    ? activeFilter
    : 'all';
  const filteredCatalog = filterActionCatalog(
    catalog,
    effectiveFilter,
    searchQuery,
  );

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
    const langLabel = lang === 'python' ? 'Python' : 'C++';
    try {
      await navigator.clipboard.writeText(snippet);
      setCopiedKey(key);
      setCopyStatus(`Copied ${langLabel} snippet for ${entry.name}`);
      if (copyTimerRef.current !== null) clearTimeout(copyTimerRef.current);
      copyTimerRef.current = setTimeout(() => {
        copyTimerRef.current = null;
        setCopiedKey(prev => (prev === key ? null : prev));
      }, CLIPBOARD_FEEDBACK_MS);
    } catch {
      setCopyStatus(`Showing ${langLabel} snippet for ${entry.name}`);
    }
    setExpanded({name: entry.name, lang});
  };

  return (
    <>
      <div className="section-head">
        <h2 className="section-title">Robot actions</h2>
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

      <span className="sr-only" role="status" aria-live="polite">
        {copyStatus}
      </span>

      {unboundCount > 0 && (
        <div
          className="notice-box"
          data-tone="warn"
          data-testid="unbound-actions-notice"
        >
          Unbound actions are used in a path or routine but not yet registered
          in Python (<span className="mono">DynamicActionSpec</span>), C++ (
          <span className="mono">ActionRegistry</span>), or{' '}
          <span className="mono">autonomous.toml</span>. Open{' '}
          an action below to register one.
        </div>
      )}

      {catalog.length > 0 && (
        <search
          className="action-search-wrap"
          aria-label="Search and filter robot actions"
        >
          <div className="action-search-input-wrap">
            <label className="sr-only" htmlFor="action-search-input">
              Search robot actions
            </label>
            <span className="action-search-icon" aria-hidden="true">
              <IconSearch size={14} />
            </span>
            <input
              id="action-search-input"
              type="search"
              className="input action-search-input"
              placeholder="Filter actions…"
              value={searchQuery}
              onChange={e => setSearchQuery(e.target.value)}
              data-testid="action-search-input"
            />
          </div>

          <div
            className="action-filter-bar"
            role="group"
            aria-label="Filter actions by source kind"
            data-testid="action-filter-bar"
            hidden={isSingleKind}
          >
            {shownTabs.map(tab => (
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
        </search>
      )}

      {catalog.length === 0 ? (
        <p className="inspector-empty">
          No robot actions discovered yet. Register actions with{' '}
          <span className="mono">DynamicActionSpec</span> in Python,{' '}
          <span className="mono">ActionRegistry::RegisterFn</span> in C++, or
          declare them in <span className="mono">autonomous.toml</span>.
        </p>
      ) : filteredCatalog.length === 0 ? (
        <p className="inspector-empty" data-testid="actions-filter-empty">
          No matching{' '}
          {effectiveFilter === 'all'
            ? 'robot'
            : actionKindLabel(effectiveFilter as CatalogActionKind)}{' '}
          actions found.
        </p>
      ) : (
        <ul className="action-list" data-single-kind={isSingleKind || undefined} data-testid="actions-catalog-list">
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
                <details
                  className="action-snippets-disclosure"
                  open={isExpanded || undefined}
                >
                  <summary className="action-snippets-summary">
                    <span className="mono action-name">{entry.name}</span>
                    <span
                      className="action-kind"
                      data-tone={actionKindTone(entry.kind)}
                      data-testid={`action-kind-${entry.name}`}
                    >
                      {actionKindLabel(entry.kind)}
                    </span>
                    <span className="dyn-chevron" aria-hidden="true">
                      <IconChevronDown size={14} />
                    </span>
                  </summary>
                  <div className="action-snippets-body">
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

                    <div className="action-meta-row">
                      <span className="mono action-loc" title={locText}>
                        {locText}
                      </span>
                      {entry.default_timeout_s !== undefined && (
                        <span className="action-default-timeout">
                          {formatDefaultTimeout(entry.default_timeout_s)}
                        </span>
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
                        onClick={() => void handleCopySnippet(entry, 'cpp')}
                        aria-label="Copy C++ snippet"
                        title="Copy C++ snippet (ActionRegistry::RegisterFn)"
                        data-testid={`copy-cpp-${entry.name}`}
                      >
                        <IconCopy size={13} />
                        <span>{cppCopied ? 'Copied C++' : 'Copy C++'}</span>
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
                        <span>{pyCopied ? 'Copied Python' : 'Copy Python'}</span>
                      </button>
                    </div>
                    {isExpanded && (
                      <pre
                        className="code-block action-snippet"
                        tabIndex={0}
                        data-testid={`${expandedLang}-snippet-${entry.name}`}
                      >
                        {snippet}
                      </pre>
                    )}
                  </div>
                </details>
                <span className="action-card-tools">
                  <button
                    type="button"
                    className="btn btn-icon"
                    disabled={isViewerMode}
                    onClick={() => onAddActionToRoutine(entry.name)}
                    aria-label={`Add ${entry.name} to the routine`}
                    title={
                      isViewerMode
                        ? 'Viewer mode is read-only on narrow screens.'
                        : 'Add as the last step of the routine'
                    }
                  >
                    <IconPlus size={13} />
                  </button>
                  <button
                    type="button"
                    className="btn btn-icon"
                    disabled={isViewerMode}
                    onClick={() => onPlaceActionOnPath(entry.name)}
                    aria-label={`Run ${entry.name} along the path`}
                    title="Start it on the path, where the robot preview is"
                  >
                    <IconFlag size={13} />
                  </button>
                </span>
              </li>
            );
          })}
        </ul>
      )}
    </>
  );
};
