// Left Rail: Routine (ordered TOML step list — NOT a node graph), Paths
// (.path.json workspace + import/export + zones + poses), and TOML Diff
// (copyable snippet + comment-preserving unified diff against autonomous.toml).

import React, {useRef, useState} from 'react';
import {ROUTINE_VERBS, type RoutineVerb} from '../routine_grammar';
import type {
  ActionSummary,
  LeftRailTab,
  NamedPose,
  ProjectPathEntry,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
  SpatialZone,
} from '../types';
import {
  IconChevronDown,
  IconChevronUp,
  IconCopy,
  IconDownload,
  IconPlus,
  IconTrash,
  IconUpload,
} from './Icons';

export interface LeftRailProps {
  activeTab: LeftRailTab;
  routines: RoutineSpec[];
  activeRoutineIndex: number;
  routineValidation: RoutineValidateResponse | null;
  paths: ProjectPathEntry[];
  activePathIndex: number;
  dirtyPathIndices: ReadonlySet<number>;
  zones: SpatialZone[];
  poses: NamedPose[];
  actions: ActionSummary[];
  selection: Selection;
  importError: string | null;
  onTabChange: (tab: LeftRailTab) => void;
  onSelectRoutine: (index: number) => void;
  onSelectStep: (index: number) => void;
  onReorderStep: (fromIndex: number, toIndex: number) => void;
  onAddStep: (step: string) => void;
  onRequestDeleteStep: (index: number) => void;
  onSelectPath: (index: number) => void;
  onCreatePath: () => void;
  onImportPathText: (text: string, fileName: string) => void;
  onExportActivePath: () => void;
  onSelectZone: (index: number) => void;
  onAddZone: () => void;
  onAppendPoseWaypoint: (pose: NamedPose) => void;
}

export const LeftRail: React.FC<LeftRailProps> = ({
  activeTab,
  routines,
  activeRoutineIndex,
  routineValidation,
  paths,
  activePathIndex,
  dirtyPathIndices,
  zones,
  poses,
  actions,
  selection,
  importError,
  onTabChange,
  onSelectRoutine,
  onSelectStep,
  onReorderStep,
  onAddStep,
  onRequestDeleteStep,
  onSelectPath,
  onCreatePath,
  onImportPathText,
  onExportActivePath,
  onSelectZone,
  onAddZone,
  onAppendPoseWaypoint,
}) => {
  const [newVerb, setNewVerb] = useState<RoutineVerb>('mpcc');
  const [newArg, setNewArg] = useState('');
  const [dragIdx, setDragIdx] = useState<number | null>(null);
  const [copied, setCopied] = useState(false);
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const routine = routines[activeRoutineIndex];
  const stepErrors = new Map<number, string>();
  for (const err of routineValidation?.errors ?? []) {
    if (err.step_index >= 0) stepErrors.set(err.step_index, err.message);
  }

  const defaultArgForVerb = (verb: RoutineVerb): string => {
    if (verb === 'mpcc' || verb === 'follow') return paths[activePathIndex]?.name ?? 'center_cycle';
    if (verb === 'drive_to') return poses[0]?.name ?? 'start_center';
    if (verb === 'wait') return '0.25';
    return actions[0]?.name ?? 'intake_on';
  };

  const handleAddStepSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    const arg = (newArg.trim() || defaultArgForVerb(newVerb)).trim();
    if (!arg) return;
    onAddStep(`${newVerb} ${arg}`);
    setNewArg('');
  };

  const handleFileChange = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    if (!file) return;
    const text = await file.text();
    onImportPathText(text, file.name);
  };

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

  return (
    <aside className="left-rail" aria-label="Routine, paths, and TOML diff">
      <nav className="tab-bar" role="tablist" aria-label="Workspace sections">
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'routine'}
          onClick={() => onTabChange('routine')}
          data-testid="tab-routine"
        >
          Routine
        </button>
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'paths'}
          onClick={() => onTabChange('paths')}
          data-testid="tab-paths"
        >
          Paths
        </button>
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'diff'}
          onClick={() => onTabChange('diff')}
          data-testid="tab-diff"
        >
          TOML Diff
        </button>
      </nav>

      <div className="rail-body" role="tabpanel">
        {activeTab === 'routine' && routine && (
          <>
            <div className="field-group">
              <label className="field-label" htmlFor="routine-select">
                <span>Active routine</span>
                <span className="field-unit">{routine.steps.length} steps</span>
              </label>
              <select
                id="routine-select"
                className="select mono"
                value={activeRoutineIndex}
                onChange={e => onSelectRoutine(Number(e.target.value))}
              >
                {routines.map((r, i) => (
                  <option key={r.name} value={i}>
                    {r.name}
                  </option>
                ))}
              </select>
            </div>

            <div className="section-head">
              <h2 className="section-title">Ordered steps</h2>
              {routineValidation && !routineValidation.ok && (
                <span className="status-tag" data-tone="error">
                  {routineValidation.errors.length} error
                  {routineValidation.errors.length === 1 ? '' : 's'}
                </span>
              )}
            </div>

            {routine.steps.length === 0 ? (
              <p className="inspector-empty">
                No steps in this routine. Add a step below.
              </p>
            ) : (
              <ol className="step-list" data-testid="routine-step-list">
                {routine.steps.map((step, i) => {
                  const isSel =
                    selection?.kind === 'step' && selection.index === i;
                  const errMsg = stepErrors.get(i);
                  return (
                    <li
                      key={`${i}-${step}`}
                      className="step-row"
                      data-selected={isSel}
                      data-invalid={Boolean(errMsg)}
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
                      </button>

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

                      {errMsg && (
                        <div className="step-error" role="alert">
                          {errMsg}
                        </div>
                      )}
                    </li>
                  );
                })}
              </ol>
            )}

            <form className="field-group" onSubmit={handleAddStepSubmit}>
              <span className="section-title">Add step</span>
              <div className="field-grid-2">
                <label className="sr-only" htmlFor="new-step-verb">
                  Step verb
                </label>
                <select
                  id="new-step-verb"
                  className="select mono"
                  value={newVerb}
                  onChange={e => {
                    const nextVerb = e.target.value as RoutineVerb;
                    setNewVerb(nextVerb);
                    setNewArg('');
                  }}
                >
                  {ROUTINE_VERBS.map(v => (
                    <option key={v} value={v}>
                      {v}
                    </option>
                  ))}
                </select>
                <label className="sr-only" htmlFor="new-step-arg">
                  Step argument
                </label>
                <input
                  id="new-step-arg"
                  className="input mono"
                  type="text"
                  placeholder={defaultArgForVerb(newVerb)}
                  value={newArg}
                  onChange={e => setNewArg(e.target.value)}
                />
              </div>
              <button type="submit" className="btn">
                <IconPlus />
                <span>Append step</span>
              </button>
            </form>
          </>
        )}

        {activeTab === 'paths' && (
          <>
            <div className="section-head">
              <h2 className="section-title">Path files (.path.json)</h2>
              <span className="item-meta">{paths.length}</span>
            </div>

            <div className="btn-row">
              <button type="button" className="btn" onClick={onCreatePath}>
                <IconPlus />
                <span>New</span>
              </button>
              <button
                type="button"
                className="btn"
                onClick={() => fileInputRef.current?.click()}
                data-testid="import-json-button"
              >
                <IconUpload />
                <span>Import</span>
              </button>
              <button
                type="button"
                className="btn"
                onClick={onExportActivePath}
                data-testid="export-json-button"
              >
                <IconDownload />
                <span>Export</span>
              </button>
              <input
                ref={fileInputRef}
                type="file"
                accept=".json,.path.json,application/json"
                className="sr-only"
                aria-label="Import path JSON file"
                onChange={handleFileChange}
                data-testid="import-json-input"
              />
            </div>

            {importError && (
              <div
                className="notice-box"
                data-tone="error"
                role="alert"
                data-testid="import-error"
              >
                {importError}
              </div>
            )}

            <ul className="item-list" data-testid="path-list">
              {paths.map((entry, idx) => (
                <li key={entry.file_path}>
                  <button
                    type="button"
                    className="item-btn"
                    data-active={idx === activePathIndex}
                    onClick={() => onSelectPath(idx)}
                  >
                    <span className="mono">{entry.spec.name}</span>
                    <span className="item-meta">
                      {dirtyPathIndices.has(idx) ? 'Unsaved · ' : ''}
                      {entry.sha256.slice(0, 7)}
                    </span>
                  </button>
                </li>
              ))}
            </ul>

            <div className="section-head">
              <h2 className="section-title">Speed &amp; corridor zones</h2>
              <button type="button" className="btn" onClick={onAddZone}>
                <IconPlus />
                <span>Zone</span>
              </button>
            </div>
            {zones.length === 0 ? (
              <p className="inspector-empty">No zones on this path.</p>
            ) : (
              <ul className="item-list">
                {zones.map((z, zi) => (
                  <li key={`${z.name}-${zi}`}>
                    <button
                      type="button"
                      className="item-btn"
                      data-active={
                        selection?.kind === 'zone' && selection.index === zi
                      }
                      onClick={() => onSelectZone(zi)}
                    >
                      <span className="mono">{z.name}</span>
                      <span className="item-meta">
                        {z.s_start_m.toFixed(1)}–{z.s_end_m.toFixed(1)} m
                      </span>
                    </button>
                  </li>
                ))}
              </ul>
            )}

            <div className="section-head">
              <h2 className="section-title">Named poses</h2>
              <span className="item-meta">{poses.length}</span>
            </div>
            <ul className="item-list">
              {poses.map(pose => (
                <li key={pose.name}>
                  <button
                    type="button"
                    className="item-btn"
                    onClick={() => onAppendPoseWaypoint(pose)}
                    title="Append this pose as a waypoint on the active path"
                  >
                    <span className="mono">{pose.name}</span>
                    <span className="item-meta">
                      {pose.x_m.toFixed(2)}, {pose.y_m.toFixed(2)} m
                    </span>
                  </button>
                </li>
              ))}
            </ul>
          </>
        )}

        {activeTab === 'diff' && (
          <>
            <div className="section-head">
              <h2 className="section-title">TOML routine snippet</h2>
              <button
                type="button"
                className="btn"
                onClick={handleCopySnippet}
                data-testid="copy-toml-button"
              >
                <IconCopy />
                <span>{copied ? 'Copied' : 'Copy'}</span>
              </button>
            </div>
            <pre className="code-block" data-testid="toml-snippet">
              {routineValidation?.toml_snippet ?? '# Select a routine'}
            </pre>

            <div className="section-head">
              <h2 className="section-title">
                Unified diff vs. autonomous.toml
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
        )}
      </div>
    </aside>
  );
};
