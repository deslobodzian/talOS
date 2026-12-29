// Left Rail — Paths Tab:
//   - Path CRUD with clear plain-English labels (New, Duplicate, Rename,
//     Delete, Import JSON, Import Choreo, Export)
//   - Clean path list without raw SHA clutter (file path & hash in tooltip only)
//   - Speed zones and named poses quick-append with generous breathing room

import React, {useRef} from 'react';
import type {
  NamedPose,
  ProjectPathEntry,
  Selection,
  SpatialGate,
  SpatialZone,
} from '../types';
import {
  IconChevronDown,
  IconDownload,
  IconPlus,
  IconUpload,
} from './Icons';

export interface PathsTabProps {
  paths: ProjectPathEntry[];
  activePathIndex: number;
  dirtyPathIndices: ReadonlySet<number>;
  isDemo: boolean;
  isViewerMode?: boolean;
  isActivePathUnsaved?: boolean;
  zones: SpatialZone[];
  gates?: SpatialGate[];
  poses: NamedPose[];
  selection: Selection;
  importError: string | null;
  onSelectPath: (index: number) => void;
  onCreatePath: () => void;
  onDuplicatePath: () => void;
  onRenamePath: () => void;
  onDeletePath: () => void;
  onImportPathText: (text: string, fileName: string) => void;
  onImportChoreoText: (text: string, fileName: string) => void;
  onExportActivePath: () => void;
  onSelectZone: (index: number) => void;
  onAddZone: () => void;
  onSelectGate?: (index: number) => void;
  onAddGate?: () => void;
  onAppendPoseWaypoint: (pose: NamedPose) => void;
}

export const PathsTab: React.FC<PathsTabProps> = ({
  paths,
  activePathIndex,
  dirtyPathIndices,
  isDemo,
  isViewerMode = false,
  isActivePathUnsaved = false,
  zones,
  gates = [],
  poses,
  selection,
  importError,
  onSelectPath,
  onCreatePath,
  onDuplicatePath,
  onRenamePath,
  onDeletePath,
  onImportPathText,
  onImportChoreoText,
  onExportActivePath,
  onSelectZone,
  onAddZone,
  onSelectGate,
  onAddGate,
  onAppendPoseWaypoint,
}) => {
  const pathFileRef = useRef<HTMLInputElement | null>(null);
  const choreoFileRef = useRef<HTMLInputElement | null>(null);

  const handlePathFileChange = async (
    e: React.ChangeEvent<HTMLInputElement>,
  ) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    if (!file) return;
    const text = await file.text();
    onImportPathText(text, file.name);
  };

  const handleChoreoFileChange = async (
    e: React.ChangeEvent<HTMLInputElement>,
  ) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    if (!file) return;
    const text = await file.text();
    onImportChoreoText(text, file.name);
  };

  const demoDiskLocked = isDemo && !isActivePathUnsaved;
  const renameDisabled = isViewerMode || demoDiskLocked;
  const renameTitle = isViewerMode
    ? 'Viewer mode is read-only on narrow screens.'
    : demoDiskLocked
      ? 'Demo mode cannot rename files on disk; edit Path Name in inspector instead.'
      : isActivePathUnsaved
        ? 'Rename unsaved in-memory path'
        : 'Rename active path file on disk';

  const deleteDisabled = isViewerMode || demoDiskLocked || paths.length <= 1;
  const deleteTitle = isViewerMode
    ? 'Viewer mode is read-only on narrow screens.'
    : demoDiskLocked
      ? 'Demo mode cannot delete files on disk.'
      : paths.length <= 1
        ? 'At least one path must remain open.'
        : isActivePathUnsaved
          ? 'Remove unsaved in-memory path'
          : 'Delete active path file from trajectories/';

  return (
    <>
      <section className="rail-section">
        <div className="section-head">
          <h2 className="section-title">Path files</h2>
          <button
            type="button"
            className="btn btn-compact"
            disabled={isViewerMode}
            onClick={onCreatePath}
            title={
              isViewerMode
                ? 'Viewer mode is read-only on narrow screens.'
                : 'Create a new spatial path'
            }
            data-testid="new-path-button"
          >
            <IconPlus size={13} />
            <span>New</span>
          </button>
        </div>

        <ul className="item-list" data-testid="path-list">
          {paths.map((entry, idx) => {
            const isDirty = dirtyPathIndices.has(idx);
            const wpCount = entry.spec.waypoints.length;
            return (
              <li key={entry.file_path}>
                <button
                  type="button"
                  className="item-btn"
                  data-active={idx === activePathIndex}
                  title={`${entry.file_path}${entry.sha256 ? ` · sha ${entry.sha256.slice(0, 12)}` : ''}`}
                  onClick={() => onSelectPath(idx)}
                >
                  <span className="item-primary-name">{entry.spec.name}</span>
                  <span className="item-meta-group">
                    {isDirty && (
                      <span className="status-tag item-dirty-pill" data-tone="warn">
                        Unsaved
                      </span>
                    )}
                    <span className="item-meta">
                      {wpCount} {wpCount === 1 ? 'pt' : 'pts'}
                    </span>
                  </span>
                </button>
              </li>
            );
          })}
        </ul>
        <div className="paths-crud-grid">
          <button
            type="button"
            className="btn btn-compact"
            disabled={isViewerMode}
            onClick={onDuplicatePath}
            title={
              isViewerMode
                ? 'Viewer mode is read-only on narrow screens.'
                : 'Duplicate active path'
            }
            data-testid="duplicate-path-button"
          >
            <span>Duplicate</span>
          </button>
          <button
            type="button"
            className="btn btn-compact"
            onClick={onRenamePath}
            disabled={renameDisabled}
            title={renameTitle}
            data-testid="rename-path-button"
          >
            <span>Rename</span>
          </button>
          <button
            type="button"
            className="btn btn-compact btn-danger"
            disabled={deleteDisabled}
            onClick={onDeletePath}
            aria-label="Delete active path"
            title={deleteTitle}
            data-testid="delete-path-button"
          >
            <span>Delete</span>
          </button>
        </div>

        <details className="collapsible-box dyn-disclosure">
          <summary className="collapsible-toggle">
            <span className="section-title">Import / export</span>
            <span className="dyn-chevron" aria-hidden="true">
              <IconChevronDown size={15} />
            </span>
          </summary>
          <div className="collapsible-body paths-io-grid">
            <button
              type="button"
              className="btn btn-compact"
              disabled={isViewerMode}
              onClick={() => pathFileRef.current?.click()}
              aria-label="Import .path.json"
              title={
                isViewerMode
                  ? 'Viewer mode is read-only on narrow screens.'
                  : 'Import a .path.json spatial path file'
              }
              data-testid="import-json-button"
            >
              <IconUpload size={13} />
              <span>Import JSON</span>
            </button>
            <button
              type="button"
              className="btn btn-compact"
              disabled={isViewerMode}
              onClick={() => choreoFileRef.current?.click()}
              aria-label="Import Choreo .traj"
              title={
                isViewerMode
                  ? 'Viewer mode is read-only on narrow screens.'
                  : 'Convert a Choreo .traj file into an editable spatial .path.json'
              }
              data-testid="import-choreo-button"
            >
              <IconUpload size={13} />
              <span>Import Choreo</span>
            </button>
            <button
              type="button"
              className="btn btn-compact paths-export-btn"
              onClick={onExportActivePath}
              aria-label="Export .path.json"
              title="Export active path as .path.json"
              data-testid="export-json-button"
            >
              <IconDownload size={13} />
              <span>Export .path.json</span>
            </button>
          </div>
        </details>
        <input
          ref={pathFileRef}
          type="file"
          accept=".json,.path.json,application/json"
          className="sr-only"
          aria-label="Import path JSON file"
          onChange={handlePathFileChange}
          data-testid="import-json-input"
        />
        <input
          ref={choreoFileRef}
          type="file"
          accept=".traj,.json,application/json"
          className="sr-only"
          aria-label="Import Choreo .traj file"
          onChange={handleChoreoFileChange}
          data-testid="import-choreo-input"
        />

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
      </section>

      <details className="rail-fold">
        <summary>
          <h2 className="section-title">Speed zones</h2>
          <span className="item-meta">{zones.length}</span>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={14} />
          </span>
        </summary>
        <div className="section-head">
          <button
            type="button"
            className="btn btn-compact"
            disabled={isViewerMode}
            onClick={onAddZone}
          >
            <IconPlus size={14} />
            <span>Add zone</span>
          </button>
        </div>
        {zones.length === 0 ? (
          <p className="inspector-empty">
            Slow the robot down along part of the path.
          </p>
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
                  <span className="item-primary-name" title={z.name}>
                    {z.name}
                  </span>
                  <span className="item-meta">
                    {z.s_start_m.toFixed(1)}–{z.s_end_m.toFixed(1)} m
                  </span>
                </button>
              </li>
            ))}
          </ul>
        )}
      </details>

      <details className="rail-fold">
        <summary>
          <h2 className="section-title">Gates</h2>
          <span className="item-meta">{gates.length}</span>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={14} />
          </span>
        </summary>
        <div className="section-head">
          {onAddGate && (
            <button
              type="button"
              className="btn btn-compact"
              disabled={isViewerMode}
              onClick={onAddGate}
              data-testid="add-gate-button"
            >
              <IconPlus size={14} />
              <span>Add gate</span>
            </button>
          )}
        </div>
        {gates.length === 0 ? (
          <p className="inspector-empty">
            Pin a safe lane, like a trench, to a spot on the field.
          </p>
        ) : (
          <ul className="item-list" data-testid="gate-list">
            {gates.map((g, gi) => {
              const gateLabel = g.name || `gate_${gi + 1}`;
              return (
                <li key={`${g.name}-${gi}`}>
                  <button
                    type="button"
                    className="item-btn"
                    data-active={
                      selection?.kind === 'gate' && selection.index === gi
                    }
                    onClick={() => onSelectGate?.(gi)}
                  >
                    <span className="item-primary-name" title={gateLabel}>
                      {gateLabel}
                    </span>
                    <span className="item-meta">
                      L {g.corridor_left_m.toFixed(2)} / R{' '}
                      {g.corridor_right_m.toFixed(2)} m
                    </span>
                  </button>
                </li>
              );
            })}
          </ul>
        )}
      </details>

      <details className="rail-fold">
        <summary>
          <h2 className="section-title">Named poses</h2>
          <span className="item-meta">{poses.length}</span>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={14} />
          </span>
        </summary>
        {poses.length === 0 ? (
          <p className="inspector-empty">No named poses in autonomous.toml.</p>
        ) : (
          <ul className="item-list">
            {poses.map(pose => (
              <li key={pose.name}>
                <button
                  type="button"
                  className="item-btn"
                  disabled={isViewerMode}
                  onClick={() => onAppendPoseWaypoint(pose)}
                  title={
                    isViewerMode
                      ? 'Viewer mode is read-only on narrow screens.'
                      : 'Append this pose as a waypoint on the active path'
                  }
                >
                  <span className="item-primary-name" title={pose.name}>
                    {pose.name}
                  </span>
                  <span className="item-meta">
                    {pose.x_m.toFixed(2)}, {pose.y_m.toFixed(2)} m
                  </span>
                </button>
              </li>
            ))}
          </ul>
        )}
      </details>
    </>
  );
};
