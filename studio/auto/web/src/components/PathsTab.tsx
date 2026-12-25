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
  IconCopy,
  IconDownload,
  IconEdit,
  IconPlus,
  IconTrash,
  IconUpload,
} from './Icons';

export interface PathsTabProps {
  paths: ProjectPathEntry[];
  activePathIndex: number;
  dirtyPathIndices: ReadonlySet<number>;
  isDemo: boolean;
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

  const deleteDisabled = isDemo || paths.length <= 1;
  const deleteTitle = isDemo
    ? 'Demo mode cannot delete files on disk.'
    : paths.length <= 1
      ? 'At least one path must remain open.'
      : 'Delete active path file from trajectories/';

  return (
    <>
      <section className="rail-section">
        <div className="section-head">
          <h2 className="section-title">Path files</h2>
          <button
            type="button"
            className="btn btn-compact"
            onClick={onCreatePath}
            title="Create a new spatial path"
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
            onClick={onDuplicatePath}
            title="Duplicate active path"
            data-testid="duplicate-path-button"
          >
            <IconCopy size={13} />
            <span>Duplicate</span>
          </button>
          <button
            type="button"
            className="btn btn-compact"
            onClick={onRenamePath}
            disabled={isDemo}
            title={
              isDemo
                ? 'Demo mode cannot rename files on disk; edit Path Name in inspector instead.'
                : 'Rename active path file on disk'
            }
            data-testid="rename-path-button"
          >
            <IconEdit size={13} />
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
            <IconTrash size={13} />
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
              onClick={() => pathFileRef.current?.click()}
              aria-label="Import .path.json"
              title="Import a .path.json spatial path file"
              data-testid="import-json-button"
            >
              <IconUpload size={13} />
              <span>Import JSON</span>
            </button>
            <button
              type="button"
              className="btn btn-compact"
              onClick={() => choreoFileRef.current?.click()}
              aria-label="Import Choreo .traj"
              title="Convert a Choreo .traj file into an editable spatial .path.json"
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

      <section className="rail-section">
        <div className="section-head">
          <h2 className="section-title">Speed zones</h2>
          <button type="button" className="btn btn-compact" onClick={onAddZone}>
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
                  <span className="item-primary-name">{z.name}</span>
                  <span className="item-meta">
                    {z.s_start_m.toFixed(1)}–{z.s_end_m.toFixed(1)} m
                  </span>
                </button>
              </li>
            ))}
          </ul>
        )}
      </section>

      <section className="rail-section">
        <div className="section-head">
          <h2 className="section-title">Gates</h2>
          {onAddGate && (
            <button
              type="button"
              className="btn btn-compact"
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
            {gates.map((g, gi) => (
              <li key={`${g.name}-${gi}`}>
                <button
                  type="button"
                  className="item-btn"
                  data-active={
                    selection?.kind === 'gate' && selection.index === gi
                  }
                  onClick={() => onSelectGate?.(gi)}
                >
                  <span className="item-primary-name">
                    {g.name || `gate_${gi + 1}`}
                  </span>
                  <span className="item-meta">
                    L {g.corridor_left_m.toFixed(2)} / R{' '}
                    {g.corridor_right_m.toFixed(2)} m
                  </span>
                </button>
              </li>
            ))}
          </ul>
        )}
      </section>

      <section className="rail-section">
        <div className="section-head">
          <h2 className="section-title">Named poses</h2>
          <span className="item-meta">{poses.length}</span>
        </div>
        {poses.length === 0 ? (
          <p className="inspector-empty">No named poses in autonomous.toml.</p>
        ) : (
          <ul className="item-list">
            {poses.map(pose => (
              <li key={pose.name}>
                <button
                  type="button"
                  className="item-btn"
                  onClick={() => onAppendPoseWaypoint(pose)}
                  title="Append this pose as a waypoint on the active path"
                >
                  <span className="item-primary-name">{pose.name}</span>
                  <span className="item-meta">
                    {pose.x_m.toFixed(2)}, {pose.y_m.toFixed(2)} m
                  </span>
                </button>
              </li>
            ))}
          </ul>
        )}
      </section>
    </>
  );
};
