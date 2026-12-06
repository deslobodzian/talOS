// Single-line operational header:
//   - Active routine / path name + Saved/Unsaved + exact disk path + Save
//   - Cycle time (THE sole 3x+ large display reading: XX.XX s of 15.00 s)
//   - Link & deployment trust indicator (Offline / Connected / Stale + Matches / Differs)
//   - Blue/Red alliance switch, Light/Dark theme toggle, Pit Overlay dialog trigger

import React from 'react';
import type {
  Alliance,
  RobotManifestSuccessResponse,
  TelemetryConnectionState,
  ThemeMode,
} from '../types';
import {IconMoon, IconRadio, IconSave, IconSun} from './Icons';

export interface HeaderBarProps {
  routineName: string;
  pathName: string;
  filePath: string;
  mode: 'workspace' | 'demo';
  hasProject: boolean;
  hasBackendError: boolean;
  isDirty: boolean;
  isSaving: boolean;
  cycleDurationS: number | null;
  telemetry: TelemetryConnectionState;
  robotManifest: RobotManifestSuccessResponse | null;
  activePathSha256: string;
  alliance: Alliance;
  theme: ThemeMode;
  onSave: () => void;
  onAllianceChange: (alliance: Alliance) => void;
  onThemeToggle: () => void;
  onOpenPitDialog: () => void;
}

export function cycleTimeTone(durationS: number | null): 'normal' | 'warn' | 'error' {
  if (durationS === null || !Number.isFinite(durationS)) return 'normal';
  if (durationS > 15.0) return 'error';
  if (durationS > 14.5) return 'warn';
  return 'normal';
}

export function robotMatchStatus(
  manifest: RobotManifestSuccessResponse | null,
  filePath: string,
  activeSha: string,
): 'unknown' | 'matches' | 'differs' {
  if (!manifest || !manifest.path_hashes) return 'unknown';
  const robotHash = manifest.path_hashes[filePath];
  if (!robotHash) return 'differs';
  return robotHash === activeSha ? 'matches' : 'differs';
}

export const HeaderBar: React.FC<HeaderBarProps> = ({
  routineName,
  pathName,
  filePath,
  mode,
  hasProject,
  hasBackendError,
  isDirty,
  isSaving,
  cycleDurationS,
  telemetry,
  robotManifest,
  activePathSha256,
  alliance,
  theme,
  onSave,
  onAllianceChange,
  onThemeToggle,
  onOpenPitDialog,
}) => {
  const tone = cycleTimeTone(cycleDurationS);
  const formattedCycleNum =
    cycleDurationS !== null && Number.isFinite(cycleDurationS)
      ? cycleDurationS.toFixed(2)
      : '--.--';

  const saveTone: 'ok' | 'warn' | 'error' = !hasProject
    ? hasBackendError
      ? 'error'
      : 'warn'
    : isDirty
      ? 'warn'
      : 'ok';
  const saveLabel = !hasProject
    ? hasBackendError
      ? 'Backend offline'
      : 'Loading'
    : isDirty
      ? 'Unsaved'
      : 'Saved';

  let linkLabel = 'Offline';
  let linkTone: 'neutral' | 'ok' | 'warn' | 'error' = 'neutral';
  if (telemetry.status === 'connected') {
    linkLabel = `Connected to ${telemetry.target}`;
    linkTone = 'ok';
  } else if (telemetry.status === 'connecting') {
    linkLabel = `Connecting to ${telemetry.target}`;
    linkTone = 'warn';
  } else if (telemetry.status === 'stale') {
    const age = telemetry.age_ms !== null ? `${Math.round(telemetry.age_ms)} ms` : 'age ?';
    linkLabel = `Stale (${age})`;
    linkTone = 'warn';
  } else if (telemetry.status === 'error') {
    linkLabel = 'Link error';
    linkTone = 'error';
  }

  const deployMatch = robotMatchStatus(robotManifest, filePath, activePathSha256);

  return (
    <header className="app-header">
      <div className="header-identity">
        <div className="header-title-group">
          <h1 className="header-title" title={`${routineName} / ${pathName}`}>
            {routineName} · <span className="mono">{pathName}</span>
          </h1>
          <div className="header-path-row">
            <span
              className="status-tag"
              data-tone={saveTone}
              data-testid="save-state"
            >
              <span className="status-dot" aria-hidden="true" />
              {saveLabel}
            </span>
            <span
              className="header-disk-path mono"
              title={mode === 'demo' ? `Demo mode — ${filePath}` : filePath}
            >
              {!hasProject ? 'No workspace loaded' : mode === 'demo' ? 'Demo mode' : filePath}
            </span>
          </div>
        </div>

        <button
          type="button"
          className={`btn ${isDirty && hasProject ? 'btn-primary' : ''}`}
          onClick={onSave}
          disabled={isSaving || !hasProject}
          aria-label="Save path to disk"
          data-testid="save-button"
        >
          <IconSave />
          <span>{isSaving ? 'Saving…' : 'Save'}</span>
        </button>
      </div>

      <div className="cycle-readout" aria-label="Autonomous cycle time">
        <span
          className="cycle-value"
          data-tone={tone}
          data-testid="cycle-time-value"
        >
          {formattedCycleNum}
          <span className="cycle-unit">s</span>
        </span>
        <span className="cycle-sub mono">of 15.00 s</span>
      </div>

      <div className="header-trust">
        <span
          className="status-tag mono"
          data-tone={linkTone}
          data-testid="telemetry-link-status"
          title={telemetry.error ?? linkLabel}
        >
          <span className="status-dot" aria-hidden="true" />
          {linkLabel}
        </span>
        {deployMatch !== 'unknown' && (
          <span
            className="status-tag"
            data-tone={deployMatch === 'matches' ? 'ok' : 'warn'}
            data-testid="robot-match-status"
          >
            {deployMatch === 'matches' ? 'Matches robot' : 'Differs from robot'}
          </span>
        )}
      </div>

      <div className="header-controls">
        <div
          className="segmented"
          role="group"
          aria-label="Alliance perspective"
        >
          <button
            type="button"
            className="segmented-btn"
            data-alliance="blue"
            aria-pressed={alliance === 'blue'}
            onClick={() => onAllianceChange('blue')}
          >
            Blue
          </button>
          <button
            type="button"
            className="segmented-btn"
            data-alliance="red"
            aria-pressed={alliance === 'red'}
            onClick={() => onAllianceChange('red')}
          >
            Red
          </button>
        </div>

        <button
          type="button"
          className="btn btn-icon"
          onClick={onThemeToggle}
          aria-label={`Switch to ${theme === 'light' ? 'dark pit' : 'light gym'} theme`}
          title={`Theme: ${theme === 'light' ? 'Light (bright gym)' : 'Dark (dim pit)'}`}
          data-testid="theme-toggle"
        >
          {theme === 'light' ? <IconMoon /> : <IconSun />}
        </button>

        <button
          type="button"
          className="btn"
          onClick={onOpenPitDialog}
          aria-label="Open Pit Overlay and robot connection settings"
          data-testid="pit-overlay-button"
        >
          <IconRadio />
          <span>Pit</span>
        </button>
      </div>
    </header>
  );
};
