// Single-line operational header:
//   - Active routine & path name + explicit Saved/Unsaved badges for BOTH path
//     and routine (`autonomous.toml`) + Save controls
//   - Full routine total duration (THE sole 3x+ display reading: XX.XX s of
//     configured autonomous period, marking `est.` when actions lack timeout) +
//     active path duration
//   - Link & deployment trust indicator (Offline / Connected / Stale + Matches / Differs)
//   - Blue/Red alliance switch + Rotate/Mirror flip symmetry, Theme toggle, Pit button

import React from 'react';
import {
  formatDemoBannerCopy,
  resolveAutonomousPeriodS,
} from '../path_helpers';
import type {
  Alliance,
  AllianceFlip,
  RobotConfigStatus,
  RobotManifestResponse,
  TelemetryConnectionState,
  ThemeMode,
} from '../types';
import {
  IconMoon,
  IconRadio,
  IconRefresh,
  IconSave,
  IconSun,
} from './Icons';

const CYCLE_WARN_MARGIN_S = 0.5;

export interface HeaderBarProps {
  routineName: string;
  pathName: string;
  filePath: string;
  mode: 'workspace' | 'demo';
  solverSource?: 'cpp' | 'demo_preview';
  hasProject: boolean;
  hasBackendError: boolean;
  isDirty: boolean;
  isRoutineDirty?: boolean;
  hasRoutineErrors?: boolean;
  isSaving: boolean;
  isReloading?: boolean;
  cycleDurationS: number | null;
  routineDurationS?: number | null;
  routineEstimated?: boolean;
  autonomousPeriodS?: number;
  telemetry: TelemetryConnectionState;
  robotManifest: RobotManifestResponse | null;
  localConfigSha256: string;
  alliance: Alliance;
  flip?: AllianceFlip;
  theme: ThemeMode;
  onSave: () => void;
  onSaveRoutine?: () => void;
  onReload?: () => void;
  onAllianceChange: (alliance: Alliance) => void;
  onFlipChange?: (flip: AllianceFlip) => void;
  onThemeToggle: () => void;
  onOpenPitDialog: () => void;
}

export interface RobotConfigComparison {
  status: RobotConfigStatus;
  label: string;
  tone: 'ok' | 'warn' | 'neutral';
  detail: string;
}

export function resolveRobotConfigComparison(
  manifest: RobotManifestResponse | null,
  localConfigSha256: string,
  isDirty = false,
): RobotConfigComparison | null {
  if (!manifest) return null;
  if (!manifest.ok) {
    return {
      status: 'unknown',
      label: 'Config hash unknown',
      tone: 'neutral',
      detail: `Manifest fetch failed (${manifest.error}); cannot compare whole-config hash.`,
    };
  }
  const robotSha = (manifest.config_sha256 ?? '').trim();
  const localSha = (localConfigSha256 ?? '').trim();
  if (!robotSha || !localSha) {
    return {
      status: 'unknown',
      label: 'Config hash unknown',
      tone: 'neutral',
      detail:
        manifest.reason ??
        'Robot or workspace config_sha256 is empty (e.g. //:sim or source launch); full bundle comparison is unavailable.',
    };
  }
  if (robotSha === localSha) {
    return {
      status: 'matches',
      label: 'Config matches robot',
      tone: 'ok',
      detail: isDirty
        ? `Full bundle config_sha256 (${robotSha.slice(0, 12)}) matches robot on disk; unsaved editor edits are not yet saved or deployed.`
        : `Full bundle config_sha256 (${robotSha.slice(0, 12)}) matches robot.`,
    };
  }
  return {
    status: 'differs',
    label: 'Config differs from robot',
    tone: 'warn',
    detail:
      manifest.reason ??
      `Compares the full bundle config_sha256 (not just one path file). Local ${localSha.slice(0, 12)} vs robot ${robotSha.slice(0, 12)}.`,
  };
}

export function cycleTimeTone(
  durationS: number | null,
  autonomousPeriodS?: number,
): 'normal' | 'warn' | 'error' {
  if (durationS === null || !Number.isFinite(durationS)) return 'normal';
  const budgetS = resolveAutonomousPeriodS(autonomousPeriodS);
  if (durationS > budgetS) return 'error';
  if (durationS > Math.max(0, budgetS - CYCLE_WARN_MARGIN_S)) return 'warn';
  return 'normal';
}

export const HeaderBar: React.FC<HeaderBarProps> = ({
  routineName,
  pathName,
  filePath,
  mode,
  solverSource,
  hasProject,
  hasBackendError,
  isDirty,
  isRoutineDirty = false,
  hasRoutineErrors = false,
  isSaving,
  isReloading = false,
  cycleDurationS,
  routineDurationS = null,
  routineEstimated = false,
  autonomousPeriodS,
  telemetry,
  robotManifest,
  localConfigSha256,
  alliance,
  flip = 'rotate',
  theme,
  onSave,
  onSaveRoutine,
  onReload,
  onAllianceChange,
  onFlipChange,
  onThemeToggle,
  onOpenPitDialog,
}) => {
  const budgetS = resolveAutonomousPeriodS(autonomousPeriodS);
  const headlineDurationS =
    routineDurationS !== null && Number.isFinite(routineDurationS)
      ? routineDurationS
      : cycleDurationS;
  const tone = cycleTimeTone(headlineDurationS, budgetS);
  const formattedCycleNum =
    headlineDurationS !== null && Number.isFinite(headlineDurationS)
      ? headlineDurationS.toFixed(2)
      : '--.--';

  const isDemo = hasProject && mode === 'demo';
  const demoCopy = isDemo ? formatDemoBannerCopy(solverSource) : null;
  const saveTone: 'neutral' | 'ok' | 'warn' | 'error' = !hasProject
    ? hasBackendError
      ? 'error'
      : 'warn'
    : isDemo
      ? isDirty
        ? 'warn'
        : 'neutral'
      : isDirty
        ? 'warn'
        : 'ok';
  const saveLabel = !hasProject
    ? hasBackendError
      ? 'Backend offline'
      : 'Loading'
    : isDemo
      ? isDirty
        ? 'Demo (unsaved locally)'
        : 'Demo (read-only)'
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
    const age =
      telemetry.age_ms !== null ? `${Math.round(telemetry.age_ms)} ms` : 'age ?';
    linkLabel = `Stale (${age})`;
    linkTone = 'warn';
  } else if (telemetry.status === 'error') {
    linkLabel = 'Link error';
    linkTone = 'error';
  }

  const configComparison = resolveRobotConfigComparison(
    robotManifest,
    localConfigSha256,
    isDirty || isRoutineDirty,
  );
  const saveDisabled = isSaving || !hasProject || isDemo;
  const saveTitle = isDemo
    ? 'Demo mode is read-only — attach local auto_builder to save to disk, or use Export JSON in Paths.'
    : 'Save active path to disk (Ctrl+S)';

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
              title={
                demoCopy ? `${demoCopy.lead} ${demoCopy.detail}` : undefined
              }
            >
              <span className="status-dot" aria-hidden="true" />
              {saveLabel}
            </span>
            {hasProject && isRoutineDirty && (
              <span
                className="status-tag"
                data-tone="warn"
                data-testid="header-routine-dirty"
                title="Active routine has unsaved changes against autonomous.toml"
              >
                <span className="status-dot" aria-hidden="true" />
                {isDemo ? 'TOML demo' : 'TOML Unsaved'}
              </span>
            )}
            <span
              className="header-disk-path mono"
              title={
                demoCopy
                  ? `${demoCopy.lead} ${demoCopy.detail} (${filePath})`
                  : filePath
              }
            >
              {!hasProject ? 'No workspace loaded' : filePath}
            </span>
          </div>
        </div>

        <button
          type="button"
          className={`btn ${isDirty && hasProject && !isDemo ? 'btn-primary' : ''}`}
          onClick={onSave}
          disabled={saveDisabled}
          title={saveTitle}
          aria-label="Save path to disk"
          data-testid="save-button"
        >
          <IconSave />
          <span>{isSaving ? 'Saving…' : 'Save'}</span>
        </button>

        {onSaveRoutine && hasProject && isRoutineDirty && !isDemo && (
          <button
            type="button"
            className="btn"
            disabled={hasRoutineErrors}
            onClick={onSaveRoutine}
            title={
              hasRoutineErrors
                ? 'Fix routine errors before saving autonomous.toml.'
                : 'Preview diff and save autonomous.toml'
            }
            data-testid="header-save-routine-button"
          >
            <IconSave />
            <span>Save TOML</span>
          </button>
        )}

        {onReload && hasProject && !isDemo && (
          <button
            type="button"
            className="btn btn-compact"
            onClick={onReload}
            disabled={isReloading || isSaving}
            title="Reload paths, routines, and config from disk"
            aria-label="Reload workspace from disk"
            data-testid="reload-button"
          >
            <IconRefresh />
            <span>{isReloading ? 'Reloading…' : 'Reload'}</span>
          </button>
        )}
      </div>

      <div
        className="cycle-readout"
        data-stale={hasBackendError || undefined}
        aria-label="Autonomous cycle time"
      >
        <div className="cycle-primary-row">
          <span
            className="cycle-value"
            data-tone={hasBackendError ? 'warn' : tone}
            data-testid="cycle-time-value"
          >
            {formattedCycleNum}
            <span className="cycle-unit">s</span>
          </span>
          {hasBackendError && (
            <span
              className="status-tag"
              data-tone="warn"
              data-testid="cycle-time-stale"
            >
              Stale
            </span>
          )}
        </div>
        <div className="cycle-meta">
          <span className="cycle-sub mono" data-testid="cycle-budget-label">
            of {budgetS.toFixed(2)} s{routineEstimated ? ' (est.)' : ''}
          </span>
          {routineDurationS !== null &&
            cycleDurationS !== null &&
            Number.isFinite(cycleDurationS) && (
              <>
                <span className="cycle-sep" aria-hidden="true">
                  ·
                </span>
                <span className="cycle-sub mono" data-testid="path-duration-sub">
                  Path {cycleDurationS.toFixed(2)} s
                </span>
              </>
            )}
        </div>
      </div>

      <div className="header-right">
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
          {configComparison && (
            <span
              className="status-tag"
              data-tone={configComparison.tone}
              data-status={configComparison.status}
              data-testid="robot-match-status"
              title={configComparison.detail}
            >
              {configComparison.label}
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

          {onFlipChange && (
            <>
              <label className="sr-only" htmlFor="flip-symmetry-select">
                Alliance flip symmetry
              </label>
              <select
                id="flip-symmetry-select"
                className="select header-flip-select"
                value={flip}
                onChange={e => onFlipChange(e.target.value as AllianceFlip)}
                title="Field alliance symmetry (Rotate 180° or Mirror across centerline)"
                data-testid="flip-symmetry-select"
              >
                <option value="rotate">Rotate 180°</option>
                <option value="mirror">Mirror</option>
              </select>
            </>
          )}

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
      </div>
    </header>
  );
};
