// The top bar, one row:
//   - left: the routine and path being edited, whether they are saved, and the
//     save and reload actions
//   - center: the routine's driving time against the autonomous period
//   - right: alliance, the robot connection, and a settings menu for what is set
//     once (alliance symmetry, theme)

import React, {useRef} from 'react';
import {
  formatDemoBannerCopy,
  resolveAutonomousPeriodS,
} from '../path_helpers';
import {primaryModLabel} from '../useAutoKeyboardShortcuts';
import {useDetailsDismiss} from '../useDetailsDismiss';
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
  IconSliders,
  IconSun,
} from './Icons';

const CYCLE_WARN_MARGIN_S = 0.5;

export interface HeaderBarProps {
  routineName: string;
  pathName: string;
  filePath: string;
  mode: 'workspace' | 'demo';
  solverSource?: 'cpp';
  hasProject: boolean;
  hasBackendError: boolean;
  isDirty: boolean;
  isRoutineDirty?: boolean;
  hasAnyDirtyRoutine?: boolean;
  hasRoutineErrors?: boolean;
  isSaving: boolean;
  isReloading?: boolean;
  cycleDurationS: number | null;
  routineDurationS?: number | null;
  routineEstimated?: boolean;
  // The routine runs actions whose length is unknown, so its time leaves them out.
  hasUntimedActions?: boolean;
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
  hasAnyDirtyRoutine = false,
  hasRoutineErrors = false,
  isSaving,
  isReloading = false,
  cycleDurationS,
  routineDurationS = null,
  routineEstimated = false,
  hasUntimedActions = false,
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
  const settingsRef = useRef<HTMLDetailsElement | null>(null);
  useDetailsDismiss(settingsRef);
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
  const anyRoutineDirty = isRoutineDirty || hasAnyDirtyRoutine;
  const anyDirty = isDirty || anyRoutineDirty;

  const saveTone: 'neutral' | 'ok' | 'warn' | 'error' = !hasProject
    ? hasBackendError
      ? 'error'
      : 'warn'
    : isDemo
      ? anyDirty
        ? 'warn'
        : 'neutral'
      : anyDirty
        ? 'warn'
        : 'ok';

  const saveLabel = !hasProject
    ? hasBackendError
      ? 'Backend offline'
      : 'Loading'
    : isDemo
      ? anyDirty
        ? 'Demo (unsaved locally)'
        : 'Demo (read-only)'
      : isDirty && anyRoutineDirty
        ? 'Unsaved path & routine'
        : isDirty
          ? 'Unsaved path'
          : anyRoutineDirty
            ? 'Unsaved routine'
            : 'Saved';

  const saveStateTitle = demoCopy
    ? `${demoCopy.lead} ${demoCopy.detail} · File: ${filePath}`
    : !hasProject
      ? 'No workspace loaded'
      : isDirty && anyRoutineDirty
        ? `Unsaved changes in path (${filePath}) and autonomous.toml.`
        : isDirty
          ? `Unsaved changes in ${filePath}.`
          : anyRoutineDirty
            ? 'Unsaved routine changes against autonomous.toml.'
            : `All changes saved (${filePath}).`;

  let linkLabel = 'Offline';
  let linkTone: 'neutral' | 'ok' | 'warn' | 'error' = 'neutral';
  if (telemetry.status === 'connected') {
    linkLabel = `Connected (${telemetry.target})`;
    linkTone = 'ok';
  } else if (telemetry.status === 'connecting') {
    linkLabel = 'Connecting…';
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
    anyDirty,
  );
  const pitTone: 'neutral' | 'ok' | 'warn' | 'error' =
    linkTone === 'error'
      ? 'error'
      : linkTone === 'warn' || configComparison?.tone === 'warn'
        ? 'warn'
        : linkTone === 'ok' || configComparison?.tone === 'ok'
          ? 'ok'
          : 'neutral';
  const pitTitleParts = [
    `Robot telemetry: ${telemetry.error ?? linkLabel}`,
    configComparison ? configComparison.detail : null,
  ].filter(Boolean);

  const modKey = primaryModLabel();
  const saveDisabled = isSaving || !hasProject || isDemo;
  const saveTitle = isDemo
    ? 'Demo mode is read-only — run auto_builder with --robot-dir to save to disk, or use Export in Paths.'
    : `Save active path (${filePath}) to disk (${modKey}+S)`;

  const cycleTitle = [
    hasUntimedActions
      ? 'Driving time only: how long an action takes is known when it runs'
      : null,
    routineDurationS !== null
      ? 'Paths timed by running the MPC controller; short drive_to moves by plan'
      : null,
    routineDurationS !== null &&
    cycleDurationS !== null &&
    Number.isFinite(cycleDurationS)
      ? `Path ${cycleDurationS.toFixed(2)} s`
      : null,
  ]
    .filter(Boolean)
    .join(' · ');

  return (
    <header className="app-header">
      <div className="header-identity">
        <span className="header-brand">
          talOS <strong>Auto</strong>
        </span>
        <div className="header-title-group">
          <h1
            className="header-title"
            title={
              hasProject
                ? `${routineName} · ${pathName} (${filePath})`
                : 'Auto Builder'
            }
          >
            <span>{routineName}</span>
            <span className="header-title-sep" aria-hidden="true">
              ·
            </span>
            <span className="mono header-title-path">{pathName}</span>
          </h1>
          <div className="header-path-row">
            <span
              className="save-state"
              data-tone={saveTone}
              data-testid="save-state"
              title={saveStateTitle}
            >
              <span className="status-dot" aria-hidden="true" />
              {saveLabel}
            </span>
          </div>
        </div>

        <div className="header-actions" role="group" aria-label="Workspace persistence">
          <button
            type="button"
            className={`btn btn-compact ${isDirty && hasProject && !isDemo ? 'btn-primary' : ''}`}
            onClick={onSave}
            disabled={saveDisabled}
            title={saveTitle}
            aria-label={isSaving ? 'Saving…' : 'Save path to disk'}
            data-testid="save-button"
          >
            <IconSave size={15} />
            <span>{isSaving ? 'Saving…' : 'Save path'}</span>
          </button>

          {onSaveRoutine && hasProject && isRoutineDirty && !isDemo && (
            <button
              type="button"
              className={`btn btn-compact ${!isDirty && !hasRoutineErrors ? 'btn-primary' : ''}`}
              disabled={hasRoutineErrors}
              onClick={onSaveRoutine}
              title={
                hasRoutineErrors
                  ? 'Fix routine errors before saving autonomous.toml.'
                  : 'Preview diff and save active routine to autonomous.toml'
              }
              data-testid="header-save-routine-button"
            >
              <IconSave size={15} />
              <span>Save routine</span>
            </button>
          )}
        </div>
      </div>

      <div
        className="cycle-readout"
        data-stale={hasBackendError || undefined}
        aria-label="Autonomous cycle time"
        title={cycleTitle}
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
          {hasBackendError ? (
            <span
              className="status-tag"
              data-tone="warn"
              data-testid="cycle-time-stale"
            >
              Stale
            </span>
          ) : (
            tone === 'error' && (
              <span
                className="status-tag"
                data-tone="error"
                data-testid="cycle-time-over-budget"
              >
                Over budget
              </span>
            )
          )}
        </div>
        <div className="cycle-meta">
          <span className="cycle-sub mono" data-testid="cycle-budget-label">
            {hasUntimedActions ? 'driving, ' : ''}of {budgetS.toFixed(2)} s
            {routineEstimated && !hasUntimedActions ? ' (est.)' : ''}
          </span>
        </div>
      </div>

      <div className="header-right">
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
            className="btn btn-compact pit-pill-btn"
            data-tone={pitTone}
            onClick={onOpenPitDialog}
            title={pitTitleParts.join(' · ')}
            aria-label={`Robot — ${linkLabel}${configComparison ? `, ${configComparison.label}` : ''}`}
            data-testid="pit-overlay-button"
          >
            <span className="status-dot" aria-hidden="true" />
            <IconRadio size={15} />
            <span>Robot</span>
            {telemetry.status !== 'offline' && (
              <span
                className="pit-pill-meta mono"
                data-testid="telemetry-link-status"
              >
                {linkLabel}
              </span>
            )}
            {configComparison && (
              <span
                className="pit-pill-badge"
                data-status={configComparison.status}
                data-testid="robot-match-status"
                title={configComparison.detail}
                aria-hidden="true"
              >
                {configComparison.status === 'matches'
                  ? 'Match'
                  : configComparison.status === 'differs'
                    ? 'Diff'
                    : 'Hash ?'}
              </span>
            )}
          </button>

          <details ref={settingsRef} className="toolbar-popover">
            <summary
              className="btn btn-icon toolbar-popover-trigger"
              aria-label="Settings"
              title="Settings"
              data-testid="header-settings"
            >
              <IconSliders size={15} />
            </summary>
            <div className="toolbar-popover-panel">
              {onReload && hasProject && !isDemo && (
                <button
                  type="button"
                  className="btn btn-compact"
                  onClick={onReload}
                  disabled={isReloading || isSaving}
                  title="Reload paths, routines, and config from disk"
                  aria-label={
                    isReloading ? 'Reloading…' : 'Reload workspace from disk'
                  }
                  data-testid="reload-button"
                >
                  <IconRefresh size={15} />
                  <span>{isReloading ? 'Reloading…' : 'Reload from disk'}</span>
                </button>
              )}
              {onFlipChange && (
                <div className="field-group">
                  <label className="field-label" htmlFor="flip-symmetry-select">
                    <span>Red side of the field</span>
                  </label>
                  <select
                    id="flip-symmetry-select"
                    className="select"
                    value={flip}
                    onChange={e => onFlipChange(e.target.value as AllianceFlip)}
                    data-testid="flip-symmetry-select"
                  >
                    <option value="rotate">Rotate 180°</option>
                    <option value="mirror">Mirror</option>
                  </select>
                  <p className="field-hint">
                    How a Blue path is turned into a Red one.
                  </p>
                </div>
              )}
              <button
                type="button"
                className="btn btn-compact"
                onClick={onThemeToggle}
                data-testid="theme-toggle"
              >
                {theme === 'light' ? <IconMoon size={15} /> : <IconSun size={15} />}
                <span>
                  {theme === 'light' ? 'Dark theme' : 'Light theme'}
                </span>
              </button>
            </div>
          </details>
        </div>
      </div>
    </header>
  );
};
