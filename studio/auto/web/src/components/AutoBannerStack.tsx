// Top-of-workspace alert and status banner stack: backend availability,
// disk-conflict resolution, save/solver errors, narrow-viewport Viewer mode
// notice, and collapsible workspace/solver warnings.

import React from 'react';
import type {
  EvaluateSuccessResponse,
  ProjectResponse,
  RolloutSuccessResponse,
  RoutineEvaluateSuccessResponse,
} from '../types';
import type {PathDiskConflict} from '../usePathController';
import type {RoutineDiskConflict} from '../useRoutineController';
import {DiskConflictBanner} from './ConflictBanner';
import {IconAlert} from './Icons';
import {WarningsPanel} from './WarningsPanel';

export interface AutoBannerStackProps {
  project: ProjectResponse | null;
  backendError: string | null;
  diskConflict: PathDiskConflict | RoutineDiskConflict | null;
  saveError: string | null;
  actionError?: string | null;
  evalError: string | null;
  routineEvalError?: string | null;
  isViewerMode: boolean;
  isConflictBusy: boolean;
  evaluation: EvaluateSuccessResponse | null;
  rollout?: RolloutSuccessResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  onRetryBackend: () => void;
  onReloadFromDisk: () => void;
  onOverwriteConflict: () => void;
  onDismissSaveError: () => void;
  onDismissActionError?: () => void;
  onScrubToS: (sM: number) => void;
  onSelectStep: (stepIndex: number) => void;
}

export const AutoBannerStack: React.FC<AutoBannerStackProps> = ({
  project,
  backendError,
  diskConflict,
  saveError,
  actionError = null,
  evalError,
  routineEvalError = null,
  isViewerMode,
  isConflictBusy,
  evaluation,
  rollout = null,
  routineEval,
  onRetryBackend,
  onReloadFromDisk,
  onOverwriteConflict,
  onDismissSaveError,
  onDismissActionError,
  onScrubToS,
  onSelectStep,
}) => (
  <div className="banner-stack">
    {backendError && (
      <div
        className="banner"
        data-tone="error"
        role="alert"
        data-testid="backend-error-banner"
      >
        <div className="banner-copy">
          <IconAlert />
          <span>{backendError}</span>
        </div>
        <div className="banner-actions">
          <button
            type="button"
            className="btn"
            onClick={onRetryBackend}
            data-testid="retry-backend-button"
          >
            Retry connection
          </button>
        </div>
      </div>
    )}

    {diskConflict && (
      <DiskConflictBanner
        conflict={diskConflict}
        isBusy={isConflictBusy}
        onReloadFromDisk={onReloadFromDisk}
        onOverwriteDisk={onOverwriteConflict}
      />
    )}

    {saveError && (
      <div
        className="banner"
        data-tone="error"
        role="alert"
        data-testid="save-error-banner"
      >
        <div className="banner-copy">
          <IconAlert />
          <span>Save failed (changes remain Unsaved): {saveError}</span>
        </div>
        <div className="banner-actions">
          <button
            type="button"
            className="btn"
            onClick={onDismissSaveError}
          >
            Dismiss
          </button>
        </div>
      </div>
    )}

    {actionError && (
      <div
        className="banner"
        data-tone="error"
        role="alert"
        data-testid="action-error-banner"
      >
        <div className="banner-copy">
          <IconAlert />
          <span>{actionError}</span>
        </div>
        {onDismissActionError && (
          <div className="banner-actions">
            <button
              type="button"
              className="btn"
              onClick={onDismissActionError}
            >
              Dismiss
            </button>
          </div>
        )}
      </div>
    )}

    {evalError && (
      <div
        className="banner"
        data-tone="error"
        role="alert"
        data-testid="eval-error-banner"
      >
        <div className="banner-copy">
          <IconAlert />
          <span>Solver error: {evalError}</span>
        </div>
      </div>
    )}

    {routineEvalError && (
      <div
        className="banner"
        data-tone="warn"
        role="alert"
        data-testid="routine-eval-error-banner"
      >
        <div className="banner-copy">
          <IconAlert />
          <span>Routine evaluation error: {routineEvalError}</span>
        </div>
      </div>
    )}

    {isViewerMode && (
      <div
        className="banner"
        data-tone="warn"
        data-testid="viewer-mode-banner"
      >
        <div className="banner-copy">
          <span>
            Geometry editing is disabled below 768px — switch to a wider
            screen to drag waypoints.
          </span>
        </div>
      </div>
    )}

    {project && (
      <WarningsPanel
        loadWarnings={project.load_warnings ?? []}
        evaluation={evaluation}
        rollout={rollout}
        routineEval={routineEval}
        onScrubToS={onScrubToS}
        onSelectStep={onSelectStep}
      />
    )}
  </div>
);
