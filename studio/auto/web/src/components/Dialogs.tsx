// Native `<dialog>` overlays for confirmations, text prompts (rename/new),
// autonomous.toml diff-preview save, Red-alliance live-pose stamp verification,
// and Pit Overlay telemetry/manifest connection.

import React, {useEffect, useState} from 'react';
import {RAD_TO_DEG} from '../field_math';
import {normalizeManifestTarget} from '../path_helpers';
import type {
  AllianceFlip,
  Pose2D,
  RobotManifestResponse,
  RoutineStepError,
  RoutineValidationWarning,
  TelemetryConnectionState,
} from '../types';
import {primaryModLabel} from '../useAutoKeyboardShortcuts';
import {ModalDialog, TextField} from './FormFields';

export interface ConfirmDialogProps {
  open: boolean;
  title: string;
  message: string;
  confirmLabel: string;
  danger?: boolean;
  onConfirm: () => void;
  onCancel: () => void;
}

export const ConfirmDialog: React.FC<ConfirmDialogProps> = ({
  open,
  title,
  message,
  confirmLabel,
  danger = true,
  onConfirm,
  onCancel,
}) => (
  <ModalDialog
    open={open}
    titleId="confirm-title"
    title={title}
    onClose={onCancel}
    footer={
      <>
        <button
          type="button"
          className="btn"
          autoFocus={danger}
          data-autofocus={danger ? 'true' : undefined}
          onClick={onCancel}
          data-testid="confirm-dialog-cancel"
        >
          Cancel
        </button>
        <button
          type="button"
          className={`btn ${danger ? 'btn-danger' : 'btn-primary'}`}
          autoFocus={!danger}
          data-autofocus={!danger ? 'true' : undefined}
          onClick={onConfirm}
          data-testid="confirm-dialog-accept"
        >
          {confirmLabel}
        </button>
      </>
    }
  >
    <p className="dialog-lead">{message}</p>
  </ModalDialog>
);

export interface PromptDialogProps {
  open: boolean;
  title: string;
  label: string;
  initialValue: string;
  confirmLabel: string;
  placeholder?: string;
  hint?: string;
  onSubmit: (value: string) => void;
  onCancel: () => void;
}

export const PromptDialog: React.FC<PromptDialogProps> = ({
  open,
  title,
  label,
  initialValue,
  confirmLabel,
  placeholder,
  hint,
  onSubmit,
  onCancel,
}) => {
  const [value, setValue] = useState(initialValue);

  useEffect(() => {
    if (open) setValue(initialValue);
  }, [initialValue, open]);

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    if (!value.trim()) return;
    onSubmit(value.trim());
  };

  return (
    <ModalDialog
      open={open}
      titleId="prompt-dialog-title"
      title={title}
      testId="prompt-dialog"
      onClose={onCancel}
      onSubmit={handleSubmit}
      footer={
        <>
          <button type="button" className="btn" onClick={onCancel}>
            Cancel
          </button>
          <button
            type="submit"
            className="btn btn-primary"
            disabled={!value.trim()}
            data-testid="prompt-dialog-submit"
          >
            {confirmLabel}
          </button>
        </>
      }
    >
      <TextField
        id="prompt-dialog-input"
        label={label}
        value={value}
        placeholder={placeholder}
        hint={hint}
        autoFocus
        onChange={setValue}
        onKeyDown={e => {
          if (e.key === 'Enter' && e.nativeEvent.isComposing) {
            e.preventDefault();
          }
        }}
        testId="prompt-dialog-input"
      />
    </ModalDialog>
  );
};

export interface SaveRoutineDialogProps {
  open: boolean;
  routineName: string;
  autonomousTomlPath: string;
  unifiedDiff: string;
  warnings: readonly RoutineValidationWarning[];
  errors?: readonly RoutineStepError[];
  isValidating?: boolean;
  validationOk?: boolean;
  isSaving: boolean;
  onConfirm: () => void;
  onCancel: () => void;
}

export const SaveRoutineDialog: React.FC<SaveRoutineDialogProps> = ({
  open,
  routineName,
  autonomousTomlPath,
  unifiedDiff,
  warnings,
  errors = [],
  isValidating = false,
  validationOk = true,
  isSaving,
  onConfirm,
  onCancel,
}) => {
  const trimmedDiff = unifiedDiff.trim();
  const diffLines = trimmedDiff ? unifiedDiff.split('\n') : [];
  const canConfirm = !isSaving && !isValidating && validationOk;
  return (
    <ModalDialog
      open={open}
      titleId="save-routine-title"
      title={`Save routine “${routineName}” to ${autonomousTomlPath || 'autonomous.toml'}`}
      wide
      lightDismiss
      testId="save-routine-dialog"
      onClose={onCancel}
      footer={
        <>
          <button
            type="button"
            className="btn"
            autoFocus
            data-autofocus="true"
            onClick={onCancel}
          >
            Cancel
          </button>
          <button
            type="button"
            className="btn btn-primary"
            disabled={!canConfirm}
            onClick={onConfirm}
            data-testid="save-routine-confirm"
          >
            {isSaving
              ? 'Writing…'
              : isValidating
                ? 'Validating…'
                : 'Write autonomous.toml'}
          </button>
        </>
      }
    >
      <p className="dialog-lead">
        Review the comment-preserving unified diff before writing{' '}
        <span className="mono">{autonomousTomlPath || 'autonomous.toml'}</span>{' '}
        atomically to disk.
      </p>

      {errors.length > 0 && (
        <div className="notice-box" data-tone="error" role="alert">
          <strong>
            {errors.length} validation error{errors.length === 1 ? '' : 's'}:
          </strong>{' '}
          {errors.map(e => e.message).join(' · ')}
        </div>
      )}

      {warnings.length > 0 && (
        <div className="notice-box" data-tone="warn">
          <strong>
            {warnings.length} warning{warnings.length === 1 ? '' : 's'}:
          </strong>{' '}
          {warnings.map(w => w.message).join(' · ')}
        </div>
      )}

      {isValidating ? (
        <p className="dialog-lead dialog-lead-muted" data-testid="save-routine-validating">
          Validating routine and computing unified diff…
        </p>
      ) : diffLines.length === 0 ? (
        <p className="dialog-lead dialog-lead-muted" data-testid="save-routine-empty-diff">
          No changes against{' '}
          <span className="mono">{autonomousTomlPath || 'autonomous.toml'}</span>.
        </p>
      ) : (
        <pre
          className="code-block"
          tabIndex={0}
          data-testid="save-routine-diff-preview"
        >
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
      )}
    </ModalDialog>
  );
};

export interface RedStampDialogProps {
  open: boolean;
  redPose: Pose2D | null;
  bluePose: Pose2D | null;
  flip?: AllianceFlip;
  poseStdM: number;
  source: string;
  onConfirm: () => void;
  onCancel: () => void;
}

export const RedStampDialog: React.FC<RedStampDialogProps> = ({
  open,
  redPose,
  bluePose,
  flip = 'rotate',
  poseStdM,
  source,
  onConfirm,
  onCancel,
}) => (
  <ModalDialog
    open={open}
    titleId="red-stamp-title"
    title="Confirm Red-alliance pose stamp"
    testId="red-stamp-dialog"
    onClose={onCancel}
    footer={
      <>
        <button
          type="button"
          className="btn"
          autoFocus
          data-autofocus="true"
          onClick={onCancel}
        >
          Cancel
        </button>
        <button
          type="button"
          className="btn btn-primary"
          onClick={onConfirm}
          data-testid="red-stamp-confirm"
        >
          Stamp Blue waypoint
        </button>
      </>
    }
  >
    <p className="dialog-lead">
      Active perspective is{' '}
      <strong>
        Red alliance ({flip === 'mirror' ? 'mirror' : 'rotate 180°'})
      </strong>
      . Path files store the Blue-alliance path so autonomous flips cleanly on
      both sides. Verify both poses before stamping.
    </p>

    {redPose && bluePose && (
      <div className="pose-compare-grid">
        {(
          [
            ['Red field pose (live)', redPose],
            ['Stored Blue pose', bluePose],
          ] as const
        ).map(([heading, pose]) => (
          <div key={heading} className="pose-compare-col">
            <h3>{heading}</h3>
            <dl className="kv-list">
              <dt>X</dt>
              <dd>{pose.x_m.toFixed(3)} m</dd>
              <dt>Y</dt>
              <dd>{pose.y_m.toFixed(3)} m</dd>
              <dt>Yaw</dt>
              <dd>{(pose.yaw_rad * RAD_TO_DEG).toFixed(1)} deg</dd>
            </dl>
          </div>
        ))}
      </div>
    )}

    <div className="notice-box">
      Provenance: <span className="mono">{source}</span> · localization σ ={' '}
      <span className="mono">±{poseStdM.toFixed(4)} m</span>
    </div>
  </ModalDialog>
);

export interface PitOverlayDialogProps {
  open: boolean;
  telemetry: TelemetryConnectionState;
  showLiveTrail: boolean;
  manifestResult: RobotManifestResponse | null;
  localConfigSha256: string;
  manifestLoading: boolean;
  onConnect: (target: string) => void;
  onDisconnect: () => void;
  onStartReplay: () => void;
  onCheckManifest: (target: string) => void;
  onToggleTrail: (show: boolean) => void;
  onClose: () => void;
}

export const PitOverlayDialog: React.FC<PitOverlayDialogProps> = ({
  open,
  telemetry,
  showLiveTrail,
  manifestResult,
  localConfigSha256,
  manifestLoading,
  onConnect,
  onDisconnect,
  onStartReplay,
  onCheckManifest,
  onToggleTrail,
  onClose,
}) => {
  const [target, setTarget] = useState(telemetry.target || '10.0.0.2:5800');
  const isConnected = telemetry.status === 'connected';
  const isOffline = telemetry.status === 'offline';

  return (
    <ModalDialog
      open={open}
      titleId="pit-dialog-title"
      title="Pit Telemetry Overlay & Robot Manifest"
      lightDismiss
      testId="pit-overlay-dialog"
      onClose={onClose}
      footer={
        <button type="button" className="btn" onClick={onClose}>
          Close
        </button>
      }
    >
      <p className="dialog-lead dialog-lead-muted">
        Read-only pit telemetry subscribes to{' '}
        <span className="mono">/telemetry</span> for live pose overlay and
        waypoint stamping (requires localized pose fresher than 500 ms). No
        robot commands are ever sent from this tool.
      </p>

      <div className="notice-box" data-testid="pit-dialog-status">
        <strong>Link status:</strong>{' '}
        <span className="mono">
          {telemetry.status === 'connected'
            ? `Connected to ${telemetry.target}`
            : telemetry.status === 'connecting'
              ? `Connecting to ${telemetry.target}…`
              : telemetry.status === 'stale'
                ? `Stale (${telemetry.age_ms !== null ? `${Math.round(telemetry.age_ms)} ms` : 'age ?'})`
                : telemetry.status === 'error'
                  ? 'Link error'
                  : 'Offline'}
        </span>
      </div>

      <TextField
        id="pit-target-input"
        label="Robot bridge address"
        unit="host:port or ws://…"
        value={target}
        placeholder="10.0.0.2:5800"
        autoFocus
        onChange={setTarget}
        testId="pit-target-input"
      />

      <div className="btn-row">
        {!isConnected && (
          <button
            type="button"
            className="btn btn-primary"
            onClick={() => onConnect(target)}
            data-testid="pit-connect-button"
          >
            Connect telemetry
          </button>
        )}
        {!isOffline && (
          <button
            type="button"
            className="btn btn-danger"
            onClick={onDisconnect}
            data-testid="pit-disconnect-button"
          >
            Disconnect
          </button>
        )}
        <button
          type="button"
          className="btn"
          disabled={manifestLoading}
          onClick={() => onCheckManifest(normalizeManifestTarget(target))}
          data-testid="pit-manifest-button"
        >
          {manifestLoading ? 'Checking…' : 'Check robot manifest'}
        </button>
        <button
          type="button"
          className="btn"
          onClick={onStartReplay}
          data-testid="pit-replay-button"
        >
          Offline replay stream
        </button>
      </div>

      <label className="checkbox-row" htmlFor="pit-live-trail-checkbox">
        <input
          id="pit-live-trail-checkbox"
          type="checkbox"
          checked={showLiveTrail}
          onChange={e => onToggleTrail(e.target.checked)}
        />
        <span>Draw live pose trail on field canvas</span>
      </label>

      {telemetry.error && (
        <div className="notice-box" data-tone="error" role="alert">
          {telemetry.error}
        </div>
      )}

      {manifestResult &&
        (manifestResult.ok ? (
          (() => {
            const rSha = (manifestResult.config_sha256 ?? '').trim();
            const lSha = localConfigSha256.trim();
            const liveStatus =
              rSha && lSha
                ? rSha === lSha
                  ? 'matches'
                  : 'differs'
                : 'unknown';
            return (
              <div className="notice-box" data-testid="manifest-summary">
                <dl className="kv-list">
                  <dt>Target</dt>
                  <dd>{manifestResult.target}</dd>
                  <dt>Config status</dt>
                  <dd>
                    {liveStatus === 'matches'
                      ? 'Config matches robot'
                      : liveStatus === 'differs'
                        ? 'Config differs from robot (full bundle config_sha256)'
                        : 'Config hash unknown'}
                  </dd>
                  <dt>Robot config SHA</dt>
                  <dd>
                    {rSha
                      ? rSha.slice(0, 16)
                      : '(empty — source or //:sim launch)'}
                  </dd>
                  <dt>Subsystems</dt>
                  <dd>
                    {manifestResult.declared_subsystems?.join(', ') ?? '—'}
                  </dd>
                </dl>
                {manifestResult.reason && liveStatus !== 'matches' && (
                  <p className="manifest-reason">{manifestResult.reason}</p>
                )}
              </div>
            );
          })()
        ) : (
          <div className="notice-box" data-tone="error" role="alert">
            Manifest check failed (Config hash unknown): {manifestResult.error}
          </div>
        ))}
    </ModalDialog>
  );
};

export interface ShortcutsHelpDialogProps {
  open: boolean;
  onClose: () => void;
}

export const ShortcutsHelpDialog: React.FC<ShortcutsHelpDialogProps> = ({
  open,
  onClose,
}) => {
  const mod = primaryModLabel();
  return (
    <ModalDialog
      open={open}
      titleId="shortcuts-help-title"
      title="Keyboard Shortcuts"
      lightDismiss
      testId="shortcuts-help-dialog"
      onClose={onClose}
      footer={
        <button
          type="button"
          className="btn btn-primary"
          autoFocus
          data-autofocus="true"
          onClick={onClose}
        >
          Close
        </button>
      }
    >
      <dl className="kv-list">
        <dt>{mod}+S</dt>
        <dd>Save active spatial path</dd>
        <dt>{mod}+Z</dt>
        <dd>Undo active path edit</dd>
        <dt>
          {mod}+Shift+Z / Ctrl+Y
        </dt>
        <dd>Redo active path edit</dd>
        <dt>Space</dt>
        <dd>Play / pause trajectory preview</dd>
        <dt>1 – 7</dt>
        <dd>Select drawing tool (Select, Waypoint, Insert, Obstacle, Gate, Zone, Event)</dd>
        <dt>Delete / Backspace</dt>
        <dd>Delete selected canvas item or routine step (with confirmation)</dd>
        <dt>Escape</dt>
        <dd>Clear selection and return to Select tool</dd>
        <dt>?</dt>
        <dd>Show keyboard shortcuts</dd>
      </dl>
    </ModalDialog>
  );
};
