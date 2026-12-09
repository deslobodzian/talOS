// Native `<dialog>` overlays for confirmations, text prompts (rename/new),
// autonomous.toml diff-preview save, Red-alliance live-pose stamp verification,
// and Pit Overlay telemetry/manifest connection.

import React, {useEffect, useRef, useState} from 'react';
import {RAD_TO_DEG} from '../field_math';
import {normalizeManifestTarget} from '../path_helpers';
import type {
  AllianceFlip,
  Pose2D,
  RobotManifestResponse,
  RoutineValidationWarning,
  TelemetryConnectionState,
} from '../types';
import {IconClose} from './Icons';

function useNativeDialog(open: boolean, onClose: () => void) {
  const ref = useRef<HTMLDialogElement | null>(null);
  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    if (open && !el.open) {
      el.showModal();
    } else if (!open && el.open) {
      el.close();
    }
  }, [open]);

  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    const handleCancel = (e: Event) => {
      e.preventDefault();
      onClose();
    };
    el.addEventListener('cancel', handleCancel);
    return () => el.removeEventListener('cancel', handleCancel);
  }, [onClose]);

  return ref;
}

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
}) => {
  const ref = useNativeDialog(open, onCancel);
  return (
    <dialog ref={ref} className="auto-dialog" aria-labelledby="confirm-title">
      <div className="dialog-head">
        <h2 id="confirm-title" className="dialog-title">
          {title}
        </h2>
        <button
          type="button"
          className="btn btn-icon"
          onClick={onCancel}
          aria-label="Close dialog"
        >
          <IconClose />
        </button>
      </div>
      <div className="dialog-body">
        <p style={{margin: 0, maxWidth: '65ch'}}>{message}</p>
      </div>
      <div className="dialog-foot">
        <button type="button" className="btn" onClick={onCancel}>
          Cancel
        </button>
        <button
          type="button"
          className={`btn ${danger ? 'btn-danger' : 'btn-primary'}`}
          onClick={onConfirm}
          data-testid="confirm-dialog-accept"
        >
          {confirmLabel}
        </button>
      </div>
    </dialog>
  );
};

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
  const ref = useNativeDialog(open, onCancel);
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
    <dialog
      ref={ref}
      className="auto-dialog"
      aria-labelledby="prompt-dialog-title"
      data-testid="prompt-dialog"
    >
      <form onSubmit={handleSubmit}>
        <div className="dialog-head">
          <h2 id="prompt-dialog-title" className="dialog-title">
            {title}
          </h2>
          <button
            type="button"
            className="btn btn-icon"
            onClick={onCancel}
            aria-label="Close dialog"
          >
            <IconClose />
          </button>
        </div>
        <div className="dialog-body">
          <div className="field-group">
            <label className="field-label" htmlFor="prompt-dialog-input">
              <span>{label}</span>
            </label>
            <input
              id="prompt-dialog-input"
              className="input mono"
              type="text"
              value={value}
              placeholder={placeholder}
              onChange={e => setValue(e.target.value)}
              data-testid="prompt-dialog-input"
            />
          </div>
          {hint && <p className="inspector-empty" style={{margin: 0}}>{hint}</p>}
        </div>
        <div className="dialog-foot">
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
        </div>
      </form>
    </dialog>
  );
};

export interface SaveRoutineDialogProps {
  open: boolean;
  routineName: string;
  autonomousTomlPath: string;
  unifiedDiff: string;
  warnings: readonly RoutineValidationWarning[];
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
  isSaving,
  onConfirm,
  onCancel,
}) => {
  const ref = useNativeDialog(open, onCancel);
  const diffLines = unifiedDiff.split('\n');
  return (
    <dialog
      ref={ref}
      className="auto-dialog auto-dialog-wide"
      aria-labelledby="save-routine-title"
      data-testid="save-routine-dialog"
    >
      <div className="dialog-head">
        <h2 id="save-routine-title" className="dialog-title">
          Save routine “{routineName}” to {autonomousTomlPath || 'autonomous.toml'}
        </h2>
        <button
          type="button"
          className="btn btn-icon"
          onClick={onCancel}
          aria-label="Close dialog"
        >
          <IconClose />
        </button>
      </div>
      <div className="dialog-body">
        <p style={{margin: 0, maxWidth: '65ch'}}>
          Review the comment-preserving unified diff before writing{' '}
          <span className="mono">{autonomousTomlPath || 'autonomous.toml'}</span>{' '}
          atomically to disk.
        </p>

        {warnings.length > 0 && (
          <div className="notice-box" data-tone="warn">
            <strong>
              {warnings.length} warning{warnings.length === 1 ? '' : 's'}:
            </strong>{' '}
            {warnings.map(w => w.message).join(' · ')}
          </div>
        )}

        <pre className="code-block" data-testid="save-routine-diff-preview">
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
      </div>
      <div className="dialog-foot">
        <button type="button" className="btn" onClick={onCancel}>
          Cancel
        </button>
        <button
          type="button"
          className="btn btn-primary"
          disabled={isSaving}
          onClick={onConfirm}
          data-testid="save-routine-confirm"
        >
          {isSaving ? 'Writing…' : 'Write autonomous.toml'}
        </button>
      </div>
    </dialog>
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
}) => {
  const ref = useNativeDialog(open, onCancel);
  return (
    <dialog
      ref={ref}
      className="auto-dialog"
      aria-labelledby="red-stamp-title"
      data-testid="red-stamp-dialog"
    >
      <div className="dialog-head">
        <h2 id="red-stamp-title" className="dialog-title">
          Confirm Red-alliance pose stamp
        </h2>
        <button
          type="button"
          className="btn btn-icon"
          onClick={onCancel}
          aria-label="Close dialog"
        >
          <IconClose />
        </button>
      </div>
      <div className="dialog-body">
        <p style={{margin: 0, maxWidth: '65ch'}}>
          Active perspective is{' '}
          <strong>
            Red alliance ({flip === 'mirror' ? 'mirror' : 'rotate 180°'})
          </strong>
          . Path files store Blue-origin coordinates so autonomous flips cleanly
          on both sides. Verify both poses before stamping.
        </p>

        {redPose && bluePose && (
          <div className="pose-compare-grid">
            <div className="pose-compare-col">
              <h4>Red field pose (live)</h4>
              <dl className="kv-list">
                <dt>X</dt>
                <dd>{redPose.x_m.toFixed(3)} m</dd>
                <dt>Y</dt>
                <dd>{redPose.y_m.toFixed(3)} m</dd>
                <dt>Yaw</dt>
                <dd>{(redPose.yaw_rad * RAD_TO_DEG).toFixed(1)} deg</dd>
              </dl>
            </div>
            <div className="pose-compare-col">
              <h4>Stored Blue-origin pose</h4>
              <dl className="kv-list">
                <dt>X</dt>
                <dd>{bluePose.x_m.toFixed(3)} m</dd>
                <dt>Y</dt>
                <dd>{bluePose.y_m.toFixed(3)} m</dd>
                <dt>Yaw</dt>
                <dd>{(bluePose.yaw_rad * RAD_TO_DEG).toFixed(1)} deg</dd>
              </dl>
            </div>
          </div>
        )}

        <div className="notice-box">
          Provenance: <span className="mono">{source}</span> · localization σ ={' '}
          <span className="mono">±{poseStdM.toFixed(4)} m</span>
        </div>
      </div>
      <div className="dialog-foot">
        <button type="button" className="btn" onClick={onCancel}>
          Cancel
        </button>
        <button
          type="button"
          className="btn btn-primary"
          onClick={onConfirm}
          data-testid="red-stamp-confirm"
        >
          Stamp Blue-origin waypoint
        </button>
      </div>
    </dialog>
  );
};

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
  const ref = useNativeDialog(open, onClose);
  const [target, setTarget] = useState(telemetry.target || '10.0.0.2:5800');

  const isConnectedOrActive = telemetry.status !== 'offline';

  return (
    <dialog
      ref={ref}
      className="auto-dialog"
      aria-labelledby="pit-dialog-title"
      data-testid="pit-overlay-dialog"
    >
      <div className="dialog-head">
        <h2 id="pit-dialog-title" className="dialog-title">
          Pit Telemetry Overlay &amp; Robot Manifest
        </h2>
        <button
          type="button"
          className="btn btn-icon"
          onClick={onClose}
          aria-label="Close dialog"
        >
          <IconClose />
        </button>
      </div>

      <div className="dialog-body">
        <p style={{margin: 0, maxWidth: '65ch', color: 'var(--text-secondary)'}}>
          Read-only pit telemetry subscribes to{' '}
          <span className="mono">/telemetry</span> for live pose overlay and
          waypoint stamping (requires localized pose fresher than 500 ms). No
          robot commands are ever sent from this tool.
        </p>

        <div className="field-group">
          <label className="field-label" htmlFor="pit-target-input">
            <span>Robot bridge address</span>
            <span className="field-unit">host:port or ws://…</span>
          </label>
          <input
            id="pit-target-input"
            className="input mono"
            type="text"
            value={target}
            onChange={e => setTarget(e.target.value)}
            placeholder="10.0.0.2:5800"
            data-testid="pit-target-input"
          />
        </div>

        <div className="btn-row">
          {!isConnectedOrActive ? (
            <button
              type="button"
              className="btn btn-primary"
              onClick={() => onConnect(target)}
              data-testid="pit-connect-button"
            >
              Connect telemetry
            </button>
          ) : (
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

        <label className="checkbox-row">
          <input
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
                    <p style={{margin: '8px 0 0 0', fontSize: 12}}>
                      {manifestResult.reason}
                    </p>
                  )}
                </div>
              );
            })()
          ) : (
            <div className="notice-box" data-tone="error" role="alert">
              Manifest check failed (Config hash unknown):{' '}
              {manifestResult.error}
            </div>
          ))}
      </div>

      <div className="dialog-foot">
        <button type="button" className="btn" onClick={onClose}>
          Close
        </button>
      </div>
    </dialog>
  );
};
