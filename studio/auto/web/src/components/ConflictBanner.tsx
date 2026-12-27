// Non-destructive on-disk SHA-256 conflict banner for HTTP 409 responses.
// Keeps unsaved editor state intact and offers two explicit resolutions:
// reload authoritative state from disk, or explicitly overwrite disk with force.

import React from 'react';
import {AUTO_BUILDER_DEMO_COMMAND} from '../api_client';
import type {DiskConflictDetail} from '../types';
import {IconAlert} from './Icons';

export interface DiskConflictBannerProps {
  conflict: DiskConflictDetail;
  isBusy: boolean;
  onReloadFromDisk: () => void;
  onOverwriteDisk: () => void;
}

function formatHashSummary(expectedSha: string, actualSha: string): string {
  const exp = expectedSha.trim().slice(0, 8);
  const act = actualSha.trim().slice(0, 8);
  if (exp && act) return `(disk ${act} ≠ loaded ${exp})`;
  if (!exp && act) return `(created externally on disk: ${act})`;
  if (exp && !act) return `(removed on disk; loaded ${exp})`;
  return '';
}

export const DiskConflictBanner: React.FC<DiskConflictBannerProps> = ({
  conflict,
  isBusy,
  onReloadFromDisk,
  onOverwriteDisk,
}) => {
  const hashSummary = formatHashSummary(
    conflict.expected_sha256,
    conflict.actual_sha256,
  );
  return (
    <div
      className="banner"
      data-tone="warn"
      role="alert"
      data-testid="disk-conflict-banner"
    >
      <div className="banner-copy">
        <IconAlert />
        <span>
          <strong>Disk conflict</strong> on{' '}
          <code className="mono">{conflict.path}</code>: {conflict.error}. Local
          edits remain Unsaved.
          {hashSummary ? (
            <>
              {' '}
              <span className="mono">{hashSummary}</span>
            </>
          ) : null}
        </span>
      </div>
      <div className="banner-actions">
        <button
          type="button"
          className="btn btn-primary"
          disabled={isBusy}
          onClick={onReloadFromDisk}
          data-testid="conflict-reload-button"
        >
          Reload from disk
        </button>
        <button
          type="button"
          className="btn btn-danger"
          disabled={isBusy}
          onClick={onOverwriteDisk}
          data-testid="conflict-overwrite-button"
        >
          Overwrite disk
        </button>
      </div>
    </div>
  );
};

export interface OfflineBackendNoticeProps {
  isStaticPreview: boolean;
  error: string;
  onRetry: () => void;
}

export const OfflineBackendNotice: React.FC<OfflineBackendNoticeProps> = ({
  isStaticPreview,
  error,
  onRetry,
}) => (
  <section
    className="offline-notice"
    role="status"
    data-testid="offline-backend-notice"
    data-static-preview={isStaticPreview ? 'true' : 'false'}
  >
    <h2 className="offline-notice-title">
      {isStaticPreview
        ? 'Auto Builder backend not attached (static preview)'
        : 'Waiting for local auto_builder backend'}
    </h2>
    <p className="inspector-empty offline-notice-body" data-testid="loading-state">
      {isStaticPreview
        ? 'Physics solving, Choreo import, and routine validation run in the local C++ auto_builder server. Start demo mode locally:'
        : 'Waiting for local auto_builder backend to become reachable… Start demo mode or a robot workspace locally:'}
    </p>
    <pre className="code-block" tabIndex={0} data-testid="demo-server-command">
      {AUTO_BUILDER_DEMO_COMMAND}
    </pre>
    <p className="inspector-hint">
      For an editable robot workspace, pass <code>--robot-dir &lt;path&gt;</code>{' '}
      instead of <code>--demo</code>. {error}
    </p>
    <div className="btn-row">
      <button
        type="button"
        className="btn btn-primary"
        onClick={onRetry}
        data-testid="offline-retry-button"
      >
        Retry connection
      </button>
    </div>
  </section>
);
