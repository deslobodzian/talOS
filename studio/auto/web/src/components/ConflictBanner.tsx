// Non-destructive on-disk SHA-256 conflict banner for HTTP 409 responses.
// Keeps unsaved editor state intact and offers two explicit resolutions:
// reload authoritative state from disk, or explicitly overwrite disk with force.

import React from 'react';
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
