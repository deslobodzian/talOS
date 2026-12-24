// Concise MPCC Rollout summary card & editable plant-lag / delay / wall
// clearance margin controls rendered inside `PathSettingsInspector`
// (REQ-DEV-51, REQ-DEV-57).

import React from 'react';
import {RAD_TO_DEG} from '../field_math';
import {MAX_CLEARANCE_MARGIN_M, MAX_ROLLOUT_LAG_S} from '../path_helpers';
import type {
  EvaluateSuccessResponse,
  RolloutSettings,
  RolloutSuccessResponse,
} from '../types';
import {NumberField} from './FormFields';

export interface RolloutSummaryCardProps {
  evaluation: EvaluateSuccessResponse | null;
  rollout: RolloutSuccessResponse | null;
  rolloutLoading?: boolean;
  rolloutError?: string | null;
  rolloutSettings: RolloutSettings;
  onRolloutSettingsChange?: (next: RolloutSettings) => void;
}

export const LAG_ASSUMPTION_LABEL =
  'Assumed — measure with drivetrain_char (Task 3)';

const MS_PER_S = 1000;
const CM_PER_M = 100;
const MAX_LAG_MS = MAX_ROLLOUT_LAG_S * MS_PER_S;
const MAX_MARGIN_CM = MAX_CLEARANCE_MARGIN_M * CM_PER_M;

export const RolloutSummaryCard: React.FC<RolloutSummaryCardProps> = ({
  evaluation,
  rollout,
  rolloutLoading = false,
  rolloutError = null,
  rolloutSettings,
  onRolloutSettingsChange,
}) => {
  const wallClearance =
    rollout?.wall_clearance ?? evaluation?.wall_clearance ?? null;
  const isAssumed = rollout ? rollout.lag_is_assumption : true;

  const cardTone: 'neutral' | 'warn' | 'error' =
    wallClearance?.collided || (rollout && !rollout.finished)
      ? 'error'
      : wallClearance?.below_margin || rollout?.any_fallback
        ? 'warn'
        : 'neutral';

  const plantLagMs = Math.round(rolloutSettings.velocity_lag_s * MS_PER_S);
  const pureDelayMs = Math.round(rolloutSettings.delay_s * MS_PER_S);
  const marginCm = Number(
    (rolloutSettings.clearance_margin_m * CM_PER_M).toFixed(1),
  );

  return (
    <section className="rollout-section" data-testid="rollout-section">
      <div className="section-head">
        <h3 className="section-title">MPCC rollout &amp; walls</h3>
        {rolloutLoading && (
          <span className="item-meta mono" data-testid="rollout-loading">
            Simulating…
          </span>
        )}
      </div>

      <div
        className="req-actual-summary rollout-summary-card"
        data-tone={cardTone}
        data-testid="rollout-summary-card"
      >
        {rollout ? (
          <>
            <div className="req-actual-row mono">
              <span>
                Rollout{' '}
                <strong data-testid="rollout-duration-value">
                  {rollout.duration_s.toFixed(2)} s
                </strong>
                {evaluation && (
                  <span className="req-actual-muted">
                    {' '}
                    (ideal {evaluation.duration_s.toFixed(2)} s)
                  </span>
                )}
              </span>
              <span
                className="status-tag dyn-override-badge"
                data-tone={
                  !rollout.finished
                    ? 'error'
                    : rollout.any_fallback
                      ? 'warn'
                      : 'ok'
                }
                data-testid="rollout-status-badge"
              >
                {!rollout.finished
                  ? 'Did not finish'
                  : rollout.any_fallback
                    ? 'Fallback'
                    : 'Finished'}
              </span>
            </div>
            <div className="req-actual-row req-actual-sub mono">
              <span>
                Contour {(rollout.max_abs_contour_m * CM_PER_M).toFixed(1)} cm
              </span>
              <span>
                Hdg err{' '}
                {(rollout.max_abs_heading_error_rad * RAD_TO_DEG).toFixed(1)}°
              </span>
            </div>
          </>
        ) : rolloutError ? (
          <div className="req-actual-row" data-testid="rollout-error-text">
            <span>Rollout unavailable: {rolloutError}</span>
          </div>
        ) : (
          <div className="req-actual-row req-actual-sub">
            <span>Awaiting closed-loop MPCC rollout…</span>
          </div>
        )}

        {wallClearance && (
          <div
            className="rollout-clearance-row mono"
            data-testid="wall-clearance-readout"
          >
            <span>
              Min clr{' '}
              <strong>
                {(wallClearance.min_clearance_m * CM_PER_M).toFixed(1)} cm
              </strong>
              {wallClearance.structure_name
                ? ` (${wallClearance.structure_name})`
                : ''}
            </span>
            <span
              className="status-tag dyn-override-badge"
              data-tone={
                wallClearance.collided
                  ? 'error'
                  : wallClearance.below_margin
                    ? 'warn'
                    : 'ok'
              }
              data-testid="wall-clearance-badge"
            >
              {wallClearance.collided
                ? 'Collision'
                : wallClearance.below_margin
                  ? 'Low clr'
                  : 'Clear'}
            </span>
          </div>
        )}

        {wallClearance?.alliance_checks && (
          <div
            className="req-actual-row req-actual-sub mono"
            data-testid="wall-alliance-checks"
          >
            <span>
              Blue:{' '}
              {(
                wallClearance.alliance_checks.blue.min_clearance_m * CM_PER_M
              ).toFixed(1)}{' '}
              cm
            </span>
            <span>
              Red:{' '}
              {(
                wallClearance.alliance_checks.red.min_clearance_m * CM_PER_M
              ).toFixed(1)}{' '}
              cm
            </span>
          </div>
        )}
      </div>

      {isAssumed && (
        <div
          className="status-tag lag-assumption-badge"
          data-tone="warn"
          data-testid="lag-assumption-badge"
        >
          {LAG_ASSUMPTION_LABEL}
        </div>
      )}

      <div className="field-grid-2">
        <NumberField
          id="rollout-plant-lag-ms"
          label="Plant lag"
          unit="ms"
          step="5"
          min="0"
          max={String(MAX_LAG_MS)}
          value={plantLagMs}
          onNumber={ms => {
            if (ms >= 0 && ms <= MAX_LAG_MS) {
              onRolloutSettingsChange?.({
                ...rolloutSettings,
                velocity_lag_s: Number((ms / MS_PER_S).toFixed(4)),
              });
            }
          }}
          testId="rollout-plant-lag-input"
        />
        <NumberField
          id="rollout-pure-delay-ms"
          label="Pure delay"
          unit="ms"
          step="5"
          min="0"
          max={String(MAX_LAG_MS)}
          value={pureDelayMs}
          onNumber={ms => {
            if (ms >= 0 && ms <= MAX_LAG_MS) {
              onRolloutSettingsChange?.({
                ...rolloutSettings,
                delay_s: Number((ms / MS_PER_S).toFixed(4)),
              });
            }
          }}
          testId="rollout-pure-delay-input"
        />
      </div>

      <NumberField
        id="wall-clearance-margin-cm"
        label="Wall clearance margin"
        unit="cm"
        hint="Highlights swept bumper spans closer than this margin to walls or keep-outs."
        step="1"
        min="0"
        max={String(MAX_MARGIN_CM)}
        value={marginCm}
        onNumber={cm => {
          if (cm >= 0 && cm <= MAX_MARGIN_CM) {
            onRolloutSettingsChange?.({
              ...rolloutSettings,
              clearance_margin_m: Number((cm / CM_PER_M).toFixed(4)),
            });
          }
        }}
        testId="clearance-margin-input"
      />
    </section>
  );
};
