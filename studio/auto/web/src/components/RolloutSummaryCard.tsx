// Concise MPCC Rollout summary card & editable plant-lag / delay / wall
// clearance margin controls rendered inside `PathSettingsInspector`
// (REQ-DEV-51, REQ-DEV-57).

import React from 'react';
import {RAD_TO_DEG} from '../field_math';
import {
  formatStructureName,
  MAX_CLEARANCE_MARGIN_M,
  MAX_ROLLOUT_LAG_S,
} from '../path_helpers';
import type {
  EvaluateSuccessResponse,
  RolloutSettings,
  RolloutSuccessResponse,
} from '../types';
import {NumberField} from './FormFields';
import {IconChevronDown} from './Icons';

export interface RolloutSummaryCardProps {
  evaluation: EvaluateSuccessResponse | null;
  rollout: RolloutSuccessResponse | null;
  rolloutLoading?: boolean;
  rolloutError?: string | null;
  rolloutSettings: RolloutSettings;
  onRolloutSettingsChange?: (next: RolloutSettings) => void;
  onScrubToS?: (sM: number) => void;
}

export const LAG_ASSUMPTION_LABEL =
  'Lag and delay are estimates. Run the drivetrain_char routine on the robot to measure them.';

const MS_PER_S = 1000;
const CM_PER_M = 100;
// Half the 0.1 cm display step: smaller differences read as equal.
const ALLIANCE_DIFF_EPS_M = 0.0005;
const MAX_LAG_MS = MAX_ROLLOUT_LAG_S * MS_PER_S;
const MAX_MARGIN_CM = MAX_CLEARANCE_MARGIN_M * CM_PER_M;

export const RolloutSummaryCard: React.FC<RolloutSummaryCardProps> = ({
  evaluation,
  rollout,
  rolloutLoading = false,
  rolloutError = null,
  rolloutSettings,
  onRolloutSettingsChange,
  onScrubToS,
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

  const worstS = wallClearance
    ? rollout?.wall_clearance
      ? rollout.samples[wallClearance.worst_sample_index]?.progress_s_m
      : evaluation?.samples[wallClearance.worst_sample_index]?.s_m
    : undefined;
  const checks = wallClearance?.alliance_checks;
  const alliancesDiffer =
    checks !== undefined &&
    Math.abs(checks.blue.min_clearance_m - checks.red.min_clearance_m) >=
      ALLIANCE_DIFF_EPS_M;

  return (
    <section className="rollout-section" data-testid="rollout-section">
      <div className="section-head">
        <h3 className="section-title">Predicted drive</h3>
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
            <div className="rollout-headline">
              <strong
                className="rollout-time mono"
                data-tone={!rollout.finished ? 'error' : undefined}
                data-testid="rollout-duration-value"
              >
                {rollout.duration_s.toFixed(2)} s
              </strong>
              {/* The simulation drives through walls, so finishing means nothing
                  after a collision. */}
              {!(rollout.finished && wallClearance?.collided) && (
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
              )}
            </div>
            <dl className="rollout-facts">
              {evaluation && (
                <>
                  <dt>Planned time</dt>
                  <dd>{evaluation.duration_s.toFixed(2)} s</dd>
                </>
              )}
              <dt title="Farthest the robot gets from the planned line">
                Off path by up to
              </dt>
              <dd>{(rollout.max_abs_contour_m * CM_PER_M).toFixed(1)} cm</dd>
              <dt>Heading off by up to</dt>
              <dd>
                {(rollout.max_abs_heading_error_rad * RAD_TO_DEG).toFixed(1)}°
              </dd>
            </dl>
          </>
        ) : rolloutError ? (
          <div data-testid="rollout-error-text">
            Prediction unavailable: {rolloutError}
          </div>
        ) : (
          <div className="req-actual-sub">Waiting for the simulation…</div>
        )}

        {wallClearance && (
          <div
            className="rollout-clearance-row"
            data-testid="wall-clearance-readout"
          >
            <span
              className="rollout-clearance-metric"
              data-tone={
                wallClearance.collided
                  ? 'error'
                  : wallClearance.below_margin
                    ? 'warn'
                    : undefined
              }
            >
              {wallClearance.collided ? 'Hits by ' : 'Tightest gap '}
              <strong className="mono">
                {Math.abs(wallClearance.min_clearance_m * CM_PER_M).toFixed(1)}{' '}
                cm
              </strong>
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
                  ? 'Too close'
                  : 'Clear'}
            </span>
            <span className="req-actual-sub">
              {formatStructureName(wallClearance.structure_name)}
            </span>
            {onScrubToS && worstS !== undefined && Number.isFinite(worstS) && (
              <button
                type="button"
                className="btn btn-compact"
                onClick={() => onScrubToS(worstS)}
                title="Move the robot preview to the tightest point"
                data-testid="show-tightest-button"
              >
                Show
              </button>
            )}
          </div>
        )}

        {checks && alliancesDiffer && (
          <div
            className="req-actual-row req-actual-sub mono"
            data-testid="wall-alliance-checks"
          >
            <span>
              Blue {(checks.blue.min_clearance_m * CM_PER_M).toFixed(1)} cm
            </span>
            <span>
              Red {(checks.red.min_clearance_m * CM_PER_M).toFixed(1)} cm
            </span>
          </div>
        )}
      </div>

      <details
        className="collapsible-box dyn-disclosure"
        data-testid="rollout-assumptions"
      >
        <summary className="collapsible-toggle dyn-summary">
          <div className="dyn-summary-text">
            <div className="dyn-summary-head">
              <span className="section-title">Assumptions</span>
              {isAssumed && (
                <span className="status-tag dyn-override-badge" data-tone="warn">
                  Lag not measured
                </span>
              )}
            </div>
            <span
              className="item-meta dyn-summary-line"
              title={`${plantLagMs} ms lag · ${pureDelayMs} ms delay`}
            >
              {plantLagMs} ms lag · {pureDelayMs} ms delay
            </span>
          </div>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={15} />
          </span>
        </summary>
        <div className="collapsible-body rollout-section">
          {isAssumed && (
            <p className="field-hint" data-testid="lag-assumption-badge">
              {LAG_ASSUMPTION_LABEL}
            </p>
          )}
          <div className="field-grid-2">
        <NumberField
          id="rollout-plant-lag-ms"
          label="Drive lag"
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
        label="Smallest safe gap"
        unit="cm"
        hint="Warns when the bumpers get closer than this to a wall or structure."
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
        </div>
      </details>
    </section>
  );
};
