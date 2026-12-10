// Right Inspector — Global Path Settings, Hardware Speed Ceiling & Collapsible
// Dynamics Preview Override (shown when no individual item is selected).

import React, {useState} from 'react';
import {
  resolveAutonomousPeriodS,
  resolveHardwareMaxModuleSpeedMps,
} from '../path_helpers';
import type {
  DynamicsOverride,
  DynamicsSummary,
  EvaluateSuccessResponse,
  SpatialPathSpec,
} from '../types';
import {IconChevronDown} from './Icons';

export interface PathSettingsInspectorProps {
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  baseDynamics: DynamicsSummary;
  dynamicsOverride: DynamicsOverride;
  autonomousPeriodS?: number;
  isViewerMode: boolean;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onDynamicsOverrideChange: (next: DynamicsOverride) => void;
}

const SPEED_CAP_PRESETS = [
  {label: '50%', fraction: 0.5},
  {label: '75%', fraction: 0.75},
  {label: '100%', fraction: 1.0},
] as const;

const PRESET_MATCH_EPS_MPS = 0.05;
const CAP_EXCEEDED_EPS_MPS = 0.02;

function parseFinite(raw: string): number | null {
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

export const PathSettingsInspector: React.FC<PathSettingsInspectorProps> = ({
  spec,
  evaluation,
  baseDynamics,
  dynamicsOverride,
  autonomousPeriodS,
  isViewerMode,
  onMutateSpec,
  onDynamicsOverrideChange,
}) => {
  const hasOverride = Object.keys(dynamicsOverride).length > 0;
  const [dynOpen, setDynOpen] = useState(() => hasOverride);

  const reqVsActual = evaluation?.requested_vs_actual;
  const {robotCapMps, effectiveCapMps} = resolveHardwareMaxModuleSpeedMps(
    baseDynamics,
    dynamicsOverride,
    evaluation,
  );
  const autoCapMps =
    baseDynamics.auto_max_linear_mps !== undefined &&
    Number.isFinite(baseDynamics.auto_max_linear_mps) &&
    baseDynamics.auto_max_linear_mps > 0
      ? baseDynamics.auto_max_linear_mps
      : null;
  const presetCeilingMps =
    autoCapMps !== null ? Math.min(effectiveCapMps, autoCapMps) : effectiveCapMps;

  const budgetS = resolveAutonomousPeriodS(autonomousPeriodS);
  const isOverBudget =
    evaluation !== null && evaluation.duration_s > budgetS;
  const isClamped =
    reqVsActual !== undefined &&
    (reqVsActual.clamped_samples > 0 || reqVsActual.max_wheel_grip > 0.85);
  const reqExceedsCap =
    spec.default_max_speed_mps > presetCeilingMps + CAP_EXCEEDED_EPS_MPS;
  const summaryTone: 'neutral' | 'warn' | 'error' =
    (reqVsActual && reqVsActual.max_wheel_grip > 1.0) || isOverBudget
      ? 'error'
      : isClamped || reqExceedsCap
        ? 'warn'
        : 'neutral';

  const effectiveMassKg = dynamicsOverride.mass_kg ?? baseDynamics.mass_kg;
  const effectiveMu =
    dynamicsOverride.traction_coefficient ?? baseDynamics.traction_coefficient;
  const peakModuleMps = (() => {
    if (
      evaluation?.peak_module_speed_mps !== undefined &&
      Number.isFinite(evaluation.peak_module_speed_mps)
    ) {
      return evaluation.peak_module_speed_mps;
    }
    let best = -1;
    for (const s of evaluation?.samples ?? []) {
      if (s.module_speeds_mps) {
        for (const sp of s.module_speeds_mps) {
          if (Number.isFinite(sp) && sp > best) best = sp;
        }
      }
    }
    return best >= 0 ? best : null;
  })();

  const setDynField = (key: keyof DynamicsSummary, raw: string) => {
    const next: DynamicsOverride = {...dynamicsOverride};
    if (raw.trim() === '') {
      delete next[key];
      onDynamicsOverrideChange(next);
      return;
    }
    const v = parseFinite(raw);
    if (v !== null && v > 0) {
      (next as Record<string, number>)[key] = v;
      onDynamicsOverrideChange(next);
    }
  };

  return (
    <>
      <p className="inspector-hint" data-testid="inspector-empty">
        Select a waypoint, zone, obstacle, event, or step to inspect it.
      </p>

      {reqVsActual && (
        <div
          className="req-actual-summary"
          data-tone={summaryTone}
          data-testid="requested-vs-actual-notice"
        >
          <div className="req-actual-row mono">
            <span>
              <strong>{reqVsActual.max_actual_speed_mps.toFixed(2)}</strong>
              <span className="req-actual-muted">
                /{reqVsActual.max_requested_speed_mps.toFixed(2)} m/s
              </span>
            </span>
            <span>Grip {Math.round(reqVsActual.max_wheel_grip * 100)}%</span>
          </div>
          {(peakModuleMps !== null || reqVsActual.clamped_samples > 0) && (
            <div className="req-actual-row req-actual-sub mono">
              {peakModuleMps !== null ? (
                <span>
                  Wheel {peakModuleMps.toFixed(2)}/{effectiveCapMps.toFixed(2)}{' '}
                  m/s
                </span>
              ) : (
                <span />
              )}
              {reqVsActual.clamped_samples > 0 && (
                <span>
                  {reqVsActual.clamped_samples} clamped
                </span>
              )}
            </div>
          )}
        </div>
      )}

      <div className="section-head">
        <h3 className="section-title">Path defaults</h3>
        <span className="item-meta">{spec.waypoints.length} wps</span>
      </div>

      <div className="field-group">
        <label className="field-label" htmlFor="path-name-input">
          <span>Path name</span>
        </label>
        <input
          id="path-name-input"
          className="input mono"
          type="text"
          value={spec.name}
          disabled={isViewerMode}
          onChange={e => {
            const nextName = e.target.value;
            if (nextName.trim()) {
              onMutateSpec(prev => ({...prev, name: nextName}));
            }
          }}
          data-testid="path-name-input"
        />
      </div>

      <div className="field-grid-2">
        <div className="field-group">
          <label className="field-label" htmlFor="path-max-speed">
            <span>Max speed</span>
            <span className="field-unit">m/s</span>
          </label>
          <input
            id="path-max-speed"
            className="input mono"
            type="number"
            step="0.1"
            min="0.2"
            value={spec.default_max_speed_mps}
            disabled={isViewerMode}
            onChange={e => {
              const v = parseFinite(e.target.value);
              if (v !== null && v > 0) {
                onMutateSpec(prev => ({...prev, default_max_speed_mps: v}));
              }
            }}
          />
        </div>
        <div className="field-group">
          <label className="field-label" htmlFor="path-max-accel">
            <span>Max accel</span>
            <span className="field-unit">m/s²</span>
          </label>
          <input
            id="path-max-accel"
            className="input mono"
            type="number"
            step="0.2"
            min="0.2"
            value={spec.default_max_accel_mps2}
            disabled={isViewerMode}
            onChange={e => {
              const v = parseFinite(e.target.value);
              if (v !== null && v > 0) {
                onMutateSpec(prev => ({...prev, default_max_accel_mps2: v}));
              }
            }}
          />
        </div>
      </div>

      <div className="speed-cap-block" data-testid="hardware-speed-cap">
        <div
          className="speed-cap-meta mono"
          data-warn={reqExceedsCap || undefined}
          title="Robot drivetrain hardware module speed ceiling derived from robot.toml"
        >
          <span>Robot cap: {robotCapMps.toFixed(2)} m/s</span>
          {autoCapMps !== null && (
            <span> · Auto cap: {autoCapMps.toFixed(2)} m/s</span>
          )}
        </div>
        <div
          className="speed-preset-grid"
          role="group"
          aria-label="Quick max speed presets relative to robot ceiling"
        >
          {SPEED_CAP_PRESETS.map(preset => {
            const targetMps = Number(
              (presetCeilingMps * preset.fraction).toFixed(2),
            );
            const active =
              Math.abs(spec.default_max_speed_mps - targetMps) <=
              PRESET_MATCH_EPS_MPS;
            return (
              <button
                key={preset.label}
                type="button"
                className={`btn btn-compact ${active ? 'btn-active' : ''}`}
                disabled={isViewerMode}
                aria-pressed={active}
                title={`Set path max speed to ${preset.label} of ceiling (${targetMps.toFixed(2)} m/s)`}
                onClick={() =>
                  onMutateSpec(prev => ({
                    ...prev,
                    default_max_speed_mps: targetMps,
                  }))
                }
                data-testid={`speed-preset-${preset.label.replace('%', '')}`}
              >
                <span className="mono">{preset.label}</span>
              </button>
            );
          })}
        </div>
      </div>

      <div className="field-grid-2">
        <div className="field-group">
          <label className="field-label" htmlFor="path-default-corridor">
            <span>Corridor</span>
            <span className="field-unit">m</span>
          </label>
          <input
            id="path-default-corridor"
            className="input mono"
            type="number"
            step="0.05"
            min="0.05"
            value={spec.default_corridor_m}
            disabled={isViewerMode}
            onChange={e => {
              const v = parseFinite(e.target.value);
              if (v !== null && v > 0) {
                onMutateSpec(prev => ({...prev, default_corridor_m: v}));
              }
            }}
          />
        </div>
        <div className="field-group">
          <label className="field-label" htmlFor="path-sample-spacing">
            <span>Sample step</span>
            <span className="field-unit">m</span>
          </label>
          <input
            id="path-sample-spacing"
            className="input mono"
            type="number"
            step="0.01"
            min="0.01"
            max="2"
            value={spec.sample_spacing_m}
            disabled={isViewerMode}
            onChange={e => {
              const v = parseFinite(e.target.value);
              if (v !== null && v >= 0.01 && v <= 2.0) {
                onMutateSpec(prev => ({...prev, sample_spacing_m: v}));
              }
            }}
          />
        </div>
      </div>

      <details
        className="collapsible-box dyn-disclosure"
        open={dynOpen}
        onToggle={e => setDynOpen(e.currentTarget.open)}
        data-testid="dynamics-override-disclosure"
      >
        <summary className="collapsible-toggle dyn-summary">
          <div className="dyn-summary-text">
            <div className="dyn-summary-head">
              <span className="section-title">Dynamics override</span>
              {hasOverride && (
                <span className="status-tag dyn-override-badge" data-tone="warn">
                  Active
                </span>
              )}
            </div>
            <span
              className="item-meta dyn-summary-line"
              title={`${effectiveCapMps.toFixed(2)} m/s max wheel · ${effectiveMassKg.toFixed(1)} kg · μ ${effectiveMu.toFixed(2)}`}
            >
              {effectiveCapMps.toFixed(2)} m/s · {effectiveMassKg.toFixed(1)} kg
              {' · '}μ {effectiveMu.toFixed(2)}
            </span>
          </div>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={15} />
          </span>
        </summary>

        <div className="collapsible-body">
          <div className="field-group">
            <label className="field-label" htmlFor="dyn-max-module-speed">
              <span>Max module speed</span>
              <span className="field-unit">m/s</span>
            </label>
            <input
              id="dyn-max-module-speed"
              className="input mono"
              type="number"
              step="0.1"
              min="0.5"
              placeholder={robotCapMps.toFixed(2)}
              value={dynamicsOverride.max_module_speed_mps ?? ''}
              onChange={e => setDynField('max_module_speed_mps', e.target.value)}
              data-testid="dyn-max-module-speed"
            />
          </div>

          <div className="field-grid-2">
            <div className="field-group">
              <label className="field-label" htmlFor="dyn-mass">
                <span>Mass</span>
                <span className="field-unit">kg</span>
              </label>
              <input
                id="dyn-mass"
                className="input mono"
                type="number"
                step="0.5"
                min="1"
                placeholder={baseDynamics.mass_kg.toFixed(1)}
                value={dynamicsOverride.mass_kg ?? ''}
                onChange={e => setDynField('mass_kg', e.target.value)}
              />
            </div>
            <div className="field-group">
              <label className="field-label" htmlFor="dyn-mu">
                <span>Traction μ</span>
              </label>
              <input
                id="dyn-mu"
                className="input mono"
                type="number"
                step="0.05"
                min="0.2"
                max="2.5"
                placeholder={baseDynamics.traction_coefficient.toFixed(2)}
                value={dynamicsOverride.traction_coefficient ?? ''}
                onChange={e =>
                  setDynField('traction_coefficient', e.target.value)
                }
              />
            </div>
          </div>

          <div className="field-grid-2">
            <div className="field-group">
              <label className="field-label" htmlFor="dyn-stator">
                <span>Stator lim</span>
                <span className="field-unit">A</span>
              </label>
              <input
                id="dyn-stator"
                className="input mono"
                type="number"
                step="5"
                min="10"
                placeholder={baseDynamics.stator_limit_a.toFixed(0)}
                value={dynamicsOverride.stator_limit_a ?? ''}
                onChange={e => setDynField('stator_limit_a', e.target.value)}
              />
            </div>
            <div className="field-group">
              <label className="field-label" htmlFor="dyn-supply">
                <span>Supply lim</span>
                <span className="field-unit">A</span>
              </label>
              <input
                id="dyn-supply"
                className="input mono"
                type="number"
                step="5"
                min="10"
                placeholder={baseDynamics.supply_limit_a.toFixed(0)}
                value={dynamicsOverride.supply_limit_a ?? ''}
                onChange={e => setDynField('supply_limit_a', e.target.value)}
              />
            </div>
          </div>

          {hasOverride && (
            <button
              type="button"
              className="btn btn-compact"
              onClick={() => onDynamicsOverrideChange({})}
              data-testid="reset-dynamics-button"
            >
              Reset to robot config
            </button>
          )}
        </div>
      </details>
    </>
  );
};
