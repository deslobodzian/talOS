// Right Inspector — Global Path Settings, Hardware Speed Ceiling & Collapsible
// Dynamics Preview Override (shown when no individual item is selected).

import React, {useEffect, useRef, useState} from 'react';
import {resolveEffectiveRobotFootprint} from '../field_math';
import {
  resolveAutonomousPeriodS,
  resolveHardwareMaxModuleSpeedMps,
} from '../path_helpers';
import type {
  DynamicsOverride,
  DynamicsSummary,
  EvaluateSuccessResponse,
  RobotFootprint,
  RobotFootprintOverride,
  RolloutSettings,
  RolloutSuccessResponse,
  SpatialPathSpec,
} from '../types';
import {DEFAULT_ROLLOUT_SETTINGS} from '../useAutoEvaluators';
import {NumberField, TextField} from './FormFields';
import {IconChevronDown} from './Icons';
import {RolloutSummaryCard} from './RolloutSummaryCard';

export interface PathSettingsInspectorProps {
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  rollout?: RolloutSuccessResponse | null;
  rolloutLoading?: boolean;
  rolloutError?: string | null;
  rolloutSettings?: RolloutSettings;
  baseDynamics: DynamicsSummary;
  dynamicsOverride: DynamicsOverride;
  baseRobotFootprint?: RobotFootprint;
  footprintOverride?: RobotFootprintOverride;
  autonomousPeriodS?: number;
  isViewerMode: boolean;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onDynamicsOverrideChange: (next: DynamicsOverride) => void;
  onFootprintOverrideChange?: (next: RobotFootprintOverride) => void;
  onRolloutSettingsChange?: (next: RolloutSettings) => void;
  onScrubToS?: (sM: number) => void;
}

const SPEED_CAP_PRESETS = [
  {label: '50%', fraction: 0.5},
  {label: '75%', fraction: 0.75},
  {label: '100%', fraction: 1.0},
] as const;

const PRESET_MATCH_EPS_MPS = 0.05;
const CAP_EXCEEDED_EPS_MPS = 0.02;
const FOOTPRINT_MATCH_EPS_M = 1e-4;
const FOOTPRINT_DISPLAY_DECIMALS = 3;

export const PathSettingsInspector: React.FC<PathSettingsInspectorProps> = ({
  spec,
  evaluation,
  rollout = null,
  rolloutLoading = false,
  rolloutError = null,
  rolloutSettings = DEFAULT_ROLLOUT_SETTINGS,
  baseDynamics,
  dynamicsOverride,
  baseRobotFootprint,
  footprintOverride = {},
  autonomousPeriodS,
  isViewerMode,
  onMutateSpec,
  onDynamicsOverrideChange,
  onFootprintOverrideChange,
  onRolloutSettingsChange,
  onScrubToS,
}) => {
  const hasOverride = Object.keys(dynamicsOverride).length > 0;
  const [dynOpen, setDynOpen] = useState(() => hasOverride);
  const [nameDraft, setNameDraft] = useState(spec.name);
  const [nameFocused, setNameFocused] = useState(false);
  const prevSpecNameRef = useRef(spec.name);
  const lastCommittedNameRef = useRef<string | null>(null);

  useEffect(() => {
    if (!nameFocused) {
      prevSpecNameRef.current = spec.name;
      lastCommittedNameRef.current = null;
      setNameDraft(spec.name);
      return;
    }
    if (spec.name !== prevSpecNameRef.current) {
      prevSpecNameRef.current = spec.name;
      if (spec.name !== lastCommittedNameRef.current) {
        setNameDraft(spec.name);
      }
    }
  }, [nameFocused, spec.name]);

  const baseFootprint = resolveEffectiveRobotFootprint(baseRobotFootprint);
  const effectiveFootprint = resolveEffectiveRobotFootprint(
    baseFootprint,
    footprintOverride,
  );
  const hasFootprintOverride =
    footprintOverride.length_m !== undefined ||
    footprintOverride.width_m !== undefined;

  const setFootprintDim = (key: 'length_m' | 'width_m', valueM: number) => {
    if (!onFootprintOverrideChange || !(Number.isFinite(valueM) && valueM > 0)) {
      return;
    }
    const next: RobotFootprintOverride = {...footprintOverride};
    const baseVal = baseFootprint[key];
    if (Math.abs(valueM - baseVal) <= FOOTPRINT_MATCH_EPS_M) {
      delete next[key];
    } else {
      next[key] = valueM;
    }
    onFootprintOverrideChange(next);
  };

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

  const clearDynField = (key: keyof DynamicsSummary) => {
    const next: DynamicsOverride = {...dynamicsOverride};
    delete next[key];
    onDynamicsOverrideChange(next);
  };

  const setDynNumber = (key: keyof DynamicsSummary, value: number) => {
    if (!(Number.isFinite(value) && value > 0)) return;
    const next: DynamicsOverride = {...dynamicsOverride};
    (next as Record<string, number>)[key] = value;
    onDynamicsOverrideChange(next);
  };

  return (
    <>
      <p className="inspector-hint" data-testid="inspector-empty">
        Select a waypoint, gate, zone, obstacle, event, or step to inspect it.
      </p>

      <RolloutSummaryCard
        evaluation={evaluation}
        rollout={rollout}
        rolloutLoading={rolloutLoading}
        rolloutError={rolloutError}
        rolloutSettings={rolloutSettings}
        onRolloutSettingsChange={onRolloutSettingsChange}
        onScrubToS={onScrubToS}
      />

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

      <TextField
        id="path-name-input"
        label="Path name"
        value={nameFocused ? nameDraft : spec.name}
        disabled={isViewerMode}
        onFocus={() => {
          setNameFocused(true);
          setNameDraft(spec.name);
          lastCommittedNameRef.current = null;
        }}
        onBlur={() => {
          setNameFocused(false);
          const trimmed = nameDraft.trim();
          if (trimmed.length === 0) {
            setNameDraft(spec.name);
          } else {
            setNameDraft(trimmed);
            if (trimmed !== spec.name) {
              lastCommittedNameRef.current = trimmed;
              onMutateSpec(prev => ({...prev, name: trimmed}));
            }
          }
        }}
        onKeyDown={e => {
          if (e.key === 'Enter' && !e.nativeEvent.isComposing) {
            const trimmed = nameDraft.trim();
            if (trimmed.length === 0) {
              setNameDraft(spec.name);
            } else if (trimmed !== spec.name) {
              lastCommittedNameRef.current = trimmed;
              onMutateSpec(prev => ({...prev, name: trimmed}));
            }
          }
        }}
        onChange={nextName => {
          setNameDraft(nextName);
          const trimmed = nextName.trim();
          if (trimmed.length > 0) {
            lastCommittedNameRef.current = trimmed;
            onMutateSpec(prev => ({...prev, name: trimmed}));
          }
        }}
        testId="path-name-input"
      />

      <div className="field-grid-2">
        <NumberField
          id="path-max-speed"
          label="Max speed"
          unit="m/s"
          step="0.1"
          min="0.2"
          value={spec.default_max_speed_mps}
          disabled={isViewerMode}
          onNumber={v => {
            if (v > 0) onMutateSpec(prev => ({...prev, default_max_speed_mps: v}));
          }}
        />
        <NumberField
          id="path-max-accel"
          label="Max accel"
          unit="m/s²"
          step="0.2"
          min="0.2"
          value={spec.default_max_accel_mps2}
          disabled={isViewerMode}
          onNumber={v => {
            if (v > 0) onMutateSpec(prev => ({...prev, default_max_accel_mps2: v}));
          }}
        />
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

      <NumberField
        id="path-default-corridor"
        label="Allowed drift corridor"
        unit="m"
        hint="How far the robot may deviate from the centerline by default."
        step="0.05"
        min="0.05"
        value={spec.default_corridor_m}
        disabled={isViewerMode}
        onNumber={v => {
          if (v > 0) onMutateSpec(prev => ({...prev, default_corridor_m: v}));
        }}
      />

      <div className="section-head" data-testid="robot-footprint-section">
        <h3 className="section-title">Robot footprint</h3>
        <span className="inline-badges">
          {hasFootprintOverride && (
            <span
              className="status-tag dyn-override-badge"
              data-tone="warn"
              data-testid="footprint-override-badge"
            >
              Override
            </span>
          )}
          <span
            className="item-meta mono"
            data-testid="robot-footprint-readout"
          >
            {effectiveFootprint.length_m.toFixed(2)} ×{' '}
            {effectiveFootprint.width_m.toFixed(2)} m
          </span>
        </span>
      </div>

      <div className="field-grid-2">
        <NumberField
          id="robot-footprint-length"
          label="Robot length"
          unit="m"
          hint="Front-to-back (+X), incl. bumpers"
          step="0.01"
          min="0.1"
          max="3"
          value={Number(
            effectiveFootprint.length_m.toFixed(FOOTPRINT_DISPLAY_DECIMALS),
          )}
          onNumber={v => {
            if (v > 0) setFootprintDim('length_m', v);
          }}
          testId="robot-length-input"
        />
        <NumberField
          id="robot-footprint-width"
          label="Robot width"
          unit="m"
          hint="Left-to-right (+Y), incl. bumpers"
          step="0.01"
          min="0.1"
          max="3"
          value={Number(
            effectiveFootprint.width_m.toFixed(FOOTPRINT_DISPLAY_DECIMALS),
          )}
          onNumber={v => {
            if (v > 0) setFootprintDim('width_m', v);
          }}
          testId="robot-width-input"
        />
      </div>

      {hasFootprintOverride && (
        <button
          type="button"
          className="btn btn-compact"
          onClick={() => onFootprintOverrideChange?.({})}
          data-testid="reset-footprint-button"
        >
          Reset to robot config ({baseFootprint.length_m.toFixed(2)} ×{' '}
          {baseFootprint.width_m.toFixed(2)} m)
        </button>
      )}

      <details
        className="collapsible-box dyn-disclosure"
        data-testid="advanced-solver-disclosure"
      >
        <summary className="collapsible-toggle dyn-summary">
          <div className="dyn-summary-text">
            <div className="dyn-summary-head">
              <span className="section-title">Sample spacing</span>
            </div>
            <span
              className="item-meta dyn-summary-line"
              title={`${spec.sample_spacing_m.toFixed(2)} m per solver point`}
            >
              {spec.sample_spacing_m.toFixed(2)} m per solver point
            </span>
          </div>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={15} />
          </span>
        </summary>
        <div className="collapsible-body">
          <NumberField
            id="path-sample-spacing"
            label="Sample spacing"
            unit="m"
            hint="Distance between evaluated trajectory points (smaller = finer curve, 0.01–2.0 m)."
            step="0.01"
            min="0.01"
            max="2"
            value={spec.sample_spacing_m}
            disabled={isViewerMode}
            onNumber={v => {
              if (v >= 0.01 && v <= 2.0) {
                onMutateSpec(prev => ({...prev, sample_spacing_m: v}));
              }
            }}
          />
        </div>
      </details>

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
          <NumberField
            id="dyn-max-module-speed"
            label="Max module speed"
            unit="m/s"
            step="0.1"
            min="0.5"
            placeholder={robotCapMps.toFixed(2)}
            value={dynamicsOverride.max_module_speed_mps ?? ''}
            onClear={() => clearDynField('max_module_speed_mps')}
            onNumber={v => setDynNumber('max_module_speed_mps', v)}
            testId="dyn-max-module-speed"
          />

          <div className="field-grid-2">
            <NumberField
              id="dyn-mass"
              label="Mass"
              unit="kg"
              step="0.5"
              min="1"
              placeholder={baseDynamics.mass_kg.toFixed(1)}
              value={dynamicsOverride.mass_kg ?? ''}
              onClear={() => clearDynField('mass_kg')}
              onNumber={v => setDynNumber('mass_kg', v)}
            />
            <NumberField
              id="dyn-mu"
              label="Traction μ"
              step="0.05"
              min="0.2"
              max="2.5"
              placeholder={baseDynamics.traction_coefficient.toFixed(2)}
              value={dynamicsOverride.traction_coefficient ?? ''}
              onClear={() => clearDynField('traction_coefficient')}
              onNumber={v => setDynNumber('traction_coefficient', v)}
            />
          </div>

          <div className="field-grid-2">
            <NumberField
              id="dyn-stator"
              label="Stator lim"
              unit="A"
              step="5"
              min="10"
              placeholder={baseDynamics.stator_limit_a.toFixed(0)}
              value={dynamicsOverride.stator_limit_a ?? ''}
              onClear={() => clearDynField('stator_limit_a')}
              onNumber={v => setDynNumber('stator_limit_a', v)}
            />
            <NumberField
              id="dyn-supply"
              label="Supply lim"
              unit="A"
              step="5"
              min="10"
              placeholder={baseDynamics.supply_limit_a.toFixed(0)}
              value={dynamicsOverride.supply_limit_a ?? ''}
              onClear={() => clearDynField('supply_limit_a')}
              onNumber={v => setDynNumber('supply_limit_a', v)}
            />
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
