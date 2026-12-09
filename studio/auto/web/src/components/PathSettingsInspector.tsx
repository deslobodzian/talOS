// Right Inspector — Global Path Settings & Dynamics Override section
// (shown when no individual waypoint, zone, obstacle, event, or step is
// selected, so defaults and physics overrides are always one click away).

import React from 'react';
import type {
  DynamicsSummary,
  EvaluateSuccessResponse,
  SpatialPathSpec,
} from '../types';

export interface PathSettingsInspectorProps {
  spec: SpatialPathSpec;
  evaluation: EvaluateSuccessResponse | null;
  baseDynamics: DynamicsSummary;
  dynamicsOverride: Partial<DynamicsSummary>;
  isViewerMode: boolean;
  onMutateSpec: (
    updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    recordHistory?: boolean,
  ) => void;
  onDynamicsOverrideChange: (next: Partial<DynamicsSummary>) => void;
}

function parseFinite(raw: string): number | null {
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

export const PathSettingsInspector: React.FC<PathSettingsInspectorProps> = ({
  spec,
  evaluation,
  baseDynamics,
  dynamicsOverride,
  isViewerMode,
  onMutateSpec,
  onDynamicsOverrideChange,
}) => {
  const reqVsActual = evaluation?.requested_vs_actual;
  const hasClamping =
    reqVsActual !== undefined &&
    (reqVsActual.clamped_samples > 0 || reqVsActual.max_wheel_grip > 0.85);
  const hasOverride = Object.keys(dynamicsOverride).length > 0;

  const setDynField = (key: keyof DynamicsSummary, raw: string) => {
    const next = {...dynamicsOverride};
    if (raw.trim() === '') {
      delete next[key];
      onDynamicsOverrideChange(next);
      return;
    }
    const v = parseFinite(raw);
    if (v !== null && v > 0) {
      next[key] = v;
      onDynamicsOverrideChange(next);
    }
  };

  return (
    <>
      <p className="inspector-empty" data-testid="inspector-empty">
        Select a waypoint, obstacle, event marker, zone, or routine step to
        edit it, or adjust active path defaults below.
      </p>

      {hasClamping && reqVsActual && (
        <div
          className="notice-box"
          data-tone={reqVsActual.max_wheel_grip > 1 ? 'error' : 'warn'}
          data-testid="requested-vs-actual-notice"
        >
          <strong>Requested vs. Actual:</strong> requested{' '}
          <span className="mono">
            {reqVsActual.max_requested_speed_mps.toFixed(2)} m/s
          </span>
          , solver achieved{' '}
          <span className="mono">
            {reqVsActual.max_actual_speed_mps.toFixed(2)} m/s
          </span>{' '}
          ({reqVsActual.clamped_samples} clamped sample
          {reqVsActual.clamped_samples === 1 ? '' : 's'}, peak wheel grip{' '}
          <span className="mono">
            {Math.round(reqVsActual.max_wheel_grip * 100)}%
          </span>
          ).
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

      <div className="section-head">
        <h3 className="section-title">Dynamics preview override</h3>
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
            onChange={e => setDynField('traction_coefficient', e.target.value)}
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
    </>
  );
};
