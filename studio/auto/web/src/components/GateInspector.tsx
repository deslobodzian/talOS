// Right Inspector sub-panel for editing a field-anchored `SpatialGate`:
// name, entry/exit endpoints of the Blue-alliance path, asymmetric left/right corridor walls,
// allowed headings (presets + custom list in degrees), heading tolerance,
// optional speed limit, optional pre-entry alignment distance, and active
// traversal readout (REQ-DEV-51, REQ-DEV-57).

import React, {useEffect, useRef, useState} from 'react';
import {DEG_TO_RAD, RAD_TO_DEG, wrapAngleRad} from '../field_math';
import {
  DEFAULT_GATE_HEADING_TOLERANCE_RAD,
  DEFAULT_GATE_PRE_ENTRY_ALIGN_M,
} from '../path_schema';
import type {
  Alliance,
  GateTraversal,
  SpatialGate,
} from '../types';
import {NumberField, parseFiniteInput, TextField} from './FormFields';
import {IconPlus, IconTrash} from './Icons';

export interface GateInspectorProps {
  gate: SpatialGate;
  gateIndex: number;
  alliance: Alliance;
  traversals: readonly GateTraversal[];
  isViewerMode: boolean;
  onUpdateGate: (patch: Partial<SpatialGate>) => void;
}

const HEADING_PRESETS: ReadonlyArray<{
  id: string;
  label: string;
  headingsDeg: readonly number[];
}> = [
  {id: 'fore_aft', label: '0° / 180°', headingsDeg: [0, 180]},
  {id: 'sideways', label: '±90°', headingsDeg: [90, -90]},
  {id: 'zero', label: '0°', headingsDeg: [0]},
  {id: 'pi', label: '180°', headingsDeg: [180]},
];

const HEADING_MATCH_EPS_DEG = 0.5;
const MIN_GATE_LENGTH_M = 0.05;
const MAX_HEADING_TOL_DEG = 180;

function normalizeDegForDisplay(rad: number): number {
  const deg = wrapAngleRad(rad) * RAD_TO_DEG;
  const rounded = Number(deg.toFixed(1));
  if (Object.is(rounded, -0)) return 0;
  if (Math.abs(rounded + MAX_HEADING_TOL_DEG) < 0.05) {
    return MAX_HEADING_TOL_DEG;
  }
  return rounded;
}

function degToCanonicalRad(deg: number): number {
  const wrapped = wrapAngleRad(deg * DEG_TO_RAD);
  if (Math.abs(wrapped + Math.PI) < 1e-4) {
    return Number(Math.PI.toFixed(4));
  }
  return Number(wrapped.toFixed(4));
}

function headingPresetMatches(
  currentRad: readonly number[],
  presetDeg: readonly number[],
): boolean {
  if (currentRad.length !== presetDeg.length) return false;
  return presetDeg.every(targetDeg =>
    currentRad.some(r => {
      const diff = Math.abs(
        wrapAngleRad(r - targetDeg * DEG_TO_RAD) * RAD_TO_DEG,
      );
      return diff <= HEADING_MATCH_EPS_DEG;
    }),
  );
}

const GateHeadingInput: React.FC<{
  headingDeg: number;
  index: number;
  disabled: boolean;
  onCommit: (deg: number) => void;
}> = ({headingDeg, index, disabled, onCommit}) => {
  const [draft, setDraft] = useState(String(headingDeg));
  const [isFocused, setIsFocused] = useState(false);
  const prevPropRef = useRef(headingDeg);
  const lastCommittedRef = useRef<number | null>(null);

  useEffect(() => {
    if (!isFocused) {
      prevPropRef.current = headingDeg;
      lastCommittedRef.current = null;
      setDraft(String(headingDeg));
      return;
    }
    if (headingDeg !== prevPropRef.current) {
      prevPropRef.current = headingDeg;
      if (headingDeg !== lastCommittedRef.current) {
        setDraft(String(headingDeg));
      }
    }
  }, [headingDeg, isFocused]);

  const commitOrRevert = (el: HTMLInputElement) => {
    if (el.validity?.badInput) {
      const reverted = String(headingDeg);
      setDraft(reverted);
      el.value = reverted;
      return;
    }
    const parsed = parseFiniteInput(draft);
    if (parsed !== null) {
      const canonical = normalizeDegForDisplay(degToCanonicalRad(parsed));
      lastCommittedRef.current = canonical;
      onCommit(parsed);
      setDraft(String(canonical));
    } else {
      setDraft(String(headingDeg));
    }
  };

  return (
    <input
      type="number"
      className="input mono"
      step="5"
      min="-180"
      max="180"
      value={isFocused ? draft : String(headingDeg)}
      disabled={disabled}
      aria-label={`Allowed heading ${index + 1} in degrees`}
      onFocus={() => {
        setIsFocused(true);
        setDraft(String(headingDeg));
        lastCommittedRef.current = null;
      }}
      onBlur={e => {
        setIsFocused(false);
        commitOrRevert(e.currentTarget);
      }}
      onKeyDown={e => {
        if (e.key === 'Enter' && !e.nativeEvent.isComposing) {
          commitOrRevert(e.currentTarget);
        }
      }}
      onChange={e => {
        const raw = e.target.value;
        setDraft(raw);
        if (e.target.validity?.badInput) return;
        const parsed = parseFiniteInput(raw);
        if (parsed !== null) {
          lastCommittedRef.current = normalizeDegForDisplay(
            degToCanonicalRad(parsed),
          );
          onCommit(parsed);
        }
      }}
      data-testid={`gate-heading-input-${index}`}
    />
  );
};

export const GateInspector: React.FC<GateInspectorProps> = ({
  gate,
  gateIndex,
  alliance,
  traversals,
  isViewerMode,
  onUpdateGate,
}) => {
  const matchedTraversals = traversals.filter(t => t.gate_index === gateIndex);
  const tolDeg = Number(
    (
      (gate.heading_tolerance_rad ?? DEFAULT_GATE_HEADING_TOLERANCE_RAD) *
      RAD_TO_DEG
    ).toFixed(1),
  );

  const updateEndpoint = (
    patch: Partial<
      Pick<SpatialGate, 'entry_x_m' | 'entry_y_m' | 'exit_x_m' | 'exit_y_m'>
    >,
  ) => {
    const nextEntryX = patch.entry_x_m ?? gate.entry_x_m;
    const nextEntryY = patch.entry_y_m ?? gate.entry_y_m;
    const nextExitX = patch.exit_x_m ?? gate.exit_x_m;
    const nextExitY = patch.exit_y_m ?? gate.exit_y_m;
    if (
      Math.hypot(nextExitX - nextEntryX, nextExitY - nextEntryY) <
      MIN_GATE_LENGTH_M
    ) {
      return;
    }
    onUpdateGate(patch);
  };

  const setAllowedHeadingsDeg = (degs: readonly number[]) => {
    if (degs.length === 0) return;
    const rads = degs.map(degToCanonicalRad);
    onUpdateGate({allowed_headings_rad: rads});
  };

  const updateHeadingAt = (hIdx: number, deg: number) => {
    const next = gate.allowed_headings_rad.slice();
    next[hIdx] = degToCanonicalRad(deg);
    onUpdateGate({allowed_headings_rad: next});
  };

  const removeHeadingAt = (hIdx: number) => {
    if (gate.allowed_headings_rad.length <= 1) return;
    onUpdateGate({
      allowed_headings_rad: gate.allowed_headings_rad.filter(
        (_, i) => i !== hIdx,
      ),
    });
  };

  const addCustomHeading = () => {
    onUpdateGate({
      allowed_headings_rad: [...gate.allowed_headings_rad, 0],
    });
  };

  return (
    <div className="gate-inspector" data-testid="gate-inspector">
      {alliance === 'red' && (
        <div className="notice-box">
          Stored as the Blue-alliance path inside{' '}
          <span className="mono">.path.json</span>; flipped automatically for
          Red alliance (left/right walls swap under Mirror).
        </div>
      )}

      <TextField
        id="gate-name"
        label="Gate name"
        value={gate.name}
        disabled={isViewerMode}
        onChange={name => onUpdateGate({name})}
        testId="inspector-gate-name"
      />

      <div className="field-grid-2">
        <NumberField
          id="gate-entry-x"
          label="Entry X (Blue)"
          unit="m"
          step="0.05"
          value={gate.entry_x_m}
          disabled={isViewerMode}
          onNumber={v => updateEndpoint({entry_x_m: v})}
          testId="inspector-gate-entry-x"
        />
        <NumberField
          id="gate-entry-y"
          label="Entry Y (Blue)"
          unit="m"
          step="0.05"
          value={gate.entry_y_m}
          disabled={isViewerMode}
          onNumber={v => updateEndpoint({entry_y_m: v})}
          testId="inspector-gate-entry-y"
        />
      </div>

      <div className="field-grid-2">
        <NumberField
          id="gate-exit-x"
          label="Exit X (Blue)"
          unit="m"
          step="0.05"
          value={gate.exit_x_m}
          disabled={isViewerMode}
          onNumber={v => updateEndpoint({exit_x_m: v})}
          testId="inspector-gate-exit-x"
        />
        <NumberField
          id="gate-exit-y"
          label="Exit Y (Blue)"
          unit="m"
          step="0.05"
          value={gate.exit_y_m}
          disabled={isViewerMode}
          onNumber={v => updateEndpoint({exit_y_m: v})}
          testId="inspector-gate-exit-y"
        />
      </div>

      <div className="field-grid-2">
        <NumberField
          id="gate-corridor-left"
          label="Left wall corridor"
          unit="m"
          step="0.02"
          min="0.02"
          value={gate.corridor_left_m}
          disabled={isViewerMode}
          onNumber={v => {
            if (v > 0) onUpdateGate({corridor_left_m: v});
          }}
          testId="inspector-gate-corridor-left"
        />
        <NumberField
          id="gate-corridor-right"
          label="Right wall corridor"
          unit="m"
          step="0.02"
          min="0.02"
          value={gate.corridor_right_m}
          disabled={isViewerMode}
          onNumber={v => {
            if (v > 0) onUpdateGate({corridor_right_m: v});
          }}
          testId="inspector-gate-corridor-right"
        />
      </div>

      <div className="field-group">
        <div className="field-label">
          <span>Allowed robot headings</span>
          <span className="field-unit">deg</span>
        </div>
        <div
          className="gate-heading-presets"
          role="group"
          aria-label="Quick allowed heading presets"
        >
          {HEADING_PRESETS.map(preset => {
            const active = headingPresetMatches(
              gate.allowed_headings_rad,
              preset.headingsDeg,
            );
            return (
              <button
                key={preset.id}
                type="button"
                className={`btn btn-compact ${active ? 'btn-active' : ''}`}
                aria-pressed={active}
                disabled={isViewerMode}
                onClick={() => setAllowedHeadingsDeg(preset.headingsDeg)}
                data-testid={`gate-heading-preset-${preset.id}`}
              >
                <span className="mono">{preset.label}</span>
              </button>
            );
          })}
        </div>

        <div className="gate-headings-list" data-testid="gate-headings-list">
          {gate.allowed_headings_rad.map((hRad, hIdx) => (
            <div key={hIdx} className="gate-heading-row">
              <GateHeadingInput
                headingDeg={normalizeDegForDisplay(hRad)}
                index={hIdx}
                disabled={isViewerMode}
                onCommit={deg => updateHeadingAt(hIdx, deg)}
              />
              <button
                type="button"
                className="btn btn-icon btn-danger"
                disabled={isViewerMode || gate.allowed_headings_rad.length <= 1}
                onClick={() => removeHeadingAt(hIdx)}
                aria-label={`Remove heading ${hIdx + 1}`}
                title={
                  gate.allowed_headings_rad.length <= 1
                    ? 'At least one allowed heading is required'
                    : 'Remove heading'
                }
              >
                <IconTrash size={14} />
              </button>
            </div>
          ))}
        </div>

        <button
          type="button"
          className="btn btn-compact"
          disabled={isViewerMode}
          onClick={addCustomHeading}
          data-testid="gate-add-heading-button"
        >
          <IconPlus size={13} />
          <span>Add allowed heading</span>
        </button>
      </div>

      <NumberField
        id="gate-heading-tol"
        label="Heading tolerance"
        unit="deg"
        hint="Allowed angular deviation inside the gate (0–180°)."
        step="1"
        min="0"
        max={String(MAX_HEADING_TOL_DEG)}
        value={tolDeg}
        disabled={isViewerMode}
        onNumber={v => {
          if (v >= 0 && v <= MAX_HEADING_TOL_DEG) {
            onUpdateGate({
              heading_tolerance_rad: Number((v * DEG_TO_RAD).toFixed(4)),
            });
          }
        }}
        testId="inspector-gate-heading-tol"
      />

      <div className="field-grid-2">
        <NumberField
          id="gate-max-speed"
          label="Max speed"
          unit="m/s"
          step="0.1"
          min="0.2"
          placeholder="Default"
          value={gate.max_linear_mps ?? ''}
          disabled={isViewerMode}
          onClear={() => onUpdateGate({max_linear_mps: undefined})}
          onNumber={v => {
            if (v > 0) onUpdateGate({max_linear_mps: v});
          }}
          testId="inspector-gate-max-speed"
        />
        <NumberField
          id="gate-pre-align"
          label="Pre-entry align"
          unit="m"
          step="0.05"
          min="0"
          placeholder={String(DEFAULT_GATE_PRE_ENTRY_ALIGN_M)}
          value={gate.pre_entry_align_m ?? ''}
          disabled={isViewerMode}
          onClear={() => onUpdateGate({pre_entry_align_m: undefined})}
          onNumber={v => {
            if (v >= 0) onUpdateGate({pre_entry_align_m: v});
          }}
          testId="inspector-gate-pre-align"
        />
      </div>

      {matchedTraversals.length > 0 ? (
        <div className="notice-box" data-testid="gate-traversal-status">
          <h3 className="section-title">Active path traversals</h3>
          <dl className="kv-list gate-traversal-list">
            {matchedTraversals.map((tr, ti) => (
              <React.Fragment key={ti}>
                <dt>{tr.forward ? 'Forward' : 'Reverse'}</dt>
                <dd>
                  {tr.s_enter_m.toFixed(2)}–{tr.s_exit_m.toFixed(2)} m ·{' '}
                  {normalizeDegForDisplay(tr.selected_heading_rad)}°
                </dd>
              </React.Fragment>
            ))}
          </dl>
        </div>
      ) : (
        <div className="notice-box" data-testid="gate-no-traversal">
          Current path does not pass through this gate. Drag the{' '}
          <span className="mono">I</span> / <span className="mono">O</span>{' '}
          handles over the passage to constrain it.
        </div>
      )}
    </div>
  );
};
