// Presentational UI for the Studio Live Tuning panel (REQ-SAFE-35, REQ-SAFE-49).
// Decoupled from fetch/polling so tests render every operational state
// deterministically via react-dom/server.

import {useEffect, useId, useRef} from 'react';

import {
  classifyDisabledGate,
  type GravityType,
  type MotorTuningEntry,
  type ParamTuningEntry,
  type TuningResponse,
} from '../../data/disabled_writes';
import {EmptyState} from '../../ui/primitives';
import {
  configBasename,
  countUnsavedItems,
  formatTuningNumber,
  GRAVITY_TYPE_LABELS,
  groupMotorsBySubsystem,
  isMotorDraftModifiedAgainst,
  isParamDraftModifiedAgainst,
  MOTION_MAGIC_FIELDS,
  MOTOR_GAIN_FIELDS,
  motorDraftFromEntry,
  type MotorFieldKey,
  motorFieldValue,
  type MotorSlotDraft,
  type MotorSlotIndex,
  parseFiniteNumber,
  reconcileMotorSlot,
  type SelectionTarget,
  type TuningErrorBanner,
  validateMotorDraft,
  validateParamDraft,
  valuesDiffer,
} from './model';

export interface SaveDialogState {
  targetFile: string;
  tomlPatch: string;
  expectedSha256: string;
}

export interface PatchPreviewState {
  targetFile: string;
  tomlPatch: string;
  copied: boolean;
}

export interface TuningViewProps {
  bridgeHttpUrl: string|null;
  loading: boolean;
  offline: boolean;
  data: TuningResponse|null;
  selection: SelectionTarget|null;
  slot: MotorSlotIndex;
  motorDraft: MotorSlotDraft|null;
  paramDraft: string;
  busy: boolean;
  error: TuningErrorBanner|null;
  notice: string;
  saveDialog: SaveDialogState|null;
  patchPreview: PatchPreviewState|null;
  onRefresh: () => void;
  onSelect: (target: SelectionTarget) => void;
  onSlotChange: (slot: MotorSlotIndex) => void;
  onMotorFieldChange: (field: MotorFieldKey, value: string) => void;
  onGravityChange: (gravity: GravityType) => void;
  onParamDraftChange: (value: string) => void;
  onApply: () => void;
  onReset: () => void;
  onRequestSaveDialog: () => void;
  onConfirmSave: () => void;
  onCancelSave: () => void;
  onCopyPatch: () => void;
  onDismissPatch: () => void;
}

function pillClass(tone: 'good'|'bad'|'warn'|'neutral'): string {
  return `tuning-pill tuning-pill-${tone}`;
}

function SaveConfirmDialog({dialog, busy, onConfirm, onCancel}: {
  dialog: SaveDialogState;
  busy: boolean;
  onConfirm: () => void;
  onCancel: () => void;
}) {
  const titleId = useId();
  const dialogRef = useRef<HTMLDialogElement|null>(null);
  const isSsr = typeof HTMLDialogElement === 'undefined';

  useEffect(() => {
    const el = dialogRef.current;
    if (!el || el.open) return;
    if (typeof el.showModal === 'function') {
      el.showModal();
    } else {
      el.setAttribute('open', '');
    }
    return () => {
      if (el.open && typeof el.close === 'function') el.close();
    };
  }, [dialog]);

  return <dialog
      ref={dialogRef}
      className="tuning-save-dialog"
      open={isSsr ? true : undefined}
      aria-modal="true"
      aria-labelledby={titleId}
      onCancel={e => {
        e.preventDefault();
        if (!busy) onCancel();
      }}>
    <div className="tuning-dialog-header">
      <h3 id={titleId}>Confirm Save to TOML</h3>
    </div>
    <div className="tuning-dialog-body">
      <div className="tuning-dialog-target">
        <span>Target file:</span>
        <code>{dialog.targetFile}</code>
        {dialog.expectedSha256 &&
          <span>Expected SHA-256: <code>{dialog.expectedSha256.slice(0, 16)}…</code></span>}
      </div>
      <pre className="tuning-patch-pre">{dialog.tomlPatch}</pre>
    </div>
    <div className="tuning-dialog-actions">
      <button type="button" disabled={busy} onClick={onCancel}>Cancel</button>
      <button type="button" className="primary" disabled={busy} onClick={onConfirm}>
        {busy ? 'Saving…' : 'Write to TOML'}
      </button>
    </div>
  </dialog>;
}

function MotorEditor({
  motor, slot, draft, writesEnabled, canWrite, saveTomlSupported, busy, idPrefix,
  onSlotChange, onFieldChange, onGravityChange, onApply, onReset,
  onRequestSaveDialog, onCopyPatch
}: {
  motor: MotorTuningEntry;
  slot: MotorSlotIndex;
  draft: MotorSlotDraft;
  writesEnabled: boolean;
  canWrite: boolean;
  saveTomlSupported: boolean;
  busy: boolean;
  idPrefix: string;
  onSlotChange: (slot: MotorSlotIndex) => void;
  onFieldChange: (field: MotorFieldKey, value: string) => void;
  onGravityChange: (gravity: GravityType) => void;
  onApply: () => void;
  onReset: () => void;
  onRequestSaveDialog: () => void;
  onCopyPatch: () => void;
}) {
  const reconciliation = reconcileMotorSlot(motor, slot);
  const validation = validateMotorDraft(motor, slot, draft);
  const fieldErrors = validation.ok ? {} : validation.fieldErrors;
  const savedSlot = motor.saved.slots[slot];
  const actualSlot = motor.actual?.slots[slot] ?? null;
  const draftDiffersFromSaved = isMotorDraftModifiedAgainst(motor.saved, slot, draft);
  const hasUnappliedLocalEdits = isMotorDraftModifiedAgainst(
      motor.requested ?? motor.saved, slot, draft);
  const showUnsaved = motor.dirty || draftDiffersFromSaved;

  const renderRow = (field: {key: MotorFieldKey; label: string; unit: string}) => {
    const inputId = `${idPrefix}-m${motor.id}-s${slot}-${field.key}`;
    const savedVal = motorFieldValue(motor.saved, slot, field.key);
    const actualVal = motor.actual ? motorFieldValue(motor.actual, slot, field.key) : null;
    const reqVal = motor.requested ? motorFieldValue(motor.requested, slot, field.key) : savedVal;
    const parsedDraft = parseFiniteNumber(draft[field.key]);
    const isFieldDirty = parsedDraft === null || valuesDiffer(parsedDraft, savedVal);
    const isMismatch = reconciliation.mismatchedFields.has(field.key);
    const errText = fieldErrors[field.key];

    return <tr key={field.key}>
      <th scope="row">
        <label htmlFor={inputId}>{field.label}</label>
        {field.unit && <span className="tuning-field-unit">{field.unit}</span>}
      </th>
      <td className="tuning-num-cell">{formatTuningNumber(savedVal)}</td>
      {!motor.is_follower && <td className="tuning-input-cell">
        {writesEnabled ?
          <>
            <input
                id={inputId}
                type="text"
                inputMode="decimal"
                spellCheck={false}
                className={'tuning-num-input' +
                    (errText ? ' invalid' : isFieldDirty ? ' dirty' : '')}
                value={draft[field.key]}
                aria-invalid={errText ? true : undefined}
                onChange={e => onFieldChange(field.key, e.target.value)}/>
            {errText && <div className="tuning-field-error">{errText}</div>}
          </> :
          <span className="tuning-num-cell">{formatTuningNumber(reqVal)}</span>}
      </td>}
      <td className={'tuning-num-cell' + (isMismatch ? ' tuning-actual-mismatch' : '')}>
        {formatTuningNumber(actualVal)}
      </td>
    </tr>;
  };

  const gravityId = `${idPrefix}-m${motor.id}-s${slot}-gravity`;
  const gravityMismatch = reconciliation.mismatchedFields.has('gravity_type');

  return <>
    <div className="tuning-detail-header">
      <div className="tuning-detail-title">
        <h3>{motor.name}</h3>
        <div className="tuning-detail-sub">
          <span>Subsystem: {motor.subsystem}</span>
          <span>·</span>
          <span>ID {motor.id}</span>
          <span>·</span>
          <span>Max {formatTuningNumber(motor.max_velocity_rps)} rps</span>
          {motor.last_request_id > 0 && <>
            <span>·</span>
            <span>Req #{motor.last_request_id}</span>
          </>}
        </div>
      </div>
      <div className="tuning-detail-badges">
        <span className={pillClass('neutral')}>{motor.controller}</span>
        {motor.is_follower && <span className={pillClass('neutral')}>FOLLOWER</span>}
        <span className={pillClass(reconciliation.tone)} title={reconciliation.detail}>
          {reconciliation.label}
        </span>
        <span className={pillClass(showUnsaved ? 'warn' : 'good')}>
          {showUnsaved ? 'Unsaved' : 'Saved (TOML)'}
        </span>
      </div>
    </div>

    {motor.is_follower &&
      <div className="tuning-follower-notice" role="note">
        Follower motor — gains are inherited from its leader and cannot be edited directly.
      </div>}

    <div className="tuning-controls-row">
      <div className="tuning-slot-tabs" role="tablist" aria-label="Gain slot">
        {([0, 1, 2] as const).map(idx =>
          <button
              key={idx}
              type="button"
              role="tab"
              aria-selected={slot === idx}
              className={'tuning-slot-tab' + (slot === idx ? ' active' : '')}
              onClick={() => onSlotChange(idx)}>
            Slot {idx}
          </button>)}
      </div>

      <div className="tuning-gravity-control">
        <label htmlFor={gravityId}>Gravity type</label>
        {!motor.is_follower && writesEnabled ?
          <select
              id={gravityId}
              value={draft.gravity_type}
              onChange={e => onGravityChange(e.target.value as GravityType)}>
            <option value="elevator_static">{GRAVITY_TYPE_LABELS.elevator_static}</option>
            <option value="arm_cosine">{GRAVITY_TYPE_LABELS.arm_cosine}</option>
          </select> :
          <code id={gravityId}>{GRAVITY_TYPE_LABELS[savedSlot.gravity_type]}</code>}
        {actualSlot && gravityMismatch &&
          <span className="tuning-gravity-meta">
            Actual: {GRAVITY_TYPE_LABELS[actualSlot.gravity_type]}
          </span>}
      </div>
    </div>

    <div className="tuning-table-wrap">
      <table className="tuning-table">
        <thead>
          <tr>
            <th>Field</th>
            <th className="num-col">Saved (TOML)</th>
            {!motor.is_follower && <th className="num-col">Requested (Input)</th>}
            <th className="num-col">Actual (Hardware)</th>
          </tr>
        </thead>
        <tbody>
          <tr className="group-row">
            <td colSpan={motor.is_follower ? 3 : 4}>PID &amp; Feedforward — Slot {slot}</td>
          </tr>
          {MOTOR_GAIN_FIELDS.map(renderRow)}
          <tr className="group-row">
            <td colSpan={motor.is_follower ? 3 : 4}>MotionMagic Profile</td>
          </tr>
          {MOTION_MAGIC_FIELDS.map(renderRow)}
        </tbody>
      </table>
    </div>

    {!motor.is_follower && (writesEnabled ?
      <div className="tuning-actions">
        <button
            type="button"
            className="primary"
            disabled={!canWrite || busy || !validation.ok}
            title={!validation.ok ? validation.summary : undefined}
            onClick={onApply}>
          {busy ? 'Applying…' : 'Apply (Disabled Only)'}
        </button>
        <button
            type="button"
            disabled={!canWrite || busy || (!motor.dirty && !draftDiffersFromSaved)}
            onClick={onReset}>
          Reset to Saved
        </button>
        {saveTomlSupported ?
          <button
              type="button"
              disabled={!canWrite || busy || !motor.dirty || hasUnappliedLocalEdits}
              title={hasUnappliedLocalEdits ?
                'Apply edits before saving to TOML' :
                !motor.dirty ? 'No unsaved changes to write' : undefined}
              onClick={onRequestSaveDialog}>
            Save to TOML
          </button> :
          <button
              type="button"
              disabled={busy}
              onClick={onCopyPatch}>
            Copy TOML Patch
          </button>}
        <span className="tuning-actions-hint">
          {!validation.ok ? validation.summary :
            hasUnappliedLocalEdits ? 'Local edits not yet applied to hardware' :
            !saveTomlSupported ? 'Read-only bundle: copy patch into your robot repo' :
            motor.dirty ? 'Applied in RAM; save to persist in TOML' :
            'Matches saved TOML'}
        </span>
      </div> :
      <div className="tuning-readonly-notice" role="note">
        Read-only mode: set <code>allow_disabled_writes = true</code> under <code>[studio]</code> in robot.toml to apply tuning changes.
      </div>)}
  </>;
}

function ParamEditor({
  param, draft, writesEnabled, canWrite, saveTomlSupported, busy, idPrefix,
  onDraftChange, onApply, onReset, onRequestSaveDialog, onCopyPatch
}: {
  param: ParamTuningEntry;
  draft: string;
  writesEnabled: boolean;
  canWrite: boolean;
  saveTomlSupported: boolean;
  busy: boolean;
  idPrefix: string;
  onDraftChange: (value: string) => void;
  onApply: () => void;
  onReset: () => void;
  onRequestSaveDialog: () => void;
  onCopyPatch: () => void;
}) {
  const validation = validateParamDraft(draft);
  const draftDiffersFromSaved = isParamDraftModifiedAgainst(param.saved_value, draft);
  const hasUnappliedLocalEdits = isParamDraftModifiedAgainst(
      param.requested_value ?? param.saved_value, draft);
  const showUnsaved = param.dirty || draftDiffersFromSaved;
  const inputId = `${idPrefix}-p-${param.subsystem}-${param.key}`;

  return <>
    <div className="tuning-detail-header">
      <div className="tuning-detail-title">
        <h3>{param.subsystem}.{param.key}</h3>
        <div className="tuning-detail-sub">
          <span>Subsystem parameter</span>
          <span>·</span>
          <span>key_id {param.key_id}</span>
        </div>
      </div>
      <div className="tuning-detail-badges">
        <span className={pillClass(showUnsaved ? 'warn' : 'good')}>
          {showUnsaved ? 'Unsaved' : 'Saved (TOML)'}
        </span>
      </div>
    </div>

    <div className="tuning-table-wrap">
      <table className="tuning-table">
        <thead>
          <tr>
            <th>Parameter</th>
            <th className="num-col">Saved (TOML)</th>
            <th className="num-col">Requested (Input)</th>
          </tr>
        </thead>
        <tbody>
          <tr>
            <th scope="row">
              <label htmlFor={inputId}>{param.key}</label>
            </th>
            <td className="tuning-num-cell">{formatTuningNumber(param.saved_value)}</td>
            <td className="tuning-input-cell">
              {writesEnabled ?
                <>
                  <input
                      id={inputId}
                      type="text"
                      inputMode="decimal"
                      spellCheck={false}
                      className={'tuning-num-input' +
                          (!validation.ok ? ' invalid' : draftDiffersFromSaved ? ' dirty' : '')}
                      value={draft}
                      aria-invalid={!validation.ok ? true : undefined}
                      onChange={e => onDraftChange(e.target.value)}/>
                  {!validation.ok && <div className="tuning-field-error">{validation.error}</div>}
                </> :
                <span className="tuning-num-cell">
                  {formatTuningNumber(param.requested_value ?? param.saved_value)}
                </span>}
            </td>
          </tr>
        </tbody>
      </table>
    </div>

    {writesEnabled ?
      <div className="tuning-actions">
        <button
            type="button"
            className="primary"
            disabled={!canWrite || busy || !validation.ok}
            title={!validation.ok ? validation.error : undefined}
            onClick={onApply}>
          {busy ? 'Applying…' : 'Apply (Disabled Only)'}
        </button>
        <button
            type="button"
            disabled={!canWrite || busy || (!param.dirty && !draftDiffersFromSaved)}
            onClick={onReset}>
          Reset to Saved
        </button>
        {saveTomlSupported ?
          <button
              type="button"
              disabled={!canWrite || busy || !param.dirty || hasUnappliedLocalEdits}
              title={hasUnappliedLocalEdits ?
                'Apply edits before saving to TOML' :
                !param.dirty ? 'No unsaved changes to write' : undefined}
              onClick={onRequestSaveDialog}>
            Save to TOML
          </button> :
          <button
              type="button"
              disabled={busy}
              onClick={onCopyPatch}>
            Copy TOML Patch
          </button>}
        <span className="tuning-actions-hint">
          {!validation.ok ? validation.error :
            hasUnappliedLocalEdits ? 'Local edits not yet applied' :
            !saveTomlSupported ? 'Read-only bundle: copy patch into your robot repo' :
            param.dirty ? 'Applied in RAM; save to persist in TOML' :
            'Matches saved TOML'}
        </span>
      </div> :
      <div className="tuning-readonly-notice" role="note">
        Read-only mode: set <code>allow_disabled_writes = true</code> under <code>[studio]</code> in robot.toml to tune parameters.
      </div>}
  </>;
}

export function TuningPanelView(props: TuningViewProps) {
  const idPrefix = useId();
  const {
    bridgeHttpUrl, loading, offline, data, selection, slot, motorDraft,
    paramDraft, busy, error, notice, saveDialog, patchPreview,
    onRefresh, onSelect, onSlotChange, onMotorFieldChange, onGravityChange,
    onParamDraftChange, onApply, onReset, onRequestSaveDialog, onConfirmSave,
    onCancelSave, onCopyPatch, onDismissPatch
  } = props;

  if (!bridgeHttpUrl) {
    return <div className="tuning">
      <div className="tuning-empty-wrap">
        <EmptyState>
          Connect to a live robot bridge in the header to tune motor PID/MotionMagic gains and subsystem parameters while disabled.
        </EmptyState>
      </div>
    </div>;
  }

  if (!data) {
    return <div className="tuning">
      <div className="tuning-topbar">
        <div className="tuning-gate-group" aria-live="polite">
          <span className={pillClass(offline ? 'bad' : 'neutral')}>
            {offline ? 'OFFLINE' : 'CONNECTING'}
          </span>
          <span className="tuning-gate-detail">
            {loading ? `Loading tuning state from ${bridgeHttpUrl}…` :
              error?.message ?? `Bridge ${bridgeHttpUrl} unreachable`}
          </span>
        </div>
        <div className="tuning-meta-group">
          <button type="button" className="tuning-refresh-btn" disabled={loading}
                  onClick={onRefresh}>
            {loading ? 'Loading…' : 'Retry'}
          </button>
        </div>
      </div>
      <div className="tuning-empty-wrap">
        <EmptyState>
          {loading ? 'Fetching /api/tuning…' :
            (error?.message || 'Tuning endpoint unavailable on this bridge.')}
        </EmptyState>
      </div>
    </div>;
  }

  const gate = classifyDisabledGate(data.disabled_gate, {
    writesEnabled: data.writes_enabled,
    offline
  });
  const unsavedCount = countUnsavedItems(data);
  const motorGroups = groupMotorsBySubsystem(data.motors);
  const selectedMotor = selection?.kind === 'motor' ?
      data.motors.find(m => m.id === selection.id) ?? null : null;
  const selectedParam = selection?.kind === 'param' ?
      data.params.find(p => p.subsystem === selection.subsystem && p.key === selection.key) ?? null :
      null;
  const activeMotorDraft = selectedMotor ?
      (motorDraft ?? motorDraftFromEntry(selectedMotor, slot)) : null;

  return <div className="tuning">
    <div className="tuning-topbar">
      <div className="tuning-gate-group" aria-live="polite">
        <span className={`tuning-gate-pill ${pillClass(gate.tone)}`} title={gate.detail}>
          {gate.label}
        </span>
        <span className="tuning-gate-detail">{gate.detail}</span>
      </div>
      <div className="tuning-meta-group">
        <span className="tuning-config-file" title={data.config_path || 'robot.toml'}>
          {configBasename(data.config_path)}
        </span>
        <span className={pillClass(unsavedCount > 0 ? 'warn' : 'good')}>
          {unsavedCount > 0 ? `${unsavedCount} Unsaved` : 'Saved (TOML)'}
        </span>
        <button type="button" className="tuning-refresh-btn" disabled={loading}
                onClick={onRefresh}>
          {loading ? 'Refreshing…' : 'Refresh'}
        </button>
      </div>
    </div>

    {error && <div className="tuning-banner tuning-banner-error" role="alert">
      <span>{error.message}</span>
      {error.needsReload && <div className="tuning-banner-actions">
        <button type="button" onClick={onRefresh}>Reload from disk</button>
      </div>}
    </div>}

    {!error && notice &&
      <div className="tuning-banner tuning-banner-note" role="status" aria-live="polite">
        <span>{notice}</span>
      </div>}

    {data.motors.length === 0 && data.params.length === 0 ?
      <div className="tuning-empty-wrap">
        <EmptyState>
          No tunable TalonFX/TalonFXS motors or numeric subsystem parameters declared in {configBasename(data.config_path)}.
        </EmptyState>
      </div> :
      <div className="tuning-layout">
        <nav className="tuning-sidebar" aria-label="Tunable motors and parameters">
          {motorGroups.length > 0 && <div className="tuning-nav-section">
            <h4 className="tuning-nav-heading">Motors ({data.motors.length})</h4>
            {motorGroups.map(group =>
              <div className="tuning-subsystem-group" key={group.subsystem}>
                <div className="tuning-subsystem-label">{group.subsystem}</div>
                {group.motors.map(motor => {
                  const active = selectedMotor?.id === motor.id;
                  const refused = motor.last_status !== 'NONE' &&
                      motor.last_status !== 'OK' && motor.last_status !== 'PENDING';
                  return <button
                      key={motor.id}
                      type="button"
                      className={'tuning-item-btn' + (active ? ' selected' : '')}
                      aria-current={active ? 'true' : undefined}
                      onClick={() => onSelect({kind: 'motor', id: motor.id})}>
                    <span className="tuning-item-name" title={motor.name}>
                      {motor.motor_name || motor.name}
                    </span>
                    <span className="tuning-item-tags">
                      <span className="tuning-mini-tag">{motor.controller}</span>
                      {motor.is_follower &&
                        <span className="tuning-mini-tag tuning-mini-tag-follower">Follower</span>}
                      {motor.dirty &&
                        <span className="tuning-mini-tag tuning-mini-tag-dirty"
                              title="Unsaved changes">●</span>}
                      {refused &&
                        <span className="tuning-mini-tag tuning-mini-tag-error"
                              title={motor.last_status}>!</span>}
                    </span>
                  </button>;
                })}
              </div>)}
          </div>}

          {data.params.length > 0 && <div className="tuning-nav-section">
            <h4 className="tuning-nav-heading">Subsystem Params ({data.params.length})</h4>
            {data.params.map(param => {
              const active = selectedParam?.subsystem === param.subsystem &&
                  selectedParam?.key === param.key;
              return <button
                  key={`${param.subsystem}.${param.key}`}
                  type="button"
                  className={'tuning-item-btn' + (active ? ' selected' : '')}
                  aria-current={active ? 'true' : undefined}
                  onClick={() => onSelect({
                    kind: 'param', subsystem: param.subsystem, key: param.key
                  })}>
                <span className="tuning-item-name" title={`${param.subsystem}.${param.key}`}>
                  {param.subsystem}.{param.key}
                </span>
                <span className="tuning-item-tags">
                  <span className="tuning-item-val">
                    {formatTuningNumber(param.requested_value ?? param.saved_value)}
                  </span>
                  {param.dirty &&
                    <span className="tuning-mini-tag tuning-mini-tag-dirty"
                          title="Unsaved changes">●</span>}
                </span>
              </button>;
            })}
          </div>}
        </nav>

        <div className="tuning-detail">
          {selectedMotor && activeMotorDraft &&
            <MotorEditor
                motor={selectedMotor}
                slot={slot}
                draft={activeMotorDraft}
                writesEnabled={data.writes_enabled}
                canWrite={gate.canWrite}
                saveTomlSupported={data.save_toml_supported}
                busy={busy}
                idPrefix={idPrefix}
                onSlotChange={onSlotChange}
                onFieldChange={onMotorFieldChange}
                onGravityChange={onGravityChange}
                onApply={onApply}
                onReset={onReset}
                onRequestSaveDialog={onRequestSaveDialog}
                onCopyPatch={onCopyPatch}/>}

          {selectedParam &&
            <ParamEditor
                param={selectedParam}
                draft={paramDraft}
                writesEnabled={data.writes_enabled}
                canWrite={gate.canWrite}
                saveTomlSupported={data.save_toml_supported}
                busy={busy}
                idPrefix={idPrefix}
                onDraftChange={onParamDraftChange}
                onApply={onApply}
                onReset={onReset}
                onRequestSaveDialog={onRequestSaveDialog}
                onCopyPatch={onCopyPatch}/>}

          {!selectedMotor && !selectedParam &&
            <EmptyState>Select a motor or parameter from the left list to inspect or tune.</EmptyState>}

          {patchPreview && <div className="tuning-patch-box">
            <div className="tuning-patch-header">
              <span>
                TOML Patch for <code>{patchPreview.targetFile}</code>
                {patchPreview.copied ? ' · Copied to clipboard' : ''}
              </span>
              <button type="button" onClick={onDismissPatch}>Close</button>
            </div>
            <pre className="tuning-patch-pre">{patchPreview.tomlPatch}</pre>
          </div>}
        </div>
      </div>}

    {saveDialog &&
      <SaveConfirmDialog
          dialog={saveDialog}
          busy={busy}
          onConfirm={onConfirmSave}
          onCancel={onCancelSave}/>}
  </div>;
}
