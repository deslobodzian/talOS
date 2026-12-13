// Live disabled-only Tuning panel for Studio (REQ-SAFE-35, REQ-SAFE-49):
// REST polling, draft management, mutation actions (/api/tuning/{apply,reset,
// patch,save}), and PanelDefinition registration. Presentational components
// live in ./view.tsx.

import {useCallback, useEffect, useMemo, useRef, useState} from 'react';

import {
  type GravityType,
  isRecord,
  parseWriteErrorPayload,
  type TuningResponse,
} from '../../data/disabled_writes';
import {useBridgeHttpUrl} from '../../data/hooks';
import {fetchJsonResult} from '../../data/http';
import type {PanelDefinition} from '../types';
import {
  classifyTuningHttpError,
  configBasename,
  defaultSelection,
  motorDraftFromEntry,
  type MotorFieldKey,
  type MotorSlotDraft,
  type MotorSlotIndex,
  paramDraftFromEntry,
  parseTuningResponse,
  selectionStillValid,
  type SelectionTarget,
  TUNING_POLL_INTERVAL_MS,
  type TuningErrorBanner,
  validateMotorDraft,
  validateParamDraft,
} from './model';
import {
  type PatchPreviewState,
  type SaveDialogState,
  TuningPanelView,
  type TuningViewProps,
} from './view';
import './tuning.css';

export {TuningPanelView};
export type {PatchPreviewState, SaveDialogState, TuningViewProps};

export type TuningConfig = Record<string, never>;

const defaultConfig: TuningConfig = {};
const parseConfig = (_raw: unknown): TuningConfig => ({});

function TuningPanel() {
  const bridgeHttpUrl = useBridgeHttpUrl();
  const [data, setData] = useState<TuningResponse|null>(null);
  const [loading, setLoading] = useState(false);
  const [offline, setOffline] = useState(false);
  const [selection, setSelection] = useState<SelectionTarget|null>(null);
  const [slot, setSlot] = useState<MotorSlotIndex>(0);
  const [motorDraft, setMotorDraft] = useState<MotorSlotDraft|null>(null);
  const [paramDraft, setParamDraft] = useState('');
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<TuningErrorBanner|null>(null);
  const [notice, setNotice] = useState('');
  const [saveDialog, setSaveDialog] = useState<SaveDialogState|null>(null);
  const [patchPreview, setPatchPreview] = useState<PatchPreviewState|null>(null);

  const localEditedRef = useRef(false);
  const selectionRef = useRef<SelectionTarget|null>(null);
  selectionRef.current = selection;
  const slotRef = useRef<MotorSlotIndex>(0);
  slotRef.current = slot;
  const fetchSeqRef = useRef(0);

  const syncDraftFromServer = useCallback((
      nextData: TuningResponse, target: SelectionTarget|null, activeSlot: MotorSlotIndex,
      force: boolean) => {
    if (!force && localEditedRef.current) return;
    if (!target) return;
    if (target.kind === 'motor') {
      const motor = nextData.motors.find(m => m.id === target.id);
      if (motor) {
        setMotorDraft(motorDraftFromEntry(motor, activeSlot));
        localEditedRef.current = false;
      }
    } else {
      const param = nextData.params.find(
          p => p.subsystem === target.subsystem && p.key === target.key);
      if (param) {
        setParamDraft(paramDraftFromEntry(param));
        localEditedRef.current = false;
      }
    }
  }, []);

  const fetchTuning = useCallback(async (forceResetDraft: boolean) => {
    if (!bridgeHttpUrl) return;
    const seq = ++fetchSeqRef.current;
    if (forceResetDraft) setLoading(true);
    try {
      const res = await fetchJsonResult(`${bridgeHttpUrl}/api/tuning`, {cache: 'no-store'});
      if (seq !== fetchSeqRef.current) return;
      if (!res.ok) {
        const {error: errText} = parseWriteErrorPayload(res.body);
        setOffline(res.networkError || res.status >= 500);
        setError(classifyTuningHttpError(res.status, errText, 'load'));
        return;
      }
      const parsed = parseTuningResponse(res.body);
      if (!parsed) {
        setOffline(true);
        setError({kind: 'http', message: 'Malformed /api/tuning payload from bridge.', needsReload: false});
        return;
      }
      setOffline(false);
      setData(parsed);
      if (forceResetDraft) setError(null);
      const nextTarget = selectionStillValid(parsed, selectionRef.current) ?
          selectionRef.current : defaultSelection(parsed);
      setSelection(nextTarget);
      syncDraftFromServer(parsed, nextTarget, slotRef.current, forceResetDraft);
    } finally {
      if (seq === fetchSeqRef.current) setLoading(false);
    }
  }, [bridgeHttpUrl, syncDraftFromServer]);

  useEffect(() => {
    if (!bridgeHttpUrl) {
      setData(null);
      setSelection(null);
      setMotorDraft(null);
      setParamDraft('');
      setOffline(false);
      setError(null);
      setNotice('');
      setSaveDialog(null);
      setPatchPreview(null);
      localEditedRef.current = false;
      return;
    }
    void fetchTuning(true);
    const id = setInterval(() => {
      if (typeof document !== 'undefined' && document.visibilityState === 'hidden') return;
      void fetchTuning(false);
    }, TUNING_POLL_INTERVAL_MS);
    return () => clearInterval(id);
  }, [bridgeHttpUrl, fetchTuning]);

  const selectedMotor = useMemo(() =>
      data && selection?.kind === 'motor' ?
          data.motors.find(m => m.id === selection.id) ?? null : null,
      [data, selection]);

  const selectedParam = useMemo(() =>
      data && selection?.kind === 'param' ?
          data.params.find(
              p => p.subsystem === selection.subsystem && p.key === selection.key) ?? null :
          null,
      [data, selection]);

  const handleSelect = (target: SelectionTarget) => {
    setSelection(target);
    setError(null);
    setNotice('');
    setPatchPreview(null);
    localEditedRef.current = false;
    if (data) syncDraftFromServer(data, target, slot, true);
  };

  const handleSlotChange = (nextSlot: MotorSlotIndex) => {
    setSlot(nextSlot);
    setError(null);
    setNotice('');
    localEditedRef.current = false;
    if (data && selection?.kind === 'motor') {
      syncDraftFromServer(data, selection, nextSlot, true);
    }
  };

  const handleMotorFieldChange = (field: MotorFieldKey, value: string) => {
    localEditedRef.current = true;
    setMotorDraft(prev => {
      const base = prev ?? (selectedMotor ? motorDraftFromEntry(selectedMotor, slot) : null);
      return base ? {...base, [field]: value} : prev;
    });
  };

  const handleGravityChange = (gravity: GravityType) => {
    localEditedRef.current = true;
    setMotorDraft(prev => {
      const base = prev ?? (selectedMotor ? motorDraftFromEntry(selectedMotor, slot) : null);
      return base ? {...base, gravity_type: gravity} : prev;
    });
  };

  const handleParamDraftChange = (value: string) => {
    localEditedRef.current = true;
    setParamDraft(value);
  };

  const postJson = async (
      path: string, payload: object, action: 'apply'|'reset'|'patch'|'save'):
      Promise<{ok: true; body: Record<string, unknown>}|{ok: false}> => {
    if (!bridgeHttpUrl) return {ok: false};
    setBusy(true);
    setError(null);
    setNotice('');
    try {
      const res = await fetchJsonResult(`${bridgeHttpUrl}${path}`, {jsonBody: payload});
      if (res.ok && isRecord(res.body)) {
        setOffline(false);
        return {ok: true, body: res.body};
      }
      if (!res.ok && res.networkError) {
        setOffline(true);
        setError(classifyTuningHttpError(0, '', action));
        return {ok: false};
      }
      const {error: errText, gate} = parseWriteErrorPayload(res.body);
      if (gate) {
        setData(prev => prev ? {...prev, disabled_gate: gate} : prev);
      }
      setError(classifyTuningHttpError(res.status, errText, action));
      return {ok: false};
    } finally {
      setBusy(false);
    }
  };

  const handleApply = async () => {
    if (selectedMotor && motorDraft) {
      const validation = validateMotorDraft(selectedMotor, slot, motorDraft);
      if (!validation.ok) {
        setError({kind: 'validation', message: validation.summary, needsReload: false});
        return;
      }
      const res = await postJson('/api/tuning/apply', {
        kind: 'motor',
        motor_id: selectedMotor.id,
        slot,
        gains: validation.gains,
        cruise_velocity_rps: validation.cruise_velocity_rps,
        acceleration_rps2: validation.acceleration_rps2,
        jerk_rps3: validation.jerk_rps3,
        motion_magic_expo_kv: validation.motion_magic_expo_kv,
        motion_magic_expo_ka: validation.motion_magic_expo_ka
      }, 'apply');
      if (res.ok) {
        const reqId = typeof res.body.request_id === 'number' ? res.body.request_id : 0;
        localEditedRef.current = false;
        setNotice(`Applied ${selectedMotor.name} slot ${slot}${reqId > 0 ? ` (#${reqId})` : ''}`);
        await fetchTuning(true);
      }
    } else if (selectedParam) {
      if (!selectedParam.live_tunable) {
        setError({
          kind: 'validation',
          message: 'This parameter is TOML-only; save to TOML and restart to apply.',
          needsReload: false
        });
        return;
      }
      const validation = validateParamDraft(paramDraft);
      if (!validation.ok) {
        setError({kind: 'validation', message: validation.error, needsReload: false});
        return;
      }
      const res = await postJson('/api/tuning/apply', {
        kind: 'param',
        subsystem: selectedParam.subsystem,
        key: selectedParam.key,
        value: validation.value
      }, 'apply');
      if (res.ok) {
        const reqId = typeof res.body.request_id === 'number' ? res.body.request_id : 0;
        localEditedRef.current = false;
        setNotice(
            `Applied ${selectedParam.subsystem}.${selectedParam.key}${reqId > 0 ? ` (#${reqId})` : ''}`);
        await fetchTuning(true);
      }
    }
  };

  const handleReset = async () => {
    if (selectedMotor) {
      const res = await postJson('/api/tuning/reset', {
        kind: 'motor', motor_id: selectedMotor.id, slot
      }, 'reset');
      if (res.ok) {
        localEditedRef.current = false;
        setNotice(`Reset ${selectedMotor.name} slot ${slot} to saved TOML values`);
        await fetchTuning(true);
      }
    } else if (selectedParam) {
      if (!selectedParam.live_tunable) {
        localEditedRef.current = false;
        setParamDraft(paramDraftFromEntry(selectedParam));
        setError(null);
        setNotice('');
        return;
      }
      const res = await postJson('/api/tuning/reset', {
        kind: 'param', subsystem: selectedParam.subsystem, key: selectedParam.key
      }, 'reset');
      if (res.ok) {
        localEditedRef.current = false;
        setNotice(`Reset ${selectedParam.subsystem}.${selectedParam.key} to saved TOML value`);
        await fetchTuning(true);
      }
    }
  };

  const patchPayload = (): object|null => {
    if (selectedMotor) return {kind: 'motor', motor_id: selectedMotor.id, slot};
    if (selectedParam) {
      if (!selectedParam.live_tunable) {
        const validation = validateParamDraft(paramDraft);
        if (!validation.ok) {
          setError({kind: 'validation', message: validation.error, needsReload: false});
          return null;
        }
        return {
          kind: 'param',
          subsystem: selectedParam.subsystem,
          key: selectedParam.key,
          value: validation.value
        };
      }
      return {kind: 'param', subsystem: selectedParam.subsystem, key: selectedParam.key};
    }
    return null;
  };

  const handleRequestSaveDialog = async () => {
    const payload = patchPayload();
    if (!payload || !data) return;
    const res = await postJson('/api/tuning/patch', payload, 'patch');
    if (!res.ok) return;
    if (typeof res.body.target_file === 'string' &&
        typeof res.body.toml_patch === 'string') {
      setSaveDialog({
        targetFile: res.body.target_file,
        tomlPatch: res.body.toml_patch,
        expectedSha256: data.config_sha256
      });
    } else {
      setError({kind: 'http', message: 'Malformed /api/tuning/patch payload from bridge.', needsReload: false});
    }
  };

  const handleConfirmSave = async () => {
    if (!saveDialog) return;
    let payload: object|null = null;
    if (selectedMotor) {
      payload = {
        kind: 'motor',
        motor_id: selectedMotor.id,
        slot,
        expected_sha256: saveDialog.expectedSha256
      };
    } else if (selectedParam) {
      if (!selectedParam.live_tunable) {
        const validation = validateParamDraft(paramDraft);
        if (!validation.ok) {
          setSaveDialog(null);
          setError({kind: 'validation', message: validation.error, needsReload: false});
          return;
        }
        payload = {
          kind: 'param',
          subsystem: selectedParam.subsystem,
          key: selectedParam.key,
          value: validation.value,
          expected_sha256: saveDialog.expectedSha256
        };
      } else {
        payload = {
          kind: 'param',
          subsystem: selectedParam.subsystem,
          key: selectedParam.key,
          expected_sha256: saveDialog.expectedSha256
        };
      }
    }
    if (!payload) return;
    const restartRequired = selectedParam !== null && !selectedParam.live_tunable;
    const res = await postJson('/api/tuning/save', payload, 'save');
    setSaveDialog(null);
    if (res.ok) {
      const savedPath = typeof res.body.path === 'string' ?
          configBasename(res.body.path) : configBasename(data?.config_path ?? '');
      localEditedRef.current = false;
      setNotice(restartRequired ?
          `Saved changes to ${savedPath} (restart required to apply)` :
          `Saved changes to ${savedPath}`);
      await fetchTuning(true);
    }
  };

  const handleCopyPatch = async () => {
    const payload = patchPayload();
    if (!payload) return;
    const res = await postJson('/api/tuning/patch', payload, 'patch');
    if (!res.ok) return;
    if (typeof res.body.target_file === 'string' &&
        typeof res.body.toml_patch === 'string') {
      let copied = false;
      try {
        if (typeof navigator !== 'undefined' && navigator.clipboard?.writeText) {
          await navigator.clipboard.writeText(res.body.toml_patch);
          copied = true;
        }
      } catch {
        copied = false;
      }
      setPatchPreview({
        targetFile: res.body.target_file,
        tomlPatch: res.body.toml_patch,
        copied
      });
      setNotice(copied ? 'Copied TOML patch to clipboard' : 'Generated TOML patch below');
    } else {
      setError({kind: 'http', message: 'Malformed /api/tuning/patch payload from bridge.', needsReload: false});
    }
  };

  return <TuningPanelView
      bridgeHttpUrl={bridgeHttpUrl}
      loading={loading}
      offline={offline}
      data={data}
      selection={selection}
      slot={slot}
      motorDraft={motorDraft}
      paramDraft={paramDraft}
      busy={busy}
      error={error}
      notice={notice}
      saveDialog={saveDialog}
      patchPreview={patchPreview}
      onRefresh={() => { void fetchTuning(true); }}
      onSelect={handleSelect}
      onSlotChange={handleSlotChange}
      onMotorFieldChange={handleMotorFieldChange}
      onGravityChange={handleGravityChange}
      onParamDraftChange={handleParamDraftChange}
      onApply={() => { void handleApply(); }}
      onReset={() => { void handleReset(); }}
      onRequestSaveDialog={() => { void handleRequestSaveDialog(); }}
      onConfirmSave={() => { void handleConfirmSave(); }}
      onCancelSave={() => setSaveDialog(null)}
      onCopyPatch={() => { void handleCopyPatch(); }}
      onDismissPatch={() => setPatchPreview(null)}/>;
}

export const tuningPanel: PanelDefinition<TuningConfig> = {
  id: 'tuning',
  title: 'Tuning',
  category: 'Tools',
  description: 'Live disabled-only motor PID/MotionMagic and subsystem parameter tuning.',
  defaultConfig,
  parseConfig,
  component: TuningPanel,
  recorded: false,
  liveOnlyReason: 'Live-only: disabled tuning requires a live robot connection'
};
