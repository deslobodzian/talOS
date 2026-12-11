// Simulation-only Virtual Driver Station (`Sim DS`) panel (REQ-DEV-05,
// REQ-SAFE-35): polls bridge capabilities & status, streams POST /api/sim/ds
// at 20 Hz while controlling with a single-in-flight guard, supports keyboard
// drive (WASD/Arrows + Q/E + 1..8 + Space stop + blur safety zeroing) and
// HTML5 Gamepad API (`navigator.getGamepads()`).

import {useCallback, useEffect, useRef, useState} from 'react';

import {isRecord} from '../../data/disabled_writes';
import {useBridgeHttpUrl, useRobotStatus} from '../../data/hooks';
import {
  type BrowserGamepadLike,
  buildSimDsPayload,
  computeKeyboardJoystick,
  type GamepadAxisProfile,
  isTextInputTarget,
  mapBrowserGamepad,
  parseSimCapabilities,
  parseSimDsStatus,
  SIM_DS_HEARTBEAT_MS,
  SIM_DS_STATUS_POLL_MS,
  type SimDsAlliance,
  type SimDsMode,
  type SimDsRequestPayload,
  type SimDsStation,
} from '../../data/sim_ds';
import type {PanelDefinition} from '../types';
import {SimDsPanelView, type SimDsViewProps} from './view';
import './sim_ds.css';

export {SimDsPanelView};
export type {SimDsViewProps};

export type SimDsConfig = Record<string, never>;
const defaultConfig: SimDsConfig = {};
const parseConfig = (_raw: unknown): SimDsConfig => ({});

const DRIVE_KEY_CODES = new Set([
  'KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE',
  'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
  'Digit1', 'Digit2', 'Digit3', 'Digit4', 'Digit5', 'Digit6', 'Digit7', 'Digit8',
]);

export type SimDsDispatchResult =
    {ok: true; sequence: number; port: number}|
    {ok: false; status: number; error: string; portNotReady?: boolean};

export async function postSimDsPayload(
    bridgeHttpUrl: string,
    payload: SimDsRequestPayload,
    fetchFn: typeof fetch = globalThis.fetch): Promise<SimDsDispatchResult> {
  try {
    const resp = await fetchFn(`${bridgeHttpUrl}/api/sim/ds`, {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload)
    });
    let body: unknown = null;
    try {
      body = await resp.json();
    } catch {
      body = null;
    }
    if (resp.ok && isRecord(body) && body.ok === true &&
        typeof body.sequence === 'number' && typeof body.port === 'number') {
      return {ok: true, sequence: body.sequence, port: body.port};
    }
    const errText = isRecord(body) && typeof body.error === 'string' ?
        body.error :
        `HTTP ${resp.status}`;
    return {
      ok: false,
      status: resp.status,
      error: errText,
      portNotReady: resp.status === 503
    };
  } catch {
    return {ok: false, status: 0, error: 'Bridge HTTP API unreachable'};
  }
}

function readActiveBrowserGamepad(): BrowserGamepadLike|null {
  if (typeof navigator === 'undefined' ||
      typeof navigator.getGamepads !== 'function') {
    return null;
  }
  const pads = navigator.getGamepads();
  if (!pads) return null;
  for (const pad of pads) {
    if (pad && pad.connected) return pad;
  }
  return null;
}

interface ControlState {
  controlling: boolean;
  mode: SimDsMode;
  enabled: boolean;
  estop: boolean;
  alliance: SimDsAlliance;
  station: SimDsStation;
  keyboardEnabled: boolean;
  axisProfile: GamepadAxisProfile;
}

function SimDsPanel() {
  const bridgeHttpUrl = useBridgeHttpUrl();
  const robotStatus = useRobotStatus();

  const [loading, setLoading] = useState(false);
  const [offline, setOffline] = useState(false);
  const [simulation, setSimulation] = useState(false);
  const [simDsEnabled, setSimDsEnabled] = useState(false);
  const [portReady, setPortReady] = useState(false);
  const [lastSequence, setLastSequence] = useState(0);
  const [error, setError] = useState('');

  const [control, setControl] = useState<ControlState>({
    controlling: false,
    mode: 'disabled',
    enabled: false,
    estop: false,
    alliance: 'blue',
    station: 1,
    keyboardEnabled: false,
    axisProfile: 'sim_axis2'
  });

  const [gamepadName, setGamepadName] = useState<string|null>(null);
  const [displayAxes, setDisplayAxes] = useState<number[]>([0, 0, 0, 0, 0, 0]);
  const [buttonsMask, setButtonsMask] = useState(0);
  const [virtualButtonsMask, setVirtualButtonsMask] = useState(0);

  const controlRef = useRef(control);
  controlRef.current = control;
  const simDsEnabledRef = useRef(simDsEnabled);
  simDsEnabledRef.current = simDsEnabled;
  const pressedKeysRef = useRef<Set<string>>(new Set());
  const virtualButtonsRef = useRef(0);
  const inFlightRef = useRef(false);
  const mountedRef = useRef(true);

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
    };
  }, []);

  const sampleInput = useCallback((state: ControlState) => {
    const pad = readActiveBrowserGamepad();
    const virtualMask = virtualButtonsRef.current;
    const keys = pressedKeysRef.current;
    const kbdSample = computeKeyboardJoystick(keys, state.axisProfile, virtualMask);

    if (pad) {
      const gp = mapBrowserGamepad(pad, state.axisProfile, virtualMask);
      const useKbdAxes = state.keyboardEnabled && keys.size > 0;
      return {
        gamepadName: pad.id || 'USB / Bluetooth Gamepad',
        overrideJoysticks: true,
        axes: useKbdAxes ? kbdSample.axes : gp.axes,
        buttons: (gp.buttons | (state.keyboardEnabled ? kbdSample.buttons : 0)) >>> 0,
        povs: gp.povs
      };
    }
    const override = state.keyboardEnabled || virtualMask !== 0;
    return {
      gamepadName: null,
      overrideJoysticks: override,
      axes: state.keyboardEnabled ? kbdSample.axes : [0, 0, 0, 0, 0, 0],
      buttons: override ? kbdSample.buttons : 0,
      povs: [-1]
    };
  }, []);

  const sendPayload = useCallback(async (
      nextState: ControlState,
      extra?: {clearEstop?: boolean; release?: boolean; force?: boolean}) => {
    if (!bridgeHttpUrl || !simDsEnabledRef.current) return;
    if (inFlightRef.current && !extra?.force) return;
    const input = sampleInput(nextState);
    setGamepadName(input.gamepadName);
    setDisplayAxes(input.axes);
    setButtonsMask(input.buttons);

    const payload = buildSimDsPayload({
      mode: nextState.mode,
      enabled: nextState.enabled,
      estop: nextState.estop,
      clearEstop: extra?.clearEstop,
      release: extra?.release,
      alliance: nextState.alliance,
      station: nextState.station,
      overrideJoysticks: input.overrideJoysticks,
      joysticks: input.overrideJoysticks ?
          [{
            port: 0,
            connected: true,
            axes: input.axes,
            buttons: input.buttons,
            povs: input.povs
          }] :
          []
    });

    inFlightRef.current = true;
    try {
      const result = await postSimDsPayload(bridgeHttpUrl, payload);
      if (!mountedRef.current) return;
      if (result.ok) {
        setOffline(false);
        setPortReady(true);
        setLastSequence(result.sequence);
        setError('');
      } else if (result.portNotReady) {
        setOffline(false);
        setPortReady(false);
        setError('');
      } else {
        setOffline(result.status === 0);
        setError(result.error);
      }
    } finally {
      inFlightRef.current = false;
    }
  }, [bridgeHttpUrl, sampleInput]);

  // Poll capabilities & /api/sim/ds status while connected to a live bridge.
  useEffect(() => {
    if (!bridgeHttpUrl) {
      setLoading(false);
      setOffline(false);
      setSimulation(false);
      setSimDsEnabled(false);
      setPortReady(false);
      setLastSequence(0);
      setError('');
      pressedKeysRef.current.clear();
      virtualButtonsRef.current = 0;
      setVirtualButtonsMask(0);
      setControl(prev => ({
        ...prev,
        controlling: false,
        enabled: false,
        keyboardEnabled: false
      }));
      return;
    }

    let cancelled = false;
    setLoading(true);
    const pollStatus = async (initial: boolean) => {
      try {
        const dsResp = await fetch(`${bridgeHttpUrl}/api/sim/ds`, {cache: 'no-store'});
        if (cancelled) return;
        if (dsResp.ok) {
          const status = parseSimDsStatus(await dsResp.json());
          if (cancelled) return;
          setOffline(false);
          if (status) {
            setSimulation(status.simulation);
            setSimDsEnabled(status.sim_ds_enabled);
            setPortReady(status.port_ready);
            setLastSequence(status.last_sequence);
          }
          if (initial) setError('');
          return;
        }
        // Fallback for bridges without /api/sim/ds: inspect /api/capabilities.
        const capResp = await fetch(`${bridgeHttpUrl}/api/capabilities`, {cache: 'no-store'});
        if (cancelled) return;
        if (!capResp.ok) {
          setOffline(capResp.status >= 500);
          setSimDsEnabled(false);
          setError(`Sim DS status unavailable (HTTP ${dsResp.status})`);
          return;
        }
        const caps = parseSimCapabilities(await capResp.json());
        if (cancelled) return;
        setOffline(false);
        if (caps) {
          setSimulation(caps.simulation);
          setSimDsEnabled(caps.sim_ds_enabled);
        }
        if (initial) setError('');
      } catch {
        if (cancelled) return;
        setOffline(true);
        setError('Bridge HTTP API unreachable');
      } finally {
        if (!cancelled && initial) setLoading(false);
      }
    };

    void pollStatus(true);
    const id = setInterval(() => {
      if (typeof document !== 'undefined' && document.visibilityState === 'hidden') return;
      void pollStatus(false);
    }, SIM_DS_STATUS_POLL_MS);
    return () => {
      cancelled = true;
      clearInterval(id);
    };
  }, [bridgeHttpUrl]);

  // 20 Hz heartbeat while controlling, plus live gamepad/axis UI preview.
  useEffect(() => {
    if (!simDsEnabled || !bridgeHttpUrl) return;
    const id = setInterval(() => {
      const state = controlRef.current;
      if (state.controlling) {
        void sendPayload(state);
      } else {
        const input = sampleInput(state);
        setGamepadName(input.gamepadName);
        setDisplayAxes(input.axes);
        setButtonsMask(input.buttons);
      }
    }, SIM_DS_HEARTBEAT_MS);
    return () => clearInterval(id);
  }, [simDsEnabled, bridgeHttpUrl, sendPayload, sampleInput]);

  // Keyboard drive + Space emergency stop + window blur fail-closed zeroing.
  useEffect(() => {
    if (!simDsEnabled || typeof window === 'undefined') return;

    const onKeyDown = (e: KeyboardEvent) => {
      if (isTextInputTarget(e.target)) return;
      const state = controlRef.current;

      if (e.code === 'Space' && state.controlling &&
          (state.enabled || state.keyboardEnabled)) {
        e.preventDefault();
        pressedKeysRef.current.clear();
        const next: ControlState = {
          ...state,
          controlling: true,
          enabled: false,
          estop: true
        };
        controlRef.current = next;
        setControl(next);
        void sendPayload(next, {force: true});
        return;
      }

      if (!state.keyboardEnabled) return;
      if (DRIVE_KEY_CODES.has(e.code)) {
        e.preventDefault();
        if (!pressedKeysRef.current.has(e.code)) {
          pressedKeysRef.current.add(e.code);
          const input = sampleInput(state);
          setDisplayAxes(input.axes);
          setButtonsMask(input.buttons);
        }
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      if (pressedKeysRef.current.delete(e.code)) {
        const input = sampleInput(controlRef.current);
        setDisplayAxes(input.axes);
        setButtonsMask(input.buttons);
      }
    };

    const onBlur = () => {
      const hadInput = pressedKeysRef.current.size > 0 || virtualButtonsRef.current !== 0;
      pressedKeysRef.current.clear();
      virtualButtonsRef.current = 0;
      setVirtualButtonsMask(0);
      const state = controlRef.current;
      const input = sampleInput(state);
      setDisplayAxes(input.axes);
      setButtonsMask(input.buttons);
      if (hadInput && state.controlling) {
        void sendPayload(state, {force: true});
      }
    };

    const onGamepadChange = () => {
      const input = sampleInput(controlRef.current);
      setGamepadName(input.gamepadName);
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    window.addEventListener('gamepadconnected', onGamepadChange);
    window.addEventListener('gamepaddisconnected', onGamepadChange);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
      window.removeEventListener('gamepadconnected', onGamepadChange);
      window.removeEventListener('gamepaddisconnected', onGamepadChange);
    };
  }, [simDsEnabled, sendPayload, sampleInput]);

  const updateAndSend = (
      updater: (prev: ControlState) => ControlState,
      extra?: {clearEstop?: boolean; release?: boolean}) => {
    const next = updater(controlRef.current);
    controlRef.current = next;
    setControl(next);
    void sendPayload(next, {...extra, force: true});
  };

  const handleSelectMode = (mode: SimDsMode) => {
    updateAndSend(prev => ({
      ...prev,
      controlling: true,
      mode,
      enabled: mode === 'disabled' ? false : prev.enabled && !prev.estop
    }));
  };

  const handleToggleEnable = () => {
    updateAndSend(prev => {
      if (prev.mode === 'disabled' || prev.estop) {
        return {...prev, controlling: true, enabled: false};
      }
      return {...prev, controlling: true, enabled: !prev.enabled};
    });
  };

  const handleEStop = () => {
    pressedKeysRef.current.clear();
    updateAndSend(prev => ({
      ...prev,
      controlling: true,
      enabled: false,
      estop: true
    }));
  };

  const handleClearEStop = () => {
    updateAndSend(
        prev => ({...prev, controlling: true, enabled: false, estop: false}),
        {clearEstop: true});
  };

  const handleRelease = () => {
    pressedKeysRef.current.clear();
    virtualButtonsRef.current = 0;
    setVirtualButtonsMask(0);
    updateAndSend(
        prev => ({
          ...prev,
          controlling: false,
          enabled: false,
          keyboardEnabled: false
        }),
        {release: true});
  };

  const handleSelectAlliance = (alliance: SimDsAlliance) => {
    updateAndSend(prev => ({...prev, controlling: true, alliance}));
  };

  const handleSelectStation = (station: SimDsStation) => {
    updateAndSend(prev => ({...prev, controlling: true, station}));
  };

  const handleToggleKeyboard = () => {
    pressedKeysRef.current.clear();
    updateAndSend(prev => ({
      ...prev,
      controlling: true,
      keyboardEnabled: !prev.keyboardEnabled
    }));
  };

  const handleSelectAxisProfile = (axisProfile: GamepadAxisProfile) => {
    setControl(prev => {
      const next = {...prev, axisProfile};
      controlRef.current = next;
      return next;
    });
  };

  const handleVirtualButtonChange = (index: number, pressed: boolean) => {
    const bit = 1 << index;
    const prevMask = virtualButtonsRef.current;
    const nextMask = pressed ? ((prevMask | bit) >>> 0) : ((prevMask & ~bit) >>> 0);
    if (nextMask === prevMask) return;
    virtualButtonsRef.current = nextMask;
    setVirtualButtonsMask(nextMask);
    const nextState: ControlState = {...controlRef.current, controlling: true};
    controlRef.current = nextState;
    setControl(nextState);
    void sendPayload(nextState, {force: true});
  };

  const overrideJoysticks =
      control.keyboardEnabled || gamepadName !== null || virtualButtonsMask !== 0;

  return (
    <SimDsPanelView
        bridgeHttpUrl={bridgeHttpUrl}
        loading={loading}
        offline={offline}
        simulation={simulation}
        simDsEnabled={simDsEnabled}
        portReady={portReady}
        controlling={control.controlling}
        mode={control.mode}
        enabled={control.enabled}
        estop={control.estop}
        alliance={control.alliance}
        station={control.station}
        keyboardEnabled={control.keyboardEnabled}
        gamepadName={gamepadName}
        axisProfile={control.axisProfile}
        overrideJoysticks={overrideJoysticks}
        axes={displayAxes}
        buttonsMask={buttonsMask}
        virtualButtonsMask={virtualButtonsMask}
        lastSequence={lastSequence}
        error={error}
        actual={{
          mode: robotStatus.ds.mode,
          enabled: robotStatus.ds.enabled,
          alliance: robotStatus.ds.alliance
        }}
        onSelectMode={handleSelectMode}
        onToggleEnable={handleToggleEnable}
        onEStop={handleEStop}
        onClearEStop={handleClearEStop}
        onRelease={handleRelease}
        onSelectAlliance={handleSelectAlliance}
        onSelectStation={handleSelectStation}
        onToggleKeyboard={handleToggleKeyboard}
        onSelectAxisProfile={handleSelectAxisProfile}
        onVirtualButtonChange={handleVirtualButtonChange}/>
  );
}

export const simDsPanel: PanelDefinition<SimDsConfig> = {
  id: 'sim_ds',
  title: 'Sim DS',
  category: 'Robot',
  description:
      'Simulation-only Virtual Driver Station with keyboard and browser gamepad input.',
  defaultConfig,
  parseConfig,
  component: SimDsPanel,
  recorded: false,
  liveOnlyReason:
      'Live-only: simulation Virtual Driver Station requires a live --sim bridge connection.'
};
