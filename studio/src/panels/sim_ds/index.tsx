// Simulation-only Virtual Driver Station (`Sim DS`) panel (REQ-DEV-05,
// REQ-SAFE-35): polls bridge capabilities & status, streams POST /api/sim/ds
// at ~60 Hz while controlling with a single-in-flight guard, supports smooth
// keyboard drive (WASD/Arrows + Q/E + Shift precision + 1..8 + instant Space
// E-stop & blur fail-closed zeroing) and HTML5 Gamepad API
// (`navigator.getGamepads()`).

import {useCallback, useEffect, useRef, useState} from 'react';

import {isRecord, parseWriteErrorPayload} from '../../data/disabled_writes';
import {useBridgeHttpUrl, useRobotStatus} from '../../data/hooks';
import {fetchJsonResult} from '../../data/http';
import {
  type BrowserGamepadLike,
  buildSimDsPayload,
  createKeyboardDriveState,
  type GamepadAxisProfile,
  isKeyboardDriveActive,
  isTextInputTarget,
  type KeyboardDriveState,
  mapBrowserGamepad,
  nextVirtualPov,
  parseSimCapabilities,
  parseSimDsStatus,
  registerSimDisableHandler,
  SIM_DS_HEARTBEAT_MS,
  SIM_DS_POV_NEUTRAL,
  SIM_DS_STATUS_POLL_MS,
  type SimDsAlliance,
  type SimDsFetchFn,
  type SimDsMode,
  type SimDsRequestPayload,
  type SimDsStation,
  stepKeyboardDrive,
  virtualControllerConnected,
  zeroKeyboardDriveState,
} from '../../data/sim_ds';
import type {PanelDefinition} from '../types';
import {SimDsPanelView, type SimDsViewProps} from './view';
import './sim_ds.css';

export {SimDsPanelView};
export type {SimDsViewProps};

export type SimDsConfig = Record<string, never>;
const defaultConfig: SimDsConfig = {};
const parseConfig = (_raw: unknown): SimDsConfig => ({});

const DRIVE_MOTION_KEY_CODES = new Set([
  'KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE',
  'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight',
]);

const DRIVE_KEY_CODES = new Set([
  ...DRIVE_MOTION_KEY_CODES,
  'Digit1', 'Digit2', 'Digit3', 'Digit4', 'Digit5', 'Digit6', 'Digit7', 'Digit8',
]);

const SHIFT_KEY_CODES = new Set(['ShiftLeft', 'ShiftRight']);

function hasDriveMotionKey(pressed: ReadonlySet<string>): boolean {
  for (const code of DRIVE_MOTION_KEY_CODES) {
    if (pressed.has(code)) return true;
  }
  return false;
}

function axesEqual(a: readonly number[], b: readonly number[]): boolean {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[i]) return false;
  }
  return true;
}

export type SimDsDispatchResult =
    {ok: true; sequence: number; port: number}|
    {ok: false; status: number; error: string; portNotReady?: boolean};

export interface SimDsFlushQueue<T> {
  send: (arg: T, opts?: {force?: boolean}) => Promise<void>;
  isInFlight: () => boolean;
  isDirty: () => boolean;
  reset: () => void;
}

// Single-in-flight async dispatcher with dirty-edge coalescing:
// - Idle calls dispatch immediately (zero wait for the 60 Hz heartbeat).
// - Busy non-forced calls mark dirty rather than dropping the key/state edge,
//   then flush one latest-state dispatch as soon as in-flight work settles.
// - Forced calls (Space E-stop, blur, mode/enable clicks) dispatch immediately.
export function createSimDsFlushQueue<T>(
    dispatch: (arg: T) => Promise<void>,
    latestArg: () => T|null): SimDsFlushQueue<T> {
  let inFlightCount = 0;
  let dirty = false;

  const send = async (arg: T, opts?: {force?: boolean}): Promise<void> => {
    if (inFlightCount > 0 && !opts?.force) {
      dirty = true;
      return;
    }
    dirty = false;
    inFlightCount++;
    try {
      await dispatch(arg);
    } finally {
      inFlightCount--;
      if (inFlightCount === 0 && dirty) {
        dirty = false;
        const next = latestArg();
        if (next !== null) {
          void send(next);
        }
      }
    }
  };

  return {
    send,
    isInFlight: () => inFlightCount > 0,
    isDirty: () => dirty,
    reset: () => {
      dirty = false;
    }
  };
}

export async function postSimDsPayload(
    bridgeHttpUrl: string,
    payload: SimDsRequestPayload,
    fetchFn: SimDsFetchFn = globalThis.fetch): Promise<SimDsDispatchResult> {
  const res = await fetchJsonResult(`${bridgeHttpUrl}/api/sim/ds`, {
    jsonBody: payload,
    fetchFn
  });
  if (res.ok && isRecord(res.body) && res.body.ok === true &&
      typeof res.body.sequence === 'number' && typeof res.body.port === 'number') {
    return {ok: true, sequence: res.body.sequence, port: res.body.port};
  }
  if (!res.ok && res.networkError) {
    return {ok: false, status: 0, error: 'Bridge HTTP API unreachable'};
  }
  const {error: errText} = parseWriteErrorPayload(res.body);
  return {
    ok: false,
    status: res.status,
    error: errText || `HTTP ${res.status}`,
    portNotReady: res.status === 503
  };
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

export interface ControlState {
  controlling: boolean;
  mode: SimDsMode;
  enabled: boolean;
  estop: boolean;
  alliance: SimDsAlliance;
  station: SimDsStation;
  keyboardEnabled: boolean;
  axisProfile: GamepadAxisProfile;
}

// Preserves the selected mode (`teleop`/`autonomous`/`test`) so the Enable
// button stays clickable after Reset Sim disables the robot.
export function applySimDsDisableControlState(prev: ControlState): ControlState {
  return {
    ...prev,
    controlling: true,
    enabled: false,
    keyboardEnabled: false
  };
}

export interface SimDsKeyHandlers {
  onKeyDown: (e: KeyboardEvent) => void;
  onKeyUp: (e: KeyboardEvent) => void;
  onBlur: () => void;
  onGamepadChange: () => void;
}

export interface SimDsWindowTarget {
  addEventListener: (
      type: string,
      listener: EventListenerOrEventListenerObject,
      options?: boolean|AddEventListenerOptions) => void;
  removeEventListener: (
      type: string,
      listener: EventListenerOrEventListenerObject,
      options?: boolean|EventListenerOptions) => void;
}

// Registers SimDsPanel window listeners with capture-phase keydown so Space
// E-stop and active keyboard-drive keys (including ArrowLeft/ArrowRight)
// preempt Shell transport shortcuts regardless of mount order (REQ-DEV-05,
// REQ-SAFE-35).
export function registerSimDsWindowListeners(
    target: SimDsWindowTarget, handlers: SimDsKeyHandlers): () => void {
  const onKeyDown = handlers.onKeyDown as EventListener;
  const onKeyUp = handlers.onKeyUp as EventListener;
  const onBlur = handlers.onBlur as EventListener;
  const onGamepadChange = handlers.onGamepadChange as EventListener;
  target.addEventListener('keydown', onKeyDown, {capture: true});
  target.addEventListener('keyup', onKeyUp);
  target.addEventListener('blur', onBlur);
  target.addEventListener('gamepadconnected', onGamepadChange);
  target.addEventListener('gamepaddisconnected', onGamepadChange);
  return () => {
    target.removeEventListener('keydown', onKeyDown, {capture: true});
    target.removeEventListener('keyup', onKeyUp);
    target.removeEventListener('blur', onBlur);
    target.removeEventListener('gamepadconnected', onGamepadChange);
    target.removeEventListener('gamepaddisconnected', onGamepadChange);
  };
}

export interface SimDsKeyDownParams {
  getState: () => ControlState;
  setState: (next: ControlState) => void;
  resetKeyboardInput: () => void;
  releasePads?: () => void;
  pressedKeys: Set<string>;
  sendPayload: (
      nextState: ControlState,
      extra?: {clearEstop?: boolean; release?: boolean; force?: boolean; zero?: boolean}) => Promise<void>;
  sampleInput: (state: ControlState) => {axes: number[]; buttons: number};
  onDisplayChange: (axes: number[], buttons: number) => void;
}

export function createSimDsKeyDownHandler({
  getState,
  setState,
  resetKeyboardInput,
  releasePads,
  pressedKeys,
  sendPayload,
  sampleInput,
  onDisplayChange,
}: SimDsKeyDownParams): (e: KeyboardEvent) => void {
  return (e: KeyboardEvent) => {
    if (isTextInputTarget(e.target)) return;
    const state = getState();

    if (e.code === 'Space' && state.controlling &&
        (state.enabled || state.keyboardEnabled)) {
      e.preventDefault();
      e.stopPropagation();
      resetKeyboardInput();
      releasePads?.();
      const next: ControlState = {
        ...state,
        controlling: true,
        enabled: false,
        estop: true
      };
      setState(next);
      void sendPayload(next, {force: true, zero: true});
      return;
    }

    if (!state.keyboardEnabled) return;
    if (SHIFT_KEY_CODES.has(e.code)) {
      if (!pressedKeys.has(e.code)) {
        pressedKeys.add(e.code);
        if (state.controlling) {
          void sendPayload(state);
        }
      }
      return;
    }
    if (DRIVE_KEY_CODES.has(e.code)) {
      e.preventDefault();
      e.stopPropagation();
      if (!pressedKeys.has(e.code)) {
        pressedKeys.add(e.code);
        if (state.controlling) {
          void sendPayload(state);
        } else {
          const input = sampleInput(state);
          onDisplayChange(input.axes, input.buttons);
        }
      }
    }
  };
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
  // The bridge's E-stop, so a reloaded page or another device can clear it.
  const [estopLatched, setEstopLatched] = useState(false);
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
  const [virtualPov, setVirtualPov] = useState<number>(SIM_DS_POV_NEUTRAL);

  const controlRef = useRef(control);
  controlRef.current = control;
  const simDsEnabledRef = useRef(simDsEnabled);
  simDsEnabledRef.current = simDsEnabled;
  const pressedKeysRef = useRef<Set<string>>(new Set());
  const kbdDriveRef = useRef<KeyboardDriveState>(createKeyboardDriveState());
  const lastSampleMsRef = useRef<number|null>(null);
  const virtualButtonsRef = useRef(0);
  const virtualPovRef = useRef<number>(SIM_DS_POV_NEUTRAL);
  const mountedRef = useRef(true);

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
    };
  }, []);

  const resetKeyboardInput = useCallback(() => {
    pressedKeysRef.current.clear();
    zeroKeyboardDriveState(kbdDriveRef.current);
    lastSampleMsRef.current = null;
  }, []);

  const releasePads = useCallback(() => {
    virtualButtonsRef.current = 0;
    virtualPovRef.current = SIM_DS_POV_NEUTRAL;
    setVirtualButtonsMask(0);
    setVirtualPov(SIM_DS_POV_NEUTRAL);
  }, []);

  const sampleInput = useCallback((state: ControlState, opts?: {zero?: boolean}) => {
    const pad = readActiveBrowserGamepad();
    const virtualMask = virtualButtonsRef.current;
    const padPov = virtualPovRef.current;
    const keys = pressedKeysRef.current;
    const nowMs = typeof performance !== 'undefined' ? performance.now() : Date.now();
    let dtSec = 0;
    if (opts?.zero || !state.keyboardEnabled) {
      zeroKeyboardDriveState(kbdDriveRef.current);
      lastSampleMsRef.current = null;
    } else {
      dtSec = lastSampleMsRef.current === null ?
          SIM_DS_HEARTBEAT_MS / 1000 :
          Math.max(0, (nowMs - lastSampleMsRef.current) / 1000);
      lastSampleMsRef.current = nowMs;
    }
    const kbdSample = stepKeyboardDrive(
        kbdDriveRef.current, keys, dtSec, state.axisProfile, virtualMask);

    if (pad) {
      const gp = mapBrowserGamepad(pad, state.axisProfile, virtualMask);
      const useKbdAxes = state.keyboardEnabled &&
          (hasDriveMotionKey(keys) || isKeyboardDriveActive(kbdDriveRef.current));
      return {
        gamepadName: pad.id || 'USB / Bluetooth Gamepad',
        overrideJoysticks: true,
        axes: useKbdAxes ? kbdSample.axes : gp.axes,
        buttons: (gp.buttons | (state.keyboardEnabled ? kbdSample.buttons : 0)) >>> 0,
        povs: padPov === SIM_DS_POV_NEUTRAL ? gp.povs : [padPov]
      };
    }
    return {
      gamepadName: null,
      overrideJoysticks: virtualControllerConnected({...state, gamepadConnected: false}),
      axes: state.keyboardEnabled ? kbdSample.axes : [0, 0, 0, 0, 0, 0],
      buttons: kbdSample.buttons,
      povs: [padPov]
    };
  }, []);

  type DispatchRequest = {
    nextState: ControlState;
    extra?: {clearEstop?: boolean; release?: boolean; force?: boolean; zero?: boolean};
    onResult?: (result: SimDsDispatchResult) => void;
  };

  const executePayload = useCallback(async ({nextState, extra, onResult}: DispatchRequest) => {
    if (!bridgeHttpUrl || !simDsEnabledRef.current) return;
    const input = sampleInput(nextState, {zero: extra?.zero});
    setGamepadName(prev => prev === input.gamepadName ? prev : input.gamepadName);
    setDisplayAxes(prev => axesEqual(prev, input.axes) ? prev : input.axes);
    setButtonsMask(prev => prev === input.buttons ? prev : input.buttons);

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

    const result = await postSimDsPayload(bridgeHttpUrl, payload);
    onResult?.(result);
    if (!mountedRef.current) return;
    if (result.ok) {
      setOffline(false);
      setPortReady(true);
      setLastSequence(result.sequence);
      if (payload.estop) setEstopLatched(true);
      else if (payload.clear_estop) setEstopLatched(false);
      setError('');
    } else if (result.portNotReady) {
      setOffline(false);
      setPortReady(false);
      setError('');
    } else {
      setOffline(result.status === 0);
      setError(result.error);
    }
  }, [bridgeHttpUrl, sampleInput]);

  const executePayloadRef = useRef(executePayload);
  executePayloadRef.current = executePayload;
  const flushQueueRef = useRef<SimDsFlushQueue<DispatchRequest>|null>(null);
  if (flushQueueRef.current === null) {
    flushQueueRef.current = createSimDsFlushQueue<DispatchRequest>(
        req => executePayloadRef.current(req),
        () => {
          if (!mountedRef.current || !simDsEnabledRef.current ||
              !controlRef.current.controlling) {
            return null;
          }
          return {nextState: controlRef.current};
        });
  }

  const sendPayload = useCallback(async (
      nextState: ControlState,
      extra?: {clearEstop?: boolean; release?: boolean; force?: boolean; zero?: boolean}) => {
    if (!bridgeHttpUrl || !simDsEnabledRef.current) return;
    await flushQueueRef.current?.send({nextState, extra}, {force: extra?.force});
  }, [bridgeHttpUrl]);

  // Poll capabilities & /api/sim/ds status while connected to a live bridge.
  useEffect(() => {
    if (!bridgeHttpUrl) {
      setLoading(false);
      setOffline(false);
      setSimulation(false);
      setSimDsEnabled(false);
      setPortReady(false);
      setLastSequence(0);
      setEstopLatched(false);
      setError('');
      resetKeyboardInput();
      flushQueueRef.current?.reset();
      releasePads();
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
        const dsRes = await fetchJsonResult(`${bridgeHttpUrl}/api/sim/ds`, {cache: 'no-store'});
        if (cancelled) return;
        if (dsRes.ok) {
          const status = parseSimDsStatus(dsRes.body);
          setOffline(false);
          if (status) {
            setSimulation(status.simulation);
            setSimDsEnabled(status.sim_ds_enabled);
            setPortReady(status.port_ready);
            setLastSequence(status.last_sequence);
            setEstopLatched(status.estop_latched);
          }
          if (initial) setError('');
          return;
        }
        if (dsRes.networkError) {
          setOffline(true);
          setError('Bridge HTTP API unreachable');
          return;
        }
        // Fallback for bridges without /api/sim/ds: inspect /api/capabilities.
        const capRes = await fetchJsonResult(
            `${bridgeHttpUrl}/api/capabilities`, {cache: 'no-store'});
        if (cancelled) return;
        if (!capRes.ok) {
          setOffline(capRes.networkError || capRes.status >= 500);
          setSimDsEnabled(false);
          setError(capRes.networkError ? 'Bridge HTTP API unreachable' :
              `Sim DS status unavailable (HTTP ${dsRes.status})`);
          return;
        }
        const caps = parseSimCapabilities(capRes.body);
        setOffline(false);
        if (caps) {
          setSimulation(caps.simulation);
          setSimDsEnabled(caps.sim_ds_enabled);
        }
        if (initial) setError('');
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

  // ~60 Hz heartbeat while controlling, plus live gamepad/axis UI preview.
  useEffect(() => {
    if (!simDsEnabled || !bridgeHttpUrl) return;
    const id = setInterval(() => {
      const state = controlRef.current;
      if (state.controlling) {
        void sendPayload(state);
      } else {
        const input = sampleInput(state);
        setGamepadName(prev => prev === input.gamepadName ? prev : input.gamepadName);
        setDisplayAxes(prev => axesEqual(prev, input.axes) ? prev : input.axes);
        setButtonsMask(prev => prev === input.buttons ? prev : input.buttons);
      }
    }, SIM_DS_HEARTBEAT_MS);
    return () => clearInterval(id);
  }, [simDsEnabled, bridgeHttpUrl, sendPayload, sampleInput]);

  // Keyboard drive + instant Space emergency stop + instant window blur zeroing.
  useEffect(() => {
    if (!simDsEnabled || typeof window === 'undefined') return;

    const onKeyDown = createSimDsKeyDownHandler({
      getState: () => controlRef.current,
      setState: next => {
        controlRef.current = next;
        setControl(next);
      },
      resetKeyboardInput,
      releasePads,
      pressedKeys: pressedKeysRef.current,
      sendPayload,
      sampleInput,
      onDisplayChange: (axes, buttons) => {
        setDisplayAxes(prev => axesEqual(prev, axes) ? prev : axes);
        setButtonsMask(prev => prev === buttons ? prev : buttons);
      },
    });

    const onKeyUp = (e: KeyboardEvent) => {
      if (pressedKeysRef.current.delete(e.code)) {
        const state = controlRef.current;
        if (state.controlling) {
          void sendPayload(state);
        } else {
          const input = sampleInput(state);
          setDisplayAxes(prev => axesEqual(prev, input.axes) ? prev : input.axes);
          setButtonsMask(prev => prev === input.buttons ? prev : input.buttons);
        }
      }
    };

    const onBlur = () => {
      const hadInput = pressedKeysRef.current.size > 0 ||
          isKeyboardDriveActive(kbdDriveRef.current) ||
          virtualButtonsRef.current !== 0 ||
          virtualPovRef.current !== SIM_DS_POV_NEUTRAL;
      resetKeyboardInput();
      flushQueueRef.current?.reset();
      releasePads();
      const state = controlRef.current;
      const input = sampleInput(state, {zero: true});
      setDisplayAxes(prev => axesEqual(prev, input.axes) ? prev : input.axes);
      setButtonsMask(prev => prev === input.buttons ? prev : input.buttons);
      if (hadInput && state.controlling) {
        void sendPayload(state, {force: true, zero: true});
      }
    };

    const onGamepadChange = () => {
      const input = sampleInput(controlRef.current);
      setGamepadName(prev => prev === input.gamepadName ? prev : input.gamepadName);
    };

    return registerSimDsWindowListeners(window, {
      onKeyDown,
      onKeyUp,
      onBlur,
      onGamepadChange,
    });
  }, [simDsEnabled, sendPayload, sampleInput, resetKeyboardInput, releasePads]);

  const updateAndSend = (
      updater: (prev: ControlState) => ControlState,
      extra?: {clearEstop?: boolean; release?: boolean; zero?: boolean}) => {
    const next = updater(controlRef.current);
    controlRef.current = next;
    setControl(next);
    void sendPayload(next, {...extra, force: true});
  };

  // "Reset Sim" in the Auto panel stops the robot first while keeping the
  // selected mode so Enable remains clickable afterwards.
  useEffect(() => {
    if (!simDsEnabled || !bridgeHttpUrl) return;
    return registerSimDisableHandler(async () => {
      resetKeyboardInput();
      releasePads();
      const next = applySimDsDisableControlState(controlRef.current);
      controlRef.current = next;
      setControl(next);
      let dispatchResult: SimDsDispatchResult|null = null;
      await flushQueueRef.current?.send(
          {
            nextState: next,
            extra: {force: true, zero: true},
            onResult: res => {
              dispatchResult = res;
            }
          },
          {force: true});
      if (dispatchResult !== null && !(dispatchResult as SimDsDispatchResult).ok) {
        const failed = dispatchResult as Exclude<SimDsDispatchResult, {ok: true}>;
        return {
          ok: false,
          error: failed.error,
          networkError: failed.status === 0,
          status: failed.status
        };
      }
      return {ok: true};
    });
  }, [simDsEnabled, bridgeHttpUrl, resetKeyboardInput, releasePads]);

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
    resetKeyboardInput();
    releasePads();
    updateAndSend(
        prev => ({
          ...prev,
          controlling: true,
          enabled: false,
          estop: true
        }),
        {zero: true});
  };

  const handleClearEStop = () => {
    updateAndSend(
        prev => ({...prev, controlling: true, enabled: false, estop: false}),
        {clearEstop: true});
  };

  const handleRelease = () => {
    resetKeyboardInput();
    releasePads();
    updateAndSend(
        prev => ({
          ...prev,
          controlling: false,
          enabled: false,
          keyboardEnabled: false
        }),
        {release: true, zero: true});
  };

  const handleSelectAlliance = (alliance: SimDsAlliance) => {
    updateAndSend(prev => ({...prev, controlling: true, alliance}));
  };

  const handleSelectStation = (station: SimDsStation) => {
    updateAndSend(prev => ({...prev, controlling: true, station}));
  };

  const handleToggleKeyboard = () => {
    resetKeyboardInput();
    updateAndSend(
        prev => ({
          ...prev,
          controlling: true,
          keyboardEnabled: !prev.keyboardEnabled
        }),
        {zero: true});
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
    updateAndSend(prev => ({...prev, controlling: true}));
  };

  const handleVirtualPovChange = (directionDeg: number, pressed: boolean) => {
    const next = nextVirtualPov(virtualPovRef.current, directionDeg, pressed);
    if (next === virtualPovRef.current) return;
    virtualPovRef.current = next;
    setVirtualPov(next);
    updateAndSend(prev => ({...prev, controlling: true}));
  };

  const overrideJoysticks = virtualControllerConnected(
      {...control, gamepadConnected: gamepadName !== null});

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
        estop={control.estop || estopLatched}
        alliance={control.alliance}
        station={control.station}
        keyboardEnabled={control.keyboardEnabled}
        gamepadName={gamepadName}
        axisProfile={control.axisProfile}
        overrideJoysticks={overrideJoysticks}
        axes={displayAxes}
        buttonsMask={buttonsMask}
        virtualButtonsMask={virtualButtonsMask}
        virtualPov={virtualPov}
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
        onVirtualButtonChange={handleVirtualButtonChange}
        onVirtualPovChange={handleVirtualPovChange}/>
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
