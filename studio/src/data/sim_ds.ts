// Pure TypeScript types and input-mapping helpers for Studio's simulation-only
// Virtual Driver Station (`Sim DS` panel, POST/GET /api/sim/ds)
// (REQ-DEV-05, REQ-SAFE-35). Zero DOM or React imports.

import {
  DEFAULT_BRIDGE_FIELD_GLB_PATH,
  DEFAULT_BRIDGE_ROBOT_GLB_PATH,
  isRecord,
  parseGlbCapabilityPath,
  parseWriteErrorPayload
} from './disabled_writes';
import {fetchJsonResult} from './http';
import type {DriverStationMode} from './types';

export const SIM_DS_HEARTBEAT_MS = 16;
export const SIM_DS_STATUS_POLL_MS = 1000;
export const KEYBOARD_SLOW_SCALE = 0.4;
export const KEYBOARD_TURN_SCALE = 0.85;
export const KEYBOARD_ACCEL_RATE = 14.0;
export const KEYBOARD_DECEL_RATE = 22.0;
export const KEYBOARD_TURN_ACCEL_RATE = 14.0;
export const KEYBOARD_TURN_DECEL_RATE = 22.0;
const KEYBOARD_MAX_DT_S = 0.1;
export const SIM_DS_DISPLAY_AXIS_COUNT = 6;
export const SIM_DS_DISPLAY_BUTTON_COUNT = 8;
export const SIM_DS_HOLD_BUTTON_COUNT = 8;
// The eight directions of a controller's D-pad, clockwise from up, and the
// value a POV reports when nothing is pressed.
export const SIM_DS_POV_DIRECTIONS_DEG = [0, 45, 90, 135, 180, 225, 270, 315] as const;
export const SIM_DS_POV_NEUTRAL = -1;
export const SIM_DS_MAX_AXES = 12;
export const SIM_DS_MAX_POVS = 4;

export type SimDsMode = 'disabled'|'teleop'|'autonomous'|'test';
export type SimDsAlliance = 'blue'|'red';
export type SimDsStation = 1|2|3;
export type GamepadAxisProfile = 'sim_axis2'|'xbox_axis4';

export interface SimDsJoystickSample {
  axes: number[];
  buttons: number;
  povs: number[];
}

export interface SimDsJoystickState extends SimDsJoystickSample {
  port: number;
  connected: boolean;
}

export interface SimDsRequestPayload {
  mode: SimDsMode;
  enabled: boolean;
  estop: boolean;
  clear_estop: boolean;
  release: boolean;
  alliance: SimDsAlliance;
  station: SimDsStation;
  override_joysticks: boolean;
  joysticks: SimDsJoystickState[];
}

export interface SimDsStatusResponse {
  simulation: boolean;
  sim_ds_enabled: boolean;
  port_ready: boolean;
  last_sequence: number;
  last_sent_age_ms: number|null;
  // The bridge holds an E-stop, whichever page pressed it.
  estop_latched: boolean;
}

export interface SimCapabilitiesSummary {
  simulation: boolean;
  sim_ds_enabled: boolean;
  field_glb: string|null;
  robot_glb?: boolean;
}

export interface BrowserGamepadButtonLike {
  readonly pressed: boolean;
  readonly value?: number;
}

export interface BrowserGamepadLike {
  readonly id: string;
  readonly connected: boolean;
  readonly axes: readonly number[];
  readonly buttons: readonly BrowserGamepadButtonLike[];
}

export interface BuildSimDsPayloadInput {
  mode: SimDsMode;
  enabled: boolean;
  estop?: boolean;
  clearEstop?: boolean;
  release?: boolean;
  alliance?: SimDsAlliance;
  station?: SimDsStation;
  overrideJoysticks?: boolean;
  joysticks?: readonly SimDsJoystickState[];
}

function clampAxis(value: number|undefined): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) return 0;
  const clamped = Math.max(-1, Math.min(1, value));
  return Object.is(clamped, -0) ? 0 : clamped;
}

function clampTrigger(button: BrowserGamepadButtonLike|undefined): number {
  if (!button) return 0;
  if (typeof button.value === 'number' && Number.isFinite(button.value)) {
    const clamped = Math.max(0, Math.min(1, button.value));
    return Object.is(clamped, -0) ? 0 : clamped;
  }
  return button.pressed ? 1 : 0;
}

// The held D-pad pad after one is pressed or released. Releasing a pad must not
// cancel another pressed since.
export function nextVirtualPov(
    currentDeg: number, padDeg: number, pressed: boolean): number {
  if (pressed) return padDeg;
  return currentDeg === padDeg ? SIM_DS_POV_NEUTRAL : currentDeg;
}

// Whether Studio's virtual controller is plugged in. It stays plugged in, at
// rest, the whole time Studio runs the Driver Station: robot code ignores a
// controller until it has seen it at rest, so one that appeared only while a
// pad was held would arrive with a button down and never be obeyed.
export function virtualControllerConnected(input: {
  controlling: boolean;
  keyboardEnabled: boolean;
  gamepadConnected: boolean;
}): boolean {
  return input.controlling || input.keyboardEnabled || input.gamepadConnected;
}

function sanitizePov(value: number): number {
  if (!Number.isInteger(value)) return -1;
  if (value === -1 || (value >= 0 && value <= 359)) return value;
  return -1;
}

function hasAnyKey(pressed: ReadonlySet<string>, candidates: readonly string[]): boolean {
  for (const key of candidates) {
    if (pressed.has(key)) return true;
  }
  return false;
}

// Converts held keyboard keys into a 6-axis virtual joystick snapshot.
// Supports both `KeyboardEvent.code` (`KeyW`, `Digit1`, `ArrowUp`) and
// `KeyboardEvent.key` (`w`, `W`, `1`, `ArrowUp`).
//
// `sim_axis2`: axis 0 = Strafe (A/D), axis 1 = Forward (W/S, W = -1), axis 2 = Turn (Q/E).
// `xbox_axis4`: axis 0 = LX (A/D), axis 1 = LY (W/S), axis 2 = LT, axis 3 = RT,
//               axis 4 = RX/Turn (Q/E), axis 5 = RY.
export function computeKeyboardJoystick(
    pressedKeys: ReadonlySet<string>,
    profile: GamepadAxisProfile = 'sim_axis2',
    extraButtonsMask = 0): SimDsJoystickSample {
  const forward =
      (hasAnyKey(pressedKeys, ['KeyS', 's', 'S', 'ArrowDown']) ? 1 : 0) -
      (hasAnyKey(pressedKeys, ['KeyW', 'w', 'W', 'ArrowUp']) ? 1 : 0);
  const strafe =
      (hasAnyKey(pressedKeys, ['KeyD', 'd', 'D', 'ArrowRight']) ? 1 : 0) -
      (hasAnyKey(pressedKeys, ['KeyA', 'a', 'A', 'ArrowLeft']) ? 1 : 0);
  const turn =
      (hasAnyKey(pressedKeys, ['KeyE', 'e', 'E']) ? 1 : 0) -
      (hasAnyKey(pressedKeys, ['KeyQ', 'q', 'Q']) ? 1 : 0);

  const axes = profile === 'xbox_axis4' ?
      [clampAxis(strafe), clampAxis(forward), 0, 0, clampAxis(turn), 0] :
      [clampAxis(strafe), clampAxis(forward), clampAxis(turn), 0, 0, 0];

  let buttons = (extraButtonsMask >>> 0);
  for (let i = 0; i < SIM_DS_DISPLAY_BUTTON_COUNT; i++) {
    const digit = String(i + 1);
    if (pressedKeys.has(digit) || pressedKeys.has(`Digit${digit}`)) {
      buttons = (buttons | (1 << i)) >>> 0;
    }
  }

  return {axes, buttons, povs: [-1]};
}

export interface KeyboardDriveState {
  strafe: number;
  forward: number;
  turn: number;
}

export function createKeyboardDriveState(): KeyboardDriveState {
  return {strafe: 0, forward: 0, turn: 0};
}

// Instant fail-closed zeroing for Spacebar E-stop, window blur, and release
// (never ramped).
export function zeroKeyboardDriveState(state: KeyboardDriveState): void {
  state.strafe = 0;
  state.forward = 0;
  state.turn = 0;
}

export function isKeyboardDriveActive(state: Readonly<KeyboardDriveState>): boolean {
  return state.strafe !== 0 || state.forward !== 0 || state.turn !== 0;
}

function approachAxis(
    current: number,
    target: number,
    accelRate: number,
    decelRate: number,
    dtSec: number): number {
  if (dtSec <= 0 || current === target) return clampAxis(current);
  const slowingOrReversing =
      target === 0 ||
      (current !== 0 && Math.sign(target) !== Math.sign(current)) ||
      Math.abs(target) < Math.abs(current);
  const step = (slowingOrReversing ? decelRate : accelRate) * dtSec;
  const diff = target - current;
  if (Math.abs(diff) <= step) return clampAxis(target);
  return clampAxis(current + Math.sign(diff) * step);
}

// Steps smooth analog keyboard velocity ramping in place: ramps linear and
// turn axes smoothly instead of bang-bang 0/±1, brakes crisply on release or
// direction reversal, applies a controlled turn rate on Q/E, and scales to
// `KEYBOARD_SLOW_SCALE` (~40%) while ShiftLeft/ShiftRight is held.
export function stepKeyboardDrive(
    state: KeyboardDriveState,
    pressedKeys: ReadonlySet<string>,
    dtSec: number,
    profile: GamepadAxisProfile = 'sim_axis2',
    extraButtonsMask = 0): SimDsJoystickSample {
  const raw = computeKeyboardJoystick(pressedKeys, 'sim_axis2', extraButtonsMask);
  const slow = hasAnyKey(pressedKeys, ['ShiftLeft', 'ShiftRight', 'Shift']);
  const scale = slow ? KEYBOARD_SLOW_SCALE : 1;
  const targetStrafe = raw.axes[0] * scale;
  const targetForward = raw.axes[1] * scale;
  const targetTurn = raw.axes[2] * KEYBOARD_TURN_SCALE * scale;

  const dt = Number.isFinite(dtSec) && dtSec > 0 ?
      Math.min(dtSec, KEYBOARD_MAX_DT_S) :
      0;
  state.strafe = approachAxis(
      state.strafe, targetStrafe, KEYBOARD_ACCEL_RATE, KEYBOARD_DECEL_RATE, dt);
  state.forward = approachAxis(
      state.forward, targetForward, KEYBOARD_ACCEL_RATE, KEYBOARD_DECEL_RATE, dt);
  state.turn = approachAxis(
      state.turn, targetTurn, KEYBOARD_TURN_ACCEL_RATE, KEYBOARD_TURN_DECEL_RATE, dt);

  const axes = profile === 'xbox_axis4' ?
      [state.strafe, state.forward, 0, 0, state.turn, 0] :
      [state.strafe, state.forward, state.turn, 0, 0, 0];
  return {axes, buttons: raw.buttons, povs: raw.povs};
}

// Maps standard HTML5 D-pad buttons 12 (Up), 13 (Down), 14 (Left), 15 (Right)
// to standard WPILib POV degrees (0..315 in 45° steps, or -1 when neutral).
export function mapDpadToPov(
    buttons: readonly BrowserGamepadButtonLike[]): number {
  const up = Boolean(buttons[12]?.pressed);
  const down = Boolean(buttons[13]?.pressed);
  const left = Boolean(buttons[14]?.pressed);
  const right = Boolean(buttons[15]?.pressed);
  const dy = (up ? 1 : 0) - (down ? 1 : 0);
  const dx = (right ? 1 : 0) - (left ? 1 : 0);
  if (dy === 1 && dx === 0) return 0;
  if (dy === 1 && dx === 1) return 45;
  if (dy === 0 && dx === 1) return 90;
  if (dy === -1 && dx === 1) return 135;
  if (dy === -1 && dx === 0) return 180;
  if (dy === -1 && dx === -1) return 225;
  if (dy === 0 && dx === -1) return 270;
  if (dy === 1 && dx === -1) return 315;
  return -1;
}

// Maps a browser HTML5 Gamepad snapshot into a normalized Sim DS joystick
// structure matching either the `sim_axis2` (LX, LY, RX, RY, LT, RT) or
// `xbox_axis4` (LX, LY, LT, RT, RX, RY) axis layout.
export function mapBrowserGamepad(
    gamepad: BrowserGamepadLike|null|undefined,
    profile: GamepadAxisProfile = 'sim_axis2',
    extraButtonsMask = 0): {connected: boolean}&SimDsJoystickSample {
  if (!gamepad || !gamepad.connected) {
    return {
      connected: false,
      axes: [0, 0, 0, 0, 0, 0],
      buttons: extraButtonsMask >>> 0,
      povs: [-1]
    };
  }

  const lx = clampAxis(gamepad.axes[0]);
  const ly = clampAxis(gamepad.axes[1]);
  const rx = clampAxis(gamepad.axes[2]);
  const ry = clampAxis(gamepad.axes[3]);
  const lt = clampTrigger(gamepad.buttons[6]);
  const rt = clampTrigger(gamepad.buttons[7]);

  const axes = profile === 'xbox_axis4' ?
      [lx, ly, lt, rt, rx, ry] :
      [lx, ly, rx, ry, lt, rt];

  let buttons = extraButtonsMask >>> 0;
  const limit = Math.min(gamepad.buttons.length, 32);
  for (let i = 0; i < limit; i++) {
    // D-pad buttons 12..15 are mapped to POV angle below instead of button bits.
    if (i >= 12 && i <= 15) continue;
    if (gamepad.buttons[i]?.pressed) {
      buttons = (buttons | (1 << i)) >>> 0;
    }
  }

  const pov = mapDpadToPov(gamepad.buttons);
  return {connected: true, axes, buttons, povs: [pov]};
}

// Builds a wire-safe `POST /api/sim/ds` JSON payload, forcing `enabled: false`
// whenever `mode === 'disabled'`, `estop`, or `release` is set.
export function buildSimDsPayload(input: BuildSimDsPayloadInput): SimDsRequestPayload {
  const estop = Boolean(input.estop);
  const release = Boolean(input.release);
  const enabled = Boolean(input.enabled) && input.mode !== 'disabled' && !estop && !release;
  const station: SimDsStation =
      input.station === 2 || input.station === 3 ? input.station : 1;
  const alliance: SimDsAlliance = input.alliance === 'red' ? 'red' : 'blue';
  const overrideJoysticks = Boolean(input.overrideJoysticks) && !release;

  const joysticks: SimDsJoystickState[] = (input.joysticks ?? [])
      .filter(j => Number.isInteger(j.port) && j.port >= 0 && j.port <= 5)
      .map(j => ({
        port: j.port,
        connected: Boolean(j.connected),
        axes: j.axes.slice(0, SIM_DS_MAX_AXES).map(clampAxis),
        buttons: (j.buttons >>> 0),
        povs: j.povs.slice(0, SIM_DS_MAX_POVS).map(sanitizePov)
      }));

  return {
    mode: input.mode,
    enabled,
    estop,
    clear_estop: Boolean(input.clearEstop),
    release,
    alliance,
    station,
    override_joysticks: overrideJoysticks,
    joysticks
  };
}

export function parseSimDsStatus(raw: unknown): SimDsStatusResponse|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.simulation !== 'boolean' ||
      typeof raw.sim_ds_enabled !== 'boolean' ||
      typeof raw.port_ready !== 'boolean' ||
      typeof raw.last_sequence !== 'number' ||
      !Number.isFinite(raw.last_sequence)) {
    return null;
  }
  const age = raw.last_sent_age_ms;
  if (age !== null && (typeof age !== 'number' || !Number.isFinite(age))) {
    return null;
  }
  return {
    simulation: raw.simulation,
    sim_ds_enabled: raw.sim_ds_enabled,
    port_ready: raw.port_ready,
    last_sequence: raw.last_sequence,
    last_sent_age_ms: age,
    estop_latched: raw.estop_latched === true
  };
}

export function parseSimCapabilities(raw: unknown): SimCapabilitiesSummary|null {
  if (!isRecord(raw)) return null;
  const simulation = typeof raw.simulation === 'boolean' ? raw.simulation : false;
  const simDsEnabled =
      typeof raw.sim_ds_enabled === 'boolean' ? raw.sim_ds_enabled : false;
  const fieldGlb =
      parseGlbCapabilityPath(raw, 'field_glb', DEFAULT_BRIDGE_FIELD_GLB_PATH);
  const summary: SimCapabilitiesSummary = {
    simulation,
    sim_ds_enabled: simDsEnabled,
    field_glb: fieldGlb
  };
  if ('robot_glb' in raw) {
    summary.robot_glb = parseGlbCapabilityPath(
                            raw, 'robot_glb', DEFAULT_BRIDGE_ROBOT_GLB_PATH) !==
        null;
  }
  return summary;
}

// Guard for global keyboard listeners: never intercept keys while typing in an
// input, textarea, select, or contentEditable element.
export function isTextInputTarget(target: unknown): boolean {
  if (!target || typeof target !== 'object') return false;
  const el = target as {tagName?: unknown; isContentEditable?: unknown};
  if (el.isContentEditable === true) return true;
  if (typeof el.tagName !== 'string') return false;
  const tag = el.tagName.toUpperCase();
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';
}

export function expectedActualMode(
    mode: SimDsMode, enabled: boolean, estop: boolean): DriverStationMode {
  if (estop) return 'estop';
  if (!enabled || mode === 'disabled') return 'disabled';
  return mode;
}

export interface RequestedVsActualSummary {
  requestedLabel: string;
  actualLabel: string;
  mismatch: boolean;
  tone: 'good'|'warn'|'bad'|'neutral';
}

export function describeRequestedVsActual(
    controlling: boolean,
    requested: {mode: SimDsMode; enabled: boolean; estop: boolean; alliance: SimDsAlliance; station: SimDsStation},
    actual: {mode: DriverStationMode|null; enabled: boolean|null; alliance: string|null}):
    RequestedVsActualSummary {
  const actualModeText = actual.mode === null ?
      'NO TELEMETRY' :
      actual.mode.toUpperCase();
  const actualAllianceText = actual.alliance ? ` · ${actual.alliance.toUpperCase()}` : '';
  const actualLabel = `${actualModeText}${actualAllianceText}`;

  if (!controlling) {
    return {
      requestedLabel: 'OBSERVING SCHEDULE',
      actualLabel,
      mismatch: false,
      tone: actual.mode === 'estop' ? 'bad' : 'neutral'
    };
  }

  const reqMode = expectedActualMode(requested.mode, requested.enabled, requested.estop);
  const requestedLabel =
      `${reqMode.toUpperCase()} · ${requested.alliance.toUpperCase()} ${requested.station}`;
  if (actual.mode === null) {
    return {requestedLabel, actualLabel, mismatch: true, tone: 'warn'};
  }
  const mismatch = actual.mode !== reqMode;
  const tone = actual.mode === 'estop' || requested.estop ?
      'bad' :
      mismatch ? 'warn' : 'good';
  return {requestedLabel, actualLabel, mismatch, tone};
}

// --- Disabling the simulated robot from another panel -----------------------

// The Sim DS panel resends its own mode at 60 Hz, so a disable sent past it
// would be overruled at once: while mounted, each panel disables itself.
export type SimDsFetchFn = (url: string, init?: RequestInit) => Promise<Response>;

export type SimDisableResult =
    {ok: true}|
    {ok: false; error: string; networkError?: boolean; status?: number};

export type SimDisableHandler = () => Promise<SimDisableResult|void>;

const simDisableHandlers = new Set<SimDisableHandler>();

export function registerSimDisableHandler(handler: SimDisableHandler): () => void {
  simDisableHandlers.add(handler);
  return () => {
    simDisableHandlers.delete(handler);
  };
}

// Disables the simulated robot, keeping `alliance`.
export async function requestSimDisable(
    bridgeHttpUrl: string,
    alliance: SimDsAlliance,
    fetchFn: SimDsFetchFn = globalThis.fetch): Promise<SimDisableResult> {
  if (simDisableHandlers.size > 0) {
    let firstFailure: SimDisableResult|null = null;
    for (const handler of [...simDisableHandlers]) {
      const res = await handler();
      if (res && !res.ok && firstFailure === null) {
        firstFailure = res;
      }
    }
    return firstFailure ?? {ok: true};
  }
  const res = await fetchJsonResult(`${bridgeHttpUrl}/api/sim/ds`, {
    jsonBody: buildSimDsPayload({mode: 'disabled', enabled: false, alliance, station: 1}),
    fetchFn
  });
  if (res.ok) return {ok: true};
  if (res.networkError) {
    return {
      ok: false,
      networkError: true,
      status: 0,
      error: 'Cannot reach bridge to disable simulated robot'
    };
  }
  const {error: errText} = parseWriteErrorPayload(res.body);
  return {
    ok: false,
    networkError: false,
    status: res.status,
    error: errText || `Failed to disable simulated robot (HTTP ${res.status})`
  };
}
