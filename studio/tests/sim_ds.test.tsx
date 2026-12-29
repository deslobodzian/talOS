// Unit and SSR tests for Studio's simulation-only Virtual Driver Station
// (`Sim DS` panel, keyboard & HTML5 Gamepad mappers, POST /api/sim/ds
// dispatch, and real-robot REQ-SAFE-35 lockout) (REQ-DEV-05, REQ-SAFE-35).

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  buildSimDsPayload,
  computeKeyboardJoystick,
  createKeyboardDriveState,
  describeRequestedVsActual,
  isKeyboardDriveActive,
  isTextInputTarget,
  KEYBOARD_ACCEL_RATE,
  KEYBOARD_DECEL_RATE,
  KEYBOARD_SLOW_SCALE,
  KEYBOARD_TURN_ACCEL_RATE,
  KEYBOARD_TURN_DECEL_RATE,
  KEYBOARD_TURN_SCALE,
  mapBrowserGamepad,
  nextVirtualPov,
  virtualControllerConnected,
  mapDpadToPov,
  parseSimCapabilities,
  parseSimDsStatus,
  registerSimDisableHandler,
  requestSimDisable,
  SIM_DS_HEARTBEAT_MS,
  stepKeyboardDrive,
  zeroKeyboardDriveState,
  type BrowserGamepadLike,
} from '../src/data/sim_ds';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {
  buildPresetRoot,
  DEFAULT_PAGES,
  presetByName,
} from '../src/layout/presets';
import {listPanelIds} from '../src/layout/tree';
import {panelById} from '../src/panels/registry';
import {
  applySimDsDisableControlState,
  createSimDsFlushQueue,
  createSimDsKeyDownHandler,
  postSimDsPayload,
  registerSimDsWindowListeners,
  simDsPanel,
  SimDsPanelView,
  type ControlState,
  type SimDsViewProps,
} from '../src/panels/sim_ds';

function baseViewProps(overrides: Partial<SimDsViewProps> = {}): SimDsViewProps {
  return {
    bridgeHttpUrl: 'http://127.0.0.1:5800',
    loading: false,
    offline: false,
    simulation: true,
    simDsEnabled: true,
    portReady: true,
    controlling: true,
    mode: 'teleop',
    enabled: true,
    estop: false,
    alliance: 'blue',
    station: 1,
    keyboardEnabled: false,
    gamepadName: null,
    axisProfile: 'sim_axis2',
    overrideJoysticks: false,
    axes: [0, 0, 0, 0, 0, 0],
    buttonsMask: 0,
    virtualButtonsMask: 0,
    virtualPov: -1,
    lastSequence: 12,
    error: '',
    actual: {mode: 'teleop', enabled: true, alliance: 'Blue'},
    onSelectMode() {},
    onToggleEnable() {},
    onEStop() {},
    onClearEStop() {},
    onRelease() {},
    onSelectAlliance() {},
    onSelectStation() {},
    onToggleKeyboard() {},
    onSelectAxisProfile() {},
    onVirtualButtonChange() {},
    onVirtualPovChange() {},
    ...overrides
  };
}

// REQ-DEV-05: every button and D-pad direction can be held from the page.
test('SimDsPanelView offers all eight buttons and D-pad directions, and shows the held one', () => {
  const html = renderToStaticMarkup(<SimDsPanelView {...baseViewProps({virtualPov: 180})}/>);
  for (let n = 1; n <= 8; n++) assert.match(html, new RegExp(`Hold button ${n}"`));
  for (const deg of [0, 45, 90, 135, 180, 225, 270, 315]) {
    assert.match(html, new RegExp(
        `aria-pressed="${deg === 180}" aria-label="Hold D-pad ${deg} degrees"`));
  }
  // The controller is plugged in before any pad is held, or the robot never arms it.
  const idle = {controlling: true, keyboardEnabled: false, gamepadConnected: false};
  assert.equal(virtualControllerConnected(idle), true);
  assert.equal(virtualControllerConnected({...idle, controlling: false}), false);
  assert.equal(nextVirtualPov(-1, 180, true), 180);
  assert.equal(nextVirtualPov(180, 180, false), -1);
  assert.equal(nextVirtualPov(90, 180, false), 90, 'a late release keeps the newer pad');
});

// REQ-DEV-05
test('computeKeyboardJoystick maps WASD/Arrows, Q/E turn profiles, and buttons 1..8', () => {
  // sim_axis2: axis 0=Strafe, axis 1=Forward (W=-1), axis 2=Turn (Q=-1, E=+1).
  const simFwdTurn = computeKeyboardJoystick(
      new Set(['KeyW', 'KeyD', 'KeyE', 'Digit1', 'Digit8']), 'sim_axis2');
  assert.deepEqual(simFwdTurn.axes, [1, -1, 1, 0, 0, 0]);
  assert.equal(simFwdTurn.buttons, (1 << 0) | (1 << 7));
  assert.deepEqual(simFwdTurn.povs, [-1]);

  // xbox_axis4: axis 4 = Turn (RX), axes 2 & 3 = triggers (0).
  const xboxTurn = computeKeyboardJoystick(
      new Set(['ArrowDown', 'ArrowLeft', 'KeyQ', '2']), 'xbox_axis4', 1 << 3);
  assert.deepEqual(xboxTurn.axes, [-1, 1, 0, 0, -1, 0]);
  assert.equal(xboxTurn.buttons, (1 << 1) | (1 << 3));

  // Opposing keys cancel cleanly to exact 0 (never -0).
  const cancelled = computeKeyboardJoystick(
      new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE']), 'sim_axis2');
  assert.deepEqual(cancelled.axes, [0, 0, 0, 0, 0, 0]);
  for (const v of cancelled.axes) assert.ok(!Object.is(v, -0));
});

// REQ-DEV-05, REQ-SAFE-35
test('stepKeyboardDrive runs at 60 Hz with snappy acceleration, crisp decel, controlled turn, Shift slow mode, and instant E-stop zeroing', () => {
  assert.equal(SIM_DS_HEARTBEAT_MS, 16);
  assert.equal(KEYBOARD_ACCEL_RATE, 14.0);
  assert.equal(KEYBOARD_DECEL_RATE, 22.0);
  assert.equal(KEYBOARD_TURN_SCALE, 0.85);
  assert.equal(KEYBOARD_TURN_ACCEL_RATE, 14.0);
  assert.equal(KEYBOARD_TURN_DECEL_RATE, 22.0);
  const dt = SIM_DS_HEARTBEAT_MS / 1000;
  const state = createKeyboardDriveState();
  assert.equal(isKeyboardDriveActive(state), false);

  // First 16 ms tick clears the 0.10 deadband smoothly (never bang-bang ±1.0).
  const first = stepKeyboardDrive(state, new Set(['KeyW', 'KeyE']), dt, 'sim_axis2');
  assert.ok(first.axes[1] <= -0.1 && first.axes[1] > -0.5, `expected snappy non-bang-bang ramp, got ${first.axes[1]}`);
  assert.ok(first.axes[2] >= 0.1 && first.axes[2] < 0.5, `expected snappy non-bang-bang turn ramp, got ${first.axes[2]}`);
  assert.equal(isKeyboardDriveActive(state), true);

  // Holding W + E reaches full forward (-1) and controlled turn (+KEYBOARD_TURN_SCALE)
  // within ~5 ticks (~80 ms).
  let steady = first;
  for (let i = 0; i < 6; i++) {
    steady = stepKeyboardDrive(state, new Set(['KeyW', 'KeyE']), dt, 'sim_axis2');
  }
  assert.equal(steady.axes[1], -1);
  assert.ok(Math.abs(steady.axes[2] - KEYBOARD_TURN_SCALE) < 1e-6);

  // Releasing keys decelerates crisply to exact 0 within ~3 ticks (~48 ms).
  let decelTicks = 0;
  let released = steady;
  while (isKeyboardDriveActive(state) && decelTicks < 30) {
    released = stepKeyboardDrive(state, new Set(), dt, 'sim_axis2');
    decelTicks++;
  }
  assert.ok(decelTicks <= 4, `expected crisp stop <= 4 ticks, took ${decelTicks}`);
  assert.deepEqual(released.axes, [0, 0, 0, 0, 0, 0]);
  for (const v of released.axes) assert.ok(!Object.is(v, -0));

  // ShiftLeft / ShiftRight precision slow mode caps linear & turn to ~40%.
  for (const shiftCode of ['ShiftLeft', 'ShiftRight']) {
    zeroKeyboardDriveState(state);
    let slowSample = stepKeyboardDrive(
        state, new Set(['KeyD', 'KeyQ', shiftCode]), dt, 'xbox_axis4');
    for (let i = 0; i < 10; i++) {
      slowSample = stepKeyboardDrive(
          state, new Set(['KeyD', 'KeyQ', shiftCode]), dt, 'xbox_axis4');
    }
    assert.ok(Math.abs(slowSample.axes[0] - KEYBOARD_SLOW_SCALE) < 1e-6);
    assert.ok(
        Math.abs(slowSample.axes[4] - (-KEYBOARD_TURN_SCALE * KEYBOARD_SLOW_SCALE)) < 1e-6);
  }

  // Instant fail-closed zeroing (Spacebar E-stop / window blur) zeroes immediately, never ramped.
  for (let i = 0; i < 10; i++) {
    stepKeyboardDrive(state, new Set(['KeyW', 'KeyD', 'KeyE']), dt, 'sim_axis2');
  }
  assert.equal(isKeyboardDriveActive(state), true);
  zeroKeyboardDriveState(state);
  assert.equal(isKeyboardDriveActive(state), false);
  const afterZero = stepKeyboardDrive(state, new Set(), dt, 'sim_axis2');
  assert.deepEqual(afterZero.axes, [0, 0, 0, 0, 0, 0]);
});

// REQ-DEV-05: Key transitions while a POST is in flight coalesce into one
// immediate latest-state flush on promise settle instead of silently dropping
// the edge until the next heartbeat.
test('createSimDsFlushQueue flushes latest dirty state immediately when in-flight request settles', async () => {
  const dispatched: string[] = [];
  const resolvers: Array<() => void> = [];
  let latest = 'idle';

  const queue = createSimDsFlushQueue<string>(
      arg => new Promise<void>(resolve => {
        dispatched.push(arg);
        resolvers.push(resolve);
      }),
      () => latest);

  // 1. First keydown dispatches immediately.
  latest = 'w_down';
  const firstPromise = queue.send('w_down');
  assert.deepEqual(dispatched, ['w_down']);
  assert.equal(queue.isInFlight(), true);
  assert.equal(queue.isDirty(), false);

  // 2. Rapid key transitions while in flight coalesce into one dirty pending flush.
  latest = 'wd_down';
  await queue.send('wd_down');
  latest = 'released';
  await queue.send('released');
  assert.deepEqual(dispatched, ['w_down']);
  assert.equal(queue.isDirty(), true);

  // 3. Settling the first request immediately flushes the latest state ('released').
  resolvers.shift()!();
  await firstPromise;
  assert.deepEqual(dispatched, ['w_down', 'released']);
  assert.equal(queue.isInFlight(), true);
  assert.equal(queue.isDirty(), false);

  // 4. Settling the flushed request returns cleanly to idle with no extra loop.
  resolvers.shift()!();
  await Promise.resolve();
  assert.equal(queue.isInFlight(), false);
  assert.equal(queue.isDirty(), false);
  assert.deepEqual(dispatched, ['w_down', 'released']);

  // 5. Forced dispatch (e.g. Space E-stop) bypasses in-flight guard immediately.
  latest = 'hold';
  const normalPromise = queue.send('hold');
  const estopPromise = queue.send('estop', {force: true});
  assert.deepEqual(dispatched, ['w_down', 'released', 'hold', 'estop']);
  resolvers.shift()!();
  resolvers.shift()!();
  await Promise.all([normalPromise, estopPromise]);
  assert.equal(queue.isInFlight(), false);
});

// REQ-DEV-05
test('mapBrowserGamepad maps axis profiles, clamps non-finite values, and decodes D-pad POVs', () => {
  const buttons = Array.from({length: 16}, () => ({pressed: false, value: 0}));
  buttons[0] = {pressed: true, value: 1};    // A -> bit 0
  buttons[5] = {pressed: true, value: 1};    // RB -> bit 5
  buttons[6] = {pressed: false, value: 0.4}; // LT analog
  buttons[7] = {pressed: true, value: 0.9};  // RT analog -> bit 7
  buttons[12] = {pressed: true, value: 1};   // D-pad Up
  buttons[15] = {pressed: true, value: 1};   // D-pad Right -> POV 45

  const pad: BrowserGamepadLike = {
    id: 'Generic USB Controller',
    connected: true,
    axes: [0.5, -1.5, Number.NaN, -0.25],
    buttons
  };

  const simMapped = mapBrowserGamepad(pad, 'sim_axis2');
  assert.equal(simMapped.connected, true);
  assert.deepEqual(simMapped.axes, [0.5, -1, 0, -0.25, 0.4, 0.9]);
  assert.equal(simMapped.buttons, (1 << 0) | (1 << 5) | (1 << 7));
  assert.deepEqual(simMapped.povs, [45]);

  const xboxMapped = mapBrowserGamepad(pad, 'xbox_axis4');
  assert.deepEqual(xboxMapped.axes, [0.5, -1, 0.4, 0.9, 0, -0.25]);

  // All cardinal + opposing D-pad POV angles.
  const makeDpad = (...held: number[]) =>
      Array.from({length: 16}, (_, i) => ({pressed: held.includes(i)}));
  assert.equal(mapDpadToPov(makeDpad()), -1);
  assert.equal(mapDpadToPov(makeDpad(12)), 0);
  assert.equal(mapDpadToPov(makeDpad(15)), 90);
  assert.equal(mapDpadToPov(makeDpad(13)), 180);
  assert.equal(mapDpadToPov(makeDpad(14)), 270);
  assert.equal(mapDpadToPov(makeDpad(13, 14)), 225);
  assert.equal(mapDpadToPov(makeDpad(12, 13)), -1);

  // Disconnected or null gamepad returns zeroed disconnected state.
  assert.equal(mapBrowserGamepad(null).connected, false);
  assert.deepEqual(mapBrowserGamepad({...pad, connected: false}).axes, [0, 0, 0, 0, 0, 0]);
});

// REQ-DEV-05, REQ-SAFE-35
test('buildSimDsPayload enforces fail-closed enable, E-Stop, release, and sanitization', () => {
  // Disabled mode forces enabled=false.
  const dis = buildSimDsPayload({mode: 'disabled', enabled: true});
  assert.equal(dis.enabled, false);
  assert.equal(dis.alliance, 'blue');
  assert.equal(dis.station, 1);

  // E-Stop forces enabled=false.
  const estop = buildSimDsPayload({
    mode: 'teleop', enabled: true, estop: true, alliance: 'red', station: 3
  });
  assert.equal(estop.enabled, false);
  assert.equal(estop.estop, true);
  assert.equal(estop.alliance, 'red');
  assert.equal(estop.station, 3);

  // Release forces enabled=false and override_joysticks=false.
  const rel = buildSimDsPayload({
    mode: 'teleop', enabled: true, release: true, overrideJoysticks: true
  });
  assert.equal(rel.enabled, false);
  assert.equal(rel.release, true);
  assert.equal(rel.override_joysticks, false);

  // Clear E-Stop + joystick clamping and filtering.
  const cleared = buildSimDsPayload({
    mode: 'autonomous',
    enabled: true,
    clearEstop: true,
    overrideJoysticks: true,
    joysticks: [
      {port: 0, connected: true, axes: [2.0, -3.0, Number.NaN], buttons: 5, povs: [90, 999]},
      {port: 9, connected: true, axes: [0], buttons: 0, povs: [-1]}
    ]
  });
  assert.equal(cleared.enabled, true);
  assert.equal(cleared.clear_estop, true);
  assert.equal(cleared.joysticks.length, 1);
  assert.deepEqual(cleared.joysticks[0].axes, [1, -1, 0]);
  assert.deepEqual(cleared.joysticks[0].povs, [90, -1]);

  // Text input guard protects form controls from keyboard capture.
  assert.equal(isTextInputTarget({tagName: 'INPUT'}), true);
  assert.equal(isTextInputTarget({tagName: 'textarea'}), true);
  assert.equal(isTextInputTarget({tagName: 'SELECT'}), true);
  assert.equal(isTextInputTarget({tagName: 'DIV', isContentEditable: true}), true);
  assert.equal(isTextInputTarget({tagName: 'BUTTON'}), false);
  assert.equal(isTextInputTarget(null), false);

  // Response parsers reject malformed payloads and non-relative field_glb URLs.
  assert.ok(parseSimDsStatus({
    simulation: true, sim_ds_enabled: true, port_ready: true,
    last_sequence: 3, last_sent_age_ms: 12.5
  }));
  assert.equal(parseSimDsStatus({simulation: true}), null);
  // The bridge's latch reaches a page that did not press the E-stop itself.
  for (const latched of [true, false])
    assert.equal(parseSimDsStatus({
      simulation: true, sim_ds_enabled: true, port_ready: true,
      last_sequence: 3, last_sent_age_ms: null, estop_latched: latched
    })?.estop_latched, latched);
  assert.deepEqual(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: '/field.glb'}),
      {simulation: true, sim_ds_enabled: true, field_glb: '/field.glb'});
  assert.deepEqual(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: true}),
      {simulation: true, sim_ds_enabled: true, field_glb: '/field.glb'});
  assert.equal(
      parseSimCapabilities({simulation: false, sim_ds_enabled: false, field_glb: 'https://cdn.example/f.glb'})?.field_glb,
      null);
  assert.equal(
      parseSimCapabilities({simulation: false, sim_ds_enabled: false, field_glb: '//cdn.example/f.glb'})?.field_glb,
      null);
});

// REQ-DEV-05, REQ-SAFE-35
test('postSimDsPayload dispatches POST /api/sim/ds and classifies 200, 503, 405, and network errors', async () => {
  const sent: Array<{url: string; init?: RequestInit}> = [];
  const okFetch: typeof fetch = async (input, init) => {
    sent.push({url: String(input), init});
    return new Response(JSON.stringify({ok: true, sequence: 7, port: 44123}), {
      status: 200,
      headers: {'Content-Type': 'application/json'}
    });
  };

  const payload = buildSimDsPayload({
    mode: 'teleop', enabled: true, alliance: 'red', station: 2,
    overrideJoysticks: true,
    joysticks: [{port: 0, connected: true, axes: [0, -1, 0], buttons: 1, povs: [-1]}]
  });
  const ok = await postSimDsPayload('http://127.0.0.1:5800', payload, okFetch);
  assert.deepEqual(ok, {ok: true, sequence: 7, port: 44123});
  assert.equal(sent.length, 1);
  assert.equal(sent[0].url, 'http://127.0.0.1:5800/api/sim/ds');
  assert.equal(sent[0].init?.method, 'POST');
  assert.deepEqual(JSON.parse(String(sent[0].init?.body)), payload);

  const notReady = await postSimDsPayload(
      'http://127.0.0.1:5800', payload,
      async () => new Response(JSON.stringify({ok: false, error: 'port not ready'}), {status: 503}));
  assert.equal(notReady.ok, false);
  if (!notReady.ok) {
    assert.equal(notReady.status, 503);
    assert.equal(notReady.portNotReady, true);
  }

  const locked = await postSimDsPayload(
      'http://127.0.0.1:5800', payload,
      async () => new Response(JSON.stringify({ok: false, error: 'not enabled'}), {status: 405}));
  assert.equal(locked.ok, false);
  if (!locked.ok) assert.equal(locked.status, 405);

  const netErr = await postSimDsPayload(
      'http://127.0.0.1:5800', payload,
      async () => { throw new Error('ECONNREFUSED'); });
  assert.equal(netErr.ok, false);
  if (!netErr.ok) assert.equal(netErr.status, 0);
});

// REQ-DEV-05, REQ-SAFE-35
test('Sim DS panel is registered, Sim preset wires pose3d + sim_ds + auto, and SSR states stay honest', () => {
  const registered = panelById('sim_ds');
  assert.ok(registered);
  assert.equal(registered.category, 'Robot');
  assert.equal(registered.recorded, false);
  assert.match(registered.liveOnlyReason ?? '', /^Live-only:/);

  const simPreset = presetByName('Sim');
  assert.ok(simPreset);
  assert.deepEqual(listPanelIds(buildPresetRoot(simPreset)), ['pose3d', 'sim_ds', 'auto']);
  assert.ok(DEFAULT_PAGES.includes('Sim'), 'Sim must be a tab on a first launch');

  // 1. Disconnected / static studio: zero active DS controls.
  const disconnectedHtml = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio()}>
        <simDsPanel.component config={simDsPanel.defaultConfig} setConfig={() => {}}
                              instanceId="simds-test"/>
      </StudioProvider>);
  assert.match(disconnectedHtml, /SIM ONLY/);
  assert.match(disconnectedHtml, /DISCONNECTED/);
  assert.doesNotMatch(disconnectedHtml, /E-STOP|Keyboard Drive|Release to Schedule/);

  // 2. Real robot (!simDsEnabled, simulation=false): explicit REQ-SAFE-35 lockout, ZERO controls.
  const realRobotHtml = renderToStaticMarkup(
      <SimDsPanelView {...baseViewProps({
        simulation: false,
        simDsEnabled: false,
        controlling: false,
        enabled: false
      })}/>);
  assert.match(realRobotHtml, /UNAVAILABLE \(REAL ROBOT\)/);
  assert.match(realRobotHtml, /REQ-SAFE-35/);
  assert.doesNotMatch(realRobotHtml, /E-STOP|Keyboard Drive|Release to Schedule/);

  // 3. Active simulation teleop with gamepad + Requested vs Actual confirmation.
  const activeHtml = renderToStaticMarkup(
      <SimDsPanelView {...baseViewProps({
        gamepadName: 'Xbox Wireless Controller',
        keyboardEnabled: true,
        overrideJoysticks: true,
        axes: [0.5, -0.75, 0.25, 0, 0, 0],
        buttonsMask: (1 << 0) | (1 << 2),
        virtualButtonsMask: 1 << 0
      })}/>);
  assert.match(activeHtml, /VIRTUAL DS ACTIVE/);
  assert.match(activeHtml, /TELEOP · BLUE 1/);
  assert.match(activeHtml, /TELEOP · BLUE/);
  assert.match(activeHtml, /Disable/);
  assert.match(activeHtml, /E-STOP/);
  assert.match(activeHtml, /Xbox Wireless Controller/);
  assert.match(activeHtml, /Keyboard Drive: ON/);
  assert.match(activeHtml, /-0\.75/);
  assert.match(activeHtml, /Seq #12/);

  // 4. E-Stop latched shows Clear E-Stop and disables Enable button.
  const estopHtml = renderToStaticMarkup(
      <SimDsPanelView {...baseViewProps({
        estop: true,
        enabled: false,
        actual: {mode: 'estop', enabled: false, alliance: 'Blue'}
      })}/>);
  assert.match(estopHtml, /E-STOP LATCHED/);
  assert.match(estopHtml, /Clear E-Stop/);
  assert.match(estopHtml, /<button[^>]*disabled=""[^>]*>Enable<\/button>/);

  // 5. Port not ready (503) surfaces explicit waiting banner.
  const waitingHtml = renderToStaticMarkup(
      <SimDsPanelView {...baseViewProps({portReady: false})}/>);
  assert.match(waitingHtml, /PORT NOT READY/);
  assert.match(waitingHtml, /Waiting for sim_gateway virtual DS UDP port/);

  // 6. Requested vs Actual mismatch detection.
  const mismatch = describeRequestedVsActual(
      true,
      {mode: 'teleop', enabled: true, estop: false, alliance: 'red', station: 2},
      {mode: 'disabled', enabled: false, alliance: 'Red'});
  assert.equal(mismatch.mismatch, true);
  assert.equal(mismatch.tone, 'warn');
});

// REQ-DEV-05, REQ-SAFE-35: SimDsPanel registers keydown in capture phase and
// calls preventDefault() + stopPropagation() on Space E-stop and active
// DRIVE_KEY_CODES so Shell transport shortcuts cannot intercept them, while
// still respecting text inputs.
test('SimDsPanel capture-phase keydown preempts Shell bubble shortcuts and respects text inputs', () => {
  const calls: Array<{phase: 'add'|'remove'; type: string; capture: boolean}> = [];
  const captureListeners: Array<(e: KeyboardEvent) => void> = [];
  const bubbleListeners: Array<(e: KeyboardEvent) => void> = [];

  const fakeWindow = {
    addEventListener(type: string, listener: EventListenerOrEventListenerObject,
                     options?: boolean|AddEventListenerOptions) {
      const capture = typeof options === 'boolean' ? options : Boolean(options?.capture);
      calls.push({phase: 'add', type, capture});
      if (type === 'keydown') {
        const fn = listener as (e: KeyboardEvent) => void;
        (capture ? captureListeners : bubbleListeners).push(fn);
      }
    },
    removeEventListener(type: string, _listener: EventListenerOrEventListenerObject,
                        options?: boolean|EventListenerOptions) {
      const capture = typeof options === 'boolean' ? options : Boolean(options?.capture);
      calls.push({phase: 'remove', type, capture});
    },
  };

  let state: ControlState = {
    controlling: true,
    mode: 'teleop',
    enabled: true,
    estop: false,
    alliance: 'blue',
    station: 1,
    keyboardEnabled: true,
    axisProfile: 'sim_axis2',
  };
  const pressedKeys = new Set<string>();
  const sent: Array<{estop: boolean; force?: boolean; zero?: boolean}> = [];
  let resetCount = 0;
  let releasePadsCount = 0;

  const onKeyDown = createSimDsKeyDownHandler({
    getState: () => state,
    setState: next => { state = next; },
    resetKeyboardInput: () => {
      resetCount++;
      pressedKeys.clear();
    },
    releasePads: () => {
      releasePadsCount++;
    },
    pressedKeys,
    sendPayload: async (nextState, extra) => {
      sent.push({estop: nextState.estop, force: extra?.force, zero: extra?.zero});
    },
    sampleInput: () => ({axes: [0, 0, 0, 0, 0, 0], buttons: 0}),
    onDisplayChange: () => {},
  });

  // Register Shell-like bubble listener BEFORE SimDsPanel to verify capture order.
  let shellSawEvent = 0;
  fakeWindow.addEventListener('keydown', (e: Event) => {
    const ke = e as KeyboardEvent;
    if (!ke.defaultPrevented) shellSawEvent++;
  });

  const unregister = registerSimDsWindowListeners(fakeWindow, {
    onKeyDown,
    onKeyUp: () => {},
    onBlur: () => {},
    onGamepadChange: () => {},
  });

  assert.equal(
      calls.filter(c => c.phase === 'add' && c.type === 'keydown').at(-1)?.capture,
      true);

  const dispatch = (code: string, target: unknown = {tagName: 'DIV'}) => {
    let defaultPrevented = false;
    let stopped = false;
    const event = {
      code,
      key: code === 'Space' ? ' ' : code,
      target,
      get defaultPrevented() { return defaultPrevented; },
      preventDefault() { defaultPrevented = true; },
      stopPropagation() { stopped = true; },
    } as unknown as KeyboardEvent;
    for (const fn of captureListeners) fn(event);
    if (!stopped) {
      for (const fn of bubbleListeners) fn(event);
    }
    return {defaultPrevented, stopped};
  };

  // 1. ArrowLeft while keyboardEnabled=true is captured and stopped before Shell.
  const arrowRes = dispatch('ArrowLeft');
  assert.equal(arrowRes.defaultPrevented, true);
  assert.equal(arrowRes.stopped, true);
  assert.equal(pressedKeys.has('ArrowLeft'), true);
  assert.equal(shellSawEvent, 0);

  // 2. Text input target is never hijacked by SimDsPanel.
  const inputRes = dispatch('Space', {tagName: 'INPUT'});
  assert.equal(inputRes.defaultPrevented, false);
  assert.equal(inputRes.stopped, false);
  assert.equal(state.estop, false);
  assert.equal(shellSawEvent, 1);

  // 3. Space outside text input triggers instant E-stop, calls preventDefault +
  //    stopPropagation, releases virtual pads, and never reaches Shell transport play/pause.
  const spaceRes = dispatch('Space');
  assert.equal(spaceRes.defaultPrevented, true);
  assert.equal(spaceRes.stopped, true);
  assert.equal(state.estop, true);
  assert.equal(state.enabled, false);
  assert.equal(resetCount, 1);
  assert.equal(releasePadsCount, 1);
  assert.deepEqual(sent.at(-1), {estop: true, force: true, zero: true});
  assert.equal(shellSawEvent, 1);

  unregister();
  assert.equal(calls.find(c => c.phase === 'remove' && c.type === 'keydown')?.capture, true);
});

// REQ-DEV-05, REQ-SAFE-35: registerSimDisableHandler tracks mounted panels in a
// Set so unmounting a second SimDsPanel never clears the first panel's handler;
// requestSimDisable surfaces HTTP/network/handler failures; disabling for Reset
// Sim preserves mode so Enable stays clickable.
test('registerSimDisableHandler supports multiple panels, surfaces errors, and preserves mode on disable', async () => {
  const calls: string[] = [];
  let fetchCalls = 0;
  const fallbackFetch = async () => {
    fetchCalls++;
    return new Response(JSON.stringify({ok: true, sequence: 1, port: 40000}), {
      status: 200,
      headers: {'Content-Type': 'application/json'}
    });
  };

  const unregA = registerSimDisableHandler(async () => {
    calls.push('panel-a');
    return {ok: true};
  });
  const unregB = registerSimDisableHandler(async () => {
    calls.push('panel-b');
    return {ok: true};
  });

  try {
    // Both mounted panels disable themselves; no fallback HTTP call needed.
    const bothRes = await requestSimDisable('http://127.0.0.1:5800', 'red', fallbackFetch);
    assert.deepEqual(bothRes, {ok: true});
    assert.deepEqual(calls, ['panel-a', 'panel-b']);
    assert.equal(fetchCalls, 0);

    // Unmounting panel B must NOT clear panel A's handler.
    calls.length = 0;
    unregB();
    const afterUnregB = await requestSimDisable('http://127.0.0.1:5800', 'red', fallbackFetch);
    assert.deepEqual(afterUnregB, {ok: true});
    assert.deepEqual(calls, ['panel-a']);
    assert.equal(fetchCalls, 0);

    // Handler failure is surfaced by requestSimDisable.
    const unregFail = registerSimDisableHandler(async () => ({
      ok: false,
      status: 503,
      error: 'port not ready'
    }));
    try {
      const failRes = await requestSimDisable('http://127.0.0.1:5800', 'blue', fallbackFetch);
      assert.equal(failRes.ok, false);
      if (!failRes.ok) {
        assert.equal(failRes.status, 503);
        assert.match(failRes.error, /port not ready/);
      }
    } finally {
      unregFail();
    }
  } finally {
    unregB();
    unregA();
  }

  // With no panels mounted, fallback POST /api/sim/ds surfaces HTTP and network failures.
  const okFallback = await requestSimDisable('http://127.0.0.1:5800', 'blue', fallbackFetch);
  assert.deepEqual(okFallback, {ok: true});
  assert.equal(fetchCalls, 1);

  const errFallback = await requestSimDisable(
      'http://127.0.0.1:5800', 'blue',
      async () => new Response(JSON.stringify({ok: false, error: 'sim ds locked'}), {status: 405}));
  assert.equal(errFallback.ok, false);
  if (!errFallback.ok) {
    assert.equal(errFallback.status, 405);
    assert.match(errFallback.error, /sim ds locked/);
  }

  const netFallback = await requestSimDisable(
      'http://127.0.0.1:5800', 'blue',
      async () => { throw new Error('ECONNREFUSED'); });
  assert.equal(netFallback.ok, false);
  if (!netFallback.ok) {
    assert.equal(netFallback.networkError, true);
  }

  // Disabling for Reset Sim keeps mode (`teleop`/`autonomous`) so Enable stays clickable.
  const next = applySimDsDisableControlState({
    controlling: true,
    mode: 'autonomous',
    enabled: true,
    estop: false,
    alliance: 'red',
    station: 2,
    keyboardEnabled: true,
    axisProfile: 'sim_axis2'
  });
  assert.equal(next.controlling, true);
  assert.equal(next.mode, 'autonomous');
  assert.equal(next.enabled, false);
  assert.equal(next.keyboardEnabled, false);
  assert.equal(next.estop, false);
});
