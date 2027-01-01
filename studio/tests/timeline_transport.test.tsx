// Regression tests for Studio Cleanup Tickets #1 and #9:
// - Ticket #1 (REQ-OPS-23): unambiguous source, connection, and playback state
//   across disconnected startup, connecting, connection error, simulated demo,
//   live robot (waiting / streaming / paused / replaying), imported log, lost
//   connection, and recorded review sessions, plus guarded keyboard commands.
// - Ticket #9 (REQ-OPS-23, REQ-OPS-41, REQ-OPS-51): human-readable elapsed time
//   and duration, 20 ms default step, exact nanosecond controls under an
//   expandable advanced section, explicit elapsed-vs-source seek explanation,
//   separated log/diagnostics controls, exact stepping, inline validation
//   without moving the cursor, and layout safety for 19-digit uint64 timestamps.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {deriveSourceState} from '../src/data/hooks';
import {RecordedSource} from '../src/data/recorded';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {Bounds, PlaybackState} from '../src/data/types';
import {RecordedTransport} from '../src/shell/RecordedTransport';
import {
  DEFAULT_STEP_NS,
  dispatchTransportShortcut,
  formatElapsedTime,
  formatStepLabel,
  isValidStepNs,
  parseElapsedToNs,
  PrecisionDrawer,
  StepInput,
  Timeline,
  validateSeekInput,
  type TransportShortcutActions
} from '../src/shell/Timeline';
import {
  BOUNDS,
  echoSnapshot,
  fakeClock,
  fakeServer,
  gap,
  SAMPLE_TIMELINE,
  SERVER
} from './recorded_test_helpers';

const noop = () => {};

const LONG_START = '1734283733000000000';
const LONG_CURSOR = '1734283735500000000';  // +2.500 s
const LONG_END = '1734283743000000000';     // +10.000 s
const LONG_BOUNDS: Bounds = {start: LONG_START, end: LONG_END};

function makePlayback(overrides: Partial<PlaybackState> = {}): PlaybackState {
  return {
    mode: 'LIVE_STREAMING',
    cursor_ns: null,
    bounds: null,
    stats: {skipped: 0, late: 0, invalid: 0},
    status: 'Disconnected',
    connection: 'idle',
    ...overrides
  };
}

function renderTimeline(playback: Partial<PlaybackState>, stepNs = DEFAULT_STEP_NS): string {
  const studio = createStaticStudio({playback: makePlayback(playback)});
  return renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <Timeline stepNs={stepNs} onStepNs={noop} transportError="" onTransportError={noop}/>
      </StudioProvider>);
}

function visibleText(html: string): string {
  return html.replace(/<[^>]*>/g, ' ').replace(/\s+/g, ' ').trim();
}

// --- Ticket #1: Unambiguous source, connection, and playback state -----------

// REQ-OPS-23 (Ticket #1 & #9): Disconnected startup must never highlight LIVE,
// report LIVE STREAMING, enable Pause, or display raw 20000000 step text.
test('disconnected startup disables transport, never highlights LIVE or shows raw 20000000', () => {
  const html = renderTimeline({
    mode: 'LIVE_STREAMING',
    cursor_ns: null,
    bounds: null,
    status: 'Disconnected',
    connection: 'idle'
  });

  assert.doesNotMatch(html, /LIVE STREAMING/i, 'must not claim LIVE STREAMING when disconnected');
  assert.doesNotMatch(html, /class="[^"]*\blive\b[^"]*\bselected\b[^"]*"/,
                      'must not highlight LIVE when disconnected');
  assert.match(html, /aria-pressed="false"[^>]*disabled=""|disabled=""[^>]*aria-pressed="false"/,
               'LIVE button must be disabled and unpressed when disconnected');
  assert.match(html, /data-tone="idle">Disconnected</, 'must show Disconnected badge');
  assert.match(html, /aria-label="Play"[^>]*disabled=""|disabled=""[^>]*aria-label="Play"/,
               'Play/Pause must be disabled and show Play, not Pause, when disconnected');
  assert.doesNotMatch(html, /Ⅱ/, 'must not show active Pause icon when disconnected');
  assert.match(html, /aria-label="Step backward"[^>]*disabled=""|disabled=""[^>]*aria-label="Step backward"/,
               'Step backward must be disabled when disconnected');
  assert.match(html, /aria-label="Step forward"[^>]*disabled=""|disabled=""[^>]*aria-label="Step forward"/,
               'Step forward must be disabled when disconnected');
  assert.match(html, /aria-label="Step size"[^>]*disabled=""|disabled=""[^>]*aria-label="Step size"/,
               'Step selector must be disabled when disconnected');
  assert.doesNotMatch(visibleText(html), /20000000/,
                      'must not display raw 20000000 ns text on an empty session');
  assert.match(visibleText(html), /20 ms/, 'default step label should be human-readable 20 ms');
});

// REQ-OPS-23 (Ticket #1): Connecting & error without data disable transport.
test('connecting and connection-error states without data keep transport disabled', () => {
  for (const state of [
    {connection: 'connecting' as const, status: 'Connecting', expected: 'Connecting'},
    {connection: 'error' as const, status: 'WebSocket connection failed', expected: 'Connection error'}
  ]) {
    const html = renderTimeline({
      mode: 'LIVE_STREAMING',
      cursor_ns: null,
      bounds: null,
      status: state.status,
      connection: state.connection
    });
    assert.doesNotMatch(html, /LIVE STREAMING/i);
    assert.doesNotMatch(html, /class="[^"]*\blive\b[^"]*\bselected\b[^"]*"/);
    assert.match(html, new RegExp(state.expected));
    assert.match(html, /aria-label="Play"[^>]*disabled=""|disabled=""[^>]*aria-label="Play"/);
  }
});

// REQ-OPS-23 (Ticket #1): Simulated demo must stay visibly marked as simulated
// across streaming, paused, and replaying, and never show or highlight LIVE.
test('simulated demo stays visibly marked simulated and never highlights LIVE', () => {
  const streaming = renderTimeline({
    mode: 'LIVE_STREAMING',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'Deterministic demo · 50 Hz',
    connection: 'demo'
  });
  assert.doesNotMatch(streaming, /LIVE STREAMING/i);
  assert.doesNotMatch(streaming, /class="[^"]*\blive\b[^"]*"/);
  assert.doesNotMatch(streaming, /● LIVE/);
  assert.match(streaming, /data-tone="demo">Simulated demo</);
  assert.match(streaming, /Streaming/);
  assert.match(streaming, /class="follow-demo"[^>]*disabled=""|disabled=""[^>]*class="follow-demo"/);
  assert.match(streaming, /aria-label="Pause"/);

  const paused = renderTimeline({
    mode: 'PAUSED',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'Deterministic demo · 50 Hz',
    connection: 'demo'
  });
  assert.match(paused, /data-tone="demo">Simulated demo</);
  assert.match(paused, /Paused/);
  assert.match(paused, /aria-label="Play"/);
  assert.match(paused, /class="follow-demo"/);
  assert.doesNotMatch(paused, /class="follow-demo"[^>]*disabled=""/);

  const replaying = renderTimeline({
    mode: 'REPLAY_PLAYING',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'Deterministic demo · 50 Hz',
    connection: 'demo'
  });
  assert.match(replaying, /data-tone="demo">Simulated demo</);
  assert.match(replaying, /Replaying/);
  assert.match(replaying, /aria-label="Pause"/);
});

// REQ-OPS-23 (Ticket #1): Live connection distinguishes waiting, streaming,
// paused, and replaying accurately.
test('live connection highlights LIVE only while actively streaming frames', () => {
  const waiting = renderTimeline({
    mode: 'LIVE_STREAMING',
    cursor_ns: null,
    bounds: null,
    status: 'WebSocket connected',
    connection: 'live'
  });
  assert.doesNotMatch(waiting, /class="[^"]*\blive\b[^"]*\bselected\b[^"]*"/);
  assert.match(waiting, /Waiting for data/);
  assert.match(waiting, /aria-label="Play"[^>]*disabled=""|disabled=""[^>]*aria-label="Play"/);

  const streaming = renderTimeline({
    mode: 'LIVE_STREAMING',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'WebSocket connected',
    connection: 'live'
  });
  assert.match(streaming, /class="live selected"/);
  assert.match(streaming, /<span class="live-dot" aria-hidden="true">●<\/span>\s*LIVE/);
  assert.match(streaming, /aria-pressed="true"/);
  assert.match(streaming, /aria-label="Pause"/);
  assert.match(streaming, /data-tone="live">Live</);

  const paused = renderTimeline({
    mode: 'PAUSED',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'WebSocket connected',
    connection: 'live'
  });
  assert.doesNotMatch(paused, /class="live selected"/);
  assert.match(paused, /aria-pressed="false"/);
  assert.match(paused, /aria-label="Play"/);
  assert.match(paused, /Paused/);

  const replaying = renderTimeline({
    mode: 'REPLAY_PLAYING',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'WebSocket connected',
    connection: 'live'
  });
  assert.doesNotMatch(replaying, /class="live selected"/);
  assert.match(replaying, /aria-label="Pause"/);
  assert.match(replaying, /Replaying/);
});

// REQ-OPS-23 (Ticket #1): Lost connection with retained history never claims
// LIVE STREAMING or highlights LIVE even if mode stayed LIVE_STREAMING on drop.
test('lost connection with retained history never claims LIVE STREAMING', () => {
  for (const conn of ['connecting', 'error'] as const) {
    const html = renderTimeline({
      mode: 'LIVE_STREAMING',
      cursor_ns: LONG_CURSOR,
      bounds: LONG_BOUNDS,
      status: conn === 'connecting' ? 'Disconnected · retrying' : 'WebSocket connection failed',
      connection: conn
    });
    assert.doesNotMatch(html, /LIVE STREAMING/i);
    assert.doesNotMatch(html, /class="[^"]*\blive\b[^"]*\bselected\b[^"]*"/);
    assert.match(html, /Lost connection/);
    assert.match(html, /class="live"[^>]*disabled=""|disabled=""[^>]*class="live"/);
    // Retained buffer stays inspectable (Play enabled, not showing Pause).
    assert.match(html, /aria-label="Play"/);
    assert.doesNotMatch(html, /aria-label="Play"[^>]*disabled=""/);
    assert.match(html, /0:02\.500 \/ 0:10\.000/);
  }
});

// REQ-OPS-23 (Ticket #1): Imported .tlog replay disables LIVE cleanly.
test('imported log replay labels source honestly and disables LIVE', () => {
  const html = renderTimeline({
    mode: 'PAUSED',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'Replay log loaded',
    connection: 'replay'
  });
  assert.match(html, /data-tone="recorded">Imported log</);
  assert.match(html, /Paused/);
  assert.match(html, /class="live"[^>]*disabled=""|disabled=""[^>]*class="live"/);
  assert.doesNotMatch(html, /class="live selected"/);
});

// --- Ticket #1: Keyboard commands across ALL source states -------------------

test('keyboard commands respect source state and never mutate unavailable transport', () => {
  const runAllKeys = (playback: PlaybackState, sourceKind: 'live' | 'recorded' = 'live',
                      stepNs = DEFAULT_STEP_NS) => {
    const calls: string[] = [];
    const actions: TransportShortcutActions = {
      setMode: m => calls.push(`mode:${m}`),
      live: () => calls.push('live'),
      step: dt => calls.push(`step:${dt}`),
      seek: t => calls.push(`seek:${t}`)
    };
    const source = deriveSourceState(playback, sourceKind);
    const handled: Record<string, boolean> = {};
    for (const key of [' ', 'ArrowLeft', 'ArrowRight', 'Home', 'End', 'l', 'L', 'x']) {
      handled[key] = dispatchTransportShortcut(key, source, playback.bounds, stepNs, actions);
    }
    return {calls, handled};
  };

  // Disconnected startup, connecting (empty), error (empty), live waiting: ZERO mutations.
  for (const emptyState of [
    makePlayback({connection: 'idle', mode: 'LIVE_STREAMING', bounds: null}),
    makePlayback({connection: 'connecting', mode: 'LIVE_STREAMING', bounds: null}),
    makePlayback({connection: 'error', mode: 'LIVE_STREAMING', bounds: null}),
    makePlayback({connection: 'live', mode: 'LIVE_STREAMING', bounds: null})
  ]) {
    const res = runAllKeys(emptyState);
    assert.deepEqual(res.calls, [], `expected no actions for ${emptyState.connection} empty`);
    assert.equal(res.handled[' '], false);
    assert.equal(res.handled['ArrowLeft'], false);
    assert.equal(res.handled['ArrowRight'], false);
    assert.equal(res.handled['Home'], false);
    assert.equal(res.handled['End'], false);
    assert.equal(res.handled['l'], false);
  }

  // Simulated demo: Space/Arrows/Home/End work, L NEVER triggers live().
  const demoStreaming = runAllKeys(makePlayback({
    connection: 'demo', mode: 'LIVE_STREAMING', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.deepEqual(demoStreaming.calls, [
    'mode:PAUSED',
    `step:-${DEFAULT_STEP_NS}`,
    `step:${DEFAULT_STEP_NS}`,
    `seek:${LONG_START}`,
    `seek:${LONG_END}`
  ]);
  assert.equal(demoStreaming.handled['l'], false);

  const demoPaused = runAllKeys(makePlayback({
    connection: 'demo', mode: 'PAUSED', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.equal(demoPaused.calls[0], 'mode:REPLAY_PLAYING');
  assert.ok(!demoPaused.calls.includes('live'));

  // Lost connection with retained history: inspect buffer works, L is a no-op.
  const lost = runAllKeys(makePlayback({
    connection: 'connecting', mode: 'LIVE_STREAMING', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.equal(lost.calls[0], 'mode:REPLAY_PLAYING');
  assert.ok(!lost.calls.includes('live'));
  assert.equal(lost.handled['l'], false);

  // Imported log replay: Space toggles play/pause, L is a no-op.
  const replay = runAllKeys(makePlayback({
    connection: 'replay', mode: 'PAUSED', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.equal(replay.calls[0], 'mode:REPLAY_PLAYING');
  assert.ok(!replay.calls.includes('live'));

  // Live streaming: Space pauses; L is idempotent (no redundant live() call).
  const liveStreaming = runAllKeys(makePlayback({
    connection: 'live', mode: 'LIVE_STREAMING', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.equal(liveStreaming.calls[0], 'mode:PAUSED');
  assert.ok(!liveStreaming.calls.includes('live'));
  assert.equal(liveStreaming.handled['l'], true);

  // Live paused: Space plays replay, L jumps back to live.
  const livePaused = runAllKeys(makePlayback({
    connection: 'live', mode: 'PAUSED', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }));
  assert.equal(livePaused.calls[0], 'mode:REPLAY_PLAYING');
  assert.equal(livePaused.calls.filter(c => c === 'live').length, 2);

  // Invalid stepNs blocks ArrowLeft/ArrowRight without blocking Space.
  const badStep = runAllKeys(makePlayback({
    connection: 'live', mode: 'PAUSED', bounds: LONG_BOUNDS, cursor_ns: LONG_CURSOR
  }), 'live', '0');
  assert.equal(badStep.handled['ArrowLeft'], false);
  assert.equal(badStep.handled['ArrowRight'], false);
  assert.ok(!badStep.calls.some(c => c.startsWith('step:')));
});

// --- Ticket #9: Elapsed formatting, exact stepping, and seek validation ------

test('formatElapsedTime and formatStepLabel keep exact BigInt precision', () => {
  assert.equal(formatElapsedTime(0n), '0:00.000');
  assert.equal(formatElapsedTime(2_500_000_000n), '0:02.500');
  assert.equal(formatElapsedTime(65_007_000_000n), '1:05.007');
  assert.equal(formatElapsedTime(3_661_005_000_000n), '1:01:01.005');
  assert.equal(formatElapsedTime(-500_000_000n), '-0:00.500');

  assert.equal(formatStepLabel('20000000'), '20 ms');
  assert.equal(formatStepLabel('1000000000'), '1 s');
  assert.equal(formatStepLabel('500'), '500 ns');
  assert.equal(formatStepLabel('250000'), '250 µs');
  assert.equal(formatStepLabel('12500000'), '12.5 ms');
  assert.equal(formatStepLabel('0'), 'Invalid step');
  assert.equal(formatStepLabel('-100'), 'Invalid step');
  assert.equal(formatStepLabel('abc'), 'Invalid step');

  assert.equal(isValidStepNs('20000000'), true);
  assert.equal(isValidStepNs('1'), true);
  assert.equal(isValidStepNs('0'), false);
  assert.equal(isValidStepNs('020'), false);
  assert.equal(isValidStepNs('12.5'), false);
});

test('parseElapsedToNs and validateSeekInput reject invalid/out-of-range without moving cursor', () => {
  assert.equal(parseElapsedToNs('0:02.500'), 2_500_000_000n);
  assert.equal(parseElapsedToNs('2.5'), 2_500_000_000n);
  assert.equal(parseElapsedToNs('2.5 s'), 2_500_000_000n);
  assert.equal(parseElapsedToNs('250 ms'), 250_000_000n);
  assert.equal(parseElapsedToNs('12.5 ms'), 12_500_000n);
  assert.equal(parseElapsedToNs('1:02:03.456'), 3_723_456_000_000n);
  assert.equal(parseElapsedToNs('0:00.000000123'), 123n);

  for (const bad of ['', '   ', '-1', '-0:01.000', 'abc', 'NaN', '1:99.000', '1:2:3', '0:01.1234567890']) {
    assert.equal(parseElapsedToNs(bad), null, `should reject elapsed "${bad}"`);
  }

  // Valid elapsed seek maps onto 19-digit uint64 start with exact BigInt math.
  assert.deepEqual(
      validateSeekInput('0:02.500', 'elapsed', LONG_BOUNDS),
      {ok: true, target_ns: LONG_CURSOR});
  assert.deepEqual(
      validateSeekInput('2.5', 'elapsed', LONG_BOUNDS),
      {ok: true, target_ns: LONG_CURSOR});

  // Out-of-range elapsed seek fails with valid bounds message.
  const tooHighElapsed = validateSeekInput('0:15.000', 'elapsed', LONG_BOUNDS);
  assert.equal(tooHighElapsed.ok, false);
  if (!tooHighElapsed.ok) assert.match(tooHighElapsed.error, /Out of range.*0:00\.000.*0:10\.000/);

  // Valid exact 19-digit source timestamp (raw or thousands-separated) preserves exact value.
  assert.deepEqual(
      validateSeekInput(LONG_CURSOR, 'source', LONG_BOUNDS),
      {ok: true, target_ns: LONG_CURSOR});
  assert.deepEqual(
      validateSeekInput('1,734,283,735,500,000,000', 'source', LONG_BOUNDS),
      {ok: true, target_ns: LONG_CURSOR});

  // Invalid source timestamps fail cleanly.
  for (const bad of ['', 'abc', '-5', '12.34', '1,2', '99999999999999999999']) {
    const res = validateSeekInput(bad, 'source', LONG_BOUNDS);
    assert.equal(res.ok, false, `should reject source "${bad}"`);
  }

  // Out-of-range source timestamps fail with exact bounds message.
  const tooLowSource = validateSeekInput('1734283732999999999', 'source', LONG_BOUNDS);
  assert.equal(tooLowSource.ok, false);
  if (!tooLowSource.ok) assert.match(tooLowSource.error, /Out of range/);

  const tooHighSource = validateSeekInput('1734283743000000001', 'source', LONG_BOUNDS);
  assert.equal(tooHighSource.ok, false);
  if (!tooHighSource.ok) assert.match(tooHighSource.error, /Out of range/);

  // Empty bounds fail cleanly.
  const emptyRes = validateSeekInput('0:00.000', 'elapsed', null);
  assert.equal(emptyRes.ok, false);
});

// REQ-OPS-23 (Ticket #9): Expandable PrecisionDrawer explains elapsed vs source
// seek basis, exposes exact nanosecond step & 19-digit source timestamps, and
// gives inline validation feedback without moving the cursor.
test('PrecisionDrawer explains elapsed vs source seek and validates StepInput inline', () => {
  const elapsedHtml = renderToStaticMarkup(
      <PrecisionDrawer
          id="p1" bounds={LONG_BOUNDS} cursorNs={LONG_CURSOR}
          canSeek={true} canStep={true} stepNs={DEFAULT_STEP_NS}
          onStepNs={noop} onSeek={noop} initialBasis="elapsed"/>);
  assert.match(elapsedHtml, /Seeks by elapsed time since session start \(0:00\.000 – 0:10\.000\)/);
  assert.match(elapsedHtml, /Exact step \(ns\)/);
  assert.match(elapsedHtml, /= 20 ms/);
  assert.match(elapsedHtml, /1,734,283,735,500,000,000 ns/);

  const sourceHtml = renderToStaticMarkup(
      <PrecisionDrawer
          id="p2" bounds={LONG_BOUNDS} cursorNs={LONG_CURSOR}
          canSeek={true} canStep={true} stepNs={DEFAULT_STEP_NS}
          onStepNs={noop} onSeek={noop} initialBasis="source"/>);
  assert.match(sourceHtml, /Seeks by exact source timestamp in nanoseconds/);
  assert.match(sourceHtml, /1,734,283,733,000,000,000 – 1,734,283,743,000,000,000 ns/);

  // Invalid StepInput displays inline alert without moving cursor.
  const badStepHtml = renderToStaticMarkup(
      <StepInput stepNs="0" onStepNs={noop}/>);
  assert.match(badStepHtml, /role="alert"/);
  assert.match(badStepHtml, /aria-invalid="true"/);
  assert.match(badStepHtml, /positive integer in nanoseconds/i);
});

// REQ-OPS-23, REQ-OPS-41, REQ-OPS-51 (Ticket #9): Timeline & RecordedTransport
// keep raw nanosecond arithmetic and log/diagnostics out of the primary row,
// default to 20 ms step, and handle long timestamps and zero-duration recordings.
test('Timeline and RecordedTransport separate utilities, default to 20 ms, and fit long timestamps', () => {
  const liveHtml = renderTimeline({
    mode: 'PAUSED',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    stats: {skipped: 2, late: 1, invalid: 0},
    status: 'WebSocket connected',
    connection: 'live'
  }, DEFAULT_STEP_NS);

  assert.match(liveHtml, /20 ms/);
  assert.match(liveHtml, /0:02\.500 \/ 0:10\.000/);
  assert.doesNotMatch(liveHtml, /1734283733000000000/,
                      'raw 19-digit bounds should stay inside expandable Exact time drawer');
  assert.match(liveHtml, /Exact time/, 'expandable exact-time control should be present');
  assert.match(liveHtml, /Log &amp; stats/, 'import/export/diagnostics should be separated cleanly');
  assert.match(liveHtml, /class="diag-alert-badge"[^>]*>3</,
               'nonzero stream diagnostics should surface a warning count badge');

  // Custom exact step stays visible in the preset selector without rounding away precision.
  const customStepHtml = renderTimeline({
    mode: 'PAUSED',
    cursor_ns: LONG_CURSOR,
    bounds: LONG_BOUNDS,
    status: 'WebSocket connected',
    connection: 'live'
  }, '123456');
  assert.match(customStepHtml, /Custom \(123\.456 µs\)/);

  // RecordedTransport: 20 ms default, elapsed/duration, gap summary, and Exact time toggle.
  const server = fakeServer(echoSnapshot);
  const rec = new RecordedSource(
      SERVER, 'match-qf1-long-session-id', [], {...BOUNDS, gaps: [gap(), gap()]},
      server.fetchFn, fakeClock().clock, SAMPLE_TIMELINE, null);
  const recHtml = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: rec.playback})}>
        <RecordedTransport source={rec} stepNs={DEFAULT_STEP_NS} onStepNs={noop} onClose={noop}/>
      </StudioProvider>);
  assert.match(recHtml, /20 ms/);
  assert.match(recHtml, /0:00\.000 \/ 0:10\.000/);
  assert.match(recHtml, /2 log gaps/);
  assert.match(recHtml, /Exact time/);
  assert.match(recHtml, /Close recording/);
  assert.equal(recHtml.match(/class="scrub-gap"/g)?.length, 2);
  rec.close();

  // Zero-duration recording (start === end) disables slider cleanly without NaN.
  const singleInstant = new RecordedSource(
      SERVER, 'single-frame', [], {...BOUNDS, end_ns: BOUNDS.start_ns},
      server.fetchFn, fakeClock().clock, SAMPLE_TIMELINE, null);
  const singleHtml = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: singleInstant.playback})}>
        <RecordedTransport source={singleInstant} stepNs={DEFAULT_STEP_NS} onStepNs={noop} onClose={noop}/>
      </StudioProvider>);
  assert.match(singleHtml, /0:00\.000 \/ 0:00\.000/);
  assert.match(singleHtml, /type="range"[^>]*disabled=""|disabled=""[^>]*type="range"/);
  assert.doesNotMatch(singleHtml, /NaN/);
  singleInstant.close();
});

// REQ-OPS-23: Ticket #9 & #10 CSS contract — 44px touch targets, tabular
// numerals, wrapping for long timestamps, responsive narrow rules, broadcast
// red active LIVE styling, and CSS custom properties only.
test('timeline.css enforces 44px touch targets, tabular-nums, responsive layout, and token palette', () => {
  const css = readFileSync(new URL('../src/shell/timeline.css', import.meta.url), 'utf8');
  const tokensCss = readFileSync(new URL('../shared/tokens.css', import.meta.url), 'utf8');
  const styleCss = readFileSync(new URL('../src/style.css', import.meta.url), 'utf8');
  assert.match(css, /min-height:\s*44px;/);
  assert.match(css, /min-width:\s*44px;/);
  assert.match(css, /font-variant-numeric:\s*tabular-nums;/);
  assert.match(css, /overflow-wrap:\s*anywhere;/);
  assert.match(css, /@media \(max-width:\s*900px\)/);
  assert.match(css, /@media \(max-width:\s*480px\)/);
  assert.match(css, /@media \(prefers-reduced-motion:\s*reduce\)/);
  assert.match(css, /@media \(forced-colors:\s*active\)/);
  assert.doesNotMatch(css, /#[0-9a-fA-F]{3,8}\b/,
                      'timeline.css should use CSS custom properties rather than hardcoded hex colors');

  // Active LIVE button uses broadcast-red tokens from shared/tokens.css with
  // no conflicting legacy `.live.selected` override in style.css.
  assert.match(css, /\.timeline \.playback \.live\.selected\s*\{[^}]*var\(--live-active-bg\)/s);
  assert.match(css, /\.timeline \.playback \.live\.selected\s*\{[^}]*var\(--live-active-border\)/s);
  assert.match(css, /\.timeline \.playback \.live\.selected\s*\{[^}]*var\(--live-active-text\)/s);
  assert.match(css, /\.timeline \.playback \.live\.selected \.live-dot\s*\{[^}]*var\(--live-active-dot\)/s);
  assert.match(css, /@media \(forced-colors:\s*active\)\s*\{[\s\S]*\.timeline \.playback \.live\.selected/);
  for (const token of [
    '--live-active-bg',
    '--live-active-hover-bg',
    '--live-active-border',
    '--live-active-text',
    '--live-active-dot'
  ]) {
    assert.match(tokensCss, new RegExp(`${token}:\\s*#[0-9a-fA-F]{6};`),
                 `tokens.css should define ${token}`);
  }
  assert.doesNotMatch(styleCss, /\.live\.selected\b/,
                      'style.css must not carry a conflicting .live.selected rule');
});

// REQ-OPS-23 (Ticket #1 & #9): Interactive ScrubTrack keys (Home/End/PageUp/PageDown)
// and Timeline button handlers dispatch exact nanosecond steps and clamp bounds.
test('ScrubTrack Home/End/Page keys clamp to bounds and step buttons dispatch exact nanoseconds', () => {
  const steps: string[] = [];
  const sought: string[] = [];
  const modes: string[] = [];
  const studio = createStaticStudio({
    playback: makePlayback({
      connection: 'live',
      mode: 'PAUSED',
      bounds: LONG_BOUNDS,
      cursor_ns: LONG_CURSOR
    })
  });
  studio.actions.step = dt => { steps.push(dt); };
  studio.actions.seek = t => { sought.push(t); };
  studio.actions.setMode = m => { modes.push(m); };

  type AnyElement = React.ReactElement<Record<string, unknown>>;
  let footer!: AnyElement;
  let slider!: React.ReactElement<React.SVGProps<SVGSVGElement>>;
  function Probe() {
    footer = Timeline({
      stepNs: '123456', onStepNs: noop, transportError: '', onTransportError: noop
    }) as unknown as AnyElement;
    const wrap = (footer.props.children as AnyElement[])[1];
    const track = (wrap.props.children as AnyElement[])[1];
    slider = (track.type as (p: Record<string, unknown>) => React.ReactElement<React.SVGProps<SVGSVGElement>>)(track.props);
    return slider;
  }
  renderToStaticMarkup(<StudioProvider studio={studio}><Probe/></StudioProvider>);

  // Playback buttons dispatch exact nanosecond step strings and play mode.
  const playbackRow = (footer.props.children as AnyElement[])[0];
  const buttons = playbackRow.props.children as AnyElement[];
  (buttons[0].props.onClick as () => void)();
  (buttons[1].props.onClick as () => void)();
  (buttons[2].props.onClick as () => void)();
  assert.deepEqual(steps, ['-123456', '123456']);
  assert.deepEqual(modes, ['REPLAY_PLAYING']);

  // ScrubTrack exposes human-readable aria-valuetext and handles Home/End/PageUp/PageDown.
  assert.equal(slider.props['aria-valuetext'], '0:02.500 of 0:10.000');
  const fireKey = (key: string) => {
    let prevented = false, stopped = false;
    slider.props.onKeyDown!({
      key,
      preventDefault() { prevented = true; },
      stopPropagation() { stopped = true; }
    } as unknown as React.KeyboardEvent<SVGSVGElement>);
    assert.ok(prevented && stopped);
  };
  fireKey('Home');
  fireKey('End');
  fireKey('PageUp');
  fireKey('PageDown');
  assert.deepEqual(sought, [
    LONG_START,
    LONG_END,
    (BigInt(LONG_CURSOR) + 1_000_000_000n).toString(),
    (BigInt(LONG_CURSOR) - 1_000_000_000n).toString()
  ]);
});

// Ticket #9 & #10: PrecisionDrawer Escape closes drawer without calling onSeek.
test('PrecisionDrawer Escape closes drawer and empty submit never moves cursor', () => {
  const sought: string[] = [];
  let closed = false;
  type AnyElement = React.ReactElement<Record<string, unknown>>;
  let drawer!: AnyElement;
  function Probe() {
    drawer = PrecisionDrawer({
      id: 'p-test',
      bounds: LONG_BOUNDS,
      cursorNs: LONG_CURSOR,
      canSeek: true,
      canStep: true,
      stepNs: DEFAULT_STEP_NS,
      onStepNs: noop,
      onSeek: t => { sought.push(t); },
      onClose: () => { closed = true; }
    }) as unknown as AnyElement;
    return drawer;
  }
  renderToStaticMarkup(<Probe/>);

  // Submitting empty form must never call onSeek.
  const seekCard = (drawer.props.children as AnyElement[])[0];
  const form = (seekCard.props.children as AnyElement[])[2];
  let prevented = false;
  (form.props.onSubmit as (e: {preventDefault(): void}) => void)({
    preventDefault() { prevented = true; }
  });
  assert.equal(prevented, true);
  assert.deepEqual(sought, []);

  // Pressing Escape calls onClose.
  let escPrevented = false, escStopped = false;
  (drawer.props.onKeyDown as (e: {key: string; preventDefault(): void; stopPropagation(): void}) => void)({
    key: 'Escape',
    preventDefault() { escPrevented = true; },
    stopPropagation() { escStopped = true; }
  });
  assert.ok(escPrevented && escStopped && closed);
});
