// Unit tests for `studio/shared/ws_client.ts` and `studio/shared/frc_fields.ts`
// using injected fake sockets and deterministic fake timers (zero wall-clock
// sleeps).

import assert from 'node:assert/strict';
import test from 'node:test';

import {
  buildFrcFieldPresets,
  DEFAULT_FRC_YEAR,
  fieldPresetDimensionsM,
  FRC_FIELD_PRESETS,
  getFrcFieldPreset,
  selectMatchingFrcYear,
} from '@shared/frc_fields';
import {
  assertWebSocketUrl,
  bytesFromWsData,
  DEFAULT_BACKOFF_FACTOR,
  DEFAULT_INITIAL_BACKOFF_MS,
  DEFAULT_MAX_BACKOFF_MS,
  DEFAULT_RECONNECT_MS,
  detachWebSocket,
  dispatchWsFrame,
  nextReconnectDelayMs,
  normalizeTelemetryWsUrl,
  ReconnectingWsClient,
  type WebSocketCloseEvent,
  type WebSocketLike,
  type WsTimerApi,
} from '@shared/ws_client';

class FakeWs implements WebSocketLike {
  binaryType = '';
  onopen: (() => void) | null = null;
  onclose: ((ev: WebSocketCloseEvent) => void) | null = null;
  onerror: (() => void) | null = null;
  onmessage: ((ev: {data: unknown}) => void) | null = null;
  closed = 0;
  readonly url: string;

  constructor(url: string) {
    this.url = url;
  }

  close(): void {
    this.closed++;
  }
}

interface ScheduledTimer {
  id: number;
  delayMs: number;
  fn: () => void;
  cancelled: boolean;
}

function createFakeTimers(): {
  api: WsTimerApi;
  scheduled: ScheduledTimer[];
  runNext: () => ScheduledTimer | null;
  pendingCount: () => number;
} {
  let nextId = 1;
  const scheduled: ScheduledTimer[] = [];
  const api: WsTimerApi = {
    schedule(fn, delayMs) {
      const entry: ScheduledTimer = {
        id: nextId++,
        delayMs,
        fn,
        cancelled: false,
      };
      scheduled.push(entry);
      return entry.id as unknown as ReturnType<typeof setTimeout>;
    },
    cancel(handle) {
      const id = handle as unknown as number;
      const found = scheduled.find(e => e.id === id);
      if (found) found.cancelled = true;
    },
  };
  return {
    api,
    scheduled,
    runNext() {
      const idx = scheduled.findIndex(e => !e.cancelled);
      if (idx === -1) return null;
      const entry = scheduled[idx];
      entry.cancelled = true;
      entry.fn();
      return entry;
    },
    pendingCount() {
      return scheduled.filter(e => !e.cancelled).length;
    },
  };
}

// REQ-OPS-23
test('assertWebSocketUrl and normalizeTelemetryWsUrl validate and normalize bridge URLs', () => {
  assert.equal(assertWebSocketUrl('ws://127.0.0.1:5800/telemetry').protocol, 'ws:');
  assert.equal(assertWebSocketUrl('wss://robot.local/telemetry').protocol, 'wss:');
  assert.throws(() => assertWebSocketUrl('http://127.0.0.1:5800/telemetry'), /Use ws:\/\/ or wss:\/\//);
  assert.throws(() => assertWebSocketUrl('not-a-url'));

  assert.equal(
    normalizeTelemetryWsUrl('  ws://10.0.0.2:5800/custom  '),
    'ws://10.0.0.2:5800/custom',
  );
  assert.equal(
    normalizeTelemetryWsUrl('wss://robot.local/telemetry'),
    'wss://robot.local/telemetry',
  );
  assert.equal(
    normalizeTelemetryWsUrl('http://10.0.0.2:5800/'),
    'ws://10.0.0.2:5800/telemetry',
  );
  assert.equal(
    normalizeTelemetryWsUrl('https://robot.local/'),
    'wss://robot.local/telemetry',
  );
  assert.equal(
    normalizeTelemetryWsUrl('10.0.0.2:5800'),
    'ws://10.0.0.2:5800/telemetry',
  );
  assert.equal(
    normalizeTelemetryWsUrl('10.0.0.2:5800/telemetry/'),
    'ws://10.0.0.2:5800/telemetry',
  );
});

// REQ-OPS-23
test('nextReconnectDelayMs computes bounded backoff and rejects non-finite or invalid inputs', () => {
  assert.equal(
    nextReconnectDelayMs(DEFAULT_INITIAL_BACKOFF_MS, DEFAULT_MAX_BACKOFF_MS, DEFAULT_BACKOFF_FACTOR),
    900,
  );
  assert.equal(nextReconnectDelayMs(900, DEFAULT_MAX_BACKOFF_MS, 1.8), 1620);
  assert.equal(nextReconnectDelayMs(4000, DEFAULT_MAX_BACKOFF_MS, 1.8), DEFAULT_MAX_BACKOFF_MS);
  assert.equal(nextReconnectDelayMs(DEFAULT_RECONNECT_MS, DEFAULT_RECONNECT_MS, 1), DEFAULT_RECONNECT_MS);

  assert.throws(() => nextReconnectDelayMs(Number.NaN, 5000), RangeError);
  assert.throws(() => nextReconnectDelayMs(500, Number.POSITIVE_INFINITY), RangeError);
  assert.throws(() => nextReconnectDelayMs(-1, 5000), RangeError);
  assert.throws(() => nextReconnectDelayMs(500, 5000, 0.5), RangeError);
  assert.throws(() => nextReconnectDelayMs(500, 5000, Number.NaN), RangeError);
});

// REQ-OPS-36
test('bytesFromWsData, dispatchWsFrame, and detachWebSocket route frames and clear handlers cleanly', () => {
  const backing = new Uint8Array([10, 20, 30, 40, 50]);
  const sub = backing.subarray(1, 4);
  const view = new DataView(backing.buffer, 2, 2);

  assert.deepEqual([...bytesFromWsData(backing.buffer)!], [10, 20, 30, 40, 50]);
  assert.deepEqual([...bytesFromWsData(sub)!], [20, 30, 40]);
  assert.deepEqual([...bytesFromWsData(view)!], [30, 40]);
  assert.equal(bytesFromWsData('text'), null);
  assert.equal(bytesFromWsData(null), null);

  const seen: string[] = [];
  dispatchWsFrame('hello', {
    onText: t => seen.push(`text:${t}`),
    onBinary: () => seen.push('bin'),
    onUnknown: () => seen.push('unknown'),
  });
  dispatchWsFrame(sub, {
    onText: () => seen.push('text'),
    onBinary: b => seen.push(`bin:${[...b].join(',')}`),
    onUnknown: () => seen.push('unknown'),
  });
  dispatchWsFrame({unexpected: true}, {
    onText: () => seen.push('text'),
    onBinary: () => seen.push('bin'),
    onUnknown: () => seen.push('unknown'),
  });
  assert.deepEqual(seen, ['text:hello', 'bin:20,30,40', 'unknown']);

  const sock = new FakeWs('ws://127.0.0.1:5800/telemetry');
  sock.onopen = () => {};
  sock.onmessage = () => {};
  sock.onclose = () => {};
  sock.onerror = () => {};
  detachWebSocket(sock);
  assert.equal(sock.onopen, null);
  assert.equal(sock.onmessage, null);
  assert.equal(sock.onclose, null);
  assert.equal(sock.onerror, null);
  assert.equal(sock.closed, 1);

  // Detaching a throwing or null socket never throws.
  detachWebSocket(null);
  detachWebSocket(undefined);
  detachWebSocket({
    onopen: () => {},
    onmessage: () => {},
    onclose: () => {},
    onerror: () => {},
    close() {
      throw new Error('already closed');
    },
  });
});

// REQ-OPS-23, REQ-SAFE-35
test('ReconnectingWsClient applies exponential backoff, resets on open, isolates stale sockets, and cancels on close', () => {
  const timers = createFakeTimers();
  const sockets: FakeWs[] = [];
  const events: string[] = [];

  const client = new ReconnectingWsClient({
    wsFactory: url => {
      const s = new FakeWs(url);
      sockets.push(s);
      return s;
    },
    timers: timers.api,
    initialBackoffMs: 500,
    maxBackoffMs: 1200,
    backoffFactor: 1.8,
    onConnecting: url => events.push(`connecting:${url}`),
    onOpen: () => events.push('open'),
    onText: text => events.push(`text:${text}`),
    onBinary: bytes => events.push(`bin:${bytes.length}`),
    onUnknownFrame: () => events.push('unknown'),
    onError: () => events.push('error'),
    onClose: ev => events.push(`close:${ev.code ?? 0}`),
  });

  client.connect('ws://127.0.0.1:5800/telemetry');
  assert.equal(sockets.length, 1);
  assert.equal(sockets[0].binaryType, 'arraybuffer');
  assert.equal(client.isWantedOpen(), true);

  // First close schedules 500 ms reconnect.
  sockets[0].onclose?.({code: 1006});
  assert.equal(timers.pendingCount(), 1);
  const t1 = timers.runNext();
  assert.equal(t1?.delayMs, 500);
  assert.equal(sockets.length, 2);

  // Second consecutive close backs off to 900 ms.
  sockets[1].onclose?.({code: 1006});
  const t2 = timers.runNext();
  assert.equal(t2?.delayMs, 900);
  assert.equal(sockets.length, 3);

  // Third consecutive close caps at 1200 ms.
  sockets[2].onclose?.({code: 1006});
  const t3 = timers.runNext();
  assert.equal(t3?.delayMs, 1200);
  assert.equal(sockets.length, 4);

  // Successful open resets backoff to initialBackoffMs (500 ms).
  sockets[3].onopen?.();
  sockets[3].onmessage?.({data: '{"ok":true}'});
  sockets[3].onmessage?.({data: new Uint8Array([1, 2, 3]).buffer});
  sockets[3].onmessage?.({data: 42});

  // Late events from superseded socket 0 must be completely ignored.
  sockets[0].onmessage?.({data: 'stale'});
  sockets[0].onerror?.();
  sockets[0].onclose?.({code: 1000});

  sockets[3].onclose?.({code: 1001});
  assert.equal(timers.pendingCount(), 1);
  assert.equal(timers.scheduled.at(-1)?.delayMs, 500);

  // Clean close cancels pending reconnect timer and prevents any future attempt.
  client.close();
  assert.equal(client.isWantedOpen(), false);
  assert.equal(timers.pendingCount(), 0);
  assert.equal(timers.runNext(), null);
  assert.equal(sockets.length, 4);

  assert.deepEqual(events, [
    'connecting:ws://127.0.0.1:5800/telemetry',
    'close:1006',
    'connecting:ws://127.0.0.1:5800/telemetry',
    'close:1006',
    'connecting:ws://127.0.0.1:5800/telemetry',
    'close:1006',
    'connecting:ws://127.0.0.1:5800/telemetry',
    'open',
    'text:{"ok":true}',
    'bin:3',
    'unknown',
    'close:1001',
  ]);
});

// REQ-OPS-23
test('ReconnectingWsClient honors reconnectOnConstructError and rejects invalid backoff config', () => {
  assert.throws(
    () => new ReconnectingWsClient({initialBackoffMs: -10}),
    RangeError,
  );
  assert.throws(
    () => new ReconnectingWsClient({initialBackoffMs: 1000, maxBackoffMs: 500}),
    RangeError,
  );
  assert.throws(
    () => new ReconnectingWsClient({backoffFactor: 0.9}),
    RangeError,
  );

  const timersRetry = createFakeTimers();
  let attempts = 0;
  let constructErrors = 0;
  const retrying = new ReconnectingWsClient({
    wsFactory: () => {
      attempts++;
      throw new Error('ECONNREFUSED');
    },
    timers: timersRetry.api,
    initialBackoffMs: 250,
    maxBackoffMs: 1000,
    reconnectOnConstructError: true,
    onConstructError: () => constructErrors++,
  });
  retrying.connect('ws://127.0.0.1:5800/telemetry');
  assert.equal(attempts, 1);
  assert.equal(constructErrors, 1);
  assert.equal(timersRetry.pendingCount(), 1);
  timersRetry.runNext();
  assert.equal(attempts, 2);
  retrying.close();

  const timersNoRetry = createFakeTimers();
  let noRetryErrors = 0;
  const noRetry = new ReconnectingWsClient({
    wsFactory: () => {
      throw new Error('blocked');
    },
    timers: timersNoRetry.api,
    reconnectOnConstructError: false,
    onConstructError: () => noRetryErrors++,
  });
  noRetry.connect('ws://127.0.0.1:5800/telemetry');
  assert.equal(noRetryErrors, 1);
  assert.equal(timersNoRetry.pendingCount(), 0);
  noRetry.close();
});

// REQ-OPS-23
test('shared frc_fields catalog exposes presets, computes dimensions, and handles non-finite inputs', () => {
  assert.ok(FRC_FIELD_PRESETS.length >= 1);
  assert.equal(DEFAULT_FRC_YEAR, FRC_FIELD_PRESETS[0].year);

  const customBase = buildFrcFieldPresets('/assets/fields/');
  assert.equal(customBase.length, FRC_FIELD_PRESETS.length);
  assert.ok(customBase[0].url.startsWith('/assets/fields/'));

  const preset = getFrcFieldPreset(DEFAULT_FRC_YEAR);
  assert.ok(preset !== null);
  const dims = fieldPresetDimensionsM(preset);
  assert.ok(Number.isFinite(dims.length_m) && dims.length_m > 10);
  assert.ok(Number.isFinite(dims.width_m) && dims.width_m > 5);
  assert.equal(selectMatchingFrcYear(dims), DEFAULT_FRC_YEAR);
  assert.equal(selectMatchingFrcYear({length_m: Number.NaN, width_m: 8}), DEFAULT_FRC_YEAR);

  assert.throws(
    () =>
      fieldPresetDimensionsM({
        ...preset,
        pixels_per_m: 0,
      }),
    RangeError,
  );
  assert.throws(
    () =>
      fieldPresetDimensionsM({
        ...preset,
        width_px: Number.NaN,
      }),
    RangeError,
  );
});
