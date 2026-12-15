// Studio data-layer behaviour under react-dom/server (no DOM): status and
// freshness rendering, and the worker client's failure, timeout, flow-control
// and replacement handling against a fake worker port.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {
  channelFreshness,
  deriveSourceState,
  usePieces
} from '../src/data/hooks';
import {AlertLevel} from '../src/data/alerts';
import {RecordedSource} from '../src/data/recorded';
import {createStaticStudio, createWorkerStudio, StudioProvider, WORKER_SILENT_MS} from '../src/data/studio';
import type {PlaybackState} from '../src/data/types';
import {StatusStrip} from '../src/shell/StatusStrip';
import {Sparkline} from '../src/ui/Sparkline';
import {readingClock, sampleStale, STALE_AFTER_NS} from '../src/data/freshness';
import {WorkerClient, WorkerRpcError, type WorkerPort} from '../src/data/worker-client';
import {WorkerUpdateStream, UPDATE_CAPACITY} from '../src/data/worker-stream';
import {demoSystemGraph} from '../src/demo';
import {parseSystemGraph} from '../src/system';
import {FreshnessNotice} from '../src/ui/FreshnessNotice';

const DS = 'hw/state/driver_station/';

function snap(seq: number, ts: string, channels: Record<string, number>): Snapshot {
  return {
    stream_id: 'a',
    sequence_id: String(seq),
    timestamp_ns: ts,
    dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels,
    units: {},
    labels: {}
  };
}

test('status strip keeps unknown enabled state free of fault or healthy tones', () => {
  for (const enabled of [null, false, true]) {
    const studio = createStaticStudio({frames: [
      snap(0, '1', enabled === null ? {} : {[DS + 'enabled']: Number(enabled)})
    ]});
    const html = renderToStaticMarkup(
      <StudioProvider studio={studio}><StatusStrip/></StudioProvider>);
    const classes = /class="([^"]*)"><small>Enabled<\/small>/.exec(html)![1].split(' ');
    assert.equal(classes.includes('unknown'), enabled === null);
    assert.equal(classes.includes('warn'), enabled === false);
    assert.equal(classes.includes('ok'), enabled === true);
  }
});

test('sparkline leaves non-finite gaps disconnected between finite runs', () => {
  const html = renderToStaticMarkup(
    <Sparkline values={[0, 1, NaN, 2, 3, Infinity, 4, 5]} width={74} height={24}/>);
  const runs = [...html.matchAll(/points="([^"]*)"/g)].map(match =>
    match[1].split(' ').map(point => Number(point.split(',')[0])));
  assert.deepEqual(runs, [[2, 12], [32, 42], [62, 72]]);
  assert.equal((renderToStaticMarkup(<Sparkline values={[NaN, Infinity]}/>)
    .match(/<polyline/g) ?? []).length, 0);
});

test('freshness uses each channel sample and the session clock at the exact boundary', () => {
  assert.equal(sampleStale('42', String(42n + STALE_AFTER_NS - 1n)), false);
  assert.equal(sampleStale('42', String(42n + STALE_AFTER_NS)), true);
  assert.equal(sampleStale(null, '42'), true);
  const studio = createStaticStudio({
    frames: [snap(1, '0', {slow: 12}), snap(2, '1000000000', {fast: 99})],
    playback: {connection: 'live', clock_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(<StudioProvider studio={studio}><FreshnessNotice/></StudioProvider>);
  assert.match(html, /slow: 12/);
  assert.doesNotMatch(html, /fast: 99/);
});

test('an unknown session clock leaves no reading current, even at the cursor', () => {
  // The worker posts clock_ns: null when the newest live sample's age is
  // unknown (the bridge's connect-time dictionary). Falling back to the cursor
  // would make that sample zero seconds old.
  const studio = createStaticStudio({
    frames: [snap(1, '5000000000', {fast: 99})],
    playback: {connection: 'live', mode: 'LIVE_STREAMING', clock_ns: null}
  });
  const html = renderToStaticMarkup(<StudioProvider studio={studio}><FreshnessNotice/></StudioProvider>);
  assert.match(html, /fast: 99/);
});

function fakeWorker(): WorkerPort {
  return {onmessage: null, onerror: null, onmessageerror: null,
    postMessage() {}, terminate() {}};
}

test('worker errors reject every pending RPC and permit replacement', async () => {
  for (const kind of ['error', 'messageerror', 'terminated'] as const) {
    let port = fakeWorker();
    const failures: WorkerRpcError[] = [];
    const client = new WorkerClient(() => (port = fakeWorker()), () => {}, error => failures.push(error));
    const calls = [client.rpc('one', {}), client.rpc('two', {})];
    const rejected = calls.map(call => assert.rejects(call, WorkerRpcError));
    if (kind === 'error')
      port.onerror?.call(port as Worker, {message: 'crash', preventDefault() {}} as ErrorEvent);
    else if (kind === 'messageerror')
      port.onmessageerror?.call(port as Worker, {} as MessageEvent);
    else client.fail(new WorkerRpcError('terminated', 'worker stopped'));
    await Promise.all(rejected);
    assert.equal(failures.length, 1);
    client.restart();
    const response = client.rpc('recovered', {});
    port.onmessage?.call(port as Worker, {data: {type: 'rpc', id: 3, response: 7}} as MessageEvent);
    assert.equal(await response, 7);
    client.fail(new WorkerRpcError('terminated', 'test cleanup'));
  }
});

// A worker studio over a fake port, with the silence watchdog's clock and
// check in the test's hands. `deliver` posts one acknowledged batch.
function workerStudio() {
  let port = fakeWorker();
  let now = 0;
  let check = () => {};
  const studio = createWorkerStudio(() => (port = fakeWorker()),
                                    {now: () => now, watch: fn => { check = fn; }});
  const deliver = (...messages: object[]) => port.onmessage?.call(
      port as Worker, {data: {type: 'updates', messages, dropped: 0, coalesced: 0}} as MessageEvent);
  const playback = (state: Partial<PlaybackState>) => ({type: 'playback', state: {
    mode: 'LIVE_STREAMING', cursor_ns: '5000000000', clock_ns: '5000000001',
    bounds: {start: '5000000000', end: '5000000000'},
    stats: {skipped: 0, late: 0, invalid: 0}, status: 'WebSocket connected',
    connection: 'live', ...state
  }});
  const current = () => !sampleStale(
      studio.store.channelSample('fast', studio.playback.cursor_ns)?.timestamp_ns ?? null,
      readingClock(studio.playback));
  return {
    studio, deliver, playback, current,
    crash: () => port.onerror?.call(port as Worker, {message: 'crash', preventDefault() {}} as ErrorEvent),
    elapse: (ms: number) => {
      now += ms;
      check();
    }
  };
}
const graphMessage = {type: 'system', graph: parseSystemGraph(demoSystemGraph(0n)), stale: false,
                      rates: {}, error: '', declared: null, declaredError: ''};

test('a failed worker leaves no live reading current and the graph stale', () => {
  const w = workerStudio();
  w.deliver({type: 'frames', reset: true, frames: [snap(1, '5000000000', {fast: 99})]},
            w.playback({}), graphMessage);
  assert.equal(w.current(), true);
  assert.equal(w.studio.system.stale, false);
  w.crash();
  assert.equal(w.studio.playback.connection, 'error');
  assert.equal(w.current(), false, 'the frozen clock no longer says "now"');
  assert.equal(w.studio.system.stale, true);
  assert.equal(w.studio.store.channelValue('fast'), 99, 'the reading stays inspectable');
});

test('a silent worker leaves no live reading current until it speaks again', () => {
  const w = workerStudio();
  w.deliver({type: 'frames', reset: true, frames: [snap(1, '5000000000', {fast: 99})]},
            w.playback({}), graphMessage);
  w.elapse(WORKER_SILENT_MS - 1);
  assert.equal(w.current(), true);
  assert.equal(w.studio.system.stale, false);
  w.elapse(1);
  assert.equal(w.current(), false);
  assert.equal(w.studio.system.stale, true);
  // The worker resumes: its own clock and graph freshness apply again.
  w.deliver(w.playback({}), graphMessage);
  assert.equal(w.current(), true);
  assert.equal(w.studio.system.stale, false);
  w.crash();
});

test('paused history keeps its cursor clock when the worker fails', () => {
  const w = workerStudio();
  w.deliver({type: 'frames', reset: true, frames: [snap(1, '5000000000', {fast: 99})]},
            w.playback({mode: 'PAUSED', clock_ns: '5000000000'}));
  assert.equal(w.current(), true);
  w.elapse(WORKER_SILENT_MS);
  assert.equal(w.current(), true, 'a paused view is judged at its cursor, not wall time');
  w.crash();
  assert.equal(w.current(), true);
  assert.equal(w.studio.playback.clock_ns, '5000000000');
});

test('worker RPC timeout rejects all callers rather than hanging', async () => {
  const client = new WorkerClient(fakeWorker, () => {}, () => {}, 5);
  await assert.rejects(client.rpc('stuck', {}), error => error instanceof WorkerRpcError && error.code === 'timeout');
});

test('worker update flood has one batch in flight and bounded retained history', () => {
  const sent: object[] = [];
  const stream = new WorkerUpdateStream(message => sent.push(message));
  stream.push({type: 'playback', state: 0});
  stream.flush();
  for (let i = 0; i < UPDATE_CAPACITY + 10; i++) {
    stream.push({type: 'frames', frames: [snap(i, String(i), {value: i})]});
    stream.push({type: 'playback', state: i});
    stream.flush();
  }
  assert.equal(sent.length, 1);
  assert.equal(stream.dropped, 10);
  assert.equal(stream.coalesced, UPDATE_CAPACITY + 9);
  stream.ack();
  stream.flush();
  const batch = sent[1] as {messages: {frames?: Snapshot[]; state?: number}[]};
  assert.equal(batch.messages[0].frames?.length, 2000);
  assert.equal(batch.messages[0].frames?.[0].sequence_id, '10');
  assert.equal(batch.messages[1].state, UPDATE_CAPACITY + 9);
});

test('heartbeat detects silent worker termination and rejects outstanding RPCs', async t => {
  t.mock.timers.enable({apis: ['Date', 'setInterval'], now: 0});
  const client = new WorkerClient(fakeWorker, () => {}, () => {});
  const rejected = assert.rejects(client.rpc('pending', {}), error =>
    error instanceof WorkerRpcError && error.code === 'terminated');
  t.mock.timers.tick(10000);
  await rejected;
});

test('callbacks and scheduled credits from a failed worker cannot affect its replacement', () => {
  const ports: WorkerPort[] = [];
  const posts: object[][] = [];
  const client = new WorkerClient(() => {
    const messages: object[] = [];
    const port = {...fakeWorker(), postMessage: (message: object) => { messages.push(message); }};
    ports.push(port);
    posts.push(messages);
    return port;
  }, () => {}, () => {});
  const oldError = ports[0].onerror!;
  const oldAck = client.acknowledger();
  client.fail(new WorkerRpcError('crashed', 'first worker'));
  client.restart();
  oldError.call(ports[0] as Worker, {message: 'late error', preventDefault() {}} as ErrorEvent);
  oldAck();
  assert.equal(posts[1].length, 0);
  client.acknowledger()();
  assert.deepEqual(posts[1], [{type: 'ack'}]);
  client.fail(new WorkerRpcError('terminated', 'test cleanup'));
});

// REQ-OPS-23: an exception while processing a worker batch must still schedule
// the ack so WorkerUpdateStream never deadlocks permanently.
test('createWorkerStudio still acknowledges batches when a handler throws', t => {
  t.mock.timers.enable({apis: ['setTimeout']});
  const posted: object[] = [];
  let port: WorkerPort = fakeWorker();
  createWorkerStudio(
      () => (port = {...fakeWorker(), postMessage: (m: object) => { posted.push(m); }}),
      {now: () => 0, watch: () => {}});
  // A frame with an unparseable timestamp_ns throws inside store.ingest.
  assert.throws(() => port.onmessage?.call(port as Worker, {
    data: {
      type: 'updates',
      messages: [{type: 'frames', reset: true, frames: [snap(1, 'not-a-bigint', {a: 1})]}],
      dropped: 0, coalesced: 0
    }
  } as MessageEvent));
  t.mock.timers.tick(0);
  assert.deepEqual(posted, [{type: 'ack'}]);
  port.onerror?.call(port as Worker, {message: 'cleanup', preventDefault() {}} as ErrorEvent);
});

// REQ-OPS-23: WorkerUpdateStream clears inFlight if send() throws.
test('WorkerUpdateStream recovers if send throws during flush', () => {
  let calls = 0;
  const sent: object[] = [];
  const stream = new WorkerUpdateStream(message => {
    calls++;
    if (calls === 1) throw new Error('clone failed');
    sent.push(message);
  });
  stream.push({type: 'playback', state: 1});
  assert.throws(() => stream.flush(), /clone failed/);
  stream.push({type: 'playback', state: 2});
  stream.flush();
  assert.equal(sent.length, 1);
});

// REQ-OPS-23: when a tab is hidden, requestAnimationFrame is paused by the
// browser, so ack must fall back to a timer instead of stalling forever.
test('createWorkerStudio acknowledges via timer when document is hidden and rAF is paused', t => {
  t.mock.timers.enable({apis: ['setTimeout']});
  const rafQueue: FrameRequestCallback[] = [];
  const origRaf = globalThis.requestAnimationFrame;
  const origDoc = Object.getOwnPropertyDescriptor(globalThis, 'document');
  globalThis.requestAnimationFrame = ((cb: FrameRequestCallback) => {
    rafQueue.push(cb);
    return rafQueue.length;
  }) as typeof requestAnimationFrame;
  Object.defineProperty(globalThis, 'document', {
    value: {hidden: true}, configurable: true, writable: true
  });
  let port: WorkerPort = fakeWorker();
  try {
    const posted: object[] = [];
    createWorkerStudio(
        () => (port = {...fakeWorker(), postMessage: (m: object) => { posted.push(m); }}),
        {now: () => 0, watch: () => {}});
    port.onmessage?.call(port as Worker, {
      data: {type: 'updates', messages: [], dropped: 0, coalesced: 0}
    } as MessageEvent);
    // rAF never fires while hidden; timer tick must deliver the ack.
    t.mock.timers.tick(0);
    assert.deepEqual(posted, [{type: 'ack'}]);
  } finally {
    port.onerror?.call(port as Worker, {message: 'cleanup', preventDefault() {}} as ErrorEvent);
    globalThis.requestAnimationFrame = origRaf;
    if (origDoc) Object.defineProperty(globalThis, 'document', origDoc);
    else delete (globalThis as Record<string, unknown>).document;
  }
});

// REQ-OPS-37: createWorkerStudio installs worker-computed alert latches into
// TelemetryStore with stable references across non-alert batches, and resets
// them cleanly when a new session's reset frames arrive.
test('createWorkerStudio applies worker alert latches and resets them on reset frames', () => {
  const w = workerStudio();
  const latch = {
    matchStart_ns: '3000000',
    matchKey: '2:2',
    alerts: [{
      channel: 'hw/status/alert_error_link_lost',
      level: 3,
      owner: 'hw',
      text: 'link lost',
      first_ns: '4000000',
      last_ns: '4000000',
      count: 1,
      active: false
    }]
  };
  w.deliver({type: 'frames', reset: false, frames: [snap(50, '50000000', {fast: 1})]},
            {type: 'alerts', latch});
  assert.strictEqual(w.studio.source.alertLatch(), latch);
  // Subsequent frame batches without a new alerts message preserve the latch reference.
  w.deliver({type: 'frames', reset: false, frames: [snap(51, '51000000', {fast: 2})]});
  assert.strictEqual(w.studio.source.alertLatch(), latch);
  // A reset clears the prior worker latch.
  w.deliver({type: 'frames', reset: true, frames: []});
  assert.deepEqual(w.studio.source.alertLatch()?.alerts, []);
  w.crash();
});

// REQ-DEV-43: a recorded session shows no game pieces, even while the live
// bridge is still delivering them: the viewport's pieces are the running
// session's, never laid over a session recorded at another time.
test('a studio_review session open over live pieces shows none, and closing it shows them again', () => {
  const studio = createStaticStudio();
  studio.pieces = {
    count: 1, radius_m: 0.075, sample_time_ns: '5',
    positions: new Float32Array([1, 2, 0.075]), in_play: new Uint8Array([1])
  };
  function Pieces() {
    const pieces = usePieces();
    return <b>{pieces ? `pieces ${pieces.count}` : 'no pieces'}</b>;
  }
  const render = () => renderToStaticMarkup(
    <StudioProvider studio={studio}><Pieces/></StudioProvider>);
  assert.equal(render(), '<b>pieces 1</b>');
  const recorded = new RecordedSource(
      'http://review.test', 's1', [],
      {start_ns: '0', end_ns: '1000000000', origin_wall_ns: '0',
       max_series_values: 1024, max_series_channels: 16, gaps: []},
      async () => new Response('not found', {status: 404}),
      {now: () => 0, every: () => () => {}});
  studio.openRecorded(recorded);
  assert.equal(render(), '<b>no pieces</b>');
  studio.closeRecorded();
  assert.equal(render(), '<b>pieces 1</b>');
});

// REQ-OPS-23 (Tickets #1, #2, #7): 4-state freshness (waiting / absent /
// current / stale with age), single waiting message on startup, actual zero
// values, stopped stream -> fresh recovery, restart, source switching, and
// diagnostics tucked away in StatusStrip when healthy.
test('channelFreshness distinguishes waiting, absent, current (including 0), and stale with age across stream lifecycle', () => {
  // 1. Disconnected startup: waiting, never stale; StatusStrip shows one waiting message.
  const idle = createStaticStudio({
    playback: {mode: 'LIVE_STREAMING', connection: 'idle', status: 'Disconnected',
               cursor_ns: null, bounds: null}
  });
  assert.equal(channelFreshness(idle.source, 'hw/status/battery_v').state, 'waiting');
  const idleStrip = renderToStaticMarkup(<StudioProvider studio={idle}><StatusStrip/></StudioProvider>);
  assert.match(idleStrip, /Waiting for telemetry/);
  assert.doesNotMatch(idleStrip, /STALE/);

  // 2. Demo source: channels missing from dictionary are 'absent', never 'stale';
  // actual 0 value is 'current'.
  const demo = createStaticStudio({
    frames: [snap(1, '2000000000', {'hw/state/driver_station/enabled': 0})],
    playback: {mode: 'LIVE_STREAMING', connection: 'demo', status: 'Simulated demo',
               cursor_ns: '2000000000', clock_ns: '2000000000'}
  });
  assert.equal(channelFreshness(demo.source, 'hw/status/battery_v').state, 'absent');
  assert.equal(channelFreshness(demo.source, 'hw/state/driver_station/enabled').state, 'current');
  const demoStrip = renderToStaticMarkup(<StudioProvider studio={demo}><StatusStrip/></StudioProvider>);
  assert.doesNotMatch(demoStrip, /STALE/);

  // 3. Stopped stream warns with exact age and clears on fresh samples & producer restart.
  const w = workerStudio();
  w.deliver(
      {type: 'frames', reset: true, frames: [
        {...snap(1, '5000000000', {
          'hw/status/battery_v': 0,
          'hw/status/state_age_us': 0,
          'hw/status/alert_error_link_lost': 0
        }), alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}}
      ]},
      w.playback({cursor_ns: '5000000000', clock_ns: '5000000000'}));
  assert.deepEqual(channelFreshness(w.studio.source, 'hw/status/battery_v'),
                   {state: 'current', sample_ns: '5000000000', age_ns: 0n});
  let notice = renderToStaticMarkup(
      <StudioProvider studio={w.studio}><FreshnessNotice/></StudioProvider>);
  assert.equal(notice, '');

  // Stream stalls for 1.5 s: warning with age appears.
  w.deliver(w.playback({cursor_ns: '5000000000', clock_ns: '6500000000'}));
  const staleReading = channelFreshness(w.studio.source, 'hw/status/battery_v');
  assert.equal(staleReading.state, 'stale');
  assert.equal(staleReading.age_ns, 1_500_000_000n);
  notice = renderToStaticMarkup(
      <StudioProvider studio={w.studio}><FreshnessNotice/></StudioProvider>);
  assert.match(notice, /STALE · 3 channels · up to 1\.50 s old/);
  assert.match(notice, /1\.50 s old/);

  // Producer restarts (new stream_id 'b') and sends fresh samples: warning clears.
  w.deliver(
      {type: 'frames', reset: false, frames: [{
        ...snap(1, '6600000000', {
          'hw/status/battery_v': 12.3,
          'hw/status/state_age_us': 4000,
          'hw/status/alert_error_link_lost': 0
        }),
        stream_id: 'b',
        alerts: {'hw/status/alert_error_link_lost': AlertLevel.Error}
      }]},
      w.playback({cursor_ns: '6600000000', clock_ns: '6600000000'}));
  assert.equal(channelFreshness(w.studio.source, 'hw/status/battery_v').state, 'current');
  notice = renderToStaticMarkup(
      <StudioProvider studio={w.studio}><FreshnessNotice/></StudioProvider>);
  assert.equal(notice, '');

  // Switching sources to a RecordedSource with a declared channel that has no
  // sample yet reports 'waiting' (never 'stale') and 'absent' for undeclared channels.
  const recorded = new RecordedSource(
      'http://review.test', 's2',
      [{name: 'hw/status/battery_v', unit: 'V', labels: []}],
      {start_ns: '0', end_ns: '1000000000', origin_wall_ns: '0',
       max_series_values: 1024, max_series_channels: 16, gaps: []},
      async () => new Response('not found', {status: 404}),
      {now: () => 0, every: () => () => {}});
  w.studio.openRecorded(recorded);
  assert.equal(channelFreshness(w.studio.source, 'hw/status/battery_v').state, 'waiting');
  assert.equal(channelFreshness(w.studio.source, 'hw/status/brownout').state, 'absent');
  w.studio.closeRecorded();
  w.crash();
});

// REQ-OPS-23 (Tickets #1, #7): StatusStrip puts robot condition first, moves
// healthy UI update counters into collapsed diagnostics, and surfaces drops.
test('StatusStrip leads with robot condition and collapses healthy UI update counters', () => {
  const baseFrame = snap(1, '5000000000', {
    'hw/state/driver_station/connected': 1,
    'hw/state/driver_station/enabled': 1,
    'hw/state/driver_station/teleop': 1,
    'hw/status/battery_v': 12.4,
    'hw/status/state_age_us': 5000
  });
  const healthyStudio = createStaticStudio({
    frames: [baseFrame],
    playback: {
      connection: 'live', mode: 'LIVE_STREAMING',
      cursor_ns: '5000000000', clock_ns: '5000000000'
    }
  });
  healthyStudio.playback = {...healthyStudio.playback, updates: {dropped: 0, coalesced: 0}};
  const healthyStrip = renderToStaticMarkup(
      <StudioProvider studio={healthyStudio}><StatusStrip/></StudioProvider>);
  const dsPos = healthyStrip.indexOf('<small>DS</small>');
  const enabledPos = healthyStrip.indexOf('<small>Enabled</small>');
  const batteryPos = healthyStrip.indexOf('<small>Battery</small>');
  const linkPos = healthyStrip.indexOf('<small>Link age</small>');
  const alertsPos = healthyStrip.indexOf('<small>Alerts</small>');
  const diagPos = healthyStrip.indexOf('Diagnostics');
  assert.ok(dsPos >= 0 && dsPos < enabledPos && enabledPos < batteryPos &&
            batteryPos < linkPos && linkPos < alertsPos && alertsPos < diagPos,
            'condition items precede collapsed diagnostics');
  assert.match(healthyStrip, /<details class="status-diag-details">/);

  const degradedStudio = createStaticStudio({
    frames: [baseFrame],
    playback: {
      connection: 'live', mode: 'LIVE_STREAMING',
      cursor_ns: '5000000000', clock_ns: '5000000000'
    }
  });
  degradedStudio.playback = {...degradedStudio.playback, updates: {dropped: 4, coalesced: 2}};
  const degradedStrip = renderToStaticMarkup(
      <StudioProvider studio={degradedStudio}><StatusStrip/></StudioProvider>);
  assert.match(degradedStrip, /<small>UI updates<\/small><b>4 dropped · 2 coalesced<\/b>/);
  assert.ok(degradedStrip.indexOf('<small>DS</small>') <
            degradedStrip.indexOf('<small>UI updates</small>'));
});

// REQ-OPS-23 (Ticket #1): deriveSourceState separates disconnected, demo, live,
// lost connection, imported log, and recorded states unambiguously.
test('deriveSourceState never marks disconnected or demo as active live streaming', () => {
  const base: PlaybackState = {
    mode: 'LIVE_STREAMING', cursor_ns: null, bounds: null,
    stats: {skipped: 0, late: 0, invalid: 0}, status: 'Disconnected', connection: 'idle'
  };
  const idle = deriveSourceState(base, 'live');
  assert.equal(idle.kind, 'disconnected');
  assert.equal(idle.isLiveActive, false);
  assert.equal(idle.isPlaying, false);
  assert.equal(idle.canPlayPause, false);
  assert.equal(idle.canGoLive, false);

  const demo = deriveSourceState({
    ...base, connection: 'demo', status: 'Simulated demo',
    cursor_ns: '100', bounds: {start: '0', end: '100'}
  }, 'live');
  assert.equal(demo.kind, 'demo');
  assert.equal(demo.isSimulated, true);
  assert.equal(demo.isLiveActive, false);
  assert.equal(demo.canGoLive, false);
  assert.equal(demo.isPlaying, true);

  const live = deriveSourceState({
    ...base, connection: 'live', status: 'Connected',
    cursor_ns: '100', bounds: {start: '0', end: '100'}
  }, 'live');
  assert.equal(live.kind, 'live');
  assert.equal(live.isLiveActive, true);
  assert.equal(live.canGoLive, true);

  const lost = deriveSourceState({
    ...base, connection: 'connecting', status: 'Reconnecting',
    cursor_ns: '100', bounds: {start: '0', end: '100'}
  }, 'live');
  assert.equal(lost.kind, 'lost');
  assert.equal(lost.isLost, true);
  assert.equal(lost.isLiveActive, false);
  assert.equal(lost.isPlaying, false);
  assert.equal(lost.canPlayPause, true);

  const recorded = deriveSourceState({
    ...base, mode: 'PAUSED', connection: 'replay', status: 'Recorded',
    cursor_ns: '100', bounds: {start: '0', end: '100'}
  }, 'recorded');
  assert.equal(recorded.kind, 'recorded');
  assert.equal(recorded.canExport, false);
  assert.equal(recorded.isLiveActive, false);
});

// REQ-OPS-23, REQ-OPS-37 (Tickets #2, #7): against real decoded demoPacket
// frames, absent hardware channels are never marked STALE, while supported
// demo alert channels honestly report active and zero counts.
test('decoded Demo stream produces zero STALE badges and honest alert counts in StatusStrip', async () => {
  const {TelemetryDecoder} = await import('../src/core');
  const {demoPacket} = await import('../src/demo');
  const dec = new TelemetryDecoder();
  const s0 = dec.decode(demoPacket(0n));
  // Tick 300 is in autonomous with no active alerts (all 3 demo alerts = 0).
  const s300 = dec.decode(demoPacket(300n));
  assert.ok(s0 && s300);

  const demo0 = createStaticStudio({
    frames: [s0],
    playback: {
      connection: 'demo', mode: 'LIVE_STREAMING', status: 'Simulated demo',
      cursor_ns: s0.timestamp_ns, clock_ns: s0.timestamp_ns
    }
  });
  const html0 = renderToStaticMarkup(<StudioProvider studio={demo0}><StatusStrip/></StudioProvider>);
  assert.doesNotMatch(html0, /STALE/);
  assert.match(html0, /<small>Alerts<\/small><b>1 active<\/b>/);

  const demo300 = createStaticStudio({
    frames: [s0, s300],
    playback: {
      connection: 'demo', mode: 'LIVE_STREAMING', status: 'Simulated demo',
      cursor_ns: s300.timestamp_ns, clock_ns: s300.timestamp_ns
    }
  });
  const html300 = renderToStaticMarkup(<StudioProvider studio={demo300}><StatusStrip/></StudioProvider>);
  assert.doesNotMatch(html300, /STALE/);
  assert.match(html300, /<small>Alerts<\/small><b>0 active<\/b>/);
});
