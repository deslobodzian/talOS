// Recorded sessions (REQ-OPS-41, the browser side): the review server's
// binary series decode, RecordedSource request de-duplication, caching and
// abort, the playhead under an injected clock, the live staleness rule on a
// recorded snapshot, and HTTP or payload failures as an error state. The
// review server is a fake `fetch`.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import React, {act} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {readingClock, sampleStale} from '../src/data/freshness';
import {useChannelStale, useChassis, usePlayback} from '../src/data/hooks';
import {parseManifest} from '../src/data/manifest';
import {
  bucketSeries,
  EMPTY_TIMELINE,
  POINT_SIZES,
  quantizePoints,
  RecordedSource,
  SERIES_SLOTS
} from '../src/data/recorded';
import {
  decodeSeries,
  detectReviewServer,
  parseBounds,
  ReviewError,
  type FetchLike,
  type ReviewGap
} from '../src/data/review';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {ChannelInfo} from '../src/data/types';
import {demoSystemGraph} from '../src/demo';
import {fieldPanel} from '../src/panels/field';
import {framesPanel} from '../src/panels/frames';
import {hardwarePanel} from '../src/panels/hardware';
import {inspectorPanel, MAX_RECORDED_SPARKLINE_CHANNELS} from '../src/panels/inspector';
import {plotColumn} from '../src/panels/plot';
import {pose3dPanel} from '../src/panels/pose3d';
import {robotPanel} from '../src/panels/robot';
import {subsystemsPanel} from '../src/panels/subsystems';
import {visionPanel} from '../src/panels/vision';
import {Header} from '../src/shell/Header';
import {ReviewPicker} from '../src/shell/ReviewPicker';
import {StatusStrip} from '../src/shell/StatusStrip';
import {parseSystemGraph} from '../src/system';
import {installDomShim, ShimEvent} from './dom_shim';
import {
  BOUNDS,
  echoSnapshot,
  END,
  fakeClock,
  fakeServer,
  gap,
  info,
  json,
  MAX_SERIES_CHANNELS,
  MAX_SERIES_VALUES,
  SAMPLE_TIMELINE,
  seriesBuffer,
  SERVER,
  source,
  START
} from './recorded_test_helpers';

const settle = () => new Promise(resolve => setTimeout(resolve, 0));

test('series decode keeps empty buckets and a channel with no data as gaps', () => {
  const buffer = seriesBuffer([
    {t: [1e9, 2e9, 3e9], min: [0, NaN, 4], max: [2, NaN, 4], last: [1, NaN, 4],
     count: [3, 0, 1]},
    {t: [1e9, 2e9, 3e9], min: [NaN, NaN, NaN], max: [NaN, NaN, NaN],
     last: [NaN, NaN, NaN], count: [0, 0, 0]}
  ]);
  const decoded = decodeSeries(buffer, 2);
  assert.equal(decoded.buckets, 3);
  assert.deepEqual([...decoded.channels[0].count], [3, 0, 1]);
  assert.deepEqual([...decoded.channels[0].max], [2, NaN, 4]);
  assert.deepEqual([...decoded.channels[1].count], [0, 0, 0]);

  const series = bucketSeries(['a', 'b'], decoded, '0', 0n, 3_000_000_000n);
  assert.deepEqual([...series.times], [1, 3]);
  assert.deepEqual([...series.values.a], [1, 4]);
  assert.deepEqual([...series.min!.a], [0, 4]);
  assert.deepEqual([...series.values.b], [NaN, NaN]);
  assert.deepEqual([...series.count!.b], [0, 0]);

  // A response for other channels, or with a byte missing, is refused.
  assert.throws(() => decodeSeries(buffer, 1), ReviewError);
  assert.throws(() => decodeSeries(buffer.slice(0, buffer.byteLength - 1), 2),
                ReviewError);
});

// The server's t_ns is each channel's own last sample's publication time
// (studio/review/review.h): two channels of one bucket are drawn where each
// was published, never one at the other's time.
test('each channel\'s point sits at its own sample time', () => {
  const decoded = decodeSeries(seriesBuffer([
    {t: [1.0e9, 2.2e9], min: [5, 7], max: [5, 7], last: [5, 7], count: [1, 1]},
    {t: [1.5e9, 2.2e9], min: [9, 8], max: [9, 8], last: [9, 8], count: [1, 1]}
  ]), 2);
  const series = bucketSeries(['a', 'b'], decoded, '0', 0n, 3_000_000_000n);
  assert.deepEqual([...series.times], [1, 1.5, 2.2]);
  assert.deepEqual([...series.values.a], [5, NaN, 7]);
  assert.deepEqual([...series.values.b], [NaN, 9, 8]);
  assert.deepEqual([...series.count!.b], [0, 1, 1]);
});

test('identical series requests share one fetch and then the cache', async () => {
  const server = fakeServer(echoSnapshot);
  const recorded = source(server);
  const a = recorded.fetchSeries(['x'], '0', '10', 100);
  const b = recorded.fetchSeries(['x'], '0', '10', 100);
  assert.equal(server.of('/series').length, 1);
  const call = server.of('/series')[0];
  assert.equal(call.url.searchParams.get('c'), 'x');
  assert.equal(call.url.searchParams.get('points'), '100');
  call.respond(new Response(seriesBuffer([
    {t: [5], min: [1], max: [2], last: [2], count: [2]}])));
  const [first, second] = await Promise.all([a, b]);
  assert.ok(first);
  assert.equal(first, second);
  assert.equal(await recorded.fetchSeries(['x'], '0', '10', 100), first);
  assert.equal(server.of('/series').length, 1);
});

test('a playing cursor reuses its window and shows nothing past the playhead', async () => {
  const buckets = (url: URL) => {
    if (!url.pathname.endsWith('/series')) return echoSnapshot(url);
    const start = Number(url.searchParams.get('start_ns'));
    const end = Number(url.searchParams.get('end_ns'));
    const t = Array.from({length: 11}, (_, i) => start + (end - start) * i / 10);
    return new Response(seriesBuffer([{t, min: t.map(() => 0), max: t.map(() => 1),
                                       last: t.map(() => 1), count: t.map(() => 1)}]));
  };
  const server = fakeServer(buckets);
  const recorded = source(server);
  // Mid-way through one 1/16-window step of the fetch grid.
  const cursor = START + 5_050_000_000n;
  recorded.series(['x'], {seconds: 2}, cursor.toString());
  await settle();
  const later = recorded.series(['x'], {seconds: 2}, (cursor + 10_000_000n).toString());
  assert.equal(server.of('/series').length, 1);
  const lastNs = START + BigInt(Math.round(later.times.at(-1)! * 1e9));
  assert.ok(later.times.length > 0);
  assert.ok(lastNs <= cursor + 10_000_000n);
});

test('a consumer\'s newer series request aborts its superseded one', async () => {
  const server = fakeServer(echoSnapshot);
  const recorded = source(server);
  const old = recorded.fetchSeries(['x'], '0', '10', 100, 'plot');
  recorded.fetchSeries(['x'], '5', '15', 100, 'plot');
  const [superseded, current] = server.of('/series');
  assert.equal(superseded.aborted, true);
  assert.equal(current.aborted, false);
  assert.equal(await old, null);
  assert.equal(recorded.error, '');
});

// Dragging a split handle re-renders a plot at every pixel width from 400 to
// 800: one request per bucket size crossed (512, then 1024), not one per
// width, and a newer request of the same plot (the cursor moving a grid
// step) aborts its superseded one. Results kept per consumer stay bounded
// however many channel sets are plotted one view after another.
test('a plot resize sweep requests per bucket size and keeps a bounded set', async () => {
  const server = fakeServer(echoSnapshot);
  const recorded = source(server);
  const cursor = START + 5_050_000_000n;
  for (let width = 400; width <= 800; width++)
    recorded.series(['x'], {seconds: 2}, cursor.toString(), width);
  const sweep = server.of('/series');
  assert.deepEqual(sweep.map(c => c.url.searchParams.get('points')),
                   [String(512 + 32), String(1024 + 64)]);
  assert.equal(quantizePoints(800), 1024);
  assert.equal(quantizePoints(100_000), POINT_SIZES[POINT_SIZES.length - 1]);

  // One grid step (2 s / 16) later, at the same width.
  recorded.series(['x'], {seconds: 2}, (cursor + 125_000_000n).toString(), 800);
  assert.equal(server.of('/series').length, 3);
  assert.equal(sweep[1].aborted, true);
  assert.equal(sweep[0].aborted, false);

  // Channel sets plotted one view after another (each answered before the
  // next): what earlier views kept is dropped past SERIES_SLOTS.
  const zeros = Array.from({length: 512 + 32}, () => 0);
  const body = seriesBuffer([{t: zeros, min: zeros, max: zeros, last: zeros, count: zeros}]);
  for (let i = 0; i < SERIES_SLOTS + 8; i++) {
    recorded.series([`c${i}`], {seconds: 2}, cursor.toString(), 400);
    server.of('/series').at(-1)!.respond(new Response(body.slice(0)));
    await Promise.resolve();
    await Promise.resolve();
    await Promise.resolve();
  }
  await settle();
  assert.equal(recorded.error, '');
  assert.ok(recorded.keptSlots <= SERIES_SLOTS, `${recorded.keptSlots} kept`);
});

// A plot of 200 channels at 4096 px asks 4352 points (4096 and the window's
// extra 1/16): one request of them all would be 870,400 values, past the
// server's 262,144 (a 400, and an empty plot). The channels are split into
// requests that each fit, and every channel gets its data.
// A static view whose plots need more requests than the result cache and
// the per-consumer slots hold (a server cap of one channel a request makes
// 70 channels 70 requests): every completion re-renders, and a render must not refetch
// what an earlier completion of this view evicted. Each request is issued
// once, then no more however often the unchanged view renders.
test('a static view needing many requests settles after one of each', async () => {
  // Every request is 1 channel of 256 + 16 points: one body serves them all.
  const t = Array.from({length: 256 + 16}, (_, i) => Number(START) + 4e9 + i * 1e6);
  const ones = t.map(() => 1);
  const body = seriesBuffer([{t, min: ones, max: ones, last: ones, count: ones}]);
  const answer = (url: URL) => url.pathname.endsWith('/series') ?
      new Response(body.slice(0)) : echoSnapshot(url);
  const server = fakeServer(answer);
  const recorded = new RecordedSource(
      SERVER, 's1', [], {...BOUNDS, max_series_values: 256 + 16},
      server.fetchFn, fakeClock().clock);
  const channels = Array.from({length: 70}, (_, i) => `c${i}`);
  const cursor = (START + 5_000_000_000n).toString();
  let rendered = recorded.series(channels, {seconds: 2}, cursor, 256);
  // Each completion re-renders; past 500 the view has not settled (the bound
  // keeps an unsettled view from spinning the test forever).
  let renders = 0;
  recorded.subscribe(() => {
    if (++renders > 500) return;
    rendered = recorded.series(channels, {seconds: 2}, cursor, 256);
  });
  for (let i = 0; i < 10; i++) await settle();
  const urls = server.of('/series').map(c => c.url.searchParams.get('c'));
  assert.equal(urls.length, 70);
  assert.equal(new Set(urls).size, 70);
  for (const name of channels)
    assert.ok([...rendered.values[name]].some(Number.isFinite), name);
});

test('a wide plot of many channels splits its series within the server cap', async () => {
  const server = fakeServer(echoSnapshot);
  const recorded = source(server);
  const channels = Array.from({length: 200}, (_, i) => `c${i}`);
  const cursor = (START + 5_000_000_000n).toString();
  recorded.series(channels, {seconds: 2}, cursor, 4096);
  const calls = server.of('/series');
  assert.ok(calls.length > 1);
  const asked: string[] = [];
  for (const call of calls) {
    const names = call.url.searchParams.get('c')!.split(',');
    const points = Number(call.url.searchParams.get('points'));
    assert.ok(names.length * points <= MAX_SERIES_VALUES, `${names.length} x ${points}`);
    assert.ok(names.length <= MAX_SERIES_CHANNELS);
    asked.push(...names);
    const t = Array.from({length: points}, (_, i) => Number(START) + 4e9 + i * 1e5);
    call.respond(new Response(seriesBuffer(names.map(name => {
      const value = Number(name.slice(1));
      return {t, min: t.map(() => value), max: t.map(() => value),
              last: t.map(() => value), count: t.map(() => 1)};
    }))));
  }
  assert.deepEqual(asked, channels);
  await settle();
  const series = recorded.series(channels, {seconds: 2}, cursor, 4096);
  assert.equal(server.of('/series').length, calls.length);
  for (const [i, name] of channels.entries()) {
    const values = [...series.values[name]].filter(Number.isFinite);
    assert.ok(values.length > 0, name);
    assert.ok(values.every(v => v === i), name);
  }
});

test('steps clamp to the session and play advances at the chosen rate', async () => {
  const server = fakeServer(echoSnapshot);
  const time = fakeClock();
  const recorded = source(server, [], time.clock);
  const cursor = () => BigInt(recorded.playback.cursor_ns!);

  recorded.step('20000000');
  assert.equal(cursor(), START + 20_000_000n);
  recorded.step('-40000000');
  assert.equal(cursor(), START);

  recorded.play();
  assert.equal(recorded.playback.mode, 'REPLAY_PLAYING');
  time.advance(100);
  assert.equal(cursor(), START + 100_000_000n);
  recorded.setRate(4);
  time.advance(100);
  assert.equal(cursor(), START + 500_000_000n);
  recorded.setRate(2);
  time.advance(100);
  assert.equal(cursor(), START + 700_000_000n);

  // Playing past the end stops on the last instant.
  time.advance(60_000);
  assert.equal(cursor(), END);
  assert.equal(recorded.playback.mode, 'PAUSED');
  assert.equal(time.ticking(), 0);

  // A step pauses playback.
  recorded.seek(START.toString());
  recorded.play();
  recorded.step('1000000');
  assert.equal(recorded.playback.mode, 'PAUSED');
  assert.equal(time.ticking(), 0);
  await settle();
  assert.equal(recorded.error, '');
});

test('a recorded value one second older than the playhead is stale, as live', async () => {
  const pose = 'pose_estimator/state/pose/';
  const channels = [`${pose}x_m`, `${pose}y_m`, `${pose}yaw_rad`,
                    'pose_estimator/state/valid',
                    'pose_estimator/state/observation_accepted_count',
                    'hw/status/battery_v'].map(info);
  const at = START + 5_000_000_000n;
  let poseAge = 999_999_999n, valid = 1;
  const server = fakeServer(url => {
    if (!url.pathname.endsWith('/snapshot')) return undefined;
    const sample = (value: number, age: bigint) =>
        ({value, sample_ns: (at - age).toString()});
    return json({t_ns: at.toString(), channels: {
      [`${pose}x_m`]: sample(1, poseAge), [`${pose}y_m`]: sample(2, poseAge),
      [`${pose}yaw_rad`]: sample(0, poseAge),
      'pose_estimator/state/valid': sample(valid, poseAge),
      'hw/status/battery_v': sample(12, 1_000_000_000n)
    }});
  });
  const studio = createStaticStudio();
  const readings: string[] = [];
  function Probe() {
    const chassis = useChassis();
    const battery = useChannelStale('hw/status/battery_v');
    usePlayback();
    readings.push(JSON.stringify({chassis: chassis && chassis.stale, battery}));
    return null;
  }
  const read = async () => {
    const recorded = new RecordedSource(SERVER, 's1', channels, BOUNDS, server.fetchFn,
                                        fakeClock().clock);
    recorded.seek(at.toString());
    await settle();
    studio.openRecorded(recorded);
    renderToStaticMarkup(<StudioProvider studio={studio}><Probe/></StudioProvider>);
    return JSON.parse(readings.at(-1)!);
  };

  assert.deepEqual(await read(), {chassis: false, battery: true});
  poseAge = 1_000_000_000n;
  assert.deepEqual(await read(), {chassis: true, battery: true});
  valid = 0;
  assert.deepEqual(await read(), {chassis: null, battery: true});
});

// At 4x the playhead runs ahead of the snapshot in flight: a reading's age is
// measured against its snapshot's own time (live measures it against its
// frame's), so a value 0.5 s old there stays fresh with the playhead a
// second further on, and one a second old there is stale.
test('a lagging snapshot during 4x playback ages its readings by its own time', async () => {
  const at = START + 5_000_000_000n;
  const server = fakeServer(url => {
    if (!url.pathname.endsWith('/snapshot') || url.searchParams.get('t_ns') !== at.toString())
      return undefined;  // later snapshots stay in flight
    const sample = (age: bigint) => ({value: 1, sample_ns: (at - age).toString()});
    return json({t_ns: at.toString(),
                 channels: {fresh: sample(500_000_000n), old: sample(1_000_000_000n)}});
  });
  const time = fakeClock();
  const recorded = source(server, [info('fresh'), info('old')], time.clock);
  recorded.seek(at.toString());
  await settle();
  recorded.setRate(4);
  recorded.play();
  for (let i = 0; i < 4; i++) time.advance(62.5);
  assert.equal(BigInt(recorded.playback.cursor_ns!), at + 1_000_000_000n);
  assert.equal(recorded.snapshotAtCursor()?.timestamp_ns, at.toString());
  const stale = (name: string) => sampleStale(
      recorded.channelSample(name)?.timestamp_ns ?? null, readingClock(recorded.playback));
  assert.equal(stale('fresh'), false);
  assert.equal(stale('old'), true);
  recorded.close();
});

test('an HTTP error or malformed payload is an error state, never a throw', async () => {
  // Opening: a malformed bounds document rejects with what is wrong.
  const broken = fakeServer(url => url.pathname.endsWith('/bounds.json') ?
      json({start_ns: '5', end_ns: '1', origin_wall_ns: '0'}) :
      url.pathname.endsWith('/timeline.json') ? json(EMPTY_TIMELINE) :
      url.pathname.endsWith('/declared.json') ? new Response('', {status: 404}) :
      json({channels: []}));
  await assert.rejects(RecordedSource.open(SERVER, 's1', {fetch: broken.fetchFn}),
                       ReviewError);

  // A snapshot answered with HTTP 500.
  const failing = fakeServer(url => url.pathname.endsWith('/snapshot') ?
      new Response('', {status: 500}) : undefined);
  const recorded = source(failing);
  await settle();
  assert.match(recorded.error, /HTTP 500/);
  assert.equal(recorded.playback.connection, 'error');
  assert.equal(recorded.snapshotAtCursor(), null);

  // A series of the wrong length: the getter returns no rows, sets the
  // error, and does not ask again on every render.
  const truncated = fakeServer(url => url.pathname.endsWith('/series') ?
      new Response(new ArrayBuffer(7)) : echoSnapshot(url));
  const plot = source(truncated);
  const cursor = (START + 1_000_000_000n).toString();
  assert.equal(plot.series(['x'], {seconds: 1}, cursor).times.length, 0);
  await settle();
  assert.match(plot.error, /truncated/);
  assert.equal(plot.series(['x'], {seconds: 1}, cursor).times.length, 0);
  assert.equal(truncated.of('/series').length, 1);
  // A different request (the cursor moved two seconds) is issued: a failure
  // does not strand the plot.
  plot.series(['x'], {seconds: 1}, (START + 3_000_000_000n).toString());
  assert.equal(truncated.of('/series').length, 2);
  await settle();
  // retry() clears the error and the footer's error status.
  plot.retry();
  assert.equal(plot.error, '');
  assert.equal(plot.playback.connection, 'replay');
  assert.doesNotMatch(plot.playback.status, /Review error/);
});

// A Studio served by studio_review reviews its own origin's sessions: found
// by that origin answering a session list, which the live bridge (404) and a
// dev server (its index page) do not. In that mode the picker has no address
// field and the header offers no live connection.
test('a Studio served by the review server reviews its own origin', async () => {
  const answering = (response: () => Response): FetchLike => () =>
      Promise.resolve(response());
  const origin = 'http://127.0.0.1:5805';
  assert.equal(await detectReviewServer(origin, answering(() => json([]))), origin);
  assert.equal(await detectReviewServer(origin, answering(() => new Response('', {status: 404}))),
               null);
  assert.equal(await detectReviewServer(
                   origin, answering(() => new Response('<!doctype html>'))), null);
  assert.equal(await detectReviewServer('file://', answering(() => json([]))), null);

  const studio = createStaticStudio();
  const render = (node: React.ReactNode) =>
      renderToStaticMarkup(<StudioProvider studio={studio}>{node}</StudioProvider>);
  const noop = () => {};
  const header = (review: boolean) => render(
      <Header url="ws://x" onUrl={noop} onConnect={noop} onDemo={noop} onImportClick={noop}
              onExport={noop} onReset={noop} onReview={noop} review={review}/>);
  assert.match(header(false), /WebSocket URL/);
  assert.doesNotMatch(header(true), /WebSocket URL|>Connect</);
  const fetchNothing: FetchLike = () => new Promise(() => {});
  assert.match(render(<ReviewPicker onClose={noop} fetchFn={fetchNothing}/>),
               /Review server address/);
  assert.doesNotMatch(
      render(<ReviewPicker onClose={noop} fetchFn={fetchNothing} server={origin}/>),
      /Review server address/);
});

// REQ-OPS-51: a session whose hardware packets the server refused serves no
// hw/ channel, and its bounds.json says why. The page shows that line once,
// in the session status the header and the health panel read, as text: it
// is data from the session's files, so markup in it is escaped.
test('a session whose hardware packets were not decoded says why in its status', async () => {
  const reason = 'hardware packets not decoded: recorded under hardware protocol 7; ' +
      "this build's is 8 (manifest.json hardware_protocol_version) <b>x</b>";
  const document = {...BOUNDS, hardware_not_decoded: reason};
  assert.equal(parseBounds(document).hardware_not_decoded, reason);
  assert.equal(parseBounds({...BOUNDS, hardware_not_decoded: null}).hardware_not_decoded,
               undefined);
  assert.throws(() => parseBounds({...BOUNDS, hardware_not_decoded: 7}), ReviewError);

  const server = fakeServer(url => url.pathname.endsWith('/bounds.json') ?
      json(document) : url.pathname.endsWith('/channels.json') ?
      json({channels: []}) : url.pathname.endsWith('/timeline.json') ?
      json({...EMPTY_TIMELINE, hardware_not_decoded: true}) :
      url.pathname.endsWith('/declared.json') || url.pathname.endsWith('/manifest.json') ?
      new Response('', {status: 404}) : echoSnapshot(url));
  const refused = await RecordedSource.open(SERVER, 's1', {fetch: server.fetchFn,
                                                           clock: fakeClock().clock});
  assert.equal(refused.playback.status, `Recorded session s1 · ${reason}`);
  const intact = source(server);
  assert.equal(intact.playback.status, 'Recorded session s1');

  const noop = () => {};
  const header = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: refused.playback})}>
        <Header url="ws://x" onUrl={noop} onConnect={noop} onDemo={noop} onImportClick={noop}
                onExport={noop} onReset={noop} onReview={noop} review/>
      </StudioProvider>);
  assert.match(header, /recorded under hardware protocol 7/);
  assert.doesNotMatch(header, /<b>/);
  assert.match(header, /&lt;b&gt;x&lt;\/b&gt;/);
  refused.close();
  intact.close();
});

// REQ-OPS-41, REQ-OPS-23: RecordedSource honors bounds.pose_topic ([studio]
// pose_topic) over discoverEstimate when present, including custom Pose2d field
// names and valid gating, and falls back to discoverEstimate when absent.
test('RecordedSource prefers bounds.pose_topic over discoverEstimate', async () => {
  const channels = [
    'pose_estimator/state/pose/x_m',
    'pose_estimator/state/pose/y_m',
    'pose_estimator/state/pose/yaw_rad',
    'pose_estimator/state/valid',
    'pose_estimator/state/observation_accepted_count',
    'alt_odom/state/robot_pose/x_m',
    'alt_odom/state/robot_pose/y_m',
    'alt_odom/state/robot_pose/yaw_rad',
    'alt_odom/state/valid'
  ].map(info);
  const at = START + 2_000_000_000n;
  let altValid = 1;
  const server = fakeServer(url => {
    if (!url.pathname.endsWith('/snapshot')) return undefined;
    const s = (value: number) => ({value, sample_ns: at.toString()});
    return json({t_ns: at.toString(), channels: {
      'pose_estimator/state/pose/x_m': s(1),
      'pose_estimator/state/pose/y_m': s(2),
      'pose_estimator/state/pose/yaw_rad': s(0.5),
      'pose_estimator/state/valid': s(1),
      'alt_odom/state/robot_pose/x_m': s(7),
      'alt_odom/state/robot_pose/y_m': s(8),
      'alt_odom/state/robot_pose/yaw_rad': s(1.5),
      'alt_odom/state/valid': s(altValid)
    }});
  });

  const configuredBounds = parseBounds({...BOUNDS, pose_topic: '/alt_odom/state'});
  assert.equal(configuredBounds.pose_topic, '/alt_odom/state');
  assert.equal(parseBounds({...BOUNDS, pose_topic: null}).pose_topic, undefined);
  assert.throws(() => parseBounds({...BOUNDS, pose_topic: 42}), ReviewError);

  const configured = new RecordedSource(SERVER, 's1', channels, configuredBounds,
                                        server.fetchFn, fakeClock().clock);
  configured.seek(at.toString());
  await settle();
  assert.equal(configured.chassis()?.pose.x, 7);
  assert.equal(configured.chassis()?.pose.y, 8);
  assert.equal(configured.chassis()?.pose.yaw, 1.5);
  configured.close();

  // valid === 0 on the configured pose_topic suppresses the pose.
  altValid = 0;
  const invalidPose = new RecordedSource(SERVER, 's1', channels, configuredBounds,
                                         server.fetchFn, fakeClock().clock);
  invalidPose.seek(at.toString());
  await settle();
  assert.equal(invalidPose.chassis(), null);
  invalidPose.close();

  // Without pose_topic (or when pose_topic names an absent topic), falls back
  // to discoverEstimate.
  const fallback = new RecordedSource(SERVER, 's1', channels, BOUNDS,
                                      server.fetchFn, fakeClock().clock);
  fallback.seek(at.toString());
  await settle();
  assert.equal(fallback.chassis()?.pose.x, 1);
  assert.equal(fallback.chassis()?.pose.y, 2);
  fallback.close();
});

// REQ-OPS-41: FieldPanel (trail, velocity, freshness owner) and RobotPanel
// (pose readout and poseErrorValue vs sim truth) follow bounds.pose_topic
// ([studio] pose_topic) so they stay aligned with RecordedSource.chassis().
test('FieldPanel and RobotPanel honor bounds.pose_topic for trail, velocity, freshness, and pose error', async () => {
  const channels = [
    'pose_estimator/state/pose/x_m',
    'pose_estimator/state/pose/y_m',
    'pose_estimator/state/pose/yaw_rad',
    'pose_estimator/state/velocity/vx_mps',
    'pose_estimator/state/velocity/vy_mps',
    'pose_estimator/state/valid',
    'pose_estimator/state/observation_accepted_count',
    'alt_odom/state/robot_pose/x_m',
    'alt_odom/state/robot_pose/y_m',
    'alt_odom/state/robot_pose/yaw_rad',
    'alt_odom/state/velocity/vx_mps',
    'alt_odom/state/velocity/vy_mps',
    'alt_odom/state/valid',
    'sim/state/pose/x_m',
    'sim/state/pose/y_m',
    'sim/state/pose/yaw_rad'
  ].map(info);
  const at = START + 5_000_000_000n;
  // alt_odom is fresh at `at` (and 0.5 m from sim truth at (7.5, 8, 0));
  // pose_estimator is 2 s stale (and 6.5 m away at (1, 2, 0)).
  const staleNs = (at - 2_000_000_000n).toString();
  const freshNs = at.toString();
  const seriesRequests: string[] = [];
  const server = fakeServer(url => {
    if (url.pathname.endsWith('/snapshot')) {
      const fresh = (value: number) => ({value, sample_ns: freshNs});
      const stale = (value: number) => ({value, sample_ns: staleNs});
      return json({t_ns: freshNs, channels: {
        'pose_estimator/state/pose/x_m': stale(1),
        'pose_estimator/state/pose/y_m': stale(2),
        'pose_estimator/state/pose/yaw_rad': stale(0),
        'pose_estimator/state/velocity/vx_mps': stale(3),
        'pose_estimator/state/velocity/vy_mps': stale(0),
        'pose_estimator/state/valid': stale(1),
        'pose_estimator/state/observation_accepted_count': stale(10),
        'alt_odom/state/robot_pose/x_m': fresh(7),
        'alt_odom/state/robot_pose/y_m': fresh(8),
        'alt_odom/state/robot_pose/yaw_rad': fresh(0),
        'alt_odom/state/velocity/vx_mps': fresh(0),
        'alt_odom/state/velocity/vy_mps': fresh(2),
        'alt_odom/state/valid': fresh(1),
        'sim/state/pose/x_m': fresh(7.5),
        'sim/state/pose/y_m': fresh(8),
        'sim/state/pose/yaw_rad': fresh(0)
      }});
    }
    if (url.pathname.endsWith('/series')) {
      const requested = url.searchParams.get('c') ?? '';
      seriesRequests.push(requested);
      const cols = requested.split(',').map(name => {
        if (name === 'alt_odom/state/robot_pose/x_m') {
          return {t: [Number(at) - 1e9, Number(at)], min: [6, 7], max: [6, 7],
                  last: [6, 7], count: [1, 1]};
        }
        if (name === 'alt_odom/state/robot_pose/y_m') {
          return {t: [Number(at) - 1e9, Number(at)], min: [7, 8], max: [7, 8],
                  last: [7, 8], count: [1, 1]};
        }
        return {t: [Number(at) - 1e9, Number(at)], min: [0, 0], max: [0, 0],
                last: [0, 0], count: [1, 1]};
      });
      return new Response(seriesBuffer(cols), {status: 200});
    }
    return undefined;
  });

  const configuredBounds = parseBounds({...BOUNDS, pose_topic: '/alt_odom/state'});
  const rec = new RecordedSource(SERVER, 's1', channels, configuredBounds,
                                 server.fetchFn, fakeClock().clock);
  rec.seek(freshNs);
  await settle();

  const studio = createStaticStudio();
  studio.openRecorded(rec);
  const renderField = () => renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <fieldPanel.component config={fieldPanel.defaultConfig}
                              setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  const renderRobot = () => renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <robotPanel.component config={robotPanel.defaultConfig}
                              setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);

  // First render queues the trail series fetch; settle then re-render.
  renderField();
  await settle();
  const fieldHtml = renderField();
  assert.ok(seriesRequests.some(r => r.includes('alt_odom/state/robot_pose/x_m')),
            `expected trail request for alt_odom, got: ${JSON.stringify(seriesRequests)}`);
  assert.ok(!seriesRequests.some(r => r.includes('pose_estimator/state/pose/x_m')),
            `trail requested pose_estimator instead of alt_odom: ${JSON.stringify(seriesRequests)}`);
  // Velocity vector should use alt_odom (vx=0, vy=2 -> vertical line from (350, 3.45) to (350, -96.55)),
  // not pose_estimator (vx=3, vy=0 -> x2=500).
  assert.match(fieldHtml, /<line x1="350"[^>]*x2="350"[^>]*marker-end="url\(#velocity-arrow\)"/,
               fieldHtml);
  // FreshnessNotice prefix must be alt_odom/ (fresh), not pose_estimator/ (stale).
  assert.doesNotMatch(fieldHtml, /freshness-notice/,
                      `alt_odom is fresh so FieldPanel must not show pose_estimator staleness: ${fieldHtml}`);

  const robotHtml = renderRobot();
  const robotText = robotHtml.replace(/<[^>]*>/g, '|');
  // Pose error vs sim truth (7.5, 8, 0): alt_odom (7, 8, 0) has error 0.500 m,
  // whereas pose_estimator (1, 2, 0) would have error ~8.846 m.
  assert.match(robotText, /X\|+7\.000 m/, robotText);
  assert.match(robotText, /Y\|+8\.000 m/, robotText);
  assert.match(robotText, /error 0\.500 m · 0\.0°/, robotText);

  studio.closeRecorded();
});

// REQ-OPS-23, REQ-OPS-41: bucketSeries inserts explicit NaN (count = 1 ->
// plotColumn maps to null) break rows ONLY at bounds.gaps and timeline.runs
// restart/exit boundaries, never on a fixed time threshold, while normal sparse
// multi-channel buckets keep count = 0 (undefined) and draw smoothly.
test('bucketSeries inserts uPlot gap breaks only at real gaps and run restarts', async () => {
  // 1. Sparse multi-channel buckets 8 s apart with NO gaps/runs: NO break rows,
  //    alignment placeholders keep count = 0 (plotColumn -> undefined).
  const sparse = decodeSeries(seriesBuffer([
    {t: [1e9, 9e9], min: [10, 20], max: [10, 20], last: [10, 20], count: [1, 1]},
    {t: [1e9, 5e9], min: [1, 2], max: [1, 2], last: [1, 2], count: [1, 1]}
  ]), 2);
  const noBreaks = bucketSeries(['shooter/state/position_m', 'observer/status/ready'],
                                sparse, '0', 0n, 10_000_000_000n, [], []);
  assert.deepEqual([...noBreaks.times], [1, 5, 9]);
  assert.deepEqual(plotColumn(noBreaks.values['shooter/state/position_m'],
                              noBreaks.count!['shooter/state/position_m']),
                   [10, undefined, 20]);
  assert.deepEqual(plotColumn(noBreaks.values['observer/status/ready'],
                              noBreaks.count!['observer/status/ready']),
                   [1, 2, undefined]);

  // 2. Log gap in shooter [3s, 4s] + shooter crash/restart [6s, 7s]: shooter
  //    gets explicit NaN with count = 1 (plotColumn -> null) at both boundaries,
  //    while observer (no gap/restart) draws smoothly through both rows.
  const gappedBuckets = decodeSeries(seriesBuffer([
    {t: [2e9, NaN, 5e9, 8e9], min: [1, NaN, 2, 3], max: [1, NaN, 2, 3],
     last: [1, NaN, 2, 3], count: [1, 0, 1, 1]},
    {t: [2e9, 3.5e9, 5e9, 8e9], min: [9, 8, 7, 6], max: [9, 8, 7, 6],
     last: [9, 8, 7, 6], count: [1, 1, 1, 1]}
  ]), 2);
  // Note: observer has a real sample at 3.5 s (the exact midpoint of shooter's
  // [3s, 4s] gap) — that real sample must be preserved while shooter breaks!
  const gaps: ReviewGap[] = [
    gap({process: 'shooter', start_ns: '3000000000', end_ns: '4000000000'})
  ];
  const runs = [
    {node: 'observer', start_ns: '0', end_ns: '10000000000', reason: 'stop'},
    {node: 'shooter', start_ns: '0', end_ns: '6000000000', reason: 'crash'},
    {node: 'shooter', start_ns: '7000000000', end_ns: '10000000000', reason: 'stop'}
  ];
  const broken = bucketSeries(['shooter/state/position_m', 'observer/status/ready'],
                              gappedBuckets, '0', 0n, 10_000_000_000n, gaps, runs);
  assert.deepEqual([...broken.times], [2, 3.5, 5, 6.5, 8]);
  assert.deepEqual([...broken.count!['shooter/state/position_m']], [1, 1, 1, 1, 1]);
  assert.deepEqual(plotColumn(broken.values['shooter/state/position_m'],
                              broken.count!['shooter/state/position_m']),
                   [1, null, 2, null, 3]);
  assert.deepEqual(plotColumn(broken.values['observer/status/ready'],
                              broken.count!['observer/status/ready']),
                   [9, 8, 7, undefined, 6]);

  // 3. RecordedSource.series() wires bounds.gaps and timeline.runs end-to-end.
  const t = [Number(START + 2_000_000_000n), Number(START + 8_000_000_000n)];
  const body = seriesBuffer([{t, min: [1, 2], max: [1, 2], last: [1, 2], count: [1, 1]}]);
  const server = fakeServer(url => url.pathname.endsWith('/series') ?
      new Response(body.slice(0)) : echoSnapshot(url));
  const rec = new RecordedSource(
      SERVER, 's1', [info('shooter/state/position_m')], BOUNDS,
      server.fetchFn, fakeClock().clock, SAMPLE_TIMELINE, null);
  rec.series(['shooter/state/position_m'], 'all', END.toString(), 256);
  await settle();
  const s = rec.series(['shooter/state/position_m'], 'all', END.toString(), 256);
  const plotted = plotColumn(s.values['shooter/state/position_m'],
                             s.count!['shooter/state/position_m']);
  assert.deepEqual(plotted, [1, null, 2]);
  rec.close();
});

// REQ-OPS-41: Inspector reads channel age from RecordedSource (DataSource)
// and caps series fan-out on large recorded dictionaries.
test('Inspector uses DataSource.channelSample and caps series fan-out in recorded mode', async () => {
  const at = START + 5_000_000_000n;
  const channels: ChannelInfo[] = [];
  const snapChannels: Record<string, {value: number; sample_ns: string}> = {};
  for (let i = 0; i < MAX_RECORDED_SPARKLINE_CHANNELS + 30; i++) {
    const name = `sub/state/ch_${String(i).padStart(3, '0')}`;
    channels.push({name, unit: 'm', labels: []});
    snapChannels[name] = {
      value: i,
      // ch_000 is fresh (0.2s old), ch_001 is stale (2.0s old).
      sample_ns: (i === 1 ? at - 2_000_000_000n : at - 200_000_000n).toString()
    };
  }
  const server = fakeServer(url => {
    if (url.pathname.endsWith('/snapshot')) {
      return json({t_ns: at.toString(), channels: snapChannels});
    }
    return undefined;
  });
  const rec = new RecordedSource(SERVER, 's1', channels, BOUNDS, server.fetchFn, fakeClock().clock);
  rec.seek(at.toString());
  await settle();

  const studio = createStaticStudio();
  studio.openRecorded(rec);
  const dom = installDomShim();
  const {createRoot} = await import('react-dom/client');
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);
  try {
    act(() => root.render(
        <StudioProvider studio={studio}>
          <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                    setConfig={() => {}} instanceId="insp"/>
        </StudioProvider>));

    // Groups start collapsed, avoiding eager series fan-out before expansion.
    const header = container.querySelector('.group-header')!;
    assert.equal(header.getAttribute('aria-expanded'), 'false');
    assert.equal(container.querySelectorAll('.inspector-channel-row').length, 0);
    assert.equal(server.of('/series').length, 0);

    // Simulate a tall viewport so all 94 channels are in view; expanding the
    // group must still cap series fan-out at MAX_RECORDED_SPARKLINE_CHANNELS (64).
    const groupsEl = container.querySelector('.inspector-groups')!;
    Object.defineProperty(groupsEl, 'clientHeight', {configurable: true, value: 4000});
    act(() => {
      groupsEl.dispatchEvent(new ShimEvent('scroll'));
      header.click();
    });
    const rowText = [...container.querySelectorAll('.inspector-channel-row')]
        .map(r => r.textContent)
        .join('\n');
    assert.match(rowText, /ch_000/);
    assert.match(rowText, /ch_001/);
    assert.match(rowText, /STALE/);
    const seriesCalls = server.of('/series');
    assert.equal(seriesCalls.length, 1);
    const requested = seriesCalls[0].url.searchParams.get('c')!.split(',');
    assert.equal(requested.length, MAX_RECORDED_SPARKLINE_CHANNELS);
  } finally {
    act(() => root.unmount());
    dom.cleanup();
    studio.closeRecorded();
  }
});

// REQ-OPS-41: Hardware, Subsystems, Pose3d, Vision and Frames all render
// cleanly on recorded sessions without leaking stale live system state.
test('Hardware, Subsystems, Pose3d, Vision and Frames render recorded sessions honestly', async () => {
  const at = START + 5_000_000_000n;
  const channels: ChannelInfo[] = [
    'hw/status/battery_v',
    'hw/status/can_bus_count',
    'hw/status/can_buses/0/read_state',
    'hw/status/can_buses/0/utilization_frac',
    'hw/status/can_buses/1/read_state',
    'hw/status/can_buses/1/utilization_frac',
    'shooter/state/enabled',
    'shooter/state/target_velocity_rps',
    'shooter/state/flywheel_velocity_rps',
    'pose_estimator/state/pose/x_m',
    'pose_estimator/state/pose/y_m',
    'pose_estimator/state/pose/yaw_rad',
    'pose_estimator/state/valid',
    'pose_estimator/state/observation_accepted_count',
    'pose_estimator/state/observation_rejected_count',
    'front_cam/state/pose/x_m',
    'front_cam/state/pose/y_m',
    'front_cam/state/x_std_m',
    'front_cam/state/y_std_m',
    'front_cam/state/yaw_std_rad',
    'front_cam/state/tag_count',
    'front_cam/state/valid',
    'front_cam/state/sample_time_ns',
    'front_cam/status/healthy',
    'front_cam/status/frame_period_us',
    'front_cam/status/last_latency_us',
    'front_cam/status/visible_tag_count',
    'front_cam/status/frames_dropped_count'
  ].map(name => ({name, unit: name.endsWith('_rps') ? 'rps' : '', labels: []}));

  const s = (value: number, age = 0n) => ({value, sample_ns: (at - age).toString()});
  const server = fakeServer(url => {
    if (url.pathname.endsWith('/snapshot')) {
      return json({
        t_ns: at.toString(),
        channels: {
          'hw/status/battery_v': s(12.34),
          'hw/status/can_bus_count': s(2),
          'hw/status/can_buses/0/read_state': s(1),
          'hw/status/can_buses/0/utilization_frac': s(0.2),
          'hw/status/can_buses/1/read_state': s(1),
          'hw/status/can_buses/1/utilization_frac': s(0.45),
          'shooter/state/enabled': s(1),
          'shooter/state/target_velocity_rps': s(60),
          'shooter/state/flywheel_velocity_rps': s(57),
          'pose_estimator/state/pose/x_m': s(3.0),
          'pose_estimator/state/pose/y_m': s(2.0),
          'pose_estimator/state/pose/yaw_rad': s(0.5),
          'pose_estimator/state/valid': s(1),
          'front_cam/status/healthy': s(1),
          'front_cam/status/frame_period_us': s(20000),
          'front_cam/status/last_latency_us': s(15000),
          'front_cam/status/visible_tag_count': s(3)
        }
      });
    }
    return undefined;
  });

  const recDeclared = {
    version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'RecordedCanivore']
  };
  const rec = new RecordedSource(SERVER, 's1', channels, BOUNDS, server.fetchFn,
                                 fakeClock().clock, EMPTY_TIMELINE, recDeclared,
                                 parseManifest(readFileSync(
                                     new URL('./session_manifest.json', import.meta.url), 'utf8')));
  rec.seek(at.toString());
  await settle();

  // Seed stale live system state to verify recorded panels ignore it.
  const studio = createStaticStudio({
    system: {
      graph: parseSystemGraph(demoSystemGraph(50n)),
      stale: false,
      declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'StaleLiveBus']}
    }
  });
  studio.openRecorded(rec);

  const hwHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="hw"/>
      </StudioProvider>);
  assert.match(hwHtml, /12\.34 V/);
  assert.match(hwHtml, /RecordedCanivore/);
  assert.doesNotMatch(hwHtml, /StaleLiveBus/);

  const subHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <subsystemsPanel.component config={subsystemsPanel.defaultConfig}
                                   setConfig={() => {}} instanceId="sub"/>
      </StudioProvider>);
  assert.match(subHtml, /shooter/);
  assert.match(subHtml, /no target node/);
  assert.match(subHtml, /Δ -3\.000 rps/);

  const poseHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <pose3dPanel.component config={pose3dPanel.defaultConfig}
                               setConfig={() => {}} instanceId="p3d"/>
      </StudioProvider>);
  assert.doesNotMatch(poseHtml, /Pose unavailable/);
  assert.doesNotMatch(poseHtml, /Pose STALE/);

  const visHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="vis"/>
      </StudioProvider>);
  assert.match(visHtml, /front_cam/);
  assert.match(visHtml, /HEALTHY/);
  assert.match(visHtml, /50\.0/);

  const framesHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <framesPanel.component config={framesPanel.defaultConfig}
                               setConfig={() => {}} instanceId="fr"/>
      </StudioProvider>);
  assert.match(framesHtml, /Choose a recorded frames directory/);

  // Every channel requested from /series must be present in channels.json.
  const declaredNames = new Set(channels.map(c => c.name));
  for (const call of server.of('/series')) {
    for (const chName of call.url.searchParams.get('c')!.split(',')) {
      assert.ok(declaredNames.has(chName), `requested absent channel ${chName}`);
    }
  }

  studio.closeRecorded();
});

// REQ-OPS-41, REQ-OPS-20: useRobotStatus() and RobotPanel must gate on
// useRecorded() so live system.graph (node counts and target selections) and
// live system.declared.can_buses never leak into StatusStrip or RobotPanel
// during recorded playback.
test('StatusStrip and RobotPanel ignore live system state during recorded playback', async () => {
  const at = START + 5_000_000_000n;
  const channels: ChannelInfo[] = [
    'hw/status/battery_v',
    'hw/status/can_bus_count',
    'hw/status/can_buses/0/read_state',
    'hw/status/can_buses/0/utilization_frac',
    'hw/status/can_buses/1/read_state',
    'hw/status/can_buses/1/utilization_frac',
    'shooter/state/enabled',
  ].map(info);
  const s = (value: number) => ({value, sample_ns: at.toString()});
  const server = fakeServer(url => {
    if (url.pathname.endsWith('/snapshot')) {
      return json({
        t_ns: at.toString(),
        channels: {
          'hw/status/battery_v': s(12.4),
          'hw/status/can_bus_count': s(2),
          'hw/status/can_buses/0/read_state': s(1),
          'hw/status/can_buses/0/utilization_frac': s(0.2),
          'hw/status/can_buses/1/read_state': s(1),
          'hw/status/can_buses/1/utilization_frac': s(0.5),
          'shooter/state/enabled': s(1),
        }
      });
    }
    return undefined;
  });

  const recDeclared = {
    version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'RecBus']
  };
  const rec = new RecordedSource(
      SERVER, 's1', channels, BOUNDS, server.fetchFn, fakeClock().clock,
      EMPTY_TIMELINE, recDeclared);
  rec.seek(at.toString());
  await settle();

  const liveGraph = parseSystemGraph(demoSystemGraph(50n));
  for (const node of liveGraph.nodes) {
    if (node.name === 'shooter') {
      node.selections = [{sources: ['teleop', 'auto'], selected: 'teleop'}];
    }
  }
  const studio = createStaticStudio({
    system: {
      graph: liveGraph,
      stale: false,
      declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'LiveBus']}
    }
  });
  studio.openRecorded(rec);

  const stripHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}><StatusStrip/></StudioProvider>);
  assert.match(stripHtml, /<small>Nodes<\/small><b>—<\/b>/, stripHtml);
  assert.doesNotMatch(stripHtml, /<small>Nodes<\/small><b>[^<]*\//, stripHtml);

  const robotHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <robotPanel.component config={robotPanel.defaultConfig}
                              setConfig={() => {}} instanceId="robot"/>
      </StudioProvider>);
  assert.match(robotHtml, /← none/, robotHtml);
  assert.doesNotMatch(robotHtml, /← teleop/, robotHtml);
  assert.match(robotHtml, /CAN RecBus/, robotHtml);
  assert.doesNotMatch(robotHtml, /LiveBus/, robotHtml);

  studio.closeRecorded();
});
