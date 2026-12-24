// Recorded timeline, gap bands, alert latching, and synchronous panel tests
// split from recorded.test.tsx.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  AlertLevel,
  AlertTracker,
  type AlertLatch,
  type AlertSample
} from '../src/data/alerts';
import {
  alertMarks,
  bucketSeries,
  EMPTY_TIMELINE,
  GAP_MIN_WIDTH,
  gapBands,
  recordedModeLanes,
  RecordedSource,
  restartMarks,
  timelineAlertLatch
} from '../src/data/recorded';
import {
  decodeSeries,
  parseBounds,
  parseTimeline,
  ReviewError,
  type ReviewGap,
  type ReviewTimeline
} from '../src/data/review';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {demoDeclaredGraph, demoSystemGraph} from '../src/demo';
import {panelNode} from '../src/layout/tree';
import {eventsPanel} from '../src/panels/events';
import {hardwarePanel} from '../src/panels/hardware';
import {healthPanel} from '../src/panels/health';
import {plotColumn} from '../src/panels/plot';
import {PANELS} from '../src/panels/registry';
import {sessionPanel} from '../src/panels/session';
import {visionPanel} from '../src/panels/vision';
import {RecordedTransport} from '../src/shell/RecordedTransport';
import {WorkspaceArea, type WorkspaceCallbacks} from '../src/shell/WorkspaceArea';
import {parseDeclaredGraph, parseSystemGraph} from '../src/system';
import {
  BOUNDS,
  echoSnapshot,
  END,
  fakeClock,
  fakeServer,
  gap,
  info,
  json,
  SAMPLE_TIMELINE,
  seriesBuffer,
  SERVER,
  source,
  START
} from './recorded_test_helpers';

// REQ-OPS-41: bounds.json lists every GAP record; the parser keeps the well
// formed ones, reads an absent list (an older server) as none, and drops a
// malformed entry without losing the session.
test('bounds.json gaps parse; absent is none; a malformed entry is dropped', () => {
  const wire = {process: 'bridge', start_ns: '3000000000', end_ns: '4000000000',
                records: 12, dispatches: 3, sends: 4, closed_at_flush: false};
  const {gaps: _, ...older} = BOUNDS;
  assert.deepEqual(parseBounds(older).gaps, []);
  const parsed = parseBounds({...BOUNDS, gaps: [wire, {process: 'x', start_ns: -1},
                                                {...wire, end_ns: '2000000000'}]});
  assert.deepEqual(parsed.gaps, [wire]);
  assert.equal(parsed.start_ns, BOUNDS.start_ns);
});

// REQ-OPS-41: a gap is a band over its stretch of the scrub bar, never too
// narrow to see, and one at the very end stays inside the bar.
test('gap bands sit at their fraction of the session with a minimum width', () => {
  const bounds = {...BOUNDS, gaps: [
    gap(),
    gap({process: 'shooter', start_ns: '6000000000', end_ns: '6000000001'}),
    gap({start_ns: END.toString(), end_ns: END.toString(), closed_at_flush: true})
  ]};
  const [known, thin, last] = gapBands(bounds);
  // 2.5 s into a 10 s session, 1 s long.
  assert.ok(Math.abs(known.left - 0.25) < 1e-9);
  assert.ok(Math.abs(known.width - 0.1) < 1e-9);
  assert.match(known.title, /bridge/);
  assert.match(known.title, /1\.000 s/);
  assert.match(known.title, /120 records, 30 dispatches, 40 sends/);
  assert.doesNotMatch(known.title, /stop/);
  assert.ok(Math.abs(thin.left - 0.5) < 1e-9);
  assert.equal(thin.width, GAP_MIN_WIDTH);
  assert.ok(Math.abs(last.left + last.width - 1) < 1e-9);
  assert.equal(last.width, GAP_MIN_WIDTH);
  assert.match(last.title, /closed at the stop/);
});

// REQ-OPS-41: the status line counts the session's gaps, and says nothing
// when there are none; the transport draws one band per gap.
test('the recorded transport counts and draws log gaps', () => {
  const server = fakeServer(echoSnapshot);
  const plain = source(server);
  assert.equal(plain.playback.status, 'Recorded session s1');
  const gapped = new RecordedSource(SERVER, 's1', [], {...BOUNDS, gaps: [gap(), gap()]},
                                    server.fetchFn, fakeClock().clock);
  assert.equal(gapped.playback.status, 'Recorded session s1 · 2 log gaps');
  const noop = () => {};
  const html = (s: RecordedSource) => renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: s.playback})}>
        <RecordedTransport source={s} stepNs="1000000" onStepNs={noop} onClose={noop}/>
      </StudioProvider>);
  assert.equal(html(gapped).match(/class="scrub-gap"/g)?.length, 2);
  assert.doesNotMatch(html(plain), /scrub-gap/);
  plain.close();
  gapped.close();
});

// REQ-OPS-41, REQ-OPS-37, REQ-CONTRACT-29: RecordedSource.open fetches
// timeline.json and declared.json (treating 404 on declared.json as null),
// and parseTimeline rejects malformed payloads.
test('RecordedSource.open loads timeline and optional declared graph', async () => {
  const declaredJson = demoDeclaredGraph();
  const makeServer = (declaredStatus: number, manifestResponse?: Response) => fakeServer(url => {
    if (url.pathname.endsWith('/channels.json')) return json({channels: []});
    if (url.pathname.endsWith('/bounds.json')) return json(BOUNDS);
    if (url.pathname.endsWith('/timeline.json')) return json(SAMPLE_TIMELINE);
    if (url.pathname.endsWith('/declared.json')) {
      return declaredStatus === 200 ?
          new Response(declaredJson, {status: 200, headers: {'content-type': 'application/json'}}) :
          new Response('no declared graph\n', {status: declaredStatus});
    }
    if (url.pathname.endsWith('/manifest.json')) {
      return manifestResponse ?? new Response('no manifest\n', {status: 404});
    }
    return echoSnapshot(url);
  });

  const withDeclared = await RecordedSource.open(SERVER, 's1', {
    fetch: makeServer(200).fetchFn, clock: fakeClock().clock
  });
  assert.ok(withDeclared.declared);
  assert.equal(withDeclared.declared.nodes.length, parseDeclaredGraph(declaredJson).nodes.length);
  assert.equal(withDeclared.timeline.modes.length, 4);
  withDeclared.close();

  const withoutDeclared = await RecordedSource.open(SERVER, 's1', {
    fetch: makeServer(404).fetchFn, clock: fakeClock().clock
  });
  assert.equal(withoutDeclared.declared, null);
  withoutDeclared.close();

  assert.throws(() => parseTimeline({...EMPTY_TIMELINE, hardware_not_decoded: 'no'}), ReviewError);
  assert.throws(() => parseTimeline({
    ...EMPTY_TIMELINE,
    modes: [{start_ns: '10', end_ns: '5', mode: 'teleop', fms: false}]
  }), ReviewError);
  assert.throws(() => parseTimeline({
    ...EMPTY_TIMELINE,
    modes: [{start_ns: '1', end_ns: '5', mode: 'bogus', fms: false}]
  }), ReviewError);
  assert.throws(() => parseTimeline({
    ...EMPTY_TIMELINE,
    alerts: [{channel: 'a', level: 'fatal', start_ns: '1', end_ns: '2'}]
  }), ReviewError);
});

// REQ-OPS-41, REQ-OPS-37, REQ-OPS-51: RecordedSource derives events, modeBands,
// and playhead-aware alertLatch from timeline.json + bounds.gaps, and never
// misreports hardware_not_decoded as disabled.
test('RecordedSource derives events, modeBands, alertLatch and respects hardware_not_decoded', () => {
  const server = fakeServer(echoSnapshot);
  const gappedBounds = {...BOUNDS, gaps: [gap({start_ns: (START + 2_500_000_000n).toString(),
                                               end_ns: (START + 2_800_000_000n).toString()})]};
  const rec = new RecordedSource(SERVER, 's1', [], gappedBounds, server.fetchFn,
                                 fakeClock().clock, SAMPLE_TIMELINE, null);

  // Mode bands map 'auto' -> 'autonomous'.
  assert.deepEqual(rec.modeBands().map(b => b.mode),
                   ['disabled', 'autonomous', 'teleop', 'estop']);

  // Events are chronologically sorted and cover modes, alerts (raise+clear,
  // no false clear on active-to-end), crash+restart, and log gaps.
  const events = rec.events();
  for (let i = 1; i < events.length; i++) {
    assert.ok(BigInt(events[i].t_ns) >= BigInt(events[i - 1].t_ns), 'not sorted');
  }
  const titles = events.map(e => e.title);
  assert.ok(titles.includes('Disabled'), titles.join(', '));
  assert.ok(titles.includes('Enabled · autonomous'), titles.join(', '));
  assert.ok(titles.includes('FMS attached'), titles.join(', '));
  assert.ok(titles.includes('Enabled · teleop'), titles.join(', '));
  assert.ok(titles.includes('E-stop'), titles.join(', '));
  assert.ok(titles.includes('hw: link lost'), titles.join(', '));
  assert.ok(titles.includes('hw: link lost cleared'), titles.join(', '));
  assert.equal(titles.filter(t => t === 'hw: link lost cleared').length, 1);
  assert.ok(titles.includes('shooter crash'), titles.join(', '));
  assert.ok(titles.includes('shooter restarted (run 2)'), titles.join(', '));
  assert.ok(titles.includes('Log gap in bridge'), titles.join(', '));

  // alertLatch tracks active vs latched across playhead positions and returns
  // a stable reference until the playhead moves.
  const atStart = rec.alertLatch();
  assert.equal(atStart.alerts.length, 0);
  assert.equal(rec.alertLatch(), atStart);

  rec.seek((START + 2_000_000_000n).toString());
  const duringFirst = rec.alertLatch();
  assert.equal(duringFirst.alerts.length, 1);
  assert.equal(duringFirst.alerts[0].channel, 'hw/status/alert_error_link_lost');
  assert.equal(duringFirst.alerts[0].level, AlertLevel.Error);
  assert.equal(duringFirst.alerts[0].active, true);
  assert.equal(duringFirst.alerts[0].count, 1);

  rec.seek((START + 4_500_000_000n).toString());
  const afterClear = rec.alertLatch();
  assert.equal(afterClear.alerts.length, 2);
  assert.equal(afterClear.alerts[0].active, false);  // link lost cleared at 3s
  assert.equal(afterClear.alerts[1].channel, 'shooter/status/alert_warning_temp_high');
  assert.equal(afterClear.alerts[1].active, true);

  rec.seek(END.toString());
  const atEnd = rec.alertLatch();
  assert.equal(atEnd.alerts[0].active, true);  // second activation lasts to END
  assert.equal(atEnd.alerts[0].count, 2);
  assert.equal(atEnd.alerts[1].active, false);
  rec.close();

  // hardware_not_decoded: modeBands is empty and events emit a single notice,
  // never pretending the robot was disabled.
  const undecoded = new RecordedSource(
      SERVER, 's1', [], {...BOUNDS, hardware_not_decoded: 'protocol mismatch'},
      server.fetchFn, fakeClock().clock,
      {...EMPTY_TIMELINE, hardware_not_decoded: true}, null);
  assert.deepEqual(undecoded.modeBands(), []);
  assert.equal(undecoded.events().length, 1);
  assert.equal(undecoded.events()[0].title, 'Hardware packets not decoded');
  assert.doesNotMatch(undecoded.events()[0].title, /Disabled/);
  undecoded.close();
});

// What live Studio's AlertTracker is fed for a recorded timeline: one sample
// every `stepNs` from START up to and including `upTo`, carrying the Driver
// Station flags of the mode interval holding it (none between intervals) and
// every alert channel as 1 inside one of its intervals, else 0.
function samplesFromTimeline(timeline: ReviewTimeline, upTo: bigint,
                             stepNs: bigint): AlertSample[] {
  const toLevel = {error: AlertLevel.Error, warning: AlertLevel.Warning,
                   info: AlertLevel.Info} as const;
  const levels: Record<string, AlertLevel> = {};
  for (const a of timeline.alerts) levels[a.channel] = toLevel[a.level];
  const out: AlertSample[] = [];
  for (let t = START; t <= upTo; t += stepNs) {
    const channels: Record<string, number> = {};
    const mode = timeline.modes.find(m => BigInt(m.start_ns) <= t && t < BigInt(m.end_ns));
    if (mode) {
      const enabled = mode.mode === 'auto' || mode.mode === 'teleop' || mode.mode === 'test';
      channels['hw/state/driver_station/enabled'] = enabled ? 1 : 0;
      channels['hw/state/driver_station/autonomous'] = mode.mode === 'auto' ? 1 : 0;
      channels['hw/state/driver_station/teleop'] = mode.mode === 'teleop' ? 1 : 0;
    }
    for (const channel of Object.keys(levels)) {
      channels[channel] = timeline.alerts.some(a => a.channel === channel &&
          BigInt(a.start_ns) <= t && t < BigInt(a.end_ns)) ? 1 : 0;
    }
    out.push({timestamp_ns: t.toString(), channels, alerts: levels});
  }
  return out;
}

const s = (seconds: number) => START + BigInt(Math.round(seconds * 1e9));
const span = (from: number, to: number) => ({start_ns: s(from).toString(),
                                              end_ns: s(to).toString()});

// Two unkeyed matches: auto, a disabled gap, then teleop (one match), then
// disabled and a second teleop enable (the next match). An alert is raised
// before the first enable, one spans the first match's start, one is raised
// between the matches and one inside the second.
const TWO_MATCH_TIMELINE: ReviewTimeline = {
  ...EMPTY_TIMELINE,
  modes: [
    {...span(0, 2), mode: 'disabled', fms: false},
    {...span(2, 4), mode: 'auto', fms: false},
    {...span(4, 5), mode: 'disabled', fms: false},
    {...span(5, 7), mode: 'teleop', fms: false},
    {...span(7, 8), mode: 'disabled', fms: false},
    {...span(8, 10), mode: 'teleop', fms: false}
  ],
  alerts: [
    {channel: 'hw/status/alert_error_link_lost', level: 'error', ...span(0.5, 1)},
    {channel: 'shooter/status/alert_warning_temp_high', level: 'warning', ...span(1.5, 2.5)},
    {channel: 'intake/status/alert_info_jammed', level: 'info', ...span(7.2, 7.6)},
    {channel: 'hw/status/alert_error_link_lost', level: 'error', ...span(8.5, 9)}
  ]
};

// REQ-OPS-37: a recording latches what live Studio does, every alert raised
// since the current match began (as AlertTracker decides it) up to the
// playhead: an alert before the first enable or between matches is not in a
// later match's latch, one active as a match begins counts as raised then,
// and teleop after auto continues the match. Differential against
// AlertTracker fed the same timeline as samples, at playheads before, inside
// and between matches. Intended difference, not exercised: the timeline
// carries no FMS match number, so a recording starts a keyed match at its
// enable, not at the disabled sample where the number changed.
test('a recording latches alerts since the match at the playhead, as live does', () => {
  const step = 100_000_000n;
  const bounds = {...BOUNDS};
  const view = (latch: AlertLatch) => ({
    matchStart_ns: latch.matchStart_ns,
    alerts: latch.alerts.map(a => ({channel: a.channel, level: a.level, first_ns: a.first_ns,
                                    last_ns: a.last_ns, count: a.count, active: a.active}))
  });
  for (const timeline of [TWO_MATCH_TIMELINE, SAMPLE_TIMELINE]) {
    for (const playhead of [s(0.7), s(1.8), s(2), s(3), s(6), s(7.4), s(8), s(8.7), s(9.5)]) {
      const tracker = new AlertTracker();
      for (const sample of samplesFromTimeline(timeline, playhead, step)) tracker.push(sample);
      assert.deepEqual(view(timelineAlertLatch(bounds, timeline, playhead)),
                       view(tracker.latch()), `at ${playhead - START} ns`);
    }
  }
  // The second match's latch holds only what was raised in it.
  const second = timelineAlertLatch(bounds, TWO_MATCH_TIMELINE, s(9.5));
  assert.equal(second.matchStart_ns, s(8).toString());
  assert.deepEqual(second.alerts.map(a => a.channel), ['hw/status/alert_error_link_lost']);
});

// REQ-OPS-41, REQ-OPS-37: Events panel works on recordings and Health panel
// renders an honest recorded view without fabricating live registry liveness.
test('Events and Health panels render recorded sessions honestly', () => {
  assert.equal(eventsPanel.recorded, true);
  assert.equal(healthPanel.recorded, true);

  const server = fakeServer(echoSnapshot);
  const declared = parseDeclaredGraph(demoDeclaredGraph());
  const gappedBounds = {...BOUNDS, gaps: [gap()]};
  const rec = new RecordedSource(SERVER, 's1', [info('shooter/state/position_m')],
                                 gappedBounds, server.fetchFn, fakeClock().clock,
                                 SAMPLE_TIMELINE, declared);
  rec.seek((START + 7_000_000_000n).toString());

  // Even if studio.system holds a live graph from earlier, Health on a
  // recorded session must never show live registry counts or fabricate rows.
  const studio = createStaticStudio({
    system: {graph: parseSystemGraph(demoSystemGraph(50n)), stale: false}
  });
  studio.openRecorded(rec);

  const eventsHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <eventsPanel.component config={eventsPanel.defaultConfig}
                               setConfig={() => {}} instanceId="ev"/>
      </StudioProvider>);
  assert.match(eventsHtml, /Recorded timeline/);
  assert.match(eventsHtml, /shooter crash/);
  assert.match(eventsHtml, /hw: link lost/);
  assert.match(eventsHtml, /Log gap in bridge/);

  const healthHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <healthPanel.component config={healthPanel.defaultConfig}
                               setConfig={() => {}} instanceId="hl"/>
      </StudioProvider>);
  assert.match(healthHtml, /Live registry liveness is not present in recorded sessions/);
  assert.doesNotMatch(healthHtml, /Nodes live/);
  assert.doesNotMatch(healthHtml, /Frames forwarded/);
  assert.match(healthHtml, /Declared nodes/);
  assert.match(healthHtml, /shooter/);
  assert.match(healthHtml, /crash/);
  assert.match(healthHtml, /running/);  // end_ns === null handled honestly
  assert.match(healthHtml, /link lost/);
  assert.match(healthHtml, /log gap in bridge/);

  // Without declared.json, Health says so honestly.
  const noDecl = new RecordedSource(SERVER, 's1', [], BOUNDS, server.fetchFn,
                                    fakeClock().clock, EMPTY_TIMELINE, null);
  studio.openRecorded(noDecl);
  const noDeclHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <healthPanel.component config={healthPanel.defaultConfig}
                               setConfig={() => {}} instanceId="hl"/>
      </StudioProvider>);
  assert.match(noDeclHtml, /No declared graph \(graph\.json\) in this session/);
  assert.match(noDeclHtml, /No faults, restarts, alerts, or log gaps recorded/);
  studio.closeRecorded();
});

// REQ-OPS-41, REQ-OPS-51: RecordedTransport renders mode bands (or an undecoded
// bar), alert marks, restart/unclean-exit marks, and gap bands.
test('RecordedTransport renders timeline lanes for modes, alerts, restarts and gaps', () => {
  const server = fakeServer(echoSnapshot);
  const rec = new RecordedSource(SERVER, 's1', [], {...BOUNDS, gaps: [gap()]},
                                 server.fetchFn, fakeClock().clock, SAMPLE_TIMELINE, null);
  assert.equal(recordedModeLanes(rec.bounds, rec.timeline).length, 4);
  assert.equal(alertMarks(rec.bounds, rec.timeline).length, 3);
  assert.equal(restartMarks(rec.bounds, rec.timeline).length, 2);  // crash + restart

  const noop = () => {};
  const html = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: rec.playback})}>
        <RecordedTransport source={rec} stepNs="1000000" onStepNs={noop} onClose={noop}/>
      </StudioProvider>);
  assert.match(html, /class="scrub-mode disabled"/);
  assert.match(html, /class="scrub-mode autonomous"/);
  assert.match(html, /class="scrub-mode teleop"/);
  assert.match(html, /class="scrub-mode estop"/);
  assert.match(html, /class="scrub-alert error"/);
  assert.match(html, /class="scrub-alert warning"/);
  assert.match(html, /class="scrub-restart exit"/);
  assert.match(html, /class="scrub-restart restart"/);
  assert.match(html, /class="scrub-gap"/);
  rec.close();

  const undecoded = new RecordedSource(
      SERVER, 's1', [], {...BOUNDS, hardware_not_decoded: 'protocol mismatch'},
      server.fetchFn, fakeClock().clock,
      {...EMPTY_TIMELINE, hardware_not_decoded: true}, null);
  const undecodedHtml = renderToStaticMarkup(
      <StudioProvider studio={createStaticStudio({playback: undecoded.playback})}>
        <RecordedTransport source={undecoded} stepNs="1000000" onStepNs={noop} onClose={noop}/>
      </StudioProvider>);
  assert.match(undecodedHtml, /class="scrub-mode undecoded"/);
  assert.doesNotMatch(undecodedHtml, /class="scrub-mode disabled"/);
  undecoded.close();
});

// REQ-OPS-37, REQ-OPS-41: an alert that genuinely cleared on exact
// bounds.end_ns (active_at_end === false) emits a cleared event and reads
// active: false at playhead === bounds.end_ns, whereas active_at_end === true
// stays active without a false cleared event.
test('alert clearing on exact bounds.end_ns is not active at end', () => {
  const server = fakeServer(echoSnapshot);
  const timeline: ReviewTimeline = parseTimeline({
    ...EMPTY_TIMELINE,
    alerts: [
      {
        channel: 'hw/status/alert_error_link_lost',
        level: 'error',
        start_ns: (START + 2_000_000_000n).toString(),
        end_ns: END.toString(),
        active_at_end: false
      },
      {
        channel: 'shooter/status/alert_warning_temp_high',
        level: 'warning',
        start_ns: (START + 3_000_000_000n).toString(),
        end_ns: END.toString(),
        active_at_end: true
      }
    ]
  });
  const rec = new RecordedSource(SERVER, 's1', [], BOUNDS, server.fetchFn,
                                 fakeClock().clock, timeline, null);
  const titles = rec.events().map(e => e.title);
  assert.ok(titles.includes('hw: link lost cleared'), titles.join(', '));
  assert.ok(!titles.includes('shooter: temp high cleared'), titles.join(', '));

  // Just before END both alerts are active; at exact END only the held one is.
  rec.seek((END - 1n).toString());
  const beforeEnd = new Map(rec.alertLatch().alerts.map(a => [a.channel, a.active]));
  assert.equal(beforeEnd.get('hw/status/alert_error_link_lost'), true);
  assert.equal(beforeEnd.get('shooter/status/alert_warning_temp_high'), true);

  rec.seek(END.toString());
  const atEnd = new Map(rec.alertLatch().alerts.map(a => [a.channel, a.active]));
  assert.equal(atEnd.get('hw/status/alert_error_link_lost'), false);
  assert.equal(atEnd.get('shooter/status/alert_warning_temp_high'), true);
  rec.close();

  assert.throws(() => parseTimeline({
    ...EMPTY_TIMELINE,
    alerts: [{channel: 'a', level: 'error', start_ns: '1', end_ns: '2', active_at_end: 'no'}]
  }), ReviewError);
});

// REQ-OPS-41: for target-lane channels (<subsystem>/target/<source>/*), the
// writer process is <source>, not <subsystem>: a <source> gap or restart breaks
// its target lane, while a <subsystem> crash/restart does not spuriously break it.
test('bucketSeries attributes target-lane breaks to the source writer, not the subsystem', () => {
  const buckets = decodeSeries(seriesBuffer([
    {t: [2e9, 5e9, 8e9], min: [1, 2, 3], max: [1, 2, 3], last: [1, 2, 3], count: [1, 1, 1]},
    {t: [2e9, 5e9, 8e9], min: [10, 20, 30], max: [10, 20, 30], last: [10, 20, 30], count: [1, 1, 1]}
  ]), 2);
  const gaps: ReviewGap[] = [
    gap({process: 'teleop', start_ns: '3000000000', end_ns: '4000000000'})
  ];
  const runs = [
    // Zero-width run_restart (prev.end_ns === null) on drivetrain at 6.5 s
    // must NOT spuriously break drivetrain/target/teleop/vx_mps.
    {node: 'drivetrain', start_ns: '0', end_ns: null, reason: 'crash'},
    {node: 'drivetrain', start_ns: '6500000000', end_ns: '10000000000', reason: 'stop'}
  ];
  const series = bucketSeries(
      ['drivetrain/target/teleop/vx_mps', 'drivetrain/state/vx_mps'],
      buckets, '0', 0n, 10_000_000_000n, gaps, runs);
  assert.deepEqual([...series.times], [2, 3.5, 5, 6.5, 8]);
  assert.deepEqual(plotColumn(series.values['drivetrain/target/teleop/vx_mps'],
                              series.count!['drivetrain/target/teleop/vx_mps']),
                   [1, null, 2, undefined, 3]);
  assert.deepEqual(plotColumn(series.values['drivetrain/state/vx_mps'],
                              series.count!['drivetrain/state/vx_mps']),
                   [10, undefined, 20, null, 30]);
});

// REQ-OPS-41: the panel registry exposes 14 recorded-capable panels and 5
// live-only panels (agent, sim_ds, system, timing, tuning), and WorkspaceArea
// explains why each live-only panel is unavailable for recordings.
test('panel registry splits into 14 recorded panels and 5 live-only panels with reasons', () => {
  const recordedIds = PANELS.filter(p => p.recorded === true).map(p => p.id).sort();
  const liveOnlyIds = PANELS.filter(p => !p.recorded).map(p => p.id).sort();
  assert.deepEqual(recordedIds, [
    'auto', 'events', 'field', 'frames', 'hardware', 'health', 'inspector',
    'plot', 'pose3d', 'robot', 'session', 'subsystems', 'swerve', 'vision'
  ]);
  assert.deepEqual(liveOnlyIds, ['agent', 'sim_ds', 'system', 'timing', 'tuning']);

  const server = fakeServer(echoSnapshot);
  const rec = source(server);
  const studio = createStaticStudio();
  studio.openRecorded(rec);
  const callbacks: WorkspaceCallbacks = {
    onSplit() {}, onClose() {}, onSwitch() {}, onConfig() {},
    onResize() {}, onMaximize() {}, onFocusPanel() {}
  };
  for (const id of liveOnlyIds) {
    const html = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <WorkspaceArea root={panelNode(id, 'p1', undefined)} maximized={null}
                         callbacks={callbacks}/>
        </StudioProvider>);
    assert.match(html, /Live-only:/, id);
    assert.doesNotMatch(html, /Not available for recorded sessions yet/, id);
  }
  studio.closeRecorded();
});

// REQ-OPS-41: RecordedSource.open loads /review/<id>/manifest.json, and the
// Session panel renders manifest header + process table (restarts, exit codes,
// delivery loss, records, log paths) with live registry columns (Alive, Loop,
// Latency) shown as '—'.
test('Session panel renders recorded manifest without fabricating live registry state', async () => {
  const rawManifest = readFileSync(new URL('./session_manifest.json', import.meta.url), 'utf8');
  const declaredJson = demoDeclaredGraph();
  const server = fakeServer(url => {
    if (url.pathname.endsWith('/channels.json')) return json({channels: []});
    if (url.pathname.endsWith('/bounds.json')) return json(BOUNDS);
    if (url.pathname.endsWith('/timeline.json')) return json(EMPTY_TIMELINE);
    if (url.pathname.endsWith('/declared.json')) {
      return new Response(declaredJson, {status: 200, headers: {'content-type': 'application/json'}});
    }
    if (url.pathname.endsWith('/manifest.json')) {
      return new Response(rawManifest, {status: 200, headers: {'content-type': 'application/json'}});
    }
    return echoSnapshot(url);
  });
  const rec = await RecordedSource.open(SERVER, 's1', {
    fetch: server.fetchFn, clock: fakeClock().clock
  });
  assert.equal(rec.manifest?.session_id, '1794813782');
  assert.equal(rec.manifestError, '');

  // Even when studio.system holds a live graph from earlier, Session in
  // recorded mode must ignore it and render '—' for Alive/Loop/Latency.
  const studio = createStaticStudio({
    system: {
      graph: parseSystemGraph(demoSystemGraph(50n)),
      stale: false,
      rates: {'telemetry 0': 50}
    }
  });
  studio.openRecorded(rec);
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <sessionPanel.component config={sessionPanel.defaultConfig}
                                setConfig={() => {}} instanceId="sess"/>
      </StudioProvider>);
  const text = html.replace(/<[^>]*>/g, ' ').replace(/\s+/g, ' ');
  assert.match(text, /1794813782/);
  assert.match(text, /MANIFEST ∪ DECLARED/);
  assert.match(text, /telemetry delivery loss .*wake failures 1 · stalled arms 2/);
  assert.match(text, /hardware_node delivery loss .*skipped requests 3 \(swerve_module 3\)/);
  assert.match(text, /hardware_node\.tlog/);
  assert.doesNotMatch(text, /\blive\b/);
  assert.doesNotMatch(text, /50\.0 Hz/);
  studio.closeRecorded();

  // Malformed manifest.json does not fail RecordedSource.open; Session reports
  // the parse error cleanly.
  const badServer = fakeServer(url => {
    if (url.pathname.endsWith('/channels.json')) return json({channels: []});
    if (url.pathname.endsWith('/bounds.json')) return json(BOUNDS);
    if (url.pathname.endsWith('/timeline.json')) return json(EMPTY_TIMELINE);
    if (url.pathname.endsWith('/declared.json')) return new Response('', {status: 404});
    if (url.pathname.endsWith('/manifest.json')) return new Response('{bad', {status: 200});
    return echoSnapshot(url);
  });
  const badRec = await RecordedSource.open(SERVER, 's1', {
    fetch: badServer.fetchFn, clock: fakeClock().clock
  });
  assert.equal(badRec.manifest, null);
  assert.match(badRec.manifestError, /Invalid manifest/);
  badRec.close();
});

// REQ-OPS-41, REQ-OPS-51: studio_review returns HTTP 404 on unknown channel
// names (which pauses playback), so HardwarePanel on hardware_not_decoded (or
// partial /hw/status) and VisionPanel on minimal camera/estimator recordings
// must never request channels absent from the dictionary.
test('HardwarePanel and VisionPanel never request absent channels on recorded sessions', async () => {
  // 1. HardwarePanel on hardware_not_decoded: zero /series requests.
  const undecodedServer = fakeServer(echoSnapshot);
  const undecoded = new RecordedSource(
      SERVER, 's1', [],
      {...BOUNDS, hardware_not_decoded: 'protocol mismatch'},
      undecodedServer.fetchFn, fakeClock().clock,
      {...EMPTY_TIMELINE, hardware_not_decoded: true}, null);
  const studio = createStaticStudio();
  studio.openRecorded(undecoded);
  const undecodedHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <hardwarePanel.component config={hardwarePanel.defaultConfig}
                                 setConfig={() => {}} instanceId="hw"/>
      </StudioProvider>);
  assert.match(undecodedHtml, /protocol mismatch/);
  assert.equal(undecodedServer.of('/series').length, 0);
  studio.closeRecorded();

  // 2. VisionPanel on minimal camera (pose/x_m + x_std_m + tag_count only)
  //    and minimal estimator (observation_accepted_count only): never requests
  //    absent camera/estimator fields.
  const minimalChannels = [
    'front_cam/state/pose/x_m',
    'front_cam/state/x_std_m',
    'front_cam/state/tag_count',
    'pose_estimator/state/observation_accepted_count'
  ].map(info);
  const present = new Set(minimalChannels.map(c => c.name));
  const visServer = fakeServer(echoSnapshot);
  const minimalRec = new RecordedSource(
      SERVER, 's1', minimalChannels, BOUNDS, visServer.fetchFn,
      fakeClock().clock, EMPTY_TIMELINE, null);
  studio.openRecorded(minimalRec);
  const visHtml = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="vis"/>
      </StudioProvider>);
  assert.match(visHtml, /front_cam/);
  assert.match(visHtml, /POSE_ESTIMATOR/);
  const visRequested = visServer.of('/series').flatMap(
      call => call.url.searchParams.get('c')!.split(','));
  assert.ok(visRequested.length > 0);
  for (const chName of visRequested) {
    assert.ok(present.has(chName), `VisionPanel requested absent channel ${chName}`);
  }
  studio.closeRecorded();
});

// REQ-OPS-30: recorded Health panel lists manifest.studio_bridge_left_out under
// Attention so reviewers see why live Studio was absent in that session.
test('RecordedHealthPanel surfaces manifest studio_bridge_left_out under Attention', () => {
  const server = fakeServer(echoSnapshot);
  const reason = 'this bundle carries no Studio (its talos_bundle sets no studio_bridge and studio_webroot)';
  const manifest = {
    session_id: '42',
    config_path: '/robot.toml',
    config_sha256: 'abc',
    output_dir: '/tmp/session',
    simulation: false,
    start_wall_ns: '1000',
    end_wall_ns: '2000',
    studio_bridge_left_out: reason,
    nodes: []
  };
  const rec = new RecordedSource(SERVER, 's1', [], BOUNDS, server.fetchFn,
                                 fakeClock().clock, EMPTY_TIMELINE, null, manifest);
  const studio = createStaticStudio({});
  studio.openRecorded(rec);
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <healthPanel.component config={healthPanel.defaultConfig}
                               setConfig={() => {}} instanceId="hl"/>
      </StudioProvider>);
  assert.ok(html.includes('data-code="studio-bridge-left-out"'), html);
  assert.ok(html.includes(reason), html);
  studio.closeRecorded();
});
