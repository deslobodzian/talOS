// Driver dashboard painter, refusal handling, live layout reload, and widget
// boundary tests split from drive.test.ts.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import type {FieldSize} from '../src/data/manifest';
import {dictionaryId, encodeDictionaryPages, encodeValuePages, rawFromDouble} from '../src/encode';
import {CONNECTING_GRACE_MS, DECODE_RETRY_MS, DriveModel, RECONNECT_MS, RENDER_MS, REPLACED_CODE, STALE_MS} from '../src/drive/feed';
import {type CheckItem, type Layout, layoutsEqual, parseLayout, trackedChannels} from '../src/drive/layout';
import {fetchAndParseLayout, type LayoutFetchResult, LayoutReloader, loadField} from '../src/drive/reload';
import {checkPasses, esc, gridStyle, METRICS, outOfView, outOfViewText, Painter, patchFieldElement, renderDashboard, renderGridWidgets, renderStatus, renderWidget, type Surface} from '../src/drive/view';
import {
  CHANNELS,
  DICTIONARY_ID,
  FakeSocket,
  fakeTimers,
  FIELD,
  harness,
  header,
  INDEX,
  LAYOUT,
  LINK_LOST,
  NOMINAL,
  OWNER_TIMED_OUT,
  POSE,
  PROTOCOL_MISMATCH,
  render,
  update,
  widgetHtml
} from './drive_test_helpers';

// A Surface of plain objects that lays out like a browser: `grid` holds the
// element at each index, so a test can tell a kept element from a replaced
// one by identity. Each element's list body holds its `<li>` rows, ROW px
// each, in a cell that leaves it ROOM px. A detached element has no layout
// box: its scroll offset reads 0 and setting one does nothing. A new body
// fills its cell (ROOM px) until fit() snaps it to whole rows, and its
// scroll offset is clamped to what it can scroll at that moment.
const ROW = METRICS.row, ROOM = 100;
type FakeElement = {html: string; top: number; attached: boolean; height: number; content: number};
function fakeSurface() {
  const page = {status: '', drawError: '', errored: false, grid: [] as FakeElement[], puts: 0};
  const surface: Surface<FakeElement> = {
    status: html => {
      page.status = html;
    },
    drawError: html => {
      page.drawError = html;
    },
    create: html => ({html, top: 0, attached: false, height: ROOM,
                      content: (html.match(/<li>/g)?.length ?? 0) * ROW}),
    put: (index, next, previous) => {
      if (previous) previous.attached = false;
      next.attached = true;
      page.grid[index] = next;
      page.puts++;
    },
    remove: (index, previous) => {
      previous.attached = false;
      if (page.grid[index] === previous) page.grid.splice(index, 1);
    },
    fit: e => {
      if (e.attached) e.height = Math.floor(ROOM / ROW) * ROW;
    },
    scrollTop: e => e.attached ? e.top : 0,
    setScrollTop: (e, top) => {
      if (e.attached) e.top = Math.max(0, Math.min(top, e.content - e.height));
    },
    errored: on => {
      page.errored = on;
    }
  };
  return {page, surface};
}
const rows = (n: number) => `<section><ul>${'<li>row</li>'.repeat(n)}</ul></section>`;

// REQ-OPS-49: the page redraws every RENDER_MS and with a live producer some
// widget changes nearly every frame. A widget whose markup did not change
// keeps its element (a list's scroll position and a row's tooltip survive);
// one whose rows changed is replaced and keeps its list's scroll position.
// Scenario: the driver scrolls the subsystems list down and a restart count
// changes; the new list must not start at the top. Scrolled to its bottom,
// it must stay at its bottom (its last row whole), not lose the part of a
// row its body is shorter by once snapped to whole rows.
test('the painter replaces only a changed widget and keeps a list scrolled', () => {
  const {page, surface} = fakeSurface();
  const painter = new Painter(surface);
  // As the page does: each paint, then every list snapped to whole rows.
  const paint = (graph: string, nodes: string) => {
    painter.paint(() => '<div>OK</div>', () => [graph, nodes]);
    page.grid.forEach(e => surface.fit(e));
  };
  paint('<section>graph 1</section>', rows(10));
  const [graph, list] = page.grid;
  assert.ok(graph && list, 'the first paint did not draw every widget');
  surface.setScrollTop(list, 2 * ROW);  // the driver scrolled the list
  paint('<section>graph 2</section>', rows(10));
  assert.notEqual(page.grid[0], graph, 'a changed widget is not repainted');
  assert.equal(page.grid[1], list, 'an unchanged list is replaced, losing its scroll and hover');
  paint('<section>graph 2</section>', rows(11));
  assert.notEqual(page.grid[1], list, 'a list whose rows changed is not repainted');
  assert.equal(surface.scrollTop(page.grid[1]), 2 * ROW, 'a repainted list returns to its top');
  // Scrolled to the bottom: 11 rows in a body of 4 whole rows.
  const bottom = 11 * ROW - Math.floor(ROOM / ROW) * ROW;
  surface.setScrollTop(page.grid[1], bottom);
  assert.equal(surface.scrollTop(page.grid[1]), bottom);
  paint('<section>graph 2</section>', `${rows(11)} `);
  assert.equal(surface.scrollTop(page.grid[1]), bottom,
               'a list scrolled to its bottom no longer is after a repaint (its last row cut)');
});

// REQ-OPS-49: a list that scrolls says how many rows are out of view. Rows
// 22 px tall in two columns, 14 rows on 7 lines, a body 100 px tall scrolled
// to 30: lines at 0 and 22 are above (cut by the top edge counts), 44 to 88
// show, 110 and 132 are below.
test('the out-of-view count of a scrolled list', () => {
  const tops = [0, 1, 2, 3, 4, 5, 6].flatMap(line => [line * 22, line * 22]);
  assert.deepEqual(outOfView(tops, 22, 100, 0), {above: 0, below: 6});
  assert.deepEqual(outOfView(tops, 22, 100, 30), {above: 4, below: 4});
  assert.deepEqual(outOfView(tops, 22, 154, 0), {above: 0, below: 0});
  assert.equal(outOfViewText({above: 4, below: 4}), '4 above · +4 below');
  assert.equal(outOfViewText({above: 0, below: 0}), '');
});

// REQ-OPS-49, REQ-OPS-36: a widget drawing fault keeps the top status line
// visible (and live as link status changes), shows a DRAWING ERROR row
// telling the operator to reload, and marks the grid while keeping its last
// elements. If drawing the status line itself throws, the status slot shows
// DRAWING ERROR; the next good draw clears the mark and repaints cleanly.
test('a drawing error keeps the status line, says to reload, and clears on recovery', () => {
  const {page, surface} = fakeSurface();
  const painter = new Painter(surface);
  const okStatus = '<div class="status link-ok"><b>OK</b> Connected</div>';
  const lostStatus = '<div class="status link-roborio"><b>ROBORIO LINK</b> RoboRIO link lost</div>';
  const goodWidgets = () => ['<section>grid</section>'];

  painter.paint(() => okStatus, goodWidgets);
  const shown = page.grid[0];
  // A widget throws while the RoboRIO link also drops: the status line
  // updates and stays visible, while the DRAWING ERROR row tells the driver
  // to reload.
  painter.paint(() => lostStatus, () => {
    throw new Error('<x-fault>');
  });
  assert.equal(page.errored, true, 'a drawing error leaves the grid unmarked');
  assert.equal(page.grid[0], shown);
  assert.equal(page.status, lostStatus, 'a widget drawing error overwrote the top status line');
  assert.match(page.drawError, /link-error/);
  assert.match(page.drawError, /DRAWING ERROR/);
  assert.match(page.drawError, /reload the page/i);
  assert.ok(page.drawError.includes(esc('<x-fault>')), page.drawError);

  // Recovery clears the DRAWING ERROR row and grid mark.
  painter.paint(() => okStatus, goodWidgets);
  assert.equal(page.errored, false);
  assert.equal(page.drawError, '', 'the DRAWING ERROR row was not cleared on recovery');
  assert.equal(page.status, okStatus);

  // If drawing the status line itself throws, the status slot falls back to
  // DRAWING ERROR telling the operator to reload, and recovers on the next
  // good draw even when the status text matches the pre-fault status.
  painter.paint(() => {
    throw new Error('<x-status-fault>');
  }, goodWidgets);
  assert.equal(page.errored, true);
  assert.equal(page.drawError, '');
  const fallbackStatus: string = page.status;
  assert.match(fallbackStatus, /link-error.*DRAWING ERROR.*reload the page/i);
  assert.ok(fallbackStatus.includes(esc('<x-status-fault>')), fallbackStatus);
  painter.paint(() => okStatus, goodWidgets);
  assert.equal(page.errored, false);
  assert.equal(page.status, okStatus, 'the status line was not repainted after a status drawing error');
});

// REQ-OPS-34, REQ-OPS-36: when the bridge runs in refusal
// mode (`--refusal-file`) and sends a `talos.drive.summary` with
// `launch_refused: true` and `refusal_reason`, `/drive` renders a clear
// `LAUNCH REFUSED` banner with the exact escaped refusal reason instead of
// blaming `BRIDGE LINK` or `TELEMETRY`, even with no telemetry ticks.
test('a refused launch renders LAUNCH REFUSED with its reason instead of BRIDGE LINK', () => {
  const minimalLayout = parseLayout({
    title: 'Drive',
    columns: 1,
    rows: 1,
    update_hz: 5,
    alerts: false,
    channels: [],
    widgets: []
  });
  const h = harness(minimalLayout);
  h.model.start(0);
  h.socket().onopen!();
  const reason = 'error: motor_py: unread parameter key <unread.value_m>';
  h.socket().send(JSON.stringify({
    kind: 'talos.drive.summary',
    session: '',
    supervised: false,
    registry: false,
    launch_refused: true,
    refusal_reason: reason,
    nodes: [],
    omitted: 0
  }));

  // Immediate status and past CONNECTING_GRACE_MS with only heartbeats: stays
  // LAUNCH REFUSED, never BRIDGE LINK or TELEMETRY.
  for (let t = 0; t <= CONNECTING_GRACE_MS + 500; t += 100) {
    h.at(t);
    if (t > 0) h.socket().send('{"kind":"talos.drive.heartbeat"}');
    const status = h.model.status(t);
    assert.equal(status.link, 'refused', `${t} ms: got ${status.link} (${status.text})`);
    assert.equal(status.text, reason);
  }

  const statusHtml = renderStatus(h.model, h.clock.now);
  assert.match(statusHtml, /class="status link-refused"/);
  assert.match(statusHtml, /<b>LAUNCH REFUSED<\/b>/);
  assert.ok(statusHtml.includes(esc(reason)), statusHtml);
  assert.doesNotMatch(statusHtml, /BRIDGE LINK/);
  assert.doesNotMatch(statusHtml, /TELEMETRY/);

  const pageHtml = renderDashboard(minimalLayout, h.model, h.clock.now);
  assert.match(pageHtml, /class="w refusal-banner"/);
  assert.match(pageHtml, /LAUNCH REFUSED/);
  assert.ok(pageHtml.includes(esc(reason)), pageHtml);
  assert.doesNotMatch(pageHtml, /BRIDGE LINK/);

  // After a reconnect to a healthy session, LAUNCH REFUSED clears.
  h.socket().onclose!({code: 1006, reason: ''});
  h.at(h.clock.now + RECONNECT_MS);
  h.socket().onopen!();
  h.socket().send(
      ...encodeDictionaryPages(header(1), CHANNELS),
      ...update(1, NOMINAL, true),
      ...update(2, {}, false));
  assert.equal(h.model.status(h.clock.now).link, 'ok');
});

// Flushes pending Promise microtasks so async layout fetches resolve without
// wall-clock sleeps.
async function flushMicrotasks() {
  for (let i = 0; i < 6; i++) await Promise.resolve();
}

const okJson = (value: unknown): LayoutFetchResult => ({
  ok: true, status: 200, json: async () => value
});

// REQ-DEV-51: the dashboard reads the field again on each reconnect or new
// session; a /manifest.json response from an earlier request that settles
// after a later one's must not overwrite the later session's field.
test('a stale manifest response never overwrites a newer session field', async () => {
  const manifestWith = (field: FieldSize) => JSON.stringify({
    session_id: 1, config_path: '/robot.toml', config_sha256: 'abc',
    output_dir: '/tmp/session', simulation: true, field,
    start_wall_ns: 0, end_wall_ns: 0, nodes: []
  });
  const pending: ((response: Response) => void)[] = [];
  const saved = globalThis.fetch;
  globalThis.fetch = (() => new Promise<Response>(resolve => pending.push(resolve))) as typeof fetch;
  try {
    const model = {field: null as FieldSize|null};
    const older = loadField(model as unknown as DriveModel);
    const newer = loadField(model as unknown as DriveModel);
    assert.equal(pending.length, 2);
    pending[1](new Response(manifestWith(FIELD)));
    await newer;
    assert.deepEqual(model.field, FIELD);
    pending[0](new Response(manifestWith({length_m: 3, width_m: 2})));
    await older;
    assert.deepEqual(model.field, FIELD, 'the older request overwrote the newer field');
  } finally {
    globalThis.fetch = saved;
  }
});

// REQ-OPS-34, REQ-OPS-36, REQ-OPS-37, REQ-OPS-39: after a bridge restart with
// an edited dashboard layout (or transitioning out of refusal mode), /drive
// re-fetches /drive/layout.json on WebSocket reconnect, updates the title,
// grid, widgets, tracked channels and carried-channel mask in place (removing
// excess widgets), and keeps latched alerts and connect-time keyframe
// staleness intact without a page reload.
test('reloads an edited layout on WebSocket reconnect without losing latched alerts', async () => {
  const editedJson = {
    title: 'Practice Drive',
    columns: 6,
    rows: 4,
    update_hz: 20,
    alerts: true,
    channels: ['hw/status/battery_v', LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [
      {kind: 'alerts', at: [0, 0, 3, 4], title: 'Alerts', channels: {}},
      {kind: 'number', at: [3, 0, 3, 2], title: 'Voltage', label: 'Voltage',
       precision: 2, channels: {channel: 'hw/status/battery_v'}},
      {kind: 'graph', at: [3, 2, 3, 2], title: 'Battery trace',
       series: ['hw/status/battery_v'], window_s: 10, channels: {}},
    ]
  };
  let activeLayout: Layout = LAYOUT;
  let title = LAYOUT.title;
  let style = gridStyle(LAYOUT);
  let clearCount = 0;
  const fetches: {url: string; cache: string}[] = [];
  let nextResponse: () => Promise<LayoutFetchResult> = async () => okJson(editedJson);

  const h = harness(activeLayout);
  const {page, surface} = fakeSurface();
  const painter = new Painter(surface);
  const clock = {now: 0, wall: 1e12};
  const {timers} = fakeTimers(clock);
  const paint = () => painter.paint(
      () => renderStatus(h.model, h.clock.now, activeLayout.skipped),
      () => renderGridWidgets(activeLayout, h.model, h.clock.now),
      reloader.error);

  const reloader = new LayoutReloader(
      activeLayout,
      signal => fetchAndParseLayout((url, init) => {
        fetches.push({url, cache: init.cache});
        return nextResponse();
      }, '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h.model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) {
            activeLayout = next;
            h.model.setLayout(trackedChannels(next), next);
            title = next.title;
            style = gridStyle(next);
            painter.clearWidgets();
            clearCount++;
          }
          paint();
        },
        onError: () => paint()
      });
  h.model.onLayoutCheck = reason => reloader.trigger(reason);
  h.model.onDisconnect = () => reloader.cancelPending();

  // Initial connect: no redundant fetch on the very first open.
  h.connect(0);
  paint();
  assert.equal(fetches.length, 0, 'initial connect should not duplicate initial layout fetch');
  assert.equal(page.grid.length, LAYOUT.widgets.length);

  // Latch a warning alert and record flywheel history before the restart.
  h.at(50);
  h.socket().send(...update(2, {[OWNER_TIMED_OUT]: 1}, false));
  h.at(150);
  h.socket().send(...update(3, {[OWNER_TIMED_OUT]: 0}, false));
  assert.ok(h.model.history('shooter/state/flywheel_velocity_rps').length > 0);
  assert.equal(h.model.alerts.latch().alerts.length, 1);

  // Bridge restarts with the edited layout.
  h.socket().onclose!({code: 1006, reason: ''});
  h.at(RECONNECT_MS);
  h.socket().onopen!();
  await flushMicrotasks();

  assert.deepEqual(fetches, [{url: '/drive/layout.json', cache: 'no-store'}]);
  assert.equal(clearCount, 1);
  assert.equal(title, 'Practice Drive');
  assert.match(style, /repeat\(6,minmax\(0,1fr\)\).*repeat\(4,minmax\(0,1fr\)\)/);
  assert.equal(page.grid.length, 3, 'removed widgets from the old layout must not linger');
  assert.equal(page.errored, false);
  assert.equal(page.drawError, '');
  // Tracked channels updated: removed flywheel history dropped, new battery_v seeded/tracked.
  assert.equal(h.model.history('shooter/state/flywheel_velocity_rps').length, 0);
  assert.equal(h.model.history('hw/status/battery_v').length, 1);

  // Connect-time keyframe stays stale until a newer tick arrives, and latched
  // alerts survive intact in the reloaded Alerts widget.
  h.socket().send(...encodeDictionaryPages(header(10), CHANNELS),
                  ...update(10, {...NOMINAL, 'hw/status/battery_v': 12.42}, true));
  paint();
  assert.match(page.grid[1].html, /STALE/);
  assert.match(page.grid[1].html, /12\.42/);
  assert.match(page.grid[0].html, /owner timed out.*×1/);
  h.at(RECONNECT_MS + 100);
  h.socket().send(...update(11, {'hw/status/battery_v': 12.45}, false));
  paint();
  assert.doesNotMatch(page.grid[1].html, /STALE/);
  assert.match(page.grid[1].html, /12\.45/);
  assert.deepEqual(h.model.history('hw/status/battery_v').map(p => p.v), [12.61, 12.42, 12.45]);

  // Also verify refusal-mode (channels: []) -> normal layout updates `carried`
  // so RoboRIO link status is judged again after recovery.
  const minimalLayout = parseLayout({
    title: 'Drive', columns: 1, rows: 1, update_hz: 5, alerts: false, channels: [], widgets: []
  });
  let carriedLayout = minimalLayout;
  const h2 = harness(carriedLayout);
  const r2 = new LayoutReloader(
      carriedLayout,
      signal => fetchAndParseLayout(() => Promise.resolve(okJson(editedJson)),
                                    '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h2.model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) {
            carriedLayout = next;
            h2.model.setLayout(trackedChannels(next), next);
          }
        },
        onError: () => {}
      });
  h2.model.onLayoutCheck = reason => r2.trigger(reason);
  h2.connect(0, {...NOMINAL, [LINK_LOST]: 1});
  assert.equal(h2.model.status(0).link, 'ok', 'minimal layout does not judge RoboRIO link');
  h2.socket().onclose!({code: 1006, reason: ''});
  h2.at(RECONNECT_MS);
  h2.socket().onopen!();
  await flushMicrotasks();
  h2.socket().send(...encodeDictionaryPages(header(20), CHANNELS),
                   ...update(20, {...NOMINAL, [LINK_LOST]: 1}, true),
                   ...update(21, {}, false));
  assert.equal(h2.model.status(RECONNECT_MS).link, 'roborio',
               'reloaded layout must update carried channels so RoboRIO link is judged');
});

// REQ-OPS-36, REQ-OPS-49: a reconnect to an unchanged layout (even with
// differently ordered keys in JSON) does not tear down the grid or disturb
// list element identity and scroll position.
test('keeps grid elements and list scroll position when reconnect serves an unchanged layout', async () => {
  const rawLayout = JSON.parse(
      readFileSync(new URL('./drive_layout_competition.json', import.meta.url), 'utf8'));
  // Reverse channel key order on a widget to prove structural equality.
  const reordered = structuredClone(rawLayout);
  const matchWidget = reordered.widgets.find((w: {kind: string}) => w.kind === 'match');
  matchWidget.channels = Object.fromEntries(Object.entries(matchWidget.channels).reverse());
  assert.ok(layoutsEqual(LAYOUT, parseLayout(reordered)));

  let onLayoutCalls = 0;
  const h = harness(LAYOUT);
  const {page, surface} = fakeSurface();
  const painter = new Painter(surface);
  const clock = {now: 0, wall: 1e12};
  const {timers} = fakeTimers(clock);
  const reloader = new LayoutReloader(
      LAYOUT,
      signal => fetchAndParseLayout(() => Promise.resolve(okJson(reordered)),
                                    '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h.model.connection === 'open',
        onLayout: () => {
          onLayoutCalls++;
        },
        onError: () => assert.fail('unexpected layout error')
      });
  h.model.onLayoutCheck = reason => reloader.trigger(reason);

  const summary = JSON.stringify({
    kind: 'talos.drive.summary', session: '42', supervised: true, registry: true, omitted: 0,
    nodes: Array.from({length: 10}, (_, i) => ({
      name: `node_${i}`, alive: true, critical: true, restarts: 0, quarantined: false, drives: null
    }))
  });
  h.connect(0);
  h.socket().send(summary);
  const paint = () => {
    painter.paint(
        () => renderStatus(h.model, h.clock.now, LAYOUT.skipped),
        () => renderGridWidgets(LAYOUT, h.model, h.clock.now),
        reloader.error);
    page.grid.forEach(e => surface.fit(e));
  };
  paint();
  const subIdx = LAYOUT.widgets.findIndex(w => w.kind === 'subsystems');
  const subElement = page.grid[subIdx];
  surface.setScrollTop(subElement, 2 * ROW);
  assert.equal(surface.scrollTop(subElement), 2 * ROW);

  // Reconnect with identical layout: onLayout is not called and element survives.
  h.socket().onclose!({code: 1006, reason: ''});
  h.at(RECONNECT_MS);
  h.socket().onopen!();
  await flushMicrotasks();
  assert.equal(onLayoutCalls, 0, 'unchanged layout must not trigger grid teardown');
  h.socket().send(...encodeDictionaryPages(header(5), CHANNELS), ...update(5, NOMINAL, true),
                  ...update(6, {}, false), summary);
  paint();
  assert.equal(page.grid[subIdx], subElement, 'unchanged list widget must keep its element');
  assert.equal(surface.scrollTop(page.grid[subIdx]), 2 * ROW);
});

// REQ-OPS-34, REQ-OPS-39: mid-connection session changes and telemetry
// dictionary/stream changes trigger a layout reload, coalescing concurrent
// triggers without duplicating fetches on normal ticks or initial connect.
test('reloads layout on mid-connection session and dictionary changes', async () => {
  const layoutA = parseLayout({
    title: 'Session A', columns: 2, rows: 1, update_hz: 20, alerts: false,
    channels: [LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [{kind: 'number', at: [0, 0, 2, 1], title: 'A', channels: {channel: 'hw/status/battery_v'}}]
  });
  const layoutB = {
    title: 'Session B', columns: 2, rows: 1, update_hz: 20, alerts: false,
    channels: [LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [{kind: 'number', at: [0, 0, 2, 1], title: 'B', channels: {channel: 'hw/status/battery_v'}}]
  };
  const layoutC = {
    title: 'Dict C', columns: 2, rows: 1, update_hz: 20, alerts: false,
    channels: [LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [{kind: 'number', at: [0, 0, 2, 1], title: 'C', channels: {channel: 'hw/status/battery_v'}}]
  };
  const reasons: string[] = [];
  const resolvers: ((r: LayoutFetchResult) => void)[] = [];
  let appliedTitle = layoutA.title;
  const h = harness(layoutA);
  const clock = {now: 0, wall: 1e12};
  const {timers} = fakeTimers(clock);
  const reloader = new LayoutReloader(
      layoutA,
      signal => fetchAndParseLayout(() => new Promise<LayoutFetchResult>(resolve => {
        resolvers.push(resolve);
      }), '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h.model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) appliedTitle = next.title;
        },
        onError: () => assert.fail('unexpected error')
      });
  h.model.onLayoutCheck = reason => {
    reasons.push(reason);
    reloader.trigger(reason);
  };

  h.connect(0);
  const makeSummary = (session: string) => JSON.stringify({
    kind: 'talos.drive.summary', session, supervised: true, registry: true, omitted: 0, nodes: []
  });
  h.socket().send(makeSummary('100'));
  h.at(50);
  h.socket().send(makeSummary('100'), ...update(2, {}, false));
  assert.deepEqual(reasons, [], 'initial summary and steady ticks must not reload');

  // Mid-connection session epoch change triggers a reload.
  h.at(100);
  h.socket().send(makeSummary('101'));
  assert.deepEqual(reasons, ['session']);
  assert.equal(resolvers.length, 1);

  // A dictionary/stream change while the first fetch is still in flight
  // coalesces into one follow-up fetch (never spawns a parallel storm).
  const newHead = (seq: number) => ({
    streamId: 99n, sequenceId: BigInt(seq), timestampNs: BigInt(seq) * 50_000_000n,
    dictionaryId: DICTIONARY_ID, channelCount: CHANNELS.length
  });
  h.socket().send(...encodeDictionaryPages(newHead(1), CHANNELS),
                  ...encodeValuePages(newHead(1), POSE, true, [[INDEX.get('hw/status/battery_v')!, rawFromDouble(12.5)]]));
  h.socket().send(makeSummary('102'));
  assert.deepEqual(reasons, ['session', 'dictionary', 'session']);
  assert.equal(resolvers.length, 1, 'concurrent mid-connection triggers must wait behind in-flight fetch');

  resolvers[0](okJson(layoutB));
  await flushMicrotasks();
  assert.equal(appliedTitle, 'Session B');
  assert.equal(resolvers.length, 2, 'coalesced follow-up fetch must run once');

  resolvers[1](okJson(layoutC));
  await flushMicrotasks();
  assert.equal(appliedTitle, 'Dict C');
});

// REQ-OPS-34, REQ-OPS-36, REQ-OPS-37, REQ-OPS-39, REQ-OPS-49: if reloading
// /drive/layout.json fails (HTTP error, network error, invalid JSON, or layout
// validation error), /drive fails closed: the top status line stays live (and
// still reports link drops), LAYOUT ERROR shows the escaped reason, the
// previous grid stays frozen and marked errored, alert latching keeps working,
// retries back off after 3 failures and pause on close 4000, and a subsequent
// valid layout clears the error cleanly.
test('fails closed on layout reload errors while keeping status line and alerts live', async () => {
  const editedJson = {
    title: 'Recovered Drive',
    columns: 4,
    rows: 2,
    update_hz: 20,
    alerts: true,
    channels: ['hw/status/battery_v', LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [
      {kind: 'alerts', at: [0, 0, 2, 2], title: 'Alerts', channels: {}},
      {kind: 'number', at: [2, 0, 2, 2], title: 'Battery', label: 'Battery',
       precision: 2, channels: {channel: 'hw/status/battery_v'}},
    ]
  };
  let activeLayout: Layout = LAYOUT;
  const h = harness(activeLayout);
  const {page, surface} = fakeSurface();
  const painter = new Painter(surface);
  const clock = {now: 0, wall: 1e12};
  h.model.clock = () => clock.now;
  const {timers, run} = fakeTimers(clock);
  const paint = () => painter.paint(
      () => renderStatus(h.model, clock.now, activeLayout.skipped),
      () => renderGridWidgets(activeLayout, h.model, clock.now),
      reloader.error);

  const responses: (() => Promise<LayoutFetchResult>)[] = [
    async () => ({ok: false, status: 500}),
    async () => { throw new TypeError('network <x-net> down'); },
    async () => ({ok: true, status: 200, json: async () => { throw new SyntaxError('bad json'); }}),
    async () => okJson({columns: 0, rows: 0, widgets: []}),
    async () => okJson(editedJson),
  ];
  const fetchTimes: number[] = [];
  const reloader = new LayoutReloader(
      activeLayout,
      signal => fetchAndParseLayout(() => {
        fetchTimes.push(clock.now);
        const next = responses.shift();
        if (!next) throw new Error('unexpected extra fetch');
        return next();
      }, '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h.model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) {
            activeLayout = next;
            h.model.setLayout(trackedChannels(next), next);
            painter.clearWidgets();
          }
          paint();
        },
        onError: () => paint()
      });
  h.model.onLayoutCheck = reason => reloader.trigger(reason);
  h.model.onDisconnect = () => reloader.cancelPending();

  // Connect and draw initial layout.
  h.connect(0);
  paint();
  const initialWidget0 = page.grid[0];
  assert.equal(page.errored, false);

  // Reconnect -> failure #1: HTTP 500.
  h.socket().onclose!({code: 1006, reason: ''});
  clock.now = RECONNECT_MS;
  h.model.tick(clock.now);
  h.socket().onopen!();
  await flushMicrotasks();
  assert.equal(page.errored, true, 'grid must be marked errored on layout reload failure');
  assert.equal(page.grid[0], initialWidget0, 'last valid grid stays frozen until reload succeeds');
  assert.match(page.drawError, /<b>LAYOUT ERROR<\/b>.*HTTP 500/);

  // Status line stays live while in LAYOUT ERROR: RoboRIO link drop surfaces
  // immediately in the top status line AND latches in AlertTracker.
  h.socket().send(...encodeDictionaryPages(header(5), CHANNELS),
                  ...update(5, NOMINAL, true),
                  ...update(6, {[LINK_LOST]: 1}, false));
  paint();
  assert.match(page.status, /<b>ROBORIO LINK<\/b>.*RoboRIO link lost/);
  assert.equal(page.errored, true);
  assert.ok(h.model.alerts.latch().alerts.some(a => a.channel === LINK_LOST),
            'alerts must still latch while layout reload is errored');

  // Failure #2 (retry after RECONNECT_MS): network error with markup is escaped.
  run(RECONNECT_MS + RECONNECT_MS - 1);
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 1);
  run(2 * RECONNECT_MS);
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 2);
  assert.match(page.drawError, /<b>LAYOUT ERROR<\/b>/);
  assert.ok(!page.drawError.includes('<x-net>'), 'error message must be escaped');
  assert.ok(page.drawError.includes(esc('<x-net>')), page.drawError);

  // Failure #3 (retry after RECONNECT_MS): invalid JSON; now 3 consecutive
  // failures -> next retry backs off to DECODE_RETRY_MS (5 s).
  run(3 * RECONNECT_MS);
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 3);
  assert.match(page.drawError, /not valid JSON/);

  // Keep socket alive with updates while verifying 5 s backoff before failure #4.
  for (let t = 3 * RECONNECT_MS + 1000; t < 3 * RECONNECT_MS + DECODE_RETRY_MS; t += 1000) {
    clock.now = t;
    h.socket().send(...update(10 + t / 1000, {}, false));
    run(t);
    await flushMicrotasks();
    assert.equal(fetchTimes.length, 3, `retried early at ${t} ms before DECODE_RETRY_MS`);
  }
  run(3 * RECONNECT_MS + DECODE_RETRY_MS);
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 4);
  assert.match(page.drawError, /Invalid dashboard layout.*no valid grid/);

  // Close 4000 (replaced): stops retrying while replaced, keeps error & status.
  h.socket().onclose!({code: REPLACED_CODE, reason: 'replaced by a newer driver dashboard'});
  paint();
  assert.match(page.status, /<b>REPLACED<\/b>/);
  assert.equal(page.errored, true, 'existing layout error remains fail-closed across close');
  run(3 * RECONNECT_MS + DECODE_RETRY_MS + 30_000);
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 4, 'must not retry layout fetch while replaced (close 4000)');

  // User clicks Reconnect -> fetch #5 returns valid layout -> recovers cleanly.
  clock.now = 40_000;
  h.model.reconnect(clock.now);
  h.socket().onopen!();
  await flushMicrotasks();
  assert.equal(fetchTimes.length, 5);
  assert.equal(reloader.error, null);
  assert.equal(page.errored, false);
  assert.equal(page.drawError, '');
  assert.equal(page.grid.length, 2);
  assert.match(page.grid[0].html, /link lost.*×1/, 'latched alert survived recovery');
});

// REQ-OPS-36, REQ-OPS-39: stale out-of-order layout fetches from an older
// reconnect are aborted and ignored even if they later resolve or reject, and
// a socket closing mid-fetch does not flash a spurious LAYOUT ERROR.
test('ignores stale out-of-order layout fetch responses and aborts on disconnect', async () => {
  const layoutV2 = {
    title: 'V2', columns: 2, rows: 1, update_hz: 20, alerts: false,
    channels: [LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [{kind: 'number', at: [0, 0, 2, 1], title: 'V2', channels: {channel: 'hw/status/battery_v'}}]
  };
  const layoutV1 = {
    title: 'V1-stale', columns: 2, rows: 1, update_hz: 20, alerts: false,
    channels: [LINK_LOST, PROTOCOL_MISMATCH],
    widgets: [{kind: 'number', at: [0, 0, 2, 1], title: 'V1', channels: {channel: 'hw/status/battery_v'}}]
  };
  const pending: {
    signal?: AbortSignal;
    resolve: (r: LayoutFetchResult) => void;
    reject: (e: unknown) => void;
  }[] = [];
  const errors: string[] = [];
  let activeTitle = LAYOUT.title;

  const h = harness(LAYOUT);
  const clock = {now: 0, wall: 1e12};
  const {timers} = fakeTimers(clock);
  const reloader = new LayoutReloader(
      LAYOUT,
      signal => fetchAndParseLayout((_url, init) => new Promise<LayoutFetchResult>((resolve, reject) => {
        pending.push({signal: init.signal, resolve, reject});
      }), '/drive/layout.json', signal),
      timers,
      {
        isConnected: () => h.model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) activeTitle = next.title;
        },
        onError: msg => errors.push(msg)
      });
  h.model.onLayoutCheck = reason => reloader.trigger(reason);
  h.model.onDisconnect = () => reloader.cancelPending();

  h.connect(0);
  // Reconnect #1 starts fetch #1 (slow).
  h.socket().onclose!({code: 1006, reason: ''});
  h.at(RECONNECT_MS);
  h.socket().onopen!();
  assert.equal(pending.length, 1);

  // Socket closes mid-fetch: fetch #1 is aborted, no spurious LAYOUT ERROR.
  h.socket().onclose!({code: 1006, reason: ''});
  assert.equal(pending[0].signal?.aborted, true);
  pending[0].reject(new Error('aborted'));
  await flushMicrotasks();
  assert.equal(reloader.error, null);
  assert.deepEqual(errors, []);

  // Reconnect #2 starts fetch #2 (slow); reconnect #3 supersedes it with fetch #3.
  h.at(2 * RECONNECT_MS);
  h.socket().onopen!();
  assert.equal(pending.length, 2);
  // Simulate a hung fetch #2 when reconnect #3 arrives directly.
  reloader.trigger('reconnect');
  assert.equal(pending[1].signal?.aborted, true);
  assert.equal(pending.length, 3);

  // Fetch #3 resolves first with V2.
  pending[2].resolve(okJson(layoutV2));
  await flushMicrotasks();
  assert.equal(activeTitle, 'V2');
  assert.equal(reloader.error, null);

  // Superseded fetch #2 resolves late with V1-stale: must be ignored!
  pending[1].resolve(okJson(layoutV1));
  await flushMicrotasks();
  assert.equal(activeTitle, 'V2', 'stale fetch overwrote newer layout');
  assert.equal(reloader.error, null);
});

// REQ-OPS-37, REQ-OPS-39: non-finite values (NaN, +/-Infinity) must never read
// as NO/YES in booleanWidget or pass equals:false / bounds in checkPasses.
test('booleanWidget renders non-finite values as unknown and checkPasses fails them', () => {
  const layout = parseLayout({columns: 4, rows: 2, widgets: [
    {kind: 'boolean', at: [0, 0, 2, 1], title: 'Ready', good: false,
     channels: {channel: 'test/state/flag'}},
    {kind: 'checks', at: [2, 0, 2, 1], title: 'Checks', channels: {}, items: [
      {label: 'Not faulted', channel: 'test/state/flag', equals: false},
      {label: 'Armed', channel: 'test/state/flag', equals: true},
      {label: 'Voltage ok', channel: 'test/state/flag', at_least: 12}
    ]}
  ]});
  const boolWidget = layout.widgets[0];
  for (const bad of [NaN, Infinity, -Infinity]) {
    const h = harness();
    h.connect(0);
    h.model.latest = {
      ...h.model.latest!,
      channels: {...h.model.latest!.channels, 'test/state/flag': bad},
      units: {...h.model.latest!.units, 'test/state/flag': ''}
    };
    const boolHtml = renderWidget(boolWidget, h.model, h.clock.now);
    assert.match(boolHtml, /class="absent">—<\/span>/, `booleanWidget for ${bad}: ${boolHtml}`);
    assert.doesNotMatch(boolHtml, />(YES|NO)</, `booleanWidget rendered YES/NO for ${bad}`);
    assert.doesNotMatch(boolHtml, /flag (good|bad)/, `booleanWidget styled good/bad for ${bad}`);

    assert.equal(
        checkPasses(h.model.latest, {label: 'f', channel: 'test/state/flag',
                                     equals: false, at_least: null, at_most: null}),
        false, `equals:false passed on ${bad}`);
    assert.equal(
        checkPasses(h.model.latest, {label: 't', channel: 'test/state/flag',
                                     equals: true, at_least: null, at_most: null}),
        false, `equals:true passed on ${bad}`);
    assert.equal(
        checkPasses(h.model.latest, {label: 'min', channel: 'test/state/flag',
                                     equals: null, at_least: 12, at_most: null}),
        false, `at_least passed on ${bad}`);
    assert.equal(
        checkPasses(h.model.latest, {label: 'max', channel: 'test/state/flag',
                                     equals: null, at_least: null, at_most: 15}),
        false, `at_most passed on ${bad}`);
  }
});

// REQ-OPS-36, REQ-OPS-37: a reconnect keyframe on the same stream_id with
// sequence_id <= held.sequence_id (equal or older) must keep values STALE,
// never roll latest backward, and never let a heartbeat repeat of held look fresh.
test('reconnect keyframe on same stream with sequence_id <= held stays stale and never rolls back', () => {
  for (const keyframeSeq of [10, 8]) {
    const h = harness();
    h.connect(0, {...NOMINAL, 'shooter/state/flywheel_velocity_rps': 52.34}, 10);
    assert.equal(h.model.fresh(h.clock.now), true);
    h.socket().onclose!({code: 1006, reason: ''});
    for (let t = 100; h.sockets.length < 2; t += 100) h.at(t);
    const reconnectedAt = h.clock.now;
    h.socket().onopen!();
    h.socket().send(
        ...encodeDictionaryPages(header(keyframeSeq), CHANNELS),
        ...update(keyframeSeq, {...NOMINAL, 'shooter/state/flywheel_velocity_rps': 11.1}, true));
    assert.equal(h.model.fresh(reconnectedAt), false, `keyframe seq ${keyframeSeq} read fresh`);
    assert.match(widgetHtml(render(h), 'Flywheel'), /STALE/);
    if (keyframeSeq < 10) {
      assert.equal(h.model.latest?.sequence_id, '10',
                   'older reconnect keyframe rolled latest backward');
      assert.match(widgetHtml(render(h), 'Flywheel'), /52\.3/,
                   'older reconnect keyframe overwrote newer displayed value');
    }

    // A heartbeat repeat of the previously held seq 10 must NOT make values fresh.
    h.at(reconnectedAt + 100);
    h.socket().send(...update(10, {}, false));
    assert.equal(h.model.fresh(h.clock.now), false,
                 `repeat of held seq 10 after keyframe ${keyframeSeq} falsely read fresh`);
    assert.match(widgetHtml(render(h), 'Flywheel'), /STALE/);

    // Only a strictly newer tick (seq 11) makes values fresh again.
    h.at(reconnectedAt + 200);
    h.socket().send(...update(11, {'shooter/state/flywheel_velocity_rps': 60.5}, false));
    assert.equal(h.model.fresh(h.clock.now), true);
    assert.doesNotMatch(widgetHtml(render(h), 'Flywheel'), /STALE/);
    assert.match(widgetHtml(render(h), 'Flywheel'), /60\.5/);
  }
});

// REQ-OPS-39, REQ-OPS-49: if a layout reload adds a field widget when `x` was
// already tracked (e.g. from a graph widget) and `y` is newly tracked,
// fieldWidget must pair matching timestamps rather than zipping from index 0.
test('fieldWidget aligns trail coordinates by matching timestamp after layout reload', () => {
  const xCh = 'pose_estimator/state/pose/x_m';
  const yCh = 'pose_estimator/state/pose/y_m';
  const yawCh = 'pose_estimator/state/pose/yaw_rad';
  const fieldLayout = parseLayout({
    columns: 4, rows: 2, update_hz: 20,
    widgets: [{
      kind: 'field', at: [0, 0, 4, 2], title: 'Field', trail_s: 10,
      channels: {x: xCh, y: yCh, yaw: yawCh}
    }]
  });
  const fieldW = fieldLayout.widgets[0];

  // Start tracking only x (as if an earlier layout only graphed x).
  const sock = new FakeSocket();
  const model = new DriveModel('ws://robot/drive', () => sock, [xCh], LAYOUT);
  let now = 0;
  model.clock = () => now;
  model.start(0);
  sock.onopen!();
  sock.send(
      ...encodeDictionaryPages(header(1), CHANNELS),
      ...update(1, {...NOMINAL, [xCh]: 1, [yCh]: 1, [yawCh]: 0}, true));
  for (let seq = 2; seq <= 5; seq++) {
    now += 50;
    sock.send(...update(seq, {[xCh]: seq, [yCh]: seq}, false));
  }
  assert.equal(model.history(xCh).length, 5);
  assert.equal(model.history(yCh).length, 0);

  // Layout reload adds the field widget, newly tracking y (seeded at seq 5).
  model.setLayout([xCh, yCh], LAYOUT);
  assert.equal(model.history(xCh).length, 5);
  assert.equal(model.history(yCh).length, 1);

  // Push two more ticks: seq 6 -> (6, 6), seq 7 -> (7, 7).
  for (let seq = 6; seq <= 7; seq++) {
    now += 50;
    sock.send(...update(seq, {[xCh]: seq, [yCh]: seq}, false));
  }
  assert.equal(model.history(xCh).length, 7);
  assert.equal(model.history(yCh).length, 3);

  model.field = FIELD;
  const html = renderWidget(fieldW, model, now);
  const match = html.match(/<polyline class="trail" points="([^"]+)"\/>/);
  assert.ok(match, `expected trail polyline in ${html}`);
  const expected = [5, 6, 7]
      .map(v => `${v.toFixed(2)},${(-v).toFixed(2)}`)
      .join(' ');
  assert.equal(match[1], expected,
               `trail paired misaligned indices instead of matching timestamps: ${match[1]}`);
});

// One widget of the competition layout, by kind.
const widgetOf = (kind: string) => LAYOUT.widgets.find(w => w.kind === kind)!;
// What a widget's markup tells the driver, as the view writes it: its mode
// word and each state word with the severity class the view gives it
// (mode-<kind>, tag-<kind>: drive.css only colours them), the big figure
// with its ` bad` mark, and whether the widget is marked stale.
function shown(html: string) {
  const mode = html.match(/class="big mode mode-(\w+)">([^<]*)</);
  const big = html.match(/<div class="big( bad)?">(.*?)<\/div>/);
  return {
    mode: mode ? `${mode[2]}:${mode[1]}` : null,
    big: big ? big[2].replace(/<[^>]*>/g, '') + (big[1] ? ':bad' : '') : null,
    tags: [...html.matchAll(/class="tag tag-(\w+)">([^<]*)</g)].map(m => `${m[2]}:${m[1]}`),
    stale: /class="w w-\w+ stale"/.test(html)
  };
}
// A model holding a current tick of NOMINAL with `over` applied and the
// `absent` channels never sent.
function connectWith(over: Record<string, number>, absent: string[] = []) {
  const values = {...NOMINAL, ...over};
  for (const name of absent) delete values[name];
  const h = harness();
  h.connect(0, values);
  return h;
}
const DS = (field: string) => `hw/state/driver_station/${field}`;

// REQ-OPS-39, REQ-OPS-36: the match widget's one mode word and its severity
// for each Driver Station state, the most severe when several hold: no
// enabled reading is NO DATA; then E-STOP (even while the packet still says
// enabled and autonomous); then NO DRIVER STATION; then DISABLED; else the
// enabled mode, AUTO before TEST before TELEOP. A feed that stopped keeps the
// last word but marks the widget STALE.
test('the match widget names each Driver Station state, the most severe first', () => {
  const rows: {name: string; over: Record<string, number>; absent?: string[]; mode: string}[] = [
    {name: 'nominal autonomous', over: {}, mode: 'AUTO:good'},
    {name: 'e-stopped while enabled in auto', over: {[DS('estop')]: 1}, mode: 'E-STOP:bad'},
    {name: 'e-stopped, disabled and no Driver Station',
     over: {[DS('estop')]: 1, [DS('enabled')]: 0, [DS('connected')]: 0}, mode: 'E-STOP:bad'},
    {name: 'no Driver Station while the last packet said enabled',
     over: {[DS('connected')]: 0}, mode: 'NO DRIVER STATION:bad'},
    {name: 'no Driver Station and disabled',
     over: {[DS('connected')]: 0, [DS('enabled')]: 0}, mode: 'NO DRIVER STATION:bad'},
    {name: 'disabled in autonomous', over: {[DS('enabled')]: 0}, mode: 'DISABLED:neutral'},
    {name: 'teleop', over: {[DS('autonomous')]: 0, [DS('teleop')]: 1}, mode: 'TELEOP:good'},
    {name: 'test', over: {[DS('autonomous')]: 0, [DS('test')]: 1}, mode: 'TEST:good'},
    {name: 'test and teleop',
     over: {[DS('autonomous')]: 0, [DS('test')]: 1, [DS('teleop')]: 1}, mode: 'TEST:good'},
    {name: 'autonomous and teleop', over: {[DS('teleop')]: 1}, mode: 'AUTO:good'},
    {name: 'enabled in no mode', over: {[DS('autonomous')]: 0}, mode: 'ENABLED:good'},
    {name: 'no enabled reading', over: {}, absent: [DS('enabled')], mode: 'NO DATA:neutral'},
  ];
  for (const row of rows) {
    const h = connectWith(row.over, row.absent);
    const got = shown(renderWidget(widgetOf('match'), h.model, h.clock.now));
    assert.equal(got.mode, row.mode, row.name);
    assert.equal(got.stale, false, `${row.name}: a current tick drawn stale`);
  }

  // No feed yet: no data, marked stale.
  const none = harness();
  assert.deepEqual(shown(renderWidget(widgetOf('match'), none.model, 0)),
                   {mode: 'NO DATA:neutral', big: null, tags: ['STALE:stale'], stale: true});
  // The feed stops: current through STALE_MS after the last tick, then the
  // last word stays, marked STALE, never a bare green AUTO.
  const stopped = connectWith({});
  stopped.at(STALE_MS);
  assert.equal(shown(renderWidget(widgetOf('match'), stopped.model, STALE_MS)).stale, false);
  stopped.at(STALE_MS + 1);
  assert.deepEqual(shown(renderWidget(widgetOf('match'), stopped.model, STALE_MS + 1)),
                   {mode: 'AUTO:good', big: null, tags: ['STALE:stale'], stale: true});
});

// REQ-OPS-39: the battery figure is red and tagged LOW strictly below the
// layout's warn_below_v (12 V in the competition layout), BROWNOUT is its own
// tag, and a reading the hardware does not vouch for (health_valid 0) is "no
// reading", never a figure or a verdict.
test('the power widget marks a low battery, a brownout and an invalid reading', () => {
  assert.equal((widgetOf('power') as {warn_below_v: number}).warn_below_v, 12);
  const V = 'hw/status/battery_v', BROWNOUT = 'hw/status/brownout';
  const VALID = 'hw/status/health_valid';
  const rows: {name: string; over: Record<string, number>; absent?: string[]; big: string;
               tags: string[]}[] = [
    {name: 'nominal', over: {}, big: '12.61 V', tags: []},
    {name: 'at the bound', over: {[V]: 12}, big: '12.00 V', tags: []},
    {name: 'just below the bound', over: {[V]: 11.99}, big: '11.99 V:bad', tags: ['LOW:bad']},
    {name: 'brownout at a good voltage', over: {[BROWNOUT]: 1}, big: '12.61 V',
     tags: ['BROWNOUT:bad']},
    {name: 'brownout and low', over: {[V]: 6.8, [BROWNOUT]: 1}, big: '6.80 V:bad',
     tags: ['LOW:bad', 'BROWNOUT:bad']},
    {name: 'invalid reading of a low voltage', over: {[V]: 6.8, [BROWNOUT]: 1, [VALID]: 0},
     big: 'no reading', tags: []},
    {name: 'no health_valid channel', over: {[V]: 11.99}, absent: [VALID], big: '11.99 V:bad',
     tags: ['LOW:bad']},
    {name: 'no battery channel', over: {}, absent: [V], big: 'no data', tags: []},
  ];
  for (const row of rows) {
    const h = connectWith(row.over, row.absent);
    const got = shown(renderWidget(widgetOf('power'), h.model, h.clock.now));
    assert.equal(got.big, row.big, row.name);
    assert.deepEqual(got.tags, row.tags, row.name);
  }
});

// REQ-OPS-39: the field widget says when the pose is not to be trusted
// (POSE NOT VALID, red; NOT LOCALIZED, amber; a flag never received counts
// as false), both when both hold, and NO POSE without a pose; the robot is
// still drawn from a pose it has.
test('the field widget tags an invalid, unlocalized or missing pose', () => {
  const VALID = 'pose_estimator/state/valid', LOCALIZED = 'pose_estimator/state/localized';
  const rows: {name: string; over: Record<string, number>; absent?: string[]; tags: string[];
               robot: boolean}[] = [
    {name: 'nominal', over: {}, tags: [], robot: true},
    {name: 'not valid', over: {[VALID]: 0}, tags: ['POSE NOT VALID:bad'], robot: true},
    {name: 'not localized', over: {[LOCALIZED]: 0}, tags: ['NOT LOCALIZED:warn'], robot: true},
    {name: 'neither', over: {[VALID]: 0, [LOCALIZED]: 0},
     tags: ['POSE NOT VALID:bad', 'NOT LOCALIZED:warn'], robot: true},
    {name: 'flags never received', over: {}, absent: [VALID, LOCALIZED],
     tags: ['POSE NOT VALID:bad', 'NOT LOCALIZED:warn'], robot: true},
    {name: 'no yaw', over: {}, absent: ['pose_estimator/state/pose/yaw_rad'],
     tags: ['NO POSE:neutral'], robot: false},
  ];
  for (const row of rows) {
    const h = connectWith(row.over, row.absent);
    const html = renderWidget(widgetOf('field'), h.model, h.clock.now);
    assert.deepEqual(shown(html).tags, row.tags, row.name);
    assert.equal(html.includes('class="robot"'), row.robot, row.name);
  }
});

// REQ-OPS-39: a number widget is red and tagged LOW strictly below
// warn_below and HIGH strictly above warn_above; a value at either bound, or
// never received, is neither.
test('the number widget marks a value outside its warn bounds, the bounds inclusive', () => {
  const FLYWHEEL = 'shooter/state/flywheel_velocity_rps';
  const widget = parseLayout({columns: 2, rows: 1, widgets: [
    {kind: 'number', at: [0, 0, 2, 1], title: 'Flywheel', channels: {channel: FLYWHEEL},
     precision: 2, warn_below: 50, warn_above: 60}
  ]}).widgets[0];
  const rows: {value: number|null; big: string; tags: string[]}[] = [
    {value: 49.99, big: '49.99 rps:bad', tags: ['LOW:bad']},
    {value: 50, big: '50.00 rps', tags: []},
    {value: 55, big: '55.00 rps', tags: []},
    {value: 60, big: '60.00 rps', tags: []},
    {value: 60.01, big: '60.01 rps:bad', tags: ['HIGH:bad']},
    {value: null, big: 'no data', tags: []},
  ];
  for (const row of rows) {
    const h = row.value === null ? connectWith({}, [FLYWHEEL]) :
                                   connectWith({[FLYWHEEL]: row.value});
    const got = shown(renderWidget(widget, h.model, h.clock.now));
    assert.equal(got.big, row.big, `flywheel ${row.value}`);
    assert.deepEqual(got.tags, row.tags, `flywheel ${row.value}`);
  }
});

// REQ-OPS-39: a pre-match check's bounds are inclusive (`at_least` passes at
// its bound and fails just below; `at_most` the mirror), both together a
// band, and `equals` compares a bool, a number or an enum label; a check
// whose channel was never received has no verdict (null).
test('checkPasses: each condition on both sides of its bound and at it', () => {
  const V = 'hw/status/battery_v', CONFIGURED = 'hw/status/configured';
  const INHIBIT = 'intake/state/inhibit';
  const item = (over: Partial<CheckItem>): CheckItem =>
      ({label: 'c', channel: V, equals: null, at_least: null, at_most: null, ...over});
  const least = item({at_least: 12.5}), most = item({at_most: 14});
  const band = item({at_least: 12.5, at_most: 14});
  const rows: {name: string; over: Record<string, number>; absent?: string[];
               item: CheckItem; pass: boolean|null}[] = [
    // The competition layout's "Battery" check is at_least 12.5.
    {name: 'at_least, far below', over: {[V]: 11}, item: least, pass: false},
    {name: 'at_least, just below', over: {[V]: 12.49}, item: least, pass: false},
    {name: 'at_least, at', over: {[V]: 12.5}, item: least, pass: true},
    {name: 'at_least, just above', over: {[V]: 12.51}, item: least, pass: true},
    {name: 'at_most, just below', over: {[V]: 13.99}, item: most, pass: true},
    {name: 'at_most, at', over: {[V]: 14}, item: most, pass: true},
    {name: 'at_most, just above', over: {[V]: 14.01}, item: most, pass: false},
    {name: 'band, below', over: {[V]: 12.49}, item: band, pass: false},
    {name: 'band, low edge', over: {[V]: 12.5}, item: band, pass: true},
    {name: 'band, high edge', over: {[V]: 14}, item: band, pass: true},
    {name: 'band, above', over: {[V]: 14.01}, item: band, pass: false},
    {name: 'equals true, true', over: {[CONFIGURED]: 1},
     item: item({channel: CONFIGURED, equals: true}), pass: true},
    {name: 'equals true, false', over: {[CONFIGURED]: 0},
     item: item({channel: CONFIGURED, equals: true}), pass: false},
    {name: 'equals false, false', over: {[CONFIGURED]: 0},
     item: item({channel: CONFIGURED, equals: false}), pass: true},
    {name: 'equals false, true', over: {[CONFIGURED]: 1},
     item: item({channel: CONFIGURED, equals: false}), pass: false},
    {name: 'equals a number, equal', over: {[DS('station')]: 2},
     item: item({channel: DS('station'), equals: 2}), pass: true},
    {name: 'equals a number, one more', over: {[DS('station')]: 3},
     item: item({channel: DS('station'), equals: 2}), pass: false},
    {name: 'equals a label, that label', over: {[INHIBIT]: 1},
     item: item({channel: INHIBIT, equals: 'SHOOTER_FULL'}), pass: true},
    {name: 'equals a label, another label', over: {[INHIBIT]: 0},
     item: item({channel: INHIBIT, equals: 'SHOOTER_FULL'}), pass: false},
    {name: 'never received', over: {}, absent: [V], item: least, pass: null},
  ];
  for (const row of rows) {
    const h = connectWith(row.over, row.absent);
    assert.equal(checkPasses(h.model.latest, row.item), row.pass, row.name);
  }
});

// REQ-OPS-39: the field widget draws the robot at its pose in WPILib field
// coordinates (origin at the centre, +x toward the blue wall, +y left, yaw
// counter-clockwise from +x; the Field panel's convention) on an SVG whose y
// points down, the same for either alliance: the heading's tip, 0.6 m along
// the robot's +x, lands at (x + 0.6 cos yaw, y + 0.6 sin yaw) on the field,
// so SVG's rotate, clockwise on screen, takes minus the yaw in degrees.
test('the field widget draws the robot heading along its yaw, for either alliance', () => {
  const poses = [
    {x: 3.2, y: 4.1, yaw: Math.PI / 6, transform: 'translate(3.200 -4.100) rotate(-30.0)'},
    {x: 8.5, y: 1.7, yaw: -2 * Math.PI / 3,
     transform: 'translate(8.500 -1.700) rotate(120.0)'},
  ];
  for (const pose of poses) {
    for (const alliance of [1, 2]) {  // red, blue
      const h = connectWith({
        'pose_estimator/state/pose/x_m': pose.x, 'pose_estimator/state/pose/y_m': pose.y,
        'pose_estimator/state/pose/yaw_rad': pose.yaw, [DS('alliance')]: alliance
      });
      h.model.field = FIELD;
      const html = renderWidget(widgetOf('field'), h.model, h.clock.now);
      const what = `pose ${JSON.stringify(pose)}, alliance ${alliance}`;
      const m = html.match(/<g transform="(translate\(([-\d.]+) ([-\d.]+)\) rotate\(([-\d.]+)\))">/);
      assert.ok(m, `${what}: no robot in ${html}`);
      assert.equal(m[1], pose.transform, what);
      assert.match(html, /<path class="heading" d="M0 0 L0.6 0"\/>/);
      const [tx, ty, rad] = [Number(m[2]), Number(m[3]), Number(m[4]) * Math.PI / 180];
      const tip = {x: tx + 0.6 * Math.cos(rad), y: -(ty + 0.6 * Math.sin(rad))};
      assert.ok(Math.abs(tip.x - (pose.x + 0.6 * Math.cos(pose.yaw))) < 0.002 &&
                    Math.abs(tip.y - (pose.y + 0.6 * Math.sin(pose.yaw))) < 0.002,
                `${what}: heading tip drawn at field (${tip.x}, ${tip.y})`);
    }
  }
});

// The field widget's viewBox, its carpet (the field's outline) if drawn, and
// whether it drew the grid and the origin's axes.
function fieldDrawn(html: string) {
  const box = html.match(/<svg class="field" viewBox="([^"]+)"/);
  assert.ok(box, `no field svg in ${html}`);
  const [x, y, width, height] = box[1].split(' ').map(Number);
  const carpet = html.match(/<rect class="carpet" x="([^"]+)" y="([^"]+)" width="([^"]+)" height="([^"]+)"\/>/);
  return {
    view: {x, y, width, height},
    carpet: carpet ? {x: Number(carpet[1]), y: Number(carpet[2]),
                      width: Number(carpet[3]), height: Number(carpet[4])} : null,
    grid: html.includes('class="grid"'),
    axes: html.includes('class="axis"')
  };
}

// The field widget outlines the session's field at exactly its size (10 m by
// 5 m, no game's) and its view is that field; with no field it draws no
// outline, a grid and the origin's axes, and its view holds the robot and its
// trail however far from any field's corner they are.
// REQ-DEV-51
test('the field widget outlines the session\'s field, or with none fits the grid to the pose', () => {
  const X = 'pose_estimator/state/pose/x_m', Y = 'pose_estimator/state/pose/y_m';
  const h = connectWith({[X]: 3, [Y]: 2});
  h.model.field = FIELD;
  const outlined = fieldDrawn(renderWidget(widgetOf('field'), h.model, h.clock.now));
  // Centred on the origin.
  assert.deepEqual(outlined.carpet, {x: -5, y: -2.5, width: 10, height: 5});
  assert.deepEqual(outlined.view, {x: -5, y: -2.5, width: 10, height: 5});

  // The trail runs from (30, -12) to (41, -3): SVG (30, 12) to (41, 3).
  const far = connectWith({[X]: 30, [Y]: -12});
  far.at(50);
  far.socket().send(...update(2, {[X]: 41, [Y]: -3}, false));
  const bare = fieldDrawn(renderWidget(widgetOf('field'), far.model, far.clock.now));
  assert.equal(bare.carpet, null, 'no outline without a field');
  assert.ok(bare.grid && bare.axes, 'the grid and the origin axes');
  const {x, y, width, height} = bare.view;
  for (const [px, py] of [[30, 12], [41, 3]])
    assert.ok(x <= px && px <= x + width && y <= py && py <= y + height,
              `the view ${bare.view} holds (${px}, ${py})`);
});

// Minimal HTML/SVG DOM node used to verify patchFieldElement updates `/drive`'s
// `<svg class="field">` in place without destroying or recreating SVG nodes.
class MiniNode {
  readonly attrs = new Map<string, string>();
  readonly children: MiniNode[] = [];
  parent: MiniNode|null = null;
  textContent = '';
  private _innerHTML = '';

  constructor(
      readonly tagName: string,
      readonly ownerDocument: MiniDocument) {}

  get className(): string {
    return this.attrs.get('class') ?? '';
  }
  set className(v: string) {
    this.attrs.set('class', v);
  }
  get classList() {
    return {
      contains: (cls: string) => this.className.split(/\s+/).includes(cls)
    };
  }
  get innerHTML(): string {
    return this._innerHTML;
  }
  set innerHTML(v: string) {
    this._innerHTML = v;
  }
  getAttribute(name: string): string|null {
    return this.attrs.get(name) ?? null;
  }
  setAttribute(name: string, value: string): void {
    this.attrs.set(name, value);
  }
  removeAttribute(name: string): void {
    this.attrs.delete(name);
  }
  appendChild(child: MiniNode): MiniNode {
    child.remove();
    child.parent = this;
    this.children.push(child);
    return child;
  }
  insertBefore(child: MiniNode, ref: MiniNode|null): MiniNode {
    child.remove();
    child.parent = this;
    const idx = ref ? this.children.indexOf(ref) : -1;
    if (idx < 0) this.children.push(child);
    else this.children.splice(idx, 0, child);
    return child;
  }
  remove(): void {
    if (!this.parent) return;
    const idx = this.parent.children.indexOf(this);
    if (idx >= 0) this.parent.children.splice(idx, 1);
    this.parent = null;
  }
  cloneNode(deep = false): MiniNode {
    const copy = new MiniNode(this.tagName, this.ownerDocument);
    for (const [k, v] of this.attrs) copy.attrs.set(k, v);
    copy.textContent = this.textContent;
    copy._innerHTML = this._innerHTML;
    if (deep) {
      for (const c of this.children) copy.appendChild(c.cloneNode(true));
    }
    return copy;
  }
  private matches(selector: string): boolean {
    const parts = selector.split('.');
    const tag = parts[0];
    const classes = parts.slice(1);
    if (tag && this.tagName.toLowerCase() !== tag.toLowerCase()) return false;
    return classes.every(c => this.classList.contains(c));
  }
  querySelector(selector: string): MiniNode|null {
    for (const child of this.children) {
      if (child.matches(selector)) return child;
      const nested = child.querySelector(selector);
      if (nested) return nested;
    }
    return null;
  }
}

class MiniDocument {
  parse(html: string): MiniNode|null {
    const root = new MiniNode('root', this);
    const stack: MiniNode[] = [root];
    const tokenRe = /<(\/)?([a-zA-Z0-9]+)([^>]*?)(\/)?>|([^<]+)/g;
    let m: RegExpExecArray|null;
    while ((m = tokenRe.exec(html)) !== null) {
      if (m[5] !== undefined) {
        const top = stack[stack.length - 1];
        top.textContent += m[5];
        top.innerHTML += m[5];
      } else if (m[1]) {
        const closed = stack.pop();
        if (closed && stack.length > 0) {
          stack[stack.length - 1].innerHTML += `</${m[2]}>`;
        }
      } else {
        const tag = m[2];
        const attrStr = m[3];
        const selfClose = Boolean(m[4]);
        const node = new MiniNode(tag, this);
        const attrRe = /([a-zA-Z0-9_-]+)="([^"]*)"/g;
        let a: RegExpExecArray|null;
        while ((a = attrRe.exec(attrStr)) !== null) {
          node.setAttribute(a[1], a[2]);
        }
        const parent = stack[stack.length - 1];
        parent.appendChild(node);
        parent.innerHTML += m[0];
        if (!selfClose) stack.push(node);
      }
    }
    return root.children[0] ?? null;
  }
  createElement(tag: string) {
    if (tag === 'template') {
      const doc = this;
      let parsed: MiniNode|null = null;
      return {
        set innerHTML(html: string) { parsed = doc.parse(html); },
        get content() { return {firstElementChild: parsed}; }
      };
    }
    return new MiniNode(tag, this);
  }
}

// REQ-OPS-49, REQ-DEV-56: `/drive` updates the existing `<svg class="field">`
// robot transform and trail polyline attributes in place across 10 Hz pose
// updates instead of replacing the widget DOM via grid.replaceChild.
test('patchFieldElement preserves /drive SVG and robot element identity across pose updates', () => {
  const X = 'pose_estimator/state/pose/x_m';
  const Y = 'pose_estimator/state/pose/y_m';
  const YAW = 'pose_estimator/state/pose/yaw_rad';
  const h = connectWith({[X]: 2.0, [Y]: 1.5, [YAW]: 0.0});
  h.model.field = FIELD;
  const fieldWidgetDef = widgetOf('field');

  const doc = new MiniDocument();
  let puts = 0;
  let creates = 0;
  const grid: MiniNode[] = [];
  const surface: Surface<MiniNode> = {
    status() {},
    drawError() {},
    create(html) {
      creates++;
      return doc.parse(html)!;
    },
    patch(prev, nextHtml) {
      return patchFieldElement(prev as unknown as Element, nextHtml);
    },
    put(index, next) {
      puts++;
      grid[index] = next;
    },
    fit() {},
    scrollTop: () => 0,
    setScrollTop() {},
    errored() {}
  };
  const painter = new Painter(surface);

  const paintFrame = () => {
    painter.paint(
        () => 'ok',
        () => [renderWidget(fieldWidgetDef, h.model, h.clock.now)]);
  };

  paintFrame();
  const initialSection = grid[0];
  const initialSvg = initialSection.querySelector('svg.field')!;
  const initialRobot = initialSvg.querySelector('g')!;
  assert.equal(creates, 1);
  assert.equal(puts, 1);
  assert.equal(initialRobot.getAttribute('transform'), 'translate(2.000 -1.500) rotate(0.0)');

  // Stream 10 consecutive 100 ms pose updates: SVG & robot <g> keep identity!
  let initialTrail: MiniNode|null = null;
  for (let i = 2; i <= 11; i++) {
    h.at((i - 1) * 100);
    const nx = 2.0 + (i - 1) * 0.25;
    const ny = 1.5 + (i - 1) * 0.1;
    const nyaw = (i - 1) * 0.1;
    h.socket().send(...update(i, {[X]: nx, [Y]: ny, [YAW]: nyaw}, false));
    paintFrame();
    assert.equal(grid[0], initialSection, `frame ${i}: section element preserved`);
    assert.equal(grid[0].querySelector('svg.field'), initialSvg, `frame ${i}: SVG identity preserved`);
    assert.equal(initialSvg.querySelector('g'), initialRobot, `frame ${i}: robot <g> preserved`);
    const trail = initialSvg.querySelector('polyline.trail');
    assert.ok(trail, `frame ${i}: trail polyline present`);
    if (initialTrail === null) initialTrail = trail;
    else assert.equal(trail, initialTrail, `frame ${i}: trail polyline identity preserved`);
  }
  assert.equal(creates, 1, 'no widget re-creation across pose updates');
  assert.equal(puts, 1, 'no grid.replaceChild across pose updates');
  assert.match(initialRobot.getAttribute('transform') ?? '', /^translate\(4\.500 -2\.500\) rotate\(/);

  // Transitioning to STALE updates header badge in place without replacing SVG.
  h.at(h.clock.now + STALE_MS + 50);
  paintFrame();
  assert.equal(grid[0], initialSection);
  assert.equal(grid[0].querySelector('svg.field'), initialSvg);
  assert.ok(initialSection.classList.contains('stale'));
  assert.ok(initialSection.querySelector('.tag-stale'));
  assert.equal(puts, 1);
});
