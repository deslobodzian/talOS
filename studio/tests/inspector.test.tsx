// Inspector: the per-channel age derivation, collapsed-by-default group
// disclosure, search auto-expand, and readings shown as they are.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';
import {renderToStaticMarkup} from 'react-dom/server';

import type {Snapshot} from '../src/core';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {TelemetryStore} from '../src/data/store';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {PanelNavigationProvider} from '../src/layout/navigation';
import {
  addChannelToPlot,
  findPanel,
  panelNode,
  plotChannelsInTree,
  splitNode
} from '../src/layout/tree';
import type {LayoutNode} from '../src/layout/types';
import {inspectorPanel} from '../src/panels/inspector';
import {channelAge} from '../src/panels/inspector/staleness';
import {Sparkline} from '../src/ui/Sparkline';
import {changeControlValue, installDomShim, type ShimHTMLElement} from './dom_shim';

function frame(t_ns: bigint, channels: Record<string, number>,
               units: Record<string, string> = {a: ''}): Snapshot {
  return {
    stream_id: '1', sequence_id: String(t_ns), timestamp_ns: String(t_ns),
    dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels, units, labels: {}
  };
}

test('channelAge measures against the live clock, not the cursor', () => {
  const store = new TelemetryStore(() => {});
  store.ingest([frame(0n, {a: 1}), frame(20_000_000n, {a: 2})], true);
  const last = '20000000';
  // Telemetry stopped: the cursor holds the last frame while the live clock
  // runs on. The channel's reading at the cursor is 2 s old, and stale.
  assert.deepEqual(channelAge(store, 'a', {cursor_ns: last, clock_ns: '2020000000'}),
                   {age_ns: '2000000000', stale: true});
  // A live clock at the reading is fresh.
  assert.deepEqual(channelAge(store, 'a', {cursor_ns: last, clock_ns: last}),
                   {age_ns: '0', stale: false});
  // No current time known: the age is unknown, so the reading is not current.
  assert.deepEqual(channelAge(store, 'a', {cursor_ns: last, clock_ns: null}),
                   {age_ns: null, stale: true});
  // A channel with no reading at the cursor has no age at all.
  assert.equal(channelAge(store, 'missing', {cursor_ns: last, clock_ns: last}), null);
});

// A NaN or infinite reading is a reading and an integer past 2^53 is exact:
// the store keeps both through its columns and snapshot reconstruction, a
// channel reading Infinity every tick is current, not stale, and the
// Inspector shows NaN, Infinity and the exact integer. Absence (the topic was
// not published) stays absence.
test('NaN, infinities and exact integers survive the store into the Inspector', () => {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  try {
    const kinds = {
      'a/state/nan': ChannelKind.Double, 'a/state/inf': ChannelKind.Double,
      'a/state/boot': ChannelKind.UInt, 'a/state/x': ChannelKind.Double
    };
    const tick = (t_ns: bigint, x?: number): Snapshot => ({
      stream_id: '1', sequence_id: String(t_ns), timestamp_ns: String(t_ns),
      dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'a/state/nan': NaN, 'a/state/inf': Infinity,
        'a/state/boot': Number(2n ** 53n + 1n), ...(x === undefined ? {} : {'a/state/x': x})
      },
      exact: {'a/state/boot': String(2n ** 53n + 1n)},
      units: {'a/state/nan': 'm', 'a/state/inf': 'm', 'a/state/boot': 'count', 'a/state/x': 'm'},
      labels: {}, kinds
    });
    const last = 1_010_000_000n;
    const studio = createStaticStudio({
      frames: [tick(1_000_000_000n, 2), tick(last)],
      playback: {mode: 'PAUSED', cursor_ns: String(last)}
    });
    const snapshot = studio.store.snapshotAt(String(last))!;
    assert.ok(Object.is(snapshot.channels['a/state/nan'], NaN));
    assert.equal(snapshot.channels['a/state/inf'], Infinity);
    assert.equal(snapshot.exact?.['a/state/boot'], '9007199254740993');
    assert.ok(!('a/state/x' in snapshot.channels));
    assert.deepEqual(channelAge(studio.store, 'a/state/inf',
                                {cursor_ns: String(last), clock_ns: String(last)}),
                     {age_ns: '0', stale: false});

    act(() => root.render(
        <StudioProvider studio={studio}>
          <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                    setConfig={() => {}} instanceId="test"/>
        </StudioProvider>));

    const header = container.querySelector('.group-header')!;
    assert.equal(header.getAttribute('aria-expanded'), 'false');
    assert.equal(container.querySelectorAll('.inspector-channel-row').length, 0);

    act(() => header.click());
    assert.equal(header.getAttribute('aria-expanded'), 'true');
    const values = [...container.querySelectorAll('.inspector-channel-row b')].map(b => b.textContent);
    assert.ok(values.includes('NaN'), values.join(', '));
    assert.ok(values.includes('Infinity'), values.join(', '));
    assert.ok(values.includes('9,007,199,254,740,993'), values.join(', '));
  } finally {
    act(() => root.unmount());
    dom.cleanup();
  }
});

// REQ-OPS-23: Signals Inspector groups start collapsed, expand on click,
// auto-expand matching groups during search, restore manual expansion when
// search clears, and support Expand all / Collapse all.
test('Inspector groups start collapsed, auto-expand on search, and preserve manual state', () => {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  try {
    const studio = createStaticStudio({
      frames: [frame(1_000_000_000n, {
        'arm/status/angle_rad': 0.5,
        'arm/status/temp_c': 38,
        'drive/state/vx': 1.5,
        'drive/state/vy': 0.25
      }, {
        'arm/status/angle_rad': 'rad',
        'arm/status/temp_c': 'C',
        'drive/state/vx': 'm/s',
        'drive/state/vy': 'm/s'
      })],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
    });

    act(() => root.render(
        <StudioProvider studio={studio}>
          <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                    setConfig={() => {}} instanceId="insp-collapse"/>
        </StudioProvider>));

    const groupButtons = () => [...container.querySelectorAll('.group-header')];
    const groupByName = (name: string) =>
        groupButtons().find(btn => btn.querySelector('.group-name')?.textContent === name)!;
    const channelRows = () => [...container.querySelectorAll('.inspector-channel-row')];
    const toggleAll = () => container.querySelector('.inspector-toggle-all')!;
    const searchInput = () =>
        container.querySelector('input[aria-label="Search channels"]') as ShimHTMLElement;

    // Starts with all groups collapsed and no channel rows rendered.
    assert.deepEqual(
        groupButtons().map(b => [b.querySelector('.group-name')?.textContent, b.getAttribute('aria-expanded')]),
        [['arm/status', 'false'], ['drive/state', 'false']]);
    assert.equal(channelRows().length, 0);
    assert.equal(toggleAll().textContent, 'Expand all');

    // Whitespace-only search does not auto-expand collapsed groups.
    act(() => changeControlValue(searchInput(), '   '));
    assert.equal(channelRows().length, 0);
    act(() => changeControlValue(searchInput(), ''));

    // Clicking a group header expands only that group.
    act(() => groupByName('drive/state').click());
    assert.equal(groupByName('drive/state').getAttribute('aria-expanded'), 'true');
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'false');
    assert.equal(channelRows().length, 2);
    assert.equal(toggleAll().textContent, 'Expand all');

    // Typing a search query auto-expands matching groups so filtered channels appear immediately.
    act(() => changeControlValue(searchInput(), 'temp'));
    assert.deepEqual(
        groupButtons().map(b => [b.querySelector('.group-name')?.textContent, b.getAttribute('aria-expanded')]),
        [['arm/status', 'true']]);
    assert.equal(channelRows().length, 1);
    assert.ok(channelRows()[0].textContent.includes('temp_c'));
    assert.equal(toggleAll().textContent, 'Collapse all');

    // Collapsing a group during search does not overwrite manual expansion state.
    act(() => groupByName('arm/status').click());
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'false');
    assert.equal(channelRows().length, 0);

    // Clearing search restores the user's manual expansion state (drive/state open, arm/status collapsed).
    act(() => changeControlValue(searchInput(), ''));
    assert.equal(groupByName('drive/state').getAttribute('aria-expanded'), 'true');
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'false');
    assert.equal(channelRows().length, 2);

    // Expand all / Collapse all toggles all groups cleanly.
    act(() => toggleAll().click());
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'true');
    assert.equal(groupByName('drive/state').getAttribute('aria-expanded'), 'true');
    assert.equal(channelRows().length, 4);
    assert.equal(toggleAll().textContent, 'Collapse all');

    act(() => toggleAll().click());
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'false');
    assert.equal(groupByName('drive/state').getAttribute('aria-expanded'), 'false');
    assert.equal(channelRows().length, 0);
    assert.equal(toggleAll().textContent, 'Expand all');

    // Searching from all-collapsed expands matches, then clearing collapses back to zero open groups.
    act(() => changeControlValue(searchInput(), 'angle'));
    assert.equal(channelRows().length, 1);
    assert.ok(channelRows()[0].textContent.includes('angle_rad'));
    act(() => changeControlValue(searchInput(), ''));
    assert.equal(channelRows().length, 0);
    assert.equal(groupByName('arm/status').getAttribute('aria-expanded'), 'false');
  } finally {
    act(() => root.unmount());
    dom.cleanup();
  }
});

// REQ-DEV-14
test('clicking + in Inspector adds the channel to Plot state without duplicating it', () => {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  let activeRoot: ReturnType<typeof createRoot>|null = createRoot(container as unknown as Element);

  const studio = createStaticStudio({
    frames: [frame(1_000_000_000n, {'drive/vx': 1.5, 'drive/vy': 0.25})],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  });
  let layoutRoot: LayoutNode = splitNode('row', [
    panelNode('plot', 'plot-1', {channels: [], windowSeconds: null, events: true}),
    panelNode('inspector', 'insp-1', {})
  ]);
  const clipboardWrites: string[] = [];
  const origClipboard = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  Object.defineProperty(globalThis, 'navigator', {
    configurable: true,
    value: {clipboard: {writeText: (s: string) => { clipboardWrites.push(s); return Promise.resolve(); }}}
  });

  const renderInspector = () => {
    const nav = {
      openPanel() {},
      plotChannel(ch: string) {
        const res = addChannelToPlot(layoutRoot, ch);
        layoutRoot = res.root;
        return res.status;
      },
      plottedChannels: new Set(plotChannelsInTree(layoutRoot))
    };
    act(() => activeRoot!.render(
        <StudioProvider studio={studio}>
          <PanelNavigationProvider value={nav}>
            <inspectorPanel.component config={{}} setConfig={() => {}} instanceId="insp-1"/>
          </PanelNavigationProvider>
        </StudioProvider>));
  };

  try {
    renderInspector();
    // Expand the `drive` group first (groups start collapsed).
    act(() => container.querySelector('.group-header')!.click());

    const addBtn = () => [...container.querySelectorAll('button.add-plot')]
        .find(b => b.getAttribute('aria-label')?.includes('drive/vx'));
    assert.ok(addBtn(), 'expected + button for drive/vx');
    act(() => addBtn()!.click());
    assert.deepEqual(
        (findPanel(layoutRoot, 'plot-1')!.config as {channels: string[]}).channels,
        ['drive/vx']);
    // Clicking + must plot directly, never silently copy to clipboard.
    assert.deepEqual(clipboardWrites, []);

    // Immediately after clicking +, button shows added feedback without duplicating.
    renderInspector();
    assert.ok(addBtn(), 'expected plotted button for drive/vx');
    assert.ok(addBtn()!.className.includes('in-plot'), addBtn()!.className);
    assert.ok(addBtn()!.textContent.includes('Added'), addBtn()!.textContent);
    act(() => addBtn()!.click());
    assert.deepEqual(
        (findPanel(layoutRoot, 'plot-1')!.config as {channels: string[]}).channels,
        ['drive/vx']);

    // Once mounted with drive/vx already plotted, Inspector renders "In plot" status.
    act(() => activeRoot!.unmount());
    activeRoot = createRoot(container as unknown as Element);
    act(() => activeRoot!.render(
        <StudioProvider studio={studio}>
          <PanelNavigationProvider value={{
            openPanel() {},
            plotChannel: () => 'already_plotted',
            plottedChannels: new Set(plotChannelsInTree(layoutRoot))
          }}>
            <inspectorPanel.component config={{}} setConfig={() => {}} instanceId="insp-1"/>
          </PanelNavigationProvider>
        </StudioProvider>));
    act(() => container.querySelector('.group-header')!.click());
    assert.equal(addBtn()!.getAttribute('aria-label'), 'drive/vx is in plot');
    assert.ok(addBtn()!.textContent.includes('In plot'), addBtn()!.textContent);
  } finally {
    if (activeRoot) act(() => activeRoot!.unmount());
    if (origClipboard) Object.defineProperty(globalThis, 'navigator', origClipboard);
    else delete (globalThis as {navigator?: unknown}).navigator;
    dom.cleanup();
  }
});

test('Sparkline decimates long live histories while preserving spikes and NaN gaps', () => {
  const n = 3000;
  const values = new Float64Array(n);
  values[1234] = 100;  // single-sample spike must survive decimation
  values[2000] = NaN;  // gap must split into two polylines
  const html = renderToStaticMarkup(<Sparkline values={values} width={90} height={20}/>);
  const matches = [...html.matchAll(/points="([^"]+)"/g)];
  assert.equal(matches.length, 2, 'expected two polyline runs split by NaN gap');
  const pts = matches.flatMap(m => m[1].trim().split(/\s+/));
  assert.ok(pts.length <= 180, `expected <= 180 decimated vertices, got ${pts.length}`);
  const ys = pts.map(p => Number(p.split(',')[1]));
  assert.ok(Math.min(...ys) <= 2.1, 'expected 100-unit spike to reach top of sparkline (y≈2)');
});
