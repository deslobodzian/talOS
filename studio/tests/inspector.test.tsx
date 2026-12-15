// Inspector: the per-channel age derivation, and readings shown as they are.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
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
import {inspectorPanel, type InspectorConfig} from '../src/panels/inspector';
import {channelAge} from '../src/panels/inspector/staleness';
import type {PanelProps} from '../src/panels/types';
import {Sparkline} from '../src/ui/Sparkline';

function frame(t_ns: bigint, channels: Record<string, number>): Snapshot {
  return {
    stream_id: '1', sequence_id: String(t_ns), timestamp_ns: String(t_ns),
    dictionary_id: 1, chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels, units: {a: ''}, labels: {}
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

  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <inspectorPanel.component config={inspectorPanel.defaultConfig}
                                  setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.ok(html.includes('<b>NaN</b>'), html);
  assert.ok(html.includes('<b>Infinity</b>'));
  assert.ok(html.includes('<b>9,007,199,254,740,993</b>'));
});

// REQ-DEV-14
test('clicking + in Inspector adds the channel to Plot state without duplicating it', () => {
  const studio = createStaticStudio({
    frames: [frame(1_000_000_000n, {'drive/vx': 1.5, 'drive/vy': 0.25})],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
  });
  let root: LayoutNode = splitNode('row', [
    panelNode('plot', 'plot-1', {channels: [], windowSeconds: null, events: true}),
    panelNode('inspector', 'insp-1', {})
  ]);
  const clipboardWrites: string[] = [];
  const origClipboard = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  Object.defineProperty(globalThis, 'navigator', {
    configurable: true,
    value: {clipboard: {writeText: (s: string) => { clipboardWrites.push(s); return Promise.resolve(); }}}
  });

  try {
    const findAddButton = (targetRoot: LayoutNode, channel: string): (() => void)|null => {
      let onClick: (() => void)|null = null;
      const plotted = new Set(plotChannelsInTree(targetRoot));
      function walk(node: unknown) {
        if (!node || typeof node !== 'object') return;
        if (Array.isArray(node)) {
          for (const item of node) walk(item);
          return;
        }
        const el = node as React.ReactElement<Record<string, unknown>>;
        if (typeof el.type === 'function') {
          walk((el.type as (p: unknown) => unknown)(el.props));
          return;
        }
        const label = typeof el.props?.['aria-label'] === 'string' ?
            el.props['aria-label'] :
            '';
        if (el.type === 'button' &&
            String(el.props?.className ?? '').includes('add-plot') &&
            label.includes(channel) && typeof el.props.onClick === 'function') {
          onClick = el.props.onClick as () => void;
        }
        if (el.props?.children) walk(el.props.children);
      }
      function Probe() {
        const Component = inspectorPanel.component as React.FC<PanelProps<InspectorConfig>>;
        walk(Component({config: {}, setConfig() {}, instanceId: 'insp-1'}));
        return null;
      }
      const nav = {
        openPanel() {},
        plotChannel(ch: string) {
          const res = addChannelToPlot(root, ch);
          root = res.root;
          return res.status;
        },
        plottedChannels: plotted
      };
      renderToStaticMarkup(
          <StudioProvider studio={studio}>
            <PanelNavigationProvider value={nav}><Probe/></PanelNavigationProvider>
          </StudioProvider>);
      return onClick;
    };

    const clickFirst = findAddButton(root, 'drive/vx');
    assert.ok(clickFirst, 'expected + button for drive/vx');
    clickFirst();
    assert.deepEqual(
        (findPanel(root, 'plot-1')!.config as {channels: string[]}).channels,
        ['drive/vx']);
    // Clicking + must plot directly, never silently copy to clipboard.
    assert.deepEqual(clipboardWrites, []);

    // Second click on the same channel must not duplicate it in Plot config.
    const clickSecond = findAddButton(root, 'drive/vx');
    assert.ok(clickSecond);
    clickSecond();
    assert.deepEqual(
        (findPanel(root, 'plot-1')!.config as {channels: string[]}).channels,
        ['drive/vx']);

    // Once plotted, Inspector renders "In plot" status for that channel.
    const htmlAfter = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <PanelNavigationProvider value={{
            openPanel() {},
            plotChannel: () => 'already_plotted',
            plottedChannels: new Set(plotChannelsInTree(root))
          }}>
            <inspectorPanel.component config={{}} setConfig={() => {}} instanceId="insp-1"/>
          </PanelNavigationProvider>
        </StudioProvider>);
    assert.ok(htmlAfter.includes('In plot'), htmlAfter);
    assert.ok(htmlAfter.includes('aria-label="drive/vx is in plot"'), htmlAfter);
  } finally {
    if (origClipboard) Object.defineProperty(globalThis, 'navigator', origClipboard);
    else delete (globalThis as {navigator?: unknown}).navigator;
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
