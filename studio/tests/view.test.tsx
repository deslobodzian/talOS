// System, health and timing panels against the demo graph (staleness, faults,
// declared vs live), plus the workspace and timeline input handling. Panels
// read their data through hooks, so they render inside a StudioProvider backed
// by createStaticStudio; NodeCard takes its data as props and renders directly.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {EMPTY_SIM_SCENE_STATE} from '../src/data/sim_scene';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {PlaybackState, SystemState} from '../src/data/types';
import {demoDeclaredGraph, demoSystemGraph} from '../src/demo';
import {DriveModel} from '../src/drive/feed';
import {parseLayout} from '../src/drive/layout';
import {renderDashboard} from '../src/drive/view';
import {healthPanel} from '../src/panels/health';
import {fmtDeg, fmtMeters, fmtSignedMeters, Pose3dHud} from '../src/panels/pose3d/hud';
import type {AnyPanelDefinition} from '../src/panels/types';
import {NodeCard, systemPanel, TopicTable, Wiring} from '../src/panels/system';
import {sortTimingRows, timingPanel} from '../src/panels/timing';
import {UnknownPanel} from '../src/panels/unknown';
import {formatFreshnessAge, FreshnessNotice} from '../src/ui/FreshnessNotice';
import {
  eventRates,
  GraphVersionMismatch,
  parseDeclaredGraph,
  parseSystemGraph,
  SYSTEM_GRAPH_VERSION
} from '../src/system';
import {panelNode, splitNode} from '../src/layout/tree';
import {PageTabs} from '../src/shell/PageTabs';
import {Timeline} from '../src/shell/Timeline';
import {WorkspaceArea, type WorkspaceCallbacks} from '../src/shell/WorkspaceArea';
import {StatusStrip} from '../src/shell/StatusStrip';

const emptyPlayback: PlaybackState = {
  mode: 'PAUSED',
  cursor_ns: null,
  bounds: null,
  stats: {skipped: 0, late: 0, invalid: 0},
  status: 'Disconnected',
  connection: 'idle'
};

// Two samples apart, so rates are measured rather than absent.
function state(declared = false): SystemState {
  const previous = parseSystemGraph(demoSystemGraph(500n));
  const graph = parseSystemGraph(demoSystemGraph(1500n));
  const rates: Record<string, number> = {};
  for (const [key, value] of eventRates(graph, previous)) rates[key] = value;
  return {
    graph,
    stale: false,
    rates,
    error: '',
    declared: declared ? parseDeclaredGraph(demoDeclaredGraph()) : null,
    declaredError: ''
  };
}

const render = (element: React.ReactElement) =>
    renderToStaticMarkup(element).replace(/<[^>]*>/g, '');

// Render a panel (which reads hooks) inside a static studio with this system.
function renderPanel(def: AnyPanelDefinition, system: SystemState,
                     playback: PlaybackState = emptyPlayback): string {
  return render(
      <StudioProvider studio={createStaticStudio({system, playback})}>
        <def.component config={def.defaultConfig} setConfig={() => {}}
                       instanceId="test"/>
      </StudioProvider>);
}

test('a stale graph stays inspectable but makes no live-node claim', () => {
  const graph = parseSystemGraph(demoSystemGraph(4000n));
  const total = graph.nodes.length;
  assert.ok(graph.nodes.some(n => n.alive) && graph.nodes.some(n => !n.alive));
  const system: SystemState =
      {graph, stale: true, rates: {}, error: '', declared: null, declaredError: ''};

  const view = renderPanel(systemPanel, system);
  assert.ok(view.includes('SYSTEM GRAPH STALE'));
  assert.ok(view.includes(`?/${total} nodes live`));
  for (const node of graph.nodes) assert.ok(view.includes(node.name), node.name);
  assert.ok(view.includes('UNKNOWN · last known alive'));
  assert.ok(view.includes('UNKNOWN · last known stopped'));

  const health = renderPanel(healthPanel, system);
  assert.ok(health.includes('which nodes are alive is unknown'));
  assert.ok(!health.includes('stopped heartbeating'));
  assert.ok(health.includes(`unknown of ${total}`));

  assert.ok(renderPanel(timingPanel, system).includes('SYSTEM GRAPH STALE'));

  const strip = render(
      <StudioProvider studio={createStaticStudio({system, playback: emptyPlayback})}>
        <StatusStrip/>
      </StudioProvider>);
  assert.ok(strip.includes(`?/${total} · STALE`), strip);

  // The same graph, current, says which node stopped.
  const fresh = renderPanel(healthPanel, {...system, stale: false});
  assert.ok(fresh.includes('stopped heartbeating'));
  assert.ok(!fresh.includes('SYSTEM GRAPH STALE'));
});

test('a node that stopped heartbeating is marked stale, not merely absent',
     () => {
       const graph = parseSystemGraph(demoSystemGraph(4000n));
       const dead = graph.nodes.filter(n => !n.alive);
       assert.ok(dead.length, 'demo graph has no stale node to render');

       const html = renderPanel(systemPanel, {
         graph,
         stale: false,
         rates: {},
         error: '',
         declared: null,
         declaredError: ''
       });
       assert.ok(html.includes('STALE'));
       for (const node of dead) assert.ok(html.includes(node.name));
     });

test('a node card says who drives its subsystem, and none when nobody does',
     () => {
       const card = (sequence: bigint, name: string) => {
         const graph = parseSystemGraph(demoSystemGraph(sequence));
         return render(<NodeCard graph={graph} stale={false}
                                 node={graph.nodes.find(n => n.name === name)!}
                                 rates={{}} selected={false}
                                 onSelect={() => {}}/>);
       };
       const driving = card(50n, 'drivetrain');
       assert.match(driving, /driven byteleop/);
       const idle = card(250n, 'drivetrain');
       assert.match(idle, /driven bynone/);
       assert.ok(!card(50n, 'pose_estimator').includes('driven by'));

       const graph = parseSystemGraph(demoSystemGraph(50n));
       const wiring = render(<Wiring graph={graph} stale={false}
                                     node={graph.nodes.find(
                                         n => n.name === 'drivetrain')!}
                                     rates={{}}/>);
       assert.ok(wiring.includes('driven by teleop'));
     });

// REQ-SAFE-41: nobody drives and the node is idle, against nobody drives and
// the devices flush is holding back outputs the node set (the registry row's
// outputs_held), for a node with Targets and for one without; a row that is
// not live claims neither.
test('a node card tells a node held back by the target gate from an idle one',
     () => {
       const graph = parseSystemGraph(demoSystemGraph(250n));
       const card = (name: string, outputs_held: boolean, stale = false) => {
         const node = {...graph.nodes.find(n => n.name === name)!, outputs_held};
         return render(<NodeCard graph={graph} stale={stale} node={node}
                                 rates={{}} selected={false}
                                 onSelect={() => {}}/>);
       };
       const idle = card('drivetrain', false);
       assert.match(idle, /driven bynone/);
       assert.ok(!idle.includes('outputs held'), idle);

       const trying = card('drivetrain', true);
       assert.match(trying, /driven bynone · outputs held: no live target/);
       // What to do about it, on the card.
       assert.match(trying, /publish a lane this mode.+target policy lists/);
       assert.match(trying, /set outputs from what this tick.+get\(\) returned/);

       // A node without Targets says nothing about who drives until the
       // flush holds back its outputs.
       assert.ok(!card('pose_estimator', false).includes('driven by'));
       assert.match(card('pose_estimator', true),
                    /driven bynone · outputs held: no live target/);

       assert.ok(!card('drivetrain', true, true).includes('outputs held'));

       const wiring = render(<Wiring graph={graph} stale={false}
                                     node={{...graph.nodes.find(
                                         n => n.name === 'drivetrain')!,
                                            outputs_held: true}}
                                     rates={{}}/>);
       assert.ok(wiring.includes('driven by none · outputs held: no live target'),
                 wiring);
     });


// REQ-OPS-18, REQ-OPS-43: a node whose wakes were lost, or a bridge that
// skipped requests, says so on its card; a healthy node, or one from a
// bridge that predates the counters, shows nothing.
test('a node card shows lost wakes and skipped requests only when nonzero', () => {
  const graph = parseSystemGraph(demoSystemGraph(50n));
  const card = (node: typeof graph.nodes[number]) =>
      render(<NodeCard graph={graph} stale={false} node={node} rates={{}}
                       selected={false} onSelect={() => {}}/>);
  const bridge = graph.nodes.find(n => n.name === 'hardware_node')!;
  const quiet = card(bridge);
  assert.ok(!/LOST WAKES|STALLED ARMS|POLLING|SKIPPED REQUESTS/.test(quiet), quiet);
  assert.equal(card({...bridge, delivery: null}), quiet);

  const lossy = card({...bridge, delivery: {wake_failures: '3', stalled_arms: '0',
                                            wake_fallbacks: '0',
                                            requests_skipped: '12'}});
  assert.match(lossy, /LOST WAKES 3/);
  assert.match(lossy, /SKIPPED REQUESTS 12/);
  assert.ok(!/STALLED ARMS|POLLING/.test(lossy), lossy);
});

test('a malformed document is reported in place of the graph it replaced', () => {
  const html = renderPanel(systemPanel, {
    graph: null,
    stale: true,
    rates: {},
    error: 'Invalid system graph: nodes[0].name must be a string',
    declared: null,
    declaredError: ''
  });
  assert.ok(html.includes('nodes[0].name must be a string'));
});

test('timing leaves passive source latency unknown but preserves measured zero', () => {
  const system = state();
  const template = system.graph!.nodes[0].sources[0];
  system.graph!.nodes = [{
    ...system.graph!.nodes[0],
    sources: ['SENDER', 'FETCHER', 'TIMER', 'WATCHER'].map((kind, id) => ({
      ...template, kind: kind as typeof template.kind, id, name: `source-${kind}`,
      last_latency_ns: '0', max_latency_ns: '0'
    }))
  }];
  const text = renderPanel(timingPanel, system);
  for (const kind of ['SENDER', 'FETCHER', 'TIMER', 'WATCHER']) {
    const start = text.indexOf(`source-${kind}`);
    assert.ok(start >= 0);
    const end = text.indexOf('source-', start + 1);
    const row = text.slice(start, end < 0 ? undefined : end);
    if (kind === 'SENDER' || kind === 'FETCHER') {
      assert.ok(!row.includes('0 µs'));
      assert.ok(row.includes('——'));
    } else {
      assert.ok(row.includes('0 µs0 µs'));
    }
  }
});

test('with no declared graph every view is exactly what it was before', () => {
  const system = state();
  assert.equal(system.declared, null);
  for (const [name, html] of [
         ['system', renderPanel(systemPanel, system)],
         ['overview', renderPanel(healthPanel, system)],
       ] as const) {
    for (const claim of ['Declared graph', 'nodes declared', 'never appeared',
                         'Launcher lint'])
      assert.ok(!html.includes(claim), `${name} claims "${claim}"`);
  }
});

test('the overview reads declared against live, and names what never appeared',
     () => {
       const html = renderPanel(healthPanel, state(true));
       assert.ok(html.includes('Declared'), 'no declared row');
       assert.ok(html.includes('7 nodes, 6 live'), 'declared vs live not shown');
       assert.ok(html.includes('Never appeared'));
       assert.ok(html.includes('shooter'));
       assert.ok(html.includes('0 errors, 1 warnings'), 'no lint tally');

     });

test('the attention list flags real orphans and leaves the design alone', () => {
  const html = renderPanel(healthPanel, state(true));
  assert.ok(html.includes('/shooter/state'), 'a real orphan was not flagged');
  assert.ok(/ lost [^<]* messages/.test(html), 'the lossy topic was not flagged');

  for (const quiet of ['/hw/command', '/drivetrain/target/auto',
                       '/shooter/target/auto'])
    assert.ok(!html.includes(quiet), `${quiet} was flagged as a fault`);

  // A topic the launcher already spoke about is raised once, in the launcher's
  // words; the topic name also appears elsewhere as the bridge's own topic.
  assert.ok(html.includes('launcher: /talos/telemetry'));
  assert.ok(!html.includes('/talos/telemetry is published but nobody reads it'),
            'the same finding was reported twice');

  assert.ok(html.includes('/shooter/target/teleop'));
});

// REQ-CONTRACT-09
test('the attention list calls no topic unread that only telemetry observes',
     () => {
       // No declared graph, so every note here is the panel's own. Telemetry
       // alone observes /pose_estimator/state; nothing reads or observes
       // /talos/telemetry.
       const html = renderPanel(healthPanel, state(false));
       assert.ok(
           !html.includes('/pose_estimator/state is published but nobody reads it'),
           'an observed topic was called unread');
       assert.ok(html.includes('/talos/telemetry is published but nobody reads it'),
                 'a topic nobody reads or observes was not called unread');
     });

const workspaceCallbacks: WorkspaceCallbacks = {
  onSplit() {}, onClose() {}, onSwitch() {}, onConfig() {}, onResize() {},
  onMaximize() {}, onFocusPanel() {}
};

type ViewElement = React.ReactElement<{children?: React.ReactNode}>;
// Inspect the returned element tree without needing a browser DOM. Components
// using hooks are evaluated only inside a server-rendered probe.
function componentOutput(element: ViewElement): ViewElement {
  return (element.type as (props: typeof element.props) => ViewElement)(
      element.props);
}

test('panel identity keys reset panel state and errors when its type changes', () => {
  const panel = (panelId: string, instanceId = 'one') => {
    const area = WorkspaceArea({
      root: panelNode(panelId, instanceId, undefined),
      maximized: null, callbacks: workspaceCallbacks
    });
    const chrome = area.props.children as ViewElement;
    const boundary = chrome.props.children as ViewElement;
    const content = boundary.props.children as ViewElement;
    return [chrome.key, boundary.key, content.key];
  };
  assert.deepEqual(panel('health'), ['one', 'one:health', 'one:health']);
  assert.deepEqual(panel('timing'), ['one', 'one:timing', 'one:timing']);
  assert.deepEqual(panel('health', 'two'), ['two', 'two:health', 'two:health']);
});

test('split siblings retain instance keys when another sibling closes', () => {
  const keys = (ids: string[]) => {
    const area = WorkspaceArea({
      root: splitNode('row', ids.map(id => panelNode('health', id, undefined))),
      maximized: null, callbacks: workspaceCallbacks
    });
    const split = componentOutput(area.props.children as ViewElement);
    return (split.props.children as ViewElement[]).map(child => child.key);
  };
  assert.deepEqual(keys(['a', 'b', 'c']), ['a', 'b', 'c']);
  assert.deepEqual(keys(['b', 'c']), ['b', 'c']);
});

function splitHandle(sizes: number[], onResize: (sizes: number[]) => void) {
  const root = splitNode('row', sizes.map((_, i) =>
      panelNode('health', `panel-${i}`, undefined)));
  root.sizes = sizes;
  const area = WorkspaceArea({
    root, maximized: null,
    callbacks: {...workspaceCallbacks, onResize: (_path, next) => onResize(next)}
  });
  const split = componentOutput(area.props.children as ViewElement);
  const fragment = (split.props.children as ViewElement[])[1];
  const handleElement = (fragment.props.children as ViewElement[])[0];
  let handle!: React.ReactElement<React.HTMLAttributes<HTMLDivElement>>;
  function Probe() {
    handle = componentOutput(handleElement) as typeof handle;
    return handle;
  }
  renderToStaticMarkup(<Probe/>);
  return handle.props;
}

test('divider keyboard resizing preserves the pair and leaves other panes alone', () => {
  for (const sizes of [[0.2, 0.3, 0.5], [0.12, 0.18, 0.7], [0.05, 0.05, 0.9]]) {
    for (const key of ['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown']) {
      let resized: number[] = [];
      let prevented = false, stopped = false;
      const handle = splitHandle(sizes, next => { resized = next; });
      handle.onKeyDown!({
        key,
        preventDefault() { prevented = true; },
        stopPropagation() { stopped = true; }
      } as unknown as React.KeyboardEvent<HTMLDivElement>);
      assert.ok(prevented && stopped);
      assert.ok(Math.abs(resized[0] + resized[1] - sizes[0] - sizes[1]) < 1e-12);
      assert.equal(resized[2], sizes[2]);
      const minimum = Math.min(0.12, (sizes[0] + sizes[1]) / 2);
      assert.ok(resized[0] >= minimum && resized[1] >= minimum - 1e-12);
    }
  }
});

test('divider pointer movement uses the whole split size rather than pair size', () => {
  let resized: number[] = [];
  const handle = splitHandle([0.2, 0.3, 0.5], next => { resized = next; });
  handle.onPointerDown!({
    clientX: 100, pointerId: 1,
    currentTarget: {
      parentElement: {getBoundingClientRect: () => ({width: 1000, height: 500})},
      setPointerCapture() {}
    }
  } as unknown as React.PointerEvent<HTMLDivElement>);
  handle.onPointerMove!({clientX: 200} as React.PointerEvent<HTMLDivElement>);
  assert.ok(Math.abs(resized[0] - 0.3) < 1e-12);
  assert.ok(Math.abs(resized[1] - 0.2) < 1e-12);
  assert.equal(resized[2], 0.5);
  handle.onPointerMove!({clientX: 2000} as React.PointerEvent<HTMLDivElement>);
  assert.deepEqual(resized, [0.38, 0.12, 0.5]);
  handle.onPointerUp!({} as React.PointerEvent<HTMLDivElement>);
  handle.onPointerMove!({clientX: 0} as React.PointerEvent<HTMLDivElement>);
  assert.deepEqual(resized, [0.38, 0.12, 0.5]);
});

test('timeline slider is focusable and its arrows seek once within bounds', () => {
  const sought: string[] = [];
  for (const [cursor, key, expected] of [
    ['500', 'ArrowLeft', '490'], ['500', 'ArrowRight', '510'],
    ['0', 'ArrowLeft', '0'], ['1000', 'ArrowRight', '1000']
  ]) {
    const studio = createStaticStudio({
      playback: {...emptyPlayback, bounds: {start: '0', end: '1000'}, cursor_ns: cursor}
    });
    studio.actions.seek = value => { sought.push(value); };
    let slider!: React.ReactElement<React.SVGProps<SVGSVGElement>>;
    function Probe() {
      const timeline = Timeline({
        stepNs: '20', onStepNs() {}, transportError: '', onTransportError() {}
      });
      const wrap = (timeline.props.children as ViewElement[])[1];
      const track = (wrap.props.children as ViewElement[])[1];
      slider = componentOutput(track) as typeof slider;
      return slider;
    }
    renderToStaticMarkup(<StudioProvider studio={studio}><Probe/></StudioProvider>);
    assert.equal(slider.props.tabIndex, 0);
    let prevented = false, stopped = false;
    slider.props.onKeyDown!({
      key, preventDefault() { prevented = true; },
      stopPropagation() { stopped = true; }
    } as unknown as React.KeyboardEvent<SVGSVGElement>);
    assert.ok(prevented && stopped);
    assert.equal(sought.at(-1), expected);
  }
  assert.equal(sought.length, 4);
});

// REQ-OPS-23: a bridge of another graph version leaves the page no graph.
// The system and health panels name the mismatch by both versions, and the
// attention list says the graph is unreadable rather than that nothing needs
// attention.
test('a graph version mismatch is named by both versions, never as nothing wrong',
     () => {
       const system: SystemState = {
         graph: null,
         stale: true,
         rates: {},
         error: String(new GraphVersionMismatch(SYSTEM_GRAPH_VERSION + 1)),
         declared: null,
         declaredError: ''
       };
       for (const def of [systemPanel, healthPanel, timingPanel]) {
         const html = renderToStaticMarkup(
             <StudioProvider studio={createStaticStudio({system, playback: emptyPlayback})}>
               <def.component config={def.defaultConfig} setConfig={() => {}}
                              instanceId="test"/>
             </StudioProvider>);
         assert.ok(html.includes(`data-bridge-version="${SYSTEM_GRAPH_VERSION + 1}"`),
                   def.id);
         assert.ok(html.includes(`data-page-version="${SYSTEM_GRAPH_VERSION}"`), def.id);
         if (def === healthPanel)
           assert.ok(html.includes('data-code="graph-version-mismatch"'));
         // Named, not marked stale: no graph is held to be stale.
         assert.ok(!/stale/i.test(html), `${def.id} flags a stale graph`);
       }
     });

test('StatusStrip marks non-finite battery, link age and estimator validity as unknown without warn',
     () => {
       for (const bad of [NaN, Infinity, -Infinity]) {
         const studio = createStaticStudio({
           frames: [{
             stream_id: 'a', sequence_id: '1', timestamp_ns: '1000000000', dictionary_id: 1,
             chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
             channels: {
               'hw/status/battery_v': bad,
               'hw/status/state_age_us': bad,
               'pose_estimator/state/pose/x_m': 1,
               'pose_estimator/state/pose/y_m': 2,
               'pose_estimator/state/valid': bad,
               'pose_estimator/state/observation_accepted_count': 0
             },
             units: {}, labels: {}
           }],
           playback: {...emptyPlayback, cursor_ns: '1000000000'}
         });
         const html = renderToStaticMarkup(
             <StudioProvider studio={studio}><StatusStrip/></StudioProvider>);
         assert.doesNotMatch(html, /— V/, html);
         for (const label of ['Battery', 'Link age', 'Estimator']) {
           const match = new RegExp(`class="([^"]*)"><small>${label}<\\/small><b>([^<]*)`).exec(html);
           assert.ok(match, `missing ${label}: ${html}`);
           const classes = match[1].split(' ');
           assert.ok(classes.includes('unknown'), `${label} not unknown for ${bad}`);
           assert.ok(!classes.includes('warn'), `${label} falsely warned for ${bad}`);
           assert.equal(match[2], '—', `${label} value for ${bad}`);
         }
       }
     });

test('sortTimingRows sorts declared Hz highest-first and tolerates NaN rates', () => {
  const system = state();
  const baseNode = system.graph!.nodes[0];
  const baseSource = baseNode.sources[0];
  const rows = [
    {node: baseNode, source: {...baseSource, id: 0, name: 'none', period_ns: '0'},
     rate: NaN, declared: undefined},
    {node: baseNode, source: {...baseSource, id: 1, name: 'slow', period_ns: '100000000'},
     rate: 10, declared: 10},
    {node: baseNode, source: {...baseSource, id: 2, name: 'fast', period_ns: '5000000'},
     rate: 200, declared: 200}
  ];
  assert.deepEqual(
      sortTimingRows(rows, {column: 'period', descending: true}).map(r => r.source.name),
      ['fast', 'slow', 'none']);
  assert.deepEqual(
      sortTimingRows(rows, {column: 'rate', descending: true}).map(r => r.source.name),
      ['fast', 'slow', 'none']);
});

test('Wiring counts observers of owner-published topics as connected and ignores NaN rates',
     () => {
       const graph = parseSystemGraph(demoSystemGraph(50n));
       const est = graph.nodes.find(n => n.name === 'pose_estimator')!;
       const wiringHtml = renderToStaticMarkup(
           <Wiring graph={graph} stale={false} node={est} rates={{}}/>);
       assert.ok(wiringHtml.includes('telemetry (observer)'), wiringHtml);
       assert.doesNotMatch(
           wiringHtml,
           /class="dangling"[^>]*>[^<]*<div class="edge-topic"><code>\/pose_estimator\/state<\/code>/,
           wiringHtml);

       // NodeCard and TopicTable ignore NaN rates when a finite rate exists.
       const dt = graph.nodes.find(n => n.name === 'drivetrain')!;
       const timer = dt.sources.find(s => s.kind === 'TIMER')!;
       const card = render(<NodeCard graph={graph} stale={false}
           node={{...dt, sources: [...dt.sources, {...timer, id: timer.id + 100}]}}
           rates={{[`drivetrain ${timer.id}`]: NaN, [`drivetrain ${timer.id + 100}`]: 150}}
           selected={false} onSelect={() => {}}/>);
       assert.ok(card.includes('150 Hz'), card);

       const sender = dt.sources.find(s => s.kind === 'SENDER')!;
       const topicHtml = render(
           <TopicTable graph={graph} rates={{[`drivetrain ${sender.id}`]: NaN}}
                       filter={sender.name} onPickNode={() => {}}/>);
       assert.doesNotMatch(topicHtml, /NaN/, topicHtml);
     });

test('divider ignores zero-width drags and non-finite sizes', () => {
  let calls = 0;
  const zeroHandle = splitHandle([0.5, 0.5], () => { calls++; });
  zeroHandle.onPointerDown!({
    clientX: 100, pointerId: 1,
    currentTarget: {
      parentElement: {getBoundingClientRect: () => ({width: 0, height: 0})},
      setPointerCapture() {}
    }
  } as unknown as React.PointerEvent<HTMLDivElement>);
  zeroHandle.onPointerMove!({clientX: 110} as React.PointerEvent<HTMLDivElement>);
  assert.equal(calls, 0);

  const nanHandle = splitHandle([NaN, 0.5], () => { calls++; });
  nanHandle.onKeyDown!({
    key: 'ArrowRight', preventDefault() {}, stopPropagation() {}
  } as unknown as React.KeyboardEvent<HTMLDivElement>);
  assert.equal(calls, 0);
});

test('PageTabs renders rename input outside tab button and Escape cancels before blur',
     () => {
       const pages = [
         {id: 'p1', title: 'Page 1', root: panelNode('health', 'i1', undefined)},
         {id: 'p2', title: 'Page 2', root: panelNode('health', 'i2', undefined)}
       ];
       const renamed: [string, string][] = [];
       const html = renderToStaticMarkup(
           <PageTabs pages={pages} activePageId="p1" renamingId="p1"
                     onSelect={() => {}} onStartRename={() => {}}
                     onRename={(id, t) => renamed.push([id, t])}
                     onClose={() => {}} onAdd={() => {}} onReset={() => {}}/>);
       assert.doesNotMatch(html, /<button[^>]*role="tab"[^>]*>[^<]*<input/, html);
       assert.ok(html.includes('class="tab-rename"'), html);

       let input!: React.ReactElement<React.InputHTMLAttributes<HTMLInputElement>>;
       function Probe() {
         const nav = PageTabs({
           pages, activePageId: 'p1', renamingId: 'p1',
           onSelect() {}, onStartRename() {},
           onRename(id, t) { renamed.push([id, t]); },
           onClose() {}, onAdd() {}, onReset() {}
         });
         const list = (nav.props.children as [ViewElement[], ViewElement])[0];
         const renameEl = (list[0].props.children as ViewElement[])[0];
         input = componentOutput(renameEl) as typeof input;
         return input;
       }
       renderToStaticMarkup(<Probe/>);
       input.props.onKeyDown!({
         key: 'Escape',
         currentTarget: {value: 'Draft'},
         preventDefault() {},
         stopPropagation() {}
       } as unknown as React.KeyboardEvent<HTMLInputElement>);
       input.props.onBlur!({
         target: {value: 'Draft'}
       } as unknown as React.FocusEvent<HTMLInputElement>);
       assert.deepEqual(renamed, [['p1', 'Page 1']]);
     });

test('UnknownPanel safely renders non-JSON-serializable config', () => {
  const circular: Record<string, unknown> = {};
  circular.self = circular;
  const html = renderToStaticMarkup(<UnknownPanel panelId="legacy" config={circular}/>);
  assert.ok(html.includes('legacy'), html);
  assert.ok(html.includes('preserved'), html);
});

// REQ-OPS-23: /drive widgets, Pose3dHud, and FreshnessNotice never render raw
// "NaN" or "Infinity" and fail closed with bad/INVALID alarms when thresholds
// are configured.
test('/drive widgets render — and bad INVALID alarms on non-finite telemetry', () => {
  for (const bad of [NaN, Infinity, -Infinity]) {
    const layout = parseLayout({
      columns: 4,
      rows: 2,
      widgets: [
        {kind: 'power', at: [0, 0, 1, 1], title: 'Battery', warn_below_v: 11.5,
         channels: {battery_v: 'hw/status/battery_v', health_valid: 'hw/status/health_valid'}},
        {kind: 'number', at: [1, 0, 1, 1], title: 'Speed', warn_below: 0, warn_above: 100,
         precision: 1, channels: {channel: 'shooter/state/vel_rps'}},
        {kind: 'text', at: [2, 0, 1, 1], title: 'Mode', channels: {channel: 'shooter/state/mode'}},
        {kind: 'routine', at: [3, 0, 1, 1], title: 'Auto',
         channels: {channel: 'auto/state/routine', phase: 'auto/state/phase'}},
      ],
    });
    const model = new DriveModel('ws://127.0.0.1:5800/drive', () => ({
      binaryType: 'arraybuffer',
      onopen: null,
      onmessage: null,
      onclose: null,
      onerror: null,
      send() {},
      close() {},
    }));
    model.latest = {
      stream_id: 'a',
      sequence_id: '1',
      timestamp_ns: '1000000000',
      dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {
        'hw/status/battery_v': bad,
        'hw/status/health_valid': 1,
        'shooter/state/vel_rps': bad,
        'shooter/state/mode': bad,
        'auto/state/routine': bad,
        'auto/state/phase': bad,
      },
      units: {'hw/status/battery_v': 'V', 'shooter/state/vel_rps': 'rps'},
      labels: {},
    };
    const html = renderDashboard(layout, model, 0);
    assert.doesNotMatch(html, /\bNaN\b|\bInfinity\b/, `bad=${bad}: ${html}`);
    assert.match(html, /class="big bad"><span class="absent">—<\/span>/);
    assert.match(html, /tag-bad">INVALID</);
  }
});

// REQ-OPS-23, REQ-DEV-56: Pose3dHud formatters and component render '—' /
// 'Pose unavailable' on non-finite pose, slip, and normal-force telemetry.
test('Pose3dHud renders — on non-finite pose, slip, and normal-force telemetry', () => {
  for (const bad of [NaN, Infinity, -Infinity]) {
    assert.equal(fmtMeters(bad), '—');
    assert.equal(fmtSignedMeters(bad), '—');
    assert.equal(fmtDeg(bad), '—');
  }
  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a',
      sequence_id: '1',
      timestamp_ns: '5000000000',
      dictionary_id: 1,
      chassis: {x: NaN, y: Infinity, z: -Infinity, roll: NaN, pitch: 0, yaw: Infinity},
      channels: {
        'sim/state/chassis/x_m': NaN,
        'sim/state/chassis/y_m': Infinity,
        'sim/state/chassis/z_m': -Infinity,
        'sim/state/chassis/roll_rad': NaN,
        'sim/state/chassis/pitch_rad': 0,
        'sim/state/chassis/yaw_rad': Infinity,
        'sim/state/wheels/wheel_count': 1,
        'sim/state/wheels/slip_mps/0': NaN,
        'sim/state/wheels/normal_force_n/0': Infinity,
      },
      units: {},
      labels: {},
    }],
    playback: {
      mode: 'LIVE_STREAMING',
      cursor_ns: '5000000000',
      clock_ns: '5000000000',
      bounds: null,
      stats: {skipped: 0, late: 0, invalid: 0},
      status: 'Live',
      connection: 'live',
    },
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <Pose3dHud robotOnly={false} robotModelMissing={false}
                   simScene={EMPTY_SIM_SCENE_STATE} dictionary={[]}
                   poseTopic={undefined} mechanismRig={null}
                   mechanismsEnabled={false} connection="live"
                   reloadSimScene={() => {}}/>
      </StudioProvider>);
  assert.doesNotMatch(html, /\bNaN\b|\bInfinity\b/, html);
  assert.match(html, /Pose unavailable/, html);
});

// REQ-OPS-23: FreshnessNotice renders '—' on non-finite stale samples and
// formatFreshnessAge guards non-finite ages.
test('FreshnessNotice and formatFreshnessAge fail closed on non-finite inputs', () => {
  assert.equal(formatFreshnessAge(null), 'age unknown');
  assert.equal(formatFreshnessAge(10n ** 400n), 'age unknown');

  const studio = createStaticStudio({
    frames: [{
      stream_id: 'a',
      sequence_id: '1',
      timestamp_ns: '1000000000',
      dictionary_id: 1,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: {'shooter/state/vel_rps': NaN},
      units: {},
      labels: {},
    }],
    playback: {
      mode: 'LIVE_STREAMING',
      cursor_ns: '1000000000',
      clock_ns: '5000000000',
      bounds: null,
      stats: {skipped: 0, late: 0, invalid: 0},
      status: 'Live',
      connection: 'live',
    },
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <FreshnessNotice/>
      </StudioProvider>);
  assert.doesNotMatch(html, /\bNaN\b|\bInfinity\b/, html);
  assert.match(html, /shooter\/state\/vel_rps: —/, html);
});
