// Layout undo/redo, bridge address entry, shell hotkey ownership, channel
// search and plot zoom retention (REQ-OPS-23, REQ-SAFE-35).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {RobotEvent} from '../src/data/types';
import {amend, commit, createHistory, MAX_UNDO_STEPS, redo, undo} from '../src/layout/history';
import {
  close,
  duplicatePage,
  findPanel,
  forEachPanel,
  makePage,
  movePage,
  panelNode,
  setConfig,
  splitNode
} from '../src/layout/tree';
import type {LayoutNode, Workspace} from '../src/layout/types';
import {WORKSPACE_KEY} from '../src/layout/workspace';
import {shouldResetPlotScales} from '../src/panels/plot';
import {
  BRIDGE_URLS_KEY,
  loadRecentUrls,
  MAX_RECENT_URLS,
  normalizeBridgeUrl,
  rememberUrl
} from '../src/shell/bridgeUrl';
import {channelCommands, filterCommands} from '../src/shell/commands';
import {adjacentEventTime, targetOwnsKey} from '../src/shell/hotkeys';
import {Shell} from '../src/shell/Shell';
import {installDomShim, ShimKeyboardEvent} from './dom_shim';

function bench(): Workspace {
  const page = makePage('Bench', splitNode('row', [
    panelNode('events', 'a', {text: 'old'}), panelNode('plot', 'b', {channels: ['v']})
  ]), 'page-1');
  return {version: 1, activePage: page.id, pages: [page]};
}
const withRoot = (w: Workspace, fn: (root: LayoutNode) => LayoutNode): Workspace =>
    ({...w, pages: w.pages.map(p => ({...p, root: fn(p.root)}))});
const panelIn = (w: Workspace, id: string) => findPanel(w.pages[0].root, id);

test('undo brings back a closed panel with its settings and keeps newer settings elsewhere', () => {
  let h = createHistory(bench());
  h = commit(h, withRoot(h.present, r => close(r, 'b')!), 'Close Plot');
  h = amend(h, withRoot(h.present, r => setConfig(r, 'a', {text: 'new'})));
  assert.equal(h.past.length, 1, 'settings are not undo steps');

  h = undo(h);
  assert.deepEqual(panelIn(h.present, 'b')?.config, {channels: ['v']});
  assert.deepEqual(panelIn(h.present, 'a')?.config, {text: 'new'});

  h = redo(h);
  assert.equal(panelIn(h.present, 'b'), null);
  assert.equal(undo(createHistory(bench())).past.length, 0);
});

test('one divider drag is one undo step, a new edit drops redo, and history is bounded', () => {
  const sized = (w: Workspace, share: number) =>
      withRoot(w, r => ({...r, sizes: [share, 1 - share]} as LayoutNode));
  let h = createHistory(bench());
  for (const share of [0.4, 0.3, 0.2]) h = commit(h, sized(h.present, share), 'Resize', 'k');
  assert.equal(h.past.length, 1);
  h = undo(h);
  assert.deepEqual((h.present.pages[0].root as {sizes: number[]}).sizes, [0.5, 0.5]);
  h = commit(h, sized(h.present, 0.6), 'Resize', 'k');
  assert.equal(h.future.length, 0);
  assert.equal(commit(h, h.present, 'Nothing'), h);
  for (let i = 0; i < MAX_UNDO_STEPS * 2; i++) h = commit(h, {...h.present}, 'Edit');
  assert.equal(h.past.length, MAX_UNDO_STEPS);
});

test('duplicatePage gives every copied panel its own identity and movePage stops at the ends', () => {
  const w = duplicatePage(bench(), 'page-1');
  assert.deepEqual(w.pages.map(p => p.title), ['Bench', 'Bench copy']);
  assert.equal(w.activePage, w.pages[1].id);
  const ids: string[] = [];
  for (const page of w.pages) forEachPanel(page.root, p => ids.push(p.instanceId));
  assert.equal(new Set(ids).size, 4);
  assert.equal(movePage(w, 'page-1', -1), w);
  assert.deepEqual(movePage(w, 'page-1', 1).pages.map(p => p.title), ['Bench copy', 'Bench']);
});

test('normalizeBridgeUrl completes a bare host and refuses what is not an address', () => {
  assert.equal(normalizeBridgeUrl(' 10.0.0.5 '), 'ws://10.0.0.5:5800/telemetry');
  assert.equal(normalizeBridgeUrl('robot.local:9000'), 'ws://robot.local:9000/telemetry');
  assert.equal(normalizeBridgeUrl('http://robot.local:5800/'), 'ws://robot.local:5800/telemetry');
  assert.equal(normalizeBridgeUrl('wss://robot.local/feed'), 'wss://robot.local/feed');
  for (const bad of ['', '  ', '1234', 'ftp://robot', 'not a host'])
    assert.equal(normalizeBridgeUrl(bad), null, bad);
});

test('recent bridge addresses are newest first, unique, bounded, and survive bad storage', () => {
  const dom = installDomShim();
  try {
    let recent: string[] = [];
    for (let i = 0; i < MAX_RECENT_URLS + 2; i++)
      recent = rememberUrl(`ws://h${i}:5800/telemetry`, recent);
    recent = rememberUrl('ws://h4:5800/telemetry', recent);
    assert.equal(recent[0], 'ws://h4:5800/telemetry');
    assert.equal(new Set(recent).size, MAX_RECENT_URLS);
    assert.deepEqual(loadRecentUrls(), recent);
    localStorage.setItem(BRIDGE_URLS_KEY, '{oops');
    assert.deepEqual(loadRecentUrls(), []);
    localStorage.setItem(BRIDGE_URLS_KEY, '["ftp://x", 3]');
    assert.deepEqual(loadRecentUrls(), []);
  } finally {
    dom.cleanup();
  }
});

test('a focused button keeps only its press keys; fields and menus keep every key', () => {
  const dom = installDomShim();
  try {
    const make = (tag: string, attrs: Record<string, string> = {}) => {
      const el = dom.document.createElement(tag);
      for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
      return el as unknown as EventTarget;
    };
    const button = make('button');
    assert.equal(targetOwnsKey(button, ' '), true);
    assert.equal(targetOwnsKey(button, 'ArrowRight'), false);
    assert.equal(targetOwnsKey(button, 'l'), false);
    assert.equal(targetOwnsKey(make('input', {type: 'checkbox'}), '3'), false);
    assert.equal(targetOwnsKey(make('input'), '3'), true);
    assert.equal(targetOwnsKey(make('select'), 'l'), true);
    const slider = make('div', {role: 'slider'});
    assert.equal(targetOwnsKey(slider, 'ArrowLeft'), true);
    assert.equal(targetOwnsKey(slider, ']'), false);
  } finally {
    dom.cleanup();
  }
});

test('adjacentEventTime finds the nearest event strictly either side of the cursor', () => {
  const events = ['30', '10', '20', 'bad'].map((t_ns): RobotEvent =>
      ({id: t_ns, t_ns, severity: 'info', category: 'system', title: t_ns}));
  assert.equal(adjacentEventTime(events, '20', -1), '10');
  assert.equal(adjacentEventTime(events, '20', 1), '30');
  assert.equal(adjacentEventTime(events, '30', 1), null);
  assert.equal(adjacentEventTime(events, null, 1), null);
});

test('channel commands stay out of the empty palette and lead a search for their name', () => {
  const plotted: string[] = [];
  const commands = [
    {id: 'panel:plot', title: 'Add panel Plot', run() {}},
    ...channelCommands([{name: 'drive/battery_v', unit: 'V'}], new Set(),
                       name => plotted.push(name))
  ];
  assert.deepEqual(filterCommands(commands, '').map(c => c.id), ['panel:plot']);
  const [first] = filterCommands(commands, 'battery');
  first.run();
  assert.deepEqual(plotted, ['drive/battery_v']);
  assert.equal(filterCommands(commands, 'plot')[0].id, 'panel:plot');
});

test('a range the user zoomed to survives live updates until the data leaves it', () => {
  const at = (first: number, last: number, userZoomed: boolean) => shouldResetPlotScales({
    windowChanged: false, mode: 'LIVE_STREAMING', times: [first, last],
    xScale: {min: 2, max: 4}, userZoomed
  });
  assert.equal(at(0, 10, true), false);
  assert.equal(at(3, 10, true), false, 'part of the range is still retained');
  assert.equal(at(5, 10, true), true, 'the history has moved past it');
  assert.equal(at(0, 10, false), true);
  assert.equal(shouldResetPlotScales({
    windowChanged: true, mode: 'LIVE_STREAMING', times: [0, 10],
    xScale: {min: 2, max: 4}, userZoomed: true
  }), true);
});

test('Shell undoes a panel close, switches pages by digit, and yields to a keyboard-driven panel', () => {
  const dom = installDomShim();
  const first = makePage('First', splitNode('row', [
    panelNode('robot', 'p1', undefined), panelNode('health', 'p2', undefined)
  ]));
  const second = makePage('Second', panelNode('health', 'p3', undefined));
  localStorage.setItem(WORKSPACE_KEY, JSON.stringify(
      {version: 1, activePage: first.id, pages: [first, second]}));
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);
  const studio = createStaticStudio({playback: {
    connection: 'live', mode: 'LIVE_STREAMING', status: 'WebSocket connected',
    bounds: {start: '1000000000', end: '2000000000'}, cursor_ns: '2000000000'
  }});
  const panels = () => container.querySelectorAll('.panel-shell').length;
  const press = (key: string, init: KeyboardEventInit = {}) => act(() => {
    dom.window.dispatchEvent(new ShimKeyboardEvent('keydown', {key, ...init}));
  });
  try {
    act(() => root.render(<StudioProvider studio={studio}><Shell/></StudioProvider>));
    assert.equal(panels(), 2);
    act(() => container.querySelector('[aria-label="Close Health"]')!.click());
    assert.equal(panels(), 1);
    assert.match(container.querySelector('[data-testid="shell-toast"]')!.textContent,
                 /Closed Health/);
    press('z', {ctrlKey: true});
    assert.equal(panels(), 2);

    press('m');
    assert.equal(panels(), 1);
    press('Escape');
    assert.equal(panels(), 2);

    // While Sim DS drives from the keyboard, a stray digit must not unmount it.
    const driving = dom.document.createElement('div');
    driving.setAttribute('data-keyboard-capture', 'true');
    dom.document.body.appendChild(driving);
    press('2');
    assert.equal(panels(), 2);
    driving.setAttribute('data-keyboard-capture', 'false');
    press('2');
    assert.equal(panels(), 1);
  } finally {
    act(() => root.unmount());
    dom.cleanup();
  }
});
