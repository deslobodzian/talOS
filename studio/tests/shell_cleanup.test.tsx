// Regression tests for Studio shell cleanup tickets #1, #3, #4, #5, #6, #10.
// Applicable requirements: REQ-OPS-23, REQ-OPS-41, REQ-OPS-51, REQ-SAFE-35.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {deriveSourceState} from '../src/data/hooks';
import {
  DEFAULT_REVIEW_URL,
  describeReviewError,
  isLoopbackUrl,
  listSessions,
  normalizeReviewServerUrl,
  resolveInitialReviewServer,
  REVIEW_SERVER_STORAGE_KEY,
  ReviewError,
  saveReviewServer,
  type FetchLike
} from '../src/data/review';
import {createStaticStudio, StudioProvider} from '../src/data/studio';
import type {PlaybackState} from '../src/data/types';
import {makePage, panelNode, splitNode} from '../src/layout/tree';
import type {Workspace} from '../src/layout/types';
import {exportWorkspace} from '../src/layout/workspace';
import {Header} from '../src/shell/Header';
import {PageTabs} from '../src/shell/PageTabs';
import {ReviewPicker} from '../src/shell/ReviewPicker';
import {
  describeWorkspace,
  restoreClosedPage,
  shouldShowSourceChooser,
  SourceChooser,
  validateWorkspaceImport
} from '../src/shell/Shell';
import {collectPanels, narrowPanelLabels, WorkspaceArea, type WorkspaceCallbacks} from '../src/shell/WorkspaceArea';
import {PanelChrome} from '../src/ui/PanelChrome';

const noop = () => {};

const basePlayback: PlaybackState = {
  mode: 'LIVE_STREAMING',
  cursor_ns: null,
  bounds: null,
  stats: {skipped: 0, late: 0, invalid: 0},
  status: 'Disconnected',
  connection: 'idle'
};

const sampleBounds = {start: '1000000000', end: '2000000000'};

const workspaceCallbacks: WorkspaceCallbacks = {
  onSplit: noop,
  onClose: noop,
  onSwitch: noop,
  onConfig: noop,
  onResize: noop,
  onMaximize: noop,
  onFocusPanel: noop
};

function renderWithStudio(node: React.ReactNode, playback: Partial<PlaybackState> = {}) {
  const studio = createStaticStudio({playback: {...basePlayback, ...playback}});
  return renderToStaticMarkup(<StudioProvider studio={studio}>{node}</StudioProvider>);
}

// --- Ticket #1: Shared source/connection state in Header --------------------

// REQ-OPS-23: Header derives disconnected, simulated demo, live, and lost
// states from shared SourceState and keeps Connect available for recovery.
test('Header unambiguously reflects disconnected, demo, live, and lost source states', () => {
  const disconnectedHtml = renderWithStudio(
      <Header url="ws://127.0.0.1:5800/telemetry" onUrl={noop} onConnect={noop}
              onDemo={noop} onImportClick={noop} onExport={noop} onReset={noop}
              onReview={noop}/>,
      {connection: 'idle', mode: 'LIVE_STREAMING', bounds: null, status: 'Disconnected'});
  assert.match(disconnectedHtml, /data-source-kind="disconnected"/);
  assert.match(disconnectedHtml, /data-tone="idle"/);
  assert.match(disconnectedHtml, />Disconnected</);
  assert.match(disconnectedHtml, />Connect</);

  const demoHtml = renderWithStudio(
      <Header url="ws://127.0.0.1:5800/telemetry" onUrl={noop} onConnect={noop}
              onDemo={noop} onImportClick={noop} onExport={noop} onReset={noop}
              onReview={noop}/>,
      {connection: 'demo', mode: 'LIVE_STREAMING', bounds: sampleBounds, status: 'Deterministic demo · 50 Hz'});
  assert.match(demoHtml, /data-source-kind="demo"/);
  assert.match(demoHtml, /data-tone="demo"/);
  assert.match(demoHtml, /Simulated demo/);
  assert.match(demoHtml, />Connect</);

  const liveHtml = renderWithStudio(
      <Header url="ws://127.0.0.1:5800/telemetry" onUrl={noop} onConnect={noop}
              onDemo={noop} onImportClick={noop} onExport={noop} onReset={noop}
              onReview={noop}/>,
      {connection: 'live', mode: 'LIVE_STREAMING', bounds: sampleBounds, status: 'WebSocket connected'});
  assert.match(liveHtml, /data-source-kind="live"/);
  assert.match(liveHtml, /data-tone="live"/);

  const lostHtml = renderWithStudio(
      <Header url="ws://127.0.0.1:5800/telemetry" onUrl={noop} onConnect={noop}
              onDemo={noop} onImportClick={noop} onExport={noop} onReset={noop}
              onReview={noop}/>,
      {connection: 'connecting', mode: 'LIVE_STREAMING', bounds: sampleBounds, status: 'Disconnected · retrying'});
  assert.match(lostHtml, /data-source-kind="lost"/);
  assert.match(lostHtml, /Lost connection/);
  assert.match(lostHtml, />Reconnect</);
});

// --- Ticket #3: Protect saved layouts & page-close undo ---------------------

test('workspace import validation rejects malformed JSON before prompting and describes affected workspace', () => {
  const customPage = makePage('Custom Bench', panelNode('plot', 'p-plot', {channels: ['hw/status/battery_v']}));
  const drivePage = makePage('Drive', panelNode('robot', 'p-robot', undefined));
  const workspace: Workspace = {
    version: 1,
    activePage: customPage.id,
    pages: [drivePage, customPage]
  };

  assert.equal(describeWorkspace(workspace), 'current workspace (2 pages: Drive, Custom Bench)');

  const badJson = validateWorkspaceImport('{not valid json');
  assert.equal(badJson.ok, false);

  const emptyPages = validateWorkspaceImport(JSON.stringify({version: 1, activePage: 'a', pages: []}));
  assert.equal(emptyPages.ok, false);

  const valid = validateWorkspaceImport(exportWorkspace(workspace));
  assert.equal(valid.ok, true);
  if (valid.ok) {
    assert.equal(valid.workspace.pages.length, 2);
    assert.equal(valid.workspace.pages[1].title, 'Custom Bench');
  }
});

test('undo page closure restores the closed page at its original position with panel settings intact', () => {
  const p0 = makePage('Overview', panelNode('robot', 'i0', undefined));
  const customConfig = {channels: ['hw/status/battery_v', 'drive/speed'], windowSeconds: 45};
  const p1 = makePage('Battery Plot', splitNode('row', [
    panelNode('plot', 'i1a', customConfig),
    panelNode('events', 'i1b', undefined)
  ], [0.65, 0.35]));
  const p2 = makePage('System', panelNode('system', 'i2', undefined));

  const afterClose: Workspace = {version: 1, activePage: p2.id, pages: [p0, p2]};
  const restored = restoreClosedPage(afterClose, {id: 1, page: p1, index: 1});

  assert.deepEqual(restored.pages.map(p => p.id), [p0.id, p1.id, p2.id]);
  assert.equal(restored.activePage, p1.id);
  assert.deepEqual(restored.pages[1].root, p1.root);
});

// --- Ticket #4: Review server recovery (REQ-OPS-41, REQ-OPS-51) -------------

test('review server URL normalization, storage memory, and remote-loopback guidance work without guessing telemetry host', async () => {
  assert.equal(normalizeReviewServerUrl('http://127.0.0.1:5805/'), DEFAULT_REVIEW_URL);
  assert.equal(normalizeReviewServerUrl('https://review.team.local:5805/review/sessions.json'),
               'https://review.team.local:5805');
  assert.equal(normalizeReviewServerUrl('http://10.0.0.5:5805/review/'), 'http://10.0.0.5:5805');
  assert.throws(() => normalizeReviewServerUrl(''), ReviewError);
  assert.throws(() => normalizeReviewServerUrl('ws://10.0.0.5:5800'), ReviewError);
  assert.throws(() => normalizeReviewServerUrl('not-a-url'), ReviewError);

  assert.equal(isLoopbackUrl('http://127.0.0.1:5805'), true);
  assert.equal(isLoopbackUrl('http://localhost:5805'), true);
  assert.equal(isLoopbackUrl('http://100.105.58.37:5800'), false);

  const backing = new Map<string, string>();
  const fakeStorage = {
    getItem: (k: string) => backing.get(k) ?? null,
    setItem: (k: string, v: string) => { backing.set(k, v); }
  };

  // Default falls back to local loopback, never guessing telemetry host.
  assert.equal(resolveInitialReviewServer({search: '', storage: fakeStorage}), DEFAULT_REVIEW_URL);

  // Remembering a successful remote selection persists and reloads cleanly.
  saveReviewServer('http://10.0.0.5:5805/', fakeStorage);
  assert.equal(backing.get(REVIEW_SERVER_STORAGE_KEY), 'http://10.0.0.5:5805');
  assert.equal(resolveInitialReviewServer({search: '', storage: fakeStorage}), 'http://10.0.0.5:5805');

  // Explicit ?review= query param overrides saved value.
  assert.equal(
      resolveInitialReviewServer({search: '?review=https://logs.example.org:5805/review', storage: fakeStorage}),
      'https://logs.example.org:5805');

  // Remote Studio page + loopback review server explains loopback clearly.
  const remoteMsg = describeReviewError(
      new Error('http://127.0.0.1:5805/review/sessions.json: Failed to fetch'),
      DEFAULT_REVIEW_URL,
      'http://100.105.58.37:5800');
  assert.match(remoteMsg, /points to this computer/i);
  assert.match(remoteMsg, /remote Studio host/i);

  // Local, remote, unavailable, and empty review services via mocked fetch.
  const localSessions = await listSessions(
      DEFAULT_REVIEW_URL,
      async () => new Response(JSON.stringify([{
        id: 'match-1', start_wall_ns: '1000', end_wall_ns: '2000', class: 'match', files: []
      }]), {status: 200}));
  assert.equal(localSessions.length, 1);

  const emptySessions = await listSessions(
      'http://10.0.0.5:5805',
      async () => new Response('[]', {status: 200}));
  assert.deepEqual(emptySessions, []);

  await assert.rejects(
      () => listSessions('http://10.0.0.5:5805', async () => { throw new TypeError('Failed to fetch'); }),
      ReviewError);
});

test('ReviewPicker preserves same-origin mode, labels server, explains local default, and always shows Close', () => {
  const pendingFetch: FetchLike = () => new Promise(() => {});

  const standaloneHtml = renderWithStudio(
      <ReviewPicker onClose={noop} fetchFn={pendingFetch} pageOrigin="http://100.105.58.37:5800"/>);
  assert.match(standaloneHtml, /Review server address/);
  assert.match(standaloneHtml, /127\.0\.0\.1:5805/);
  assert.match(standaloneHtml, /Close recording picker/);
  assert.match(standaloneHtml, />Close</);

  const sameOriginHtml = renderWithStudio(
      <ReviewPicker onClose={noop} fetchFn={pendingFetch} server="http://127.0.0.1:5805"/>);
  assert.doesNotMatch(sameOriginHtml, /Review server address/);
  assert.match(sameOriginHtml, /same-origin/);
  assert.match(sameOriginHtml, /Close recording picker/);
});

// --- Ticket #5: Narrow screens (375x800) preserve split geometry ------------

test('narrow mode shows one selectable panel at a time and widening restores original split ratios intact', () => {
  const root = splitNode('row', [
    panelNode('robot', 'p-robot', undefined),
    splitNode('column', [
      panelNode('plot', 'p-plot-1', {channels: ['a']}),
      panelNode('plot', 'p-plot-2', {channels: ['b']})
    ], [0.7, 0.3])
  ], [0.35, 0.65]);
  const originalJson = JSON.stringify(root);

  const collected = collectPanels(root);
  assert.deepEqual(collected.map(p => p.instanceId), ['p-robot', 'p-plot-1', 'p-plot-2']);
  assert.deepEqual(narrowPanelLabels(collected).map(l => l.label), ['Robot', 'Plot 1', 'Plot 2']);

  const narrowHtml = renderWithStudio(
      <WorkspaceArea root={root} maximized={null} callbacks={workspaceCallbacks}
                     narrow selectedPanelId="p-plot-2"/>);
  assert.match(narrowHtml, /workspace-narrow/);
  assert.match(narrowHtml, /role="tablist"[^>]*aria-label="Panels on this page"/);
  assert.match(narrowHtml, />Robot</);
  assert.match(narrowHtml, />Plot 1</);
  assert.match(narrowHtml, />Plot 2</);
  // Only one panel-shell is rendered at a time on narrow screens.
  assert.equal((narrowHtml.match(/class="panel-shell"/g) ?? []).length, 1);

  // Widening renders all splits again and original split geometry was never mutated.
  const wideHtml = renderWithStudio(
      <WorkspaceArea root={root} maximized={null} callbacks={workspaceCallbacks}
                     narrow={false}/>);
  assert.equal((wideHtml.match(/class="panel-shell"/g) ?? []).length, 3);
  assert.equal(JSON.stringify(root), originalJson);

  // Narrow Header collapses secondary actions into one menu; narrow PageTabs uses single-row select.
  const narrowHeader = renderWithStudio(
      <Header url="ws://127.0.0.1:5800/telemetry" onUrl={noop} onConnect={noop}
              onDemo={noop} onImportClick={noop} onExport={noop} onReset={noop}
              onReview={noop} narrow/>);
  assert.match(narrowHeader, /header-narrow/);
  assert.match(narrowHeader, /aria-label="Studio menu"/);
  assert.match(narrowHeader, /Disconnected/);

  const pages = [
    makePage('Drive', root),
    makePage('Events', panelNode('events', 'pe', undefined))
  ];
  const narrowTabs = renderToStaticMarkup(
      <PageTabs pages={pages} activePageId={pages[0].id} renamingId={null} narrow
                onSelect={noop} onStartRename={noop} onRename={noop}
                onClose={noop} onAdd={noop} onReset={noop}/>);
  assert.match(narrowTabs, /page-tabs-narrow/);
  assert.match(narrowTabs, /<select[^>]*aria-label="Select workspace page"/);
});

// --- Ticket #6: Source chooser on empty dashboard & dropout preservation ----

test('SourceChooser groups all 4 workflows, retains failed URL with Retry, and yields to workspace on dropout', () => {
  const disconnected = deriveSourceState(basePlayback, 'live');
  const failed = deriveSourceState(
      {...basePlayback, connection: 'error', status: 'WebSocket connection failed'}, 'live');
  const lost = deriveSourceState(
      {...basePlayback, connection: 'connecting', bounds: sampleBounds, status: 'Disconnected · retrying'}, 'live');

  assert.equal(shouldShowSourceChooser(disconnected, false), true);
  assert.equal(shouldShowSourceChooser(disconnected, true), false);
  assert.equal(shouldShowSourceChooser(failed, false), true);
  // Temporary dropout keeps existing workspace visible with stale indication.
  assert.equal(shouldShowSourceChooser(lost, false), false);

  const chooserHtml = renderToStaticMarkup(
      <SourceChooser source={failed} url="ws://10.12.34.2:5800/telemetry" review={false}
                     workspaceSummary="current workspace (2 pages: Drive, Field)"
                     onUrl={noop} onConnect={noop} onDemo={noop} onReview={noop}
                     onImportLogClick={noop} onViewWorkspace={noop}/>);
  assert.match(chooserHtml, /ws:\/\/10\.12\.34\.2:5800\/telemetry/);
  assert.match(chooserHtml, /Retry connection/);
  assert.match(chooserHtml, /WebSocket connection failed/);
  assert.match(chooserHtml, /Demo data/);
  assert.match(chooserHtml, /Open recording/);
  assert.match(chooserHtml, /Import \.tlog file/);
  assert.match(chooserHtml, /studio_review/);
  assert.match(chooserHtml, /Open saved workspace/);
});

// --- Ticket #10: Panel & page controls, icons, accessible names, 44px -------

test('PanelChrome uses SVG split icons with panel-specific accessible names and separates destructive Close', () => {
  const html = renderToStaticMarkup(
      <PanelChrome panelId="robot" title="Robot" category="Robot"
                   onSwitch={noop} onSplit={noop} onMaximize={noop} onClose={noop}
                   maximized={false}>
        <div>body</div>
      </PanelChrome>);

  assert.doesNotMatch(html, /[⫘⫛]/);
  assert.match(html, /aria-label="Switch Robot panel"/);
  assert.match(html, /aria-label="Split Robot right"/);
  assert.match(html, /aria-label="Split Robot down"/);
  assert.match(html, /aria-label="Maximize Robot"/);
  assert.match(html, /aria-label="Close Robot"/);
  assert.match(html, /class="panel-actions-sep"/);
  assert.match(html, /<svg[^>]*class="panel-icon"/);

  const maxHtml = renderToStaticMarkup(
      <PanelChrome panelId="robot" title="Robot" category="Robot"
                   onSwitch={noop} onSplit={noop} onMaximize={noop} onClose={noop}
                   maximized>
        <div>body</div>
      </PanelChrome>);
  assert.match(maxHtml, /aria-label="Restore Robot"/);
});

test('PageTabs separates destructive Close out of tab navigation and style.css enforces 44px targets & focus rings', () => {
  const pages = [
    makePage('Drive', panelNode('robot', 'p1', undefined)),
    makePage('Very Long Custom Telemetry Page Name', panelNode('events', 'p2', undefined))
  ];
  const html = renderToStaticMarkup(
      <PageTabs pages={pages} activePageId={pages[0].id} renamingId={null}
                onSelect={noop} onStartRename={noop} onRename={noop}
                onClose={noop} onAdd={noop} onReset={noop}/>);
  // No repeated close buttons alongside every tab.
  assert.doesNotMatch(html, /class="page-close"/);
  assert.match(html, /aria-label="Page actions for Drive"/);

  const css = readFileSync(new URL('../src/style.css', import.meta.url), 'utf8');
  assert.match(css, /header button[\s\S]*min-height:\s*44px/);
  assert.match(css, /\.panel-actions button[\s\S]*min-width:\s*44px[\s\S]*min-height:\s*44px/);
  assert.match(css, /\.page-tab > \.page-tab-btn[\s\S]*min-height:\s*44px/);
  assert.match(css, /:focus-visible[\s\S]*outline:\s*2px solid var\(--accent\)/);
  assert.match(css, /overflow-x:\s*hidden/);
});
