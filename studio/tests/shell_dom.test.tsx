// Real-DOM tests for Shell lifecycle: disconnected/live/replay transitions,
// Cmd/Ctrl+K command palette, '?' shortcuts modal, and PanelErrorBoundary
// isolation inside WorkspaceArea (REQ-OPS-23, REQ-SAFE-35).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {LiveSource} from '../src/data/source';
import type {PlaybackState, StudioActions} from '../src/data/types';
import {makePage, panelNode, splitNode} from '../src/layout/tree';
import {WORKSPACE_KEY} from '../src/layout/workspace';
import {panelById} from '../src/panels/registry';
import {Shell} from '../src/shell/Shell';
import {installDomShim, ShimKeyboardEvent} from './dom_shim';

function makeControlledStudio(initial: Partial<PlaybackState> = {}) {
  const listeners = new Set<() => void>();
  let snapshot: {playback: PlaybackState} = {
    playback: {
      mode: 'LIVE_STREAMING',
      cursor_ns: null,
      bounds: null,
      stats: {skipped: 0, late: 0, invalid: 0},
      status: 'Disconnected',
      connection: 'idle',
      ...initial,
    },
  };
  const modeCalls: string[] = [];
  let demoCalls = 0;

  const notify = () => {
    for (const listener of listeners) listener();
  };

  const base = createStaticStudio(snapshot);
  const liveSource = new LiveSource(base.store, () => snapshot.playback);
  const actions: StudioActions = {
    ...base.actions,
    demo: () => {
      demoCalls += 1;
      snapshot = {
        ...snapshot,
        playback: {
          ...snapshot.playback,
          connection: 'demo',
          mode: 'LIVE_STREAMING',
          bounds: {start: '1000000000', end: '2000000000'},
          cursor_ns: '2000000000',
          status: 'Deterministic demo · 50 Hz',
        },
      };
      notify();
    },
    setMode: (mode) => {
      modeCalls.push(mode);
      snapshot = {
        ...snapshot,
        playback: {
          ...snapshot.playback,
          mode,
          status: mode === 'PAUSED' ? 'Paused' : 'Replaying',
        },
      };
      notify();
    },
  };

  const studio = {
    store: base.store,
    get playback() {
      return snapshot.playback;
    },
    get system() {
      return base.system;
    },
    get manifest() {
      return base.manifest;
    },
    get manifestError() {
      return base.manifestError;
    },
    get simScene() {
      return base.simScene;
    },
    get pieces() {
      return base.pieces;
    },
    get bridgeUrl() {
      return base.bridgeUrl;
    },
    bridgeHttpBaseUrl: () => base.bridgeHttpBaseUrl(),
    get source() {
      return liveSource;
    },
    get recorded() {
      return base.recorded;
    },
    openRecorded: base.openRecorded,
    closeRecorded: base.closeRecorded,
    subscribe: (listener: () => void) => {
      listeners.add(listener);
      return () => listeners.delete(listener);
    },
    actions,
  };

  return {
    studio,
    getDemoCalls: () => demoCalls,
    getModeCalls: () => modeCalls,
    setPlayback: (next: Partial<PlaybackState>) => {
      snapshot = {...snapshot, playback: {...snapshot.playback, ...next}};
      notify();
    },
  };
}

function seedTwoPanelWorkspace() {
  const page = makePage(
    'Bench',
    splitNode('row', [
      panelNode('robot', 'p-robot', undefined),
      panelNode('health', 'p-health', undefined),
    ], [0.5, 0.5]),
  );
  localStorage.setItem(
    WORKSPACE_KEY,
    JSON.stringify({version: 1, activePage: page.id, pages: [page]}),
  );
}

test('Shell transitions across disconnected, demo/live, and replay modes in DOM', () => {
  const dom = installDomShim();
  seedTwoPanelWorkspace();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  const ctrl = makeControlledStudio();

  try {
    act(() => {
      root.render(
        <StudioProvider studio={ctrl.studio}>
          <Shell/>
        </StudioProvider>
      );
    });

    // Initially disconnected with no bounds -> SourceChooser is shown.
    assert.ok(container.querySelector('[data-testid="source-chooser"]'));
    assert.equal(container.querySelectorAll('.panel-shell').length, 0);

    // Clicking "Demo data" enters live/demo workspace.
    const demoButton = container.querySelectorAll('button')
      .find(b => b.textContent === 'Demo data');
    assert.ok(demoButton, 'expected Demo data button');
    act(() => {
      demoButton.click();
    });

    assert.equal(ctrl.getDemoCalls(), 1);
    assert.equal(container.querySelector('[data-testid="source-chooser"]'), null);
    assert.equal(container.querySelectorAll('.panel-shell').length, 2);

    // Transition to replay paused, then resume replay, then active live streaming.
    act(() => {
      ctrl.setPlayback({
        connection: 'live',
        mode: 'PAUSED',
        cursor_ns: '1500000000',
        bounds: {start: '1000000000', end: '2000000000'},
        status: 'Paused at 1.50 s',
      });
    });
    assert.equal(container.querySelectorAll('.panel-shell').length, 2);
    const liveBtn = () => container.querySelector('button.live');
    assert.ok(liveBtn(), 'expected LIVE button in live connection');
    assert.equal(liveBtn()!.className, 'live');
    assert.equal(liveBtn()!.getAttribute('aria-pressed'), 'false');
    assert.equal(liveBtn()!.querySelector('.live-dot')?.textContent, '●');

    act(() => {
      ctrl.setPlayback({mode: 'REPLAY_PLAYING', status: 'Replaying'});
    });
    assert.match(container.textContent, /Replaying/);
    assert.equal(liveBtn()!.className, 'live');
    assert.equal(liveBtn()!.getAttribute('aria-pressed'), 'false');

    act(() => {
      ctrl.setPlayback({mode: 'LIVE_STREAMING', status: 'WebSocket connected'});
    });
    assert.equal(liveBtn()!.className, 'live selected');
    assert.equal(liveBtn()!.getAttribute('aria-pressed'), 'true');
    assert.equal(liveBtn()!.querySelector('.live-dot')?.getAttribute('aria-hidden'), 'true');
  } finally {
    act(() => {
      root.unmount();
    });
    dom.cleanup();
  }
});

test('Shell opens Cmd/Ctrl+K command palette and ? shortcuts modal and closes them on Escape', () => {
  const dom = installDomShim();
  seedTwoPanelWorkspace();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  const ctrl = makeControlledStudio({
    connection: 'live',
    mode: 'LIVE_STREAMING',
    bounds: {start: '1000000000', end: '2000000000'},
    cursor_ns: '2000000000',
    status: 'WebSocket connected',
  });

  try {
    act(() => {
      root.render(
        <StudioProvider studio={ctrl.studio}>
          <Shell/>
        </StudioProvider>
      );
    });

    // Ctrl+K opens Command palette.
    act(() => {
      dom.window.dispatchEvent(new ShimKeyboardEvent('keydown', {
        key: 'k',
        ctrlKey: true,
      }));
    });
    const palette = container.querySelector('[role="dialog"][aria-label="Command palette"]');
    assert.ok(palette, 'expected Command palette dialog after Ctrl+K');
    assert.ok(palette.querySelectorAll('[role="option"]').length > 0);

    // Escape closes Command palette.
    act(() => {
      dom.document.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'Escape'}));
    });
    assert.equal(container.querySelector('[aria-label="Command palette"]'), null);

    // Cmd+K (metaKey) also opens Command palette and toggles closed.
    act(() => {
      dom.window.dispatchEvent(new ShimKeyboardEvent('keydown', {
        key: 'k',
        metaKey: true,
      }));
    });
    assert.ok(container.querySelector('[aria-label="Command palette"]'));
    act(() => {
      dom.window.dispatchEvent(new ShimKeyboardEvent('keydown', {
        key: 'k',
        metaKey: true,
      }));
    });
    assert.equal(container.querySelector('[aria-label="Command palette"]'), null);

    // '?' opens Keyboard shortcuts overlay; Escape closes it.
    act(() => {
      dom.window.dispatchEvent(new ShimKeyboardEvent('keydown', {key: '?'}));
    });
    const shortcuts = container.querySelector('[role="dialog"][aria-label="Keyboard shortcuts"]');
    assert.ok(shortcuts, 'expected Keyboard shortcuts dialog after ?');
    assert.match(shortcuts.textContent, /Command palette/);

    act(() => {
      dom.document.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'Escape'}));
    });
    assert.equal(container.querySelector('[aria-label="Keyboard shortcuts"]'), null);
  } finally {
    act(() => {
      root.unmount();
    });
    dom.cleanup();
  }
});

test('Shell isolates a crashing panel inside its PanelErrorBoundary while keeping sibling panels and shell alive', () => {
  const dom = installDomShim();
  seedTwoPanelWorkspace();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  const healthDef = panelById('health');
  assert.ok(healthDef);
  const originalHealthComponent = healthDef.component;
  let shouldThrow = true;
  healthDef.component = function ThrowingHealthPanel(props) {
    if (shouldThrow) {
      throw new Error('simulated health panel crash');
    }
    return React.createElement(originalHealthComponent, props);
  };

  const ctrl = makeControlledStudio({
    connection: 'live',
    mode: 'LIVE_STREAMING',
    bounds: {start: '1000000000', end: '2000000000'},
    cursor_ns: '2000000000',
    status: 'WebSocket connected',
  });

  const originalError = console.error;
  console.error = () => {};
  try {
    act(() => {
      root.render(
        <StudioProvider studio={ctrl.studio}>
          <Shell/>
        </StudioProvider>
      );
    });

    const alerts = container.querySelectorAll('[role="alert"]');
    assert.equal(alerts.length, 1);
    assert.match(alerts[0].textContent, /simulated health panel crash/);

    // Shell header and sibling Robot panel are still mounted.
    assert.ok(container.querySelector('header'));
    assert.equal(container.querySelectorAll('.panel-shell').length, 2);

    const resetBtn = alerts[0].querySelector('button');
    assert.ok(resetBtn);
    assert.equal(resetBtn.textContent, 'Reset panel');

    shouldThrow = false;
    act(() => {
      resetBtn.click();
    });
    assert.equal(container.querySelectorAll('[role="alert"]').length, 0);
  } finally {
    console.error = originalError;
    healthDef.component = originalHealthComponent;
    act(() => {
      root.unmount();
    });
    dom.cleanup();
  }
});
