// Real-DOM tests for PanelErrorBoundary catch, alert rendering, sibling
// isolation, and Reset panel remount recovery (REQ-OPS-23).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import './dom_shim_preload';

import React, {act} from 'react';
import {createRoot} from 'react-dom/client';

import {PanelErrorBoundary} from '../src/ui/PanelErrorBoundary';
import {installDomShim} from './dom_shim';

test('PanelErrorBoundary catches child render error, renders alert, isolates sibling, and remounts on Reset panel', () => {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);

  let shouldThrow = true;
  let mountCount = 0;

  function FaultyPanel() {
    mountCount += 1;
    if (shouldThrow) {
      throw new Error('panel boom');
    }
    return <div data-testid="healthy-child">recovered panel</div>;
  }

  function SiblingPanel() {
    return <div data-testid="sibling-panel">sibling alive</div>;
  }

  const originalError = console.error;
  console.error = () => {};
  try {
    act(() => {
      root.render(
        <div>
          <PanelErrorBoundary>
            <FaultyPanel/>
          </PanelErrorBoundary>
          <PanelErrorBoundary>
            <SiblingPanel/>
          </PanelErrorBoundary>
        </div>
      );
    });

    const alert = container.querySelector('[role="alert"]');
    assert.ok(alert, 'expected role="alert" error boundary fallback');
    assert.match(alert.textContent, /This panel crashed/);
    assert.match(alert.textContent, /panel boom/);

    const sibling = container.querySelector('[data-testid="sibling-panel"]');
    assert.ok(sibling, 'expected sibling panel to remain mounted');
    assert.equal(sibling.textContent, 'sibling alive');

    const resetButton = alert.querySelector('button');
    assert.ok(resetButton, 'expected Reset panel button');
    assert.equal(resetButton.textContent, 'Reset panel');

    shouldThrow = false;
    const mountsBeforeReset = mountCount;
    act(() => {
      resetButton.click();
    });

    assert.equal(container.querySelector('[role="alert"]'), null);
    const recovered = container.querySelector('[data-testid="healthy-child"]');
    assert.ok(recovered, 'expected child to remount cleanly after reset');
    assert.equal(recovered.textContent, 'recovered panel');
    assert.ok(mountCount > mountsBeforeReset);
  } finally {
    console.error = originalError;
    act(() => {
      root.unmount();
    });
    dom.cleanup();
  }
});
