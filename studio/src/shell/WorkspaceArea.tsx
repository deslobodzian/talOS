// Renders a workspace page's layout tree: splits become flex rows/columns with
// resizable handles, panels become their chrome plus their component. On narrow
// screens (`narrow = true`), renders one selectable panel at a time without
// modifying the saved split tree so widening or rotating restores original
// splits intact (Ticket #5). Panels are each wrapped in their own error
// boundary, so one crashing panel cannot take down the rest of the page.

import {Fragment, memo, useCallback, useMemo, useRef} from 'react';

import {useSourceKind} from '../data/hooks';
import {findPanel, MIN_PANEL_SIZE} from '../layout/tree';
import type {LayoutNode, PanelNode, SplitDirection, SplitNode} from '../layout/types';
import {panelById} from '../panels/registry';
import {UnknownPanel} from '../panels/unknown';
import {PanelChrome} from '../ui/PanelChrome';
import {PanelErrorBoundary} from '../ui/PanelErrorBoundary';
import {EmptyState} from '../ui/primitives';

export type WorkspaceCallbacks = {
  onSplit: (instanceId: string, direction: SplitDirection) => void;
  onClose: (instanceId: string) => void;
  onSwitch: (instanceId: string, panelId: string) => void;
  onConfig: (instanceId: string, config: unknown) => void;
  onResize: (splitPath: number[], sizes: number[]) => void;
  onMaximize: (instanceId: string|null) => void;
  onFocusPanel: (instanceId: string) => void;
};

// Returns every leaf panel in reading order without mutating the layout tree.
export function collectPanels(node: LayoutNode): PanelNode[] {
  if (node.type === 'panel') return [node];
  const out: PanelNode[] = [];
  for (const child of node.children) out.push(...collectPanels(child));
  return out;
}

// Builds readable labels for narrow-screen panel selection, numbering duplicate
// panel types (e.g. "Plot 1", "Plot 2") so every pane is distinguishable.
export function narrowPanelLabels(panels: readonly PanelNode[]): {
  node: PanelNode;
  label: string;
}[] {
  const totals = new Map<string, number>();
  for (const panel of panels) {
    const title = panelById(panel.panelId)?.title ?? 'Unknown panel';
    totals.set(title, (totals.get(title) ?? 0) + 1);
  }
  const seen = new Map<string, number>();
  return panels.map(node => {
    const title = panelById(node.panelId)?.title ?? 'Unknown panel';
    if ((totals.get(title) ?? 0) <= 1) return {node, label: title};
    const next = (seen.get(title) ?? 0) + 1;
    seen.set(title, next);
    return {node, label: `${title} ${next}`};
  });
}

function SplitHandle({path, index, direction, sizes, onResize}: {
  path: number[];
  index: number;
  direction: SplitDirection;
  sizes: number[];
  onResize: (path: number[], sizes: number[]) => void;
}) {
  const drag =
      useRef<{startPos: number; startSizes: number[]; size: number}|null>(null);

  const begin = (e: React.PointerEvent) => {
    const el = e.currentTarget as HTMLElement;
    const splitEl = el.parentElement;
    if (!splitEl) return;
    const rect = splitEl.getBoundingClientRect();
    const size = direction === 'row' ? rect.width : rect.height;
    if (!Number.isFinite(size) || size <= 0) return;
    drag.current = {
      startPos: direction === 'row' ? e.clientX : e.clientY,
      startSizes: sizes.slice(),
      size
    };
    el.setPointerCapture(e.pointerId);
  };

  const move = (e: React.PointerEvent) => {
    const d = drag.current;
    if (!d || !Number.isFinite(d.size) || d.size <= 0) return;
    const a = d.startSizes[index], b = d.startSizes[index + 1];
    if (!Number.isFinite(a) || !Number.isFinite(b)) return;
    const pair = a + b;
    if (pair <= 0) return;
    const pos = direction === 'row' ? e.clientX : e.clientY;
    if (!Number.isFinite(pos)) return;
    const delta = (pos - d.startPos) / d.size;
    const minShare = Math.min(MIN_PANEL_SIZE, pair / 2);
    const nextA = Math.min(pair - minShare, Math.max(minShare, a + delta));
    const next = d.startSizes.slice();
    next[index] = nextA;
    next[index + 1] = pair - nextA;
    onResize(path, next);
  };

  const end = (e?: React.PointerEvent) => {
    drag.current = null;
    const el = e?.currentTarget as HTMLElement|undefined;
    if (el && typeof e?.pointerId === 'number' &&
        el.hasPointerCapture?.(e.pointerId)) {
      el.releasePointerCapture?.(e.pointerId);
    }
  };

  const key = (e: React.KeyboardEvent) => {
    let delta = 0;
    if (e.key === 'ArrowRight' || e.key === 'ArrowDown') delta = 0.05;
    else if (e.key === 'ArrowLeft' || e.key === 'ArrowUp') delta = -0.05;
    if (!delta) return;
    e.preventDefault();
    e.stopPropagation();
    const a = sizes[index], b = sizes[index + 1];
    if (!Number.isFinite(a) || !Number.isFinite(b)) return;
    const pair = a + b;
    if (pair <= 0) return;
    const minShare = Math.min(MIN_PANEL_SIZE, pair / 2);
    const next = sizes.slice();
    next[index] = Math.min(pair - minShare, Math.max(minShare, a + delta));
    next[index + 1] = pair - next[index];
    onResize(path, next);
  };

  // Double-click shares the pair's space evenly.
  const equalize = () => {
    const pair = sizes[index] + sizes[index + 1];
    if (!Number.isFinite(pair) || pair <= 0) return;
    const next = sizes.slice();
    next[index] = pair / 2;
    next[index + 1] = pair / 2;
    onResize(path, next);
  };

  return <div className="split-handle" role="separator" tabIndex={0}
              title="Drag to resize. Double-click to even out." onDoubleClick={equalize}
              aria-orientation={direction === 'row' ? 'vertical' : 'horizontal'}
              onPointerDown={begin} onPointerMove={move} onPointerUp={end}
              onPointerCancel={end} onLostPointerCapture={end} onKeyDown={key}/>;
}

function NotForRecorded({reason, children}: {
  reason?: string;
  children: React.ReactNode;
}) {
  return useSourceKind() === 'recorded' ?
      <EmptyState>{reason ?? 'Live-only panel; not available for recorded sessions.'}</EmptyState> :
      <>{children}</>;
}

const PanelBody = memo(function PanelBody({node, callbacks}: {
  node: PanelNode;
  callbacks: WorkspaceCallbacks;
}) {
  const def = panelById(node.panelId);
  const Component = def?.component;
  const config = useMemo(
      () => def ? def.parseConfig(node.config) : undefined,
      [def, node.config]);
  const setConfig = useCallback(
      (c: unknown) => callbacks.onConfig(node.instanceId, c),
      [callbacks, node.instanceId]);

  const panel = Component ?
      <Component key={`${node.instanceId}:${node.panelId}`}
                 config={config} instanceId={node.instanceId}
                 setConfig={setConfig}/> :
      <UnknownPanel panelId={node.panelId} config={node.config}/>;
  return def?.recorded ? panel :
      <NotForRecorded key={`${node.instanceId}:${node.panelId}`}
                      reason={def?.liveOnlyReason}>{panel}</NotForRecorded>;
});

function renderPanel(node: PanelNode, callbacks: WorkspaceCallbacks,
                     maximized: string|null, narrow = false) {
  const def = panelById(node.panelId);

  return <PanelChrome key={node.instanceId}
      panelId={node.panelId}
      title={def?.title ?? 'Unknown panel'}
      category={def?.category ?? 'Tools'}
      onSwitch={panelId => callbacks.onSwitch(node.instanceId, panelId)}
      onSplit={direction => callbacks.onSplit(node.instanceId, direction)}
      onMaximize={() => callbacks.onMaximize(
          maximized === node.instanceId ? null : node.instanceId)}
      onClose={() => callbacks.onClose(node.instanceId)}
      onInteract={() => callbacks.onFocusPanel(node.instanceId)}
      maximized={maximized === node.instanceId}
      narrow={narrow}>
    <PanelErrorBoundary key={`${node.instanceId}:${node.panelId}`}>
      <PanelBody key={`${node.instanceId}:${node.panelId}`} node={node} callbacks={callbacks}/>
    </PanelErrorBoundary>
  </PanelChrome>;
}

function renderNode(node: LayoutNode, path: number[],
                    callbacks: WorkspaceCallbacks, maximized: string|null) {
  if (node.type === 'panel') return renderPanel(node, callbacks, maximized);
  return <SplitView node={node} path={path} callbacks={callbacks}
                    maximized={maximized}/>;
}

function SplitView({node, path, callbacks, maximized}: {
  node: SplitNode;
  path: number[];
  callbacks: WorkspaceCallbacks;
  maximized: string|null;
}) {
  return <div className={'split ' + node.direction}>
    {node.children.map((child, i) => {
      const childKey = child.type === 'panel' ? child.instanceId : `split-${i}`;
      return <Fragment key={childKey}>
      {i > 0 && <SplitHandle path={path} index={i - 1}
                             direction={node.direction} sizes={node.sizes}
                             onResize={callbacks.onResize}/>}
      <div className="split-child"
           style={{flexGrow: node.sizes[i] ?? 1, flexBasis: 0, minWidth: 0, minHeight: 0}}>
        {renderNode(child, [...path, i], callbacks, maximized)}
      </div>
    </Fragment>;
    })}
  </div>;
}

export function WorkspaceArea({
  root,
  maximized,
  callbacks,
  narrow = false,
  selectedPanelId = null,
  onSelectPanel
}: {
  root: LayoutNode;
  maximized: string|null;
  callbacks: WorkspaceCallbacks;
  narrow?: boolean;
  selectedPanelId?: string|null;
  onSelectPanel?: (instanceId: string) => void;
}) {
  if (narrow) {
    const panels = collectPanels(root);
    const items = narrowPanelLabels(panels);
    const active = items.find(i => i.node.instanceId === selectedPanelId) ??
        items.find(i => i.node.instanceId === maximized) ??
        items[0];
    if (!active) return <div className="workspace workspace-narrow"/>;
    return <div className="workspace workspace-narrow">
      {items.length > 1 && <div className="narrow-panel-bar" role="tablist"
                                aria-label="Panels on this page">
        {items.map(({node, label}) => {
          const selected = node.instanceId === active.node.instanceId;
          return <button key={node.instanceId} type="button" role="tab"
                         aria-selected={selected}
                         className={'narrow-panel-tab' + (selected ? ' active' : '')}
                         onClick={() => {
                           onSelectPanel?.(node.instanceId);
                           callbacks.onFocusPanel(node.instanceId);
                         }}>
            {label}
          </button>;
        })}
      </div>}
      <div className="workspace-single-panel">
        {renderPanel(active.node, callbacks, null, true)}
      </div>
    </div>;
  }
  if (maximized) {
    const node = findPanel(root, maximized);
    if (node)
      return <div className="workspace maximized">
        {renderPanel(node, callbacks, maximized)}
      </div>;
  }
  return <div className="workspace">{renderNode(root, [], callbacks, maximized)}</div>;
}

// Memoized workspace wrapper used by Shell so 30 Hz playback updates never
// trigger redundant layout or R3F <Canvas> reconciliation while the layout
// tree and memoized callbacks are unchanged.
export const MemoWorkspaceArea = memo(WorkspaceArea);
