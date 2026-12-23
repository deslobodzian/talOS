// Undo/redo for the workspace layout. Pure, like tree.ts: the shell owns one
// LayoutHistory and every structural edit (split, close, switch, resize, page
// changes, reset, import) goes through `commit`, while panel settings and page
// selection go through `amend` and are never undo steps of their own.
//
// Undo restores structure, not settings: a panel that is still open keeps the
// settings it has now, so undoing a close never discards the channels plotted
// or the filter typed since. A panel the undo brings back returns with the
// settings it was closed with.

import {forEachPanel} from './tree';
import type {LayoutNode, PanelNode, Workspace} from './types';

export const MAX_UNDO_STEPS = 50;

type Entry = {
  workspace: Workspace;  // the layout on the other side of this edit
  label: string;         // names the edit, e.g. "Close Plot"
  key?: string;          // consecutive edits with one key are one step
};

export type LayoutHistory = {
  present: Workspace;
  past: readonly Entry[];
  future: readonly Entry[];
};

export function createHistory(present: Workspace): LayoutHistory {
  return {present, past: [], future: []};
}

// Record a structural edit. `key` folds a run of edits (one divider drag)
// into the step that began it.
export function commit(history: LayoutHistory, next: Workspace, label: string,
                       key?: string): LayoutHistory {
  if (next === history.present) return history;
  const last = history.past.at(-1);
  if (key !== undefined && last?.key === key && history.future.length === 0)
    return {...history, present: next};
  return {
    present: next,
    past: [...history.past, {workspace: history.present, label, key}]
              .slice(-MAX_UNDO_STEPS),
    future: []
  };
}

// Change the present without adding an undo step.
export function amend(history: LayoutHistory, next: Workspace): LayoutHistory {
  return next === history.present ? history : {...history, present: next};
}

function withConfigs(node: LayoutNode,
                     open: ReadonlyMap<string, PanelNode>): LayoutNode {
  if (node.type === 'split')
    return {...node, children: node.children.map(c => withConfigs(c, open))};
  const current = open.get(node.instanceId);
  return current?.panelId === node.panelId ?
      {...node, config: current.config} : node;
}

function restore(target: Workspace, current: Workspace): Workspace {
  const open = new Map<string, PanelNode>();
  for (const page of current.pages)
    forEachPanel(page.root, panel => open.set(panel.instanceId, panel));
  return {
    ...target,
    pages: target.pages.map(p => ({...p, root: withConfigs(p.root, open)}))
  };
}

export function undo(history: LayoutHistory): LayoutHistory {
  const entry = history.past.at(-1);
  if (!entry) return history;
  return {
    present: restore(entry.workspace, history.present),
    past: history.past.slice(0, -1),
    future: [...history.future, {workspace: history.present, label: entry.label}]
  };
}

export function redo(history: LayoutHistory): LayoutHistory {
  const entry = history.future.at(-1);
  if (!entry) return history;
  return {
    present: restore(entry.workspace, history.present),
    past: [...history.past, {workspace: history.present, label: entry.label}],
    future: history.future.slice(0, -1)
  };
}
