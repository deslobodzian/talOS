// The Studio shell: workspace state, page management, layout protection
// (confirmations + page-close undo, Ticket #3), unambiguous source/connection
// presentation & keyboard gating (Ticket #1), disconnected source chooser
// (Ticket #6), narrow-screen single-panel orchestration (Ticket #5), and the
// header / status strip / page tabs / workspace / timeline composition.

import {useCallback, useEffect, useMemo, useRef, useState} from 'react';

import {
  useActions,
  useEvents,
  usePlayback,
  useRecorded,
  useSourceState,
  type SourceState
} from '../data/hooks';
import {detectReviewServer} from '../data/review';
import {useStudio} from '../data/studio';
import {PanelNavigationProvider, type PlotChannelStatus} from '../layout/navigation';
import {buildPresetPage, buildPresetRoot, defaultWorkspace, PRESETS, presetByName} from '../layout/presets';
import {
  addChannelToPlot,
  close,
  findPanel,
  firstPanel,
  makePage,
  newInstanceId,
  panelNode,
  plotChannelsInTree,
  replacePanel,
  resize,
  setConfig,
  split,
} from '../layout/tree';
import type {LayoutNode, Page, Workspace} from '../layout/types';
import {exportWorkspace, importWorkspace, loadWorkspace, saveWorkspace} from '../layout/workspace';
import {PANELS} from '../panels/registry';
import {channelDisplayName} from '../ui/channel';
import {
  eventCommands,
  pageCommands,
  panelCommands,
  presetCommands,
  transportCommands,
  workspaceCommands,
  type Command,
} from './commands';
import {CommandPalette} from './CommandPalette';
import {Header} from './Header';
import {PageTabs} from './PageTabs';
import {RecordedTransport} from './RecordedTransport';
import {ReviewPicker} from './ReviewPicker';
import {ShortcutsOverlay, useEscape} from './Shortcuts';
import {StatusStrip} from './StatusStrip';
import {dispatchTransportShortcut, Timeline} from './Timeline';
import {MemoWorkspaceArea, type WorkspaceCallbacks} from './WorkspaceArea';

export const NARROW_MEDIA_QUERY = '(max-width: 768px)';

function defaultUrl(): string {
  if (typeof location === 'undefined') return '';
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${
      location.hostname || 'localhost'}:${
      location.port && location.port !== '5173' ? location.port :
                                                  '5800'}/telemetry`;
}

function nextPageNumber(pages: Page[]): number {
  let highest = 0;
  for (const page of pages) {
    const match = /^Page (\d+)$/.exec(page.title);
    if (match) highest = Math.max(highest, Number(match[1]));
  }
  return highest + 1;
}

// Apply a pure tree op to the active page's root.
function withActiveRoot(workspace: Workspace,
                        fn: (root: LayoutNode) => LayoutNode): Workspace {
  const page = workspace.pages.find(p => p.id === workspace.activePage);
  if (!page) return workspace;
  return {
    ...workspace,
    pages: workspace.pages.map(
        p => p.id === page.id ? {...p, root: fn(p.root)} : p)
  };
}

// Human-readable name/summary for confirmation prompts (Ticket #3).
export function describeWorkspace(workspace: Workspace): string {
  const count = workspace.pages.length;
  const titles = workspace.pages.map(p => p.title);
  const preview = titles.length <= 4 ?
      titles.join(', ') :
      `${titles.slice(0, 3).join(', ')} +${titles.length - 3} more`;
  const noun = count === 1 ? 'page' : 'pages';
  return `current workspace (${count} ${noun}: ${preview})`;
}

export type ClosedPageSnapshot = {
  id: number;
  page: Page;
  index: number;
};

// Restores a closed page at its original position with its full panel tree
// and panel settings intact (Ticket #3).
export function restoreClosedPage(workspace: Workspace,
                                  closed: ClosedPageSnapshot): Workspace {
  if (workspace.pages.some(p => p.id === closed.page.id)) {
    return {...workspace, activePage: closed.page.id};
  }
  const index = Math.max(0, Math.min(closed.index, workspace.pages.length));
  const pages = [
    ...workspace.pages.slice(0, index),
    closed.page,
    ...workspace.pages.slice(index)
  ];
  return {...workspace, pages, activePage: closed.page.id};
}

// Validates workspace JSON before showing a replacement prompt (Ticket #3).
export function validateWorkspaceImport(text: string):
    {ok: true; workspace: Workspace}|{ok: false; error: string} {
  try {
    return {ok: true, workspace: importWorkspace(text)};
  } catch (err) {
    return {
      ok: false,
      error: err instanceof Error ? err.message : 'Could not import workspace'
    };
  }
}

// Disconnected startup with no received data shows the source chooser unless
// the user explicitly asks to inspect saved layouts. A temporary dropout
// (source.isLost / source.hasData) keeps the workspace visible (Ticket #6).
export function shouldShowSourceChooser(
    source: SourceState, showWorkspaceWhileDisconnected: boolean): boolean {
  return source.isDisconnected && !source.hasData && !showWorkspaceWhileDisconnected;
}

type PendingWorkspaceChange =
    {kind: 'reset'} |
    {kind: 'import'; workspace: Workspace; fileName: string};

function ConfirmWorkspaceDialog({pending, currentWorkspace, onCancel, onConfirm}: {
  pending: PendingWorkspaceChange;
  currentWorkspace: Workspace;
  onCancel: () => void;
  onConfirm: () => void;
}) {
  const cancelRef = useRef<HTMLButtonElement>(null);
  useEscape(onCancel);

  useEffect(() => {
    const previousFocus =
        typeof document !== 'undefined' && document.activeElement instanceof HTMLElement ?
            document.activeElement : null;
    cancelRef.current?.focus();
    return () => {
      previousFocus?.focus?.();
    };
  }, []);

  const currentSummary = describeWorkspace(currentWorkspace);
  const title = pending.kind === 'reset' ?
      'Reset workspace to defaults?' :
      'Replace workspace with imported layout?';
  const body = pending.kind === 'reset' ?
      `This will replace your ${currentSummary} with the default Studio pages and panel layout.` :
      `Importing ${pending.fileName || 'this file'} (${pending.workspace.pages.length} ${
          pending.workspace.pages.length === 1 ? 'page' : 'pages'
      }) will replace your ${currentSummary}.`;
  const confirmLabel = pending.kind === 'reset' ? 'Reset workspace' : 'Replace workspace';

  return <div className="palette-backdrop"
              onMouseDown={e => { if (e.target === e.currentTarget) onCancel(); }}>
    <div className="confirm-dialog" role="dialog" aria-modal="true"
         aria-labelledby="confirm-workspace-title"
         aria-describedby="confirm-workspace-desc">
      <h3 id="confirm-workspace-title">{title}</h3>
      <p id="confirm-workspace-desc">{body}</p>
      <div className="confirm-actions">
        <button ref={cancelRef} type="button" onClick={onCancel}>Cancel</button>
        <button type="button"
                className={pending.kind === 'reset' ? 'danger-btn' : 'primary'}
                onClick={onConfirm}>
          {confirmLabel}
        </button>
      </div>
    </div>
  </div>;
}

export function SourceChooser({
  source,
  url,
  review,
  workspaceSummary,
  onUrl,
  onConnect,
  onDemo,
  onReview,
  onImportLogClick,
  onViewWorkspace
}: {
  source: SourceState;
  url: string;
  review: boolean;
  workspaceSummary: string;
  onUrl: (url: string) => void;
  onConnect: () => void;
  onDemo: () => void;
  onReview: () => void;
  onImportLogClick: () => void;
  onViewWorkspace: () => void;
}) {
  const isError = source.kind === 'error';
  const isConnecting = source.kind === 'connecting';

  return <section className="source-chooser" aria-labelledby="source-chooser-title"
                  data-testid="source-chooser">
    <div className="source-chooser-head">
      <h1 id="source-chooser-title">Choose a telemetry source</h1>
      <p>Connect to a live robot or simulator, run offline demo data, or inspect a recorded session.</p>
    </div>

    {!review && <div className="source-chooser-primary">
      <div className="source-option-copy">
        <h2>Live robot or simulator</h2>
        <p>Stream deterministic telemetry over WebSocket from <code>studio_bridge</code>.</p>
      </div>
      <form className="source-connect-form" onSubmit={e => {
        e.preventDefault();
        onConnect();
      }}>
        <label className="source-url-field" htmlFor="chooser-ws-url">
          <span>Bridge WebSocket URL</span>
          <input id="chooser-ws-url" value={url}
                 onChange={e => onUrl(e.target.value)}
                 placeholder="ws://127.0.0.1:5800/telemetry"/>
        </label>
        <button type="submit" className="primary" disabled={isConnecting}>
          {isConnecting ? 'Connecting…' : isError ? 'Retry connection' : 'Connect'}
        </button>
      </form>
      {isError && <div className="alert-error source-connect-error" role="alert">
        <span>Could not connect to <code>{url}</code>: {source.detail}</span>
        <button type="button" onClick={onConnect}>Retry</button>
      </div>}
      {isConnecting && <p className="source-connect-status" role="status">
        Connecting to <code>{url}</code>…
      </p>}
    </div>}

    <div className="source-chooser-options">
      <div className="source-option">
        <div>
          <h2>Simulated demo</h2>
          <p>Run a deterministic 50 Hz simulated stream offline to inspect panels without a robot.</p>
        </div>
        <button type="button" onClick={onDemo}>Demo data</button>
      </div>

      <div className="source-option">
        <div>
          <h2>Review server (recorded sessions)</h2>
          <p>Browse multi-log session directories served over HTTP by <code>studio_review</code> (local default <code>127.0.0.1:5805</code> or a remote review server).</p>
        </div>
        <button type="button" onClick={onReview}>Open recording…</button>
      </div>

      <div className="source-option">
        <div>
          <h2>Local telemetry log file</h2>
          <p>Load a single <code>.tlog</code> file directly from this computer in your browser — no review server required.</p>
        </div>
        <button type="button" onClick={onImportLogClick}>Import .tlog file…</button>
      </div>
    </div>

    <div className="source-chooser-footer">
      <span>Saved layout ready: {workspaceSummary}</span>
      <button type="button" onClick={onViewWorkspace}>Open saved workspace</button>
    </div>
  </section>;
}

const PLOT_TOAST_DURATION_MS = 2800;
const UNDO_TOAST_DURATION_MS = 10000;

function formatPlotToastMessage(channel: string, status: PlotChannelStatus): string {
  const label = channelDisplayName(channel);
  if (status === 'opened_plot') return `Opened Plot panel and added ${label}`;
  if (status === 'already_plotted') return `${label} is already in Plot`;
  return `Added ${label} to Plot`;
}

function useNarrowViewport(): boolean {
  const [narrow, setNarrow] = useState<boolean>(() => {
    if (typeof window === 'undefined' || typeof window.matchMedia !== 'function')
      return false;
    return window.matchMedia(NARROW_MEDIA_QUERY).matches;
  });
  useEffect(() => {
    if (typeof window === 'undefined' || typeof window.matchMedia !== 'function')
      return;
    const mq = window.matchMedia(NARROW_MEDIA_QUERY);
    setNarrow(mq.matches);
    const onChange = (e: MediaQueryListEvent) => setNarrow(e.matches);
    mq.addEventListener?.('change', onChange);
    return () => mq.removeEventListener?.('change', onChange);
  }, []);
  return narrow;
}

export function Shell() {
  const [workspace, setWorkspace] = useState<Workspace>(() => loadWorkspace());
  const [maximized, setMaximized] = useState<string|null>(null);
  const [url, setUrl] = useState(defaultUrl);
  const [stepNs, setStepNs] = useState('20000000');
  const [transportError, setTransportError] = useState('');
  const [workspaceError, setWorkspaceError] = useState('');
  const [renamingPage, setRenamingPage] = useState<string|null>(null);
  const [paletteOpen, setPaletteOpen] = useState(false);
  const [shortcutsOpen, setShortcutsOpen] = useState(false);
  const [reviewOpen, setReviewOpen] = useState(false);
  const [focusedPanelId, setFocusedPanelId] = useState<string|null>(null);
  const [narrowPanelId, setNarrowPanelId] = useState<string|null>(null);
  const [showWorkspaceWhileDisconnected, setShowWorkspaceWhileDisconnected] = useState(false);
  const [pendingChange, setPendingChange] = useState<PendingWorkspaceChange|null>(null);
  const [closedPageUndo, setClosedPageUndo] = useState<ClosedPageSnapshot|null>(null);
  const [plotToast, setPlotToast] = useState<{id: number; message: string}|null>(null);
  const workspaceRef = useRef(workspace);
  workspaceRef.current = workspace;
  const focusedPanelIdRef = useRef(focusedPanelId);
  focusedPanelIdRef.current = focusedPanelId;
  const lastPlotPanelIdRef = useRef<string|null>(null);
  const toastSeqRef = useRef(0);

  const narrow = useNarrowViewport();
  const studio = useStudio();
  const recorded = useRecorded();
  const actions = useActions();
  const playback = usePlayback();
  const sourceState = useSourceState();
  const events = useEvents();
  const importFileRef = useRef<HTMLInputElement>(null);
  const importLogRef = useRef<HTMLInputElement>(null);

  useEffect(() => saveWorkspace(workspace), [workspace]);

  useEffect(() => {
    if (!plotToast) return;
    const id = setTimeout(() => setPlotToast(null), PLOT_TOAST_DURATION_MS);
    return () => clearTimeout(id);
  }, [plotToast]);

  useEffect(() => {
    if (!closedPageUndo) return;
    const id = setTimeout(() => setClosedPageUndo(null), UNDO_TOAST_DURATION_MS);
    return () => clearTimeout(id);
  }, [closedPageUndo]);

  // A Studio that studio_review served reviews that server's sessions: it
  // opens straight into its picker, and offers no live connection.
  const [reviewServer, setReviewServer] = useState<string|null>(null);
  useEffect(() => {
    if (typeof location === 'undefined') return;
    let cancelled = false;
    void detectReviewServer(location.origin, (u, init) => fetch(u, init)).then(server => {
      if (cancelled || !server) return;
      setReviewServer(server);
      setReviewOpen(true);
    });
    return () => {
      cancelled = true;
    };
  }, []);

  const activePage = workspace.pages.find(p => p.id === workspace.activePage) ??
      workspace.pages[0] ?? null;

  // --- pages ---------------------------------------------------------------

  const setActivePage = (id: string) => {
    setMaximized(null);
    setRenamingPage(null);
    setNarrowPanelId(null);
    setShowWorkspaceWhileDisconnected(true);
    setWorkspace(w => ({...w, activePage: id}));
  };

  const addPage = () => {
    setShowWorkspaceWhileDisconnected(true);
    setNarrowPanelId(null);
    setWorkspace(w => {
      const page = makePage(
          `Page ${nextPageNumber(w.pages)}`,
          panelNode('health', newInstanceId(), undefined));
      return {...w, pages: [...w.pages, page], activePage: page.id};
    });
  };

  const renamePage = (id: string, title: string) => {
    setRenamingPage(null);
    const trimmed = title.trim().slice(0, 40);
    if (!trimmed) return;
    setWorkspace(w => ({
      ...w,
      pages: w.pages.map(p => p.id === id ? {...p, title: trimmed} : p)
    }));
  };

  const closePage = (id: string) => {
    const current = workspaceRef.current;
    if (current.pages.length <= 1) return;
    const index = current.pages.findIndex(p => p.id === id);
    if (index < 0) return;
    const closed = current.pages[index];
    setMaximized(null);
    setNarrowPanelId(null);
    setRenamingPage(r => r === id ? null : r);
    toastSeqRef.current += 1;
    setClosedPageUndo({id: toastSeqRef.current, page: closed, index});
    setWorkspace(w => {
      if (w.pages.length <= 1) return w;
      const remaining = w.pages.filter(p => p.id !== id);
      return {
        ...w,
        pages: remaining,
        activePage: w.activePage === id ?
            (remaining[Math.min(index, remaining.length - 1)]?.id ?? remaining[0]?.id ?? '') :
            w.activePage
      };
    });
  };

  const undoClosePage = () => {
    if (!closedPageUndo) return;
    const snapshot = closedPageUndo;
    setClosedPageUndo(null);
    setMaximized(null);
    setNarrowPanelId(null);
    setShowWorkspaceWhileDisconnected(true);
    setWorkspace(w => restoreClosedPage(w, snapshot));
  };

  const resetPage = (id: string, presetName: string) => {
    const preset = presetByName(presetName);
    if (!preset) return;
    setMaximized(null);
    setNarrowPanelId(null);
    setWorkspace(w => ({
      ...w,
      pages: w.pages.map(
          p => p.id === id ? {...p, root: buildPresetRoot(preset)} : p)
    }));
  };

  // --- panel/layout actions -------------------------------------------------

  const callbacks = useMemo<WorkspaceCallbacks>(() => ({
    onSplit: (instanceId, direction) => {
      setMaximized(null);
      setWorkspace(w => withActiveRoot(w, root => {
        const panel = findPanel(root, instanceId);
        if (!panel) return root;
        return split(root, instanceId, direction, panel.panelId,
                     newInstanceId(), panel.config);
      }));
    },
    onClose: (instanceId) => {
      setMaximized(m => m === instanceId ? null : m);
      setNarrowPanelId(p => p === instanceId ? null : p);
      setWorkspace(w => withActiveRoot(w, root => {
        const next = close(root, instanceId);
        // A page is never left empty: closing its last panel leaves a fresh
        // health panel the user can switch to anything.
        return next ?? panelNode('health', newInstanceId(), undefined);
      }));
    },
    onSwitch: (instanceId, panelId) => setWorkspace(w => withActiveRoot(
        w, root => replacePanel(root, instanceId, panelId))),
    onConfig: (instanceId, config) => setWorkspace(w => withActiveRoot(
        w, root => setConfig(root, instanceId, config))),
    onResize: (path, sizes) => setWorkspace(w => withActiveRoot(
        w, root => resize(root, path, sizes))),
    onMaximize: (instanceId) => setMaximized(instanceId),
    onFocusPanel: (instanceId) => {
      setFocusedPanelId(instanceId);
      setNarrowPanelId(instanceId);
      const page = workspaceRef.current.pages.find(
                       p => p.id === workspaceRef.current.activePage) ??
          workspaceRef.current.pages[0];
      if (page && findPanel(page.root, instanceId)?.panelId === 'plot') {
        lastPlotPanelIdRef.current = instanceId;
      }
    }
  }), []);

  const openPanel = useCallback((panelId: string) => {
    setMaximized(null);
    setShowWorkspaceWhileDisconnected(true);
    const createdId = newInstanceId();
    setNarrowPanelId(createdId);
    setWorkspace(w => withActiveRoot(w, root => {
      const target = firstPanel(root);
      return target ?
          split(root, target.instanceId, 'row', panelId, createdId, undefined) :
          panelNode(panelId, createdId, undefined);
    }));
  }, []);

  const focusPanel = useCallback((instanceId: string) => {
    setFocusedPanelId(instanceId);
    setNarrowPanelId(instanceId);
  }, []);

  const plotChannel = useCallback((channel: string): PlotChannelStatus => {
    const current = workspaceRef.current;
    const page = current.pages.find(p => p.id === current.activePage) ??
        current.pages[0];
    if (!page) return 'added';
    const preferredPlotId = lastPlotPanelIdRef.current;
    const splitAnchorId = focusedPanelIdRef.current;
    const preview = addChannelToPlot(
        page.root, channel, preferredPlotId, newInstanceId, splitAnchorId);
    lastPlotPanelIdRef.current = preview.plotInstanceId;
    if (preview.status === 'opened_plot') {
      setMaximized(null);
      setNarrowPanelId(preview.plotInstanceId);
    }
    if (preview.status !== 'already_plotted') {
      setWorkspace(w => {
        const next = withActiveRoot(
            w, root => addChannelToPlot(
                           root, channel, preferredPlotId,
                           () => preview.plotInstanceId, splitAnchorId)
                           .root);
        workspaceRef.current = next;
        return next;
      });
    }
    toastSeqRef.current += 1;
    setPlotToast({
      id: toastSeqRef.current,
      message: formatPlotToastMessage(channel, preview.status)
    });
    return preview.status;
  }, []);

  const plottedKey = activePage ?
      plotChannelsInTree(activePage.root).join('\u0000') :
      '';
  const plottedChannels = useMemo<ReadonlySet<string>>(
      () => new Set(plottedKey ? plottedKey.split('\u0000') : []),
      [plottedKey]);

  // Navigation: memoised so the context value stays stable across playback ticks.
  const navigation = useMemo(
      () => ({openPanel, plotChannel, plottedChannels, focusPanel}),
      [openPanel, plotChannel, plottedChannels, focusPanel]);

  const addPanel = (panelId: string) => {
    setMaximized(null);
    setShowWorkspaceWhileDisconnected(true);
    const createdId = newInstanceId();
    setNarrowPanelId(createdId);
    setWorkspace(w => withActiveRoot(w, root => {
      const target = (focusedPanelId && findPanel(root, focusedPanelId)) ??
          firstPanel(root);
      return target ?
          split(root, target.instanceId, 'row', panelId, createdId, undefined) :
          panelNode(panelId, createdId, undefined);
    }));
  };

  const openPresetPage = (name: string) => {
    const preset = presetByName(name);
    if (!preset) return;
    setShowWorkspaceWhileDisconnected(true);
    setNarrowPanelId(null);
    setWorkspace(w => {
      const page = buildPresetPage(preset);
      return {...w, pages: [...w.pages, page], activePage: page.id};
    });
  };

  const onImportClick = () => importFileRef.current?.click();
  const onImportLogClick = () => importLogRef.current?.click();

  // --- transport / workspace ------------------------------------------------

  const onConnect = () => {
    if (reviewServer) return;  // a review server has no live stream
    setTransportError('');
    actions.connect(url);
  };
  const onDemo = () => {
    setTransportError('');
    actions.demo();
  };

  // Validate import JSON before prompting confirmation (Ticket #3).
  const onImport = (text: string, fileName = '') => {
    const result = validateWorkspaceImport(text);
    if (!result.ok) {
      setWorkspaceError(result.error);
      return;
    }
    setWorkspaceError('');
    setPendingChange({kind: 'import', workspace: result.workspace, fileName});
  };

  const onExport = () => {
    const blob = new Blob([exportWorkspace(workspace)], {type: 'application/json'});
    const href = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = href;
    a.download = 'talos-studio-workspace.json';
    a.click();
    setTimeout(() => URL.revokeObjectURL(href), 1000);
  };

  const onRequestReset = () => {
    setPendingChange({kind: 'reset'});
  };

  const onConfirmWorkspaceChange = () => {
    if (!pendingChange) return;
    if (pendingChange.kind === 'reset') {
      const fresh = defaultWorkspace();
      setWorkspace(fresh);
      setMaximized(null);
      setNarrowPanelId(null);
      setClosedPageUndo(null);
      saveWorkspace(fresh);
    } else {
      setWorkspace(pendingChange.workspace);
      setMaximized(null);
      setNarrowPanelId(null);
      setClosedPageUndo(null);
      saveWorkspace(pendingChange.workspace);
    }
    setPendingChange(null);
    setWorkspaceError('');
    setTransportError('');
  };

  // --- command palette ------------------------------------------------------

  const commands: Command[] = paletteOpen ? [
    ...pageCommands(workspace.pages, workspace.activePage, setActivePage),
    ...panelCommands(PANELS, addPanel),
    ...presetCommands(PRESETS, openPresetPage),
    ...eventCommands(events, timestamp => actions.seek(timestamp),
                     playback.cursor_ns),
    ...transportCommands({
      mode: sourceState.isPlaying ? playback.mode : 'PAUSED',
      status: sourceState.playbackLabel,
      onConnect,
      onDemo,
      onLive: () => { if (sourceState.canGoLive) actions.live(); },
      onPlayPause: () => {
        if (!sourceState.canPlayPause) return;
        actions.setMode(sourceState.isPlaying ? 'PAUSED' : 'REPLAY_PLAYING');
      }
    }),
    ...workspaceCommands(onImportClick, onExport)
  ] :
                                             [];

  const closePalette = useCallback(() => setPaletteOpen(false), []);
  const closeReview = useCallback(() => setReviewOpen(false), []);
  const closeShortcuts = useCallback(() => setShortcutsOpen(false), []);
  const closeConfirm = useCallback(() => setPendingChange(null), []);

  // --- keyboard -------------------------------------------------------------

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.defaultPrevented) return;
      // ⌘/Ctrl+K toggles the palette from anywhere.
      if ((e.metaKey || e.ctrlKey) && !e.shiftKey && !e.altKey &&
          e.key.toLowerCase() === 'k') {
        e.preventDefault();
        if (e.repeat) return;
        setShortcutsOpen(false);
        setPaletteOpen(open => !open);
        return;
      }

      if (e.metaKey || e.ctrlKey || e.altKey) return;
      const target = e.target;
      if (target instanceof HTMLElement && target.isContentEditable) return;
      if (target instanceof Element && target.closest(
          'button, input, textarea, select, [contenteditable="true"], [role="menu"], [role="dialog"], [role="separator"], [role="slider"]'))
        return;

      // '?' toggles the shortcuts overlay.
      if (e.key === '?') {
        e.preventDefault();
        if (e.repeat) return;
        setPaletteOpen(false);
        setShortcutsOpen(open => !open);
        return;
      }

      // A modal owns its own keys; the transport shortcuts below stay quiet.
      if (paletteOpen || shortcutsOpen || reviewOpen || pendingChange) return;

      if (dispatchTransportShortcut(
              e.key, sourceState, playback.bounds, stepNs, actions, e.repeat)) {
        e.preventDefault();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [actions, playback.bounds, sourceState, stepNs, paletteOpen, shortcutsOpen, reviewOpen, pendingChange]);

  const showChooser = shouldShowSourceChooser(sourceState, showWorkspaceWhileDisconnected);

  return <PanelNavigationProvider value={navigation}>
    <div className={'app' + (narrow ? ' app-narrow' : '')}>
      <Header url={url} onUrl={setUrl} onConnect={onConnect} onDemo={onDemo}
              onImportClick={onImportClick} onExport={onExport}
              onReset={onRequestReset} onReview={() => setReviewOpen(true)}
              onImportLogClick={onImportLogClick}
              onShowSources={sourceState.isDisconnected && !sourceState.hasData ?
                  () => setShowWorkspaceWhileDisconnected(false) : undefined}
              review={reviewServer !== null} narrow={narrow}/>
      <StatusStrip/>
      <PageTabs pages={workspace.pages} activePageId={workspace.activePage}
                renamingId={renamingPage} narrow={narrow}
                onSelect={setActivePage}
                onStartRename={setRenamingPage} onRename={renamePage}
                onClose={closePage} onAdd={addPage} onReset={resetPage}/>
      {workspaceError && <div className="workspace-error-banner" role="alert"
                              data-testid="workspace-error">
        <span>{workspaceError}</span>
        <button type="button" className="shell-toast-dismiss"
                aria-label="Dismiss workspace error"
                onClick={() => setWorkspaceError('')}>×</button>
      </div>}
      {sourceState.isLost && <div className="connection-lost-banner" role="alert">
        <span>Connection lost ({sourceState.detail || 'disconnected'}) — workspace preserved with stale data.</span>
        {!reviewServer && <button type="button" className="primary" onClick={onConnect}>
          Reconnect
        </button>}
      </div>}
      <main>
        {showChooser ?
            <SourceChooser
                source={sourceState}
                url={url}
                review={reviewServer !== null}
                workspaceSummary={describeWorkspace(workspace)}
                onUrl={setUrl}
                onConnect={onConnect}
                onDemo={onDemo}
                onReview={() => setReviewOpen(true)}
                onImportLogClick={onImportLogClick}
                onViewWorkspace={() => setShowWorkspaceWhileDisconnected(true)}/> :
            activePage ?
                 <MemoWorkspaceArea key={activePage.id} root={activePage.root}
                                    maximized={maximized} callbacks={callbacks}
                                    narrow={narrow}
                                    selectedPanelId={narrowPanelId ?? focusedPanelId}
                                    onSelectPanel={setNarrowPanelId}/> :
                 <div className="empty-state">No pages. Add a page to begin.</div>}
      </main>
      {recorded ?
           <RecordedTransport source={recorded} stepNs={stepNs} onStepNs={setStepNs}
                              onClose={studio.closeRecorded}/> :
           <Timeline stepNs={stepNs} onStepNs={setStepNs}
                     transportError={transportError}
                     onTransportError={setTransportError}/>}
      <input ref={importFileRef} type="file" accept=".json" hidden
             aria-label="Import workspace JSON"
             onChange={async e => {
               const file = e.target.files?.[0];
               e.target.value = '';
               if (!file) return;
               try {
                 onImport(await file.text(), file.name);
               } catch (err) {
                 setWorkspaceError(
                     err instanceof Error ? err.message : 'Could not read workspace file');
               }
             }}/>
      <input ref={importLogRef} type="file" accept=".tlog" hidden
             aria-label="Import telemetry log file"
             onChange={async e => {
               const file = e.target.files?.[0];
               e.target.value = '';
               if (!file) return;
               try {
                 await actions.importLog(file);
                 setTransportError('');
               } catch (err) {
                 setTransportError(
                     err instanceof Error ? err.message : 'Could not import telemetry log');
               }
             }}/>
      {paletteOpen &&
       <CommandPalette commands={commands} onClose={closePalette}/>}
      {reviewOpen && <ReviewPicker onClose={closeReview}
                                   server={reviewServer ?? undefined}/>}
      {shortcutsOpen &&
       <ShortcutsOverlay onClose={closeShortcuts}/>}
      {pendingChange &&
       <ConfirmWorkspaceDialog pending={pendingChange}
                               currentWorkspace={workspace}
                               onCancel={closeConfirm}
                               onConfirm={onConfirmWorkspaceChange}/>}
      {closedPageUndo && <div className="shell-toast shell-undo-toast" role="status"
                              aria-live="polite" data-testid="undo-page-close">
        <span>Closed page “{closedPageUndo.page.title}”.</span>
        <button type="button" className="primary shell-toast-action"
                onClick={undoClosePage}>Undo</button>
        <button type="button" className="shell-toast-dismiss"
                aria-label="Dismiss undo notification"
                onClick={() => setClosedPageUndo(null)}>×</button>
      </div>}
      {plotToast && !closedPageUndo && <div className="shell-toast" role="status"
                         aria-live="polite" data-testid="plot-toast">
        <span>{plotToast.message}</span>
        <button type="button" className="shell-toast-dismiss"
                aria-label="Dismiss notification"
                onClick={() => setPlotToast(null)}>×</button>
      </div>}
    </div>
  </PanelNavigationProvider>;
}
