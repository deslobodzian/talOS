// The Studio shell: workspace state, page management, layout protection
// (confirmations + page-close undo, Ticket #3), unambiguous source/connection
// presentation & keyboard gating (Ticket #1), disconnected source chooser
// (Ticket #6), narrow-screen single-panel orchestration (Ticket #5), and the
// header / status strip / page tabs / workspace / timeline composition.

import {useCallback, useEffect, useMemo, useRef, useState} from 'react';

import {
  useActions,
  useDictionary,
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
  duplicatePage,
  findPanel,
  firstPanel,
  movePage,
  makePage,
  newInstanceId,
  panelNode,
  plotChannelsInTree,
  replacePanel,
  resize,
  setConfig,
  split,
} from '../layout/tree';
import {amend, commit, createHistory, redo, undo} from '../layout/history';
import type {LayoutNode, Page, Workspace} from '../layout/types';
import {exportWorkspace, importWorkspace, loadWorkspace, saveWorkspace} from '../layout/workspace';
import {PANELS, panelById} from '../panels/registry';
import {channelDisplayName} from '../ui/channel';
import {loadRecentUrls, normalizeBridgeUrl, rememberUrl} from './bridgeUrl';
import {
  channelCommands,
  eventCommands,
  layoutCommands,
  pageCommands,
  panelCommands,
  presetCommands,
  transportCommands,
  viewCommands,
  workspaceCommands,
  type Command,
} from './commands';
import {CommandPalette} from './CommandPalette';
import {Header} from './Header';
import {
  adjacentEventTime,
  isTextEntry,
  KEYBOARD_CAPTURE_SELECTOR,
  targetOwnsKey
} from './hotkeys';
import {PageTabs} from './PageTabs';
import {RecordedTransport} from './RecordedTransport';
import {loadResume, saveResume} from './resume';
import {ReviewPicker} from './ReviewPicker';
import {ShortcutsOverlay, useEscape} from './Shortcuts';
import {SourceChooser} from './SourceChooser';
import {StatusStrip} from './StatusStrip';
import {dispatchTransportShortcut, Timeline} from './Timeline';
import {MemoWorkspaceArea, type WorkspaceCallbacks} from './WorkspaceArea';

export {SourceChooser};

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

const TOAST_DURATION_MS = 2800;
const UNDO_TOAST_DURATION_MS = 10000;

function formatPlotToastMessage(channel: string, status: PlotChannelStatus): string {
  const label = channelDisplayName(channel);
  if (status === 'opened_plot') return `Opened Plot panel and added ${label}`;
  if (status === 'already_plotted') return `${label} is already in Plot`;
  return `Added ${label} to Plot`;
}

const BRIDGE_URL_LIST_ID = 'studio-bridge-urls';

function panelTitle(workspace: Workspace, instanceId: string): string {
  for (const page of workspace.pages) {
    const panel = findPanel(page.root, instanceId);
    if (panel) return panelById(panel.panelId)?.title ?? 'panel';
  }
  return 'panel';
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
  const [history, setHistory] = useState(() => createHistory(loadWorkspace()));
  const workspace = history.present;
  const [maximized, setMaximized] = useState<string|null>(null);
  const [recentUrls, setRecentUrls] = useState(loadRecentUrls);
  const [url, setUrlText] = useState(() => recentUrls[0] ?? defaultUrl());
  const [attemptedUrl, setAttemptedUrl] = useState('');
  const [addressError, setAddressError] = useState('');
  const setUrl = useCallback((next: string) => {
    setUrlText(next);
    setAddressError('');
  }, []);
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
  const [toast, setToast] =
      useState<{id: number; message: string; undoable?: boolean}|null>(null);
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
  const dictionary = useDictionary();
  const importFileRef = useRef<HTMLInputElement>(null);
  const importLogRef = useRef<HTMLInputElement>(null);

  useEffect(() => saveWorkspace(workspace), [workspace]);

  // A structural edit is one undo step; anything else (panel settings, the
  // selected page) amends the present. See layout/history.ts.
  const edit = useCallback(
      (label: string, fn: (w: Workspace) => Workspace, key?: string) => {
        setToast(t => t?.undoable ? null : t);
        setHistory(h => commit(h, fn(h.present), label, key));
      }, []);
  const setWorkspace = useCallback(
      (fn: (w: Workspace) => Workspace) =>
          setHistory(h => amend(h, fn(h.present))), []);
  const showToast = useCallback((message: string, undoable = false) => {
    toastSeqRef.current += 1;
    if (undoable) setClosedPageUndo(null);
    setToast({id: toastSeqRef.current, message, undoable});
  }, []);
  const travel = (step: typeof undo|typeof redo) => {
    const entry = (step === undo ? history.past : history.future).at(-1);
    if (!entry) return;
    setHistory(step);
    setMaximized(null);
    setNarrowPanelId(null);
    setRenamingPage(null);
    setClosedPageUndo(null);
    setShowWorkspaceWhileDisconnected(true);
    showToast(`${step === undo ? 'Undid' : 'Redid'}: ${entry.label}`);
  };

  useEffect(() => {
    if (!toast) return;
    const id = setTimeout(
        () => setToast(null),
        toast.undoable ? UNDO_TOAST_DURATION_MS : TOAST_DURATION_MS);
    return () => clearTimeout(id);
  }, [toast]);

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
    edit('Add page', w => {
      const page = makePage(
          `Page ${nextPageNumber(w.pages)}`,
          panelNode('health', newInstanceId(), undefined));
      return {...w, pages: [...w.pages, page], activePage: page.id};
    });
  };

  const renamePage = (id: string, title: string) => {
    setRenamingPage(null);
    const trimmed = title.trim().slice(0, 40);
    if (!trimmed || workspaceRef.current.pages.find(p => p.id === id)?.title === trimmed)
      return;
    edit('Rename page', w => ({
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
    edit(`Close page ${closed.title}`, w => {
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
    edit(`Reopen page ${snapshot.page.title}`, w => restoreClosedPage(w, snapshot));
  };

  const resetPage = (id: string, presetName: string) => {
    const preset = presetByName(presetName);
    if (!preset) return;
    setMaximized(null);
    setNarrowPanelId(null);
    const title = workspaceRef.current.pages.find(p => p.id === id)?.title ?? 'page';
    edit(`Reset ${title} to ${preset.name}`, w => ({
      ...w,
      pages: w.pages.map(
          p => p.id === id ? {...p, root: buildPresetRoot(preset)} : p)
    }));
    showToast(`Reset “${title}” to the ${preset.name} preset.`, true);
  };

  const duplicate = (id: string) => {
    setMaximized(null);
    setNarrowPanelId(null);
    edit('Duplicate page', w => duplicatePage(w, id));
  };
  const move = (id: string, delta: -1|1) =>
      edit('Move page', w => movePage(w, id, delta));

  // --- panel/layout actions -------------------------------------------------

  const callbacks = useMemo<WorkspaceCallbacks>(() => ({
    onSplit: (instanceId, direction) => {
      setMaximized(null);
      edit('Split panel', w => withActiveRoot(w, root => {
        const panel = findPanel(root, instanceId);
        if (!panel) return root;
        return split(root, instanceId, direction, panel.panelId,
                     newInstanceId(), panel.config);
      }));
    },
    onClose: (instanceId) => {
      setMaximized(m => m === instanceId ? null : m);
      setNarrowPanelId(p => p === instanceId ? null : p);
      const title = panelTitle(workspaceRef.current, instanceId);
      edit(`Close ${title}`, w => withActiveRoot(w, root => {
        const next = close(root, instanceId);
        // A page is never left empty: closing its last panel leaves a fresh
        // health panel the user can switch to anything.
        return next ?? panelNode('health', newInstanceId(), undefined);
      }));
      showToast(`Closed ${title}.`, true);
    },
    onSwitch: (instanceId, panelId) => {
      const current = workspaceRef.current.pages.map(p => findPanel(p.root, instanceId))
                          .find(p => p !== null);
      // Picking the panel already shown must not wipe its settings.
      if (current?.panelId === panelId) return;
      const from = panelTitle(workspaceRef.current, instanceId);
      const to = panelById(panelId)?.title ?? panelId;
      edit(`Switch ${from} to ${to}`, w => withActiveRoot(
          w, root => replacePanel(root, instanceId, panelId)));
      showToast(`Switched ${from} to ${to}.`, true);
    },
    onConfig: (instanceId, config) => setWorkspace(w => withActiveRoot(
        w, root => setConfig(root, instanceId, config))),
    onResize: (path, sizes) => edit(
        'Resize panels',
        w => withActiveRoot(w, root => resize(root, path, sizes)),
        `resize:${workspaceRef.current.activePage}:${path.join('.')}`),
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
  }), [edit, setWorkspace, showToast]);

  const openPanel = useCallback((panelId: string) => {
    setMaximized(null);
    setShowWorkspaceWhileDisconnected(true);
    const createdId = newInstanceId();
    setNarrowPanelId(createdId);
    edit(`Open ${panelById(panelId)?.title ?? 'panel'}`, w => withActiveRoot(w, root => {
      const target = firstPanel(root);
      return target ?
          split(root, target.instanceId, 'row', panelId, createdId, undefined) :
          panelNode(panelId, createdId, undefined);
    }));
  }, [edit]);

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
      const add = (w: Workspace) => {
        const next = withActiveRoot(
            w, root => addChannelToPlot(
                           root, channel, preferredPlotId,
                           () => preview.plotInstanceId, splitAnchorId)
                           .root);
        workspaceRef.current = next;
        return next;
      };
      if (preview.status === 'opened_plot') edit('Open Plot', add);
      else setWorkspace(add);
    }
    showToast(formatPlotToastMessage(channel, preview.status));
    return preview.status;
  }, [edit, setWorkspace, showToast]);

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
    edit(`Add ${panelById(panelId)?.title ?? 'panel'}`, w => withActiveRoot(w, root => {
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
    edit(`Add page ${preset.name}`, w => {
      const page = buildPresetPage(preset);
      return {...w, pages: [...w.pages, page], activePage: page.id};
    });
  };

  const onImportClick = () => importFileRef.current?.click();
  const onImportLogClick = () => importLogRef.current?.click();

  // --- transport / workspace ------------------------------------------------

  const connectTo = (address: string) => {
    if (reviewServer) return;  // a review server has no live stream
    const target = normalizeBridgeUrl(address);
    if (target === null) {
      setAddressError(
          'Enter a bridge address, such as 10.0.0.5 or ws://robot.local:5800/telemetry.');
      return;
    }
    setTransportError('');
    setUrl(target);
    setAttemptedUrl(target);
    setRecentUrls(recent => rememberUrl(target, recent));
    actions.connect(target);
  };
  const onConnect = () => connectTo(url);
  const onDemo = () => {
    setTransportError('');
    setAddressError('');
    actions.demo();
  };

  // A reload carries on with the live or demo source this tab was showing.
  useEffect(() => {
    const resume = loadResume();
    if (resume?.kind === 'demo') onDemo();
    else if (resume) connectTo(resume.url);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  useEffect(() => {
    if (sourceState.kind === 'demo') saveResume({kind: 'demo'});
    else if (sourceState.kind === 'live' && attemptedUrl)
      saveResume({kind: 'live', url: attemptedUrl});
    else if (sourceState.kind === 'recorded' || sourceState.kind === 'replay')
      saveResume(null);
  }, [sourceState.kind, attemptedUrl]);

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
    const next = pendingChange.kind === 'reset' ? defaultWorkspace() :
                                                  pendingChange.workspace;
    edit(pendingChange.kind === 'reset' ? 'Reset workspace' : 'Import workspace',
         () => next);
    setMaximized(null);
    setNarrowPanelId(null);
    setClosedPageUndo(null);
    setPendingChange(null);
    setWorkspaceError('');
    setTransportError('');
    showToast(pendingChange.kind === 'reset' ? 'Workspace reset.' : 'Workspace imported.', true);
  };

  // The panel a keyboard or palette action applies to.
  const targetPanel = activePage ?
      (maximized && findPanel(activePage.root, maximized)) ||
          (focusedPanelId && findPanel(activePage.root, focusedPanelId)) ||
          firstPanel(activePage.root) :
      null;
  const toggleMaximize = () => setMaximized(
      current => current !== null ? null : targetPanel?.instanceId ?? null);
  const jumpToEvent = (direction: -1|1) => {
    if (!sourceState.canSeek) return;
    const target = adjacentEventTime(events, playback.cursor_ns, direction);
    if (target !== null) actions.seek(target);
  };

  // --- command palette ------------------------------------------------------

  // Commands that would do nothing right now are left out, not offered dead.
  const unavailable = new Set<string>([
    ...(reviewServer ? ['connect'] : []),
    ...(sourceState.canGoLive ? [] : ['live']),
    ...(sourceState.canPlayPause ? [] : ['play-pause']),
    ...(sourceState.canSeek ? [] : ['event:previous', 'event:next'])
  ]);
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
    ...viewCommands({
      maximized: maximized !== null,
      undoLabel: history.past.at(-1)?.label,
      redoLabel: history.future.at(-1)?.label,
      onMaximize: toggleMaximize,
      onUndo: () => travel(undo),
      onRedo: () => travel(redo),
      onPreviousEvent: () => jumpToEvent(-1),
      onNextEvent: () => jumpToEvent(1),
      onShortcuts: () => setShortcutsOpen(true)
    }),
    ...(activePage ? layoutCommands({
      pageTitle: activePage.title,
      canClosePage: workspace.pages.length > 1,
      panelTitle: targetPanel ? panelTitle(workspace, targetPanel.instanceId) : undefined,
      // After the palette has closed and handed focus back, which would
      // otherwise blur the name field and end the rename.
      onRenamePage: () => setTimeout(() => setRenamingPage(activePage.id)),
      onDuplicatePage: () => duplicate(activePage.id),
      onClosePage: () => closePage(activePage.id),
      onSplit: direction => {
        if (targetPanel) callbacks.onSplit(targetPanel.instanceId, direction);
      },
      onClosePanel: () => { if (targetPanel) callbacks.onClose(targetPanel.instanceId); }
    }) : []),
    ...workspaceCommands(onImportClick, onExport, {
      onReset: onRequestReset,
      onReview: () => setReviewOpen(true),
      onImportLog: onImportLogClick
    }),
    ...channelCommands(dictionary, plottedChannels, plotChannel)
  ].filter(command => !unavailable.has(command.id)) :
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

      const modalOpen =
          paletteOpen || shortcutsOpen || reviewOpen || pendingChange !== null;

      // ⌘/Ctrl+Z and ⌘/Ctrl+Shift+Z (or Ctrl+Y) undo and redo layout edits,
      // except in a text field, whose own undo wins.
      if ((e.metaKey || e.ctrlKey) && !e.altKey) {
        const key = e.key.toLowerCase();
        const step = key === 'z' ? (e.shiftKey ? redo : undo) :
            key === 'y' && !e.shiftKey ? redo : null;
        if (step && !modalOpen && !isTextEntry(e.target)) {
          e.preventDefault();
          travel(step);
        }
        return;
      }

      if (e.altKey || targetOwnsKey(e.target, e.key)) return;
      if (document.querySelector(KEYBOARD_CAPTURE_SELECTOR)) return;

      // '?' toggles the shortcuts overlay.
      if (e.key === '?') {
        e.preventDefault();
        if (e.repeat) return;
        setPaletteOpen(false);
        setShortcutsOpen(open => !open);
        return;
      }

      // A modal owns its own keys; the transport shortcuts below stay quiet.
      if (modalOpen) return;

      if (e.key === 'Escape' && maximized !== null) {
        e.preventDefault();
        setMaximized(null);
        return;
      }
      if (!e.repeat && e.key.toLowerCase() === 'm' && !narrow) {
        e.preventDefault();
        toggleMaximize();
        return;
      }
      if (!e.repeat && /^[1-9]$/.test(e.key)) {
        const page = workspace.pages[Number(e.key) - 1];
        if (page) {
          e.preventDefault();
          setActivePage(page.id);
        }
        return;
      }
      if (e.key === '[' || e.key === ']') {
        e.preventDefault();
        jumpToEvent(e.key === '[' ? -1 : 1);
        return;
      }

      if (dispatchTransportShortcut(
              e.key, sourceState, playback.bounds, stepNs, actions, e.repeat)) {
        e.preventDefault();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
    // No dependency list: the handler reads most of the shell's state, and
    // re-adding one listener per render is cheaper than a stale one.
  });

  // Tells Studio tabs apart when several robots or recordings are open.
  useEffect(() => {
    document.title = `${sourceState.sourceLabel} · talOS Studio`;
  }, [sourceState.sourceLabel]);

  const showChooser = shouldShowSourceChooser(sourceState, showWorkspaceWhileDisconnected);

  return <PanelNavigationProvider value={navigation}>
    <div className={'app' + (narrow ? ' app-narrow' : '')}>
      <Header url={url} onUrl={setUrl} onConnect={onConnect} onDemo={onDemo}
              onImportClick={onImportClick} onExport={onExport}
              onReset={onRequestReset} onReview={() => setReviewOpen(true)}
              onImportLogClick={onImportLogClick}
              onPalette={() => setPaletteOpen(true)}
              onShortcuts={() => setShortcutsOpen(true)}
              onUndo={history.past.length ? () => travel(undo) : undefined}
              onRedo={history.future.length ? () => travel(redo) : undefined}
              urlListId={BRIDGE_URL_LIST_ID}
              onShowSources={sourceState.isDisconnected && !sourceState.hasData ?
                  () => setShowWorkspaceWhileDisconnected(false) : undefined}
              review={reviewServer !== null} narrow={narrow}
              status={narrow ? undefined : <StatusStrip/>}/>
      <datalist id={BRIDGE_URL_LIST_ID}>
        {[...new Set([...recentUrls, defaultUrl()])].map(u => <option key={u} value={u}/>)}
      </datalist>
      {narrow && <StatusStrip/>}
      <PageTabs pages={workspace.pages} activePageId={workspace.activePage}
                renamingId={renamingPage} narrow={narrow}
                onSelect={setActivePage}
                onStartRename={setRenamingPage} onRename={renamePage}
                onClose={closePage} onAdd={addPage} onReset={resetPage}
                onAddPreset={openPresetPage} onDuplicate={duplicate} onMove={move}/>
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
                attemptedUrl={attemptedUrl || url}
                addressError={addressError}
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
                     transportError={transportError || (showChooser ? '' : addressError)}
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
      {toast && !closedPageUndo && <div
          className={'shell-toast' + (toast.undoable ? ' shell-undo-toast' : '')}
          role="status" aria-live="polite" data-testid="shell-toast">
        <span>{toast.message}</span>
        {toast.undoable && <button type="button" className="primary shell-toast-action"
                                   onClick={() => travel(undo)}>Undo</button>}
        <button type="button" className="shell-toast-dismiss"
                aria-label="Dismiss notification"
                onClick={() => setToast(null)}>×</button>
      </div>}
    </div>
  </PanelNavigationProvider>;
}
