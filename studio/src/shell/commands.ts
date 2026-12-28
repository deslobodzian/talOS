// Command palette commands. Each source is a small pure function that turns its
// inputs into a list of `{id, title, hint?, run}` entries, so a new command is
// one more function here -- the palette and the shell never learn about a
// specific command. `run` is a closure supplied by the shell; the builders
// themselves are deterministic and unit-tested in tests/commands.test.ts.

import type {Mode, RobotEvent} from '../data/types';
import {duration} from '../ui/formatters';

export type Command = {
  id: string;
  title: string;
  hint?: string;
  keywords?: string;
  searchOnly?: boolean;  // left out until a query is typed
  run: () => void;
};

// --- matching --------------------------------------------------------------

// A fuzzy-ish substring score. Higher is better; -1 means no match. The
// ranking prefers, in order: exact, prefix, an early consecutive substring,
// then a subsequence with consecutive runs weighted higher than scattered
// matches. Case-insensitive.
export function score(query: string, text: string): number {
  const q = query.trim().toLowerCase();
  const t = text.toLowerCase();
  if (!q) return 0;
  if (t === q) return 1000;
  if (t.startsWith(q)) return 800;
  const index = t.indexOf(q);
  if (index >= 0) return 600 - Math.min(index, 400);

  // Subsequence fallback: every character in order, scattered or consecutive.
  let out = 0;
  let from = 0;
  let last = -1;
  for (const ch of q) {
    const found = t.indexOf(ch, from);
    if (found < 0) return -1;
    out += last >= 0 && found === last + 1 ? 3 : 1;
    last = found;
    from = found + 1;
  }
  return out;
}

// Separators inside channel names read as spaces, so "pose error" finds
// derived/pose_error_m.
const words = (text: string) => text.toLowerCase().replace(/[\s_/.-]+/g, ' ').trim();

const TITLE_RANK = 600;    // every word of the query is in the title
const KEYWORD_RANK = 100;  // ... or only counting the keywords and hint

function rankCommand(command: Command, query: string): number {
  const titleRank = score(query, command.title);
  if (titleRank >= 800) return titleRank + 1000;
  const wanted = words(query).split(' ');
  const title = words(command.title);
  if (wanted.every(w => title.includes(w))) {
    const at = title.indexOf(wanted[0]);
    const startsWord = at === 0 || title[at - 1] === ' ';
    return TITLE_RANK + (startsWord ? 200 : 0) - Math.min(at, 199);
  }
  const all = `${title} ${words(command.keywords ?? '')} ${words(command.hint ?? '')}`;
  return wanted.every(w => all.includes(w)) ? KEYWORD_RANK : -1;
}

// Filter and rank commands against a query. An empty query returns them in
// their given order; otherwise only matches, best first, ties alphabetical.
// Letters scattered through a title count only when nothing matches by word:
// beside real matches they are noise ("undo" is in "Add panel Field ...").
export function filterCommands(commands: readonly Command[], query: string):
    Command[] {
  const q = query.trim();
  if (!q) return commands.filter(command => !command.searchOnly);
  const ranked = (rank: (command: Command) => number) => commands
      .map(command => ({command, rank: rank(command)}))
      .filter(entry => entry.rank >= 0);
  const byWord = ranked(command => rankCommand(command, q));
  return (byWord.length ? byWord : ranked(
      command => command.searchOnly ? -1 : score(q, command.title)))
      .sort((a, b) => b.rank - a.rank ||
                     a.command.title.localeCompare(b.command.title))
      .map(entry => entry.command);
}

// --- command sources -------------------------------------------------------

type PageRef = {id: string; title: string};
export function pageCommands(pages: readonly PageRef[], activePageId: string,
                             run: (id: string) => void): Command[] {
  return pages.map(page => ({
    id: `page:${page.id}`,
    title: `Go to page ${page.title}`,
    hint: page.id === activePageId ? 'current' : undefined,
    keywords: page.title,
    run: () => run(page.id)
  }));
}

type PanelRef = {id: string; title: string; category: string; description: string};
export function panelCommands(panels: readonly PanelRef[],
                              run: (panelId: string) => void): Command[] {
  return panels.map(panel => ({
    id: `panel:${panel.id}`,
    title: `Add panel ${panel.title}`,
    hint: panel.category,
    keywords: panel.description,
    run: () => run(panel.id)
  }));
}

type PresetRef = {name: string; description: string};
export function presetCommands(presets: readonly PresetRef[],
                               run: (name: string) => void): Command[] {
  return presets.map(preset => ({
    id: `preset:${preset.name}`,
    title: `Open preset page ${preset.name}`,
    hint: preset.description,
    keywords: preset.description,
    run: () => run(preset.name)
  }));
}

function parseDecimalBigInt(value: string): bigint|null {
  if (!/^-?\d+$/.test(value)) return null;
  try {
    return BigInt(value);
  } catch {
    return null;
  }
}

// How far back an event is from the playback cursor, for the event command
// hint. Empty when there is no cursor to measure against.
export function relativeEventTime(eventNs: string,
                                  cursorNs: string|null|undefined): string {
  if (cursorNs == null) return '';
  const cursor = parseDecimalBigInt(cursorNs);
  const event = parseDecimalBigInt(eventNs);
  if (cursor === null || event === null) return '';
  const delta = Number(cursor - event);
  if (!Number.isFinite(delta)) return '';
  if (delta < 0) return '+' + duration(-delta);
  if (delta === 0) return 'now';
  return duration(delta) + ' ago';
}

// Newest first, capped so a long session's history stays a usable menu.
export function eventCommands(events: readonly RobotEvent[],
                              run: (t_ns: string) => void,
                              cursorNs?: string|null,
                              limit = 50): Command[] {
  return [...events]
      .sort((a, b) => {
        const ta = parseDecimalBigInt(a.t_ns);
        const tb = parseDecimalBigInt(b.t_ns);
        if (ta === null && tb === null) return 0;
        if (ta === null) return 1;
        if (tb === null) return -1;
        return ta < tb ? 1 : ta > tb ? -1 : 0;
      })
      .slice(0, limit)
      .map(event => ({
        id: `event:${event.id}`,
        title: `Seek to event ${event.title}`,
        hint: relativeEventTime(event.t_ns, cursorNs),
        keywords: `${event.title} ${event.category} ${event.channel ?? ''}`,
        run: () => run(event.t_ns)
      }));
}

export type TransportOptions = {
  mode: Mode;
  status: string;
  onConnect: () => void;
  onDemo: () => void;
  onLive: () => void;
  onPlayPause: () => void;
};
export function transportCommands(options: TransportOptions): Command[] {
  const playing = options.mode === 'REPLAY_PLAYING' ||
      options.mode === 'LIVE_STREAMING';
  return [
    {id: 'connect', title: 'Connect', hint: options.status, run: options.onConnect},
    {id: 'demo', title: 'Demo data', run: options.onDemo},
    {id: 'live', title: 'Go live', run: options.onLive},
    {id: 'play-pause', title: playing ? 'Pause' : 'Play',
     keywords: 'play pause', run: options.onPlayPause}
  ];
}

export function workspaceCommands(onImport: () => void, onExport: () => void,
                                  more?: {
                                    onReset: () => void;
                                    onReview: () => void;
                                    onImportLog: () => void;
                                  }): Command[] {
  const commands: Command[] = [
    {id: 'workspace:import', title: 'Import workspace', run: onImport},
    {id: 'workspace:export', title: 'Export workspace', run: onExport}
  ];
  if (more) {
    commands.push(
        {id: 'workspace:reset', title: 'Reset workspace…', run: more.onReset},
        {id: 'recording:open', title: 'Play back a saved match…',
         keywords: 'review session', run: more.onReview},
        {id: 'recording:import', title: 'Import .tlog file…',
         keywords: 'telemetry log', run: more.onImportLog});
  }
  return commands;
}

// Actions on the page shown and on the focused panel, which are otherwise only
// in the tab's menu and the panel's heading.
export type LayoutOptions = {
  pageTitle: string;
  canClosePage: boolean;
  panelTitle?: string;  // absent when the page has no panel to act on
  onRenamePage: () => void;
  onDuplicatePage: () => void;
  onClosePage: () => void;
  onSplit: (direction: 'row'|'column') => void;
  onClosePanel: () => void;
};
export function layoutCommands(options: LayoutOptions): Command[] {
  const {pageTitle, panelTitle} = options;
  const commands: Command[] = [];
  if (panelTitle !== undefined)
    commands.push(
        {id: 'panel-split:right', title: `Split panel ${panelTitle} right`,
         run: () => options.onSplit('row')},
        {id: 'panel-split:down', title: `Split panel ${panelTitle} down`,
         run: () => options.onSplit('column')},
        {id: 'panel-close', title: `Close panel ${panelTitle}`, keywords: 'remove',
         run: options.onClosePanel});
  commands.push(
      {id: 'page-rename', title: `Rename page ${pageTitle}`, run: options.onRenamePage},
      {id: 'page-duplicate', title: `Duplicate page ${pageTitle}`, keywords: 'copy',
       run: options.onDuplicatePage});
  if (options.canClosePage)
    commands.push({id: 'page-close', title: `Close page ${pageTitle}`,
                   keywords: 'remove', run: options.onClosePage});
  return commands;
}

export type ViewOptions = {
  maximized: boolean;
  undoLabel?: string;  // the edit undo would revert; absent when none
  redoLabel?: string;
  onMaximize: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onPreviousEvent: () => void;
  onNextEvent: () => void;
  onShortcuts: () => void;
};
export function viewCommands(options: ViewOptions): Command[] {
  const commands: Command[] = [];
  if (options.undoLabel !== undefined)
    commands.push({id: 'layout:undo', title: `Undo ${options.undoLabel}`,
                   hint: '⌘/Ctrl Z', keywords: 'layout', run: options.onUndo});
  if (options.redoLabel !== undefined)
    commands.push({id: 'layout:redo', title: `Redo ${options.redoLabel}`,
                   hint: '⌘/Ctrl ⇧ Z', keywords: 'layout', run: options.onRedo});
  commands.push(
      {id: 'view:maximize',
       title: options.maximized ? 'Restore panel' : 'Maximize panel',
       hint: 'M', keywords: 'fullscreen zoom', run: options.onMaximize},
      {id: 'event:previous', title: 'Previous event', hint: '[',
       run: options.onPreviousEvent},
      {id: 'event:next', title: 'Next event', hint: ']', run: options.onNextEvent},
      {id: 'help:shortcuts', title: 'Keyboard shortcuts', hint: '?',
       run: options.onShortcuts});
  return commands;
}

// One command per channel, titled by the channel's own name so a search for a
// signal finds it first. Hidden until something is typed: a robot has
// hundreds, and they would bury everything else.
export function channelCommands(channels: readonly {name: string; unit: string}[],
                                plotted: ReadonlySet<string>,
                                run: (channel: string) => void): Command[] {
  return channels.map(channel => ({
    id: `channel:${channel.name}`,
    title: channel.name,
    hint: plotted.has(channel.name) ? 'in plot' : 'add to plot',
    keywords: 'channel signal plot',
    searchOnly: true,
    run: () => run(channel.name)
  }));
}
