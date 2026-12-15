// The events panel: a newest-first timeline of the robot events the detectors
// read off the data. Filterable by severity, category and text; pinned to the
// newest event while `follow` is on; click a row to seek playback there.
//
// Compact chrome keeps search and active-filter summary in a single toolbar
// row with detailed severity/category chips inside an expandable drawer, so
// default desktop layouts fit >= 3 complete event rows without scrolling
// (Tickets #1, #8). Automatic scrolling is labelled "Follow newest" rather
// than claiming a live connection, and manual scroll positions are anchored
// when new events arrive.

import {useEffect, useMemo, useRef, useState} from 'react';

import {
  deriveSourceState,
  useActions,
  useEvents,
  usePlayback,
  useSourceKind,
  useSourceState,
  type SourceState
} from '../../data/hooks';
import type {
  EventCategory,
  PlaybackState,
  RobotEvent,
  Severity,
  StudioActions
} from '../../data/types';
import {type PlotChannelStatus, usePanelNavigation} from '../../layout/navigation';
import {timestamp} from '../../ui/formatters';
import {EmptyState} from '../../ui/primitives';
import type {PanelDefinition, PanelProps} from '../types';
import {
  CATEGORIES,
  SEVERITIES,
  filterEvents,
  formatRelative,
  summarizeEventFilters
} from './filter';
import './events.css';

export type EventsConfig = {
  severities: Severity[];
  categories: EventCategory[];
  text: string;
  follow: boolean;
};

const defaultConfig: EventsConfig = {
  severities: [...SEVERITIES],
  categories: [...CATEGORIES],
  text: '',
  follow: true
};

function parseConfig(raw: unknown): EventsConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> :
      {};
  return {
    severities: Array.isArray(obj.severities) ?
        obj.severities.filter((s): s is Severity => SEVERITIES.includes(s as Severity)) :
        [...SEVERITIES],
    categories: Array.isArray(obj.categories) ?
        obj.categories.filter(
            (c): c is EventCategory => CATEGORIES.includes(c as EventCategory)) :
        [...CATEGORIES],
    text: typeof obj.text === 'string' ? obj.text : '',
    follow: typeof obj.follow === 'boolean' ? obj.follow : true
  };
}

// Fixed row geometry drives the virtualization: every row is exactly this tall,
// so the visible window is a slice of the sorted list without measuring DOM.
const ROW_HEIGHT = 30;
const OVERSCAN = 8;
const SSR_VIEWPORT = 480;
const PLOT_FEEDBACK_MS = 1500;
const EMPTY_PLOTTED: ReadonlySet<string> = new Set<string>();

function EventRow({event, cursorNs, plottedFeedback, inPlot, onPlot, onSeek}: {
  event: RobotEvent;
  cursorNs: string|null;
  plottedFeedback: boolean;
  inPlot: boolean;
  onPlot: (channel: string) => void;
  onSeek: (t_ns: string) => void;
}) {
  const rel = formatRelative(event.t_ns, cursorNs);
  const channel = event.channel;
  const active = plottedFeedback || inPlot;
  const label = plottedFeedback ? 'added' : inPlot ? 'in plot' : 'plot';
  const title = plottedFeedback ? `Added ${channel} to Plot` :
                inPlot ? `${channel} is in Plot` :
                         `Add ${channel} to Plot`;
  return <div
      className={'event-row' + (rel.future ? ' future' : '')}
      title={timestamp(event.t_ns)}
      role="button"
      tabIndex={0}
      onClick={() => onSeek(event.t_ns)}
      onKeyDown={e => {
        if (e.key === 'Enter' || e.key === ' ') onSeek(event.t_ns);
      }}>
    <span className={'sev sev-' + event.severity} aria-label={event.severity}>
      <span className="sev-dot"/>
      {event.severity}
    </span>
    <time className="rel">{rel.label}</time>
    <span className="cat-chip">{event.category.replace('_', ' ')}</span>
    <span className="event-body">
      <span className="event-title">{event.title}</span>
      {event.detail && <span className="event-detail">{event.detail}</span>}
    </span>
    {channel && <button
        type="button"
        className={'plot-afford' + (active ? ' plotted' : '')}
        title={title}
        aria-label={inPlot && !plottedFeedback ? `${channel} is in plot` :
                                                 `Add ${channel} to plot`}
        onClick={e => {
          e.stopPropagation();
          onPlot(channel);
        }}>
      {label}
    </button>}
  </div>;
}

export type EventsPanelHooks = {
  useState: typeof useState;
  useRef: typeof useRef;
  useEffect: typeof useEffect;
  useMemo: typeof useMemo;
};

const REACT_HOOKS: EventsPanelHooks = {useState, useRef, useEffect, useMemo};

export type EventsPanelViewProps = PanelProps<EventsConfig> & {
  events: readonly RobotEvent[];
  playback: PlaybackState;
  actions: StudioActions;
  recorded: boolean;
  sourceState?: SourceState;
  plottedChannels?: ReadonlySet<string>;
  onPlotChannel?: (channel: string) => PlotChannelStatus|void;
  hooks?: EventsPanelHooks;
};

export function EventsPanelView({
  config,
  setConfig,
  instanceId,
  events,
  playback,
  actions,
  recorded,
  sourceState,
  plottedChannels = EMPTY_PLOTTED,
  onPlotChannel,
  hooks = REACT_HOOKS
}: EventsPanelViewProps) {
  const {
    useState: useStateHook,
    useRef: useRefHook,
    useEffect: useEffectHook,
    useMemo: useMemoHook
  } = hooks;

  const resolvedSource = useMemoHook(
      () => sourceState ?? deriveSourceState(playback, recorded ? 'recorded' : 'live'),
      [sourceState, playback, recorded]);

  const filtered = useMemoHook(
      () => filterEvents(events, config),
      [events, config.severities, config.categories, config.text]);

  const filterSummary = useMemoHook(
      () => summarizeEventFilters(config),
      [config.severities, config.categories, config.text]);

  const counts = useMemoHook(() => {
    const c: Record<Severity, number> = {info: 0, warn: 0, error: 0};
    for (const event of events) c[event.severity]++;
    return c;
  }, [events]);

  const scrollRef = useRefHook<HTMLDivElement>(null);
  const prevNewestIdRef = useRefHook<string|null>(null);
  const prevFilterKeyRef = useRefHook<string>('');
  const [start, setStart] = useStateHook(0);
  const [viewport, setViewport] = useStateHook(SSR_VIEWPORT);
  const [plottedFeedback, setPlottedFeedback] = useStateHook<string|null>(null);
  const [filtersOpen, setFiltersOpen] = useStateHook(false);

  const hasList = events.length > 0 && filtered.length > 0;
  const newestId = filtered.length ? filtered[0].id : null;
  const filterKey =
      `${config.severities.join(',')}|${config.categories.join(',')}|${config.text}`;
  const drawerId = `events-filters-${instanceId}`;

  // Pin to the newest row when `follow` is on; when `follow` is off and new
  // events prepend above the user's manual scroll position, offset scrollTop
  // so the visible rows stay anchored without jumping.
  useEffectHook(() => {
    const el = scrollRef.current;
    const filterChanged = prevFilterKeyRef.current !== filterKey;
    const prevNewestId = prevNewestIdRef.current;
    prevNewestIdRef.current = newestId;
    prevFilterKeyRef.current = filterKey;

    if (!hasList || filterChanged) {
      if (el) el.scrollTop = 0;
      setStart(0);
      return;
    }

    if (config.follow) {
      if (el) el.scrollTop = 0;
      setStart(0);
      return;
    }

    if (el && el.scrollTop > 0 && prevNewestId !== null && prevNewestId !== newestId) {
      const prepended = filtered.findIndex(e => e.id === prevNewestId);
      if (prepended > 0) {
        el.scrollTop += prepended * ROW_HEIGHT;
        const nextStart = Math.max(0, Math.floor(el.scrollTop / ROW_HEIGHT) - OVERSCAN);
        setStart(prev => (prev === nextStart ? prev : nextStart));
      }
    }
  }, [hasList, filterKey, config.follow, newestId]);

  // Measure the scroll viewport whenever the list container mounts (fixed
  // height per row means the window size is all that is needed).
  useEffectHook(() => {
    if (!hasList) return;
    const el = scrollRef.current;
    if (!el) return;
    const update = () => setViewport(el.clientHeight || SSR_VIEWPORT);
    update();
    if (typeof ResizeObserver !== 'undefined') {
      const ro = new ResizeObserver(update);
      ro.observe(el);
      return () => ro.disconnect();
    }
  }, [hasList]);

  // The "added" hint fades back to "in plot" / "plot" on its own.
  useEffectHook(() => {
    if (plottedFeedback == null) return;
    const id = setTimeout(() => setPlottedFeedback(null), PLOT_FEEDBACK_MS);
    return () => clearTimeout(id);
  }, [plottedFeedback]);

  const onScroll = () => {
    const el = scrollRef.current;
    if (!el) return;
    const s = Math.max(0, Math.floor(el.scrollTop / ROW_HEIGHT) - OVERSCAN);
    setStart(prev => (prev === s ? prev : s));
    // Scrolling away from the top unpins, matching "click a row turns follow
    // off": any manual move stops the list from yanking back to newest.
    if (config.follow && el.scrollTop > 4)
      setConfig({...config, follow: false});
  };

  const count = Math.ceil(viewport / ROW_HEIGHT) + OVERSCAN * 2;
  const effectiveStart = Math.min(start, Math.max(0, filtered.length - 1));
  const rows = filtered.slice(effectiveStart, effectiveStart + count);

  const toggleSeverity = (severity: Severity) => setConfig({
    ...config,
    severities: config.severities.includes(severity) ?
        config.severities.filter(s => s !== severity) :
        [...config.severities, severity]
  });

  const toggleCategory = (category: EventCategory) => setConfig({
    ...config,
    categories: config.categories.includes(category) ?
        config.categories.filter(c => c !== category) :
        [...config.categories, category]
  });

  const clearAllFilters = () => setConfig({
    ...config,
    severities: [...SEVERITIES],
    categories: [...CATEGORIES],
    text: ''
  });

  const plotChannel = (channel: string) => {
    const status = onPlotChannel?.(channel);
    if (status !== 'already_plotted') {
      setPlottedFeedback(channel);
    }
  };

  const noEventsDetail = recorded ?
      'No events recorded in this session.' :
      resolvedSource.isDisconnected ?
          'Connect to a robot bridge, start simulated Demo data, or open a recording.' :
      resolvedSource.isSimulated ?
          'Waiting for simulated events.' :
          'Waiting for incoming events.';

  return <div className="events-panel">
    <div className="events-header">
      <div className="sev-counts">
        {SEVERITIES.map(severity => <span key={severity}
            className={'sev-count sev-' + severity +
                (counts[severity] === 0 ? ' zero' : '')}>
          <span className="sev-dot"/>
          {severity} {counts[severity]}
        </span>)}
      </div>
      <div className="events-header-actions">
        {recorded ? <span className="text-muted events-source-note">Recorded timeline</span> :
          <button type="button"
                  className={'follow' + (config.follow && resolvedSource.hasData ? ' selected' : '')}
                  aria-pressed={config.follow}
                  onClick={() => setConfig({...config, follow: !config.follow})}>
            Follow newest: {config.follow ? 'on' : 'off'}
          </button>}
      </div>
    </div>

    <div className="events-toolbar">
      <input className="search" type="search" aria-label="Filter events"
             placeholder="Search events…"
             value={config.text}
             onChange={e => setConfig({...config, text: e.target.value})}/>
      <button type="button"
              className={'events-filter-toggle' + (filterSummary.active ? ' active' : '')}
              aria-expanded={filtersOpen}
              aria-controls={drawerId}
              onClick={() => setFiltersOpen(o => !o)}>
        <span>Filters</span>
        {filterSummary.active &&
          <span className="events-filter-summary" title={filterSummary.label}>
            {filterSummary.label}
          </span>}
        <span className="events-filter-caret" aria-hidden="true">
          {filtersOpen ? '▴' : '▾'}
        </span>
      </button>
      {filterSummary.active &&
        <button type="button" className="events-clear-btn" onClick={clearAllFilters}>
          Clear all
        </button>}
    </div>

    {filtersOpen && <div id={drawerId} className="events-filter-drawer">
      <div className="filter-group" role="group" aria-label="Severities">
        <span className="filter-label">Severity</span>
        {SEVERITIES.map(severity => <button key={severity} type="button"
            className={'chip sev-toggle sev-' + severity +
                (config.severities.includes(severity) ? ' selected' : '')}
            aria-pressed={config.severities.includes(severity)}
            onClick={() => toggleSeverity(severity)}>
          {severity}
        </button>)}
      </div>
      <div className="filter-group" role="group" aria-label="Categories">
        <span className="filter-label">Category</span>
        {CATEGORIES.map(category => <button key={category} type="button"
            className={'chip' +
                (config.categories.includes(category) ? ' selected' : '')}
            aria-pressed={config.categories.includes(category)}
            onClick={() => toggleCategory(category)}>
          {category.replace('_', ' ')}
        </button>)}
      </div>
      <div className="filter-drawer-footer">
        <span className="filter-match-count">
          Showing {filtered.length} of {events.length}
        </span>
        <button type="button" className="events-clear-btn"
                disabled={!filterSummary.active}
                onClick={clearAllFilters}>
          Clear all
        </button>
      </div>
    </div>}

    {events.length === 0 ? <EmptyState>
      <strong>No events received</strong>
      <span className="events-empty-sub">{noEventsDetail}</span>
    </EmptyState> : filtered.length === 0 ? <EmptyState>
      <strong>No matches</strong>
      <span className="events-empty-sub">
        None of the {events.length} events match the active filters ({filterSummary.label}).
      </span>
      <button type="button" className="events-clear-btn" onClick={clearAllFilters}>
        Clear all
      </button>
    </EmptyState> : <div className="events-scroll" ref={scrollRef}
          onScroll={onScroll}>
      <div className="events-spacer" style={{height: filtered.length * ROW_HEIGHT}}>
        {rows.map((event, i) => <div key={event.id} className="event-row-slot"
            style={{top: (effectiveStart + i) * ROW_HEIGHT}}>
          <EventRow event={event} cursorNs={playback.cursor_ns}
                    plottedFeedback={plottedFeedback === event.channel}
                    inPlot={Boolean(event.channel && plottedChannels.has(event.channel))}
                    onPlot={plotChannel}
                    onSeek={t => {
                      actions.seek(t);
                      setConfig({...config, follow: false});
                    }}/>
        </div>)}
      </div>
    </div>}
  </div>;
}

function EventsPanel(props: PanelProps<EventsConfig>) {
  const events = useEvents();
  const playback = usePlayback();
  const actions = useActions();
  const sourceKind = useSourceKind();
  const sourceState = useSourceState();
  const navigation = usePanelNavigation();
  return EventsPanelView({
    ...props,
    events,
    playback,
    actions,
    recorded: sourceKind === 'recorded',
    sourceState,
    plottedChannels: navigation.plottedChannels,
    onPlotChannel: navigation.plotChannel
  });
}

export const eventsPanel: PanelDefinition<EventsConfig> = {
  id: 'events',
  title: 'Events',
  category: 'Robot',
  description: 'A seekable timeline of robot events, filterable by severity, category and text.',
  defaultConfig,
  parseConfig,
  component: EventsPanel,
  recorded: true
};
