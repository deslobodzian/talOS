// The events panel: a newest-first timeline of the robot events the detectors
// read off the data. Filterable by severity, category and text; pinned to the
// newest event while `follow` is on; click a row to seek playback there.
//
// The list is virtualized (fixed row height, a window of rows around the
// scroll position), so a retained history of thousands of events stays smooth.
// All browser access -- scroll, resize -- happens in handlers and effects, so
// react-dom/server renders the list in tests.

import {useEffect, useMemo, useRef, useState} from 'react';

import {useActions, useEvents, usePlayback, useSourceKind} from '../../data/hooks';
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
import {CATEGORIES, SEVERITIES, filterEvents, formatRelative} from './filter';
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
  plottedChannels?: ReadonlySet<string>;
  onPlotChannel?: (channel: string) => PlotChannelStatus|void;
  hooks?: EventsPanelHooks;
};

export function EventsPanelView({
  config,
  setConfig,
  events,
  playback,
  actions,
  recorded,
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

  const filtered = useMemoHook(
      () => filterEvents(events, config),
      [events, config.severities, config.categories, config.text]);

  const counts = useMemoHook(() => {
    const c: Record<Severity, number> = {info: 0, warn: 0, error: 0};
    for (const event of events) c[event.severity]++;
    return c;
  }, [events]);

  const scrollRef = useRefHook<HTMLDivElement>(null);
  const [start, setStart] = useStateHook(0);
  const [viewport, setViewport] = useStateHook(SSR_VIEWPORT);
  const [plottedFeedback, setPlottedFeedback] = useStateHook<string|null>(null);

  const hasList = events.length > 0 && filtered.length > 0;
  const newestId = filtered.length ? filtered[0].id : null;
  const filterKey =
      `${config.severities.join(',')}|${config.categories.join(',')}|${config.text}`;

  // Keep the list pinned to the newest row while following.
  useEffectHook(() => {
    if (!config.follow) return;
    const el = scrollRef.current;
    if (el) el.scrollTop = 0;
    setStart(0);
  }, [config.follow, newestId]);

  // Reset the virtual window whenever the list unmounts or the filter criteria
  // change, so remounting at scrollTop = 0 cannot leave `start` pointing past
  // the visible viewport.
  useEffectHook(() => {
    const el = scrollRef.current;
    if (el) el.scrollTop = 0;
    setStart(0);
  }, [hasList, filterKey]);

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

  const plotChannel = (channel: string) => {
    const status = onPlotChannel?.(channel);
    if (status !== 'already_plotted') {
      setPlottedFeedback(channel);
    }
  };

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
      {recorded ? <span className="text-muted">Recorded timeline</span> :
        <button className={'follow' + (config.follow ? ' selected' : '')}
                onClick={() => setConfig({...config, follow: !config.follow})}>
          Follow live: {config.follow ? 'on' : 'off'}
        </button>}
    </div>

    <div className="events-filters">
      <div className="filter-group" role="group" aria-label="Severities">
        <span className="filter-label">Severity</span>
        {SEVERITIES.map(severity => <button key={severity}
            className={'chip sev-toggle sev-' + severity +
                (config.severities.includes(severity) ? ' selected' : '')}
            onClick={() => toggleSeverity(severity)}>
          {severity}
        </button>)}
      </div>
      <div className="filter-group" role="group" aria-label="Categories">
        <span className="filter-label">Category</span>
        {CATEGORIES.map(category => <button key={category}
            className={'chip' +
                (config.categories.includes(category) ? ' selected' : '')}
            onClick={() => toggleCategory(category)}>
          {category.replace('_', ' ')}
        </button>)}
      </div>
      <input className="search" aria-label="Filter events" placeholder="Filter…"
             value={config.text}
             onChange={e => setConfig({...config, text: e.target.value})}/>
    </div>

    {events.length === 0 ? <EmptyState>
      {recorded ?
        'No events recorded in this session.' :
        'No events yet. Connect to a robot bridge, or start demo data to watch the event timeline.'}
    </EmptyState> : filtered.length === 0 ? <EmptyState>
      No events match the current filters.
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
  const navigation = usePanelNavigation();
  return EventsPanelView({
    ...props,
    events,
    playback,
    actions,
    recorded: sourceKind === 'recorded',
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
