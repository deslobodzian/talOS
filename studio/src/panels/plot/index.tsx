// The plot panel: a uPlot chart over one or more channels, replacing both the
// old Signals tab and the user's graph tabs with one configurable panel type.
// Config is `{channels, windowSeconds, events}` (windowSeconds null = all
// history, events toggles severity-coloured event markers); `parseConfig`
// accepts the older `{channels, windowSeconds}` shape and any malformed value.
//
// Series are grouped by unit onto at most two y-axes (left/right), enum
// channels render as step lines with their labels as ticks, and the legend
// shows each series' value at the cursor. uPlot is created and torn down in
// effects; the render body only lays out the toolbar, the channel drawer and
// the plot container, so react-dom/server can render the empty panel in tests.
//
// From a recorded session the series is decimated to the plot's pixel width
// (rounded up to a bucket size, recorded.ts POINT_SIZES):
// each point is a bucket's last sample, and a bucket of more than one sample
// also draws its min..max range as a vertical bar in the series colour.

import {memo, useCallback, useEffect, useMemo, useRef, useState} from 'react';
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';

import {useActions, useEvents, useThrottledLiveTick} from '../../data/hooks';
import type {ChannelInfo, Mode, RobotEvent, Series} from '../../data/types';
import {channelDisplayName} from '../../ui/channel';
import {number} from '../../ui/formatters';
import {EmptyState} from '../../ui/primitives';
import type {PanelDefinition, PanelProps} from '../types';
import {assignYAxes, type PlotChannel} from './axes';
import {visibleIndices, type XRange} from './decimate';
import './plot.css';

export type PlotConfig = {
  channels: string[];
  windowSeconds: number|null;
  events: boolean;
  drawer?: boolean;  // false: the channel list starts closed
};

const defaultConfig: PlotConfig = {channels: [], windowSeconds: null, events: true};

function parseConfig(raw: unknown): PlotConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> :
      {};
  const channels = Array.isArray(obj.channels) ?
      obj.channels.filter((c): c is string => typeof c === 'string') :
      [];
  const ws = obj.windowSeconds;
  const windowSeconds =
      typeof ws === 'number' && Number.isFinite(ws) && ws > 0 ? ws : null;
  const events = obj.events !== false;
  return {channels, windowSeconds, events, ...(obj.drawer === false ? {drawer: false} : {})};
}

// Hues far enough apart that eight signals on one chart stay distinguishable.
const palette = [
  '#8cb8f5', '#ffbd69', '#48e1cf', '#b59bff',
  '#ff778b', '#c6e06a', '#f59be0', '#e8e1d3'
];
const colorOf = (index: number) => palette[index % palette.length];

// Wheel zoom: one 100-unit notch changes the visible span by about a fifth.
const WHEEL_ZOOM_PER_UNIT = 0.002;

const SEVERITY_COLOR: Record<string, string> = {
  info: '#4d5053',  // ordinary events stay behind the data
  warn: '#ffbd69',
  error: '#ff778b'
};

const WINDOWS: {label: string; value: number|null}[] = [
  {label: '10 s', value: 10},
  {label: '30 s', value: 30},
  {label: '2 min', value: 120},
  {label: 'All history', value: null}
];

function ownerOf(name: string): string {
  const i = name.indexOf('/');
  return i <= 0 ? '(root)' : name.slice(0, i);
}

// Thin vertical line per event, coloured by severity. Drawn from uPlot's
// `drawAxes` hook, which runs before the series, so a marker never cuts a line
// into pieces. Times are seconds since the series origin.
function drawEvents(u: uPlot, events: RobotEvent[], origin: bigint|null,
                    enabled: boolean) {
  if (!enabled || origin === null) return;
  const {min, max} = u.scales.x;
  if (min == null || max == null) return;
  const ctx = u.ctx;
  const {top, height} = u.bbox;
  for (const ev of events) {
    const sec = Number(BigInt(ev.t_ns) - origin) / 1e9;
    if (!Number.isFinite(sec) || sec < min || sec > max) continue;
    // Half a pixel in, so a 1 px line covers one pixel column, not two.
    const x = Math.floor(u.valToPos(sec, 'x', true)) + 0.5;
    ctx.strokeStyle = SEVERITY_COLOR[ev.severity] ?? '#989b9e';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, top + height);
    ctx.stroke();
  }
}

// The min..max envelope of every decimated bucket that held more than one
// sample. The live store's series carries no envelope, so nothing is drawn.
function drawEnvelope(u: uPlot, series: Series, ordered: string[],
                      scaleOf: Map<string, string>) {
  if (!series.min || !series.max || !series.count) return;
  const ctx = u.ctx;
  const {left, top, width, height} = u.bbox;
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, width, height);
  ctx.clip();
  ctx.globalAlpha = 0.35;
  ctx.lineWidth = Math.max(1, globalThis.devicePixelRatio ?? 1);
  ordered.forEach((name, k) => {
    const min = series.min![name], max = series.max![name], count = series.count![name];
    if (!min || !max || !count) return;
    const scale = scaleOf.get(name) ?? 'y';
    ctx.strokeStyle = colorOf(k);
    ctx.beginPath();
    for (let j = 0; j < count.length; j++) {
      if (count[j] < 2 || !Number.isFinite(min[j]) || !Number.isFinite(max[j])) continue;
      const x = u.valToPos(series.times[j], 'x', true);
      ctx.moveTo(x, u.valToPos(min[j], scale, true));
      ctx.lineTo(x, u.valToPos(max[j], scale, true));
    }
    ctx.stroke();
  });
  ctx.restore();
}

const DRAWER_ROW_HEIGHT_PX = 22;
const DRAWER_OVERSCAN_ROWS = 12;
const PLOT_LIVE_UPDATE_INTERVAL_MS = 50;  // ~20 Hz live chart updates

type DrawerRow =
    |{kind: 'header'; owner: string}
    |{kind: 'channel'; channel: ChannelInfo};

const ChannelDrawer = memo(function ChannelDrawer({channels, selected, onToggle}: {
  channels: ChannelInfo[];
  selected: string[];
  onToggle: (name: string) => void;
}) {
  const [query, setQuery] = useState('');
  const listRef = useRef<HTMLDivElement>(null);
  const [viewport, setViewport] = useState({top: 0, height: 0});
  const needle = query.trim().toLowerCase();

  useEffect(() => {
    const el = listRef.current;
    if (!el) return;
    const measure = () => {
      setViewport(prev =>
          prev.height === el.clientHeight && prev.top === el.scrollTop ?
              prev :
              {top: el.scrollTop, height: el.clientHeight});
    };
    measure();
    if (typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(measure);
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const selectedSet = useMemo(() => new Set(selected), [selected]);

  const rows = useMemo<DrawerRow[]>(() => {
    const visible = needle ?
        channels.filter(
            c => c.name.toLowerCase().includes(needle) ||
                c.unit.toLowerCase().includes(needle)) :
        channels;
    const byOwner = new Map<string, ChannelInfo[]>();
    for (const c of visible) {
      const owner = ownerOf(c.name);
      const list = byOwner.get(owner);
      if (list) list.push(c);
      else byOwner.set(owner, [c]);
    }
    const groups = [...byOwner.entries()]
        .sort((a, b) => {
          const ra = a[0] === '(root)', rb = b[0] === '(root)';
          if (ra !== rb) return ra ? 1 : -1;
          return a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0;
        })
        .map(([owner, list]) => ({
          owner,
          channels: list.slice().sort(
              (a, b) => a.name.localeCompare(b.name))
        }));
    const flat: DrawerRow[] = [];
    for (const g of groups) {
      flat.push({kind: 'header', owner: g.owner});
      for (const c of g.channels) flat.push({kind: 'channel', channel: c});
    }
    return flat;
  }, [channels, needle]);

  const virtualized = viewport.height > 0;
  const startIdx = virtualized ?
      Math.max(0, Math.floor(viewport.top / DRAWER_ROW_HEIGHT_PX) - DRAWER_OVERSCAN_ROWS) :
      0;
  const endIdx = virtualized ?
      Math.min(rows.length,
               Math.ceil((viewport.top + viewport.height) / DRAWER_ROW_HEIGHT_PX) +
                   DRAWER_OVERSCAN_ROWS) :
      rows.length;
  const topPad = virtualized ? startIdx * DRAWER_ROW_HEIGHT_PX : 0;
  const bottomPad = virtualized ? (rows.length - endIdx) * DRAWER_ROW_HEIGHT_PX : 0;

  return <aside className="channel-drawer">
    <input aria-label="Search channels" className="search"
           placeholder="Search channels…" value={query}
           onChange={e => setQuery(e.target.value)}/>
    <div className="channel-drawer-list" ref={listRef}
         onScroll={e => {
           const el = e.currentTarget;
           setViewport(prev =>
               prev.top === el.scrollTop && prev.height === el.clientHeight ?
                   prev :
                   {top: el.scrollTop, height: el.clientHeight});
         }}>
      {rows.length > 0 ? <>
        {topPad > 0 && <div style={{height: topPad}} aria-hidden="true"/>}
        {rows.slice(startIdx, endIdx).map(row => {
          if (row.kind === 'header') {
            return <h4 className="channel-drawer-header" key={`h:${row.owner}`}>
              {row.owner}
            </h4>;
          }
          const c = row.channel;
          const isSelected = selectedSet.has(c.name);
          return <label key={c.name}
              className={'channel-drawer-row' + (isSelected ? ' selected' : '')}
              title={c.name}>
            <input type="checkbox" checked={isSelected}
                   onChange={() => onToggle(c.name)}/>
            <span className="channel-name">{channelDisplayName(c.name)}</span>
            {c.unit && <em>{c.unit}</em>}
          </label>;
        })}
        {bottomPad > 0 && <div style={{height: bottomPad}} aria-hidden="true"/>}
      </> : <span className="channel-drawer-empty">
        {channels.length ? 'No channels match.' : 'No channels yet.'}
      </span>}
    </div>
  </aside>;
});

// Convert a Float64Array y-series column for uPlot: uPlot 1.6 only breaks
// lines on `null` and ignores nullish (`null`/`undefined`) in `getMinMax`,
// whereas `NaN`/`±Infinity` pass `!= null`, drawing across breaks and
// poisoning `[min, max]` to `[NaN, NaN]` when a series starts with `NaN`.
// When `count` is provided (recorded decimated series), rows with `count[i] === 0`
// are alignment placeholders for another channel's bucket timestamp and map to
// `undefined` so uPlot skips them in `getMinMax` while drawing through them.
export function plotColumn(col: Float64Array): (number | null)[];
export function plotColumn(
    col: Float64Array, count: Uint32Array | undefined): (number | null | undefined)[];
export function plotColumn(
    col: Float64Array, count?: Uint32Array): (number | null | undefined)[] {
  const out = new Array<number | null | undefined>(col.length);
  for (let i = 0; i < col.length; i++) {
    const v = col[i];
    if (Number.isFinite(v)) out[i] = v;
    else if (count && i < count.length && count[i] === 0) out[i] = undefined;
    else out[i] = null;
  }
  return out;
}

export function plotData(
    series: Series,
    ordered: string[],
    maxPoints?: number,
    view?: XRange): [number[], ...(number | null | undefined)[][]] {
  const rawTimes = series.times;
  // Thin large live series to pixel resolution over the visible range.
  // Recorded series are already bucketed.
  const cols = ordered.map(name => series.values[name] ?? new Float64Array(0));
  const indices = !series.count && maxPoints !== undefined && maxPoints >= 100 &&
      ordered.length > 0 ? visibleIndices(rawTimes, cols, maxPoints, view) : null;
  if (indices) {
    const times = new Array<number>(indices.length);
    for (let i = 0; i < indices.length; i++) times[i] = rawTimes[indices[i]];
    const values = cols.map(col => {
      const out = new Array<number | null>(indices.length);
      for (let i = 0; i < indices.length; i++) {
        const v = col[indices[i]];
        out[i] = Number.isFinite(v) ? v : null;
      }
      return out;
    });
    return [times, ...values];
  }
  const times = Array.from(rawTimes);
  const values = ordered.map(
      name => plotColumn(series.values[name] ?? new Float64Array(0),
                         series.count?.[name]));
  return [times, ...values];
}

// Convert a plot cursor's x-axis sample (seconds since `origin`) to an exact
// nanosecond timestamp, or null when the cursor has no finite sample.
export function cursorTimestampNs(
    times: ArrayLike<number | null | undefined> | undefined,
    index: number | null | undefined,
    origin: bigint | null): bigint | null {
  if (index == null || origin === null || !times) return null;
  const sample = times[index];
  if (typeof sample !== 'number' || !Number.isFinite(sample)) return null;
  const ns = Math.round(sample * 1e9);
  if (!Number.isFinite(ns)) return null;
  return origin + BigInt(ns);
}

// Decide whether uPlot must recompute axis scales on `setData(data, resetScales)`.
// Preserves a paused user zoom whose viewport lies within `[times[0], times[last]]`,
// while resetting when scales are uninitialized, playback is advancing, the window
// or channel set changed, the series is empty, or the data range shifted out from
// under the current x-scale. `userZoomed` marks a range the user dragged or
// wheeled to, which playback does not reset either.
export function shouldResetPlotScales(params: {
  windowChanged: boolean;
  mode: Mode;
  times: ArrayLike<number>;
  xScale: {min?: number | null; max?: number | null} | undefined;
  userZoomed?: boolean;
}): boolean {
  const {windowChanged, mode, times, xScale, userZoomed = false} = params;
  if (windowChanged || times.length === 0) return true;
  if (mode !== 'PAUSED' && !userZoomed) return true;
  const min = xScale?.min;
  const max = xScale?.max;
  if (min == null || max == null || !Number.isFinite(min) || !Number.isFinite(max))
    return true;
  const first = times[0];
  const last = times[times.length - 1];
  // A range the user chose holds while any of it is still in the data, live or
  // scrubbing; the retained history can move past it entirely.
  if (userZoomed) return !(first < max && last > min);
  return !(first <= min && last >= max);
}

function PlotPanel({config, setConfig}: PanelProps<PlotConfig>) {
  const {source, version, playback, dictionary} =
      useThrottledLiveTick(PLOT_LIVE_UPDATE_INTERVAL_MS);
  const actions = useActions();
  const events = useEvents();
  // The plot's width in CSS pixels: a recorded source's bucket count and the
  // decimation target for long live histories.
  const [points, setPoints] = useState<number|undefined>(undefined);
  const keys = config.channels;
  const keySig = keys.join('\u0000');
  // The zoomed range, in seconds since the series origin; null shows it all.
  const [view, setView] = useState<XRange|null>(null);
  // A recorded source thins its own data over the whole window, so a zoomed plot
  // asks for proportionally more of it.
  const [recordedZoom, setRecordedZoom] = useState(1);
  const wanted = points === undefined ? undefined : points * recordedZoom;
  const series = useMemo(
      () => source.series(
          keys,
          config.windowSeconds === null ? 'all' : {seconds: config.windowSeconds},
          playback.cursor_ns,
          wanted),
      // eslint-disable-next-line react-hooks/exhaustive-deps
      [source, version, keySig, config.windowSeconds, playback.cursor_ns, wanted]);
  const seriesRef = useRef<Series>(series);
  seriesRef.current = series;

  const [drawerOpen, setDrawerOpen] = useState(config.drawer !== false);

  const root = useRef<HTMLDivElement>(null);
  const chart = useRef<uPlot|null>(null);
  const latest = useRef({seek: actions.seek});
  latest.current.seek = actions.seek;
  const originRef = useRef<bigint|null>(null);
  const anchor = useRef<bigint|null>(null);
  const eventsRef = useRef<RobotEvent[]>(events);
  eventsRef.current = events;
  const enabledRef = useRef(config.events);
  enabledRef.current = config.events;
  const [delta, setDelta] = useState<number|null>(null);
  const [zoomed, setZoomedState] = useState(false);
  const zoomedRef = useRef(false);
  const setZoomed = useCallback((value: boolean) => {
    zoomedRef.current = value;
    // uPlot applies a new range in a microtask of its own. Rendering before
    // that would redraw the old range and lose the zoom, so wait past it.
    setTimeout(() => {
      setZoomedState(zoomedRef.current);
      const x = chart.current?.scales.x;
      setView(prev => {
        if (!zoomedRef.current || x?.min == null || x.max == null) return null;
        return prev?.min === x.min && prev.max === x.max ? prev : {min: x.min, max: x.max};
      });
    });
  }, []);

  const info = useMemo(() => {
    const m = new Map<string, ChannelInfo>();
    for (const c of dictionary) m.set(c.name, c);
    return m;
  }, [dictionary]);

  // A signature of everything the chart config depends on: the channel set and
  // each channel's unit and labels. When it changes the chart is rebuilt.
  const channelSig = useMemo(
      () => keys.map(k => {
        const c = info.get(k);
        return `${k}\u0001${c?.unit ?? ''}\u0001${(c?.labels ?? []).join('\u0002')}`;
      }).join('\u0000'),
      [keySig, info]);
  const prevWindowRef = useRef<number|null>(config.windowSeconds);
  const prevChannelSigRef = useRef<string>(channelSig);
  const prevSeriesRef = useRef<Series|null>(null);
  const prevViewRef = useRef<XRange|null>(null);

  const axes = useMemo(() => {
    const plotChannels: PlotChannel[] = keys.map(k => ({
      name: k,
      unit: info.get(k)?.unit ?? '',
      labels: info.get(k)?.labels ?? []
    }));
    return assignYAxes(plotChannels);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [channelSig]);

  const ordered = useMemo(() => axes.flatMap(a => a.channels), [axes]);
  const scaleOf = useMemo(() => {
    const m = new Map<string, string>();
    for (const a of axes) for (const ch of a.channels) m.set(ch, a.scale);
    return m;
  }, [axes]);
  const orderedRef = useRef({ordered, scaleOf});
  orderedRef.current = {ordered, scaleOf};

  const configRef = useRef({config, setConfig});
  configRef.current = {config, setConfig};
  const toggle = useCallback((name: string) => {
    const {config: cur, setConfig: update} = configRef.current;
    const curKeys = cur.channels;
    update({
      ...cur,
      channels: curKeys.includes(name) ?
          curKeys.filter(k => k !== name) :
          [...curKeys, name]
    });
  }, []);

  const setWindow = (value: number|null) =>
      setConfig({...config, windowSeconds: value});

  const setEvents = (on: boolean) => setConfig({...config, events: on});

  // Build (or rebuild) the chart when the channel set, units or labels change.
  useEffect(() => {
    if (!root.current) return;
    const container = root.current;
    const leftAxis = axes.find(a => a.scale === 'y');
    const rightAxis = axes.find(a => a.scale === 'y2');
    const plot = new uPlot(
        {
          width: Math.max(200, container.clientWidth - 24),
          height: Math.max(160, container.clientHeight - 12),
          legend: {show: true, live: true},
          cursor: {sync: {key: 'telemetry'}},
          scales: {
            x: {time: false, auto: true},
            y: leftAxis?.labels ?
                {auto: false,
                 range: [0, Math.max(0, leftAxis.labels.length - 1)] as [number, number]} :
                {auto: true},
            y2: rightAxis?.labels ?
                {auto: false,
                 range: [0, Math.max(0, rightAxis.labels.length - 1)] as [number, number]} :
                {auto: true}
          },
          axes: [
            {stroke: '#989b9e', grid: {stroke: '#2a2c2f'}},
            {scale: 'y', side: 3, stroke: '#989b9e', grid: {stroke: '#2a2c2f'},
             label: leftAxis?.label ?? '',
             ...(leftAxis?.labels ? {values: enumValues(leftAxis.labels)} : {})},
            ...(rightAxis ?
                    [{scale: 'y2', side: 1, stroke: '#989b9e',
                      grid: {stroke: '#2a2c2f'},
                      label: rightAxis.label,
                      ...(rightAxis.labels ?
                              {values: enumValues(rightAxis.labels)} :
                              {})}] :
                    [])
          ],
          series: [
            {},
            ...ordered.map((name, i) => {
              const c = info.get(name);
              const isEnum = (c?.labels?.length ?? 0) > 0;
              return {
                label: channelDisplayName(name),
                scale: scaleOf.get(name) ?? 'y',
                stroke: colorOf(i),
                width: 1.5,
                ...(isEnum ? {paths: uPlot.paths.stepped?.({align: 1})} : {}),
                value: (self: uPlot, raw: number) => {
                  if (raw == null) return '—';
                  if (isEnum) {
                    const labels = c!.labels;
                    const n = Math.round(raw);
                    return n >= 0 && n < labels.length ? labels[n] : String(raw);
                  }
                  return number(raw) + (c?.unit ? ` ${c.unit}` : '');
                }
              };
            })
          ],
          hooks: {
            setCursor: [u => {
              if (anchor.current == null) return;
              const t = cursorTimestampNs(u.data[0], u.cursor.idx, originRef.current);
              if (t !== null) setDelta(Number(t - anchor.current) / 1e9);
            }],
            // Every change of a zoomed range, by drag, wheel or pan.
            setScale: [(_u, key) => { if (key === 'x' && zoomedRef.current) setZoomed(true); }],
            setSelect: [u => { if (u.select.width > 0) setZoomed(true); }],
            draw: [u => {
              drawEnvelope(u, seriesRef.current, orderedRef.current.ordered,
                           orderedRef.current.scaleOf);
            }],
            drawAxes: [u => {
              drawEvents(u, eventsRef.current, originRef.current, enabledRef.current);
            }]
          }
        },
        [[], ...ordered.map(() => [])], container);
    chart.current = plot;
    // uPlot's height leaves out its legend, which would be cut off below.
    const fit = () => {
      const legend = container.querySelector<HTMLElement>('.u-legend')?.offsetHeight ?? 0;
      plot.setSize({
        width: Math.max(200, container.clientWidth - 24),
        height: Math.max(160, container.clientHeight - 12 - legend)
      });
    };

    const click = () => {
      setZoomed(false);  // uPlot's own double-click restores the full range
      const t = cursorTimestampNs(plot.data[0], plot.cursor.idx, originRef.current);
      if (t !== null) {
        anchor.current = t;
        latest.current.seek(t.toString());
      }
    };
    container.addEventListener('dblclick', click);

    // Shift+wheel pans; Ctrl/⌘+wheel (and a trackpad pinch, which reports
    // ctrlKey) zooms about the pointer. A bare wheel is left to the page.
    const pan = (e: WheelEvent) => {
      const zoom = e.ctrlKey || e.metaKey;
      if (!e.shiftKey && !zoom) return;
      e.preventDefault();
      const {min, max} = plot.scales.x;
      if (min == null || max == null) return;
      setZoomed(true);
      if (zoom) {
        const left = e.clientX - plot.over.getBoundingClientRect().left;
        const center = Math.max(min, Math.min(max, plot.posToVal(left, 'x')));
        const factor = Math.exp(e.deltaY * WHEEL_ZOOM_PER_UNIT);
        plot.setScale('x', {
          min: center - (center - min) * factor,
          max: center + (max - center) * factor
        });
        return;
      }
      const offset = (max - min) * (e.deltaY || e.deltaX) / 1000;
      plot.setScale('x', {min: min + offset, max: max + offset});
    };
    container.addEventListener('wheel', pan, {passive: false});

    const resize = new ResizeObserver(() => {
      fit();
      setPoints(Math.max(200, container.clientWidth - 24));
    });
    resize.observe(container);
    fit();
    setPoints(Math.max(200, container.clientWidth - 24));

    return () => {
      resize.disconnect();
      container.removeEventListener('dblclick', click);
      container.removeEventListener('wheel', pan);
      plot.destroy();
      chart.current = null;
      setZoomed(false);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [channelSig]);

  // Feed the chart when the retained series (or the cursor) moves.
  useEffect(() => {
    const plot = chart.current;
    if (!plot) return;
    const windowChanged = prevWindowRef.current !== config.windowSeconds ||
        prevChannelSigRef.current !== channelSig;
    const seriesChanged = prevSeriesRef.current !== series || prevViewRef.current !== view;
    prevWindowRef.current = config.windowSeconds;
    prevChannelSigRef.current = channelSig;
    prevSeriesRef.current = series;
    prevViewRef.current = view;
    if (ordered.length === 0) {
      plot.setData([[], ...ordered.map(() => [])]);
      originRef.current = null;
      anchor.current = null;
      return;
    }
    originRef.current = BigInt(series.t0_ns);
    const data = plotData(series, ordered, points, view ?? undefined);
    const times = data[0];
    const resetScales = shouldResetPlotScales({
      windowChanged,
      mode: playback.mode,
      times,
      xScale: plot.scales.x,
      userZoomed: zoomedRef.current
    });
    if (resetScales && zoomedRef.current) setZoomed(false);
    plot.setData(data, resetScales);
    if (!resetScales && seriesChanged) plot.redraw();
    if (windowChanged && config.windowSeconds !== null && times.length > 0 &&
        times[0] < times[times.length - 1])
      plot.setScale('x', {min: times[0], max: times[times.length - 1]});
    if (times.length > 0 && playback.cursor_ns && playback.mode !== 'LIVE_STREAMING') {
      const left = plot.valToPos(
          Number(BigInt(playback.cursor_ns) - BigInt(series.t0_ns)) / 1e9, 'x');
      if (Number.isFinite(left)) plot.setCursor({left, top: 0});
    }
  }, [series, channelSig, config.windowSeconds, playback.cursor_ns, playback.mode, ordered,
      points, view]);

  useEffect(() => {
    const times = seriesRef.current.times;
    const span = times.length > 1 ? times[times.length - 1] - times[0] : 0;
    // Powers of two, so a pan or a small zoom step asks for nothing new.
    setRecordedZoom(source.kind === 'recorded' && view && span > 0 ?
        2 ** Math.max(0, Math.ceil(Math.log2(span / (view.max - view.min)))) : 1);
  }, [source, view]);

  // Redraw when events arrive or the marker toggle flips, without rebuilding.
  useEffect(() => {
    // Before its first data the chart has no scale, and drawing its axes throws.
    // Nothing is lost: that data draws the events too.
    if (chart.current?.scales.x.min != null) chart.current.redraw();
  }, [events, config.events]);

  const resetZoom = () => {
    setZoomed(false);
    const times = chart.current?.data[0];
    if (times && times.length > 1)
      chart.current?.setScale('x', {min: times[0], max: times[times.length - 1]});
  };

  return <div className="plot-panel">
    <div className="plot-toolbar">
      <button className={'drawer-toggle' + (drawerOpen ? ' active' : '')}
              aria-label="Toggle channel drawer" aria-expanded={drawerOpen}
              onClick={() => setDrawerOpen(o => !o)}>
        Channels
      </button>
      <label>
        Window
        <select aria-label="Plot window" value={
            config.windowSeconds === null ? 'all' : String(config.windowSeconds)}
          onChange={e => setWindow(
              e.target.value === 'all' ? null : Number(e.target.value))}>
          {WINDOWS.map(w => <option key={w.label}
              value={w.value === null ? 'all' : String(w.value)}>
            {w.label}
          </option>)}
          {config.windowSeconds !== null &&
           !WINDOWS.some(w => w.value === config.windowSeconds) &&
           <option value={String(config.windowSeconds)}>{config.windowSeconds} s</option>}
        </select>
      </label>
      <label className="events-toggle">
        <input type="checkbox" checked={config.events}
               onChange={e => setEvents(e.target.checked)}/>
        Events
      </label>
      {zoomed && <button type="button" onClick={resetZoom}>Reset zoom</button>}
      <span className="spacer"/>
      <span>{keys.length} channel{keys.length === 1 ? '' : 's'}</span>
      {keys.length > 0 && <button type="button"
          onClick={() => setConfig({...config, channels: []})}>Clear</button>}
    </div>
    {keys.length > 0 && <ul className="plot-chips" aria-label="Plotted channels">
      {ordered.map((name, i) => <li key={name} title={name}>
        <span className="plot-chip-swatch" style={{background: colorOf(i)}} aria-hidden="true"/>
        <span className="channel-name">{channelDisplayName(name)}</span>
        <button type="button" aria-label={`Remove ${name} from plot`}
                onClick={() => toggle(name)}>×</button>
      </li>)}
    </ul>}
    <div className="plot-body">
      {drawerOpen &&
          <ChannelDrawer channels={dictionary} selected={keys} onToggle={toggle}/>}
      {keys.length === 0 ?
          <div className="panel-empty">
            <EmptyState>
              {drawerOpen ? 'Select channels from the drawer, or search.' : 'Press Channels to pick something to plot.'}
            </EmptyState>
          </div> :
          <div className="plot" ref={root}/>}
    </div>
    <div className="panel-footer">
      Drag or Ctrl/⌘+wheel to zoom · Shift+wheel to pan · Double-click to seek
      <span>Δt {delta == null ? '—' : number(delta) + ' s'}</span>
    </div>
  </div>;
}

// Map an enum axis's integer splits to their labels.
function enumValues(labels: string[]) {
  return (_self: uPlot, splits: number[]) =>
      splits.map(s => {
        const i = Math.round(s);
        return i >= 0 && i < labels.length ? labels[i] : '';
      });
}

export const plotPanel: PanelDefinition<PlotConfig> = {
  id: 'plot',
  title: 'Plot',
  category: 'Data',
  description: 'Plot channels over time, with a cursor that follows playback.',
  defaultConfig,
  parseConfig,
  component: PlotPanel,
  recorded: true
};
