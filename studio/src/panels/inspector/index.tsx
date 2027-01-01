// The inspector: the old structured state tree, upgraded to a grouped,
// collapsible channel table. Rows are grouped by owner/role, each showing the
// value at the playback cursor (with the enum label when the channel declared
// labels), its unit, its age (since its newest reading, against the reading
// clock, marked STALE like every other panel), a 30 s sparkline for numeric
// channels, a direct "add to plot" action wired to the Plot panel (opening one
// if needed), and a secondary copy-name button.

import {useEffect, useMemo, useRef, useState} from 'react';

import {readingClock, sampleStale} from '../../data/freshness';
import {useThrottledLiveTick} from '../../data/hooks';
import type {ChannelInfo} from '../../data/types';
import {usePanelNavigation} from '../../layout/navigation';
import {channelDisplayName, channelLeaf, valueKind} from '../../ui/channel';
import {copyText} from '../../ui/clipboard';
import {FreshnessNotice} from '../../ui/FreshnessNotice';
import {duration, integer} from '../../ui/formatters';
import {EmptyState} from '../../ui/primitives';
import {Sparkline} from '../../ui/Sparkline';
import type {PanelDefinition} from '../types';
import {channelAge, type ChannelAge} from './staleness';
import './inspector.css';

export type InspectorConfig = Record<string, never>;

const defaultConfig: InspectorConfig = {};
const parseConfig = (_raw: unknown): InspectorConfig => ({});

// A numeric sample with precision that follows its magnitude: integers and
// counters print whole (with thousands separators), everything else prints
// just enough decimals with trailing zeros trimmed — never "1204.0000".
// An integer channel shows its exact decimal (`exact`), since its number is
// rounded past 2^53.
function formatValue(value: number, exact?: string): string {
  if (exact !== undefined) return integer(exact);
  // A non-finite reading is shown as what it is: NaN, Infinity, -Infinity.
  if (!Number.isFinite(value)) return String(value);
  if (Number.isInteger(value)) return integer(value);
  const abs = Math.abs(value);
  const places = abs >= 100 ? 1 : abs >= 10 ? 2 : abs >= 1 ? 3 :
                 abs >= 0.01 ? 5 : 6;
  return value.toFixed(places).replace(/0+$/, '').replace(/\.$/, '');
}

// The collapsible group key: `owner/role`, `owner`, or '(root)' when the name
// has no slash.
function groupKey(name: string): string {
  const slash = name.indexOf('/');
  if (slash <= 0) return '(root)';
  const second = name.indexOf('/', slash + 1);
  return second === -1 ? name.slice(0, slash) : name.slice(0, second);
}

const EMPTY = new Float64Array(0);
// Cap per-render sparkline series fan-out on large dictionaries so opening the
// Inspector never floods the review server or slices hundreds of off-screen
// live channels; scrolling or filtering brings visible rows into this budget.
export const MAX_RECORDED_SPARKLINE_CHANNELS = 64;
const SPARKLINE_WIDTH = 90;
const FEEDBACK_DURATION_MS = 1500;
const LIVE_UPDATE_INTERVAL_MS = 125;  // ~8 Hz live table/sparkline refresh
const ROW_HEIGHT_PX = 30;
const OVERSCAN_ROWS = 10;

type FlatRow =
    |{kind: 'group'; key: string; count: number; open: boolean}
    |{kind: 'channel'; channel: ChannelInfo};

function InspectorPanel() {
  const {source, version, playback, snapshot, dictionary} =
      useThrottledLiveTick(LIVE_UPDATE_INTERVAL_MS);
  const navigation = usePanelNavigation();
  const [filter, setFilter] = useState('');
  const [expanded, setExpanded] = useState<Set<string>>(() => new Set());
  const [searchCollapsed, setSearchCollapsed] = useState<Set<string>>(() => new Set());
  const [feedback, setFeedback] = useState<{
    channel: string;
    kind: 'added'|'copied'|'copy-failed';
  }|null>(null);
  const scrollRef = useRef<HTMLDivElement>(null);
  const [viewport, setViewport] = useState({top: 0, height: 0});
  const needle = filter.trim().toLowerCase();
  const isSearching = needle.length > 0;

  useEffect(() => {
    if (!feedback) return;
    const id = setTimeout(() => setFeedback(null), FEEDBACK_DURATION_MS);
    return () => clearTimeout(id);
  }, [feedback]);

  useEffect(() => {
    const el = scrollRef.current;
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

  const groups = useMemo(() => {
    const visible = needle ?
        dictionary.filter(
            c => c.name.toLowerCase().includes(needle) ||
                c.unit.toLowerCase().includes(needle)) :
        dictionary;
    const byKey = new Map<string, ChannelInfo[]>();
    for (const c of visible) {
      const key = groupKey(c.name);
      const list = byKey.get(key);
      if (list) list.push(c);
      else byKey.set(key, [c]);
    }
    return [...byKey.entries()]
        .sort((a, b) => {
          const ra = a[0] === '(root)', rb = b[0] === '(root)';
          if (ra !== rb) return ra ? 1 : -1;
          return a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0;
        })
        .map(([key, channels]) => ({
          key,
          channels: channels.slice().sort((a, b) => a.name.localeCompare(b.name))
        }));
  }, [dictionary, needle]);

  const isGroupOpen = (key: string) =>
      isSearching ? !searchCollapsed.has(key) : expanded.has(key);

  const rows = useMemo<FlatRow[]>(() => {
    const list: FlatRow[] = [];
    for (const g of groups) {
      const open = isSearching ? !searchCollapsed.has(g.key) : expanded.has(g.key);
      list.push({kind: 'group', key: g.key, count: g.channels.length, open});
      if (open) {
        for (const c of g.channels) list.push({kind: 'channel', channel: c});
      }
    }
    return list;
  }, [groups, isSearching, expanded, searchCollapsed]);

  const allExpanded = groups.length > 0 && groups.every(g => isGroupOpen(g.key));

  // Virtualize when measured in the browser; on SSR (height === 0) render all
  // rows so server-rendered tests see the full channel list.
  const virtualized = viewport.height > 0;
  const startIndex = virtualized ?
      Math.max(0, Math.floor(viewport.top / ROW_HEIGHT_PX) - OVERSCAN_ROWS) :
      0;
  const endIndex = virtualized ?
      Math.min(rows.length,
               Math.ceil((viewport.top + viewport.height) / ROW_HEIGHT_PX) +
                   OVERSCAN_ROWS) :
      rows.length;
  const visibleRows = useMemo(
      () => rows.slice(startIndex, endIndex), [rows, startIndex, endIndex]);
  const topPad = virtualized ? startIndex * ROW_HEIGHT_PX : 0;
  const bottomPad = virtualized ? (rows.length - endIndex) * ROW_HEIGHT_PX : 0;

  const sparklineNames = useMemo(() => {
    const names: string[] = [];
    const cap = source.kind === 'recorded' || virtualized ?
        MAX_RECORDED_SPARKLINE_CHANNELS :
        Infinity;
    for (const row of visibleRows) {
      if (row.kind !== 'channel') continue;
      if (row.channel.labels.length > 0) continue;
      if (names.length >= cap) return names;
      names.push(row.channel.name);
    }
    return names;
  }, [visibleRows, source.kind, virtualized]);

  const sparklineKey = sparklineNames.join('\u0000');
  const series30 = useMemo(
      () => source.series(sparklineNames, {seconds: 30}, playback.cursor_ns,
                          SPARKLINE_WIDTH),
      // eslint-disable-next-line react-hooks/exhaustive-deps
      [source, version, sparklineKey, playback.cursor_ns]);

  const toggleGroup = (key: string) => {
    if (isSearching) {
      setSearchCollapsed(prev => {
        const next = new Set(prev);
        if (next.has(key)) next.delete(key);
        else next.add(key);
        return next;
      });
      return;
    }
    setExpanded(prev => {
      const next = new Set(prev);
      if (next.has(key)) next.delete(key);
      else next.add(key);
      return next;
    });
  };

  const toggleAllGroups = () => {
    if (isSearching) {
      setSearchCollapsed(
          allExpanded ? new Set(groups.map(g => g.key)) : new Set());
      return;
    }
    setExpanded(allExpanded ? new Set() : new Set(groups.map(g => g.key)));
  };

  const addToPlot = (name: string) => {
    const status = navigation.plotChannel(name);
    if (status !== 'already_plotted') {
      setFeedback({channel: name, kind: 'added'});
    }
  };

  const copyName = (name: string) => {
    void copyText(name).then(
        ok => setFeedback({channel: name, kind: ok ? 'copied' : 'copy-failed'}));
  };

  const visibleCount = groups.reduce((n, g) => n + g.channels.length, 0);

  // Precompute live snapshot age once per render so rows present in the
  // current live snapshot skip per-channel BigInt binary searches.
  const liveSnapshotAge = useMemo<ChannelAge|null>(() => {
    if (source.kind !== 'live' || !snapshot) return null;
    const clock = readingClock(playback);
    if (clock === null) return {age_ns: null, stale: true};
    const age = BigInt(clock) - BigInt(snapshot.timestamp_ns);
    return {
      age_ns: age > 0n ? age.toString() : '0',
      stale: sampleStale(snapshot.timestamp_ns, clock)
    };
  }, [source.kind, snapshot, playback]);

  return <div className="inspector">
    <FreshnessNotice/>
    <div className="system-toolbar">
      <input aria-label="Search channels" className="search"
             placeholder="Search channels or units…" value={filter}
             onChange={e => {
               setFilter(e.target.value);
               setSearchCollapsed(new Set());
             }}/>
      <div className="inspector-toolbar-actions">
        <button type="button" className="inspector-toggle-all"
                disabled={groups.length === 0}
                onClick={toggleAllGroups}>
          {allExpanded ? 'Collapse all' : 'Expand all'}
        </button>
        <div className="system-counts">
          <span>{visibleCount} / {dictionary.length} channels</span>
        </div>
      </div>
    </div>
    <div className="inspector-groups" ref={scrollRef}
         onScroll={e => {
           const el = e.currentTarget;
           setViewport(prev =>
               prev.top === el.scrollTop && prev.height === el.clientHeight ?
                   prev :
                   {top: el.scrollTop, height: el.clientHeight});
         }}>
      {rows.length > 0 ? <table className="grid inspector-grid">
        <colgroup>
          <col/>
          <col className="col-value"/>
          <col className="col-age"/>
          <col className="col-spark"/>
          <col className="col-actions"/>
        </colgroup>
        <thead>
          <tr>
            <th>Channel</th>
            <th>Value</th>
            <th>Age</th>
            <th className="right cell-spark">30 s</th>
            <th className="right"></th>
          </tr>
        </thead>
        <tbody>
          {topPad > 0 && <tr className="virtual-spacer" aria-hidden="true">
            <td colSpan={5} style={{height: topPad}}/>
          </tr>}
          {visibleRows.map(row => {
            if (row.kind === 'group') {
              return <tr className="inspector-group-row" key={`g:${row.key}`}>
                <td colSpan={5}>
                  <button type="button" className="group-header" aria-expanded={row.open}
                          onClick={() => toggleGroup(row.key)}>
                    <span className="chevron">{row.open ? '▾' : '▸'}</span>
                    <span className="group-name">{row.key}</span>
                    <span className="group-count">{row.count}</span>
                  </button>
                </td>
              </tr>;
            }
            const c = row.channel;
            const inSnapshot = snapshot !== null &&
                Object.prototype.hasOwnProperty.call(snapshot.channels, c.name);
            const value = inSnapshot ? snapshot.channels[c.name] : undefined;
            const kind = valueKind(c, value);
            const age = inSnapshot && liveSnapshotAge !== null ?
                liveSnapshotAge :
                channelAge(source, c.name, playback);
            const values = series30.values[c.name] ?? EMPTY;
            const justAdded = feedback?.channel === c.name &&
                feedback.kind === 'added';
            const inPlot = navigation.plottedChannels.has(c.name);
            const copyState = feedback?.channel === c.name && feedback.kind !== 'added' ?
                feedback.kind : null;
            const display = channelDisplayName(c.name);
            const leaf = channelLeaf(c.name);
            const title = justAdded ?
                `Added ${c.name} to Plot` :
                inPlot ? `${c.name} is already in Plot` :
                         `Add ${c.name} to Plot`;
            return <tr className="inspector-channel-row" key={c.name}>
              <td title={c.name}><code className="split-name">
                {display !== leaf &&
                    <span className="split-name-path">{display.slice(0, -leaf.length)}</span>}
                <span className="split-name-leaf">{leaf}</span>
              </code></td>
              <td>{kind === 'boolean' ?
                  <span className={'pill ' + (value === 1 ? 'on' : 'off')}>
                    {value === undefined ? '—' : value === 1 ? 'on' : 'off'}
                  </span> :
                  <b>{value === undefined ? '—' :
                      kind === 'enum' && Number.isInteger(value) &&
                              value >= 0 && value < c.labels.length ?
                          c.labels[value] :
                          formatValue(value, snapshot?.exact?.[c.name])}</b>}
                {c.unit && <span className="inspector-unit"> {c.unit}</span>}</td>
              <td>{age === null ?
                  <span className="text-muted">—</span> :
                  <span className={age.stale ? 'text-warn' : undefined}>
                    {age.age_ns === null ? 'unknown' :
                     age.age_ns === '0' ? <span className="age-fresh">now</span> :
                     duration(age.age_ns)}
                    {age.stale && <em> · STALE</em>}
                  </span>}</td>
              <td className="right cell-spark">
                {c.labels.length === 0 &&
                    <Sparkline values={values} width={90} height={20}/>}
              </td>
              <td className="right">
                <span className="inspector-row-actions">
                  <button
                      type="button"
                      className={'add-plot' +
                          (justAdded || inPlot ? ' in-plot' : '')}
                      title={title}
                      aria-label={inPlot && !justAdded ?
                          `${c.name} is in plot` :
                          `Add ${c.name} to plot`}
                      onClick={() => addToPlot(c.name)}>
                    {justAdded || inPlot ? <>
                      <span aria-hidden="true">✓</span>
                      <span className="sr-only">{justAdded ? 'Added' : 'In plot'}</span>
                    </> : '+'}
                  </button>
                  <button
                      type="button"
                      className={'copy-channel' +
                          (copyState === 'copied' ? ' copied' : '')}
                      title={copyState === 'copy-failed' ?
                          'This browser refused the copy' : `Copy "${c.name}"`}
                      aria-label={`Copy ${c.name} channel name`}
                      onClick={() => copyName(c.name)}>
                    {copyState !== null ? <>
                           <span aria-hidden="true">{copyState === 'copied' ? '✓' : '!'}</span>
                           <span className="sr-only" role="status">
                             {copyState === 'copied' ? 'Copied' : 'Copy failed'}
                           </span>
                         </> :
                         <svg width="12" height="12" viewBox="0 0 16 16"
                              fill="none" stroke="currentColor"
                              strokeWidth="1.5" aria-hidden="true">
                           <rect x="5.5" y="5.5" width="7.5" height="7.5" rx="1"/>
                           <path d="M10.5 5.5V3.5a1 1 0 0 0-1-1H3.5a1 1 0 0 0-1 1v6a1 1 0 0 0 1 1h2"/>
                         </svg>}
                  </button>
                </span>
              </td>
            </tr>;
          })}
          {bottomPad > 0 && <tr className="virtual-spacer" aria-hidden="true">
            <td colSpan={5} style={{height: bottomPad}}/>
          </tr>}
        </tbody>
      </table> : <EmptyState>
        {dictionary.length ? 'No channel matches that filter.' :
                             'No channels yet. Connect to a robot bridge, or start demo data.'}
      </EmptyState>}
    </div>
  </div>;
}

export const inspectorPanel: PanelDefinition<InspectorConfig> = {
  id: 'inspector',
  title: 'Inspector',
  category: 'Data',
  description: 'Every channel, its value, unit, staleness and recent shape.',
  defaultConfig,
  parseConfig,
  component: InspectorPanel,
  recorded: true
};
