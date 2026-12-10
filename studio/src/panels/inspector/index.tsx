// The inspector: the old structured state tree, upgraded to a grouped,
// collapsible channel table. Rows are grouped by owner/role, each showing the
// value at the playback cursor (with the enum label when the channel declared
// labels), its unit, its age (since its newest reading, against the reading
// clock, marked STALE like every other panel), a 30 s sparkline for numeric
// channels, a direct "add to plot" action wired to the Plot panel (opening one
// if needed), and a secondary copy-name button.

import {useEffect, useMemo, useState} from 'react';

import {
  useDictionary,
  usePlayback,
  useSeries,
  useSnapshot,
  useSource,
  useSourceVersion
} from '../../data/hooks';
import type {ChannelInfo} from '../../data/types';
import {usePanelNavigation} from '../../layout/navigation';
import {channelDisplayName} from '../../ui/channel';
import {FreshnessNotice} from '../../ui/FreshnessNotice';
import {duration, integer} from '../../ui/formatters';
import {EmptyState} from '../../ui/primitives';
import {Sparkline} from '../../ui/Sparkline';
import type {PanelDefinition} from '../types';
import {channelAge} from './staleness';
import './inspector.css';

export type InspectorConfig = Record<string, never>;

const defaultConfig: InspectorConfig = {};
const parseConfig = (_raw: unknown): InspectorConfig => ({});

type Kind = 'boolean' | 'enum' | 'numeric';

// Classify one channel for rendering. Enum channels declare labels; a boolean
// is a unitless, label-less channel whose value is exactly 0 or 1 (the wire's
// spelling); everything else is numeric. The same rule the subsystems panel
// uses.
function kindOf(info: ChannelInfo, value: number|undefined): Kind {
  if (info.labels.length > 0) return 'enum';
  if (!info.unit && (value === 0 || value === 1)) return 'boolean';
  return 'numeric';
}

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
// Cap per-render sparkline series fan-out on large recorded dictionaries so
// opening the Inspector never floods the review server; collapsing groups or
// filtering brings any group's sparklines into this budget.
export const MAX_RECORDED_SPARKLINE_CHANNELS = 64;
const SPARKLINE_WIDTH = 90;
const FEEDBACK_DURATION_MS = 1500;

function InspectorPanel() {
  const source = useSource();
  useSourceVersion();
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const playback = usePlayback();
  const navigation = usePanelNavigation();
  const [filter, setFilter] = useState('');
  const [collapsed, setCollapsed] = useState<Set<string>>(new Set());
  const [feedback, setFeedback] = useState<{
    channel: string;
    kind: 'added'|'copied';
  }|null>(null);
  const needle = filter.trim().toLowerCase();

  useEffect(() => {
    if (!feedback) return;
    const id = setTimeout(() => setFeedback(null), FEEDBACK_DURATION_MS);
    return () => clearTimeout(id);
  }, [feedback]);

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

  const sparklineNames = useMemo(() => {
    const names: string[] = [];
    const cap = source.kind === 'recorded' ? MAX_RECORDED_SPARKLINE_CHANNELS : Infinity;
    for (const g of groups) {
      if (collapsed.has(g.key)) continue;
      for (const c of g.channels) {
        if (c.labels.length > 0) continue;
        if (names.length >= cap) return names;
        names.push(c.name);
      }
    }
    return names;
  }, [groups, collapsed, source.kind]);

  const series30 = useSeries(sparklineNames, {seconds: 30}, SPARKLINE_WIDTH);

  const toggleGroup = (key: string) => {
    setCollapsed(prev => {
      const next = new Set(prev);
      if (next.has(key)) next.delete(key);
      else next.add(key);
      return next;
    });
  };

  const addToPlot = (name: string) => {
    const status = navigation.plotChannel(name);
    if (status !== 'already_plotted') {
      setFeedback({channel: name, kind: 'added'});
    }
  };

  const copyName = (name: string) => {
    if (typeof navigator !== 'undefined' && navigator.clipboard?.writeText) {
      void navigator.clipboard.writeText(name).catch(() => {});
    }
    setFeedback({channel: name, kind: 'copied'});
  };

  const visibleCount = groups.reduce((n, g) => n + g.channels.length, 0);

  return <div className="inspector">
    <FreshnessNotice/>
    <div className="system-toolbar">
      <input aria-label="Search channels" className="search"
             placeholder="Search channels or units…" value={filter}
             onChange={e => setFilter(e.target.value)}/>
      <div className="system-counts">
        <span>{visibleCount} / {dictionary.length} channels</span>
      </div>
    </div>
    <div className="inspector-groups">
      {groups.map(g => {
        const open = !collapsed.has(g.key);
        return <section className="inspector-group" key={g.key}>
          <button className="group-header" aria-expanded={open}
                  onClick={() => toggleGroup(g.key)}>
            <span className="chevron">{open ? '▾' : '▸'}</span>
            <span className="group-name">{g.key}</span>
            <span className="group-count">{g.channels.length}</span>
          </button>
          {open && <table className="grid">
            <thead>
              <tr>
                <th>Channel</th>
                <th>Value</th>
                <th>Unit</th>
                <th>Age</th>
                <th className="right">30 s</th>
                <th className="right"></th>
              </tr>
            </thead>
            <tbody>
              {g.channels.map(c => {
                const value = snapshot?.channels[c.name];
                const kind = kindOf(c, value);
                const age = channelAge(source, c.name, playback);
                const values = series30.values[c.name] ?? EMPTY;
                return <tr key={c.name}>
                  <td><code>{channelDisplayName(c.name)}</code></td>
                  <td>{kind === 'boolean' ?
                      <span className={'pill ' + (value === 1 ? 'on' : 'off')}>
                        {value === undefined ? '—' : value === 1 ? 'on' : 'off'}
                      </span> :
                      <b>{value === undefined ? '—' :
                          kind === 'enum' && Number.isInteger(value) &&
                                  value >= 0 && value < c.labels.length ?
                              c.labels[value] :
                              formatValue(value, snapshot?.exact?.[c.name])}</b>}</td>
                  <td>{c.unit || <span className="text-muted">—</span>}</td>
                  <td>{age === null ?
                      <span className="text-muted">—</span> :
                      <span className={age.stale ? 'text-warn' : undefined}>
                        {age.age_ns === null ? 'unknown' :
                         age.age_ns === '0' ? <span className="age-fresh">now</span> :
                         duration(age.age_ns)}
                        {age.stale && <em> · STALE</em>}
                      </span>}</td>
                  <td className="right">
                    {c.labels.length === 0 &&
                        <Sparkline values={values} width={90} height={20}/>}
                  </td>
                  <td className="right">
                    <span className="inspector-row-actions">
                      {(() => {
                        const justAdded = feedback?.channel === c.name &&
                            feedback.kind === 'added';
                        const inPlot = navigation.plottedChannels.has(c.name);
                        const label = justAdded ? 'Added' :
                                      inPlot ? 'In plot' : '+';
                        const title = justAdded ?
                            `Added ${c.name} to Plot` :
                            inPlot ? `${c.name} is already in Plot` :
                                     `Add ${c.name} to Plot`;
                        return <button
                            type="button"
                            className={'add-plot' +
                                (justAdded || inPlot ? ' in-plot' : '')}
                            title={title}
                            aria-label={inPlot && !justAdded ?
                                `${c.name} is in plot` :
                                `Add ${c.name} to plot`}
                            onClick={() => addToPlot(c.name)}>
                          {label}
                        </button>;
                      })()}
                      <button
                          type="button"
                          className={'copy-channel' +
                              (feedback?.channel === c.name &&
                                       feedback.kind === 'copied' ?
                                   ' copied' :
                                   '')}
                          title={`Copy "${c.name}"`}
                          aria-label={`Copy ${c.name} channel name`}
                          onClick={() => copyName(c.name)}>
                        {feedback?.channel === c.name &&
                                 feedback.kind === 'copied' ?
                             'Copied' :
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
            </tbody>
          </table>}
        </section>;
      })}
      {!groups.length && <EmptyState>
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
