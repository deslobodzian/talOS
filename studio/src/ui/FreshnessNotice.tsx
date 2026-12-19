import {useMemo, type ReactNode} from 'react';
import {
  channelFreshness,
  useChannelFreshness,
  useDictionary,
  usePlayback,
  useSource,
  useSourceVersion,
  useSystem
} from '../data/hooks';
import {duration} from './formatters';
import {Stat} from './primitives';

export function formatFreshnessAge(age_ns: bigint|null): string {
  if (age_ns === null) return 'age unknown';
  const age = Number(age_ns);
  return Number.isFinite(age) ? `${duration(age)} old` : 'age unknown';
}

export function ChannelStat({channel, label, tone, children}: {
  channel?: string; label: string; tone?: string; children: ReactNode;
}) {
  const freshness = useChannelFreshness(channel ?? '');
  const stale = Boolean(channel) && freshness.state === 'stale';
  const staleTitle = stale ? `Stale · ${formatFreshnessAge(freshness.age_ns)}` : undefined;
  return <Stat label={label} tone={stale ? 'warn' : tone}>
    {children}{stale && <em className="text-warn" title={staleTitle}> · STALE</em>}
  </Stat>;
}

export function ChannelReading({channel, children}: {channel: string; children: ReactNode}) {
  const freshness = useChannelFreshness(channel);
  const stale = freshness.state === 'stale';
  const staleTitle = stale ? `Stale · ${formatFreshnessAge(freshness.age_ns)}` : undefined;
  return <span className={stale ? 'text-warn' : undefined}
               data-freshness={freshness.state}
               title={staleTitle}>
    {children}{stale && <em> · STALE</em>}
  </span>;
}

type StaleEntry = {
  name: string;
  value: string;
  age_ns: bigint|null;
  ageLabel: string;
};

// List the affected readings explicitly, rather than turning a live socket
// into a green health claim. Each channel keeps its own last sample time, and
// channels that were never received or are absent from the dictionary are
// never reported as expired/stale (REQ-OPS-23).
export function FreshnessNotice({prefix = ''}: {prefix?: string}) {
  const source = useSource();
  const dictionary = useDictionary();
  const playback = usePlayback();
  const version = useSourceVersion();
  const stale = useMemo(() => dictionary.filter(channel => channel.name.startsWith(prefix))
      .flatMap((channel): StaleEntry[] => {
        const freshness = channelFreshness(source, channel.name);
        if (freshness.state !== 'stale') return [];
        const sample = source.channelSample(channel.name, playback.cursor_ns);
        return [{
          name: channel.name,
          value: sample === null || !Number.isFinite(sample.value) ? '—' : String(sample.value),
          age_ns: freshness.age_ns,
          ageLabel: formatFreshnessAge(freshness.age_ns)
        }];
      }), [dictionary, prefix, version, playback.clock_ns, playback.cursor_ns, source]);
  if (!stale.length) return null;

  let maxAge: bigint|null = null;
  let hasUnknownAge = false;
  for (const entry of stale) {
    if (entry.age_ns === null) {
      hasUnknownAge = true;
    } else if (maxAge === null || entry.age_ns > maxAge) {
      maxAge = entry.age_ns;
    }
  }
  const ageSummary = maxAge !== null ?
      (stale.length > 1 ? `up to ${formatFreshnessAge(maxAge)}` : formatFreshnessAge(maxAge)) :
      hasUnknownAge ? 'age unknown' : 'not current';
  const countLabel = stale.length === 1 ? '1 channel' : `${stale.length} channels`;

  return <details className="freshness-notice text-warn" aria-label="Stale telemetry">
    <summary>STALE · {countLabel} · {ageSummary}</summary>
    {stale.map(entry => <div key={entry.name}>
      <code>{entry.name}: {entry.value}</code> · stale ({entry.ageLabel})
    </div>)}
  </details>;
}

// The system graph's counterpart: a stale graph is still shown, as last-known
// evidence, but nothing it says about which nodes are alive is current.
export function GraphFreshnessNotice() {
  const system = useSystem();
  if (!system.graph || !system.stale) return null;
  return <p className="text-warn" role="status" aria-label="Stale system graph">
    SYSTEM GRAPH STALE · node liveness unknown; showing the last-known graph
  </p>;
}
