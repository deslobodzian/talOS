// The always-visible robot status strip. Leads with robot condition (DS mode,
// enabled state, battery, link age, active alerts/faults) ahead of secondary
// context and moves healthy UI update counters out of the primary strip into
// diagnostics (Tickets #1, #2, #7; REQ-OPS-23, REQ-OPS-37). Every field whose
// source is not in the data shows an explicit "unknown" style rather than a
// plausible zero, and missing/absent channels are never marked STALE.

import type {ReactNode} from 'react';

import {
  useAlertStatus,
  useChannelFreshness,
  useDictionary,
  usePlayback,
  useRobotStatus,
  useSourceState
} from '../data/hooks';
import {AlertLevel} from '../data/alerts';
import {BATTERY_WARN_V, LINK_AGE_WARN_US} from '../data/robot';
import {formatFreshnessAge, FreshnessNotice} from '../ui/FreshnessNotice';
import {duration, number} from '../ui/formatters';
import {MODE_LABEL} from '../panels/robot';
import './statusStrip.css';

function Item({label, value, tone, unknown, channel, extraClass}: {
  label: string;
  value: ReactNode;
  tone?: string;
  unknown?: boolean;
  channel?: string;
  extraClass?: string;
}) {
  const freshness = useChannelFreshness(channel ?? '');
  const stale = Boolean(channel) && freshness.state === 'stale';
  // A stale reading never keeps a green healthy tone ("ok"): mute to stale/neutral.
  const resolvedTone = stale && tone === 'ok' ? undefined : tone;
  const staleTitle = stale ? `Stale · ${formatFreshnessAge(freshness.age_ns)}` : undefined;
  return <span
      data-freshness={channel ? freshness.state : undefined}
      title={staleTitle}
      className={'status-item' +
          (extraClass ? ' ' + extraClass : '') +
          (resolvedTone ? ' ' + resolvedTone : '') +
          (stale && !unknown ? ' stale' : '') +
          (unknown ? ' unknown' : '')}>
    <small>{label}</small>
    <b>{unknown ? '—' : value}{stale && <em className="text-warn"> · STALE</em>}</b>
  </span>;
}

function matchTime(seconds: number|null): string {
  if (seconds == null || !Number.isFinite(seconds) || seconds < 0) return '—';
  const m = Math.floor(seconds / 60);
  const s = Math.floor(seconds % 60);
  return `${m}:${String(s).padStart(2, '0')}`;
}

export function StatusStrip() {
  const status = useRobotStatus();
  const playback = usePlayback();
  const dictionary = useDictionary();
  const sourceState = useSourceState();
  const alertSummary = useAlertStatus();
  const dsFreshness = useChannelFreshness('hw/state/driver_station/enabled');
  const dsStale = dsFreshness.state === 'stale';
  const {ds, power, link, estimator, nodes} = status;
  const matchTimeS =
      ds.matchTime_s !== null && Number.isFinite(ds.matchTime_s) ? ds.matchTime_s : null;
  const batteryV =
      power.battery_v !== null && Number.isFinite(power.battery_v) ? power.battery_v : null;
  const stateAgeUs =
      link.stateAge_us !== null && Number.isFinite(link.stateAge_us) ? link.stateAge_us : null;

  // Startup / disconnected with no telemetry and no system graph: show ONE
  // clean waiting message instead of repeated empty/stale fields (Ticket #2).
  if (!sourceState.hasData && dictionary.length === 0 && nodes === null) {
    const waitingText =
        sourceState.kind === 'error' ? `${playback.status} · Reconnect to restart` :
        sourceState.isUnanswered ?
            'No answer from the bridge yet — retrying' :
        sourceState.kind === 'connecting' ? 'Connecting — waiting for telemetry' :
        sourceState.kind === 'live' ? 'Connected — waiting for first telemetry frame' :
        sourceState.kind === 'demo' ? 'Starting simulated demo — waiting for data' :
        sourceState.kind === 'recorded' || sourceState.kind === 'replay' ?
            'Waiting for recorded telemetry' :
        'Waiting for telemetry — connect to a robot, start Demo, or open a recording';
    return <div className="status-strip" role="status" aria-label="Robot status">
      <span className="status-waiting" data-freshness="waiting">
        <span className={`status-waiting-tag tone-${sourceState.tone}`}>
          {sourceState.sourceLabel}
        </span>
        <span className={sourceState.isError ? 'text-warn' : undefined}
              role={sourceState.isError ? 'alert' : undefined}>
          {waitingText}
        </span>
      </span>
    </div>;
  }

  // Active alerts / hardware faults (fail-closed: never claim 0 active when
  // alert channels are absent, never received, or stale).
  const hasHwFault = (link.faultMask !== null && link.faultMask !== 0) ||
      (link.timedOutMask !== null && link.timedOutMask !== 0);
  const hasErrorAlert = alertSummary.active.some(a => a.level === AlertLevel.Error);
  const alertUnknown = !hasHwFault &&
      (alertSummary.availability === 'absent' || alertSummary.availability === 'waiting');
  let alertsTone: string|undefined;
  let alertsValue: ReactNode = '—';
  if (alertSummary.active.length > 0) {
    alertsTone = hasErrorAlert || hasHwFault ? 'error' :
        alertSummary.active.some(a => a.level === AlertLevel.Warning) ? 'warn' : undefined;
    const baseLabel = `${alertSummary.active.length} active`;
    const label = hasHwFault ? `${baseLabel} · HW fault` : baseLabel;
    alertsValue = alertSummary.availability === 'stale' ?
        <>{label}<em className="text-warn"> · STALE</em></> : label;
  } else if (hasHwFault) {
    alertsTone = 'error';
    alertsValue = 'HW fault';
  } else if (alertSummary.availability === 'stale') {
    alertsTone = 'warn';
    alertsValue = <>unknown<em className="text-warn"> · STALE</em></>;
  } else if (alertSummary.availability === 'current') {
    alertsValue = '0 active';
  }

  // UI update counters stay out of the primary condition strip when healthy
  // (dropped === 0 && coalesced === 0); surface immediately when degraded.
  const updates = playback.updates;
  const updatesDegraded = Boolean(updates && (updates.dropped > 0 || updates.coalesced > 0));

  return <div className="status-strip" role="status" aria-label="Robot status">
    {playback.connection === 'error' &&
      <span className="text-warn" role="alert">{playback.status} · Reconnect to restart</span>}
    {sourceState.isLost && playback.connection !== 'error' &&
      <span className="text-warn" role="alert">Lost connection · showing last-known readings</span>}
    <FreshnessNotice/>
    <span data-freshness={dsFreshness.state}
          title={dsStale ? `Stale · ${formatFreshnessAge(dsFreshness.age_ns)}` : undefined}
          className={'status-item mode' + (ds.mode ? ' ' + ds.mode : ' unknown') +
                     (dsStale && ds.mode ? ' stale' : '')}>
      <small>DS</small>
      <b>{ds.mode ? MODE_LABEL[ds.mode] : '—'}{dsStale && <em className="text-warn"> · STALE</em>}</b>
    </span>
    <Item label="Enabled" extraClass="item-enabled" channel="hw/state/driver_station/enabled"
          tone={ds.enabled === null ? undefined : ds.enabled ? 'ok' : 'warn'}
          unknown={ds.enabled === null}
          value={ds.enabled === null ? '—' : ds.enabled ? 'yes' : 'no'}/>
    <Item label="Battery" extraClass="item-battery" channel="hw/status/battery_v"
          tone={batteryV !== null && batteryV < BATTERY_WARN_V ? 'warn' : undefined}
          unknown={batteryV === null}
          value={batteryV === null ? '—' : number(batteryV, 1) + ' V'}/>
    <Item label="Link age" extraClass="item-link-age" channel="hw/status/state_age_us"
          tone={stateAgeUs !== null && stateAgeUs > LINK_AGE_WARN_US ? 'warn' : undefined}
          unknown={stateAgeUs === null}
          value={stateAgeUs === null ? '—' : duration(stateAgeUs * 1e3)}/>
    <span data-freshness={alertSummary.availability}
          className={'status-item item-alerts' +
                     (alertsTone ? ' ' + alertsTone : '') +
                     (alertUnknown ? ' unknown' : '')}>
      <small>Alerts</small>
      <b>{alertsValue}</b>
    </span>
    <Item label="Brownout" extraClass="item-brownout" channel="hw/status/brownout"
          tone={power.brownout ? 'warn' : undefined}
          unknown={power.brownout === null}
          value={power.brownout === null ? '—' : power.brownout ? 'yes' : 'no'}/>
    <Item label="Match" extraClass="item-match" channel="hw/state/driver_station/match_time_s"
          unknown={matchTimeS === null}
          value={matchTime(matchTimeS)}/>
    <Item label="Alliance" extraClass="item-alliance" channel="hw/state/driver_station/alliance"
          unknown={ds.alliance === null}
          value={ds.alliance ?? '—'}/>
    <Item label="Nodes" extraClass="item-nodes" unknown={nodes === null}
          tone={nodes !== null && nodes.alive === null ? 'warn' : undefined}
          value={nodes === null ? '—' : nodes.alive === null ?
              <>?/{nodes.total}<em className="text-warn"> · STALE</em></> :
              `${nodes.alive}/${nodes.total}`}/>
    <Item label="Estimator" extraClass="item-estimator" channel={estimator?.channel}
          tone={estimator?.valid === false ? 'warn' : undefined}
          unknown={estimator === null || estimator.valid === null}
          value={estimator === null || estimator.valid === null ? '—' :
                 estimator.valid ? 'valid' : 'invalid'}/>
    {updates && (updatesDegraded ?
      <Item label="UI updates" extraClass="diag"
            tone={updates.dropped > 0 ? 'warn' : undefined}
            value={`${updates.dropped} dropped · ${updates.coalesced} coalesced`}/> :
      <details className="status-diag-details">
        <summary>Diagnostics</summary>
        <span className="status-diag-body">
          UI updates: {updates.dropped} dropped · {updates.coalesced} coalesced
        </span>
      </details>)}
  </div>;
}
