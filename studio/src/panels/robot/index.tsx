// The robot panel: the at-a-glance answer to "what is the robot doing right
// now". Opens with one verdict and its reasons (data/readiness.ts), then the
// readings behind it (Driver Station, Power, Link; folded, since the status
// strip shows the main ones) and Alerts ahead of secondary context (Routine,
// Pose, Subsystems, Cameras, Recent events), uses compact rows for missing content, and never reports "0 active alerts"
// without supporting alert channels (Tickets #2, #7; REQ-OPS-23, REQ-OPS-37).

import {useMemo} from 'react';
import type {ReactNode} from 'react';

import {channelDisplay, poseError, simTruthPose} from '../../core';
import {type AlertLatch, AlertLevel} from '../../data/alerts';
import {canBusReading, canBusUnread, LINK_AGE_WARN_US} from '../../data/robot';
import {
  useActions,
  useAlertLatch,
  useAlertStatus,
  useChannelFreshness,
  useDictionary,
  useEvents,
  useRecorded,
  useRobotStatus,
  useSeries,
  useSnapshot,
  useSourceState,
  useSystem
} from '../../data/hooks';
import type {DriverStationMode, RobotEvent, Series} from '../../data/types';
import {
  discoverCameras,
  discoverEstimators,
  discoverPoseTopic,
  discoverSubsystems,
  type Camera,
  type Subsystem
} from '../../data/discovery';
import {readiness, type Readiness} from '../../data/readiness';
import {usePanelNavigation} from '../../layout/navigation';
import {declaredStatus} from '../../system';
import {channelLeaf} from '../../ui/channel';
import {duration, number} from '../../ui/formatters';
import {EmptyState, StatList} from '../../ui/primitives';
import {Sparkline} from '../../ui/Sparkline';
import {activeFor, ActiveAlertList, LatchedAlertList, latchSpan} from '../../ui/AlertList';
import type {PanelDefinition} from '../types';
import {
  ChannelReading,
  ChannelStat as Stat,
  formatFreshnessAge,
  FreshnessNotice
} from '../../ui/FreshnessNotice';
import './robot.css';

export type RobotConfig = Record<string, never>;

const defaultConfig: RobotConfig = {};
const parseConfig = (_raw: unknown): RobotConfig => ({});

// --- pure derivations -------------------------------------------------------

// The set-bit list of a fault/status mask: a comma list of the bits that are
// set, or 'none' when the mask is clear. NaN/absent is null, not "none": a
// mask with no reading is a different statement from a mask with no faults.
export function maskBits(value: number|null|undefined): string|null {
  if (value == null || !Number.isFinite(value) || value < 0) return null;
  const bits: number[] = [];
  let v = Math.trunc(value);
  for (let i = 0; i < 53 && v !== 0; i++) {
    if (v & 1) bits.push(i);
    v = Math.floor(v / 2);
  }
  return bits.length ? bits.join(', ') : 'none';
}

// The last finite counter value and accumulated increments over the trailing
// `windowSeconds`. A decrease starts a new counter from zero. Both are null
// when the column has no reading: "not measured" is never "zero".
export function windowDelta(
    series: Series, name: string, windowSeconds: number):
    {current: number|null; delta: number|null} {
  const values = series.values[name];
  if (!values || values.length === 0) return {current: null, delta: null};
  let last = -1;
  for (let i = values.length - 1; i >= 0; i--)
    if (Number.isFinite(values[i])) { last = i; break; }
  if (last < 0) return {current: null, delta: null};

  const current = values[last];
  const bound = series.times[last] - windowSeconds;
  let prior = last;
  for (let i = last - 1; i >= 0; i--) {
    if (!Number.isFinite(values[i])) continue;
    prior = i;
    if (series.times[i] <= bound) break;
  }
  let delta = 0;
  let prev = values[prior];
  for (let i = prior + 1; i <= last; i++) {
    const v = values[i];
    if (!Number.isFinite(v)) continue;
    delta += v >= prev ? v - prev : Math.max(0, v);
    prev = v;
  }
  return {current, delta};
}

// The routine phase read off one enum channel's history: the current label,
// how long it has held (from the cursor back to the last label change), and
// the label it held before. Nulls are "not known" rather than a guessed
// steady state.
export function phaseFromSeries(
    series: Series, name: string, labels: string[]):
    {current: string|null; previous: string|null; seconds: number|null} {
  const values = series.values[name];
  if (!values || values.length === 0) return {current: null, previous: null, seconds: null};

  let end = -1;
  for (let i = values.length - 1; i >= 0; i--)
    if (Number.isFinite(values[i])) { end = i; break; }
  if (end < 0) return {current: null, previous: null, seconds: null};

  const label = (value: number): string|null => {
    if (!labels.length || !Number.isInteger(value) || value < 0 ||
        value >= labels.length)
      return null;
    return labels[value];
  };

  const currentValue = values[end];
  const current = label(currentValue);

  // Walk back through finite samples of the current phase, stopping at a change.
  let previous: string|null = null;
  let earliestFinite = end;
  for (let i = end - 1; i >= 0; i--) {
    if (!Number.isFinite(values[i])) continue;
    if (label(values[i]) !== current) {
      previous = label(values[i]);
      break;
    }
    earliestFinite = i;
  }

  // Gaps before the first finite reading of this run are not phase time.
  return {current, previous, seconds: series.times[end] - series.times[earliestFinite]};
}

// Also the status strip's.
export const MODE_LABEL: Record<DriverStationMode, string> = {
  disconnected: 'DISCONNECTED',
  disabled: 'DISABLED',
  autonomous: 'AUTONOMOUS',
  teleop: 'TELEOP',
  test: 'TEST',
  estop: 'E-STOP'
};

const asBool = (value: number|undefined): boolean|null =>
    value === undefined || !Number.isFinite(value) ? null : value !== 0;

// `match_time_s` as m:ss, or '—' when the channel is absent, non-finite or negative.
const matchTime = (value: number|null): string => {
  if (value == null || !Number.isFinite(value) || value < 0) return '—';
  const m = Math.floor(value / 60);
  const s = Math.floor(value % 60);
  return `${m}:${String(s).padStart(2, '0')}`;
};

// The enum channel label to surface on a subsystem tile: null for the neutral
// first label, for a missing reading, or for a value that names no label.
export function badgeFor(value: number|undefined, labels: string[]|undefined):
    string|null {
  if (value === undefined || !labels || labels.length < 2) return null;
  if (!Number.isInteger(value) || value < 0 || value >= labels.length)
    return null;
  return value === 0 ? null : labels[value];
}

// --- cards ------------------------------------------------------------------

function Card({title, eyebrow, compact, highlight, children}: {
  title: string;
  eyebrow?: string;
  compact?: boolean;
  highlight?: 'warn'|'error';
  children: ReactNode;
}) {
  return <section className={'panel-card robot-card' +
                             (compact ? ' compact' : '') +
                             (highlight ? ` highlight-${highlight}` : '')}>
    <div className="panel-card-head"><h2>{title}</h2>{eyebrow && <span>{eyebrow}</span>}</div>
    <div className="robot-card-body">{children}</div>
  </section>;
}

const VERDICT: Record<Readiness['level'], string> = {
  ready: 'Ready',
  caution: 'Ready, with warnings',
  unknown: 'Can\'t tell yet',
  'not-ready': 'Not ready'
};

function Verdict({verdict, recorded, latch, now_ns}: {
  verdict: Readiness; recorded: boolean; latch: AlertLatch|null; now_ns: string|null;
}) {
  const navigation = usePanelNavigation();
  return <section className={'verdict ' + verdict.level} role="status" aria-label="Robot verdict">
    <h2>{VERDICT[verdict.level]}</h2>
    {verdict.reasons.length ?
         <ul>{verdict.reasons.map(reason =>
           <li key={reason.text} className={reason.level}>
             <span>
               {reason.text}
               {reason.alert && <small> {activeFor(latch, reason.alert, now_ns)}</small>}
             </span>
             {reason.panel !== 'robot' &&
              <button type="button" className="link"
                      onClick={() => navigation.openPanel(reason.panel)}>
                Open {reason.panel}
              </button>}
           </li>)}</ul> :
         <p>No faults in the {recorded ? '' : 'nodes, '}alerts, power or RoboRIO link.</p>}
    {recorded && <p>A recording doesn't store which nodes were running.</p>}
  </section>;
}

function ModeBadge({mode}: {mode: DriverStationMode|null}) {
  return <em className={'mode-badge' + (mode ? ' ' + mode : ' unknown')}>
    <ChannelReading channel="hw/state/driver_station/enabled">{mode ? MODE_LABEL[mode] : '—'}</ChannelReading>
  </em>;
}

function SubsystemTile({subsystem, channels, labels}: {
  subsystem: Subsystem;
  channels: Record<string, number>;
  labels: Record<string, string[]>;
}) {
  const enabledName = subsystem.stateChannels.find(c => c.endsWith('/enabled'));
  const enabled = enabledName === undefined ? null : asBool(channels[enabledName]);
  const selected = subsystem.selection?.selected ?? null;
  const enumBadge = useMemo(() => {
    for (const name of subsystem.stateChannels) {
      const badge = badgeFor(channels[name], labels[name]);
      if (badge !== null)
        return {leaf: channelLeaf(name), label: badge};
    }
    return null;
  }, [subsystem, channels, labels]);

  return <div className="subsystem-tile">
    <b className="tile-name">{subsystem.name}</b>
    {enabledName && <span className={'tile-enabled' + (enabled === true ? ' on' :
                                  enabled === false ? ' off' : '')}>
      <ChannelReading channel={enabledName}>{enabled === null ? '—' : enabled ? 'enabled' : 'disabled'}</ChannelReading>
    </span>}
    {/* "none" says nothing commands it, which only matters if something could. */}
    {(selected || enabledName) && <span className="tile-source">← {selected ?? 'none'}</span>}
    {enumBadge && <span className="tile-enum">{enumBadge.leaf}: {enumBadge.label}</span>}
  </div>;
}

function CameraTile({camera, channels}: {
  camera: Camera; channels: Record<string, number>;
}) {
  const healthyName = camera.statusChannels.find(c => c.endsWith('/healthy'));
  const periodName = camera.statusChannels.find(c => c.endsWith('/frame_period_us'));
  const tagsName = camera.statusChannels.find(c => c.endsWith('/visible_tag_count'));
  const healthy = healthyName === undefined ? null : asBool(channels[healthyName]);
  const period = periodName === undefined ? undefined : channels[periodName];
  const tags = tagsName === undefined ? undefined : channels[tagsName];
  const fps = period !== undefined && Number.isFinite(period) && period > 0 ?
      1e6 / period : null;

  return <div className="camera-tile">
    <b className="tile-name">{camera.name}</b>
    <span className={'tile-health' + (healthy === false ? ' bad' : healthy === true ? ' good' : '')}>
      {healthyName ? <ChannelReading channel={healthyName}>{healthy === null ? '—' : healthy ? 'healthy' : 'unhealthy'}</ChannelReading> : '—'}
    </span>
    <span className="tile-metric">{fps === null ? '—' : `${fps.toFixed(0)} fps`}</span>
    <span className="tile-metric">{tags === undefined ? '—' : `${tags} tags`}</span>
  </div>;
}

// --- panel ------------------------------------------------------------------

function RobotPanel() {
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const system = useSystem();
  const recorded = useRecorded();
  const status = useRobotStatus();
  const sourceState = useSourceState();
  const alertSummary = useAlertStatus();
  const events = useEvents();
  const actions = useActions();
  const latch = useAlertLatch();

  const graph = recorded ? null : system.graph;
  const declared = recorded ? recorded.declared : system.declared;
  const channels = snapshot?.channels ?? {};
  const labels = snapshot?.labels ?? {};

  const subsystems = useMemo(
      () => discoverSubsystems(dictionary, graph), [dictionary, graph]);
  const cameras = useMemo(() => discoverCameras(dictionary), [dictionary]);
  const estimators = useMemo(() => discoverEstimators(dictionary), [dictionary]);
  const estimator = estimators[0] ?? null;

  // Routine: any enum channel matching <owner>/state/phase.
  const phaseChannel = useMemo(() => dictionary.find(
      c => /^[^/]+\/state\/phase$/.test(c.name) && c.labels.length > 0) ?? null,
      [dictionary]);
  // The selected routine: <owner>/state/routine_index, the phase owner's when
  // it has one. Its labels are the routine names telemetry attaches
  // ([[subsystem.labels]]); without them, or out of their range, the index.
  const routineChannel = useMemo(() => {
    const routines = dictionary.filter(c => /^[^/]+\/state\/routine_index$/.test(c.name));
    const owner = phaseChannel?.name.slice(0, phaseChannel.name.indexOf('/'));
    return routines.find(c => c.name === `${owner}/state/routine_index`) ??
        routines[0] ?? null;
  }, [dictionary, phaseChannel]);
  const routine = routineChannel && snapshot ?
      channelDisplay(snapshot, routineChannel.name) : '';

  // Gateway counters (any hw/status/gateway_*_count), discovered rather than
  // hard-coded so every counter the hardware reports is shown.
  const gatewayChannels = useMemo(() => dictionary
      .filter(c => /^hw\/status\/gateway_[^/]*_count$/.test(c.name))
      .map(c => c.name), [dictionary]);

  const estimatorAccepted = estimator === null ?
      null : estimator.channels.find(c => c.endsWith('/observation_accepted_count')) ?? null;
  const estimatorRejected = estimator === null ?
      null : estimator.channels.find(c => c.endsWith('/observation_rejected_count')) ?? null;
  const acceptanceChannels =
      [estimatorAccepted, estimatorRejected].filter((c): c is string => !!c);

  const batterySeries = useSeries(['hw/status/battery_v'], {seconds: 60});
  const gatewaySeries = useSeries(gatewayChannels, {seconds: 10});
  const acceptanceSeries = useSeries(acceptanceChannels, {seconds: 10});
  const phaseSeries = useSeries(
      phaseChannel ? [phaseChannel.name] : [], 'all');

  const phase = phaseChannel ?
      phaseFromSeries(phaseSeries, phaseChannel.name, phaseChannel.labels) :
      {current: null, previous: null, seconds: null};

  const gatewayDeltas = useMemo(() => gatewayChannels.map(name => ({
    name,
    label: channelLeaf(name).replace(/_count$/, '').replace(/_/g, ' '),
    ...windowDelta(gatewaySeries, name, 10)
  })), [gatewayChannels, gatewaySeries]);

  const accepted = estimatorAccepted ?
      windowDelta(acceptanceSeries, estimatorAccepted, 10) :
      {current: null, delta: null};
  const rejected = estimatorRejected ?
      windowDelta(acceptanceSeries, estimatorRejected, 10) :
      {current: null, delta: null};
  const acceptedTotal = accepted.delta !== null && rejected.delta !== null ?
      accepted.delta + rejected.delta : null;
  const acceptancePct = acceptedTotal !== null && acceptedTotal > 0 ?
      accepted.delta! / acceptedTotal * 100 : null;

  // Estimator pose (owner-agnostic): prefers `[studio] pose_topic` when
  // configured on a recorded session, else the discoverEstimators owner's pose,
  // paired with sim ground truth for the pose/heading error.
  const poseTopic = recorded?.bounds.pose_topic;
  const configuredPose = useMemo(
      () => discoverPoseTopic(dictionary, poseTopic), [dictionary, poseTopic]);
  const poseXChannel = configuredPose ? configuredPose.x :
      estimator ? `${estimator.state}/pose/x_m` : null;
  const poseYChannel = configuredPose ? configuredPose.y :
      estimator ? `${estimator.state}/pose/y_m` : null;
  const poseYawChannel = configuredPose ? configuredPose.yaw :
      estimator ? `${estimator.state}/pose/yaw_rad` : null;
  const poseValidChannel = configuredPose ? configuredPose.valid :
      estimator ? `${estimator.state}/valid` : null;
  const poseX = poseXChannel ? channels[poseXChannel] : undefined;
  const poseY = poseYChannel ? channels[poseYChannel] : undefined;
  const poseYaw = poseYawChannel ? channels[poseYawChannel] : undefined;
  const poseValid = configuredPose ?
      (poseValidChannel ? asBool(channels[poseValidChannel]) : null) :
      (status.estimator?.valid ?? null);
  const truth = simTruthPose(snapshot);
  const poseErrorValue =
      poseX !== undefined && Number.isFinite(poseX) &&
      poseY !== undefined && Number.isFinite(poseY) &&
      poseYaw !== undefined && Number.isFinite(poseYaw) && truth ?
      poseError({x: poseX, y: poseY, yaw: poseYaw}, truth) :
      null;

  const dsFresh = useChannelFreshness('hw/state/driver_station/enabled').state;
  const batteryFresh = useChannelFreshness('hw/status/battery_v').state;
  const linkFresh = useChannelFreshness('hw/status/state_age_us').state;
  const verdict = useMemo(() => readiness({
    status,
    alerts: alertSummary,
    staleReadings: [
      ...(dsFresh === 'stale' ? ['Driver Station'] : []),
      ...(batteryFresh === 'stale' ? ['battery'] : []),
      ...(linkFresh === 'stale' ? ['RoboRIO link'] : [])
    ],
    nodes: recorded ? null : {
      graph: system.graph,
      stale: system.stale,
      declared: system.declared ? declaredStatus(system.declared, system.graph) : null
    }
  }), [status, alertSummary, dsFresh, batteryFresh, linkFresh, recorded, system]);

  const recent = useMemo(() => events.slice(-8), [events]);
  const alerts = alertSummary.active;

  // Startup / disconnected with no telemetry, no dictionary, no events, and no
  // system graph: show one clean waiting message instead of repeated empty
  // cards or a misleading "0 ACTIVE" alerts header (Ticket #2).
  if (!sourceState.hasData && dictionary.length === 0 &&
      events.length === 0 && graph === null) {
    return <div className="robot-panel">
      <div className="robot-waiting" role="status" data-freshness="waiting">
        <span className={`robot-waiting-badge tone-${sourceState.tone}`}>
          {sourceState.sourceLabel}
        </span>
        <h2>Waiting for robot telemetry</h2>
        <p>
          Connect to a robot bridge, start simulated Demo data, or open a recorded
          session to inspect Driver Station state, power, link health, and alerts.
        </p>
      </div>
    </div>;
  }

  const dsMissing = status.ds.mode === null;
  const powerMissing = status.power.battery_v === null && status.power.canBuses.length === 0;
  const linkMissing = status.link.stateAge_us === null && status.link.faultMask === null &&
      gatewayDeltas.length === 0;
  const routineMissing = !phaseChannel && !routineChannel;
  const poseMissing = estimator === null && configuredPose === null;

  // The verdict names every active warning and error, so the card holds the
  // rest: active notices, and alerts that have cleared. Each alert is on the
  // page once, and a card with nothing to add is left out.
  const now_ns = snapshot?.timestamp_ns ?? null;
  const named = new Set(verdict.reasons.map(reason => reason.alert));
  const otherAlerts = alerts.filter(a => !named.has(a.channel));
  const cleared = latch && {...latch, alerts: latch.alerts.filter(a => !a.active)};
  const showAlertsCard = alertSummary.availability !== 'current' ||
      alerts.length === 0 || otherAlerts.length > 0 || Boolean(cleared?.alerts.length);

  // Alert card header and fail-closed state (Ticket #2, REQ-OPS-37).
  const alertEyebrow =
      alertSummary.availability === 'absent' ? 'NO ALERT CHANNELS' :
      alertSummary.availability === 'waiting' ? 'WAITING' :
      alertSummary.availability === 'stale' ?
          (alerts.length > 0 ? `${alerts.length} ACTIVE · STALE` : 'STALE') :
      `${alerts.length} ACTIVE`;
  const alertHighlight: 'warn'|'error'|undefined =
      alerts.some(a => a.level === AlertLevel.Error) ? 'error' :
      alerts.some(a => a.level === AlertLevel.Warning) ? 'warn' :
      alertSummary.availability === 'stale' ? 'warn' : undefined;
  const alertsCompact = alertSummary.availability === 'absent' ||
      alertSummary.availability === 'waiting';

  return <div className="robot-panel">
    <Verdict verdict={verdict} recorded={recorded !== null} latch={latch}
             now_ns={now_ns}/>
    <FreshnessNotice/>
    <details className="robot-details">
      <summary>Driver Station, power and link readings</summary>
      <div className="robot-grid">
      <Card title="Driver Station" compact={dsMissing}>
        {dsMissing ?
             <EmptyState>No Driver Station channels in data</EmptyState> :
             <div className="ds-card">
               <ModeBadge mode={status.ds.mode}/>
               <StatList>
                 <Stat label="Enabled" channel="hw/state/driver_station/enabled"
                       tone={status.ds.enabled ? 'ok' : undefined}>
                   {status.ds.enabled === null ? '—' : status.ds.enabled ? 'yes' : 'no'}
                 </Stat>
                 <Stat label="Match time" channel="hw/state/driver_station/match_time_s">
                   {matchTime(status.ds.matchTime_s)}
                 </Stat>
                 <Stat label="Alliance" channel="hw/state/driver_station/alliance">
                   {status.ds.alliance ?? '—'}
                 </Stat>
                 <Stat label="FMS" channel="hw/state/driver_station/fms_attached">
                   {status.ds.fms === null ? '—' : status.ds.fms ? 'attached' : 'not attached'}
                 </Stat>
               </StatList>
             </div>}
      </Card>

      <Card title="Power" compact={powerMissing}>
        {powerMissing ?
             <EmptyState>No power channels in data</EmptyState> :
             <div className="power-card">
               <div className="battery-row">
                 <span className="battery-v">
                   <ChannelReading channel="hw/status/battery_v">{status.power.battery_v === null ? '—' :
                       `${number(status.power.battery_v, 2)} V`}</ChannelReading>
                 </span>
                 <Sparkline values={batterySeries.values['hw/status/battery_v'] ?? []}/>
               </div>
               <StatList>
                 <Stat label="Brownout" channel="hw/status/brownout"
                       tone={status.power.brownout ? 'warn' : undefined}>
                   {status.power.brownout === null ? '—' : status.power.brownout ? 'yes' : 'no'}
                 </Stat>
                 {status.power.canBuses.map(bus => {
                   const configured = declared?.can_buses?.[bus.index];
                   const label = configured
                       ? `CAN ${configured}`
                       : bus.index === 0 ? 'CAN can_s2' : `CAN bus ${bus.index}`;
                   return <Stat key={bus.index} label={label}
                                channel={bus.channel}
                                tone={canBusUnread(bus) ? 'warn' : undefined}>
                     {canBusReading(bus)}
                   </Stat>;
                 })}
               </StatList>
             </div>}
      </Card>

      <Card title="Link" compact={linkMissing}>
        {linkMissing ?
             <EmptyState>No link channels in data</EmptyState> :
             <>
               <StatList>
                 <Stat label="State age" channel="hw/status/state_age_us" tone={
                     status.link.stateAge_us !== null && status.link.stateAge_us > LINK_AGE_WARN_US ?
                         'warn' : undefined}>
                   {status.link.stateAge_us === null ? '—' :
                       duration(status.link.stateAge_us * 1e3)}
                 </Stat>
                 <Stat label="Config acknowledged" channel="hw/status/configured"
                       tone={status.link.configured === false ? 'warn' : undefined}>
                   {status.link.configured === null ? '—' : status.link.configured ? 'yes' : 'no'}
                 </Stat>
                 <Stat label="Motor faults" channel="hw/status/motor_fault_mask"
                       tone={status.link.faultMask ? 'warn' : undefined}>
                   {maskBits(status.link.faultMask) ?? '—'}
                 </Stat>
                 <Stat label="Timed out" channel="hw/status/timed_out_mask"
                       tone={status.link.timedOutMask ? 'warn' : undefined}>
                   {maskBits(status.link.timedOutMask) ?? '—'}
                 </Stat>
               </StatList>
               {gatewayDeltas.length > 0 && <div className="gateway">
                 {gatewayDeltas.map(g =>
                   <div key={g.name} className="gateway-row">
                     <span>{g.label}</span>
                     <code>{g.delta === null ? '—' : g.delta > 0 ? `+${g.delta}` : g.delta}</code>
                   </div>)}
               </div>}
             </>}
      </Card>
      </div>
    </details>

    <div className="robot-grid">
      {showAlertsCard && <Card title="Alerts" eyebrow={alertEyebrow}
            compact={alertsCompact} highlight={alertHighlight}>
        {alertSummary.availability === 'absent' ?
             <EmptyState>no alert channels in the dictionary</EmptyState> :
         alertSummary.availability === 'waiting' ?
             <EmptyState>waiting for alert telemetry</EmptyState> :
             <div className="alerts-card">
               {alertSummary.availability === 'stale' &&
                 <p className="alerts-stale-warn text-warn" role="status">
                   Alert telemetry stale ({formatFreshnessAge(alertSummary.maxStaleAge_ns)}) —
                   {alerts.length > 0 ? ' showing last-known active alerts' : ' active fault status unknown'}
                 </p>}
               {(otherAlerts.length > 0 ||
                 (alertSummary.availability === 'current' && alerts.length === 0)) &&
                 <ActiveAlertList alerts={otherAlerts} latch={latch} now_ns={now_ns}/>}
               <div className="alerts-latched">
                 <h3>Cleared · {latchSpan(latch)}</h3>
                 <LatchedAlertList latch={cleared} now_ns={now_ns}/>
               </div>
             </div>}
      </Card>}

      <Card title="Routine" compact={routineMissing}>
        {routineMissing ?
             <EmptyState>no routine or phase channel discovered</EmptyState> :
             <div className="routine-card">
               {routineChannel && <div className="routine-name">
                 <span className="routine-label" title={routine || undefined}>
                   <ChannelReading channel={routineChannel.name}>{routine || '—'}</ChannelReading>
                 </span>
                 <span className="routine-hint">selected while disabled, latched at autonomous start</span>
               </div>}
               {phaseChannel && <>
                 <div className="phase-current"><ChannelReading channel={phaseChannel.name}>{phase.current ?? '—'}</ChannelReading></div>
                 <StatList>
                   <Stat label="In phase" channel={phaseChannel.name}>{phase.seconds == null || !Number.isFinite(phase.seconds) ? '—' :
                       phase.seconds < 60 ? `${phase.seconds.toFixed(1)} s` :
                       phase.seconds < 3600 ? `${(phase.seconds / 60).toFixed(1)} min` :
                       `${(phase.seconds / 3600).toFixed(1)} h`}</Stat>
                   <Stat label="Previous">{phase.previous ?? '—'}</Stat>
                 </StatList>
               </>}
             </div>}
      </Card>

      <Card title="Pose" compact={poseMissing}>
        {poseMissing ?
             <EmptyState>no estimator discovered</EmptyState> :
             <div className="pose-card">
               <StatList>
                 <Stat label="X" channel={poseXChannel ?? undefined}>{poseX === undefined || !Number.isFinite(poseX) ? '—' : number(poseX, 3) + ' m'}</Stat>
                 <Stat label="Y" channel={poseYChannel ?? undefined}>{poseY === undefined || !Number.isFinite(poseY) ? '—' : number(poseY, 3) + ' m'}</Stat>
                 <Stat label="Heading" channel={poseYawChannel ?? undefined}>{poseYaw === undefined || !Number.isFinite(poseYaw) ? '—' :
                     `${number(poseYaw * 180 / Math.PI, 1)}°`}</Stat>
                 <Stat label="Valid" channel={poseValidChannel ?? undefined} tone={
                     poseValid === false ? 'warn' : undefined}>
                   {poseValid === null ? '—' : poseValid ? 'yes' : 'no'}
                 </Stat>
                 <Stat label="Accepted (10 s)" channel={estimatorAccepted ?? undefined} tone={rejected.delta !== null && rejected.delta > 0 ? 'warn' : undefined}>
                   {accepted.delta === null ? '—' : accepted.delta}
                 </Stat>
                 <Stat label="Rejected (10 s)" channel={estimatorRejected ?? undefined} tone={rejected.delta !== null && rejected.delta > 0 ? 'warn' : undefined}>
                   {rejected.delta === null ? '—' : rejected.delta}
                 </Stat>
                 <Stat label="Acceptance">{acceptancePct === null ? '—' : `${number(acceptancePct, 1)} %`}</Stat>
               </StatList>
               {truth && poseErrorValue ?
                    <div className="pose-error">
                      error {number(poseErrorValue.position_m, 3)} m ·{' '}
                      {number(poseErrorValue.heading_deg, 1)}°
                    </div> :
                    <div className="pose-error muted">no sim truth</div>}
             </div>}
      </Card>
    </div>

    <section className={'robot-strip' + (subsystems.length === 0 ? ' compact' : '')}>
      <div className="panel-card-head"><h2>Subsystems</h2></div>
      {subsystems.length ?
           <div className="tiles">
             {subsystems.map(s => <SubsystemTile key={s.name} subsystem={s}
                 channels={channels} labels={labels}/>)}
           </div> :
           <EmptyState>no subsystems discovered</EmptyState>}
    </section>

    <section className={'robot-strip' + (cameras.length === 0 ? ' compact' : '')}>
      <div className="panel-card-head"><h2>Cameras</h2></div>
      {cameras.length ?
           <div className="tiles">
             {cameras.map(c => <CameraTile key={c.name} camera={c} channels={channels}/>)}
           </div> :
           <EmptyState>no cameras discovered</EmptyState>}
    </section>

    <details className="robot-details">
      <summary>Recent events ({events.length})</summary>
      {recent.length ?
           <ul className="events">
             {recent.map((event: RobotEvent) =>
               <li key={event.id} className={'event-' + event.severity}>
                 <button className="link" onClick={() => actions.seek(event.t_ns)}>
                   {event.title}
                 </button>
                 {event.detail && <span className="event-detail">{event.detail}</span>}
               </li>)}
           </ul> :
           <EmptyState>no events yet</EmptyState>}
    </details>
  </div>;
}

export const robotPanel: PanelDefinition<RobotConfig> = {
  id: 'robot',
  title: 'Robot',
  category: 'Robot',
  description: 'Is the robot OK: one verdict, then Driver Station, power, link, alerts, routine, pose, subsystems, cameras and events.',
  defaultConfig,
  parseConfig,
  component: RobotPanel,
  recorded: true
};
