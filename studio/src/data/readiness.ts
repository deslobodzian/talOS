// One answer to "is the robot OK?", from the same readings the panels show.
// It fails closed: a fault makes it "not ready", and a reading that is
// missing or stale makes it "can't tell", never "ready".

import type {DeclaredStatus, SystemGraph} from '../system';
import {AlertLevel, type ActiveAlert} from './alerts';
import {BATTERY_WARN_V, canBusUnread, LINK_AGE_WARN_US, type RobotStatus} from './robot';

export type ReadinessLevel = 'ready'|'caution'|'unknown'|'not-ready';
// `alert` is the channel of the alert a reason names, if it names one.
export type Reason = {
  level: Exclude<ReadinessLevel, 'ready'>; text: string; panel: string; alert?: string;
};
export type Readiness = {level: ReadinessLevel; reasons: Reason[]};

export type ReadinessInput = {
  status: RobotStatus;
  alerts: {availability: string; active: readonly ActiveAlert[]};
  // Condition readings (Driver Station, battery, link age) that stopped arriving.
  staleReadings: readonly string[];
  // Null for a recording, which stores no node liveness.
  nodes: {graph: SystemGraph|null; stale: boolean; declared: DeclaredStatus|null}|null;
};

const SEVERITY: Record<ReadinessLevel, number> =
    {'not-ready': 0, unknown: 1, caution: 2, ready: 3};

export function readiness({status, alerts, staleReadings, nodes}: ReadinessInput): Readiness {
  const reasons: Reason[] = [];
  const add = (level: Reason['level'], text: string, panel: string) =>
      reasons.push({level, text, panel});
  const {ds, power, link} = status;

  if (ds.mode === 'estop') add('not-ready', 'Emergency stop is active', 'robot');
  if (ds.mode === 'disconnected') add('not-ready', 'Driver Station is disconnected', 'robot');
  if (ds.mode === null) add('unknown', 'No Driver Station mode reported', 'robot');

  if (nodes) {
    for (const node of nodes.declared?.missing ?? [])
      add('not-ready', `${node.name} never started: it crashed, or its binary is missing`, 'system');
    if (!nodes.graph) add('unknown', 'No list of running nodes yet', 'system');
    else if (nodes.stale) add('unknown', 'The list of running nodes is out of date', 'system');
    else
      for (const node of nodes.graph.nodes)
        if (!node.alive) add('not-ready', `${node.name} stopped responding`, 'system');
  }

  for (const alert of alerts.active) {
    if (alert.level === AlertLevel.Info) continue;
    reasons.push({level: alert.level === AlertLevel.Error ? 'not-ready' : 'caution',
                  text: `${alert.owner}: ${alert.text}`, panel: 'events',
                  alert: alert.channel});
  }
  if (alerts.availability !== 'current')
    add('unknown', alerts.availability === 'stale' ? 'Alerts stopped updating' :
                                                     'No alerts reported', 'events');

  if (power.brownout) add('not-ready', 'Brownout: the battery is too low to run outputs', 'hardware');
  if (power.healthValid === false) add('caution', 'Power readings are marked not valid', 'hardware');
  if (power.battery_v === null || !Number.isFinite(power.battery_v))
    add('unknown', 'No battery reading', 'hardware');
  // Driving pulls the voltage down; only a rested battery says it is low.
  else if (ds.enabled !== true && power.battery_v < BATTERY_WARN_V)
    add('caution', `Battery is low: ${power.battery_v.toFixed(1)} V`, 'hardware');
  for (const bus of power.canBuses)
    if (canBusUnread(bus)) add('caution', `CAN bus ${bus.label} could not be read`, 'hardware');

  if (link.configured === false)
    add('not-ready', 'The RoboRIO has not accepted the configuration', 'hardware');
  if (link.faultMask) add('not-ready', 'A motor reports a fault', 'hardware');
  if (link.timedOutMask) add('not-ready', 'A subsystem stopped sending commands', 'hardware');
  if (link.stateAge_us === null || !Number.isFinite(link.stateAge_us))
    add('unknown', 'No RoboRIO link reading', 'hardware');
  else if (link.stateAge_us > LINK_AGE_WARN_US)
    add('caution', 'The RoboRIO link is lagging', 'hardware');

  if (staleReadings.length)
    add('unknown', `Stopped updating: ${staleReadings.join(', ')}`, 'hardware');

  reasons.sort((a, b) => SEVERITY[a.level] - SEVERITY[b.level]);
  return {level: reasons[0]?.level ?? 'ready', reasons};
}
