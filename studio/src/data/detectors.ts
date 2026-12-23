// Built-in event detectors. Every one is edge-triggered: it compares a frame
// against the previous frame of the same stream (or a graph against the
// previous graph) and reports only a change, never a steady state. Nothing is
// rate-limited silently -- a detector that could fire on every frame is kept
// edge-triggered so it only reports transitions.
//
// Detectors are generic by channel-name pattern, so Studio stays
// robot-agnostic: no robot's node names appear here. The reserved `hw` owner is
// part of the telemetry schema, not a robot name.

import {isDictionaryChannels, type Snapshot} from '../core';
import type {SystemGraph, SystemSelection} from '../system';
import type {
  EventCategory,
  EventDraft,
  FrameDetector,
  Severity,
  SystemDetector
} from './types';
import type {ManifestNode, SessionManifest} from './manifest';
import {driverStationMode} from './robot';

const DS = 'hw/state/driver_station/';
export const DS_MODE_CHANNELS: readonly string[] = Object.freeze([
  DS + 'connected',
  DS + 'enabled',
  DS + 'autonomous',
  DS + 'teleop',
  DS + 'test',
  DS + 'estop',
]);
const NO_DRAFTS: EventDraft[] = [];

const val = (s: Snapshot|null, name: string): number|undefined => s?.channels[name];

function cachedChannelMatches(
    match: (name: string) => boolean,
    extra: readonly string[] = []): {
  matched(units: Readonly<Record<string, string>>): readonly string[]|null;
  watched(units: Readonly<Record<string, string>>): readonly string[]|null;
} {
  const matchCache = new WeakMap<object, readonly string[]>();
  const watchCache = new WeakMap<object, readonly string[]>();
  const matched = (units: Readonly<Record<string, string>>): readonly string[]|null => {
    if (!Object.isFrozen(units)) return null;
    let list = matchCache.get(units);
    if (list === undefined) {
      const found: string[] = [];
      for (const name in units) {
        if (match(name)) found.push(name);
      }
      list = found;
      matchCache.set(units, list);
    }
    return list;
  };
  const watched = (units: Readonly<Record<string, string>>): readonly string[]|null => {
    const found = matched(units);
    if (found === null) return null;
    if (extra.length === 0) return found;
    let list = watchCache.get(units);
    if (list === undefined) {
      list = found.length > 0 ? [...found, ...extra] : found;
      watchCache.set(units, list);
    }
    return list;
  };
  return {matched, watched};
}

const labelKeysCache = new WeakMap<object, readonly string[]>();
function cachedLabelKeys(labels: Readonly<Record<string, string[]>>): readonly string[]|null {
  if (!Object.isFrozen(labels)) return null;
  let keys = labelKeysCache.get(labels);
  if (keys === undefined) {
    keys = Object.keys(labels);
    labelKeysCache.set(labels, keys);
  }
  return keys;
}

function enumLabel(s: Snapshot|null, name: string, value: number): string {
  const labels = s?.labels[name];
  if (labels && Number.isInteger(value) && value >= 0 && value < labels.length)
    return labels[value];
  return String(value);
}

// A set bit list for a fault/status mask, "cleared" when the mask is zero.
function maskDetail(value: bigint): string {
  const bits: number[] = [];
  let v = value;
  for (let i = 0; i < 64 && v !== 0n; i++) {
    if (v & 1n) bits.push(i);
    v >>= 1n;
  }
  return bits.length ? `bits: ${bits.join(', ')}` : 'cleared';
}

function categoryFor(name: string): EventCategory {
  if (name.startsWith(DS)) return 'driver_station';
  if (name.startsWith('hw/status/')) {
    const rest = name.slice('hw/status/'.length);
    if (rest.startsWith('battery') || rest.startsWith('brownout') || rest.startsWith('can_'))
      return 'power';
    return 'hardware';
  }
  if (name.startsWith('hw/')) return 'hardware';
  return 'mechanism';
}

// Bits newly set in a hardware mask (a warning) and bits newly cleared (news),
// each listed after `prefix` in its event's detail.
function maskEdge(id: string, channel: string, setTitle: string,
                  clearedTitle: string, prefix: string): FrameDetector {
  const watched = [channel];
  return {
    id,
    watchedChannels: () => watched,
    detect(prev, next) {
      const a = val(prev, channel), b = val(next, channel);
      if (a === undefined || b === undefined || a === b ||
          !Number.isFinite(a) || !Number.isFinite(b) || a < 0 || b < 0) return NO_DRAFTS;
      const before = BigInt(Math.trunc(a)), after = BigInt(Math.trunc(b));
      const added = after & ~before, cleared = before & ~after;
      if (!added && !cleared) return NO_DRAFTS;
      return [
        ...(added ? [{
          severity: 'warn' as const, category: 'hardware' as const,
          title: setTitle, detail: `${prefix}${maskDetail(added)}`,
          channel
        }] : []),
        ...(cleared ? [{
          severity: 'info' as const, category: 'hardware' as const,
          title: clearedTitle, detail: `${prefix}${maskDetail(cleared)}`,
          channel
        }] : [])
      ];
    }
  };
}

// A boolean edge on one channel, both directions.
function boolEdge(id: string, channel: string, category: EventCategory,
                  onTitle: string, offTitle: string, onSeverity: Severity,
                  offSeverity: Severity): FrameDetector {
  const watched = [channel];
  return {
    id,
    watchedChannels: () => watched,
    detect(prev, next) {
      const a = val(prev, channel), b = val(next, channel);
      if (a === undefined || b === undefined || a === b ||
          !Number.isFinite(a) || !Number.isFinite(b)) return NO_DRAFTS;
      if (b === 1) return [{severity: onSeverity, category, title: onTitle, channel}];
      return [{severity: offSeverity, category, title: offTitle, channel}];
    }
  };
}

// A counter detector that reports RUNS rather than increments: a steady
// increase is one event when it starts and one when it has stopped advancing
// for a second, never one per increment. A counter that ticks at 80 Hz must
// not flood the event log while a robot sits disabled refusing commands.
const STOP_AFTER_NS = 1_000_000_000n;
const CLASSIFY_AFTER_NS = 500_000_000n;
const REJECT_SPIKE_MIN_DELTA = 5;
const REJECT_SPIKE_WINDOW_NS = 500_000_000n;
const REJECT_SPIKE_BURST_DELTA = 10;

type Run = {
  severity: Severity;
  startValue: number;
  startTime_ns: bigint;
  lastValue: number;
  lastAdvance_ns: bigint;
  // The start event has not been emitted yet: the detector is still observing
  // the run to classify it (see `defer`/`classifyStart`).
  pending: boolean;
  // Every frame since the run began advanced the counter; a steady frame
  // breaks the streak, so a deferred run only classifies "warn" while this
  // stays true.
  stillIncreasing: boolean;
  enabledSince_ns: bigint|null;
  sawKnownMode: boolean;
};

// An event draft carrying its own stamp. A deferred start event is classified
// after the run begins but belongs at the run's true start time, so the engine
// stamps it there rather than at the frame that decided it.
export type StampedDraft = EventDraft & {t0_ns?: string};

type IncrementOptions = {
  id: string;
  match: (name: string) => boolean;
  severity: Severity;
  category: EventCategory;
  // Matched channels whose start event is deferred until the run is
  // classified. Used by the gateway's rejected-command counter: a disable
  // transition refuses commands in flight, and the run's first frame still
  // reads an enabled Driver Station mode.
  defer?: (name: string) => boolean;
  // Decides the start event from the run observed so far. Returns a stamped
  // draft once the run is classifiable, or null to keep observing.
  classifyStart?: (name: string, run: Run, frame: Snapshot) => StampedDraft|null;
  // When true, a deferred run that ends without ever being classified is
  // silently dropped instead of emitting an informational fallback event.
  suppressUnclassified?: boolean;
};

function incrementDetector(options: IncrementOptions): FrameDetector & {reset(): void} {
  const runs = new Map<string, Run>();
  const cache = cachedChannelMatches(options.match, options.defer ? DS_MODE_CHANNELS : []);
  // A run ending is news, not a fault: the run's start event already carried
  // its severity.
  const stopDraft = (name: string, run: Run, ts: bigint): EventDraft => ({
    severity: 'info',
    category: options.category,
    title: `${name} stopped increasing`,
    detail: `+${run.lastValue - run.startValue} over ${
        (Number(ts - run.startTime_ns) / 1e9).toFixed(1)} s`,
    channel: name
  });
  return {
    id: options.id,
    watchedChannels: units => cache.watched(units),
    detect(prev, next) {
      const candidates =
          isDictionaryChannels(next.channels) ? cache.matched(next.units) : null;
      if (candidates !== null && candidates.length === 0 && runs.size === 0) {
        return NO_DRAFTS;
      }
      let drafts: StampedDraft[]|null = null;
      const pushDraft = (draft: StampedDraft) => {
        if (drafts === null) drafts = [draft];
        else drafts.push(draft);
      };
      let ts: bigint|null = null;
      const getTs = () => ts ?? (ts = BigInt(next.timestamp_ns));
      const handleChannel = (name: string, value: number) => {
        const previous = prev?.channels[name];
        let run = runs.get(name);
        if (!run) {
          if (previous === undefined || !Number.isFinite(value) ||
              !Number.isFinite(previous) || value <= previous)
            return;
          const nowTs = getTs();
          const mode = driverStationMode(next);
          run = {
            severity: options.severity,
            startValue: previous,
            startTime_ns: nowTs,
            lastValue: value,
            lastAdvance_ns: nowTs,
            pending: options.defer?.(name) ?? false,
            stillIncreasing: true,
            enabledSince_ns:
                (mode === 'autonomous' || mode === 'teleop' || mode === 'test') ? nowTs : null,
            sawKnownMode: mode !== null
          };
          runs.set(name, run);
          if (!run.pending)
            pushDraft({
              severity: run.severity,
              category: options.category,
              title: `${name} increasing`,
              channel: name
            });
          return;
        }

        const nowTs = getTs();
        const finiteVal = Number.isFinite(value);
        const advanced = finiteVal && value > run.lastValue;
        if (advanced) {
          run.lastValue = value;
          run.lastAdvance_ns = nowTs;
        } else {
          run.stillIncreasing = false;
          if (finiteVal && value < run.lastValue) {
            run.lastValue = value;
            run.lastAdvance_ns = nowTs;
          }
        }

        if (run.pending) {
          const classified = options.classifyStart?.(name, run, next) ?? null;
          if (classified) {
            pushDraft(classified);
            run.pending = false;
            run.severity = classified.severity;
          } else if (!advanced && nowTs - run.lastAdvance_ns >= STOP_AFTER_NS) {
            if (!options.suppressUnclassified) {
              // A pending run never accumulated enough observed enabled time
              // to justify a warning; unknown state is not evidence of a fault.
              pushDraft({
                severity: 'info',
                category: options.category,
                title: `${name} increasing`,
                detail: run.sawKnownMode ? 'insufficient continuously enabled observations' :
                    'the robot state was unknown throughout the run',
                channel: name,
                t0_ns: run.startTime_ns.toString()
              });
              pushDraft(stopDraft(name, run, nowTs));
            }
            runs.delete(name);
            return;
          }
        }

        if (!run.pending && !advanced && nowTs - run.lastAdvance_ns >= STOP_AFTER_NS) {
          pushDraft(stopDraft(name, run, nowTs));
          runs.delete(name);
        }
      };

      const ch = next.channels;
      if (candidates !== null) {
        for (let i = 0; i < candidates.length; i++) {
          const name = candidates[i];
          const value = ch[name];
          if (value !== undefined) handleChannel(name, value);
        }
      } else {
        for (const name of Object.keys(ch)) {
          if (!options.match(name)) continue;
          handleChannel(name, ch[name]);
        }
      }
      // Close runs whose channel disappeared from the frame past STOP_AFTER_NS
      // so stale entries never linger in `runs` across channel/dictionary churn.
      if (runs.size > 0) {
        const nowTs = getTs();
        for (const [name, run] of runs) {
          if (Object.hasOwn(ch, name)) continue;
          run.stillIncreasing = false;
          if (nowTs - run.lastAdvance_ns < STOP_AFTER_NS) continue;
          if (run.pending) {
            if (options.suppressUnclassified) {
              runs.delete(name);
              continue;
            }
            pushDraft({
              severity: 'info',
              category: options.category,
              title: `${name} increasing`,
              detail: run.sawKnownMode ? 'insufficient continuously enabled observations' :
                  'the robot state was unknown throughout the run',
              channel: name,
              t0_ns: run.startTime_ns.toString()
            });
          }
          pushDraft(stopDraft(name, run, nowTs));
          runs.delete(name);
        }
      }
      return drafts ?? NO_DRAFTS;
    },
    hasActiveRuns() {
      return runs.size > 0;
    },
    reset() {
      runs.clear();
    }
  };
}

// Fresh detector instances per engine, so the stateful counter detectors do
// not leak run state between a store and a test, or between two stores.
export function createFrameDetectors(): FrameDetector[] {
  const drivetrainValidCache =
      cachedChannelMatches(name => /\/state\/(modules_valid|yaw_valid)$/.test(name));
  const healthEdgeCache =
      cachedChannelMatches(name => /\/status\/healthy$/.test(name));
  const estimatorCache =
      new WeakMap<object, {
        entries: readonly {name: string; owner: string; accepted: string}[];
        watched: readonly string[];
        presence: readonly string[];
      }>();
  const estimatorFor = (units: Readonly<Record<string, string>>) => {
    if (!Object.isFrozen(units)) return null;
    let cached = estimatorCache.get(units);
    if (cached === undefined) {
      const entries: {name: string; owner: string; accepted: string}[] = [];
      const watched: string[] = [];
      const presence: string[] = [];
      for (const name in units) {
        const m = /^(.+?)\/state(?:\/.+)?\/valid$/.exec(name);
        if (!m) continue;
        const owner = m[1];
        const accepted = name.replace(/valid$/, 'observation_accepted_count');
        entries.push({name, owner, accepted});
        watched.push(name);
        presence.push(accepted);
      }
      cached = {entries, watched, presence};
      estimatorCache.set(units, cached);
    }
    return cached;
  };
  return [
  // The one Driver Station detector. Every DS state change is a transition of
  // driverStationMode, so a single detector reports disconnected, e-stop,
  // disabled and enabled without duplicating a transition across four.
  {
    id: 'ds-mode',
    watchedChannels: () => DS_MODE_CHANNELS,
    detect(prev, next) {
      if (prev === null) return NO_DRAFTS;  // no previous mode at a stream start
      const a = driverStationMode(prev), b = driverStationMode(next);
      if (a === b || a === null || b === null) return NO_DRAFTS;
      const draft: EventDraft = {
        severity: 'info',
        category: 'driver_station',
        title: b === 'disconnected' ? 'Driver Station disconnected' :
               b === 'estop'         ? 'E-stop' :
               b === 'disabled'      ? 'Disabled' :
                                       `Enabled · ${b}`
      };
      if (b === 'disconnected') draft.severity = 'warn';
      else if (b === 'estop') draft.severity = 'error';
      if (a === 'estop' || a === 'disconnected') draft.detail = `from ${a}`;
      return [draft];
    }
  },
  // FMS attach/detach.
  boolEdge('ds-fms', DS + 'fms_attached', 'driver_station',
           'FMS attached', 'FMS detached', 'info', 'info'),
  // Brownout: start is an error, recovery is info.
  boolEdge('power-brownout', 'hw/status/brownout', 'power',
           'Brownout', 'Brownout cleared', 'error', 'info'),
  // The RoboRIO's acknowledgement of the configuration push lost/regained.
  boolEdge('link-configured', 'hw/status/configured', 'hardware',
           'Config acknowledged', 'Config not acknowledged', 'info', 'warn'),
  // Bridge-to-RoboRIO clock synchronization lost/regained.
  boolEdge('hw-clock-offset-valid', 'hw/status/clock_offset_valid', 'hardware',
           'Clock offset valid', 'Clock offset invalid', 'info', 'warn'),
  boolEdge('hw-clock-unsynced', 'hw/status/alert_error_clock_unsynced', 'hardware',
           'Clock unsynced', 'Clock synced', 'error', 'info'),
  // Motor faults distinguish newly set bits from resolved bits.
  maskEdge('link-fault-mask', 'hw/status/motor_fault_mask',
           'Motor fault bits set', 'Motor fault bits resolved', ''),
  // A bit is set only while that subsystem's requests have been silent for
  // its owner timeout on a ready link (bit i: the i-th actuator-owning
  // subsystem in sorted name order), and every bit clears while the gateway
  // is not configured: a set bit is the problem, a cleared one its end.
  maskEdge('link-timeout-mask', 'hw/status/timed_out_mask',
           'Subsystem requests timed out', 'Subsystem request timeouts cleared',
           'subsystem '),
  // Link counters, reported as runs: gateway counts and identity rejections
  // (warn: an obsolete request from before a reconfiguration or epoch change
  // is dropped by design), ownership rejections (error: a subsystem
  // addressed a device it does not own), clock resets (info). `gateway_rejected_command_count`
  // is deferred and classified. The gateway counts every refused command
  // except an all-neutral one (REQ-SAFE-17, Gateway::Accept) that is current
  // and refused because it is disabled, uncommissioned, unconfigured,
  // configuring, faulted or in total feedback loss, or whose only mismatch is
  // an older nonzero epoch while no command is in force (in flight across an
  // enable or a disable). The run is only a warning when the Driver Station
  // stays enabled for half a second of continuous increments.
  incrementDetector({
    id: 'counter-gateway',
    match: name => /^hw\/status\/gateway_[^/]*_count$/.test(name),
    severity: 'warn',
    category: 'hardware',
    defer: name => name === 'hw/status/gateway_rejected_command_count',
    classifyStart(name, run, frame) {
      const mode = driverStationMode(frame);
      if (mode === null) {
        run.enabledSince_ns = null;
        return null;
      }
      run.sawKnownMode = true;
      const enabled =
          mode === 'autonomous' || mode === 'teleop' || mode === 'test';
      if (!enabled) {
        return {
          severity: 'info',
          category: 'hardware',
          title: 'Commands refused while not enabled',
          detail: 'the gateway is refusing commands while the robot is not enabled',
          t0_ns: run.startTime_ns.toString()
        };
      }
      if (run.enabledSince_ns === null)
        run.enabledSince_ns = BigInt(frame.timestamp_ns);
      if (run.stillIncreasing &&
          BigInt(frame.timestamp_ns) - run.enabledSince_ns >= CLASSIFY_AFTER_NS) {
        return {
          severity: 'warn',
          category: 'hardware',
          title: `${name} increasing`,
          t0_ns: run.startTime_ns.toString()
        };
      }
      return null;
    }
  }),
  incrementDetector({
    id: 'counter-identity',
    match: name => /(^|\/)identity_rejected_count$/.test(name),
    severity: 'warn',
    category: 'hardware'
  }),
  incrementDetector({
    id: 'counter-ownership',
    match: name => /(^|\/)ownership_rejected_count$/.test(name),
    severity: 'error',
    category: 'hardware'
  }),
  incrementDetector({
    id: 'counter-clock-resets',
    match: name => /(^|\/)clock_resets_count$/.test(name),
    severity: 'info',
    category: 'hardware'
  }),
  // Bridge UDP socket and incoming State loss counters, reported as runs.
  incrementDetector({
    id: 'counter-udp-link',
    match: name => /^hw\/status\/(socket_send_failures_count|state_sequence_gaps_count|state_decode_failures_count)$/.test(name),
    severity: 'warn',
    category: 'hardware'
  }),
  // CAN bus-off (error) and TX buffer full (warn) counters, reported as runs.
  incrementDetector({
    id: 'counter-can-bus-off',
    match: name => /(^|\/)bus_off_count$/.test(name),
    severity: 'error',
    category: 'hardware'
  }),
  incrementDetector({
    id: 'counter-can-tx-full',
    match: name => /(^|\/)transmit_buffer_full_count$/.test(name),
    severity: 'warn',
    category: 'hardware'
  }),
  // Estimator observation rejections: ignore isolated outliers and warn on
  // sustained spikes (>= REJECT_SPIKE_MIN_DELTA over >= REJECT_SPIKE_WINDOW_NS,
  // or a rapid burst >= REJECT_SPIKE_BURST_DELTA).
  incrementDetector({
    id: 'estimator-observation-rejected-spike',
    match: name => /\/state\/(?:.+\/)?observation_rejected_count$/.test(name),
    severity: 'warn',
    category: 'estimator',
    defer: () => true,
    suppressUnclassified: true,
    classifyStart(name, run, frame) {
      const delta = run.lastValue - run.startValue;
      const elapsedNs = BigInt(frame.timestamp_ns) - run.startTime_ns;
      if (delta >= REJECT_SPIKE_BURST_DELTA ||
          (delta >= REJECT_SPIKE_MIN_DELTA && elapsedNs >= REJECT_SPIKE_WINDOW_NS)) {
        return {
          severity: 'warn',
          category: 'estimator',
          title: `${name} sustained spike`,
          detail: `+${delta} rejections`,
          channel: name,
          t0_ns: run.startTime_ns.toString()
        };
      }
      return null;
    }
  }),
  // Camera capture stalls and V4L2/backend control failures, reported as runs.
  incrementDetector({
    id: 'counter-camera',
    match: name => /\/(status|state)\/(stall_count|control_failure_count)$/.test(name),
    severity: 'warn',
    category: 'vision'
  }),
  // Drivetrain validity flags (`*/state/modules_valid`, `*/state/yaw_valid`):
  // warn when either drops false.
  {
    id: 'drivetrain-valid-edge',
    watchedChannels: units => drivetrainValidCache.watched(units),
    detect(prev, next) {
      if (prev === null) return NO_DRAFTS;
      const candidates =
          isDictionaryChannels(next.channels) ? drivetrainValidCache.matched(next.units) : null;
      let drafts: EventDraft[]|null = null;
      if (candidates !== null) {
        for (let i = 0; i < candidates.length; i++) {
          const name = candidates[i];
          const b = next.channels[name];
          if (b !== 0) continue;
          const a = prev.channels[name];
          if (a === undefined || a === b) continue;
          const d: EventDraft = {
            severity: 'warn', category: 'mechanism',
            title: `${name} invalid`, channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      } else {
        for (const name of Object.keys(next.channels)) {
          if (!/\/state\/(modules_valid|yaw_valid)$/.test(name)) continue;
          const a = val(prev, name), b = val(next, name);
          if (a === undefined || b === undefined || a === b || b !== 0) continue;
          const d: EventDraft = {
            severity: 'warn', category: 'mechanism',
            title: `${name} invalid`, channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      }
      return drafts ?? NO_DRAFTS;
    }
  },
  // Any `*/status/healthy` edge: warn when it turns false.
  {
    id: 'health-edge',
    watchedChannels: units => healthEdgeCache.watched(units),
    detect(prev, next) {
      if (prev === null) return NO_DRAFTS;
      const candidates =
          isDictionaryChannels(next.channels) ? healthEdgeCache.matched(next.units) : null;
      let drafts: EventDraft[]|null = null;
      if (candidates !== null) {
        for (let i = 0; i < candidates.length; i++) {
          const name = candidates[i];
          const b = next.channels[name];
          if (b !== 0) continue;
          const a = prev.channels[name];
          if (a === undefined || a === b) continue;
          const d: EventDraft = {
            severity: 'warn', category: categoryFor(name),
            title: `${name} unhealthy`, channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      } else {
        for (const name of Object.keys(next.channels)) {
          if (!/\/status\/healthy$/.test(name)) continue;
          const a = val(prev, name), b = val(next, name);
          if (a === undefined || b === undefined || a === b || b !== 0) continue;
          const d: EventDraft = {
            severity: 'warn', category: categoryFor(name),
            title: `${name} unhealthy`, channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      }
      return drafts ?? NO_DRAFTS;
    }
  },
  // Any estimator's `*/state/valid` edge: warn when it turns false.
  {
    id: 'estimator-valid-edge',
    watchedChannels: units => estimatorFor(units)?.watched ?? null,
    watchedPresenceChannels: units => estimatorFor(units)?.presence ?? null,
    detect(prev, next) {
      if (prev === null) return NO_DRAFTS;
      const cached =
          isDictionaryChannels(next.channels) ? estimatorFor(next.units) : null;
      let drafts: EventDraft[]|null = null;
      if (cached !== null) {
        const entries = cached.entries;
        for (let i = 0; i < entries.length; i++) {
          const entry = entries[i];
          const b = next.channels[entry.name];
          if (b !== 0) continue;
          const a = prev.channels[entry.name];
          if (a === undefined || a === b) continue;
          if (!Object.hasOwn(next.channels, entry.accepted)) continue;
          const d: EventDraft = {
            severity: 'warn', category: 'estimator',
            title: `${entry.owner} invalid`, channel: entry.name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      } else {
        for (const name of Object.keys(next.channels)) {
          const m = /^(.+?)\/state(?:\/.+)?\/valid$/.exec(name);
          if (!m) continue;
          const owner = m[1];
          if (!Object.hasOwn(next.channels,
                             name.replace(/valid$/, 'observation_accepted_count')))
            continue;
          const a = val(prev, name), b = val(next, name);
          if (a === undefined || b === undefined || a === b || b !== 0) continue;
          const d: EventDraft = {
            severity: 'warn', category: 'estimator',
            title: `${owner} invalid`, channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
      }
      return drafts ?? NO_DRAFTS;
    }
  },
  // Any enum-labelled channel changing value, with the old and new labels.
  {
    id: 'enum-change',
    watchedChannels: (_units, labels) => cachedLabelKeys(labels),
    detect(prev, next) {
      if (prev === null) return NO_DRAFTS;
      let drafts: EventDraft[]|null = null;
      const sameFrozen = prev.labels === next.labels ? cachedLabelKeys(next.labels) : null;
      if (sameFrozen !== null) {
        const pCh = prev.channels;
        const nCh = next.channels;
        for (let i = 0; i < sameFrozen.length; i++) {
          const name = sameFrozen[i];
          const a = pCh[name], b = nCh[name];
          if (a === undefined || b === undefined || a === b ||
              !Number.isFinite(a) || !Number.isFinite(b)) continue;
          const d: EventDraft = {
            severity: 'info',
            category: categoryFor(name),
            title: `${name} changed`,
            detail: `${enumLabel(prev, name, a)} → ${enumLabel(next, name, b)}`,
            channel: name
          };
          if (drafts === null) drafts = [d];
          else drafts.push(d);
        }
        return drafts ?? NO_DRAFTS;
      }
      const seen = new Set<string>();
      for (const name of Object.keys(prev.labels)) seen.add(name);
      for (const name of Object.keys(next.labels)) seen.add(name);
      for (const name of seen) {
        const a = val(prev, name), b = val(next, name);
        if (a === undefined || b === undefined || a === b ||
            !Number.isFinite(a) || !Number.isFinite(b)) continue;
        const d: EventDraft = {
          severity: 'info',
          category: categoryFor(name),
          title: `${name} changed`,
          detail: `${enumLabel(prev, name, a)} → ${enumLabel(next, name, b)}`,
          channel: name
        };
        if (drafts === null) drafts = [d];
        else drafts.push(d);
      }
      return drafts ?? NO_DRAFTS;
    }
  }
  ];
}

export const FRAME_DETECTORS: FrameDetector[] = createFrameDetectors();

function selectionKey(selection: SystemSelection): string {
  return [...selection.sources].sort().join('\u0000');
}

export const SYSTEM_DETECTORS: SystemDetector[] = [
  // Node liveness: alive -> dead is an error, dead -> alive is info.
  {
    id: 'node-alive',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || before.alive === node.alive) continue;
        drafts.push(node.alive ? {
          severity: 'info', category: 'system', title: `${node.name} alive`
        } : {
          severity: 'error', category: 'system', title: `${node.name} stopped responding`
        });
      }
      return drafts;
    }
  },
  // pid or generation change within one launcher session: the node was
  // replaced. A different session id is a new launch, not a restart.
  {
    id: 'node-restarted',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before) continue;
        if (before.session_id !== node.session_id) {
          drafts.push({
            severity: 'info',
            category: 'system',
            title: `${node.name} started in a new session`,
            detail: `session ${before.session_id} → ${node.session_id}`
          });
        } else if (before.pid !== node.pid || before.generation !== node.generation) {
          drafts.push({
            severity: 'warn',
            category: 'system',
            title: `${node.name} restarted`,
            detail: `pid ${before.pid} → ${node.pid}`
          });
        }
      }
      return drafts;
    }
  },
  // Target selection change: who drives a subsystem.
  {
    id: 'target-selection',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before) continue;
        const beforeSelections = new Map(before.selections.map(
            (s, i) => [`${i}:${selectionKey(s)}`, s]));
        for (const [i, selection] of node.selections.entries()) {
          const prior = beforeSelections.get(`${i}:${selectionKey(selection)}`);
          if (prior && prior.selected !== selection.selected) {
            drafts.push({
              severity: 'info',
              category: 'system',
              title: `${node.name} now driven by ${selection.selected ?? 'none'}`
            });
          }
        }
      }
      return drafts;
    }
  }
];

export type ManifestDetector = {
  id: string;
  detect(prev: SessionManifest|null, next: SessionManifest): EventDraft[];
};

function isRealtimeRefused(node: ManifestNode): boolean {
  return node.realtime === 'refused' || node.realtime === 'partial' ||
      Boolean(node.realtime_refused);
}

// Detectors over session-manifest updates: the launcher restarts a node and
// flips its failure/supervision flags, and the manifest is the only place
// they are visible.
export const MANIFEST_DETECTORS: ManifestDetector[] = [
  {
    id: 'manifest-node',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before) continue;
        if (node.restart_count > before.restart_count) {
          drafts.push({
            severity: 'warn',
            category: 'system',
            title: `${node.name} restarted (${node.restart_count})`
          });
        }
        if (!before.recorder_failed && node.recorder_failed) {
          drafts.push({
            severity: 'error',
            category: 'system',
            title: `${node.name} failed`
          });
        }
      }
      return drafts;
    }
  },
  {
    id: 'manifest-quarantined',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || before.quarantined || !node.quarantined) continue;
        drafts.push({
          severity: 'error',
          category: 'system',
          title: `${node.name} quarantined`
        });
      }
      return drafts;
    }
  },
  {
    id: 'manifest-log-capped',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || before.log_capped || !node.log_capped) continue;
        drafts.push({
          severity: 'warn',
          category: 'system',
          title: `${node.name} event log capped`
        });
      }
      return drafts;
    }
  },
  {
    id: 'manifest-log-gap',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || before.log_gap || !node.log_gap) continue;
        drafts.push({
          severity: 'warn',
          category: 'system',
          title: `${node.name} event log gap`
        });
      }
      return drafts;
    }
  },
  {
    id: 'manifest-endpoint-mismatch',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || before.endpoint_mismatch || !node.endpoint_mismatch) continue;
        drafts.push({
          severity: 'error',
          category: 'system',
          title: `${node.name} endpoint mismatch`
        });
      }
      return drafts;
    }
  },
  {
    id: 'manifest-realtime',
    detect(prev, next) {
      const drafts: EventDraft[] = [];
      for (const node of next.nodes) {
        const before = prev?.nodes.find(n => n.name === node.name);
        if (!before || isRealtimeRefused(before) || !isRealtimeRefused(node)) continue;
        const actuation = node.loop_tier === 'control' || node.loop_tier === 'bridge';
        const draft: EventDraft = {
          severity: actuation ? 'error' : 'warn',
          category: 'system',
          title: `${node.name} realtime ${node.realtime === 'partial' ? 'partial' : 'refused'}`
        };
        if (node.realtime_refused) draft.detail = node.realtime_refused;
        drafts.push(draft);
      }
      return drafts;
    }
  }
];
