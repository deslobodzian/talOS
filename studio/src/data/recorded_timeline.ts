// Pure timeline, gap, mode-band, alert-latch, and scrub-bar mark projections
// for recorded sessions (read from studio_review's bounds.json and
// timeline.json). Re-exported by recorded.ts so callers keep one import path.

import {AlertLevel} from '../generated/talos/telemetry/alert-level';
import {
  alertText,
  compareAlerts,
  matchBegins,
  newMatchState,
  type AlertLatch,
  type LatchedAlert
} from './alerts';
import type {
  ReviewAlertInterval,
  ReviewBounds,
  ReviewTimeline,
  TimelineAlertLevel,
  TimelineMode
} from './review';
import type {
  DriverStationMode,
  EventCategory,
  ModeBand,
  RobotEvent,
  Severity
} from './types';

const NO_BANDS: ModeBand[] = [];

export const EMPTY_TIMELINE: ReviewTimeline = {
  hardware_not_decoded: false,
  modes: [],
  modes_dropped: 0,
  alerts: [],
  alerts_dropped: 0,
  runs: [],
  runs_dropped: 0
};

export function gapCount(n: number): string {
  return n === 0 ? '' : n === 1 ? ' · 1 log gap' : ` · ${n} log gaps`;
}

// The narrowest gap band, as a fraction of the scrub bar, so a gap of a few
// dropped records is still visible over a long session.
export const GAP_MIN_WIDTH = 0.004;

// A gap's band on the scrub bar: left and width as fractions of the session,
// and the tooltip naming what was lost (REQ-OPS-41).
export type GapBand = {left: number; width: number; title: string};

function fraction(bounds: ReviewBounds) {
  const start = BigInt(bounds.start_ns);
  const span = Number(BigInt(bounds.end_ns) - start);
  return {
    start,
    at: (t: string) => span <= 0 ? 0 :
        Math.min(1, Math.max(0, Number(BigInt(t) - start) / span)),
    offsetS: (t: string) => (Number(BigInt(t) - start) / 1e9).toFixed(3)
  };
}

export function gapBands(bounds: ReviewBounds): GapBand[] {
  const f = fraction(bounds);
  return bounds.gaps.map(g => {
    const width = Math.max(GAP_MIN_WIDTH, f.at(g.end_ns) - f.at(g.start_ns));
    const left = Math.min(f.at(g.start_ns), 1 - width);
    const seconds = (Number(BigInt(g.end_ns) - BigInt(g.start_ns)) / 1e9).toFixed(3);
    return {
      left, width,
      title: `log gap in ${g.process}: ${seconds} s, lost ${g.records} records, ` +
          `${g.dispatches} dispatches, ${g.sends} sends` +
          (g.closed_at_flush ? '; closed at the stop' : '')
    };
  });
}

const TIMELINE_TO_DS_MODE: Record<TimelineMode, DriverStationMode> = {
  disabled: 'disabled',
  teleop: 'teleop',
  auto: 'autonomous',
  test: 'test',
  estop: 'estop'
};

const TIMELINE_TO_ALERT_LEVEL: Record<TimelineAlertLevel, AlertLevel> = {
  error: AlertLevel.Error,
  warning: AlertLevel.Warning,
  info: AlertLevel.Info
};

const ALERT_TO_SEVERITY: Record<TimelineAlertLevel, Severity> = {
  error: 'error',
  warning: 'warn',
  info: 'info'
};

const CLEAN_RUN_REASONS: ReadonlySet<string> = new Set(['stop', 'exit', 'running']);

export const isUncleanRunExit = (reason: string, end_ns: string|null): boolean =>
    end_ns !== null && !CLEAN_RUN_REASONS.has(reason);

function alertCategory(channel: string): EventCategory {
  if (channel.startsWith('hw/status/')) {
    const rest = channel.slice('hw/status/'.length);
    if (rest.startsWith('battery') || rest.startsWith('brownout') || rest.startsWith('can_'))
      return 'power';
    return 'hardware';
  }
  if (channel.startsWith('hw/')) return 'hardware';
  return 'system';
}

function modeEventTitle(mode: DriverStationMode): string {
  if (mode === 'estop') return 'E-stop';
  if (mode === 'disabled') return 'Disabled';
  return `Enabled · ${mode}`;
}

export function timelineModeBands(timeline: ReviewTimeline): ModeBand[] {
  if (timeline.hardware_not_decoded) return NO_BANDS;
  return timeline.modes.map(m => ({
    start_ns: m.start_ns,
    end_ns: m.end_ns,
    mode: TIMELINE_TO_DS_MODE[m.mode]
  }));
}

const alertActiveAtEnd = (a: ReviewAlertInterval, sessionEnd: bigint): boolean =>
    a.active_at_end !== undefined ? a.active_at_end : BigInt(a.end_ns) >= sessionEnd;

export function timelineEvents(bounds: ReviewBounds, timeline: ReviewTimeline): RobotEvent[] {
  const out: RobotEvent[] = [];
  let seq = 0;
  const add = (tag: string, t_ns: string, severity: Severity,
               category: EventCategory, title: string, detail?: string,
               channel?: string) => {
    const event: RobotEvent = {
      id: `recorded-${tag}:${t_ns}:${++seq}`,
      t_ns,
      severity,
      category,
      title
    };
    if (detail !== undefined) event.detail = detail;
    if (channel !== undefined) event.channel = channel;
    out.push(event);
  };

  // Mode transitions (or one explicit notice when hardware was not decoded,
  // never misreporting undecoded hardware as disabled; REQ-OPS-51).
  if (timeline.hardware_not_decoded) {
    add('hw-not-decoded', bounds.start_ns, 'warn', 'hardware',
        'Hardware packets not decoded',
        bounds.hardware_not_decoded ?? 'Driver Station modes unavailable');
  } else {
    for (let i = 0; i < timeline.modes.length; i++) {
      const m = timeline.modes[i];
      const dsMode = TIMELINE_TO_DS_MODE[m.mode];
      const prev = i > 0 ? timeline.modes[i - 1] : null;
      if (!prev || prev.mode !== m.mode) {
        const severity: Severity = dsMode === 'estop' ? 'error' : 'info';
        const detail = prev?.mode === 'estop' ? 'from estop' :
            m.fms ? 'FMS attached' : undefined;
        add('mode', m.start_ns, severity, 'driver_station',
            modeEventTitle(dsMode), detail);
      }
      if (prev && prev.fms !== m.fms) {
        add('fms', m.start_ns, 'info', 'driver_station',
            m.fms ? 'FMS attached' : 'FMS detached');
      }
    }
  }

  // Alert activations and clears from timeline.alerts (REQ-OPS-37).
  const sessionEnd = BigInt(bounds.end_ns);
  for (const a of timeline.alerts) {
    const levelEnum = TIMELINE_TO_ALERT_LEVEL[a.level];
    const owner = a.channel.slice(0, Math.max(0, a.channel.indexOf('/')));
    const text = alertText(a.channel, levelEnum);
    const label = owner ? `${owner}: ${text}` : text;
    const category = alertCategory(a.channel);
    add('alert-on', a.start_ns, ALERT_TO_SEVERITY[a.level], category, label,
        `alert raised (${a.level})`, a.channel);
    if (!alertActiveAtEnd(a, sessionEnd)) {
      const seconds = (Number(BigInt(a.end_ns) - BigInt(a.start_ns)) / 1e9).toFixed(3);
      add('alert-off', a.end_ns, 'info', category, `${label} cleared`,
          `active ${seconds} s`, a.channel);
    }
  }

  // Node restarts (non-initial runs) and unclean run exits from manifest runs[].
  const priorRun = new Map<string, {count: number; reason: string}>();
  for (const run of timeline.runs) {
    const seen = priorRun.get(run.node);
    const runNumber = (seen?.count ?? 0) + 1;
    if (seen) {
      add('run-restart', run.start_ns, 'warn', 'system',
          `${run.node} restarted (run ${runNumber})`,
          seen.reason ? `after ${seen.reason.replace(/_/g, ' ')}` : undefined);
    }
    if (isUncleanRunExit(run.reason, run.end_ns)) {
      add('run-exit', run.end_ns!, 'error', 'system',
          `${run.node} ${run.reason.replace(/_/g, ' ')}`,
          `run ${runNumber}`);
    }
    priorRun.set(run.node, {count: runNumber, reason: run.reason});
  }

  // Log gaps from bounds.gaps (REQ-OPS-41).
  for (const g of bounds.gaps) {
    const seconds = (Number(BigInt(g.end_ns) - BigInt(g.start_ns)) / 1e9).toFixed(3);
    add('gap', g.start_ns, 'warn', 'stream', `Log gap in ${g.process}`,
        `${seconds} s, lost ${g.records} records (${g.dispatches} dispatches, ${g.sends} sends)` +
            (g.closed_at_flush ? '; closed at stop' : ''));
  }

  // Sort chronologically, keeping emission order for equal timestamps.
  out.sort((a, b) => {
    const dt = BigInt(a.t_ns) - BigInt(b.t_ns);
    return dt < 0n ? -1 : dt > 0n ? 1 : 0;
  });
  return out;
}

// The start of the match the playhead is in, by live Studio's rule
// (alerts.ts matchBegins) over timeline.json's modes in time order; null
// before the first. The timeline carries no FMS match number, so every
// reading is unkeyed: a keyed match begins at its enable here, not where its
// number changed.
function timelineMatchStart(timeline: ReviewTimeline, playhead: bigint): bigint|null {
  const state = newMatchState();
  let matchStart: bigint|null = null;
  for (const m of timeline.modes) {
    const start = BigInt(m.start_ns);
    if (start > playhead) break;
    const enabled = m.mode === 'auto' || m.mode === 'teleop' || m.mode === 'test';
    if (matchBegins(state, {enabled, autonomous: m.mode === 'auto',
                            teleop: m.mode === 'teleop', key: null}))
      matchStart = start;
  }
  return matchStart;
}

// The latch at the playhead, as live Studio's AlertTracker would hold it:
// every alert raised since the current match began, one already active when
// it began counting as raised then; before the first match, every alert
// since the session began (REQ-OPS-37).
export function timelineAlertLatch(bounds: ReviewBounds, timeline: ReviewTimeline,
                                   playhead: bigint): AlertLatch {
  const sessionEnd = BigInt(bounds.end_ns);
  const matchStart = timelineMatchStart(timeline, playhead);
  const activeAt = (a: ReviewAlertInterval, t: bigint) => {
    const start = BigInt(a.start_ns), end = BigInt(a.end_ns);
    return start <= t && (t < end || (alertActiveAtEnd(a, sessionEnd) && t <= end));
  };
  const byChannel = new Map<string, LatchedAlert>();
  for (const a of timeline.alerts) {
    const start = BigInt(a.start_ns);
    if (start > playhead) continue;
    let raised = a.start_ns;
    if (matchStart !== null && start < matchStart) {
      if (!activeAt(a, matchStart)) continue;
      raised = matchStart.toString();
    }
    const activeAtPlayhead = activeAt(a, playhead);
    const level = TIMELINE_TO_ALERT_LEVEL[a.level];
    const existing = byChannel.get(a.channel);
    if (existing) {
      existing.count++;
      if (BigInt(raised) < BigInt(existing.first_ns)) existing.first_ns = raised;
      if (BigInt(raised) > BigInt(existing.last_ns)) existing.last_ns = raised;
      existing.active = existing.active || activeAtPlayhead;
    } else {
      byChannel.set(a.channel, {
        channel: a.channel,
        level,
        owner: a.channel.slice(0, Math.max(0, a.channel.indexOf('/'))),
        text: alertText(a.channel, level),
        first_ns: raised,
        last_ns: raised,
        count: 1,
        active: activeAtPlayhead
      });
    }
  }
  return {
    matchStart_ns: matchStart === null ? null : matchStart.toString(),
    matchKey: null,
    alerts: [...byChannel.values()].sort(compareAlerts)
  };
}

export type ModeLane = {
  left: number;
  width: number;
  mode: DriverStationMode;
  fms: boolean;
  title: string;
};

export type AlertMark = {
  left: number;
  width: number;
  level: TimelineAlertLevel;
  channel: string;
  title: string;
  start_ns: string;
};

export type RestartMark = {
  left: number;
  node: string;
  kind: 'restart'|'exit';
  reason: string;
  title: string;
  t_ns: string;
};

export function recordedModeLanes(bounds: ReviewBounds,
                                  timeline: ReviewTimeline): ModeLane[] {
  if (timeline.hardware_not_decoded) return [];
  const f = fraction(bounds);
  return timeline.modes.map(m => {
    const left = f.at(m.start_ns);
    const right = f.at(m.end_ns);
    const width = Math.max(GAP_MIN_WIDTH, right - left);
    const clampedLeft = Math.min(left, 1 - width);
    const mode = TIMELINE_TO_DS_MODE[m.mode];
    const fmsLabel = m.fms ? ' (FMS)' : '';
    return {
      left: clampedLeft,
      width,
      mode,
      fms: m.fms,
      title: `${mode}${fmsLabel}: ${f.offsetS(m.start_ns)} s – ${f.offsetS(m.end_ns)} s`
    };
  });
}

export function alertMarks(bounds: ReviewBounds,
                           timeline: ReviewTimeline): AlertMark[] {
  const f = fraction(bounds);
  return timeline.alerts.map(a => {
    const left = f.at(a.start_ns);
    const width = Math.max(GAP_MIN_WIDTH, f.at(a.end_ns) - left);
    const clampedLeft = Math.min(left, 1 - width);
    const owner = a.channel.slice(0, Math.max(0, a.channel.indexOf('/')));
    const text = alertText(a.channel, TIMELINE_TO_ALERT_LEVEL[a.level]);
    const label = owner ? `${owner}: ${text}` : text;
    return {
      left: clampedLeft,
      width,
      level: a.level,
      channel: a.channel,
      start_ns: a.start_ns,
      title: `${a.level} · ${label} (${f.offsetS(a.start_ns)} s – ${f.offsetS(a.end_ns)} s)`
    };
  });
}

export function restartMarks(bounds: ReviewBounds,
                             timeline: ReviewTimeline): RestartMark[] {
  const f = fraction(bounds);
  const marks: RestartMark[] = [];
  const seenNodes = new Map<string, number>();
  for (const run of timeline.runs) {
    const count = (seenNodes.get(run.node) ?? 0) + 1;
    seenNodes.set(run.node, count);
    if (count > 1) {
      marks.push({
        left: f.at(run.start_ns),
        node: run.node,
        kind: 'restart',
        reason: run.reason,
        t_ns: run.start_ns,
        title: `${run.node} restarted (run ${count}) at ${f.offsetS(run.start_ns)} s`
      });
    }
    if (isUncleanRunExit(run.reason, run.end_ns)) {
      marks.push({
        left: f.at(run.end_ns!),
        node: run.node,
        kind: 'exit',
        reason: run.reason,
        t_ns: run.end_ns!,
        title: `${run.node} ${run.reason.replace(/_/g, ' ')} at ${f.offsetS(run.end_ns!)} s`
      });
    }
  }
  return marks;
}
