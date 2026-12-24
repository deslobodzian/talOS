// Pure presentation and execution-state helpers for the Studio Auto panel
// (REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49). Zero React or DOM imports.

import {
  type AutoStepInfo,
  type AutoStepKind,
  RAD_TO_DEG,
} from '../../data/auto_overlay';
import type {StartPose} from '../../data/disabled_writes';
import type {ChannelInfo, Series} from '../../data/types';

export type AutoPhaseTone = 'neutral'|'info'|'good'|'warn'|'bad';

export interface AutoPhaseBadge {
  label: string;
  tone: AutoPhaseTone;
  running: boolean;
}

export type StepExecutionStatus = 'pending'|'active'|'completed'|'aborted';

export interface DerivedStepStatuses {
  statuses: StepExecutionStatus[];
  activeIndex: number|null;
  source: 'telemetry'|'phase'|'estimated';
}

export interface AutoTelemetryChannels {
  phaseChannel: ChannelInfo|null;
  routineChannel: ChannelInfo|null;
  mismatchAlertChannel: ChannelInfo|null;
  stepIndexChannel: ChannelInfo|null;
}

const RUNNING_PHASES = new Set(['DRIVE', 'RUNNING', 'WAIT', 'SPINUP', 'FEED']);

export function classifyAutoPhase(phase: string|null|undefined): AutoPhaseBadge {
  const norm = (phase ?? '').trim().toUpperCase();
  if (!norm || norm === 'UNKNOWN') {
    return {label: 'UNKNOWN', tone: 'neutral', running: false};
  }
  switch (norm) {
    case 'IDLE':
      return {label: 'IDLE', tone: 'neutral', running: false};
    case 'DRIVE':
    case 'RUNNING':
    case 'SPINUP':
    case 'FEED':
      return {label: norm, tone: 'info', running: true};
    case 'WAIT':
      return {label: 'WAIT', tone: 'warn', running: true};
    case 'HOLD':
      return {label: 'HOLD', tone: 'good', running: false};
    case 'ABORTED':
      return {label: 'ABORTED', tone: 'bad', running: false};
    case 'INHIBITED':
      return {label: 'INHIBITED', tone: 'warn', running: false};
    default:
      return {label: norm, tone: 'neutral', running: false};
  }
}

export function stepKindBadge(kind: AutoStepKind): {
  label: string;
  toneClass: string;
} {
  switch (kind) {
    case 'drive':
      return {label: 'DRIVE', toneClass: 'drive'};
    case 'path':
      return {label: 'PATH', toneClass: 'path'};
    case 'action':
      return {label: 'EVENT', toneClass: 'action'};
    case 'wait':
      return {label: 'WAIT', toneClass: 'wait'};
    default:
      return {label: 'STEP', toneClass: 'other'};
  }
}

function firstStepMatchingPhase(
    steps: readonly AutoStepInfo[],
    normPhase: string): number {
  if (normPhase === 'DRIVE') {
    const idx = steps.findIndex(s => s.kind === 'drive' || s.kind === 'path');
    if (idx >= 0) return idx;
  } else if (normPhase === 'WAIT') {
    const idx = steps.findIndex(s => s.kind === 'wait');
    if (idx >= 0) return idx;
  } else if (normPhase === 'SPINUP' || normPhase === 'FEED') {
    const idx = steps.findIndex(s => s.kind === 'action');
    if (idx >= 0) return idx;
  }
  return 0;
}

// Derives per-step execution states (pending / active / completed / aborted)
// from autonomous telemetry. Prefers an explicit step-index channel when
// present, falls back to authoritative phase (IDLE/INHIBITED/HOLD) or elapsed
// running time mapped across cumulative estimated step durations.
export function deriveStepStatuses(
    steps: readonly AutoStepInfo[],
    phase: string|null|undefined,
    telemetryStepIndex: number|null,
    elapsedRunS: number|null): DerivedStepStatuses {
  const n = steps.length;
  if (n === 0) return {statuses: [], activeIndex: null, source: 'phase'};

  const norm = (phase ?? '').trim().toUpperCase();
  if (norm === 'HOLD') {
    return {
      statuses: Array<StepExecutionStatus>(n).fill('completed'),
      activeIndex: null,
      source: 'phase'
    };
  }
  if (!norm || norm === 'IDLE' || norm === 'INHIBITED' || norm === 'UNKNOWN') {
    return {
      statuses: Array<StepExecutionStatus>(n).fill('pending'),
      activeIndex: null,
      source: 'phase'
    };
  }

  const isAborted = norm === 'ABORTED';
  const buildFromIndex = (
      idx: number,
      source: DerivedStepStatuses['source']): DerivedStepStatuses => {
    const clamped = Math.max(0, Math.min(n - 1, idx));
    const statuses: StepExecutionStatus[] = steps.map((_, i) => {
      if (i < clamped) return 'completed';
      if (i === clamped) return isAborted ? 'aborted' : 'active';
      return 'pending';
    });
    return {statuses, activeIndex: clamped, source};
  };

  if (telemetryStepIndex !== null && Number.isInteger(telemetryStepIndex) &&
      telemetryStepIndex >= 0) {
    if (telemetryStepIndex >= n) {
      return {
        statuses: Array<StepExecutionStatus>(n).fill(isAborted ? 'aborted' : 'completed'),
        activeIndex: null,
        source: 'telemetry'
      };
    }
    return buildFromIndex(telemetryStepIndex, 'telemetry');
  }

  if (RUNNING_PHASES.has(norm) || isAborted) {
    if (elapsedRunS !== null && Number.isFinite(elapsedRunS) && elapsedRunS >= 0) {
      let totalEstimated = 0;
      for (const s of steps) {
        if (s.estimated_duration_s !== null && Number.isFinite(s.estimated_duration_s) &&
            s.estimated_duration_s > 0) {
          totalEstimated += s.estimated_duration_s;
        }
      }
      if (totalEstimated > 0) {
        let accum = 0;
        let idx = n - 1;
        for (let i = 0; i < n; i++) {
          const dur = steps[i].estimated_duration_s ?? 0;
          accum += dur > 0 ? dur : 0;
          if (elapsedRunS < accum || (dur === 0 && elapsedRunS <= accum)) {
            idx = i;
            break;
          }
        }
        return buildFromIndex(idx, 'estimated');
      }
    }
    return buildFromIndex(firstStepMatchingPhase(steps, norm), 'phase');
  }

  return {
    statuses: Array<StepExecutionStatus>(n).fill('pending'),
    activeIndex: null,
    source: 'phase'
  };
}

// Discovers autonomous telemetry channels by shape, without hard-coding node
// names so custom autonomous owners work identically.
export function discoverAutoTelemetry(
    dictionary: readonly ChannelInfo[]): AutoTelemetryChannels {
  const phaseChannel = dictionary.find(
      c => /^[^/]+\/state\/phase$/.test(c.name) && c.labels.length > 0) ?? null;
  const owner = phaseChannel ?
      phaseChannel.name.slice(0, phaseChannel.name.indexOf('/')) : null;

  const routines = dictionary.filter(c => /^[^/]+\/state\/routine_index$/.test(c.name));
  const routineChannel = (owner ?
      routines.find(c => c.name === `${owner}/state/routine_index`) : null) ??
      routines[0] ?? null;

  const alerts = dictionary.filter(
      c => /^[^/]+\/status\/alert_warning_start_pose_mismatch$/.test(c.name));
  const mismatchAlertChannel = (owner ?
      alerts.find(c => c.name === `${owner}/status/alert_warning_start_pose_mismatch`) : null) ??
      alerts[0] ?? null;

  const stepChannels = dictionary.filter(
      c => /^[^/]+\/state\/(?:step_index|action_index|action)$/.test(c.name));
  const stepIndexChannel = (owner ?
      stepChannels.find(c => c.name.startsWith(`${owner}/`)) : null) ??
      stepChannels[0] ?? null;

  return {phaseChannel, routineChannel, mismatchAlertChannel, stepIndexChannel};
}

// Computes how long the current autonomous execution has been in any running
// phase by scanning backwards from the latest finite sample.
export function computeAutoRunElapsedS(
    series: Series,
    channelName: string,
    labels: readonly string[]): number|null {
  const values = series.values[channelName];
  if (!values || values.length === 0 || labels.length === 0) return null;

  let end = -1;
  for (let i = values.length - 1; i >= 0; i--) {
    if (Number.isFinite(values[i])) {
      end = i;
      break;
    }
  }
  if (end < 0) return null;

  const labelAt = (idx: number): string|null => {
    const v = values[idx];
    if (!Number.isInteger(v) || v < 0 || v >= labels.length) return null;
    return labels[v].toUpperCase();
  };

  const current = labelAt(end);
  if (!current || !RUNNING_PHASES.has(current)) return null;

  let earliest = end;
  for (let i = end - 1; i >= 0; i--) {
    if (!Number.isFinite(values[i])) continue;
    const lbl = labelAt(i);
    if (!lbl || !RUNNING_PHASES.has(lbl)) break;
    earliest = i;
  }
  const dt = series.times[end] - series.times[earliest];
  return Number.isFinite(dt) && dt >= 0 ? dt : null;
}

export function formatDurationS(seconds: number|null|undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds) || seconds < 0) {
    return '—';
  }
  if (seconds < 10) return `${seconds.toFixed(2)} s`;
  return `${seconds.toFixed(1)} s`;
}

export function formatPoseCompact(pose: StartPose): string {
  const deg = pose.yaw_rad * RAD_TO_DEG;
  const xStr = Number.isFinite(pose.x_m) ? pose.x_m.toFixed(2) : '—';
  const yStr = Number.isFinite(pose.y_m) ? pose.y_m.toFixed(2) : '—';
  const degStr = Number.isFinite(deg) ? `${deg.toFixed(1)}°` : '—';
  return `(${xStr} m, ${yStr} m, ${degStr})`;
}

export function formatSignedDeg(deg: number): string {
  if (!Number.isFinite(deg)) return '—';
  const clean = Math.abs(deg) < 0.05 ? 0 : deg;
  return `${clean >= 0 ? '+' : ''}${clean.toFixed(1)}°`;
}
