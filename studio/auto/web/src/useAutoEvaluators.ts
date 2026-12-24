// Custom hook managing abortable `/api/evaluate`, `/api/routine/validate`,
// `/api/routine/evaluate`, and real-time `scrubT` (seconds) playback synced
// seamlessly with arc-length `scrubS` (meters).

import {useCallback, useEffect, useRef, useState} from 'react';
import type {AutoApiClient} from './api_client';
import {clamp, sampleAtArcLength, sampleAtTime} from './field_math';
import {
  DEFAULT_CLEARANCE_MARGIN_M,
  DEFAULT_ROLLOUT_DELAY_S,
  DEFAULT_ROLLOUT_VELOCITY_LAG_S,
} from './path_helpers';
import type {
  Alliance,
  AllianceFlip,
  DynamicsSummary,
  EvaluateSuccessResponse,
  PlaybackSpeed,
  ProjectPathEntry,
  RobotFootprintOverride,
  RolloutSettings,
  RolloutSuccessResponse,
  RoutineEvaluateSuccessResponse,
  RoutineSpec,
  RoutineValidateResponse,
  SpatialPathSpec,
} from './types';

const EVAL_DEBOUNCE_MS = 30;
const ROLLOUT_DEBOUNCE_MS = 180;
const MAX_FRAME_DT_S = 0.1;

export const DEFAULT_ROLLOUT_SETTINGS: RolloutSettings = {
  velocity_lag_s: DEFAULT_ROLLOUT_VELOCITY_LAG_S,
  delay_s: DEFAULT_ROLLOUT_DELAY_S,
  clearance_margin_m: DEFAULT_CLEARANCE_MARGIN_M,
};

export function computePathsValidationSignature(
  paths: readonly ProjectPathEntry[],
): string {
  return paths
    .map(p => `${p.name}:${p.file_path}:${p.canonical_json ? p.sha256 : ''}`)
    .join('|');
}

export interface UseAutoEvaluatorsParams {
  activeClient: AutoApiClient;
  activeSpec: SpatialPathSpec | null;
  activeRoutine: RoutineSpec | null;
  paths: readonly ProjectPathEntry[];
  alliance: Alliance;
  flip: AllianceFlip;
  dynamicsOverride: Partial<DynamicsSummary>;
  footprintOverride?: RobotFootprintOverride;
  rolloutSettings?: RolloutSettings;
  isPlaying: boolean;
  playbackSpeed: PlaybackSpeed;
  reconnectEpoch?: number;
  onBackendError: (msg: string | null) => void;
}

export interface AutoEvaluatorsState {
  evaluation: EvaluateSuccessResponse | null;
  evalError: string | null;
  rollout: RolloutSuccessResponse | null;
  rolloutLoading: boolean;
  rolloutError: string | null;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  scrubS: number;
  scrubT: number;
  setScrubByS: (s_m: number) => void;
  resetScrub: () => void;
}

export function useAutoEvaluators(
  params: UseAutoEvaluatorsParams,
): AutoEvaluatorsState {
  const {
    activeClient,
    activeSpec,
    activeRoutine,
    paths,
    alliance,
    flip,
    dynamicsOverride,
    footprintOverride,
    rolloutSettings = DEFAULT_ROLLOUT_SETTINGS,
    isPlaying,
    playbackSpeed,
    reconnectEpoch = 0,
    onBackendError,
  } = params;

  const pathsValidationSig = computePathsValidationSignature(paths);

  const [evaluation, setEvaluation] = useState<EvaluateSuccessResponse | null>(
    null,
  );
  const [evalError, setEvalError] = useState<string | null>(null);
  const [rollout, setRollout] = useState<RolloutSuccessResponse | null>(null);
  const [rolloutLoading, setRolloutLoading] = useState(false);
  const [rolloutError, setRolloutError] = useState<string | null>(null);
  const [routineValidation, setRoutineValidation] =
    useState<RoutineValidateResponse | null>(null);
  const [routineEval, setRoutineEval] =
    useState<RoutineEvaluateSuccessResponse | null>(null);
  const [scrubS, setScrubS] = useState(0);
  const [scrubT, setScrubT] = useState(0);

  const mountedRef = useRef(true);
  const evalAbortRef = useRef<AbortController | null>(null);
  const rolloutAbortRef = useRef<AbortController | null>(null);
  const evaluationRef = useRef<EvaluateSuccessResponse | null>(null);
  evaluationRef.current = evaluation;

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      if (evalAbortRef.current) evalAbortRef.current.abort();
      if (rolloutAbortRef.current) rolloutAbortRef.current.abort();
    };
  }, []);

  const setScrubByS = useCallback((nextS: number) => {
    const evalNow = evaluationRef.current;
    const totalLen = evalNow?.total_length_m ?? 0;
    const clampedS = totalLen > 0 ? clamp(nextS, 0, totalLen) : Math.max(0, nextS);
    setScrubS(clampedS);
    const sample = evalNow
      ? sampleAtArcLength(evalNow.samples, clampedS)
      : null;
    if (sample) setScrubT(sample.t_s);
  }, []);

  const resetScrub = useCallback(() => {
    setScrubS(0);
    setScrubT(0);
  }, []);

  // 1. Evaluate active spatial path (stays on fast 30 ms debounce for smooth drag).
  useEffect(() => {
    if (!activeSpec) return;
    if (evalAbortRef.current) evalAbortRef.current.abort();
    const ac = new AbortController();
    evalAbortRef.current = ac;

    const hasDynOverride = Object.keys(dynamicsOverride).length > 0;
    const hasFootprintOverride =
      footprintOverride !== undefined &&
      (footprintOverride.length_m !== undefined ||
        footprintOverride.width_m !== undefined);
    const timer = setTimeout(async () => {
      try {
        const res = await activeClient.evaluate(
          {
            spec: activeSpec,
            alliance,
            flip,
            clearance_margin_m: rolloutSettings.clearance_margin_m,
            ...(hasDynOverride ? {dynamics_override: dynamicsOverride} : {}),
            ...(hasFootprintOverride
              ? {robot_footprint: footprintOverride}
              : {}),
          },
          ac.signal,
        );
        if (ac.signal.aborted || !mountedRef.current) return;
        if (res.ok) {
          setEvaluation(res);
          setEvalError(null);
          onBackendError(null);
          setScrubS(prevS => {
            const clampedS = clamp(prevS, 0, res.total_length_m);
            const sp = sampleAtArcLength(res.samples, clampedS);
            if (sp) setScrubT(sp.t_s);
            return clampedS;
          });
        } else {
          setEvalError(res.error);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (!mountedRef.current) return;
        onBackendError(
          err instanceof Error ? err.message : 'Path evaluation failed',
        );
      }
    }, EVAL_DEBOUNCE_MS);

    return () => {
      clearTimeout(timer);
      ac.abort();
    };
  }, [
    activeClient,
    activeSpec,
    alliance,
    dynamicsOverride,
    flip,
    footprintOverride,
    onBackendError,
    reconnectEpoch,
    rolloutSettings.clearance_margin_m,
  ]);

  // 1b. Closed-loop MPCC rollout preview (separate 180 ms debounced abortable call
  // so 30 ms waypoint dragging never blocks).
  useEffect(() => {
    if (!activeSpec) {
      setRollout(null);
      setRolloutError(null);
      setRolloutLoading(false);
      return;
    }
    if (rolloutAbortRef.current) rolloutAbortRef.current.abort();
    const ac = new AbortController();
    rolloutAbortRef.current = ac;

    const hasDynOverride = Object.keys(dynamicsOverride).length > 0;
    const hasFootprintOverride =
      footprintOverride !== undefined &&
      (footprintOverride.length_m !== undefined ||
        footprintOverride.width_m !== undefined);

    setRolloutLoading(true);
    const timer = setTimeout(async () => {
      try {
        const res = await activeClient.rollout(
          {
            spec: activeSpec,
            alliance,
            flip,
            ...(hasDynOverride ? {dynamics_override: dynamicsOverride} : {}),
            ...(hasFootprintOverride
              ? {robot_footprint: footprintOverride}
              : {}),
            clearance_margin_m: rolloutSettings.clearance_margin_m,
            delay_s: rolloutSettings.delay_s,
            velocity_lag_s: rolloutSettings.velocity_lag_s,
          },
          ac.signal,
        );
        if (ac.signal.aborted || !mountedRef.current) return;
        setRolloutLoading(false);
        if (res.ok) {
          setRollout(res);
          setRolloutError(null);
        } else {
          setRollout(null);
          setRolloutError(res.error);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (!mountedRef.current) return;
        setRolloutLoading(false);
        setRolloutError(
          err instanceof Error ? err.message : 'MPCC rollout failed',
        );
      }
    }, ROLLOUT_DEBOUNCE_MS);

    return () => {
      clearTimeout(timer);
      ac.abort();
    };
  }, [
    activeClient,
    activeSpec,
    alliance,
    dynamicsOverride,
    flip,
    footprintOverride,
    reconnectEpoch,
    rolloutSettings.clearance_margin_m,
    rolloutSettings.delay_s,
    rolloutSettings.velocity_lag_s,
  ]);

  // 2. Validate active routine with `allow_unregistered_actions: true`.
  useEffect(() => {
    if (!activeRoutine) {
      setRoutineValidation(null);
      return;
    }
    const ac = new AbortController();
    (async () => {
      try {
        const res = await activeClient.validateRoutine(
          {
            name: activeRoutine.name,
            steps: activeRoutine.steps,
            start_pose: activeRoutine.start_pose,
            allow_unregistered_actions: true,
          },
          ac.signal,
        );
        if (!ac.signal.aborted && mountedRef.current) {
          setRoutineValidation(res);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (mountedRef.current) {
          onBackendError(
            err instanceof Error ? err.message : 'Routine validation failed',
          );
        }
      }
    })();
    return () => ac.abort();
  }, [
    activeClient,
    activeRoutine,
    onBackendError,
    pathsValidationSig,
    reconnectEpoch,
  ]);

  // 3. Evaluate full routine (total duration, step timings, ghost segments, discontinuities).
  useEffect(() => {
    if (!activeRoutine) {
      setRoutineEval(null);
      return;
    }
    const ac = new AbortController();
    const hasDynOverride = Object.keys(dynamicsOverride).length > 0;
    const hasFootprintOverride =
      footprintOverride !== undefined &&
      (footprintOverride.length_m !== undefined ||
        footprintOverride.width_m !== undefined);
    const pathOverrides: Record<string, SpatialPathSpec> = {};
    for (const entry of paths) {
      pathOverrides[entry.spec.name] = entry.spec;
    }

    const timer = setTimeout(async () => {
      try {
        const res = await activeClient.evaluateRoutine(
          {
            name: activeRoutine.name,
            steps: activeRoutine.steps,
            start_pose: activeRoutine.start_pose,
            alliance,
            flip,
            ...(hasDynOverride ? {dynamics_override: dynamicsOverride} : {}),
            ...(hasFootprintOverride
              ? {robot_footprint: footprintOverride}
              : {}),
            path_overrides: pathOverrides,
          },
          ac.signal,
        );
        if (!ac.signal.aborted && mountedRef.current) {
          setRoutineEval(res.ok ? res : null);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        // Routine evaluation failures surface via routineValidation/backendError.
      }
    }, EVAL_DEBOUNCE_MS);

    return () => {
      clearTimeout(timer);
      ac.abort();
    };
  }, [
    activeClient,
    activeRoutine,
    alliance,
    dynamicsOverride,
    flip,
    footprintOverride,
    paths,
    reconnectEpoch,
  ]);

  // 4. Time-accurate playback loop in real seconds `scrubT` (naturally pausing
  // at configured `stop_dwell_s` stops via `sampleAtTime`).
  useEffect(() => {
    if (!isPlaying || !evaluation || evaluation.duration_s <= 0) return;
    let rafId = 0;
    let lastTs = performance.now();
    const totalDur = evaluation.duration_s;

    const tick = (now: number) => {
      const dtS = Math.min(MAX_FRAME_DT_S, (now - lastTs) / 1000) * playbackSpeed;
      lastTs = now;
      setScrubT(prevT => {
        const nextT = prevT + dtS >= totalDur ? 0 : prevT + dtS;
        const sample = sampleAtTime(evaluation.samples, nextT);
        if (sample) setScrubS(sample.s_m);
        return nextT;
      });
      rafId = requestAnimationFrame(tick);
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [evaluation, isPlaying, playbackSpeed]);

  return {
    evaluation,
    evalError,
    rollout,
    rolloutLoading,
    rolloutError,
    routineValidation,
    routineEval,
    scrubS,
    scrubT,
    setScrubByS,
    resetScrub,
  };
}
