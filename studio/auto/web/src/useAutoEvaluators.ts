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
import {parseRoutineStep} from './routine_grammar';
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

export function collectReferencedPathNames(
  steps: readonly string[],
): Set<string> {
  const referenced = new Set<string>();
  for (const raw of steps) {
    const parsed = parseRoutineStep(raw);
    if (!parsed) continue;
    if (parsed.verb === 'mpcc' || parsed.verb === 'follow') {
      if (parsed.target) referenced.add(parsed.target);
    }
    if (parsed.branches) {
      for (const b of parsed.branches) {
        if ((b.verb === 'mpcc' || b.verb === 'follow') && b.target) {
          referenced.add(b.target);
        }
      }
    }
  }
  return referenced;
}

export interface UseAutoEvaluatorsParams {
  activeClient: AutoApiClient;
  activeSpec: SpatialPathSpec | null;
  activeFilePath?: string | null;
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
  isValidatingRoutine: boolean;
  routineEval: RoutineEvaluateSuccessResponse | null;
  routineEvalError: string | null;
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
    activeFilePath,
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
  const [isValidatingRoutine, setIsValidatingRoutine] = useState(false);
  const [routineEval, setRoutineEval] =
    useState<RoutineEvaluateSuccessResponse | null>(null);
  const [routineEvalError, setRoutineEvalError] = useState<string | null>(null);
  const [scrubS, setScrubS] = useState(0);
  const [scrubT, setScrubT] = useState(0);

  const mountedRef = useRef(true);
  const evalAbortRef = useRef<AbortController | null>(null);
  const rolloutAbortRef = useRef<AbortController | null>(null);
  const validateSeqRef = useRef(0);
  const evaluationRef = useRef<EvaluateSuccessResponse | null>(null);
  evaluationRef.current = evaluation;
  const scrubSRef = useRef(scrubS);
  scrubSRef.current = scrubS;
  const scrubTRef = useRef(scrubT);
  scrubTRef.current = scrubT;
  const prevFilePathRef = useRef<string | null | undefined>(activeFilePath);

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      if (evalAbortRef.current) evalAbortRef.current.abort();
      if (rolloutAbortRef.current) rolloutAbortRef.current.abort();
    };
  }, []);

  // Clear stale path evaluation & rollout immediately when switching paths so
  // the previous path's curves/metrics do not flash during the debounce window.
  useEffect(() => {
    if (
      activeFilePath !== undefined &&
      prevFilePathRef.current !== activeFilePath
    ) {
      prevFilePathRef.current = activeFilePath;
      setEvaluation(null);
      setEvalError(null);
      setRollout(null);
      setRolloutError(null);
    }
  }, [activeFilePath]);

  const setScrubByS = useCallback((nextS: number) => {
    const evalNow = evaluationRef.current;
    const totalLen = evalNow?.total_length_m ?? 0;
    const clampedS =
      totalLen > 0 ? clamp(nextS, 0, totalLen) : Math.max(0, nextS);
    scrubSRef.current = clampedS;
    setScrubS(clampedS);
    const sample = evalNow
      ? sampleAtArcLength(evalNow.samples, clampedS)
      : null;
    if (sample) {
      scrubTRef.current = sample.t_s;
      setScrubT(sample.t_s);
    }
  }, []);

  const resetScrub = useCallback(() => {
    scrubSRef.current = 0;
    scrubTRef.current = 0;
    setScrubS(0);
    setScrubT(0);
  }, []);

  // 1. Evaluate active spatial path (stays on fast 30 ms debounce for smooth drag).
  useEffect(() => {
    if (!activeSpec) {
      setEvaluation(null);
      setEvalError(null);
      return;
    }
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
          const clampedS = clamp(scrubSRef.current, 0, res.total_length_m);
          scrubSRef.current = clampedS;
          setScrubS(clampedS);
          const sp = sampleAtArcLength(res.samples, clampedS);
          if (sp) {
            scrubTRef.current = sp.t_s;
            setScrubT(sp.t_s);
          }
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
      setIsValidatingRoutine(false);
      return;
    }
    const ac = new AbortController();
    const seq = ++validateSeqRef.current;
    setIsValidatingRoutine(true);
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
        if (
          !ac.signal.aborted &&
          mountedRef.current &&
          seq === validateSeqRef.current
        ) {
          setRoutineValidation(res);
          setIsValidatingRoutine(false);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (mountedRef.current && seq === validateSeqRef.current) {
          setIsValidatingRoutine(false);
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
      setRoutineEvalError(null);
      return;
    }
    const ac = new AbortController();
    const hasDynOverride = Object.keys(dynamicsOverride).length > 0;
    const hasFootprintOverride =
      footprintOverride !== undefined &&
      (footprintOverride.length_m !== undefined ||
        footprintOverride.width_m !== undefined);
    const referencedPaths = collectReferencedPathNames(activeRoutine.steps);
    const pathOverrides: Record<string, SpatialPathSpec> = {};
    for (const entry of paths) {
      if (referencedPaths.has(entry.spec.name)) {
        pathOverrides[entry.spec.name] = entry.spec;
      }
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
            predict_drives: {
              delay_s: rolloutSettings.delay_s,
              velocity_lag_s: rolloutSettings.velocity_lag_s,
            },
          },
          ac.signal,
        );
        if (!ac.signal.aborted && mountedRef.current) {
          if (res.ok) {
            setRoutineEval(res);
            setRoutineEvalError(null);
          } else {
            setRoutineEval(null);
            setRoutineEvalError(res.error);
          }
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (mountedRef.current) {
          setRoutineEval(null);
          setRoutineEvalError(
            err instanceof Error ? err.message : 'Routine evaluation failed',
          );
        }
      }
    }, ROLLOUT_DEBOUNCE_MS);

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
    rolloutSettings.delay_s,
    rolloutSettings.velocity_lag_s,
  ]);

  // 4. Time-accurate playback loop in real seconds `scrubT` (naturally pausing
  // at configured `stop_dwell_s` stops via `sampleAtTime`).
  useEffect(() => {
    if (!isPlaying || !evaluation || evaluation.duration_s <= 0) return;
    let rafId = 0;
    let lastTs = performance.now();
    const totalDur = evaluation.duration_s;

    const tick = (now: number) => {
      const dtS =
        Math.min(MAX_FRAME_DT_S, (now - lastTs) / 1000) * playbackSpeed;
      lastTs = now;
      const prevT = scrubTRef.current;
      const nextT = prevT + dtS >= totalDur ? 0 : prevT + dtS;
      scrubTRef.current = nextT;
      setScrubT(nextT);
      const sample = sampleAtTime(evaluation.samples, nextT);
      if (sample) {
        scrubSRef.current = sample.s_m;
        setScrubS(sample.s_m);
      }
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
    isValidatingRoutine,
    routineEval,
    routineEvalError,
    scrubS,
    scrubT,
    setScrubByS,
    resetScrub,
  };
}
