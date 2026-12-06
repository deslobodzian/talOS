// Root application shell for the talOS Autonomous & Spatial Path Builder.
//
// Coordinates:
//   - Initial project load (`HttpAutoClient` -> explicit `DemoAutoClient`
//     fallback ONLY on static 404; explicit error banner + reconnect backoff on
//     backend failure or sudden server restart).
//   - Immutable undo/redo history stack per active path.
//   - Abortable `/api/evaluate` and `/api/routine/validate` calls.
//   - Decoupled `PitTelemetryClient` lifecycle and `< 768px` Viewer mode.

import React, {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {
  type AutoApiClient,
  BackendUnavailableError,
  createDefaultClients,
} from './api_client';
import {
  ConfirmDialog,
  PitOverlayDialog,
  RedStampDialog,
} from './components/Dialogs';
import {FieldCanvas} from './components/FieldCanvas';
import {HeaderBar} from './components/HeaderBar';
import {IconAlert} from './components/Icons';
import {LeftRail} from './components/LeftRail';
import {RightInspector} from './components/RightInspector';
import {TractionStrip} from './components/TractionStrip';
import {
  clamp,
  transformPoseForAlliance,
} from './field_math';
import {
  canonicalizePathSpec,
  parsePathJson,
  pathSpecHash,
} from './path_schema';
import {
  evaluateStampEligibility,
  PitTelemetryClient,
} from './telemetry_client';
import type {
  Alliance,
  EvaluateSuccessResponse,
  LeftRailTab,
  NamedPose,
  Pose2D,
  ProjectPathEntry,
  ProjectResponse,
  RobotManifestResponse,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from './types';

export interface AppProps {
  apiClient?: AutoApiClient;
  telemetryClient?: PitTelemetryClient;
}

const VIEWER_BREAKPOINT_PX = 768;
const HISTORY_LIMIT = 80;

function detectInitialTheme(): ThemeMode {
  if (typeof window === 'undefined' || !window.matchMedia) return 'light';
  return window.matchMedia('(prefers-color-scheme: dark)').matches
    ? 'dark'
    : 'light';
}

function detectViewerMode(): boolean {
  if (typeof window === 'undefined') return false;
  return window.innerWidth < VIEWER_BREAKPOINT_PX;
}

function uniqueTrajectoryFilePath(
  baseStem: string,
  existing: readonly ProjectPathEntry[],
): {name: string; filePath: string} {
  const taken = new Set(existing.map(p => p.file_path));
  const cleanStem = baseStem.replace(/\.path\.json$/i, '') || 'custom_path';
  let candidateName = cleanStem;
  let candidatePath = `trajectories/${candidateName}.path.json`;
  let suffix = 2;
  while (taken.has(candidatePath)) {
    candidateName = `${cleanStem}_${suffix++}`;
    candidatePath = `trajectories/${candidateName}.path.json`;
  }
  return {name: candidateName, filePath: candidatePath};
}

export const App: React.FC<AppProps> = ({
  apiClient: injectedClient,
  telemetryClient: injectedTelemetry,
}) => {
  const defaultClients = useMemo(() => createDefaultClients(), []);
  const telemetryClient = useMemo(
    () => injectedTelemetry ?? new PitTelemetryClient(),
    [injectedTelemetry],
  );

  const [activeClient, setActiveClient] = useState<AutoApiClient>(
    () => injectedClient ?? defaultClients.http,
  );
  const [project, setProject] = useState<ProjectResponse | null>(null);
  const [paths, setPaths] = useState<ProjectPathEntry[]>([]);
  const [savedHashes, setSavedHashes] = useState<string[]>([]);
  const [activePathIndex, setActivePathIndex] = useState(0);
  const [routines, setRoutines] = useState<RoutineSpec[]>([]);
  const [activeRoutineIndex, setActiveRoutineIndex] = useState(0);

  const [evaluation, setEvaluation] = useState<EvaluateSuccessResponse | null>(null);
  const [evalError, setEvalError] = useState<string | null>(null);
  const [routineValidation, setRoutineValidation] =
    useState<RoutineValidateResponse | null>(null);

  const [backendError, setBackendError] = useState<string | null>(null);
  const [saveError, setSaveError] = useState<string | null>(null);
  const [importError, setImportError] = useState<string | null>(null);
  const [isSaving, setIsSaving] = useState(false);

  const [alliance, setAlliance] = useState<Alliance>('blue');
  const [theme, setTheme] = useState<ThemeMode>(detectInitialTheme);
  const [tool, setTool] = useState<ToolMode>('select');
  const [leftTab, setLeftTab] = useState<LeftRailTab>('routine');
  const [selection, setSelection] = useState<Selection>(null);
  const [scrubS, setScrubS] = useState(0);
  const [isPlaying, setIsPlaying] = useState(false);
  const [isViewerMode, setIsViewerMode] = useState(detectViewerMode);

  const [undoStack, setUndoStack] = useState<SpatialPathSpec[]>([]);
  const [redoStack, setRedoStack] = useState<SpatialPathSpec[]>([]);

  const [telemetry, setTelemetry] = useState<TelemetryConnectionState>(() =>
    telemetryClient.getState(),
  );
  const [showLiveTrail, setShowLiveTrail] = useState(true);
  const [pitDialogOpen, setPitDialogOpen] = useState(false);
  const [manifestResult, setManifestResult] =
    useState<RobotManifestResponse | null>(null);
  const [manifestLoading, setManifestLoading] = useState(false);

  const [confirmState, setConfirmState] = useState<{
    title: string;
    message: string;
    confirmLabel: string;
    onConfirm: () => void;
  } | null>(null);
  const [pendingRedStamp, setPendingRedStamp] = useState<{
    redPose: Pose2D;
    bluePose: Pose2D;
    poseStdM: number;
    source: string;
  } | null>(null);

  const evalAbortRef = useRef<AbortController | null>(null);
  const reconnectTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const mountedRef = useRef(true);

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      if (evalAbortRef.current) evalAbortRef.current.abort();
      if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
      if (!injectedTelemetry) telemetryClient.dispose();
    };
  }, [injectedTelemetry, telemetryClient]);

  // Apply explicit theme token root attribute.
  useEffect(() => {
    document.documentElement.setAttribute('data-theme', theme);
  }, [theme]);

  // Track narrow-screen Viewer mode (< 768px).
  useEffect(() => {
    const onResize = () => setIsViewerMode(window.innerWidth < VIEWER_BREAKPOINT_PX);
    window.addEventListener('resize', onResize);
    return () => window.removeEventListener('resize', onResize);
  }, []);

  // Subscribe to decoupled telemetry state.
  useEffect(() => {
    return telemetryClient.subscribeState(next => {
      if (mountedRef.current) setTelemetry(next);
    });
  }, [telemetryClient]);

  const applyLoadedProject = useCallback((loaded: ProjectResponse) => {
    setProject(loaded);
    setPaths(loaded.paths);
    setSavedHashes(loaded.paths.map(p => pathSpecHash(p.spec)));
    setActivePathIndex(0);
    setRoutines(loaded.routines);
    setActiveRoutineIndex(0);
    setUndoStack([]);
    setRedoStack([]);
    setSelection(null);
    setScrubS(0);
    setBackendError(null);
  }, []);

  const loadProject = useCallback(
    async (clientToUse: AutoApiClient, allowStaticDemoFallback: boolean) => {
      try {
        const loaded = await clientToUse.getProject();
        if (!mountedRef.current) return;
        setActiveClient(clientToUse);
        applyLoadedProject(loaded);
      } catch (err) {
        if (!mountedRef.current) return;
        if (
          allowStaticDemoFallback &&
          err instanceof BackendUnavailableError &&
          err.isStaticNotFound
        ) {
          // Pure static build preview without C++ backend: switch to Demo mode
          // with explicit `Demo mode — local C++ solver not attached` notice.
          const demoProject = await defaultClients.demo.getProject();
          if (!mountedRef.current) return;
          setActiveClient(defaultClients.demo);
          applyLoadedProject(demoProject);
          return;
        }
        const msg = err instanceof Error ? err.message : String(err);
        setBackendError(msg);
      }
    },
    [applyLoadedProject, defaultClients.demo],
  );

  // Initial load on mount.
  useEffect(() => {
    void loadProject(injectedClient ?? defaultClients.http, !injectedClient);
  }, [defaultClients.http, injectedClient, loadProject]);

  // Automatic backend reconnect watchdog whenever backendError is active.
  useEffect(() => {
    if (!backendError) return;
    if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
    reconnectTimerRef.current = setTimeout(async () => {
      try {
        const probeClient = injectedClient ?? defaultClients.http;
        const loaded = await probeClient.getProject();
        if (!mountedRef.current) return;
        setBackendError(null);
        // If we had no project yet (booted while backend was down), load it.
        if (!project) {
          setActiveClient(probeClient);
          applyLoadedProject(loaded);
        }
      } catch {
        // Re-schedule via state touch on next cycle if still offline.
        if (mountedRef.current) {
          reconnectTimerRef.current = setTimeout(() => {
            setBackendError(prev => (prev ? `${prev}` : null));
          }, 2500);
        }
      }
    }, 1500);
    return () => {
      if (reconnectTimerRef.current) {
        clearTimeout(reconnectTimerRef.current);
        reconnectTimerRef.current = null;
      }
    };
  }, [applyLoadedProject, backendError, defaultClients.http, injectedClient, project]);

  const activeEntry = paths[activePathIndex] ?? null;
  const activeSpec = activeEntry?.spec ?? null;
  const activeRoutine = routines[activeRoutineIndex] ?? null;

  const currentHashes = useMemo(
    () => paths.map(p => pathSpecHash(p.spec)),
    [paths],
  );
  const dirtyPathIndices = useMemo(() => {
    const dirty = new Set<number>();
    currentHashes.forEach((h, i) => {
      if (h !== savedHashes[i]) dirty.add(i);
    });
    return dirty;
  }, [currentHashes, savedHashes]);

  const isActiveDirty = dirtyPathIndices.has(activePathIndex);

  // Evaluate active path whenever spec or alliance changes (abort stale calls).
  useEffect(() => {
    if (!activeSpec) return;
    if (evalAbortRef.current) evalAbortRef.current.abort();
    const ac = new AbortController();
    evalAbortRef.current = ac;

    const timer = setTimeout(async () => {
      try {
        const res = await activeClient.evaluate(
          {spec: activeSpec, alliance},
          ac.signal,
        );
        if (ac.signal.aborted || !mountedRef.current) return;
        if (res.ok) {
          setEvaluation(res);
          setEvalError(null);
          setBackendError(null);
          setScrubS(prev => clamp(prev, 0, res.total_length_m));
        } else {
          setEvalError(res.error);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (!mountedRef.current) return;
        setBackendError(
          err instanceof Error ? err.message : 'Path evaluation failed',
        );
      }
    }, 30);

    return () => {
      clearTimeout(timer);
      ac.abort();
    };
  }, [activeClient, activeSpec, alliance]);

  // Validate active routine & regenerate TOML diff whenever routine changes.
  useEffect(() => {
    if (!activeRoutine) return;
    const ac = new AbortController();
    (async () => {
      try {
        const res = await activeClient.validateRoutine(
          {
            name: activeRoutine.name,
            steps: activeRoutine.steps,
            start_pose: activeRoutine.start_pose,
          },
          ac.signal,
        );
        if (!ac.signal.aborted && mountedRef.current) {
          setRoutineValidation(res);
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === 'AbortError') return;
        if (mountedRef.current) {
          setBackendError(
            err instanceof Error ? err.message : 'Routine validation failed',
          );
        }
      }
    })();
    return () => ac.abort();
  }, [activeClient, activeRoutine]);

  // Ghost playback loop using requestAnimationFrame.
  useEffect(() => {
    if (!isPlaying || !evaluation || evaluation.total_length_m <= 0) return;
    let rafId = 0;
    let lastTs = performance.now();
    const totalLen = evaluation.total_length_m;
    const totalDur = Math.max(0.5, evaluation.duration_s);

    const step = (now: number) => {
      const dt = Math.min(0.1, (now - lastTs) / 1000);
      lastTs = now;
      setScrubS(prev => {
        const next = prev + (dt / totalDur) * totalLen;
        return next >= totalLen ? 0 : next;
      });
      rafId = requestAnimationFrame(step);
    };
    rafId = requestAnimationFrame(step);
    return () => cancelAnimationFrame(rafId);
  }, [evaluation, isPlaying]);

  const mutateActiveSpec = useCallback(
    (
      updater: (prev: SpatialPathSpec) => SpatialPathSpec,
      recordHistory = true,
    ) => {
      setPaths(prevPaths => {
        const entry = prevPaths[activePathIndex];
        if (!entry) return prevPaths;
        const nextSpec = updater(entry.spec);
        if (nextSpec === entry.spec) return prevPaths;
        if (recordHistory) {
          setUndoStack(stack => [...stack.slice(-HISTORY_LIMIT + 1), entry.spec]);
          setRedoStack([]);
        }
        const nextPaths = prevPaths.slice();
        nextPaths[activePathIndex] = {
          ...entry,
          name: nextSpec.name,
          sha256: pathSpecHash(nextSpec),
          spec: nextSpec,
        };
        return nextPaths;
      });
      setSaveError(null);
    },
    [activePathIndex],
  );

  const handleUndo = useCallback(() => {
    if (undoStack.length === 0 || !activeSpec) return;
    const prevSpec = undoStack[undoStack.length - 1];
    setUndoStack(s => s.slice(0, -1));
    setRedoStack(s => [...s, activeSpec]);
    setPaths(prev => {
      const next = prev.slice();
      const entry = next[activePathIndex];
      if (!entry) return prev;
      next[activePathIndex] = {
        ...entry,
        name: prevSpec.name,
        sha256: pathSpecHash(prevSpec),
        spec: prevSpec,
      };
      return next;
    });
  }, [activePathIndex, activeSpec, undoStack]);

  const handleRedo = useCallback(() => {
    if (redoStack.length === 0 || !activeSpec) return;
    const nextSpec = redoStack[redoStack.length - 1];
    setRedoStack(s => s.slice(0, -1));
    setUndoStack(s => [...s, activeSpec]);
    setPaths(prev => {
      const next = prev.slice();
      const entry = next[activePathIndex];
      if (!entry) return prev;
      next[activePathIndex] = {
        ...entry,
        name: nextSpec.name,
        sha256: pathSpecHash(nextSpec),
        spec: nextSpec,
      };
      return next;
    });
  }, [activePathIndex, activeSpec, redoStack]);

  const handleSave = useCallback(async () => {
    if (!activeEntry) return;
    setIsSaving(true);
    setSaveError(null);
    try {
      const res = await activeClient.savePath({
        file_path: activeEntry.file_path,
        spec: activeEntry.spec,
      });
      if (!mountedRef.current) return;
      if (res.ok) {
        setSavedHashes(prev => {
          const next = prev.slice();
          next[activePathIndex] = pathSpecHash(activeEntry.spec);
          return next;
        });
        setPaths(prev => {
          const next = prev.slice();
          if (next[activePathIndex]) {
            next[activePathIndex] = {...next[activePathIndex], sha256: res.sha256};
          }
          return next;
        });
        if (typeof res.config_sha256 === 'string') {
          setProject(prev =>
            prev ? {...prev, config_sha256: res.config_sha256!} : prev,
          );
        }
        setBackendError(null);
      } else {
        setSaveError(res.error);
      }
    } catch (err) {
      if (!mountedRef.current) return;
      const msg = err instanceof Error ? err.message : 'Save failed';
      setSaveError(msg);
      setBackendError(msg);
    } finally {
      if (mountedRef.current) setIsSaving(false);
    }
  }, [activeClient, activeEntry, activePathIndex]);

  // Global keyboard shortcuts (Undo, Redo, Save, Escape, Space).
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';
      if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 's') {
        e.preventDefault();
        void handleSave();
        return;
      }
      if (!inInput && (e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'z') {
        e.preventDefault();
        if (e.shiftKey) handleRedo();
        else handleUndo();
        return;
      }
      if (!inInput && e.key === 'Escape') {
        setSelection(null);
        setTool('select');
      } else if (!inInput && e.key === ' ') {
        e.preventDefault();
        setIsPlaying(p => !p);
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [handleRedo, handleSave, handleUndo]);

  const commitStampedWaypoint = useCallback(
    (bluePose: Pose2D, poseStdM: number, source: string) => {
      const nextIdx = activeSpec?.waypoints.length ?? 0;
      mutateActiveSpec(prev => ({
        ...prev,
        waypoints: [
          ...prev.waypoints,
          {
            x_m: Number(bluePose.x_m.toFixed(4)),
            y_m: Number(bluePose.y_m.toFixed(4)),
            heading_rad: Number(bluePose.yaw_rad.toFixed(5)),
            provenance: {
              source,
              timestamp_iso: new Date().toISOString(),
              pose_std_m: Number(poseStdM.toFixed(4)),
            },
          },
        ],
      }));
      setSelection({kind: 'waypoint', index: nextIdx});
    },
    [activeSpec?.waypoints.length, mutateActiveSpec],
  );

  const handleRequestStampPose = useCallback(() => {
    if (!project) return;
    const elig = evaluateStampEligibility(telemetry, Date.now());
    if (!elig.allowed || !telemetry.latest_pose) return;
    const lp = telemetry.latest_pose;
    const bluePose: Pose2D = {x_m: lp.x_m, y_m: lp.y_m, yaw_rad: lp.yaw_rad};

    if (alliance === 'red') {
      const redPose = transformPoseForAlliance(bluePose, 'red', project.field);
      setPendingRedStamp({
        redPose,
        bluePose,
        poseStdM: lp.pose_std_m,
        source: lp.source,
      });
      return;
    }
    commitStampedWaypoint(bluePose, lp.pose_std_m, lp.source);
  }, [alliance, commitStampedWaypoint, project, telemetry]);

  const handleReorderStep = (fromIdx: number, toIdx: number) => {
    setRoutines(prev => {
      const next = prev.slice();
      const r = next[activeRoutineIndex];
      if (!r || toIdx < 0 || toIdx >= r.steps.length) return prev;
      const steps = r.steps.slice();
      const [moved] = steps.splice(fromIdx, 1);
      steps.splice(toIdx, 0, moved);
      next[activeRoutineIndex] = {...r, steps};
      return next;
    });
    if (selection?.kind === 'step' && selection.index === fromIdx) {
      setSelection({kind: 'step', index: toIdx});
    }
  };

  const handleAddStep = (step: string) => {
    setRoutines(prev => {
      const next = prev.slice();
      const r = next[activeRoutineIndex];
      if (!r) return prev;
      next[activeRoutineIndex] = {...r, steps: [...r.steps, step]};
      return next;
    });
  };

  const handleUpdateStep = (index: number, nextValue: string) => {
    setRoutines(prev => {
      const next = prev.slice();
      const r = next[activeRoutineIndex];
      if (!r || r.steps[index] === undefined) return prev;
      const steps = r.steps.slice();
      steps[index] = nextValue;
      next[activeRoutineIndex] = {...r, steps};
      return next;
    });
  };

  const requestDeleteStep = (index: number) => {
    const stepText = activeRoutine?.steps[index] ?? '';
    setConfirmState({
      title: 'Delete routine step',
      message: `Remove step #${index + 1} ("${stepText}") from routine "${activeRoutine?.name ?? ''}"?`,
      confirmLabel: 'Delete step',
      onConfirm: () => {
        setRoutines(prev => {
          const next = prev.slice();
          const r = next[activeRoutineIndex];
          if (!r) return prev;
          const steps = r.steps.filter((_, i) => i !== index);
          next[activeRoutineIndex] = {...r, steps};
          return next;
        });
        setSelection(sel => (sel?.kind === 'step' ? null : sel));
        setConfirmState(null);
      },
    });
  };

  const requestDeleteSelection = () => {
    if (!selection) return;
    if (selection.kind === 'step') {
      requestDeleteStep(selection.index);
      return;
    }
    if (!activeSpec) return;

    if (selection.kind === 'waypoint') {
      if (activeSpec.waypoints.length <= 2) return;
      const idx = selection.index;
      setConfirmState({
        title: `Delete Waypoint W${idx + 1}`,
        message: `Remove Waypoint W${idx + 1} from "${activeSpec.name}"? You can undo this change with Ctrl+Z.`,
        confirmLabel: 'Delete waypoint',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            waypoints: prev.waypoints.filter((_, i) => i !== idx),
          }));
          setSelection(null);
          setConfirmState(null);
        },
      });
    } else if (selection.kind === 'zone') {
      const idx = selection.index;
      const name = activeSpec.zones[idx]?.name ?? `zone ${idx + 1}`;
      setConfirmState({
        title: `Delete zone "${name}"`,
        message: `Remove speed/corridor zone "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete zone',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            zones: prev.zones.filter((_, i) => i !== idx),
          }));
          setSelection(null);
          setConfirmState(null);
        },
      });
    } else if (selection.kind === 'obstacle') {
      const idx = selection.index;
      const name = activeSpec.obstacles[idx]?.name ?? `obstacle ${idx + 1}`;
      setConfirmState({
        title: `Delete obstacle "${name}"`,
        message: `Remove obstacle "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete obstacle',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            obstacles: prev.obstacles.filter((_, i) => i !== idx),
          }));
          setSelection(null);
          setConfirmState(null);
        },
      });
    } else if (selection.kind === 'event') {
      const idx = selection.index;
      const name = activeSpec.events[idx]?.name ?? `event ${idx + 1}`;
      setConfirmState({
        title: `Delete event "${name}"`,
        message: `Remove spatial event trigger "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete event',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            events: prev.events.filter((_, i) => i !== idx),
          }));
          setSelection(null);
          setConfirmState(null);
        },
      });
    }
  };

  const handleCreatePath = () => {
    const {name, filePath} = uniqueTrajectoryFilePath(
      `custom_path_${paths.length + 1}`,
      paths,
    );
    const newSpec: SpatialPathSpec = {
      version: 1,
      name,
      sample_spacing_m: 0.1,
      default_corridor_m: 0.4,
      default_max_speed_mps: 4.0,
      default_max_accel_mps2: 4.0,
      waypoints: [
        {x_m: 1.8, y_m: 4.1, heading_rad: 0, stop: true},
        {x_m: 5.2, y_m: 4.1, heading_rad: 0, stop: true},
      ],
      zones: [],
      obstacles: [],
      events: [],
    };
    const hash = pathSpecHash(newSpec);
    const nextIdx = paths.length;
    setPaths(prev => [
      ...prev,
      {name, file_path: filePath, sha256: hash, spec: newSpec},
    ]);
    // New path starts Unsaved (savedHash = '') until persisted.
    setSavedHashes(prev => [...prev, '']);
    setActivePathIndex(nextIdx);
    setSelection(null);
    setUndoStack([]);
    setRedoStack([]);
  };

  const handleImportPathText = (text: string, fileName: string) => {
    setImportError(null);
    try {
      const spec = parsePathJson(text);
      const rawStem = fileName.endsWith('.path.json')
        ? fileName.slice(0, -'.path.json'.length)
        : spec.name;
      const {filePath} = uniqueTrajectoryFilePath(rawStem, paths);
      const hash = pathSpecHash(spec);
      const nextIdx = paths.length;
      setPaths(prev => [
        ...prev,
        {
          name: spec.name,
          file_path: filePath,
          sha256: hash,
          spec,
        },
      ]);
      setSavedHashes(prev => [...prev, '']);
      setActivePathIndex(nextIdx);
      setSelection(null);
      setUndoStack([]);
      setRedoStack([]);
    } catch (err) {
      setImportError(
        `Import rejected (${fileName}): ${err instanceof Error ? err.message : String(err)}`,
      );
    }
  };

  const handleExportActivePath = () => {
    if (!activeSpec) return;
    const json = canonicalizePathSpec(activeSpec);
    const blob = new Blob([json], {type: 'application/json'});
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `${activeSpec.name}.path.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleAddZone = () => {
    const total = evaluation?.total_length_m ?? 6;
    const sStart = Number((total * 0.25).toFixed(1));
    const sEnd = Number(Math.max(sStart + 0.5, total * 0.55).toFixed(1));
    const nextIdx = activeSpec?.zones.length ?? 0;
    mutateActiveSpec(prev => ({
      ...prev,
      zones: [
        ...prev.zones,
        {
          name: `zone_${nextIdx + 1}`,
          s_start_m: sStart,
          s_end_m: sEnd,
          max_speed_mps: 2.5,
        },
      ],
    }));
    setSelection({kind: 'zone', index: nextIdx});
  };

  const handleAppendPoseWaypoint = (pose: NamedPose) => {
    const nextIdx = activeSpec?.waypoints.length ?? 0;
    mutateActiveSpec(prev => ({
      ...prev,
      waypoints: [
        ...prev.waypoints,
        {x_m: pose.x_m, y_m: pose.y_m, heading_rad: pose.yaw_rad},
      ],
    }));
    setSelection({kind: 'waypoint', index: nextIdx});
  };

  const handleCheckManifest = async (target: string) => {
    setManifestLoading(true);
    try {
      const res = await activeClient.getRobotManifest(target);
      if (mountedRef.current) setManifestResult(res);
    } catch (err) {
      if (mountedRef.current) {
        setManifestResult({
          ok: false,
          error: err instanceof Error ? err.message : String(err),
        });
      }
    } finally {
      if (mountedRef.current) setManifestLoading(false);
    }
  };

  return (
    <div className="app-shell">
      <HeaderBar
        routineName={activeRoutine?.name ?? 'No routine'}
        pathName={activeSpec?.name ?? 'No path'}
        filePath={activeEntry?.file_path ?? '—'}
        mode={project?.mode ?? 'workspace'}
        hasProject={project !== null && activeSpec !== null}
        hasBackendError={backendError !== null}
        isDirty={isActiveDirty}
        isSaving={isSaving}
        cycleDurationS={evaluation ? evaluation.duration_s : null}
        telemetry={telemetry}
        robotManifest={manifestResult}
        localConfigSha256={project?.config_sha256 ?? ''}
        alliance={alliance}
        theme={theme}
        onSave={() => void handleSave()}
        onAllianceChange={setAlliance}
        onThemeToggle={() => setTheme(t => (t === 'light' ? 'dark' : 'light'))}
        onOpenPitDialog={() => setPitDialogOpen(true)}
      />

      <div className="banner-stack">
        {project?.mode === 'demo' && !backendError && (
          <div className="banner" data-tone="info" data-testid="demo-mode-banner">
            <div className="banner-copy">
              <span>
                <strong>Demo mode — local C++ solver not attached.</strong>{' '}
                Showing deterministic offline preview; use Export JSON to save
                files locally.
              </span>
            </div>
          </div>
        )}

        {backendError && (
          <div
            className="banner"
            data-tone="error"
            role="alert"
            data-testid="backend-error-banner"
          >
            <div className="banner-copy">
              <IconAlert />
              <span>{backendError}</span>
            </div>
            <div className="banner-actions">
              <button
                type="button"
                className="btn"
                onClick={() =>
                  void loadProject(injectedClient ?? defaultClients.http, false)
                }
                data-testid="retry-backend-button"
              >
                Retry connection
              </button>
            </div>
          </div>
        )}

        {saveError && (
          <div
            className="banner"
            data-tone="error"
            role="alert"
            data-testid="save-error-banner"
          >
            <div className="banner-copy">
              <IconAlert />
              <span>Save failed (changes remain Unsaved): {saveError}</span>
            </div>
            <div className="banner-actions">
              <button
                type="button"
                className="btn"
                onClick={() => setSaveError(null)}
              >
                Dismiss
              </button>
            </div>
          </div>
        )}

        {evalError && (
          <div
            className="banner"
            data-tone="error"
            role="alert"
            data-testid="eval-error-banner"
          >
            <div className="banner-copy">
              <IconAlert />
              <span>Solver error: {evalError}</span>
            </div>
          </div>
        )}

        {isViewerMode && (
          <div
            className="banner"
            data-tone="warn"
            data-testid="viewer-mode-banner"
          >
            <div className="banner-copy">
              <span>
                Geometry editing is disabled below 768px — switch to a wider
                screen to drag waypoints.
              </span>
            </div>
          </div>
        )}
      </div>

      {!project ? (
        <main className="stage-main" style={{padding: 24}}>
          <p className="inspector-empty" data-testid="loading-state">
            {backendError
              ? 'Waiting for local auto_builder backend to become reachable…'
              : 'Loading autonomous workspace…'}
          </p>
        </main>
      ) : !activeSpec ? (
        <main className="stage-main" style={{padding: 24}}>
          <p className="inspector-empty">
            No spatial paths (.path.json) exist in this workspace yet.
          </p>
          <div>
            <button
              type="button"
              className="btn btn-primary"
              onClick={handleCreatePath}
            >
              Create starter path
            </button>
          </div>
        </main>
      ) : (
        <div className="workspace">
          <LeftRail
            activeTab={leftTab}
            routines={routines}
            activeRoutineIndex={activeRoutineIndex}
            routineValidation={routineValidation}
            paths={paths}
            activePathIndex={activePathIndex}
            dirtyPathIndices={dirtyPathIndices}
            zones={activeSpec.zones}
            poses={project.poses}
            actions={project.actions}
            selection={selection}
            importError={importError}
            onTabChange={setLeftTab}
            onSelectRoutine={idx => {
              setActiveRoutineIndex(idx);
              setSelection(null);
            }}
            onSelectStep={idx => setSelection({kind: 'step', index: idx})}
            onReorderStep={handleReorderStep}
            onAddStep={handleAddStep}
            onRequestDeleteStep={requestDeleteStep}
            onSelectPath={idx => {
              setActivePathIndex(idx);
              setSelection(null);
              setUndoStack([]);
              setRedoStack([]);
              setScrubS(0);
              setSaveError(null);
            }}
            onCreatePath={handleCreatePath}
            onImportPathText={handleImportPathText}
            onExportActivePath={handleExportActivePath}
            onSelectZone={idx => setSelection({kind: 'zone', index: idx})}
            onAddZone={handleAddZone}
            onAppendPoseWaypoint={handleAppendPoseWaypoint}
          />

          <main className="stage-main">
            <FieldCanvas
              field={project.field}
              spec={activeSpec}
              evaluation={evaluation}
              alliance={alliance}
              theme={theme}
              tool={tool}
              selection={selection}
              scrubS={scrubS}
              isPlaying={isPlaying}
              canUndo={undoStack.length > 0}
              canRedo={redoStack.length > 0}
              isViewerMode={isViewerMode}
              showLiveTrail={showLiveTrail}
              telemetry={telemetry}
              telemetryClient={telemetryClient}
              onToolChange={setTool}
              onSelect={setSelection}
              onScrubChange={setScrubS}
              onTogglePlay={() => setIsPlaying(p => !p)}
              onUndo={handleUndo}
              onRedo={handleRedo}
              onMutateSpec={mutateActiveSpec}
              onRequestStampPose={handleRequestStampPose}
            />

            <TractionStrip
              evaluation={evaluation}
              scrubS={scrubS}
              theme={theme}
              onScrubChange={setScrubS}
              onSelectEvent={idx => setSelection({kind: 'event', index: idx})}
            />
          </main>

          <RightInspector
            spec={activeSpec}
            evaluation={evaluation}
            routine={activeRoutine}
            routineValidation={routineValidation}
            actions={project.actions}
            alliance={alliance}
            selection={selection}
            isViewerMode={isViewerMode}
            onMutateSpec={mutateActiveSpec}
            onUpdateStep={handleUpdateStep}
            onRequestDeleteSelection={requestDeleteSelection}
          />
        </div>
      )}

      <ConfirmDialog
        open={confirmState !== null}
        title={confirmState?.title ?? ''}
        message={confirmState?.message ?? ''}
        confirmLabel={confirmState?.confirmLabel ?? 'Confirm'}
        onConfirm={() => confirmState?.onConfirm()}
        onCancel={() => setConfirmState(null)}
      />

      <RedStampDialog
        open={pendingRedStamp !== null}
        redPose={pendingRedStamp?.redPose ?? null}
        bluePose={pendingRedStamp?.bluePose ?? null}
        poseStdM={pendingRedStamp?.poseStdM ?? 0}
        source={pendingRedStamp?.source ?? ''}
        onConfirm={() => {
          if (pendingRedStamp) {
            commitStampedWaypoint(
              pendingRedStamp.bluePose,
              pendingRedStamp.poseStdM,
              pendingRedStamp.source,
            );
          }
          setPendingRedStamp(null);
        }}
        onCancel={() => setPendingRedStamp(null)}
      />

      <PitOverlayDialog
        open={pitDialogOpen}
        telemetry={telemetry}
        showLiveTrail={showLiveTrail}
        manifestResult={manifestResult}
        localConfigSha256={project?.config_sha256 ?? ''}
        manifestLoading={manifestLoading}
        onConnect={target => telemetryClient.connect(target)}
        onDisconnect={() => telemetryClient.disconnect()}
        onStartReplay={() =>
          telemetryClient.startReplay(activeSpec?.waypoints ?? [])
        }
        onCheckManifest={target => void handleCheckManifest(target)}
        onToggleTrail={setShowLiveTrail}
        onClose={() => setPitDialogOpen(false)}
      />
    </div>
  );
};
