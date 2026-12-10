// Root application shell for the talOS Autonomous & Spatial Path Builder.
//
// Coordinates:
//   - Initial project load (`HttpAutoClient` -> explicit `DemoAutoClient`
//     fallback ONLY on static 404; explicit error banner + `reconnectAttempt`
//     backoff watchdog on backend failure or sudden server restart).
//   - Path & routine state via `usePathController` and `useRoutineController`.
//   - Abortable path/routine evaluation & real-time playback via `useAutoEvaluators`.
//   - Decoupled `PitTelemetryClient` lifecycle and `< 768px` Viewer mode.

import React, {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {buildActionCatalog} from './action_catalog';
import {
  type AutoApiClient,
  BackendUnavailableError,
  createDefaultClients,
} from './api_client';
import {DiskConflictBanner} from './components/ConflictBanner';
import {
  ConfirmDialog,
  PitOverlayDialog,
  PromptDialog,
  RedStampDialog,
  SaveRoutineDialog,
} from './components/Dialogs';
import {FieldCanvas} from './components/FieldCanvas';
import {HeaderBar} from './components/HeaderBar';
import {IconAlert} from './components/Icons';
import {LeftRail} from './components/LeftRail';
import {RightInspector} from './components/RightInspector';
import {TractionStrip} from './components/TractionStrip';
import {WarningsPanel} from './components/WarningsPanel';
import {
  DEFAULT_ROBOT_FOOTPRINT,
  reversePathSpec,
  transformPoseForAlliance,
} from './field_math';
import {
  insertWaypointAfter,
  normalizeManifestTarget,
  resolveHardwareMaxModuleSpeedMps,
} from './path_helpers';
import {
  evaluateStampEligibility,
  PitTelemetryClient,
} from './telemetry_client';
import type {
  Alliance,
  AllianceFlip,
  DynamicsOverride,
  GridSnapM,
  LeftRailTab,
  PlaybackSpeed,
  Pose2D,
  ProjectResponse,
  RobotManifestResponse,
  Selection,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from './types';
import {useAutoEvaluators} from './useAutoEvaluators';
import {type PathDiskConflict, usePathController} from './usePathController';
import {
  type RoutineDiskConflict,
  useRoutineController,
} from './useRoutineController';

export interface AppProps {
  apiClient?: AutoApiClient;
  telemetryClient?: PitTelemetryClient;
}

const VIEWER_BREAKPOINT_PX = 768;
const RECONNECT_INITIAL_DELAY_MS = 1500;
const RECONNECT_MAX_DELAY_MS = 6000;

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
  const [backendError, setBackendError] = useState<string | null>(null);
  const [reconnectAttempt, setReconnectAttempt] = useState(0);
  const [reconnectEpoch, setReconnectEpoch] = useState(0);
  const [saveError, setSaveError] = useState<string | null>(null);
  const [diskConflict, setDiskConflict] = useState<
    PathDiskConflict | RoutineDiskConflict | null
  >(null);
  const [isReloading, setIsReloading] = useState(false);

  const [alliance, setAlliance] = useState<Alliance>('blue');
  const [flip, setFlip] = useState<AllianceFlip>('rotate');
  const [theme, setTheme] = useState<ThemeMode>(detectInitialTheme);
  const [tool, setTool] = useState<ToolMode>('select');
  const [leftTab, setLeftTab] = useState<LeftRailTab>('routine');
  const [selection, setSelection] = useState<Selection>(null);
  const [isPlaying, setIsPlaying] = useState(false);
  const [playbackSpeed, setPlaybackSpeed] = useState<PlaybackSpeed>(1);
  const [gridSnapM, setGridSnapM] = useState<GridSnapM>(0);
  const [angleSnap, setAngleSnap] = useState(false);
  const [showAprilTags, setShowAprilTags] = useState(true);
  const [dynamicsOverride, setDynamicsOverride] = useState<DynamicsOverride>(
    {},
  );
  const [isViewerMode, setIsViewerMode] = useState(detectViewerMode);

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
  const [promptState, setPromptState] = useState<{
    title: string;
    label: string;
    initialValue: string;
    confirmLabel: string;
    hint?: string;
    onSubmit: (value: string) => void;
  } | null>(null);
  const [pendingRedStamp, setPendingRedStamp] = useState<{
    redPose: Pose2D;
    bluePose: Pose2D;
    poseStdM: number;
    source: string;
  } | null>(null);

  const reconnectTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const prevBackendErrorRef = useRef<string | null>(null);
  const mountedRef = useRef(true);
  const resetScrubRef = useRef<() => void>(() => {});

  const dialogs = useMemo(
    () => ({
      openConfirm: (cfg: {
        title: string;
        message: string;
        confirmLabel: string;
        onConfirm: () => void;
      }) => setConfirmState(cfg),
      openPrompt: (cfg: {
        title: string;
        label: string;
        initialValue: string;
        confirmLabel: string;
        hint?: string;
        onSubmit: (value: string) => void;
      }) => setPromptState(cfg),
    }),
    [],
  );

  const isDemo = project?.mode === 'demo';

  const pathCtrl = usePathController({
    activeClient,
    isDemo: Boolean(isDemo),
    mountedRef,
    dialogs,
    onSelect: setSelection,
    onResetScrub: useCallback(() => resetScrubRef.current(), []),
    onBackendError: setBackendError,
    onConfigShaUpdate: useCallback((sha: string) => {
      setProject(prev => (prev ? {...prev, config_sha256: sha} : prev));
    }, []),
    onSaveError: setSaveError,
    onDiskConflict: setDiskConflict,
  });

  const routineCtrl = useRoutineController({
    activeClient,
    isDemo: Boolean(isDemo),
    mountedRef,
    dialogs,
    selection,
    paths: pathCtrl.paths,
    activeSpec: pathCtrl.activeSpec,
    onSelect: setSelection,
    onSaveError: setSaveError,
    onDiskConflict: setDiskConflict,
    onTomlSaved: useCallback(res => {
      setProject(prev =>
        prev
          ? {
              ...prev,
              autonomous_toml_text: res.autonomous_toml_text,
              autonomous_toml_sha256: res.autonomous_toml_sha256,
              config_sha256: res.config_sha256,
            }
          : prev,
      );
    }, []),
  });

  const {
    evaluation,
    evalError,
    routineValidation,
    routineEval,
    scrubS,
    scrubT,
    setScrubByS,
    resetScrub,
  } = useAutoEvaluators({
    activeClient,
    activeSpec: pathCtrl.activeSpec,
    activeRoutine: routineCtrl.activeRoutine,
    paths: pathCtrl.paths,
    alliance,
    flip,
    dynamicsOverride,
    isPlaying,
    playbackSpeed,
    reconnectEpoch,
    onBackendError: setBackendError,
  });
  resetScrubRef.current = resetScrub;

  // Increment `reconnectEpoch` whenever `backendError` clears so evaluators
  // immediately re-run with current alliance, flip, spec, and routine state.
  useEffect(() => {
    if (prevBackendErrorRef.current !== null && backendError === null) {
      setReconnectEpoch(e => e + 1);
    }
    prevBackendErrorRef.current = backendError;
  }, [backendError]);

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
      if (!injectedTelemetry) telemetryClient.dispose();
    };
  }, [injectedTelemetry, telemetryClient]);

  useEffect(() => {
    document.documentElement.setAttribute('data-theme', theme);
  }, [theme]);

  useEffect(() => {
    const onResize = () =>
      setIsViewerMode(window.innerWidth < VIEWER_BREAKPOINT_PX);
    window.addEventListener('resize', onResize);
    return () => window.removeEventListener('resize', onResize);
  }, []);

  useEffect(() => {
    return telemetryClient.subscribeState(next => {
      if (mountedRef.current) setTelemetry(next);
    });
  }, [telemetryClient]);

  const applyLoadedProject = useCallback(
    (
      loaded: ProjectResponse,
      preserve?: {filePath?: string; routineName?: string},
    ) => {
      setProject(loaded);
      pathCtrl.initFromProject(loaded, preserve?.filePath);
      routineCtrl.initFromProject(loaded, preserve?.routineName);
      setSelection(null);
      resetScrubRef.current();
      setBackendError(null);
      setDiskConflict(null);
      setSaveError(null);
      setReconnectAttempt(0);
    },
    [pathCtrl.initFromProject, routineCtrl.initFromProject],
  );

  const performReloadFromDisk = useCallback(async () => {
    setIsReloading(true);
    setSaveError(null);
    try {
      const res = await activeClient.reload();
      if (!mountedRef.current) return;
      if (!res.ok) {
        setSaveError(res.error);
        return;
      }
      applyLoadedProject(res, {
        filePath: pathCtrl.activeEntry?.file_path,
        routineName: routineCtrl.activeRoutine?.name,
      });
      setReconnectEpoch(e => e + 1);
    } catch (err) {
      if (!mountedRef.current) return;
      const msg = err instanceof Error ? err.message : 'Reload failed';
      setSaveError(msg);
      setBackendError(msg);
    } finally {
      if (mountedRef.current) setIsReloading(false);
    }
  }, [
    activeClient,
    applyLoadedProject,
    pathCtrl.activeEntry?.file_path,
    routineCtrl.activeRoutine?.name,
  ]);

  const handleRequestHeaderReload = useCallback(() => {
    const hasUnsaved =
      pathCtrl.isActiveDirty ||
      pathCtrl.dirtyPathIndices.size > 0 ||
      routineCtrl.isRoutineDirty;
    if (hasUnsaved) {
      dialogs.openConfirm({
        title: 'Reload workspace from disk?',
        message:
          'Reloading from disk will discard unsaved path and routine changes in the editor.',
        confirmLabel: 'Reload from disk',
        onConfirm: () => void performReloadFromDisk(),
      });
      return;
    }
    void performReloadFromDisk();
  }, [
    dialogs,
    pathCtrl.dirtyPathIndices.size,
    pathCtrl.isActiveDirty,
    performReloadFromDisk,
    routineCtrl.isRoutineDirty,
  ]);

  const handleOverwriteConflict = useCallback(() => {
    if (!diskConflict) return;
    if (diskConflict.kind === 'path') {
      const currentEntry = pathCtrl.paths[diskConflict.pathIndex];
      const latestSpec =
        currentEntry && currentEntry.file_path === diskConflict.filePath
          ? currentEntry.spec
          : diskConflict.spec;
      void pathCtrl.handleSavePath(true, {
        filePath: diskConflict.filePath,
        spec: latestSpec,
        pathIndex: diskConflict.pathIndex,
      });
    } else {
      void routineCtrl.retryRoutineSaveWithForce(diskConflict);
    }
  }, [diskConflict, pathCtrl, routineCtrl]);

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
          const demoProject = await defaultClients.demo.getProject();
          if (!mountedRef.current) return;
          setActiveClient(defaultClients.demo);
          applyLoadedProject(demoProject);
          return;
        }
        setBackendError(err instanceof Error ? err.message : String(err));
      }
    },
    [applyLoadedProject, defaultClients.demo],
  );

  useEffect(() => {
    void loadProject(injectedClient ?? defaultClients.http, !injectedClient);
  }, [defaultClients.http, injectedClient, loadProject]);

  // Automatic backend reconnect watchdog driven by explicit `reconnectAttempt`
  // counter (eliminating identical-string React state no-op).
  useEffect(() => {
    if (!backendError) return;
    if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
    const delayMs = Math.min(
      RECONNECT_MAX_DELAY_MS,
      RECONNECT_INITIAL_DELAY_MS + reconnectAttempt * 1000,
    );
    reconnectTimerRef.current = setTimeout(async () => {
      try {
        const probeClient = injectedClient ?? defaultClients.http;
        const loaded = await probeClient.getProject();
        if (!mountedRef.current) return;
        setBackendError(null);
        setReconnectAttempt(0);
        if (!project) {
          setActiveClient(probeClient);
          applyLoadedProject(loaded);
        }
      } catch {
        if (mountedRef.current) setReconnectAttempt(prev => prev + 1);
      }
    }, delayMs);
    return () => {
      if (reconnectTimerRef.current) {
        clearTimeout(reconnectTimerRef.current);
        reconnectTimerRef.current = null;
      }
    };
  }, [
    applyLoadedProject,
    backendError,
    defaultClients.http,
    injectedClient,
    project,
    reconnectAttempt,
  ]);

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';
      if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 's') {
        e.preventDefault();
        void pathCtrl.handleSavePath();
        return;
      }
      if (!inInput && (e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'z') {
        e.preventDefault();
        if (e.shiftKey) pathCtrl.handleRedo();
        else pathCtrl.handleUndo();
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
  }, [pathCtrl.handleRedo, pathCtrl.handleSavePath, pathCtrl.handleUndo]);

  const actionCatalog = useMemo(
    () =>
      buildActionCatalog(
        project?.actions ?? [],
        pathCtrl.paths,
        routineCtrl.routines,
        project?.subsystems ?? [],
      ),
    [pathCtrl.paths, project?.actions, project?.subsystems, routineCtrl.routines],
  );

  const routineEstimated = useMemo(
    () => Boolean(routineEval?.step_timings.some(st => st.estimated)),
    [routineEval],
  );

  const commitStampedWaypoint = useCallback(
    (bluePose: Pose2D, poseStdM: number, source: string) => {
      const nextIdx = pathCtrl.activeSpec?.waypoints.length ?? 0;
      pathCtrl.mutateActiveSpec(prev => ({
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
    [pathCtrl],
  );

  const handleRequestStampPose = useCallback(() => {
    if (!project) return;
    const elig = evaluateStampEligibility(telemetry, Date.now());
    if (!elig.allowed || !telemetry.latest_pose) return;
    const lp = telemetry.latest_pose;
    const bluePose: Pose2D = {x_m: lp.x_m, y_m: lp.y_m, yaw_rad: lp.yaw_rad};
    if (alliance === 'red') {
      const redPose = transformPoseForAlliance(
        bluePose,
        'red',
        project.field,
        flip,
      );
      setPendingRedStamp({
        redPose,
        bluePose,
        poseStdM: lp.pose_std_m,
        source: lp.source,
      });
      return;
    }
    commitStampedWaypoint(bluePose, lp.pose_std_m, lp.source);
  }, [alliance, commitStampedWaypoint, flip, project, telemetry]);

  const handleCheckManifest = async (target: string) => {
    const normalized = normalizeManifestTarget(target);
    setManifestLoading(true);
    try {
      const res = await activeClient.getRobotManifest(normalized);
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
        routineName={routineCtrl.activeRoutine?.name ?? 'No routine'}
        pathName={pathCtrl.activeSpec?.name ?? 'No path'}
        filePath={pathCtrl.activeEntry?.file_path ?? '—'}
        mode={project?.mode ?? 'workspace'}
        solverSource={evaluation?.solver_source}
        hasProject={project !== null && pathCtrl.activeSpec !== null}
        hasBackendError={backendError !== null}
        isDirty={pathCtrl.isActiveDirty}
        isRoutineDirty={routineCtrl.isRoutineDirty}
        hasRoutineErrors={Boolean(routineValidation && !routineValidation.ok)}
        isSaving={pathCtrl.isSaving}
        isReloading={isReloading}
        cycleDurationS={evaluation ? evaluation.duration_s : null}
        routineDurationS={routineEval ? routineEval.total_duration_s : null}
        routineEstimated={routineEstimated}
        autonomousPeriodS={project?.autonomous_period_s}
        telemetry={telemetry}
        robotManifest={manifestResult}
        localConfigSha256={project?.config_sha256 ?? ''}
        alliance={alliance}
        flip={flip}
        theme={theme}
        onSave={() => void pathCtrl.handleSavePath()}
        onSaveRoutine={() => routineCtrl.setSaveDialogOpen(true)}
        onReload={handleRequestHeaderReload}
        onAllianceChange={setAlliance}
        onFlipChange={setFlip}
        onThemeToggle={() => setTheme(t => (t === 'light' ? 'dark' : 'light'))}
        onOpenPitDialog={() => setPitDialogOpen(true)}
      />

      <div className="banner-stack">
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

        {diskConflict && (
          <DiskConflictBanner
            conflict={diskConflict}
            isBusy={
              isReloading || pathCtrl.isSaving || routineCtrl.isSavingRoutine
            }
            onReloadFromDisk={() => void performReloadFromDisk()}
            onOverwriteDisk={handleOverwriteConflict}
          />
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

        {project && (
          <WarningsPanel
            loadWarnings={project.load_warnings ?? []}
            evaluation={evaluation}
            routineEval={routineEval}
            onScrubToS={setScrubByS}
            onSelectStep={idx => {
              setLeftTab('routine');
              setSelection({kind: 'step', index: idx});
            }}
          />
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
      ) : !pathCtrl.activeSpec ? (
        <main className="stage-main" style={{padding: 24}}>
          <p className="inspector-empty">
            No spatial paths (.path.json) exist in this workspace yet.
          </p>
          <div>
            <button
              type="button"
              className="btn btn-primary"
              onClick={pathCtrl.handleCreatePath}
            >
              Create starter path
            </button>
          </div>
        </main>
      ) : (
        <div className="workspace">
          <LeftRail
            activeTab={leftTab}
            routines={routineCtrl.routines}
            activeRoutineIndex={routineCtrl.activeRoutineIndex}
            isRoutineDirty={routineCtrl.isRoutineDirty}
            isDemo={Boolean(isDemo)}
            isViewerMode={isViewerMode}
            routineValidation={routineValidation}
            routineEval={routineEval}
            paths={pathCtrl.paths}
            activePathIndex={pathCtrl.activePathIndex}
            dirtyPathIndices={pathCtrl.dirtyPathIndices}
            zones={pathCtrl.activeSpec.zones}
            poses={project.poses}
            actions={project.actions}
            actionCatalog={actionCatalog}
            subsystems={project.subsystems ?? []}
            autonomousTomlPath={project.autonomous_toml_path}
            selection={selection}
            importError={pathCtrl.importError}
            onTabChange={setLeftTab}
            onSelectRoutine={idx => {
              routineCtrl.setActiveRoutineIndex(idx);
              setSelection(null);
            }}
            onCreateRoutine={routineCtrl.handleCreateRoutine}
            onDuplicateRoutine={routineCtrl.handleDuplicateRoutine}
            onRenameRoutine={routineCtrl.handleRenameRoutine}
            onDeleteRoutine={routineCtrl.handleDeleteRoutine}
            onSaveRoutine={() => routineCtrl.setSaveDialogOpen(true)}
            onUpdateStartPose={routineCtrl.handleUpdateStartPose}
            onMatchFirstPathStart={routineCtrl.handleMatchFirstPathStart}
            onSelectStep={idx => setSelection({kind: 'step', index: idx})}
            onReorderStep={routineCtrl.handleReorderStep}
            onAddStep={routineCtrl.handleAddStep}
            onRequestDeleteStep={routineCtrl.requestDeleteStep}
            onSelectPath={pathCtrl.selectPath}
            onCreatePath={pathCtrl.handleCreatePath}
            onDuplicatePath={pathCtrl.handleDuplicatePath}
            onRenamePath={pathCtrl.handleRenamePath}
            onDeletePath={pathCtrl.handleDeletePath}
            onImportPathText={pathCtrl.handleImportPathText}
            onImportChoreoText={(text, fname) =>
              void pathCtrl.handleImportChoreoText(text, fname)
            }
            onExportActivePath={pathCtrl.handleExportActivePath}
            onSelectZone={idx => setSelection({kind: 'zone', index: idx})}
            onAddZone={() =>
              pathCtrl.handleAddZone(evaluation?.total_length_m ?? 6)
            }
            onAppendPoseWaypoint={pathCtrl.handleAppendPoseWaypoint}
            onAddActionToRoutine={actionName => {
              routineCtrl.handleAddStep(`do ${actionName}`);
              setLeftTab('routine');
            }}
            onPlaceActionOnPath={actionName =>
              pathCtrl.handlePlaceActionOnPath(actionName, scrubS)
            }
          />

          <main className="stage-main">
            <FieldCanvas
              field={project.field}
              spec={pathCtrl.activeSpec}
              evaluation={evaluation}
              routineEval={routineEval}
              routineStartPose={routineCtrl.activeRoutine?.start_pose}
              robotFootprint={project.robot_footprint ?? DEFAULT_ROBOT_FOOTPRINT}
              apriltags={project.apriltags ?? []}
              alliance={alliance}
              flip={flip}
              theme={theme}
              tool={tool}
              selection={selection}
              scrubS={scrubS}
              isPlaying={isPlaying}
              playbackSpeed={playbackSpeed}
              gridSnapM={gridSnapM}
              angleSnap={angleSnap}
              showAprilTags={showAprilTags}
              canUndo={pathCtrl.canUndo}
              canRedo={pathCtrl.canRedo}
              isViewerMode={isViewerMode}
              isEvalStale={backendError !== null}
              showLiveTrail={showLiveTrail}
              telemetry={telemetry}
              telemetryClient={telemetryClient}
              defaultActionName={project.actions[0]?.name ?? 'intake_on'}
              onToolChange={setTool}
              onSelect={setSelection}
              onScrubSChange={setScrubByS}
              onTogglePlay={() => setIsPlaying(p => !p)}
              onPlaybackSpeedChange={setPlaybackSpeed}
              onGridSnapChange={setGridSnapM}
              onToggleAngleSnap={() => setAngleSnap(a => !a)}
              onToggleAprilTags={() => setShowAprilTags(s => !s)}
              onReversePath={() => {
                const len = evaluation?.total_length_m ?? 0;
                pathCtrl.mutateActiveSpec(prev => reversePathSpec(prev, len));
              }}
              onUndo={pathCtrl.handleUndo}
              onRedo={pathCtrl.handleRedo}
              onMutateSpec={pathCtrl.mutateActiveSpec}
              onRequestStampPose={handleRequestStampPose}
            />

            <TractionStrip
              evaluation={evaluation}
              events={pathCtrl.activeSpec.events}
              hardwareCapMps={
                resolveHardwareMaxModuleSpeedMps(
                  project.dynamics,
                  dynamicsOverride,
                  evaluation,
                ).effectiveCapMps
              }
              isStale={backendError !== null}
              scrubS={scrubS}
              scrubT={scrubT}
              theme={theme}
              onScrubSChange={setScrubByS}
              onSelectEvent={idx => setSelection({kind: 'event', index: idx})}
            />
          </main>

          <RightInspector
            spec={pathCtrl.activeSpec}
            evaluation={evaluation}
            routine={routineCtrl.activeRoutine}
            routineValidation={routineValidation}
            routineEval={routineEval}
            paths={pathCtrl.paths}
            poses={project.poses}
            actions={project.actions}
            subsystems={project.subsystems ?? []}
            baseDynamics={project.dynamics}
            dynamicsOverride={dynamicsOverride}
            autonomousPeriodS={project.autonomous_period_s}
            alliance={alliance}
            selection={selection}
            isViewerMode={isViewerMode}
            onSelect={setSelection}
            onMutateSpec={pathCtrl.mutateActiveSpec}
            onDynamicsOverrideChange={setDynamicsOverride}
            onInsertWaypointAfter={idx => {
              if (!pathCtrl.activeSpec) return;
              const {nextSpec, insertedIndex} = insertWaypointAfter(
                pathCtrl.activeSpec,
                idx,
              );
              pathCtrl.mutateActiveSpec(() => nextSpec);
              setSelection({kind: 'waypoint', index: insertedIndex});
            }}
            onUpdateStep={routineCtrl.handleUpdateStep}
            onRequestDeleteSelection={() => {
              if (!selection) return;
              if (selection.kind === 'step') {
                routineCtrl.requestDeleteStep(selection.index);
              } else {
                pathCtrl.requestDeletePathSelection(selection);
              }
            }}
          />
        </div>
      )}

      <ConfirmDialog
        open={confirmState !== null}
        title={confirmState?.title ?? ''}
        message={confirmState?.message ?? ''}
        confirmLabel={confirmState?.confirmLabel ?? 'Confirm'}
        onConfirm={() => {
          const fn = confirmState?.onConfirm;
          setConfirmState(null);
          fn?.();
        }}
        onCancel={() => setConfirmState(null)}
      />

      <PromptDialog
        open={promptState !== null}
        title={promptState?.title ?? ''}
        label={promptState?.label ?? ''}
        initialValue={promptState?.initialValue ?? ''}
        confirmLabel={promptState?.confirmLabel ?? 'Confirm'}
        hint={promptState?.hint}
        onSubmit={val => {
          const fn = promptState?.onSubmit;
          setPromptState(null);
          fn?.(val);
        }}
        onCancel={() => setPromptState(null)}
      />

      <SaveRoutineDialog
        open={routineCtrl.saveDialogOpen && routineCtrl.activeRoutine !== null}
        routineName={routineCtrl.activeRoutine?.name ?? ''}
        autonomousTomlPath={project?.autonomous_toml_path ?? 'autonomous.toml'}
        unifiedDiff={routineValidation?.unified_diff ?? ''}
        warnings={routineValidation?.warnings ?? []}
        isSaving={routineCtrl.isSavingRoutine}
        onConfirm={() => void routineCtrl.handleConfirmSaveRoutine()}
        onCancel={() => routineCtrl.setSaveDialogOpen(false)}
      />

      <RedStampDialog
        open={pendingRedStamp !== null}
        redPose={pendingRedStamp?.redPose ?? null}
        bluePose={pendingRedStamp?.bluePose ?? null}
        flip={flip}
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
          telemetryClient.startReplay(pathCtrl.activeSpec?.waypoints ?? [])
        }
        onCheckManifest={target => void handleCheckManifest(target)}
        onToggleTrail={setShowLiveTrail}
        onClose={() => setPitDialogOpen(false)}
      />
    </div>
  );
};
