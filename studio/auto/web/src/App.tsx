// Root application shell for the talOS Autonomous & Spatial Path Builder.
//
// Coordinates:
//   - Project load, disk reload, conflict resolution, and reconnect watchdog
//     via `useAutoProjectLifecycle`.
//   - Path & routine state via `usePathController` and `useRoutineController`.
//   - Abortable path/routine evaluation & real-time playback via `useAutoEvaluators`.
//   - Decoupled `PitTelemetryClient` lifecycle and `< 768px` Viewer mode.

import React, {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {buildActionCatalog} from './action_catalog';
import {type AutoApiClient, HttpAutoClient} from './api_client';
import {AutoBannerStack} from './components/AutoBannerStack';
import {
  AutoDialogs,
  type ConfirmDialogState,
  type PendingRedStampState,
  type PromptDialogState,
} from './components/AutoDialogs';
import {AutoWorkspace} from './components/AutoWorkspace';
import {OfflineBackendNotice} from './components/ConflictBanner';
import {HeaderBar} from './components/HeaderBar';
import {transformPoseForAlliance} from './field_math';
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
  RobotFootprintOverride,
  RolloutSettings,
  Selection,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from './types';
import {
  DEFAULT_ROLLOUT_SETTINGS,
  useAutoEvaluators,
} from './useAutoEvaluators';
import {useAutoKeyboardShortcuts} from './useAutoKeyboardShortcuts';
import {useAutoProjectLifecycle} from './useAutoProjectLifecycle';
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
const STAMP_POSE_DECIMALS = 4;
const STAMP_HEADING_DECIMALS = 5;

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
  const defaultHttpClient = useMemo(() => new HttpAutoClient(), []);
  const activeClient = injectedClient ?? defaultHttpClient;
  const telemetryClient = useMemo(
    () => injectedTelemetry ?? new PitTelemetryClient(),
    [injectedTelemetry],
  );

  const [project, setProject] = useState<ProjectResponse | null>(null);
  const [backendError, setBackendError] = useState<string | null>(null);
  const [saveError, setSaveError] = useState<string | null>(null);
  const [diskConflict, setDiskConflict] = useState<
    PathDiskConflict | RoutineDiskConflict | null
  >(null);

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
  const [showRollout, setShowRollout] = useState(true);
  const [showSweptEnvelope, setShowSweptEnvelope] = useState(true);
  const [showKeepouts, setShowKeepouts] = useState(true);
  const [dynamicsOverride, setDynamicsOverride] = useState<DynamicsOverride>(
    {},
  );
  const [footprintOverride, setFootprintOverride] =
    useState<RobotFootprintOverride>({});
  const [rolloutSettings, setRolloutSettings] = useState<RolloutSettings>(
    DEFAULT_ROLLOUT_SETTINGS,
  );
  const [isViewerMode, setIsViewerMode] = useState(detectViewerMode);

  const [telemetry, setTelemetry] = useState<TelemetryConnectionState>(() =>
    telemetryClient.getState(),
  );
  const [showLiveTrail, setShowLiveTrail] = useState(true);
  const [pitDialogOpen, setPitDialogOpen] = useState(false);

  const [confirmState, setConfirmState] = useState<ConfirmDialogState | null>(
    null,
  );
  const [promptState, setPromptState] = useState<PromptDialogState | null>(
    null,
  );
  const [pendingRedStamp, setPendingRedStamp] =
    useState<PendingRedStampState | null>(null);
  const [statusMessage, setStatusMessage] = useState<string>('');
  const statusTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  const announceStatus = useCallback((msg: string) => {
    setStatusMessage(msg);
    if (statusTimerRef.current) clearTimeout(statusTimerRef.current);
    statusTimerRef.current = setTimeout(() => {
      if (mountedRef.current) setStatusMessage('');
    }, 3500);
  }, []);

  const mountedRef = useRef(true);
  const resetScrubRef = useRef<() => void>(() => {});
  const resetScrubCallback = useCallback(() => resetScrubRef.current(), []);

  const dialogs = useMemo(
    () => ({
      openConfirm: (cfg: ConfirmDialogState) => setConfirmState(cfg),
      openPrompt: (cfg: PromptDialogState) => setPromptState(cfg),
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
    onResetScrub: resetScrubCallback,
    onBackendError: setBackendError,
    onConfigShaUpdate: useCallback((sha: string) => {
      setProject(prev => (prev ? {...prev, config_sha256: sha} : prev));
    }, []),
    onSaveError: setSaveError,
    onDiskConflict: setDiskConflict,
    onStatusMessage: announceStatus,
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
    onStatusMessage: announceStatus,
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

  const lifecycle = useAutoProjectLifecycle({
    activeClient,
    project,
    backendError,
    diskConflict,
    mountedRef,
    dialogs,
    pathCtrl,
    routineCtrl,
    onProjectChange: setProject,
    onSelect: setSelection,
    onResetScrub: resetScrubCallback,
    onBackendError: setBackendError,
    onSaveError: setSaveError,
    onDiskConflict: setDiskConflict,
  });

  const {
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
  } = useAutoEvaluators({
    activeClient,
    activeSpec: pathCtrl.activeSpec,
    activeRoutine: routineCtrl.activeRoutine,
    paths: pathCtrl.paths,
    alliance,
    flip,
    dynamicsOverride,
    footprintOverride,
    rolloutSettings,
    isPlaying,
    playbackSpeed,
    reconnectEpoch: lifecycle.reconnectEpoch,
    onBackendError: setBackendError,
  });
  resetScrubRef.current = resetScrub;

  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      if (statusTimerRef.current) clearTimeout(statusTimerRef.current);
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

  useAutoKeyboardShortcuts({
    onSavePath: useCallback(() => {
      void pathCtrl.handleSavePath();
    }, [pathCtrl.handleSavePath]),
    onUndo: pathCtrl.handleUndo,
    onRedo: pathCtrl.handleRedo,
    onEscape: useCallback(() => {
      setSelection(null);
      setTool('select');
    }, []),
    onTogglePlay: useCallback(() => setIsPlaying(p => !p), []),
  });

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
            x_m: Number(bluePose.x_m.toFixed(STAMP_POSE_DECIMALS)),
            y_m: Number(bluePose.y_m.toFixed(STAMP_POSE_DECIMALS)),
            heading_rad: Number(bluePose.yaw_rad.toFixed(STAMP_HEADING_DECIMALS)),
            provenance: {
              source,
              timestamp_iso: new Date().toISOString(),
              pose_std_m: Number(poseStdM.toFixed(STAMP_POSE_DECIMALS)),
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
        hasAnyDirtyRoutine={routineCtrl.dirtyRoutineNames.size > 0}
        hasRoutineErrors={Boolean(routineValidation && !routineValidation.ok)}
        isSaving={pathCtrl.isSaving}
        isReloading={lifecycle.isReloading}
        cycleDurationS={evaluation ? evaluation.duration_s : null}
        routineDurationS={routineEval ? routineEval.total_duration_s : null}
        routineEstimated={routineEstimated}
        autonomousPeriodS={project?.autonomous_period_s}
        telemetry={telemetry}
        robotManifest={lifecycle.manifestResult}
        localConfigSha256={project?.config_sha256 ?? ''}
        alliance={alliance}
        flip={flip}
        theme={theme}
        onSave={() => void pathCtrl.handleSavePath()}
        onSaveRoutine={() => routineCtrl.setSaveDialogOpen(true)}
        onReload={lifecycle.handleRequestHeaderReload}
        onAllianceChange={setAlliance}
        onFlipChange={setFlip}
        onThemeToggle={() => setTheme(t => (t === 'light' ? 'dark' : 'light'))}
        onOpenPitDialog={() => setPitDialogOpen(true)}
      />

      <AutoBannerStack
        project={project}
        backendError={backendError}
        diskConflict={diskConflict}
        saveError={saveError}
        evalError={evalError}
        isViewerMode={isViewerMode}
        isConflictBusy={
          lifecycle.isReloading ||
          pathCtrl.isSaving ||
          routineCtrl.isSavingRoutine
        }
        evaluation={evaluation}
        rollout={rollout}
        routineEval={routineEval}
        onRetryBackend={() => void lifecycle.loadProject(activeClient)}
        onReloadFromDisk={lifecycle.handleRequestConflictReload}
        onOverwriteConflict={lifecycle.handleOverwriteConflict}
        onDismissSaveError={() => setSaveError(null)}
        onScrubToS={setScrubByS}
        onSelectStep={idx => {
          setLeftTab('routine');
          setSelection({kind: 'step', index: idx});
        }}
      />

      {!project ? (
        <main className="stage-main" style={{padding: 24}}>
          {backendError ? (
            <OfflineBackendNotice
              isStaticPreview={lifecycle.isStaticPreview}
              error={backendError}
              onRetry={() => void lifecycle.loadProject(activeClient)}
            />
          ) : (
            <p className="inspector-empty" data-testid="loading-state">
              Loading autonomous workspace…
            </p>
          )}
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
        <AutoWorkspace
          project={project}
          activeSpec={pathCtrl.activeSpec}
          pathCtrl={pathCtrl}
          routineCtrl={routineCtrl}
          actionCatalog={actionCatalog}
          evaluation={evaluation}
          rollout={rollout}
          rolloutLoading={rolloutLoading}
          rolloutError={rolloutError}
          rolloutSettings={rolloutSettings}
          routineValidation={routineValidation}
          routineEval={routineEval}
          leftTab={leftTab}
          alliance={alliance}
          flip={flip}
          theme={theme}
          tool={tool}
          selection={selection}
          scrubS={scrubS}
          scrubT={scrubT}
          isPlaying={isPlaying}
          playbackSpeed={playbackSpeed}
          gridSnapM={gridSnapM}
          angleSnap={angleSnap}
          showAprilTags={showAprilTags}
          showRollout={showRollout}
          showSweptEnvelope={showSweptEnvelope}
          showKeepouts={showKeepouts}
          dynamicsOverride={dynamicsOverride}
          footprintOverride={footprintOverride}
          isDemo={Boolean(isDemo)}
          isViewerMode={isViewerMode}
          isEvalStale={backendError !== null}
          showLiveTrail={showLiveTrail}
          telemetry={telemetry}
          telemetryClient={telemetryClient}
          onLeftTabChange={setLeftTab}
          onToolChange={setTool}
          onSelect={setSelection}
          onScrubSChange={setScrubByS}
          onTogglePlay={() => setIsPlaying(p => !p)}
          onPlaybackSpeedChange={setPlaybackSpeed}
          onGridSnapChange={setGridSnapM}
          onToggleAngleSnap={() => setAngleSnap(a => !a)}
          onToggleAprilTags={() => setShowAprilTags(s => !s)}
          onToggleRollout={() => setShowRollout(s => !s)}
          onToggleSweptEnvelope={() => setShowSweptEnvelope(s => !s)}
          onToggleKeepouts={() => setShowKeepouts(s => !s)}
          onDynamicsOverrideChange={setDynamicsOverride}
          onFootprintOverrideChange={setFootprintOverride}
          onRolloutSettingsChange={setRolloutSettings}
          onRequestStampPose={handleRequestStampPose}
        />
      )}

      <div
        className={`live-status-toast ${statusMessage ? 'live-status-toast-visible' : ''}`}
        role="status"
        aria-live="polite"
        data-testid="live-status-toast"
      >
        {statusMessage}
      </div>

      <AutoDialogs
        confirmState={confirmState}
        promptState={promptState}
        pendingRedStamp={pendingRedStamp}
        flip={flip}
        saveRoutineDialogOpen={routineCtrl.saveDialogOpen}
        activeRoutine={routineCtrl.activeRoutine}
        autonomousTomlPath={project?.autonomous_toml_path ?? 'autonomous.toml'}
        routineValidation={routineValidation}
        isSavingRoutine={routineCtrl.isSavingRoutine}
        pitDialogOpen={pitDialogOpen}
        telemetry={telemetry}
        showLiveTrail={showLiveTrail}
        manifestResult={lifecycle.manifestResult}
        localConfigSha256={project?.config_sha256 ?? ''}
        manifestLoading={lifecycle.manifestLoading}
        activeWaypoints={pathCtrl.activeSpec?.waypoints ?? []}
        onCloseConfirm={() => setConfirmState(null)}
        onClosePrompt={() => setPromptState(null)}
        onConfirmSaveRoutine={() => void routineCtrl.handleConfirmSaveRoutine()}
        onCancelSaveRoutine={() => routineCtrl.setSaveDialogOpen(false)}
        onConfirmRedStamp={stamp =>
          commitStampedWaypoint(stamp.bluePose, stamp.poseStdM, stamp.source)
        }
        onCancelRedStamp={() => setPendingRedStamp(null)}
        onConnectTelemetry={target => telemetryClient.connect(target)}
        onDisconnectTelemetry={() => telemetryClient.disconnect()}
        onStartReplay={waypoints => telemetryClient.startReplay(waypoints)}
        onCheckManifest={target => void lifecycle.handleCheckManifest(target)}
        onToggleTrail={setShowLiveTrail}
        onClosePitDialog={() => setPitDialogOpen(false)}
      />
    </div>
  );
};
