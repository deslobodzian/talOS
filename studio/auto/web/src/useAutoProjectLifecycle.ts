// Project load, disk reload, disk-conflict overwrite, automatic backend
// reconnect watchdog, and robot manifest verification lifecycle hook for
// `App.tsx`.

import {type RefObject, useCallback, useEffect, useRef, useState} from 'react';
import {type AutoApiClient, BackendUnavailableError} from './api_client';
import {normalizeManifestTarget} from './path_helpers';
import type {
  ProjectPathEntry,
  ProjectResponse,
  RobotManifestResponse,
  RoutineSpec,
  Selection,
} from './types';

export interface UnsavedWorkspaceSummary {
  dirtyPaths: string[];
  dirtyRoutines: string[];
  hasAny: boolean;
}

export function collectUnsavedWorkspaceSummary(
  paths: readonly ProjectPathEntry[],
  dirtyPathIndices: ReadonlySet<number>,
  routines: readonly RoutineSpec[],
  dirtyRoutineNames: ReadonlySet<string>,
  exclude?: {pathFile?: string; routineName?: string},
): UnsavedWorkspaceSummary {
  const dirtyPaths: string[] = [];
  dirtyPathIndices.forEach(idx => {
    const entry = paths[idx];
    if (entry && entry.file_path !== exclude?.pathFile) {
      dirtyPaths.push(entry.spec.name);
    }
  });
  const dirtyRoutines: string[] = [];
  for (const r of routines) {
    if (dirtyRoutineNames.has(r.name) && r.name !== exclude?.routineName) {
      dirtyRoutines.push(r.name);
    }
  }
  return {
    dirtyPaths,
    dirtyRoutines,
    hasAny: dirtyPaths.length > 0 || dirtyRoutines.length > 0,
  };
}

export function formatUnsavedDiscardWarning(
  summary: UnsavedWorkspaceSummary,
): string {
  const parts: string[] = [];
  if (summary.dirtyPaths.length > 0) {
    parts.push(`path(s): ${summary.dirtyPaths.join(', ')}`);
  }
  if (summary.dirtyRoutines.length > 0) {
    parts.push(`routine(s): ${summary.dirtyRoutines.join(', ')}`);
  }
  if (parts.length === 0) {
    return 'Reloading from disk will discard unsaved changes in the editor.';
  }
  return `Reloading from disk will discard unsaved edits in ${parts.join(' and ')}.`;
}
import type {
  DialogCallbacks,
  PathDiskConflict,
  usePathController,
} from './usePathController';
import type {
  RoutineDiskConflict,
  useRoutineController,
} from './useRoutineController';

const RECONNECT_INITIAL_DELAY_MS = 1500;
const RECONNECT_BACKOFF_STEP_MS = 1000;
const RECONNECT_MAX_DELAY_MS = 6000;

export interface UseAutoProjectLifecycleParams {
  activeClient: AutoApiClient;
  project: ProjectResponse | null;
  backendError: string | null;
  diskConflict: PathDiskConflict | RoutineDiskConflict | null;
  mountedRef: RefObject<boolean>;
  dialogs: DialogCallbacks;
  pathCtrl: ReturnType<typeof usePathController>;
  routineCtrl: ReturnType<typeof useRoutineController>;
  onProjectChange: (next: ProjectResponse | null) => void;
  onSelect: (sel: Selection) => void;
  onResetScrub: () => void;
  onStopPlayback?: () => void;
  onBackendError: (msg: string | null) => void;
  onSaveError: (msg: string | null) => void;
  onActionError?: (msg: string | null) => void;
  onDiskConflict: (
    conflict: PathDiskConflict | RoutineDiskConflict | null,
  ) => void;
}

export function useAutoProjectLifecycle({
  activeClient,
  project,
  backendError,
  diskConflict,
  mountedRef,
  dialogs,
  pathCtrl,
  routineCtrl,
  onProjectChange,
  onSelect,
  onResetScrub,
  onStopPlayback,
  onBackendError,
  onSaveError,
  onActionError,
  onDiskConflict,
}: UseAutoProjectLifecycleParams) {
  const [isStaticPreview, setIsStaticPreview] = useState(false);
  const [reconnectAttempt, setReconnectAttempt] = useState(0);
  const [reconnectEpoch, setReconnectEpoch] = useState(0);
  const [isReloading, setIsReloading] = useState(false);
  const [manifestResult, setManifestResult] =
    useState<RobotManifestResponse | null>(null);
  const [manifestLoading, setManifestLoading] = useState(false);

  const reconnectTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const prevBackendErrorRef = useRef<string | null>(null);
  const loadGenRef = useRef(0);

  const reportActionError = useCallback(
    (msg: string | null) => {
      if (onActionError) onActionError(msg);
      else onSaveError(msg);
    },
    [onActionError, onSaveError],
  );

  // Increment `reconnectEpoch` whenever `backendError` clears so evaluators
  // immediately re-run with current alliance, flip, spec, and routine state.
  useEffect(() => {
    if (prevBackendErrorRef.current !== null && backendError === null) {
      setReconnectEpoch(e => e + 1);
    }
    prevBackendErrorRef.current = backendError;
  }, [backendError]);

  useEffect(() => {
    return () => {
      loadGenRef.current += 1;
      if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
    };
  }, []);

  const applyLoadedProject = useCallback(
    (
      loaded: ProjectResponse,
      preserve?: {filePath?: string; routineName?: string},
    ) => {
      onStopPlayback?.();
      onProjectChange(loaded);
      pathCtrl.initFromProject(loaded, preserve?.filePath);
      routineCtrl.initFromProject(loaded, preserve?.routineName);
      onSelect(null);
      onResetScrub();
      onBackendError(null);
      setIsStaticPreview(false);
      onDiskConflict(null);
      onSaveError(null);
      onActionError?.(null);
      setReconnectAttempt(0);
    },
    [
      onActionError,
      onBackendError,
      onDiskConflict,
      onProjectChange,
      onResetScrub,
      onSaveError,
      onSelect,
      onStopPlayback,
      pathCtrl.initFromProject,
      routineCtrl.initFromProject,
    ],
  );

  const performReloadFromDisk = useCallback(async () => {
    const gen = ++loadGenRef.current;
    onStopPlayback?.();
    setIsReloading(true);
    onSaveError(null);
    onActionError?.(null);
    try {
      const res = await activeClient.reload();
      if (!mountedRef.current || gen !== loadGenRef.current) return;
      if (!res.ok) {
        reportActionError(`Reload failed: ${res.error}`);
        return;
      }
      applyLoadedProject(res, {
        filePath: pathCtrl.activeEntry?.file_path,
        routineName: routineCtrl.activeRoutine?.name,
      });
      setReconnectEpoch(e => e + 1);
    } catch (err) {
      if (!mountedRef.current || gen !== loadGenRef.current) return;
      const msg = err instanceof Error ? err.message : 'Reload failed';
      reportActionError(`Reload failed: ${msg}`);
      if (err instanceof BackendUnavailableError) {
        onBackendError(msg);
      }
    } finally {
      if (mountedRef.current) setIsReloading(false);
    }
  }, [
    activeClient,
    applyLoadedProject,
    mountedRef,
    onActionError,
    onBackendError,
    onSaveError,
    onStopPlayback,
    pathCtrl.activeEntry?.file_path,
    reportActionError,
    routineCtrl.activeRoutine?.name,
  ]);

  const handleRequestHeaderReload = useCallback(() => {
    const summary = collectUnsavedWorkspaceSummary(
      pathCtrl.paths,
      pathCtrl.dirtyPathIndices,
      routineCtrl.routines,
      routineCtrl.dirtyRoutineNames,
    );
    if (summary.hasAny) {
      dialogs.openConfirm({
        title: 'Reload workspace from disk?',
        message: formatUnsavedDiscardWarning(summary),
        confirmLabel: 'Reload from disk',
        onConfirm: () => void performReloadFromDisk(),
      });
      return;
    }
    void performReloadFromDisk();
  }, [
    dialogs,
    pathCtrl.dirtyPathIndices,
    pathCtrl.paths,
    performReloadFromDisk,
    routineCtrl.dirtyRoutineNames,
    routineCtrl.routines,
  ]);

  const handleRequestConflictReload = useCallback(() => {
    const exclude =
      diskConflict?.kind === 'path'
        ? {pathFile: diskConflict.filePath}
        : diskConflict?.kind === 'routine'
          ? {routineName: diskConflict.request.name}
          : undefined;
    const otherUnsaved = collectUnsavedWorkspaceSummary(
      pathCtrl.paths,
      pathCtrl.dirtyPathIndices,
      routineCtrl.routines,
      routineCtrl.dirtyRoutineNames,
      exclude,
    );
    if (otherUnsaved.hasAny) {
      dialogs.openConfirm({
        title: 'Discard other unsaved edits and reload?',
        message: formatUnsavedDiscardWarning(otherUnsaved),
        confirmLabel: 'Reload from disk',
        onConfirm: () => void performReloadFromDisk(),
      });
      return;
    }
    void performReloadFromDisk();
  }, [
    dialogs,
    diskConflict,
    pathCtrl.dirtyPathIndices,
    pathCtrl.paths,
    performReloadFromDisk,
    routineCtrl.dirtyRoutineNames,
    routineCtrl.routines,
  ]);

  const handleOverwriteConflict = useCallback(() => {
    if (!diskConflict) return;
    if (diskConflict.kind === 'path') {
      const liveIdx = pathCtrl.paths.findIndex(
        p => p.file_path === diskConflict.filePath,
      );
      const currentEntry = liveIdx >= 0 ? pathCtrl.paths[liveIdx] : null;
      const latestSpec = currentEntry ? currentEntry.spec : diskConflict.spec;
      void pathCtrl.handleSavePath(true, {
        filePath: diskConflict.filePath,
        spec: latestSpec,
        pathIndex: liveIdx >= 0 ? liveIdx : diskConflict.pathIndex,
      });
    } else {
      void routineCtrl.retryRoutineSaveWithForce(diskConflict);
    }
  }, [diskConflict, pathCtrl, routineCtrl]);

  const loadProject = useCallback(
    async (clientToUse: AutoApiClient) => {
      const gen = ++loadGenRef.current;
      try {
        const loaded = await clientToUse.getProject();
        if (!mountedRef.current || gen !== loadGenRef.current) return;
        applyLoadedProject(loaded);
      } catch (err) {
        if (!mountedRef.current || gen !== loadGenRef.current) return;
        const staticNotFound =
          err instanceof BackendUnavailableError && err.isStaticNotFound;
        setIsStaticPreview(staticNotFound);
        onBackendError(err instanceof Error ? err.message : String(err));
      }
    },
    [applyLoadedProject, mountedRef, onBackendError],
  );

  useEffect(() => {
    void loadProject(activeClient);
  }, [activeClient, loadProject]);

  // Automatic backend reconnect watchdog driven by explicit `reconnectAttempt`
  // counter (eliminating identical-string React state no-op). Suppressed in
  // static preview (HTTP 404) so DevTools is not spammed; Retry triggers load.
  useEffect(() => {
    if (!backendError || isStaticPreview) return;
    if (reconnectTimerRef.current) clearTimeout(reconnectTimerRef.current);
    const delayMs = Math.min(
      RECONNECT_MAX_DELAY_MS,
      RECONNECT_INITIAL_DELAY_MS + reconnectAttempt * RECONNECT_BACKOFF_STEP_MS,
    );
    const gen = ++loadGenRef.current;
    reconnectTimerRef.current = setTimeout(async () => {
      try {
        const loaded = await activeClient.getProject();
        if (!mountedRef.current || gen !== loadGenRef.current) return;
        onBackendError(null);
        setIsStaticPreview(false);
        setReconnectAttempt(0);
        const unsaved = collectUnsavedWorkspaceSummary(
          pathCtrl.paths,
          pathCtrl.dirtyPathIndices,
          routineCtrl.routines,
          routineCtrl.dirtyRoutineNames,
        );
        if (!project || !unsaved.hasAny) {
          applyLoadedProject(loaded, {
            filePath: pathCtrl.activeEntry?.file_path,
            routineName: routineCtrl.activeRoutine?.name,
          });
        }
      } catch (err) {
        if (!mountedRef.current || gen !== loadGenRef.current) return;
        if (err instanceof BackendUnavailableError && err.isStaticNotFound) {
          setIsStaticPreview(true);
          return;
        }
        setReconnectAttempt(prev => prev + 1);
      }
    }, delayMs);
    return () => {
      if (reconnectTimerRef.current) {
        clearTimeout(reconnectTimerRef.current);
        reconnectTimerRef.current = null;
      }
    };
  }, [
    activeClient,
    applyLoadedProject,
    backendError,
    isStaticPreview,
    mountedRef,
    onBackendError,
    pathCtrl.activeEntry?.file_path,
    pathCtrl.dirtyPathIndices,
    pathCtrl.paths,
    project,
    reconnectAttempt,
    routineCtrl.activeRoutine?.name,
    routineCtrl.dirtyRoutineNames,
    routineCtrl.routines,
  ]);

  const handleCheckManifest = useCallback(
    async (target: string) => {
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
    },
    [activeClient, mountedRef],
  );

  return {
    isStaticPreview,
    reconnectEpoch,
    isReloading,
    manifestResult,
    manifestLoading,
    loadProject,
    performReloadFromDisk,
    handleRequestHeaderReload,
    handleRequestConflictReload,
    handleOverwriteConflict,
    handleCheckManifest,
  };
}
