// Cohesive controller hook for spatial paths: undo/redo history, dirty hash
// tracking, atomic save, create, duplicate, rename, delete, JSON/Choreo
// import, canonical export, zones, poses, and event placement.

import {useCallback, useMemo, useRef, useState} from 'react';
import type {AutoApiClient} from './api_client';
import {
  createStarterPathSpec,
  sanitizeIdentifier,
  serializePathForExport,
  uniqueTrajectoryFilePath,
} from './path_helpers';
import {parsePathJson, pathSpecHash} from './path_schema';
import type {
  NamedPose,
  ProjectPathEntry,
  ProjectResponse,
  Selection,
  SpatialPathSpec,
} from './types';

const HISTORY_LIMIT = 80;

export interface DialogCallbacks {
  openConfirm: (cfg: {
    title: string;
    message: string;
    confirmLabel: string;
    onConfirm: () => void;
  }) => void;
  openPrompt: (cfg: {
    title: string;
    label: string;
    initialValue: string;
    confirmLabel: string;
    hint?: string;
    onSubmit: (value: string) => void;
  }) => void;
}

export interface UsePathControllerParams {
  activeClient: AutoApiClient;
  isDemo: boolean;
  mountedRef: React.RefObject<boolean>;
  dialogs: DialogCallbacks;
  onSelect: (sel: Selection) => void;
  onResetScrub: () => void;
  onBackendError: (msg: string | null) => void;
  onConfigShaUpdate: (sha: string) => void;
  onSaveError: (msg: string | null) => void;
}

export function usePathController(params: UsePathControllerParams) {
  const {
    activeClient,
    isDemo,
    mountedRef,
    dialogs,
    onSelect,
    onResetScrub,
    onBackendError,
    onConfigShaUpdate,
    onSaveError,
  } = params;

  const [paths, setPaths] = useState<ProjectPathEntry[]>([]);
  const [savedHashes, setSavedHashes] = useState<string[]>([]);
  const [activePathIndex, setActivePathIndex] = useState(0);
  const [undoStack, setUndoStack] = useState<SpatialPathSpec[]>([]);
  const [redoStack, setRedoStack] = useState<SpatialPathSpec[]>([]);
  const [isSaving, setIsSaving] = useState(false);
  const [importError, setImportError] = useState<string | null>(null);

  const pathsRef = useRef(paths);
  pathsRef.current = paths;

  const initFromProject = useCallback((loaded: ProjectResponse) => {
    setPaths(loaded.paths);
    setSavedHashes(loaded.paths.map(p => pathSpecHash(p.spec)));
    setActivePathIndex(0);
    setUndoStack([]);
    setRedoStack([]);
    setImportError(null);
  }, []);

  const activeEntry = paths[activePathIndex] ?? null;
  const activeSpec = activeEntry?.spec ?? null;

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

  const selectPath = useCallback(
    (idx: number) => {
      setActivePathIndex(idx);
      onSelect(null);
      setUndoStack([]);
      setRedoStack([]);
      onResetScrub();
      onSaveError(null);
    },
    [onResetScrub, onSaveError, onSelect],
  );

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
          canonical_json: undefined,
          spec: nextSpec,
        };
        return nextPaths;
      });
      onSaveError(null);
    },
    [activePathIndex, onSaveError],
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
        canonical_json: undefined,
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
        canonical_json: undefined,
        spec: nextSpec,
      };
      return next;
    });
  }, [activePathIndex, activeSpec, redoStack]);

  const handleSavePath = useCallback(async () => {
    if (!activeEntry) return;
    setIsSaving(true);
    onSaveError(null);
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
            next[activePathIndex] = {
              ...next[activePathIndex],
              sha256: res.sha256,
              canonical_json: res.canonical_json,
            };
          }
          return next;
        });
        if (typeof res.config_sha256 === 'string') {
          onConfigShaUpdate(res.config_sha256);
        }
        onBackendError(null);
      } else {
        onSaveError(res.error);
      }
    } catch (err) {
      if (!mountedRef.current) return;
      const msg = err instanceof Error ? err.message : 'Save failed';
      onSaveError(msg);
      onBackendError(msg);
    } finally {
      if (mountedRef.current) setIsSaving(false);
    }
  }, [
    activeClient,
    activeEntry,
    activePathIndex,
    mountedRef,
    onBackendError,
    onConfigShaUpdate,
    onSaveError,
  ]);

  const handleCreatePath = () => {
    const {name, filePath} = uniqueTrajectoryFilePath(
      `custom_path_${paths.length + 1}`,
      paths,
    );
    const newSpec = createStarterPathSpec(name);
    const nextIdx = paths.length;
    setPaths(prev => [
      ...prev,
      {name, file_path: filePath, sha256: pathSpecHash(newSpec), spec: newSpec},
    ]);
    setSavedHashes(prev => [...prev, '']);
    selectPath(nextIdx);
  };

  const handleDuplicatePath = () => {
    if (!activeSpec) return;
    const {name, filePath} = uniqueTrajectoryFilePath(
      `${activeSpec.name}_copy`,
      paths,
    );
    const dupSpec: SpatialPathSpec = {...structuredClone(activeSpec), name};
    const nextIdx = paths.length;
    setPaths(prev => [
      ...prev,
      {name, file_path: filePath, sha256: pathSpecHash(dupSpec), spec: dupSpec},
    ]);
    setSavedHashes(prev => [...prev, '']);
    selectPath(nextIdx);
  };

  const handleRenamePath = () => {
    if (!activeEntry || isDemo) return;
    const fromEntry = activeEntry;
    const targetIdx = activePathIndex;
    dialogs.openPrompt({
      title: 'Rename path file',
      label: 'New path name',
      initialValue: fromEntry.spec.name,
      confirmLabel: 'Rename path',
      hint: `Renames ${fromEntry.file_path} inside trajectories/ on disk.`,
      onSubmit: async raw => {
        const nextName = sanitizeIdentifier(raw, fromEntry.spec.name);
        const toFilePath = `trajectories/${nextName}.path.json`;
        try {
          const res = await activeClient.renamePath({
            from_file_path: fromEntry.file_path,
            to_file_path: toFilePath,
            name: nextName,
          });
          if (!mountedRef.current) return;
          if (!res.ok) {
            onSaveError(res.error);
            return;
          }
          setPaths(prev => {
            const next = prev.slice();
            const cur = next[targetIdx];
            if (!cur) return prev;
            const updatedSpec = {...cur.spec, name: res.name};
            next[targetIdx] = {
              name: res.name,
              file_path: res.to_file_path,
              sha256: res.sha256,
              canonical_json: res.canonical_json,
              spec: updatedSpec,
            };
            return next;
          });
          setSavedHashes(prev => {
            const next = prev.slice();
            const curSpec = pathsRef.current[targetIdx]?.spec;
            if (curSpec) {
              next[targetIdx] = pathSpecHash({...curSpec, name: res.name});
            }
            return next;
          });
          if (typeof res.config_sha256 === 'string') {
            onConfigShaUpdate(res.config_sha256);
          }
        } catch (err) {
          onSaveError(err instanceof Error ? err.message : 'Rename failed');
        }
      },
    });
  };

  const handleDeletePath = () => {
    if (!activeEntry || isDemo || paths.length <= 1) return;
    const targetEntry = activeEntry;
    const delIdx = activePathIndex;
    dialogs.openConfirm({
      title: `Delete path "${targetEntry.spec.name}"`,
      message: `Permanently delete ${targetEntry.file_path} from disk?`,
      confirmLabel: 'Delete path',
      onConfirm: async () => {
        if (savedHashes[delIdx] === '') {
          setPaths(prev => prev.filter((_, i) => i !== delIdx));
          setSavedHashes(prev => prev.filter((_, i) => i !== delIdx));
          setActivePathIndex(Math.max(0, delIdx - 1));
          onSelect(null);
          return;
        }
        try {
          const res = await activeClient.deletePath({
            file_path: targetEntry.file_path,
          });
          if (!mountedRef.current) return;
          if (!res.ok) {
            onSaveError(res.error);
            return;
          }
          setPaths(prev => prev.filter((_, i) => i !== delIdx));
          setSavedHashes(prev => prev.filter((_, i) => i !== delIdx));
          setActivePathIndex(Math.max(0, delIdx - 1));
          onSelect(null);
          if (typeof res.config_sha256 === 'string') {
            onConfigShaUpdate(res.config_sha256);
          }
        } catch (err) {
          onSaveError(err instanceof Error ? err.message : 'Delete failed');
        }
      },
    });
  };

  const handleImportPathText = (text: string, fileName: string) => {
    setImportError(null);
    try {
      const spec = parsePathJson(text);
      const rawStem = fileName.endsWith('.path.json')
        ? fileName.slice(0, -'.path.json'.length)
        : spec.name;
      const {filePath} = uniqueTrajectoryFilePath(rawStem, paths);
      const nextIdx = paths.length;
      setPaths(prev => [
        ...prev,
        {name: spec.name, file_path: filePath, sha256: pathSpecHash(spec), spec},
      ]);
      setSavedHashes(prev => [...prev, '']);
      selectPath(nextIdx);
    } catch (err) {
      setImportError(
        `Import rejected (${fileName}): ${err instanceof Error ? err.message : String(err)}`,
      );
    }
  };

  const handleImportChoreoText = async (text: string, fileName: string) => {
    setImportError(null);
    const stem = sanitizeIdentifier(fileName, 'choreo_path');
    try {
      const res = await activeClient.importChoreo({
        choreo_json: text,
        name: stem,
      });
      if (!mountedRef.current) return;
      if (!res.ok) {
        setImportError(`Choreo import rejected (${fileName}): ${res.error}`);
        return;
      }
      const {name, filePath} = uniqueTrajectoryFilePath(res.spec.name, paths);
      const importedSpec: SpatialPathSpec = {...res.spec, name};
      const nextIdx = paths.length;
      setPaths(prev => [
        ...prev,
        {
          name,
          file_path: filePath,
          sha256: res.sha256,
          canonical_json: res.canonical_json,
          spec: importedSpec,
        },
      ]);
      setSavedHashes(prev => [...prev, '']);
      selectPath(nextIdx);
    } catch (err) {
      setImportError(
        `Choreo import failed (${fileName}): ${err instanceof Error ? err.message : String(err)}`,
      );
    }
  };

  const handleExportActivePath = () => {
    if (!activeEntry) return;
    const json = serializePathForExport(activeEntry, isActiveDirty);
    const blob = new Blob([json], {type: 'application/json'});
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `${activeEntry.spec.name}.path.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleAddZone = (totalLengthM: number) => {
    const total = totalLengthM > 0 ? totalLengthM : 6;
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
    onSelect({kind: 'zone', index: nextIdx});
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
    onSelect({kind: 'waypoint', index: nextIdx});
  };

  const handlePlaceActionOnPath = (actionName: string, scrubS: number) => {
    const nextIdx = activeSpec?.events.length ?? 0;
    mutateActiveSpec(prev => ({
      ...prev,
      events: [
        ...prev.events,
        {
          name: `${actionName}_${nextIdx + 1}`,
          s_m: Number(scrubS.toFixed(2)),
          action: actionName,
        },
      ],
    }));
    onSelect({kind: 'event', index: nextIdx});
  };

  const requestDeletePathSelection = (sel: Exclude<Selection, null | {kind: 'step'; index: number}>) => {
    if (!activeSpec) return;
    if (sel.kind === 'waypoint') {
      if (activeSpec.waypoints.length <= 2) return;
      const idx = sel.index;
      dialogs.openConfirm({
        title: `Delete Waypoint W${idx + 1}`,
        message: `Remove Waypoint W${idx + 1} from "${activeSpec.name}"? You can undo with Ctrl+Z.`,
        confirmLabel: 'Delete waypoint',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            waypoints: prev.waypoints.filter((_, i) => i !== idx),
          }));
          onSelect(null);
        },
      });
    } else if (sel.kind === 'zone') {
      const idx = sel.index;
      const name = activeSpec.zones[idx]?.name ?? `zone ${idx + 1}`;
      dialogs.openConfirm({
        title: `Delete zone "${name}"`,
        message: `Remove speed/corridor zone "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete zone',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            zones: prev.zones.filter((_, i) => i !== idx),
          }));
          onSelect(null);
        },
      });
    } else if (sel.kind === 'obstacle') {
      const idx = sel.index;
      const name = activeSpec.obstacles[idx]?.name ?? `obstacle ${idx + 1}`;
      dialogs.openConfirm({
        title: `Delete obstacle "${name}"`,
        message: `Remove obstacle "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete obstacle',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            obstacles: prev.obstacles.filter((_, i) => i !== idx),
          }));
          onSelect(null);
        },
      });
    } else if (sel.kind === 'event') {
      const idx = sel.index;
      const name = activeSpec.events[idx]?.name ?? `event ${idx + 1}`;
      dialogs.openConfirm({
        title: `Delete event "${name}"`,
        message: `Remove spatial event trigger "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete event',
        onConfirm: () => {
          mutateActiveSpec(prev => ({
            ...prev,
            events: prev.events.filter((_, i) => i !== idx),
          }));
          onSelect(null);
        },
      });
    }
  };

  return {
    paths,
    activePathIndex,
    activeEntry,
    activeSpec,
    dirtyPathIndices,
    isActiveDirty,
    canUndo: undoStack.length > 0,
    canRedo: redoStack.length > 0,
    isSaving,
    importError,
    initFromProject,
    selectPath,
    mutateActiveSpec,
    handleUndo,
    handleRedo,
    handleSavePath,
    handleCreatePath,
    handleDuplicatePath,
    handleRenamePath,
    handleDeletePath,
    handleImportPathText,
    handleImportChoreoText,
    handleExportActivePath,
    handleAddZone,
    handleAppendPoseWaypoint,
    handlePlaceActionOnPath,
    requestDeletePathSelection,
  };
}
