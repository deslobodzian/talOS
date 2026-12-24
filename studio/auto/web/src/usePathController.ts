// Cohesive controller hook for spatial paths: undo/redo history, dirty hash
// tracking, atomic save, create, duplicate, rename, delete, JSON/Choreo
// import, canonical export, zones, poses, and event placement.

import {useCallback, useMemo, useRef, useState} from 'react';
import type {AutoApiClient} from './api_client';
import {
  createStarterPathSpec,
  insertEventSorted,
  sanitizePathStem,
  serializePathForExport,
  uniqueTrajectoryFilePath,
} from './path_helpers';
import {
  DEFAULT_GATE_HEADING_TOLERANCE_RAD,
  parsePathJson,
  pathSpecHash,
} from './path_schema';
import type {
  DiskConflictDetail,
  FieldDimensions,
  NamedPose,
  PathRenameSuccessResponse,
  ProjectPathEntry,
  ProjectResponse,
  Selection,
  SpatialGate,
  SpatialPathSpec,
} from './types';

const DEFAULT_GATE_HALF_SPAN_M = 0.75;
const DEFAULT_GATE_CORRIDOR_M = 0.25;
const GATE_FIELD_EDGE_MARGIN_M = 0.2;

export interface PathDiskConflict extends DiskConflictDetail {
  kind: 'path';
  filePath: string;
  spec: SpatialPathSpec;
  pathIndex: number;
}

const HISTORY_LIMIT = 80;

export interface PathHistoryState {
  paths: ProjectPathEntry[];
  undoStack: SpatialPathSpec[];
  redoStack: SpatialPathSpec[];
}

export function applyPathMutation(
  state: PathHistoryState,
  activePathIndex: number,
  updater: (prev: SpatialPathSpec) => SpatialPathSpec,
  recordHistory = true,
): PathHistoryState {
  const entry = state.paths[activePathIndex];
  if (!entry) return state;
  const nextSpec = updater(entry.spec);
  if (nextSpec === entry.spec) return state;
  const nextPaths = state.paths.slice();
  nextPaths[activePathIndex] = {
    ...entry,
    name: nextSpec.name,
    sha256: pathSpecHash(nextSpec),
    canonical_json: undefined,
    spec: nextSpec,
  };
  return {
    paths: nextPaths,
    undoStack: recordHistory
      ? [...state.undoStack.slice(-HISTORY_LIMIT + 1), entry.spec]
      : state.undoStack,
    redoStack: recordHistory ? [] : state.redoStack,
  };
}

export function applyPathUndo(
  state: PathHistoryState,
  activePathIndex: number,
): PathHistoryState {
  const entry = state.paths[activePathIndex];
  if (!entry || state.undoStack.length === 0) return state;
  const prevSpec = state.undoStack[state.undoStack.length - 1];
  const nextPaths = state.paths.slice();
  nextPaths[activePathIndex] = {
    ...entry,
    name: prevSpec.name,
    sha256: pathSpecHash(prevSpec),
    canonical_json: undefined,
    spec: prevSpec,
  };
  return {
    paths: nextPaths,
    undoStack: state.undoStack.slice(0, -1),
    redoStack: [...state.redoStack, entry.spec],
  };
}

export function applyPathRedo(
  state: PathHistoryState,
  activePathIndex: number,
): PathHistoryState {
  const entry = state.paths[activePathIndex];
  if (!entry || state.redoStack.length === 0) return state;
  const nextSpec = state.redoStack[state.redoStack.length - 1];
  const nextPaths = state.paths.slice();
  nextPaths[activePathIndex] = {
    ...entry,
    name: nextSpec.name,
    sha256: pathSpecHash(nextSpec),
    canonical_json: undefined,
    spec: nextSpec,
  };
  return {
    paths: nextPaths,
    undoStack: [...state.undoStack, entry.spec],
    redoStack: state.redoStack.slice(0, -1),
  };
}

// Computes the authoritative saved on-disk hash after `/api/path/rename`.
// Never hashes unsaved in-memory edits, so renaming a dirty path preserves
// its `Unsaved` status until the user explicitly saves.
export function computeRenamedSavedHash(
  wasDirty: boolean,
  updatedSpec: SpatialPathSpec,
  res: PathRenameSuccessResponse,
): string {
  if (res.canonical_json) {
    try {
      return pathSpecHash(parsePathJson(res.canonical_json));
    } catch {
      // Fall through to sha256 / clean hash if server JSON cannot be parsed.
    }
  }
  return wasDirty ? res.sha256 : pathSpecHash(updatedSpec);
}

// Applies an in-memory rename for a path that has never been written to disk
// (`savedHashes[targetIdx] === ''`), avoiding a 404 from `/api/path/rename`.
export function renameUnsavedPathEntry(
  paths: readonly ProjectPathEntry[],
  targetIdx: number,
  rawName: string,
): {ok: true; paths: ProjectPathEntry[]} | {ok: false; error: string} {
  const cur = paths[targetIdx];
  if (!cur) return {ok: false, error: 'Path entry not found'};
  const fallback = sanitizePathStem(cur.spec.name, 'custom_path');
  const nextName = sanitizePathStem(rawName, fallback);
  const toFilePath = `trajectories/${nextName}.path.json`;
  if (
    paths.some(
      (p, i) =>
        i !== targetIdx &&
        (p.file_path === toFilePath || p.spec.name === nextName),
    )
  ) {
    return {ok: false, error: `A path named "${nextName}" already exists.`};
  }
  const updatedSpec: SpatialPathSpec = {...cur.spec, name: nextName};
  const nextPaths = paths.slice();
  nextPaths[targetIdx] = {
    name: nextName,
    file_path: toFilePath,
    sha256: pathSpecHash(updatedSpec),
    canonical_json: undefined,
    spec: updatedSpec,
  };
  return {ok: true, paths: nextPaths};
}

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
  onDiskConflict?: (conflict: PathDiskConflict | null) => void;
  onStatusMessage?: (msg: string) => void;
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
    onDiskConflict,
    onStatusMessage,
  } = params;

  // Cohesive history state updated purely so React StrictMode double-renders
  // can never push or pop duplicate undo/redo entries.
  const [history, setHistory] = useState<PathHistoryState>({
    paths: [],
    undoStack: [],
    redoStack: [],
  });
  const [savedHashes, setSavedHashes] = useState<string[]>([]);
  const [activePathIndex, setActivePathIndex] = useState(0);
  const [isSaving, setIsSaving] = useState(false);
  const [importError, setImportError] = useState<string | null>(null);

  const {paths, undoStack, redoStack} = history;
  const pathsRef = useRef(paths);
  pathsRef.current = paths;
  const savedHashesRef = useRef(savedHashes);
  savedHashesRef.current = savedHashes;

  const setPaths = useCallback(
    (
      updater:
        | ProjectPathEntry[]
        | ((prev: ProjectPathEntry[]) => ProjectPathEntry[]),
    ) => {
      setHistory(prev => {
        const nextPaths =
          typeof updater === 'function' ? updater(prev.paths) : updater;
        return nextPaths === prev.paths ? prev : {...prev, paths: nextPaths};
      });
    },
    [],
  );

  const initFromProject = useCallback(
    (loaded: ProjectResponse, preserveFilePath?: string) => {
      setHistory({paths: loaded.paths, undoStack: [], redoStack: []});
      setSavedHashes(loaded.paths.map(p => pathSpecHash(p.spec)));
      const preservedIdx = preserveFilePath
        ? loaded.paths.findIndex(p => p.file_path === preserveFilePath)
        : -1;
      setActivePathIndex(preservedIdx >= 0 ? preservedIdx : 0);
      setImportError(null);
    },
    [],
  );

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
    (idx: number, options?: {preserveSelection?: boolean}) => {
      setActivePathIndex(idx);
      if (!options?.preserveSelection) onSelect(null);
      setHistory(prev =>
        prev.undoStack.length === 0 && prev.redoStack.length === 0
          ? prev
          : {...prev, undoStack: [], redoStack: []},
      );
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
      setHistory(prev =>
        applyPathMutation(prev, activePathIndex, updater, recordHistory),
      );
      onSaveError(null);
    },
    [activePathIndex, onSaveError],
  );

  const handleUndo = useCallback(() => {
    setHistory(prev => applyPathUndo(prev, activePathIndex));
  }, [activePathIndex]);

  const handleRedo = useCallback(() => {
    setHistory(prev => applyPathRedo(prev, activePathIndex));
  }, [activePathIndex]);

  const handleSavePath = useCallback(
    async (
      force = false,
      targetOverride?: {
        filePath: string;
        spec: SpatialPathSpec;
        pathIndex: number;
      },
    ) => {
      const target = targetOverride
        ? targetOverride
        : activeEntry
          ? {
              filePath: activeEntry.file_path,
              spec: activeEntry.spec,
              pathIndex: activePathIndex,
            }
          : null;
      if (!target) return;
      setIsSaving(true);
      onSaveError(null);
      try {
        const res = await activeClient.savePath({
          file_path: target.filePath,
          spec: target.spec,
          ...(force ? {force: true} : {}),
        });
        if (!mountedRef.current) return;
        if (res.ok) {
          onDiskConflict?.(null);
          setSavedHashes(prev => {
            const next = prev.slice();
            if (target.pathIndex >= 0 && target.pathIndex < next.length) {
              next[target.pathIndex] = pathSpecHash(target.spec);
            }
            return next;
          });
          setPaths(prev => {
            const next = prev.slice();
            if (next[target.pathIndex]) {
              next[target.pathIndex] = {
                ...next[target.pathIndex],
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
          onStatusMessage?.(`Saved path "${target.spec.name}"`);
        } else if (res.code === 'disk_conflict' && onDiskConflict) {
          onDiskConflict({
            kind: 'path',
            path: res.path ?? target.filePath,
            error: res.error,
            expected_sha256: res.expected_sha256 ?? '',
            actual_sha256: res.actual_sha256 ?? '',
            filePath: target.filePath,
            spec: target.spec,
            pathIndex: target.pathIndex,
          });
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
    },
    [
      activeClient,
      activeEntry,
      activePathIndex,
      mountedRef,
      onBackendError,
      onConfigShaUpdate,
      onDiskConflict,
      onSaveError,
      onStatusMessage,
      setPaths,
    ],
  );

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
    const isUnsavedNew = savedHashesRef.current[targetIdx] === '';
    dialogs.openPrompt({
      title: 'Rename path file',
      label: 'New path name',
      initialValue: fromEntry.spec.name,
      confirmLabel: 'Rename path',
      hint: isUnsavedNew
        ? 'Lowercase [a-z][a-z0-9_]* — renames this unsaved path in memory before saving.'
        : `Lowercase [a-z][a-z0-9_]* — renames ${fromEntry.file_path} inside trajectories/ on disk.`,
      onSubmit: async raw => {
        if (savedHashesRef.current[targetIdx] === '') {
          const renamed = renameUnsavedPathEntry(pathsRef.current, targetIdx, raw);
          if (!renamed.ok) {
            onSaveError(renamed.error);
            return;
          }
          setPaths(renamed.paths);
          onSaveError(null);
          return;
        }
        const fallback = sanitizePathStem(fromEntry.spec.name, 'custom_path');
        const nextName = sanitizePathStem(raw, fallback);
        const toFilePath = `trajectories/${nextName}.path.json`;
        if (
          toFilePath === fromEntry.file_path &&
          nextName === fromEntry.spec.name
        ) {
          return;
        }
        const curBefore = pathsRef.current[targetIdx];
        const wasDirty = curBefore
          ? pathSpecHash(curBefore.spec) !== savedHashesRef.current[targetIdx]
          : false;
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
          const latestCur = pathsRef.current[targetIdx];
          const updatedSpec: SpatialPathSpec = latestCur
            ? {...latestCur.spec, name: res.name}
            : {...fromEntry.spec, name: res.name};
          const nextSavedHash = computeRenamedSavedHash(
            wasDirty,
            updatedSpec,
            res,
          );
          setPaths(prev => {
            const next = prev.slice();
            const cur = next[targetIdx];
            if (!cur) return prev;
            const nextSpec = {...cur.spec, name: res.name};
            next[targetIdx] = {
              name: res.name,
              file_path: res.to_file_path,
              sha256: wasDirty ? pathSpecHash(nextSpec) : res.sha256,
              canonical_json: wasDirty ? undefined : res.canonical_json,
              spec: nextSpec,
            };
            return next;
          });
          setSavedHashes(prev => {
            const next = prev.slice();
            next[targetIdx] = nextSavedHash;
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
    const stem = sanitizePathStem(fileName, 'choreo_path');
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
    onStatusMessage?.(`Exported ${activeEntry.spec.name}.path.json`);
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

  const handleAddGate = (field: FieldDimensions) => {
    if (!activeSpec) return;
    const existingGates = activeSpec.gates ?? [];
    const nextIdx = existingGates.length;
    const wps = activeSpec.waypoints;
    const midWp =
      wps.length >= 2
        ? {
            x_m: 0.5 * (wps[0].x_m + wps[wps.length - 1].x_m),
            y_m: 0.5 * (wps[0].y_m + wps[wps.length - 1].y_m),
          }
        : {x_m: field.length_m * 0.5, y_m: field.width_m * 0.5};
    const entryX = Math.max(
      GATE_FIELD_EDGE_MARGIN_M,
      Math.min(
        field.length_m - GATE_FIELD_EDGE_MARGIN_M - DEFAULT_GATE_HALF_SPAN_M * 2,
        midWp.x_m - DEFAULT_GATE_HALF_SPAN_M,
      ),
    );
    const exitX = Math.min(
      field.length_m - GATE_FIELD_EDGE_MARGIN_M,
      entryX + DEFAULT_GATE_HALF_SPAN_M * 2,
    );
    const y = Math.max(
      GATE_FIELD_EDGE_MARGIN_M,
      Math.min(field.width_m - GATE_FIELD_EDGE_MARGIN_M, midWp.y_m),
    );
    const newGate: SpatialGate = {
      name: `gate_${nextIdx + 1}`,
      entry_x_m: Number(entryX.toFixed(3)),
      entry_y_m: Number(y.toFixed(3)),
      exit_x_m: Number(exitX.toFixed(3)),
      exit_y_m: Number(y.toFixed(3)),
      corridor_left_m: DEFAULT_GATE_CORRIDOR_M,
      corridor_right_m: DEFAULT_GATE_CORRIDOR_M,
      allowed_headings_rad: [0, Math.PI],
      heading_tolerance_rad: DEFAULT_GATE_HEADING_TOLERANCE_RAD,
    };
    mutateActiveSpec(prev => ({
      ...prev,
      gates: [...(prev.gates ?? []), newGate],
    }));
    onSelect({kind: 'gate', index: nextIdx});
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
    const existing = activeSpec?.events ?? [];
    const newEvent = {
      name: `${actionName}_${existing.length + 1}`,
      s_m: Number(scrubS.toFixed(2)),
      action: actionName,
    };
    const {index: sortedIdx} = insertEventSorted(existing, newEvent);
    mutateActiveSpec(prev => ({
      ...prev,
      events: insertEventSorted(prev.events, newEvent).events,
    }));
    onSelect({kind: 'event', index: sortedIdx});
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
    } else if (sel.kind === 'gate') {
      const idx = sel.index;
      const gates = activeSpec.gates ?? [];
      const name = gates[idx]?.name ?? `gate ${idx + 1}`;
      dialogs.openConfirm({
        title: `Delete gate "${name}"`,
        message: `Remove spatial gate "${name}" from "${activeSpec.name}"?`,
        confirmLabel: 'Delete gate',
        onConfirm: () => {
          mutateActiveSpec(prev => {
            const nextGates = (prev.gates ?? []).filter((_, i) => i !== idx);
            if (nextGates.length === 0) {
              const {gates: _omitted, ...rest} = prev;
              return rest;
            }
            return {...prev, gates: nextGates};
          });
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
    handleAddGate,
    handleAppendPoseWaypoint,
    handlePlaceActionOnPath,
    requestDeletePathSelection,
  };
}
