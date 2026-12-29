// Cohesive controller hook for spatial paths: undo/redo history, dirty hash
// tracking, atomic save, create, duplicate, rename, delete, JSON/Choreo
// import, canonical export, zones, poses, and event placement.

import {useCallback, useMemo, useRef, useState} from 'react';
import type {AutoApiClient} from './api_client';
import {clampToField} from './field_math';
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
import {firstPathIndexOf} from './step_labels';
import {primaryModLabel} from './useAutoKeyboardShortcuts';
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
const DEFAULT_ZONE_FALLBACK_LENGTH_M = 6;
const DEFAULT_ZONE_START_FRACTION = 0.25;
const DEFAULT_ZONE_END_FRACTION = 0.55;
const MIN_ZONE_SPAN_M = 0.5;
const DEFAULT_ZONE_MAX_SPEED_MPS = 2.5;
const HISTORY_LIMIT = 80;

export interface PathDiskConflict extends DiskConflictDetail {
  kind: 'path';
  filePath: string;
  spec: SpatialPathSpec;
  pathIndex: number;
}

export interface PathUndoStacks {
  undoStack: SpatialPathSpec[];
  redoStack: SpatialPathSpec[];
}

const EMPTY_UNDO_STACKS: PathUndoStacks = {
  undoStack: [],
  redoStack: [],
};

export interface PathHistoryState {
  paths: ProjectPathEntry[];
  // Per-file_path undo/redo stacks so switching paths preserves history and
  // deleting a path can never pop its history into a surviving neighbor.
  historyByFilePath?: Record<string, PathUndoStacks>;
  // Mirrors the last-mutated path's stacks for backwards compatibility with
  // direct pure-helper callers.
  undoStack: SpatialPathSpec[];
  redoStack: SpatialPathSpec[];
}

function getStacksForEntry(
  state: PathHistoryState,
  filePath: string,
): PathUndoStacks {
  if (state.historyByFilePath) {
    return state.historyByFilePath[filePath] ?? EMPTY_UNDO_STACKS;
  }
  return {undoStack: state.undoStack, redoStack: state.redoStack};
}

export function sanitizeSelectionForSpec(
  selection: Selection,
  spec: SpatialPathSpec | null,
): Selection {
  if (!selection || selection.kind === 'step') return selection;
  if (!spec || selection.index < 0) return null;
  const counts: Record<Exclude<NonNullable<Selection>['kind'], 'step'>, number> = {
    waypoint: spec.waypoints.length,
    zone: spec.zones.length,
    gate: (spec.gates ?? []).length,
    obstacle: spec.obstacles.length,
    event: spec.events.length,
  };
  return selection.index < counts[selection.kind] ? selection : null;
}

export function remapSelectionForReverse(
  selection: Selection,
  prevSpec: SpatialPathSpec,
  reversedSpec: SpatialPathSpec,
): Selection {
  if (!selection || selection.kind === 'step') return selection;
  if (selection.kind === 'waypoint') {
    const mapped = prevSpec.waypoints.length - 1 - selection.index;
    return mapped >= 0 && mapped < reversedSpec.waypoints.length
      ? {kind: 'waypoint', index: mapped}
      : null;
  }
  if (selection.kind === 'zone') {
    const prevZone = prevSpec.zones[selection.index];
    const mapped = prevZone
      ? reversedSpec.zones.findIndex(z => z.name === prevZone.name)
      : -1;
    return mapped >= 0 ? {kind: 'zone', index: mapped} : null;
  }
  if (selection.kind === 'event') {
    const prevEv = prevSpec.events[selection.index];
    const mapped = prevEv
      ? reversedSpec.events.findIndex(
          ev => ev.name === prevEv.name && ev.action === prevEv.action,
        )
      : -1;
    return mapped >= 0 ? {kind: 'event', index: mapped} : null;
  }
  return sanitizeSelectionForSpec(selection, reversedSpec);
}

function replaceEntryWithStacks(
  state: PathHistoryState,
  activePathIndex: number,
  entry: ProjectPathEntry,
  nextSpec: SpatialPathSpec,
  nextStacks: PathUndoStacks,
): PathHistoryState {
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
    historyByFilePath: {
      ...(state.historyByFilePath ?? {}),
      [entry.file_path]: nextStacks,
    },
    undoStack: nextStacks.undoStack,
    redoStack: nextStacks.redoStack,
  };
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
  const curStacks = getStacksForEntry(state, entry.file_path);
  return replaceEntryWithStacks(state, activePathIndex, entry, nextSpec, {
    undoStack: recordHistory
      ? [...curStacks.undoStack.slice(-HISTORY_LIMIT + 1), entry.spec]
      : curStacks.undoStack,
    redoStack: recordHistory ? [] : curStacks.redoStack,
  });
}

export function applyPathUndo(
  state: PathHistoryState,
  activePathIndex: number,
): PathHistoryState {
  const entry = state.paths[activePathIndex];
  if (!entry) return state;
  const curStacks = getStacksForEntry(state, entry.file_path);
  if (curStacks.undoStack.length === 0) return state;
  const prevSpec = curStacks.undoStack[curStacks.undoStack.length - 1];
  return replaceEntryWithStacks(state, activePathIndex, entry, prevSpec, {
    undoStack: curStacks.undoStack.slice(0, -1),
    redoStack: [...curStacks.redoStack, entry.spec],
  });
}

export function applyPathRedo(
  state: PathHistoryState,
  activePathIndex: number,
): PathHistoryState {
  const entry = state.paths[activePathIndex];
  if (!entry) return state;
  const curStacks = getStacksForEntry(state, entry.file_path);
  if (curStacks.redoStack.length === 0) return state;
  const nextSpec = curStacks.redoStack[curStacks.redoStack.length - 1];
  return replaceEntryWithStacks(state, activePathIndex, entry, nextSpec, {
    undoStack: [...curStacks.undoStack, entry.spec],
    redoStack: curStacks.redoStack.slice(0, -1),
  });
}

export function applyPathDelete(
  state: PathHistoryState,
  deleteIndex: number,
): PathHistoryState {
  const target = state.paths[deleteIndex];
  if (!target) return state;
  const nextPaths = state.paths.filter((_, i) => i !== deleteIndex);
  const nextMap: Record<string, PathUndoStacks> = {
    ...(state.historyByFilePath ?? {}),
  };
  delete nextMap[target.file_path];
  const nextActiveIdx = Math.max(0, deleteIndex - 1);
  const surviving = nextPaths[nextActiveIdx];
  const survivingStacks = surviving
    ? (nextMap[surviving.file_path] ?? EMPTY_UNDO_STACKS)
    : EMPTY_UNDO_STACKS;
  return {
    paths: nextPaths,
    historyByFilePath: nextMap,
    undoStack: survivingStacks.undoStack,
    redoStack: survivingStacks.redoStack,
  };
}

export function migratePathHistoryOnRename(
  historyByFilePath: Record<string, PathUndoStacks> | undefined,
  fromFilePath: string,
  toFilePath: string,
  nextName: string,
): Record<string, PathUndoStacks> {
  const nextMap: Record<string, PathUndoStacks> = {
    ...(historyByFilePath ?? {}),
  };
  const existing = nextMap[fromFilePath];
  if (fromFilePath !== toFilePath) {
    delete nextMap[fromFilePath];
  }
  if (existing) {
    nextMap[toFilePath] = {
      undoStack: existing.undoStack.map(s => ({...s, name: nextName})),
      redoStack: existing.redoStack.map(s => ({...s, name: nextName})),
    };
  }
  return nextMap;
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
  onValidateSelection?: (spec: SpatialPathSpec | null) => void;
  onResetScrub: () => void;
  onStopPlayback?: () => void;
  onBackendError: (msg: string | null) => void;
  onConfigShaUpdate: (sha: string) => void;
  onSaveError: (msg: string | null) => void;
  onActionError?: (msg: string | null) => void;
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
    onValidateSelection,
    onResetScrub,
    onStopPlayback,
    onBackendError,
    onConfigShaUpdate,
    onSaveError,
    onActionError,
    onDiskConflict,
    onStatusMessage,
  } = params;

  const reportActionError = useCallback(
    (msg: string | null) => {
      if (onActionError) onActionError(msg);
      else onSaveError(msg);
    },
    [onActionError, onSaveError],
  );

  // Cohesive history state updated purely so React StrictMode double-renders
  // can never push or pop duplicate undo/redo entries.
  const [history, setHistory] = useState<PathHistoryState>({
    paths: [],
    historyByFilePath: {},
    undoStack: [],
    redoStack: [],
  });
  const [savedHashes, setSavedHashes] = useState<string[]>([]);
  const [activePathIndex, setActivePathIndex] = useState(0);
  const [isSaving, setIsSaving] = useState(false);
  const [importError, setImportError] = useState<string | null>(null);

  const {paths} = history;
  const historyRef = useRef(history);
  historyRef.current = history;
  const pathsRef = useRef(paths);
  pathsRef.current = paths;
  const savedHashesRef = useRef(savedHashes);
  savedHashesRef.current = savedHashes;
  const isSavingRef = useRef(false);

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
      setHistory({
        paths: loaded.paths,
        historyByFilePath: {},
        undoStack: [],
        redoStack: [],
      });
      setSavedHashes(loaded.paths.map(p => pathSpecHash(p.spec)));
      const preservedIdx = preserveFilePath
        ? loaded.paths.findIndex(p => p.file_path === preserveFilePath)
        : -1;
      const starting = loaded.routines.find(
        r => r.name === loaded.default_routine,
      );
      setActivePathIndex(
        preservedIdx >= 0
          ? preservedIdx
          : Math.max(0, firstPathIndexOf(starting?.steps ?? [], loaded.paths)),
      );
      setImportError(null);
    },
    [],
  );

  const activeEntry = paths[activePathIndex] ?? null;
  const activeSpec = activeEntry?.spec ?? null;
  const activeStacks = activeEntry
    ? getStacksForEntry(history, activeEntry.file_path)
    : EMPTY_UNDO_STACKS;
  const isActivePathUnsaved = savedHashes[activePathIndex] === '';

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
      onStopPlayback?.();
      onResetScrub();
      onSaveError(null);
      onActionError?.(null);
    },
    [onActionError, onResetScrub, onSaveError, onSelect, onStopPlayback],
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
      onActionError?.(null);
    },
    [activePathIndex, onActionError, onSaveError],
  );

  const handleUndo = useCallback(() => {
    const nextState = applyPathUndo(historyRef.current, activePathIndex);
    setHistory(prev => applyPathUndo(prev, activePathIndex));
    if (nextState !== historyRef.current) {
      onValidateSelection?.(nextState.paths[activePathIndex]?.spec ?? null);
    }
  }, [activePathIndex, onValidateSelection]);

  const handleRedo = useCallback(() => {
    const nextState = applyPathRedo(historyRef.current, activePathIndex);
    setHistory(prev => applyPathRedo(prev, activePathIndex));
    if (nextState !== historyRef.current) {
      onValidateSelection?.(nextState.paths[activePathIndex]?.spec ?? null);
    }
  }, [activePathIndex, onValidateSelection]);

  const handleSavePath = useCallback(
    async (
      force = false,
      targetOverride?: {filePath: string; spec: SpatialPathSpec; pathIndex: number},
    ) => {
      if (isDemo || isSavingRef.current) return;
      const target =
        targetOverride ??
        (activeEntry
          ? {filePath: activeEntry.file_path, spec: activeEntry.spec, pathIndex: activePathIndex}
          : null);
      if (!target) return;
      const {filePath: savedFilePath, spec: savedSpec} = target;
      const savedSpecHash = pathSpecHash(savedSpec);
      isSavingRef.current = true;
      setIsSaving(true);
      onSaveError(null);
      try {
        const res = await activeClient.savePath({
          file_path: savedFilePath,
          spec: savedSpec,
          ...(force ? {force: true} : {}),
        });
        if (!mountedRef.current) return;
        if (res.ok) {
          onDiskConflict?.(null);
          setSavedHashes(prev => {
            const liveIdx = pathsRef.current.findIndex(p => p.file_path === savedFilePath);
            if (liveIdx < 0 || liveIdx >= prev.length) return prev;
            const next = prev.slice();
            next[liveIdx] = savedSpecHash;
            return next;
          });
          setPaths(prev => {
            const liveIdx = prev.findIndex(p => p.file_path === savedFilePath);
            // Do not overwrite canonical_json/sha256 if spec mutated mid-flight.
            if (liveIdx < 0 || pathSpecHash(prev[liveIdx].spec) !== savedSpecHash) {
              return prev;
            }
            const next = prev.slice();
            next[liveIdx] = {
              ...next[liveIdx],
              sha256: res.sha256,
              canonical_json: res.canonical_json,
            };
            return next;
          });
          if (typeof res.config_sha256 === 'string') onConfigShaUpdate(res.config_sha256);
          onBackendError(null);
          onStatusMessage?.(`Saved path "${savedSpec.name}"`);
        } else if (res.code === 'disk_conflict' && onDiskConflict) {
          const liveIdx = pathsRef.current.findIndex(p => p.file_path === savedFilePath);
          onDiskConflict({
            kind: 'path',
            path: res.path ?? savedFilePath,
            error: res.error,
            expected_sha256: res.expected_sha256 ?? '',
            actual_sha256: res.actual_sha256 ?? '',
            filePath: savedFilePath,
            spec: savedSpec,
            pathIndex: liveIdx >= 0 ? liveIdx : target.pathIndex,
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
        isSavingRef.current = false;
        if (mountedRef.current) setIsSaving(false);
      }
    },
    [
      activeClient, activeEntry, activePathIndex, isDemo, mountedRef,
      onBackendError, onConfigShaUpdate, onDiskConflict, onSaveError,
      onStatusMessage, setPaths,
    ],
  );

  const appendUnsavedEntry = (entry: ProjectPathEntry, nextIdx: number) => {
    setPaths(prev => [...prev, entry]);
    setSavedHashes(prev => [...prev, '']);
    selectPath(nextIdx);
  };

  const handleCreatePath = () => {
    const livePaths = pathsRef.current;
    const {name, filePath} = uniqueTrajectoryFilePath(
      `custom_path_${livePaths.length + 1}`,
      livePaths,
    );
    const newSpec = createStarterPathSpec(name);
    appendUnsavedEntry(
      {name, file_path: filePath, sha256: pathSpecHash(newSpec), spec: newSpec},
      livePaths.length,
    );
  };

  const handleDuplicatePath = () => {
    if (!activeSpec) return;
    const livePaths = pathsRef.current;
    const {name, filePath} = uniqueTrajectoryFilePath(
      `${activeSpec.name}_copy`,
      livePaths,
    );
    const dupSpec: SpatialPathSpec = {...structuredClone(activeSpec), name};
    appendUnsavedEntry(
      {name, file_path: filePath, sha256: pathSpecHash(dupSpec), spec: dupSpec},
      livePaths.length,
    );
  };

  const handleRenamePath = () => {
    if (!activeEntry) return;
    const fromEntry = activeEntry;
    const targetIdx = activePathIndex;
    const isUnsavedNew = savedHashesRef.current[targetIdx] === '';
    if (isDemo && !isUnsavedNew) return;
    dialogs.openPrompt({
      title: 'Rename path file',
      label: 'New path name',
      initialValue: fromEntry.spec.name,
      confirmLabel: 'Rename path',
      hint: isUnsavedNew
        ? 'Lowercase [a-z][a-z0-9_]* — renames this unsaved path in memory before saving.'
        : `Lowercase [a-z][a-z0-9_]* — renames ${fromEntry.file_path} inside trajectories/ on disk.`,
      onSubmit: async raw => {
        const liveIdx = pathsRef.current.findIndex(p => p.file_path === fromEntry.file_path);
        const idx = liveIdx >= 0 ? liveIdx : targetIdx;
        if (savedHashesRef.current[idx] === '') {
          const renamed = renameUnsavedPathEntry(pathsRef.current, idx, raw);
          if (!renamed.ok) {
            reportActionError(renamed.error);
            return;
          }
          const renamedEntry = renamed.paths[idx];
          setHistory(prev => {
            const migrated = migratePathHistoryOnRename(
              prev.historyByFilePath,
              fromEntry.file_path,
              renamedEntry.file_path,
              renamedEntry.name,
            );
            const stacks = migrated[renamedEntry.file_path] ?? EMPTY_UNDO_STACKS;
            return {paths: renamed.paths, historyByFilePath: migrated, ...stacks};
          });
          reportActionError(null);
          return;
        }
        if (isDemo) return;
        const fallback = sanitizePathStem(fromEntry.spec.name, 'custom_path');
        const nextName = sanitizePathStem(raw, fallback);
        const toFilePath = `trajectories/${nextName}.path.json`;
        if (toFilePath === fromEntry.file_path && nextName === fromEntry.spec.name) return;
        const curBefore = pathsRef.current[idx];
        const wasDirty = curBefore
          ? pathSpecHash(curBefore.spec) !== savedHashesRef.current[idx]
          : false;
        try {
          const res = await activeClient.renamePath({
            from_file_path: fromEntry.file_path,
            to_file_path: toFilePath,
            name: nextName,
          });
          if (!mountedRef.current) return;
          if (!res.ok) {
            reportActionError(`Rename failed: ${res.error}`);
            return;
          }
          const resolvedIdx = pathsRef.current.findIndex(p => p.file_path === fromEntry.file_path);
          if (resolvedIdx < 0) return;
          const updatedSpec: SpatialPathSpec = {
            ...pathsRef.current[resolvedIdx].spec,
            name: res.name,
          };
          const nextSavedHash = computeRenamedSavedHash(wasDirty, updatedSpec, res);
          setHistory(prev => {
            const curIdx = prev.paths.findIndex(p => p.file_path === fromEntry.file_path);
            if (curIdx < 0) return prev;
            const nextPaths = prev.paths.slice();
            const nextSpec = {...nextPaths[curIdx].spec, name: res.name};
            nextPaths[curIdx] = {
              name: res.name,
              file_path: res.to_file_path,
              sha256: wasDirty ? pathSpecHash(nextSpec) : res.sha256,
              canonical_json: wasDirty ? undefined : res.canonical_json,
              spec: nextSpec,
            };
            const migrated = migratePathHistoryOnRename(
              prev.historyByFilePath,
              fromEntry.file_path,
              res.to_file_path,
              res.name,
            );
            const stacks = migrated[res.to_file_path] ?? EMPTY_UNDO_STACKS;
            return {paths: nextPaths, historyByFilePath: migrated, ...stacks};
          });
          setSavedHashes(prev => {
            const curIdx = pathsRef.current.findIndex(p => p.file_path === fromEntry.file_path);
            const slot = curIdx >= 0 ? curIdx : resolvedIdx;
            if (slot < 0 || slot >= prev.length) return prev;
            const next = prev.slice();
            next[slot] = nextSavedHash;
            return next;
          });
          if (typeof res.config_sha256 === 'string') onConfigShaUpdate(res.config_sha256);
          reportActionError(null);
        } catch (err) {
          if (!mountedRef.current) return;
          reportActionError(
            `Rename failed: ${err instanceof Error ? err.message : 'Rename failed'}`,
          );
        }
      },
    });
  };

  const handleDeletePath = () => {
    if (!activeEntry || paths.length <= 1) return;
    const targetEntry = activeEntry;
    const delIdx = activePathIndex;
    const isUnsavedNew = savedHashesRef.current[delIdx] === '';
    if (isDemo && !isUnsavedNew) return;
    dialogs.openConfirm({
      title: `Delete path "${targetEntry.spec.name}"`,
      message: isUnsavedNew
        ? `Remove unsaved path "${targetEntry.spec.name}" from this session?`
        : `Permanently delete ${targetEntry.file_path} from disk?`,
      confirmLabel: 'Delete path',
      onConfirm: async () => {
        const finalizeDelete = (idxToRemove: number) => {
          setHistory(prev => applyPathDelete(prev, idxToRemove));
          setSavedHashes(prev => prev.filter((_, i) => i !== idxToRemove));
          setActivePathIndex(Math.max(0, idxToRemove - 1));
          onSelect(null);
          onStopPlayback?.();
          onResetScrub();
          onSaveError(null);
          onActionError?.(null);
          onDiskConflict?.(null);
        };
        const liveIdx = pathsRef.current.findIndex(p => p.file_path === targetEntry.file_path);
        const idx = liveIdx >= 0 ? liveIdx : delIdx;
        if (savedHashesRef.current[idx] === '') {
          finalizeDelete(idx);
          return;
        }
        if (isDemo) return;
        try {
          const res = await activeClient.deletePath({file_path: targetEntry.file_path});
          if (!mountedRef.current) return;
          if (!res.ok) {
            reportActionError(`Delete failed: ${res.error}`);
            return;
          }
          const resolvedIdx = pathsRef.current.findIndex(p => p.file_path === targetEntry.file_path);
          if (resolvedIdx >= 0) finalizeDelete(resolvedIdx);
          if (typeof res.config_sha256 === 'string') onConfigShaUpdate(res.config_sha256);
        } catch (err) {
          if (!mountedRef.current) return;
          reportActionError(
            `Delete failed: ${err instanceof Error ? err.message : 'Delete failed'}`,
          );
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
      const livePaths = pathsRef.current;
      const {name, filePath} = uniqueTrajectoryFilePath(rawStem, livePaths);
      const importedSpec: SpatialPathSpec = spec.name === name ? spec : {...spec, name};
      appendUnsavedEntry(
        {name, file_path: filePath, sha256: pathSpecHash(importedSpec), spec: importedSpec},
        livePaths.length,
      );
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
      const res = await activeClient.importChoreo({choreo_json: text, name: stem});
      if (!mountedRef.current) return;
      if (!res.ok) {
        setImportError(`Choreo import rejected (${fileName}): ${res.error}`);
        return;
      }
      const livePaths = pathsRef.current;
      const {name, filePath} = uniqueTrajectoryFilePath(res.spec.name, livePaths);
      const wasDisambiguated = name !== res.spec.name;
      const importedSpec: SpatialPathSpec = wasDisambiguated ? {...res.spec, name} : res.spec;
      appendUnsavedEntry(
        {
          name,
          file_path: filePath,
          sha256: wasDisambiguated ? pathSpecHash(importedSpec) : res.sha256,
          canonical_json: wasDisambiguated ? undefined : res.canonical_json,
          spec: importedSpec,
        },
        livePaths.length,
      );
    } catch (err) {
      if (!mountedRef.current) return;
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
    const total = totalLengthM > 0 ? totalLengthM : DEFAULT_ZONE_FALLBACK_LENGTH_M;
    const sStart = Number((total * DEFAULT_ZONE_START_FRACTION).toFixed(1));
    const sEnd = Number(
      Math.max(sStart + MIN_ZONE_SPAN_M, total * DEFAULT_ZONE_END_FRACTION).toFixed(1),
    );
    const nextIdx = activeSpec?.zones.length ?? 0;
    mutateActiveSpec(prev => ({
      ...prev,
      zones: [
        ...prev.zones,
        {name: `zone_${nextIdx + 1}`, s_start_m: sStart, s_end_m: sEnd, max_speed_mps: DEFAULT_ZONE_MAX_SPEED_MPS},
      ],
    }));
    onSelect({kind: 'zone', index: nextIdx});
  };

  const handleAddGate = (field: FieldDimensions) => {
    if (!activeSpec) return;
    const nextIdx = (activeSpec.gates ?? []).length;
    const wps = activeSpec.waypoints;
    const midWp =
      wps.length >= 2
        ? {x_m: 0.5 * (wps[0].x_m + wps[wps.length - 1].x_m), y_m: 0.5 * (wps[0].y_m + wps[wps.length - 1].y_m)}
        : {x_m: 0, y_m: 0};
    // Entered from the Blue side: Blue drives toward -X.
    const maxX = field.length_m / 2 - GATE_FIELD_EDGE_MARGIN_M;
    const entryX = Math.min(maxX, Math.max(-maxX + DEFAULT_GATE_HALF_SPAN_M * 2, midWp.x_m + DEFAULT_GATE_HALF_SPAN_M));
    const exitX = Math.max(-maxX, entryX - DEFAULT_GATE_HALF_SPAN_M * 2);
    const y = clampToField(midWp.y_m, field.width_m, GATE_FIELD_EDGE_MARGIN_M);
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
    mutateActiveSpec(prev => ({...prev, gates: [...(prev.gates ?? []), newGate]}));
    onSelect({kind: 'gate', index: nextIdx});
  };

  const handleAppendPoseWaypoint = (pose: NamedPose) => {
    const nextIdx = activeSpec?.waypoints.length ?? 0;
    mutateActiveSpec(prev => ({
      ...prev,
      waypoints: [...prev.waypoints, {x_m: pose.x_m, y_m: pose.y_m, heading_rad: pose.yaw_rad}],
    }));
    onSelect({kind: 'waypoint', index: nextIdx});
  };

  const handlePlaceActionOnPath = (actionName: string, scrubS: number) => {
    const existing = activeSpec?.events ?? [];
    const newEvent = {name: `${actionName}_${existing.length + 1}`, s_m: Number(scrubS.toFixed(2)), action: actionName};
    const {index: sortedIdx} = insertEventSorted(existing, newEvent);
    mutateActiveSpec(prev => ({...prev, events: insertEventSorted(prev.events, newEvent).events}));
    onSelect({kind: 'event', index: sortedIdx});
  };

  const requestDeletePathSelection = (
    sel: Exclude<Selection, null | {kind: 'step'; index: number}>,
  ) => {
    if (!activeSpec) return;
    const idx = sel.index;
    const confirmDelete = (
      title: string,
      message: string,
      confirmLabel: string,
      updater: (prev: SpatialPathSpec) => SpatialPathSpec,
    ) => {
      dialogs.openConfirm({
        title,
        message,
        confirmLabel,
        onConfirm: () => {
          mutateActiveSpec(updater);
          onSelect(null);
        },
      });
    };

    if (sel.kind === 'waypoint') {
      if (activeSpec.waypoints.length <= 2) return;
      confirmDelete(
        `Delete Waypoint W${idx + 1}`,
        `Remove Waypoint W${idx + 1} from "${activeSpec.name}"? You can undo with ${primaryModLabel()}+Z.`,
        'Delete waypoint',
        prev => ({...prev, waypoints: prev.waypoints.filter((_, i) => i !== idx)}),
      );
    } else if (sel.kind === 'zone') {
      const name = activeSpec.zones[idx]?.name ?? `zone ${idx + 1}`;
      confirmDelete(
        `Delete zone "${name}"`,
        `Remove speed/corridor zone "${name}" from "${activeSpec.name}"?`,
        'Delete zone',
        prev => ({...prev, zones: prev.zones.filter((_, i) => i !== idx)}),
      );
    } else if (sel.kind === 'gate') {
      const name = (activeSpec.gates ?? [])[idx]?.name ?? `gate ${idx + 1}`;
      confirmDelete(
        `Delete gate "${name}"`,
        `Remove spatial gate "${name}" from "${activeSpec.name}"?`,
        'Delete gate',
        prev => {
          const nextGates = (prev.gates ?? []).filter((_, i) => i !== idx);
          if (nextGates.length === 0) {
            const {gates: _omitted, ...rest} = prev;
            return rest;
          }
          return {...prev, gates: nextGates};
        },
      );
    } else if (sel.kind === 'obstacle') {
      const name = activeSpec.obstacles[idx]?.name ?? `obstacle ${idx + 1}`;
      confirmDelete(
        `Delete obstacle "${name}"`,
        `Remove obstacle "${name}" from "${activeSpec.name}"?`,
        'Delete obstacle',
        prev => ({...prev, obstacles: prev.obstacles.filter((_, i) => i !== idx)}),
      );
    } else if (sel.kind === 'event') {
      const name = activeSpec.events[idx]?.name ?? `event ${idx + 1}`;
      confirmDelete(
        `Delete event "${name}"`,
        `Remove spatial event trigger "${name}" from "${activeSpec.name}"?`,
        'Delete event',
        prev => ({...prev, events: prev.events.filter((_, i) => i !== idx)}),
      );
    }
  };

  return {
    paths,
    activePathIndex,
    activeEntry,
    activeSpec,
    dirtyPathIndices,
    isActiveDirty,
    isActivePathUnsaved,
    canUndo: activeStacks.undoStack.length > 0,
    canRedo: activeStacks.redoStack.length > 0,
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
