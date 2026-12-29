// Cohesive controller hook for autonomous routines (`autonomous.toml`):
// CRUD (create, duplicate, rename, delete, atomic save with diff preview),
// `start_pose` editing, step ordering/editing, and Saved vs. Unsaved tracking.

import {useCallback, useMemo, useRef, useState} from 'react';
import type {AutoApiClient} from './api_client';
import {
  computeRoutineHash,
  sanitizeIdentifier,
  uniqueRoutineName,
} from './path_helpers';
import {parseRoutineStep} from './routine_grammar';
import type {
  DiskConflictDetail,
  Pose2D,
  ProjectPathEntry,
  ProjectResponse,
  RoutineSaveRequest,
  RoutineSaveSuccessResponse,
  RoutineSpec,
  Selection,
  SpatialPathSpec,
} from './types';
import type {DialogCallbacks} from './usePathController';

export interface RoutineDiskConflict extends DiskConflictDetail {
  kind: 'routine';
  request: RoutineSaveRequest;
  mergeOp: RoutineSaveMergeOp;
  preferredName?: string;
  fallbackIdx: number;
}

export interface UseRoutineControllerParams {
  activeClient: AutoApiClient;
  isDemo: boolean;
  mountedRef: React.RefObject<boolean>;
  dialogs: DialogCallbacks;
  selection: Selection;
  paths: readonly ProjectPathEntry[];
  activeSpec: SpatialPathSpec | null;
  onSelect: (sel: Selection) => void;
  onSaveError: (msg: string | null) => void;
  onActionError?: (msg: string | null) => void;
  onDiskConflict?: (conflict: RoutineDiskConflict | null) => void;
  onTomlSaved: (res: RoutineSaveSuccessResponse) => void;
  onStatusMessage?: (msg: string) => void;
}

export function remapSelectionIndexOnReorder(
  selectedIdx: number,
  fromIdx: number,
  toIdx: number,
): number {
  if (fromIdx === toIdx) return selectedIdx;
  if (selectedIdx === fromIdx) return toIdx;
  if (fromIdx < selectedIdx && selectedIdx <= toIdx) return selectedIdx - 1;
  if (toIdx <= selectedIdx && selectedIdx < fromIdx) return selectedIdx + 1;
  return selectedIdx;
}

function hashMapFor(list: readonly RoutineSpec[]): Record<string, string> {
  const map: Record<string, string> = {};
  for (const r of list) map[r.name] = computeRoutineHash(r);
  return map;
}

export type RoutineSaveMergeOp =
  | {kind: 'upsert'; savedName: string; renameFrom?: string}
  | {kind: 'delete'; deletedName: string};

// Merges a routine save/rename/delete response from disk back into the live
// session list while preserving unsaved edits and newly created unsaved
// routines in all OTHER routines.
export function mergeSavedRoutines(
  prevRoutines: readonly RoutineSpec[],
  prevSavedHashes: Readonly<Record<string, string>>,
  diskRoutines: readonly RoutineSpec[],
  op: RoutineSaveMergeOp,
): {routines: RoutineSpec[]; savedHashes: Record<string, string>} {
  const savedHashes = hashMapFor(diskRoutines);
  const diskByName = new Map(diskRoutines.map(r => [r.name, r]));
  const placed = new Set<string>();
  const merged: RoutineSpec[] = [];

  for (const local of prevRoutines) {
    if (op.kind === 'delete' && local.name === op.deletedName) {
      continue;
    }
    if (
      op.kind === 'upsert' &&
      (local.name === op.savedName ||
        (op.renameFrom !== undefined && local.name === op.renameFrom))
    ) {
      if (!placed.has(op.savedName)) {
        merged.push(diskByName.get(op.savedName) ?? local);
        placed.add(op.savedName);
      }
      continue;
    }
    const prevHash = prevSavedHashes[local.name];
    const isUnsavedOrDirty =
      prevHash === undefined || computeRoutineHash(local) !== prevHash;
    if (isUnsavedOrDirty) {
      merged.push(local);
      placed.add(local.name);
    } else {
      const diskCopy = diskByName.get(local.name);
      if (diskCopy) {
        merged.push(diskCopy);
        placed.add(local.name);
      }
    }
  }

  for (const diskR of diskRoutines) {
    if (op.kind === 'delete' && diskR.name === op.deletedName) continue;
    if (!placed.has(diskR.name)) {
      merged.push(diskR);
      placed.add(diskR.name);
    }
  }

  return {routines: merged, savedHashes};
}

export function useRoutineController(params: UseRoutineControllerParams) {
  const {
    activeClient,
    isDemo,
    mountedRef,
    dialogs,
    selection,
    paths,
    activeSpec,
    onSelect,
    onSaveError,
    onActionError,
    onDiskConflict,
    onTomlSaved,
    onStatusMessage,
  } = params;

  const reportActionError = useCallback(
    (msg: string | null) => {
      if (onActionError) onActionError(msg);
      else onSaveError(msg);
    },
    [onActionError, onSaveError],
  );

  const [routines, setRoutines] = useState<RoutineSpec[]>([]);
  const [savedRoutineHashes, setSavedRoutineHashes] = useState<
    Record<string, string>
  >({});
  const [activeRoutineIndex, setActiveRoutineIndex] = useState(0);
  const [isSavingRoutine, setIsSavingRoutine] = useState(false);
  const [saveDialogOpen, setSaveDialogOpen] = useState(false);

  const routinesRef = useRef(routines);
  routinesRef.current = routines;
  const savedHashesRef = useRef(savedRoutineHashes);
  savedHashesRef.current = savedRoutineHashes;

  const initFromProject = useCallback(
    (loaded: ProjectResponse, preserveRoutineName?: string) => {
      setRoutines(loaded.routines);
      setSavedRoutineHashes(hashMapFor(loaded.routines));
      const indexOf = (name?: string) =>
        name ? loaded.routines.findIndex(r => r.name === name) : -1;
      const preservedIdx = indexOf(preserveRoutineName);
      setActiveRoutineIndex(
        preservedIdx >= 0
          ? preservedIdx
          : Math.max(0, indexOf(loaded.default_routine)),
      );
    },
    [],
  );

  const activeRoutine = routines[activeRoutineIndex] ?? null;
  const dirtyRoutineNames = useMemo(() => {
    const dirty = new Set<string>();
    for (const r of routines) {
      const savedHash = savedRoutineHashes[r.name];
      if (savedHash === undefined || computeRoutineHash(r) !== savedHash) {
        dirty.add(r.name);
      }
    }
    return dirty;
  }, [routines, savedRoutineHashes]);
  const isRoutineDirty = activeRoutine
    ? dirtyRoutineNames.has(activeRoutine.name)
    : false;

  const applySavedResponse = (
    res: RoutineSaveSuccessResponse,
    op: RoutineSaveMergeOp,
    preferredName?: string,
    fallbackIdx = 0,
  ) => {
    const merged = mergeSavedRoutines(
      routinesRef.current,
      savedHashesRef.current,
      res.routines,
      op,
    );
    setRoutines(merged.routines);
    setSavedRoutineHashes(merged.savedHashes);
    if (preferredName) {
      const idx = merged.routines.findIndex(r => r.name === preferredName);
      setActiveRoutineIndex(idx >= 0 ? idx : fallbackIdx);
    } else {
      setActiveRoutineIndex(
        Math.max(0, Math.min(fallbackIdx, merged.routines.length - 1)),
      );
    }
    onTomlSaved(res);
  };

  const executeRoutineSave = async (
    request: RoutineSaveRequest,
    mergeOp: RoutineSaveMergeOp,
    preferredName: string | undefined,
    fallbackIdx: number,
    fallbackError: string,
    isActionError = false,
  ): Promise<boolean> => {
    const reportErr = isActionError ? reportActionError : onSaveError;
    setIsSavingRoutine(true);
    onSaveError(null);
    onActionError?.(null);
    try {
      const res = await activeClient.saveRoutine(request);
      if (!mountedRef.current) return false;
      if (!res.ok) {
        if (res.code === 'disk_conflict' && onDiskConflict) {
          onDiskConflict({
            kind: 'routine',
            path: res.path ?? 'subsystems/autonomous.toml',
            error: res.error,
            expected_sha256: res.expected_sha256 ?? '',
            actual_sha256: res.actual_sha256 ?? '',
            request,
            mergeOp,
            preferredName,
            fallbackIdx,
          });
        } else {
          reportErr(
            isActionError ? `${fallbackError}: ${res.error}` : res.error,
          );
        }
        return false;
      }
      onDiskConflict?.(null);
      applySavedResponse(res, mergeOp, preferredName, fallbackIdx);
      onStatusMessage?.(
        mergeOp.kind === 'delete'
          ? `Deleted routine "${mergeOp.deletedName}" from autonomous.toml`
          : `Saved routine "${mergeOp.savedName}" to autonomous.toml`,
      );
      return true;
    } catch (err) {
      if (mountedRef.current) {
        const msg = err instanceof Error ? err.message : fallbackError;
        reportErr(isActionError ? `${fallbackError}: ${msg}` : msg);
      }
      return false;
    } finally {
      if (mountedRef.current) setIsSavingRoutine(false);
    }
  };

  const handleCreateRoutine = () => {
    const suggested = uniqueRoutineName(
      `routine_${routinesRef.current.length + 1}`,
      routinesRef.current,
    );
    dialogs.openPrompt({
      title: 'New autonomous routine',
      label: 'Routine name',
      initialValue: suggested,
      confirmLabel: 'Create routine',
      hint: 'Bare TOML key: letters, digits, underscores, or hyphens (no dots).',
      onSubmit: raw => {
        const liveRoutines = routinesRef.current;
        const name = uniqueRoutineName(raw, liveRoutines);
        const defaultStep = activeSpec ? `mpcc ${activeSpec.name}` : 'wait 0.5';
        const firstWp = activeSpec?.waypoints[0];
        const nextRoutine: RoutineSpec = {
          name,
          steps: [defaultStep],
          ...(firstWp
            ? {
                start_pose: {
                  x_m: firstWp.x_m,
                  y_m: firstWp.y_m,
                  yaw_rad: firstWp.heading_rad,
                },
              }
            : {}),
        };
        const nextIdx = liveRoutines.length;
        setRoutines(prev => [...prev, nextRoutine]);
        setActiveRoutineIndex(nextIdx);
        onSelect(null);
      },
    });
  };

  const handleDuplicateRoutine = () => {
    if (!activeRoutine) return;
    const liveRoutines = routinesRef.current;
    const name = uniqueRoutineName(`${activeRoutine.name}_copy`, liveRoutines);
    const nextIdx = liveRoutines.length;
    setRoutines(prev => [...prev, {...structuredClone(activeRoutine), name}]);
    setActiveRoutineIndex(nextIdx);
    onSelect(null);
  };

  const handleRenameRoutine = () => {
    if (!activeRoutine) return;
    const oldName = activeRoutine.name;
    const targetIdx = activeRoutineIndex;
    dialogs.openPrompt({
      title: 'Rename routine',
      label: 'New routine name',
      initialValue: oldName,
      confirmLabel: 'Rename',
      hint: 'Bare TOML key: letters, digits, underscores, or hyphens (no dots).',
      onSubmit: async raw => {
        const liveRoutines = routinesRef.current;
        const resolvedIdx = liveRoutines.findIndex(r => r.name === oldName);
        const idx = resolvedIdx >= 0 ? resolvedIdx : targetIdx;
        const liveRoutine = liveRoutines[idx];
        if (!liveRoutine) return;

        const nextName = sanitizeIdentifier(raw, oldName);
        if (nextName === oldName) return;
        if (liveRoutines.some((r, i) => i !== idx && r.name === nextName)) {
          reportActionError(`A routine named "${nextName}" already exists.`);
          return;
        }
        if (!isDemo && savedHashesRef.current[oldName]) {
          // Validate before writing so rename never persists invalid steps to disk.
          try {
            const val = await activeClient.validateRoutine({
              name: nextName,
              steps: liveRoutine.steps,
              start_pose: liveRoutine.start_pose,
              allow_unregistered_actions: true,
            });
            if (!mountedRef.current) return;
            if (!val.ok) {
              const detail =
                val.errors.map(e => e.message).join('; ') ||
                val.error ||
                'invalid routine';
              reportActionError(
                `Cannot rename routine "${oldName}": fix validation errors first (${detail})`,
              );
              return;
            }
          } catch (err) {
            if (!mountedRef.current) return;
            reportActionError(
              `Rename validation failed: ${err instanceof Error ? err.message : String(err)}`,
            );
            return;
          }

          const performDiskRename = () => {
            const cur =
              routinesRef.current.find(r => r.name === oldName) ?? liveRoutine;
            void executeRoutineSave(
              {
                name: nextName,
                steps: cur.steps,
                start_pose: cur.start_pose,
                op: 'upsert',
                rename_from: oldName,
              },
              {kind: 'upsert', savedName: nextName, renameFrom: oldName},
              nextName,
              idx,
              'Rename failed',
              true,
            );
          };

          const hasUnsavedEdits =
            computeRoutineHash(liveRoutine) !== savedHashesRef.current[oldName];
          if (hasUnsavedEdits) {
            dialogs.openConfirm({
              title: `Save unsaved edits and rename "${oldName}"?`,
              message: `Routine "${oldName}" has unsaved edits. Renaming on disk will write those edits to autonomous.toml under "${nextName}".`,
              confirmLabel: 'Save & rename',
              onConfirm: performDiskRename,
            });
            return;
          }
          performDiskRename();
          return;
        }
        setRoutines(prev => {
          const next = prev.slice();
          if (next[idx]) {
            next[idx] = {
              ...next[idx],
              name: nextName,
            };
          }
          return next;
        });
      },
    });
  };

  const handleDeleteRoutine = () => {
    if (!activeRoutine || routines.length <= 1) return;
    const targetName = activeRoutine.name;
    const delIdx = activeRoutineIndex;
    dialogs.openConfirm({
      title: `Delete routine "${targetName}"`,
      message: isDemo
        ? `Remove routine "${targetName}" from this demo session?`
        : `Remove routine "${targetName}" from autonomous.toml?`,
      confirmLabel: 'Delete routine',
      onConfirm: async () => {
        if (!isDemo && savedHashesRef.current[targetName]) {
          const ok = await executeRoutineSave(
            {name: targetName, op: 'delete'},
            {kind: 'delete', deletedName: targetName},
            undefined,
            delIdx,
            'Delete failed',
            true,
          );
          if (ok) onSelect(null);
          return;
        }
        const liveIdx = routinesRef.current.findIndex(
          r => r.name === targetName,
        );
        const idx = liveIdx >= 0 ? liveIdx : delIdx;
        setRoutines(prev => prev.filter((_, i) => i !== idx));
        setActiveRoutineIndex(Math.max(0, idx - 1));
        onSelect(null);
      },
    });
  };

  const handleConfirmSaveRoutine = async () => {
    if (!activeRoutine || isDemo) return;
    const targetName = activeRoutine.name;
    await executeRoutineSave(
      {
        name: targetName,
        steps: activeRoutine.steps,
        start_pose: activeRoutine.start_pose,
        op: 'upsert',
      },
      {kind: 'upsert', savedName: targetName},
      targetName,
      activeRoutineIndex,
      'Save routine failed',
    );
    if (mountedRef.current) setSaveDialogOpen(false);
  };

  const retryRoutineSaveWithForce = async (conflict: RoutineDiskConflict) => {
    // Re-read live routine state instead of replaying the stale conflict snapshot.
    const liveRoutine =
      conflict.request.op === 'upsert'
        ? routinesRef.current.find(
            r =>
              r.name === conflict.request.name ||
              (conflict.request.rename_from !== undefined &&
                r.name === conflict.request.rename_from),
          )
        : undefined;
    const freshRequest: RoutineSaveRequest = liveRoutine
      ? {
          ...conflict.request,
          steps: liveRoutine.steps,
          start_pose: liveRoutine.start_pose,
          force: true,
        }
      : {...conflict.request, force: true};
    const ok = await executeRoutineSave(
      freshRequest,
      conflict.mergeOp,
      conflict.preferredName,
      conflict.fallbackIdx,
      'Save routine failed',
    );
    if (ok && conflict.mergeOp.kind === 'delete') onSelect(null);
  };

  const handleUpdateStartPose = (pose: Pose2D | undefined) => {
    setRoutines(prev => {
      const next = prev.slice();
      const r = next[activeRoutineIndex];
      if (!r) return prev;
      next[activeRoutineIndex] = {...r, start_pose: pose};
      return next;
    });
  };

  const handleMatchFirstPathStart = () => {
    if (!activeRoutine) return;
    let firstPathName: string | null = null;
    for (const s of activeRoutine.steps) {
      const parsed = parseRoutineStep(s);
      if (parsed?.verb === 'mpcc' || parsed?.verb === 'follow') {
        firstPathName = parsed.target;
        break;
      }
      if (parsed?.branches) {
        const mb = parsed.branches.find(
          b => b.verb === 'mpcc' || b.verb === 'follow',
        );
        if (mb) {
          firstPathName = mb.target;
          break;
        }
      }
    }
    const targetSpec =
      (firstPathName
        ? paths.find(p => p.spec.name === firstPathName)?.spec
        : activeSpec) ?? activeSpec;
    const firstWp = targetSpec?.waypoints[0];
    if (!firstWp) return;
    handleUpdateStartPose({
      x_m: firstWp.x_m,
      y_m: firstWp.y_m,
      yaw_rad: firstWp.heading_rad,
    });
  };

  const handleReorderStep = (fromIdx: number, toIdx: number) => {
    if (fromIdx === toIdx) return;
    const current = routinesRef.current[activeRoutineIndex];
    if (
      !current ||
      fromIdx < 0 ||
      fromIdx >= current.steps.length ||
      toIdx < 0 ||
      toIdx >= current.steps.length
    ) {
      return;
    }
    setRoutines(prev => {
      const next = prev.slice();
      const r = next[activeRoutineIndex];
      if (!r || fromIdx < 0 || fromIdx >= r.steps.length || toIdx < 0 || toIdx >= r.steps.length) {
        return prev;
      }
      const steps = r.steps.slice();
      const [moved] = steps.splice(fromIdx, 1);
      steps.splice(toIdx, 0, moved);
      next[activeRoutineIndex] = {...r, steps};
      return next;
    });
    if (selection?.kind === 'step') {
      const nextSelIdx = remapSelectionIndexOnReorder(
        selection.index,
        fromIdx,
        toIdx,
      );
      if (nextSelIdx !== selection.index) {
        onSelect({kind: 'step', index: nextSelIdx});
      }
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
    dialogs.openConfirm({
      title: 'Delete routine step',
      message: `Remove step #${index + 1} ("${stepText}") from routine "${activeRoutine?.name ?? ''}"?`,
      confirmLabel: 'Delete step',
      onConfirm: () => {
        setRoutines(prev => {
          const next = prev.slice();
          const r = next[activeRoutineIndex];
          if (!r) return prev;
          next[activeRoutineIndex] = {
            ...r,
            steps: r.steps.filter((_, i) => i !== index),
          };
          return next;
        });
        if (selection?.kind === 'step') onSelect(null);
      },
    });
  };

  return {
    routines,
    activeRoutineIndex,
    activeRoutine,
    dirtyRoutineNames,
    isRoutineDirty,
    isSavingRoutine,
    saveDialogOpen,
    setSaveDialogOpen,
    setActiveRoutineIndex,
    initFromProject,
    handleCreateRoutine,
    handleDuplicateRoutine,
    handleRenameRoutine,
    handleDeleteRoutine,
    handleConfirmSaveRoutine,
    retryRoutineSaveWithForce,
    handleUpdateStartPose,
    handleMatchFirstPathStart,
    handleReorderStep,
    handleAddStep,
    handleUpdateStep,
    requestDeleteStep,
  };
}
