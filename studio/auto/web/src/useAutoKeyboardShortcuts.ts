// Global keyboard shortcuts for the Autonomous & Spatial Path Builder:
//   - Cmd/Ctrl+S: save active spatial path (blocked in Viewer mode, IME, or modal)
//   - Cmd/Ctrl+Z / Cmd/Ctrl+Shift+Z / Ctrl+Y: undo / redo (outside editable inputs,
//     dialogs, Viewer mode, and active Routine editing contexts)
//   - Delete / Backspace: request deletion of selected canvas/step item (outside
//     editable inputs, dialogs, and Viewer mode)
//   - 1–7: switch canvas drawing tool (outside editable inputs, dialogs, Viewer mode)
//   - ?: toggle keyboard shortcuts help overlay
//   - Escape: clear selection and return to select tool (outside inputs/dialogs)
//   - Space: toggle playback (outside inputs, buttons, summaries, links, or dialogs)

import {useEffect} from 'react';
import type {LeftRailTab, Selection, ToolMode} from './types';

export const TOOL_HOTKEYS: Readonly<Record<string, ToolMode>> = {
  '1': 'select',
  '2': 'add_waypoint',
  '3': 'insert_waypoint',
  '4': 'add_obstacle',
  '5': 'add_gate',
  '6': 'add_zone',
  '7': 'add_event',
};

export function isMacPlatform(): boolean {
  if (typeof navigator === 'undefined') return false;
  const platform = navigator.platform ?? navigator.userAgent ?? '';
  return /Mac|iPhone|iPad|iPod/i.test(platform);
}

export function primaryModLabel(): 'Cmd' | 'Ctrl' {
  return isMacPlatform() ? 'Cmd' : 'Ctrl';
}

export interface UseAutoKeyboardShortcutsParams {
  onSavePath: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onEscape: () => void;
  onTogglePlay: () => void;
  isViewerMode?: boolean;
  activeLeftTab?: LeftRailTab;
  selection?: Selection;
  onDeleteSelection?: () => void;
  onSelectTool?: (tool: ToolMode) => void;
  onToggleHelp?: () => void;
}

export interface ShortcutTargetLike {
  tagName?: string;
  isContentEditable?: boolean;
  getAttribute?: (name: string) => string | null;
  closest?: (selector: string) => unknown;
}

export function isEditableEventTarget(
  target: ShortcutTargetLike | null | undefined,
): boolean {
  if (!target) return false;
  const tag = (target.tagName ?? '').toUpperCase();
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return true;
  if (target.isContentEditable) return true;
  const ce = target.getAttribute?.('contenteditable');
  if (ce === '' || ce === 'true' || ce === 'plaintext-only') return true;
  if (
    typeof target.closest === 'function' &&
    target.closest('[contenteditable="true"], [contenteditable=""]')
  ) {
    return true;
  }
  return false;
}

export function isInteractiveSpaceTarget(
  target: ShortcutTargetLike | null | undefined,
): boolean {
  if (!target) return false;
  const tag = (target.tagName ?? '').toUpperCase();
  if (tag === 'BUTTON' || tag === 'SUMMARY' || tag === 'A') return true;
  if (target.getAttribute?.('role') === 'button') return true;
  return false;
}

export function hasOpenNativeDialog(): boolean {
  if (typeof document === 'undefined') return false;
  return document.querySelector('dialog[open]') !== null;
}

export function useAutoKeyboardShortcuts({
  onSavePath,
  onUndo,
  onRedo,
  onEscape,
  onTogglePlay,
  isViewerMode = false,
  activeLeftTab,
  selection = null,
  onDeleteSelection,
  onSelectTool,
  onToggleHelp,
}: UseAutoKeyboardShortcutsParams): void {
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      // Never intercept IME composition or global shortcuts while a modal dialog is open.
      if (e.isComposing || hasOpenNativeDialog()) return;

      const target = e.target as ShortcutTargetLike | null;
      const inEditable = isEditableEventTarget(target);
      const hasPrimaryMod = (e.metaKey || e.ctrlKey) && !e.altKey;
      const hasNoMods = !e.metaKey && !e.ctrlKey && !e.altKey;

      if (hasPrimaryMod && !e.shiftKey && e.key.toLowerCase() === 's') {
        e.preventDefault();
        if (!isViewerMode) onSavePath();
        return;
      }

      // Do not silently undo/redo background spatial paths while actively
      // working in the Routine tab (step selected or focus inside LeftRail).
      const inRoutineContext =
        activeLeftTab === 'routine' &&
        (selection?.kind === 'step' ||
          Boolean(
            typeof target?.closest === 'function' &&
              target.closest('.left-rail'),
          ));

      if (
        !inEditable &&
        !isViewerMode &&
        !inRoutineContext &&
        hasPrimaryMod &&
        e.key.toLowerCase() === 'z'
      ) {
        e.preventDefault();
        if (e.shiftKey) onRedo();
        else onUndo();
        return;
      }

      if (
        !inEditable &&
        !isViewerMode &&
        !inRoutineContext &&
        e.ctrlKey &&
        !e.metaKey &&
        !e.altKey &&
        !e.shiftKey &&
        e.key.toLowerCase() === 'y'
      ) {
        e.preventDefault();
        onRedo();
        return;
      }

      if (!inEditable && hasNoMods && e.key === 'Escape') {
        onEscape();
        return;
      }

      if (
        !inEditable &&
        !isInteractiveSpaceTarget(target) &&
        hasNoMods &&
        e.key === ' '
      ) {
        e.preventDefault();
        onTogglePlay();
        return;
      }

      if (
        !inEditable &&
        !isViewerMode &&
        hasNoMods &&
        (e.key === 'Delete' || e.key === 'Backspace') &&
        selection !== null &&
        onDeleteSelection
      ) {
        e.preventDefault();
        onDeleteSelection();
        return;
      }

      if (
        !inEditable &&
        !isViewerMode &&
        hasNoMods &&
        !e.shiftKey &&
        onSelectTool
      ) {
        const mappedTool = TOOL_HOTKEYS[e.key];
        if (mappedTool) {
          e.preventDefault();
          onSelectTool(mappedTool);
          return;
        }
      }

      if (!inEditable && hasNoMods && e.key === '?' && onToggleHelp) {
        e.preventDefault();
        onToggleHelp();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [
    activeLeftTab,
    isViewerMode,
    onDeleteSelection,
    onEscape,
    onRedo,
    onSavePath,
    onSelectTool,
    onToggleHelp,
    onTogglePlay,
    onUndo,
    selection,
  ]);
}
