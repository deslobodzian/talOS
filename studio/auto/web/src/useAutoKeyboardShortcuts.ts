// Global keyboard shortcuts for the Autonomous & Spatial Path Builder:
//   - Cmd/Ctrl+S: save active spatial path (blocked while IME composing or modal open)
//   - Cmd/Ctrl+Z / Cmd/Ctrl+Shift+Z: undo / redo (outside editable inputs/dialogs)
//   - Escape: clear selection and return to select tool (outside inputs/dialogs)
//   - Space: toggle playback (outside inputs, buttons, summaries, links, or dialogs)

import {useEffect} from 'react';

export interface UseAutoKeyboardShortcutsParams {
  onSavePath: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onEscape: () => void;
  onTogglePlay: () => void;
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
}: UseAutoKeyboardShortcutsParams): void {
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      // Never intercept IME composition or global shortcuts while a modal dialog is open.
      if (e.isComposing || hasOpenNativeDialog()) return;

      const target = e.target as ShortcutTargetLike | null;
      const inEditable = isEditableEventTarget(target);

      if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 's') {
        e.preventDefault();
        onSavePath();
        return;
      }
      if (!inEditable && (e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'z') {
        e.preventDefault();
        if (e.shiftKey) onRedo();
        else onUndo();
        return;
      }
      if (!inEditable && e.key === 'Escape') {
        onEscape();
      } else if (
        !inEditable &&
        !isInteractiveSpaceTarget(target) &&
        e.key === ' '
      ) {
        e.preventDefault();
        onTogglePlay();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [onEscape, onRedo, onSavePath, onTogglePlay, onUndo]);
}
