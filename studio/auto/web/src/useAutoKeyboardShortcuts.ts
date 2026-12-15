// Global keyboard shortcuts for the Autonomous & Spatial Path Builder:
//   - Cmd/Ctrl+S: save active spatial path (works even while editing an input)
//   - Cmd/Ctrl+Z / Cmd/Ctrl+Shift+Z: undo / redo (outside text inputs)
//   - Escape: clear selection and return to select tool (outside text inputs)
//   - Space: toggle playback (outside text inputs)

import {useEffect} from 'react';

export interface UseAutoKeyboardShortcutsParams {
  onSavePath: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onEscape: () => void;
  onTogglePlay: () => void;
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
      const tag = (e.target as HTMLElement | null)?.tagName;
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';
      if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 's') {
        e.preventDefault();
        onSavePath();
        return;
      }
      if (!inInput && (e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'z') {
        e.preventDefault();
        if (e.shiftKey) onRedo();
        else onUndo();
        return;
      }
      if (!inInput && e.key === 'Escape') {
        onEscape();
      } else if (!inInput && e.key === ' ') {
        e.preventDefault();
        onTogglePlay();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [onEscape, onRedo, onSavePath, onTogglePlay, onUndo]);
}
