import {useCallback, useEffect, useRef, useState} from 'react';
import type {KeyboardEvent as ReactKeyboardEvent} from 'react';

// Open/close state for a button and its popover: a click outside or Escape
// closes it, and Escape returns focus to the button.
export function usePopover() {
  const [open, setOpen] = useState(false);
  const rootRef = useRef<HTMLDivElement|null>(null);
  const buttonRef = useRef<HTMLButtonElement|null>(null);
  useEffect(() => {
    if (!open) return;
    const onPointerDown = (e: PointerEvent) => {
      if (e.target instanceof Node && rootRef.current?.contains(e.target)) return;
      setOpen(false);
    };
    // Capture: OrbitControls and the Sim DS both stop events on the way up.
    window.addEventListener('pointerdown', onPointerDown, true);
    return () => window.removeEventListener('pointerdown', onPointerDown, true);
  }, [open]);
  const onKeyDown = useCallback((e: ReactKeyboardEvent) => {
    if (e.key !== 'Escape' || !open) return;
    e.stopPropagation();
    setOpen(false);
    buttonRef.current?.focus();
  }, [open]);
  const toggle = useCallback(() => setOpen(v => !v), []);
  return {open, toggle, rootRef, buttonRef, onKeyDown};
}
