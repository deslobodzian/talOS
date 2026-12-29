// Closes a `<details>` menu on a click outside it or on Escape, which the
// element does not do by itself.

import {type RefObject, useEffect} from 'react';
import {hasOpenNativeDialog} from './useAutoKeyboardShortcuts';

export function useDetailsDismiss(
  ref: RefObject<HTMLDetailsElement | null>,
): void {
  useEffect(() => {
    const closeOnOutsideClick = (e: MouseEvent) => {
      const el = ref.current;
      if (!el || !el.open) return;
      if (e.target instanceof Node && !el.contains(e.target)) {
        el.open = false;
      }
    };
    const closeOnEscape = (e: KeyboardEvent) => {
      const el = ref.current;
      if (el && el.open && e.key === 'Escape' && !hasOpenNativeDialog()) {
        e.preventDefault();
        e.stopPropagation();
        el.open = false;
        el.querySelector('summary')?.focus();
      }
    };
    document.addEventListener('pointerdown', closeOnOutsideClick);
    document.addEventListener('keydown', closeOnEscape, true);
    return () => {
      document.removeEventListener('pointerdown', closeOnOutsideClick);
      document.removeEventListener('keydown', closeOnEscape, true);
    };
  }, [ref]);
}
