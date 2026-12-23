// Which key presses belong to the shell, and where an event jump lands. Kept
// apart from Shell.tsx so the rules are testable without mounting it.

import type {RobotEvent} from '../data/types';

// A panel that drives something from the keyboard (Sim DS) sets this
// attribute to "true" while it does. The shell's single-key shortcuts stay
// quiet then: a stray digit must not switch pages and unmount the controls.
export const KEYBOARD_CAPTURE_SELECTOR = '[data-keyboard-capture="true"]';

const OWNS_ALL_KEYS =
    'textarea, select, [contenteditable="true"], [role="menu"], [role="dialog"]';
const NAVIGATION_KEYS = new Set([
  'ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Home', 'End', 'PageUp', 'PageDown'
]);
const PRESSABLE_INPUT_TYPES = new Set(['checkbox', 'radio', 'button', 'file']);

function inputType(target: Element): string {
  return (target.getAttribute('type') ?? 'text').toLowerCase();
}

// True where typing edits text, so undo belongs to the field.
export function isTextEntry(target: EventTarget|null): boolean {
  if (!(target instanceof Element)) return false;
  if (target instanceof HTMLElement && target.isContentEditable) return true;
  if (target.closest('textarea, [contenteditable="true"]')) return true;
  const input = target.closest('input');
  return input !== null && !PRESSABLE_INPUT_TYPES.has(inputType(input)) &&
      inputType(input) !== 'range';
}

// True when the focused element, not the shell, should receive this key. A
// focused button or checkbox only needs its press keys: clicking Pause must
// not turn off every shortcut until something else is clicked.
export function targetOwnsKey(target: EventTarget|null, key: string): boolean {
  if (!(target instanceof Element)) return false;
  if (isTextEntry(target) || target.closest(OWNS_ALL_KEYS)) return true;
  if (NAVIGATION_KEYS.has(key) && target.closest('[role="separator"], [role="slider"]'))
    return true;
  const input = target.closest('input');
  if (input && !PRESSABLE_INPUT_TYPES.has(inputType(input))) return true;
  if (input && inputType(input) === 'radio' && key.startsWith('Arrow')) return true;
  return (key === ' ' || key === 'Enter') &&
      target.closest('button, input, summary, a, [role="button"]') !== null;
}

// The time of the nearest event strictly before (-1) or after (1) the cursor,
// or null when there is none that way.
export function adjacentEventTime(events: readonly RobotEvent[],
                                  cursorNs: string|null,
                                  direction: -1|1): string|null {
  if (cursorNs === null) return null;
  const cursor = BigInt(cursorNs);
  let best: bigint|null = null;
  for (const event of events) {
    if (!/^-?\d+$/.test(event.t_ns)) continue;
    const t = BigInt(event.t_ns);
    if (direction < 0 ? t >= cursor : t <= cursor) continue;
    if (best === null || (direction < 0 ? t > best : t < best)) best = t;
  }
  return best === null ? null : best.toString();
}
