// The command palette: a keyboard-first modal over every command the shell
// knows. Typing filters with fuzzy-ish substring scoring; Up/Down move,
// Enter runs, Escape closes. It traps focus while open and restores focus to
// whatever had it when it closed.

import {useEffect, useMemo, useRef, useState} from 'react';

import {filterCommands, type Command} from './commands';

// Next highlighted row after Up/Down: clamps stale out-of-range indices
// before stepping so ArrowUp moves immediately after the list shrinks.
export function nextPaletteIndex(current: number, length: number,
                                 delta: -1|1): number {
  if (length <= 0) return 0;
  const clamped = Math.max(0, Math.min(current, length - 1));
  return Math.max(0, Math.min(clamped + delta, length - 1));
}

// Rows drawn at once. Every match still ranks; the rest are counted, not drawn.
const MAX_ROWS = 80;

export function CommandPalette({commands, onClose}: {
  commands: readonly Command[];
  onClose: () => void;
}) {
  const [query, setQuery] = useState('');
  const [active, setActive] = useState(0);
  const inputRef = useRef<HTMLInputElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);

  const matches = useMemo(() => filterCommands(commands, query), [commands, query]);
  const filtered = useMemo(() => matches.slice(0, MAX_ROWS), [matches]);
  const activeIndex = filtered.length ? Math.max(0, Math.min(active, filtered.length - 1)) : -1;

  const filteredRef = useRef(filtered);
  filteredRef.current = filtered;
  const activeRef = useRef(activeIndex);
  activeRef.current = activeIndex;
  const onCloseRef = useRef(onClose);
  onCloseRef.current = onClose;

  // Autofocus and remember where focus was so close restores it.
  useEffect(() => {
    const previous = document.activeElement as HTMLElement|null;
    inputRef.current?.focus();
    return () => {
      previous?.focus?.();
    };
  }, []);

  // Arrowing past the fold keeps the highlighted row in view.
  const activeId = activeIndex >= 0 ? filtered[activeIndex].id : undefined;
  useEffect(() => {
    if (activeId === undefined) return;
    document.getElementById(activeId)?.scrollIntoView?.({block: 'nearest'});
  }, [activeId]);

  const run = (command: Command) => {
    command.run();
    onCloseRef.current();
  };

  // One document-level listener covers navigation wherever focus is, so the
  // palette stays keyboard-first even after clicking a result.
  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      const list = filteredRef.current;
      if (event.key === 'ArrowDown') {
        event.preventDefault();
        setActive(a => nextPaletteIndex(a, list.length, 1));
      } else if (event.key === 'ArrowUp') {
        event.preventDefault();
        setActive(a => nextPaletteIndex(a, list.length, -1));
      } else if (event.key === 'Enter') {
        event.preventDefault();
        const idx = activeRef.current;
        const command = idx >= 0 ? list[idx] : undefined;
        if (command) {
          command.run();
          onCloseRef.current();
        }
      } else if (event.key === 'Escape') {
        event.preventDefault();
        onCloseRef.current();
      } else if (event.key === 'Tab') {
        const focusables = containerRef.current?.querySelectorAll<HTMLElement>(
            'input, button');
        if (!focusables || focusables.length === 0) return;
        if (focusables.length === 1) {
          event.preventDefault();
          focusables[0].focus();
          return;
        }
        const first = focusables[0], last = focusables[focusables.length - 1];
        if (!containerRef.current?.contains(document.activeElement)) {
          event.preventDefault();
          (event.shiftKey ? last : first).focus();
        } else if (event.shiftKey && document.activeElement === first) {
          event.preventDefault();
          last.focus();
        } else if (!event.shiftKey && document.activeElement === last) {
          event.preventDefault();
          first.focus();
        }
      }
    };
    document.addEventListener('keydown', onKey);
    return () => document.removeEventListener('keydown', onKey);
  }, []);

  return <div className="palette-backdrop"
              onMouseDown={e => { if (e.target === e.currentTarget) onClose(); }}>
    <div className="palette" role="dialog" aria-modal="true"
         aria-label="Command palette" ref={containerRef}>
      <input ref={inputRef} value={query} role="combobox"
             aria-label="Search commands" aria-expanded="true"
             aria-controls="palette-list"
             aria-activedescendant={activeId}
             placeholder="Search commands, panels, pages and channels…"
             onChange={e => { setQuery(e.target.value); setActive(0); }}/>
      <div className="palette-list" id="palette-list" role="listbox">
        {filtered.map((command, i) =>
          <button key={command.id} id={command.id} role="option"
                  aria-selected={i === activeIndex}
                  className={'palette-item' + (i === activeIndex ? ' active' : '')}
                  onMouseMove={() => setActive(i)} onClick={() => run(command)}>
            <span className="palette-item-title">{command.title}</span>
            {command.hint && <span className="palette-item-hint">{command.hint}</span>}
          </button>)}
        {matches.length > filtered.length && <div className="palette-empty">
          {matches.length - filtered.length} more. Keep typing to narrow them down.
        </div>}
        {!filtered.length && <div className="palette-empty">No commands match.</div>}
      </div>
    </div>
  </div>;
}
