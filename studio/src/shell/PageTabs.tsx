// The page tabs: one per workspace page, with single-row navigation, add,
// inline rename, and an active-page actions menu separating preset resets and
// destructive page closure from tab navigation (Ticket #3, #5, #10).

import {useEffect, useRef, useState} from 'react';

import {PRESETS} from '../layout/presets';
import type {Page} from '../layout/types';

function RenameInput({initialTitle, onCommit, onCancel}: {
  initialTitle: string;
  onCommit: (title: string) => void;
  onCancel: () => void;
}) {
  const doneRef = useRef(false);
  const finish = (commit: boolean, value: string) => {
    if (doneRef.current) return;
    doneRef.current = true;
    if (commit) onCommit(value);
    else onCancel();
  };
  return <input className="tab-rename" autoFocus defaultValue={initialTitle}
                aria-label="Rename page"
                onClick={e => e.stopPropagation()}
                onBlur={e => finish(true, e.target.value)}
                onKeyDown={e => {
                  if (e.key === 'Enter') {
                    e.preventDefault();
                    e.stopPropagation();
                    finish(true, e.currentTarget.value);
                  } else if (e.key === 'Escape') {
                    e.preventDefault();
                    e.stopPropagation();
                    finish(false, initialTitle);
                  }
                }}/>;
}

export function PageTabs({pages, activePageId, renamingId, narrow = false, onSelect, onStartRename, onRename, onClose, onAdd, onReset, onAddPreset, onDuplicate, onMove}: {
  pages: Page[];
  activePageId: string;
  renamingId: string|null;
  narrow?: boolean;
  onSelect: (id: string) => void;
  onStartRename: (id: string) => void;
  onRename: (id: string, title: string) => void;
  onClose: (id: string) => void;
  onAdd: () => void;
  onReset: (id: string, presetName: string) => void;
  onAddPreset?: (presetName: string) => void;
  onDuplicate?: (id: string) => void;
  onMove?: (id: string, delta: -1|1) => void;
}) {
  const [menuPageId, setMenuPageId] = useState<string|null>(null);
  const openMenu = menuPageId === activePageId ? menuPageId : null;
  const [addOpen, setAddOpen] = useState(false);
  const addRef = useRef<HTMLButtonElement>(null);
  const triggerRef = useRef<HTMLButtonElement>(null);
  const menuRef = useRef<HTMLDivElement>(null);
  const tabRefs = useRef<Map<string, HTMLButtonElement>>(new Map());

  useEffect(() => {
    setMenuPageId(null);
  }, [activePageId]);

  const closeMenu = (restoreFocus: boolean) => {
    const trigger = addOpen ? addRef : triggerRef;
    setMenuPageId(null);
    setAddOpen(false);
    if (restoreFocus) {
      queueMicrotask(() => trigger.current?.focus());
    }
  };

  useEffect(() => {
    if (openMenu === null && !addOpen) return;
    const first = menuRef.current?.querySelector<HTMLButtonElement>(
        'button[role="menuitem"]:not(:disabled)');
    first?.focus();
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        e.stopPropagation();
        closeMenu(true);
      }
    };
    document.addEventListener('keydown', onKey);
    return () => document.removeEventListener('keydown', onKey);
  }, [openMenu, addOpen]);

  const onMenuKeyDown = (e: React.KeyboardEvent<HTMLDivElement>) => {
    const items = menuRef.current ?
        [...menuRef.current.querySelectorAll<HTMLButtonElement>(
            'button[role="menuitem"]:not(:disabled)')] :
        [];
    if (!items.length) return;
    const idx = items.indexOf(document.activeElement as HTMLButtonElement);
    if (e.key === 'ArrowDown') {
      e.preventDefault();
      items[(idx + 1 + items.length) % items.length]?.focus();
    } else if (e.key === 'ArrowUp') {
      e.preventDefault();
      items[(idx - 1 + items.length) % items.length]?.focus();
    } else if (e.key === 'Home') {
      e.preventDefault();
      items[0]?.focus();
    } else if (e.key === 'End') {
      e.preventDefault();
      items[items.length - 1]?.focus();
    }
  };

  const activePage = pages.find(p => p.id === activePageId) ?? pages[0] ?? null;
  const canClosePage = pages.length > 1;

  const renderPageMenu = (page: Page) => <>
    <div ref={menuRef} className="menu page-reset-menu" role="menu"
         aria-label={`Actions for ${page.title}`} onKeyDown={onMenuKeyDown}>
      <button type="button" role="menuitem" onClick={() => {
        closeMenu(false);
        onStartRename(page.id);
      }}>Rename {page.title}</button>
      {onDuplicate && <button type="button" role="menuitem" onClick={() => {
        closeMenu(false);
        onDuplicate(page.id);
      }}>Duplicate page</button>}
      {onMove && <>
        <button type="button" role="menuitem" disabled={pages[0]?.id === page.id}
                onClick={() => { closeMenu(true); onMove(page.id, -1); }}>Move left</button>
        <button type="button" role="menuitem" disabled={pages.at(-1)?.id === page.id}
                onClick={() => { closeMenu(true); onMove(page.id, 1); }}>Move right</button>
      </>}
      <div className="menu-section-label">Reset page to preset</div>
      {PRESETS.map(preset => <button key={preset.name} type="button" role="menuitem"
          onClick={() => { onReset(page.id, preset.name); closeMenu(true); }}>
        <b>{preset.name}</b>
        <span>{preset.description}</span>
      </button>)}
      <hr className="menu-sep"/>
      <button type="button" role="menuitem" className="danger"
              disabled={!canClosePage}
              aria-label={`Close ${page.title}`}
              onClick={() => { closeMenu(false); onClose(page.id); }}>
        Close {page.title}
      </button>
    </div>
    <div className="menu-backdrop" onClick={() => closeMenu(true)}/>
  </>;

  // With presets to offer, "+" opens a choice; without, it adds a blank page.
  const addPageControl = <div className="page-actions-anchor">
    <button ref={addRef} type="button" className="page-add" aria-label="Add a page"
            title="Add a page"
            aria-haspopup={onAddPreset ? 'menu' : undefined}
            aria-expanded={onAddPreset ? addOpen : undefined}
            onClick={() => onAddPreset ? setAddOpen(open => !open) : onAdd()}>+</button>
    {addOpen && onAddPreset && <>
      <div ref={menuRef} className="menu page-add-menu" role="menu"
           aria-label="Add a page" onKeyDown={onMenuKeyDown}>
        <button type="button" role="menuitem" onClick={() => {
          closeMenu(false);
          onAdd();
        }}>Blank page</button>
        <div className="menu-section-label">From a preset</div>
        {PRESETS.map(preset => <button key={preset.name} type="button" role="menuitem"
            onClick={() => { closeMenu(false); onAddPreset(preset.name); }}>
          <b>{preset.name}</b>
          <span>{preset.description}</span>
        </button>)}
      </div>
      <div className="menu-backdrop" onClick={() => closeMenu(true)}/>
    </>}
  </div>;

  if (narrow) {
    return <nav className="page-tabs page-tabs-narrow" aria-label="Workspace pages">
      {activePage && renamingId === activePage.id ?
          <RenameInput key={activePage.id} initialTitle={activePage.title}
                       onCommit={title => onRename(activePage.id, title)}
                       onCancel={() => onRename(activePage.id, activePage.title)}/> :
          <select className="page-select" aria-label="Select workspace page"
                  value={activePage?.id ?? ''}
                  onChange={e => onSelect(e.target.value)}>
            {pages.map(page => <option key={page.id} value={page.id}>{page.title}</option>)}
          </select>}
      {activePage && <div className="page-actions-anchor">
        <button ref={triggerRef} type="button" className="page-reset"
                title={`Page actions for ${activePage.title}`}
                aria-label={`Page actions for ${activePage.title}`}
                aria-haspopup="menu" aria-expanded={openMenu === activePage.id}
                onClick={() => setMenuPageId(m => m === activePage.id ? null : activePage.id)}>
          ⋯
        </button>
        {openMenu === activePage.id && renderPageMenu(activePage)}
      </div>}
      {addPageControl}
    </nav>;
  }

  const selectAndFocusTab = (id: string) => {
    onSelect(id);
    queueMicrotask(() => tabRefs.current.get(id)?.focus());
  };

  const onTabKeyDown = (index: number, e: React.KeyboardEvent<HTMLButtonElement>) => {
    if (e.key === 'ArrowRight') {
      e.preventDefault();
      const next = pages[(index + 1) % pages.length];
      if (next) selectAndFocusTab(next.id);
    } else if (e.key === 'ArrowLeft') {
      e.preventDefault();
      const prev = pages[(index - 1 + pages.length) % pages.length];
      if (prev) selectAndFocusTab(prev.id);
    } else if (e.key === 'Home') {
      e.preventDefault();
      if (pages[0]) selectAndFocusTab(pages[0].id);
    } else if (e.key === 'End') {
      e.preventDefault();
      const last = pages[pages.length - 1];
      if (last) selectAndFocusTab(last.id);
    }
  };

  return <nav className="page-tabs" role="tablist" aria-label="Workspace pages">
    {pages.map((page, index) => <div key={page.id}
                            className={'page-tab' + (page.id === activePageId ? ' active' : '')}>
      {renamingId === page.id ?
           <RenameInput key={page.id} initialTitle={page.title}
                        onCommit={title => onRename(page.id, title)}
                        onCancel={() => onRename(page.id, page.title)}/> :
           <button ref={el => {
                     if (el) tabRefs.current.set(page.id, el);
                     else tabRefs.current.delete(page.id);
                   }}
                   type="button" role="tab" className="page-tab-btn"
                   aria-selected={page.id === activePageId}
                   title={page.title}
                   onClick={() => onSelect(page.id)}
                   onDoubleClick={() => onStartRename(page.id)}
                   onKeyDown={e => onTabKeyDown(index, e)}>
             <span className="page-tab-label">{page.title}</span>
           </button>}
      {page.id === activePageId && <button ref={triggerRef} type="button" className="page-reset"
              title={`Page actions for ${page.title}`}
              aria-label={`Page actions for ${page.title}`} aria-haspopup="menu"
              aria-expanded={openMenu === page.id}
              onClick={() => setMenuPageId(m => m === page.id ? null : page.id)}>
        ▾
      </button>}
      {openMenu === page.id && renderPageMenu(page)}
    </div>)}
    {addPageControl}
  </nav>;
}
