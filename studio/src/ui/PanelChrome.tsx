// The chrome around every panel: a header with the panel title (which opens the
// panel-type switcher), recognizable split/maximize/close actions whose
// accessible names identify the affected panel, keyboard menu navigation with
// focus return to the trigger, and the panel's body.

import {useEffect, useRef, useState} from 'react';

import type {SplitDirection} from '../layout/types';
import {panelsByCategory} from '../panels/registry';
import type {PanelCategory} from '../panels/types';

function SplitRightIcon() {
  return <svg className="panel-icon" width="16" height="16" viewBox="0 0 16 16"
              fill="none" aria-hidden="true">
    <rect x="1.5" y="2.5" width="13" height="11" rx="1.5" stroke="currentColor" strokeWidth="1.4"/>
    <line x1="8" y1="2.5" x2="8" y2="13.5" stroke="currentColor" strokeWidth="1.4"/>
  </svg>;
}

function SplitDownIcon() {
  return <svg className="panel-icon" width="16" height="16" viewBox="0 0 16 16"
              fill="none" aria-hidden="true">
    <rect x="1.5" y="2.5" width="13" height="11" rx="1.5" stroke="currentColor" strokeWidth="1.4"/>
    <line x1="1.5" y1="8" x2="14.5" y2="8" stroke="currentColor" strokeWidth="1.4"/>
  </svg>;
}

function MaximizeIcon({maximized}: {maximized: boolean}) {
  return maximized ?
      <svg className="panel-icon" width="16" height="16" viewBox="0 0 16 16"
           fill="none" aria-hidden="true">
        <path d="M6 2.5V6H2.5M10 2.5V6h3.5M6 13.5V10H2.5M10 13.5V10h3.5"
              stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round"/>
      </svg> :
      <svg className="panel-icon" width="16" height="16" viewBox="0 0 16 16"
           fill="none" aria-hidden="true">
        <path d="M2.5 6V2.5H6M13.5 6V2.5H10M2.5 10v3.5H6M13.5 10v3.5H10"
              stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round"/>
      </svg>;
}

function CloseIcon() {
  return <svg className="panel-icon" width="16" height="16" viewBox="0 0 16 16"
              fill="none" aria-hidden="true">
    <path d="M4 4l8 8M12 4l-8 8" stroke="currentColor" strokeWidth="1.5" strokeLinecap="round"/>
  </svg>;
}

export function PanelChrome({panelId, title, category, subtitle, onSwitch, onSplit, onMaximize, onClose, maximized, narrow = false, onInteract, children}: {
  panelId: string;
  title: string;
  category: PanelCategory;
  subtitle?: string;
  onSwitch: (panelId: string) => void;
  onSplit: (direction: SplitDirection) => void;
  onMaximize: () => void;
  onClose: () => void;
  maximized: boolean;
  narrow?: boolean;
  onInteract?: () => void;
  children: React.ReactNode;
}) {
  const [open, setOpen] = useState(false);
  const titleBtnRef = useRef<HTMLButtonElement>(null);
  const menuListRef = useRef<HTMLDivElement>(null);

  const closeMenu = (restoreFocus: boolean) => {
    setOpen(false);
    if (restoreFocus) {
      queueMicrotask(() => titleBtnRef.current?.focus());
    }
  };

  useEffect(() => {
    if (!open) return;
    const first = menuListRef.current?.querySelector<HTMLButtonElement>(
        'button[role="menuitem"].current, button[role="menuitem"]');
    first?.focus();
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        e.stopPropagation();
        closeMenu(true);
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [open]);

  const onMenuKeyDown = (e: React.KeyboardEvent<HTMLDivElement>) => {
    const items = menuListRef.current ?
        [...menuListRef.current.querySelectorAll<HTMLButtonElement>('button[role="menuitem"]')] :
        [];
    if (!items.length) return;
    const index = items.indexOf(document.activeElement as HTMLButtonElement);
    if (e.key === 'ArrowDown') {
      e.preventDefault();
      items[(index + 1 + items.length) % items.length]?.focus();
    } else if (e.key === 'ArrowUp') {
      e.preventDefault();
      items[(index - 1 + items.length) % items.length]?.focus();
    } else if (e.key === 'Home') {
      e.preventDefault();
      items[0]?.focus();
    } else if (e.key === 'End') {
      e.preventDefault();
      items[items.length - 1]?.focus();
    }
  };

  const maximizeLabel = maximized ? `Restore ${title}` : `Maximize ${title}`;

  return <section className="panel-shell" aria-label={`${title} panel`}
                  onPointerDownCapture={onInteract}
                  onFocusCapture={onInteract}>
    <div className="panel-heading"
         onDoubleClick={narrow ? undefined : e => {
           // Empty heading space only: a double-click on a control is two clicks.
           if (!(e.target as Element).closest('button')) onMaximize();
         }}>
      <button ref={titleBtnRef} type="button" className="panel-title"
              aria-haspopup="menu" aria-expanded={open}
              aria-label={`Switch ${title} panel`}
              onClick={() => setOpen(o => !o)}
              title={`Switch ${title} panel`}>
        <h2>{title}</h2>
        <span className="panel-category">{category}</span>
        {subtitle && <span className="panel-subtitle">{subtitle}</span>}
        <span className="panel-title-caret" aria-hidden="true">▾</span>
      </button>
      <div className="panel-actions" role="toolbar" aria-label={`${title} panel controls`}>
        {!narrow && <>
          <button type="button" aria-label={`Split ${title} right`}
                  title={`Split ${title} right`}
                  onClick={() => onSplit('row')}>
            <SplitRightIcon/>
          </button>
          <button type="button" aria-label={`Split ${title} down`}
                  title={`Split ${title} down`}
                  onClick={() => onSplit('column')}>
            <SplitDownIcon/>
          </button>
          <button type="button" aria-label={maximizeLabel}
                  title={maximizeLabel} aria-pressed={maximized}
                  onClick={onMaximize}>
            <MaximizeIcon maximized={maximized}/>
          </button>
          <span className="panel-actions-sep" aria-hidden="true"/>
        </>}
        <button type="button" className="panel-close"
                aria-label={`Close ${title}`} title={`Close ${title}`}
                onClick={onClose}>
          <CloseIcon/>
        </button>
      </div>
    </div>

    {open && <div className="panel-switcher" role="menu"
                  aria-label={`Switch ${title} panel`}
                  onKeyDown={onMenuKeyDown}>
      <div ref={menuListRef} className="panel-switcher-list">
        {[...panelsByCategory().entries()].map(([cat, panels]) =>
          <div className="panel-switcher-group" key={cat}>
            <h4>{cat}</h4>
            {panels.map(panel =>
              <button key={panel.id} type="button" role="menuitem"
                      className={panel.id === panelId ? 'current' : ''}
                      onClick={() => { onSwitch(panel.id); closeMenu(true); }}>
                <b>{panel.title}</b>
                <span>{panel.description}</span>
              </button>)}
          </div>)}
      </div>
      <button type="button" className="panel-switcher-backdrop"
              aria-label="Close panel picker"
              onClick={() => closeMenu(true)}/>
    </div>}

    <div className="panel-body">{children}</div>
  </section>;
}
