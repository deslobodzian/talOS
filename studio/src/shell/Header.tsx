// The shell header: one bar with the brand, the data source, the robot's
// condition (StatusStrip, passed in as `status`), search, Connect while there
// is something to connect to, and a settings menu. Everything a person sets up
// once (address, demo, recordings, layout, shortcuts) lives in that menu, on
// every screen size. Source state comes from useSourceState() so Header,
// Timeline, StatusStrip, Robot, and Events always agree.

import {type ReactNode, useEffect, useRef, useState} from 'react';

import {useSourceState} from '../data/hooks';

function GearIcon() {
  return <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor"
              strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round"
              aria-hidden="true">
    <circle cx="12" cy="12" r="3.2"/>
    <path d="M10.3 3h3.4l.5 2.6 1.9 1.1 2.5-.9 1.7 3-2 1.7v2.9l2 1.7-1.7 3-2.5-.9-1.9 1.1-.5 2.7h-3.4l-.5-2.7-1.9-1.1-2.5.9-1.7-3 2-1.7v-2.9l-2-1.7 1.7-3 2.5.9 1.9-1.1z"/>
  </svg>;
}

// `review`: studio_review served this Studio, which only reviews recorded
// sessions, so there is no live connection to offer.
export function Header({url, onUrl, onConnect, onDemo, onImportClick, onExport, onReset, onReview,
                        onImportLogClick, onShowSources, onPalette, onShortcuts,
                        onUndo, onRedo, urlListId, status,
                        review = false, narrow = false}: {
  review?: boolean;
  narrow?: boolean;
  url: string;
  onUrl: (url: string) => void;
  onConnect: () => void;
  onDemo: () => void;
  onImportClick: () => void;
  onExport: () => void;
  onReset: () => void;
  onReview: () => void;
  onImportLogClick?: () => void;
  onShowSources?: () => void;
  onPalette?: () => void;
  onShortcuts?: () => void;
  onUndo?: () => void;  // absent when there is nothing to undo
  onRedo?: () => void;
  urlListId?: string;   // a <datalist> of recent bridge addresses
  status?: ReactNode;   // the robot's condition; a narrow shell shows it below
}) {
  const source = useSourceState();
  const [menuOpen, setMenuOpen] = useState(false);
  const triggerRef = useRef<HTMLButtonElement>(null);
  const menuRef = useRef<HTMLDivElement>(null);

  const closeMenu = (restoreFocus: boolean) => {
    setMenuOpen(false);
    if (restoreFocus) {
      queueMicrotask(() => triggerRef.current?.focus());
    }
  };

  useEffect(() => {
    if (!menuOpen) return;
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
  }, [menuOpen]);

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

  const showDetail = Boolean(source.detail) &&
      source.detail.toLowerCase() !== source.sourceLabel.toLowerCase() &&
      source.detail.toLowerCase() !== source.playbackLabel.toLowerCase();
  const connectLabel = source.isLost || source.isError ? 'Reconnect' : 'Connect';
  // Connected, there is nothing to press: the address and a manual reconnect
  // are in the menu.
  const showConnect = !review && source.kind !== 'live';

  const item = (label: string, action: (() => void)|undefined, hint?: string,
                restoreFocus = true, className?: string) =>
    <button type="button" role="menuitem" className={className} disabled={!action}
            onClick={() => {
              action?.();
              closeMenu(restoreFocus);
            }}>
      {label}{hint && <span>{hint}</span>}
    </button>;

  return <header className={narrow ? 'header-narrow' : undefined}>
    <div className={'brand' + (narrow ? ' brand-compact' : '')}>
      {narrow ? <><strong>talOS</strong><span className="sr-only"> Studio</span></> :
                <span>talOS <strong>Studio</strong></span>}
    </div>
    <div className="source-indicator" data-source-kind={source.kind} data-tone={source.tone}
         title={source.detail || source.playbackLabel}>
      <span className={'status-dot ' + source.tone} aria-hidden="true"/>
      <span className="source-label">{source.sourceLabel}</span>
      {showDetail && <span className="source-detail"> · {source.detail}</span>}
    </div>
    {status}
    <div className="header-actions">
      {onPalette && !narrow &&
        <button type="button" className="palette-trigger" onClick={onPalette}
                aria-label="Search commands and channels">
          <span>Search</span>
          <kbd>⌘/Ctrl K</kbd>
        </button>}
      {showConnect &&
        <button type="button" onClick={onConnect}
                className={source.isDisconnected || source.isLost ? 'primary' : undefined}>
          {connectLabel}
        </button>}
      <div className="workspace-menu">
        <button ref={triggerRef} type="button" className="settings-trigger"
                onClick={() => setMenuOpen(o => !o)} aria-haspopup="menu"
                aria-expanded={menuOpen} aria-label="Settings" title="Settings">
          <GearIcon/>
        </button>
        {/* Kept in the page while closed, so the address keeps its caret. */}
        <div ref={menuRef} className="menu settings-menu" role="menu" hidden={!menuOpen}
             aria-label="Settings" onKeyDown={onMenuKeyDown}>
          {!review && <form className="menu-connect-form" onSubmit={e => {
            e.preventDefault();
            onConnect();
            closeMenu(true);
          }}>
            <label className="menu-field-label" htmlFor="settings-ws-url">Robot address</label>
            <div className="menu-connect-row">
              <input id="settings-ws-url" aria-label="WebSocket URL" value={url} list={urlListId}
                     title="A bare host such as 10.0.0.5 is enough."
                     onChange={e => onUrl(e.target.value)}/>
              <button type="submit">{source.kind === 'live' ? 'Reconnect' : connectLabel}</button>
            </div>
          </form>}
          <div className="menu-section-label">Look at something else</div>
          {onShowSources && item('Choose data source…', onShowSources)}
          {item('Play back a saved match…', onReview,
                'Opens a log the robot recorded, to scrub, plot and check afterwards')}
          {onImportLogClick && item('Import .tlog file…', onImportLogClick,
                                    'A log file from this computer')}
          {item('Demo data (simulated)', onDemo, 'A made-up robot, to try Studio without one')}
          <hr className="menu-sep"/>
          <div className="menu-section-label">Page layout</div>
          <div className="menu-pair">
            {item('Undo change', onUndo)}
            {item('Redo change', onRedo)}
          </div>
          <div className="menu-pair">
            {item('Import…', onImportClick)}
            {item('Export', onExport)}
          </div>
          {item('Reset all pages…', onReset, undefined, true, 'danger')}
          {(onPalette || onShortcuts) && <hr className="menu-sep"/>}
          {onPalette && narrow && item('Search commands…', onPalette, undefined, false)}
          {onShortcuts && item('Keyboard shortcuts', onShortcuts, undefined, false)}
        </div>
        {menuOpen && <div className="menu-backdrop" onClick={() => closeMenu(true)}/>}
      </div>
    </div>
  </header>;
}
