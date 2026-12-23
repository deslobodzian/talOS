// The shell header: brand, shared source/connection status (Ticket #1),
// recovery Connect control, and the workspace menu (Tickets #3, #5, #6, #10).
// Source state comes from useSourceState() so Header, Timeline, StatusStrip,
// Robot, and Events always agree. On narrow screens secondary actions collapse
// into one menu while keeping the source indicator and Connect recovery visible.

import {useEffect, useRef, useState} from 'react';

import {useSourceState} from '../data/hooks';

// `review`: studio_review served this Studio, which only reviews recorded
// sessions, so there is no live connection to offer.
export function Header({url, onUrl, onConnect, onDemo, onImportClick, onExport, onReset, onReview,
                        onImportLogClick, onShowSources, onPalette, onShortcuts,
                        onUndo, onRedo, urlListId,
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

  const sourceBadge = <div className="source-indicator"
                           data-source-kind={source.kind}
                           data-tone={source.tone}
                           title={source.detail || source.playbackLabel}>
    <span className={'status-dot ' + source.tone} aria-hidden="true"/>
    <span className="source-label">{source.sourceLabel}</span>
    {showDetail && <span className="source-detail"> · {source.detail}</span>}
  </div>;

  const layoutHistoryItems = <>
    <button type="button" role="menuitem" disabled={!onUndo} onClick={() => {
      onUndo?.();
      closeMenu(true);
    }}>Undo layout change</button>
    <button type="button" role="menuitem" disabled={!onRedo} onClick={() => {
      onRedo?.();
      closeMenu(true);
    }}>Redo layout change</button>
    <hr className="menu-sep"/>
  </>;

  if (narrow) {
    return <header className="header-narrow">
      <div className="brand brand-compact">
        <div className="mark" aria-hidden="true">t</div>
        <span className="sr-only">talOS Studio</span>
      </div>
      {sourceBadge}
      <div className="header-narrow-actions">
        {!review && (source.isDisconnected || source.isLost) &&
          <button type="button" className="primary header-connect-compact"
                  onClick={onConnect}>
            {source.isLost || source.isError ? 'Retry' : 'Connect'}
          </button>}
        <div className="workspace-menu">
          <button ref={triggerRef} type="button" className="header-menu-btn"
                  onClick={() => setMenuOpen(o => !o)} aria-haspopup="menu"
                  aria-expanded={menuOpen} aria-label="Studio menu">
            Menu ▾
          </button>
          {menuOpen && <>
            <div ref={menuRef} className="menu header-overflow-menu" role="menu"
                 aria-label="Studio actions" onKeyDown={onMenuKeyDown}>
              {!review && <form className="menu-connect-form" onSubmit={e => {
                e.preventDefault();
                onConnect();
                closeMenu(true);
              }}>
                <label className="menu-field-label" htmlFor="narrow-ws-url">WebSocket URL</label>
                <input id="narrow-ws-url" aria-label="WebSocket URL" value={url} list={urlListId}
                       onChange={e => onUrl(e.target.value)}/>
                <button type="submit" className="primary">Connect</button>
              </form>}
              <div className="menu-section-label">Data source</div>
              {onShowSources && <button type="button" role="menuitem" onClick={() => {
                onShowSources();
                closeMenu(true);
              }}>Choose data source…</button>}
              <button type="button" role="menuitem" onClick={() => {
                onDemo();
                closeMenu(true);
              }}>Demo data (simulated)</button>
              <button type="button" role="menuitem" onClick={() => {
                onReview();
                closeMenu(true);
              }}>Open recording…</button>
              {onImportLogClick && <button type="button" role="menuitem" onClick={() => {
                onImportLogClick();
                closeMenu(true);
              }}>Import .tlog file…</button>}
              <hr className="menu-sep"/>
              {onPalette && <button type="button" role="menuitem" onClick={() => {
                onPalette();
                closeMenu(false);
              }}>Search commands…</button>}
              <hr className="menu-sep"/>
              <div className="menu-section-label">Workspace layout</div>
              {layoutHistoryItems}
              <button type="button" role="menuitem" onClick={() => {
                onImportClick();
                closeMenu(true);
              }}>Import workspace…</button>
              <button type="button" role="menuitem" onClick={() => {
                onExport();
                closeMenu(true);
              }}>Export workspace</button>
              <hr className="menu-sep"/>
              <button type="button" role="menuitem" className="danger" onClick={() => {
                onReset();
                closeMenu(true);
              }}>Reset workspace…</button>
            </div>
            <div className="menu-backdrop" onClick={() => closeMenu(true)}/>
          </>}
        </div>
      </div>
    </header>;
  }

  return <header>
    <div className="brand">
      <div className="mark" aria-hidden="true">t</div>
      <div>
        talOS <strong>STUDIO</strong>
        <small>DETERMINISTIC TELEMETRY</small>
      </div>
    </div>
    {onPalette && <button type="button" className="palette-trigger" onClick={onPalette}
                          aria-label="Search commands and channels">
      <span>Search commands and channels</span>
      <kbd>⌘/Ctrl K</kbd>
    </button>}
    <div className="connection">
      {sourceBadge}
      {!review && <>
        <input aria-label="WebSocket URL" value={url} list={urlListId}
               title="Bridge address. A bare host such as 10.0.0.5 is enough."
               onChange={e => onUrl(e.target.value)}
               onKeyDown={e => {
                 if (e.key === 'Enter') {
                   e.preventDefault();
                   onConnect();
                 }
               }}/>
        <button type="button" className="primary" onClick={onConnect}>
          {source.isLost || source.isError ? 'Reconnect' : 'Connect'}
        </button>
      </>}
      <button type="button" className={source.isSimulated ? 'active-source' : undefined}
              onClick={onDemo}>Demo data</button>
      <button type="button" onClick={onReview}>Open recording…</button>
    </div>
    <div className="workspace-menu">
      <button ref={triggerRef} type="button" onClick={() => setMenuOpen(o => !o)}
              aria-haspopup="menu" aria-expanded={menuOpen}>Workspace ▾</button>
      {menuOpen && <>
        <div ref={menuRef} className="menu" role="menu"
             aria-label="Workspace actions" onKeyDown={onMenuKeyDown}>
          {layoutHistoryItems}
          <button type="button" role="menuitem" onClick={() => {
            onImportClick();
            closeMenu(true);
          }}>Import workspace…</button>
          <button type="button" role="menuitem" onClick={() => {
            onExport();
            closeMenu(true);
          }}>Export workspace</button>
          <hr className="menu-sep"/>
          <button type="button" role="menuitem" className="danger" onClick={() => {
            onReset();
            closeMenu(true);
          }}>Reset workspace…</button>
          {onShortcuts && <>
            <hr className="menu-sep"/>
            <button type="button" role="menuitem" onClick={() => {
              closeMenu(false);
              onShortcuts();
            }}>Keyboard shortcuts</button>
          </>}
        </div>
        <div className="menu-backdrop" onClick={() => closeMenu(true)}/>
      </>}
    </div>
  </header>;
}
