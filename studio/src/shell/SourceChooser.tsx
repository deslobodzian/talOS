// The disconnected landing page (Ticket #6): connect to a bridge, run the demo,
// open a recorded session or import a .tlog, or go straight to the layout.

import type {SourceState} from '../data/hooks';

export function SourceChooser({
  source,
  url,
  review,
  workspaceSummary,
  onUrl,
  onConnect,
  onDemo,
  onReview,
  onImportLogClick,
  onViewWorkspace
}: {
  source: SourceState;
  url: string;
  review: boolean;
  workspaceSummary: string;
  onUrl: (url: string) => void;
  onConnect: () => void;
  onDemo: () => void;
  onReview: () => void;
  onImportLogClick: () => void;
  onViewWorkspace: () => void;
}) {
  const isError = source.kind === 'error';
  const isConnecting = source.kind === 'connecting';

  return <section className="source-chooser" aria-labelledby="source-chooser-title"
                  data-testid="source-chooser">
    <div className="source-chooser-head">
      <h1 id="source-chooser-title">Choose a telemetry source</h1>
      <p>Connect to a live robot or simulator, run offline demo data, or inspect a recorded session.</p>
    </div>

    {!review && <div className="source-chooser-primary">
      <div className="source-option-copy">
        <h2>Live robot or simulator</h2>
        <p>Stream deterministic telemetry over WebSocket from <code>studio_bridge</code>.</p>
      </div>
      <form className="source-connect-form" onSubmit={e => {
        e.preventDefault();
        onConnect();
      }}>
        <label className="source-url-field" htmlFor="chooser-ws-url">
          <span>Bridge WebSocket URL</span>
          <input id="chooser-ws-url" value={url}
                 onChange={e => onUrl(e.target.value)}
                 placeholder="ws://127.0.0.1:5800/telemetry"/>
        </label>
        <button type="submit" className="primary" disabled={isConnecting}>
          {isConnecting ? 'Connecting…' : isError ? 'Retry connection' : 'Connect'}
        </button>
      </form>
      {isError && <div className="alert-error source-connect-error" role="alert">
        <span>Could not connect to <code>{url}</code>: {source.detail}</span>
        <button type="button" onClick={onConnect}>Retry</button>
      </div>}
      {isConnecting && <p className="source-connect-status" role="status">
        Connecting to <code>{url}</code>…
      </p>}
    </div>}

    <div className="source-chooser-options">
      <div className="source-option">
        <div>
          <h2>Simulated demo</h2>
          <p>Run a deterministic 50 Hz simulated stream offline to inspect panels without a robot.</p>
        </div>
        <button type="button" onClick={onDemo}>Demo data</button>
      </div>

      <div className="source-option">
        <div>
          <h2>Review server (recorded sessions)</h2>
          <p>Browse multi-log session directories served over HTTP by <code>studio_review</code> (local default <code>127.0.0.1:5805</code> or a remote review server).</p>
        </div>
        <button type="button" onClick={onReview}>Open recording…</button>
      </div>

      <div className="source-option">
        <div>
          <h2>Local telemetry log file</h2>
          <p>Load a single <code>.tlog</code> file directly from this computer in your browser — no review server required.</p>
        </div>
        <button type="button" onClick={onImportLogClick}>Import .tlog file…</button>
      </div>
    </div>

    <div className="source-chooser-footer">
      <span>Saved layout ready: {workspaceSummary}</span>
      <button type="button" onClick={onViewWorkspace}>Open saved workspace</button>
    </div>
  </section>;
}
