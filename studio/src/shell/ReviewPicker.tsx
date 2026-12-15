// The session picker: lists the review server's sessions (studio_review,
// default http://127.0.0.1:5805) and opens one as the Studio's source. The
// server address is remembered per browser only after a successful request;
// every failure is shown with Retry and Close so the user can recover without
// reloading or losing their current source (REQ-OPS-41, REQ-OPS-51).
// When studio_review served this Studio, `server` is its origin and the
// picker preserves same-origin review mode without an address field.

import {useCallback, useEffect, useRef, useState} from 'react';

import {RecordedSource} from '../data/recorded';
import {
  DEFAULT_REVIEW_URL,
  describeReviewError,
  isLoopbackUrl,
  listSessions,
  normalizeReviewServerUrl,
  resolveInitialReviewServer,
  saveReviewServer,
  type FetchLike,
  type ReviewSession
} from '../data/review';
import {useStudio} from '../data/studio';
import {duration, wallDateTime} from '../ui/formatters';
import {useEscape} from './Shortcuts';

export function ReviewPicker({onClose, fetchFn, server: fixed, pageOrigin}: {
  onClose: () => void;
  fetchFn?: FetchLike;
  server?: string;
  pageOrigin?: string;
}) {
  const studio = useStudio();
  const [server, setServer] = useState(() => fixed ?? resolveInitialReviewServer());
  const [listedServer, setListedServer] = useState(() => fixed ?? resolveInitialReviewServer());
  const [sessions, setSessions] = useState<ReviewSession[]|null>(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const fetcher = fetchFn ?? ((url, init) => fetch(url, init));
  const fetcherRef = useRef(fetcher);
  fetcherRef.current = fetcher;
  const fixedRef = useRef(fixed);
  fixedRef.current = fixed;
  const pageOriginRef = useRef(pageOrigin);
  pageOriginRef.current = pageOrigin;
  const onCloseRef = useRef(onClose);
  onCloseRef.current = onClose;
  const listReqRef = useRef(0);
  const mountedRef = useRef(false);
  const closeButtonRef = useRef<HTMLButtonElement>(null);

  useEffect(() => {
    const previousFocus =
        typeof document !== 'undefined' && document.activeElement instanceof HTMLElement ?
            document.activeElement : null;
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      listReqRef.current++;
      previousFocus?.focus?.();
    };
  }, []);

  const list = useCallback(async (rawAddress: string) => {
    const req = ++listReqRef.current;
    let address: string;
    try {
      address = fixedRef.current ? rawAddress : normalizeReviewServerUrl(rawAddress);
    } catch (e) {
      setSessions(null);
      setError(describeReviewError(e, rawAddress, pageOriginRef.current));
      setBusy(false);
      return;
    }
    setBusy(true);
    setError('');
    try {
      const next = await listSessions(address, fetcherRef.current);
      if (!mountedRef.current || req !== listReqRef.current) return;
      setSessions(next);
      setListedServer(address);
      if (!fixedRef.current) {
        setServer(address);
        saveReviewServer(address);
      }
    } catch (e) {
      if (!mountedRef.current || req !== listReqRef.current) return;
      setSessions(null);
      setError(describeReviewError(e, address, pageOriginRef.current));
    } finally {
      if (mountedRef.current && req === listReqRef.current) setBusy(false);
    }
  }, []);

  useEffect(() => {
    const target = fixed ?? server;
    if (fixed !== undefined) setServer(fixed);
    void list(target);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [fixed, list]);

  useEscape(onClose);

  const open = async (id: string) => {
    const req = ++listReqRef.current;
    setBusy(true);
    setError('');
    try {
      const source = await RecordedSource.open(
          listedServer, id, {fetch: fetcherRef.current});
      if (!mountedRef.current || req !== listReqRef.current) {
        source.close();
        return;
      }
      studio.openRecorded(source);
      onCloseRef.current();
    } catch (e) {
      if (!mountedRef.current || req !== listReqRef.current) return;
      setError(describeReviewError(e, listedServer, pageOriginRef.current));
    } finally {
      if (mountedRef.current && req === listReqRef.current) setBusy(false);
    }
  };

  const resolvedOrigin =
      pageOrigin ?? (typeof location !== 'undefined' ? location.origin : '');
  const remotePageWithLoopback = !fixed &&
      /^https?:\/\//.test(resolvedOrigin) && !isLoopbackUrl(resolvedOrigin) &&
      isLoopbackUrl(server);

  return <div className="palette-backdrop"
              onMouseDown={e => { if (e.target === e.currentTarget) onClose(); }}>
    <div className="review-picker" role="dialog" aria-modal="true"
         aria-labelledby="review-picker-title">
      <div className="review-picker-header">
        <div>
          <h3 id="review-picker-title">Open a recorded session</h3>
          <p className="review-picker-subtitle">
            {fixed ?
                <>Review server: <code>{fixed}</code> (same-origin)</> :
                <>Browse sessions served by <code>studio_review</code>. Local default <code>{DEFAULT_REVIEW_URL}</code> points to this computer, not the telemetry host.</>}
          </p>
        </div>
        <button ref={closeButtonRef} type="button" className="review-close"
                aria-label="Close recording picker" onClick={onClose}>
          Close
        </button>
      </div>

      {!fixed && <form className="review-server-form" onSubmit={e => {
        e.preventDefault();
        void list(server);
      }}>
        <label className="review-server-field" htmlFor="review-server-input">
          <span>Review server</span>
          <input id="review-server-input" aria-label="Review server address"
                 placeholder={DEFAULT_REVIEW_URL} value={server}
                 onChange={e => setServer(e.target.value)}/>
        </label>
        <div className="review-server-actions">
          <button type="submit" className="primary" disabled={busy}>
            {busy ? 'Loading…' : 'List sessions'}
          </button>
          {server.trim() !== DEFAULT_REVIEW_URL && <button type="button" disabled={busy}
                  onClick={() => {
                    setServer(DEFAULT_REVIEW_URL);
                    void list(DEFAULT_REVIEW_URL);
                  }}>
            Local default
          </button>}
        </div>
      </form>}

      {remotePageWithLoopback && !error && <p className="review-hint">
        Studio is open from <code>{resolvedOrigin}</code>. Keep <code>{DEFAULT_REVIEW_URL}</code> only if <code>studio_review</code> runs on this machine, or enter a remote review server URL.
      </p>}

      {error && <div className="alert-error review-error" role="alert">
        <span>{error}</span>
        <div className="review-error-actions">
          <button type="button" disabled={busy} onClick={() => void list(fixed ?? server)}>
            Retry
          </button>
        </div>
      </div>}

      {busy && sessions === null && !error &&
       <p className="review-empty" role="status">Connecting to review server…</p>}

      {sessions && !sessions.length && <div className="review-empty-row">
        <p className="review-empty">No sessions found on <code>{listedServer}</code>.</p>
        <button type="button" disabled={busy} onClick={() => void list(fixed ?? server)}>
          Retry
        </button>
      </div>}

      {sessions && sessions.length > 0 && <div className="table-scroll">
        <table className="review-sessions">
          <thead><tr><th>Started</th><th>Length</th><th>Class</th><th>Session</th><th/></tr></thead>
          <tbody>
            {sessions.map(session => <tr key={session.id}>
              <td>{wallDateTime(session.start_wall_ns)}</td>
              <td>{BigInt(session.end_wall_ns) > BigInt(session.start_wall_ns) ?
                       duration(Number(BigInt(session.end_wall_ns) -
                                       BigInt(session.start_wall_ns))) : '—'}</td>
              <td>{session.class}</td>
              <td><code>{session.id}</code></td>
              <td><button type="button" disabled={busy}
                          onClick={() => void open(session.id)}>Open</button></td>
            </tr>)}
          </tbody>
        </table>
      </div>}
    </div>
  </div>;
}
