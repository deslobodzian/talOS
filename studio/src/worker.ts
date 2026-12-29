/// <reference lib="webworker" />
import {handleRpc} from '../agent/rpc';
import {
  assertWebSocketUrl,
  DEFAULT_RECONNECT_MS,
  ReconnectingWsClient,
  type WebSocketLike,
} from '../shared/ws_client';

import {
  checkExportFormat,
  Coordinator,
  exportLogBuffer,
  exportRawLogBuffer,
  type Snapshot,
  Timeline,
} from './core';
import {AlertTracker} from './data/alerts';
import {decodeColumnarLog} from './data/columnar';
import {graphStale} from './data/freshness';
import {bridgeHttpUrl, fetchSimSceneFromUrl, isAbortError, PayloadTooLargeError, readBoundedText} from './data/http';
import {LiveSessionIngest} from './data/live_ingest';
import {MAX_MANIFEST_BYTES, manifestUrl, parseManifest, type SessionManifest} from './data/manifest';
import {isPiecesMessage, PiecesDecoder, PiecesHistory, type PiecesSnapshot} from './data/pieces';
import {
  EMPTY_SIM_SCENE_STATE,
  hasSimTelemetry,
  simSceneUrl,
  type SimSceneState
} from './data/sim_scene';
import {STORE_CAPACITY} from './data/store';
import {NO_ANSWER_STATUS, viewerLimitStatus, type Connection, type PlaybackState} from './data/types';
import {WorkerUpdateStream} from './data/worker-stream';
import {demoDeclaredGraph, demoPacket, demoSystemGraph} from './demo';

const ctx = self as unknown as DedicatedWorkerGlobalScope;
const updates = new WorkerUpdateStream((message, transfer) => {
  if (transfer && transfer.length > 0) ctx.postMessage(message, transfer);
  else ctx.postMessage(message);
});
// When the newest timeline sample arrived, the anchor for live session time.
// Null when its age is unknown: then no live reading is current.
let sampleArrival: number|null = null;
// Frames appended to the timeline since the previous `frames` post, in order.
// `needsReset` is set whenever the timeline is replaced (connect, demo, a new
// launcher session, import) so the next post carries `reset: true`.
let pendingFrames: Snapshot[] = [];
let needsReset = false;
// Maintained in the worker ahead of WorkerUpdateStream so frames dropped
// during a main-thread stall never lose an alert activation or match boundary
// (REQ-OPS-37).
const alertTracker = new AlertTracker();
function postAlerts() {
  updates.push({type: 'alerts', latch: alertTracker.latch()});
}

// Static 3D simulation scene, fetched over HTTP GET /sim/scene.json once per
// connection open (0 B/s WebSocket traffic, REQ-DEV-56). Retried briefly when
// absent (404) only if sim telemetry channels appear (startup race between
// gateway configure and bridge connect).
let simScene: SimSceneState = EMPTY_SIM_SCENE_STATE;
let simSceneInFlight = false;
let simSceneRetries = 0;
let nextSimSceneRetry = 0;
let sawSimTelemetry = false;

// The session manifest, re-polled at 1 Hz while connected: the launcher
// atomically replaces it throughout a session, so it is a live document rather
// than a startup snapshot. Absent (404) is "not offered", not an error.
let manifest: SessionManifest|null = null;
let manifestError = '';
let nextManifestPoll = 0;
let manifestBase: string|null = null;
let lastManifestRaw: string|null = null;
let manifestInFlight = false;
let fetchAbort: AbortController|null = null;

// Shared live telemetry, system-graph, and declared-graph ingestion state
// (data/live_ingest.ts); `coordinator` plays its timeline.
const live = new LiveSessionIngest({
  appended(f, arrivalMs) {
    pendingFrames.push(f);
    sampleArrival = arrivalMs === 0 ? null : performance.now();
    if (alertTracker.push(f)) postAlerts();
  },
  replaced(kept) {
    coordinator = new Coordinator(live.history.timeline);
    pendingFrames = kept.slice();
    needsReset = true;
    alertTracker.reset();
    for (const f of kept) alertTracker.push(f);
    postAlerts();
    // The render cache's events and manifest baseline go with its history.
    // Posted now, the manifest follows the reset frames: a batch carries its
    // frames before its other messages (WorkerUpdateStream.flush).
    if (manifest) postManifest();
  },
  onFrame(frame, now) {
    if (!sawSimTelemetry && hasSimTelemetry(frame)) {
      sawSimTelemetry = true;
      if (simScene.status === 'absent' && simSceneRetries < 3) {
        nextSimSceneRetry = now + DEFAULT_RECONNECT_MS;
      }
    }
  }
});
let coordinator = new Coordinator(live.history.timeline);
// The MuJoCo gateway's game pieces (REQ-DEV-43), decoded, and kept over
// the running session so they follow the playhead; never recorded.
const pieces = new PiecesDecoder();
const piecesHistory = new PiecesHistory();
// Buffer incoming PCS1 messages by the same jitter window as TLM3 (10 ms) so
// live game pieces stay time-aligned with the robot chassis instead of leading
// by 10–20 ms while driving.
type PendingPiece = {
  view: PiecesSnapshot;
  timeNs: bigint;
  arrivalMs: number;
};
const PIECES_SYNC_MAX_WAIT_MS = 20;
let pendingPieces: PendingPiece[] = [];
let flushedPieces: PiecesSnapshot|null = null;
// The history record the page's pieces were posted from (null: none), or
// undefined before any post.
let postedPieces: object|null|undefined = undefined;

function flushPendingPieces(now: number) {
  if (pendingPieces.length === 0) return;
  const delayMs = live.history.jitter.delayMs;
  const bounds = coordinator.timeline.bounds();
  const latestTs = bounds ? BigInt(bounds.end) : null;
  let releaseCount = 0;
  while (releaseCount < pendingPieces.length) {
    const entry = pendingPieces[releaseCount];
    const ageMs = now - entry.arrivalMs;
    if (ageMs < delayMs) break;
    if (coordinator.mode === 'LIVE_STREAMING' &&
        latestTs !== null &&
        entry.timeNs > latestTs &&
        ageMs < delayMs + PIECES_SYNC_MAX_WAIT_MS) {
      break;
    }
    releaseCount++;
  }
  for (let i = 0; i < releaseCount; i++) {
    const entry = pendingPieces[i];
    piecesHistory.record(entry.view, entry.timeNs);
    flushedPieces = entry.view;
  }
  if (releaseCount > 0) pendingPieces.splice(0, releaseCount);
}

// Posts the pieces as of what the playhead shows, when that is another
// record than the one last posted: live, the latest flushed snapshot;
// otherwise those of the last message at or before the shown frame's time.
function syncPieces() {
  if (coordinator.mode === 'LIVE_STREAMING') {
    const newest = piecesHistory.newest();
    if (newest === postedPieces) return;
    postedPieces = newest;
    updates.push({type: 'pieces', pieces: newest ? flushedPieces : null});
    return;
  }
  const shown = coordinator.cursorTimestamp();
  const time = shown === null ? null : BigInt(shown);
  const record = time === null ? null : piecesHistory.recordAt(time);
  if (record === postedPieces) return;
  postedPieces = record;
  updates.push(
      {type: 'pieces', pieces: time === null ? null : piecesHistory.at(time)});
}
const MAX_CAPABILITIES_BYTES = 64 * 1024;
let wsClient: ReconnectingWsClient|null = null, demo = false, sequence = 0n,
            status = 'Disconnected';
let nextDemo = 0, lastTick = performance.now();
let generation = 0;
let openGeneration = 0;
let connection: Connection = 'idle';
let lastPlayback: PlaybackState|null = null;
let lastPlaybackPost = 0;

let nextDemoSystem = 0;
let postedSystemStale = true;
// A held graph is only current while the source that sent it is.
const graphConnected = () => connection === 'live' || connection === 'demo';
function systemStale(now: number) {
  // REQ-OPS-23: a graph version mismatch names the bridge's version instead of
  // showing or marking the graph stale.
  if (live.systemMismatch !== null) return false;
  return graphStale(live.systemArrivalMs, now, graphConnected());
}

// Posted only when the graph changes or goes stale/fresh, not on every
// telemetry tick: it is a few tens of kilobytes and structure changes at 4 Hz,
// not at the 100 Hz frame rate.
function postSystem() {
  postedSystemStale = systemStale(performance.now());
  updates.push({
    type: 'system',
    graph: live.system,
    stale: postedSystemStale,
    rates: live.rateMap(),
    error: live.systemError,
    declared: live.declared,
    declaredError: live.declaredError
  });
}

// The session manifest, posted on change: it is re-read at 1 Hz, but re-posting
// an unchanged document would re-render the Session panel for nothing.
function postManifest() {
  updates.push({type: 'manifest', manifest, error: manifestError});
}

function postSimScene() {
  updates.push({type: 'sim_scene', state: simScene});
}

// Every frame appended to the timeline since the previous post, in order,
// chunked so one message never carries more than 2000 frames. The first chunk
// after a timeline replacement carries `reset: true`.
function postFrames() {
  if (!needsReset && pendingFrames.length === 0) return;
  while (needsReset || pendingFrames.length > 0) {
    const chunk = pendingFrames.splice(0, 2000);
    updates.push({type: 'frames', reset: needsReset, frames: chunk});
    needsReset = false;
    if (pendingFrames.length === 0) break;
  }
}

// The playback cursor and stream status, at most every 33 ms and immediately
// on a discrete change (mode, status, connection). Live 3D rendering advances
// the main-thread store cursor directly on incoming `frames` batches so React
// timeline/header subscribers stay lightly paced at 30 Hz. `connection` is
// derived from the worker's own state rather than stored on the wire.
function postPlayback(now: number) {
  const cursorTs = coordinator.cursorTimestamp();
  const elapsedNs = sampleArrival !== null && Number.isFinite(now - sampleArrival) ?
      Math.max(0, Math.round((now - sampleArrival) * 1e6)) : null;
  const state: PlaybackState = {
    mode: coordinator.mode,
    cursor_ns: cursorTs,
    clock_ns: cursorTs !== null ? (coordinator.mode === 'LIVE_STREAMING' ?
        (elapsedNs === null ? null :
             (BigInt(cursorTs) + BigInt(elapsedNs)).toString()) :
        coordinator.cursor.toString()) : null,
    bounds: coordinator.timeline.bounds(),
    stats: {...live.history.jitter.stats},
    status,
    connection
  };
  const discrete = !lastPlayback || lastPlayback.mode !== state.mode ||
      lastPlayback.status !== state.status ||
      lastPlayback.connection !== state.connection;
  if (discrete || now - lastPlaybackPost >= 1000 / 30) {
    updates.push({type: 'playback', state});
    lastPlayback = state;
    lastPlaybackPost = now;
  }
}

async function fetchDeclared(url: string, openGen: number, signal?: AbortSignal) {
  const outcome = await live.fetchDeclaredGraph(url, {
    signal,
    isStale: () => openGen !== openGeneration,
    clearOnNotFound: false,
  });
  if (outcome === 'applied' || outcome === 'error') postSystem();
}

// GET /manifest.json, re-read on every request because the launcher replaces
// it throughout a session. A 404 is "not offered", not a fault: the manifest
// is null and nothing is reported. A network failure is quiet, for the same
// reason the declared graph's is. A malformed document keeps the last good
// manifest and says why this one was refused.
async function fetchManifest(url: string, openGen: number, signal?: AbortSignal) {
  const target = manifestUrl(url);
  if (!target || manifestInFlight) return;
  manifestInFlight = true;
  let text: string;
  try {
    const response = await fetch(target, {cache: 'no-store', signal});
    if (openGen !== openGeneration) {
      void response.body?.cancel().catch(() => {});
      return;
    }
    if (response.status === 404) {
      void response.body?.cancel().catch(() => {});
      // "Not offered" is not a fault; it clears whatever the previous bridge
      // was serving.
      if (manifest !== null || manifestError !== '') {
        manifest = null;
        manifestError = '';
        lastManifestRaw = null;
        postManifest();
      }
      return;
    }
    if (!response.ok) {
      void response.body?.cancel().catch(() => {});
      manifestError = `Session manifest unavailable: HTTP ${response.status}`;
      postManifest();
      return;
    }
    text = await readBoundedText(
        response, MAX_MANIFEST_BYTES, 'session manifest', {signal});
  } catch (e) {
    if (openGen === openGeneration && e instanceof PayloadTooLargeError) {
      manifestError = e.message;
      postManifest();
    }
    return;
  } finally {
    if (openGen === openGeneration) manifestInFlight = false;
  }
  if (openGen !== openGeneration) return;
  const previousError = manifestError;
  manifestError = '';
  if (text === lastManifestRaw) {
    if (previousError) postManifest();
    return;
  }
  try {
    manifest = parseManifest(text);
    lastManifestRaw = text;
    manifestError = '';
  } catch (e) {
    manifestError = String(e);
  }
  postManifest();
}

// GET /sim/scene.json from the bridge's HTTP origin (REQ-DEV-56).
// 404 -> 'absent', 413 -> 'too_large', malformed/HTTP error -> 'error',
// valid 200 -> 'ready'. Never fabricates a healthy state on failure.
async function fetchSimScene(url: string, openGen: number, signal?: AbortSignal) {
  const target = simSceneUrl(url);
  if (!target || simSceneInFlight) return;
  simSceneInFlight = true;
  if (simScene.status !== 'ready') {
    simScene = {scene: null, status: 'loading', error: ''};
    postSimScene();
  }
  try {
    const state = await fetchSimSceneFromUrl(target, {cache: 'no-store', signal});
    if (openGen !== openGeneration) return;
    simScene = state;
    postSimScene();
  } catch (e) {
    if (openGen !== openGeneration || isAbortError(e)) return;
    simScene = {scene: null, status: 'error', error: 'Sim scene request failed'};
    postSimScene();
  } finally {
    if (openGen === openGeneration) simSceneInFlight = false;
  }
}

function ingestSystem(text: string) {
  live.ingestSystemGraph(text, performance.now());
  postSystem();
}
function reset() {
  live.resetAll();
  coordinator = new Coordinator(live.history.timeline);
  pieces.reset();
  piecesHistory.reset();
  pendingPieces = [];
  flushedPieces = null;
  needsReset = true;
  pendingFrames = [];
  alertTracker.reset();
  sampleArrival = null;
  manifest = null;
  manifestError = '';
  manifestBase = null;
  nextManifestPoll = 0;
  lastManifestRaw = null;
  simScene = EMPTY_SIM_SCENE_STATE;
  simSceneInFlight = false;
  simSceneRetries = 0;
  nextSimSceneRetry = 0;
  sawSimTelemetry = false;
  postAlerts();
  postSystem();
  postManifest();
  postSimScene();
}
function close() {
  generation++;
  openGeneration++;
  fetchAbort?.abort();
  fetchAbort = null;
  manifestInFlight = false;
  simSceneInFlight = false;
  wsClient?.close();
  wsClient = null;
  demo = false;
}
// One WebSocket message: a dictionary page or an update page, or the game
// pieces. A snapshot comes out at each update's last page.
function ingest(bytes: Uint8Array, now: number) {
  if (isPiecesMessage(bytes)) {
    try {
      if (pieces.apply(bytes)) {
        const view = pieces.snapshot()!;
        pendingPieces.push({
          view,
          timeNs: BigInt(view.sample_time_ns),
          arrivalMs: now
        });
      }
    } catch {
      live.history.jitter.stats.invalid++;
    }
    return;
  }
  live.ingestTelemetry(bytes, now);
}
// A browser is not told why its WebSocket was refused, so ask over HTTP
// whether the bridge is up and full. Null: not known to be.
async function fetchViewerLimit(url: string): Promise<string|null> {
  const target = bridgeHttpUrl(url, '/api/capabilities');
  if (!target) return null;
  try {
    const response = await fetch(target, {cache: 'no-store'});
    if (!response.ok) return null;
    const body: unknown = JSON.parse(await readBoundedText(
        response, MAX_CAPABILITIES_BYTES, 'capabilities'));
    const viewers = (body as {viewers?: {connected?: unknown; limit?: unknown}}|null)?.viewers;
    if (typeof viewers?.connected !== 'number' || typeof viewers.limit !== 'number' ||
        viewers.connected < viewers.limit) return null;
    return viewerLimitStatus(viewers.connected, viewers.limit);
  } catch {
    return null;
  }
}
function connect(url: string, gen: number) {
  let parsedUrl: URL;
  try {
    parsedUrl = assertWebSocketUrl(url);
  } catch (e) {
    status = String(e);
    connection = 'error';
    return;
  }
  let opened = false, unanswered = false;
  let refusal = NO_ANSWER_STATUS;  // why attempts are not opening
  const client = new ReconnectingWsClient({
    wsFactory: () => new WebSocket(parsedUrl) as unknown as WebSocketLike,
    initialBackoffMs: DEFAULT_RECONNECT_MS,
    maxBackoffMs: DEFAULT_RECONNECT_MS,
    backoffFactor: 1,
    reconnectOnConstructError: false,
    onConnecting: () => {
      if (gen !== generation) return;
      status = unanswered ? refusal : 'Connecting';
      connection = 'connecting';
      manifestBase = url;
      nextManifestPoll = performance.now();
    },
    onOpen: () => {
      if (gen !== generation) return;
      const openGen = ++openGeneration;
      opened = true;
      unanswered = false;
      status = 'WebSocket connected';
      connection = 'live';
      live.onSocketOpen(true);
      pieces.reset();
      piecesHistory.reset();
      pendingPieces = [];
      flushedPieces = null;
      // Asked for on every open, not once per session: the bridge may have been
      // started after Studio was, and the first attempt would have found
      // nothing to answer it.
      fetchAbort?.abort();
      fetchAbort = typeof AbortController === 'function' ? new AbortController() : null;
      manifestInFlight = false;
      simSceneInFlight = false;
      simSceneRetries = 0;
      nextSimSceneRetry = 0;
      sawSimTelemetry = false;
      nextManifestPoll = performance.now() + DEFAULT_RECONNECT_MS;
      void fetchDeclared(url, openGen, fetchAbort?.signal);
      void fetchManifest(url, openGen, fetchAbort?.signal);
      void fetchSimScene(url, openGen, fetchAbort?.signal);
    },
    onBinary: bytes => {
      if (gen !== generation) return;
      // Binary is telemetry or the game pieces (told apart by the pieces'
      // magic, data/pieces.ts); text is the system graph.
      ingest(bytes, performance.now());
    },
    onText: text => {
      if (gen !== generation) return;
      ingestSystem(text);
    },
    onClose: () => {
      if (gen !== generation) return;
      unanswered = !opened;
      opened = false;
      status = unanswered ? refusal : 'Disconnected · retrying';
      connection = 'connecting';
      if (unanswered) {
        const openGen = openGeneration;
        void fetchViewerLimit(url).then(limit => {
          if (gen !== generation || openGen !== openGeneration) return;
          refusal = limit ?? NO_ANSWER_STATUS;
          if (unanswered) status = refusal;
        });
      }
      // What the stream held, and a version mismatch, were about the bridge
      // on this socket; the next one starts over with a whole graph, as the
      // headless agent's close does (agent/server.ts). The last good graph
      // stays inspectable, and is stale while disconnected.
      live.onSocketClose({clearGraph: false});
      postSystem();
    },
    onError: () => {
      if (gen !== generation) return;
      status = 'WebSocket connection failed';
      connection = 'error';
    },
    onConstructError: e => {
      if (gen !== generation) return;
      status = String(e);
      connection = 'error';
    },
  });
  wsClient = client;
  client.connect(url);
}
ctx.onmessage = ({data}) => {
  try {
    switch (data.type) {
      case 'ack':
        updates.ack();
        break;
      case 'ping':
        ctx.postMessage({type: 'pong'});
        break;
      case 'connect':
        close();
        reset();
        connect(data.url, generation);
        break;
      case 'demo':
        close();
        reset();
        demo = true;
        sequence = 0n;
        nextDemo = performance.now();
        nextDemoSystem = performance.now() + 250;
        // The demo's declared graph names one node the live graph does not, so
        // the declared-against-actual views are explorable with no robot and no
        // launcher attached.
        live.ingestDeclaredGraph(demoDeclaredGraph());
        ingestSystem(demoSystemGraph(sequence));
        simScene = {scene: null, status: 'absent', error: ''};
        postSimScene();
        status = 'Deterministic demo · 50 Hz';
        connection = 'demo';
        break;
      case 'reload_sim_scene':
        if (manifestBase !== null && connection === 'live') {
          simSceneRetries = 0;
          void fetchSimScene(manifestBase, openGeneration, fetchAbort?.signal);
        }
        break;
      case 'rpc': {
        // The same query surface the headless JSON-RPC server exposes, run
        // against this worker's own timeline, so the Agent tab shows what an
        // agent would actually get back rather than a second implementation.
        let response: unknown;
        try {
          response = handleRpc(live.rpcContext(graphConnected()), data.request);
        } catch (e) {
          response = {
            jsonrpc: '2.0',
            id: data.request?.id ?? null,
            error: {code: -32603, message: String(e)}
          };
        }
        // Posted even when undefined -- a notification has no response, and a
        // caller waiting on this id still has to be released.
        ctx.postMessage({type: 'rpc', id: data.id, response});
        break;
      }
      case 'mode':
        if (['PAUSED', 'LIVE_STREAMING', 'REPLAY_PLAYING'].includes(data.mode))
          coordinator.mode = data.mode;
        break;
      case 'seek':
        coordinator.seek(BigInt(data.timestamp_ns));
        break;
      case 'step':
        coordinator.step(BigInt(data.dt_ns));
        break;
      case 'export': {
        // First retained frame per dictionary as keyframe, subsequent frames
        // on the same dictionary as bit-exact delta updates so the log decodes
        // standalone while staying compact.
        const backing = coordinator.timeline.lazyBacking();
        const out = backing !== null ?
            exportRawLogBuffer(backing.rawBytes, backing.dropPrefix) :
            exportLogBuffer(coordinator.timeline.frames, live.history.dictionaries);
        ctx.postMessage({type: 'export', buffer: out.buffer}, [out.buffer]);
        break;
      }
      case 'import': {
        const bytes = new Uint8Array(data.buffer);
        if (bytes.length > 256 * 1024 * 1024)
          throw Error('Log exceeds 256 MiB');
        checkExportFormat(bytes);
        // Decode directly into transferable columnar slabs and a lazy worker
        // timeline backing. Commit only after the entire log validates.
        const decoded = decodeColumnarLog(bytes, STORE_CAPACITY);
        close();
        reset();
        const imported = Timeline.fromLazyBacking(decoded.backing, STORE_CAPACITY);
        live.replaceHistory(imported, decoded.dictionaries);
        coordinator = new Coordinator(imported);
        coordinator.seek(BigInt(imported.bounds()?.start ?? '0'));
        status = 'Replay log loaded';
        connection = 'replay';
        pendingFrames = [];
        needsReset = false;
        updates.push({type: 'columnar', batch: decoded.batch}, decoded.transfer);
        updates.push({type: 'alerts', latch: decoded.alertLatch});
        break;
      }
    }
  } catch (e) {
    status = String(e);
  }
};
setInterval(() => {
  const now = performance.now();
  if (demo) {
    let n = 0;
    while (now >= nextDemo && n++ < 10) {
      ingest(demoPacket(sequence++), now);
      nextDemo += 20;
    }
    // The bridge refreshes the graph four times a second; matching that keeps
    // the demo's rate columns populated instead of permanently unmeasured.
    if (now >= nextDemoSystem) {
      ingestSystem(demoSystemGraph(sequence));
      nextDemoSystem = now + 250;
    }
  }
  live.history.flush(now);
  flushPendingPieces(now);
  // The pieces are kept as far back as the timeline is.
  const bounds = coordinator.timeline.bounds();
  if (bounds) piecesHistory.trim(BigInt(bounds.start));
  // The session manifest is re-read once a second while connected: it is a
  // live document, and the launcher replaces it atomically as nodes restart.
  if (manifestBase !== null && connection === 'live' && now >= nextManifestPoll) {
    nextManifestPoll = now + 1000;
    void fetchManifest(manifestBase, openGeneration, fetchAbort?.signal);
  }
  if (manifestBase !== null && connection === 'live' && sawSimTelemetry &&
      simScene.status === 'absent' && !simSceneInFlight &&
      simSceneRetries < 3 && nextSimSceneRetry > 0 && now >= nextSimSceneRetry) {
    simSceneRetries++;
    nextSimSceneRetry = simSceneRetries < 3 ? now + 1000 : 0;
    void fetchSimScene(manifestBase, openGeneration, fetchAbort?.signal);
  }
  const tickDt = Number.isFinite(now - lastTick) ?
      Math.max(0, Math.round((now - lastTick) * 1e6)) : 0;
  coordinator.tick(BigInt(tickDt));
  lastTick = now;
  syncPieces();
  // A graph goes stale with time or a dropped socket, not only with a new
  // document, so its freshness is re-judged every tick and posted on change.
  if (systemStale(now) !== postedSystemStale) postSystem();
  postFrames();
  postPlayback(now);
  updates.flush();
}, 4);
