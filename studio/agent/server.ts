import {createServer} from 'node:http';
import {pathToFileURL} from 'node:url';
import {WebSocket, WebSocketServer} from 'ws';

import {DEFAULT_RECONNECT_MS, LiveSessionIngest} from '../src/data/live_ingest';
import {isPiecesMessage} from '../src/data/pieces';
import {declaredStatus, MAX_SYSTEM_BYTES} from '../src/system';

import {handleRpc, type RpcContext} from './rpc';

// The most requests one JSON-RPC batch may carry. 64 KiB of text holds
// hundreds of scan_channel_events requests, each a pass over the whole
// retained timeline on the one thread that also ingests telemetry.
export const MAX_BATCH = 16;

// Maximum concurrent local WebSocket RPC clients and outbound buffer before
// inbound frames are dropped without parsing.
export const MAX_WS_CLIENTS = 16;
const MAX_WS_BUFFERED_BYTES = 1024 * 1024;
const DECLARED_FETCH_TIMEOUT_MS = 10_000;

export function startAgent(
    port = Number(process.env.AGENT_PORT ?? 5804),
    upstream = process.env.TELEMETRY_URL ?? 'ws://127.0.0.1:5800/telemetry') {
  // Reject DNS rebinding to loopback as well as browser-originated requests.
  const allowedHost = (host: string|undefined) =>
      !!host && /^(127\.0\.0\.1|localhost)(:\d+)?$/.test(host);

  const live = new LiveSessionIngest();
  let stopped = false;

  const context = (): RpcContext =>
      live.rpcContext(socket?.readyState === WebSocket.OPEN);

  const ingestDeclaredGraph = (text: string) => {
    live.ingestDeclaredGraph(text);
  };

  const fetchDeclaredGraph = async () => {
    await live.fetchDeclaredGraph(upstream, {
      timeoutMs: DECLARED_FETCH_TIMEOUT_MS,
      isStale: () => stopped,
      clearOnNotFound: true,
    });
  };

  const ingestSystemGraph = (text: string) => {
    live.ingestSystemGraph(text, performance.now());
  };

  const parse = (text: string) => {
    try {
      const input: unknown = JSON.parse(text);
      if (Array.isArray(input)) {
        if (!input.length)
          return {
            jsonrpc: '2.0',
            id: null,
            error: {code: -32600, message: 'Empty batch'}
          };
        if (input.length > MAX_BATCH)
          return {
            jsonrpc: '2.0',
            id: null,
            error: {
              code: -32600,
              message: `Batch exceeds ${MAX_BATCH} requests`
            }
          };
        // One context for the whole batch, so every request in it sees the
        // same system state.
        const shared = context();
        const results = input.map(req => handleRpc(shared, req))
                            .filter(value => value !== undefined);
        return results.length ? results : undefined;
      }
      return handleRpc(context(), input);
    } catch {
      return {
        jsonrpc: '2.0',
        id: null,
        error: {code: -32700, message: 'Parse error'}
      };
    }
  };
  const server = createServer((req, res) => {
    // Loopback binding plus Origin rejection prevents browser pages reading
    // local telemetry.
    if ('origin' in req.headers || !allowedHost(req.headers.host)) {
      res.writeHead(403).end();
      return;
    }
    if (req.method === 'GET' && req.url === '/health') {
      res.setHeader('Content-Type', 'application/json');
      const system = live.system;
      const declared = live.declared;
      res.end(JSON.stringify({
        connected: socket?.readyState === WebSocket.OPEN,
        frames: live.history.timeline.frames.length,
        stats: live.history.jitter.stats,
        // Whether the shape of the system is known, separately from whether
        // telemetry is arriving: a node can be publishing frames while the
        // registry is unreadable, and the reverse.
        system: {
          received: live.graphs.received > 0,
          graphs: live.graphs.received,
          deferred: live.graphs.deferred,
          invalid: live.graphs.invalid,
          nodes: system?.nodes.length ?? 0,
          nodes_alive: system?.nodes.filter(node => node.alive).length ?? 0,
          topics: system?.topics.length ?? 0,
          registry_available: system?.registry.available ?? false
        },
        // Reported separately again, and null rather than zero when the bridge
        // was started without --declared: "nobody declared anything" and "no
        // declared graph was offered" are different answers.
        declared: declared ? {
          received: true,
          nodes: declared.nodes.length,
          diagnostics: declared.diagnostics.length,
          registered: declaredStatus(declared, system)?.registered ?? null,
          missing: declaredStatus(declared, system)?.missing.length ?? null
        } :
                             {received: false, error: live.declaredError || null}
      }));
      return;
    }
    if (req.method !== 'POST' || req.url !== '/rpc') {
      res.writeHead(404).end();
      return;
    }
    let size = 0;
    let tooLarge = false;
    const chunks: Buffer[] = [];
    req.on('error', () => {});
    req.on('data', (chunk: Buffer) => {
      if (tooLarge) return;
      size += chunk.length;
      if (size > 65536) {
        tooLarge = true;
        chunks.length = 0;
        if (!res.writableEnded) res.writeHead(413).end();
        req.destroy();
      } else
        chunks.push(chunk);
    });
    req.on('end', () => {
      if (tooLarge || res.writableEnded || req.destroyed) return;
      const response = parse(Buffer.concat(chunks).toString('utf8'));
      res.setHeader('Content-Type', 'application/json');
      res.writeHead(response === undefined ? 204 : 200)
          .end(response === undefined ? undefined : JSON.stringify(response));
    });
  });
  const ws = new WebSocketServer({noServer: true, maxPayload: 65536});
  server.on('upgrade', (req, socket, head) => {
    if (req.url !== '/rpc' || 'origin' in req.headers ||
        !allowedHost(req.headers.host) || ws.clients.size >= MAX_WS_CLIENTS) {
      socket.destroy();
      return;
    }
    ws.handleUpgrade(
        req, socket, head, client => ws.emit('connection', client, req));
  });
  ws.on('connection', client => {
    if (ws.clients.size > MAX_WS_CLIENTS) {
      client.close(1013);
      return;
    }
    client.on('error', () => {
      try { client.close(); } catch {}
    });
    client.on('message', raw => {
      if (client.bufferedAmount >= MAX_WS_BUFFERED_BYTES) return;
      const response = parse(raw.toString());
      if (response !== undefined &&
          client.bufferedAmount < MAX_WS_BUFFERED_BYTES)
        client.send(JSON.stringify(response));
    });
  });
  let socket: WebSocket|undefined;
  let retry: NodeJS.Timeout|undefined;
  function connect() {
    // The upstream carries two message families now. A telemetry frame is at
    // most 16,384 bytes, but a system graph describing every node on every
    // topic is far larger, and a payload cap below it would drop the
    // connection instead of the message. SystemGraphStream enforces the real
    // bound.
    socket = new WebSocket(upstream, {maxPayload: MAX_SYSTEM_BYTES});
    socket.on('message', (raw, binary) => {
      // Binary is telemetry (or the game pieces, by their magic); text is the
      // system graph. The frame type carries the distinction.
      if (!binary) {
        ingestSystemGraph(raw.toString());
        return;
      }
      const bytes = Array.isArray(raw) ? Buffer.concat(raw) :
          raw instanceof ArrayBuffer   ? new Uint8Array(raw) :
                                         raw;
      // The game pieces (REQ-DEV-43) are for the 3D viewport; the agent
      // answers from telemetry and the graph.
      if (isPiecesMessage(bytes)) return;
      live.ingestTelemetry(bytes, performance.now());
    });
    socket.on('open', () => {
      // The bridge answers an open with its graph and then, when it has
      // them, the dictionary and a keyframe of its latest tick, whose age is
      // unknown: the first update on a socket.
      live.onSocketOpen(false);
      // Asked for on every open: the bridge may have started after this
      // process did, and the first attempt would have had nothing to answer it.
      void fetchDeclaredGraph();
    });
    socket.on('error', () => {});
    socket.on('close', () => {
      // A graph from a lost connection would keep reporting its nodes alive;
      // get_system_graph answers "no graph" until the bridge sends a new one.
      live.abortDeclaredFetch();
      live.onSocketClose({clearGraph: true, resetDecoder: true});
      if (!stopped) retry = setTimeout(connect, DEFAULT_RECONNECT_MS);
    });
  }
  const tick = setInterval(() => {
    live.history.flush(performance.now());
  }, 5);
  server.listen(
      port, '127.0.0.1',
      () => console.log(
          `Agent JSON-RPC http://127.0.0.1:${port}/rpc ← ${upstream}`));
  connect();
  const close = () => {
    stopped = true;
    live.abortDeclaredFetch();
    clearInterval(tick);
    clearTimeout(retry);
    socket?.terminate();
    for (const client of ws.clients) client.terminate();
    ws.close();
    server.close();
    server.closeAllConnections();
  };
  return {
    server,
    get timeline() {
      return live.history.timeline;
    },
    close,
    graphs: live.graphs,
    // Exposed so a caller can inject a graph or read the current one without
    // standing up a bridge.
    context,
    ingestSystemGraph,
    ingestDeclaredGraph
  };
}
if (process.argv[1] &&
    import.meta.url === pathToFileURL(process.argv[1]).href) {
  const agent = startAgent();
  process.once('SIGINT', agent.close);
  process.once('SIGTERM', agent.close);
}
