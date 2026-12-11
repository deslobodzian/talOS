import assert from 'node:assert/strict';
import {test} from 'node:test';

import {parseWriteErrorPayload} from '../src/data/disabled_writes';
import {
  bridgeHttpUrl,
  fetchJsonResult,
  fetchSimSceneFromUrl,
  isAbortError,
  PayloadTooLargeError,
  readBoundedText,
} from '../src/data/http';
import {manifestUrl} from '../src/data/manifest';
import {MAX_SIM_SCENE_BYTES, simSceneUrl} from '../src/data/sim_scene';
import {declaredUrl} from '../src/system';

const SMALL_CAP_BYTES = 16;
const CHUNK_SIZE_BYTES = 16 * 1024;
const SIM_SCENE_TOO_LARGE_ERROR = 'Sim scene exceeds 256 KiB limit';

function chunkedStreamResponse(
    chunks: Uint8Array[],
    hooks?: {onPull?: (index: number) => void; onCancel?: () => void},
    init?: ResponseInit): Response {
  let index = 0;
  const stream = new ReadableStream<Uint8Array>({
    pull(controller) {
      hooks?.onPull?.(index);
      if (index < chunks.length) {
        controller.enqueue(chunks[index++]);
      } else {
        controller.close();
      }
    },
    cancel() {
      hooks?.onCancel?.();
    },
  });
  return new Response(stream, init);
}

test('bridgeHttpUrl derives HTTP(S) endpoints and preserves facade exports', () => {
  assert.equal(
      bridgeHttpUrl('ws://127.0.0.1:5800/ws?token=abc#frag', '/declared.json'),
      'http://127.0.0.1:5800/declared.json');
  assert.equal(
      bridgeHttpUrl('wss://robot.local/telemetry?x=1', 'manifest.json'),
      'https://robot.local/manifest.json');
  assert.equal(bridgeHttpUrl('http://127.0.0.1:5800/ws', '/declared.json'), null);
  assert.equal(bridgeHttpUrl('https://127.0.0.1:5800/ws', '/declared.json'), null);
  assert.equal(bridgeHttpUrl('not a url', '/declared.json'), null);

  assert.equal(
      declaredUrl('ws://10.0.42.2:5800/telemetry'),
      'http://10.0.42.2:5800/declared.json');
  assert.equal(
      manifestUrl('ws://10.0.42.2:5800/telemetry'),
      'http://10.0.42.2:5800/manifest.json');
  assert.equal(
      simSceneUrl('wss://10.0.42.2:5800/telemetry'),
      'https://10.0.42.2:5800/sim/scene.json');
});

test('readBoundedText decodes chunked UTF-8 up to exact cap (REQ-DEV-56, REQ-OPS-23)', async () => {
  // Split a 3-byte UTF-8 sequence ("€" = 0xE2 0x82 0xAC) across chunks.
  const full = new TextEncoder().encode('hello € world!');  // 16 bytes
  assert.equal(full.byteLength, SMALL_CAP_BYTES);
  const response = chunkedStreamResponse([
    full.subarray(0, 7),
    full.subarray(7, 9),
    full.subarray(9),
  ]);
  const text = await readBoundedText(response, SMALL_CAP_BYTES, 'fixture');
  assert.equal(text, 'hello € world!');
});

test('readBoundedText rejects Content-Length over cap before pulling chunks', async () => {
  let pulls = 0;
  let cancelled = false;
  let exceeded = false;
  const response = chunkedStreamResponse(
      [new TextEncoder().encode('small')],
      {
        onPull: () => {
          pulls++;
        },
        onCancel: () => {
          cancelled = true;
        },
      },
      {headers: {'content-length': String(SMALL_CAP_BYTES + 1)}});

  await assert.rejects(
      readBoundedText(response, SMALL_CAP_BYTES, 'declared graph', {
        onLimitExceeded: () => {
          exceeded = true;
        },
      }),
      (err: unknown) =>
          err instanceof PayloadTooLargeError &&
          err.message === 'Invalid declared graph: document too large' &&
          err.maxBytes === SMALL_CAP_BYTES);
  assert.equal(pulls, 0);
  assert.equal(cancelled, true);
  assert.equal(exceeded, true);
});

test('readBoundedText aborts chunked no-Content-Length stream over cap without draining', async () => {
  const pulled: number[] = [];
  let cancelled = false;
  let exceeded = false;
  const chunks = [
    new Uint8Array(8).fill(0x61),
    new Uint8Array(9).fill(0x62),  // cumulative 17 > 16 triggers abort
    new Uint8Array(64).fill(0x63),
    new Uint8Array(64).fill(0x64),
  ];
  const response = chunkedStreamResponse(chunks, {
    onPull: i => {
      pulled.push(i);
    },
    onCancel: () => {
      cancelled = true;
    },
  });
  assert.equal(response.headers.get('content-length'), null);

  await assert.rejects(
      readBoundedText(response, SMALL_CAP_BYTES, 'manifest', {
        onLimitExceeded: () => {
          exceeded = true;
        },
      }),
      (err: unknown) =>
          err instanceof PayloadTooLargeError &&
          err.message === 'Invalid manifest: document too large');
  assert.equal(cancelled, true);
  assert.equal(exceeded, true);
  // Must stop before consuming the remaining chunks past the cap.
  assert.ok(pulled.length <= 2, `expected <= 2 pulls, got ${pulled.length}`);
});

test('readBoundedText enforces UTF-8 byte cap on mock Response lacking .body', async () => {
  const okMock = {
    body: null,
    headers: new Headers(),
    text: async () => '1234567890123456',
  } as unknown as Response;
  assert.equal(
      await readBoundedText(okMock, SMALL_CAP_BYTES, 'mock'),
      '1234567890123456');

  // 6 UTF-16 code units ("€€€€€€") = 18 UTF-8 bytes > 16-byte cap.
  let exceeded = false;
  const overMock = {
    body: null,
    headers: new Headers(),
    text: async () => '€€€€€€',
  } as unknown as Response;
  await assert.rejects(
      readBoundedText(overMock, SMALL_CAP_BYTES, 'mock', {
        onLimitExceeded: () => {
          exceeded = true;
        },
      }),
      PayloadTooLargeError);
  assert.equal(exceeded, true);
});

test('readBoundedText respects pre-aborted and mid-stream AbortSignal', async () => {
  const preAborted = new AbortController();
  preAborted.abort();
  let preCancelled = false;
  const preResp = chunkedStreamResponse(
      [new Uint8Array(4)],
      {
        onCancel: () => {
          preCancelled = true;
        },
      });
  await assert.rejects(
      readBoundedText(preResp, SMALL_CAP_BYTES, 'aborted', {signal: preAborted.signal}),
      (err: unknown) => isAbortError(err));
  assert.equal(preCancelled, true);

  const midAbort = new AbortController();
  let midCancelled = false;
  let chunkIndex = 0;
  const midStream = new ReadableStream<Uint8Array>({
    pull(controller) {
      if (chunkIndex++ === 0) {
        controller.enqueue(new Uint8Array(4).fill(0x61));
        midAbort.abort();
      } else {
        controller.enqueue(new Uint8Array(4).fill(0x62));
      }
    },
    cancel() {
      midCancelled = true;
    },
  });
  await assert.rejects(
      readBoundedText(new Response(midStream), SMALL_CAP_BYTES, 'mid', {
        signal: midAbort.signal,
      }),
      (err: unknown) => isAbortError(err));
  assert.equal(midCancelled, true);
});

test('fetchSimSceneFromUrl fails closed on chunked no-Content-Length stream over 256 KiB (REQ-DEV-56)', async () => {
  const totalChunks = Math.ceil(MAX_SIM_SCENE_BYTES / CHUNK_SIZE_BYTES) + 4;
  const chunks = Array.from({length: totalChunks}, () => new Uint8Array(CHUNK_SIZE_BYTES).fill(0x20));
  const pulled: number[] = [];
  let cancelled = false;

  const state = await fetchSimSceneFromUrl('http://127.0.0.1:5800/sim/scene.json', {
    fetchFn: async () =>
      chunkedStreamResponse(chunks, {
        onPull: i => {
          pulled.push(i);
        },
        onCancel: () => {
          cancelled = true;
        },
      }),
  });
  assert.equal(state.status, 'too_large');
  assert.equal(state.scene, null);
  assert.equal(state.error, SIM_SCENE_TOO_LARGE_ERROR);
  assert.equal(cancelled, true);
  assert.ok(
      pulled.length < totalChunks,
      `expected stream abort before draining all ${totalChunks} chunks (pulled ${pulled.length})`);
});

test('fetchSimSceneFromUrl classifies 404, 413, HTTP error, network error, valid, and malformed responses', async () => {
  const absent = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => new Response('', {status: 404}),
  });
  assert.deepEqual(absent, {scene: null, status: 'absent', error: ''});

  const tooLarge = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => new Response('', {status: 413}),
  });
  assert.deepEqual(tooLarge, {
    scene: null,
    status: 'too_large',
    error: SIM_SCENE_TOO_LARGE_ERROR,
  });

  const httpErr = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => new Response('', {status: 503}),
    formatHttpError: status => `Custom HTTP ${status}`,
  });
  assert.deepEqual(httpErr, {scene: null, status: 'error', error: 'Custom HTTP 503'});

  const netErr = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => {
      throw new TypeError('connection refused');
    },
    formatNetworkError: () => 'Offline',
  });
  assert.deepEqual(netErr, {scene: null, status: 'error', error: 'Offline'});

  const abortErr = new Error('cancelled');
  abortErr.name = 'AbortError';
  await assert.rejects(
      fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
        fetchFn: async () => {
          throw abortErr;
        },
      }),
      (err: unknown) => isAbortError(err));

  const validJson = JSON.stringify({
    version: 1,
    field: {length_m: 12.0, width_m: 6.0, geoms: []},
    robot: null,
    cameras: [],
    tags: [],
  });
  const ready = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => new Response(validJson, {status: 200}),
  });
  assert.equal(ready.status, 'ready');
  assert.equal(ready.scene?.field.length_m, 12.0);

  const badJson = await fetchSimSceneFromUrl('http://127.0.0.1/sim/scene.json', {
    fetchFn: async () => new Response('{not json', {status: 200}),
  });
  assert.equal(badJson.status, 'error');
  assert.equal(badJson.scene, null);
  assert.ok(badJson.error.length > 0);
});

test('fetchJsonResult and parseWriteErrorPayload handle GET, JSON POST, non-JSON error, network error, and abort (REQ-SAFE-35, REQ-SAFE-49)', async () => {
  let capturedInit: RequestInit|undefined;
  const okPost = await fetchJsonResult('http://127.0.0.1:5800/api/tuning/apply', {
    jsonBody: {kind: 'param', value: 1.5},
    fetchFn: async (_url, init) => {
      capturedInit = init;
      return new Response(JSON.stringify({ok: true, request_id: 7}), {status: 200});
    },
  });
  assert.equal(capturedInit?.method, 'POST');
  assert.deepEqual(capturedInit?.headers, {'Content-Type': 'application/json'});
  assert.equal(capturedInit?.body, JSON.stringify({kind: 'param', value: 1.5}));
  assert.deepEqual(okPost, {ok: true, status: 200, body: {ok: true, request_id: 7}});

  const gate = {
    allowed: false,
    reason: 'Robot enabled',
    ds_connected: true,
    ds_enabled: true,
    hw_enabled: true,
    hw_fresh: true,
    ds_fresh: true,
  };
  const err409 = await fetchJsonResult('http://127.0.0.1:5800/api/auto/select', {
    cache: 'no-store',
    fetchFn: async () => new Response(
        JSON.stringify({ok: false, error: 'Refused: enabled', disabled_gate: gate}),
        {status: 409}),
  });
  assert.equal(err409.ok, false);
  assert.equal(err409.status, 409);
  assert.equal(err409.networkError, false);
  assert.deepEqual(parseWriteErrorPayload(err409.body), {
    error: 'Refused: enabled',
    gate,
  });

  const nonJsonErr = await fetchJsonResult('http://127.0.0.1:5800/api/tuning', {
    fetchFn: async () => new Response('gateway unavailable', {status: 503}),
  });
  assert.deepEqual(nonJsonErr, {ok: false, status: 503, body: null, networkError: false});
  assert.deepEqual(parseWriteErrorPayload(nonJsonErr.body), {error: '', gate: null});

  const netErr = await fetchJsonResult('http://127.0.0.1:5800/api/tuning', {
    fetchFn: async () => {
      throw new TypeError('connection refused');
    },
  });
  assert.deepEqual(netErr, {ok: false, status: 0, body: null, networkError: true});

  const abortErr = new Error('aborted');
  abortErr.name = 'AbortError';
  await assert.rejects(
      fetchJsonResult('http://127.0.0.1:5800/api/tuning', {
        fetchFn: async () => {
          throw abortErr;
        },
      }),
      (err: unknown) => isAbortError(err));
});
