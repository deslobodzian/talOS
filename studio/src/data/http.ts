// Bounded HTTP fetch utilities and bridge URL derivation shared across Studio's
// worker, recorded review client, and headless agent (REQ-DEV-56, REQ-OPS-23).
//
// Zero Node-only imports (uses Web Streams + TextEncoder/TextDecoder) so the
// same streaming byte-cap enforcement runs identically in browser Web Workers
// and Node.js.

import {MAX_SIM_SCENE_BYTES, parseSimScene, type SimSceneState} from './sim_scene';

const SIM_SCENE_TOO_LARGE_ERROR = 'Sim scene exceeds 256 KiB limit';

export class PayloadTooLargeError extends Error {
  constructor(readonly label: string, readonly maxBytes: number, message?: string) {
    super(message ?? `Invalid ${label}: document too large`);
    this.name = 'PayloadTooLargeError';
  }
}

export function isAbortError(e: unknown): boolean {
  return !!e && typeof e === 'object' && (e as {name?: unknown}).name === 'AbortError';
}

function createAbortError(): Error {
  const err = new Error('The operation was aborted');
  err.name = 'AbortError';
  return err;
}

function utf8ByteLength(text: string): number {
  return new TextEncoder().encode(text).byteLength;
}

// Derives an HTTP(S) endpoint URL on the same origin as a bridge WebSocket URL
// (`ws:` -> `http:`, `wss:` -> `https:`), stripping query and hash. Returns
// null when `wsUrl` is not a valid WebSocket URL.
export function bridgeHttpUrl(wsUrl: string, path: string): string|null {
  try {
    const target = new URL(wsUrl);
    if (target.protocol !== 'ws:' && target.protocol !== 'wss:') return null;
    target.protocol = target.protocol === 'wss:' ? 'https:' : 'http:';
    target.pathname = path.startsWith('/') ? path : `/${path}`;
    target.search = '';
    target.hash = '';
    return target.toString();
  } catch {
    return null;
  }
}

export type ReadBoundedTextOptions = {
  signal?: AbortSignal;
  // Optional hook invoked right before throwing PayloadTooLargeError (e.g. to
  // abort an AbortController and tear down the underlying HTTP connection).
  onLimitExceeded?: () => void;
};

// Reads an HTTP response body as UTF-8 text while enforcing a hard `maxBytes`
// byte cap:
// 1. Advisory fast-path check on Content-Length before reading chunks.
// 2. Streaming check via `response.body.getReader()` so chunked or
//    no-Content-Length responses fail closed and cancel immediately past
//    `maxBytes` without buffering an unbounded payload.
// 3. Fallback to `response.text()` with UTF-8 byte-length check for synthetic
//    mock responses lacking `.body`.
export async function readBoundedText(
    response: Response, maxBytes: number, label: string,
    options?: ReadBoundedTextOptions): Promise<string> {
  const signal = options?.signal;
  if (signal?.aborted) {
    void response.body?.cancel().catch(() => {});
    throw createAbortError();
  }

  const rawLength = response.headers?.get?.('content-length');
  if (rawLength !== null && rawLength !== undefined && rawLength.trim() !== '') {
    const declaredBytes = Number(rawLength);
    if (Number.isFinite(declaredBytes) && declaredBytes > maxBytes) {
      void response.body?.cancel().catch(() => {});
      options?.onLimitExceeded?.();
      throw new PayloadTooLargeError(label, maxBytes);
    }
  }

  if (!response.body) {
    const text = await response.text();
    if (signal?.aborted) throw createAbortError();
    if (utf8ByteLength(text) > maxBytes) {
      options?.onLimitExceeded?.();
      throw new PayloadTooLargeError(label, maxBytes);
    }
    return text;
  }

  const reader = response.body.getReader();
  const decoder = new TextDecoder('utf-8');
  let totalBytes = 0;
  let text = '';
  let finished = false;
  try {
    for (;;) {
      const {done, value} = await reader.read();
      if (signal?.aborted) throw createAbortError();
      if (done) {
        finished = true;
        break;
      }
      if (value) {
        totalBytes += value.byteLength;
        if (totalBytes > maxBytes) {
          void reader.cancel().catch(() => {});
          finished = true;
          options?.onLimitExceeded?.();
          throw new PayloadTooLargeError(label, maxBytes);
        }
        text += decoder.decode(value, {stream: true});
      }
    }
  } finally {
    if (!finished) void reader.cancel().catch(() => {});
  }
  return text + decoder.decode();
}

export type FetchSimSceneInit = {
  signal?: AbortSignal;
  cache?: RequestCache;
};

export type FetchSimSceneOptions = {
  fetchFn?: (url: string, init?: FetchSimSceneInit) => Promise<Response>;
  signal?: AbortSignal;
  cache?: RequestCache;
  formatHttpError?: (status: number) => string;
  formatNetworkError?: (error: unknown) => string;
};

// Fetches and parses a static 3D simulation scene JSON from `url` with a hard
// streaming 256 KiB cap (REQ-DEV-56). Distinguishes 404 ('absent'), 413 or
// oversized stream ('too_large'), malformed/HTTP/network failures ('error'),
// and valid 200 ('ready'). Re-throws AbortError so callers ignore cancelled
// fetches cleanly.
export async function fetchSimSceneFromUrl(
    url: string, options?: FetchSimSceneOptions): Promise<SimSceneState> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  const init: FetchSimSceneInit = {};
  if (options?.cache !== undefined) init.cache = options.cache;
  if (options?.signal !== undefined) init.signal = options.signal;
  const formatHttp = options?.formatHttpError ??
      ((status: number) => `Sim scene unavailable: HTTP ${status}`);
  const formatNet = options?.formatNetworkError ??
      (() => 'Sim scene request failed');

  let response: Response;
  try {
    response = await fetchFn(url, Object.keys(init).length > 0 ? init : undefined);
  } catch (e) {
    if (isAbortError(e)) throw e;
    return {scene: null, status: 'error', error: formatNet(e)};
  }

  if (response.status === 404) {
    void response.body?.cancel().catch(() => {});
    return {scene: null, status: 'absent', error: ''};
  }
  if (response.status === 413) {
    void response.body?.cancel().catch(() => {});
    return {scene: null, status: 'too_large', error: SIM_SCENE_TOO_LARGE_ERROR};
  }
  if (!response.ok) {
    void response.body?.cancel().catch(() => {});
    return {scene: null, status: 'error', error: formatHttp(response.status)};
  }

  let text: string;
  try {
    text = await readBoundedText(
        response, MAX_SIM_SCENE_BYTES, 'sim scene', {signal: options?.signal});
  } catch (e) {
    if (isAbortError(e)) throw e;
    if (e instanceof PayloadTooLargeError) {
      return {scene: null, status: 'too_large', error: SIM_SCENE_TOO_LARGE_ERROR};
    }
    return {scene: null, status: 'error', error: formatNet(e)};
  }

  try {
    return {scene: parseSimScene(text), status: 'ready', error: ''};
  } catch (e) {
    return {
      scene: null,
      status: 'error',
      error: e instanceof Error ? e.message : String(e)
    };
  }
}

export type FetchJsonOptions = {
  fetchFn?: (url: string, init?: RequestInit) => Promise<Response>;
  method?: 'GET'|'POST';
  jsonBody?: unknown;
  cache?: RequestCache;
  signal?: AbortSignal;
};

export type FetchJsonResult =
    {ok: true; status: number; body: unknown}|
    {ok: false; status: number; body: unknown; networkError: boolean};

// Performs a JSON HTTP GET or POST with safe non-throwing JSON body decoding
// and uniform network-error classification. Re-throws AbortError so callers
// ignore cancelled requests cleanly.
export async function fetchJsonResult(
    url: string, options?: FetchJsonOptions): Promise<FetchJsonResult> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  const init: RequestInit = {};
  if (options?.jsonBody !== undefined) {
    init.method = options.method ?? 'POST';
    init.headers = {'Content-Type': 'application/json'};
    init.body = JSON.stringify(options.jsonBody);
  } else if (options?.method !== undefined) {
    init.method = options.method;
  }
  if (options?.cache !== undefined) init.cache = options.cache;
  if (options?.signal !== undefined) init.signal = options.signal;

  let response: Response;
  try {
    response = await fetchFn(url, Object.keys(init).length > 0 ? init : undefined);
  } catch (e) {
    if (isAbortError(e)) throw e;
    return {ok: false, status: 0, body: null, networkError: true};
  }

  let body: unknown = null;
  try {
    body = await response.json();
  } catch (e) {
    if (isAbortError(e)) throw e;
    body = null;
  }

  if (!response.ok) {
    return {ok: false, status: response.status, body, networkError: false};
  }
  return {ok: true, status: response.status, body};
}
