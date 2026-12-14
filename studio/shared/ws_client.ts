// Shared WebSocket transport, URL normalization, exponential backoff,
// stale-socket guarding, and binary/text frame dispatch helpers shared across
// Studio (`src/worker.ts`, `src/data/live_ingest.ts`, `src/drive/feed.ts`) and
// Studio Auto (`auto/web/src/telemetry_client.ts`).
//
// Zero DOM or Node-only imports so every helper runs identically in browser
// pages, Dedicated Web Workers, and Node.js unit tests.

export const DEFAULT_RECONNECT_MS = 1000;
export const DEFAULT_INITIAL_BACKOFF_MS = 500;
export const DEFAULT_MAX_BACKOFF_MS = 5000;
export const DEFAULT_BACKOFF_FACTOR = 1.8;

export interface WebSocketCloseEvent {
  code?: number;
  reason?: string;
}

export interface WebSocketLike {
  binaryType: string;
  onopen: (() => void) | null;
  onclose: ((ev: WebSocketCloseEvent) => void) | null;
  onerror: (() => void) | null;
  onmessage: ((ev: {data: unknown}) => void) | null;
  close(): void;
}

// Structural minimum required to cleanly detach any browser or mock socket.
export interface DetachableSocket {
  onopen: unknown;
  onclose: unknown;
  onerror: unknown;
  onmessage: unknown;
  close(): void;
}

export type WebSocketFactory = (url: string) => WebSocketLike;

export interface WsTimerApi {
  schedule: (
    fn: () => void,
    delayMs: number,
  ) => ReturnType<typeof setTimeout>;
  cancel: (handle: ReturnType<typeof setTimeout>) => void;
}

export interface WsFrameHandlers {
  onText?: (text: string) => void;
  onBinary?: (bytes: Uint8Array) => void;
  onUnknown?: (data: unknown) => void;
}

export interface ReconnectingWsOptions {
  wsFactory?: WebSocketFactory;
  timers?: WsTimerApi;
  initialBackoffMs?: number;
  maxBackoffMs?: number;
  backoffFactor?: number;
  reconnectOnConstructError?: boolean;
  onConnecting?: (url: string) => void;
  onOpen?: (url: string) => void;
  onText?: (text: string) => void;
  onBinary?: (bytes: Uint8Array) => void;
  onUnknownFrame?: (data: unknown) => void;
  onError?: () => void;
  onClose?: (event: WebSocketCloseEvent) => void;
  onConstructError?: (error: unknown) => void;
}

const DEFAULT_TIMERS: WsTimerApi = {
  // Resolve dynamically through globalThis so test harnesses that replace
  // setTimeout/clearTimeout after module import capture reconnect timers.
  schedule: (fn, delayMs) => globalThis.setTimeout(fn, delayMs),
  cancel: handle => globalThis.clearTimeout(handle),
};

function assertFiniteNonNegative(value: number, label: string): void {
  if (!Number.isFinite(value) || value < 0) {
    throw new RangeError(`${label} must be a finite non-negative number`);
  }
}

// Validates that `raw` is a syntactically valid `ws://` or `wss://` URL.
export function assertWebSocketUrl(raw: string): URL {
  const parsed = new URL(raw);
  if (parsed.protocol !== 'ws:' && parsed.protocol !== 'wss:') {
    throw new Error('Use ws:// or wss://');
  }
  return parsed;
}

// Normalizes a user-supplied bridge host/HTTP/WS target into a `/telemetry`
// WebSocket URL (preserving explicit `ws://` and `wss://` URLs verbatim).
export function normalizeTelemetryWsUrl(target: string): string {
  const trimmed = target.trim();
  if (trimmed.startsWith('ws://') || trimmed.startsWith('wss://')) {
    return trimmed;
  }
  if (trimmed.startsWith('http://')) {
    return `ws://${trimmed.slice('http://'.length).replace(/\/$/, '')}/telemetry`;
  }
  if (trimmed.startsWith('https://')) {
    return `wss://${trimmed.slice('https://'.length).replace(/\/$/, '')}/telemetry`;
  }
  const cleanHost = trimmed.replace(/\/$/, '');
  return cleanHost.includes('/telemetry')
    ? `ws://${cleanHost}`
    : `ws://${cleanHost}/telemetry`;
}

// Computes the next exponential reconnect backoff delay capped at `maxMs`.
// Fail-closed on non-finite or out-of-range parameters.
export function nextReconnectDelayMs(
  currentMs: number,
  maxMs: number,
  factor = DEFAULT_BACKOFF_FACTOR,
): number {
  assertFiniteNonNegative(currentMs, 'currentMs');
  assertFiniteNonNegative(maxMs, 'maxMs');
  if (!Number.isFinite(factor) || factor < 1) {
    throw new RangeError('factor must be a finite number >= 1');
  }
  return Math.min(maxMs, Math.round(currentMs * factor));
}

// Extracts a zero-copy Uint8Array view from binary WebSocket frame payloads.
export function bytesFromWsData(data: unknown): Uint8Array | null {
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (ArrayBuffer.isView(data)) {
    return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
  }
  return null;
}

// Routes one WebSocket message payload to the matching binary/text handler.
export function dispatchWsFrame(
  data: unknown,
  handlers: WsFrameHandlers,
): void {
  if (typeof data === 'string') {
    handlers.onText?.(data);
    return;
  }
  const bytes = bytesFromWsData(data);
  if (bytes !== null) {
    handlers.onBinary?.(bytes);
    return;
  }
  handlers.onUnknown?.(data);
}

// Clears all event handlers on a socket before closing so a superseded or
// explicitly closed socket can never deliver late events or throw.
export function detachWebSocket(
  socket: DetachableSocket | null | undefined,
): void {
  if (!socket) return;
  socket.onopen = null;
  socket.onmessage = null;
  socket.onclose = null;
  socket.onerror = null;
  try {
    socket.close();
  } catch {
    // Ignore close errors on already-closed or errored sockets.
  }
}

// Single-socket auto-reconnecting WebSocket client with stale-socket guarding,
// configurable constant or exponential backoff, and clean timer/socket teardown.
export class ReconnectingWsClient {
  private readonly wsFactory: WebSocketFactory;
  private readonly timers: WsTimerApi;
  private readonly initialBackoffMs: number;
  private readonly maxBackoffMs: number;
  private readonly backoffFactor: number;
  private readonly reconnectOnConstructError: boolean;
  private readonly onConnecting?: (url: string) => void;
  private readonly onOpen?: (url: string) => void;
  private readonly onText?: (text: string) => void;
  private readonly onBinary?: (bytes: Uint8Array) => void;
  private readonly onUnknownFrame?: (data: unknown) => void;
  private readonly onError?: () => void;
  private readonly onClose?: (event: WebSocketCloseEvent) => void;
  private readonly onConstructError?: (error: unknown) => void;

  private socket: WebSocketLike | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private backoffMs: number;
  private wantedOpen = false;
  private currentUrl = '';

  constructor(options: ReconnectingWsOptions = {}) {
    const initialBackoffMs =
      options.initialBackoffMs ?? DEFAULT_INITIAL_BACKOFF_MS;
    const maxBackoffMs = options.maxBackoffMs ?? DEFAULT_MAX_BACKOFF_MS;
    const backoffFactor = options.backoffFactor ?? DEFAULT_BACKOFF_FACTOR;
    assertFiniteNonNegative(initialBackoffMs, 'initialBackoffMs');
    assertFiniteNonNegative(maxBackoffMs, 'maxBackoffMs');
    if (maxBackoffMs < initialBackoffMs) {
      throw new RangeError('maxBackoffMs must be >= initialBackoffMs');
    }
    if (!Number.isFinite(backoffFactor) || backoffFactor < 1) {
      throw new RangeError('backoffFactor must be a finite number >= 1');
    }

    this.wsFactory =
      options.wsFactory ??
      (url => new WebSocket(url) as unknown as WebSocketLike);
    this.timers = options.timers ?? DEFAULT_TIMERS;
    this.initialBackoffMs = initialBackoffMs;
    this.maxBackoffMs = maxBackoffMs;
    this.backoffFactor = backoffFactor;
    this.reconnectOnConstructError = options.reconnectOnConstructError ?? true;
    this.onConnecting = options.onConnecting;
    this.onOpen = options.onOpen;
    this.onText = options.onText;
    this.onBinary = options.onBinary;
    this.onUnknownFrame = options.onUnknownFrame;
    this.onError = options.onError;
    this.onClose = options.onClose;
    this.onConstructError = options.onConstructError;
    this.backoffMs = initialBackoffMs;
  }

  connect(url: string): void {
    this.stopSocketAndTimer();
    this.currentUrl = url;
    this.wantedOpen = true;
    this.backoffMs = this.initialBackoffMs;
    this.openSocket();
  }

  close(): void {
    this.wantedOpen = false;
    this.stopSocketAndTimer();
  }

  isWantedOpen(): boolean {
    return this.wantedOpen;
  }

  private openSocket(): void {
    const url = this.currentUrl;
    let ws: WebSocketLike;
    try {
      ws = this.wsFactory(url);
    } catch (err) {
      this.onConstructError?.(err);
      if (this.wantedOpen && this.reconnectOnConstructError) {
        this.scheduleReconnect();
      }
      return;
    }

    this.socket = ws;
    ws.binaryType = 'arraybuffer';
    this.onConnecting?.(url);

    ws.onopen = () => {
      if (this.socket !== ws) return;
      this.backoffMs = this.initialBackoffMs;
      this.onOpen?.(url);
    };
    ws.onmessage = ev => {
      if (this.socket !== ws) return;
      dispatchWsFrame(ev.data, {
        onText: this.onText,
        onBinary: this.onBinary,
        onUnknown: this.onUnknownFrame,
      });
    };
    ws.onerror = () => {
      if (this.socket !== ws) return;
      this.onError?.();
    };
    ws.onclose = ev => {
      if (this.socket !== ws) return;
      this.socket = null;
      if (!this.wantedOpen) return;
      this.onClose?.(ev ?? {});
      if (this.wantedOpen) {
        this.scheduleReconnect();
      }
    };
  }

  private scheduleReconnect(): void {
    if (!this.wantedOpen) return;
    if (this.reconnectTimer !== null) {
      this.timers.cancel(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    const delayMs = this.backoffMs;
    this.backoffMs = nextReconnectDelayMs(
      this.backoffMs,
      this.maxBackoffMs,
      this.backoffFactor,
    );
    this.reconnectTimer = this.timers.schedule(() => {
      this.reconnectTimer = null;
      if (this.wantedOpen) this.openSocket();
    }, delayMs);
  }

  private stopSocketAndTimer(): void {
    if (this.reconnectTimer !== null) {
      this.timers.cancel(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    if (this.socket) {
      const prev = this.socket;
      this.socket = null;
      detachWebSocket(prev);
    }
  }
}
