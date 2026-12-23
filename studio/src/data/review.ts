// The review server's API (`studio_review`, studio/review, default
// http://127.0.0.1:5805, or the page's own origin when it served Studio):
// parsers for its JSON documents and the decoder of its binary series. The
// shapes are pinned by studio/review/testdata/golden (tests/review_golden). Every parser is strict and throws a `ReviewError` naming
// what is wrong, so a malformed payload becomes an error state in the
// RecordedSource rather than a crash in a panel.
//
// 64-bit nanosecond values follow the bridge's convention: a decimal string
// (data/types.ts), with an integer JSON number also accepted.

import {AlertLevel} from '../generated/talos/telemetry/alert-level';
import {ChannelKind} from '../generated/talos/telemetry/channel-kind';
import {MAX_DECLARED_BYTES, parseDeclaredGraph, type DeclaredGraph} from '../system';
import {fetchSimSceneFromUrl, isAbortError, readBoundedText} from './http';
import {MAX_MANIFEST_BYTES, parseManifest, type SessionManifest} from './manifest';
import type {SimSceneState} from './sim_scene';
import type {ChannelInfo} from './types';
import {bool as checkBool, nonNegInt as checkNonNegInt, record as checkRecord} from './validate';

export const DEFAULT_REVIEW_URL = 'http://127.0.0.1:5805';
export const REVIEW_SERVER_STORAGE_KEY = 'talos-studio-review-server';

export class ReviewError extends Error {}

// Validates and normalizes a user-entered or configured studio_review base URL.
// Strips trailing slashes and accidental `/review` or `/review/sessions.json`
// suffixes. Never guesses the telemetry host (REQ-OPS-41).
export function normalizeReviewServerUrl(input: string): string {
  const trimmed = input.trim();
  if (!trimmed)
    throw new ReviewError('Enter a review server URL (for example http://127.0.0.1:5805).');
  let parsed: URL;
  try {
    parsed = new URL(trimmed);
  } catch {
    throw new ReviewError(`Invalid review server URL: ${trimmed}`);
  }
  if (parsed.protocol !== 'http:' && parsed.protocol !== 'https:')
    throw new ReviewError('Review server URL must use http:// or https://.');
  let pathname = parsed.pathname.replace(/\/+$/, '');
  pathname = pathname.replace(/\/review(?:\/sessions\.json)?$/i, '');
  return `${parsed.origin}${pathname}`;
}

export function isLoopbackUrl(url: string): boolean {
  try {
    const host = new URL(url).hostname.toLowerCase();
    return host === '127.0.0.1' || host === 'localhost' || host === '::1' || host === '[::1]';
  } catch {
    return false;
  }
}

// Resolves initial review server selection: explicit query parameter (`?review=...`),
// then remembered successful server in storage, else the local loopback default.
// Never derives a review server from the telemetry host.
export function resolveInitialReviewServer(options?: {
  search?: string;
  storage?: Pick<Storage, 'getItem'>|null;
}): string {
  const search = options?.search ?? (typeof location !== 'undefined' ? location.search : '');
  if (search) {
    try {
      const param = new URLSearchParams(search).get('review');
      if (param) return normalizeReviewServerUrl(param);
    } catch {
      // Ignore malformed query parameter and fall back to saved/default.
    }
  }
  const storage = options && 'storage' in options ? options.storage :
      (typeof localStorage !== 'undefined' ? localStorage : null);
  try {
    const saved = storage?.getItem(REVIEW_SERVER_STORAGE_KEY);
    if (saved) return normalizeReviewServerUrl(saved);
  } catch {
    // Storage blocked or malformed value: fall back to default.
  }
  return DEFAULT_REVIEW_URL;
}

export function saveReviewServer(
    server: string,
    storage: Pick<Storage, 'setItem'>|null =
        typeof localStorage !== 'undefined' ? localStorage : null): void {
  try {
    storage?.setItem(REVIEW_SERVER_STORAGE_KEY, normalizeReviewServerUrl(server));
  } catch {
    // Private window or invalid URL: keep working without throwing.
  }
}

// Formats a user-actionable error when listing or opening from a review server,
// explaining the loopback default when Studio is opened from a remote host.
export function describeReviewError(
    error: unknown, server: string,
    pageOrigin: string = typeof location !== 'undefined' ? location.origin : ''): string {
  const raw = errorMessage(error);
  const looksUnreachable = /failed to fetch|networkerror|load failed|fetch failed|econnrefused/i.test(raw);
  if (looksUnreachable) {
    const remotePage = /^https?:\/\//.test(pageOrigin) && !isLoopbackUrl(pageOrigin);
    if (isLoopbackUrl(server) && remotePage) {
      return `Could not reach review server at ${server}. Loopback (${DEFAULT_REVIEW_URL}) points to this computer, not the remote Studio host — start studio_review locally or enter a reachable review server URL.`;
    }
    return `Could not reach review server at ${server}. Verify studio_review is running and reachable, or enter another review server URL.`;
  }
  return raw;
}

const fail = (what: string): never => {
  throw new ReviewError(what);
};

// `fetch` as Studio calls it; tests pass a fake.
export type FetchLike = (url: string, init?: {signal?: AbortSignal}) => Promise<Response>;

export type ReviewSession = {
  id: string;
  start_wall_ns: string;
  end_wall_ns: string;
  class: string;
  files: {path: string; bytes: number}[];
};

// Event-time bounds of a session, and the wall time its clock's origin maps
// to (see wallTimeNs).
// The session's bounds, and the server's series limits (studio/review/review.h
// kMaxSeriesValues, kMaxSeriesChannels): a series request asks for at most
// max_series_values channels x points over at most max_series_channels.
// hardware_not_decoded: the server's one-line reason it serves no hardware
// channel of this session (REQ-OPS-51), absent when it serves them. It is
// text from the server's files, shown as text, never as markup.
export type ReviewBounds = {start_ns: string; end_ns: string; origin_wall_ns: string;
                            max_series_values: number; max_series_channels: number;
                            hardware_not_decoded?: string; gaps: ReviewGap[];
                            pose_topic?: string};

// A stretch where a process's event log dropped records (a GAP record,
// REQ-OPS-41): its first lost event time and the time capture resumed, what
// was lost, and whether the stop, not resumed capture, closed it.
export type ReviewGap = {process: string; start_ns: string; end_ns: string;
                         records: number; dispatches: number; sends: number;
                         closed_at_flush: boolean};

export type ReviewSample = {value: number; exact?: string; sample_ns: string};
export type ReviewSnapshot = {t_ns: string; channels: Map<string, ReviewSample>};

// GET /review/<id>/timeline.json (studio/review/review.h): Driver Station
// mode transitions (empty when hardware_not_decoded is true), alert intervals
// across every alert channel, and node runs mapped from manifest.json.
export type TimelineMode = 'disabled'|'teleop'|'auto'|'test'|'estop';
export type ReviewModeInterval = {
  start_ns: string;
  end_ns: string;
  mode: TimelineMode;
  fms: boolean;
};
export type TimelineAlertLevel = 'error'|'warning'|'info';
export type ReviewAlertInterval = {
  channel: string;
  level: TimelineAlertLevel;
  start_ns: string;
  end_ns: string;
  // True when still active at session end; false when cleared by a false
  // sample (even on exact bounds.end_ns). Absent only from older servers.
  active_at_end?: boolean;
};
export type ReviewRunInterval = {
  node: string;
  start_ns: string;
  end_ns: string|null;
  reason: string;
};
export type ReviewTimeline = {
  hardware_not_decoded: boolean;
  modes: ReviewModeInterval[];
  modes_dropped: number;
  alerts: ReviewAlertInterval[];
  alerts_dropped: number;
  runs: ReviewRunInterval[];
  runs_dropped: number;
};

// One channel's decimated columns, index-aligned: `count[i]` samples fell in
// bucket i, which spans min[i]..max[i] and ends at last[i], published at
// t_ns[i] (NaN when empty). Every channel shares the bucket edges, not the
// times: each channel's t_ns is its own last sample's.
export type SeriesColumns = {
  t_ns: Float64Array;
  min: Float64Array;
  max: Float64Array;
  last: Float64Array;
  count: Uint32Array;
};
export type SeriesBuckets = {buckets: number; channels: SeriesColumns[]};

const record = (value: unknown, what: string): Record<string, unknown> =>
    checkRecord(value, what, fail);

const bool = (source: Record<string, unknown>, key: string, where: string): boolean =>
    checkBool(source, key, fail, `${where}.${key}`);

const nonNegInt = (value: unknown, where: string): number =>
    checkNonNegInt(value, where, fail);

// Review responses carry uncapped strings and arrays with `${where}.${key}`
// error paths (unlike validate.ts's boundedString/list for untrusted live
// frames), so str stays local while record/bool/nonNegInt share validate.ts.
function str(source: Record<string, unknown>, key: string, where: string): string {
  const value = source[key];
  if (typeof value !== 'string') fail(`${where}.${key} must be a string`);
  return value as string;
}

const MAX_U64 = 18446744073709551615n;

export function u64(value: unknown, where: string): string {
  if (typeof value === 'string' && /^\d{1,20}$/.test(value)) {
    const parsed = BigInt(value);
    if (parsed <= MAX_U64) return parsed.toString();
  }
  if (typeof value === 'number' && Number.isFinite(value) &&
      Number.isInteger(value) && value >= 0 && value <= 18446744073709551615) {
    const parsed = BigInt(value);
    if (parsed <= MAX_U64) return parsed.toString();
  }
  return fail(`${where} must be a non-negative integer`);
}

export function parseJson(text: string, what: string): unknown {
  try {
    return JSON.parse(text);
  } catch {
    return fail(`${what} is not JSON`);
  }
}

export function parseSessions(raw: unknown): ReviewSession[] {
  if (!Array.isArray(raw)) fail('sessions.json must be an array');
  return (raw as unknown[]).map((entry, i) => {
    const where = `sessions[${i}]`;
    const source = record(entry, where);
    const files = source.files;
    if (!Array.isArray(files)) fail(`${where}.files must be an array`);
    return {
      id: typeof source.id === 'number' ? u64(source.id, `${where}.id`) :
                                          str(source, 'id', where),
      start_wall_ns: u64(source.start_wall_ns, `${where}.start_wall_ns`),
      end_wall_ns: u64(source.end_wall_ns, `${where}.end_wall_ns`),
      class: str(source, 'class', where),
      files: (files as unknown[]).map((file, j) => {
        const f = record(file, `${where}.files[${j}]`);
        const bytes = f.bytes;
        if (typeof bytes !== 'number' || !Number.isInteger(bytes) || bytes < 0)
          fail(`${where}.files[${j}].bytes must be a non-negative integer`);
        return {path: str(f, 'path', `${where}.files[${j}]`), bytes: bytes as number};
      })
    };
  });
}

// An alert level as JSON names it, as "kind" names a kind: "info",
// "warning" or "error"; "none" or no field is no alert.
const ALERT_LEVELS: Record<string, AlertLevel> = {
  none: AlertLevel.None, info: AlertLevel.Info, warning: AlertLevel.Warning,
  error: AlertLevel.Error
};

// The wire types as JSON names them (bridge/json_format.h). An unknown or
// missing name leaves the kind unsaid.
const CHANNEL_KINDS: Record<string, ChannelKind> = {
  double: ChannelKind.Double, int: ChannelKind.Int, uint: ChannelKind.UInt,
  bool: ChannelKind.Bool
};

// The bridge's /channels.json shape, plus the optional "alert" level the
// review server adds.
export function parseChannels(raw: unknown): ChannelInfo[] {
  const source = record(raw, 'channels.json');
  const channels = source.channels;
  if (!Array.isArray(channels)) fail('channels.json channels must be an array');
  return (channels as unknown[]).map((entry, i) => {
    const where = `channels[${i}]`;
    const c = record(entry, where);
    const labels = c.labels ?? [];
    if (!Array.isArray(labels) || labels.some(l => typeof l !== 'string'))
      fail(`${where}.labels must be an array of strings`);
    const alertName = c.alert ?? 'none';
    const alert = typeof alertName === 'string' && Object.hasOwn(ALERT_LEVELS, alertName) ?
        ALERT_LEVELS[alertName] : fail(`${where}.alert must be none, info, warning or error`);
    const kind = typeof c.kind === 'string' && Object.hasOwn(CHANNEL_KINDS, c.kind) ?
        CHANNEL_KINDS[c.kind] : undefined;
    return {
      name: str(c, 'name', where),
      unit: str(c, 'unit', where),
      labels: labels as string[],
      ...(alert !== AlertLevel.None ? {alert} : {}),
      ...(kind !== undefined ? {kind} : {})
    };
  });
}

function limit(value: unknown, where: string): number {
  if (typeof value !== 'number' || !Number.isSafeInteger(value) || value < 1)
    fail(`${where} must be a positive integer`);
  return value as number;
}

export function parseBounds(raw: unknown): ReviewBounds {
  const source = record(raw, 'bounds.json');
  const bounds = {
    start_ns: u64(source.start_ns, 'bounds.start_ns'),
    end_ns: u64(source.end_ns, 'bounds.end_ns'),
    origin_wall_ns: u64(source.origin_wall_ns, 'bounds.origin_wall_ns'),
    max_series_values: limit(source.max_series_values, 'bounds.max_series_values'),
    max_series_channels: limit(source.max_series_channels, 'bounds.max_series_channels')
  };
  const reason = source.hardware_not_decoded ?? null;
  if (reason !== null && typeof reason !== 'string')
    fail('bounds.hardware_not_decoded must be a string or null');
  const poseTopic = source.pose_topic ?? null;
  if (poseTopic !== null && typeof poseTopic !== 'string')
    fail('bounds.pose_topic must be a string or null');
  if (BigInt(bounds.end_ns) < BigInt(bounds.start_ns))
    fail('bounds.end_ns is before bounds.start_ns');
  const out: ReviewBounds = {...bounds, gaps: parseGaps(source.gaps)};
  if (typeof reason === 'string') out.hardware_not_decoded = reason;
  if (typeof poseTopic === 'string' && poseTopic.length > 0) out.pose_topic = poseTopic;
  return out;
}

// bounds.json gaps: absent (a server from before GAP records) is none, and a
// malformed entry is dropped rather than losing the session it annotates.
function parseGaps(raw: unknown): ReviewGap[] {
  if (!Array.isArray(raw)) return [];
  const out: ReviewGap[] = [];
  for (const entry of raw) {
    try {
      const g = record(entry, 'gap');
      const gap: ReviewGap = {
        process: str(g, 'process', 'gap'),
        start_ns: u64(g.start_ns, 'gap.start_ns'),
        end_ns: u64(g.end_ns, 'gap.end_ns'),
        records: nonNegInt(g.records, 'gap.records'),
        dispatches: nonNegInt(g.dispatches, 'gap.dispatches'),
        sends: nonNegInt(g.sends, 'gap.sends'),
        closed_at_flush: bool(g, 'closed_at_flush', 'gap')
      };
      if (BigInt(gap.end_ns) < BigInt(gap.start_ns)) fail('gap.end_ns is before gap.start_ns');
      out.push(gap);
    } catch (error) {
      if (!(error instanceof ReviewError)) throw error;
    }
  }
  return out;
}

// A sample as the bridge writes one: a number; "NaN", "Infinity" or
// "-Infinity"; or a decimal string for an integer past 2^53. Null is a
// channel with no reading, and is left out.
function sampleValue(value: unknown, where: string): {value: number; exact?: string}|null {
  if (value === null) return null;
  if (typeof value === 'number') return {value};
  if (value === 'NaN') return {value: NaN};
  if (value === 'Infinity') return {value: Infinity};
  if (value === '-Infinity') return {value: -Infinity};
  if (typeof value === 'string' && /^-?\d{1,20}$/.test(value))
    return {value: Number(value), exact: BigInt(value).toString()};
  return fail(`${where} must be a number`);
}

export function parseSnapshot(raw: unknown): ReviewSnapshot {
  const source = record(raw, 'snapshot');
  const channels = record(source.channels, 'snapshot.channels');
  const out = new Map<string, ReviewSample>();
  for (const [name, entry] of Object.entries(channels)) {
    const where = `snapshot.channels[${JSON.stringify(name)}]`;
    const c = record(entry, where);
    const sample = sampleValue(c.value, `${where}.value`);
    if (!sample) continue;
    out.set(name, {...sample, sample_ns: u64(c.sample_ns, `${where}.sample_ns`)});
  }
  return {t_ns: u64(source.t_ns, 'snapshot.t_ns'), channels: out};
}

const TIMELINE_MODES: ReadonlySet<string> =
    new Set(['disabled', 'teleop', 'auto', 'test', 'estop']);
const TIMELINE_ALERT_LEVELS: ReadonlySet<string> =
    new Set(['error', 'warning', 'info']);

export function parseTimeline(raw: unknown): ReviewTimeline {
  const source = record(raw, 'timeline.json');
  const hardware_not_decoded = bool(source, 'hardware_not_decoded', 'timeline');
  if (!Array.isArray(source.modes)) fail('timeline.modes must be an array');
  if (!Array.isArray(source.alerts)) fail('timeline.alerts must be an array');
  if (!Array.isArray(source.runs)) fail('timeline.runs must be an array');
  const modes: ReviewModeInterval[] = (source.modes as unknown[]).map((entry, i) => {
    const where = `timeline.modes[${i}]`;
    const m = record(entry, where);
    const start_ns = u64(m.start_ns, `${where}.start_ns`);
    const end_ns = u64(m.end_ns, `${where}.end_ns`);
    if (BigInt(end_ns) < BigInt(start_ns)) fail(`${where}.end_ns is before start_ns`);
    const mode = str(m, 'mode', where);
    if (!TIMELINE_MODES.has(mode))
      fail(`${where}.mode must be disabled, teleop, auto, test or estop`);
    return {start_ns, end_ns, mode: mode as TimelineMode, fms: bool(m, 'fms', where)};
  });
  const alerts: ReviewAlertInterval[] = (source.alerts as unknown[]).map((entry, i) => {
    const where = `timeline.alerts[${i}]`;
    const a = record(entry, where);
    const start_ns = u64(a.start_ns, `${where}.start_ns`);
    const end_ns = u64(a.end_ns, `${where}.end_ns`);
    if (BigInt(end_ns) < BigInt(start_ns)) fail(`${where}.end_ns is before start_ns`);
    const level = str(a, 'level', where);
    if (!TIMELINE_ALERT_LEVELS.has(level))
      fail(`${where}.level must be error, warning or info`);
    const activeAtEnd = a.active_at_end;
    if (activeAtEnd !== undefined && typeof activeAtEnd !== 'boolean')
      fail(`${where}.active_at_end must be a boolean`);
    return {
      channel: str(a, 'channel', where),
      level: level as TimelineAlertLevel,
      start_ns,
      end_ns,
      ...(typeof activeAtEnd === 'boolean' ? {active_at_end: activeAtEnd} : {})
    };
  });
  const runs: ReviewRunInterval[] = (source.runs as unknown[]).map((entry, i) => {
    const where = `timeline.runs[${i}]`;
    const r = record(entry, where);
    const start_ns = u64(r.start_ns, `${where}.start_ns`);
    const end_ns = r.end_ns === null ? null : u64(r.end_ns, `${where}.end_ns`);
    if (end_ns !== null && BigInt(end_ns) < BigInt(start_ns))
      fail(`${where}.end_ns is before start_ns`);
    return {
      node: str(r, 'node', where),
      start_ns,
      end_ns,
      reason: str(r, 'reason', where)
    };
  });
  return {
    hardware_not_decoded,
    modes,
    modes_dropped: nonNegInt(source.modes_dropped, 'timeline.modes_dropped'),
    alerts,
    alerts_dropped: nonNegInt(source.alerts_dropped, 'timeline.alerts_dropped'),
    runs,
    runs_dropped: nonNegInt(source.runs_dropped, 'timeline.runs_dropped')
  };
}

// GET /review/<id>/series: little-endian u32 channels, u32 buckets, then per
// channel f64 t_ns[buckets], f64 min[], f64 max[], f64 last[], u32 count[].
// `expected` is the number of channels requested; the response must carry
// exactly that many, in request order, and not one byte more or less.
export function decodeSeries(buffer: ArrayBuffer, expected: number): SeriesBuckets {
  if (!Number.isInteger(expected) || expected < 0)
    fail(`series: invalid expected channel count ${expected}`);
  const view = new DataView(buffer);
  if (buffer.byteLength < 8) fail('series: truncated header');
  const channels = view.getUint32(0, true), buckets = view.getUint32(4, true);
  if (channels !== expected)
    fail(`series: ${channels} channels, expected ${expected}`);
  if (channels === 0 && buckets !== 0)
    fail(`series: 0 channels cannot carry ${buckets} buckets`);
  if (BigInt(buffer.byteLength) !== 8n + BigInt(channels) * BigInt(buckets) * 36n)
    fail(`series: ${buffer.byteLength} bytes for ${channels} channels of ${buckets} buckets`);
  const out: SeriesColumns[] = [];
  let at = 8;
  const f64 = () => {
    const column = new Float64Array(buckets);
    for (let i = 0; i < buckets; i++, at += 8) column[i] = view.getFloat64(at, true);
    return column;
  };
  for (let c = 0; c < channels; c++) {
    const t_ns = f64(), min = f64(), max = f64(), last = f64();
    const count = new Uint32Array(buckets);
    for (let i = 0; i < buckets; i++, at += 4) count[i] = view.getUint32(at, true);
    out.push({t_ns, min, max, last, count});
  }
  return {buckets, channels: out};
}

// The wall time of an event time: the session clock's origin plus the event
// time.
export function wallTimeNs(bounds: ReviewBounds, t_ns: string): bigint {
  return BigInt(bounds.origin_wall_ns) + BigInt(t_ns);
}

const base = (url: string) => url.replace(/\/+$/, '');

export function reviewUrl(server: string, ...path: string[]): string {
  return [base(server), 'review', ...path.map(encodeURIComponent)].join('/');
}

async function get(fetchFn: FetchLike, url: string, signal?: AbortSignal): Promise<Response> {
  let response: Response;
  try {
    response = await fetchFn(url, signal ? {signal} : undefined);
  } catch (e) {
    if (isAbort(e)) throw e;
    return fail(`${url}: ${e instanceof Error ? e.message : String(e)}`);
  }
  if (!response.ok) fail(`${url}: HTTP ${response.status}`);
  return response;
}

export async function getJson(fetchFn: FetchLike, url: string,
                              signal?: AbortSignal): Promise<unknown> {
  const response = await get(fetchFn, url, signal);
  return parseJson(await response.text(), url);
}

export async function getBytes(fetchFn: FetchLike, url: string,
                               signal?: AbortSignal): Promise<ArrayBuffer> {
  return (await get(fetchFn, url, signal)).arrayBuffer();
}

export function isAbort(e: unknown): boolean {
  return isAbortError(e);
}

export function errorMessage(e: unknown): string {
  return e instanceof Error ? e.message : String(e);
}

export async function listSessions(server: string, fetchFn: FetchLike): Promise<ReviewSession[]> {
  return parseSessions(await getJson(fetchFn, reviewUrl(server, 'sessions.json')));
}

export async function fetchTimeline(server: string, id: string, fetchFn: FetchLike,
                                    signal?: AbortSignal): Promise<ReviewTimeline> {
  return parseTimeline(await getJson(fetchFn, reviewUrl(server, id, 'timeline.json'), signal));
}

// Fetches /review/<id>/declared.json (the session's graph.json verbatim).
// Returns null when absent (HTTP 404); throws ReviewError on transport,
// non-404 HTTP, or parse failures.
export async function fetchDeclared(server: string, id: string, fetchFn: FetchLike,
                                    signal?: AbortSignal): Promise<DeclaredGraph|null> {
  const url = reviewUrl(server, id, 'declared.json');
  let response: Response;
  try {
    response = await fetchFn(url, signal ? {signal} : undefined);
  } catch (e) {
    if (isAbort(e)) throw e;
    return fail(`${url}: ${errorMessage(e)}`);
  }
  if (response.status === 404) return null;
  if (!response.ok) fail(`${url}: HTTP ${response.status}`);
  try {
    const text = await readBoundedText(
        response, MAX_DECLARED_BYTES, 'declared graph', {signal});
    return parseDeclaredGraph(text);
  } catch (e) {
    if (isAbort(e)) throw e;
    return fail(`${url}: ${errorMessage(e)}`);
  }
}

// Fetches /review/<id>/manifest.json (the session's manifest.json verbatim).
// Returns {manifest: null, error: ''} when absent (HTTP 404); on non-404 HTTP
// or parse failure returns {manifest: null, error} so opening a session does
// not fail and the Session panel can report the reason (matching live
// /manifest.json).
export async function fetchManifest(
    server: string, id: string, fetchFn: FetchLike,
    signal?: AbortSignal): Promise<{manifest: SessionManifest|null; error: string}> {
  const url = reviewUrl(server, id, 'manifest.json');
  let response: Response;
  try {
    response = await fetchFn(url, signal ? {signal} : undefined);
  } catch (e) {
    if (isAbort(e)) throw e;
    return {manifest: null, error: `${url}: ${errorMessage(e)}`};
  }
  if (response.status === 404) return {manifest: null, error: ''};
  if (!response.ok) return {manifest: null, error: `${url}: HTTP ${response.status}`};
  try {
    const text = await readBoundedText(
        response, MAX_MANIFEST_BYTES, 'session manifest', {signal});
    return {manifest: parseManifest(text), error: ''};
  } catch (e) {
    if (isAbort(e)) throw e;
    return {manifest: null, error: errorMessage(e)};
  }
}

// Fetches /review/<id>/sim/scene.json (the session's sim_scene.json verbatim,
// REQ-DEV-56). Distinguishes 404 (absent), 413 (> 256 KiB), and HTTP/parse
// errors honestly without throwing so RecordedSource stays inspectable.
export async function fetchSimScene(
    server: string, id: string, fetchFn: FetchLike,
    signal?: AbortSignal): Promise<SimSceneState> {
  const url = reviewUrl(server, id, 'sim', 'scene.json');
  return fetchSimSceneFromUrl(url, {
    fetchFn,
    signal,
    formatHttpError: status => `${url}: HTTP ${status}`,
    formatNetworkError: e => `${url}: ${errorMessage(e)}`
  });
}

// `origin` when the page was served by a review server (studio_review serves
// Studio itself), found by asking that origin for its session list; null for
// any other server (the live bridge answers 404, a dev server its index
// page), or when the origin is not http(s).
export async function detectReviewServer(origin: string,
                                         fetchFn: FetchLike): Promise<string|null> {
  if (!/^https?:\/\//.test(origin)) return null;
  try {
    await listSessions(origin, fetchFn);
    return origin;
  } catch {
    return null;
  }
}
