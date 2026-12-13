// Shared fake review server, injected clock, binary series encoder, and
// fixture constants for Studio's recorded-session tests.

import {
  RecordedSource,
  type ReviewClock
} from '../src/data/recorded';
import type {
  FetchLike,
  ReviewBounds,
  ReviewGap,
  ReviewTimeline
} from '../src/data/review';
import type {ChannelInfo} from '../src/data/types';

export const SERVER = 'http://review.test';
export const START = 1_000_000_000n;
export const END = 11_000_000_000n;  // a 10 s session
// The server's series limits, as its bounds.json reports them
// (review_golden.test.ts pins them against the golden response).
export const MAX_SERIES_VALUES = 262_144;
export const MAX_SERIES_CHANNELS = 256;
export const BOUNDS: ReviewBounds = {
  start_ns: START.toString(), end_ns: END.toString(), origin_wall_ns: '0',
  max_series_values: MAX_SERIES_VALUES, max_series_channels: MAX_SERIES_CHANNELS, gaps: []
};

export type Column = {t: number[]; min: number[]; max: number[]; last: number[]; count: number[]};

// The wire layout, written field by field: u32 channels, u32 buckets, then
// per channel f64 t_ns[], f64 min[], f64 max[], f64 last[], u32 count[].
export function seriesBuffer(columns: Column[]): ArrayBuffer {
  const buckets = columns[0]?.t.length ?? 0;
  const view = new DataView(new ArrayBuffer(8 + columns.length * buckets * 36));
  view.setUint32(0, columns.length, true);
  view.setUint32(4, buckets, true);
  let at = 8;
  for (const c of columns) {
    for (const column of [c.t, c.min, c.max, c.last])
      for (const v of column) view.setFloat64((at += 8) - 8, v, true);
    for (const v of c.count) view.setUint32((at += 4) - 4, v, true);
  }
  return view.buffer;
}

export type Call = {url: URL; aborted: boolean; respond(response: Response): void};

// A review server that answers nothing until the test says so, unless
// `answer` returns a response for the URL.
export function fakeServer(answer: (url: URL) => Response|undefined = () => undefined) {
  const calls: Call[] = [];
  const fetchFn: FetchLike = (url, init) => new Promise((resolve, reject) => {
    const call: Call = {url: new URL(url), aborted: false, respond: resolve};
    calls.push(call);
    init?.signal?.addEventListener('abort', () => {
      call.aborted = true;
      reject(new DOMException('aborted', 'AbortError'));
    });
    const response = answer(call.url);
    if (response) resolve(response);
  });
  const of = (path: string) => calls.filter(c => c.url.pathname.endsWith(path));
  return {fetchFn, calls, of};
}

export const json = (body: unknown, status = 200) =>
    new Response(JSON.stringify(body), {status});

// A snapshot whose every channel was sampled at the requested time.
export const echoSnapshot = (url: URL) => url.pathname.endsWith('/snapshot') ?
    json({t_ns: url.searchParams.get('t_ns'), channels: {}}) : undefined;

export function fakeClock() {
  let now = 0;
  const ticks = new Set<() => void>();
  const clock: ReviewClock = {
    now: () => now,
    every(tick) {
      ticks.add(tick);
      return () => ticks.delete(tick);
    }
  };
  return {
    clock,
    ticking: () => ticks.size,
    advance(ms: number) {
      now += ms;
      for (const tick of [...ticks]) tick();
    }
  };
}

export const info = (name: string): ChannelInfo => ({name, unit: '', labels: []});

export function source(server: ReturnType<typeof fakeServer>, channels: ChannelInfo[] = [],
                       clock = fakeClock().clock) {
  return new RecordedSource(SERVER, 's1', channels, BOUNDS, server.fetchFn, clock);
}

export const gap = (over: Partial<ReviewGap> = {}): ReviewGap => ({
  process: 'bridge', start_ns: '3500000000', end_ns: '4500000000', records: 120,
  dispatches: 30, sends: 40, closed_at_flush: false, ...over
});

export const SAMPLE_TIMELINE: ReviewTimeline = {
  hardware_not_decoded: false,
  modes: [
    {start_ns: (START + 0n).toString(), end_ns: (START + 2_000_000_000n).toString(),
     mode: 'disabled', fms: false},
    {start_ns: (START + 2_000_000_000n).toString(), end_ns: (START + 5_000_000_000n).toString(),
     mode: 'auto', fms: true},
    {start_ns: (START + 5_000_000_000n).toString(), end_ns: (START + 8_000_000_000n).toString(),
     mode: 'teleop', fms: true},
    {start_ns: (START + 8_000_000_000n).toString(), end_ns: END.toString(),
     mode: 'estop', fms: false}
  ],
  modes_dropped: 0,
  alerts: [
    {channel: 'hw/status/alert_error_link_lost', level: 'error',
     start_ns: (START + 1_000_000_000n).toString(),
     end_ns: (START + 3_000_000_000n).toString()},
    {channel: 'hw/status/alert_error_link_lost', level: 'error',
     start_ns: (START + 6_000_000_000n).toString(),
     end_ns: END.toString()},
    {channel: 'shooter/status/alert_warning_temp_high', level: 'warning',
     start_ns: (START + 4_000_000_000n).toString(),
     end_ns: (START + 5_000_000_000n).toString()}
  ],
  alerts_dropped: 0,
  runs: [
    {node: 'shooter', start_ns: START.toString(),
     end_ns: (START + 6_000_000_000n).toString(), reason: 'crash'},
    {node: 'shooter', start_ns: (START + 7_000_000_000n).toString(),
     end_ns: null, reason: 'running'}
  ],
  runs_dropped: 0
};
