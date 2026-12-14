// The driver dashboard's connection to the bridge's /drive feed
// (studio/bridge/README.md "Driver dashboard feed"), as a model with no DOM
// and no timers of its own: the page calls tick(now) on an interval and
// passes `now` (milliseconds, any monotonic origin) to every handler, so
// tests drive it with an injected clock and a fake socket.
//
// It holds (REQ-OPS-36):
//   - One socket at a time. Attempts start every RECONNECT_MS: on any close
//     or error, except close 4000 (`replaced by a newer driver dashboard`),
//     the next attempt starts RECONNECT_MS after the previous one started
//     (at once when that is past), and a connect still pending then is
//     abandoned for the next. After 4000 it stays closed, reports
//     `replaced`, and connects again only on reconnect(), a user action: a
//     page that reconnected by itself would take the slot back from the
//     newer page. An open socket silent for DEAD_AFTER_MS is closed and
//     counts as an error, so a dead network path does not wait for the OS
//     to time the socket out.
//   - Freshness. The telemetry is current while a tick newer than the one
//     held (a sequence_id that advanced, or a new stream) arrived within
//     STALE_MS on this socket, after the first tick it brought. That first
//     tick is the bridge's connect-time keyframe, which repeats the newest
//     tick the bridge holds however old (the producer may have died minutes
//     ago), so it sets the values, shown stale, and never makes them current.
//     The bridge's empty update every 100 ms re-sends the held tick when
//     nothing changed, so a sequence_id that stops means the producer
//     stopped. The page draws at nextChangeAt() (view.ts DrawSchedule), so
//     a value is shown stale STALE_MS after the receipt of its last new
//     tick; with the bridge delivering that tick up to its 100 ms heartbeat
//     late, 400 ms plus the network's delay after the producer's last tick,
//     inside REQ-OPS-36's 500 ms. After suspend() (the page's clock missed a
//     sleep) nothing is current until a new tick.
//   - The failed link, upstream first: dashboard to bridge (no socket, or no
//     message, heartbeat included, for SILENCE_MS: the bridge sends one at
//     least every 100 ms), then telemetry (messages arrive but no new tick),
//     then the hardware bridge (`hw/status` absent: hardware_node publishes
//     nothing), protocol mismatch (`hw/status/alert_error_protocol_mismatch`,
//     checked before link lost so a partial deploy is named instead of a
//     generic lost link) and the RoboRIO link (`hw/status/alert_error_link_lost`).
//     Those only when the feed carries those channels, which the bridge's
//     mask does when /drive/layout.json lists them in `channels` or has
//     `alerts` true (an `alerts` widget); otherwise the OK line states that
//     the RoboRIO link is not judged (and names "no hardware bridge" when the
//     dictionary lacks `/hw/status`). Right after
//     a socket opens the bridge may still be refilling the slot's bucket
//     before the dictionary:
//     for CONNECTING_GRACE_MS that is `connecting`, not a lost link. After
//     the keyframe, a live producer's next tick follows within the update
//     interval or the 100 ms heartbeat; until STALE_MS after the keyframe
//     that is still `connecting`, then stale telemetry.
//   - Robustness. A message that does not decode is counted, and nothing it
//     carries reaches the views. A text message, or a binary one before any
//     value page of the socket decoded and within CONNECTING_GRACE_MS of its
//     opening (a corrupt message before the dictionary), is then ignored. A
//     binary one after the grace with no value page decoded closes the socket
//     as an error (and so does passing the grace with no value page decoded
//     after a binary one failed inside it): the bridge sends the dictionary and
//     a keyframe within the grace, so the feed is one this page cannot read (a
//     page from another bridge version fails every page, the dictionary
//     included) or its dictionary or keyframe was lost. A binary one after a
//     value page decoded closes it too: the updates carry only changes,
//     and a keyframe's first page clears every channel, so a lost page (or
//     a later page of a keyframe or an update whose earlier pages the
//     decoder applied) would leave a value wrong or absent while later
//     ticks read as current; the reconnect brings a whole dictionary and
//     keyframe. Such a close is the feed's fault, not the link's: the status
//     names the telemetry feed until a later socket decodes a value page or
//     stays open past CONNECTING_GRACE_MS with no binary message that fails
//     to decode (one that fails inside the grace closes the socket once the
//     grace ends with no value page decoded), and after
//     DECODE_RETRIES of them in a row (each within DECODE_STREAK_MS of its
//     socket opening) attempts start DECODE_RETRY_MS apart, so a feed that
//     never decodes does not spend the slot's byte budget on a dictionary
//     every second.

import {type Snapshot, splitPages, TelemetryDecoder} from '../core';
import {AlertTracker} from '../data/alerts';
import type {FieldSize} from '../data/manifest';

export const RECONNECT_MS = 1000;
export const STALE_MS = 300;
export const RENDER_MS = 100;
export const SILENCE_MS = 500;
export const CONNECTING_GRACE_MS = 1500;
export const DEAD_AFTER_MS = 2000;
export const DECODE_RETRIES = 3;
export const DECODE_RETRY_MS = 5000;
export const DECODE_STREAK_MS = 10_000;
export const REPLACED_CODE = 4000;
export const LINK_LOST_CHANNEL = 'hw/status/alert_error_link_lost';
export const PROTOCOL_MISMATCH_CHANNEL = 'hw/status/alert_error_protocol_mismatch';
export const STATE_AGE_CHANNEL = 'hw/status/state_age_us';
// The longest history a graph or a field trail can ask for (README: 30 s),
// and a cap on points per channel whatever the update rate.
const HISTORY_S = 30;
const HISTORY_POINTS = 4096;

// The part of a browser WebSocket the model uses; tests pass a fake.
export interface DriveSocket {
  binaryType: string;
  onopen: (() => void)|null;
  onmessage: ((event: {data: unknown}) => void)|null;
  onclose: ((event: {code: number; reason: string}) => void)|null;
  onerror: (() => void)|null;
  close(): void;
}
export type SocketFactory = (url: string) => DriveSocket;

export const DRIVE_HEALTH_RECORDER_FAILED = 1 << 0;
export const DRIVE_HEALTH_LOG_GAP = 1 << 1;
export const DRIVE_HEALTH_LOG_CAPPED = 1 << 2;
export const DRIVE_HEALTH_ENDPOINT_MISMATCH = 1 << 3;
export const DRIVE_HEALTH_REALTIME_REFUSED = 1 << 4;
export const DRIVE_HEALTH_DELIVERY_LOSS = 1 << 5;
export const DRIVE_HEALTH_CRASH_LOOP = 1 << 6;

export type SummaryNode = {
  name: string;
  alive: boolean;
  critical: boolean;
  restarts: number;
  quarantined: boolean;
  drives: string|null;
  outputs_held: boolean;
  health_flags: number;
};
// talos.drive.summary (README): `registry` false means `alive` and `drives`
// are unknown, `supervised` false that `restarts` and `quarantined` are.
export type DriveSummary = {
  session: string;
  supervised: boolean;
  registry: boolean;
  nodes: SummaryNode[];
  omitted: number;
  launch_refused?: boolean;
  refusal_reason?: string;
};

export type Connection = 'connecting'|'open'|'waiting'|'replaced';
export type LayoutReloadReason = 'reconnect'|'session'|'dictionary';
export type Link =
    'ok'|'connecting'|'bridge'|'telemetry'|'hardware'|'protocol'|'roborio'|'replaced'|'refused';
// `undecodable`: the line names a feed the page could not decode.
export type LinkStatus = {link: Link; text: string; undecodable?: true};

// What /drive/layout.json says the feed carries: its named `channels`, and
// with `alerts` every alert channel of the dictionary.
export type Carried = {channels: readonly string[]; alerts: boolean};

export type Point = {t_s: number; v: number};

export type Counters = {
  connects: number;
  malformed_binary: number;
  malformed_text: number;
  ignored_text: number;
};

const seconds = (ms: number) => (ms / 1000).toFixed(1) + ' s';

const MAX_SUMMARY_NODES = 256;
const MAX_HEALTH_FLAGS = 0xFFFFFFFF;

export function parseSummary(v: unknown): DriveSummary|null {
  if (typeof v !== 'object' || v === null) return null;
  const s = v as Record<string, unknown>;
  if (typeof s.registry !== 'boolean' || typeof s.supervised !== 'boolean' ||
      !Array.isArray(s.nodes) || s.nodes.length > MAX_SUMMARY_NODES)
    return null;
  const nodes: SummaryNode[] = [];
  for (const n of s.nodes) {
    if (typeof n !== 'object' || n === null) return null;
    const node = n as Record<string, unknown>;
    if (typeof node.name !== 'string') return null;
    const rawFlags = node.health_flags;
    const healthFlags = typeof rawFlags === 'number' &&
        Number.isInteger(rawFlags) && rawFlags >= 0 &&
        rawFlags <= MAX_HEALTH_FLAGS ? rawFlags : 0;
    nodes.push({
      name: node.name,
      alive: node.alive === true,
      critical: node.critical !== false,
      restarts: typeof node.restarts === 'number' && Number.isFinite(node.restarts) ?
          node.restarts : 0,
      quarantined: node.quarantined === true,
      drives: typeof node.drives === 'string' ? node.drives : null,
      outputs_held: node.outputs_held === true,
      health_flags: healthFlags
    });
  }
  const summary: DriveSummary = {
    session: typeof s.session === 'string' ? s.session : '',
    supervised: s.supervised,
    registry: s.registry,
    nodes,
    omitted: typeof s.omitted === 'number' && Number.isSafeInteger(s.omitted) && s.omitted > 0 ?
        s.omitted : 0
  };
  if (s.launch_refused === true) {
    summary.launch_refused = true;
    if (typeof s.refusal_reason === 'string') summary.refusal_reason = s.refusal_reason;
  }
  return summary;
}

function bytesOf(data: unknown): Uint8Array|null {
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (ArrayBuffer.isView(data))
    return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
  return null;
}

export class DriveModel {
  connection: Connection = 'waiting';
  // The newest tick held, kept across reconnects so the page shows the last
  // values (stale) rather than nothing.
  latest: Snapshot|null = null;
  summary: DriveSummary|null = null;
  // The session manifest's field (robot.toml's [field], REQ-DEV-51), which
  // the page reads from the bridge's /manifest.json; null when the config
  // sets none or the bridge serves no manifest, and the field widget then
  // draws no outline.
  field: FieldSize|null = null;
  readonly alerts = new AlertTracker();
  readonly counters: Counters =
      {connects: 0, malformed_binary: 0, malformed_text: 0, ignored_text: 0};

  private socket: DriveSocket|null = null;
  private decoder = new TelemetryDecoder();
  private everOpened = false;
  private firstAttemptAt = 0;  // the page's first connect
  private attemptAt = 0;     // when the current socket was created
  private openedAt = 0;      // when it opened
  private nextAttemptAt = 0; // while waiting
  private lastMessageAt = 0; // any message on the current socket
  // A tick newer than the held one, on this socket after its keyframe.
  private lastTickAt: number|null = null;
  private summaryThisSocket = false;
  private tickThisSocket = false;  // the connect-time keyframe arrived
  private keyframeAt = 0;
  private suspended = false;  // see suspend()
  private valuesThisSocket = false;  // a value page of this socket decoded
  // The page's own closes for a decode failure, in a row: the streak that
  // backs attempts off to DECODE_RETRY_MS. A close by the bridge or a
  // failure of the link ends it; so does a decode close more than
  // DECODE_STREAK_MS after its socket opened, which starts a new streak of
  // one. While it is above 0 the status line names the undecodable feed on
  // the current socket while no value page has decoded on it and either it
  // has been open at most CONNECTING_GRACE_MS (the dictionary and keyframe's
  // bound) or a binary message on it failed to decode (undecodableThisSocket:
  // one inside the grace carries the line across it until tick() or the next
  // undecodable message closes the socket). Otherwise the line judges that
  // socket like any other, while the streak itself carries on to the next
  // decode close.
  private decodeFailures = 0;
  private undecodableThisSocket = false;  // a binary message of this socket failed to decode
  private tracked: Set<string>;
  private carried: Carried;
  private readonly histories = new Map<string, Point[]>();

  // Called when the bridge may be serving a new /drive/layout.json: on a
  // WebSocket reconnect (including after a failed initial attempt), or when a
  // new session or telemetry dictionary/stream appears mid-connection.
  onLayoutCheck: ((reason: LayoutReloadReason) => void)|null = null;
  // Called when the active socket closes or fails (including close 4000), so
  // any in-flight layout reload or retry timer can be cancelled.
  onDisconnect: (() => void)|null = null;

  // `tracked`: the channels whose history a graph or a field trail draws;
  // `carried`: what the layout says the feed carries.
  constructor(private readonly url: string,
              private readonly openSocket: SocketFactory,
              tracked: Iterable<string> = [],
              carried: Carried = {channels: [], alerts: false}) {
    this.tracked = new Set(tracked);
    this.carried = carried;
  }

  // Updates the layout's tracked history channels and carried-channel mask
  // after /drive/layout.json reloads, preserving held telemetry, summary,
  // connection state and latched alerts.
  setLayout(tracked: Iterable<string>, carried: Carried) {
    const next = new Set(tracked);
    this.tracked = next;
    this.carried = carried;
    for (const channel of this.histories.keys()) {
      if (!next.has(channel)) this.histories.delete(channel);
    }
    if (this.latest) {
      const t_s = Number(BigInt(this.latest.timestamp_ns) / 1000n) / 1e6;
      for (const channel of next) {
        if (this.histories.has(channel)) continue;
        const v = this.latest.channels[channel];
        if (v !== undefined) this.histories.set(channel, [{t_s, v}]);
      }
    }
  }

  // Whether the feed carries `name` in `s`'s dictionary, so its absence is
  // a fact about its topic rather than about the mask.
  private carries(s: Snapshot, name: string): boolean {
    if (s.units[name] === undefined) return false;
    return this.carried.channels.includes(name) ||
        (this.carried.alerts && s.alerts?.[name] !== undefined);
  }

  // Opens the first socket.
  start(now: number) {
    if (this.connection === 'waiting' && !this.socket) this.connect(now);
  }

  // A user action (the "reconnect" button): the only way out of `replaced`.
  reconnect(now: number) {
    if (this.connection === 'replaced' || this.connection === 'waiting')
      this.connect(now);
  }

  tick(now: number) {
    if (this.connection === 'connecting' && now - this.attemptAt >= RECONNECT_MS) {
      this.fail();  // abandoned for the next attempt, due now
    } else if (this.connection === 'open' &&
               now - this.lastMessageAt >= DEAD_AFTER_MS) {
      this.fail();
    } else if (this.connection === 'open' && this.undecodableThisSocket &&
               !this.valuesThisSocket && now - this.openedAt > CONNECTING_GRACE_MS) {
      this.fail(now, true);
    }
    if (this.connection === 'waiting' && now >= this.nextAttemptAt) this.connect(now);
  }

  // Whether the values held are current: a new tick within STALE_MS on an
  // open socket.
  fresh(now: number): boolean {
    return this.connection === 'open' && this.lastTickAt !== null && !this.suspended &&
        now - this.lastTickAt <= STALE_MS &&
        now - this.lastMessageAt <= SILENCE_MS;
  }

  // Whether the summary was sent on this socket, which is still heard.
  summaryFresh(now: number): boolean {
    return this.connection === 'open' && this.summaryThisSocket && !this.suspended &&
        now - this.lastMessageAt <= SILENCE_MS;
  }

  // The earliest time from `now` at which fresh() or summaryFresh() turns
  // false by time alone, or null when nothing held is current; the page
  // draws then.
  nextChangeAt(now: number): number|null {
    if (this.connection !== 'open' || this.suspended) return null;
    const deadlines = [this.lastMessageAt + SILENCE_MS];
    if (this.lastTickAt !== null) deadlines.push(this.lastTickAt + STALE_MS);
    const ahead = deadlines.filter(t => t >= now);
    return ahead.length ? Math.min(...ahead) : null;
  }

  // The page's clock may have missed time (performance.now() standing still
  // across a sleep): nothing held reads current until a new tick.
  suspend() {
    this.suspended = true;
  }

  history(channel: string): readonly Point[] {
    return this.histories.get(channel) ?? [];
  }

  // The one status line: which link failed, upstream first.
  status(now: number): LinkStatus {
    const undecodable = {link: 'telemetry' as const, undecodable: true as const,
                         text: 'Telemetry feed could not be decoded: reload the page'};
    switch (this.connection) {
      case 'replaced':
        return {link: 'replaced',
                text: 'Replaced by another dashboard: press Reconnect to take the slot back'};
      case 'waiting':
        if (this.decodeFailures > 0) return undecodable;
        return {link: 'bridge', text: 'Dashboard to bridge link down: reconnecting'};
      case 'connecting':
        if (this.decodeFailures > 0) return undecodable;
        if (!this.everOpened && now - this.firstAttemptAt < CONNECTING_GRACE_MS)
          return {link: 'connecting', text: 'Connecting to the robot'};
        return {link: 'bridge', text: 'Dashboard to bridge link down: reconnecting'};
      case 'open':
        break;
    }
    if (now - this.lastMessageAt > SILENCE_MS)
      return {link: 'bridge', text: 'Dashboard to bridge link: nothing heard for ' +
                                    seconds(now - this.lastMessageAt)};
    if (this.summaryThisSocket && this.summary?.launch_refused) {
      const reason = this.summary.refusal_reason?.trim();
      return {
        link: 'refused',
        text: reason || 'Robot launch refused; check launcher logs and redeploy'
      };
    }
    if (this.suspended)
      return {link: 'telemetry', text: 'Telemetry stale: the page missed time (laptop asleep), ' +
                                       'waiting for a new tick'};
    if (this.decodeFailures > 0 && !this.valuesThisSocket &&
        (now - this.openedAt <= CONNECTING_GRACE_MS || this.undecodableThisSocket))
      return undecodable;
    if (!this.tickThisSocket) {
      if (now - this.openedAt <= CONNECTING_GRACE_MS)
        return {link: 'connecting', text: 'Connected, waiting for telemetry'};
      return {link: 'telemetry',
              text: 'Telemetry stale: bridge connected, no telemetry for ' +
                  seconds(now - this.openedAt)};
    }
    if (this.lastTickAt === null) {
      if (now - this.keyframeAt <= STALE_MS)
        return {link: 'connecting', text: 'Connected, waiting for a new tick'};
      return {link: 'telemetry', text: 'Telemetry stale: no new tick in ' +
                                       seconds(now - this.keyframeAt) + ' since connecting'};
    }
    if (now - this.lastTickAt > STALE_MS)
      return {link: 'telemetry',
              text: 'Telemetry stale: no new tick for ' + seconds(now - this.lastTickAt)};
    const s = this.latest;
    if (s && this.carries(s, PROTOCOL_MISMATCH_CHANNEL)) {
      const mismatch = s.channels[PROTOCOL_MISMATCH_CHANNEL];
      if (mismatch !== undefined && !Number.isNaN(mismatch) && mismatch !== 0) {
        return {
          link: 'protocol',
          text: 'RoboRIO and main processor protocol versions differ; redeploy both'
        };
      }
    }
    if (s && this.carries(s, LINK_LOST_CHANNEL)) {
      const lost = s.channels[LINK_LOST_CHANNEL];
      // No sample of /hw/status: the process that failed is the hardware
      // bridge on the main processor, not the link it reports.
      if (lost === undefined)
        return {link: 'hardware', text: 'Hardware bridge not publishing: no hardware status'};
      if (lost !== 0) return {link: 'roborio', text: 'RoboRIO link lost'};
      return {link: 'ok', text: 'Connected: telemetry current'};
    }
    const noHardwareBridge = !s || s.units[LINK_LOST_CHANNEL] === undefined;
    return {
      link: 'ok',
      text: noHardwareBridge ?
          'Connected: telemetry current (RoboRIO link not judged: no hardware bridge)' :
          'Connected: telemetry current (RoboRIO link not judged)'
    };
  }

  private connect(now: number) {
    this.detach();
    this.decoder.reset();
    this.tickThisSocket = false;
    this.valuesThisSocket = false;
    this.undecodableThisSocket = false;
    this.summaryThisSocket = false;
    this.lastTickAt = null;
    this.suspended = false;  // nothing of the new socket is current before a new tick
    this.connection = 'connecting';
    if (this.counters.connects === 0) this.firstAttemptAt = now;
    this.attemptAt = now;
    this.counters.connects++;
    let socket: DriveSocket;
    try {
      socket = this.openSocket(this.url);
    } catch {
      this.wait();
      return;
    }
    this.socket = socket;
    socket.binaryType = 'arraybuffer';
    // The handlers take their time from the clock the page installs; a
    // fake socket in a test calls them through deliver*().
    socket.onopen = () => this.onOpen(this.clock());
    socket.onmessage = event => this.onMessage(event.data, this.clock());
    socket.onclose = event => this.onClose(event.code);
    socket.onerror = () => this.fail();
  }

  // The time handlers use; the page sets it to performance.now, a test to
  // its own clock.
  clock: () => number = () => 0;

  private onOpen(now: number) {
    const isReconnect = this.everOpened || this.counters.connects > 1;
    this.connection = 'open';
    this.everOpened = true;
    this.openedAt = now;
    this.lastMessageAt = now;
    if (isReconnect) this.onLayoutCheck?.('reconnect');
  }

  private onMessage(data: unknown, now: number) {
    if (this.connection !== 'open') return;
    this.lastMessageAt = now;
    if (typeof data === 'string') {
      this.onText(data, now);
      return;
    }
    const bytes = bytesOf(data);
    if (!bytes) {
      this.counters.malformed_binary++;
      return;
    }
    const snapshots: Snapshot[] = [];
    try {
      // Page by page, to know whether a value page applied before a failure
      // (a completed snapshot or a staged multi-page value update, never a
      // repeated dictionary page).
      for (const page of splitPages(bytes)) {
        const decoded = this.decoder.decodeAll(page);
        snapshots.push(...decoded);
        if (decoded.length > 0 || this.decoder.hasPendingValues())
          this.valuesThisSocket = true;
      }
    } catch {
      this.counters.malformed_binary++;
      this.undecodableThisSocket = true;
      if (this.valuesThisSocket || now - this.openedAt > CONNECTING_GRACE_MS) this.fail(now, true);
      return;
    }
    for (const s of snapshots) this.onSnapshot(s, now);
  }

  private onText(text: string, now: number) {
    let message: unknown;
    try {
      message = JSON.parse(text);
    } catch {
      this.counters.malformed_text++;
      return;
    }
    const kind = typeof message === 'object' && message !== null ?
        (message as {kind?: unknown}).kind : undefined;
    if (kind === 'talos.drive.heartbeat') return;
    if (kind === 'talos.drive.summary') {
      const summary = parseSummary(message);
      if (!summary) {
        this.counters.malformed_text++;
        return;
      }
      const prev = this.summary;
      const sameSocket = this.summaryThisSocket;
      this.summary = summary;
      this.summaryThisSocket = true;
      if (sameSocket && prev !== null &&
          (prev.session !== summary.session ||
           Boolean(prev.launch_refused) !== Boolean(summary.launch_refused))) {
        this.onLayoutCheck?.('session');
      }
      return;
    }
    if (typeof kind === 'string') this.counters.ignored_text++;
    else this.counters.malformed_text++;
  }

  private onSnapshot(s: Snapshot, now: number) {
    const held = this.latest;
    const sameSocket = this.tickThisSocket;
    const olderSameStream = held !== null && s.stream_id === held.stream_id &&
        BigInt(s.sequence_id) < BigInt(held.sequence_id);
    // Ignore out-of-order (decreasing sequence_id) frames on the same socket
    // and stream: rolling `latest` backward would let a subsequent heartbeat
    // repeat of `held` falsely look newer and refresh fresh().
    if (sameSocket && olderSameStream) {
      return;
    }
    const newer = held === null || s.stream_id !== held.stream_id ||
        BigInt(s.sequence_id) > BigInt(held.sequence_id);
    const dictChanged = sameSocket && held !== null &&
        (s.stream_id !== held.stream_id || s.dictionary_id !== held.dictionary_id);
    const keyframe = !this.tickThisSocket;
    if (!olderSameStream) this.latest = s;
    if (keyframe) {
      this.tickThisSocket = true;
      this.keyframeAt = now;
    }
    if (newer) {
      this.alerts.push(s);
      this.record(s);
      // The connect-time keyframe is as old as the bridge's newest tick, which
      // the page cannot tell: only a tick after it on this socket is current.
      if (!keyframe) {
        this.lastTickAt = now;
        this.suspended = false;
      }
    }
    if (dictChanged) this.onLayoutCheck?.('dictionary');
  }

  private record(s: Snapshot) {
    const t_s = Number(BigInt(s.timestamp_ns) / 1000n) / 1e6;
    for (const channel of this.tracked) {
      let points = this.histories.get(channel);
      if (!points) this.histories.set(channel, points = []);
      // A stream restart can move the clock back: start the trace over.
      if (points.length && t_s < points[points.length - 1].t_s) points.length = 0;
      points.push({t_s, v: s.channels[channel] ?? NaN});
      let drop = 0;
      while (drop < points.length && t_s - points[drop].t_s > HISTORY_S) drop++;
      drop = Math.max(drop, points.length - HISTORY_POINTS);
      if (drop > 0) points.splice(0, drop);
    }
  }

  private onClose(code: number) {
    this.detach();
    this.decodeFailures = 0;
    if (code === REPLACED_CODE) {
      this.connection = 'replaced';
      this.onDisconnect?.();
      return;
    }
    this.wait();
    this.onDisconnect?.();
  }

  // Closes the socket as an error; `decode`: the page's own close, for a
  // message it could not decode (the feed's fault, not the link's).
  private fail(now = 0, decode = false) {
    this.detach();
    if (!decode) this.decodeFailures = 0;
    else if (this.connection === 'open' && now - this.openedAt > DECODE_STREAK_MS) this.decodeFailures = 1;
    else this.decodeFailures++;
    this.wait();
    this.onDisconnect?.();
  }

  // The next attempt starts RECONNECT_MS after this one started: attempts
  // keep a 1 s rhythm however long a connect hangs or a socket stayed open.
  // After DECODE_RETRIES decode failures in a row, DECODE_RETRY_MS.
  private wait() {
    this.connection = 'waiting';
    this.nextAttemptAt = this.attemptAt +
        (this.decodeFailures >= DECODE_RETRIES ? DECODE_RETRY_MS : RECONNECT_MS);
  }

  // Drops the current socket, so nothing it does later reaches the model and
  // at most one socket is ever open.
  private detach() {
    const socket = this.socket;
    if (!socket) return;
    this.socket = null;
    socket.onopen = socket.onmessage = socket.onclose = socket.onerror = null;
    try {
      socket.close();
    } catch {
      // already closed
    }
  }
}
