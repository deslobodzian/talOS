// Shared competition layout fixture, TLM3 page encoders, fake WebSocket,
// injected-clock harness, and fake timer helpers for Studio driver dashboard
// tests.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

import type {FieldSize} from '../src/data/manifest';
import {AlertLevel, ChannelKind, type ChannelSpec, dictionaryId, encodeDictionaryPages, encodeValuePages, rawFromDouble} from '../src/encode';
import {DriveModel, type DriveSocket} from '../src/drive/feed';
import {parseLayout} from '../src/drive/layout';
import {renderDashboard, type Timers} from '../src/drive/view';

export const LAYOUT = parseLayout(JSON.parse(
    readFileSync(new URL('./drive_layout_competition.json', import.meta.url), 'utf8')));

// The session's field for the field widget: one no game has, so a size built
// into the widget cannot pass for it.
export const FIELD: FieldSize = {length_m: 10, width_m: 5};

export const LINK_LOST = 'hw/status/alert_error_link_lost';
export const PROTOCOL_MISMATCH = 'hw/status/alert_error_protocol_mismatch';
export const OWNER_TIMED_OUT = 'hw/status/alert_warning_owner_timed_out';
export const START_POSE_MISMATCH = 'autonomous/status/alert_warning_start_pose_mismatch';
export const TELEOP_DISARMED = 'teleop/status/alert_warning_disarmed';
export const ROUTINES = ['preload', 'none', 'shoot_only', 'taxi'];

// The competition robot's dictionary as far as the feed carries it: every
// layout channel (the link-lost and protocol-mismatch alerts among them: the
// bridge always lists both) plus the /hw/status alert channels the alerts widget adds.
export const LABELS: Record<string, string[]> = {
  'hw/state/driver_station/alliance': ['unknown', 'red', 'blue'],
  'hw/state/driver_station/match_type': ['none', 'practice', 'qualification', 'elimination'],
  'autonomous/state/routine_index': ROUTINES,
  'autonomous/state/phase': ['IDLE', 'DRIVING', 'SHOOTING', 'DONE'],
  'intake/state/inhibit': ['NONE', 'SHOOTER_FULL']
};
export const UINT = new Set(['hw/state/driver_station/match_number', 'hw/state/driver_station/station',
                      ...Object.keys(LABELS)]);
export const DOUBLE = new Set(['hw/state/driver_station/match_time_s', 'hw/status/battery_v',
                        'pose_estimator/state/pose/x_m', 'pose_estimator/state/pose/y_m',
                        'pose_estimator/state/pose/yaw_rad',
                        'shooter/state/flywheel_velocity_rps', 'shooter/state/target_velocity_rps']);
export const unitOf = (name: string) => name.endsWith('_rps') ? 'rps' : name.endsWith('_v') ? 'V' :
    name.endsWith('_s') ? 's' : name.endsWith('_m') ? 'm' : name.endsWith('_rad') ? 'rad' : '';
export const CHANNELS: ChannelSpec[] = [
  ...LAYOUT.channels.filter(name => name !== LINK_LOST && name !== PROTOCOL_MISMATCH).map(name => ({
    name, unit: unitOf(name), labels: LABELS[name],
    kind: DOUBLE.has(name) ? ChannelKind.Double : UINT.has(name) ? ChannelKind.UInt :
                             ChannelKind.Bool
  })),
  {name: LINK_LOST, unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Error},
  {name: PROTOCOL_MISMATCH, unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Error},
  {name: OWNER_TIMED_OUT, unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Warning},
  {name: TELEOP_DISARMED, unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Warning},
  {name: START_POSE_MISMATCH, unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Warning}
];
export const INDEX = new Map(CHANNELS.map((c, i) => [c.name, i]));
export const DICTIONARY_ID = dictionaryId(CHANNELS);
export const header = (seq: number) => ({
  streamId: 7n, sequenceId: BigInt(seq), timestampNs: BigInt(seq) * 50_000_000n,
  dictionaryId: DICTIONARY_ID, channelCount: CHANNELS.length
});
export const POSE = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

// A healthy robot in autonomous, routine "shoot_only".
export const NOMINAL: Record<string, number> = {
  'hw/state/driver_station/connected': 1, 'hw/state/driver_station/enabled': 1,
  'hw/state/driver_station/autonomous': 1, 'hw/state/driver_station/teleop': 0,
  'hw/state/driver_station/test': 0, 'hw/state/driver_station/estop': 0,
  'hw/state/driver_station/fms_attached': 1, 'hw/state/driver_station/alliance': 1,
  'hw/state/driver_station/match_time_s': 12.4, 'hw/state/driver_station/match_number': 12,
  'hw/state/driver_station/match_type': 2, 'hw/state/driver_station/station': 2,
  'hw/status/battery_v': 12.61, 'hw/status/brownout': 0, 'hw/status/health_valid': 1,
  'hw/status/configured': 1, 'hw/status/commissioned': 0,
  'autonomous/state/routine_index': 2, 'autonomous/state/phase': 1,
  'drivetrain/state/modules_valid': 1, 'drivetrain/state/yaw_valid': 1,
  'intake/state/beam_broken': 0, 'intake/state/inhibit': 1,
  'pose_estimator/state/pose/x_m': 3.2, 'pose_estimator/state/pose/y_m': 4.1,
  'pose_estimator/state/pose/yaw_rad': 0.5, 'pose_estimator/state/valid': 1,
  'pose_estimator/state/localized': 1,
  'shooter/state/flywheel_velocity_rps': 52.34, 'shooter/state/target_velocity_rps': 55,
  'shooter/state/at_speed': 0, 'shooter/state/beam_broken': 1,
  [LINK_LOST]: 0, [PROTOCOL_MISMATCH]: 0, [OWNER_TIMED_OUT]: 0
};

// The same with /hw/status not published: its alert channels absent.
export const WITHOUT_HW_STATUS_ALERTS = Object.fromEntries(
    Object.entries(NOMINAL).filter(
        ([name]) => name !== LINK_LOST && name !== PROTOCOL_MISMATCH && name !== OWNER_TIMED_OUT));

export const raw = (name: string, value: number) =>
    CHANNELS[INDEX.get(name)!].kind === ChannelKind.Double ? rawFromDouble(value) : BigInt(value);
// One update's pages: a keyframe of `values` (every other channel absent), or
// a change-only update of them (an empty one is the bridge's heartbeat).
export function update(seq: number, values: Record<string, number>, keyframe: boolean) {
  const samples = Object.entries(values).map(
      ([name, v]) => [INDEX.get(name)!, raw(name, v)] as [number, bigint]);
  return encodeValuePages(header(seq), POSE, keyframe, samples);
}

export class FakeSocket implements DriveSocket {
  binaryType = '';
  onopen: (() => void)|null = null;
  onmessage: ((event: {data: unknown}) => void)|null = null;
  onclose: ((event: {code: number; reason: string}) => void)|null = null;
  onerror: (() => void)|null = null;
  closed = false;
  close() {
    this.closed = true;
  }
  // What the bridge does: each page or text is one WebSocket message.
  send(...messages: (Uint8Array|string)[]) {
    for (const data of messages)
      this.onmessage?.({data: typeof data === 'string' ? data : data.slice().buffer});
  }
}

// A model on a clock the test sets; `sockets` is every socket it opened.
// `carried` is what /drive/layout.json says the feed carries.
export function harness(carried: {channels: readonly string[]; alerts: boolean} = LAYOUT) {
  const sockets: FakeSocket[] = [];
  const tracked = ['shooter/state/flywheel_velocity_rps', 'shooter/state/target_velocity_rps',
                   'pose_estimator/state/pose/x_m', 'pose_estimator/state/pose/y_m'];
  const model = new DriveModel('ws://robot/drive', () => {
    // Never two sockets: every earlier one is closed before a new one opens.
    assert.ok(sockets.every(s => s.closed), 'a second socket opened while one was live');
    const s = new FakeSocket();
    sockets.push(s);
    return s;
  }, tracked, carried);
  const clock = {now: 0};
  model.clock = () => clock.now;
  const at = (ms: number) => {
    clock.now = ms;
    model.tick(ms);
  };
  const socket = () => sockets[sockets.length - 1];
  // Opens a socket at `ms` and receives what the bridge sends on connect: the
  // dictionary and a keyframe of the tick it holds, `seq`.
  const join = (ms: number, values: Record<string, number>, seq: number) => {
    at(ms);
    model.start(ms);
    socket().onopen!();
    socket().send(...encodeDictionaryPages(header(seq), CHANNELS), ...update(seq, values, true));
  };
  // Connects to a live producer at `ms`: the connect-time keyframe of tick
  // `seq - 1`, then an update of tick `seq` (nothing changed), which is what
  // makes the values current.
  const connect = (ms: number, values = NOMINAL, seq = 1) => {
    join(ms, values, seq - 1);
    socket().send(...update(seq, {}, false));
  };
  return {model, sockets, at, socket, join, connect, clock};
}

export const render = (h: ReturnType<typeof harness>) => renderDashboard(LAYOUT, h.model, h.clock.now);
// The HTML of the widget whose heading is `title`.
export function widgetHtml(html: string, title: string): string {
  const start = html.indexOf(`<h2>${title}</h2>`);
  assert.ok(start >= 0, `no widget titled ${title} in ${html}`);
  const open = html.lastIndexOf('<section', start);
  return html.slice(open, html.indexOf('</section>', start));
}

// Timers on a test clock: `run(t)` fires, in order, every timeout due by t.
export function fakeTimers(clock: {now: number; wall: number}) {
  let pending: {at: number; fn: () => void; handle: number}[] = [];
  let next = 0;
  const timers: Timers = {
    now: () => clock.now,
    wall: () => clock.wall,
    setTimeout: (fn, ms) => {
      pending.push({at: clock.now + ms, fn, handle: ++next});
      return next;
    },
    clearTimeout: handle => {
      pending = pending.filter(p => p.handle !== handle);
    }
  };
  const run = (t: number) => {
    for (;;) {
      const due = pending.filter(p => p.at <= t).sort((a, b) => a.at - b.at)[0];
      if (!due) return;
      pending = pending.filter(p => p !== due);
      clock.now = due.at;
      due.fn();
    }
  };
  return {timers, run};
}
