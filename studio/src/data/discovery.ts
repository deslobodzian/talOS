// Groups telemetry channels into the robots that made them: subsystems,
// cameras and estimators. Pure functions over the channel dictionary plus the
// live system graph, so panels and tests can both call them with no worker.
//
// A channel name is `<owner>/<role>/<leaf...>` (telemetry strips the leading
// slash and joins nested fields with slashes). `owner` is the first segment,
// `role` is the second (`state` or `status`). Owners in the reserved set are
// infrastructure, not subsystems, and cameras/estimators are recognised by
// their channel shape rather than by name so Studio stays robot-agnostic.

import type {SystemGraph, SystemSelection} from '../system';
import type {ChannelInfo} from './types';

export type Subsystem = {
  name: string;
  stateChannels: string[];
  statusChannels: string[];
  // The node's talos::Target selection, or null when the graph has no node of
  // this name (or the bridge predates the field).
  selection: SystemSelection|null;
};

export type Camera = {
  name: string;
  stateChannels: string[];
  statusChannels: string[];
};

// `state` is the topic the estimate is on: `<owner>/state`, or one below it
// (`drivetrain/state/pose`) when a node publishes it beside its own state.
export type Estimator = {name: string; state: string; channels: string[]};

const RESERVED = new Set(['hw', 'sim', 'talos', 'pose', 'derived', 'test', 'replay']);

function byOwner(channels: ChannelInfo[]): Map<string, {state: string[]; status: string[]}> {
  const owners = new Map<string, {state: string[]; status: string[]}>();
  for (const c of channels) {
    const slash = c.name.indexOf('/');
    if (slash <= 0) continue;  // no owner
    const owner = c.name.slice(0, slash);
    if (RESERVED.has(owner)) continue;
    const roleEnd = c.name.indexOf('/', slash + 1);
    const role = c.name.slice(slash + 1, roleEnd === -1 ? undefined : roleEnd);
    if (role !== 'state' && role !== 'status') continue;
    let group = owners.get(owner);
    if (!group) {
      group = {state: [], status: []};
      owners.set(owner, group);
    }
    (role === 'state' ? group.state : group.status).push(c.name);
  }
  for (const group of owners.values()) {
    group.state.sort();
    group.status.sort();
  }
  return owners;
}

// A camera is recognised by the PoseObservation shape:
// `<owner>/state/pose/x_m` + `<owner>/state/x_std_m` + `<owner>/state/tag_count`.
export function discoverCameras(channels: ChannelInfo[]): Camera[] {
  const names = new Set(channels.map(c => c.name));
  const out: Camera[] = [];
  for (const [owner, group] of byOwner(channels)) {
    if (names.has(`${owner}/state/pose/x_m`) && names.has(`${owner}/state/x_std_m`) &&
        names.has(`${owner}/state/tag_count`)) {
      out.push({name: owner, stateChannels: group.state, statusChannels: group.status});
    }
  }
  return out.sort((a, b) => a.name < b.name ? -1 : a.name > b.name ? 1 : 0);
}

const ACCEPTED_COUNT = '/observation_accepted_count';

// An estimator is recognised by an `observation_accepted_count` on
// `<owner>/state` or on a topic below it.
export function discoverEstimators(channels: ChannelInfo[]): Estimator[] {
  const out: Estimator[] = [];
  for (const [owner, group] of byOwner(channels)) {
    for (const accepted of group.state) {
      if (!accepted.endsWith(ACCEPTED_COUNT)) continue;
      const state = accepted.slice(0, -ACCEPTED_COUNT.length);
      out.push({
        name: owner, state,
        channels: state === `${owner}/state` ?
            [...group.state, ...group.status].sort() :
            group.state.filter(c => c.startsWith(`${state}/`))
      });
    }
  }
  return out.sort((a, b) => a.state < b.state ? -1 : a.state > b.state ? 1 : 0);
}

export function discoverSubsystems(channels: ChannelInfo[], graph: SystemGraph|null): Subsystem[] {
  const cameras = new Set(discoverCameras(channels).map(c => c.name));
  // A node that also estimates (a drivetrain) is still a subsystem.
  const estimators = new Set(discoverEstimators(channels)
      .filter(e => e.state === `${e.name}/state`).map(e => e.name));
  const out: Subsystem[] = [];
  for (const [owner, group] of byOwner(channels)) {
    if (cameras.has(owner) || estimators.has(owner)) continue;
    const node = graph?.nodes.find(n => n.name === owner);
    out.push({
      name: owner,
      stateChannels: group.state,
      statusChannels: group.status,
      selection: node?.selections[0] ?? null
    });
  }
  return out.sort((a, b) => a.name < b.name ? -1 : a.name > b.name ? 1 : 0);
}

export type EstimateChannels = {
  x: string; y: string; yaw: string; vx: string|null; vy: string|null;
  valid: string;
};

// Resolves Pose2d (and optional velocity) channels under a configured
// `[studio] pose_topic` (e.g. `/alt_odom/state`), or null when absent.
export function discoverPoseTopic(
    dictionary: ChannelInfo[], poseTopic?: string): EstimateChannels|null {
  if (!poseTopic) return null;
  const base = poseTopic.replace(/^\/+/, '').replace(/\/+$/, '');
  if (!base) return null;
  const names = new Set(dictionary.map(c => c.name));
  const prefix = `${base}/`;
  const valid = `${prefix}valid`;
  const preferred = `${prefix}pose/x_m`;
  const candidates = names.has(preferred) ?
      [preferred] :
      dictionary.filter(c => c.name.startsWith(prefix) && c.name.endsWith('/x_m'))
          .map(c => c.name);
  for (const x of candidates) {
    const stem = x.slice(0, -'x_m'.length);
    const y = `${stem}y_m`, yaw = `${stem}yaw_rad`;
    if (names.has(y) && names.has(yaw)) {
      const vx = `${prefix}velocity/vx_mps`;
      const vy = `${prefix}velocity/vy_mps`;
      return {
        x, y, yaw,
        vx: names.has(vx) ? vx : null,
        vy: names.has(vy) ? vy : null,
        valid
      };
    }
  }
  return null;
}

// The estimate pose (and, when present, velocity) channels. Prefers a
// configured `[studio] pose_topic` when present; otherwise discovers the
// estimator by its accepted-observation counter rather than by name, falling
// back to the old `/pose/x_m` suffix rule for recordings whose estimator
// predates that shape (the demo).
export function discoverEstimate(dictionary: ChannelInfo[],
                                 poseTopic?: string): EstimateChannels|null {
  const configured = discoverPoseTopic(dictionary, poseTopic);
  if (configured) return configured;
  const names = new Set(dictionary.map(c => c.name));
  for (const est of discoverEstimators(dictionary)) {
    const x = `${est.state}/pose/x_m`;
    if (!names.has(x)) continue;
    const vx = `${est.state}/velocity/vx_mps`;
    const vy = `${est.state}/velocity/vy_mps`;
    return {
      x,
      y: `${est.state}/pose/y_m`,
      yaw: `${est.state}/pose/yaw_rad`,
      vx: names.has(vx) ? vx : null,
      vy: names.has(vy) ? vy : null,
      valid: `${est.state}/valid`
    };
  }
  const x = dictionary.find(c => c.name.endsWith('/pose/x_m'));
  if (!x) return null;
  const prefix = x.name.slice(0, -'pose/x_m'.length);
  return {
    x: x.name, y: prefix + 'pose/y_m', yaw: prefix + 'pose/yaw_rad',
    vx: null, vy: null,
    valid: `${prefix}valid`
  };
}
