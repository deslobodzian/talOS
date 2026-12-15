// Pure derivations for the vision panel: no React, no store, no worker. Each
// helper takes plain aligned arrays (or scalars) so the panel and its tests
// call them identically. NaN / absent is "no reading", never zero; a counter
// that reset contributes no increment, never a negative delta.

import {STALE_AFTER_NS} from '../../data/freshness';
import type {ChannelInfo} from '../../data/types';

export type Planar = {x: number; y: number};

// One accepted camera observation compared against a reference pose.
export type ErrorPoint = {t: number; x: number; y: number};

export type VisionStatusScope = 'camera'|'node'|'none';

// One discovered camera stream in the Vision panel: supports both consolidated
// multi-camera nodes (`<owner>/state/<cam>/*` + aggregate `<owner>/status/*` or
// per-camera `<owner>/status/<cam>/*`) and legacy per-camera nodes
// (`<owner>/state/*` + `<owner>/status/*`).
export type VisionCamera = {
  id: string;
  name: string;
  owner: string;
  statePrefix: string;
  statusPrefix: string|null;
  statusScope: VisionStatusScope;
};

// Aggregate VisionStatus published at `<owner>/status/*` by a multi-camera
// vision node (e.g. Theia VisionServer on `/vision/status`).
export type VisionNodeStatus = {
  owner: string;
  statusPrefix: string;
  cameraCount: number;
};

export type VisionTopology = {
  cameras: VisionCamera[];
  nodes: VisionNodeStatus[];
};

const RESERVED_OWNERS =
    new Set(['hw', 'sim', 'talos', 'pose', 'derived', 'test', 'replay']);

// Discover cameras and aggregate vision-server status topics purely by channel
// shape (PoseObservation and VisionStatus), staying robot-agnostic while
// supporting both consolidated multi-camera and legacy per-camera layouts.
export function discoverVisionTopology(
    channels: readonly ChannelInfo[]): VisionTopology {
  const names = new Set(channels.map(c => c.name));
  const nodeStatusPrefixes = new Set<string>();
  const camStatusPrefixes = new Set<string>();
  for (const c of channels) {
    const slash = c.name.indexOf('/');
    if (slash <= 0) continue;
    const owner = c.name.slice(0, slash);
    if (RESERVED_OWNERS.has(owner)) continue;
    const rest = c.name.slice(slash + 1);
    if (!rest.startsWith('status/')) continue;
    const sub = rest.slice('status/'.length);
    const subSlash = sub.indexOf('/');
    if (subSlash > 0) {
      camStatusPrefixes.add(`${owner}/status/${sub.slice(0, subSlash)}`);
    } else if (sub.length > 0) {
      nodeStatusPrefixes.add(`${owner}/status`);
    }
  }

  const rawCameras: Array<VisionCamera & {rawName: string}> = [];
  const legacyCameraOwners = new Set<string>();
  const consolidatedCountByOwner = new Map<string, number>();

  for (const name of names) {
    if (!name.endsWith('/pose/x_m')) continue;
    const statePrefix = name.slice(0, -'/pose/x_m'.length);
    if (!names.has(`${statePrefix}/x_std_m`) || !names.has(`${statePrefix}/tag_count`)) {
      continue;
    }
    const parts = statePrefix.split('/');
    if (parts.length === 2 && parts[1] === 'state') {
      const owner = parts[0];
      if (!owner || RESERVED_OWNERS.has(owner)) continue;
      legacyCameraOwners.add(owner);
      const statusPrefix = nodeStatusPrefixes.has(`${owner}/status`) ? `${owner}/status` : null;
      rawCameras.push({
        id: owner,
        name: owner,
        rawName: owner,
        owner,
        statePrefix,
        statusPrefix,
        statusScope: statusPrefix ? 'camera' : 'none'
      });
    } else if (parts.length === 3 && parts[1] === 'state') {
      const owner = parts[0];
      const cam = parts[2];
      if (!owner || !cam || RESERVED_OWNERS.has(owner)) continue;
      consolidatedCountByOwner.set(owner, (consolidatedCountByOwner.get(owner) ?? 0) + 1);
      const perCamStatus = `${owner}/status/${cam}`;
      const nodeStatus = `${owner}/status`;
      let statusPrefix: string|null = null;
      let statusScope: VisionStatusScope = 'none';
      if (camStatusPrefixes.has(perCamStatus)) {
        statusPrefix = perCamStatus;
        statusScope = 'camera';
      } else if (nodeStatusPrefixes.has(nodeStatus)) {
        statusPrefix = nodeStatus;
        statusScope = 'node';
      }
      rawCameras.push({
        id: `${owner}/${cam}`,
        name: cam,
        rawName: cam,
        owner,
        statePrefix,
        statusPrefix,
        statusScope
      });
    }
  }

  // Disambiguate camera names only when two discovered cameras share a leaf name.
  const nameCounts = new Map<string, number>();
  for (const c of rawCameras) {
    nameCounts.set(c.rawName, (nameCounts.get(c.rawName) ?? 0) + 1);
  }
  const cameras: VisionCamera[] = rawCameras
      .map(({rawName, ...cam}) => ({
        ...cam,
        name: (nameCounts.get(rawName) ?? 0) > 1 ? cam.id : rawName
      }))
      .sort((a, b) => a.name < b.name ? -1 : a.name > b.name ? 1 :
                      a.id < b.id ? -1 : a.id > b.id ? 1 : 0);

  // Discover node-level aggregate VisionStatus blocks for consolidated vision
  // nodes (and any standalone VisionStatus publisher with no cameras yet).
  const nodes: VisionNodeStatus[] = [];
  const addedNodes = new Set<string>();
  for (const [owner, cameraCount] of consolidatedCountByOwner) {
    const statusPrefix = `${owner}/status`;
    if (nodeStatusPrefixes.has(statusPrefix)) {
      nodes.push({owner, statusPrefix, cameraCount});
      addedNodes.add(owner);
    }
  }
  for (const prefix of nodeStatusPrefixes) {
    const parts = prefix.split('/');
    if (parts.length !== 2 || parts[1] !== 'status') continue;
    const owner = parts[0];
    if (addedNodes.has(owner) || legacyCameraOwners.has(owner)) continue;
    if (names.has(`${prefix}/healthy`) &&
        names.has(`${prefix}/frame_period_us`) &&
        names.has(`${prefix}/frames_processed_count`)) {
      nodes.push({owner, statusPrefix: prefix, cameraCount: 0});
      addedNodes.add(owner);
    }
  }
  nodes.sort((a, b) => a.owner < b.owner ? -1 : a.owner > b.owner ? 1 : 0);

  return {cameras, nodes};
}

// Observed frame rate (Hz) from distinct monotonic `sample_time_ns` transitions
// when per-camera `status/frame_period_us` is not published. Null with fewer
// than two distinct timestamps or a non-positive span.
export function observedFps(sampleTimeNs: ArrayLike<number>): number|null {
  let first: number | undefined;
  let last: number | undefined;
  let transitions = 0;
  for (let i = 0; i < sampleTimeNs.length; i++) {
    const t = sampleTimeNs[i];
    if (!finite(t)) continue;
    if (first === undefined) {
      first = t;
      last = t;
      continue;
    }
    if (t > last!) {
      transitions++;
      last = t;
    }
  }
  if (transitions < 1 || first === undefined || last === undefined) return null;
  const dt = (last - first) / 1e9;
  if (!finite(dt) || dt <= 0) return null;
  const fps = transitions / dt;
  return finite(fps) && fps > 0 ? fps : null;
}

const finite = (n: number | null | undefined): n is number =>
    n != null && Number.isFinite(n);

// Fraction of observed timestamp transitions that carried valid=1. The first
// finite `sample_time_ns` is a baseline, not evidence of a new observation:
// it may have been held since before this window. Absent samples are skipped;
// a window with no observed transition is null, not 0% or 100%.
export function validObservationRate(
    sampleTimeNs: ArrayLike<number>, valid: ArrayLike<number>): number|null {
  const n = Math.min(sampleTimeNs.length, valid.length);
  let total = 0;
  let ok = 0;
  let last: number | undefined;
  for (let i = 0; i < n; i++) {
    const t = sampleTimeNs[i];
    const v = valid[i];
    if (!finite(t) || !finite(v)) continue;
    if (last !== undefined && t !== last) {
      total++;
      if (v === 1) ok++;
    }
    last = t;
  }
  return total === 0 ? null : ok / total;
}

// Planar distance (metres) between a camera pose and the estimator pose.
export function disagreement(camera: Planar, estimator: Planar): number {
  return Math.hypot(camera.x - estimator.x, camera.y - estimator.y);
}

// The most recent pose whose `valid` sample is 1, walking back from the cursor
// (the window's last sample). An observation as old as the stale threshold is
// not compared with the current estimate: the robot has moved since. `times`
// are seconds, aligned with the other columns.
export function latestValidPose(
    times: ArrayLike<number>, x: ArrayLike<number>, y: ArrayLike<number>,
    valid: ArrayLike<number>): Planar|null {
  const n = Math.min(times.length, x.length, y.length, valid.length);
  let now = NaN;
  for (let i = n - 1; i >= 0; i--) {
    if (finite(times[i])) {
      now = times[i];
      break;
    }
  }
  if (!finite(now)) return null;
  const maxAge = Number(STALE_AFTER_NS) / 1e9;
  for (let i = n - 1; i >= 0; i--) {
    const t = times[i];
    if (!finite(t)) continue;
    if (now - t >= maxAge) break;
    if (valid[i] === 1 && finite(x[i]) && finite(y[i]))
      return {x: x[i], y: y[i]};
  }
  return null;
}

// Increase of a monotonic counter over a window: the sum of the nonnegative
// steps between consecutive finite readings. A reset (a step down) adds
// nothing, so neither a negative drop nor a fake jump across the reset is
// reported; increments before the first reading or hidden by a reset are
// unknown and excluded. Null when there are no readings.
export function counterDelta(values: ArrayLike<number>): number|null {
  let prev: number | undefined;
  let delta = 0;
  for (let i = 0; i < values.length; i++) {
    const v = values[i];
    if (!finite(v)) continue;
    if (prev !== undefined && v > prev) delta += v - prev;
    prev = v;
  }
  return prev === undefined ? null : delta;
}

// Frame rate from a frame period in microseconds; null when absent/nonpositive.
export function fpsFromPeriod(periodUs: number|null|undefined): number|null {
  if (!finite(periodUs) || periodUs <= 0) return null;
  const fps = 1e6 / periodUs;
  return finite(fps) ? fps : null;
}

// Frame-rate series from a frame-period series (microseconds), point by point
// as fpsFromPeriod: an absent or nonpositive period is NaN, a gap in the
// sparkline, never an infinite or negative rate.
export function fpsSeries(periodUs: ArrayLike<number>): Float64Array {
  const out = new Float64Array(periodUs.length);
  for (let i = 0; i < periodUs.length; i++)
    out[i] = fpsFromPeriod(periodUs[i]) ?? NaN;
  return out;
}

// Accepted fraction over the last window, from the accepted/rejected deltas.
// Null when there is no delta to divide (no observations at all).
export function acceptancePct(
    accepted: number|null, rejected: number|null): number|null {
  if (!finite(accepted) || !finite(rejected) || accepted < 0 || rejected < 0)
    return null;
  const total = accepted + rejected;
  return total > 0 && finite(total) ? accepted / total : null;
}

// Maximum time skew (seconds) between a camera observation and its nearest
// reference sample when aligning separate decimated recorded series.
const MAX_REF_SKEW_S = 0.5;

// Per-observation x/y error of a camera against a reference pose (the
// estimator, or sim ground truth). One point per accepted observation: where
// valid=1 and both the camera and reference poses are present. When `refTimes`
// is provided (separate or sparsely-aligned camera and reference time axes,
// such as decimated recorded series), matches each observation to the nearest
// finite reference sample within MAX_REF_SKEW_S.
export function observationErrors(
    times: ArrayLike<number>,
    camX: ArrayLike<number>, camY: ArrayLike<number>, valid: ArrayLike<number>,
    refX: ArrayLike<number>, refY: ArrayLike<number>,
    refTimes?: ArrayLike<number>): ErrorPoint[] {
  const out: ErrorPoint[] = [];
  if (!refTimes) {
    const n = Math.min(
        times.length, camX.length, camY.length, valid.length, refX.length,
        refY.length);
    for (let i = 0; i < n; i++) {
      if (valid[i] !== 1) continue;
      if (!finite(times[i]) || !finite(camX[i]) || !finite(camY[i]) ||
          !finite(refX[i]) || !finite(refY[i]))
        continue;
      out.push({t: times[i], x: camX[i] - refX[i], y: camY[i] - refY[i]});
    }
    return out;
  }
  const rn = Math.min(refTimes.length, refX.length, refY.length);
  const refs: {t: number; x: number; y: number}[] = [];
  for (let j = 0; j < rn; j++) {
    const t = refTimes[j], rx = refX[j], ry = refY[j];
    if (finite(t) && finite(rx) && finite(ry)) refs.push({t, x: rx, y: ry});
  }
  if (!refs.length) return out;
  const cn = Math.min(times.length, camX.length, camY.length, valid.length);
  let r = 0;
  for (let i = 0; i < cn; i++) {
    if (valid[i] !== 1) continue;
    const t = times[i], cx = camX[i], cy = camY[i];
    if (!finite(t) || !finite(cx) || !finite(cy)) continue;
    while (r + 1 < refs.length && refs[r + 1].t <= t) r++;
    let best = refs[r];
    if (r + 1 < refs.length &&
        Math.abs(refs[r + 1].t - t) < Math.abs(best.t - t)) {
      best = refs[r + 1];
    }
    if (Math.abs(best.t - t) <= MAX_REF_SKEW_S) {
      out.push({t, x: cx - best.x, y: cy - best.y});
    }
  }
  return out;
}
