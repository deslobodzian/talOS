// `.path.json` v1 schema validation, canonical serialization, and deterministic
// SHA-256 hashing (synchronous FIPS 180-4 so Node tests and non-HTTPS loopback
// contexts share identical hashes).

import type {
  SpatialEventMarker,
  SpatialObstacle,
  SpatialPathSpec,
  SpatialWaypoint,
  SpatialZone,
  WaypointProvenance,
} from './types';

export const MAX_PATH_JSON_BYTES = 512 * 1024;
const MAX_WAYPOINTS = 256;
const MAX_ZONES = 64;
const MAX_OBSTACLES = 128;
const MAX_EVENTS = 128;

export class PathSchemaError extends Error {
  constructor(message: string) {
    super(message);
    this.name = 'PathSchemaError';
  }
}

function fail(message: string): never {
  throw new PathSchemaError(message);
}

function asObject(value: unknown, label: string): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) {
    fail(`${label} must be an object`);
  }
  return value as Record<string, unknown>;
}

function reqString(
  obj: Record<string, unknown>,
  key: string,
  label: string,
  maxLen = 128,
): string {
  const v = obj[key];
  if (typeof v !== 'string' || v.trim().length === 0 || v.length > maxLen) {
    fail(`${label}.${key} must be a non-empty string (<= ${maxLen} chars)`);
  }
  return v.trim();
}

function reqFinite(
  obj: Record<string, unknown>,
  key: string,
  label: string,
): number {
  const v = obj[key];
  if (typeof v !== 'number' || !Number.isFinite(v)) {
    fail(`${label}.${key} must be a finite number`);
  }
  return v;
}

function reqPositive(
  obj: Record<string, unknown>,
  key: string,
  label: string,
): number {
  const v = reqFinite(obj, key, label);
  if (v <= 0) fail(`${label}.${key} must be > 0`);
  return v;
}

function optFinite(
  obj: Record<string, unknown>,
  key: string,
  label: string,
): number | undefined {
  const v = obj[key];
  if (v === undefined || v === null) return undefined;
  if (typeof v !== 'number' || !Number.isFinite(v)) {
    fail(`${label}.${key} must be a finite number when present`);
  }
  return v;
}

function optPositive(
  obj: Record<string, unknown>,
  key: string,
  label: string,
): number | undefined {
  const v = optFinite(obj, key, label);
  if (v !== undefined && v <= 0) {
    fail(`${label}.${key} must be > 0 when present`);
  }
  return v;
}

function optBool(
  obj: Record<string, unknown>,
  key: string,
  label: string,
): boolean | undefined {
  const v = obj[key];
  if (v === undefined || v === null) return undefined;
  if (typeof v !== 'boolean') {
    fail(`${label}.${key} must be a boolean when present`);
  }
  return v;
}

function parseProvenance(
  value: unknown,
  label: string,
): WaypointProvenance | undefined {
  if (value === undefined || value === null) return undefined;
  const obj = asObject(value, label);
  const poseStd = reqFinite(obj, 'pose_std_m', label);
  if (poseStd < 0) fail(`${label}.pose_std_m must be >= 0`);
  return {
    source: reqString(obj, 'source', label, 128),
    timestamp_iso: reqString(obj, 'timestamp_iso', label, 64),
    pose_std_m: poseStd,
  };
}

function parseWaypoint(value: unknown, index: number): SpatialWaypoint {
  const label = `waypoints[${index}]`;
  const obj = asObject(value, label);
  const headingVal =
    obj.heading_rad !== undefined
      ? reqFinite(obj, 'heading_rad', label)
      : reqFinite(obj, 'yaw_rad', label);
  const wp: SpatialWaypoint = {
    x_m: reqFinite(obj, 'x_m', label),
    y_m: reqFinite(obj, 'y_m', label),
    heading_rad: headingVal,
  };
  const tangentRad = optFinite(obj, 'tangent_rad', label);
  if (tangentRad !== undefined) wp.tangent_rad = tangentRad;
  const tangentStrength = optPositive(obj, 'tangent_strength', label);
  if (tangentStrength !== undefined) wp.tangent_strength = tangentStrength;
  const stop = optBool(obj, 'stop', label);
  if (stop !== undefined) wp.stop = stop;
  const dwell = optFinite(obj, 'stop_dwell_s', label);
  if (dwell !== undefined) {
    if (dwell < 0) fail(`${label}.stop_dwell_s must be >= 0`);
    wp.stop_dwell_s = dwell;
  }
  const provenance = parseProvenance(obj.provenance, `${label}.provenance`);
  if (provenance !== undefined) wp.provenance = provenance;
  return wp;
}

function parseZone(value: unknown, index: number): SpatialZone {
  const label = `zones[${index}]`;
  const obj = asObject(value, label);
  const sStart = reqFinite(obj, 's_start_m', label);
  const sEnd = reqFinite(obj, 's_end_m', label);
  if (sStart < 0 || sEnd <= sStart) {
    fail(`${label} must satisfy 0 <= s_start_m < s_end_m`);
  }
  const zone: SpatialZone = {
    name: reqString(obj, 'name', label, 64),
    s_start_m: sStart,
    s_end_m: sEnd,
  };
  const maxSpeed =
    optPositive(obj, 'max_speed_mps', label) ??
    optPositive(obj, 'max_linear_mps', label);
  if (maxSpeed !== undefined) zone.max_speed_mps = maxSpeed;
  const maxAccel =
    optPositive(obj, 'max_accel_mps2', label) ??
    optPositive(obj, 'max_linear_accel_mps2', label);
  if (maxAccel !== undefined) zone.max_accel_mps2 = maxAccel;
  const corridor = optPositive(obj, 'corridor_m', label);
  if (corridor !== undefined) zone.corridor_m = corridor;
  return zone;
}

function parseObstacle(value: unknown, index: number): SpatialObstacle {
  const label = `obstacles[${index}]`;
  const obj = asObject(value, label);
  return {
    name: reqString(obj, 'name', label, 64),
    x_m: reqFinite(obj, 'x_m', label),
    y_m: reqFinite(obj, 'y_m', label),
    radius_m: reqPositive(obj, 'radius_m', label),
  };
}

function parseEvent(value: unknown, index: number): SpatialEventMarker {
  const label = `events[${index}]`;
  const obj = asObject(value, label);
  const sM = reqFinite(obj, 's_m', label);
  if (sM < 0) fail(`${label}.s_m must be >= 0`);
  return {
    name: reqString(obj, 'name', label, 64),
    s_m: sM,
    action: reqString(obj, 'action', label, 128),
  };
}

export function validatePathSpec(value: unknown): SpatialPathSpec {
  const obj = asObject(value, 'path');
  if (obj.version !== 1) {
    fail(`unsupported path version ${JSON.stringify(obj.version)} (expected 1)`);
  }
  const name = reqString(obj, 'name', 'path', 64);
  const sampleSpacing = reqPositive(obj, 'sample_spacing_m', 'path');
  if (sampleSpacing < 0.01 || sampleSpacing > 2.0) {
    fail('path.sample_spacing_m must be in [0.01, 2.0] m');
  }
  const defaultCorridor = reqPositive(obj, 'default_corridor_m', 'path');
  const defaultMaxSpeed = reqPositive(obj, 'default_max_speed_mps', 'path');
  const defaultMaxAccel = reqPositive(obj, 'default_max_accel_mps2', 'path');

  if (!Array.isArray(obj.waypoints)) fail('path.waypoints must be an array');
  if (obj.waypoints.length < 2) {
    fail('path.waypoints must contain at least 2 waypoints');
  }
  if (obj.waypoints.length > MAX_WAYPOINTS) {
    fail(`path.waypoints exceeds maximum of ${MAX_WAYPOINTS}`);
  }
  const waypoints = obj.waypoints.map((w, i) => parseWaypoint(w, i));

  const rawZones = obj.zones ?? [];
  if (!Array.isArray(rawZones)) fail('path.zones must be an array');
  if (rawZones.length > MAX_ZONES) fail(`path.zones exceeds maximum of ${MAX_ZONES}`);
  const zones = rawZones.map((z, i) => parseZone(z, i));

  const rawObstacles = obj.obstacles ?? [];
  if (!Array.isArray(rawObstacles)) fail('path.obstacles must be an array');
  if (rawObstacles.length > MAX_OBSTACLES) {
    fail(`path.obstacles exceeds maximum of ${MAX_OBSTACLES}`);
  }
  const obstacles = rawObstacles.map((o, i) => parseObstacle(o, i));

  const rawEvents = obj.events ?? [];
  if (!Array.isArray(rawEvents)) fail('path.events must be an array');
  if (rawEvents.length > MAX_EVENTS) {
    fail(`path.events exceeds maximum of ${MAX_EVENTS}`);
  }
  const events = rawEvents.map((e, i) => parseEvent(e, i));

  return {
    version: 1,
    name,
    sample_spacing_m: sampleSpacing,
    default_corridor_m: defaultCorridor,
    default_max_speed_mps: defaultMaxSpeed,
    default_max_accel_mps2: defaultMaxAccel,
    waypoints,
    zones,
    obstacles,
    events,
  };
}

export function parsePathJson(text: string): SpatialPathSpec {
  if (text.length > MAX_PATH_JSON_BYTES) {
    fail(`path JSON exceeds ${MAX_PATH_JSON_BYTES} bytes`);
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch (err) {
    fail(`malformed JSON: ${err instanceof Error ? err.message : String(err)}`);
  }
  return validatePathSpec(parsed);
}

function roundNum(v: number, digits = 6): number {
  const p = 10 ** digits;
  const r = Math.round(v * p) / p;
  return Object.is(r, -0) ? 0 : r;
}

export function canonicalizePathSpec(spec: SpatialPathSpec): string {
  const normalized: SpatialPathSpec = {
    version: 1,
    name: spec.name,
    sample_spacing_m: roundNum(spec.sample_spacing_m, 4),
    default_corridor_m: roundNum(spec.default_corridor_m, 4),
    default_max_speed_mps: roundNum(spec.default_max_speed_mps, 4),
    default_max_accel_mps2: roundNum(spec.default_max_accel_mps2, 4),
    waypoints: spec.waypoints.map(wp => {
      const out: SpatialWaypoint = {
        x_m: roundNum(wp.x_m, 4),
        y_m: roundNum(wp.y_m, 4),
        heading_rad: roundNum(wp.heading_rad, 5),
      };
      if (wp.tangent_rad !== undefined) {
        out.tangent_rad = roundNum(wp.tangent_rad, 5);
      }
      if (wp.tangent_strength !== undefined) {
        out.tangent_strength = roundNum(wp.tangent_strength, 4);
      }
      if (wp.stop) out.stop = true;
      if (wp.stop_dwell_s !== undefined && wp.stop_dwell_s > 0) {
        out.stop_dwell_s = roundNum(wp.stop_dwell_s, 3);
      }
      if (wp.provenance) {
        out.provenance = {
          source: wp.provenance.source,
          timestamp_iso: wp.provenance.timestamp_iso,
          pose_std_m: roundNum(wp.provenance.pose_std_m, 4),
        };
      }
      return out;
    }),
    zones: spec.zones.map(z => {
      const out: SpatialZone = {
        name: z.name,
        s_start_m: roundNum(z.s_start_m, 4),
        s_end_m: roundNum(z.s_end_m, 4),
      };
      if (z.max_speed_mps !== undefined) {
        out.max_speed_mps = roundNum(z.max_speed_mps, 4);
      }
      if (z.max_accel_mps2 !== undefined) {
        out.max_accel_mps2 = roundNum(z.max_accel_mps2, 4);
      }
      if (z.corridor_m !== undefined) {
        out.corridor_m = roundNum(z.corridor_m, 4);
      }
      return out;
    }),
    obstacles: spec.obstacles.map(o => ({
      name: o.name,
      x_m: roundNum(o.x_m, 4),
      y_m: roundNum(o.y_m, 4),
      radius_m: roundNum(o.radius_m, 4),
    })),
    events: spec.events.map(e => ({
      name: e.name,
      s_m: roundNum(e.s_m, 4),
      action: e.action,
    })),
  };
  return JSON.stringify(normalized, null, 2) + '\n';
}

// Synchronous FIPS 180-4 SHA-256 over UTF-8 text.
const SHA256_K = new Uint32Array([
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
  0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
  0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
  0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
  0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
  0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
  0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
  0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
  0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

function rotr(x: number, n: number): number {
  return (x >>> n) | (x << (32 - n));
}

export function sha256Hex(text: string): string {
  const data = new TextEncoder().encode(text);
  const bitLen = data.length * 8;
  const padLen = ((data.length + 9 + 63) & ~63);
  const buf = new Uint8Array(padLen);
  buf.set(data);
  buf[data.length] = 0x80;
  const view = new DataView(buf.buffer);
  view.setUint32(padLen - 8, Math.floor(bitLen / 0x100000000), false);
  view.setUint32(padLen - 4, bitLen >>> 0, false);

  let h0 = 0x6a09e667;
  let h1 = 0xbb67ae85;
  let h2 = 0x3c6ef372;
  let h3 = 0xa54ff53a;
  let h4 = 0x510e527f;
  let h5 = 0x9b05688c;
  let h6 = 0x1f83d9ab;
  let h7 = 0x5be0cd19;

  const w = new Uint32Array(64);
  for (let offset = 0; offset < padLen; offset += 64) {
    for (let i = 0; i < 16; i++) {
      w[i] = view.getUint32(offset + i * 4, false);
    }
    for (let i = 16; i < 64; i++) {
      const s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >>> 3);
      const s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >>> 10);
      w[i] = (w[i - 16] + s0 + w[i - 7] + s1) >>> 0;
    }
    let a = h0;
    let b = h1;
    let c = h2;
    let d = h3;
    let e = h4;
    let f = h5;
    let g = h6;
    let h = h7;
    for (let i = 0; i < 64; i++) {
      const s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ (~e & g);
      const t1 = (h + s1 + ch + SHA256_K[i] + w[i]) >>> 0;
      const s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const t2 = (s0 + maj) >>> 0;
      h = g;
      g = f;
      f = e;
      e = (d + t1) >>> 0;
      d = c;
      c = b;
      b = a;
      a = (t1 + t2) >>> 0;
    }
    h0 = (h0 + a) >>> 0;
    h1 = (h1 + b) >>> 0;
    h2 = (h2 + c) >>> 0;
    h3 = (h3 + d) >>> 0;
    h4 = (h4 + e) >>> 0;
    h5 = (h5 + f) >>> 0;
    h6 = (h6 + g) >>> 0;
    h7 = (h7 + h) >>> 0;
  }

  return [h0, h1, h2, h3, h4, h5, h6, h7]
    .map(v => v.toString(16).padStart(8, '0'))
    .join('');
}

export function pathSpecHash(spec: SpatialPathSpec): string {
  return sha256Hex(canonicalizePathSpec(spec));
}
