// `.path.json` schema validation, C++-aligned canonical serialization,
// and deterministic SHA-256 hashing (synchronous FIPS 180-4 so Node tests and
// non-HTTPS loopback contexts share identical hashes).

import type {
  SpatialEventMarker,
  SpatialGate,
  SpatialObstacle,
  SpatialPathSpec,
  SpatialWaypoint,
  SpatialZone,
  WaypointProvenance,
} from './types';

// Matches frc/trajectory's kSpatialPathSchemaVersion: version 2 is drawn in
// WPILib's centre-origin field frame, version 1 in the older Blue-corner one.
export const PATH_SCHEMA_VERSION = 2;
export const MAX_PATH_JSON_BYTES = 512 * 1024;
export const DEFAULT_GATE_HEADING_TOLERANCE_RAD = 0.08;
export const DEFAULT_GATE_PRE_ENTRY_ALIGN_M = 0.6;
const MAX_WAYPOINTS = 256;
const MAX_ZONES = 64;
const MAX_OBSTACLES = 128;
const MAX_EVENTS = 128;
const MAX_GATES = 64;
const MIN_GATE_LENGTH_M = 1e-4;
const MIN_SAMPLE_SPACING_M = 0.005;
const MAX_SAMPLE_SPACING_M = 2.0;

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
  const corridorM = optPositive(obj, 'corridor_m', label);
  if (corridorM !== undefined) wp.corridor_m = corridorM;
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
  const rawName = obj.name;
  const name =
    typeof rawName === 'string' && rawName.trim().length > 0
      ? rawName.trim().slice(0, 64)
      : `zone_${index + 1}`;
  const zone: SpatialZone = {
    name,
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
  const rawName = obj.name;
  const name =
    typeof rawName === 'string' && rawName.trim().length > 0
      ? rawName.trim().slice(0, 64)
      : `obstacle_${index + 1}`;
  return {
    name,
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
  const name = reqString(obj, 'name', label, 64);
  const rawAction = obj.action;
  if (
    rawAction !== undefined &&
    rawAction !== null &&
    typeof rawAction !== 'string'
  ) {
    fail(`${label}.action must be a string when present`);
  }
  const action =
    typeof rawAction === 'string' && rawAction.trim().length > 0
      ? rawAction.trim().slice(0, 128)
      : '';
  return {
    name,
    s_m: sM,
    action,
  };
}

function parseGate(value: unknown, index: number): SpatialGate {
  const label = `gates[${index}]`;
  const obj = asObject(value, label);
  const rawName = obj.name;
  const name =
    typeof rawName === 'string' && rawName.trim().length > 0
      ? rawName.trim().slice(0, 64)
      : `gate_${index + 1}`;
  const entryXM = reqFinite(obj, 'entry_x_m', label);
  const entryYM = reqFinite(obj, 'entry_y_m', label);
  const exitXM = reqFinite(obj, 'exit_x_m', label);
  const exitYM = reqFinite(obj, 'exit_y_m', label);
  if (Math.hypot(exitXM - entryXM, exitYM - entryYM) < MIN_GATE_LENGTH_M) {
    fail(`${label} entry and exit endpoints must be distinct`);
  }
  const corridorLeftM = reqPositive(obj, 'corridor_left_m', label);
  const corridorRightM = reqPositive(obj, 'corridor_right_m', label);
  if (
    !Array.isArray(obj.allowed_headings_rad) ||
    obj.allowed_headings_rad.length === 0
  ) {
    fail(`${label}.allowed_headings_rad must be a non-empty array of finite numbers`);
  }
  const allowedHeadingsRad = obj.allowed_headings_rad.map((h, hi) => {
    if (typeof h !== 'number' || !Number.isFinite(h)) {
      fail(`${label}.allowed_headings_rad[${hi}] must be a finite number`);
    }
    return h;
  });

  const gate: SpatialGate = {
    name,
    entry_x_m: entryXM,
    entry_y_m: entryYM,
    exit_x_m: exitXM,
    exit_y_m: exitYM,
    corridor_left_m: corridorLeftM,
    corridor_right_m: corridorRightM,
    allowed_headings_rad: allowedHeadingsRad,
  };

  const headingTolRad = optFinite(obj, 'heading_tolerance_rad', label);
  if (headingTolRad !== undefined) {
    if (headingTolRad < 0 || headingTolRad > Math.PI) {
      fail(`${label}.heading_tolerance_rad must be in [0, pi]`);
    }
    gate.heading_tolerance_rad = headingTolRad;
  } else {
    gate.heading_tolerance_rad = DEFAULT_GATE_HEADING_TOLERANCE_RAD;
  }

  const maxLinearMps = optPositive(obj, 'max_linear_mps', label);
  if (maxLinearMps !== undefined) gate.max_linear_mps = maxLinearMps;

  const preEntryAlignM = optFinite(obj, 'pre_entry_align_m', label);
  if (preEntryAlignM !== undefined) {
    if (preEntryAlignM < 0) {
      fail(`${label}.pre_entry_align_m must be >= 0`);
    }
    gate.pre_entry_align_m = preEntryAlignM;
  }

  return gate;
}

export function validatePathSpec(value: unknown): SpatialPathSpec {
  const obj = asObject(value, 'path');
  if (obj.version === 1) {
    fail(
      'version 1 paths use the pre-2027 Blue-corner field frame; convert the file ' +
        'with tools/convert_path_to_field_centre.py',
    );
  }
  if (obj.version !== PATH_SCHEMA_VERSION) {
    fail(
      `unsupported path version ${JSON.stringify(obj.version)} ` +
        `(expected ${PATH_SCHEMA_VERSION})`,
    );
  }
  const name = reqString(obj, 'name', 'path', 64);
  const sampleSpacing = reqPositive(obj, 'sample_spacing_m', 'path');
  if (sampleSpacing < MIN_SAMPLE_SPACING_M || sampleSpacing > MAX_SAMPLE_SPACING_M) {
    fail(
      `path.sample_spacing_m must be in [${MIN_SAMPLE_SPACING_M}, ${MAX_SAMPLE_SPACING_M}] m`,
    );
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

  const rawGates = obj.gates ?? [];
  if (!Array.isArray(rawGates)) fail('path.gates must be an array');
  if (rawGates.length > MAX_GATES) {
    fail(`path.gates exceeds maximum of ${MAX_GATES}`);
  }
  const gates = rawGates.map((g, i) => parseGate(g, i));

  return {
    version: PATH_SCHEMA_VERSION,
    name,
    sample_spacing_m: sampleSpacing,
    default_corridor_m: defaultCorridor,
    default_max_speed_mps: defaultMaxSpeed,
    default_max_accel_mps2: defaultMaxAccel,
    waypoints,
    zones,
    obstacles,
    events,
    ...(gates.length > 0 ? {gates} : {}),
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

// Matches C++ `FormatFixed6Trimmed` in `frc/trajectory/spatial_path_json.cc`.
function formatFixed6Trimmed(v: number, what: string): string {
  if (!Number.isFinite(v)) {
    fail(`canonicalizePathSpec: ${what} must be finite`);
  }
  const clean = Math.abs(v) < 5e-7 ? 0 : v;
  let s = clean.toFixed(6);
  if (s.includes('.')) {
    s = s.replace(/0+$/, '').replace(/\.$/, '');
  }
  return s === '-0' ? '0' : s;
}

function quoteJson(s: string): string {
  return JSON.stringify(s);
}

// Produces canonical `.path.json` aligned with C++ `SerializeSpatialPathSpec`:
// compact single-line objects for waypoints, zones, obstacles, and events,
// using `yaw_rad`, `corridor_m`, `stop_dwell_s`, `max_linear_mps`, and
// `max_linear_accel_mps2`.
export function canonicalizePathSpec(spec: SpatialPathSpec): string {
  let out = '{\n';
  out += `  "version": ${PATH_SCHEMA_VERSION},\n`;
  out += `  "name": ${quoteJson(spec.name)},\n`;
  out += `  "sample_spacing_m": ${formatFixed6Trimmed(spec.sample_spacing_m, 'sample_spacing_m')},\n`;
  out += `  "default_corridor_m": ${formatFixed6Trimmed(spec.default_corridor_m, 'default_corridor_m')},\n`;
  out += `  "default_max_speed_mps": ${formatFixed6Trimmed(spec.default_max_speed_mps, 'default_max_speed_mps')},\n`;
  out += `  "default_max_accel_mps2": ${formatFixed6Trimmed(spec.default_max_accel_mps2, 'default_max_accel_mps2')},\n`;

  out += '  "waypoints": [';
  if (spec.waypoints.length > 0) out += '\n';
  spec.waypoints.forEach((wp, i) => {
    const parts: string[] = [
      `"x_m": ${formatFixed6Trimmed(wp.x_m, 'waypoints.x_m')}`,
      `"y_m": ${formatFixed6Trimmed(wp.y_m, 'waypoints.y_m')}`,
      `"yaw_rad": ${formatFixed6Trimmed(wp.heading_rad, 'waypoints.yaw_rad')}`,
    ];
    if (wp.corridor_m !== undefined) {
      parts.push(
        `"corridor_m": ${formatFixed6Trimmed(wp.corridor_m, 'waypoints.corridor_m')}`,
      );
    }
    if (wp.tangent_rad !== undefined) {
      parts.push(
        `"tangent_rad": ${formatFixed6Trimmed(wp.tangent_rad, 'waypoints.tangent_rad')}`,
      );
    }
    if (wp.tangent_strength !== undefined) {
      parts.push(
        `"tangent_strength": ${formatFixed6Trimmed(wp.tangent_strength, 'waypoints.tangent_strength')}`,
      );
    }
    if (wp.stop) {
      parts.push('"stop": true');
    }
    if (wp.stop_dwell_s !== undefined) {
      parts.push(
        `"stop_dwell_s": ${formatFixed6Trimmed(wp.stop_dwell_s, 'waypoints.stop_dwell_s')}`,
      );
    }
    if (wp.provenance) {
      parts.push(
        `"provenance": {"source": ${quoteJson(wp.provenance.source)}, "timestamp_iso": ${quoteJson(wp.provenance.timestamp_iso)}, "pose_std_m": ${formatFixed6Trimmed(wp.provenance.pose_std_m, 'waypoints.provenance.pose_std_m')}}`,
      );
    }
    out += `    {${parts.join(', ')}}`;
    if (i + 1 < spec.waypoints.length) out += ',';
    out += '\n';
  });
  out += spec.waypoints.length === 0 ? '],\n' : '  ],\n';

  out += '  "zones": [';
  if (spec.zones.length > 0) out += '\n';
  spec.zones.forEach((z, i) => {
    const parts: string[] = [];
    if (z.name) parts.push(`"name": ${quoteJson(z.name)}`);
    parts.push(`"s_start_m": ${formatFixed6Trimmed(z.s_start_m, 'zones.s_start_m')}`);
    parts.push(`"s_end_m": ${formatFixed6Trimmed(z.s_end_m, 'zones.s_end_m')}`);
    if (z.max_speed_mps !== undefined) {
      parts.push(
        `"max_linear_mps": ${formatFixed6Trimmed(z.max_speed_mps, 'zones.max_linear_mps')}`,
      );
    }
    if (z.max_accel_mps2 !== undefined) {
      parts.push(
        `"max_linear_accel_mps2": ${formatFixed6Trimmed(z.max_accel_mps2, 'zones.max_linear_accel_mps2')}`,
      );
    }
    if (z.corridor_m !== undefined) {
      parts.push(
        `"corridor_m": ${formatFixed6Trimmed(z.corridor_m, 'zones.corridor_m')}`,
      );
    }
    out += `    {${parts.join(', ')}}`;
    if (i + 1 < spec.zones.length) out += ',';
    out += '\n';
  });
  out += spec.zones.length === 0 ? '],\n' : '  ],\n';

  out += '  "obstacles": [';
  if (spec.obstacles.length > 0) out += '\n';
  spec.obstacles.forEach((o, i) => {
    const parts: string[] = [];
    if (o.name) parts.push(`"name": ${quoteJson(o.name)}`);
    parts.push(`"x_m": ${formatFixed6Trimmed(o.x_m, 'obstacles.x_m')}`);
    parts.push(`"y_m": ${formatFixed6Trimmed(o.y_m, 'obstacles.y_m')}`);
    parts.push(`"radius_m": ${formatFixed6Trimmed(o.radius_m, 'obstacles.radius_m')}`);
    out += `    {${parts.join(', ')}}`;
    if (i + 1 < spec.obstacles.length) out += ',';
    out += '\n';
  });
  out += spec.obstacles.length === 0 ? '],\n' : '  ],\n';

  const gates = spec.gates ?? [];
  const hasGates = gates.length > 0;
  out += '  "events": [';
  if (spec.events.length > 0) out += '\n';
  spec.events.forEach((e, i) => {
    const parts: string[] = [
      `"name": ${quoteJson(e.name)}`,
      `"s_m": ${formatFixed6Trimmed(e.s_m, 'events.s_m')}`,
    ];
    if (e.action) parts.push(`"action": ${quoteJson(e.action)}`);
    out += `    {${parts.join(', ')}}`;
    if (i + 1 < spec.events.length) out += ',';
    out += '\n';
  });
  out += spec.events.length === 0 ? ']' : '  ]';
  out += hasGates ? ',\n' : '\n';

  if (hasGates) {
    out += '  "gates": [\n';
    gates.forEach((g, i) => {
      const parts: string[] = [];
      if (g.name) parts.push(`"name": ${quoteJson(g.name)}`);
      parts.push(
        `"entry_x_m": ${formatFixed6Trimmed(g.entry_x_m, 'gates.entry_x_m')}`,
      );
      parts.push(
        `"entry_y_m": ${formatFixed6Trimmed(g.entry_y_m, 'gates.entry_y_m')}`,
      );
      parts.push(
        `"exit_x_m": ${formatFixed6Trimmed(g.exit_x_m, 'gates.exit_x_m')}`,
      );
      parts.push(
        `"exit_y_m": ${formatFixed6Trimmed(g.exit_y_m, 'gates.exit_y_m')}`,
      );
      parts.push(
        `"corridor_left_m": ${formatFixed6Trimmed(g.corridor_left_m, 'gates.corridor_left_m')}`,
      );
      parts.push(
        `"corridor_right_m": ${formatFixed6Trimmed(g.corridor_right_m, 'gates.corridor_right_m')}`,
      );
      const headings = g.allowed_headings_rad
        .map(h => formatFixed6Trimmed(h, 'gates.allowed_headings_rad'))
        .join(', ');
      parts.push(`"allowed_headings_rad": [${headings}]`);
      const tolRad =
        g.heading_tolerance_rad ?? DEFAULT_GATE_HEADING_TOLERANCE_RAD;
      parts.push(
        `"heading_tolerance_rad": ${formatFixed6Trimmed(tolRad, 'gates.heading_tolerance_rad')}`,
      );
      if (g.max_linear_mps !== undefined) {
        parts.push(
          `"max_linear_mps": ${formatFixed6Trimmed(g.max_linear_mps, 'gates.max_linear_mps')}`,
        );
      }
      if (g.pre_entry_align_m !== undefined) {
        parts.push(
          `"pre_entry_align_m": ${formatFixed6Trimmed(g.pre_entry_align_m, 'gates.pre_entry_align_m')}`,
        );
      }
      out += `    {${parts.join(', ')}}`;
      if (i + 1 < gates.length) out += ',';
      out += '\n';
    });
    out += '  ]\n';
  }
  out += '}\n';
  return out;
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
  const padLen = (data.length + 9 + 63) & ~63;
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
