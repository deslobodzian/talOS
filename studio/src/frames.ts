import {poseError} from './core';
import {bool, boundedString, fail, list, parsing, record} from './data/validate';

// Frame archives are local, untrusted files; none of these objects enter the
// telemetry worker or the bridge. Keep the timestamp lossless (JSON's integer
// can exceed Number.MAX_SAFE_INTEGER).
export type FrameReason = 'sampled'|'rejected';
type FramePose = {x_m: number; y_m: number; yaw_rad: number};
export type FrameDetection = {
  tag_id: number;
  corners_px: number[];
  valid: boolean;
  reject_reason: string|null;
  hamming?: number;
  decision_margin?: number;
  reprojection_error_px?: number;
  ambiguity?: number;
  range_m?: number;
  family?: string;
};
export type FrameIntrinsics = {
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  model?: string;
  k1?: number;
  k2?: number;
  k3?: number;
  k4?: number;
  k5?: number;
  k6?: number;
  p1?: number;
  p2?: number;
  readout_time_s?: number;
};
export type FrameDetectorMetadata = Record<string, unknown>;
export type FrameMetadata = {
  format_version: 1|2;
  camera: string;
  capture_ns: string;
  reason: FrameReason;
  width: number;
  height: number;
  intrinsics: FrameIntrinsics;
  mounting: Record<'x_m'|'y_m'|'z_m'|'roll_rad'|'pitch_rad'|'yaw_rad', number>;
  detector: FrameDetectorMetadata;
  detections: FrameDetection[];
  observation: FramePose & {
    valid: boolean; x_std_m: number; y_std_m: number; yaw_std_rad: number;
    tag_count: number;
  };
  truth: FramePose|null;
};

export const MAX_FRAME_JSON_BYTES = 1 << 20;
export const MAX_FRAME_FILES = 20000;
const MAX_IMAGE_BYTES = 64 << 20;
const MAX_DETECTOR_KEYS = 64;

function number(source: Record<string, unknown>, key: string): number {
  const value = source[key];
  if (typeof value !== 'number' || !Number.isFinite(value))
    fail(`${key} must be a finite number`);
  return value as number;
}
function optionalNumber(source: Record<string, unknown>, key: string): number|undefined {
  if (source[key] === undefined) return undefined;
  return number(source, key);
}
function integer(source: Record<string, unknown>, key: string, max = 0x7fffffff): number {
  const value = number(source, key);
  if (!Number.isSafeInteger(value) || value < 0 || value > max)
    fail(`${key} must be an integer from 0 to ${max}`);
  return value;
}
function optionalInteger(source: Record<string, unknown>, key: string, max = 0x7fffffff): number|undefined {
  if (source[key] === undefined) return undefined;
  return integer(source, key, max);
}
function string(source: Record<string, unknown>, key: string): string {
  const value = boundedString(source, key, 512);
  if (!value.length)
    fail(`${key} must be a nonempty string of at most 512 characters`);
  return value;
}
function optionalString(source: Record<string, unknown>, key: string): string|undefined {
  if (source[key] === undefined) return undefined;
  return string(source, key);
}
function numbers<K extends string>(source: Record<string, unknown>, keys: readonly K[]): Record<K, number> {
  return Object.fromEntries(keys.map(key => [key, number(source, key)])) as Record<K, number>;
}
function pose(value: unknown, name: string): FramePose {
  return numbers(record(value, name), ['x_m', 'y_m', 'yaw_rad']);
}

function parseIntrinsics(value: unknown): FrameIntrinsics {
  const src = record(value, 'intrinsics');
  const out: FrameIntrinsics = {
    fx: number(src, 'fx'),
    fy: number(src, 'fy'),
    cx: number(src, 'cx'),
    cy: number(src, 'cy'),
  };
  const model = optionalString(src, 'model');
  if (model !== undefined) out.model = model;
  for (const key of ['k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p1', 'p2', 'readout_time_s'] as const) {
    const v = optionalNumber(src, key);
    if (v !== undefined) out[key] = v;
  }
  return out;
}

// Detector metadata is intentionally detector-agnostic so CPU AprilTag,
// gpu-apriltags (Metal/ESM/sparse), or custom backends inspect cleanly without
// schema coupling. Bound key count and shallow-clone into a null-prototype-safe
// plain object while rejecting non-finite numbers or oversized strings.
function parseDetector(value: unknown): FrameDetectorMetadata {
  const src = record(value, 'detector');
  const keys = Object.keys(src);
  if (keys.length > MAX_DETECTOR_KEYS)
    fail(`detector must have at most ${MAX_DETECTOR_KEYS} keys`);
  const out: FrameDetectorMetadata = {};
  for (const key of keys) {
    if (key === '__proto__' || key === 'constructor' || key === 'prototype') continue;
    if (key.length > 128) fail('detector key too long');
    const v = src[key];
    if (v === null || typeof v === 'boolean') {
      out[key] = v;
    } else if (typeof v === 'number') {
      if (!Number.isFinite(v)) fail(`detector.${key} must be a finite number`);
      out[key] = v;
    } else if (typeof v === 'string') {
      if (v.length > 512) fail(`detector.${key} must be at most 512 characters`);
      out[key] = v;
    } else if (Array.isArray(v) || (typeof v === 'object' && v !== null)) {
      const serialized = JSON.stringify(v);
      if (serialized.length > 2048) fail(`detector.${key} value too large`);
      out[key] = JSON.parse(serialized);
    } else {
      fail(`detector.${key} has unsupported value type`);
    }
  }
  return out;
}

// JSON.parse validates the syntax first. Tokenize only to recover the exact
// top-level integer spelling; strings (including escaped keys) are indivisible.
// Last key wins, just as it does in JSON.parse. No eval or lossy timestamp math.
function captureTimestamp(text: string): string {
  const tokens = text.match(/"(?:[^"\\]|\\.)*"|-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?|[{}\[\]:,]/g) ?? [];
  let depth = 0;
  let value = '';
  for (let i = 0; i < tokens.length; ++i) {
    const token = tokens[i];
    if (depth === 1 && token.startsWith('"') && tokens[i + 1] === ':' &&
        JSON.parse(token) === 'capture_ns') value = tokens[i + 2] ?? '';
    if (token === '{' || token === '[') ++depth;
    if (token === '}' || token === ']') --depth;
  }
  if (!/^\d{1,20}$/.test(value) || BigInt(value) > 18446744073709551615n)
    fail('capture_ns must be an unsigned 64-bit JSON integer');
  return BigInt(value).toString();
}

export function parseFrameMetadata(text: string): FrameMetadata {
  return parsing('frame metadata', () => {
    if (text.length > MAX_FRAME_JSON_BYTES) fail('document too large');
    const root = record(JSON.parse(text), 'document');
    if (root.format_version !== 1 && root.format_version !== 2)
      fail('unsupported format_version (expected 1 or 2)');
    if (typeof root.capture_ns !== 'number') fail('capture_ns must be a JSON integer');
    const capture_ns = captureTimestamp(text);
    const reason = string(root, 'reason');
    if (reason !== 'sampled' && reason !== 'rejected') fail('reason must be sampled or rejected');
    const width = integer(root, 'width', 32768), height = integer(root, 'height', 32768);
    if (!width || !height || width * height > 64 * 1024 * 1024) fail('image dimensions too large or zero');
    const detector = parseDetector(root.detector);
    const observation = record(root.observation, 'observation');
    const detections = list(root, 'detections', 1024).map((value, i) => {
      const entry = record(value, `detections[${i}]`);
      if (!Array.isArray(entry.corners_px) || entry.corners_px.length !== 8 ||
          !entry.corners_px.every(v => typeof v === 'number' && Number.isFinite(v)))
        fail(`detections[${i}].corners_px must contain eight finite numbers`);
      const reject_reason =
          entry.reject_reason === null || entry.reject_reason === undefined
              ? null
              : string(entry, 'reject_reason');
      const det: FrameDetection = {
        tag_id: integer(entry, 'tag_id'),
        corners_px: [...entry.corners_px as number[]],
        valid: bool(entry, 'valid'),
        reject_reason,
      };
      const hamming = optionalInteger(entry, 'hamming');
      if (hamming !== undefined) det.hamming = hamming;
      const decision_margin = optionalNumber(entry, 'decision_margin');
      if (decision_margin !== undefined) det.decision_margin = decision_margin;
      const reprojection_error_px = optionalNumber(entry, 'reprojection_error_px');
      if (reprojection_error_px !== undefined) det.reprojection_error_px = reprojection_error_px;
      const ambiguity = optionalNumber(entry, 'ambiguity');
      if (ambiguity !== undefined) det.ambiguity = ambiguity;
      const range_m = optionalNumber(entry, 'range_m');
      if (range_m !== undefined) det.range_m = range_m;
      const family = optionalString(entry, 'family');
      if (family !== undefined) det.family = family;
      return det;
    });
    return {
      format_version: root.format_version,
      camera: string(root, 'camera'),
      capture_ns,
      reason: reason as FrameReason,
      width,
      height,
      intrinsics: parseIntrinsics(root.intrinsics),
      mounting: numbers(record(root.mounting, 'mounting'), ['x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad']),
      detector,
      detections,
      observation: {
        ...pose(observation, 'observation'), valid: bool(observation, 'valid'),
        ...numbers(observation, ['x_std_m', 'y_std_m', 'yaw_std_rad']),
        tag_count: integer(observation, 'tag_count')
      },
      truth: root.truth === null || root.truth === undefined ? null : pose(root.truth, 'truth')
    };
  });
}

export type LocalFrameFile = {
  name: string; webkitRelativePath?: string; size: number; text(): Promise<string>;
};
export type RecordedFrame<T extends LocalFrameFile = File> = {
  id: string; metadata: FrameMetadata; image: T;
};
export type FrameFileError = {file: string; message: string};
export type FrameArchive<T extends LocalFrameFile = File> = {
  frames: RecordedFrame<T>[]; errors: FrameFileError[]; unpaired: number;
};

export async function loadFrameFiles<T extends LocalFrameFile>(files: readonly T[]): Promise<FrameArchive<T>> {
  const result: FrameArchive<T> = {frames: [], errors: [], unpaired: 0};
  if (files.length > MAX_FRAME_FILES) {
    result.errors.push({file: 'Selection', message: `Choose at most ${MAX_FRAME_FILES} files`});
    return result;
  }
  const pairs = new Map<string, {image?: T; json?: T; duplicate?: boolean}>();
  for (const file of files) {
    const path = file.webkitRelativePath || file.name;
    const match = /^(.*\/)?(\d{20}_(?:sampled|rejected))\.(png|bmp|json)$/.exec(path);
    if (!match) continue;
    const id = `${match[1] ?? ''}${match[2]}`;
    const pair = pairs.get(id) ?? {};
    const slot = match[3] === 'json' ? 'json' : 'image';
    if (pair[slot]) {
      pair.duplicate = true;
      result.errors.push({file: path, message: 'Duplicate filename; choose a directory to preserve camera paths'});
    }
    pair[slot] = file;
    pairs.set(id, pair);
  }
  // Sequential metadata reads avoid thousands of simultaneous File.text calls.
  for (const [id, pair] of pairs) {
    if (pair.duplicate) continue;
    if (!pair.image || !pair.json) { ++result.unpaired; continue; }
    const path = pair.json.webkitRelativePath || pair.json.name;
    try {
      if (pair.json.size > MAX_FRAME_JSON_BYTES) fail('metadata file too large');
      if (pair.image.size > MAX_IMAGE_BYTES) fail('Image file too large');
      const metadata = parseFrameMetadata(await pair.json.text());
      const stem = `${metadata.capture_ns.padStart(20, '0')}_${metadata.reason}`;
      if (id.split('/').at(-1) !== stem) fail('filename does not match capture_ns and reason');
      result.frames.push({id, metadata, image: pair.image});
    } catch (error) {
      result.errors.push({file: path, message: error instanceof Error ? error.message : String(error)});
    }
  }
  result.frames.sort((a, b) => {
    const left = BigInt(a.metadata.capture_ns), right = BigInt(b.metadata.capture_ns);
    return left < right ? -1 : left > right ? 1 : a.id.localeCompare(b.id);
  });
  return result;
}

export function filterFrames<T extends LocalFrameFile>(frames: readonly RecordedFrame<T>[], camera = '', reason: FrameReason|'' = ''): RecordedFrame<T>[] {
  return frames.filter(frame => (!camera || frame.metadata.camera === camera) &&
      (!reason || frame.metadata.reason === reason));
}

export function framePoseError(frame: FrameMetadata): ReturnType<typeof poseError>|null {
  if (!frame.truth || !frame.observation.valid) return null;
  const planar = (p: FramePose) => ({x: p.x_m, y: p.y_m, yaw: p.yaw_rad});
  return poseError(planar(frame.observation), planar(frame.truth));
}
