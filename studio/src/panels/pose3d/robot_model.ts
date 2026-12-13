// The 3D viewport's robot model: a self-contained glTF binary (Y-up, metres,
// origin on carpet under frame center) turned into the robot's Z-up chassis
// frame (+X forward, +Y left, +Z up) and mounted inside the live 6-DoF chassis
// group (REQ-DEV-42, REQ-DEV-56).

import type * as THREE from 'three';

import {
  disposeGlbModel,
  fetchBoundedGlbBuffer,
  GLTF_Y_UP_TO_Z_UP_ROTATION_X,
  GlbModelLoader,
  isSafeRelativeBridgePath,
  loadGlbScene,
  MAX_GLB_MODEL_BYTES,
  type GlbFetchFn,
  type GlbModelCallbacks,
  type GlbModelSource
} from './glb_model';

// glTF's +Y up rotated +pi/2 about +X into the robot's Z-up chassis frame
// (origin on carpet under frame center).
export const ROBOT_MODEL_ROTATION_X = GLTF_Y_UP_TO_Z_UP_ROTATION_X;

// Upper bound on a robot GLB (64 MiB), matching the field GLB cap.
export const MAX_ROBOT_MODEL_BYTES = MAX_GLB_MODEL_BYTES;

// Default same-origin route served by studio_bridge when a robot GLB is configured.
export const DEFAULT_BRIDGE_ROBOT_GLB_PATH = '/robot.glb';

export type RobotGlbFetchFn = GlbFetchFn;
export type RobotModelSource = GlbModelSource;
export type RobotModelCallbacks = GlbModelCallbacks;

export function disposeRobotModel(root: THREE.Object3D,
                                  exclude?: THREE.Object3D): void {
  disposeGlbModel(root, exclude);
}

// Validates and parses a self-contained robot GLB into a Z-up THREE.Group.
export async function loadRobotModel(glb: ArrayBuffer): Promise<THREE.Group> {
  return loadGlbScene(glb, {
    rotationX: ROBOT_MODEL_ROTATION_X,
    maxBytes: MAX_ROBOT_MODEL_BYTES,
    label: 'Robot model'
  });
}

export class RobotModelLoader extends GlbModelLoader {
  constructor(
      callbacks: RobotModelCallbacks,
      parse: (glb: ArrayBuffer) => Promise<THREE.Group> = loadRobotModel) {
    super(callbacks, parse, MAX_ROBOT_MODEL_BYTES, 'Could not load robot model');
  }
}

// Hides the procedural chassis bumper/frame/deck meshes while a robot GLB is
// loaded to avoid z-fighting; live articulated wheel force/slip overlays and
// camera FOV frustums remain visible.
export function shouldRenderProceduralRobotBody(hasRobotGlbModel: boolean): boolean {
  return !hasRobotGlbModel;
}

// Parses `/api/capabilities` for `robot_glb`. Accepts either boolean `true`
// (resolving to `/robot.glb`) or a same-origin relative path string (e.g.
// `"/robot.glb"`). Rejects external/protocol-relative URLs (zero CDN) and
// returns null when absent, false, or null.
export function parseRobotGlbCapabilityPath(raw: unknown): string|null {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) return null;
  const value = (raw as Record<string, unknown>).robot_glb;
  if (value === true) return DEFAULT_BRIDGE_ROBOT_GLB_PATH;
  if (isSafeRelativeBridgePath(value)) return value;
  return null;
}

// Boolean convenience check for whether `/api/capabilities` advertises a valid
// same-origin robot GLB (defaults to false when absent on older bridges).
export function hasRobotGlbCapability(raw: unknown): boolean {
  return parseRobotGlbCapabilityPath(raw) !== null;
}

// Fetches `/robot.glb` from studio_bridge with bounded size enforcement (64 MiB).
export async function fetchBridgeRobotModel(
    signal?: AbortSignal,
    options?: {
      bridgeHttpUrl?: string;
      path?: string;
      fetchFn?: RobotGlbFetchFn;
    }): Promise<ArrayBuffer> {
  const path = options?.path ?? DEFAULT_BRIDGE_ROBOT_GLB_PATH;
  if (!isSafeRelativeBridgePath(path)) {
    throw Error('Robot model path must be same-origin relative');
  }
  const url = `${options?.bridgeHttpUrl ?? ''}${path}`;
  return fetchBoundedGlbBuffer(url, {
    fetchFn: options?.fetchFn,
    signal,
    maxBytes: MAX_ROBOT_MODEL_BYTES,
    label: 'Robot model'
  });
}

// Queries `/api/capabilities` on the connected bridge and returns the
// same-origin URL for the configured robot `.glb`, or null when unconfigured
// (avoiding speculative `/robot.glb` fetches and zero 404 console errors).
export async function fetchBridgeRobotGlbUrl(
    bridgeHttpUrl: string,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<string|null> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  try {
    const resp = await fetchFn(`${bridgeHttpUrl}/api/capabilities`, {
      cache: 'no-store',
      signal: options?.signal
    });
    if (!resp.ok) return null;
    const raw: unknown = await resp.json();
    const path = parseRobotGlbCapabilityPath(raw);
    return path ? `${bridgeHttpUrl}${path}` : null;
  } catch {
    return null;
  }
}

// Fetches a bridge-served robot `.glb` into a validated `RobotModelSource`
// suitable for `RobotModelLoader.load()`.
export async function fetchRobotGlbSource(
    url: string,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<RobotModelSource|null> {
  try {
    const buf = await fetchBoundedGlbBuffer(url, {
      fetchFn: options?.fetchFn,
      signal: options?.signal,
      maxBytes: MAX_ROBOT_MODEL_BYTES,
      label: 'Robot model'
    });
    return {
      size: buf.byteLength,
      arrayBuffer: async () => buf
    };
  } catch {
    return null;
  }
}

// Auto-loads a configured bridge robot `.glb` through `RobotModelLoader` when
// advertised by `/api/capabilities`, skipping `/robot.glb` completely when absent.
export async function autoLoadBridgeRobotGlb(
    bridgeHttpUrl: string,
    loader: Pick<GlbModelLoader, 'load'>,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<{availableUrl: string|null; loaded: boolean}> {
  const availableUrl = await fetchBridgeRobotGlbUrl(bridgeHttpUrl, options);
  if (!availableUrl || options?.signal?.aborted) {
    return {availableUrl: null, loaded: false};
  }
  const source = await fetchRobotGlbSource(availableUrl, options);
  if (!source || options?.signal?.aborted) {
    return {availableUrl, loaded: false};
  }
  await loader.load(source);
  return {availableUrl, loaded: true};
}
