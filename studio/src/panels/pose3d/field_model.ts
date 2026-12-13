// The 3D viewport's field model: a self-contained glTF binary (Y-up, metres)
// turned into the viewport's Z-up field frame. The panel and its test load
// a GLB through this one function, so the test holds the panel's frame.

import type * as THREE from 'three';

import type {Pose} from '../../core';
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

// glTF's +y up turned to the field frame's +z up, about x. What else the
// viewport draws in the field frame (the game pieces, data/pieces.ts) needs
// no turn.
export const FIELD_MODEL_ROTATION_X = GLTF_Y_UP_TO_Z_UP_ROTATION_X;

// Upper bound on a user-selected field GLB (64 MiB): far above any real
// field model while preventing multi-gigabyte allocations from corrupt or
// accidental picks.
export const MAX_FIELD_MODEL_BYTES = MAX_GLB_MODEL_BYTES;

export function isFinitePose(pose: Pose): boolean {
  return Number.isFinite(pose.x) && Number.isFinite(pose.y) &&
      Number.isFinite(pose.z) && Number.isFinite(pose.roll) &&
      Number.isFinite(pose.pitch) && Number.isFinite(pose.yaw);
}

// Disposes every geometry, material, texture, skeleton and instanced-mesh
// buffer reachable from `model`, each unique resource once. When `exclude`
// is provided (e.g. a kept scene from a multi-scene GLB), resources shared
// with `exclude` are left intact.
export function disposeFieldModel(model: THREE.Object3D,
                                  exclude?: THREE.Object3D): void {
  disposeGlbModel(model, exclude);
}

export async function loadFieldModel(glb: ArrayBuffer): Promise<THREE.Group> {
  return loadGlbScene(glb, {
    rotationX: FIELD_MODEL_ROTATION_X,
    maxBytes: MAX_FIELD_MODEL_BYTES,
    label: 'Field model'
  });
}

export type FieldModelSource = GlbModelSource;
export type FieldModelCallbacks = GlbModelCallbacks;

export class FieldModelLoader extends GlbModelLoader {
  constructor(
      callbacks: FieldModelCallbacks,
      parse: (glb: ArrayBuffer) => Promise<THREE.Group> = loadFieldModel) {
    super(callbacks, parse, MAX_FIELD_MODEL_BYTES, 'Could not load model');
  }
}

export type FieldGlbFetchFn = GlbFetchFn;

// Suppresses duplicate primitive static field geometry while a GLB field model
// is loaded to avoid z-fighting; robot, wheels, cameras, AprilTags, and dynamic
// game pieces stay visible.
export function shouldRenderSimFieldScene(
    layerEnabled: boolean, hasSimScene: boolean, hasGlbModel: boolean): boolean {
  return layerEnabled && hasSimScene && !hasGlbModel;
}

// Queries `/api/capabilities` on the connected bridge and returns the same-origin
// URL for the configured field `.glb`, or null when unconfigured (avoiding any
// speculative `/field.glb` fetch and zero 404 console errors).
export async function fetchBridgeFieldGlbUrl(
    bridgeHttpUrl: string,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}): Promise<string|null> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  try {
    const resp = await fetchFn(`${bridgeHttpUrl}/api/capabilities`, {
      cache: 'no-store',
      signal: options?.signal
    });
    if (!resp.ok) return null;
    const raw: unknown = await resp.json();
    if (!raw || typeof raw !== 'object' || Array.isArray(raw)) return null;
    const fieldGlb = (raw as Record<string, unknown>).field_glb;
    if (!isSafeRelativeBridgePath(fieldGlb)) {
      return null;
    }
    return `${bridgeHttpUrl}${fieldGlb}`;
  } catch {
    return null;
  }
}

// Fetches a bridge-served field `.glb` into a validated `FieldModelSource`
// suitable for `FieldModelLoader.load()`.
export async function fetchFieldGlbSource(
    url: string,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}):
    Promise<FieldModelSource|null> {
  try {
    const buf = await fetchBoundedGlbBuffer(url, {
      fetchFn: options?.fetchFn,
      signal: options?.signal,
      maxBytes: MAX_FIELD_MODEL_BYTES,
      label: 'Field model'
    });
    return {
      size: buf.byteLength,
      arrayBuffer: async () => buf
    };
  } catch {
    return null;
  }
}

// Auto-loads a configured bridge field `.glb` through `FieldModelLoader` when
// advertised by `/api/capabilities`, skipping `/field.glb` entirely when absent.
export async function autoLoadBridgeFieldGlb(
    bridgeHttpUrl: string,
    loader: Pick<FieldModelLoader, 'load'>,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}):
    Promise<{availableUrl: string|null; loaded: boolean}> {
  const availableUrl = await fetchBridgeFieldGlbUrl(bridgeHttpUrl, options);
  if (!availableUrl || options?.signal?.aborted) {
    return {availableUrl: null, loaded: false};
  }
  const source = await fetchFieldGlbSource(availableUrl, options);
  if (!source || options?.signal?.aborted) {
    return {availableUrl, loaded: false};
  }
  await loader.load(source);
  return {availableUrl, loaded: true};
}
