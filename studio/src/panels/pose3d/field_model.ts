// The 3D viewport's field model: a self-contained glTF binary (Y-up, metres)
// turned into the viewport's Z-up field frame. Thin domain wrapper over
// `./glb_model` so field and robot GLB loading share one audited path.

import type * as THREE from 'three';

import type {Pose} from '../../core';
import {DEFAULT_BRIDGE_FIELD_GLB_PATH} from '../../data/disabled_writes';
import {
  autoLoadBridgeGlb,
  disposeGlbModel,
  fetchBridgeGlbUrl,
  fetchGlbSource,
  GLTF_Y_UP_TO_Z_UP_ROTATION_X,
  GlbModelLoader,
  loadGlbScene,
  MAX_GLB_MODEL_BYTES,
  parseGlbCapabilityPath,
  type BridgeGlbSpec,
  type GlbFetchFn,
  type GlbModelCallbacks,
  type GlbModelSource
} from './glb_model';

// glTF's +y up turned to the field frame's +z up, about x. What else the
// viewport draws in the field frame (the game pieces, data/pieces.ts) needs
// no turn.
export const FIELD_MODEL_ROTATION_X = GLTF_Y_UP_TO_Z_UP_ROTATION_X;

// Upper bound on a user-selected field GLB (64 MiB).
export const MAX_FIELD_MODEL_BYTES = MAX_GLB_MODEL_BYTES;

// Default same-origin route served by studio_bridge when a field GLB is configured.
export {DEFAULT_BRIDGE_FIELD_GLB_PATH};

const FIELD_GLB_SPEC: BridgeGlbSpec = {
  capabilityKey: 'field_glb',
  defaultPath: DEFAULT_BRIDGE_FIELD_GLB_PATH,
  label: 'Field model',
  maxBytes: MAX_FIELD_MODEL_BYTES
};

export type FieldModelSource = GlbModelSource;
export type FieldModelCallbacks = GlbModelCallbacks;
export type FieldGlbFetchFn = GlbFetchFn;

export function isFinitePose(pose: Pose): boolean {
  return Number.isFinite(pose.x) && Number.isFinite(pose.y) &&
      Number.isFinite(pose.z) && Number.isFinite(pose.roll) &&
      Number.isFinite(pose.pitch) && Number.isFinite(pose.yaw);
}

export function disposeFieldModel(model: THREE.Object3D,
                                  exclude?: THREE.Object3D): void {
  disposeGlbModel(model, exclude);
}

export async function loadFieldModel(glb: ArrayBuffer): Promise<THREE.Group> {
  return loadGlbScene(glb, {
    rotationX: FIELD_MODEL_ROTATION_X,
    maxBytes: MAX_FIELD_MODEL_BYTES,
    label: FIELD_GLB_SPEC.label
  });
}

export class FieldModelLoader extends GlbModelLoader {
  constructor(
      callbacks: FieldModelCallbacks,
      parse: (glb: ArrayBuffer) => Promise<THREE.Group> = loadFieldModel) {
    super(callbacks, parse, MAX_FIELD_MODEL_BYTES, 'Could not load model');
  }
}

// Suppresses duplicate primitive static field geometry while a GLB field model
// is loaded to avoid z-fighting; robot, wheels, cameras, AprilTags, and dynamic
// game pieces stay visible.
export function shouldRenderSimFieldScene(
    layerEnabled: boolean, hasSimScene: boolean, hasGlbModel: boolean): boolean {
  return layerEnabled && hasSimScene && !hasGlbModel;
}

export function parseFieldGlbCapabilityPath(raw: unknown): string|null {
  return parseGlbCapabilityPath(
      raw, FIELD_GLB_SPEC.capabilityKey, FIELD_GLB_SPEC.defaultPath);
}

export function hasFieldGlbCapability(raw: unknown): boolean {
  return parseFieldGlbCapabilityPath(raw) !== null;
}

export async function fetchBridgeFieldGlbUrl(
    bridgeHttpUrl: string,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}):
    Promise<string|null> {
  return fetchBridgeGlbUrl(bridgeHttpUrl, FIELD_GLB_SPEC, options);
}

export async function fetchFieldGlbSource(
    url: string,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}):
    Promise<FieldModelSource|null> {
  return fetchGlbSource(url, {
    ...options,
    maxBytes: MAX_FIELD_MODEL_BYTES,
    label: FIELD_GLB_SPEC.label
  });
}

export async function autoLoadBridgeFieldGlb(
    bridgeHttpUrl: string,
    loader: Pick<FieldModelLoader, 'load'>,
    options?: {fetchFn?: FieldGlbFetchFn; signal?: AbortSignal}):
    Promise<{availableUrl: string|null; loaded: boolean}> {
  return autoLoadBridgeGlb(bridgeHttpUrl, loader, FIELD_GLB_SPEC, options);
}
