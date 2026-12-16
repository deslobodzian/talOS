// The 3D viewport's robot model: a self-contained glTF binary (Y-up, metres,
// origin on carpet under frame center) turned into the robot's Z-up chassis
// frame (+X forward, +Y left, +Z up) and mounted inside the live 6-DoF chassis
// group (REQ-DEV-42, REQ-DEV-56). Thin domain wrapper over `./glb_model`.

import type * as THREE from 'three';

import {DEFAULT_BRIDGE_ROBOT_GLB_PATH} from '../../data/disabled_writes';
import {
  autoLoadBridgeGlb,
  disposeGlbModel,
  fetchBridgeGlb,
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

// glTF's +Y up rotated +pi/2 about +X into the robot's Z-up chassis frame
// (origin on carpet under frame center).
export const ROBOT_MODEL_ROTATION_X = GLTF_Y_UP_TO_Z_UP_ROTATION_X;

// Upper bound on a robot GLB (64 MiB), matching the field GLB cap.
export const MAX_ROBOT_MODEL_BYTES = MAX_GLB_MODEL_BYTES;

// Default same-origin route served by studio_bridge when a robot GLB is configured.
export {DEFAULT_BRIDGE_ROBOT_GLB_PATH};

const ROBOT_GLB_SPEC: BridgeGlbSpec = {
  capabilityKey: 'robot_glb',
  defaultPath: DEFAULT_BRIDGE_ROBOT_GLB_PATH,
  label: 'Robot model',
  maxBytes: MAX_ROBOT_MODEL_BYTES
};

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
    label: ROBOT_GLB_SPEC.label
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

// Suppresses duplicate procedural swerve tire/spoke/hub meshes while a loaded
// robot GLB carries its own articulated swerve wheel bindings so wheels never
// double-render or Z-fight (vertical normal-force load bars stay available).
export function shouldRenderProceduralSwerveWheels(
    hasRobotGlbModel: boolean,
    hasArticulatedGlbWheels: boolean): boolean {
  return !(hasRobotGlbModel && hasArticulatedGlbWheels);
}

export function parseRobotGlbCapabilityPath(raw: unknown): string|null {
  return parseGlbCapabilityPath(
      raw, ROBOT_GLB_SPEC.capabilityKey, ROBOT_GLB_SPEC.defaultPath);
}

export function hasRobotGlbCapability(raw: unknown): boolean {
  return parseRobotGlbCapabilityPath(raw) !== null;
}

export async function fetchBridgeRobotModel(
    signal?: AbortSignal,
    options?: {
      bridgeHttpUrl?: string;
      path?: string;
      fetchFn?: RobotGlbFetchFn;
    }): Promise<ArrayBuffer> {
  return fetchBridgeGlb(ROBOT_GLB_SPEC, signal, options);
}

export async function fetchBridgeRobotGlbUrl(
    bridgeHttpUrl: string,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<string|null> {
  return fetchBridgeGlbUrl(bridgeHttpUrl, ROBOT_GLB_SPEC, options);
}

export async function fetchRobotGlbSource(
    url: string,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<RobotModelSource|null> {
  return fetchGlbSource(url, {
    ...options,
    maxBytes: MAX_ROBOT_MODEL_BYTES,
    label: ROBOT_GLB_SPEC.label
  });
}

export async function autoLoadBridgeRobotGlb(
    bridgeHttpUrl: string,
    loader: Pick<GlbModelLoader, 'load'>,
    options?: {fetchFn?: RobotGlbFetchFn; signal?: AbortSignal}):
    Promise<{availableUrl: string|null; loaded: boolean}> {
  return autoLoadBridgeGlb(bridgeHttpUrl, loader, ROBOT_GLB_SPEC, options);
}
