// Shared self-contained glTF binary (GLB 2.0) validation, Three.js loading,
// resource disposal, bounded bridge fetching, and async load coordination for
// the 3D viewport's field and robot models (REQ-DEV-42, REQ-DEV-56).

import * as THREE from 'three';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';

import {
  isSafeRelativeBridgePath,
  parseGlbCapabilityPath
} from '../../data/disabled_writes';

export {isSafeRelativeBridgePath, parseGlbCapabilityPath};

// glTF's +Y up turned to talOS's Z-up frame (+X forward, +Y left, +Z up) about
// +X: maps glTF (x, y, z) to Z-up (x, -z, y).
export const GLTF_Y_UP_TO_Z_UP_ROTATION_X = Math.PI / 2;

// Upper bound on any self-contained GLB model (64 MiB): far above real field
// or robot CAD exports while preventing multi-gigabyte allocations from corrupt
// or accidental picks.
export const MAX_GLB_MODEL_BYTES = 64 * 1024 * 1024;

const GLB_MAGIC = 0x46546c67;       // "glTF"
const GLB_VERSION = 2;
const GLB_CHUNK_JSON = 0x4e4f534a;  // "JSON"
const GLB_HEADER_BYTES = 12;
const GLB_CHUNK_HEADER_BYTES = 8;

export type GlbFetchFn = (
    url: string, init?: {cache?: RequestCache; signal?: AbortSignal}) => Promise<Response>;

export type GlbModelSource = {
  readonly size: number;
  arrayBuffer(): Promise<ArrayBuffer>;
};

export type GlbModelCallbacks = {
  onLoad(scene: THREE.Group): void;
  onError(message: string): void;
};

// Validates a GLB 2.0 binary header, chunk framing, JSON chunk, and
// self-containedness (zero external buffer/image URIs; only embedded BIN chunks
// or `data:` URIs are accepted) before handing bytes to Three.js's GLTFLoader.
export function validateGlb(
    glb: ArrayBuffer,
    maxBytes = MAX_GLB_MODEL_BYTES,
    label = 'Model'): void {
  const total = glb.byteLength;
  if (total < GLB_HEADER_BYTES + GLB_CHUNK_HEADER_BYTES || total > maxBytes)
    throw Error('Invalid GLB size');
  const view = new DataView(glb);
  if (view.getUint32(0, true) !== GLB_MAGIC)
    throw Error('Not a GLB binary');
  if (view.getUint32(4, true) !== GLB_VERSION)
    throw Error('Unsupported GLB version');
  const declaredLength = view.getUint32(8, true);
  if (declaredLength !== total)
    throw Error('Truncated or mismatched GLB length');

  let offset = GLB_HEADER_BYTES;
  let jsonBytes: Uint8Array|null = null;
  while (offset < total) {
    if (total - offset < GLB_CHUNK_HEADER_BYTES)
      throw Error('Truncated GLB chunk header');
    const chunkLength = view.getUint32(offset, true);
    const chunkType = view.getUint32(offset + 4, true);
    offset += GLB_CHUNK_HEADER_BYTES;
    if (chunkLength > total - offset)
      throw Error('Truncated GLB chunk');
    if (jsonBytes === null) {
      if (chunkType !== GLB_CHUNK_JSON || chunkLength === 0)
        throw Error('GLB must begin with a non-empty JSON chunk');
      jsonBytes = new Uint8Array(glb, offset, chunkLength);
    }
    offset += chunkLength;
  }
  if (!jsonBytes) throw Error('GLB missing JSON chunk');

  let parsed: unknown;
  try {
    const text = new TextDecoder('utf-8', {fatal: true}).decode(jsonBytes);
    parsed = JSON.parse(text);
  } catch {
    throw Error('Malformed GLB JSON');
  }
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed))
    throw Error('Malformed GLB JSON root');
  const doc = parsed as Record<string, unknown>;
  for (const key of ['buffers', 'images'] as const) {
    const entries = doc[key];
    if (entries === undefined) continue;
    if (!Array.isArray(entries)) throw Error(`Malformed GLB ${key}`);
    for (const entry of entries) {
      if (!entry || typeof entry !== 'object' || Array.isArray(entry))
        throw Error(`Malformed GLB ${key} entry`);
      const uri = (entry as Record<string, unknown>).uri;
      if (uri !== undefined && (typeof uri !== 'string' || !uri.startsWith('data:')))
        throw Error(`${label} must be self-contained`);
    }
  }
}

type ResourceSets = {
  geometries: Set<THREE.BufferGeometry>;
  materials: Set<THREE.Material>;
  textures: Set<THREE.Texture>;
  instancedMeshes: Set<THREE.InstancedMesh>;
  skeletons: Set<THREE.Skeleton>;
};

function collectResources(root: THREE.Object3D): ResourceSets {
  const geometries = new Set<THREE.BufferGeometry>();
  const materials = new Set<THREE.Material>();
  const textures = new Set<THREE.Texture>();
  const instancedMeshes = new Set<THREE.InstancedMesh>();
  const skeletons = new Set<THREE.Skeleton>();

  const collectTexture = (value: unknown) => {
    if (value instanceof THREE.Texture) {
      textures.add(value);
    } else if (Array.isArray(value)) {
      for (const item of value) {
        if (item instanceof THREE.Texture) textures.add(item);
      }
    }
  };

  root.traverse(object => {
    if (object instanceof THREE.InstancedMesh) instancedMeshes.add(object);
    if (object instanceof THREE.SkinnedMesh && object.skeleton)
      skeletons.add(object.skeleton);
    if (object instanceof THREE.Mesh || object instanceof THREE.Line ||
        object instanceof THREE.Points) {
      if (object.geometry instanceof THREE.BufferGeometry)
        geometries.add(object.geometry);
    }
    if (object instanceof THREE.Mesh || object instanceof THREE.Line ||
        object instanceof THREE.Points || object instanceof THREE.Sprite) {
      const raw: THREE.Material|THREE.Material[]|null|undefined = object.material;
      const mats = Array.isArray(raw) ? raw : raw ? [raw] : [];
      for (const material of mats) {
        if (!material) continue;
        materials.add(material);
        for (const value of Object.values(material)) collectTexture(value);
        if (material instanceof THREE.ShaderMaterial && material.uniforms) {
          for (const uniform of Object.values(material.uniforms)) {
            if (uniform && typeof uniform === 'object' && 'value' in uniform)
              collectTexture(uniform.value);
          }
        }
      }
    }
  });
  return {geometries, materials, textures, instancedMeshes, skeletons};
}

// Disposes every geometry, material, texture, skeleton and instanced-mesh
// buffer reachable from `model`, each unique resource once. When `exclude`
// is provided (e.g. a kept scene from a multi-scene GLB), resources shared
// with `exclude` are left intact.
export function disposeGlbModel(model: THREE.Object3D,
                                exclude?: THREE.Object3D): void {
  const target = collectResources(model);
  const keep = exclude ? collectResources(exclude) : null;
  const keepImages = new Set<unknown>();
  if (keep) {
    for (const tex of keep.textures) {
      if (tex.image) keepImages.add(tex.image);
    }
  }
  const closedImages = new Set<unknown>();
  for (const tex of target.textures) {
    if (keep?.textures.has(tex)) continue;
    tex.dispose();
    const img: unknown = tex.image;
    if (img && typeof img === 'object' && !keepImages.has(img) &&
        !closedImages.has(img) && 'close' in img &&
        typeof (img as {close: unknown}).close === 'function') {
      closedImages.add(img);
      (img as {close(): void}).close();
    }
  }
  for (const mat of target.materials) {
    if (!keep?.materials.has(mat)) mat.dispose();
  }
  for (const geo of target.geometries) {
    if (!keep?.geometries.has(geo)) geo.dispose();
  }
  for (const skeleton of target.skeletons) {
    if (!keep?.skeletons.has(skeleton)) skeleton.dispose();
  }
  for (const instanced of target.instancedMeshes) {
    if (!keep?.instancedMeshes.has(instanced)) instanced.dispose();
  }
}

export async function loadGlbScene(
    glb: ArrayBuffer,
    options: {
      rotationX: number;
      maxBytes?: number;
      label?: string;
    }): Promise<THREE.Group> {
  const maxBytes = options.maxBytes ?? MAX_GLB_MODEL_BYTES;
  const label = options.label ?? 'Model';
  validateGlb(glb, maxBytes, label);
  const gltf = await new GLTFLoader().parseAsync(glb, '');
  if (!gltf.scene) {
    for (const scene of gltf.scenes ?? []) {
      if (scene) disposeGlbModel(scene);
    }
    throw Error(`${label} contains no scene`);
  }
  for (const scene of gltf.scenes ?? []) {
    if (scene && scene !== gltf.scene) disposeGlbModel(scene, gltf.scene);
  }
  gltf.scene.rotation.x = options.rotationX;
  return gltf.scene;
}

// Fetches a GLB binary from `url` while enforcing a strict upper bound on both
// declared Content-Length and received byte length.
export async function fetchBoundedGlbBuffer(
    url: string,
    options?: {
      fetchFn?: GlbFetchFn;
      signal?: AbortSignal;
      maxBytes?: number;
      label?: string;
    }): Promise<ArrayBuffer> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  const maxBytes = options?.maxBytes ?? MAX_GLB_MODEL_BYTES;
  const label = options?.label ?? 'Model';
  const resp = await fetchFn(url, {cache: 'no-store', signal: options?.signal});
  if (!resp.ok) {
    throw Error(`${label} fetch failed (HTTP ${resp.status})`);
  }
  const rawLen = resp.headers?.get?.('content-length');
  if (rawLen) {
    const declared = Number(rawLen);
    if (Number.isFinite(declared) && declared > maxBytes) {
      throw Error(`${label} exceeds size limit`);
    }
  }
  const buf = await resp.arrayBuffer();
  if (buf.byteLength === 0) {
    throw Error(`${label} response is empty`);
  }
  if (buf.byteLength > maxBytes) {
    throw Error(`${label} exceeds size limit`);
  }
  return buf;
}

export type BridgeGlbSpec = {
  readonly capabilityKey: string;
  readonly defaultPath: string;
  readonly label: string;
  readonly maxBytes?: number;
};

// Fetches a same-origin bridge GLB binary while enforcing path confinement
// (relative `/...` only, zero CDN) and bounded byte size.
export async function fetchBridgeGlb(
    spec: Pick<BridgeGlbSpec, 'defaultPath'|'label'|'maxBytes'>,
    signal?: AbortSignal,
    options?: {
      bridgeHttpUrl?: string;
      path?: string;
      fetchFn?: GlbFetchFn;
    }): Promise<ArrayBuffer> {
  const path = options?.path ?? spec.defaultPath;
  if (!isSafeRelativeBridgePath(path)) {
    throw Error(`${spec.label} path must be same-origin relative`);
  }
  const url = `${options?.bridgeHttpUrl ?? ''}${path}`;
  return fetchBoundedGlbBuffer(url, {
    fetchFn: options?.fetchFn,
    signal,
    maxBytes: spec.maxBytes ?? MAX_GLB_MODEL_BYTES,
    label: spec.label
  });
}

// Queries `/api/capabilities` on the connected bridge and returns the
// same-origin URL for `spec.capabilityKey`, or null when unconfigured
// (avoiding speculative fetches and 404 console errors).
export async function fetchBridgeGlbUrl(
    bridgeHttpUrl: string,
    spec: Pick<BridgeGlbSpec, 'capabilityKey'|'defaultPath'>,
    options?: {fetchFn?: GlbFetchFn; signal?: AbortSignal}):
    Promise<string|null> {
  const fetchFn = options?.fetchFn ?? globalThis.fetch;
  try {
    const resp = await fetchFn(`${bridgeHttpUrl}/api/capabilities`, {
      cache: 'no-store',
      signal: options?.signal
    });
    if (!resp.ok) return null;
    const raw: unknown = await resp.json();
    const path =
        parseGlbCapabilityPath(raw, spec.capabilityKey, spec.defaultPath);
    return path ? `${bridgeHttpUrl}${path}` : null;
  } catch {
    return null;
  }
}

// Fetches a bridge-served GLB into a validated `GlbModelSource` suitable for
// `GlbModelLoader.load()`, returning null on any fetch or size failure.
export async function fetchGlbSource(
    url: string,
    options?: {
      fetchFn?: GlbFetchFn;
      signal?: AbortSignal;
      maxBytes?: number;
      label?: string;
    }): Promise<GlbModelSource|null> {
  try {
    const buf = await fetchBoundedGlbBuffer(url, options);
    return {
      size: buf.byteLength,
      arrayBuffer: async () => buf
    };
  } catch {
    return null;
  }
}

// Auto-loads a bridge-advertised GLB through `loader` when advertised by
// `/api/capabilities`, skipping the asset fetch completely when absent.
export async function autoLoadBridgeGlb(
    bridgeHttpUrl: string,
    loader: Pick<GlbModelLoader, 'load'>,
    spec: BridgeGlbSpec,
    options?: {fetchFn?: GlbFetchFn; signal?: AbortSignal}):
    Promise<{availableUrl: string|null; loaded: boolean}> {
  const availableUrl = await fetchBridgeGlbUrl(bridgeHttpUrl, spec, options);
  if (!availableUrl || options?.signal?.aborted) {
    return {availableUrl: null, loaded: false};
  }
  const source = await fetchGlbSource(availableUrl, {
    fetchFn: options?.fetchFn,
    signal: options?.signal,
    maxBytes: spec.maxBytes ?? MAX_GLB_MODEL_BYTES,
    label: spec.label
  });
  if (!source || options?.signal?.aborted) {
    return {availableUrl, loaded: false};
  }
  await loader.load(source);
  return {availableUrl, loaded: true};
}

// Coordinates asynchronous GLB model loads for the 3D viewport: rejects
// oversized picks before reading them into memory, cancels superseded loads
// and disposes their parsed scenes immediately, keeps the previous model on
// error, and disposes every owned model on swap or unmount (even one that
// resolved before React committed it).
export class GlbModelLoader {
  private request = 0;
  private active = true;
  private readonly owned = new Set<THREE.Group>();

  constructor(
      private readonly callbacks: GlbModelCallbacks,
      private readonly parse: (glb: ArrayBuffer) => Promise<THREE.Group>,
      private readonly maxBytes = MAX_GLB_MODEL_BYTES,
      private readonly errorMessage = 'Could not load model') {}

  async load(source: GlbModelSource): Promise<void> {
    if (!this.active) return;
    const id = ++this.request;
    if (!Number.isFinite(source.size) || source.size <= 0 ||
        source.size > this.maxBytes) {
      this.callbacks.onError(this.errorMessage);
      return;
    }
    try {
      const buffer = await source.arrayBuffer();
      if (!this.active || id !== this.request) return;
      const scene = await this.parse(buffer);
      if (!this.active || id !== this.request) {
        disposeGlbModel(scene);
        return;
      }
      this.owned.add(scene);
      this.callbacks.onLoad(scene);
    } catch {
      if (this.active && id === this.request)
        this.callbacks.onError(this.errorMessage);
    }
  }

  cancel(): void {
    this.request++;
  }

  retain(current: THREE.Group|null): void {
    for (const model of this.owned) {
      if (model !== current) {
        this.owned.delete(model);
        disposeGlbModel(model);
      }
    }
  }

  destroy(): void {
    this.active = false;
    this.request++;
    for (const model of this.owned) disposeGlbModel(model);
    this.owned.clear();
  }
}
