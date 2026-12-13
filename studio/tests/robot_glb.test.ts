// Unit tests for Studio's 3D viewport robot GLB loader, disposal, bridge
// auto-load, and `/api/capabilities` `robot_glb` parsing (REQ-DEV-42,
// REQ-DEV-56). Uses Node's built-in test runner (`node:test`) matching the
// rest of Studio's test suite.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import * as THREE from 'three';

import {parseSimCapabilities} from '../src/data/sim_ds';
import {
  autoLoadBridgeRobotGlb,
  DEFAULT_BRIDGE_ROBOT_GLB_PATH,
  disposeRobotModel,
  fetchBridgeRobotModel,
  hasRobotGlbCapability,
  loadRobotModel,
  MAX_ROBOT_MODEL_BYTES,
  parseRobotGlbCapabilityPath,
  ROBOT_MODEL_ROTATION_X,
  RobotModelLoader,
  shouldRenderProceduralRobotBody
} from '../src/panels/pose3d/robot_model';

const TOLERANCE_M = 0.001;

function near(actual: number, expected: number, what: string): void {
  assert.ok(Math.abs(actual - expected) <= TOLERANCE_M,
            `${what}: ${actual} m, expected ${expected} m`);
}

function nearBox(
    actual: THREE.Box3, min: number[], max: number[], what: string): void {
  actual.min.toArray().forEach((v, i) => near(v, min[i], `${what} min[${i}]`));
  actual.max.toArray().forEach((v, i) => near(v, max[i], `${what} max[${i}]`));
}

function makeGlb(doc: unknown, bin?: Uint8Array): ArrayBuffer {
  const rawJson = new TextEncoder().encode(JSON.stringify(doc));
  const jsonPad = (4 - (rawJson.length % 4)) % 4;
  const jsonLen = rawJson.length + jsonPad;
  const binPad = bin ? (4 - (bin.length % 4)) % 4 : 0;
  const binLen = bin ? bin.length + binPad : 0;
  const total = 12 + 8 + jsonLen + (bin ? 8 + binLen : 0);
  const out = new Uint8Array(total);
  const view = new DataView(out.buffer);
  view.setUint32(0, 0x46546c67, true);  // "glTF"
  view.setUint32(4, 2, true);
  view.setUint32(8, total, true);
  view.setUint32(12, jsonLen, true);
  view.setUint32(16, 0x4e4f534a, true);  // "JSON"
  out.set(rawJson, 20);
  out.fill(0x20, 20 + rawJson.length, 20 + jsonLen);
  if (bin) {
    const at = 20 + jsonLen;
    view.setUint32(at, binLen, true);
    view.setUint32(at + 4, 0x004e4942, true);  // "BIN\0"
    out.set(bin, at + 8);
  }
  return out.buffer;
}

function triangleBin(): Uint8Array {
  const bytes = new Uint8Array(36);
  const view = new DataView(bytes.buffer);
  const coords = [0, 0, 0, 0.4, 0, 0, 0, 0.5, 0];
  coords.forEach((v, i) => view.setFloat32(i * 4, v, true));
  return bytes;
}

function triangleGlb(multiScene = false): ArrayBuffer {
  const bin = triangleBin();
  return makeGlb({
    asset: {version: '2.0'},
    scene: 0,
    scenes: multiScene ? [{nodes: [0]}, {nodes: [1]}] : [{nodes: [0]}],
    nodes: multiScene ?
        [{name: 'chassis', mesh: 0}, {name: 'unused', mesh: 1}] :
        [{name: 'chassis', mesh: 0}],
    meshes: multiScene ?
        [
          {primitives: [{attributes: {POSITION: 0}}]},
          {primitives: [{attributes: {POSITION: 0}}]}
        ] :
        [{primitives: [{attributes: {POSITION: 0}}]}],
    accessors: [{
      bufferView: 0, componentType: 5126, count: 3, type: 'VEC3',
      min: [0, 0, 0], max: [0.4, 0.5, 0]
    }],
    bufferViews: [{buffer: 0, byteOffset: 0, byteLength: 36, target: 34962}],
    buffers: [{byteLength: 36}]
  }, bin);
}

// Two asymmetric meshes in glTF Y-up meters (origin on carpet under frame
// center): ROBOT_MODEL_ROTATION_X (+pi/2 about +X) maps glTF (x, y, z) to
// chassis Z-up (x, -z, y) so glTF +Y up becomes chassis +Z up.
const MAST_TRANSLATION = [0.2, 0.3, -0.15];
const ROBOT_MESHES: Array<{name: string; gltf: number[][]; chassis: number[][]}> = [
  {
    name: 'frame_plate',
    gltf: [[-0.35, 0.05, 0.30], [0.35, 0.05, -0.30], [0.10, 0.25, -0.10]],
    chassis: [[-0.35, -0.30, 0.05], [0.35, 0.30, 0.05], [0.10, 0.10, 0.25]]
  },
  {
    // With MAST_TRANSLATION these land in glTF at (0.2, 0.3, -0.15),
    // (0.3, 0.3, -0.15), (0.2, 0.8, -0.05).
    name: 'mast',
    gltf: [[0, 0, 0], [0.1, 0, 0], [0, 0.5, 0.1]],
    chassis: [[0.2, 0.15, 0.3], [0.3, 0.15, 0.3], [0.2, 0.05, 0.8]]
  }
];
const GLTF_UP = [0, 1, 0];
const CHASSIS_UP = [0, 0, 1];

function robotModelGlb(): ArrayBuffer {
  const VIEW_BYTES = 36;
  const bin = new Uint8Array(ROBOT_MESHES.length * 2 * VIEW_BYTES);
  const data = new DataView(bin.buffer);
  const accessors: unknown[] = [];
  const bufferViews: unknown[] = [];
  ROBOT_MESHES.forEach((mesh, m) => {
    const normals = mesh.gltf.map(() => GLTF_UP);
    [mesh.gltf, normals].forEach((vectors, k) => {
      const index = 2 * m + k;
      const at = index * VIEW_BYTES;
      vectors.flat().forEach((v, i) => data.setFloat32(at + i * 4, v, true));
      bufferViews.push({
        buffer: 0, byteOffset: at, byteLength: VIEW_BYTES, target: 34962
      });
      const axis = (i: number) => vectors.map(p => p[i]);
      accessors.push({
        bufferView: index, componentType: 5126, count: 3, type: 'VEC3',
        min: [0, 1, 2].map(i => Math.min(...axis(i))),
        max: [0, 1, 2].map(i => Math.max(...axis(i)))
      });
    });
  });
  return makeGlb({
    asset: {version: '2.0'},
    scene: 0,
    scenes: [{nodes: [0, 1]}],
    nodes: [
      {name: 'frame_plate', mesh: 0},
      {name: 'mast', mesh: 1, translation: MAST_TRANSLATION}
    ],
    meshes: ROBOT_MESHES.map((_, m) => ({
      primitives: [{attributes: {POSITION: 2 * m, NORMAL: 2 * m + 1}}]
    })),
    accessors,
    bufferViews,
    buffers: [{byteLength: bin.length}]
  }, bin);
}

function trackDispose(target: {dispose(): void}): () => number {
  let count = 0;
  const orig = target.dispose.bind(target);
  target.dispose = () => {
    count++;
    orig();
  };
  return () => count;
}

function deferred<T>() {
  let resolve!: (value: T) => void;
  let reject!: (reason?: unknown) => void;
  const promise = new Promise<T>((res, rej) => {
    resolve = res;
    reject = rej;
  });
  return {promise, resolve, reject};
}

// REQ-DEV-42, REQ-DEV-56
test('loadRobotModel rotates self-contained GLB from Y-up into robot Z-up chassis frame', async () => {
  assert.equal(ROBOT_MODEL_ROTATION_X, Math.PI / 2);
  const scene = await loadRobotModel(robotModelGlb());
  assert.equal(scene.rotation.x, ROBOT_MODEL_ROTATION_X);
  scene.updateMatrixWorld(true);

  for (const {name, chassis} of ROBOT_MESHES) {
    const object = scene.getObjectByName(name);
    assert.ok(object, `missing node ${name}`);
    const meshes: THREE.Mesh[] = [];
    object.traverse(o => {
      if (o instanceof THREE.Mesh) meshes.push(o);
    });
    assert.equal(meshes.length, 1);
    const mesh = meshes[0];
    const position = mesh.geometry.getAttribute('position');
    const normal = mesh.geometry.getAttribute('normal');
    assert.equal(position.count, chassis.length);
    assert.ok(normal);
    chassis.forEach((expected, v) => {
      const p = new THREE.Vector3().fromBufferAttribute(position, v)
                    .applyMatrix4(mesh.matrixWorld);
      p.toArray().forEach((c, i) => near(c, expected[i], `${name} vertex ${v}[${i}]`));
      const n = new THREE.Vector3().fromBufferAttribute(normal, v)
                    .transformDirection(mesh.matrixWorld);
      n.toArray().forEach((c, i) => near(c, CHASSIS_UP[i], `${name} normal ${v}[${i}]`));
    });
  }

  nearBox(new THREE.Box3().setFromObject(scene),
          [-0.35, -0.30, 0.05], [0.35, 0.30, 0.80], 'robot scene');
  disposeRobotModel(scene);

  // Multi-scene GLB keeps only the default scene and disposes unused scenes.
  const multi = await loadRobotModel(triangleGlb(true));
  assert.ok(multi.getObjectByName('chassis'));
  assert.equal(multi.getObjectByName('unused'), undefined);
  disposeRobotModel(multi);
});

// REQ-DEV-42, REQ-DEV-56
test('loadRobotModel rejects external URIs, corrupt/truncated headers, oversize buffers, and scene-less GLBs', async () => {
  await assert.rejects(() => loadRobotModel(new ArrayBuffer(0)), /Invalid GLB size/);
  await assert.rejects(() => loadRobotModel(new ArrayBuffer(12)), /Invalid GLB size/);

  // Oversize buffer (> 64 MiB) rejected before parsing.
  const fakeOversize = {byteLength: MAX_ROBOT_MODEL_BYTES + 1} as ArrayBuffer;
  await assert.rejects(() => loadRobotModel(fakeOversize), /Invalid GLB size/);

  // Bad magic & unsupported version.
  const badMagic = new Uint8Array(triangleGlb());
  badMagic[0] = 0x00;
  await assert.rejects(() => loadRobotModel(badMagic.buffer), /Not a GLB binary/);

  const badVersion = new Uint8Array(triangleGlb());
  new DataView(badVersion.buffer).setUint32(4, 1, true);
  await assert.rejects(() => loadRobotModel(badVersion.buffer), /Unsupported GLB version/);

  // Truncated declared length & truncated chunk.
  await assert.rejects(
      () => loadRobotModel(triangleGlb().slice(0, 28)),
      /Truncated or mismatched GLB length/);

  const badChunk = new Uint8Array(24);
  const bcView = new DataView(badChunk.buffer);
  bcView.setUint32(0, 0x46546c67, true);
  bcView.setUint32(4, 2, true);
  bcView.setUint32(8, 24, true);
  bcView.setUint32(12, 100, true);
  bcView.setUint32(16, 0x4e4f534a, true);
  await assert.rejects(() => loadRobotModel(badChunk.buffer), /Truncated GLB chunk/);

  // External URIs on buffers or images are refused (zero CDN / offline-only).
  await assert.rejects(() => loadRobotModel(makeGlb({
    asset: {version: '2.0'}, scene: 0, scenes: [{}],
    buffers: [{byteLength: 4, uri: 'https://cdn.example/robot.bin'}]
  })), /Robot model must be self-contained/);

  await assert.rejects(() => loadRobotModel(makeGlb({
    asset: {version: '2.0'}, scene: 0, scenes: [{}],
    images: [{uri: '../decal.png'}]
  })), /Robot model must be self-contained/);

  // Scene-less GLB refused cleanly.
  await assert.rejects(() => loadRobotModel(makeGlb({
    asset: {version: '2.0'}, scenes: []
  })), /Robot model contains no scene/);
});

// REQ-DEV-42, REQ-DEV-56
test('disposeRobotModel disposes GPU resources once each while respecting exclusions', () => {
  const root = new THREE.Group();
  const kept = new THREE.Group();

  let imgClosed = 0;
  const tex = new THREE.Texture();
  (tex as {image: unknown}).image = {close() { imgClosed++; }};
  const texDisposed = trackDispose(tex);
  const geo = new THREE.BufferGeometry();
  const geoDisposed = trackDispose(geo);
  const mat = new THREE.MeshStandardMaterial({map: tex});
  const matDisposed = trackDispose(mat);
  root.add(new THREE.Mesh(geo, mat));
  root.add(new THREE.Mesh(geo, mat));

  const sharedGeo = new THREE.BufferGeometry();
  const sharedMat = new THREE.MeshStandardMaterial();
  const sharedGeoDisposed = trackDispose(sharedGeo);
  const sharedMatDisposed = trackDispose(sharedMat);
  root.add(new THREE.Mesh(sharedGeo, sharedMat));
  kept.add(new THREE.Mesh(sharedGeo, sharedMat));

  disposeRobotModel(root, kept);
  assert.equal(geoDisposed(), 1);
  assert.equal(matDisposed(), 1);
  assert.equal(texDisposed(), 1);
  assert.equal(imgClosed, 1);
  assert.equal(sharedGeoDisposed(), 0);
  assert.equal(sharedMatDisposed(), 0);

  disposeRobotModel(kept);
  assert.equal(sharedGeoDisposed(), 1);
  assert.equal(sharedMatDisposed(), 1);
});

// REQ-DEV-42, REQ-DEV-56
test('RobotModelLoader handles swaps, oversize picks, cancel, error recovery, and destroy', async () => {
  const makeTracked = () => {
    const group = new THREE.Group();
    const geo = new THREE.BufferGeometry();
    group.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial()));
    return {group, disposed: trackDispose(geo)};
  };

  let current: THREE.Group|null = null;
  let lastError = '';
  const pending: Array<ReturnType<typeof deferred<THREE.Group>>> = [];

  const loader = new RobotModelLoader(
      {
        onLoad(scene) {
          current = scene;
          lastError = '';
        },
        onError(msg) {
          lastError = msg;
        }
      },
      () => {
        const d = deferred<THREE.Group>();
        pending.push(d);
        return d.promise;
      });

  const settle = () => new Promise<void>(resolve => setImmediate(resolve));
  const okSource = {size: 128, arrayBuffer: async () => new ArrayBuffer(128)};

  // 1. Load model A and retain it.
  const loadA = loader.load(okSource);
  await settle();
  const sceneA = makeTracked();
  pending[0].resolve(sceneA.group);
  await loadA;
  assert.equal(current, sceneA.group);
  loader.retain(current);

  // 2. Oversized pick fails before reading arrayBuffer, preserving A.
  let readOversized = false;
  await loader.load({
    size: MAX_ROBOT_MODEL_BYTES + 1,
    arrayBuffer: async () => {
      readOversized = true;
      return new ArrayBuffer(0);
    }
  });
  assert.equal(readOversized, false);
  assert.equal(lastError, 'Could not load robot model');
  assert.equal(current, sceneA.group);
  assert.equal(sceneA.disposed(), 0);

  // 3. Cancel invalidates an in-flight load and disposes it when it resolves.
  const loadB = loader.load(okSource);
  await settle();
  loader.cancel();
  const sceneB = makeTracked();
  pending[1].resolve(sceneB.group);
  await loadB;
  assert.equal(sceneB.disposed(), 1);
  assert.equal(current, sceneA.group);

  // 4. Destroy disposes retained model.
  loader.destroy();
  assert.equal(sceneA.disposed(), 1);
});

// REQ-DEV-42, REQ-DEV-56
test('fetchBridgeRobotModel enforces bounded size, HTTP status, relative path, and AbortSignal', async () => {
  const glb = triangleGlb();
  const seen: Array<{url: string; signal?: AbortSignal}> = [];
  const controller = new AbortController();

  const fetched = await fetchBridgeRobotModel(controller.signal, {
    fetchFn: async (url, init) => {
      seen.push({url, signal: init?.signal});
      return new Response(glb, {
        status: 200,
        headers: {
          'Content-Type': 'model/gltf-binary',
          'Content-Length': String(glb.byteLength)
        }
      });
    }
  });
  assert.equal(seen.length, 1);
  assert.equal(seen[0].url, DEFAULT_BRIDGE_ROBOT_GLB_PATH);
  assert.equal(seen[0].signal, controller.signal);
  assert.equal(fetched.byteLength, glb.byteLength);

  // Rejects HTTP error.
  await assert.rejects(
      () => fetchBridgeRobotModel(undefined, {
        fetchFn: async () => new Response('', {status: 404})
      }),
      /HTTP 404/);

  // Rejects oversize Content-Length header before reading body.
  let bodyRead = false;
  await assert.rejects(
      () => fetchBridgeRobotModel(undefined, {
        fetchFn: async () => ({
          ok: true,
          status: 200,
          headers: new Headers({'Content-Length': String(MAX_ROBOT_MODEL_BYTES + 1)}),
          arrayBuffer: async () => {
            bodyRead = true;
            return new ArrayBuffer(0);
          }
        } as Response)
      }),
      /exceeds size limit/);
  assert.equal(bodyRead, false);

  // Rejects empty response body.
  await assert.rejects(
      () => fetchBridgeRobotModel(undefined, {
        fetchFn: async () => new Response(new Uint8Array(0), {status: 200})
      }),
      /empty/);

  // Rejects non-relative external paths (zero CDN).
  await assert.rejects(
      () => fetchBridgeRobotModel(undefined, {
        path: 'https://evil.example/robot.glb',
        fetchFn: async () => { throw Error('should not fetch'); }
      }),
      /same-origin relative/);
});

// REQ-DEV-42, REQ-DEV-56
test('/api/capabilities robot_glb parsing, autoLoadBridgeRobotGlb, and z-fighting suppression', async () => {
  // Capability parser accepts boolean true and same-origin relative path,
  // defaults to false/null when absent on older bridges, and rejects external URLs.
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: true}), '/robot.glb');
  assert.equal(hasRobotGlbCapability({robot_glb: true}), true);
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: '/robot.glb'}), '/robot.glb');
  assert.equal(hasRobotGlbCapability({robot_glb: '/robot.glb'}), true);
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: false}), null);
  assert.equal(hasRobotGlbCapability({robot_glb: false}), false);
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: null}), null);
  assert.equal(hasRobotGlbCapability({}), false);
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: 'https://cdn.example/robot.glb'}), null);
  assert.equal(parseRobotGlbCapabilityPath({robot_glb: '//cdn.example/robot.glb'}), null);

  // parseSimCapabilities remains backwards compatible when robot_glb is omitted,
  // and parses boolean or relative path robot_glb cleanly when present.
  assert.deepEqual(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: '/field.glb'}),
      {simulation: true, sim_ds_enabled: true, field_glb: '/field.glb'});
  assert.equal(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: null, robot_glb: true})?.robot_glb,
      true);
  assert.equal(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: null, robot_glb: '/robot.glb'})?.robot_glb,
      true);
  assert.equal(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: null, robot_glb: false})?.robot_glb,
      false);
  assert.equal(
      parseSimCapabilities({simulation: true, sim_ds_enabled: true, field_glb: null, robot_glb: 'https://evil.example/r.glb'})?.robot_glb,
      false);

  // 1a. Auto-load succeeds when /api/capabilities returns robot_glb: true.
  const glb = triangleGlb();
  const fetchedUrls: string[] = [];
  let loadedScene: THREE.Group|null = null;
  let loadError = '';
  const loader = new RobotModelLoader({
    onLoad(scene) { loadedScene = scene; },
    onError(msg) { loadError = msg; }
  });
  const okRes = await autoLoadBridgeRobotGlb('http://127.0.0.1:5800', loader, {
    fetchFn: async (url) => {
      fetchedUrls.push(url);
      if (url.endsWith('/api/capabilities')) {
        return new Response(JSON.stringify({robot_glb: true}), {status: 200});
      }
      if (url.endsWith('/robot.glb')) {
        return new Response(glb, {
          status: 200,
          headers: {'Content-Type': 'model/gltf-binary'}
        });
      }
      return new Response('', {status: 404});
    }
  });
  assert.deepEqual(fetchedUrls, [
    'http://127.0.0.1:5800/api/capabilities',
    'http://127.0.0.1:5800/robot.glb'
  ]);
  assert.deepEqual(okRes, {
    availableUrl: 'http://127.0.0.1:5800/robot.glb',
    loaded: true
  });
  assert.equal(loadError, '');
  assert.ok(loadedScene);
  assert.ok(Math.abs((loadedScene as THREE.Group).rotation.x - ROBOT_MODEL_ROTATION_X) < 1e-6);
  loader.destroy();

  // 1b. Auto-load also succeeds when /api/capabilities returns robot_glb: "/robot.glb"
  //     (matching studio_bridge's field_glb relative-path wire contract).
  const pathUrls: string[] = [];
  let pathLoaded: THREE.Group|null = null;
  const pathLoader = new RobotModelLoader({
    onLoad(scene) { pathLoaded = scene; },
    onError(msg) { assert.fail(`unexpected error: ${msg}`); }
  });
  const pathRes = await autoLoadBridgeRobotGlb('http://127.0.0.1:5800', pathLoader, {
    fetchFn: async (url) => {
      pathUrls.push(url);
      if (url.endsWith('/api/capabilities')) {
        return new Response(JSON.stringify({robot_glb: '/robot.glb'}), {status: 200});
      }
      if (url.endsWith('/robot.glb')) {
        return new Response(glb, {
          status: 200,
          headers: {'Content-Type': 'model/gltf-binary'}
        });
      }
      return new Response('', {status: 404});
    }
  });
  assert.deepEqual(pathUrls, [
    'http://127.0.0.1:5800/api/capabilities',
    'http://127.0.0.1:5800/robot.glb'
  ]);
  assert.deepEqual(pathRes, {
    availableUrl: 'http://127.0.0.1:5800/robot.glb',
    loaded: true
  });
  assert.ok(pathLoaded);
  assert.ok(Math.abs((pathLoaded as THREE.Group).rotation.x - ROBOT_MODEL_ROTATION_X) < 1e-6);
  pathLoader.destroy();

  // 2. Absent/false robot_glb skips /robot.glb completely (zero 404 console spam).
  const skippedUrls: string[] = [];
  let skipLoads = 0;
  const skipRes = await autoLoadBridgeRobotGlb('http://127.0.0.1:5800', {
    async load() { skipLoads++; }
  }, {
    fetchFn: async (url) => {
      skippedUrls.push(url);
      return new Response(JSON.stringify({field_glb: null}), {status: 200});
    }
  });
  assert.deepEqual(skippedUrls, ['http://127.0.0.1:5800/api/capabilities']);
  assert.deepEqual(skipRes, {availableUrl: null, loaded: false});
  assert.equal(skipLoads, 0);

  // 3. External URL in robot_glb is refused (zero CDN).
  const extRes = await autoLoadBridgeRobotGlb('http://127.0.0.1:5800', {
    async load() { assert.fail('must never load external robot_glb'); }
  }, {
    fetchFn: async () => new Response(
        JSON.stringify({robot_glb: 'https://evil.example/robot.glb'}),
        {status: 200})
  });
  assert.deepEqual(extRes, {availableUrl: null, loaded: false});

  // 4. Procedural chassis body hides when robot GLB is loaded to prevent z-fighting.
  assert.equal(shouldRenderProceduralRobotBody(false), true);
  assert.equal(shouldRenderProceduralRobotBody(true), false);
});
