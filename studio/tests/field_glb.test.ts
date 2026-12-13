// The 3D viewport's field model (REQ-DEV-42): a self-contained glTF binary
// (Y-up, metres) loaded through the panel's own loadFieldModel lands in the
// viewport's Z-up field frame. The model is built here, so the test needs no
// game's field and runs under `pnpm test` as under Bazel.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import {createElement} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import * as THREE from 'three';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {pose3dPanel} from '../src/panels/pose3d';
import {
  autoLoadBridgeFieldGlb,
  DEFAULT_BRIDGE_FIELD_GLB_PATH,
  disposeFieldModel,
  FIELD_MODEL_ROTATION_X,
  FieldModelLoader,
  hasFieldGlbCapability,
  isFinitePose,
  loadFieldModel,
  MAX_FIELD_MODEL_BYTES,
  parseFieldGlbCapabilityPath
} from '../src/panels/pose3d/field_model';

const MM = 0.001;

function near(actual: number, expected: number, what: string) {
  assert.ok(Math.abs(actual - expected) <= MM,
            `${what}: ${actual} m, expected ${expected} m`);
}

function nearBox(actual: THREE.Box3, min: number[], max: number[], what: string) {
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
  const coords = [0, 0, 0, 1, 0, 0, 0, 1, 0];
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
        [{name: 'tri', mesh: 0}, {name: 'unused', mesh: 1}] :
        [{name: 'tri', mesh: 0}],
    meshes: multiScene ?
        [
          {primitives: [{attributes: {POSITION: 0}}]},
          {primitives: [{attributes: {POSITION: 0}}]}
        ] :
        [{primitives: [{attributes: {POSITION: 0}}]}],
    accessors: [{
      bufferView: 0, componentType: 5126, count: 3, type: 'VEC3',
      min: [0, 0, 0], max: [1, 1, 0]
    }],
    bufferViews: [{buffer: 0, byteOffset: 0, byteLength: 36, target: 34962}],
    buffers: [{byteLength: 36}]
  }, bin);
}

// Two meshes, each one triangle with every normal glTF's up (0, 1, 0). The
// vertices are asymmetric on all three axes, so no mirror or wrong turn maps
// the set onto itself. "tab" sits under a node translation, so the turn must
// apply to the whole scene, node transforms included. Each vertex is listed
// with where it must land in the field frame: FIELD_MODEL_ROTATION_X, +pi/2
// about x, takes glTF (x, y, z) to field (x, -z, y), so glTF's up (+y)
// becomes the field's up (+z) and glTF's +z becomes the field's -y.
//
// The wrong implementations this catches: a loader that forgets the turn
// leaves "wedge" vertex 0 at (0.5, 0.25, 2) instead of (0.5, -2, 0.25); one
// that turns the wrong way (-pi/2: field (x, z, -y)) puts it at
// (0.5, 2, -0.25); one that turns each mesh about its own origin rather than
// the scene's leaves "tab" vertex 0 at its unturned translation
// (1.25, -0.5, 0.75) instead of (1.25, -0.75, -0.5).
const TAB_TRANSLATION = [1.25, -0.5, 0.75];
const MODEL: Array<{name: string; local: number[][]; field: number[][]}> = [
  {
    name: 'wedge',
    local: [[0.5, 0.25, 2.0], [3.0, 0.75, -1.0], [1.0, 1.5, -0.25]],
    field: [[0.5, -2.0, 0.25], [3.0, 1.0, 0.75], [1.0, 0.25, 1.5]]
  },
  {
    // With TAB_TRANSLATION these are, in glTF's frame, (1.25, -0.5, 0.75),
    // (1.75, -0.5, 0.75) and (1.25, -0.25, 0.25).
    name: 'tab',
    local: [[0, 0, 0], [0.5, 0, 0], [0, 0.25, -0.5]],
    field: [[1.25, -0.75, -0.5], [1.75, -0.75, -0.5], [1.25, -0.25, -0.25]]
  }
];
const GLTF_UP = [0, 1, 0];
const FIELD_UP = [0, 0, 1];

function modelGlb(): ArrayBuffer {
  // Per mesh, two buffer views: POSITION then NORMAL, 3 x VEC3 float each.
  const VIEW_BYTES = 36;
  const bin = new Uint8Array(MODEL.length * 2 * VIEW_BYTES);
  const data = new DataView(bin.buffer);
  const accessors: unknown[] = [];
  const bufferViews: unknown[] = [];
  MODEL.forEach((mesh, m) => {
    const normals = mesh.local.map(() => GLTF_UP);
    [mesh.local, normals].forEach((vectors, k) => {
      const index = 2 * m + k;
      const at = index * VIEW_BYTES;
      vectors.flat().forEach((v, i) => data.setFloat32(at + i * 4, v, true));
      bufferViews.push({buffer: 0, byteOffset: at, byteLength: VIEW_BYTES, target: 34962});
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
      {name: 'wedge', mesh: 0},
      {name: 'tab', mesh: 1, translation: TAB_TRANSLATION}
    ],
    meshes: MODEL.map((_, m) => ({
      primitives: [{attributes: {POSITION: 2 * m, NORMAL: 2 * m + 1}}]
    })),
    accessors,
    bufferViews,
    buffers: [{byteLength: bin.length}]
  }, bin);
}

// REQ-DEV-42
test('a field GLB\'s vertices land where the y-up to z-up turn puts them', async () => {
  const scene = await loadFieldModel(modelGlb());
  scene.updateMatrixWorld(true);
  for (const {name, field} of MODEL) {
    const object = scene.getObjectByName(name);
    assert.ok(object, `no node ${name}`);
    const meshes: THREE.Mesh[] = [];
    object.traverse(o => {
      if (o instanceof THREE.Mesh) meshes.push(o);
    });
    assert.equal(meshes.length, 1, `node ${name}'s meshes`);
    const mesh = meshes[0];
    const position = mesh.geometry.getAttribute('position');
    const normal = mesh.geometry.getAttribute('normal');
    assert.equal(position.count, field.length, `${name} vertex count`);
    assert.ok(normal, `${name} has no normals`);
    field.forEach((expected, v) => {
      const p = new THREE.Vector3().fromBufferAttribute(position, v)
                    .applyMatrix4(mesh.matrixWorld);
      p.toArray().forEach((c, i) => near(c, expected[i], `${name} vertex ${v}[${i}]`));
      // glTF's up is the field's up.
      const n = new THREE.Vector3().fromBufferAttribute(normal, v)
                    .transformDirection(mesh.matrixWorld);
      n.toArray().forEach((c, i) => near(c, FIELD_UP[i], `${name} normal ${v}[${i}]`));
    });
  }
  // The whole model's extent, from the field-frame vertices listed above.
  nearBox(new THREE.Box3().setFromObject(scene), [0.5, -2.0, -0.5], [3.0, 1.0, 1.5],
          'scene');
  // Every node is drawn, and nothing else, each a mesh with normals (a viewer
  // lights them).
  let meshes = 0;
  scene.traverse(object => {
    if (object instanceof THREE.Mesh) {
      meshes++;
      assert.ok(object.geometry.getAttribute('normal'), `${object.name} has no normals`);
    }
  });
  assert.equal(meshes, MODEL.length);
  disposeFieldModel(scene);
});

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

test('loadFieldModel rejects corrupt, truncated, non-self-contained, and scene-less GLBs, and loads valid GLBs into Z-up', async () => {
  // Empty and short buffers.
  await assert.rejects(() => loadFieldModel(new ArrayBuffer(0)), /Invalid GLB size/);
  await assert.rejects(() => loadFieldModel(new ArrayBuffer(12)), /Invalid GLB size/);

  // Wrong magic and wrong version.
  const badMagic = new Uint8Array(triangleGlb());
  badMagic[0] = 0x00;
  await assert.rejects(() => loadFieldModel(badMagic.buffer), /Not a GLB binary/);

  const badVersion = new Uint8Array(triangleGlb());
  new DataView(badVersion.buffer).setUint32(4, 1, true);
  await assert.rejects(() => loadFieldModel(badVersion.buffer), /Unsupported GLB version/);

  // Mismatched declared total length and truncated chunk.
  const truncated = triangleGlb().slice(0, 28);
  await assert.rejects(() => loadFieldModel(truncated), /Truncated or mismatched GLB length/);

  const badChunk = new Uint8Array(24);
  const bcView = new DataView(badChunk.buffer);
  bcView.setUint32(0, 0x46546c67, true);
  bcView.setUint32(4, 2, true);
  bcView.setUint32(8, 24, true);
  bcView.setUint32(12, 100, true);  // chunk claims 100 bytes past 24-byte total
  bcView.setUint32(16, 0x4e4f534a, true);
  await assert.rejects(() => loadFieldModel(badChunk.buffer), /Truncated GLB chunk/);

  // Non-JSON first chunk and malformed JSON text.
  const binFirst = new Uint8Array(24);
  const bfView = new DataView(binFirst.buffer);
  bfView.setUint32(0, 0x46546c67, true);
  bfView.setUint32(4, 2, true);
  bfView.setUint32(8, 24, true);
  bfView.setUint32(12, 4, true);
  bfView.setUint32(16, 0x004e4942, true);
  await assert.rejects(() => loadFieldModel(binFirst.buffer), /JSON chunk/);

  const badJson = new Uint8Array(24);
  const bjView = new DataView(badJson.buffer);
  bjView.setUint32(0, 0x46546c67, true);
  bjView.setUint32(4, 2, true);
  bjView.setUint32(8, 24, true);
  bjView.setUint32(12, 4, true);
  bjView.setUint32(16, 0x4e4f534a, true);
  badJson.set(new TextEncoder().encode('{bad'), 20);
  await assert.rejects(() => loadFieldModel(badJson.buffer), /Malformed GLB JSON/);

  // External URIs on buffers or images are refused (must be self-contained).
  await assert.rejects(() => loadFieldModel(makeGlb({
    asset: {version: '2.0'}, scene: 0, scenes: [{}],
    buffers: [{byteLength: 4, uri: 'http://example.com/field.bin'}]
  })), /self-contained/);
  await assert.rejects(() => loadFieldModel(makeGlb({
    asset: {version: '2.0'}, scene: 0, scenes: [{}],
    images: [{uri: '../texture.png'}]
  })), /self-contained/);

  // Scene-less and out-of-bounds default scene GLBs are refused.
  await assert.rejects(() => loadFieldModel(makeGlb({
    asset: {version: '2.0'}, scenes: []
  })), /no scene/);
  await assert.rejects(() => loadFieldModel(makeGlb({
    asset: {version: '2.0'}, scene: 5, scenes: [{}]
  })), /no scene/);

  // Valid self-contained GLB loads with +y turned to +z.
  const scene = await loadFieldModel(triangleGlb());
  assert.equal(scene.rotation.x, FIELD_MODEL_ROTATION_X);
  scene.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(scene);
  nearBox(box, [0, 0, 0], [1, 0, 1], 'triangle');
  disposeFieldModel(scene);

  // Multi-scene GLB returns the default scene intact while disposing unused scenes.
  const multi = await loadFieldModel(triangleGlb(true));
  assert.ok(multi.getObjectByName('tri'));
  assert.equal(multi.getObjectByName('unused'), undefined);
  disposeFieldModel(multi);
});

test('disposeFieldModel disposes meshes, lines, points, sprites, instanced/skinned meshes, shader uniforms, and image bitmaps once each while respecting exclusions', () => {
  const root = new THREE.Group();
  const kept = new THREE.Group();

  let sharedImgClosed = 0;
  const sharedTex = new THREE.Texture();
  (sharedTex as {image: unknown}).image = {close() { sharedImgClosed++; }};
  const sharedTexDisposed = trackDispose(sharedTex);
  const sharedGeo = new THREE.BufferGeometry();
  const sharedGeoDisposed = trackDispose(sharedGeo);
  const sharedMat = new THREE.MeshStandardMaterial({map: sharedTex});
  const sharedMatDisposed = trackDispose(sharedMat);
  // Two meshes share the same geometry, material and texture.
  root.add(new THREE.Mesh(sharedGeo, sharedMat));
  root.add(new THREE.Mesh(sharedGeo, sharedMat));

  const lineGeo = new THREE.BufferGeometry();
  const lineMat = new THREE.LineBasicMaterial();
  const lineGeoDisposed = trackDispose(lineGeo);
  const lineMatDisposed = trackDispose(lineMat);
  root.add(new THREE.Line(lineGeo, lineMat));

  const pointsGeo = new THREE.BufferGeometry();
  const pointsMat = new THREE.PointsMaterial();
  const pointsGeoDisposed = trackDispose(pointsGeo);
  const pointsMatDisposed = trackDispose(pointsMat);
  root.add(new THREE.Points(pointsGeo, pointsMat));

  const spriteTex = new THREE.Texture();
  const spriteMat = new THREE.SpriteMaterial({map: spriteTex});
  const spriteTexDisposed = trackDispose(spriteTex);
  const spriteMatDisposed = trackDispose(spriteMat);
  const sprite = new THREE.Sprite(spriteMat);
  const spriteGeoDisposed = trackDispose(sprite.geometry);
  root.add(sprite);

  const instGeo = new THREE.BufferGeometry();
  const instMat = new THREE.MeshStandardMaterial();
  const inst = new THREE.InstancedMesh(instGeo, instMat, 2);
  const instDisposed = trackDispose(inst);
  const instGeoDisposed = trackDispose(instGeo);
  const instMatDisposed = trackDispose(instMat);
  root.add(inst);

  const skinGeo = new THREE.BufferGeometry();
  const skinMat = new THREE.MeshStandardMaterial();
  const skeleton = new THREE.Skeleton([new THREE.Bone()]);
  const skinned = new THREE.SkinnedMesh(skinGeo, skinMat);
  skinned.bind(skeleton);
  const skeletonDisposed = trackDispose(skeleton);
  root.add(skinned);

  const shaderTex1 = new THREE.Texture();
  const shaderTex2 = new THREE.Texture();
  const shaderMat = new THREE.ShaderMaterial({
    uniforms: {uOne: {value: shaderTex1}, uMany: {value: [shaderTex2]}}
  });
  const shaderTex1Disposed = trackDispose(shaderTex1);
  const shaderTex2Disposed = trackDispose(shaderTex2);
  const shaderMatDisposed = trackDispose(shaderMat);
  root.add(new THREE.Mesh(new THREE.BufferGeometry(), shaderMat));

  // A resource shared with `kept` must NOT be disposed when `exclude = kept`.
  const excludedGeo = new THREE.BufferGeometry();
  const excludedMat = new THREE.MeshStandardMaterial();
  const excludedGeoDisposed = trackDispose(excludedGeo);
  const excludedMatDisposed = trackDispose(excludedMat);
  root.add(new THREE.Mesh(excludedGeo, excludedMat));
  kept.add(new THREE.Mesh(excludedGeo, excludedMat));

  disposeFieldModel(root, kept);

  assert.equal(sharedGeoDisposed(), 1);
  assert.equal(sharedMatDisposed(), 1);
  assert.equal(sharedTexDisposed(), 1);
  assert.equal(sharedImgClosed, 1);
  assert.equal(lineGeoDisposed(), 1);
  assert.equal(lineMatDisposed(), 1);
  assert.equal(pointsGeoDisposed(), 1);
  assert.equal(pointsMatDisposed(), 1);
  assert.equal(spriteTexDisposed(), 1);
  assert.equal(spriteMatDisposed(), 1);
  assert.equal(spriteGeoDisposed(), 0, 'THREE.Sprite shares a module-singleton geometry');
  assert.equal(instDisposed(), 1);
  assert.equal(instGeoDisposed(), 1);
  assert.equal(instMatDisposed(), 1);
  assert.equal(skeletonDisposed(), 1);
  assert.equal(shaderTex1Disposed(), 1);
  assert.equal(shaderTex2Disposed(), 1);
  assert.equal(shaderMatDisposed(), 1);
  assert.equal(excludedGeoDisposed(), 0);
  assert.equal(excludedMatDisposed(), 0);

  disposeFieldModel(kept);
  assert.equal(excludedGeoDisposed(), 1);
  assert.equal(excludedMatDisposed(), 1);
});

test('FieldModelLoader handles model swaps, error recovery, oversized picks, async races, and unmount disposal', async () => {
  const makeTrackedScene = () => {
    const group = new THREE.Group();
    const geo = new THREE.BufferGeometry();
    const mat = new THREE.MeshStandardMaterial();
    group.add(new THREE.Mesh(geo, mat));
    return {group, disposed: trackDispose(geo)};
  };

  let current: THREE.Group|null = null;
  let lastError = '';
  let loadCount = 0;
  let errorCount = 0;
  const pending: Array<ReturnType<typeof deferred<THREE.Group>>> = [];

  const loader = new FieldModelLoader(
      {
        onLoad(scene) {
          loadCount++;
          current = scene;
          lastError = '';
        },
        onError(message) {
          errorCount++;
          lastError = message;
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
  const sceneA = makeTrackedScene();
  pending[0].resolve(sceneA.group);
  await loadA;
  assert.equal(current, sceneA.group);
  assert.equal(lastError, '');
  loader.retain(current);
  assert.equal(sceneA.disposed(), 0);

  // 2. Oversized pick fails immediately without reading arrayBuffer, keeping A intact.
  let readOversized = false;
  await loader.load({
    size: MAX_FIELD_MODEL_BYTES + 1,
    arrayBuffer: async () => {
      readOversized = true;
      return new ArrayBuffer(0);
    }
  });
  assert.equal(readOversized, false);
  assert.equal(lastError, 'Could not load model');
  assert.equal(current, sceneA.group);
  assert.equal(sceneA.disposed(), 0);

  // 3. Race: slow load B starts, then fast load C supersedes it and commits;
  //    when B later resolves, B is immediately disposed and never replaces C.
  const loadB = loader.load(okSource);
  await settle();
  const loadC = loader.load(okSource);
  await settle();
  const sceneC = makeTrackedScene();
  pending[2].resolve(sceneC.group);
  await loadC;
  assert.equal(current, sceneC.group);
  assert.equal(lastError, '');
  loader.retain(current);
  assert.equal(sceneA.disposed(), 1, 'previous model A disposed on swap commit');
  assert.equal(sceneC.disposed(), 0);

  const sceneB = makeTrackedScene();
  pending[1].resolve(sceneB.group);
  await loadB;
  assert.equal(sceneB.disposed(), 1, 'superseded model B disposed immediately');
  assert.equal(current, sceneC.group);

  // 4. Failed parse keeps working model C intact and reports error.
  const loadBad = loader.load(okSource);
  await settle();
  pending[3].reject(new Error('corrupt'));
  await loadBad;
  assert.equal(current, sceneC.group);
  assert.equal(sceneC.disposed(), 0);
  assert.equal(lastError, 'Could not load model');

  // 5. Uncommitted load D + in-flight load E + in-flight failing load F on destroy():
  //    C and uncommitted D are disposed on destroy(); E is disposed when it resolves
  //    post-unmount; F does not trigger onError post-unmount.
  const loadD = loader.load(okSource);
  await settle();
  const sceneD = makeTrackedScene();
  pending[4].resolve(sceneD.group);
  await loadD;
  // Intentionally do NOT call retain(sceneD) before destroy().
  const loadE = loader.load(okSource);
  await settle();
  const loadF = loader.load(okSource);
  await settle();

  const loadsBeforeDestroy = loadCount;
  const errorsBeforeDestroy = errorCount;
  loader.destroy();
  assert.equal(sceneC.disposed(), 1);
  assert.equal(sceneD.disposed(), 1, 'uncommitted model D disposed on destroy');

  const sceneE = makeTrackedScene();
  pending[5].resolve(sceneE.group);
  await loadE;
  pending[6].reject(new Error('late error'));
  await loadF;
  assert.equal(sceneE.disposed(), 1, 'post-unmount resolved model E disposed immediately');
  assert.equal(loadCount, loadsBeforeDestroy);
  assert.equal(errorCount, errorsBeforeDestroy);
});

test('isFinitePose and Pose3dPanel reject non-finite chassis poses', () => {
  const valid = {x: 1, y: 2, z: 0.1, roll: 0, pitch: 0.05, yaw: -1.2};
  assert.equal(isFinitePose(valid), true);
  for (const field of ['x', 'y', 'z', 'roll', 'pitch', 'yaw'] as const) {
    for (const bad of [NaN, Infinity, -Infinity]) {
      assert.equal(isFinitePose({...valid, [field]: bad}), false, `${field}=${bad}`);
    }
  }

  const renderPose = (chassis: typeof valid, clock_ns: string) => {
    const studio = createStaticStudio({
      frames: [{
        stream_id: '1', sequence_id: '1', timestamp_ns: '1000000000',
        dictionary_id: 1, chassis, channels: {}, units: {}, labels: {}
      }],
      playback: {cursor_ns: '1000000000', clock_ns}
    });
    return renderToStaticMarkup(createElement(StudioProvider, {
      studio,
      children: createElement(pose3dPanel.component, {
        config: pose3dPanel.defaultConfig,
        setConfig: () => {},
        instanceId: 'p3d'
      })
    }));
  };

  const okHtml = renderPose(valid, '1000000000');
  assert.doesNotMatch(okHtml, /Pose unavailable/);
  assert.doesNotMatch(okHtml, /Pose STALE/);

  const nanHtml = renderPose({...valid, x: NaN}, '1000000000');
  assert.match(nanHtml, /Pose unavailable/);
  assert.doesNotMatch(nanHtml, /Pose STALE/);

  const infStaleHtml = renderPose({...valid, yaw: Infinity}, '5000000000');
  assert.match(infStaleHtml, /Pose unavailable/);
  assert.doesNotMatch(infStaleHtml, /Pose STALE/);
});

// REQ-DEV-42, REQ-DEV-56
test('/api/capabilities field_glb parsing accepts boolean true and safe relative paths identically to robot_glb', async () => {
  assert.equal(DEFAULT_BRIDGE_FIELD_GLB_PATH, '/field.glb');
  assert.equal(parseFieldGlbCapabilityPath({field_glb: true}), '/field.glb');
  assert.equal(hasFieldGlbCapability({field_glb: true}), true);
  assert.equal(parseFieldGlbCapabilityPath({field_glb: '/field.glb'}), '/field.glb');
  assert.equal(hasFieldGlbCapability({field_glb: '/field.glb'}), true);
  assert.equal(parseFieldGlbCapabilityPath({field_glb: false}), null);
  assert.equal(hasFieldGlbCapability({field_glb: false}), false);
  assert.equal(parseFieldGlbCapabilityPath({field_glb: null}), null);
  assert.equal(hasFieldGlbCapability({}), false);
  assert.equal(parseFieldGlbCapabilityPath({field_glb: 'https://cdn.example/field.glb'}), null);
  assert.equal(parseFieldGlbCapabilityPath({field_glb: '//cdn.example/field.glb'}), null);

  const glb = triangleGlb();
  const fetchedUrls: string[] = [];
  let loadedScene: THREE.Group|null = null;
  const loader = new FieldModelLoader({
    onLoad(scene) { loadedScene = scene; },
    onError(msg) { assert.fail(`unexpected error: ${msg}`); }
  });
  const res = await autoLoadBridgeFieldGlb('http://127.0.0.1:5800', loader, {
    fetchFn: async (url) => {
      fetchedUrls.push(url);
      if (url.endsWith('/api/capabilities')) {
        return new Response(JSON.stringify({field_glb: true}), {status: 200});
      }
      if (url.endsWith('/field.glb')) {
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
    'http://127.0.0.1:5800/field.glb'
  ]);
  assert.deepEqual(res, {
    availableUrl: 'http://127.0.0.1:5800/field.glb',
    loaded: true
  });
  assert.ok(loadedScene);
  loader.destroy();
});
