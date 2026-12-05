// Pure-logic tests for the recorded-frame archive: pairing PNG with JSON,
// ordering by capture_ns, refusing malformed metadata, and filtering.
//
// frames.ts never touches a DOM API, so these run under plain node and prove
// the contract validation rather than just that the code bundles.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React from 'react';
import type {KeyboardEvent} from 'react';
import {renderToStaticMarkup} from 'react-dom/server';
import {FrameDetails, FramesKeyScope} from '../src/panels/frames';

import {
  filterFrames,
  framePoseError,
  loadFrameFiles,
  parseFrameMetadata,
  type FrameReason,
  type LocalFrameFile,
  type RecordedFrame,
} from '../src/frames';

test('frame arrow keys advance only the receiving panel and ignore editors', () => {
  const positions = [2, 7];
  const roots = positions.map((_, i) => FramesKeyScope({
    onStep: delta => { positions[i] += delta; }
  }));
  const press = (root: number, key: string, tagName = 'DIV', editable = false) => {
    roots[root].props.onKeyDown({
      key, target: {tagName, isContentEditable: editable},
      preventDefault() {}, stopPropagation() {}
    } as unknown as KeyboardEvent<HTMLDivElement>);
  };
  press(0, 'ArrowRight');
  assert.deepEqual(positions, [3, 7]);
  press(1, 'ArrowLeft');
  assert.deepEqual(positions, [3, 6]);
  for (const tag of ['INPUT', 'SELECT', 'TEXTAREA']) press(0, 'ArrowRight', tag);
  press(0, 'ArrowRight', 'DIV', true);
  press(0, 'Enter');
  assert.deepEqual(positions, [3, 6]);
});

// --- fixtures ---------------------------------------------------------------

const det = () => ({
  tag_id: 1,
  hamming: 0,
  decision_margin: 100,
  corners_px: [10, 10, 110, 10, 110, 110, 10, 110],
  valid: true,
  reprojection_error_px: 0.5,
  ambiguity: 0,
  reject_reason: null
});

const obs = () => ({
  x_m: 1, y_m: 2, yaw_rad: 0.1, valid: true,
  x_std_m: 0.01, y_std_m: 0.01, yaw_std_rad: 0.02, tag_count: 1
});

const truth = () => ({x_m: 1.1, y_m: 2.2, yaw_rad: 0.15});

const metadata = (overrides: Record<string, unknown> = {}) => ({
  format_version: 1,
  camera: 'front',
  capture_ns: 123456789,
  reason: 'sampled',
  width: 1280,
  height: 960,
  intrinsics:
      {fx: 800, fy: 800, cx: 640, cy: 480, k1: 0, k2: 0, k3: 0, p1: 0, p2: 0},
  mounting: {
    x_m: 0, y_m: 0, z_m: 0.5, roll_rad: 0, pitch_rad: 0, yaw_rad: 0
  },
  detector: {
    backend: 'apriltag', decimate: 2, threads: 4, sigma: 0,
    refine_edges: true, hamming_threshold: 3, min_decision_margin: 50
  },
  detections: [det()],
  observation: obs(),
  truth: truth(),
  ...overrides
});

const json = (overrides: Record<string, unknown> = {}) =>
    JSON.stringify(metadata(overrides));

// The on-disk stem: capture_ns zero-padded to 20 digits, then the reason.
const stem = (ns: number, reason: string) =>
    String(ns).padStart(20, '0') + '_' + reason;

const file = (name: string, text = '', size = 100,
              relativePath?: string): LocalFrameFile => ({
                name,
                webkitRelativePath: relativePath,
                size,
                text: async () => text
              });

const dummy: LocalFrameFile = {name: '', size: 0, text: async () => ''};

const recorded = (camera: string, reason: FrameReason,
                  ns: number): RecordedFrame<LocalFrameFile> => ({
                    id: `${camera}-${reason}-${ns}`,
                    metadata:
                        parseFrameMetadata(json({camera, reason, capture_ns: ns})),
                    image: dummy
                  });

// --- parsing ----------------------------------------------------------------


test('parseFrameMetadata refuses missing fields, wrong types and unknown versions',
     () => {
       assert.throws(() => parseFrameMetadata(json({camera: undefined})), Error);
       assert.throws(() => parseFrameMetadata(json({width: 'wide'})), Error);
       assert.throws(() => parseFrameMetadata(json({format_version: 3})), Error);
       assert.throws(() => parseFrameMetadata(json({format_version: 0})), Error);
       assert.throws(() => parseFrameMetadata(json({reason: 'other'})), Error);
       assert.throws(() => parseFrameMetadata(json({capture_ns: '123'})), Error);
       assert.throws(() => parseFrameMetadata(json({capture_ns: 1.5})), Error);
       assert.throws(() => parseFrameMetadata(json({detector: 'apriltag'})), Error);
       assert.throws(() => parseFrameMetadata(json({observation: {...obs(), valid: 'yes'}})), Error);
       assert.throws(() => parseFrameMetadata('not json'), Error);
     });

test('parseFrameMetadata accepts legacy CPU-AprilTag and gpu-apriltags v2 sidecars',
     () => {
       // Legacy v1 CPU AprilTag fixture stays intact.
       const cpuMeta = parseFrameMetadata(json());
       assert.equal(cpuMeta.format_version, 1);
       assert.equal(cpuMeta.detector.backend, 'apriltag');
       assert.equal(cpuMeta.detector.decimate, 2);
       assert.equal(cpuMeta.detector.hamming_threshold, 3);

       // gpu-apriltags v2 fixture: opaque GPU detector keys, Kannala-Brandt fisheye
       // intrinsics (no p1/p2), minimal detector-agnostic detections (no hamming/margin).
       const gpuMeta = parseFrameMetadata(JSON.stringify({
         format_version: 2,
         camera: 'front_left_camera',
         capture_ns: 9876543210,
         reason: 'sampled',
         width: 1280,
         height: 800,
         intrinsics: {
           model: 'kannala_brandt',
           width: 1280,
           height: 800,
           fx: 612.4,
           fy: 612.1,
           cx: 640.0,
           cy: 400.0,
           k1: -0.04,
           k2: 0.01,
           k3: -0.002,
           k4: 0.0005,
         },
         mounting: {
           x_m: 0.28, y_m: 0.24, z_m: 0.52,
           roll_rad: 0, pitch_rad: -0.25, yaw_rad: 0.35,
         },
         detector: {
           backend: 'esm',
           family: 'tag36h11',
           gpu_pipeline_mode: 'sparse',
           gpu_roi_mode: 'direct_esm',
           quad_decimate: 1.0,
           refine_photometric_interior: true,
           max_hamming: 1,
         },
         detections: [{
           tag_id: 25,
           corners_px: [200, 180, 290, 180, 290, 270, 200, 270],
           valid: true,
           reject_reason: null,
         }],
         observation: obs(),
         truth: null,
       }));
       assert.equal(gpuMeta.format_version, 2);
       assert.equal(gpuMeta.detector.backend, 'esm');
       assert.equal(gpuMeta.detector.gpu_pipeline_mode, 'sparse');
       assert.equal(gpuMeta.detector.refine_photometric_interior, true);
       assert.equal(gpuMeta.intrinsics.model, 'kannala_brandt');
       assert.equal(gpuMeta.intrinsics.k4, 0.0005);
       assert.equal(gpuMeta.intrinsics.p1, undefined);
       assert.equal(gpuMeta.detections[0].tag_id, 25);
       assert.equal(gpuMeta.detections[0].hamming, undefined);

       // Detector bounds: reject too many keys or oversized string values.
       const tooMany: Record<string, number> = {};
       for (let i = 0; i < 65; ++i) tooMany[`k${i}`] = i;
       assert.throws(() => parseFrameMetadata(json({detector: tooMany})), Error);
       assert.throws(
           () => parseFrameMetadata(json({detector: {note: 'x'.repeat(513)}})),
           Error);
     });

test('FrameDetails renders opaque detector keys for both CPU-AprilTag and gpu-apriltags',
     () => {
       const cpuMeta = parseFrameMetadata(json());
       const cpuHtml = renderToStaticMarkup(
           React.createElement(FrameDetails, {metadata: cpuMeta, position: 1, total: 2}));
       assert.ok(cpuHtml.includes('Backend'), cpuHtml);
       assert.ok(cpuHtml.includes('apriltag'), cpuHtml);
       assert.ok(cpuHtml.includes('Decimate'), cpuHtml);
       assert.ok(cpuHtml.includes('Min decision margin'), cpuHtml);

       const gpuMeta = parseFrameMetadata(json({
         format_version: 2,
         intrinsics: {
           model: 'kannala_brandt',
           fx: 612, fy: 612, cx: 640, cy: 400,
           k1: -0.04, k2: 0.01, k3: -0.002, k4: 0.0005,
         },
         detector: {
           backend: 'metal',
           gpu_pipeline_mode: 'sparse',
           gpu_roi_mode: 'direct_esm',
           refine_photometric_interior: true,
         },
       }));
       const gpuHtml = renderToStaticMarkup(
           React.createElement(FrameDetails, {metadata: gpuMeta, position: 2, total: 2}));
       assert.ok(gpuHtml.includes('metal'), gpuHtml);
       assert.ok(gpuHtml.includes('Gpu pipeline mode'), gpuHtml);
       assert.ok(gpuHtml.includes('direct_esm'), gpuHtml);
       assert.ok(gpuHtml.includes('Refine photometric interior'), gpuHtml);
       assert.ok(gpuHtml.includes('k1 / k2 / k3 / k4'), gpuHtml);
       assert.ok(!gpuHtml.includes('p1 / p2'), gpuHtml);

       const emptyDet = parseFrameMetadata(json({detector: {}}));
       const emptyHtml = renderToStaticMarkup(
           React.createElement(FrameDetails, {metadata: emptyDet, position: 1, total: 1}));
       assert.ok(emptyHtml.includes('No detector metadata recorded.'), emptyHtml);
     });

test('loadFrameFiles pairs .bmp frames from vision FrameRecorder alongside .png frames',
     async () => {
       const archive = await loadFrameFiles([
         file(`${stem(100, 'sampled')}.bmp`),
         file(`${stem(100, 'sampled')}.json`, json({format_version: 2, capture_ns: 100, detector: {backend: 'metal'}})),
         file(`${stem(200, 'rejected')}.png`),
         file(`${stem(200, 'rejected')}.json`, json({capture_ns: 200, reason: 'rejected'})),
       ]);
       assert.equal(archive.errors.length, 0);
       assert.equal(archive.unpaired, 0);
       assert.equal(archive.frames.length, 2);
       assert.equal(archive.frames[0].metadata.detector.backend, 'metal');
       assert.equal(archive.frames[1].metadata.detector.backend, 'apriltag');
     });

test('parseFrameMetadata bounds collections and validates detection shapes',
     () => {
       const withDet = (value: unknown) =>
           parseFrameMetadata(json({detections: value}));
       // corners_px must carry exactly eight finite numbers.
       assert.throws(() => withDet([{...det(), corners_px: [0, 0, 1, 1]}]), Error);
       // reject_reason is bounded like every other string.
       assert.throws(() => withDet([{...det(), reject_reason: 'x'.repeat(513)}]), Error);
       // detections must be an array.
       assert.throws(() => withDet('not-an-array'), Error);
       // At most 1024 detections.
       assert.throws(() => withDet(Array.from({length: 1025}, det)), Error);
     });

// --- pairing, ordering, unpaired files --------------------------------------

test('pairs png with json and sorts by capture_ns regardless of file order',
     async () => {
       const archive = await loadFrameFiles([
         file(`${stem(200, 'sampled')}.png`),
         file(`${stem(100, 'sampled')}.json`, json({capture_ns: 100})),
         file(`${stem(200, 'sampled')}.json`, json({capture_ns: 200})),
         file(`${stem(100, 'sampled')}.png`)
       ]);
       assert.equal(archive.errors.length, 0);
       assert.equal(archive.unpaired, 0);
       assert.equal(archive.frames.length, 2);
       assert.equal(archive.frames[0].metadata.capture_ns, '100');
       assert.equal(archive.frames[1].metadata.capture_ns, '200');
     });

test('ignores unpaired files and files that are not frames', async () => {
  const archive = await loadFrameFiles([
    file(`${stem(1, 'sampled')}.png`),
    file(`${stem(2, 'sampled')}.json`, json({capture_ns: 2})),
    file('notes.txt', 'hello'),
    file('README.md', '# readme'),
    file(`${stem(3, 'sampled')}.png`),
    file(`${stem(3, 'sampled')}.json`, json({capture_ns: 3}))
  ]);
  assert.equal(archive.unpaired, 2);
  assert.equal(archive.frames.length, 1);
  assert.equal(archive.errors.length, 0);
});

test('frames from different camera directories keep distinct ids', async () => {
  const name = `${stem(1, 'sampled')}`;
  const archive = await loadFrameFiles([
    file(`${name}.png`, '', 100, `camA/${name}.png`),
    file(`${name}.json`, json({capture_ns: 1, camera: 'camA'}), 100,
         `camA/${name}.json`),
    file(`${name}.png`, '', 100, `camB/${name}.png`),
    file(`${name}.json`, json({capture_ns: 1, camera: 'camB'}), 100,
         `camB/${name}.json`)
  ]);
  assert.equal(archive.errors.length, 0);
  assert.equal(archive.frames.length, 2);
  assert.deepEqual(
      archive.frames.map(f => f.metadata.camera).sort(), ['camA', 'camB']);
});

test('a stem that disagrees with its capture_ns is an error, not a frame',
     async () => {
       const archive = await loadFrameFiles([
         file(`${stem(999, 'sampled')}.png`),
         file(`${stem(999, 'sampled')}.json`, json({capture_ns: 5}))
       ]);
       assert.equal(archive.frames.length, 0);
       assert.equal(archive.errors.length, 1);
     });

test('a malformed metadata file is reported rather than fatal', async () => {
  const archive = await loadFrameFiles([
    file(`${stem(1, 'sampled')}.png`),
    file(`${stem(1, 'sampled')}.json`,
         JSON.stringify({format_version: 2, capture_ns: 1, reason: 'sampled'}))
  ]);
  assert.equal(archive.frames.length, 0);
  assert.equal(archive.errors.length, 1);
});

test('duplicate stems are reported rather than silently paired', async () => {
  const archive = await loadFrameFiles([
    file(`${stem(1, 'sampled')}.png`),
    file(`${stem(1, 'sampled')}.png`),
    file(`${stem(1, 'sampled')}.json`, json({capture_ns: 1}))
  ]);
  assert.equal(archive.frames.length, 0);
  assert.equal(archive.errors.length, 1);
});

// --- error computation ------------------------------------------------------

test('framePoseError computes only with truth and a valid observation', () => {
  const withTruth = parseFrameMetadata(json());
  const error = framePoseError(withTruth);
  assert.ok(error);
  // estimate (1, 2) against truth (1.1, 2.2).
  assert.ok(Math.abs(error.position_m - Math.hypot(0.1, 0.2)) < 1e-9);
  assert.ok(Math.abs(error.heading_deg - (0.1 - 0.15) * 180 / Math.PI) < 1e-9);

  const noTruth = parseFrameMetadata(json({truth: null}));
  assert.equal(framePoseError(noTruth), null);

  const invalid =
      parseFrameMetadata(json({observation: {...obs(), valid: false}}));
  assert.equal(framePoseError(invalid), null);
});

// --- filtering --------------------------------------------------------------

test('filterFrames filters by camera and reason independently', () => {
  const frames = [
    recorded('front', 'sampled', 1),
    recorded('front', 'rejected', 2),
    recorded('rear', 'sampled', 3),
    recorded('rear', 'rejected', 4)
  ];
  assert.equal(filterFrames(frames).length, 4);
  assert.equal(filterFrames(frames, 'front').length, 2);
  assert.equal(filterFrames(frames, '', 'rejected').length, 2);
  assert.equal(filterFrames(frames, 'rear', 'sampled').length, 1);
  assert.equal(filterFrames(frames, 'nowhere').length, 0);
});
