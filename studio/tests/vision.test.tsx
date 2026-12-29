// Vision panel tests: pure derivation helpers and the rendered panel's choice
// of reference pose (sim truth only when it has finite data).

import assert from 'node:assert/strict';
import {test} from 'node:test';

import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {createStaticStudio, StudioProvider} from '../src/data/studio';
import {visionPanel} from '../src/panels/vision';
import {
  acceptancePct,
  counterDelta,
  discoverVisionTopology,
  fpsFromPeriod,
  fpsSeries,
  latestValidPose,
  observationErrors,
  observedFps,
  validObservationRate
} from '../src/panels/vision/logic';

// --- pure helpers -----------------------------------------------------------

test('validObservationRate counts new observations, not repeated samples', () => {
  // The first sample is only a baseline; transitions at 20, 30, 40 count.
  assert.equal(validObservationRate([10, 10, 20, 30, 30, 40], [1, 1, 0, 1, 1, 1]), 2 / 3);
  // No new observation at all is unknown, not a 0 % or 100 % rate.
  assert.equal(validObservationRate([], []), null);
  assert.equal(validObservationRate([NaN, NaN], [NaN, NaN]), null);
  assert.equal(validObservationRate([10, 10, 10], [1, 1, 1]), null);
  assert.equal(validObservationRate([10, 10, 10], [0, 0, 0]), null);
  assert.equal(validObservationRate([10], [1]), null);
  // Absent or NaN valid samples yield unknown (null), never a fake 0%.
  assert.equal(validObservationRate([10, 20, 30], []), null);
  assert.equal(validObservationRate([10, 20, 30], [NaN, NaN, NaN]), null);
  assert.equal(validObservationRate([10, 20, 20], [1, NaN, 1]), 1);
});

test('counterDelta sums increments and ignores a reset', () => {
  assert.equal(counterDelta([100, 101, NaN, 103, 110]), 10);
  assert.equal(counterDelta([NaN, NaN]), null);
  // 100 -> 105, reset, 2 -> 104: 5 + 102 observed, never 104 - 100 = 4 nor a
  // negative drop.
  assert.equal(counterDelta([100, 105, 2, 104]), 107);
  assert.equal(counterDelta([100, 50]), 0);
});

// A camera that has not timed a frame publishes a zero period; dividing by it
// would show an infinite (or, for a negative or NaN period, a meaningless)
// frame rate as a reading.
test('fpsFromPeriod is the frame rate, or unknown for a period that is not one', () => {
  assert.equal(fpsFromPeriod(20000), 50);
  for (const period of [0, -20000, NaN, Infinity, 1e-308, null, undefined]) {
    assert.equal(fpsFromPeriod(period), null, String(period));
  }
});

// The open camera's fps sparkline: a zero, negative or missing period is a
// gap, not a point at Infinity that flattens the rest of the line.
test('fpsSeries leaves a gap for a period that is not one', () => {
  const fps = Array.from(fpsSeries([20000, 0, -20000, NaN, 10000]));
  assert.deepEqual(fps.map(v => (Number.isNaN(v) ? 'gap' : v)),
                   [50, 'gap', 'gap', 'gap', 100]);
});

test('latestValidPose walks back to the most recent current accepted pose', () => {
  const t = [0, 0.25, 0.5, 0.75], x = [1, 2, 3, 4], y = [10, 20, 30, 40];
  assert.deepEqual(latestValidPose(t, x, y, [1, 0, 1, 0]), {x: 3, y: 30});
  // The only accepted observation is a full second older than the cursor:
  // the robot has moved since, so there is nothing to compare.
  assert.equal(latestValidPose([0, 0.5, 1], x, y, [1, 0, 0]), null);
  assert.equal(latestValidPose([], [], [], []), null);
  // Intermediate or trailing NaN timestamps do not abort the backward scan.
  assert.deepEqual(latestValidPose([0, 0.5, NaN, 0.75], x, y, [0, 1, 0, 0]), {x: 2, y: 20});
  assert.deepEqual(latestValidPose([0, 0.5, NaN], [1, 2, 3], [10, 20, 30], [0, 1, 0]),
                   {x: 2, y: 20});
});

test('acceptancePct divides accepted by the total, or null', () => {
  assert.equal(acceptancePct(8, 2), 0.8);
  assert.equal(acceptancePct(0, 0), null);
  assert.equal(acceptancePct(null, 2), null);
  assert.equal(acceptancePct(-1, 5), null);
  assert.equal(acceptancePct(Infinity, 1), null);
});

test('observationErrors compares only accepted observations', () => {
  const t = [0, 1, 2, 3];
  const cx = [1, 2, 3, 4], cy = [10, 20, 30, 40];
  const v = [1, 0, 1, 1];
  const rx = [1, 1, 2, 5], ry = [10, 10, 25, 40];
  assert.deepEqual(observationErrors(t, cx, cy, v, rx, ry), [
    {t: 0, x: 0, y: 0},
    {t: 2, x: 1, y: 5},
    {t: 3, x: -1, y: 0}
  ]);

  // Separate decimated recorded time axes: matches each valid observation to
  // the nearest finite reference pose within 0.5 s and skips stale gaps.
  const camTimes = [1.02, 2.04, 5.0];
  const refTimes = [1.0, 2.0, 2.05, 8.0];
  assert.deepEqual(
      observationErrors(camTimes, [1.1, 2.2, 5.0], [10.3, 20.4, 50.0], [1, 1, 1],
                        [1.0, 2.0, 2.1, 8.0], [10.0, 20.0, 20.1, 80.0], refTimes)
          .map(p => ({t: p.t, x: Math.round(p.x * 100) / 100, y: Math.round(p.y * 100) / 100})),
      [
        {t: 1.02, x: 0.1, y: 0.3},
        {t: 2.04, x: 0.1, y: 0.3}
      ]);
});

// --- rendering --------------------------------------------------------------

test('vision compares against sim truth only when sim has finite data', () => {
  for (const [simX, simY, reference] of [
    [undefined, undefined, 'vs estimator'],
    [NaN, 2, 'vs estimator'],
    [1, NaN, 'vs estimator'],
    [1, 2, 'vs sim truth']
  ] as const) {
    const channels: Record<string, number> = {
      'pose_estimator/state/pose/x_m': 1,
      'pose_estimator/state/pose/y_m': 2,
      'pose_estimator/state/valid': 1,
      'pose_estimator/state/observation_accepted_count': 0
    };
    if (simX !== undefined) {
      channels['sim/state/pose/x_m'] = simX;
      channels['sim/state/pose/y_m'] = simY!;
    }
    // Sim pose is declared in the dictionary in every case.
    const units: Record<string, string> = {
      'pose_estimator/state/pose/x_m': 'm',
      'pose_estimator/state/pose/y_m': 'm',
      'pose_estimator/state/valid': '',
      'pose_estimator/state/observation_accepted_count': '',
      'sim/state/pose/x_m': 'm',
      'sim/state/pose/y_m': 'm'
    };
    const studio = createStaticStudio({
      frames: [{
        stream_id: '1', sequence_id: '0', timestamp_ns: '0', dictionary_id: 0,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels, units, labels: {}
      }],
      playback: {mode: 'PAUSED'}
    });
    const html = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <visionPanel.component config={visionPanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);
    assert.ok(html.includes(reference), `sim x ${simX}`);
  }
});

// REQ-OPS-36, REQ-OPS-37: non-finite camera health and estimator validity
// samples (NaN, +/-Infinity) must render as unknown badges, never HEALTHY/VALID.
test('vision renders non-finite camera health and estimator validity as unknown', () => {
  for (const bad of [NaN, Infinity, -Infinity]) {
    const channels: Record<string, number> = {
      'front_camera/state/pose/x_m': 1,
      'front_camera/state/pose/y_m': 2,
      'front_camera/state/x_std_m': 0.05,
      'front_camera/state/tag_count': 2,
      'front_camera/status/healthy': bad,
      'pose_estimator/state/pose/x_m': 1,
      'pose_estimator/state/pose/y_m': 2,
      'pose_estimator/state/valid': bad,
      'pose_estimator/state/observation_accepted_count': 5
    };
    const studio = createStaticStudio({
      frames: [{
        stream_id: '1', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 0,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels,
        units: Object.fromEntries(Object.keys(channels).map(k => [k, ''])),
        labels: {}
      }],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000'}
    });
    const html = renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <visionPanel.component config={visionPanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);
    assert.doesNotMatch(html, />HEALTHY</, `non-finite healthy rendered HEALTHY for ${bad}`);
    assert.doesNotMatch(html, />UNHEALTHY</, `non-finite healthy rendered UNHEALTHY for ${bad}`);
    assert.doesNotMatch(html, />VALID</, `non-finite valid rendered VALID for ${bad}`);
    assert.doesNotMatch(html, />INVALID</, `non-finite valid rendered INVALID for ${bad}`);
    assert.equal((html.match(/>unknown</g) ?? []).length, 2,
                 `expected two unknown badges for ${bad}: ${html}`);
  }
});

// REQ-OPS-23, REQ-OPS-36: consolidated multi-camera Theia vision node
// (`/vision/state/<cam>` + `/vision/status`) must discover and populate every
// camera with per-camera pose, tag count, std dev, disagreement, and node-level
// status summary, alongside legacy per-camera `/<cam>/state` + `/<cam>/status`.
test('vision discovers and populates consolidated multi-camera vision/state/<cam> and vision/status', () => {
  const mkChannels = (t_ns: number, validFl: number, xFl: number): Record<string, number> => ({
    'vision/state/front_left/sample_time_ns': t_ns,
    'vision/state/front_left/pose/x_m': validFl ? xFl : 0,
    'vision/state/front_left/pose/y_m': validFl ? 3.5 : 0,
    'vision/state/front_left/pose/yaw_rad': validFl ? 0.5 : 0,
    'vision/state/front_left/x_std_m': validFl ? 0.04 : 0,
    'vision/state/front_left/y_std_m': validFl ? 0.05 : 0,
    'vision/state/front_left/yaw_std_rad': validFl ? 0.087 : 0,
    'vision/state/front_left/tag_count': validFl ? 3 : 0,
    'vision/state/front_left/valid': validFl,

    'vision/state/front_right/sample_time_ns': t_ns,
    'vision/state/front_right/pose/x_m': 0,
    'vision/state/front_right/pose/y_m': 0,
    'vision/state/front_right/pose/yaw_rad': 0,
    'vision/state/front_right/x_std_m': 0,
    'vision/state/front_right/y_std_m': 0,
    'vision/state/front_right/yaw_std_rad': 0,
    'vision/state/front_right/tag_count': 0,
    'vision/state/front_right/valid': 0,

    'vision/state/rear_left/sample_time_ns': t_ns,
    'vision/state/rear_left/pose/x_m': 2.15,
    'vision/state/rear_left/pose/y_m': 3.55,
    'vision/state/rear_left/pose/yaw_rad': 0.48,
    'vision/state/rear_left/x_std_m': 0.06,
    'vision/state/rear_left/y_std_m': 0.06,
    'vision/state/rear_left/yaw_std_rad': 0.1,
    'vision/state/rear_left/tag_count': 2,
    'vision/state/rear_left/valid': 1,

    'vision/state/rear_right/sample_time_ns': t_ns,
    'vision/state/rear_right/pose/x_m': 2.05,
    'vision/state/rear_right/pose/y_m': 3.45,
    'vision/state/rear_right/pose/yaw_rad': 0.51,
    'vision/state/rear_right/x_std_m': 0.03,
    'vision/state/rear_right/y_std_m': 0.04,
    'vision/state/rear_right/yaw_std_rad': 0.05,
    'vision/state/rear_right/tag_count': 4,
    'vision/state/rear_right/valid': 1,

    'vision/status/healthy': 1,
    'vision/status/frame_period_us': 16667,
    'vision/status/last_latency_us': 8500,
    'vision/status/visible_tag_count': 9,
    'vision/status/frames_dropped_count': 2,
    'vision/status/frames_processed_count': 240,

    'pose_estimator/state/pose/x_m': 2.0,
    'pose_estimator/state/pose/y_m': 3.5,
    'pose_estimator/state/valid': 1,
    'pose_estimator/state/observation_accepted_count': 120,
    'pose_estimator/state/observation_rejected_count': 4,
  });

  const c1 = mkChannels(1_000_000_000, 1, 2.1);
  const c2 = mkChannels(1_020_000_000, 1, 2.1);
  const units = Object.fromEntries(Object.keys(c1).map(k => [k, '']));
  const studio = createStaticStudio({
    frames: [
      {
        stream_id: '1', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 0,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels: c1, units, labels: {}
      },
      {
        stream_id: '1', sequence_id: '1', timestamp_ns: '1020000000', dictionary_id: 0,
        chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
        channels: c2, units, labels: {}
      }
    ],
    playback: {mode: 'PAUSED', cursor_ns: '1020000000', clock_ns: '1020000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);

  assert.doesNotMatch(html, /No cameras discovered/, html);
  assert.ok(html.includes('4 CAMERAS'), html);
  for (const cam of ['front_left', 'front_right', 'rear_left', 'rear_right']) {
    assert.ok(html.includes(cam), `missing consolidated camera ${cam}`);
  }
  // Per-camera tag counts from vision/state/<cam>/tag_count (3, 0, 2, 4).
  assert.match(html, />3</, 'expected front_left tag count 3');
  assert.match(html, />4</, 'expected rear_right tag count 4');
  // Valid camera pose shown; invalid camera (front_right, valid=0) does not show (0.00, 0.00).
  assert.ok(html.includes('2.10, 3.50'), 'expected front_left pose reading');
  assert.doesNotMatch(html, /0\.00, 0\.00/, 'invalid camera pose must not render zeros');
  // Node-level aggregate Vision Server status rendered (60.0 FPS, 8.5 ms latency).
  assert.ok(html.includes('60.0'), 'expected aggregate FPS from vision/status/frame_period_us');
  assert.ok(html.includes('8.5'), 'expected aggregate latency from vision/status/last_latency_us');
  // Per-camera disagreement for front_left (|2.1 - 2.0| = 0.100 m).
  assert.ok(html.includes('0.100'), 'expected front_left disagreement 0.100 m');
});

// A camera that never reported is a fault once another one has.
test('vision names a camera that stays silent while others report', () => {
  const render = (reporting: readonly string[]) => {
    const names = ['left', 'right'].flatMap(cam => ['sample_time_ns', 'pose/x_m', 'pose/y_m', 'pose/yaw_rad', 'x_std_m', 'y_std_m', 'yaw_std_rad', 'valid', 'tag_count']
        .map(leaf => `vision/state/${cam}/${leaf}`));
    // Every channel appears by the second frame, past the playhead, so a silent
    // camera is one Studio knows of and has nothing from yet.
    const frame = (timestamp_ns: string, shown: readonly string[]) => ({
      stream_id: '1', sequence_id: timestamp_ns, timestamp_ns, dictionary_id: shown.length,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: Object.fromEntries(shown.map(n => [n, 1])),
      units: Object.fromEntries(shown.map(n => [n, ''])), labels: {}
    });
    const studio = createStaticStudio({
      frames: [
        frame('1000000000', names.filter(n => reporting.some(cam => n.includes(`/${cam}/`)))),
        frame('1020000000', names)
      ],
      playback: {mode: 'PAUSED', cursor_ns: '1000000000', clock_ns: '1000000000'}
    });
    return renderToStaticMarkup(
        <StudioProvider studio={studio}>
          <visionPanel.component config={visionPanel.defaultConfig}
                                 setConfig={() => {}} instanceId="test"/>
        </StudioProvider>);
  };
  const oneSilent = render(['left']);
  assert.match(oneSilent, /NO DATA/);
  assert.match(oneSilent, /right has sent/);
  assert.doesNotMatch(render(['left', 'right']), /NO DATA/);
  // Before any camera reports, all are simply waiting.
  assert.doesNotMatch(render([]), /NO DATA/);
});

// REQ-OPS-23: Vision supports both consolidated and legacy cameras simultaneously.
test('vision renders both consolidated vision/state/<cam> and legacy <cam>/state cameras', () => {
  const channels: Record<string, number> = {
    'vision/state/front_left/sample_time_ns': 1_000_000_000,
    'vision/state/front_left/pose/x_m': 1.5,
    'vision/state/front_left/pose/y_m': 2.5,
    'vision/state/front_left/x_std_m': 0.04,
    'vision/state/front_left/tag_count': 2,
    'vision/state/front_left/valid': 1,
    'vision/status/healthy': 1,

    'rear_camera/state/sample_time_ns': 1_000_000_000,
    'rear_camera/state/pose/x_m': 1.6,
    'rear_camera/state/pose/y_m': 2.4,
    'rear_camera/state/x_std_m': 0.05,
    'rear_camera/state/tag_count': 1,
    'rear_camera/state/valid': 1,
    'rear_camera/status/healthy': 1,
    'rear_camera/status/frame_period_us': 20000,
    'rear_camera/status/last_latency_us': 12300,
    'rear_camera/status/visible_tag_count': 1,
  };
  const studio = createStaticStudio({
    frames: [{
      stream_id: '1', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 0,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels,
      units: Object.fromEntries(Object.keys(channels).map(k => [k, ''])),
      labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000', clock_ns: '1000000000'}
  });
  const html = renderToStaticMarkup(
      <StudioProvider studio={studio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.ok(html.includes('2 CAMERAS'), html);
  assert.ok(html.includes('front_left'), html);
  assert.ok(html.includes('rear_camera'), html);
  assert.ok(html.includes('50.0'), 'expected legacy camera FPS 50.0');
  assert.ok(html.includes('12.3'), 'expected legacy camera latency 12.3 ms');
});

// REQ-OPS-23, REQ-OPS-36: Vision distinguishes never-received (waiting), absent,
// and expired/stale camera streams so frozen or missing cameras never look healthy.
test('vision distinguishes never-received, absent, and stale camera telemetry', () => {
  const baseChannels: Record<string, number> = {
    'vision/state/front_left/sample_time_ns': 1_000_000_000,
    'vision/state/front_left/pose/x_m': 1.0,
    'vision/state/front_left/pose/y_m': 2.0,
    'vision/state/front_left/x_std_m': 0.05,
    'vision/state/front_left/tag_count': 2,
    'vision/state/front_left/valid': 1,
    'vision/status/healthy': 1,
  };
  const units = Object.fromEntries(Object.keys(baseChannels).map(k => [k, '']));

  // 1) Stale stream: last sample at t=1s, live clock at t=3.5s (2.5s old >= 1s).
  const staleStudio = createStaticStudio({
    frames: [{
      stream_id: '1', sequence_id: '0', timestamp_ns: '1000000000', dictionary_id: 0,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: baseChannels, units, labels: {}
    }],
    playback: {mode: 'LIVE_STREAMING', cursor_ns: '1000000000', clock_ns: '3500000000'}
  });
  const staleHtml = renderToStaticMarkup(
      <StudioProvider studio={staleStudio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.match(staleHtml, /STALE/, 'stale camera must show STALE indicator');
  assert.doesNotMatch(staleHtml, /class="ui-badge healthy">HEALTHY</,
                      'stale camera must not render as fresh HEALTHY');

  // 2) Never-received camera channels: declared in dictionary, cursor before any sample.
  const waitingStudio = createStaticStudio({
    frames: [{
      stream_id: '1', sequence_id: '0', timestamp_ns: '5000000000', dictionary_id: 0,
      chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
      channels: baseChannels, units, labels: {}
    }],
    playback: {mode: 'PAUSED', cursor_ns: '1000000000', clock_ns: '1000000000'}
  });
  const waitingHtml = renderToStaticMarkup(
      <StudioProvider studio={waitingStudio}>
        <visionPanel.component config={visionPanel.defaultConfig}
                               setConfig={() => {}} instanceId="test"/>
      </StudioProvider>);
  assert.match(waitingHtml, /waiting/i, 'never-received camera must show waiting');
  assert.doesNotMatch(waitingHtml, /class="ui-badge healthy">HEALTHY</,
                      'never-received camera must not show HEALTHY');
  assert.doesNotMatch(waitingHtml, /STALE/,
                      'never-received camera must not be mislabeled STALE');
});

test('discoverVisionTopology handles consolidated, legacy, per-camera status, duplicate names, and reserved owners', () => {
  const info = (name: string) => ({name, unit: '', labels: []});
  const topology = discoverVisionTopology([
    // Reserved owner ignored
    info('sim/state/front_left/pose/x_m'),
    info('sim/state/front_left/x_std_m'),
    info('sim/state/front_left/tag_count'),
    // Consolidated vision node with aggregate status
    info('vision/state/front_left/pose/x_m'),
    info('vision/state/front_left/x_std_m'),
    info('vision/state/front_left/tag_count'),
    info('vision/state/rear_left/pose/x_m'),
    info('vision/state/rear_left/x_std_m'),
    info('vision/state/rear_left/tag_count'),
    info('vision/status/healthy'),
    info('vision/status/frame_period_us'),
    info('vision/status/frames_processed_count'),
    // Second multi-camera node colliding on `front_left` and providing per-camera status
    info('aux_vision/state/front_left/pose/x_m'),
    info('aux_vision/state/front_left/x_std_m'),
    info('aux_vision/state/front_left/tag_count'),
    info('aux_vision/status/front_left/healthy'),
    // Legacy single-camera node
    info('intake_camera/state/pose/x_m'),
    info('intake_camera/state/x_std_m'),
    info('intake_camera/state/tag_count'),
    info('intake_camera/status/healthy'),
  ]);

  assert.deepEqual(
      topology.cameras.map(c => ({id: c.id, name: c.name, scope: c.statusScope, status: c.statusPrefix})),
      [
        {id: 'aux_vision/front_left', name: 'aux_vision/front_left', scope: 'camera', status: 'aux_vision/status/front_left'},
        {id: 'intake_camera', name: 'intake_camera', scope: 'camera', status: 'intake_camera/status'},
        {id: 'vision/rear_left', name: 'rear_left', scope: 'node', status: 'vision/status'},
        {id: 'vision/front_left', name: 'vision/front_left', scope: 'node', status: 'vision/status'},
      ]);
  assert.deepEqual(topology.nodes, [
    {owner: 'vision', statusPrefix: 'vision/status', cameraCount: 2}
  ]);
});

test('observedFps derives rate from monotonic sample_time_ns transitions and ignores duplicates', () => {
  assert.equal(observedFps([]), null);
  assert.equal(observedFps([1e9, 1e9, 1e9]), null);
  // 2 transitions over 40 ms => 50 Hz
  assert.equal(observedFps([1_000_000_000, 1_000_000_000, 1_020_000_000, 1_040_000_000]), 50);
  // Non-finite values skipped cleanly
  assert.equal(observedFps([NaN, 1_000_000_000, Infinity, 1_050_000_000]), 20);
});
