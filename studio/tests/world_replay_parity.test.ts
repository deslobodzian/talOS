// Deterministic parity tests across live TelemetryDecoder/TelemetryStore
// snapshots and `.tlog` RecordedSource snapshots for `/world/state`,
// `/ego_pose3d/state`, `resolveViewportPoses` 6-DoF tilt, and fail-closed
// non-finite channel poisoning.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import {
  type ChannelSpec,
  concatPages,
  dictionaryId,
  encodeDictionaryPages,
  encodeValuePages,
  rawFromDouble
} from '../shared/encode';
import {type Snapshot, TelemetryDecoder} from '../src/core';
import {RecordedSource} from '../src/data/recorded';
import {parseBounds} from '../src/data/review';
import {resolveViewportPoses} from '../src/data/sim_scene';
import {TelemetryStore} from '../src/data/store';
import type {ChannelInfo} from '../src/data/types';
import {
  readEgoPose3d,
  readWorldState,
  WORLD_DEPTH_SOURCE,
  WORLD_OBJECT_CLASS,
  WORLD_TRACKING_STATE
} from '../src/data/world_state';
import {ChannelKind} from '../src/generated/talos/telemetry/channel-kind';
import {
  BOUNDS,
  fakeClock,
  fakeServer,
  json,
  SERVER,
  START
} from './recorded_test_helpers';

const settle = () => new Promise(resolve => setTimeout(resolve, 0));

const {Double, UInt, Bool} = ChannelKind;

type TickSpec = {
  sequenceId: bigint;
  timestampNs: bigint;
  pose2d: {x: number; y: number; yaw: number; valid: boolean};
  ego3d: {
    x: number;
    y: number;
    z: number;
    roll: number;
    pitch: number;
    yaw: number;
    valid: boolean;
    attitudeValid: boolean;
    altitudeValid: boolean;
  };
  worldValid: boolean;
  poseValid: boolean;
  objects: Array<{
    track_id: number;
    class_id: number;
    object_class: number;
    tracking_state: number;
    depth_source: number;
    x_m: number;
    y_m: number;
    z_m: number;
    vx_mps: number;
    vy_mps: number;
    vz_mps: number;
    yaw_rad: number;
    radius_m: number;
    confidence_frac: number;
    last_seen_ns: bigint;
    source_mask: number;
  }>;
};

function buildDictionarySpecs(): ChannelSpec[] {
  const specs: ChannelSpec[] = [
    {name: 'pose/valid', unit: '', kind: Bool},
    {name: 'pose_estimator/state/pose/x_m', unit: 'm', kind: Double},
    {name: 'pose_estimator/state/pose/y_m', unit: 'm', kind: Double},
    {name: 'pose_estimator/state/pose/yaw_rad', unit: 'rad', kind: Double},
    {name: 'pose_estimator/state/valid', unit: '', kind: Bool},
    {name: 'pose_estimator/state/observation_accepted_count', unit: '', kind: UInt},

    {name: 'ego_pose3d/state/valid', unit: '', kind: Bool},
    {name: 'ego_pose3d/state/attitude_valid', unit: '', kind: Bool},
    {name: 'ego_pose3d/state/altitude_valid', unit: '', kind: Bool},
    {name: 'ego_pose3d/state/x_m', unit: 'm', kind: Double},
    {name: 'ego_pose3d/state/y_m', unit: 'm', kind: Double},
    {name: 'ego_pose3d/state/z_m', unit: 'm', kind: Double},
    {name: 'ego_pose3d/state/roll_rad', unit: 'rad', kind: Double},
    {name: 'ego_pose3d/state/pitch_rad', unit: 'rad', kind: Double},
    {name: 'ego_pose3d/state/yaw_rad', unit: 'rad', kind: Double},

    {name: 'world/state/valid', unit: '', kind: Bool},
    {name: 'world/state/pose_valid', unit: '', kind: Bool},
    {name: 'world/state/sample_time_ns', unit: 'ns', kind: UInt},
    {name: 'world/state/object_count', unit: '', kind: UInt},
  ];
  for (let i = 0; i < 4; i++) {
    const p = `world/state/objects/${i}/`;
    specs.push(
        {name: `${p}track_id`, unit: '', kind: UInt},
        {name: `${p}class_id`, unit: '', kind: UInt},
        {name: `${p}object_class`, unit: '', kind: UInt},
        {name: `${p}tracking_state`, unit: '', kind: UInt},
        {name: `${p}depth_source`, unit: '', kind: UInt},
        {name: `${p}x_m`, unit: 'm', kind: Double},
        {name: `${p}y_m`, unit: 'm', kind: Double},
        {name: `${p}z_m`, unit: 'm', kind: Double},
        {name: `${p}vx_mps`, unit: 'm/s', kind: Double},
        {name: `${p}vy_mps`, unit: 'm/s', kind: Double},
        {name: `${p}vz_mps`, unit: 'm/s', kind: Double},
        {name: `${p}yaw_rad`, unit: 'rad', kind: Double},
        {name: `${p}radius_m`, unit: 'm', kind: Double},
        {name: `${p}confidence_frac`, unit: '', kind: Double},
        {name: `${p}last_seen_ns`, unit: 'ns', kind: UInt},
        {name: `${p}source_mask`, unit: '', kind: UInt},
    );
  }
  return specs;
}

function tickChannelValues(tick: TickSpec): Record<string, {kind: ChannelKind; num: number; raw: bigint; exact?: string}> {
  const out: Record<string, {kind: ChannelKind; num: number; raw: bigint; exact?: string}> = {};
  const setD = (name: string, num: number) => {
    out[name] = {kind: Double, num, raw: rawFromDouble(num)};
  };
  const setU = (name: string, val: number|bigint) => {
    const b = BigInt(val);
    out[name] = {kind: UInt, num: Number(b), raw: b, exact: b.toString()};
  };
  const setB = (name: string, val: boolean) => {
    const n = val ? 1 : 0;
    out[name] = {kind: Bool, num: n, raw: BigInt(n)};
  };

  setB('pose/valid', tick.pose2d.valid);
  setD('pose_estimator/state/pose/x_m', tick.pose2d.x);
  setD('pose_estimator/state/pose/y_m', tick.pose2d.y);
  setD('pose_estimator/state/pose/yaw_rad', tick.pose2d.yaw);
  setB('pose_estimator/state/valid', tick.pose2d.valid);
  setU('pose_estimator/state/observation_accepted_count', 5);

  setB('ego_pose3d/state/valid', tick.ego3d.valid);
  setB('ego_pose3d/state/attitude_valid', tick.ego3d.attitudeValid);
  setB('ego_pose3d/state/altitude_valid', tick.ego3d.altitudeValid);
  setD('ego_pose3d/state/x_m', tick.ego3d.x);
  setD('ego_pose3d/state/y_m', tick.ego3d.y);
  setD('ego_pose3d/state/z_m', tick.ego3d.z);
  setD('ego_pose3d/state/roll_rad', tick.ego3d.roll);
  setD('ego_pose3d/state/pitch_rad', tick.ego3d.pitch);
  setD('ego_pose3d/state/yaw_rad', tick.ego3d.yaw);

  setB('world/state/valid', tick.worldValid);
  setB('world/state/pose_valid', tick.poseValid);
  setU('world/state/sample_time_ns', tick.timestampNs);
  setU('world/state/object_count', tick.objects.length);

  tick.objects.forEach((obj, i) => {
    const p = `world/state/objects/${i}/`;
    setU(`${p}track_id`, obj.track_id);
    setU(`${p}class_id`, obj.class_id);
    setU(`${p}object_class`, obj.object_class);
    setU(`${p}tracking_state`, obj.tracking_state);
    setU(`${p}depth_source`, obj.depth_source);
    setD(`${p}x_m`, obj.x_m);
    setD(`${p}y_m`, obj.y_m);
    setD(`${p}z_m`, obj.z_m);
    setD(`${p}vx_mps`, obj.vx_mps);
    setD(`${p}vy_mps`, obj.vy_mps);
    setD(`${p}vz_mps`, obj.vz_mps);
    setD(`${p}yaw_rad`, obj.yaw_rad);
    setD(`${p}radius_m`, obj.radius_m);
    setD(`${p}confidence_frac`, obj.confidence_frac);
    setU(`${p}last_seen_ns`, obj.last_seen_ns);
    setU(`${p}source_mask`, obj.source_mask);
  });
  return out;
}

function encodeLiveStore(specs: ChannelSpec[], ticks: TickSpec[]): {store: TelemetryStore; dict: ChannelInfo[]} {
  const dictId = dictionaryId(specs);
  const streamId = 0x12345678n;
  const pages: Uint8Array[] = [];
  pages.push(...encodeDictionaryPages(
      {
        streamId,
        sequenceId: 0n,
        timestampNs: ticks[0].timestampNs,
        dictionaryId: dictId,
        channelCount: specs.length
      },
      specs));

  const indexByName = new Map(specs.map((s, idx) => [s.name, idx]));
  for (const tick of ticks) {
    const vals = tickChannelValues(tick);
    const samples: [number, bigint][] = [];
    for (const [name, entry] of Object.entries(vals)) {
      const idx = indexByName.get(name);
      if (idx !== undefined) samples.push([idx, entry.raw]);
    }
    // Note: Frame.chassis carries only the 2D SE(2) pose_estimator/state pose,
    // mimicking [studio] pose_topic = "/pose_estimator/state" without /sim/state/chassis.
    const chassis = tick.pose2d.valid ?
        {x: tick.pose2d.x, y: tick.pose2d.y, z: 0, roll: 0, pitch: 0, yaw: tick.pose2d.yaw} :
        {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};
    pages.push(...encodeValuePages(
        {
          streamId,
          sequenceId: tick.sequenceId,
          timestampNs: tick.timestampNs,
          dictionaryId: dictId,
          channelCount: specs.length
        },
        chassis, true, samples));
  }

  const decoder = new TelemetryDecoder();
  const snapshots: Snapshot[] = decoder.decodeAll(concatPages(pages));
  const store = new TelemetryStore(cb => cb());
  store.ingest(snapshots, true);
  store.setCursor(ticks.at(-1)!.timestampNs.toString());
  return {store, dict: store.dictionary()};
}

function formatReviewValue(num: number, exact?: string): number|string {
  if (exact !== undefined) return exact;
  if (Number.isNaN(num)) return 'NaN';
  if (num === Infinity) return 'Infinity';
  if (num === -Infinity) return '-Infinity';
  return num;
}

function buildRecordedSource(specs: ChannelSpec[], ticks: TickSpec[]): {
  recorded: RecordedSource;
  dict: ChannelInfo[];
} {
  const dict: ChannelInfo[] = specs.map(s => ({name: s.name, unit: s.unit, labels: []}));
  const bounds = parseBounds({
    ...BOUNDS,
    start_ns: ticks[0].timestampNs.toString(),
    end_ns: ticks.at(-1)!.timestampNs.toString(),
    pose_topic: '/pose_estimator/state'
  });

  const server = fakeServer(url => {
    if (!url.pathname.endsWith('/snapshot')) return undefined;
    const reqNs = BigInt(url.searchParams.get('t_ns') ?? '0');
    let chosen = ticks[0];
    for (const t of ticks) {
      if (t.timestampNs <= reqNs) chosen = t;
    }
    const vals = tickChannelValues(chosen);
    const channelsPayload: Record<string, {value: number|string; sample_ns: string}> = {};
    const sampleNs = chosen.timestampNs.toString();
    for (const [name, entry] of Object.entries(vals)) {
      channelsPayload[name] = {
        value: formatReviewValue(entry.num, entry.exact),
        sample_ns: sampleNs
      };
    }
    return json({t_ns: chosen.timestampNs.toString(), channels: channelsPayload});
  });

  const recorded = new RecordedSource(
      SERVER, 'parity-session', dict, bounds, server.fetchFn, fakeClock().clock);
  return {recorded, dict};
}

function liveChassisReading(snap: Snapshot|null) {
  if (!snap) return null;
  if (snap.channels['pose/valid'] === 0) return null;
  return {pose: snap.chassis, stale: false};
}

// REQ-DEV-56, REQ-SAFE-35: Live TLM3 TelemetryStore and `.tlog` RecordedSource
// produce identical WorldObjectEntry decodes, EgoPose3dView, and 6-DoF
// resolveViewportPoses outputs even when /sim/state/chassis is absent and
// [studio] pose_topic = "/pose_estimator/state" is 2D.
test('live TLM3 TelemetryStore and .tlog RecordedSource yield identical WorldState and 6-DoF Pose3d', async () => {
  const specs = buildDictionarySpecs();
  const t0 = START + 1_000_000_000n;
  const ticks: TickSpec[] = [{
    sequenceId: 1n,
    timestampNs: t0,
    pose2d: {x: 3.05, y: 2.45, yaw: 0.42, valid: true},
    ego3d: {
      x: 3.0,
      y: 2.5,
      z: 0.16,
      roll: 0.2094395,   // +12 deg
      pitch: -0.1396263, // -8 deg
      yaw: 0.40,
      valid: true,
      attitudeValid: true,
      altitudeValid: true
    },
    worldValid: true,
    poseValid: true,
    objects: [
      {
        track_id: 1,
        class_id: 1,
        object_class: WORLD_OBJECT_CLASS.GamePiece,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.GeometryPrior,
        x_m: 5.4,
        y_m: 3.2,
        z_m: 0.075,
        vx_mps: 0.85,
        vy_mps: -0.35,
        vz_mps: 0.0,
        yaw_rad: 0.0,
        radius_m: 0.075,
        confidence_frac: 0.94,
        last_seen_ns: t0 - 20_000_000n,
        source_mask: 1
      },
      {
        track_id: 2,
        class_id: 101,
        object_class: WORLD_OBJECT_CLASS.RobotBlue,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.MonocularDepth,
        x_m: 6.2,
        y_m: 1.8,
        z_m: 0.25,
        vx_mps: 1.1,
        vy_mps: 0.2,
        vz_mps: 0.0,
        yaw_rad: 0.9,
        radius_m: 0.45,
        confidence_frac: 0.91,
        last_seen_ns: t0 - 15_000_000n,
        source_mask: 2
      },
      {
        track_id: 3,
        class_id: 202,
        object_class: WORLD_OBJECT_CLASS.RobotRed,
        tracking_state: WORLD_TRACKING_STATE.Coasted,
        depth_source: WORLD_DEPTH_SOURCE.GeometryPrior,
        x_m: 7.5,
        y_m: 4.1,
        z_m: 0.25,
        vx_mps: -0.5,
        vy_mps: 0.4,
        vz_mps: 0.0,
        yaw_rad: -1.1,
        radius_m: 0.45,
        confidence_frac: 0.72,
        last_seen_ns: t0 - 300_000_000n,
        source_mask: 2
      },
      {
        track_id: 4,
        class_id: 9,
        object_class: WORLD_OBJECT_CLASS.FieldObjective,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.MultiCameraTriangulation,
        x_m: 8.3,
        y_m: 4.0,
        z_m: 1.35,
        vx_mps: 0.0,
        vy_mps: 0.0,
        vz_mps: 0.0,
        yaw_rad: 0.0,
        radius_m: 0.35,
        confidence_frac: 0.97,
        last_seen_ns: t0,
        source_mask: 3
      }
    ]
  }];

  const {store, dict: liveDict} = encodeLiveStore(specs, ticks);
  const {recorded, dict: recDict} = buildRecordedSource(specs, ticks);
  await settle();

  const liveSnap = store.snapshotAtCursor();
  const recSnap = recorded.snapshotAtCursor();
  assert.ok(liveSnap);
  assert.ok(recSnap);

  const liveWorld = readWorldState(liveSnap, liveDict);
  const recWorld = readWorldState(recSnap, recDict);
  assert.deepEqual(recWorld, liveWorld);
  assert.equal(recWorld.objects.length, 4);
  assert.equal(recWorld.objects[0].depth_source, WORLD_DEPTH_SOURCE.GeometryPrior);
  assert.equal(recWorld.objects[1].depth_source, WORLD_DEPTH_SOURCE.MonocularDepth);
  assert.equal(recWorld.objects[3].depth_source, WORLD_DEPTH_SOURCE.MultiCameraTriangulation);
  assert.equal(recWorld.objects[3].source_mask, 3);

  const liveEgo = readEgoPose3d(liveSnap, liveDict, '/pose_estimator/state');
  const recEgo = readEgoPose3d(recSnap, recDict, '/pose_estimator/state');
  assert.deepEqual(recEgo, liveEgo);
  assert.ok(recEgo && Math.abs(recEgo.roll_rad - 0.2094395) < 1e-7);

  const liveViewport = resolveViewportPoses(
      liveChassisReading(liveSnap), liveSnap, liveDict, '/pose_estimator/state', false, false);
  const recChassis = recorded.chassis();
  const recViewport = resolveViewportPoses(
      recChassis ? {pose: recChassis.pose, stale: false} : null,
      recSnap, recDict, '/pose_estimator/state', false, false);
  assert.deepEqual(recViewport, liveViewport);
  assert.equal(recViewport.primary?.pose.roll, 0.2094395);
  assert.equal(recViewport.primary?.pose.pitch, -0.1396263);
  assert.equal(recViewport.primary?.pose.z, 0.16);
  assert.equal(recViewport.ghost?.kind, 'estimate');
  assert.ok(recViewport.delta && recViewport.delta.position_m > 0.05);

  recorded.close();
});

// REQ-DEV-56, REQ-SAFE-35: Multi-tick timeline scrubbing in live TelemetryStore
// and `.tlog` RecordedSource tracks state transitions and 6-DoF tilt changes
// with exact parity across every tick.
test('timeline scrubbing across live and .tlog snapshots maintains exact 3D parity', async () => {
  const specs = buildDictionarySpecs();
  const t0 = START + 2_000_000_000n;
  const t1 = START + 2_100_000_000n;
  const ticks: TickSpec[] = [
    {
      sequenceId: 1n,
      timestampNs: t0,
      pose2d: {x: 2.0, y: 4.0, yaw: 0.0, valid: true},
      ego3d: {
        x: 2.0, y: 4.0, z: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0,
        valid: true, attitudeValid: false, altitudeValid: false
      },
      worldValid: true,
      poseValid: true,
      objects: [{
        track_id: 7,
        class_id: 1,
        object_class: WORLD_OBJECT_CLASS.GamePiece,
        tracking_state: WORLD_TRACKING_STATE.Tentative,
        depth_source: WORLD_DEPTH_SOURCE.GeometryPrior,
        x_m: 4.0, y_m: 4.0, z_m: 0.075,
        vx_mps: 0.0, vy_mps: 0.0, vz_mps: 0.0,
        yaw_rad: 0.0, radius_m: 0.075, confidence_frac: 0.85,
        last_seen_ns: t0, source_mask: 1
      }]
    },
    {
      sequenceId: 2n,
      timestampNs: t1,
      pose2d: {x: 2.2, y: 4.0, yaw: 0.1, valid: true},
      ego3d: {
        x: 2.2, y: 4.0, z: 0.12, roll: -0.15, pitch: 0.11, yaw: 0.1,
        valid: true, attitudeValid: true, altitudeValid: true
      },
      worldValid: true,
      poseValid: true,
      objects: [{
        track_id: 7,
        class_id: 1,
        object_class: WORLD_OBJECT_CLASS.GamePiece,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.MultiCameraTriangulation,
        x_m: 4.15, y_m: 4.05, z_m: 0.075,
        vx_mps: 1.5, vy_mps: 0.5, vz_mps: 0.0,
        yaw_rad: 0.0, radius_m: 0.075, confidence_frac: 0.96,
        last_seen_ns: t1, source_mask: 3
      }]
    }
  ];

  const {store, dict: liveDict} = encodeLiveStore(specs, ticks);
  const {recorded, dict: recDict} = buildRecordedSource(specs, ticks);

  for (const targetNs of [t0.toString(), t1.toString(), t0.toString()]) {
    store.setCursor(targetNs);
    recorded.seek(targetNs);
    await settle();

    const liveSnap = store.snapshotAtCursor();
    const recSnap = recorded.snapshotAtCursor();
    assert.ok(liveSnap && recSnap);
    assert.deepEqual(readWorldState(recSnap, recDict), readWorldState(liveSnap, liveDict));
    assert.deepEqual(
        readEgoPose3d(recSnap, recDict, '/pose_estimator/state'),
        readEgoPose3d(liveSnap, liveDict, '/pose_estimator/state'));

    const liveV = resolveViewportPoses(
        liveChassisReading(liveSnap), liveSnap, liveDict, '/pose_estimator/state', false, false);
    const rc = recorded.chassis();
    const recV = resolveViewportPoses(
        rc ? {pose: rc.pose, stale: false} : null,
        recSnap, recDict, '/pose_estimator/state', false, false);
    assert.deepEqual(recV, liveV);
  }

  recorded.close();
});

// REQ-DEV-56, REQ-SAFE-35: Non-finite channel poisoning (NaN, +Inf, -Inf) and
// invalid Pose3d fail closed identically across live TLM3 and `.tlog` replay.
test('non-finite channel poisoning fails closed identically across live and .tlog paths', async () => {
  const specs = buildDictionarySpecs();
  const t0 = START + 3_000_000_000n;
  const ticks: TickSpec[] = [{
    sequenceId: 1n,
    timestampNs: t0,
    pose2d: {x: 1.5, y: 2.0, yaw: 0.25, valid: true},
    ego3d: {
      x: 1.5, y: 2.0, z: 0.1, roll: Number.NaN, pitch: -0.05, yaw: 0.25,
      valid: true, attitudeValid: true, altitudeValid: true
    },
    worldValid: true,
    poseValid: true,
    objects: [
      {
        track_id: 10,
        class_id: 1,
        object_class: WORLD_OBJECT_CLASS.GamePiece,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.GeometryPrior,
        x_m: Number.NaN, y_m: 1.0, z_m: 0.075,
        vx_mps: 0.0, vy_mps: 0.0, vz_mps: 0.0,
        yaw_rad: 0.0, radius_m: 0.075, confidence_frac: 0.9,
        last_seen_ns: t0, source_mask: 1
      },
      {
        track_id: 11,
        class_id: 2,
        object_class: WORLD_OBJECT_CLASS.RobotBlue,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.MonocularDepth,
        x_m: 4.0, y_m: 2.0, z_m: 0.25,
        vx_mps: Number.POSITIVE_INFINITY, vy_mps: 0.0, vz_mps: 0.0,
        yaw_rad: 0.0, radius_m: 0.45, confidence_frac: 0.9,
        last_seen_ns: t0, source_mask: 2
      },
      {
        track_id: 12,
        class_id: 3,
        object_class: WORLD_OBJECT_CLASS.FieldObjective,
        tracking_state: WORLD_TRACKING_STATE.Confirmed,
        depth_source: WORLD_DEPTH_SOURCE.MultiCameraTriangulation,
        x_m: 7.0, y_m: 4.0, z_m: 1.2,
        vx_mps: 0.0, vy_mps: 0.0, vz_mps: 0.0,
        yaw_rad: 0.0, radius_m: 0.35, confidence_frac: 0.95,
        last_seen_ns: t0, source_mask: 3
      }
    ]
  }];

  const {store, dict: liveDict} = encodeLiveStore(specs, ticks);
  const {recorded, dict: recDict} = buildRecordedSource(specs, ticks);
  await settle();

  const liveSnap = store.snapshotAtCursor();
  const recSnap = recorded.snapshotAtCursor();
  assert.ok(liveSnap && recSnap);

  const liveWorld = readWorldState(liveSnap, liveDict);
  const recWorld = readWorldState(recSnap, recDict);
  assert.deepEqual(recWorld, liveWorld);
  // Only track_id 12 survives non-finite filtering.
  assert.equal(recWorld.objects.length, 1);
  assert.equal(recWorld.objects[0].track_id, 12);

  // Poisoned roll_rad makes readEgoPose3d fail closed (null) on both paths,
  // falling back cleanly to 2D pose_estimator/state chassis.
  assert.equal(readEgoPose3d(liveSnap, liveDict, '/pose_estimator/state'), null);
  assert.equal(readEgoPose3d(recSnap, recDict, '/pose_estimator/state'), null);

  const liveV = resolveViewportPoses(
      liveChassisReading(liveSnap), liveSnap, liveDict, '/pose_estimator/state', false, false);
  const rc = recorded.chassis();
  const recV = resolveViewportPoses(
      rc ? {pose: rc.pose, stale: false} : null,
      recSnap, recDict, '/pose_estimator/state', false, false);
  assert.deepEqual(recV, liveV);
  assert.equal(recV.primary?.pose.roll, 0);
  assert.equal(recV.primary?.pose.x, 1.5);

  recorded.close();
});
