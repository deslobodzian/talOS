import assert from 'node:assert/strict';
import {test} from 'node:test';

import {TelemetryDecoder, Timeline, type Snapshot} from '../src/core';
import {AlertLevel, ChannelKind, concatPages, dictionaryId, encodeDictionaryPages, encodeValuePages, rawFromDouble} from '../src/encode';
import {AlertTracker} from '../src/data/alerts';
import {decodeColumnarLog} from '../src/data/columnar';
import {TelemetryStore} from '../src/data/store';

const DS = 'hw/state/driver_station/';

function snap(seq: number, ts: bigint, channels: Record<string, number> = {}): Snapshot {
  return {
    stream_id: 'a',
    sequence_id: String(seq),
    timestamp_ns: String(ts),
    dictionary_id: 1,
    chassis: {x: seq, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: Object.assign(Object.create(null), channels),
    units: Object.create(null),
    labels: Object.create(null)
  };
}

test('snapshotAt matches held history at and between every sample', () => {
  const frames: Snapshot[] = [];
  const timeline = new Timeline();
  for (let i = 0; i < 200; i++) {
    const frame = snap(i, 1_000_000_000n + BigInt(i) * 20_000_000n, {
      'drivetrain/state/velocity': i * 0.5,
      'hw/status/battery_v': 12 + (i % 3) * 0.1
    });
    frames.push(frame);
    timeline.append(frame);
  }
  const store = new TelemetryStore(cb => cb());
  store.ingest(frames, true);

  for (let offset = -51; offset <= 451; offset++) {
    const cursor = 1_000_000_000n + BigInt(offset) * 10_000_000n;
    const expected = timeline.at(cursor);
    const actual = store.snapshotAt(String(cursor));
    if (expected === null) {
      assert.equal(actual, null);
    } else {
      assert.ok(actual);
      assert.equal(actual.timestamp_ns, expected.timestamp_ns);
      assert.equal(actual.sequence_id, expected.sequence_id);
      assert.equal(actual.stream_id, expected.stream_id);
      assert.deepEqual(actual.channels, expected.channels);
      assert.deepEqual(actual.chassis, expected.chassis);
    }
  }
});

test('channels first declared later are NaN-backfilled', () => {
  const store = new TelemetryStore(cb => cb());
  store.ingest([snap(0, 1n, {a: 1}), snap(1, 2n, {a: 2, b: 5})], true);
  store.setCursor('2');
  const series = store.series(['a', 'b'], 'all');
  assert.deepEqual(Array.from(series.values.a), [1, 2]);
  assert.deepEqual(Array.from(series.values.b), [NaN, 5]);
  assert.equal(store.snapshotAt('1')!.channels.b, undefined);
});

test('dictionary ids above 2^31 (uint32 on the wire) reconstruct', () => {
  const store = new TelemetryStore(cb => cb());
  const id = 0xdeadbeef;
  store.ingest([{...snap(0, 1n, {a: 1}), dictionary_id: id,
                 units: Object.assign(Object.create(null), {a: 'V'})}], true);
  const snapshot = store.snapshotAt('1');
  assert.ok(snapshot);
  assert.equal(snapshot.dictionary_id, id);
  assert.equal(snapshot.units.a, 'V');
});

test('reset clears the ring and the dictionary', () => {
  const store = new TelemetryStore(cb => cb());
  store.ingest([snap(0, 1n, {a: 1}), snap(1, 2n, {a: 2})], true);
  store.ingest([snap(2, 3n, {b: 3})], true);
  assert.deepEqual(store.dictionary().map(c => c.name), ['b']);
  assert.equal(store.snapshotAt('1'), null);
  assert.equal(store.snapshotAt('3')!.channels.b, 3);
});


test('a reused ring slot does not leak the previous frame value', () => {
  const store = new TelemetryStore(cb => cb(), 4);
  store.ingest([
    snap(0, 1n, {a: 0, b: 100}),
    snap(1, 2n, {a: 1, b: 101}),
    snap(2, 3n, {a: 2, b: 102}),
    snap(3, 4n, {a: 3, b: 103}),
    snap(4, 5n, {a: 4}),      // omits b; reuses frame 0's slot (b=100)
    snap(5, 6n, {a: 5, b: 105})
  ], true);
  assert.equal(store.snapshotAt('2'), null);

  // Frame 4 omitted b and must read as absent, not the overwritten 100.
  assert.equal(store.snapshotAt('5')!.channels.a, 4);
  assert.equal(store.snapshotAt('5')!.channels.b, undefined);

  store.setCursor('5');
  const series = store.series(['a', 'b'], 'all');
  // Retained frames are 2, 3, 4 (frames 0 and 1 fell off the front).
  assert.deepEqual(Array.from(series.values.a), [2, 3, 4]);
  assert.deepEqual(Array.from(series.values.b), [102, 103, NaN]);
});

test('series windows: all and seconds', () => {
  const store = new TelemetryStore(cb => cb());
  const frames: Snapshot[] = [];
  for (let i = 0; i <= 10; i++)
    frames.push(snap(i, 1_000_000_000n + BigInt(i) * 1_000_000_000n, {a: i}));
  store.ingest(frames, true);
  store.setCursor(String(1_000_000_000n + 10n * 1_000_000_000n));

  const all = store.series(['a'], 'all');
  assert.equal(all.times.length, 11);
  assert.equal(all.values.a[10], 10);
  assert.equal(all.t0_ns, '1000000000');

  // 4 seconds of history ending at 10s: frames at t >= 6s.
  const window = store.series(['a'], {seconds: 4});
  assert.deepEqual(Array.from(window.values.a), [6, 7, 8, 9, 10]);
});


test('mode bands are maintained incrementally', () => {
  const store = new TelemetryStore(cb => cb());
  store.ingest([
    snap(0, 1n, {[DS + 'connected']: 1, [DS + 'enabled']: 0}),
    snap(1, 2n, {[DS + 'connected']: 1, [DS + 'enabled']: 0}),
    snap(2, 3n, {[DS + 'connected']: 1, [DS + 'enabled']: 1, [DS + 'teleop']: 1})
  ], true);
  assert.deepEqual(store.modeBands(), [
    {start_ns: '1', end_ns: '2', mode: 'disabled'},
    {start_ns: '3', end_ns: '3', mode: 'teleop'}
  ]);
});

test('subscribe notifies once per batch via the injected scheduler', () => {
  const queue: (() => void)[] = [];
  const store = new TelemetryStore(cb => queue.push(cb));
  let notified = 0;
  store.subscribe(() => notified++);
  store.ingest([snap(0, 1n, {a: 1})], true);
  store.ingest([snap(1, 2n, {a: 2})], false);
  assert.equal(queue.length, 1);  // one scheduled callback, not two
  assert.equal(notified, 0);      // not flushed yet
  queue[0]();
  assert.equal(notified, 1);
  assert.equal(store.version, 2);
});

test('historical snapshots retain their own dictionary metadata', () => {
  const store = new TelemetryStore(cb => cb(), 3);
  const old = snap(0, 1n, {mode: 0});
  old.units = {mode: 'old-unit'};
  old.labels = {mode: ['old-label']};
  const current = {...snap(1, 2n, {mode: 0}), dictionary_id: 2,
    units: {mode: 'new-unit'}, labels: {mode: ['new-label']}};
  store.ingest([old], true);
  const cached = store.snapshotAt('1')!;
  store.ingest([current], false);
  assert.strictEqual(store.snapshotAt('1'), cached);
  assert.deepEqual({...store.snapshotAt('1')!.units}, old.units);
  assert.deepEqual({...store.snapshotAt('1')!.labels}, old.labels);
  assert.deepEqual({...store.snapshotAt('2')!.units}, current.units);
  assert.deepEqual({...store.snapshotAt('2')!.labels}, current.labels);
  // Also reconstruct an old frame that was never memoised.
  const fresh = new TelemetryStore(cb => cb());
  fresh.ingest([old, current], true);
  assert.deepEqual({...fresh.snapshotAt('1')!.units}, old.units);
  assert.deepEqual({...fresh.snapshotAt('1')!.labels}, old.labels);
});

test('dictionary eviction bounds columns and metadata to retained channels', () => {
  const store = new TelemetryStore(cb => cb(), 3);
  for (let i = 0; i < 40; i++) {
    const name = `channel-${i}`;
    store.ingest([{...snap(i, BigInt(i + 1), {[name]: i}),
      dictionary_id: i, units: {[name]: 'V'}}], false);
    assert.equal(store.dictionary().length, Math.min(i + 1, 3));
    // Storage, not just the visible dictionary, must be released.
    const storage = store as unknown as {
      columns: Map<string, Float64Array>; dictionaries: Map<number, unknown>;
    };
    assert.equal(storage.columns.size, Math.min(i + 1, 3));
    assert.equal(storage.dictionaries.size, Math.min(i + 1, 3));
    if (i >= 3) {
      assert.equal(store.channelInfo(`channel-${i - 3}`), undefined);
      store.setCursor(String(i + 1));
      assert.ok([...store.series([`channel-${i - 3}`], 'all').values[`channel-${i - 3}`]]
          .every(Number.isNaN));
    }
  }
});

test('shared channels survive until their last dictionary is evicted', () => {
  const store = new TelemetryStore(cb => cb(), 2);
  store.ingest([
    {...snap(0, 1n, {shared: 1}), dictionary_id: 1},
    {...snap(1, 2n, {shared: 2}), dictionary_id: 2},
    {...snap(2, 3n, {other: 3}), dictionary_id: 3}
  ], true);
  assert.equal(store.snapshotAt('2')!.channels.shared, 2);
  assert.ok(store.channelInfo('shared'));
  store.ingest([{...snap(3, 4n, {other: 4}), dictionary_id: 3}], false);
  assert.equal(store.channelInfo('shared'), undefined);
});

// REQ-OPS-23, REQ-OPS-37, REQ-DEV-56: zero-Snapshot decodeColumnarLog +
// TelemetryStore.ingestColumnar matches frame-by-frame decodeAll +
// TelemetryStore.ingest across alerts, counter runs expiring over steady
// frames, presence-only estimator channels, derived channels, 64-bit integers,
// multi-stream restarts, ring eviction, and live appends after import.
test('decodeColumnarLog and ingestColumnar match frame-by-frame ingest identically', () => {
  const specs = [
    {name: `${DS}connected`, unit: '', kind: ChannelKind.Bool},
    {name: `${DS}enabled`, unit: '', kind: ChannelKind.Bool},
    {name: `${DS}autonomous`, unit: '', kind: ChannelKind.Bool},
    {name: `${DS}teleop`, unit: '', kind: ChannelKind.Bool},
    {name: `${DS}test`, unit: '', kind: ChannelKind.Bool},
    {name: `${DS}estop`, unit: '', kind: ChannelKind.Bool},
    {name: 'hw/status/alert_error_link_lost', unit: '', kind: ChannelKind.Bool, alert: AlertLevel.Error},
    {name: 'hw/status/clock_resets_count', unit: '', kind: ChannelKind.UInt},
    {name: 'pose_estimator/state/valid', unit: '', kind: ChannelKind.Bool},
    {name: 'pose_estimator/state/observation_accepted_count', unit: '', kind: ChannelKind.UInt},
    {name: 'arm/state/mode', unit: '', kind: ChannelKind.Int, labels: ['idle', 'intake', 'score']},
    {name: 'sim/state/pose/x_m', unit: 'm', kind: ChannelKind.Double},
    {name: 'sim/state/pose/y_m', unit: 'm', kind: ChannelKind.Double},
    {name: 'sim/state/pose/yaw_rad', unit: 'rad', kind: ChannelKind.Double},
    {name: 'pose/valid', unit: '', kind: ChannelKind.Bool},
    {name: 'sensor/big_u64', unit: '', kind: ChannelKind.UInt},
    {name: 'sensor/double_val', unit: 'm', kind: ChannelKind.Double},
  ];
  const dictId = dictionaryId(specs);
  const chassis = {x: 1, y: 2, z: 0, roll: 0, pitch: 0, yaw: 0};
  const stepNs = 200_000_000n;  // 200 ms between frames
  const pages: Uint8Array[] = [];
  const hdr = (stream: bigint, seq: bigint, ts: bigint) => ({
    streamId: stream, sequenceId: seq, timestampNs: ts,
    dictionaryId: dictId, channelCount: specs.length
  });
  pages.push(...encodeDictionaryPages(hdr(50n, 1n, 1_000_000_000n), specs));

  // 12 frames on stream 50 spanning 2.2 s:
  // - Frame 0: disabled, alert=0, clock_resets=0, est valid=1, accepted=10, mode=0
  // - Frame 1: enabled auto, alert=1, clock_resets=1 (run starts), accepted=11
  // - Frame 2: clock_resets=2 (run advances), accepted=12, mode=1 (enum change)
  // - Frames 3..8: steady counters & mode (observation_accepted_count keeps
  //   incrementing every frame! Counter run must still close at +1.0 s on frame 7!)
  // - Frame 9: est valid drops 1 -> 0 (fires estimator-valid-edge!), alert clears
  // - Frame 10: NaN double, absent big_u64
  // - Frame 11: stream 51 restart (teleop)
  for (let i = 0; i <= 10; i++) {
    const ts = 1_000_000_000n + BigInt(i) * stepNs;
    const enabled = i >= 1 ? 1n : 0n;
    const auto = i >= 1 ? 1n : 0n;
    const alert = (i >= 1 && i <= 8) ? 1n : 0n;
    const resets = i === 0 ? 0n : i === 1 ? 1n : 2n;
    const estValid = i >= 9 ? 0n : 1n;
    const accepted = BigInt(10 + i);
    const armMode = i >= 2 ? 1n : 0n;
    const dbl = i === 10 ? NaN : i === 0 ? -0.0 : i * 0.5;
    const samples: [number, bigint][] = [
      [0, 1n], [1, enabled], [2, auto], [3, 0n], [4, 0n], [5, 0n],
      [6, alert], [7, resets], [8, estValid], [9, accepted], [10, armMode],
      [11, rawFromDouble(4)], [12, rawFromDouble(6)], [13, rawFromDouble(0)],
      [14, 1n], [16, rawFromDouble(dbl)],
    ];
    const absent: number[] = [];
    if (i < 10) samples.push([15, 18446744073709551615n - BigInt(i)]);
    else absent.push(15);
    pages.push(...encodeValuePages(hdr(50n, BigInt(i + 1), ts), chassis, i === 0, samples, absent));
  }
  // Stream 51 restart
  const restartTs = 1_000_000_000n + 11n * stepNs;
  pages.push(...encodeDictionaryPages(hdr(51n, 1n, restartTs), specs));
  pages.push(...encodeValuePages(hdr(51n, 1n, restartTs), chassis, true, [
    [0, 1n], [1, 1n], [2, 0n], [3, 1n], [4, 0n], [5, 0n],
    [6, 0n], [7, 0n], [8, 1n], [9, 1n], [10, 2n],
    [11, rawFromDouble(1)], [12, rawFromDouble(2)], [13, rawFromDouble(0)],
    [14, 1n], [15, 7n], [16, rawFromDouble(9.5)]
  ]));

  const log = concatPages(pages);

  // Reference path: frame-by-frame decodeAll + TelemetryStore.ingest
  const refFrames = new TelemetryDecoder().decodeAll(log);
  const refTracker = new AlertTracker();
  for (const f of refFrames) refTracker.push(f);
  const refStore = new TelemetryStore(() => {});
  refStore.setAlertLatch(refTracker.latch());
  refStore.ingest(refFrames, true);

  // Columnar path
  const decoded = decodeColumnarLog(log, 30000);
  const colStore = new TelemetryStore(() => {});
  colStore.ingestColumnar(decoded.batch);

  assert.deepEqual(colStore.events(), refStore.events(), 'events match identically');
  assert.ok(colStore.events().some(e => e.title.includes('clock_resets_count stopped increasing')),
            'counter run closed after 1 s of steady frames');
  assert.ok(colStore.events().some(e => e.title === 'pose_estimator invalid'),
            'estimator-valid-edge fired with presence-only accepted_count');
  assert.ok(colStore.events().some(e => e.category === 'stream'),
            'stream restart event emitted');
  assert.deepEqual(colStore.modeBands(), refStore.modeBands(), 'mode bands match');
  assert.deepEqual(colStore.alertLatch(), refStore.alertLatch(), 'alert latch matches');
  assert.deepEqual(colStore.dictionary(), refStore.dictionary(), 'dictionary matches');

  for (const f of refFrames) {
    assert.deepEqual(colStore.snapshotAt(f.timestamp_ns), refStore.snapshotAt(f.timestamp_ns));
  }
  const endTs = refFrames.at(-1)!.timestamp_ns;
  assert.deepEqual(
      colStore.series(['derived/pose_error_m', 'sensor/double_val'], 'all', endTs),
      refStore.series(['derived/pose_error_m', 'sensor/double_val'], 'all', endTs));

  // Ring eviction (capacity = 5 < 12 frames) + lazy backing bounds/materialize
  const smallDecoded = decodeColumnarLog(log, 5);
  assert.equal(smallDecoded.batch.count, 5);
  assert.equal(smallDecoded.backing.dropPrefix, 7);
  const smallTl = Timeline.fromLazyBacking(smallDecoded.backing, 5);
  assert.deepEqual(smallTl.bounds(), {
    start: refFrames[7].timestamp_ns,
    end: refFrames[11].timestamp_ns
  });
  assert.equal(smallTl.latest()?.timestamp_ns, refFrames[11].timestamp_ns);
  assert.equal(smallTl.frames.length, 5);
  assert.equal(smallTl.frames[0].timestamp_ns, refFrames[7].timestamp_ns);

  const smallStore = new TelemetryStore(() => {}, 5);
  smallStore.ingestColumnar(smallDecoded.batch);
  assert.equal(smallStore.snapshotAt(refFrames[7].timestamp_ns)?.timestamp_ns,
               refFrames[7].timestamp_ns);
  // Appending after ingestColumnar grows capacity cleanly when bufCapacity < capacity.
  const growStore = new TelemetryStore(() => {}, 20);
  growStore.ingestColumnar(decodeColumnarLog(log, 20).batch);
  growStore.ingest([{
    ...refFrames.at(-1)!,
    sequence_id: '2',
    timestamp_ns: String(restartTs + stepNs),
  }], false);
  assert.equal(growStore.snapshotAt(String(restartTs + stepNs))?.sequence_id, '2');

  // Empty dictionary-only log imports cleanly with 0 frames.
  const emptyLog = concatPages(encodeDictionaryPages(hdr(60n, 1n, 100n), specs));
  const emptyDecoded = decodeColumnarLog(emptyLog, 100);
  assert.equal(emptyDecoded.batch.count, 0);
  const emptyStore = new TelemetryStore(() => {});
  emptyStore.ingestColumnar(emptyDecoded.batch);
  assert.equal(emptyStore.snapshotAt('100'), null);

  // Non-monotonic timestamps fail closed.
  const badLog = concatPages([
    ...encodeDictionaryPages(hdr(70n, 1n, 200n), specs),
    ...encodeValuePages(hdr(70n, 1n, 200n), chassis, true, [[0, 1n]]),
    ...encodeValuePages(hdr(70n, 2n, 100n), chassis, false, [[0, 1n]])
  ]);
  assert.throws(() => decodeColumnarLog(badLog, 100), /strictly increase/);
});
