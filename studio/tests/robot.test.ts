import assert from 'node:assert/strict';
import {test} from 'node:test';

import type {Snapshot} from '../src/core';
import {
  canBusReading,
  canBusUnread,
  driverStationMode,
  robotStatus
} from '../src/data/robot';
import type {SystemGraph, SystemNode} from '../src/system';
import type {SystemState} from '../src/data/types';

function snap(channels: Record<string, number>, labels: Record<string, string[]> = {}): Snapshot {
  return {
    stream_id: 'stream-a',
    sequence_id: '1',
    timestamp_ns: '1000000000',
    dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels,
    units: {},
    labels
  };
}

const DS = 'hw/state/driver_station/';
const noSystem: SystemState =
    {graph: null, stale: true, rates: {}, error: '', declared: null, declaredError: ''};

function node(name: string, alive: boolean): SystemNode {
  return {
    name, target: 't', slot: 0, pid: '1', session_id: '1', generation: '1',
    start_wall_ns: '0', heartbeat_wall_ns: '0', dispatch_count: '0',
    declared_sources: 0, alive, simulation: false, replay: false,
    sources: [], selections: []
  };
}

function graph(nodes: SystemNode[]): SystemGraph {
  return {
    version: 2, wall_ns: '0',
    registry: {available: true, node_capacity: 32, source_capacity: 64, liveness_timeout_ns: '5000000000'},
    bridge: {topic: '/talos/telemetry', clients: 0, frames_forwarded: '0', invalid: '0', ws_drops: '0'},
    nodes, topics: []
  };
}

test('mode precedence: estop > disconnected > disabled > mode', () => {
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 1, [DS + 'enabled']: 1, [DS + 'autonomous']: 1, [DS + 'estop']: 1
  })), 'estop');
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 0, [DS + 'enabled']: 1, [DS + 'teleop']: 1
  })), 'disconnected');
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 1, [DS + 'enabled']: 0, [DS + 'autonomous']: 1
  })), 'disabled');
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 1, [DS + 'enabled']: 1, [DS + 'teleop']: 1
  })), 'teleop');
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 1, [DS + 'enabled']: 1, [DS + 'test']: 1
  })), 'test');
  assert.equal(driverStationMode(snap({
    [DS + 'connected']: 1, [DS + 'enabled']: 1, [DS + 'autonomous']: 1
  })), 'autonomous');
});

test('a mode flag without the enabled flag is unknown, not an enabled mode', () => {
  for (const mode of ['autonomous', 'teleop', 'test'])
    assert.equal(driverStationMode(snap({[DS + 'connected']: 1, [DS + mode]: 1})), null);
  // E-stop and a lost link are facts without it.
  assert.equal(driverStationMode(snap({[DS + 'estop']: 1, [DS + 'teleop']: 1})), 'estop');
  assert.equal(driverStationMode(snap({[DS + 'connected']: 0, [DS + 'teleop']: 1})),
               'disconnected');
});

test('robotStatus nulls when channels absent', () => {
  const status = robotStatus(snap({'hw/status/battery_v': 12.3}), noSystem);
  assert.equal(status.ds.mode, null);
  assert.equal(status.ds.enabled, null);
  assert.equal(status.ds.matchTime_s, null);
  assert.equal(status.ds.fms, null);
  assert.equal(status.ds.alliance, null);
  assert.equal(status.power.battery_v, 12.3);
  assert.equal(status.power.brownout, null);
  assert.deepEqual(status.power.canBuses, []);
  assert.equal(status.power.healthValid, null);
  assert.equal(status.link.stateAge_us, null);
  assert.equal(status.link.configured, null);
  assert.equal(status.link.faultMask, null);
  assert.equal(status.link.timedOutMask, null);
  assert.equal(status.estimator, null);
  assert.equal(status.nodes, null);
});

test('live nodes are counted only from a fresh graph', () => {
  const nodes = (stale: boolean) => robotStatus(snap({}), {
    graph: graph([node('a', true), node('b', false)]),
    stale, rates: {}, error: '', declared: null, declaredError: ''
  }).nodes;
  assert.deepEqual(nodes(false), {alive: 1, total: 2});
  assert.deepEqual(nodes(true), {alive: null, total: 2});
});

test('alliance is read through its enum labels; out of range is null', () => {
  const alliance = (value: number) => robotStatus(
      snap({[DS + 'alliance']: value}, {[DS + 'alliance']: ['red', 'blue']}),
      noSystem).ds.alliance;
  assert.equal(alliance(1), 'blue');
  assert.equal(alliance(5), null);
});

// REQ-OPS-20: /hw/status lists one slot per configured CAN bus, "can_s2" first;
// a bus reads as a percentage only while its last read is current, so a
// failed or stale one (whose figure is its last good read's) never passes
// for an idle bus.
test('CAN buses read their utilization only while their last read is current', () => {
  const B = 'hw/status/can_buses/';
  const status = robotStatus(snap({
    'hw/status/can_bus_count': 3,
    [B + '0/read_state']: 1, [B + '0/utilization_frac']: 0.04,
    [B + '1/read_state']: 3, [B + '1/utilization_frac']: 0,
    [B + '1/read_failure_count']: 12,
    [B + '2/read_state']: 4, [B + '2/utilization_frac']: 0.16,
    [B + '3/read_state']: 1, [B + '3/utilization_frac']: 0.5
  }), noSystem);
  const buses = status.power.canBuses;
  assert.deepEqual(buses.map(b => b.label), ['can_s2', 'CAN bus 1', 'CAN bus 2']);
  assert.deepEqual(buses.map(b => b.state), ['ok', 'failed', 'stale']);
  assert.deepEqual(buses.map(canBusReading), ['4%', 'failed', 'stale']);
  assert.deepEqual(buses.map(canBusUnread), [false, true, true]);
  assert.equal(buses[1].readFailures, 12);
});

// REQ-OPS-23: when the declared graph carries the configuration's CAN bus slot
// names (hardware::CanBuses), robotStatus labels each slot by its bus name and
// falls back to "can_s2" / "CAN bus N" for any slot not named.
test('CAN buses use declared slot names when present and fall back when absent', () => {
  const B = 'hw/status/can_buses/';
  const snapshot = snap({
    'hw/status/can_bus_count': 2,
    [B + '0/read_state']: 1, [B + '0/utilization_frac']: 0.12,
    [B + '1/read_state']: 1, [B + '1/utilization_frac']: 0.34
  });
  const named = robotStatus(snapshot, {
    ...noSystem,
    declared: {version: 1, nodes: [], diagnostics: [], can_buses: ['can_s2', 'Shooter']}
  });
  assert.deepEqual(named.power.canBuses.map(b => b.label), ['can_s2', 'Shooter']);

  const fallback = robotStatus(snapshot, noSystem);
  assert.deepEqual(fallback.power.canBuses.map(b => b.label), ['can_s2', 'CAN bus 1']);
});
