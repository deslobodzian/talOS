// Core types, version-mismatch errors, and shared untrusted-JSON bounds for
// the live system graph (`system.ts`), declared graph (`system_declared.ts`),
// and derived views (`system_views.ts`).
//
// uint64 values stay decimal strings, the rule the telemetry timestamps
// already follow: a JSON number is a double, and a sequence counter or a
// nanosecond timestamp loses precision past 2^53.

import {boundedString, fail, list} from './data/validate';

export const MAX_SYSTEM_BYTES = 1 << 20;

// studio/bridge/system.h's kSystemGraphVersion: the document's fields and
// the order of the fast values a `talos.system_graph.update` carries, which
// fastSlots walks by position. The bridge bumps it whenever that value list
// changes (//studio/bridge:system_test pins each version's list), so a page
// and a bridge of different builds can tell. The live stream reads only this
// version and names any other (GraphVersionMismatch).
export const SYSTEM_GRAPH_VERSION = 3;

// A graph, or an update for one, from a bridge whose graph version is not this
// page's. Neither can be read (an update's values are positional), so the page
// holds no graph rather than one it cannot keep current, which would age to
// stale while the bridge is still sending.
export class GraphVersionMismatch extends Error {
  readonly page = SYSTEM_GRAPH_VERSION;
  constructor(readonly bridge: number) {
    super(`System graph version mismatch: the bridge sends version ${bridge}, ` +
          `this page reads version ${SYSTEM_GRAPH_VERSION}. Load Studio from ` +
          `this bridge, or build both from one revision.`);
  }
}

export type GraphVersions = {bridge: number; page: number};

// The two versions a GraphVersionMismatch named, read back from the error text
// the worker posts (the system state carries the error as a string); null for
// any other error.
export function graphVersionMismatch(error: string): GraphVersions|null {
  const match = /System graph version mismatch: the bridge sends version (\d+), this page reads version (\d+)\./
                    .exec(error);
  return match ? {bridge: Number(match[1]), page: Number(match[2])} : null;
}

export type SourceKind = 'TIMER'|'WATCHER'|'FETCHER'|'SENDER';
export const SOURCE_KINDS: SourceKind[] = ['TIMER', 'WATCHER', 'FETCHER', 'SENDER'];

export const isSubscriber = (kind: SourceKind) =>
    kind === 'WATCHER' || kind === 'FETCHER';

export type SystemSource = {
  id: number; kind: SourceKind; name: string; message_bytes: number;
  alignment: number;
  period_ns: string;
  events: string;
  dropped: string;
  sequence: string;
  last_monotonic_ns: string;
  last_latency_ns: string;
  max_latency_ns: string;

  // How this end expects its far end to behave, as the owning node declared it
  // (talOS/introspection/names.h). `external` means the peer is outside talOS:
  // /hw/command is consumed by the RoboRIO over UDP, so a shared-memory
  // subscriber will never exist. `optional` means this end may legitimately
  // have no peer yet -- /drivetrain/target/auto has no publisher because
  // autonomous is not written. Neither is a fault, and reporting them as faults
  // is what teaches people to ignore a fault report.
  external: boolean;
  optional: boolean;
  observer: boolean;
};

// One talos::Target of a node: the lanes its policy names, and the source of
// the lane it selected last -- who drives the subsystem. Null when nobody
// does: robot disabled, Driver Station stale, or no live lane in the mode.
export type SystemSelection = {sources: string[]; selected: string|null};

// What a node lost of what it should have been woken for or delivered, from
// its registry row (talOS/introspection README "Wake loss"), each cumulative
// since the node started and normally 0: wake notifications its writers could
// not send, prompt watchers whose stalled arms stopped holding its loop
// awake, runs that fell back to polling, and (the hardware bridge) requests
// its latest-value reads passed over.
export const DELIVERY_COUNTERS = [
  'wake_failures', 'stalled_arms', 'wake_fallbacks', 'requests_skipped'
] as const;
export type DeliveryCounter = typeof DELIVERY_COUNTERS[number];
export type DeliveryLoss = Record<DeliveryCounter, string>;

export type SystemNode = {
  name: string; target: string; slot: number; pid: string; session_id: string;
  generation: string;
  start_wall_ns: string;
  heartbeat_wall_ns: string;
  dispatch_count: string;
  declared_sources: number;
  alive: boolean;
  simulation: boolean;
  replay: boolean;
  sources: SystemSource[];
  // The node's Targets, in the order it opened them. Empty for a node that
  // drives nothing, and for a bridge that predates the field.
  selections: SystemSelection[];
  // Null (or absent) from a bridge that predates the counters: not
  // reported, not zero.
  delivery?: DeliveryLoss|null;
  // The devices flush is holding back outputs the node set: robot enabled,
  // no Target returned a target in its last update(), and that update() set
  // an output non-neutral, so every output went out neutral
  // (introspect::kFlagOutputsHeld). False (or absent) for an idle node, a
  // driving one, and a bridge that predates the field.
  outputs_held?: boolean;
};

// The node's nonzero delivery counters, in DELIVERY_COUNTERS order; empty
// when it lost nothing or did not report.
export const deliveryLoss = (node: SystemNode): [DeliveryCounter, string][] =>
    DELIVERY_COUNTERS.filter(key => (node.delivery?.[key] ?? '0') !== '0')
        .map(key => [key, node.delivery![key]]);

// What a source's max latency can include (talOS/events README "latency"): a
// message published while its node was constructing waits in the topic for
// the loop's first drain, and when a prompt watcher is woken by it, its
// latency counts from publication, so the node's construction time lands in
// that watcher's max. The registry row records no first dispatch nor a
// construction time, so the maximum cannot be discounted; every view that
// shows it says so with this note.
export const MAX_LATENCY_NOTE =
    'Worst dispatch latency since the node started. A watcher’s worst can ' +
    'include the node’s construction: a message published before its loop ' +
    'started counts from publication.';

// The worst latency a dispatch measured, across the node's sources
// (MAX_LATENCY_NOTE says what it includes). A sender or fetcher never
// measures one, so it contributes nothing; reporting a number here would be
// inventing one.
export function worstLatency(node: SystemNode): number|null {
  const latencies = node.sources
                        .filter(s => s.kind === 'TIMER' || s.kind === 'WATCHER')
                        .map(s => Number(s.max_latency_ns))
                        .filter(n => Number.isFinite(n));
  return latencies.length ? Math.max(...latencies) : null;
}

export type SystemTopic = {
  name: string; message_bytes: number; publishers: string[];
  subscribers: string[];
  observers: string[];
  published: string;
  received: string;
  dropped: string;
};

export type SystemGraph = {
  version: number; wall_ns: string; registry: {
    available: boolean; node_capacity: number; source_capacity: number;
    liveness_timeout_ns: string;
  };
  bridge: {
    topic: string; clients: number; frames_forwarded: string; invalid: string;
    ws_drops: string;
  };
  nodes: SystemNode[];
  topics: SystemTopic[];
};

// The launcher session of the live process publishing the bridge's telemetry
// topic, from its registry row; null when the graph names none (no registry,
// or the producer is between processes) or its live rows disagree. This is how
// a viewer tells a producer restart within one session (the same session id)
// from a new launcher session behind the same bridge: the manifest the bridge
// serves is the file it was started with, so it cannot say.
export function telemetrySession(graph: SystemGraph): string|null {
  const publishers =
      graph.topics.find(topic => topic.name === graph.bridge.topic)?.publishers ?? [];
  const sessions = new Set(graph.nodes.filter(node => node.alive &&
                                              publishers.includes(node.name))
                               .map(node => node.session_id));
  return sessions.size === 1 ? [...sessions][0] : null;
}

// Caps chosen well above anything the registry can hold (32 nodes, 64 sources
// each) so a legitimate document never trips them, and far below anything that
// could stall the renderer.
export const MAX_NODES = 256;
export const MAX_SOURCES = 512;
export const MAX_TOPICS = 4096;
export const MAX_STRING = 512;

// A node holds one Target per subsystem it drives; the registry keeps four.
export const MAX_SELECTIONS = 64;

const MAX_U32_WIRE = 4294967296;

// Every check below raises the bare complaint. The entry points name the
// document it was about, so one set of helpers serves both the live graph and
// the declared one and neither error loses its subject -- including the
// SyntaxError from JSON.parse, which on its own does not say what failed to
// parse.
export const str = (source: Record<string, unknown>, key: string, cap = MAX_STRING) =>
    boundedString(source, key, cap);

// A uint64 as the wire carries it. Kept as a string rather than converted: the
// UI formats it, and BigInt() on demand costs less than converting every field
// of every node four times a second.
export function u64(source: Record<string, unknown>, key: string): string {
  const value = source[key];
  if (typeof value !== 'string' || !/^-?\d{1,20}$/.test(value))
    fail(`${key} must be a decimal integer string`);
  return value as string;
}

export function num(source: Record<string, unknown>, key: string): number {
  const value = source[key];
  if (typeof value !== 'number' || !Number.isInteger(value) || value < 0 ||
      value > MAX_U32_WIRE)
    fail(`${key} must be a non-negative integer`);
  return value as number;
}

export function names(source: Record<string, unknown>, key: string): string[] {
  return list(source, key, MAX_NODES).map((entry, i) => {
    if (typeof entry !== 'string' || entry.length > MAX_STRING)
      fail(`${key}[${i}] must be a string`);
    return entry as string;
  });
}
