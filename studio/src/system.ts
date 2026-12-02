// The system graph: every node, every topic, and who is on which end.
//
// The bridge sends this as JSON a few times a second, as WebSocket text frames
// beside the binary telemetry frames.
// It arrives from the same untrusted place as everything else, so nothing here
// trusts its shape: every field is checked and every collection is bounded.
// JSON.parse cannot be fooled by an offset the way the generated FlatBuffers
// accessors can, but it will happily hand back a string where a number was
// promised, and the UI must not have to guess.
//
// uint64 values stay decimal strings, the rule the telemetry timestamps
// already follow: a JSON number is a double, and a sequence counter or a
// nanosecond timestamp loses precision past 2^53.

import {bool, boundedString, fail, flag, list, parsing, record} from './data/validate';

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
const KINDS: SourceKind[] = ['TIMER', 'WATCHER', 'FETCHER', 'SENDER'];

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
const MAX_NODES = 256;
const MAX_SOURCES = 512;
const MAX_TOPICS = 4096;
const MAX_STRING = 512;

// A node holds one Target per subsystem it drives; the registry keeps four.
const MAX_SELECTIONS = 64;

// A lint finding is a sentence, not a name, so it gets its own bound.
const MAX_DIAGNOSTICS = 1024;
const MAX_MESSAGE = 2048;

// /hw/status carries at most hardware::kMaxCanBuses (4) CAN bus slots.
const MAX_CAN_BUSES = 4;

// Every check below raises the bare complaint. The entry points name the
// document it was about, so one set of helpers serves both the live graph and
// the declared one and neither error loses its subject -- including the
// SyntaxError from JSON.parse, which on its own does not say what failed to
// parse.
const str = (source: Record<string, unknown>, key: string, cap = MAX_STRING) =>
    boundedString(source, key, cap);

// A uint64 as the wire carries it. Kept as a string rather than converted: the
// UI formats it, and BigInt() on demand costs less than converting every field
// of every node four times a second.
function u64(source: Record<string, unknown>, key: string): string {
  const value = source[key];
  if (typeof value !== 'string' || !/^-?\d{1,20}$/.test(value))
    fail(`${key} must be a decimal integer string`);
  return value as string;
}

function num(source: Record<string, unknown>, key: string): number {
  const value = source[key];
  if (typeof value !== 'number' || !Number.isInteger(value) || value < 0 ||
      value > 4294967296)
    fail(`${key} must be a non-negative integer`);
  return value as number;
}

// An endpoint attribute is read with flag(): a bridge built before endpoint
// attributes existed sends neither field, and rejecting its whole document over
// a flag whose default is the ordinary case would blank a working view to
// report that a topic is ordinary.

function names(source: Record<string, unknown>, key: string): string[] {
  return list(source, key, MAX_NODES).map((entry, i) => {
    if (typeof entry !== 'string' || entry.length > MAX_STRING)
      fail(`${key}[${i}] must be a string`);
    return entry as string;
  });
}

function parseSource(value: unknown, where: string): SystemSource {
  const source = record(value, where);
  const kind = str(source, 'kind');
  if (!KINDS.includes(kind as SourceKind))
    fail(`${where}.kind must be one of ${KINDS.join(', ')}`);
  return {
    id: num(source, 'id'),
    kind: kind as SourceKind,
    name: str(source, 'name'),
    message_bytes: num(source, 'message_bytes'),
    alignment: num(source, 'alignment'),
    period_ns: u64(source, 'period_ns'),
    events: u64(source, 'events'),
    dropped: u64(source, 'dropped'),
    sequence: u64(source, 'sequence'),
    last_monotonic_ns: u64(source, 'last_monotonic_ns'),
    last_latency_ns: u64(source, 'last_latency_ns'),
    max_latency_ns: u64(source, 'max_latency_ns'),
    external: flag(source, 'external'),
    optional: flag(source, 'optional'),
    observer: flag(source, 'observer')
  };
}

function parseSelection(value: unknown, where: string): SystemSelection {
  const selection = record(value, where);
  const selected = selection.selected;
  if (selected !== null &&
      (typeof selected !== 'string' || selected.length > MAX_STRING))
    fail(`${where}.selected must be a string or null`);
  return {sources: names(selection, 'sources'), selected: selected as string|null};
}

// Absent is read as none rather than refused, the rule `flag` follows: a
// bridge built before Targets reported their selection sends no field, and
// its document is otherwise whole.
function selections(node: Record<string, unknown>,
                    where: string): SystemSelection[] {
  if (node.selections === undefined) return [];
  return list(node, 'selections', MAX_SELECTIONS)
      .map((entry, i) => parseSelection(entry, `${where}.selections[${i}]`));
}

// Absent is read as not reported rather than refused, the rule `flag`
// follows: a bridge built before the counters sends no `delivery`.
function delivery(node: Record<string, unknown>): DeliveryLoss|null {
  if (node.delivery === undefined) return null;
  const counters = record(node.delivery, 'delivery');
  return Object.fromEntries(
             DELIVERY_COUNTERS.map(key => [key, u64(counters, key)])) as
      DeliveryLoss;
}

function parseNode(value: unknown, where: string): SystemNode {
  const node = record(value, where);
  return {
    name: str(node, 'name'),
    target: str(node, 'target'),
    slot: num(node, 'slot'),
    pid: u64(node, 'pid'),
    session_id: u64(node, 'session_id'),
    generation: u64(node, 'generation'),
    start_wall_ns: u64(node, 'start_wall_ns'),
    heartbeat_wall_ns: u64(node, 'heartbeat_wall_ns'),
    dispatch_count: u64(node, 'dispatch_count'),
    declared_sources: num(node, 'declared_sources'),
    alive: bool(node, 'alive'),
    simulation: bool(node, 'simulation'),
    replay: bool(node, 'replay'),
    sources:
        list(node, 'sources', MAX_SOURCES)
            .map((entry, i) => parseSource(entry, `${where}.sources[${i}]`)),
    selections: selections(node, where),
    delivery: delivery(node),
    outputs_held: flag(node, 'outputs_held')
  };
}

function parseTopic(value: unknown, where: string): SystemTopic {
  const topic = record(value, where);
  return {
    name: str(topic, 'name'),
    message_bytes: num(topic, 'message_bytes'),
    publishers: names(topic, 'publishers'),
    subscribers: names(topic, 'subscribers'),
    observers: topic.observers === undefined ? [] : names(topic, 'observers'),
    published: u64(topic, 'published'),
    received: u64(topic, 'received'),
    dropped: u64(topic, 'dropped')
  };
}

export function parseSystemGraph(text: string): SystemGraph {
  return parsing('system graph', () => {
    if (text.length > MAX_SYSTEM_BYTES) fail('document too large');
    return graphOf(record(JSON.parse(text), 'document'));
  });
}

function graphOf(root: Record<string, unknown>): SystemGraph {
    if (root.kind !== 'talos.system_graph') fail('unexpected document kind');

    const registry = record(root.registry, 'registry');
    const bridge = record(root.bridge, 'bridge');

    return {
      version: num(root, 'version'),
      wall_ns: u64(root, 'wall_ns'),
      registry: {
        available: bool(registry, 'available'),
        node_capacity: num(registry, 'node_capacity'),
        source_capacity: num(registry, 'source_capacity'),
        liveness_timeout_ns: u64(registry, 'liveness_timeout_ns')
      },
      bridge: {
        topic: str(bridge, 'topic'),
        clients: num(bridge, 'clients'),
        frames_forwarded: u64(bridge, 'frames_forwarded'),
        invalid: u64(bridge, 'invalid'),
        ws_drops: u64(bridge, 'ws_drops')
      },
      nodes: list(root, 'nodes', MAX_NODES)
                 .map((entry, i) => parseNode(entry, `nodes[${i}]`)),
      topics: list(root, 'topics', MAX_TOPICS)
                  .map((entry, i) => parseTopic(entry, `topics[${i}]`))
    };
}

// --- the live graph stream ---------------------------------------------------
//
// The bridge sends a client the whole graph on connect and when its structure
// changes (a node starts, stops or restarts), and otherwise only its fast
// values -- wall time, counters, heartbeats, liveness, selected sources, held
// outputs, topic verdicts -- as `talos.system_graph.update`, at most twice a
// second, for the structure the client holds (studio/bridge/system.h,
// BuildSystemGraph). When the radio budget defers an update it sends
// `talos.system_graph.deferred` instead, so a graph that is late, not lost,
// is not marked stale.

// The fast fields, in the order the bridge appends their values (its
// BuildSystemGraph is the one source of that order). //studio:system_test
// holds this walk to the bridge's golden files (studio/bridge/testdata/golden).
function fastSlots(root: Record<string, unknown>): [Record<string, unknown>, string][] {
  const slots: [Record<string, unknown>, string][] = [[root, 'wall_ns']];
  const bridge = record(root.bridge, 'bridge');
  for (const key of ['clients', 'frames_forwarded', 'invalid', 'ws_drops',
                     'refused', 'egress_bytes'])
    slots.push([bridge, key]);
  list(root, 'nodes', MAX_NODES).forEach((entry, i) => {
    const node = record(entry, `nodes[${i}]`);
    for (const key of ['heartbeat_wall_ns', 'dispatch_count', 'alive'])
      slots.push([node, key]);
    if (node.delivery !== undefined) {
      const counters = record(node.delivery, `nodes[${i}].delivery`);
      for (const key of DELIVERY_COUNTERS) slots.push([counters, key]);
    }
    list(node, 'sources', MAX_SOURCES).forEach((source, j) => {
      const fields = record(source, `nodes[${i}].sources[${j}]`);
      for (const key of ['events', 'dropped', 'sequence', 'last_monotonic_ns',
                         'last_latency_ns', 'max_latency_ns'])
        slots.push([fields, key]);
    });
    list(node, 'selections', MAX_SOURCES).forEach((selection, j) =>
        slots.push([record(selection, `nodes[${i}].selections[${j}]`), 'selected']));
    if (node.outputs_held !== undefined) slots.push([node, 'outputs_held']);
  });
  list(root, 'topics', MAX_TOPICS).forEach((entry, i) => {
    const topic = record(entry, `topics[${i}]`);
    for (const key of ['published', 'received', 'dropped', 'health'])
      slots.push([topic, key]);
  });
  return slots;
}

const jsonType = (value: unknown) =>
    value === null ? 'null' : Array.isArray(value) ? 'array' : typeof value;

export class SystemGraphStream {
  // The document as last applied, so the next update can be written over it.
  private document: Record<string, unknown>|null = null;
  // The last whole graph was of another version: what its updates and
  // notices are refused as, until a graph of this page's version arrives.
  private mismatch: GraphVersionMismatch|null = null;
  // performance.now() when the bridge last spoke about the graph: a graph,
  // an update or a deferral notice. Null while it speaks another version.
  arrival: number|null = null;

  // The graph a message makes current, or null for a deferral notice (the
  // graph held is still the latest the budget let through). Throws, changing
  // nothing, on a malformed message or one for a structure not held. Throws
  // GraphVersionMismatch, dropping the graph held, on a graph of another
  // version, and on every update or notice after it until a readable graph.
  ingest(text: string, now: number): SystemGraph|null {
    const root = parsing('system graph', () => {
      if (text.length > MAX_SYSTEM_BYTES) fail('document too large');
      return record(JSON.parse(text), 'document');
    });
    if (root.kind === 'talos.system_graph') {
      const version = parsing('system graph', () => num(root, 'version'));
      if (version !== SYSTEM_GRAPH_VERSION) {
        this.reset();
        this.mismatch = new GraphVersionMismatch(version);
        throw this.mismatch;
      }
    } else if (this.mismatch) {
      throw this.mismatch;
    }
    const result = parsing('system graph', () => {
      if (root.kind === 'talos.system_graph') {
        return {document: root, graph: graphOf(root)};
      }
      const held = this.document;
      if (!held || typeof held.structure !== 'string' ||
          root.structure !== held.structure)
        fail('update for a graph structure not held');
      if (root.kind === 'talos.system_graph.deferred') return null;
      if (root.kind !== 'talos.system_graph.update')
        fail('unexpected document kind');
      const values = root.values;
      if (!Array.isArray(values)) fail('update without values');
      const document = structuredClone(held!);
      const slots = fastSlots(document);
      if (slots.length !== (values as unknown[]).length)
        fail('update values do not match the graph');
      slots.forEach(([owner, key], i) => {
        const value = (values as unknown[])[i];
        // A selected source may come or go (null); nothing else changes type.
        if (jsonType(value) !== jsonType(owner[key]) &&
            !(key === 'selected' &&
              ['null', 'string'].includes(jsonType(value))))
          fail(`update value ${i} has the wrong type`);
        owner[key] = value;
      });
      return {document, graph: graphOf(document)};
    });
    this.arrival = now;
    if (!result) return null;
    this.document = result.document;
    this.mismatch = null;
    return result.graph;
  }

  reset() {
    this.document = null;
    this.mismatch = null;
    this.arrival = null;
  }
}

// --- the declared graph ----------------------------------------------------
//
// What the launcher probed before it spawned anything. It runs every binary in
// the config with `--describe` -- which builds the node on a simulated loop,
// prints the ends its constructor registered, and exits -- assembles those into
// one graph, lints it, and writes it out. The bridge serves that file verbatim
// at `GET /declared.json`.
//
// The value is the comparison. The live registry only ever holds what did
// start, so a name's absence from it says nothing on its own: a node that
// crashed before it claimed a slot and a node that is not part of this session
// look identical from there. This is the other half of that question.
//
// Checked as strictly as the live graph, by the same helpers. It carries no
// counters -- it is a shape, not a measurement -- so nothing in it is a uint64;
// if a session id or a timestamp is ever added here it stays a decimal string,
// the rule every other number on this wire follows.

export const MAX_DECLARED_BYTES = 1 << 20;

const DECLARED_KIND = 'talos.declared_graph';

// introspect::kDescribeVersion, which is what the launcher assembles this from.
export const DECLARED_VERSION = 1;

// `schema` and `schema_hash` name the topic's type (talOS/schema/identity.h):
// "control.VelocityTarget", "talos.Bytes", "talos.TargetEnvelope<...>", and
// its 64-bit hash as describe writes it, "0x" and 16 hex digits. A timer is
// not a topic and has neither.
export type DeclaredSource = {
  kind: SourceKind; name: string; message_bytes: number; external: boolean;
  optional: boolean; observer: boolean; schema: string | null; schema_hash: string | null;
};

export type DeclaredNode = {
  name: string; target: string; sources: DeclaredSource[];
};

export type DiagnosticSeverity = 'error'|'warning';

// One of the launcher's lint findings, in the launcher's own words. Kept
// verbatim rather than re-derived: the launcher is what refuses to start a
// robot whose topics do not meet, and its sentence explains a broken graph
// better than a viewer's second guess at the same conclusion.
export type DeclaredDiagnostic = {
  severity: DiagnosticSeverity; subject: string; message: string;
};

export type DeclaredGraph = {
  version: number; nodes: DeclaredNode[]; diagnostics: DeclaredDiagnostic[];
  // The robot configuration's CAN bus names in `/hw/status` `can_buses` slot
  // order (`hardware::CanBuses`: slot 0 "rio", then extra buses in byte order).
  // Absent or empty in declared graphs written before this field was added.
  can_buses?: string[];
};

function parseDeclaredSource(value: unknown, where: string): DeclaredSource {
  const source = record(value, where);
  const kind = str(source, 'kind');
  if (!KINDS.includes(kind as SourceKind))
    fail(`${where}.kind must be one of ${KINDS.join(', ')}`);
  const timer = kind === 'TIMER';
  const hash = timer ? null : str(source, 'schema_hash');
  if (hash !== null && !/^0x[0-9a-f]{16}$/.test(hash))
    fail(`${where}.schema_hash must be 0x and 16 lowercase hex digits`);
  return {
    kind: kind as SourceKind,
    name: str(source, 'name'),
    message_bytes: num(source, 'message_bytes'),
    external: flag(source, 'external'),
    optional: flag(source, 'optional'),
    observer: flag(source, 'observer'),
    schema: timer ? null : str(source, 'schema'),
    schema_hash: hash
  };
}

function parseDeclaredNode(value: unknown, where: string): DeclaredNode {
  const node = record(value, where);
  return {
    name: str(node, 'name'),
    target: str(node, 'target'),
    sources: list(node, 'sources', MAX_SOURCES)
                 .map((entry, i) =>
                          parseDeclaredSource(entry, `${where}.sources[${i}]`))
  };
}

const SEVERITIES: DiagnosticSeverity[] = ['error', 'warning'];

function parseDiagnostic(value: unknown, where: string): DeclaredDiagnostic {
  const diagnostic = record(value, where);
  // naming::Diagnostic prints its severity in lower case and names the
  // enumerator in upper. Either spelling is accepted rather than making a
  // viewer depend on which one the writer reached for.
  const severity = str(diagnostic, 'severity').toLowerCase();
  if (!SEVERITIES.includes(severity as DiagnosticSeverity))
    fail(`${where}.severity must be error or warning`);
  return {
    severity: severity as DiagnosticSeverity,
    subject: str(diagnostic, 'subject'),
    message: str(diagnostic, 'message', MAX_MESSAGE)
  };
}

// Where to ask for the declared graph, given the telemetry socket's URL.
//
// The bridge serves both from one origin, so anything that was told how to
// reach the stream has already been told how to reach this. Null when the URL
// is not a WebSocket URL, which is not an error but an absence of anywhere to
// ask.
export function declaredUrl(socketUrl: string): string|null {
  try {
    const target = new URL(socketUrl);
    if (target.protocol !== 'ws:' && target.protocol !== 'wss:') return null;
    // ws and http are both special schemes, so the URL parser allows this
    // swap; it keeps the host and port, which is the whole point.
    target.protocol = target.protocol === 'wss:' ? 'https:' : 'http:';
    target.pathname = '/declared.json';
    target.search = '';
    target.hash = '';
    return target.toString();
  } catch {
    return null;
  }
}

function parseCanBuses(root: Record<string, unknown>): string[] {
  if (root.can_buses === undefined) return [];
  return list(root, 'can_buses', MAX_CAN_BUSES).map((entry, i) => {
    if (typeof entry !== 'string' || entry.length > MAX_STRING)
      fail(`can_buses[${i}] must be a string`);
    return entry as string;
  });
}

export function parseDeclaredGraph(text: string): DeclaredGraph {
  return parsing('declared graph', () => {
    if (text.length > MAX_DECLARED_BYTES) fail('document too large');
    const root = record(JSON.parse(text), 'document');
    // A document that announces itself as something else is refused, so a live
    // system graph handed to this reader cannot be shown as a declared one. A
    // document that announces nothing is judged on its contents: the launcher
    // writes this file for `jq` and for people as much as for Studio, and
    // Studio should not be the reason it has to carry a kind field.
    if (root.kind !== undefined && root.kind !== DECLARED_KIND)
      fail('unexpected document kind');

    // The launcher writes introspect::kDescribeVersion as `describe_version`.
    // A graph of another version is refused rather than read as this one; a
    // graph without the key is judged on its contents, as one without a kind.
    const version = root.describe_version === undefined ?
        DECLARED_VERSION :
        num(root, 'describe_version');
    if (version !== DECLARED_VERSION)
      fail(`describe_version ${version} is not the describe_version ` +
           `${DECLARED_VERSION} this Studio reads: open it with a Studio ` +
           `built from the launcher's revision`);

    return {
      version,
      nodes: list(root, 'nodes', MAX_NODES)
                 .map((entry, i) => parseDeclaredNode(entry, `nodes[${i}]`)),
      // A launcher with nothing to report may leave the list out; absent and
      // empty are the same statement here, and neither is a reason to refuse
      // the graph that came with it.
      diagnostics: root.diagnostics === undefined ?
          [] :
          list(root, 'diagnostics', MAX_DIAGNOSTICS)
              .map((entry, i) => parseDiagnostic(entry, `diagnostics[${i}]`)),
      can_buses: parseCanBuses(root)
    };
  });
}

// --- derived views ---------------------------------------------------------

export type TopicHealth =
    'ok'|'orphaned'|'unread'|'lossy'|'idle'|'bridged'|'unconnected';

// Every state, in the order the chips and the summaries list them: the two
// faults first, then loss, then the states that are not faults at all.
export const TOPIC_HEALTH: TopicHealth[] =
    ['ok', 'orphaned', 'unread', 'lossy', 'idle', 'bridged', 'unconnected'];

// What both ends of a topic said about their far end, gathered across the nodes
// that hold them. `requiredReader` is true when any non-observer subscriber
// declared neither `optional` nor `external`, matching naming::LintGraph.
export type TopicEnds = {
  external: boolean;
  optional: boolean;
  requiredReader: boolean;
};

const PLAIN_ENDS: TopicEnds = {
  external: false,
  optional: false,
  requiredReader: false
};

// Anything that holds ends: a live node, or a declared one. Both answer the
// same question about a topic, so both feed the same aggregation.
type EndHolder = {
  sources: readonly {
    kind: SourceKind;
    name: string;
    external: boolean;
    optional: boolean;
    observer: boolean;
  }[];
};

// The endpoint attributes of every topic, by name.
//
// Derived from the ends rather than read off a topic row. The bridge
// aggregates the `external` and `optional` booleans onto each topic and sends
// those as well, and this deliberately ignores them: the ends are the only
// place the per-reader attributes exist, and the only place they exist at all
// for a declared graph, which has no topic rows. Like the bridge's HealthOf
// and the launcher's lint (naming::LintGraph), `external` applies to the whole
// topic while `optional` exempts only the reader that declared it (and
// observers beside an optional end), so a required reader beside an optional
// one keeps `requiredReader: true`.
export function topicEnds(nodes: readonly EndHolder[]): Map<string, TopicEnds> {
  const ends = new Map<string, TopicEnds>();
  for (const node of nodes) {
    for (const source of node.sources) {
      // A timer has a name but nothing on the other end, so it is not a topic.
      if (source.kind === 'TIMER') continue;
      const current = ends.get(source.name) ??
          {external: false, optional: false, requiredReader: false};
      current.external = current.external || source.external;
      current.optional = current.optional || source.optional;
      if (isSubscriber(source.kind) && !source.observer && !source.optional &&
          !source.external) {
        current.requiredReader = true;
      }
      ends.set(source.name, current);
    }
  }
  return ends;
}

// Whether an observer alone reads `topic` by design: its role (the second
// segment) is one its owner publishes. Mirrors naming::ObserverReads
// (talOS/introspection/names.h), the one test the launcher's lint and the
// Studio bridge both call; keep the set equal to naming::kOwnerPublishedRoles.
const OWNER_PUBLISHED_ROLES = new Set(['state', 'status', 'event', 'telemetry']);
const observerReads = (topic: string): boolean =>
  OWNER_PUBLISHED_ROLES.has(topic.split('/')[2] ?? '');

// What is worth flagging about a topic, in the order a person cares about it.
//
// A subscriber waiting on a topic nothing publishes cannot tell from the
// inside: it just never receives a message. That is the most useful thing this
// view can surface, so a missing end comes first -- but only when a missing end
// is news. An end declared `external` has its peer outside talOS and no
// shared-memory counterpart will ever appear; an end declared `optional` is
// allowed to be waiting for one, exempting only the reader that declared it
// (and observers when another end is optional), matching naming::LintGraph and
// the bridge's HealthOf. Calling designed absence a fault is how an attention
// list earns the habit of being ignored, which costs more than the two states
// it would have reported.
//
// An observer (a source with `observer` set, naming::kSourceFlagObserver in
// talOS/introspection/names.h: telemetry) counts as a reader here and nowhere
// else, and only of a role its owner publishes, as the launcher's lint counts
// it, so this badge and that lint agree.
export function topicHealth(topic: SystemTopic,
                            ends: TopicEnds = PLAIN_ENDS): TopicHealth {
  const read = topic.subscribers.length > 0 ||
      (topic.observers.length > 0 && observerReads(topic.name));
  const halfWired = !topic.publishers.length || !read;
  if (halfWired && ends.external) return 'bridged';
  if (!topic.publishers.length) {
    return ends.optional && !ends.requiredReader ? 'unconnected' : 'orphaned';
  }
  if (!read) return ends.optional ? 'unconnected' : 'unread';
  if (topic.dropped !== '0') return 'lossy';
  if (topic.published === '0') return 'idle';
  return 'ok';
}

// Health for any topic in a graph, with the attributes of its ends applied.
//
// Gathers the ends once and hands back the classifier, rather than a map: a
// caller holding a topic row asks about that row and cannot be handed undefined
// for a topic that is right there in the graph. The one-topic form above takes
// the attributes separately so a caller with a single row does not have to walk
// every node to classify it.
export function topicHealthOf(graph: SystemGraph): (topic: SystemTopic) =>
    TopicHealth {
  const ends = topicEnds(graph.nodes);
  return topic => topicHealth(topic, ends.get(topic.name));
}

// Declared against actual, per node.
//
// "Declared and never registered" is the answer the live registry cannot give
// on its own: a node that crashed before it claimed a slot, or whose binary was
// missing, is simply absent from it -- and so is a node that was never part of
// this session. A node that started and then stopped is neither of those; it
// keeps its slot with its counters frozen, which is what `alive` reports.
//
// Null when no live graph has arrived: with no registry to compare against,
// "never registered" is not a claim that can be made, and answering zero would
// be inventing one.
export type DeclaredStatus = {
  declared: number;
  registered: number;
  missing: DeclaredNode[];
  undeclared: SystemNode[];
  errors: number;
  warnings: number;
};

export function declaredStatus(declared: DeclaredGraph,
                               graph: SystemGraph|null): DeclaredStatus|null {
  if (!graph) return null;
  const live = new Set(graph.nodes.map(node => node.name));
  const named = new Set(declared.nodes.map(node => node.name));
  return {
    declared: declared.nodes.length,
    registered: declared.nodes.filter(node => live.has(node.name)).length,
    missing: declared.nodes.filter(node => !live.has(node.name)),
    undeclared: graph.nodes.filter(node => !named.has(node.name)),
    errors: declared.diagnostics.filter(d => d.severity === 'error').length,
    warnings: declared.diagnostics.filter(d => d.severity === 'warning').length
  };
}

export const isSubscriber = (kind: SourceKind) =>
    kind === 'WATCHER' || kind === 'FETCHER';

// Who drives a node's subsystem, as one line: each Target's selected source,
// 'none' for one that nobody drives. Null for a node without Targets, which
// drives nothing and has nothing to say here.
export function drivenBy(node: SystemNode): string|null {
  if (!node.selections.length) return null;
  return node.selections.map(s => s.selected ?? 'none').join(' · ');
}

// Whether to say the flush is holding back the node's outputs: only while
// the node is live, since a stopped or unknown row's last answer is not
// something happening now.
export const outputsHeld = (node: SystemNode, live: boolean): boolean =>
    live && node.outputs_held === true;

// The "driven by" line of a node: drivenBy, and while the flush holds back
// outputs the node set, 'none' (for a node without Targets too) and why its
// outputs go out neutral, so "nobody drives, node idle" and "nobody drives,
// node is trying" read differently. Null when there is nothing to say.
export function drivenByLine(node: SystemNode, live: boolean): string|null {
  const driver = drivenBy(node);
  if (!outputsHeld(node, live)) return driver;
  return `${driver ?? 'none'} · outputs held: no live target`;
}

export const rateKey = (node: string, sourceId: number) => `${node} ${sourceId}`;

// Events per second per source, from two graphs. Counters are cumulative, so a
// rate needs a previous sample; without one this reports nothing rather than
// zero, because "not measured yet" and "not moving" are different answers.
//
// Divided by the delta of the node's own `heartbeat_wall_ns`, not of the
// graph's `wall_ns`. Those are two different clocks readings and using the
// wrong one was the whole artifact: a node refreshes its registry slot on its
// own timer (Reporter::Options::period, 250 ms) and the bridge rebuilds the
// graph on another (kSystemRefreshNs, also 250 ms), free-running with no
// phase relationship between them. So the counter the bridge reads was written
// at some point up to a full reporter period before the graph was stamped, and
// by a varying amount each time -- which showed up as a 200 Hz loop reported
// anywhere from 0 to double, depending only on where the two grids happened to
// be relative to each other.
//
// `heartbeat()` stamps that field immediately before the same `sample()` call
// writes the counters, so dividing by it pairs each count with the moment it
// was actually taken and the phase cancels out. What remains is the microsecond
// window between those two writes, which the reader does not lock against.
//
// It also separates two answers that both used to read as zero: a source whose
// counter is flat while its node keeps checking in really is idle and is
// reported as 0, while a node that has not re-sampled at all has no measurable
// interval and is omitted.
export function eventRates(current: SystemGraph,
                           previous: SystemGraph|null): Map<string, number> {
  const rates = new Map<string, number>();
  if (!previous) return rates;

  const before = new Map<string, {events: bigint; sampled: bigint}>();
  for (const node of previous.nodes) {
    const sampled = BigInt(node.heartbeat_wall_ns);
    for (const source of node.sources) {
      before.set(rateKey(node.name, source.id),
                 {events: BigInt(source.events), sampled});
    }
  }

  for (const node of current.nodes) {
    const sampled = BigInt(node.heartbeat_wall_ns);
    for (const source of node.sources) {
      const key = rateKey(node.name, source.id);
      const start = before.get(key);
      if (start === undefined) continue;
      const seconds = Number(sampled - start.sampled) / 1e9;
      if (!(seconds > 0)) continue;
      const delta = BigInt(source.events) - start.events;
      // A restarted node resets its counters. A negative delta is that, not a
      // rate, so it is dropped rather than reported as a large negative number.
      if (delta >= 0n) rates.set(key, Number(delta) / seconds);
    }
  }
  return rates;
}

// How far apart the two counter samples are decides the answer's resolution,
// and one bridge refresh apart is not far enough. `events` is an integer and
// the bridge refreshes four times a second, so a baseline one graph back can
// only ever yield a multiple of ~4 Hz: a 200 Hz source reads 200 or 204
// depending on which side of the refresh its 50th event happened to land, and
// a source whose reporter did not update between two refreshes reads 0. Both
// are artifacts of the measurement, not facts about the robot, and the 0 is
// the worse of the two because "not moving" is a fault and this invents one.
//
// So measure against the oldest sample still inside a window instead. The
// window sets the resolution -- 1/window Hz, so the default 2 s resolves
// 0.5 Hz where a single refresh resolved 4 -- while graphs keep arriving at
// the bridge's rate, so a rate still updates as often as it ever did and is
// simply averaged over more of them.
//
// This bounds the error of a stalled reporter rather than removing it. A
// baseline that lands on a sample whose counter had not moved still counts the
// following catch-up without the time it belonged to, but that is worth one
// refresh of events spread across the window -- 25 Hz on a 200 Hz source at
// the default -- where against a single refresh the same stall was worth the
// entire rate, reading 0 on one side and double on the other.
export class RateWindow {
  private samples: SystemGraph[] = [];

  constructor(readonly seconds = 2, readonly capacity = 32) {
    if (!Number.isFinite(seconds) || seconds <= 0) throw Error('Invalid rate window');
    if (!Number.isInteger(capacity) || capacity < 2)
      throw Error('Invalid rate window capacity');
  }

  push(graph: SystemGraph) {
    this.samples.push(graph);
    const newest = BigInt(graph.wall_ns);
    const span = BigInt(Math.round(this.seconds * 1e9));
    // Drop a sample only when the one behind it is still old enough to be a
    // baseline, so `samples[0]` ends up the newest sample that is at least a
    // full window old -- or the oldest one there is, before the window fills.
    while (this.samples.length > 2 &&
           newest - BigInt(this.samples[1].wall_ns) >= span) {
      this.samples.shift();
    }
    if (this.samples.length > this.capacity)
      this.samples.splice(0, this.samples.length - this.capacity);
  }

  // Whatever is being connected to next is a different system, and its
  // counters start over; a baseline from the old one would read as a huge
  // negative delta and be dropped, which is a silence rather than an answer.
  reset() {
    this.samples = [];
  }

  get size() {
    return this.samples.length;
  }

  rates(): Map<string, number> {
    if (this.samples.length < 2) return new Map();
    return eventRates(this.samples[this.samples.length - 1], this.samples[0]);
  }
}
