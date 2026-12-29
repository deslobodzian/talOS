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
// Core data types live in `system_types.ts`, declared-graph parsing and
// declared-vs-live comparison live in `system_declared.ts`, and derived topic
// health / event-rate analytics live in `system_views.ts`. All public symbols
// are re-exported from here so callers import one module.

import {bool, fail, flag, list, parsing, record} from './data/validate';
import {
  DELIVERY_COUNTERS,
  type DeliveryLoss,
  GraphVersionMismatch,
  MAX_NODES,
  MAX_SELECTIONS,
  MAX_SOURCES,
  MAX_STRING,
  MAX_SYSTEM_BYTES,
  MAX_TOPICS,
  names,
  num,
  SOURCE_KINDS,
  type SourceKind,
  str,
  SYSTEM_GRAPH_VERSION,
  type SystemGraph,
  type SystemNode,
  type SystemSelection,
  type SystemSource,
  type SystemTopic,
  u64,
} from './system_types';

export {
  DELIVERY_COUNTERS,
  deliveryLoss,
  GraphVersionMismatch,
  graphVersionMismatch,
  isSubscriber,
  MAX_LATENCY_NOTE,
  MAX_SYSTEM_BYTES,
  SYSTEM_GRAPH_VERSION,
  telemetrySession,
  worstLatency,
} from './system_types';
export type {
  DeliveryCounter,
  DeliveryLoss,
  GraphVersions,
  SourceKind,
  SystemGraph,
  SystemNode,
  SystemSelection,
  SystemSource,
  SystemTopic,
} from './system_types';

export {
  DECLARED_VERSION,
  declaredStatus,
  declaredUrl,
  MAX_DECLARED_BYTES,
  parseDeclaredGraph,
} from './system_declared';
export type {
  DeclaredDiagnostic,
  DeclaredGraph,
  DeclaredNode,
  DeclaredSource,
  DeclaredStatus,
  DiagnosticSeverity,
} from './system_declared';

export {
  drivenBy,
  drivenByLine,
  eventRates,
  outputsHeld,
  rateKey,
  RateWindow,
  TOPIC_HEALTH,
  topicEnds,
  topicHealth,
  topicHealthOf,
} from './system_views';
export type {TopicEnds, TopicHealth} from './system_views';

// An endpoint attribute is read with flag(): a bridge built before endpoint
// attributes existed sends neither field, and rejecting its whole document over
// a flag whose default is the ordinary case would blank a working view to
// report that a topic is ordinary.
function parseSource(value: unknown, where: string): SystemSource {
  const source = record(value, where);
  const kind = str(source, 'kind');
  if (!SOURCE_KINDS.includes(kind as SourceKind))
    fail(`${where}.kind must be one of ${SOURCE_KINDS.join(', ')}`);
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
  // A whole graph too large for one message, as far as its parts have come.
  private joining: {structure: string; text: string; bytes: number}|null = null;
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
    if (root.kind === 'talos.system_graph.part') {
      const joined = parsing('system graph', () => this.join(root));
      this.arrival = now;
      return joined === null ? null : this.ingest(joined, now);
    }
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

  // Adds one part; the whole document once its last part is in. Parts come in
  // order on one socket, so one that does not follow the last is refused.
  private join(part: Record<string, unknown>): string|null {
    const structure = str(part, 'structure');
    const text = part.text;
    if (typeof text !== 'string') return fail('part without text');
    const held = part.offset === 0 ? {structure, text: '', bytes: 0} : this.joining;
    this.joining = null;
    if (!held || held.structure !== structure || held.bytes !== part.offset)
      return fail('part out of order');
    held.text += text;
    held.bytes += new TextEncoder().encode(text).byteLength;
    if (held.bytes > MAX_SYSTEM_BYTES) return fail('document too large');
    if (bool(part, 'last')) return held.text;
    this.joining = held;
    return null;
  }

  reset() {
    this.document = null;
    this.joining = null;
    this.mismatch = null;
    this.arrival = null;
  }
}
