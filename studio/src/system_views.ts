// Derived views over live and declared system graphs: topic health
// classification, target ownership summaries, and windowed event-rate
// computation.

import {
  isSubscriber,
  type SourceKind,
  type SystemGraph,
  type SystemNode,
  type SystemTopic,
} from './system_types';

const NS_PER_S = 1e9;
const DEFAULT_RATE_WINDOW_S = 2;
const DEFAULT_RATE_WINDOW_CAPACITY = 32;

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
      const seconds = Number(sampled - start.sampled) / NS_PER_S;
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

  constructor(readonly seconds = DEFAULT_RATE_WINDOW_S,
              readonly capacity = DEFAULT_RATE_WINDOW_CAPACITY) {
    if (!Number.isFinite(seconds) || seconds <= 0) throw Error('Invalid rate window');
    if (!Number.isInteger(capacity) || capacity < 2)
      throw Error('Invalid rate window capacity');
  }

  push(graph: SystemGraph) {
    this.samples.push(graph);
    const newest = BigInt(graph.wall_ns);
    const span = BigInt(Math.round(this.seconds * NS_PER_S));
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
