// The declared graph: what the launcher probed before it spawned anything.
//
// The launcher runs every binary in the config with `--describe` -- which
// builds the node on a simulated loop, prints the ends its constructor
// registered, and exits -- assembles those into one graph, lints it, and
// writes it out. The bridge serves that file verbatim at `GET /declared.json`.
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

import {bridgeHttpUrl} from './data/http';
import {fail, flag, list, parsing, record} from './data/validate';
import {
  MAX_NODES,
  MAX_SOURCES,
  MAX_STRING,
  num,
  SOURCE_KINDS,
  type SourceKind,
  str,
  type SystemGraph,
  type SystemNode,
} from './system_types';

export const MAX_DECLARED_BYTES = 1 << 20;

const DECLARED_KIND = 'talos.declared_graph';

// introspect::kDescribeVersion, which is what the launcher assembles this from.
export const DECLARED_VERSION = 1;

// A lint finding is a sentence, not a name, so it gets its own bound.
const MAX_DIAGNOSTICS = 1024;
const MAX_MESSAGE = 2048;

// /hw/status carries at most hardware::kMaxCanBuses (4) CAN bus slots.
const MAX_CAN_BUSES = 4;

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
  // order (`hardware::CanBuses`: slot 0 "can_s2", then extra buses in byte order).
  // Absent or empty in declared graphs written before this field was added.
  can_buses?: string[];
};

function parseDeclaredSource(value: unknown, where: string): DeclaredSource {
  const source = record(value, where);
  const kind = str(source, 'kind');
  if (!SOURCE_KINDS.includes(kind as SourceKind))
    fail(`${where}.kind must be one of ${SOURCE_KINDS.join(', ')}`);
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
  return bridgeHttpUrl(socketUrl, '/declared.json');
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
