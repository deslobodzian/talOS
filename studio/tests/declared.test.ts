// The seam between the launcher and Studio, tested against real documents.
//
// `talOS/launcher` writes the declared graph in C++ and `studio/src/system.ts`
// parses it in TypeScript; neither language can check the other, so documents
// both sides are held to do.
// The parser here was in fact written before the writer existed, so its
// envelope was a guess -- an optional `kind`, an optional `version`, severities
// in either case -- and a guess about a format nobody has produced yet is the
// same shape of problem as two spellings of one topic name.
//
// `launcher_graph.json` and `launcher_graph_faults.json` are therefore not
// hand-written. They are the launcher's `--describe-only` output for the bench
// robot (bench/main_processor/configuration/robot.toml) and for
// tests/faults/robot.toml (the bench robot with two nodes that do not answer
// --describe), and //studio:launcher_graph_test fails when either differs from
// what the launcher writes today. Regenerate both with
//
//   TALOS_UPDATE_GOLDEN=1 bazel run //studio:launcher_graph_test
//
// and fix the parser and this test in the same commit.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import {DECLARED_VERSION, declaredStatus, parseDeclaredGraph, parseSystemGraph} from '../src/system';
import {demoSystemGraph} from '../src/demo';

const fixture = readFileSync(new URL('./launcher_graph.json', import.meta.url), 'utf8');

// The bench robot plus "probe" (critical) and "spare" (not critical), both
// naming a binary that refuses --describe, so the diagnostic path and a node's
// describe_error are pinned against real launcher output too. A parser that
// only ever sees clean documents is untested on the one case that matters.
const faults =
    readFileSync(new URL('./launcher_graph_faults.json', import.meta.url), 'utf8');

const BENCH_NODES = [
  'gyro', 'hardware_node', 'motor', 'swerve_module', 'telemetry', 'teleop'
];

// REQ-CONTRACT-29
test('the parser accepts what the launcher actually writes', () => {
  const graph = parseDeclaredGraph(fixture);

  // The roster, as `--describe` found it.
  assert.deepEqual(graph.nodes.map(n => n.name).sort(), BENCH_NODES);
  for (const node of graph.nodes) {
    assert.match(node.target, /^(@@?[\w.+~-]*)?\/\/[^:]*:\w+$/,
                 `${node.name} has no build target`);
    assert.ok(node.sources.length > 0, `${node.name} declared no sources`);
  }

  // A launchable graph carries no findings; the faults graph below is what
  // tells "no findings" from findings the parser could not see.
  assert.deepEqual(graph.diagnostics, []);

  // The config's CAN buses in /hw/status slot order: "can_s2", then the motor's.
  assert.deepEqual(graph.can_buses, ['can_s2', 'Shooter']);
});

// The launcher's golden graph.json (talOS/launcher/testdata), which
// //talOS/launcher:graph_json_golden_test requires GraphToJson to reproduce
// byte for byte for a fixed graph. Every field the parser reads holds a value
// its default would not give (an absent `optional` parses as false, absent
// `diagnostics` or `can_buses` as empty), so a key renamed on either side
// fails here.
const golden = readFileSync(
    new URL('../../talOS/launcher/testdata/graph_golden.json', import.meta.url),
    'utf8');

// REQ-CONTRACT-29
test('the parser reads every field of the launcher\'s golden graph.json', () => {
  const end = (kind: string, name: string, message_bytes: number,
               schema: string|null, schema_hash: string|null,
               flags: {external?: boolean; optional?: boolean; observer?: boolean} = {}) => ({
    kind, name, message_bytes, external: flags.external ?? false,
    optional: flags.optional ?? false, observer: flags.observer ?? false,
    schema, schema_hash
  });
  const packet = ['talos.hardware.Packet', '0x0123456789abcdef'] as const;
  const state = ['shooter.ShooterState', '0xfedcba9876543210'] as const;
  assert.deepEqual(parseDeclaredGraph(golden), {
    version: 1,
    nodes: [
      {name: 'hardware_node', target: '//talOS/bridge:hardware_node', sources: [
        end('SENDER', '/hw/state', 1436, ...packet),
        end('SENDER', '/hw/command', 1436, ...packet, {external: true}),
        end('WATCHER', '/hw/request/shooter', 1436, ...packet)
      ]},
      {name: 'shooter', target: '//bench/main_processor/shooter:node', sources: [
        end('TIMER', 'update', 0, null, null),
        end('WATCHER', '/shooter/target/teleop', 24, 'shooter.ShooterTarget',
            '0x1111222233334444', {optional: true}),
        end('SENDER', '/shooter/state', 16, ...state),
        end('SENDER', '/hw/request/shooter', 1436, ...packet)
      ]},
      {name: 'telemetry', target: '//talOS/telemetry:node', sources: [
        end('FETCHER', '/shooter/state', 16, ...state, {observer: true})
      ]},
      // A node that did not answer --describe: named, with no ends.
      {name: 'front_camera', target: '//bench/main_processor/camera:node',
       sources: []}
    ],
    diagnostics: [
      {severity: 'error', subject: 'front_camera',
       message: 'did not answer --describe: no answer to --describe within 5 s'},
      {severity: 'warning', subject: '/shooter/target/teleop',
       message: 'no node writes this target lane yet'}
    ],
    can_buses: ['can_s2', 'canivore']
  });
});

test('every topic end names its schema, and the ends of a topic agree', () => {
  const graph = parseDeclaredGraph(fixture);
  const schemas = new Map<string, string>();
  for (const node of graph.nodes) {
    for (const source of node.sources) {
      if (source.kind === 'TIMER') {
        assert.equal(source.schema, null);
        continue;
      }
      assert.ok(source.schema, `${node.name} ${source.name} has no schema`);
      const identity = `${source.schema} ${source.schema_hash}`;
      assert.equal(schemas.get(source.name) ?? identity, identity, source.name);
      schemas.set(source.name, identity);
    }
  }
  assert.equal(schemas.get('/hw/state'),
               'talos.hardware.Packet 0x33d751e0cdc32d34');
});

test('endpoint attributes survive the crossing', () => {
  const graph = parseDeclaredGraph(fixture);
  const ends = graph.nodes.flatMap(
      node => node.sources.map(source => ({node: node.name, ...source})));

  // The ends that used to read as faults. Named individually rather than
  // counted, because the point of the flags is which ones carry them.
  const external = ends.filter(e => e.external).map(e => e.name).sort();
  assert.deepEqual(external, ['/hw/command', '/talos/telemetry']);

  // Every target lane a consumer reads is optional, written or not.
  const optional = ends.filter(e => e.optional).map(e => e.name).sort();
  assert.deepEqual(optional,
                   ['/motor/target/teleop', '/swerve_module/target/teleop']);

  // Telemetry records what it reads as an observer, and only telemetry does.
  assert.deepEqual([...new Set(ends.filter(e => e.observer).map(e => e.node))],
                   ['telemetry']);

  // A lane is an envelope: the 16-byte header (mode generation, active), then
  // the target it carries.
  const bytes = (name: string) =>
      new Set(ends.filter(e => e.name.startsWith(name)).map(e => e.message_bytes));
  assert.deepEqual(bytes('/motor/target/'), new Set([56]));
  assert.deepEqual(bytes('/swerve_module/target/'), new Set([40]));

  // Everything else is an ordinary end, not an unset field read as false.
  assert.equal(ends.filter(e => !e.external && !e.optional).length,
               ends.length - 4);
});


test('a node that never registered is named, with its cause', () => {
  const declared = parseDeclaredGraph(fixture);
  // The live graph the demo builds omits some declared nodes, which is the one
  // question the registry cannot answer alone: "was this supposed to be here?"
  const live = parseSystemGraph(demoSystemGraph(1500n));
  const status = declaredStatus(declared, live);
  assert.equal(status!.declared, BENCH_NODES.length);
  assert.ok(status!.missing.length > 0,
            'the demo live graph declares every fixture node, so this proves nothing');
  for (const node of status!.missing)
    assert.ok(declared.nodes.some(n => n.name === node.name));
});

test('the launcher\'s findings cross the language boundary intact', () => {
  const graph = parseDeclaredGraph(faults);

  // Severity survives the C++ enumerator being spelled ERROR or WARNING and
  // printed lowercase, which was a real guess in this parser: the critical
  // node that did not answer is an error, the other one a warning.
  assert.deepEqual(graph.diagnostics.map(d => `${d.severity} ${d.subject}`),
                   ['error probe', 'warning spare']);

  // A node that did not answer stays in the roster, with no ends.
  for (const name of ['probe', 'spare']) {
    const node = graph.nodes.find(n => n.name === name);
    assert.ok(node, `${name} is missing from the declared roster`);
    assert.deepEqual(node.sources, [], name);
  }
});

// The keys of a graph.json, and those the parser looks up, by where they
// appear: the document, a node, a node's source, a diagnostic. JSON.parse is
// wrapped while parseDeclaredGraph runs, so each object it hands the parser
// records the keys read from it.
type Level = 'document'|'node'|'source'|'diagnostic';
const LEVELS: Level[] = ['document', 'node', 'source', 'diagnostic'];
const CHILD_LEVEL: Record<string, Level> = {
  'document.nodes': 'node',
  'document.diagnostics': 'diagnostic',
  'node.sources': 'source'
};

function keysWrittenAndRead(text: string) {
  const written = new Map(LEVELS.map(l => [l, new Set<string>()]));
  const read = new Map(LEVELS.map(l => [l, new Set<string>()]));
  const wrap = (value: Record<string, unknown>, level: Level): object => {
    const copy: Record<string, unknown> = {};
    for (const [key, child] of Object.entries(value)) {
      written.get(level)!.add(key);
      const childLevel = CHILD_LEVEL[`${level}.${key}`];
      copy[key] = childLevel && Array.isArray(child) ?
          child.map(entry => wrap(entry as Record<string, unknown>, childLevel)) :
          child;
    }
    const note = (key: string|symbol) => {
      if (typeof key === 'string') read.get(level)!.add(key);
    };
    return new Proxy(copy, {
      get(target, key, receiver) {
        note(key);
        return Reflect.get(target, key, receiver);
      },
      has(target, key) {
        note(key);
        return Reflect.has(target, key);
      },
      getOwnPropertyDescriptor(target, key) {
        note(key);
        return Reflect.getOwnPropertyDescriptor(target, key);
      }
    });
  };
  const parse = JSON.parse;
  JSON.parse = (body: string) => wrap(parse(body), 'document');
  try {
    parseDeclaredGraph(text);
  } finally {
    JSON.parse = parse;
  }
  return {written, read};
}

// What the launcher writes and the parser leaves alone on purpose, by name.
const IGNORED: Record<Level, string[]> = {
  // The session and config a graph came from: Studio shows the graph, and the
  // session's manifest names both.
  document: ['session_id', 'config_path', 'config_sha256'],
  // A node that did not answer shows with no ends; the launcher's diagnostic
  // for it carries the same error.
  node: ['described', 'describe_error'],
  // The ring's layout and launcher-enforced safety/delivery flags, which only
  // the launcher's lint compares.
  source: [
    'alignment', 'slots', 'hardware_request', 'internal_driver_station',
    'latest_only', 'operator_arming'
  ],
  diagnostic: []
};

// What the parser looks up that the launcher never writes, by name.
const READ_NOT_WRITTEN: Record<Level, string[]> = {
  // `kind` refuses a document that names itself something else (the live
  // system graph carries one); the launcher's graph names nothing.
  document: ['kind'],
  node: [],
  source: [],
  diagnostic: []
};

// REQ-CONTRACT-29
test('every key the launcher writes is read by the parser or ignored by name', () => {
  // The golden carries every key GraphToJson can write (a node that did not
  // answer, a timer, two CAN buses); the fixtures are its real output.
  const documents = {golden, fixture, faults};
  const written = new Map(LEVELS.map(l => [l, new Set<string>()]));
  const read = new Map(LEVELS.map(l => [l, new Set<string>()]));
  for (const [name, text] of Object.entries(documents)) {
    const keys = keysWrittenAndRead(text);
    for (const level of LEVELS) {
      for (const key of keys.written.get(level)!) written.get(level)!.add(key);
      for (const key of keys.read.get(level)!) read.get(level)!.add(key);
      // A key the parser neither reads nor ignores by name is one the writer
      // added without the reader.
      const unaccounted = [...keys.written.get(level)!].filter(
          key => !keys.read.get(level)!.has(key) && !IGNORED[level].includes(key));
      assert.deepEqual(unaccounted, [], `${name}: ${level} keys nobody reads`);
    }
  }
  for (const level of LEVELS) {
    // A key the parser looks up that no document carries is one the reader
    // expects and the writer does not write.
    assert.deepEqual(
        [...read.get(level)!].filter(key => !written.get(level)!.has(key)).sort(),
        [...READ_NOT_WRITTEN[level]].sort(),
        `${level} keys the parser reads that the launcher never writes`);
    // The lists stay true: an ignored key is written and not read.
    assert.deepEqual(IGNORED[level].filter(key => read.get(level)!.has(key)), [],
                     `${level} keys listed as ignored that the parser reads`);
    assert.deepEqual(IGNORED[level].filter(key => !written.get(level)!.has(key)),
                     [], `${level} keys listed as ignored that nothing writes`);
  }
});

// REQ-CONTRACT-29
test('the graph\'s describe_version is the version Studio reads', () => {
  const document = JSON.parse(fixture);
  assert.equal(parseDeclaredGraph(fixture).version, document.describe_version);

  // A graph from a launcher of another describe version is refused, naming
  // both versions, rather than read as this one.
  document.describe_version = DECLARED_VERSION + 1;
  assert.throws(() => parseDeclaredGraph(JSON.stringify(document)),
                (e: Error) => e.message.includes(`describe_version ${DECLARED_VERSION + 1}`) &&
                    e.message.includes(`describe_version ${DECLARED_VERSION}`));
});

test('malformed and truncated declared graphs are rejected', () => {
  const document = JSON.parse(fixture);
  document.nodes[0].sources[0].message_bytes = 'lots';
  assert.throws(() => parseDeclaredGraph(JSON.stringify(document)), Error);

  // Truncation, the way a half-written file arrives when the launcher is
  // writing it while the bridge is reading.
  assert.throws(() => parseDeclaredGraph(fixture.slice(0, 200) + '}'), Error);
});
