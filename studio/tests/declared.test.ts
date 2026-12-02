// The seam between the launcher and Studio, tested against a real document.
//
// `talOS/launcher` writes the declared graph in C++ and `studio/src/system.ts`
// parses it in TypeScript; neither language can check the other, so a
// document both sides are held to does.
// The parser here was in fact written before the writer existed, so its
// envelope was a guess -- an optional `kind`, an optional `version`, severities
// in either case -- and a guess about a format nobody has produced yet is the
// same shape of problem as two spellings of one topic name.
//
// `launcher_graph.json` is therefore not hand-written. It is the output of
//
//   bazel run @talos//talOS/launcher:launcher -- --describe-only \
//     --config $PWD/main_processor/configuration/robot.toml
//
// in the 2026 robot's repository, with `session_id` and `config_path` pinned so
// a diff is a diff in shape rather than in session or checkout path. A talOS
// type's schema hash and size
// (`talos.hardware.Packet`, `bridge.BridgeStatus`, `talos.Bytes`,
// `geometry.PoseEstimate`, ...) can be refreshed from this repository alone,
// from the same fields of a current graph.json; the robot's own types come
// only from a run in its repository. Nothing regenerates it, so the
// launcher's envelope is held by the golden below, not by this fixture.

import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

import {declaredStatus, parseDeclaredGraph, parseSystemGraph} from '../src/system';
import {demoSystemGraph} from '../src/demo';

const fixture = readFileSync(new URL('./launcher_graph.json', import.meta.url), 'utf8');

// The same robot with `/hw/req/drive` written for `/hw/request/drivetrain` (and
// the two errors the launcher reports for it appended to `diagnostics`), so
// the diagnostic path is pinned against real launcher output too. A parser that
// only ever sees clean documents is untested on the one case that matters.
const faults =
    readFileSync(new URL('./launcher_graph_faults.json', import.meta.url), 'utf8');

// REQ-CONTRACT-29
test('the parser accepts what the launcher actually writes', () => {
  const graph = parseDeclaredGraph(fixture);

  // The roster, as `--describe` found it.
  assert.equal(graph.nodes.length, 13);
  assert.deepEqual(graph.nodes.map(n => n.name).sort(), [
    'autonomous', 'driver', 'drivetrain', 'front_left_camera',
    'front_right_camera', 'hardware_node', 'intake', 'pose_estimator',
    'rear_left_camera', 'rear_right_camera', 'shooter', 'telemetry', 'teleop'
  ]);
  for (const node of graph.nodes) {
    // A label in the robot's repository, or a canonical one in talOS's
    // (`@@talos+//talOS/teleop:node`).
    assert.match(node.target, /^(@@?[\w.+~-]*)?\/\/[^:]*:\w+$/,
                 `${node.name} has no build target`);
    assert.ok(node.sources.length > 0, `${node.name} declared no sources`);
  }

  // A launchable graph carries no errors, only the CAN load warning. This is
  // the assertion that would catch the launcher renaming `diagnostics` or nesting it per node: an absent key
  // parses as empty, so naming the findings is the only thing that
  // distinguishes "no errors" from "findings the parser could not see".
  assert.equal(graph.diagnostics.filter(d => d.severity === 'error').length, 0);
  assert.deepEqual(
      graph.diagnostics.map(d => `${d.severity} ${d.subject}`).sort(),
      ['warning rio']);
});

// The launcher's golden graph.json (talOS/launcher/testdata), which
// //talOS/launcher:graph_json_golden_test requires GraphToJson to reproduce
// byte for byte. Unlike the fixtures above it cannot fall behind the writer:
// a renamed or moved key fails that test, and the regenerated golden fails
// this one, since every field the parser reads holds a value its default
// would not give (an absent `optional` parses as false, absent `diagnostics`
// or `can_buses` as empty).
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
    can_buses: ['rio', 'canivore']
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

  // Every target lane a consumer reads is optional, written or not, and so
  // is each camera state the estimator reads.
  const optional = ends.filter(e => e.optional).map(e => e.name).sort();
  assert.deepEqual(optional, [
    '/drivetrain/target/auto', '/drivetrain/target/teleop',
    '/front_left_camera/state', '/front_right_camera/state',
    '/intake/target/auto', '/intake/target/teleop', '/rear_left_camera/state',
    '/rear_right_camera/state', '/shooter/target/auto', '/shooter/target/teleop'
  ]);

  // A lane is an envelope: the 16-byte header (mode generation, active), then
  // the target it carries.
  const bytes = (name: string) =>
      new Set(ends.filter(e => e.name.startsWith(name)).map(e => e.message_bytes));
  assert.deepEqual(bytes('/drivetrain/target/'), new Set([40]));
  assert.deepEqual(bytes('/shooter/target/'), new Set([24]));
  assert.deepEqual(bytes('/intake/target/'), new Set([20]));

  // Everything else is an ordinary end, not an unset field read as false.
  assert.equal(ends.filter(e => !e.external && !e.optional).length,
               ends.length - 12);
});


test('a node that never registered is named, with its cause', () => {
  const declared = parseDeclaredGraph(fixture);
  // The live graph the demo builds omits some declared nodes, which is the one
  // question the registry cannot answer alone: "was this supposed to be here?"
  const live = parseSystemGraph(demoSystemGraph(1500n));
  const status = declaredStatus(declared, live);
  assert.equal(status!.declared, 13);
  assert.ok(status!.missing.length > 0,
            'the demo live graph declares every fixture node, so this proves nothing');
  for (const node of status!.missing)
    assert.ok(declared.nodes.some(n => n.name === node.name));
});

test('the launcher\'s findings cross the language boundary intact', () => {
  const graph = parseDeclaredGraph(faults);
  const errors = graph.diagnostics.filter(d => d.severity === 'error');
  assert.equal(errors.length, 2,
               'the faults fixture should carry exactly the two errors the ' +
                   'misspelling produces');

  // Severity survives the C++ enumerator being spelled ERROR or WARNING and
  // printed lowercase, which was a real guess in this parser.
  for (const d of graph.diagnostics)
    assert.ok(d.severity === 'error' || d.severity === 'warning', d.severity);
  assert.equal(graph.diagnostics.length - errors.length, 1,
               'the CAN load warning is still there beside the errors');

  const subjects = errors.map(d => d.subject).sort();
  assert.deepEqual(subjects, ['/hw/req/drive', '/hw/request/drivetrain']);

});

test('malformed and truncated declared graphs are rejected', () => {
  const document = JSON.parse(fixture);
  document.nodes[0].sources[0].message_bytes = 'lots';
  assert.throws(() => parseDeclaredGraph(JSON.stringify(document)), Error);

  // Truncation, the way a half-written file arrives when the launcher is
  // writing it while the bridge is reading.
  assert.throws(() => parseDeclaredGraph(fixture.slice(0, 200) + '}'), Error);
});
