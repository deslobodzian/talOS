# Names

`talOS/introspection/names.h` is the authority; the launcher checks every name
before it spawns anything (`--describe-only` runs the same check and exits),
and `talos_messages` refuses a malformed topic when its `BUILD` file loads
(`contract.bzl`, held to `names.h` by `//talOS/build:topic_grammar_test`).

## Topics

`/owner/role[/qualifier[/qualifier]]`: 2 to 4 segments, at most 31 bytes in
total (the macOS shared-memory name limit), each segment at most 24 bytes.
A segment is lowercase letters, digits and `_`, starts with a letter, and has no
doubled or trailing `_`.

- **owner**: the subsystem the topic is about (the node name), or a reserved
  owner: `hw` (the hardware bridge), `talos` (framework), `sim`, `replay`,
  `test` (tests only; refused in a launch).
- **role**, one of:

  | role | published by | meaning |
  |---|---|---|
  | `state` | the owner | what it is now |
  | `status` | the owner | health and liveness |
  | `event` | the owner | something that happened once |
  | `telemetry` | the owner | observation feed for recording/display |
  | `target` | anyone but the owner | what it is asked to become |
  | `request` | anyone but the owner | actuator instruction awaiting resolution |
  | `command` | anyone but the owner | actuator instruction, already resolved |

- **qualifier**: the source or variant, e.g. `teleop`, `auto`. Target sources
  in `[robot.targets]` and `[targets]` follow the segment rules. A target
  lane is exactly `/<subsystem>/target/<source>`, a valid name of three
  segments (`naming::IsTargetLane`). Producers build it with
  `naming::TargetLaneTopic`; the consumer subscribes to the relative
  `target/<source>`, resolved by its node. A `[subsystems.<name>.remap]`
  entry may move that lane to another name of its own subsystem,
  `/<subsystem>/target/<name>`, that no other source of its policy uses
  (`naming::TargetLanes`, from `launcher::TargetLanesOf`): the graph lint
  then judges that lane as the source's (lane policy, target coverage;
  operator arming below judges every resolved `teleop` lane, tied or not and
  whatever its shape). A lane moved off its subsystem, or onto a name another
  of its sources uses, is tied to no source. See
  [target lanes](../ARCHITECTURE.md#targets).

- **alerts** (role `status`): a `bool` field of a node's own `status`
  message named `alert_<level>_<name>`, where `<level>` is `error`,
  `warning` or `info` and `<name>` is a lowercase letter, then lowercase
  letters, digits and single underscores, is an alert, active while true.
  The node reports the condition and does not latch it.
  `naming::ParseAlertField` is the only reader of this grammar: the
  telemetry dictionary carries each alert's level (`ChannelInfo.alert`), so
  no viewer parses names. The graph lint refuses an `alert_` field that is
  not a `bool` or not of these levels (nested structs included), and refuses
  an alert outside a `status` topic.

Abbreviations are rejected (`tgt`, `cmd`, `req`, `ds`, `dt`, `drive`, `odom`,
`pos`, `vel`, …; use the full word), and so are direction suffixes (`_in`,
`_out`, `_pub`, `_sub`, `_tx`, `_rx`, `_topic`, `_send`, `_recv`).

The graph lint also rejects two writers on one topic, more than 32 declared
readers per topic (including observers), a read topic nobody writes (naming
each reader that requires it: among readers that are not observers, `optional`
exempts only the reader that declares it; an observer's read never requires a
writer when another end is `optional`; one end declaring the topic `external`,
written outside the graph, exempts every reader), conflicting schemas, message
sizes or ring layouts, a target lane whose source is in no mode of that
subsystem's target policy (a lane a remap gave a policy source is that
source's), and an `hw` topic written by anything but the
hardware bridge (the launcher's `hardware_node` roster entry, whatever binary
`[robot] hardware_node` names and whatever name it describes), except
`/hw/request/<node>`, which only `<node>`'s devices-layer flush writes (its
endpoint carries the `hardware_request` attribute; RULES.md 2), and an
operator producer (a non-bridge node reading `/hw/state/driver_station`
explicitly — neither as an `observer` nor with `internal_driver_station`, which
marks subscriptions opened solely by internal `Target`/`TargetLane`/
`OperatorArming` plumbing — and writing a target lane in a subsystem's `teleop`
policy) that writes any `teleop`-policy target lane without the
`operator_arming` attribute (opened via `TargetLane` with `talos::OperatorArming`
/ `talos.OperatorArming`; REQ-SAFE-14, enforced at node startup as well,
regardless of `--allow-graph-errors`). To the lint and to node startup alike a
`teleop`-policy lane of a configured subsystem is one named by a `teleop` source
or the lane where that subsystem's `Target` reads a `teleop` source, remapped or
not, each resolving `target/<source>` through `config::ResolveNodeTopic`, as the
node does. Under
`[robot] require_target_coverage` (which `commissioned = true` sets) it also
rejects a node whose hardware request carries the `untargeted_outputs`
attribute (its constructor called `talos::AllowUntargetedOutputs`, so its
outputs drive with no live target; REQ-SAFE-42), and a node whose `Target`
reads a lane a `remap` moved where it is tied to no source (off its
subsystem, or onto a name another of its sources uses), which no policy or
coverage can then judge (a warning without that coverage). Independently
of the lint, which `--allow-graph-errors` overrides (accepted only with
`--sim`; [launcher](launcher/README.md#two-phases)), a node's `publish` and
`publish_bytes` (C++, or Python through `talOS/node_api`) refuse any topic
under `/hw/request`, remapped or not, at construction. A topic nobody reads
(telemetry's recording counts as a read only of an owner-published role,
`state`, `status`, `event` or `telemetry`, so a topic published for display
is no finding, while a `target`, `request` or `command` that only telemetry
records still is), a policy lane nobody writes yet, a topic whose owner is not a node in the
session, an owner-published topic every reader reads `optional` that its owner, a node
in the session, does not publish (only the owner may, so the read is
misspelled or the owner does not publish it in this configuration; the
finding names the readers and the owner), a node whose hardware request carries `untargeted_outputs` without
that coverage, or a node that writes its hardware request but reads no target
lane of its own and has not opted out (its outputs never drive; REQ-SAFE-41), is a
warning; each of the last two names the node. The graph lint also warns when an operator producer (a non-bridge node reading
`/hw/state/driver_station` explicitly — not `observer` and not
`internal_driver_station` — and writing a target lane in a subsystem's `teleop`
policy) has a shortest command-flow path (non-`/hw`, non-observer `target`,
`request`, or `command` topics, starting from its `teleop`-policy target lanes
or command/request topics and not expanding past an actuator owner) to an
actuator owner (a node writing its `/hw/request/<node>`) longer than two node
hops, naming the producer, the actuator owner, the hop count, and the shortest
node chain (REQ-CONTRACT-09, REQ-RT-16).

Examples: `/drivetrain/state`, `/drivetrain/target/teleop` (written by the
operator interface), `/drivetrain/target/auto`, `/hw/state`,
`/hw/state/driver_station`, `/hw/request/<node>`, `/talos/telemetry`.

## Nodes

A node name follows the segment rules, is not a reserved owner, and is the
`[subsystems.<name>]` key, the `node_name` in `talos_cc_node`/`talos_py_node`,
the log file stem and the registry row. A subsystem cannot share its name
with a member the launcher adds itself: `hardware_node` always, and
`sim_gateway` or `studio_bridge` when `--start-sim-gateway` or
`--start-studio-bridge` adds that member; the launch, `--describe-only`
included and `--allow-graph-errors` or not, is refused naming the
`[subsystems.<name>]` key. Without its flag, a subsystem named `sim_gateway`
or `studio_bridge` is an ordinary node. The node's Bazel label must match the
name in its package leaf, its repository (at a repository root), or its rule:
`//bench/main_processor/swerve_module:node`, `@wrist//:node`,
`//examples/superstructure/cpp:elevator`.
A subsystem whose binary's `--describe` gives another name runs under that
name, without its `[subsystems.<name>]` table or target policy: the launch
warns naming the subsystem, and refuses it under
`[robot] require_target_coverage`, whose coverage check it would escape.
Every graph finding names such a node by its subsystem, followed by `(its
binary describes itself as '<name>')`; the checks judge the name it runs
under.

Message types are PascalCase in the package's FlatBuffers namespace
(`shooter::ShooterTarget`); fields are `snake_case` with the unit in the name
(`target_velocity_rps`, `period_us`).
