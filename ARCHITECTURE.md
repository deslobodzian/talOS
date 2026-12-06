# Architecture

## Two processors

The **main processor** (a coprocessor running Linux, or a laptop in
simulation) runs every node. The **controller processor** (the RoboRIO,
`controller_processor/rio`) is only the hardware layer: it owns the
motors, sensors and the Driver Station link and runs no robot logic.

They talk over UDP (`talOS/protocol`; gateway port 5802, main-processor port
5803). On the main processor `//talOS/bridge:hardware_node` is the courier: it
collects each node's `/hw/request/<node>`, sends the commands to the RoboRIO,
and publishes what comes back on `/hw/state` and `/hw/state/driver_station`.
In simulation `//talOS/simulation:sim_gateway`, which the launcher starts on
the ports it gives the bridge, or the RoboRIO program under WPILib
simulation takes the RoboRIO's place.

The split puts every motor behind the main processor. Because the RoboRIO
runs no robot logic, anything that stops the main processor commanding (a
pulled Ethernet cable, a brownout reset, a crash, a boot not yet finished)
stops the whole robot: the RoboRIO neutralizes every output once the last
command expires, and its loop watchdog does so if its own loop stalls
([the tick](#the-tick); [watchdog](talOS/hardware/README.md#roborio)), while
the Driver Station shows a `talos companion link` error. The robot stays
neutral until the main processor is back with its nodes running and, for
operator input, the sticks have returned to neutral ([targets](#targets)).
A design that ran its control on the RoboRIO would lose only what the
coprocessor adds, such as vision. What the split buys: robot logic runs off
the RoboRIO's two cores, which its CAN, NetComm and gateway threads share,
on a Linux or macOS host with realtime loop tiers and shared-memory topics;
every node runs and is tested without WPILib, in `testing::Sim` or against
`sim_gateway`; a node is a function of its logged inputs and their times, so
a session replays ([talOS/events](talOS/events/README.md#recording-and-replaying));
and Python nodes run the same framework through `talOS/node_api`. The main
processor's power, brownout ride-through and boot time are properties of the
robot's integration, not of this software, and are measured at the bench
([docs/BENCH.md](docs/BENCH.md)).

A controller processor is a program at the gateway end of `talOS/protocol`.
The RoboRIO program, its WPILib simulation, `sim_gateway` and
the MuJoCo gateway all run the
same `hardware::Gateway` and `hardware::Endpoint` (configuration, command
checks, expiry, State, clock-probe echo) with the protocol and Driver Station
codecs unchanged, and each supplies only:

- a `hardware::Backend` (`talOS/hardware/gateway.h`) for its devices
  (`PhoenixBackend`; `SimBackend`, `sim::PhysicsSimBackend`, the latter
  with a MuJoCo world as its external plant under the MuJoCo gateway);
- a fixed-period loop that ticks the `Endpoint` on a monotonic clock
  (the RoboRIO program also hands the gateway that clock,
  `Gateway::SetClock`, so a stalled `Read` is checked against the time it
  ended; `sim_gateway` and the MuJoCo gateway do not, so their States
  depend only on the tick times) with the Driver Station's enable,
  observes the same flags in one `driver_station::ModeTracker` every tick,
  and sends Driver Station packets stamped by it, sampled at the start of
  the tick that observed them (on its States' clock, so never after that
  tick's State), and carrying the gateway's boot id (random and nonzero per
  program start, the one its State carries);
- its Driver Station source (the RoboRIO's NetComm reader, a scripted one in
  simulation);
- a UDP socket connected to one companion address (built into the RoboRIO
  program, loopback for `sim_gateway`), on hardware reopened until a route
  exists and replaced when `protocol::SendErrorNeedsNewSocket` says so;
- on hardware, a watchdog outside the loop thread that neutralizes the
  outputs when the loop stalls past the command's expiry, since the gateway
  acts only when ticked;
- its `hardware::GatewayProgram` in the State's build; adding one changes
  the State codec and so `protocol::kProtocolVersion`.

The wire format names RoboRIO hardware: CAN bus slot 0 is `"rio"`, and the
device kinds are TalonFX, CANcoder, Pigeon2 and the RoboRIO's digital,
analog, encoder and PWM I/O; a controller with other devices adds a device
type ([where a new thing goes](#where-a-new-thing-goes)). The RoboRIO
program's saved configuration, companion-link report and console log are
its own; the bridge relies on none of them. For 2027 FRC Systemcore hardware,
the two-processor split stays in place: `controller_processor/rio` will be
ported to Systemcore (`MrcLibDs` + SocketCAN CAN-FD + SmartIO + Phoenix 6
`26.70+`) when 2027 hardware arrives.

See [Data flow and byte budgets](docs/DATA_FLOW.md) for every transport,
producer/consumer, rate, dynamic payload, and shared-memory slot size.

## Layers

```
robot code        a robot repository's nodes; bench/main_processor/*, examples/*
talOS/devices     Motor, CANcoder, Gyro, DigitalInput, ..., robot_enabled, Target, TargetLane, OperatorArming, DynamicActions, testing::SimHardware
talOS/node        Node, Subscription, Publisher, StateMachine, TALOS_NODE, testing::Sim
talOS/python      the same API in Python, ctypes over talOS/node_api (libtalos_node.so)
talOS/events      event loop, dispatch log, replay
talOS/rtms        shared-memory topics, on talOS/memory and talOS/ipc
```

Allowed dependencies:

- Each layer depends only on layers below it. `talOS/node` drives no
  hardware: it knows the hardware request topic, `/hw/request/<node>`, only to
  open it for the devices layer's flush, carry that layer's
  `untargeted_outputs` attribute on it, and refuse it to every other publisher
  ([NAMING.md](talOS/NAMING.md#topics)), and reads only
  `//talOS/hardware:config` (through `talOS/configuration`) for timeouts and
  actuator ownership (its loop tier), never `//talOS/hardware:hardware`.
  `talOS/devices` is built on `Node`'s public API (`extension<T>()`,
  `after_update()`) and the framework hooks in `detail::NodeAccess`
  (`//talOS/node:access`). Privileged framework targets (`//talOS/node:access`,
  `//talOS/node:access_hdr`, `//talOS/node:loop_port`, `//talOS/devices:access`,
  `//talOS/devices:access_hdr`, `//talOS/hardware:{hardware,codecs}`,
  `//talOS/ipc:ipc`,
  `//talOS/rtms:{rtms,wake,process_liveness}`,
  `//talOS/memory:{shared_memory,residency,lock_file}`,
  `//talOS/events:{events,events_os,input_replay}`,
  `//talOS/telemetry:{telemetry,channels}`, `//talOS/teleop:teleop`,
  `//talOS/node_api:node_api`, `//talOS/bridge:node_lib`,
  `//talOS/introspection:{registry,reporter,lock_file}`,
  `//talOS/launcher:launcher_lib`, `//talOS/simulation:{schedules,gateway_main}`,
  `//talOS/simulation/mujoco:{gateway_extension,plant,scripted_shooter}`,
  `//talOS/simulation/mujoco/arena:rules`) are non-public in Bazel
  (the five MuJoCo gateway plugin targets
  `//talOS/simulation/mujoco:{world_rules,game,no_game_rules,gateway_runner}`
  and testonly `//talOS/simulation/mujoco:plant_testing` may be public for
  external robot repositories building custom gateways via
  `talos_mujoco_gateway`, while remaining forbidden to robot C++ nodes and to
  `talOS/` packages outside `talOS/simulation/mujoco/...`), and internal
  transport/wire/access deps of `//talOS/node:node` and
  `//talOS/devices:devices`, and of every other talOS library robot code may
  depend on, live in `implementation_deps`, so robot node code cannot
  include them (RULES.md 2; `tools/check_layers.py` walks those libraries'
  `deps` and the files they list). Two bench packages hold a grant,
  each for a program there that is no node: `//talOS/hardware:hardware` and
  `//talOS/ipc:ipc` to `//bench/main_processor/swerve_module` for
  `:send_target`, a CLI that writes a target lane by hand (only
  `send_target.cc` may include their headers, `tools/check_layers.py`'s
  `NON_NODE_CLI_FILES`), and `//talOS/launcher:launcher_lib` to
  `//bench/main_processor` for `bundle_test`'s `:bundle_test_stop_timeout`.
- `talOS/` never depends on a robot, an example or `studio/`.
- `talOS/` holds no game data or rules and names no robot repository's
  nodes or labels (REQ-CONTRACT-48; enforced by
  `tools/check_year_agnostic.py --check` in `tools/source_lints.sh`).
- Python reaches talOS only through the C ABI in `talOS/node_api`; it does not
  reimplement a wire format, a memory layout, a state machine, or a C++ node
  (C++ nodes exposed to Python use `TALOS_EXPORT_NODE` and `talos.cpp_node`),
  except the message struct codec (`talos._messages`), which reads each
  struct's layout from its `.bfbs` schema and is held byte for byte to
  flatc's C++ by `//talOS/python:messages_test`.
- Adding a node in one language never requires modifying code in another
  language: cross-cutting robot wiring (target policies, `teleop`, `telemetry`) is driven by TOML configuration.
- Nodes share only messages and topic names (`talos_messages`), never each
  other's classes.
- Geometry, dynamics and trajectory are reusable libraries beside the node
  stack: `talOS/dynamics` is a zero-dependency leaf holding shared electrical
  motor and quasi-static chassis load-transfer equations; an autonomous routine
  may depend on `talOS/trajectory`, which depends only on `talOS/geometry` and
  `talOS/dynamics`, never the reverse. Camera capture, AprilTag detection,
  calibration and localization now live in the standalone `vision` repository
  rather than inside `talOS`.

Beside the stack:

| Package | Role |
|---|---|
| `talOS/configuration` | parses `robot.toml` and the subsystem files |
| `talOS/hardware` | hardware config (`:config`), request/state messages, the gateway the RoboRIO and sim run, `/hw/status` (`//talOS/hardware/status:messages`, aliased as `//talOS/hardware:bridge_messages` and `//talOS/bridge:messages`), and the bridge/sim-shared link helpers (`:boot_history`, `:clock_offset`, `:can_buses`, `:merge`) |
| `talOS/protocol` | frame and UDP wire format |
| `talOS/bridge` | `:hardware_node`; publishes link health, RoboRIO power and each CAN bus's health (assembled by `//talOS/hardware:can_buses`, which `testing::SimHardware` also runs), gateway counters and build, and the gateway-to-node clock mapping (`//talOS/hardware:clock_offset`, read by `HardwareLink::sample_time()`) on `/hw/status` (`bridge::BridgeStatus`); runs `//talOS/hardware:merge` for the request merge rules (owner timeout, merged observation) that `testing::SimHardware` also runs; `--log` records every command, State and status it publishes, with the sequence and stamp its readers see |
| `talOS/driver_station` | Driver Station codec |
| `talOS/launcher` | spawns and supervises the nodes in a config (restarts crashed or stalled nodes per its [restart policy](talOS/launcher/README.md#restarts)); writes each session to `<output-dir>/<session_id>/` with a manifest kept current and old sessions pruned; `--describe-only` lints the graph; `:log_dump` prints its `.tlog`s |
| `talOS/simulation` | `:sim_gateway`, the lightweight simulator that stands in for the RoboRIO for any robot config: devices from the config's hardware, ideal or `--physics` backend, scripted mode, joystick and fault schedules, `/sim/state` truth; the launcher starts the program `[robot] sim_gateway` names (this one or the MuJoCo gateway) under `--sim --start-sim-gateway` on the bridge's ports; `mujoco:sim_gateway`, the MuJoCo gateway, the same program with a MuJoCo world (`[simulation.mujoco]`'s robot model on a field model) as the physics backend's plant, refereed by the field's game, whose match it publishes on `/sim/state/match`; the only package tree that may depend on MuJoCo |
| `talOS/introspection` | `--describe`, the naming rules (`names.h`), the live registry Studio reads |
| `talOS/process` | stop handlers and the stop pipe a node's loop and the launcher's start-up watch, `ConfigureRealtime` for node binaries and `ConfigureBackgroundThread` for their helper threads; `DurableSync`, the power-loss-safe sync of the launcher's session files and event logs |
| `talOS/msgs` | shared geometry and control message structs (field and chassis angles in radians; `SwerveModulePosition`, `PoseObservation`, `PoseEstimate`) |
| `talOS/telemetry` | `:node` framework node; `:channels`, the channel model (a topic's channels by field path, kind, unit and enum labels, and their values from a message's bytes) the node's dictionary is built from; telemetry frame schema, byte-topic wire format; schema-less `/hw/state` is excluded because `/hw/status` (`bridge::BridgeStatus`) already reports link health. |
| `talOS/teleop` | `:node` framework teleop node; `:deadband` stick deadband calculation; declarative button/axis-to-lane mapping |
| `talOS/schema` | `talos::Descriptor<M>` (`.bfbs` bytes, name, schema hash), `talos::schema::struct_hash`, the unit-suffix table, field paths (`:field_path`: a struct's scalar by `a/b` path, encoded from TOML by `teleop` and `DynamicActions`, read per tick by `telemetry` and `DynamicActions`); Python `talos_schema` and upstream `reflection` classes |
| `talOS/build/contract.bzl` | `talos_cc_node`, `talos_py_node`, `talos_cc_shared_node` (C++ nodes for `talos.cpp_node`, linked against `libtalos_node.so`), `talos_messages`, `talos_bundle`, `talos_graph_test` and `talos_sim` (`bazel run` of a config against the simulator; the last three fed by a config's generated `robot_manifest.bzl`, `tools/sync_manifest.py`), `talos_sim_test` (runs a `talos_sim` target and fails unless every member ran once and exited 0 and the bridge received State); each names its own talOS targets by `Label`, so it works with talOS as `@talos` |
| `talOS/mechanisms` | configured building blocks for robot nodes: `PositionMechanism`, `VelocityMechanism`, `RollerWithSensor`; depends only on `talOS/devices`' public API (handles, `HardwareLink::output_interruptions()`, `robot_enabled`, `RequireInUpdate`), `talOS/node`, `talOS/configuration`, `//talOS/hardware:config` (a motor's own config: limits, frame, gains) and `//talOS/msgs:control`, and is used by robot code; a node still gates on its own `Target`. `talOS/node_api` wraps the classes in its C ABI, so Python nodes compose them as `talos.mechanisms` |
| `talOS/dynamics` | zero-dependency header-only leaf for shared electrical DC motor models (`DcMotorSpec`, `VoltageCeiling`, `LimitWindingVoltage`) and quasi-static chassis weight-transfer equations (`QuasiStaticNormalForces`) shared between `talOS/hardware` and `talOS/trajectory` |
| `talOS/geometry` | header-only SO2/SE2/SO3/SE3 on Eigen 3.4 (`@eigen3`); C++ drivetrain kinematics and vision transforms |
| `talOS/trajectory` | time-indexed holonomic trajectories (`sample(t)`, event markers, splits), Choreo `.traj` loader (`@nlohmann_json`), straight-line moves (`MakeStraightLine`), alliance flips, `HolonomicFollower`, arc-length `SpatialPath` + canonical `.path.json` v1 spec/evaluator, 1:1 `SwerveDynamicModel` + `BatteryVoltageEstimator`, online holonomic `MpccController` (exact per-wheel `Disk ∩ Strip` RTI-ADMM), and `RoutineGrammar`; depends only on `talOS/geometry` and `talOS/dynamics` |
| `talOS/python/requirements.txt` | Python `robotpy-wpimath` pose estimation and GTSAM factor graphs; `wpilib_lockstep_test` aligns GradleRIO with the RobotPy wheels, not C++ dependencies |

Live node identity is registered before user construction, with the
`kFlagConstructing` lifecycle flag and independent bookkeeping heartbeats.
Endpoints and active-reader liveness appear only after the event loop starts;
the launcher then compares each run's endpoints with its `--describe` probe
once ([live endpoints](talOS/launcher/README.md#live-endpoints)).
The launcher enforces a fixed 30-second construction deadline;
processes with no registry row retain the ordinary 5-second startup grace.
Both count from a restart's spawn, and for every first run from the start
of supervision, after the whole roster has been spawned
([liveness](talOS/launcher/README.md#restarts)).
Neither initializing nor failed optional nodes block control peers.


## The tick

A node's `update()` runs every `period_us` (the subsystem's, else `[robot]`).
After each tick the devices layer flushes one hardware request for the node:

- a motor not set during that tick is sent neutral;
- the tick drives only while `robot_enabled(node)` is true (an accepted
  hardware state, gateway enabled, no fault, and that state younger than
  `[robot] command_timeout_us`) and one of the node's `talos::Target`s
  returned a target from a `get()` made during that `update()`
  ([Targets](#targets)); a node whose constructor called
  `talos::AllowUntargetedOutputs` drives on `robot_enabled(node)` alone;
- in a tick that does not drive every motor is neutral, DIO false and PWM
  off, and the request is still sent (while the robot is enabled and that
  `update()` set an output non-neutral, Studio's system view marks the node
  `outputs held: no live target`); in one that drives, digital and PWM
  outputs set during it are sent as set. PWM off is no pulse, a PWM
  output's neutral: `PwmOutput::set(0)` is the 1.5 ms centre pulse (a
  non-neutral output), and `PwmOutput::stop()` or a non-finite set is off;
- motor demand and feedforward are clamped to that motor's configured limits
  (a torque-current demand, stator amperes, to ±`max_torque_current_a`; 0 A
  is a driving request, not neutral); non-finite values neutralize only that
  motor.
  `Motor::clamped_count()` counts adjusted setter calls for the lifetime of
  the device;
- a motor's position and motion-magic demands are sent neutral while no
  `Motor::rezero` holds for it (never taken, or dropped on a gateway boot or
  device reset that may have restarted its frame), unless its config sets
  `position_frame = "absolute"` (a remote CANcoder's frame, which survives a
  reset while one CANcoder rotation covers the travel; see
  [position frames](docs/NODE_DEVELOPMENT_GUIDE.md#rezero-and-position-frames)).

Output setters (motor, digital, PWM) are therefore accepted only inside
`update()`; from the constructor, `every()` or a message callback they throw
`std::logic_error` naming the device (`TalosError` in Python), since such a
command would reach the hardware for at most one tick.

A subscription's `fresh()` means a value younger than `command_timeout_us`, so
a node that stops hearing its target goes neutral on its own.

A node that stops sending requests goes neutral at the bridge once its last
accepted request is older than its owner timeout,
`max(2 × period_us, command_timeout_us / 2)` and never more than
`command_timeout_us` (50 ms for every bench subsystem): the bridge,
which otherwise sleeps until a gateway datagram or a request arrives, wakes
for that instant. A shorter gap, such as a late or missed tick, keeps its
last demand. Whatever the bridge does, the RoboRIO neutralizes it within
`command_timeout_us` of the State its last request was built from (plus
the RoboRIO loop's lateness; if that loop stalls, its
[watchdog](talOS/hardware/README.md#roborio) acts two loop periods and one 5 ms
poll later), but by invalidating every output: the merged command carries the oldest observation
of any owner still merged. Because an actuator owner's `period_us` is at most
`command_timeout_us / 4` (below), its owner timeout is half the timeout, so
the owner timeout keeps one silent node from stopping the others while the
State its last request was built from was younger than half the timeout
(50 ms at 100 ms) when the bridge accepted it. A silent owner whose last
request already observed an older State stops every output; that is the cost
of tolerating request gaps up to half the timeout.

Config load refuses a `command_timeout_us` shorter than two Driver Station
packet gaps, `2 × (20000 + [robot] period_us)` µs (a node's Driver Station view
expires at the timeout, and consecutive packets can be 20 ms plus one gateway
tick apart), or longer than 500000 µs. It also refuses a subsystem owning a
motor, digital output or PWM output whose `period_us` exceeds a quarter of the
timeout, and a `[robot] status_hz` giving fewer than four status periods per
timeout (`status_hz × command_timeout_us < 4000000`), since the gateway counts
motion feedback that is `command_timeout_us` old as invalid
([fault scope](talOS/hardware/README.md#runtime-contract)).

## Targets

What a subsystem is asked to do arrives on target lanes,
`/<sub>/target/<source>`, one per producer (`teleop`, `auto`, `align`, ...).
Each carries a `TargetEnvelope<M>`: a 16-byte header (the producer's Driver
Station mode generation, `active`), then the producer's message. A producer
writes its lane with `talos::TargetLane<M>` (`send`, or `release()` when it
has nothing to say). The consumer resolves its own lanes with
`talos::Target<M>`: `get()` returns the first lane, in the priority order the
config gives for the current Driver Station mode, that is active, fresh and
stamped with the consumer's current mode generation, and only while
`robot_enabled(node)` and the Driver Station packet that generation came from
was sampled no earlier than where the node's hardware States bound the start
of the enable spell the latest shows (below); otherwise null, and the node
goes neutral. The devices
flush enforces it: a tick in which no Target of the node returned a target
sends every output neutral, whatever `update()` set.
`talos::AllowUntargetedOutputs(node)` (`talos.allow_untargeted_outputs`)
exempts a test or bench fixture; `--describe` marks its hardware request
`untargeted_outputs`. The policy
is `[robot.targets]` (defaults: teleop `["teleop"]`, autonomous `["auto"]`,
test none) with a per-subsystem `[targets]` override. No process sits between
a producer and its subsystem, so a subsystem's safety depends only on its own
process and the bridge. Each `get()` records the selected source in the node's
live registry row, which is how Studio's system view shows who drives each
subsystem. A missing optional policy lane remains a warning. With
`[robot] require_target_coverage = true` (default: `commissioned`'s value), every described
subsystem that reads target lanes must, in each nonempty Driver Station mode,
read at least one of that mode's policy lanes, as its `--describe` reports it,
that has a writer; missing coverage is a graph error naming the subsystem,
mode, and lanes. Coverage judges remapped `Target` lanes by their policy source under
[NAMING.md](talOS/NAMING.md#topics)'s remap-tying rule (an untied remap
covers no mode and is itself a graph finding).
`commissioned = true` requires
target coverage as `require_target_coverage = true` does (the config file's
`commissioned`, not `--sim`'s in-memory one), and config load refuses it
beside an explicit `require_target_coverage = false`; a subsystem with no
producer for a mode yet empties that mode in its `[targets]`.

The mode generation, with the spell bound below, is what keeps a target
issued under an earlier enable or mode from actuating, except across a mode
switch while enabled whose packets are lost (below). The RoboRIO program
(and `SimHardware`, `send_joystick`) stamps each Driver Station packet with `mode_since_us` via one
`driver_station::ModeTracker`: the time of the first observation in the current
mode; the RoboRIO observes every hardware tick independently of the 20 ms packet
publication cadence. Disabling, re-enabling, switching mode,
e-stopping or re-attaching starts a new generation, and the bridge forwards it
unchanged. Each packet also carries the gateway's boot id (the one its State
carries): generations and sample times order packets only within one boot, so
a consumer starts over on a RoboRIO reboot (whose clock restarts low) and
ignores packets of recently retired boots, and the bridge forwards only the
boot of its accepted State. `TargetLane::send` stamps the generation its own
node last drained
(0 while that view is stale, disabled or in no mode); `Target::get` accepts a
lane only when its stamp is nonzero and equals the generation the consumer
last drained. Receipt time cannot do this: a target queued before a mode
change and the packet that changes the mode can be drained together, at one
instant. A Driver Station link that drops and returns in the same mode keeps
its generation.

The generation is only as new as the packet the consumer holds. If every
packet of a disable and of the re-enable after it is lost before the bridge
while a State of the new enable arrives, the consumer still holds a fresh
packet from before the disable, and the producer, blind to the same loss,
still stamps its generation. So `Target::get` also refuses a packet sampled
before where the States the node accepted bound the start of the enable
spell the latest shows, on the gateway clock: on the first State it accepts
of a gateway boot (its own start, or a new boot), that State's sample time;
on an enable edge between consecutive States (`sequence` + 1), 1 µs after
the disabled State's; after a sequence gap holding a new epoch or an enable
edge, the new State's; otherwise where it was. A packet sampled before the
disable that preceded that spell is never selected. A packet of a later
spell than the held State shows (States lost while packets arrive) is, and
the gateway refuses the requests built from that older State by their
epoch. A packet with boot id 0 (`send_joystick`), which the boot check
exempts, is held to this bound like any other. This rests on what every
controller processor does ([two processors](#two-processors)): a packet is
sampled at its tick's start, no later than that tick's State and after the
previous one's; its enable and its packet's mode come from the same flags in
one tick, except
that a tick with its socket closed runs the gateway disabled and sends
nothing (the epoch moves, the generation does not); and the shared
`hardware::Gateway` starts a new epoch on each enable and disable edge,
except while a configuration is in progress, when its States show neither
configured nor enabled and the commit starts one. Each exception only
refuses more. (`testing::SimHardware` keeps the packet timing and the epoch
on each edge; a test sets its enable and its packet apart.) A normal enable,
and a new epoch between consecutive enabled States, add no neutral tick.
After a State gap holding an edge or a new epoch (a socket reopen is one), a
gateway boot, or the node's start, the node is neutral until a packet
sampled no earlier than that State arrives: up to 20 ms plus one gateway
tick, and 20 ms more for each such packet lost; once the held packet
expires, `command_timeout_us` after its publication, the node is neutral
with or without the gate until a newer packet arrives. A mode switch while
enabled starts no spell and no epoch, and the State does not carry the
mode: until a packet that shows the switch arrives (20 ms more for each one
lost), or the held packet expires `command_timeout_us` after its
publication, the old mode's producers keep stamping the old generation and
its lanes keep driving.

The generation does not stop a producer from turning a joystick held through
a disable into a new target of the next generation. A producer of operator
input therefore opens its lanes with a `talos::OperatorArming` (`target.h`;
`talos.OperatorArming` in Python), as the declarative `teleop` does, and
evaluates it on every reading of its inputs. An evaluation that finds every input neutral, while the Driver Station shows a mode, arms it;
until then the lane's `send()` goes out as a release. It disarms at startup;
when the Driver Station shows no mode, a new generation or a new gateway
boot (so after a disable, however brief, even one no evaluation sampled,
once a packet of the new generation arrives; until then its lane carries an
older generation, which no `Target::get` selects once its hardware State
shows the new enable spell, and the gateway refuses by epoch the requests
built from an older State);
when the link recovers from a stale spell (sampled or not); when the
producer's evaluations stop for `command_timeout_us`; and on `disarm()`. Any
non-bridge node that explicitly reads the Driver Station (constructs
`talos::DriverStation` / `talos.DriverStation` or directly subscribes to
`/hw/state/driver_station`) must open every `teleop`-policy target lane it
publishes with a `talos::OperatorArming` (marking the endpoint
`operator_arming`; REQ-SAFE-14; lane resolution and graph-lint rules in
[NAMING.md](talOS/NAMING.md#topics)). Node startup refuses an unarmed
`teleop`-policy lane on such a node across live runs, standalone binaries,
`testing::Sim`, and `--allow-graph-errors` (including lazy `DriverStation`
or lane opens in `update()`), and the launcher's live endpoint check
(`EndpointMismatch`) compares both `operator_arming` and
`internal_driver_station`. Nodes that subscribe to
`/hw/state/driver_station` only through internal `Target`/`TargetLane`/
`OperatorArming` plumbing (such as coordinators like `Superstructure`, whose
watcher carries `internal_driver_station`), and explicit Driver Station
readers that publish only `autonomous` lanes, are unaffected; a `TargetLane`
without an `OperatorArming` is never held.

Messages reach a node when its loop drains its topics. Every node drains right
before each of its own timers (`update()`, `every()`), so a timer sees what was
published by its deadline whether or not the node has callbacks, and otherwise
sleeps. A `subscribe` callback (`Wake::kOnPublish`, the default), or a Driver
Station listener, makes that topic wake the node: its publisher notifies the
sleeping loop, which drains every subscription at once. A callback opened with
`Wake::kAtDrain` (`wake=talos.Wake.AT_DRAIN`) still receives every message in
sequence but wakes nothing: its messages wait for the node's next drain, before
a timer or on another topic's wake. In a node with no timer every subscription
wakes it, `kAtDrain` included, since nothing else would drain it.
While it waits on such a topic the loop also drains at least once a second, in
case a publisher died before notifying. `testing::Sim` models a wake as a
drain at the publication's instant.
Off-simulation the loop thread runs realtime, best effort, in one of three
tiers the process picks itself: the bridge above control nodes (a node whose
own subsystem owns a motor, digital or PWM output, or that writes a target
lane) above observers (every other node, including `studio_bridge`). Linux gives each tier its own
`SCHED_FIFO` priority below PREEMPT_RT's interrupt threads; macOS runs the
bridge and control nodes under the Mach time-constraint policy, which has no
priority among them, and observers timeshare below it. The loop's
shared-memory rings and stack are prefaulted and locked; Linux also locks
all other memory (`mlockall`), while macOS only prefaults the talOS code
(`talOS/process`; the priorities, what is locked on each OS and
`TALOS_REALTIME`'s override are in the node development guide's realtime
scheduling paragraph). Helper threads, such as camera capture, AprilTag
detection and registry reporting, run below every loop thread
(`ConfigureBackgroundThread`).

Messages become visible when the consumer drains its topics, but `age()` and
`fresh()` count from the writer's publication timestamp. Draining an expired
message cannot revive it. A subscription delivers only messages published
after it attached, which it does when the node's constructor opens it (RTMS
starts a new reader at the writer's next publication, and a simulated
subscription likewise): a node that starts or restarts never acts on a target,
a Driver Station packet or a hardware state published before then, however
young, so a consumer restarted within `command_timeout_us` in an unchanged
generation stays neutral until its producer publishes again. A node that
attached earlier and drains late (paused, or a slow first tick) still judges
what it drains by publication time. Subscriptions without per-message
callbacks dispatch only the newest available message, counting skipped
messages as dropped;
callback subscriptions retain sequence delivery, capped at 64 messages per
topic per drain (`max_messages_per_tick`). Before dispatching a due timer, the
event loop repeats bounded sequence drains up to
`(slots - 1) / max_messages_per_tick + 2` passes (one full ring plus one
confirming pass), so a queued burst is caught up before `update()` runs while
a continuously flooded topic stays bounded; between timers, a drain that stops
at the cap is followed at once by another, for a waking topic and a `kAtDrain`
callback alike, with due timers between.
Each realtime timer dispatch samples its own clock. Simulation and replay
preserve publication-age semantics.
Simulated topics retain RTMS's
1024-slot overwrite window (1023 guaranteed readable messages), with identical
latest-value skips and sequence-drop accounting. `testing::Sim::pause(name,
duration)` stops one node's drains and timers while its clock and peers advance;
`resume(name)` resumes early. Overdue periodic timers coalesce on their original
phase, as after SIGSTOP/SIGCONT. Simulation dispatches nodes serially on one
chronological frontier: each step runs every node's loop up to the earliest
pending timer or waking publication of any of them, so no node sees a
publication from its future, and at one instant nodes run in the order they
were added, in rounds that repeat while a node is woken by a publication made
there after it ran (bounded at 1000; a zero-time publish cycle fails the
step). It does not model
concurrent copies, torn reads, OS scheduling jitter, or the CPU cost of
handlers.

## Topics and messages

- A topic is a shared-memory slot holding the latest message of one fixed size.
- Messages are FlatBuffers **structs** (no tables, strings or vectors), declared
  in a `.fbs` per package and built with `talos_messages`, which generates C++
  and Python, a `.bfbs` schema and a schema descriptor per struct, and fails
  the build on a numeric field without a unit suffix.
- Topics are typed by schema identity (`talos::Descriptor<M>`, name and
  64-bit schema hash), not size alone. An attach with a mismatched schema
  fails, naming both types.
- Under the launcher, session-owned segments are created for every declared
  topic before nodes spawn and unlinked at session end. Outside a session, the
  last queue to close unlinks, and dead readers are reclaimed.
- Shared-memory OS names use `ShmObjectName`: interior topic slashes become
  dots. `TALOS_SHM_NAMESPACE`, when set, instead selects a namespace; otherwise
  Bazel's `TEST_TMPDIR` isolates each test run and its child processes. A
  namespaced name is `/~` plus 16 lowercase hex digits of FNV-1a-64 over the
  namespace, a NUL separator, and the mapped topic (18 bytes total). Mapping
  an existing `/~` name is idempotent. Production runs with neither variable
  retain their ordinary names; publishers, subscribers, launcher session
  cleanup, the registry and Studio all use the same mapping.
- Dispatch logs (`.tlog` format version 8; a build also reads version 7)
  carry each logged topic's schema
  descriptor, allowing `log_dump` and Studio's review to decode payloads to
  named fields without the recording build.
- Every user topic's slot is 8-byte aligned, matching FlatBuffers struct rules.
- The FlatBuffers namespace is the short subsystem name (`shooter`, `intake`,
  `drivetrain`); C++ includes `<package>/<file>_generated.h`, Python imports
  `<namespace>.<Struct>`.
- Topic names are declared once in the package's `BUILD` via
  `talos_messages(topics = ...)`, which generates the package's `topics.h`,
  and follow [talOS/NAMING.md](talOS/NAMING.md).
- One writer per topic. Several producers of a target each write their own
  lane, and the consumer picks one (see "Targets").
- Who may write the `hw` namespace (the bridge, and each node's devices
  layer for its own request) is in [NAMING.md](talOS/NAMING.md#topics).
- The launcher refuses to start a graph that breaks a naming or graph rule
  (`--allow-graph-errors`, accepted only with `--sim`, overrides).

## Configuration

```
configuration/robot.toml        [robot] period, timeouts, controller address
                                [robot.targets] target lanes per Driver Station mode
                                [studio] viewer bridge; dashboard = "dashboard.toml", the driver
                                dashboard's layout (talOS/telemetry/README.md)
                                [field] optional: the field's floor, length_m by width_m
                                [simulation] optional simulation settings ([simulation.start_pose],
                                [simulation.mujoco])
                                [[subsystems]] name + path, one per subsystem
configuration/subsystems/*.toml [subsystem] name, node = "//...:node", period_us,
                                custom keys (node.param), [motors.*] and other devices,
                                [targets] lane priorities per mode,
                                [trajectories] name = "path" data files
```

A manifest entry may also set `node = "//...:target"`, which overrides the
subsystem file's `node`, so one set of subsystem files can serve two manifests
(see `examples/superstructure/config/`). A single-file `robot.toml` with
`[subsystems.<name>]` tables also works; most test configs use it. A config
may `include` one other (which includes none): its keys merge over that
file's, and the subsystems of both are kept whichever form each uses, a
`[subsystems.<name>]` table merging over an included entry of its name;
config load refuses an entry naming a subsystem the included file defines
as a table, naming both files. Config
load refuses a robot config, include, subsystem or defaults file whose name
does not end in `.toml`, naming the file: `tools/check_commissioning.py`
finds the configs it guards by that suffix (RULES.md 4), and `talos_bundle`,
`talos_sim` and `talos_graph_test` fail analysis on a config or config file
a rule generates rather than one committed (a sim's or graph test's build,
on a `.toml` inside a generated directory of its runfiles). Devices are
addressed by name. A subsystem key the framework does not own
(`config::kFrameworkSubsystemKeys`) is a node's parameter, so config load
refuses only a framework section spelled in the singular (`target`, `motor`,
`sensor`, ...), a `remap` that is not a table and a `[simulation]` section
(the robot config's, at its top level), naming the key and its subsystem
file (or `[subsystems.<name>]` in a single-file config). A node
declares its parameters by reading them in its constructor (`param`,
`param_of`), which its `--describe` reports, and the launcher refuses a key
no node read
([parameter keys](talOS/launcher/README.md#parameter-keys)).
`[trajectories]` maps a name to a data file (a Choreo `.traj`), its path
relative to the file that sets it (a subsystem file's entry overrides its
defaults file's, and only the effective entries are required and bundled);
config load refuses a missing file, a non-string or empty path, a name that
is not a topic segment, a section that is not a table and a
`[subsystem.trajectories]` under a subsystem file's header, naming the file
and `trajectories.<name>`, and a node opens it by name
(`Node::trajectory_path`, [talOS/trajectory](talOS/trajectory/README.md#using-it-from-a-node)).
`[field]` gives the field's floor in the field frame (`config::FieldConfig`):
x from 0 to `length_m`, y from 0 to `width_m`, in metres. A file that sets it
sets both keys, each a finite number above 0 (an integer reads as one), and
its floor replaces an included file's whole; config load refuses a `[field]`
that is not a table, a missing or unknown key and any other value, and, with
`[field]` set, a `[simulation.start_pose]` whose `x_m` or `y_m` lies off the
floor (an edge is on it), naming the key and the file that set the table.
The launcher records it in the session manifest, from which Studio draws the
field's outline ([field outline](studio/README.md#field-outline)).
Unset, talOS knows no field size, and Studio draws none.
Example configs carry placeholder CAN ids; the robot's config carries the
physical ones and sets `commissioned = true` only after checking them.

`[[subsystems]]` is the only list of a robot's nodes. Bazel cannot read TOML,
so `bazel run //tools:sync_manifest -- <dir>/robot.toml` writes
`<dir>/robot_manifest.bzl` (`<stem>_manifest.bzl` for any other config name):
`NODES`, every node label the config launches, and `CONFIG_FILES`, every file
it reads besides itself (`include`, `path`, `defaults`, `[trajectories]`
files, `[studio] dashboard`, `[simulation.mujoco]` model files). `talos_bundle`, which ships them at the same relative layout, and
`talos_graph_test` take those constants; no BUILD file lists nodes or
subsystem files. Each config package has a `manifest_sync_test`
(`tools/sync_manifest.bzl`). `talos_bundle` additionally runs the same check as
a build action and consumes its success stamp before assembly, so a stale
manifest fails the build with the regenerate command.

## Where a new thing goes

talOS ships no mechanism, drivetrain, camera or pose-estimator node for a
robot to configure: each is robot code, a node the robot's team writes and
owns (from the scaffold, on `talOS/mechanisms`, or from nothing), never a
mechanism configured by TOML alone. The framework nodes a robot configures in
TOML are `teleop` and `telemetry`.

| New thing | Where |
|---|---|
| a mechanism | a node package beside the robot config's other nodes, plus a subsystem file and a `[[subsystems]]` entry, then regenerate the manifest; in a robot repository `bazel run @talos//tools:new_subsystem -- <name> --lang cpp\|py`, from its root, does all of it, putting the package in the directory that holds most of the config's own nodes (the repository root, `<name>/`, in one made from the template; `main_processor/<name>/` where they are `//main_processor/<node>:node`), else beside the config ([examples/robot_repo](examples/robot_repo/README.md#add-a-subsystem)); inside talOS `bazel run //tools:new_subsystem -- <name> --lang cpp\|py --robot <robot>` does it for `<robot>/main_processor/<name>/` (walkthrough in [examples/superstructure](examples/superstructure/README.md)). A node is best a thin wrapper over a [`talOS/mechanisms`](talOS/mechanisms/README.md) building block (`talos.mechanisms` in Python), as `examples/superstructure/cpp/elevator.h` and the generated `--type position` node are |
| a mechanism in its own repository | `bazel run //tools:new_subsystem -- <name> --lang cpp\|py --standalone DIR` writes a Bzlmod repo (overriding `@talos` with this checkout); the robot adds `bazel_dep` + `local_path_override`, a subsystem file naming `@<name>//:node`, and its `[[subsystems]]` entry |
| a camera | a camera node of the robot's, built on the standalone `vision` repository, that opens its camera only once its loop runs ([devices a node opens itself](docs/NODE_DEVELOPMENT_GUIDE.md#devices-a-node-opens-itself)), with its calibrated subsystem file `subsystems/<camera>.toml` beside the robot config ([calibration](docs/BRINGUP.md#camera-intrinsics-calibration)), a `[[subsystems]]` entry and regenerated manifest |
| a trajectory | a Choreo `.traj` file (beside its `.chor` project) in a `trajectories/` directory beside the robot config, named in the following node's subsystem file under `[trajectories]` and loaded with `talOS/trajectory`; regenerate the manifest so `CONFIG_FILES`, and the bundle, carry it |
| a message or topic | the owning package's `.fbs` and `BUILD` declaration via `talos_messages(topics = ...)`, which generates `topics.h` |
| a producer of an existing target | a `talos::TargetLane` on `/<sub>/target/<source>` (opened with a `talos::OperatorArming` when it maps operator input), and `<source>` in that subsystem's policy (`[robot.targets]` or its `[targets]`); the launcher refuses a lane no mode lists |
| a device type | `talOS/hardware` (config + wire), `talOS/devices`, `talOS/python/talos/devices.py`, and the RoboRIO program |
| a node-API feature | `talOS/node`, mirrored in `talOS/node_api` and `talOS/python/talos` |
| a robot | its own repository (next row): `bazel run //tools:new_robot -- <name> --standalone DIR`, from a talOS checkout, makes one ([docs/FIRST_MECHANISM.md](docs/FIRST_MECHANISM.md)). Inside talOS, for its own tests, a directory at the workspace root like `bench/`: `bazel run //tools:new_robot -- <name> --mechanism <mech> --lang cpp\|py` writes its configuration (teleop, telemetry), simulation config `robot_sim.toml`, manifests, graph tests, bundle and first mechanism, and lists its root in `docs/REQUIREMENTS.md`'s package scope; `./sim.sh --config <name>/main_processor/configuration/robot_sim.toml --sim-gateway` runs it |
| a robot in its own repository | a Bzlmod repository that pins a talOS checkout with `bazel_dep` + `local_path_override` (one beside the repository, `../talos`, or a git submodule `talos/`; [glossary](docs/GLOSSARY.md)), its configs naming talOS's programs by `@talos//` labels, with `talos_graph_test`, `talos_bundle`, `talos_sim` and `talos_sim_test`; [examples/robot_repo](examples/robot_repo/README.md) is one, and says what it shares with talOS (`talos.bazelrc`, imported by its `.bazelrc`; `.bazelversion`; the default Python); `new_robot --standalone` copies it without its example mechanisms |
| a controller processor | a sibling of `controller_processor/rio/` speaking `talOS/protocol` |
| a viewer tab | `studio/` |
