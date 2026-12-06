# Node API reference

The walkthrough is [examples/superstructure/README.md](../examples/superstructure/README.md).
This page lists the API. Headers: `talOS/node/node.h`, `talOS/devices/devices.h`;
Python: `talOS/python/talos`.

## Node

A node is a class constructed from the node, taking every handle and topic in
the constructor; `update()` runs every period.

| C++ (`talos::Node& node`) | Python (`node`) | |
|---|---|---|
| `node.subscribe<M>(topic, {.optional = true})` | `node.subscribe(M, topic, optional=True)` | latest value; optional callback argument |
| `node.subscribe<M>(topic, fn, talos::Wake::kAtDrain)` | `node.subscribe(M, topic, callback=fn, wake=talos.Wake.AT_DRAIN)` | every message to the callback, in sequence, at the node's next drain; wakes nothing ([when messages arrive](#when-messages-arrive)) |
| `node.publish<M>(topic)` | `node.publish(M, topic)` | |
| `node.param<T>("key")`, `param<T>("key", fallback)` | `node.param("key")`, `param("key", fallback)` | this subsystem's TOML keys; dotted keys reach nested tables and an index reaches an array element (`"geometry.modules[0].x_m"`; past the end is absent). `T`: `bool`, integers, `double`, `std::string`, and TOML arrays as `std::vector<std::string>` / `std::vector<double>` (integer elements convert; `[]` is valid). Python returns arrays as `list[str]` / `list[float]`; a list default asks for an array. A wrong element type is an error naming the key and element index |
| `node.param_of<T>("sub", "key")`, `param_of<T>("sub", "key", fallback)` | `node.param_of("sub", "key")`, `param_of("sub", "key", fallback)` | the same, read-only, from another subsystem's table (`[subsystems.<sub>]`), for a value that subsystem owns so it is configured once (a pose estimator reading the drivetrain's module offsets, for one). Constructor only: later it throws `std::logic_error` (`TalosError`). A subsystem the config lacks is an error even with a fallback, so the node fails construction and its launcher `--describe` probe |
| `node.every(period, fn)` | `node.every(seconds, fn)` | extra timer |
| `name()`, `now()`, `tick()`, `period()`, `simulation()`, `config_path()` | same, as properties (seconds) | |
| `now().nanos()` | `node.now_ns` | the node clock in integer ns, for a message time such as `sample_time_ns` (`round(node.now * 1e9)` is exact only below 2^51 ns, 26 days of node clock) |
| `session_dir()` → `std::optional<std::filesystem::path>` | `node.session_dir` → `str \| None` | the session output directory the launcher started this node under (the parent of `--log`), `nullopt`/`None` without `--log` (tests) and in every offline run, `--log` or not (`--describe`, `--replay`, `--replay-inputs`). Nodes that record per-session artifacts (e.g. vision frame recording) write under `<session_dir>/<artifact>/`; state a node keeps per session or across restarts (an autonomous node's routine selection and progress, for one) is gated on it, so a replay never reads or writes the robot's copy |
| `trajectory_path("name")` → `std::filesystem::path` | `node.trajectory_path("name")` → `str` | the absolute path of this subsystem's [`[trajectories]`](#parameters) entry; an undeclared name is an error naming the subsystem and `trajectories.<name>` |
| `describing()` → `bool` | `node.describing` → `bool` | true only while the binary builds the node for `--describe`, the launcher's probe, which has a deadline (`--describe-timeout-ms`) and never runs `update()`, `every()` or a callback; false under `Sim`, `--sim`, `--replay` and on the robot (a `talos.cpp_node` shares its host's node). Use it to skip building heavy native backends (a pose estimator need not import wpimath or GTSAM then) and to open no device: the probe must touch no shared memory, hardware, network or camera, and a device the node opens itself is its own to keep out ([devices a node opens itself](#devices-a-node-opens-itself)). Validate every parameter and declare every subscription, publication and `AllowUntargetedOutputs` opt-out either way: the endpoints must be identical, since the launcher builds the graph from the probe, [passes `--targeted-outputs` to every run of a targeted actuator node](../talOS/launcher/README.md#live-endpoints) (refusing `AllowUntargetedOutputs` at construction, restarts included) and compares each run's live endpoints with the probe |
| `sub.value()`, `sub->field()`, `has_value()` | `sub.value` (`None` before the first), `has_value` | |
| `sub.fresh()`, `fresh(max_age)`, `age()`, `updated()` | `sub.fresh()`, `fresh(max_age)`, `age`, `updated` | fresh: younger than `[robot] command_timeout_us` |
| `pub.send(M{...})` | `pub.send(field=value, ...)` or `send(message)` | Python names every field, as the C++ constructor takes every one: an omitted field raises `TypeError` naming it (also for `TargetLane.send`, `sim.publish`, `sim.publish_target`) |
| `StateMachine<S> sm{node, S::A}`: `state()`, `is()`, `go()`, `previous()`, `time_in_state()`, `just_entered()` | `talos.StateMachine(node, A, states=S)`: same, `is_()`; `states=` (optional) makes reprs and errors show names | `time_in_state()` includes a stall ([durations across a stall](#durations-across-a-stall)) |
| `node.publish_bytes(topic, max_bytes, {.drop_newest, .external})` → `send(span<const byte>)` | `node.publish_bytes(topic, max_bytes, drop_newest=..., external=...)` → `send(bytes)` | variable-length feed outside the loop (not logged); used by telemetry |
| `TALOS_NODE(Class)` in one `.cc` | `talos_py_node(class_name = ...)` | |

Message and schema identity contracts are in
[Architecture: Topics and messages](../ARCHITECTURE.md#topics-and-messages).
A relative topic (no leading `/`, such as `state` or `target/teleop`)
expands to `/<node>/<topic>`. `[subsystems.<name>.remap]` redirects a topic
the node opens: a key is the topic as the node opens it, or else its
expanded name, and its value is a string topic, a relative one expanding
against the node's name (`"target/teleop" = "/lift/target/teleop"`). It
applies to every topic the node opens, its `Target` lanes and its Driver
Station subscription included, and never to the hardware request the
devices layer writes on `/hw/request/<node>`; `publish` and `publish_bytes`
refuse a topic that resolves under `/hw/request`. A `remap` that is not a
table is refused at config load, naming the key and the file. A value that
is not a string is refused when the node opens that topic, naming the node
and the topic.

### Durations across a stall

A node's clock runs while the node does not. After a stall (the process
paused, or one tick that ran very late; `testing::Sim::pause` models both)
the first tick back sees `now()` advanced by the whole stall but `tick()`
by one, since overdue timers coalesce, and nothing the node commanded was
driven for most of it (the bridge holds a silent node's last request for
its owner timeout, then sends neutral). So a duration taken as `now()`
minus a start includes time the node never observed:

- `StateMachine::time_in_state()` (`time_in_state` in Python) is `now()`
  minus the time `go()` entered the state: a state entered 30 ms before a
  600 ms stall reads 630 ms on the first tick back.
- `trajectory::HolonomicFollower::step` and `EventCursor::advance` use the
  elapsed time the caller passes: from `now()`, the reference jumps along
  the path by the stall and every marker in the skipped span fires on the
  first tick back ([using it from a node](../talOS/trajectory/README.md#using-it-from-a-node)).
  The follower's integral and derivative never span a step longer than its
  `max_step_s` (two of the caller's periods): that step commands the
  feedforward plus P.

The rule: a duration that permits an action (fire, release a piece,
advance a sequence step) counts only time the node observed, by counting
ticks or by adding each tick's gap capped at two periods; a duration that
stops or faults (a give-up timeout, a stall detector) may use elapsed time,
since a stall only makes it act sooner. For `talOS/mechanisms`' own
durations see [talOS/mechanisms](../talOS/mechanisms/README.md).

```cpp
// update(): spin up for 500 ms of observed time, then fire
spun_ = sm.just_entered() ? Duration{} : spun_ + std::min(node.now() - last_, 2 * node.period());
last_ = node.now();
if (sm.is(Mode::kSpinup) && spun_ >= 500ms) sm.go(Mode::kFire);
```

### Parameters

A `param` or `param_of` call in the constructor declares its key, whether
the config sets it or not (C++, Python and `talos.cpp_node` alike):
`--describe` lists every key the constructor read, and the launcher refuses
a key in a subsystem table that no node read, naming the subsystem, the
key, the file that sets it and the nearest declared key
([graph lint](../talOS/launcher/README.md#parameter-keys)). Framework keys
(`config::kFrameworkSubsystemKeys`: `node`, `period_us`, `motors`,
`targets`, ...) are not parameters. So read every key a config may set in
the constructor, including those of a branch the config does not select; a
key read only in
`update()` or a callback is undeclared, and a table read without `param`
declares nothing.

A data file a node opens, such as a Choreo `.traj`, is not a parameter: list
it in the subsystem file's `[trajectories]` table (`name = "path"`, relative
to that file) and open it by name with `node.trajectory_path("<name>")` (the same in Python),
so config load checks it exists and the bundle ships it
([talOS/trajectory](../talOS/trajectory/README.md#using-it-from-a-node)).

### Threads

A node belongs to the thread that builds it, which also runs its loop (a
`Sim` builds and steps its nodes on the calling thread). Sends (`send` on a
publisher, byte topic or `TargetLane`, and `release`) and device commands
(`Motor` setters, `stop` and `rezero`, `Gyro.rezero`, `DigitalOutput.set`,
`PwmOutput.set` and `stop`) are accepted only there: in the constructor, `update()`,
`every()` and message callbacks. From any other thread they throw
`std::logic_error` (`TalosError` in Python, whose C calls release the GIL), so
a worker thread hands its results to `update()` instead.

Output commands (`Motor` setters and `stop`, `DigitalOutput.set`,
`PwmOutput.set` and `stop`) are narrower: they are accepted only inside `update()`. The
flush after each `update()` sends neutral for every output that `update()` did
not set, so a command from the constructor, `every()` or a callback would
reach the hardware for at most one tick (a 20 ms `every()` on a 5 ms node
would drive a 25% duty cycle). They throw `std::logic_error` there
(`TalosError` in Python), naming the device; an `every()` or callback stores
what it decided and `update()` applies it. Sends and `rezero` stay legal
anywhere on the loop thread.

### Devices a node opens itself

The launcher builds every node with `--describe` before each launch, while
a node of the session before may still hold the same camera or port, and
the probe runs the constructor but never the loop. The framework keeps its
own shared memory, registry and hardware link out of the probe; a camera, a
socket or a file the node opens itself it keeps out on its own, since
nothing in `talOS/node` checks it. Open such a device
only once the loop runs (from `update()`, or on a worker that waits for
`update()` to hand it the time), or skip it when `describing()`. A camera
source in the standalone `vision` repository opens nothing when it is made;
its `Start()` opens the camera, or indexes and decodes a `recording:` directory:

```cpp
state_ = node.publish<geometry::PoseObservation>("state");  // either way
if (!node.describing()) {
  worker_ = std::thread([this] { Capture(); });  // Capture() calls Start()
}
```

In Python, `if not node.describing:` guards a `socket.socket(...)` or a
camera library's open the same way.

### When messages arrive

See [Architecture: Targets](../ARCHITECTURE.md#targets) for drain scheduling
and publication-age semantics.

Each subscription picks what a publication on it costs and what the node
sees:

- A **waking callback** (`subscribe(topic, fn)`: `Wake::kOnPublish`, the
  default) runs as each message arrives, in sequence, and each publication
  wakes the node (a context switch). Use it only for a handler that must act
  at once, such as a Driver Station listener.
- An **at-drain callback** (`subscribe(topic, fn, talos::Wake::kAtDrain)`;
  Python `wake=talos.Wake.AT_DRAIN`) also gets every message in sequence but
  wakes nothing: the messages wait for the node's next drain, right before
  its next timer or on another topic's wake. Use it when the node needs every
  message (an invalid one between valid ones must not hide them) but acts on
  them only at its tick or next packet. A backlog over the 64-per-drain cap
  is drained in further batches at once, as for a waking callback; only more
  than 1023 unread between two drains are lost (counted as dropped). An
  operator node can take a drivetrain's state headings this way: the
  drivetrain's ticks never wake it, and an invalid state cannot hide the
  valid one before it. A `--type estimator` scaffold queues its camera
  observations this way for `update()` to fuse.
- A **latest-value read** (`subscribe(topic)`, no callback) keeps only the
  newest message per drain: for a value read at the tick whose intermediate
  values do not matter.

In each, `age()` counts from publication, not delivery, also inside a
callback. A drain delivers in registration order, so a listener sees, in the
same drain, the messages of the subscriptions opened before it: open those
first (an operator node that opens a drivetrain's state before its Driver
Station link maps a packet with the headings delivered in its drain).

### Realtime scheduling

On the robot (not `--sim`, `--describe` or `--replay`) a node binary runs its
loop thread under a realtime policy chosen by its tier
(`talos::process::LoopTier`), which the process decides itself: the bridge
(`hardware_node`) is the highest tier; a node on the actuation path, whose own
subsystem owns a motor, digital output or PWM output or which writes a target
lane (`teleop`, a driver or autonomous node), is a control node; every other node
(telemetry, cameras, a pose estimator, Python observers) is an observer.

- Linux: `SCHED_FIFO` (with `SCHED_RESET_ON_FORK`, so forked child processes
  and threads created later start at `SCHED_OTHER` instead of inheriting
  `SCHED_FIFO`) priority 49 for the bridge, 45 for control nodes and 40
  for observers, so a runnable loop preempts every loop of a lower tier. All
  are below the `SCHED_FIFO` 50 PREEMPT_RT gives threaded interrupt handlers
  (among them the NIC's, which carries the RoboRIO's packets), so no loop
  holds off an interrupt. A node's tick, and the bridge between its inputs,
  waits in `epoll_pwait2`, a sleeper timer that PREEMPT_RT expires in hard
  interrupt context for a realtime thread, so the woken loop runs by its
  tier. On a kernel before 5.11 that wait falls back to a timerfd
  ([talOS/events](../talOS/events/README.md)), which PREEMPT_RT expires in
  `ktimers/N` at `SCHED_FIFO` 1 (`ksoftirqd`, `SCHED_OTHER`, on some older
  RT kernels), so there a control node's tick, or the bridge's next
  time-driven duty, can wait until whatever loop holds that CPU, an observer
  included, sleeps. On a kernel without
  PREEMPT_RT timers expire in hard interrupt context, but softirq work
  deferred to `ksoftirqd` (`SCHED_OTHER`), such as network receive under
  load, waits behind every loop on that CPU (TODO.md FIELD-6).
- macOS: the bridge and control nodes run under the Mach time-constraint
  policy for their period (the bridge, which has none, for 1 ms after each
  wakeup; computation half of it, constraint all of it);
  observers run timeshare at `QOS_CLASS_USER_INTERACTIVE`, below every
  time-constraint thread and above helper threads. The public time-constraint
  policy has no priority (the variant with one is private, and refused
  without a boot argument): the kernel orders those threads by deadline (wake
  time plus constraint), not by tier, so on macOS the bridge does not take
  precedence over the control nodes; only observers are ordered below them.

The node also keeps the memory its loop touches resident, so a tick does not
take a page fault:

- Linux: `mlockall(MCL_CURRENT | MCL_FUTURE)` locks every mapping, present
  and future.
- macOS has no working `mlockall`, so the node locks ranges: every
  shared-memory ring and the loop thread's stack (below). Heap and other
  mappings are not locked. The `__TEXT` segment of the image holding talOS
  (the node binary, or `libtalos_node.so` in a Python node) is read in page
  by page but not locked, since macOS refuses `mlock` of executable pages;
  system libraries and the Python interpreter are left alone.
- Both: every RTMS ring the process maps, before or after the loop starts,
  is prefaulted for writing and `mlock`ed (`talOS/memory` `residency.h`), and
  the loop thread's stack is prefaulted 256 KiB deeper than where the loop
  starts (less on a smaller stack) and locked up to its top. On Linux this
  keeps the rings and stack locked even when `mlockall` is refused.

When the OS refuses a step (no privilege, `RLIMIT_MEMLOCK` or the wired-memory
limit) the node prints one line to stderr (`talos: realtime scheduling
incomplete`, naming its tier, grant and the refused steps) and runs anyway,
with whatever it could take; a ring or stack it could not lock stays
prefaulted. A ring mapped after that line whose lock is refused is reported
once more per process, on stderr only, except on Linux once `mlockall`
succeeded: the kernel then locks every new mapping itself, so a ring past
`RLIMIT_MEMLOCK` cannot be mapped at all and opening it fails (unless the
process has `CAP_IPC_LOCK`, which exempts it from the limit), which is why
the boot service and `deploy.sh run` take an unlimited limit
([DEPLOYMENT.md](DEPLOYMENT.md#on-the-main-processor),
[INSTALL.md](INSTALL.md#realtime-grant-for-deploysh-run)). `ConfigureRealtime` returns the outcome
(`talOS/process` `realtime_outcome.h`: the tier, whether it asked, the refused
steps, and from them the grant: `full`, `partial` when only a memory step was
refused, `refused` when the scheduling policy was, or `not_requested`), and
the node publishes it in its registry row ([live registry](../talOS/introspection/README.md#realtime-scheduling)),
where the launcher warns about a bridge or control loop without its full grant
and `session_report --strict` fails the session
([session measurements](../talOS/launcher/README.md#session-measurements)).
`TALOS_REALTIME=0` in the environment turns all of this off;
`TALOS_REALTIME=1` turns it on under `--sim` as well, so a host without a
RoboRIO runs the actuated control path, its nodes and bridge under the
production policy, alongside a simulated gateway (`sim_gateway` also honours
`TALOS_REALTIME=1` at `LoopTier::kBridge` for `[robot] period_us`, see
[simulator realtime scheduling](../talOS/simulation/README.md#realtime-scheduling))
(`talOS/process` `RealtimeRequested`). Nodes, the bridge and `sim_gateway`
inherit the variable from the launcher.

A thread the node starts must not run at the loop's priority. On Linux
`ConfigureRealtime` passes `SCHED_RESET_ON_FORK`, so children and threads
created afterwards start at `SCHED_OTHER` (with any negative nice reset to 0)
rather than inheriting `SCHED_FIFO`; without `ConfigureBackgroundThread()`, an
unbounded helper (capture, detection, encoding) still competes at normal
priority with timeshare (`--sim`) loops. A helper
thread calls `talos::process::ConfigureBackgroundThread()` first: on Linux it
leaves any inherited realtime policy for `SCHED_OTHER` at nice
`kBackgroundNice` (10), or the higher nice value the thread already has (so
in a process started under `nice -n 10` or more, timeshare loops and their
helpers share one priority), which threads it creates inherit; on macOS it sets
`QOS_CLASS_UTILITY`, which new threads do not inherit, so each thread calls it
itself (a dispatch queue takes the QoS in its attributes). In the vision
node the camera worker, the Metal compile thread and the frame recorder call
it; the V4L2 capture thread inherits it from the worker, the AVFoundation
capture queue is created at that QoS, and the AprilTag detector pool's
threads, which the library creates, each call it from a task
(`EnsureBackgroundWorkerPool`). Threads a Python node starts have no such
call: start none whose work is unbounded.

A library may start a thread pool of its own from the thread that first needs
it, and on Linux the pool's threads take that thread's nice value (and
`SCHED_OTHER`, by the reset above, when it is a realtime loop). So call an
image-processing library from a worker thread that called
`ConfigureBackgroundThread()`, never from `update()` (RULES.md 3): on Linux
a pool created from that worker inherits its background priority, and one
created from any other thread does not. A Python node's numpy, on Linux,
starts its BLAS threads when the node imports it, before its loop goes
realtime, so they run at the priority the process started with.

A Python node's `update()` also needs the interpreter lock, which a worker
thread holding it gives up only at the switch interval
(`sys.getswitchinterval()`, 5 ms) or, inside one C call that keeps the lock,
when that call returns. Measured on the Mac mini
([2026-11-16](BENCH_RESULTS.md#2026-11-16)): a worker running pure-Python
code delayed a 5 ms `update()` by up to 7.5 ms (half its ticks over 1 ms
late) and a 20 ms one by up to 2.3 ms; a worker inside one 224 ms `sorted()`
delayed `update()` by the whole 224 ms; a worker blocked in a call that
releases the lock (a socket read, `time.sleep`) delayed it by nothing
measurable. So a Python node's worker thread only waits in such calls (I/O,
or a C extension that releases the lock while it computes); computation
goes to another process, which hands its result over a topic.

### Stopping

Once `talos::Run` / `talos.run` starts a live node, SIGINT or SIGTERM stops it
cleanly, after the current dispatch, or at once when the loop is asleep: the
loop reads the stop flag between dispatches (so an `update()` that overruns
its period still stops after it returns), and the signal makes the process's
stop pipe (`process::StopFd()`) readable, which ends a wait wherever it
waits. The loop exits from its own thread; no thread polls for a stop. A stop
received while the constructor runs is held until the
constructor returns; the binary then exits 0 without running its loop. A
constructor blocked in a restartable system call keeps blocking (the call
restarts), so the launcher's SIGKILL after its stop grace is what ends one that
never returns. Before that point (a Python node's interpreter startup and
imports, `--describe`, `--replay`) signals keep their default action, or the
runtime's own (CPython turns a SIGINT into `KeyboardInterrupt` and exit 1),
unless the launcher started it as a member of a session: its `--describe` says `holds_stop`
(every `talos::Run` / `talos.run` binary does), so the launcher starts each
run with SIGINT, SIGTERM and SIGHUP blocked, and the stop handlers unblock
them once installed (`process::InstallStopHandlers`, on the thread that calls
`talos::Run` / `talos.run`). A stop the launcher sent during the start-up is
then held to that point and taken as one during construction. A node must
therefore reach `talos::Run` / `talos.run` without waiting on anything
unbounded; one that never does is ended by the launcher's SIGKILL after its
stop grace, as a stuck constructor is. A child process a node starts before
then, or from a thread started before then (such a thread keeps the signals
blocked for life), inherits the blocked signals.

### Python garbage collection

`talos.run` (a `talos_py_node` binary, including under `--sim` and
`--describe`) calls `gc.collect()` then `gc.freeze()` once the node object is
built, before its loop runs: everything alive after construction (modules,
config, the node and what its constructor built) moves to the collector's
permanent generation, and later collections scan only objects allocated
since, so a full collection no longer rescans what construction built.
Young-generation collections still run. A reference cycle
built before the freeze and dropped afterwards is never collected, so drop
construction-time scratch inside the constructor. `talos.testing.Sim` does
not freeze.

Even frozen, the interpreter and the young-generation collections add jitter
to each tick, so a Python node whose own subsystem owns a motor, digital
output or PWM output runs at `period_us` 20000 or slower: the launcher refuses
a faster one ([Python actuator periods](../talOS/launcher/README.md#python-actuator-periods)).
A faster actuator loop is written in C++, or as a C++ class wrapped with
`talos.cpp_node` ([C++ nodes hosted from Python](#c-nodes-hosted-from-python)),
whose `update()` runs no Python.

## Hardware

Handles are named by their device key in the subsystem config
(`[motors.roller]` → `"roller"`).

| C++ | Python |
|---|---|
| `talos::Motor m{node, "roller"}`: `set_duty_cycle`, `set_voltage`, `set_velocity`, `set_position`, `set_motion_magic` (`ff_volts`, `slot`), `set_torque_current` (stator amperes; throws `std::invalid_argument` naming the motor and the key unless its `[motors.*]` sets `foc = true` and `max_torque_current_a > 0`, [Configuration](../talOS/hardware/README.md#configuration); 0 A is a driving request, not neutral: [what is known of 0 A](../talOS/hardware/README.md#supported-hardware-requests)), `stop`; `position()`, `velocity()`, `voltage()`, `current()` (stator A), `temperature_c()`, `supply_current_a()`, `connected()`, `clamped_count()`, `hardware_index()` (slot index in configured motor order, `0..kMaxMotors-1`, matching `/hw/status` `motor_fault_mask` bit), `forward_limit()`, `reverse_limit()` | `talos.Motor(node, "roller")`, getters as properties (`set_torque_current` raises `TalosError` where C++ throws); demands/feedforward clamp to configured limits (torque current to ±`max_torque_current_a`), non-finite input neutralizes the motor; `clamped_count` counts adjusted setter calls; `hardware_index` is the motor's slot bit in `/hw/status` `motor_fault_mask` |
| `CANcoder`, `Gyro` (`yaw`, `yaw_rate`), `Encoder`, `DigitalInput` (`get()`), `AnalogInput` (`voltage()`), `DigitalOutput`, `PwmOutput` (`set()`, `stop()`) | same names; `DigitalInput.value`; DIO/PWM commands, like motor commands, are gated on `robot_enabled` and a live `Target` (false/off while disabled, while state is stale, and in a tick in which no `Target` returned a target: see [Targets](#targets)). A PWM output's neutral is off, no pulse: a servo goes limp and a PWM motor controller sees no signal. `set(0.0)` is the 1.5 ms centre pulse, which holds a motor controller at neutral but drives a servo to centre, so it counts as actuation; `stop()`, a non-finite `set()` and not setting it in `update()` send no pulse |
| `talos::DriverStation ds{node}`: `connected()`, `enabled()`, `autonomous()`, `teleop()`, `test()`, `estop()`, `alliance()`, `station()`, `match_time()`, `joystick(port)` → `axis(i)`, `button(n)` (1-based), `pov(i)`. Every accepted packet reads in range: `axis` in [-1, 1] (outside it clamped, non-finite 0), `pov` -1 (centred, absent, or not a direction in [0, 360)) or degrees clockwise from up, `alliance()` an `Alliance` enumerator (an unknown byte `kUnknown`), `station()` 1-3 or 0 (unknown, or any other byte) | `talos.DriverStation(node)`, same as properties/methods (`alliance` an unknown byte `Alliance.UNKNOWN`) |
| `talos::robot_enabled(node)` | `talos.robot_enabled(node)` |
| `talos::AllowUntargetedOutputs(node)` (constructor only; a test or bench fixture with no producer): outputs drive on `robot_enabled` alone, and `--describe` marks the hardware request `untargeted_outputs`. Refused with `std::logic_error` after construction or when the binary is started with `--targeted-outputs` (passed by the launcher whenever `--describe` declared a `hardware_request` without `untargeted_outputs`, unless `--allow-graph-errors` is set; ignored under `--describe`) | `talos.allow_untargeted_outputs(node)` (in `__init__`; later or under `--targeted-outputs` raises `TalosError`) |
| `node.extension<talos::HardwareLink>().sample_time()`: node-clock `Time` the latest hardware state was sampled at, `nullopt` while stale or before the bridge's clock mapping converges (8 states) | `talos.hardware_sample_time_ns(node)` (int ns, or `None`) |
| `node.extension<talos::HardwareLink>().enabled()`, `.fresh()` / `.fresh(max_age)`, and `.age()` | `link = talos.HardwareLink(node)`; `link.enabled`; `link.fresh()` / `link.fresh(max_age)` (`None` uses command timeout; seconds or `datetime.timedelta`); `link.age` (float seconds, `math.inf` before the first state); `link.sample_time` (int ns or `None`) |
| `node.extension<talos::HardwareLink>().output_interruptions()`: how many times the node's outputs may have gone neutral whatever it requested ([output interruptions](#output-interruptions)) | `link.output_interruptions` (int) |
| `Motor` / `CANcoder`: `position_time()`, `velocity_time()`; `Gyro`: `yaw_time()`, `yaw_rate_time()` | same names as properties: integer node-clock nanoseconds, or `None` |
| `Motor` / `CANcoder`: `position_age()`, `velocity_age()`: the sample's age at the State it arrived in, `std::optional<Duration>`, read from that State (no clock mapping needed); `nullopt` unless `connected()` or when the age is unknown | same names as properties: integer nanoseconds, or `None` |

Actuator flush and disable semantics are in
[Architecture: The tick](../ARCHITECTURE.md#the-tick).

### Output interruptions

`HardwareLink::output_interruptions()` (C `talos_hardware_output_interruptions`,
Python `HardwareLink.output_interruptions`) counts the times the node's
outputs may have gone neutral whatever it requested, for a node that keeps
something across ticks only while its outputs were driven (a hold's latch, a
ramp, a debounce). It counts each pair of consecutive hardware requests the
flush sent (the last one paired with a request built now) across which:

- the latched hardware state is of another gateway boot or epoch than the
  state the earlier request echoed. Every gateway invalidation neutralizes
  every output and starts an epoch (a command expiry, a disable or an
  enable, total feedback loss, an apply failure, a reconfiguration; the
  RoboRIO's loop watchdog acts only past an expiry, which the next gateway
  tick invalidates), and a request drives only in the boot and epoch it
  echoes; or
- more than the node's owner timeout
  ([The tick](../ARCHITECTURE.md#the-tick)) passed between the `now()` of the
  `update()`s that built them: the bridge may have timed the node out, which
  starts no epoch. Exactly the owner timeout is not counted, as the bridge
  keeps the demand then.

A pair counts once, however many of these hold. The count is 0 until the
node's first request and across it and never decreases: compare it with a
value read earlier. Read inside `update()`, it already counts the pair that
update's own request closes, so the `update()` that builds the first request
able to drive after a neutral it counts reads it advanced.

Not counted:

- a bridge timeout the node's clock cannot see. The bridge times requests as
  it takes them, after each `update()` ran to its flush and after its own
  latency, so a gap over the owner timeout only by the later `update()`'s run
  plus that latency, less the earlier one's, is not counted; that neutral
  lasted at most as long;
- a motor the gateway neutralizes alone for invalid feedback (a device
  reset, its remote CANcoder's or master's, a failed send), which starts no
  epoch; its `connected()` reads false in the states that mask it;
- a hardware bridge restart shorter than `command_timeout_us`: the new bridge
  merges the node's outputs neutral until its next request arrives;
- the flush's own neutral (no `robot_enabled` or no live target), which
  `robot_enabled` and `Target::get()` already show.

It is a function of the node's latched states and its `update()` times, so a
replay reproduces it. Both the robot gateway and `testing::SimHardware` start
an epoch on each enable and disable, so a disabled spell advances it twice
(disable and enable) when a request went out between them, alongside command
expiry, total feedback loss, `reboot()`, and a request gap past the owner
timeout.

### Mechanism building blocks

A node may drive its `Motor` directly, or use an optional block from
[talOS/mechanisms](../talOS/mechanisms/README.md): `PositionMechanism`
(elevator, arm, hood, wrist, turret: motion magic, soft limits, gravity
feedforward, limit-switch, stall or CANcoder homing, wrap, at-goal debounce,
stall and timeout faults), `VelocityMechanism` (flywheel, roller: clamp,
at-speed bands, spin-down) and `RollerWithSensor` (intake, indexer: intake,
hold, eject and feed with a beam break). Each is a member of the node,
configured by a `[<name>]` table in the subsystem file, given this tick's
goal (`set_goal`) only while the node's `Target` is live, and stepped with
`update()`. Like a `Motor` setter, a request is accepted only inside the
node's `update()` (`talos::RequireInUpdate(node, what)` in `devices.h` is
that check, for any layer that holds a request for the flush) and lasts only
that tick. A Python node composes the same C++ classes as
`talos.mechanisms.PositionMechanism`, `VelocityMechanism` and
`RollerWithSensor` (`//talOS/python:mechanisms`): the same method names,
the C++ getters as properties (`phase`, `at_speed`, `position_rot`, ...),
`state()` returning the `control` message, and a request outside
`update()` raising `TalosError`. A mechanism whose constructor throws (a bad
parameter) raises `TalosError` and, like a
[hosted class](#c-nodes-hosted-from-python), leaves the node unable to
start, even if it caught the error.

Motor `temperature_c` is device temperature in Celsius; `supply_current_a`
is supply-side current, not `current` (stator current). All three use 0.1-unit
wire resolution. They are observations, not automatic thermal derating.
Check `connected`/link freshness before using readings. A motor's
`voltage()`, `current()`, `supply_current_a()` and `temperature_c()` have
no validity of their own: they read 0 while the device reports none (stale
or non-finite) and `connected()` stays true, so a thermal or stall rule
must not take that 0 for a measurement. While a device's
sample is invalid (disconnected, aged out, masked after a reset, or the
gateway unconfigured: [fault scope](../talOS/hardware/README.md#runtime-contract);
for a `Motor`, `CANcoder`, `Gyro` or `Encoder`, a stale hardware link too), a position (`Motor`, `CANcoder` and `Encoder` `position()`, `Gyro` `yaw()`)
reads the last valid one, in the current rezero frame (0 before any valid
sample), since the zero an invalid sample carries would read as a jump; the
rates and efforts (velocity, yaw rate, voltage, currents) read that zero.
Motor temperature and the `DigitalInput` and `AnalogInput` reads keep the
last received sample across a stale link. The same reads reach Python through the C ABI. SimHardware
`set_motor(..., temperature_c=..., supply_current_a=..., stator_current_a=...)`
injects diagnostics and the stator current `current()` reads through the same
wire codec (C++ takes these optional arguments after ages, in that order).

`forward_limit()` / `reverse_limit()` (properties in Python) are true while an
enabled switch on the TalonFX's own forward or reverse limit input
([talOS/hardware](../talOS/hardware/README.md)) is asserted, so the TalonFX
holds output that way neutral; homing can drive toward a switch until it reads
true. Unlike the numeric getters they read false unless `connected()`; while
connected, the RoboRIO reports them only from a TalonFX FaultField signal under
`DiagnosticMaxAgeUs(status_hz)` old (50 ms at `status_hz >= 50` Hz, scaling to
2.5 periods of `min(status_hz, 50)` Hz for slower configs) and reports them
clear once that signal is staler. SimHardware `set_limit_switches(node, device,
forward, reverse)` asserts them (a disconnected motor's clear at the same
bound); it does not
stop the request or the ideal motor.

### Rezero and position frames

`Motor::rezero(position_rot = 0)` and `Gyro::rezero(yaw_rot = 0)` (same
methods in Python) set a software offset shared by all handles for that device
on the node. They do not reset hardware and work while disabled. Disconnected,
stale, or non-finite feedback and non-finite inputs leave the offset unchanged.
`Motor::rezero` also refuses a position sample older, at the State it
arrived in (`Motor::position_age()`), than `RezeroAgeBound` (`devices.h`):
two status periods of `[robot] status_hz`, 10 ms at 200 Hz.
`VelocityMechanism`'s at speed counts a velocity sample
(`Motor::velocity_age()`) only within `ReadinessAgeBound`, four status
periods, since readiness is judged every tick and must not flap on one late
frame. Both ages are read from the State, so neither use waits for the
bridge's clock mapping. Whatever a rezero pairs the position
with (a switch, a hard stop, a constant) is as of that State, and feedback
stays valid up to `command_timeout_us` old, so a mechanism moving at 1 rot/s
on a 100 ms-old position would take a frame 0.1 rot off. A frame is under
one status period old when the RoboRIO reads it; the second period absorbs
jitter. A refused rezero changes nothing (`zeroed()` stays as it was), so a
homing node calls it again on a later tick, as `PositionMechanism` does.
`PositionMechanism`'s absolute homing also requires the CANcoder and motor
positions it combines to have sample ages (`position_age()`, read from the
same State) within the same bound of each other, so it does not wait for
the bridge's clock mapping either.
Motor position and gyro yaw subtract the offset; velocity/rate are unchanged.
Motor position and motion-magic goals translate back to hardware coordinates
before clamping. Configured soft limits remain in the **hardware frame**,
which no rezero moves, so config load accepts `soft_limits = true` only with
`position_frame = "absolute"` (below), and only with limits inside the
CANcoder's absolute window, `reverse_limit_rot` and `forward_limit_rot` times
`sensor_to_mechanism_ratio` within [-0.5, 0.5) CANcoder rotations; the
gateway's safety checks are never bypassed.
`zeroed()` (`zeroed` property in Python) is true while a rezero holds. The
offset lives in the node, so a restarted node starts unzeroed. A zero is
dropped when its hardware frame may have restarted, except an
absolute-frame motor's (below), which no reset or boot drops:

- a gateway boot id change drops every zero on the node;
- a device reset count change in the State whose `sequence` is the previous
  accepted State's plus one (the gateway's next tick) drops the zeros of the
  node's devices that State masks; the gateway counts a reset (a device's
  reset latch, or a rotor-feedback motor whose position stepped farther than
  its motor can turn; see [talOS/hardware](../talOS/hardware/README.md)) and
  masks the device, its followers and its remote-sensor consumers in the same
  State, so another device's reset keeps them;
- a device reset count change across any other sequence step (a lost State,
  a link outage, a gateway tick with no socket) drops every zero on the node.

A disconnect alone keeps the zero. A dropped zero keeps its offset, so
dropping does not move `position()` or `yaw()`, but `zeroed()` reads false.

A position needs a frame no reset has restarted, which the motor's
`[motors.<name>]` `position_frame` names:

- `"rezero"` (the default): the frame `Motor::rezero` sets. A TalonFX counts
  rotor rotations from where it powered on or last reset, wherever the
  mechanism was, so `set_position` and `set_motion_magic` go out neutral
  while no rezero holds: before the first and after a reset drops it. Home
  against a switch or hard stop, then rezero.
- `"absolute"`: the remote CANcoder's frame (`feedback = "RemoteCANcoder"`
  only; config load refuses it on rotor feedback). Position goals drive from
  the first state without a rezero, and a rezero, if taken, survives resets
  and gateway boots. A reset CANcoder rereads its absolute angle within one
  rotation, so this holds only while one CANcoder rotation covers the
  mechanism's whole travel: the CANcoder turns at most once over the travel
  without crossing its discontinuity, or, with `continuous_wrap`, once per
  mechanism rotation (`sensor_to_mechanism_ratio = 1`, as on swerve
  steering). Otherwise a reset shifts the mechanism frame by whole CANcoder
  rotations: at a ratio of 2, a reset at 0.7 rereads -0.3, half a turn off.

Velocity, voltage, duty cycle and torque current are never held, and the
substitution does not count in `clamped_count`.

### Signal acquisition times

Signal acquisition times subtract the signal's existing gateway age (microseconds)
from the mapped hardware State time. They are available while disabled, but
absent for disconnected feedback, unknown age (`UINT32_MAX`), stale hardware or
stale/invalid bridge clock mapping. They retain `sample_time()`'s reported
two-way clock uncertainty (`/hw/status` `clock_offset_uncertainty_us`, assuming
<=1000 ppm relative clock drift); they do not interpolate measurements.
Software rezero does not change these timestamps.
`SimHardware.set_motor`, `.set_cancoder` accept optional `position_age_us`,
`velocity_age_us`; `.set_gyro` accepts `yaw_age_us`, `yaw_rate_age_us` (C++ and
Python). Defaults are zero; `UINT32_MAX` injects unknown acquisition age.
SimHardware judges these ages by the gateway's own rule (`FeedbackFresh`,
[fault scope](../talOS/hardware/README.md#runtime-contract)): a device with
any age `command_timeout_us` or more, or unknown, goes out invalid with zero
measurements, so its
handle reads `connected()` false and has no acquisition time.


## Targets

See [Architecture: Targets](../ARCHITECTURE.md#targets) for lane selection,
mode generations and policy defaults. API:

| C++ | Python |
|---|---|
| `talos::Target<M> target_{node}` (constructor) | `talos.Target(node, M)` |
| `const M* t = target_.get()`: null unless `robot_enabled(node)` and the current Driver Station mode has a lane that is active, fresh and stamped with the current mode generation, from a Driver Station packet sampled no earlier than where the node's hardware States bound the start of the enable spell the latest shows (so never one from before the disable that preceded it) | `t = target.get()` (`None`) |
| `target_.source()`: `"teleop"`, `"auto"`, ... or `""` | `target.source` |
| `talos::TargetLane<M> lane_{node, "wrist", "auto"}`: `send(M{...})` (stamped with this node's mode generation), `release()` | `talos.TargetLane(node, M, "wrist", "auto")`: `send(field=...)` or `send(message)`, `release()` |
| `talos::OperatorArming arming_{node}`; `talos::TargetLane<M> lane_{node, "climber", "operator", arming_}`: `send()` goes out as a release (and returns false) while `arming_.armed()` is false | `talos.OperatorArming(node)`; `talos.TargetLane(node, M, "climber", "operator", arming=arming)` |
| `arming_.evaluate(neutral)` (or `arming_.evaluate(neutral, ArmingBlocker{kind, port, index})`) on every reading of the inputs: true when this reading may publish; otherwise a neutral reading arms it at once (a send on that neutral reading is active). `arming_.blocker()` returns the recorded `ArmingBlocker` while disarmed and `{kNone, -1, -1}` once armed or neutral (zero allocation). `disarm()` for producer-specific reasons (a joystick reconnecting) | `arming.evaluate(neutral, blocker=None)`, `arming.armed`, `arming.blocker`, `arming.disarm()` (`talos.ArmingBlocker`, `talos.ArmingInputKind`) |
| `talos::DynamicActions actions_{node, specs}` (`talOS/devices/dynamic_action.h`, included via `devices.h`): `bound()`, `action_count()`, `lane_count()`, `lane_of(i)`, `find_action(name)`, `find_lane(sub, src)`, `send(i)`, `release_lane(l)`, `release_action(i)`, `release_all()`, `has_until(i)`, `until_fresh(i)`, `until_satisfied(i)` | `talos.DynamicActions(node, specs)` with `DynamicActionSpec` / `DynamicUntilSpec` / `DynamicCompareOp` or dicts; same properties and methods |

A producer that maps operator input (joysticks, a button board) opens its
lanes with an `OperatorArming`, so a control held through a disable, reboot,
Driver Station dropout or stall of the producer does not drive until it has
been released once (the full list:
[Architecture: Targets](../ARCHITECTURE.md#targets)). Any node that reads
`DriverStation` (or directly subscribes to `/hw/state/driver_station`) and
publishes a lane listed in the target subsystem's `teleop` policy, or the lane
a `remap` moved one of those sources to, **must** open that lane with
`OperatorArming` (REQ-SAFE-14); otherwise both node startup
(live runs and `testing::Sim`) and `LintGraph` refuse it. Coordinators that
use `Target`/`TargetLane` without reading `DriverStation`, and `DriverStation`
readers that write only `autonomous` lanes, need no `OperatorArming`:

```cpp
// in update(), with ds_ a talos::DriverStation:
const bool held = ds_.joystick(1).button(3);
if (arming_.evaluate(/*neutral=*/!held) && held) {
  lane_.send(climber::ClimbTarget{...});
} else {
  lane_.release();
}
```

**Why an output stays neutral.** The devices flush sends what `update()` set
only in a tick in which `robot_enabled(node)` holds and one of the node's
`Target`s returned a target from a `get()` (or `source()`) made during that
`update()`. Anything else sends every motor neutral, every digital output
false and every PWM output off (no pulse), and the request still goes out: a node that
drives straight from a joystick, a plain subscription or a target it kept
from an earlier tick never moves, nor does one that asks its `Target` only
in `every()` or a callback. The first such tick of each enabled spell in
which `update()` set an output non-neutral (a PWM output to any pulse, 0
included) prints one line on the node's stderr naming
it. While such ticks last, Studio's system view shows the node's card
`driven by none · outputs held: no live target` (a node that sets nothing
shows only `none`), within a registry refresh (250 ms); it clears at the
first tick that drives, sets nothing, or runs disabled. Drive only from what
this tick's `get()` returned; a test or bench
fixture with no producer by design calls `talos::AllowUntargetedOutputs`
(`talos.allow_untargeted_outputs`) in its constructor instead.


### Binding joystick buttons and axes via TOML

A mechanism subsystem can bind Driver Station joystick buttons and axes to its
target lane without editing C++ or Python code. The framework node
`//talOS/teleop:node` (`subsystems/teleop.toml`) reads `[[teleop.bindings]]`
tables from each subsystem configuration and writes the subsystem's
`/<sub>/target/teleop` lane using its schema descriptor:

Python authors can exercise these bindings in `talos.testing.Sim` by depending on `//talOS/python:teleop`, importing `Teleop` from `talos.teleop`, and calling `sim.add(Teleop, "teleop")` after adding their subsystem nodes.

```toml
# subsystems/shooter.toml
[[teleop.bindings]]
button = 1                     # joystick 0 button (1-based); add port = N for other joysticks
while_held = { target_velocity_rps = 60.0 }

# subsystems/arm.toml
[[teleop.bindings]]
axis = 1                       # axis index [0, 11]
field = "velocity_rps"         # field in target message struct
scale = 60.0                   # in the field's unit
deadband_frac = 0.1            # optional; range and default below
```

Bindings select exactly one `button`, `axis` or `pov`. A `pov` is a compass
direction in degrees (0, 45, ..., 315); optional `pov_index` selects hat 0..3.
Button and POV bindings require exactly one nonempty scalar table:
`while_held = { ... }` or `on_toggle = { ... }`. A toggle changes on the
rising edge and resets on disable, leaving teleop or joystick disconnect.
While held, toggled on or deflected past deadband, `teleop` publishes active
targets with the bound fields encoded; released or in neutral, it calls
`release()`. An axis's `deadband_frac` is at least 5 % of full stick
([range, default and rearming](../talOS/teleop/README.md)). After a disable
or any other disarm `teleop` publishes nothing until every bound input
returns to neutral, an axis inside its `deadband_frac`, and an axis resting
inside the band that armed it commands nothing afterwards: that band is its
output dead zone.

Republish a lane every period; use `release()` when the producer has no target.
In tests, `PublishTarget` / `sim.publish_target` stamp the newest Driver Station
generation; pass `mode_since_us` (C++: the last argument) to model a producer
that has not seen it.

### Declarative actions across subsystems (`DynamicActions`)

A coordinator or autonomous node can command arbitrary C++ or Python subsystems
from configuration without compiling against each subsystem's message headers
using `talos::DynamicActions` (`talOS/devices/dynamic_action.h`, also included
by `talOS/devices/devices.h`; `talos.DynamicActions` in Python):

- **Empty specs** still require construction-time registration (refused in
  `update()`), and leave the node off the launcher's Pass-2 graph-reader path
  (`bound() == false`, no `declared_graph` read).
- **Non-empty specs** validate every action's syntax immediately in Pass 1
  (unique non-empty names, valid subsystem/source segments, non-empty `target`,
  valid slash-separated field paths, finite doubles, valid `until` topic, field
  and comparator) while reporting `bound() == false` and keeping `find_action`,
  `find_lane`, `lane_of`, `action_count`, `lane_count` and `has_until` usable.
- **Pass 2, runtime and `testing::Sim`** (`bound() == true`): resolves
  `target/<source>` through `[subsystems.<subsystem>.remap]` (failing closed if
  a remap moves the lane off `<subsystem>` or to a non-target-lane topic) and
  the caller's own remap table, looks up the published topic's `.bfbs` reader
  in `DeclaredGraph`, checks `[targets]` policy (`source` in at least one mode,
  `"auto"` in `autonomous` when `source == "auto"`, and refuses `teleop`-policy
  lanes—original or remapped—without `OperatorArming`, matching REQ-SAFE-14),
  validates and pre-encodes `defaults` then `target` into a fixed buffer
  (including full 64-bit unsigned `ulong` values; failing closed if any scalar
  field of the target struct is left unassigned), opens one `TargetLane` per
  unique `(subsystem, source)`, and opens one latest-only subscription per
  unique `until` topic (omitted `topic` resolves `"state"` through
  `[subsystems.<subsystem>.remap]`; freshness `[robot] command_timeout_us`).
- **Per-tick operations** (`send`, `release_lane`, `release_action`,
  `release_all`, `until_fresh`, `until_satisfied`, `lane_of`) are O(1),
  `noexcept`, and perform zero heap allocations in `update()`. `until_satisfied`
  returns `false` whenever the watched topic is absent, stale, or carries a
  non-finite floating-point reading; ordering comparators (`at_least`,
  `at_most`) are refused on `bool` and enum fields.

## BUILD

```python
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages", "talos_py_node")

talos_messages(name = "messages", srcs = ["shooter_message.fbs"],
               topics = {"state": "/shooter/state"})
# :messages    C++: #include "<package>/shooter_message_generated.h"
#                   #include "<package>/topics.h"   shooter::topics::kState
#                   #include "<package>/shooter_message_descriptor.h"
#                     talos::Descriptor<shooter::ShooterState>::kHash
# :messages_py Python: from <namespace>.ShooterTarget import ShooterTarget
#                      from <namespace> import topics   topics.STATE
#                      ShooterTarget.TALOS_SCHEMA_HASH
# :messages_bfbs  shooter_message.bfbs (FlatBuffers reflection.Schema)

talos_cc_node(name = "node", node_name = "shooter", srcs = ["shooter.cc"], deps = [":shooter"])
talos_py_node(name = "node", node_name = "intake", main = "intake.py",
              class_name = "Intake", deps = [":messages_py"])
```

`include_prefix` on `talos_messages` overrides the package-basename prefix;
with `topics`, it must be the schema's namespace. Topic names follow
[NAMING.md](../talOS/NAMING.md), checked when the `BUILD` file loads. Topic
keys are lower_snake_case: `"elevator_status"` is `kElevatorStatus` in C++ and
`ELEVATOR_STATUS` in Python. Target lanes are not listed: `TargetLane` and
`Target` build them from the subsystem and source names.
To use another package's types, list its `talos_messages` target in `deps`
and include its schema by the dep's include prefix:
`deps = ["//talOS/msgs:geometry"]` with
`include "geometry/geometry.fbs";` in the `.fbs`, then C++ includes
`"geometry/geometry_generated.h"`. Deps are transitive. At a repository root
the package path is empty, so pass `include_prefix` explicitly there.
A package whose messages all come from `deps` declares only its topics:
`talos_messages(name = "messages", srcs = [], topics = {"state":
"/pose_estimator/state"}, deps = ["//talOS/msgs:geometry"])` gives
`<prefix>/topics.h` and `<prefix>.topics` plus the dep's types.
Every numeric struct field must end in a unit suffix from
[METHODOLOGY.md §6](METHODOLOGY.md#6-units) (`_rps`, `_m`, `_count`, ...);
bools, enums and structs need none. A field without one fails the build,
naming the field. Each struct also gets a schema descriptor
(`talOS/schema/descriptor.h`): its `.bfbs` bytes, its qualified name and a
64-bit schema hash that changes with any field name, type, offset, nested
struct or enum value, but not with comments or formatting. Python's
`talos_schema.struct_hash` computes the same hash from the same bytes.
Logs carry these descriptors, and `log_dump` prints decoded fields.
See [Data flow: Dispatch logs](DATA_FLOW.md#dispatch-logs) for the format.
The node's name comes from `node_name`; add the node to the robot config as
`node = "//path:node"`.

### C++ nodes hosted from Python

A C++ node class can run inside a Python node: export it with
`TALOS_EXPORT_NODE(name, Class)` in a library built by
`talos_cc_shared_node(name = "libmechanisms.so", srcs = [...], deps = [...])`,
and wrap it with `Intake = talos.cpp_node("<package>/libmechanisms.so",
"intake")`. That library links the framework dynamically from
`//talOS/node_api:libtalos_node.so`, which `import talos` has already loaded,
so the hosted class runs on the process's one copy of `Node` and the devices
layer: the loader matches the library's dependency to that image by its
install name (macOS) or soname (Linux), even when a bundle holds two copies of
the file. `libtalos_node.so` links every talOS library it carries whole, so a
hosted class may call any of their functions; a symbol it does not define
fails the library's link (on Linux the macro links with `-z defs`), not its
load. Do not build it with `cc_binary(linkshared = True)`: that library would
carry a private copy of the framework (its own statics and extension type
identities) running against Python's `Node`. A library listing a target the
framework already links but does not export fails at analysis.

A Python class may host several C++ classes and have an `update()` of its
own. Each tick runs every hosted class's `update()`, in the order the
classes were hosted, then the Python class's `update()`, all inside the one
tick (so each may call `Target::get` and set outputs; the devices flush
follows them all). A Python class with its own `update()` is a Python node
for [the 20 ms actuator rule](../talOS/launcher/README.md#python-actuator-periods),
whatever it hosts.

A hosted class whose constructor throws raises `TalosError` with the
constructor's message. What that constructor registered (`every()`
timers, `subscribe` callbacks, `after_update` hooks) stays on the node and
cannot be taken back, so the node then never starts: catching the error does
not save it, and the node's start (`sim.add`, `talos.run`) fails naming the
class, as a `TALOS_NODE` binary whose constructor throws exits. `--describe`
starts the node too, so such a node fails the launcher's probe, in
`--describe-only` as in a launch
([a failed probe](../talOS/launcher/README.md#when-a-binary-does-not-answer)),
rather than running without the class. Hosting a
second instance of a class the node already hosts is refused before
construction and leaves the node usable.

## Testing

Which cases every node tests, and how: [TESTING.md](TESTING.md#7-the-node-test-matrix).

`talos::testing::Sim` (`//talOS/node:testing`) runs nodes on one simulated clock
with in-memory topics; `talos::testing::SimHardware` (`//talOS/devices:testing`)
stands in for the bridge. `sim.remove(name)` stops and destroys a hosted node,
and `sim.add` may be called after `step()` (including to re-add a removed name)
to model a node restart: a node added mid-run starts its clock at `sim.now()`,
fires its first periodic timer at `sim.now() + period`, and receives only
messages published after it attached.

```cpp
Sim sim{config_path};                 // or Sim::FromToml(inline_toml)
auto& shooter = sim.add<Shooter>("shooter");
SimHardware hw{sim};
hw.enable();
hw.ideal_motors();                    // motors reach their demand at once
hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
sim.step(10ms);                       // the mode is current
PublishTarget(sim, "shooter", "teleop", ShooterTarget{80.0});
sim.step(20ms);
hw.motor_request("shooter", "flywheel").mode;  // Mode::kVelocity
sim.latest<ShooterState>(topics::kState);     // std::optional
ReleaseTarget<ShooterTarget>(sim, "shooter", "teleop");
```

`SimHardware` also has `set_motor`, `set_digital_input`, `set_analog_input`,
`set_encoder`, `set_cancoder`, `set_gyro`, `set_driver_station`,
`stop_driver_station()` (the DS goes silent), `set_connected(node, device,
false)` (the device reports disconnected; as on the RoboRIO, a motor's or CAN
sensor's ages grow from the last State that read it connected and a motor's
limit bits clear `DiagnosticMaxAgeUs(status_hz)` after it; the robot counts
that age from the fault signal's last frame, so it can clear them sooner), `reset_device(node, device)` (the
gateway reports that motor, CANcoder or gyro reset and masks it, with its
followers and remote-sensor consumers, for two States; any other name throws),
`lose_states(count)` (the next gateway ticks publish nothing), `reboot()` (a
new gateway boot id; every output neutral until a request built from it),
`digital_output`, `pwm`.
`LatestTarget<M>(sim, sub, source)` reads a lane a node under test wrote.

`motor_request`, `digital_output`, and `pwm` retain each device's last
explicitly requested value; `pwm` and `applied_pwm` return the pulse
(`std::optional<double>`, Python `float`), 0 being the centre pulse, or
`std::nullopt` (`None`) for no pulse. Use `applied_motor`, `applied_digital_output`, and
`applied_pwm` to inspect effective outputs: requests merge by the bridge's
rules (`//talOS/hardware:merge`), so a node's outputs go neutral at its
[owner timeout](../ARCHITECTURE.md#the-tick) and every output stops, as the
gateway's do, once the oldest observation of any node still merged is
`command_timeout_us` old; omitted outputs are neutral, and disabled hardware
applies neutral outputs. As on the bridge and gateway, a request built from
another boot's or epoch's State is ignored. As on the gateway, a motor that
cannot drive in a State (its feedback invalid: disconnected with
`set_connected`, too old, or masked by `reset_device`; its remote
CANcoder's; or a follower's master's) applies neutral from that tick while
the others keep driving, and only a request observed after the last such
State drives it again; a follower's sample reads invalid while its master's
does. An invalid motor or CAN sensor sample reads zero in every measured
field. As on the gateway, a State in which every motor and CAN sensor sample
is invalid as published (disconnected, too old, masked by `reset_device`,
or a follower of an invalid master) raises the hardware fault
(`robot_enabled` false) and starts a new epoch with every output neutral,
digital and PWM included, until feedback returns: `reset_device` on every
motor and CAN sensor (a CAN brownout) is total loss until the restore ends.
As on the gateway, by its own function, a follower applies its master's mode
whatever it was sent itself (neutral while it cannot drive), and with
`ideal_motors()` one on its rotor moves with its master, sign-flipped for
`oppose_master`, as the simulated gateway reports it (one on a remote
CANcoder reports the CANcoder's reading, below). A motor's `voltage()` reads what the
ideal simulated gateway reports for its applied output, with or without
`ideal_motors()`: a `set_voltage` demand (after the clamp to `max_voltage`),
0 in every other mode and while neutral or disabled, and a follower its
master's, sign-flipped for `oppose_master`. Inspection never refreshes
freshness. With `ideal_motors()`, neutral velocity decays each tick by
`min(1, period/tau)`, with `tau = 50 ms` for brake and `1 s` for coast;
velocity below `0.01 rps` snaps to zero. Position continues integrating during
decay. With `ideal_motors()` a remote CANcoder has one reading, as the
simulated gateway gives it: it turns with the first motor reading it that
follows none (else with the first reader's master), by that motor's motion
times the first such reader's `sensor_to_mechanism_ratio`, from where
`set_cancoder` and `set_motor` last put the pair; the CANcoder reports it
wrapped to [-0.5, 0.5), and every other motor reading it, followers
included, reports it over its own ratio, an opposed follower's not negated
([talOS/devices/testing.h](../talOS/devices/testing.h) has the direction
rule; that an opposed follower's reading is not negated follows
`PhoenixBackend`'s code and is unmeasured on the robot, REQ-DEV-47). Until
scripted, each CANcoder reads its `offset_rot`, a Pigeon2 its `offset_rot`
(negated when `inverted`), and a motor on a remote CANcoder that offset over
its `sensor_to_mechanism_ratio`, where the ideal simulated gateway starts
them. A request shows one State sooner than on the
robot: `SimHardware` applies a request built from one State in the next,
while the gateway reads its devices before it accepts the command it drains,
so its effect first shows a State later, and later still for a node reading
it through the bridge. A control loop tested on `SimHardware` therefore has
at least one period less delay than it will have on the robot or under
`sim_gateway`. Python exposes the same accessors.

Python: `from talos.testing import Sim, SimHardware` (`//talOS/python:testing`),
the same methods (`Sim.from_toml`, `sim.add(Cls, name)`, `sim.remove(name)`,
`sim.step(seconds)`, `sim.publish(M, topic, **fields)`, `sim.latest(M, topic)`,
`sim.publish_target(M, sub, source, **fields)`, `sim.release_target(M, sub,
source)`, `sim.latest_target(M, sub, source)`, `hw.set_driver_station(enabled=True,
teleop=True)`, `hw.stop_driver_station()`, `sim.latest_bytes(topic)`). The
Sim clock is `sim.now_ns`, integer nanoseconds equal to each node's
`now_ns` (use it to compare times and build message times), and `sim.now`,
float seconds. See `bench/main_processor/motor/node_py_test.py`.

`talos.parity` (`//talOS/python:parity`, testonly) runs one scenario, a list
of named steps (`parity.send`, `release`, `driver_station`,
`stop_driver_station`, `require_published`,
`remember_generation`, `gateway`, `device`, `lose_states`, `wait`, or any
callable taking the run's rig, which holds its `sim`, `hw` and `node` and
advances time with `rig.advance`), against a node's C++ class
(`talos.cpp_node`) and its Python class, each on its own `Sim` with
`SimHardware`: `parity.assert_same_behaviour(cpp, py, config, node, scenario,
topics=[(M, topic)], motors=[...], digital_outputs=[...], pwms=[...])` fails
at the first tick of a step (each boundary of the node's period), or step
end, at which a listed topic's bytes or a requested or applied output differ
(or a topic a `parity.require_published()` step names has no message at the
step's end), naming the step, the tick and both decoded values; it also
fails a step whose clock moved other than through `rig.advance` (an action
calling `rig.sim.step` would skip the ticks it crosses). How a parity run
stands in for a Python twin's matrix cases is in
[TESTING.md §7](TESTING.md#7-the-node-test-matrix).

## Adding a pose estimator

An estimator is a hardware-free node: it reads state topics and publishes a
`geometry.PoseEstimate` (`//talOS/msgs:geometry`) on its own `/<name>/state`
every tick, with independent `valid` and `localized` flags. `valid` indicates
fresh usable integrated odometry; `localized` indicates a trusted field frame
and latches for the estimator process lifetime. Field-pose consumers require
both. Absolute measurements arrive as
`geometry.PoseObservation` (`sample_time_ns`, `pose`, `x_std_m`, `y_std_m`,
`yaw_std_rad`, `valid`) on each camera node's `/<camera>/state`.

```sh
bazel run @talos//tools:new_subsystem -- localizer --lang py --type estimator   # or --lang cpp
```

writes the package (topics-only `talos_messages`, the node, a Sim test of the
disabled and stale cases), `subsystems/localizer.toml` with `cameras = []`,
the `[[subsystems]]` entry and the manifests. The generated node subscribes
to `/<camera>/state` for each name in `cameras` with `optional = true`, so a
robot without that camera still passes the graph lint, with an
[at-drain](#when-messages-arrive) callback that queues every observation in
sequence (at most 64 per camera; the oldest is dropped and counted as
rejected) for `update()` to read once; since only `update()` reads the
queues, a camera frame does not wake the node. A latest-value
read (`updated`) would lose every observation but the newest between ticks.
Rules every estimator keeps:

- Never gate on `robot_enabled`: it writes no actuator, and the pose must be
  right before the match is enabled.
- Time everything by sample time (`DrivetrainState.sample_time_ns`,
  `PoseObservation.sample_time_ns`), never by arrival or `node.now`; with
  wpimath call `updateWithTime(sample_time_ns / 1e9, ...)`, never `update()`.
- Reject an observation that is invalid, non-finite, has a non-positive
  standard deviation, or is older or newer than the estimator can place, and
  count it; hold the pose and publish `valid = false` while the inputs are
  stale.
- Name the pose in consumers by config only:
  `[studio] pose_topic = "/localizer/state"`.

Tune or verify offline with `launcher --replay-inputs <session> --only <node>`.
The node runs on a simulated loop fed recorded inputs from the session origin,
including messages missed during live startup; a node the session ran runs on
its own recorded timeline and is handed what it received live, at the ticks it
received it ([input replay](../talOS/events/README.md#replaying-another-sessions-inputs)).
Two replays
of a session yield bit-identical records; pass `--session-id <id>` if you need
to pin the header session ID as well.
