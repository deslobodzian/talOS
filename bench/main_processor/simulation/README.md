# Bench simulation: soak and chaos test

```sh
bazel test --test_output=errors --test_env=TALOS_SOAK_SECONDS=180 \
  //bench/main_processor/simulation:soak_test
```

`soak_test` is tagged `manual` (`bazel test //...` and `:all` skip it); it
runs nightly for 180 s of enabled cycles across deterministic fault-order
seeds `0`, `1`, and `2` on Linux in
[nightly.yaml](../../../.github/workflows/nightly.yaml) and on macOS via
[soak.yaml](../../../.github/workflows/soak.yaml).
`robot_soak_graph_test` runs `--describe-only` on the soak config in regular
`bazel test //...`.

For sanitizer lanes (`tools/sanitizer_lane.sh asan|tsan`), where Python nodes
cannot load instrumented C++ libraries via `ctypes`, `testdata/robot_cpp_sim.toml`
mirrors `robot.toml` without the Python `gyro` observer (`hardware_node`,
`sim_gateway --physics`, `studio_bridge`, `swerve_module`, `motor`, `teleop`,
`telemetry`). `robot_cpp_sim_graph_test` runs `--describe-only` and
`cpp_full_graph_sim_test` runs a deterministic disabled → teleop actuation →
disabled session across all seven C++ processes under plain, ASan, and TSan,
whose stick is released before the disable and which has no command
rejected. A second launch, without `studio_bridge`, holds the stick through a
disable and through the re-enable after it, and checks from the recording:
every State from the disable's own to the re-enable shows every motor at 0 V
and no command in force, and no request built from a disabled State and no
command the bridge sends while disabled drives; after the re-enable every
output stays at 0 V until the stick has been centred once, then drives
again, and the Driver Station packets carry a new mode generation; the
gateway counts as rejected only driving commands in flight across the
disable, in the ticks that can drain them, and none anywhere else.

Its graph is [`testdata/robot_soak.toml`](testdata/robot_soak.toml) (including
[`robot.toml`](../configuration/robot.toml) with `simulation_only = true` and
`[robot.targets] autonomous = ["auto"]`): two 5 ms C++ actuator owners
(`swerve_module` and `motor`), the test-only 20 ms Python actuator owner
(`python_motor`, [`testdata/nodes/python_motor.py`](testdata/nodes/python_motor.py)),
the Python `gyro` observer, the framework `teleop` producing all three teleop
lanes, the test-only 20 ms C++ `auto_producer`
([`testdata/nodes/auto_producer.cc`](testdata/nodes/auto_producer.cc)) producing
all three autonomous lanes, and `telemetry`, launched with
`--start-studio-bridge`, so the launcher also supervises the Studio bridge with
every `[studio]` key at its default. It runs against the physics simulator
([`sim_gateway --physics`](../../../talOS/simulation/README.md)) with
ephemeral ports and its own `TALOS_SHM_NAMESPACE`, which its first line
prints.

It runs `TALOS_SOAK_SECONDS` (3 to 600; the test refuses more, so a run fits
Bazel's 900 s `long` timeout) of enabled 3 s cycles framed by 2 s disabled
lead/tail legs. For runs of four or more cycles (including 48 s in prepush and
180 s in nightly), the schedule passes through an initial teleop leg, a 1 s disabled
transition, an autonomous leg (~20% of enabled time, at least 6 s, or 9 s at
36 s+), a 1 s disabled transition, and the remaining teleop leg. During teleop
cycles the stick is centred for the first 0.5 s and driving the rest (the
swerve module's hold-to-run button and drive axis for ~5.56 rps, and the
`motor`/`python_motor` voltage axis for ~1.11 V after deadband rescaling);
during autonomous `auto_producer` drives `swerve_module` at 4.0 rps and both
`motor` and `python_motor` in velocity mode at 8.0 rps.

Each cycle, 1.8 s in, injects one fault. The first is always an owner restart
under a frozen producer: `teleop` is `SIGSTOP`ped, `swerve_module` `SIGKILL`ed,
and `teleop` resumed 300 ms later. Every later cycle either `SIGKILL`s a node
(`swerve_module`, `motor`, `python_motor`, `teleop`, `auto_producer`,
`telemetry`, `hardware_node`) or `SIGSTOP`s one for 300 ms (`teleop`,
`auto_producer`, `swerve_module`, `motor`, `python_motor`, `telemetry`,
`hardware_node`, Studio bridge), in an order shuffled by `TALOS_SOAK_SEED`
(default 0), with both killing and stopping `auto_producer` guaranteed during
the autonomous leg. From the recording it checks, over the whole run, reading
each owner's runs from their own event logs (restart `k` writes
`<name>.restart<k>.tlog`), so a request is judged by the inputs and crash of
the process that sent it and never by when the harness read its clock:

- all three actuator owners' (two 5 ms C++ owners and the 20 ms Python owner)
  request gaps stay within their bridge owner timeout except across a fault on
  that node, and a killed or stalled owner sends again within 5 s;
- `swerve_module`, restarted under the frozen producer, sends more than five
  requests before `teleop` resumes, all neutral from the first and at most
  30 ms apart. It asserts the regime that makes this evidence: the lane's
  newest target, the frozen producer's last and an active one, is at most
  `command_timeout_us` less four of the owner's 5 ms periods old at the
  restarted process's first request with an enabled Driver Station view, so
  `Target::get` would still accept it by its age for at least those four
  ticks. The requests are then neutral only because a subscription delivers
  only what is published after it attached
  ([ARCHITECTURE.md](../../../ARCHITECTURE.md#targets)). A restart too slow
  for that regime fails the run as no evidence, naming the restart latency
  and the target's age, which a passing run prints;
- across the mode-generation handoffs (`teleop` → `disabled` → `autonomous` →
  `disabled` → `teleop`), all three actuator owners (`swerve_module`, `motor`,
  `python_motor`) produce sustained active autonomous-driven requests during
  autonomous (with no teleop leakage) and sustained active teleop-driven
  requests in both teleop legs (with no autonomous leakage), with a per-leg
  floor scaled to leg duration and owner period minus fault windows;
- the launcher exits 0, nothing is quarantined, and each node's
  `restart_count` equals the number of times it was killed. Per-tick
  disabled-neutral, stall-to-neutral and fresh-target bounds are proven at
  component tier (`talOS/devices`, `talOS/bridge`, `talOS/hardware`) and are
  not re-asserted here.

Every one of those span bounds (a request gap, a resume, the restarted
owner's output gap, the frozen target's age) is judged with the host in view
([TESTING.md §6.7](../../../docs/TESTING.md#6-time-and-determinism)). A
hosted VM can stop every process of the session at once for tens of
milliseconds, and the bridge then rightly times the owners out. A harness
thread, the host probe, wakes every 1 ms (on macOS in the time-constraint
band with a 1 ms control loop's parameters, through `ctypes` on libSystem;
on Linux at the default class, as nodes run under `--sim` there) and records
each wake more than 10 ms late. Frozen time is where the probe stalled and
no member's event log holds a record. A span over its limit is a product
failure, and every owner's request gaps are listed together, unless taking
the frozen time inside it out brings it back within the limit. Such a span
is host-explained: once every other check has passed, the run fails with a
message starting `[HOST_UNQUALIFIED]` that names each such span with its
probe stalls and graph silences. It never passes. A probe refused its
scheduling class, or one that took fewer than half its wakes, excuses
nothing. Neither half alone excuses a span: the probe can be held by the
harness itself, and a silence of the whole graph with the probe running
could be a product defect that blocks every process at once.

`[HOST_UNQUALIFIED]` says only that the probe and every member stopped
together for that time. It does not separate a host freeze from a product
defect that exhausts the host itself, nor from an owner's own `update()`
running long through a freeze: the event log records when a handler starts
and not when it returns, so the hung owner's next tick reads as a frozen
owner's late one (TESTING.md §6.7 says what telling them apart would take).
Such a run is red like any other failure.

It prints the probe's scheduling class, wakes, stalls and longest stall, the
session's graph silences and frozen spans, each owner's request-gap p99 and
maximum and the mode-handoff active request counts. Beside every request gap
over its owner's limit, whatever its verdict, it prints what tells a host's
stall from the product's, through the test-only
[`host_stalls`](../../../talOS/launcher/README.md#host-stalls-in-a-long-test)
harness: each member's timers dispatched 10 ms or more late and its silences
over 10 ms past when it was due, from the event logs (a member is due one
shortest timer period after its last record, and at once if it has no timer,
so any silence of the bridge over 10 ms is printed); any fault injected
across the gap; the sim gateway's tick lateness over it, from the States the
bridge received (the gateway writes no event log); and each member's CPU
time, page-ins and, on Linux, run delay across it. A harness thread, the
process sampler, samples those, asking for one sample every 20 ms (Linux:
`/proc/<pid>/stat` and `schedstat`; macOS: `proc_pid_rusage`), into
`process_samples.csv` among the retained artifacts, and the run prints the
interval and cost it measured: on a Linux workstation 20 ms apart at about
0.3 % of one core, on the Mac mini about 28 ms apart at 0.2 to 0.5 %.
Failure artifacts are retained in the test's undeclared outputs,
and a failure prints the tails of the launcher's and the Studio bridge's logs
(the bridge's own exit reason is only in its log). The CI job also records the
host once a second during the test (`vm_stat`/`vmstat`, `top`, and on macOS the
busiest threads' priority and scheduling policy from `ps -M`) into `host/`
beside the test's logs, kept with a failed session.

`--sim` does not request realtime scheduling, so on macOS the soak sets
`TALOS_REALTIME=1`, the production policy (see the node development guide's
realtime scheduling paragraph), and fails if the launcher log reports
`talos: realtime scheduling incomplete`, so a silent fallback cannot pass.
Linux runs keep timeshare: they pass without it, and `SCHED_FIFO` has no
per-thread fail-safe.
