# Testing

How talos tests are chosen, written, placed and run. [RULES.md](../RULES.md)
10 to 12 are the hard rules; this file is what they point at. The
`Sim`/`SimHardware` API is in
[NODE_DEVELOPMENT_GUIDE.md](NODE_DEVELOPMENT_GUIDE.md#testing). Status marks
(**[enforced]**, **[review]**, **[gap]**) are defined in
[METHODOLOGY.md](METHODOLOGY.md); a **[gap]** names the TODO.md item that adds
its check.

## 1. What a test is for

A test exists to turn red when a behaviour a consumer relies on breaks. A
consumer is another node, the bridge, the RoboRIO, the launcher, Studio, an
operator, or a person reading a log after a match. The test's name states
that behaviour (`StaleLaneGoesNeutral`, not `TestUpdate2`).

Two goals, both required:

- **Meaningful:** every SAFE and CONTRACT requirement in
  [REQUIREMENTS.md](REQUIREMENTS.md) has a test that fails when it is broken
  (§3).
- **Fast and reliable:** a red run means a defect (§8). A test that cannot
  be both is moved down a tier, moved to a slower lane, or deleted; it is
  never retried or loosened.

## 2. Tiers: by what the test may touch

A tier is defined by the resources a test uses, not by its subject. Use the
**lowest tier that can observe the behaviour**: each tier up costs about ten
times the time and adds a source of nondeterminism.

| Tier | May touch | May not touch | Clock | Typical cost |
|---|---|---|---|---|
| **unit** | one function or class, in process | threads, files outside `TEST_TMPDIR`, sockets, shared memory, child processes | none or injected | < 10 ms |
| **component** | several real modules in one process: a node under `testing::Sim` + `SimHardware` (`talos.testing`), RTMS in one process, `Gateway` with a sim backend, a codec through real buffers | child processes, sockets, wall-clock waits | simulated (`sim.step`) or injected | < 100 ms |
| **contract** | an interface between parts that change independently: wire bytes, schema hashes, C ABI against ctypes, generated code against its source, config and graph lint, golden files | timing | none | < 1 s |
| **integration** | real OS resources across threads or processes: fork/exec, UDP loopback, multi-process shared memory, signals, the realtime scheduler | the full robot graph | real; waits on **events** with a deadline that only bounds a hang (§6) | 0.1 to 10 s |
| **e2e** | the launcher running a whole config against `sim_gateway` or the WPILib RoboRIO program, judged from the recorded session | nothing | real | 10 to 120 s |
| **soak** | e2e, long, under injected kills and stalls, seeded | nothing | real | minutes |
| **fuzz / property** | a decoder, parser or invariant over generated or corpus input | I/O other than the corpus | none | bounded corpus < 1 s |
| **perf** | a **wall-clock** bound: latency, lateness, throughput, restart time | other load on the host (§6) | real, measured | seconds |

- **Regression is an origin, not a tier.** A regression test pins one past
  failure at the lowest tier that reproduces it (§5).
- **An allocation count is not a perf test.** `AllocationProbe` counts on a
  simulated clock: component tier.
- **A bounded fuzz corpus is a fast test**; open-ended fuzzing is not.
- **One target, one lane.** A case that needs a slower tier (a node binary
  spawned for replay, a UDP case in a logic test) goes in its own target, or
  it drags the whole target into the slower lane.

### Where a behaviour is tested

| Behaviour | Tier | Reason |
|---|---|---|
| A node's decisions, gating, state, parameters | component (`Sim`) | the simulated clock makes stale and fresh exact |
| Target selection, mode generations, arming | component, in `talOS/devices` | written once in the framework; a node proves only that it uses `Target` (the matrix, §7) |
| Owner timeout, request merge, boot and epoch rejection | component on `//talOS/hardware:merge`, on `HardwareNode` through its in-process gateway (`//talOS/bridge:trust_test`), and on `SimHardware` | the bridge runs the same code; UDP adds nothing, and `//talOS/bridge:node_test` proves the socket reaches the same frame handler |
| Feedback age bound | unit on `FeedbackFresh` (`talOS/hardware/gate.h`); a node sees it through `SimHardware`, which calls it | the gateway and `SimHardware` run the same function |
| A non-finite reading in the State | component on `Gateway` with a fake backend; a node sees it through `SimHardware`, which calls `hardware::ReplaceNonFinite` (`gateway.h`) | the gateway and `SimHardware` run the same function |
| Wire layout, slot size, ABI, grammar | contract + compile-time `static_assert` | a size change must fail the build (RULES.md 9) |
| Supervision: restart, quarantine, deadlines | component with an injected clock for the policy; integration for one real spawn or kill per mechanism | a policy test should not wait out a real deadline |
| No node moves a motor while disabled, whole graph | e2e, judged from the log | only the session log sees every process |
| A latency number a requirement states | perf, on a qualified host (§6) | a shared runner cannot hold it |
| The shared-memory ring's slot hand-off and torn-read guard | component, writer and reader threads on one `RTMSQueue` (`//talOS/rtms:ring_handoff_test`, `:ring_lap_test`) | the thread sanitizer tracks memory by address, and two queues in one process map a segment at two addresses, so it judges the ring only on one mapping. Both targets run under ThreadSanitizer: `:ring_handoff_test` proves a slot is filled before its publication is visible, and `:ring_lap_test` proves the atomic-word seqlock ([RTMS](../talOS/rtms/README.md)) has no data races under concurrent lapping or `DROP_NEWEST` reuse while checking every accepted message's words and time |

## 3. Requirements and traceability

A test that guards a requirement carries its ID in a comment on the line
above it: `// REQ-SAFE-09` (C++), `# REQ-SAFE-09` (Python),
`// REQ-SAFE-09` (TypeScript). The `REQ-` prefix keeps catalogue IDs apart
from TODO.md item IDs (`REQ-RT-01` is not `RT-1`). The catalogue never lists
test names; the tags are the link. A tag line starts with its first ID
(`// REQ-SAFE-01, REQ-SAFE-02: why` tags both; a line of a Python docstring
counts too); an ID later in a sentence is prose, not a tag.

- Every SAFE, CONTRACT, and P0 requirement has a tagged test at its cheapest
  tier or below, or names the bench procedure ([BENCH.md](BENCH.md)) or open
  TODO.md item that verifies it. **[enforced: `tools/trace.py --check`
  (CI lint job) enforces SAFE, CONTRACT, and P0 requirements, checking for a
  tagged test at or below the requirement's cheapest runnable tier (from
  Bazel lane tags in §9, plus GradleRIO `phoenixTest` and Studio node:test
  (`tsx --test`) as `fast`; higher-tier composition tags remain allowed
  alongside), or a cited bench section or open TODO.md item; known gaps are
  listed with their TODO item in `tools/trace_waivers.txt`, which only
  shrinks]** `python3 tools/trace.py --report`
  prints each requirement's tests.
- A robot repository's catalogue, its own `docs/REQUIREMENTS.md`, holds only
  its own rows, in talOS's one numbering; its tests also tag talOS's rows.
  **[enforced: its `trace_test`, `@talos//tools:trace.py --check
  --talos-catalogue` (examples/robot_repo/BUILD.bazel): a tag naming a row of
  neither catalogue, an ID in both, and its own SAFE, CONTRACT or P0 row
  without a tagged test fail; talOS's rows need no test there; with no
  catalogue of its own, only the tags are checked]** From its root, with
  talOS as the submodule `talos/`: `python3 talos/tools/trace.py --check
  --framework-catalogue talos/docs/REQUIREMENTS.md`.
- Most SAFE requirements are provable in process on a deterministic clock
  (the catalogue's last column), so the safety case rests on unit and
  component tests. e2e and soak are **composition evidence**: they do not
  re-assert a bound a lower tier proves (RULES.md 12). The soak owns what
  needs duration: restart count equals kills, nothing quarantined, nothing
  accumulates.
- Not every test needs a tag. A test of local behaviour (a parser boundary, a
  geometry identity) stands on §4. An untagged test whose author cannot name
  the consumer who would notice it break is deleted.
- RT, OPS and DEV requirements may be verified by a session measurement
  (`session_report --strict`) or a bench check. `NOT MEASURED` is never a
  pass.

## 4. What makes a test meaningful

Four checks before keeping a test. **[review]**

1. **Mutation.** Name the one-line change to production code that turns it
   red (drop `robot_enabled` from the `drive` condition; `<` for `<=` at the
   timeout; skip the generation check). If no plausible change does, the test
   proves nothing. For a new safety test, make the mutation once and watch it
   fail.
2. **Oracle strength.** Assert the observable result and its value: the
   motor's `applied_motor(...).mode == kNeutral` and `state.enabled ==
   false`, not "did not throw", "non-null", "size > 0", or a tolerance too
   wide to fail. For safety, assert the **applied** output (`applied_motor`,
   `applied_digital_output`), not the last request.
3. **One behaviour per test.** A failure names the broken behaviour without
   reading the body. The opposite fault is banned too: many tests of one
   validation path are one table-driven test.
4. **Diagnostic failure.** The message carries the inputs: node, device,
   tick or seed. Table rows are labelled (`SCOPED_TRACE`, `subTest`). A
   timing failure prints the measured value, the bound and where the bound
   comes from.

### Banned (RULES.md 12)

| Banned | Why |
|---|---|
| Wording: asserting a sentence of an error or log | wording changes are not regressions |
| Tautology: asserting what the test just set | cannot fail |
| Third-party behaviour (toml++, OpenCV, the Phoenix simulator) | upstream tests it |
| Private detail: caches, internal buffers, helper predicates | pins the implementation |
| Incidental default nobody relies on | not a behaviour |
| Wiring and forwarding: a function that passes its argument on | restates the call |
| A second test of one path | doubles cost, halves signal |
| Testing the fixture or the demo data | proves the demo, not the code |
| A skip that always skips in CI | reports green, runs nothing |

Where RULES.md 12 is read too broadly or too narrowly:

- **An identifier in an error is a contract; the sentence is not.** A bad
  parameter throws naming the key ([METHODOLOGY.md §8](METHODOLOGY.md#8-parameters)):
  assert the exception type and that the message contains the key (or topic,
  node, file). `assertRaises(Exception)` alone is too weak; matching the
  whole text is too strong.
- **A Python test of a C++ feature tests the binding, not the feature.**
  RULES.md 7 puts one implementation in C++, tested once there. The Python
  test proves marshalling, error mapping and lifetime through
  `talOS/node_api`: one case per exported symbol, plus the safety paths
  (stale target, disabled, earlier generation), because a marshalling fault
  there is a safety fault.

## 5. Regression tests

1. **Test first.** Reproduce the failure as a test at the lowest tier that
   shows it, and run it against the unfixed code. It must fail for the
   reported reason.
2. The fix commit's `Tests:` names the test and quotes the red result
   ("expects 0 allocations: 37 before the fix"). The commit is the citation
   (`git log -S'<TestName>'`); the test carries no commit hash.
3. The test's comment states the **scenario** (inputs, state, timing, wrong
   result) and the incident or CI run when there is one. It does not tell
   the history.
4. A failure seen only in e2e, soak or a field log is first reduced: find the
   mechanism, then pin the mechanism at component or integration tier.
   `PollerTest.DeadlineHoldsWhenTimerDeliveryStalls` pins a kqueue stall the
   soak found; the soak is not the regression test.
5. If the failure cannot be reproduced below e2e, the commit says so and
   TODO.md records what would make it reproducible. A passing rerun is not
   evidence.

## 6. Time and determinism

1. **No wall clock below integration.** Unit, component and contract tests
   never sleep, read `steady_clock::now` or `time.time`, or wait on a real
   timer. Nodes use `node.now()`; `Sim` owns time. **[enforced:
   `tools/lint_test_time.py` over every test source, Studio's TypeScript
   tests included (`setTimeout`, `Date.now`, `performance.now`), and the
   test helpers they include (`*_test_support`, `*_test_helpers`,
   `*_testing`, the `testing` Sim headers and module, headers under a
   `testdata` directory); a test of
   a higher tier that uses the real clock is listed with its reason and its
   number of hit lines, which may only shrink, in
   `tools/lint_test_time_allowlist.txt`]**
2. **Logic with a deadline takes its clock as a parameter**, so the policy
   (supervision deadlines, restart windows, retry intervals) is a component
   test in milliseconds and integration keeps one real spawn per mechanism.
3. **Integration tests wait for events, not durations.** Wait on a condition
   (a registry row, a log record, a child's marker line) with a deadline of
   10 s or more that only bounds a hang. The deadline is not the assertion.
   `sleep(100ms); EXPECT(...)` is banned.
4. **Ports are bound at 0** and read back. `exclusive` is for tests that own
   a host-wide resource (the whole-graph e2e tests), not for fixed ports.
   Studio's bridge accepts `--studio-http-port 0` and the launcher records
   its bound port as `http_port` in `manifest.json`. The accepted exception
   is the gateway UDP link (`--remote-port`, `--local-port`,
   `sim_gateway --port`), where both ends open mutually `connect()`ed UDP
   sockets and refuse port 0: tests reserve and release UDP ports below the
   OS ephemeral range (`20000..31999`) before the launch and report bind
   failures directly (`HardwareNode::Open()` names failed binds, and
   `//studio:drive_browser_test` names the member's failed-bind log line).
5. **Randomness is seeded and printed**, settable from the environment
   (`TALOS_SOAK_SEED`).
6. **A wall-clock bound comes from a requirement.** A perf test or timed e2e
   assertion states, beside the constant, the requirement ID, the number and
   its derivation. Several current bounds (timer lateness, state cadence,
   target age, the simulated request gap) have no end-to-end budget behind
   them (TODO.md SPEC-4). **A bound is never widened to make a run pass**; the requirement
   changes first, in its own commit, with the reason.
7. **Timed tests check their host.** Before judging, a perf or timed e2e test
   verifies its preconditions: realtime granted (`talos: realtime scheduling
   incomplete` fails the macOS sim tests), the host did not sleep, and the
   graph's CPU demand fits the cores. A test that cannot hold its bound on a
   host fails as unqualified, distinctly from a product failure
   (`//talOS/bridge:run_timing_test`,
   `//bench/main_processor:update_p99_perf_test` and
   `//talOS/events:log_kill_test` — each using the shared
   `StallMeter` helper in `//talOS/process:host_qualification` — record the
   gtest property `host_unqualified="true"` and `[HOST_UNQUALIFIED]` in their
   failure message). The macOS sanitizer runner
   fails that gate before the product is judged, so every test depending on
   the helper carries `no_macos_sanitizer` (its own unit test,
   `//talOS/process:host_qualification_test`, excepted); the Linux sanitizer
   legs and the per-push macOS job still run them. Only a test depends on
   the helper, and directly. **[enforced: `tools/check_testing_rules.py` (CI
   lint job and `tools/prepush.sh` via `tools/source_lints.sh`) requires
   every `perf`-tagged C++ target to depend unconditionally on
   `//talOS/process:host_qualification`, use `StallMeter`, and record
   `host_unqualified` and `[HOST_UNQUALIFIED]` (and any non-C++ `perf` target
   to record `[HOST_UNQUALIFIED]`); requires every test naming the helper or
   its header `host_qualification.h` in any attribute, however the label is
   spelled (`@//`, `@@//`, `@talos//`) and through constants loaded from a
   `.bzl` or `.scl`, to carry `no_macos_sanitizer`; refuses any other rule
   naming it (only the lint's `KNOWN_TEST_RULES` count as tests, not every
   `*_test` macro) and any `.bzl` or `.scl` file naming it, `third_party/`
   included; requires the helper's Bazel visibility to be an explicit list
   of `__pkg__` entries outside `third_party/`, so Bazel refuses a
   dependent in any other package and a new one is an edit to
   `talOS/process/BUILD`; and, in those packages and `talOS/process`,
   refuses a rule with an attribute it cannot resolve statically. Review
   only: what a macro called in one of those packages does inside (a label
   its `.bzl` assembles from pieces), the header reached through a value
   the lint cannot resolve from a package outside the list (a source file
   is not covered by the helper's visibility), and timed integration/e2e
   host preconditions]**
   The bench soak
   ([`bench/main_processor/simulation`](../bench/main_processor/simulation/README.md))
   qualifies its host per span instead. Its host probe, a harness thread,
   wakes every 1 ms (in the time-constraint band on macOS, at the default
   class on Linux), and frozen time is where the probe stalled and no graph
   member recorded anything. A span over its bound (an owner's request gap,
   a resume) that is within the bound once the frozen time inside it is
   taken out fails the run as `[HOST_UNQUALIFIED]`, once every other check
   has passed; any other span over its bound is a product failure, and an
   unqualified probe excuses nothing. The label says only that the probe
   and the whole graph stopped together for that time. It does not separate
   a host freeze from a product defect that exhausts the host itself (a leak
   driving the machine into paging, realtime loops overrunning a 3-vCPU VM
   where the probe shares their band, a restart storm saturating every
   core): those stall both and carry the same label. So a
   `[HOST_UNQUALIFIED]` run is red, and treating one as green would need a
   third witness for each frozen span: the graph processes' CPU time did not
   advance across it, and free memory was not low. It is per span rather
   than a whole-run stall meter because the hosted macOS VM freezes the
   whole graph several times in most runs, so a whole-run gate would discard
   nearly every night's gap evidence. **[enforced:
   `//bench/main_processor/simulation:host_freezes_test` (frozen time is
   the probe's stalls intersected with the graph's silences, the residual
   judged against the bound, an unqualified probe excusing nothing); that
   the soak judges each span through it remains review]**
8. **Statistics over single samples.** A lateness or gap assertion uses the
   quantity the requirement names (the maximum inside a window, or a
   percentile over at least 50 samples), as
   `PollerTest.PeriodicDeadlinesWakeOnTimeWithEpollPwait2` does.

## 7. The node test matrix

Every node gets a `Sim`/`SimHardware` (C++) or `talos.testing` (Python) test
file with these cases, under these names (Python: `test_<snake_case>`).
`bazel run //tools:check_node_matrix -- [PATH...]` reports each node test's
cases as present, n/a, parity (below) or missing and fails on a missing one. **[enforced:
the CI lint job and `tools/prepush.sh` run it (`tools/source_lints.sh`) with `--baseline tools/check_node_matrix_baseline.txt`,
a list of known-missing cases that only shrinks and is empty today]**

| # | Case | Arrange | Expect |
|---|---|---|---|
| 1 | `DrivesAtALiveLane` | enabled, teleop, fresh target | the right mode and demand on each actuator; `state` reflects it |
| 2 | `DisabledRobotGoesNeutral` | `hw.enable(false)` | every applied output neutral; `state.enabled == false`; `state` still published |
| 3 | `StaleLaneGoesNeutral` | stop publishing; step past `command_timeout_us` | neutral within one period after the timeout |
| 4 | `ReleasedLaneGoesNeutral` | `ReleaseTarget` / `sim.release_target` | neutral (or the next lane in priority) on the next tick |
| 5 | `NeverSentGoesNeutral` | no target | neutral; no exception |
| 6 | `DriverStationLossGoesNeutral` | `hw.stop_driver_station()` | neutral once the Driver Station view is stale |
| 7 | `DisconnectedFeedbackGoesNeutral` | `hw.set_connected(node, dev, false)`, with another motor or CAN sensor in the test config still valid (losing every one is the gateway's fault, which would neutralize the node without its own gate) | neutral while `robot_enabled` stays true; validity flag cleared |
| 8 | `NonFiniteDemandGoesNeutral` | NaN or infinity in the target | neutral; no NaN in `state` |
| 9 | `BadParameterFailsConstruction` | each required parameter missing or out of range (a table) | the constructor throws; the message contains the key |
| 10 | `OtherModesLaneIsIgnored` | a live lane of another mode's source (autonomous lane in teleop, and the reverse) | neutral, or the current mode's lane |
| 11 | `EarlierGenerationTargetIsIgnored` | a target stamped with the previous generation (`PublishTarget(..., before)` / `sim.publish_target(..., mode_since_us=before)`) landing in the same drain as the re-enabling packet | neutral |
| 12 | `UpdateDoesNotAllocate` (C++) | `AllocationProbe` over steady-state ticks | 0 |

Required cases by role:

| Role | Cases |
|---|---|
| actuator node (owns a motor, DIO or PWM) | 1 to 12 |
| producer (`TargetLane` writer: `teleop`, a robot's driver or autonomous node) | 1 as `SendsAtALiveInput`; 2 and 6 as `DisabledRobotReleasesItsLanes` and `DriverStationLossReleasesItsLanes`; 9; 11 as `NewGenerationDisarms`; 12 |
| observer (the bench `gyro`, a camera node, an estimator) | 1 as `PublishesFromALiveInput`; 3 as `StaleInputClearsValidity` (`state` still published, validity cleared, when its input is stale); 9; 12 |

The lint checks the node packages under `examples`, `bench`, and
`tools/scaffold_testdata` and every package their configs' manifests launch. It
takes the role from the package's sources (a `Motor`, `DigitalOutput`,
`PwmOutput` or a `talos::mechanisms` block owning a motor: actuator; else a
`TargetLane`, `OperatorArming` or `detail::TargetAccess`: producer; else
observer). A
`// matrix: role <role> (reason)` comment overrides it, never away from
actuator; a Python package that only wraps C++ nodes (`talos.cpp_node`) is
checked in its C++ package. A package whose node rules all set
`testonly = True` is a test fixture, such as the bundle test's
`bench/main_processor/bundle_testdata`: no robot's bundle can carry it
(Bazel refuses a target that is not testonly depending on one, and
`deploy.sh install` refuses a testonly bundle outside a Bazel test,
[DEPLOYMENT.md](DEPLOYMENT.md#on-the-main-processor)), so the lint skips it
with a `[fixture]` row.

A node implemented in both languages (a C++ class and a Python class, not a
`talos.cpp_node` wrapper) carries the full matrix in its C++ test. Its
Python test runs one scenario through `talos.parity` against both
(REQ-CONTRACT-14) and claims each case it covers with
`# matrix: parity <case> <C++ test file> "<step>"[, "<step>"]` instead of
repeating the test. The run compares the newest message of each listed
topic byte for byte, and each listed output requested and applied, at every
tick of every step (each boundary of the node's period on the Sim clock,
one simulated instant on both sides) and at each step's end, so a
divergence that converges again within a step still fails. The lint accepts a claim only when the file calls
`assert_same_behaviour` outside a skipped test (no skip decorator on the
test or its class, no `skipTest` in it), the C++ file has that case as a
test, and every named step is a step of the scenario that call is given
(a list literal, or the list a name is assigned where Python resolves it
from the call: the calling function, an enclosing one, the module); a call
whose scenario is built otherwise counts no steps. Whether a named
step exercises its case the lint cannot check: that is a review item
**[review]**. The scenario includes a Driver Station mode change (teleop, disabled, autonomous, teleop) with targets
stamped under each earlier generation. Cases 9 and 12 cannot be claimed (a
parity run compares no construction and no allocation), so construction
and anything only the Python node does keep their own Python tests.
`bench/main_processor/motor/node_py_test.py` is the repository's sole
dual-language robot-node parity pair (other dual-language Python nodes wrap
their C++ implementations via `talos.cpp_node` under RULES.md 7), alongside
`//talOS/python:differential_parity_test` which exercises `talos.parity`
across framework fixtures; the
[node development guide](NODE_DEVELOPMENT_GUIDE.md#testing) gives the API.

A case that does not apply is a comment in the test file naming why:
`// matrix: n/a 7 (no feedback device)`. Case 12 does not apply to:

- a Python node: a Python tick allocates in the interpreter;
- any build under a sanitizer: `AllocationProbe` counts nothing there,
  because the sanitizer's allocator bypasses `malloc_logger` and cannot sit
  beside a replaced glibc `malloc`; those cases skip and plain builds run
  them.

For a node without the opt-out, the neutral half of cases 2 to 6, 10 and
11 is the devices flush's, so it cannot fail from the node's code: the
flush sends every output neutral while `robot_enabled(node)` is false
(REQ-SAFE-02) and in any tick in which none of the node's `talos::Target`s
returned a target (REQ-SAFE-41), and a stale, released, earlier-generation
or other mode's lane makes `Target::get` return null. `talOS/devices`
proves both (`devices_test.cc`, `target_test.cc`), so those cases carry no
REQ-SAFE-02, REQ-SAFE-07 or REQ-SAFE-09 tag for their neutral assertion.
The node's falsifiable evidence is case 1, that it drives through its
`Target` (a node that takes its demand from a plain subscription or a
joystick fails it: it never drives), the current mode's lane driving it in
case 10, and what each case asserts about its published `state`
(REQ-CONTRACT-25). A node that calls `talos::AllowUntargetedOutputs` is
held by the flush only while disabled (case 2, `robot_enabled`), so for it
cases 3 to 6, 10 and 11 are its own safety evidence and must assert the
applied outputs.

Publish targets with `talos::testing::PublishTarget` / `sim.publish_target`,
with `hw.enable()` and a teleop-enabled Driver Station
(`hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop))` /
`hw.set_driver_station(enabled=True, teleop=True)`). They stamp the mode
generation of the newest Driver Station packet
(`DriverStationGeneration(sim)` / `sim.driver_station_generation`), as a
producer that has drained it would.

`bazel run //tools:new_subsystem` generates the matrix skeleton; its golden
packages (`tools/scaffold_testdata/*`) are the reference, checked by
`new_subsystem_test` **[enforced]**, and every one has its whole matrix
(`check_node_matrix_test` **[enforced]**). What it writes into a robot
repository builds and passes `bazel test //...` there, with and without
target coverage required (`tools/check_robot_repo_scaffold.sh`, in a copy
of `examples/robot_repo`), and in the repository
`bazel run //tools:new_robot -- <name> --standalone DIR` makes of that
fixture, which also fails when the fixture has a tracked file
`new_robot`'s template does not place, and whose packages load with talOS
held at `talos/` as its README's submodule would be **[enforced: CI's robot-repo job and
`tools/prepush.sh`]**.

## 8. Flakes

A flake is a defect: in the product, in the test, or in the assumption that
the host can run it. It is never noise.

1. **No retries.** No `flaky = True`, no `--flaky_test_attempts`, no
   rerunning a job until it is green. A rerun is allowed only for a host
   failure the log shows (runner lost, download failed). **[enforced:
   `tools/lint_test_time.py` for `flaky = True` and `--flaky_test_attempts`;
   review for reruns]**
2. **Diagnose from the artifact.** The bench `soak_test`
   writes its session directory to Bazel's undeclared test outputs
   (`TEST_UNDECLARED_OUTPUTS_DIR`), `//studio:drive_browser_test` preserves
   its session's logs, a screenshot and the failing elements when a check
   fails, and every other `e2e` test (`talOS/build/sim_check.py` for every
   `talos_sim_test` and the sim tests calling `sim_check.check` or
   `sim_check.preserve_failure_artifacts`, plus
   `examples/robot_repo/bundle_install_test.py` and
   `examples/robot_repo/studio_test.py`) preserves `launch.log` and its
   session/log directories under `TEST_UNDECLARED_OUTPUTS_DIR` on failure
   **[enforced: `tools/check_testing_rules.py` (CI lint job and
   `tools/prepush.sh` via `tools/source_lints.sh`) verifies that every
   `e2e`- or `soak`-tagged target and every `talos_sim_test` preserves
   failure artifacts under `TEST_UNDECLARED_OUTPUTS_DIR` directly or through
   `sim_check.check` / `sim_check.preserve_failure_artifacts`]**. A flake is
   closed by a named mechanism and a test that pins it (§5), not by a green
   rerun.
3. **Quarantine is explicit and expires.** A test that fails without a
   product change and cannot be fixed the same day gets the tags
   `["manual", "quarantine"]` (so `bazel test //...` skips it) and a TODO.md
   entry with the failure signature, the run, the suspected mechanism, and a
   date at most **14 days** out. On that date it is fixed or deleted. A
   quarantined test that guards a SAFE requirement leaves that requirement
   unverified until it returns.
   **[enforced: `tools/trace.py --check` finds the TODO.md item by the
   target's label and takes its latest date as the expiry]**
4. **Never widen a bound a requirement states** (the owner timeout, the
   stall floor). If the bound cannot hold on a
   host, the host is unqualified for that test (§6.7).
5. **A sanitizer changes time, not truth.** A test that fails only under a
   sanitizer by timeout either has a wall-clock wait (wrong tier) or needs
   `no_asan`/`no_tsan`/`no_macos_sanitizer`/`no_macos_tsan` with the reason
   on the same line, the narrowest that holds (`no_macos_tsan` when only
   GitHub's hosted macOS runner under TSan fails it).
   A host-gated test carries `no_macos_sanitizer` by rule (§6.7). Eight
   session-launching tests outside `talOS/launcher`
   ([INSTALL.md](INSTALL.md#verify) lists them) predate `no_macos_tsan` and
   carry `no_macos_sanitizer` on a TSan-only reason, wider than this asks,
   until a macOS ASan run of each is recorded (TODO.md CI-17).

## 9. Lanes and CI

A **lane** is a set of tests run together at one cost. Lanes, by tier:

| Lane | Tiers | Budget per target |
|---|---|---|
| fast | unit, component, contract, bounded fuzz | 5 s |
| heavy | CPU-bound deterministic component or contract (calibration, render-and-detect) | 120 s |
| integration | integration | 30 s |
| e2e | e2e, `exclusive` | 180 s |
| perf | perf, `exclusive` | 60 s |
| soak | soak, `manual` | set by `TALOS_SOAK_SECONDS` |

A target's lane is its tag: `heavy`, `integration`, `e2e` or `perf`. An
untagged test is in the fast lane, so a new test lands there unless its rule
says otherwise; the soak is `manual`. Choose the tag from what the test does:
waits on real time with real processes (integration), runs a whole robot graph
through the launcher (e2e), CPU-bound calibration or render-and-detect
(heavy), measures timing (perf). Other tags only exclude a target from a
configuration (`manual`, `no_asan`, `no_tsan`, `no_macos_sanitizer`,
`no_macos_tsan`),
serialize it (`exclusive`) or run it unsandboxed (`local`).

Each lane has a config in [`talos.bazelrc`](../talos.bazelrc), which talOS's
`.bazelrc` and a robot repository's import: `bazel test --config=fast //...` is the
everyday loop at default `-O3`, and `bazel test --config=dev //...` runs the
same fast lane with `-O1` for faster C++ edit-compile-test iteration (it uses
separate analysis and action cache keys from the default `-O3` build, so
alternating between `--config=dev` and default `-O3` builds or `tools/tidy.sh`
discards and rebuilds Bazel's analysis cache); `--config=heavy`,
`--config=integration`, `--config=e2e` and `--config=perf` run one lane, and
`--config=no_e2e` every lane but e2e.
`bazel test //...` runs every lane but the soak; it is what runs before a
push ([DEVELOPMENT.md §5](DEVELOPMENT.md#5-verification-ladder)).
End-to-end simulation tests run on the real clock (`sim_gateway`, the launcher
and each node process use host time; talOS does not maintain a discrete-event
lockstep multi-process simulator), so scripted e2e runs take their wall-clock
duration; `--config=fast` excludes `e2e` (along with `heavy`, `integration` and
`perf`) so everyday iteration stays fast while deterministic node and mechanism
logic runs on `Sim`'s virtual clock.
Bazel keeps only the last `--test_tag_filters`, so a lane is combined with a
sanitizer in one filter, not two configs:
`bazel test --config=asan --test_tag_filters=-no_asan,-heavy,-integration,-e2e,-perf //...`.

A target that takes more than 5 s states why in a comment on its BUILD
rule: what it waits for in real time and its lane. `python3
tools/slow_tests.py --threshold 5` lists, slowest first, every test action in
`bazel-testlogs` (the last result of each, cached or not, timed to the
millisecond) over the threshold; `--bep FILE` reads one invocation's
`--build_event_json_file` instead, and no test result at all is an error.
With `--check` it exits 1 when an action exceeds its lane's budget above
(lane tags from `--lanes FILE`, the `--bep` file, or `bazel query`, where a
failed query or one finding no lane-tagged test is an error).
**[enforced: the Linux job, after the suite, for every lane (fast, heavy,
integration, e2e and perf)]**

CI policy:

- CI runs on pushes to `main`, `hardening/**` and `feature/**` and on pull
  requests to `main`, so a work branch uses one of those prefixes. A pull
  request is not required.
- Linux carries the full per-push gate: build, suite, sanitizers, lint.
- CI jobs select lanes by the configs above: Linux runs `//...` plain and under `--config=asan` and
  `--config=tsan` (including the pure-C++ full-graph simulation test
  `//bench/main_processor/simulation:cpp_full_graph_sim_test`); hosted macOS runs
  only the build and `--config=no_e2e` on each push; macOS sanitizers and the
  multi-seed Linux and macOS soaks (seeds `0`, `1`, `2`) run nightly. Both
  nightly macOS sanitizer legs leave out `no_macos_sanitizer`. The TSan leg
  also leaves out `no_macos_tsan` (tests GitHub's hosted macOS runner cannot
  hold under TSan only, which the ASan leg runs) and the e2e lane: under
  TSan on the hosted runner a full-graph session cannot hold real time
  (Driver Station gaps reached 283 ms, above `command_timeout_us`), the
  reason the per-push macOS job runs `--config=no_e2e`; Linux TSan runs it.
- The Linux suite sets `TALOS_REQUIRE_NETNS=1` and
  `TALOS_REQUIRE_BROWSER=1`, so a test that would skip for want of a
  network namespace or a browser fails there instead.
- A companion `workflow_run` workflow
  ([`.github/workflows/retry-unacquired.yaml`](../.github/workflows/retry-unacquired.yaml),
  `tools/retry_unacquired.py`) automatically runs `gh run rerun --failed` on
  `Continuous Integration` and `Nightly` only for the host-failure case
  [DEVELOPMENT.md §6](DEVELOPMENT.md#6-push-and-done) permits: `run_attempt < 3`,
  the run is still the newest for its workflow and branch/PR at that attempt,
  every non-passing job (besides `CI gate`) never acquired a hosted runner
  (0 steps, no runner, and the `"not acquired by Runner"` check-run annotation),
  and real failures or cancellations are refused. Automatic reruns appear as
  attempt 2 or 3 in the run's GitHub Actions attempt list.

What each job runs, and on which trigger, is in
[`.github/workflows/`](../.github/workflows/); this file does not restate it.

A workstation run misses what only CI's conditions expose: a clean checkout
with no untracked or uncommitted file, every tracked file read-only (a test
that copies a source with its mode and then writes the copy fails there;
copy contents, `shutil.copyfile`), test results never cached from an
earlier run, and no host package headers: Bazel's autodetected toolchain
searches `/usr/include`, so an include that no declared dependency provides
compiles against a workstation's installed package and fails in CI
(`tools/check_host_includes.py`, which CI's Linux job runs after its
build, reads the build's `.d` files for it).
`tools/prepush.sh`, the pre-push rung
([DEVELOPMENT.md §5](DEVELOPMENT.md#5-verification-ladder)), reproduces
them. CI's source lints (test time, testing rules (`perf` host qualification,
`no_macos_sanitizer` on host-gated tests and `e2e`/`soak` failure
artifacts), links, requirement trace, node test
matrix, METHODOLOGY.md §13's `bazel_dep` table, `layers-src`
(`tools/check_layers.py --source-only`), and the RULES.md 4
commissioning check against the diff base) are
one script, `tools/source_lints.sh`, which CI's lint job and
prepush's `source-lints` step both run. One doc check needs the compiler
and so runs in the suite instead: `//tools:check_data_flow_sizes_test`
(`tools/check_data_flow_sizes.py`) fails unless every marked number in
[DATA_FLOW.md](DATA_FLOW.md) equals the size `//tools:data_flow_sizes`
prints from the defining headers (RULES.md 9). CI's sanitizer jobs are
`tools/sanitizer_lane.sh asan|tsan`, which `tools/prepush.sh --full` also
runs. Prepush also runs CI's clang-format and clang-tidy checks
(`tools/format.sh`, `tools/tidy.sh`, which says when this host cannot run
it), CI's RoboRIO-in-the-loop check, and under `--full`
a short soak seed. The main clang-tidy pass covers what Bazel builds, the
sources and headers in its `compile_commands.json`. The RoboRIO program's own
sources under `controller_processor/rio/src` are built by Gradle with compiler
warnings (`-Wall -Wextra -pedantic -Werror -Wno-unused-parameter` for the
RoboRIO and the Linux and macOS desktop builds, macOS adding
`-Wno-unknown-warning-option -Wno-character-conversion`; `/W3 /WX` on Windows),
and the CI `rio-adapter` job also runs `tools/run_rio_clang_tidy.py`
against GradleRIO's `setupCompileCommands` desktop database over
`controller_processor/rio/src/main/cpp` and `src/main/include`, failing on
any clang-tidy finding or setup, tool, or parse error. When each runs,
and the more-than-20-commits rule for
`--full`, are in [DEVELOPMENT.md §5](DEVELOPMENT.md#5-verification-ladder).

No CI builds a robot repository that consumes talOS against a talOS change
while that repository has no CI of its own. The check runs on the
developer's machine: `tools/check_robot_repository.sh <path>` builds and
tests a copy of the repository's committed tree with
`--override_module=talos=<this checkout>`, and `tools/prepush.sh` runs it
when `TALOS_ROBOT_REPOSITORY` names that checkout.

## 10. Running tests locally

Which tests to run before a commit or a push is the
[verification ladder](DEVELOPMENT.md#5-verification-ladder). Two more:

| When | Command |
|---|---|
| timing work | the perf or e2e target on an idle host; on macOS under `caffeinate -s` |
| a suspected flake | `bazel test --runs_per_test=50 //pkg:target`, before and after the fix |
