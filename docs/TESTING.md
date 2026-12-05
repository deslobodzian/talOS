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
| The shared-memory ring's slot hand-off and torn-read guard | component, writer and reader threads on one `RTMSQueue` (`//talOS/rtms:ring_handoff_test`, `:ring_lap_test`) | the thread sanitizer tracks memory by address, and two queues in one process map a segment at two addresses, so it judges the ring only on one mapping. Both targets run under ThreadSanitizer: `:ring_handoff_test` checks that every reader receives every published message intact with the hand-off free of data races (it does not prove a publication is ordered after its slot's fill: the slot words are relaxed atomics, which the sanitizer does not report, and x86 orders the stores anyway), and `:ring_lap_test` proves the atomic-word seqlock ([RTMS](../talOS/rtms/README.md)) has no data races under concurrent lapping or `DROP_NEWEST` reuse while checking every accepted message's words and time |

## 3. Requirements and traceability

A test that guards a requirement carries its ID in a comment on the line
above it: `// REQ-SAFE-09` (C++), `# REQ-SAFE-09` (Python),
`// REQ-SAFE-09` (TypeScript). The `REQ-` prefix keeps catalogue IDs apart
from TODO.md item IDs (`REQ-RT-05` is not `RT-5`). The catalogue never lists
test names; the tags are the link. A tag line starts with its first ID
(`// REQ-SAFE-01, REQ-SAFE-02: why` tags both); an ID later in a sentence is
prose, not a tag. A tag counts only when it is attached to a test case: in
the comment block directly above it, with no blank line between (several
tags may stack), or in a line of a Python test's own docstring. The case is
one that runs: a gtest `TEST`, `TEST_F`, `TEST_P` or `TYPED_TEST`, or a
fixture class one of them uses; a `test*` method of a Python
`unittest.TestCase` class, or that class (above its decorators), as unittest
collects them (not a module-level or nested function, nor a method of a class
no TestCase inherits); or a TypeScript `test(`, `it(` or `describe(`. A
disabled, skipped or compiled-out one holds none: `DISABLED_`, a
`GTEST_SKIP()` that is a statement of the body or its fixture's `SetUp` /
`SetUpTestSuite` / `SetUpTestCase` itself (outside any block, condition or
preprocessor branch; same-file fixture inheritance included), an `#if` branch a
literal `0`, `false` or `1` rules out (a platform guard such as `#ifdef
__linux__` compiles on some CI host and counts); a unittest `skip` or
`expectedFailure`, or a `skipIf`, `skipUnless` or `pytest.mark.skipif` on a
literal condition that skips, under any import alias, on the method, its class
or a base class, and a `self.skipTest(`, `pytest.skip(` or `raise SkipTest`
that is a statement of the method or its class's `setUp` / `setUpClass` itself
(a `with` block's included); `.skip`, `.todo`, an `x` prefix, a `skip` or
`todo` option of a literal true value, an unconditional node:test
`<ctx>.skip()` statement in the callback body, a call inside a disabled suite
(`describe.skip(`, `.skipIf(...)(`), an `if` branch a literal rules out
(`if (false)`), or a short-circuit guard a literal rules out
(`false && test(...)`, `true || test(...)`); and options the tool cannot read
(a spread, a variable) fail closed. Comments and string literals, raw strings
included, are no code. A case whose skip is decided at run time (one of those
skips under a condition, a loop or a preprocessor branch, or a skip condition,
option, enclosing `if` or short-circuit `&&`/`||` guard that is no literal; a
`sys.platform` guard counts as running) holds its tags:
`tools/trace.py --report` marks each such tag, and each row whose every tagged
case is one, and a SAFE, CONTRACT or P0 row whose every tagged case is one
counts as untested. A skip in a helper function, a C++ macro alias for
`GTEST_SKIP`, and an early return are outside what it reads (review). A file
header, a helper, a note between tests or inside a test's
body is not a tag of any test. **[enforced: `tools/trace.py --check`, which
names why a tag above a case that never runs does not count; the tags it
counts today though no case holds them are listed in
`tools/trace_unattached.txt`, which only shrinks: with `--base <rev>`, which
CI's lint job and `tools/prepush.sh` pass through `tools/source_lints.sh`, a
line absent from the list at the merge base with `<rev>` or a count raised
since fails (a renamed file's line moves at its count or lower; a merge base
that lacks the list holds an empty one, so any line introduced fails)]**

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
   `testdata` directory), for sleeps (`sleep_for`, `sleep_until`,
   `usleep`, `nanosleep`, any `sleep(` call, `asyncio.sleep` included, a
   `poll`, `ppoll` or `select` on no descriptor with a nonzero timeout,
   `select.select([], [], [], t)`, `threading.Timer`, a
   `RealtimeEventLoop`'s `run_for`, judged by the nearest declaration of
   the loop's name or of the accessor returning it, through a smart
   pointer or an `auto` initializer too, so a `SimulatedEventLoop`'s is
   none) and clock reads
   (`steady_clock`, `system_clock` and `high_resolution_clock::now`,
   `clock_gettime`, `gettimeofday`, `timespec_get`, `Poller::now`, Python
   `time.time`,
   `time.monotonic`, `time.clock_gettime`, `time.perf_counter`,
   `time.process_time` and their `_ns` forms); a test of
   a higher tier that uses the real clock is listed with its reason and its
   number of hit lines, which may only shrink, in
   `tools/lint_test_time_allowlist.txt`; the reason starts with the test's
   lane (`integration:`), which must be the cheapest lane among the tags of
   the Bazel test rules that run the file (list it, or depend on a library
   that lists it), and a `fast:` line is a fast-lane breach still open
   unless its reason shows nothing waits a duration on it (a
   `setTimeout(0)` turn, a clock read that is itself the test's subject). A
   claim no rule the lint can read runs fails: list the file literally in
   its rule's `srcs` (the lint also reads the BUILD file's own names, `+`,
   `select()`, `glob()` and comprehensions; a name loaded from a `.bzl`
   file, or a test macro whose name does not end `_test`, it cannot), and
   one it cannot follow (a binary that builds a helper) is printed as an
   `unverified lane claim` and counted. A test outside Bazel names its
   build instead of a lane: `gradle:` for a GradleRIO test under a
   `build.gradle`'s `src/test/`, `script:` for a program a CI workflow runs
   that no Bazel test owns; each is checked against where the file is, so
   a Bazel test cannot take one. Hits a
   widened pattern found are a `baseline:` section of that file, observed
   and not yet reviewed, and closed: `tools/lint_test_time_frozen.txt`
   holds its keys and exact counts, so a new hit cannot join it, a key
   whose baseline line is gone fails until it is deleted, a lowered
   line fails until its frozen count is lowered with it, and under
   `--base` (CI and prepush) each frozen count is held to the merge base so
   one commit cannot raise both files together. The lint does not see a timed wait on a
   descriptor, a condition variable or a future (`poll`/`select`/
   `epoll_wait` on a descriptor, `wait_for`, `wait_until`,
   `Event.wait(t)`), a timeout argument (`subprocess`'s `timeout=`,
   `settimeout`), `alarm`, or a `sleep` in a shell script a test writes or
   runs: in this tree these are mostly bounds on a hang (item 3), and
   telling one from a wait an assertion depends on is review]**
2. **Logic with a deadline takes its clock as a parameter**, so the policy
   (supervision deadlines, restart windows, retry intervals) is a component
   test in milliseconds and integration keeps one real spawn per mechanism.
3. **Integration tests wait for events, not durations.** Wait on a condition
   (a registry row, a log record, a child's marker line) with a deadline of
   10 s or more that only bounds a hang. The deadline is not the assertion.
   `sleep(100ms); EXPECT(...)` is banned.
4. **Ports are bound at 0** and read back. `exclusive` is for tests that own
   a host-wide resource (the whole-graph e2e tests), not for fixed ports.
   `studio_bridge` takes its HTTP port as its second positional argument
   (0 included) and prints the port it bound (`listening <port>`); the
   launcher's `--studio-http-port 0` passes 0 to the bridge it starts and
   records the bound port as `http_port` in `manifest.json`. The accepted
   exception
   is the gateway UDP link (`--remote-port`, `--local-port`,
   `sim_gateway --port`), where both ends open mutually `connect()`ed UDP
   sockets and refuse port 0: tests reserve and release UDP ports below the
   OS ephemeral range (`20000..31999`) before the launch and report bind
   failures directly (`HardwareNode::Open()` names failed binds, and
   `//studio:drive_browser_test` names the member's failed-bind log line).
   They pick them from a random start (`talOS/build/udp_ports.py`,
   `talOS/launcher/testdata/udp_ports.h`), never from the process id: under
   Bazel's Linux sandbox every test run has its own PID namespace, where
   concurrent runs see the same small pid, while the network namespace (and
   `/dev/shm`) is the host's. A name in `/dev/shm` goes through
   `ShmObjectName`, which `TEST_TMPDIR` makes per run.
   The parent's pid, a thread id, the process group and the session id
   repeat the same way, so a test computes no number (a port, a seed, an
   offset) from any of them: it uses one as text, in a signal or in a
   comparison. **[enforced: `tools/check_testing_rules.py` refuses
   arithmetic on a pid (`getpid()`, `getppid()`, a thread id, `getpgrp()`,
   `getpgid()`, `getsid()`, shell `$$`, `$BASHPID`, `$PPID`, under any
   alias, through a variable or a function of the same file that returns
   one), a pid handed to a byte-order, seeding or division call or used as
   an address's port, a pid function passed as a value, and a read of
   `/proc/self/stat`, `/proc/self/status` or the `/proc/self` link; a line
   computing with a pid for another reason is listed with that reason in
   `tools/pid_arithmetic_exemptions.txt`; a pid that reaches a number
   through another call or another file is review]** A name built from a
   pid collides the same way once it leaves the run's `TEST_TMPDIR`: a
   test does not set `TALOS_SHM_NAMESPACE` from one (`TEST_TMPDIR` already
   isolates the run) nor name a path in `/tmp` or `/dev/shm` after one,
   except in a function that names `TEST_TMPDIR`, as the fallback for a
   run outside Bazel. **[enforced: `tools/check_testing_rules.py`
   refuses such a name (Python, C-family and shell; through variables,
   helpers returning a pid and constants naming the directory or the
   variable, of the same file); a name built through another file is
   review]**
5. **Randomness is seeded and printed**, settable from the environment
   (`TALOS_SOAK_SEED`).
6. **A wall-clock bound comes from a requirement.** A perf test or timed e2e
   assertion states, beside the constant, the requirement ID, the number and
   its derivation. Adopted engineering budgets (`REQ-RT-07` 10 % `update()` p99,
   `REQ-RT-14` 30 ms simulated `RESTARTED_GAP_MS`, `REQ-RT-15` 4–6 ms
   `/hw/state` median and 25 ms target age) sit beside the manifest-derived
   cadence and timeout bounds. **A bound is never widened to make a run pass**; the requirement
   changes first, in its own commit, with the reason.
7. **Timed tests check their host.** Before judging, a perf or timed e2e test
   verifies its preconditions: realtime granted (`talos: realtime scheduling
   incomplete` fails the macOS sim tests), the host did not sleep, and the
   graph's CPU demand fits the cores. A test that cannot hold its bound on a
   host fails as unqualified, distinctly from a product failure
   (`//talOS/bridge:run_timing_test` and
   `//bench/main_processor:update_p99_perf_test` — both using the shared
   `StallMeter` helper in `//talOS/process:host_qualification` — record the
   gtest property `host_unqualified="true"` and `[HOST_UNQUALIFIED]` in their
   failure message). **[enforced: `tools/check_testing_rules.py` (CI lint job
   and `tools/prepush.sh` via `tools/source_lints.sh`) requires every
   `perf`-tagged C++ target to depend unconditionally on
   `//talOS/process:host_qualification`, use `StallMeter`, and record
   `host_unqualified` and `[HOST_UNQUALIFIED]` (and any non-C++ `perf` target
   to record `[HOST_UNQUALIFIED]`); timed integration/e2e host preconditions
   remain review]**
   The bench soak
   ([`bench/main_processor/simulation`](../bench/main_processor/simulation/README.md))
   qualifies its host per span instead. Frozen time is where its host
   probe, a harness thread, stalled and no graph member recorded anything. A span over its bound (an owner's request gap,
   a resume) that is within the bound once the frozen time inside it is
   taken out fails the run as `[HOST_UNQUALIFIED]`, once every other check
   has passed; any other span over its bound is a product failure, and an
   unqualified probe excuses nothing. The label says only that the probe
   and the whole graph stopped together for that time. It does not separate
   a host freeze from a product defect that exhausts the host itself (a leak
   driving the machine into paging, realtime loops overrunning a 3-vCPU VM
   where the probe shares their band, a restart storm saturating every
   core): those stall both and carry the same label. Nor does it separate
   a freeze from an owner's own handler overrunning through one: the event
   log records when a handler starts and not when it returns, so a hung
   owner's next tick, started late, reads as a frozen owner's. So a
   `[HOST_UNQUALIFIED]` run is red, and treating one as green would need a
   third witness for each frozen span: the graph processes' CPU time did not
   advance across it, free memory was not low, and the owner's handler had
   returned before the freeze. It is per span rather
   than a whole-run stall meter because the hosted macOS VM freezes the
   whole graph several times in most runs, so a whole-run gate would discard
   nearly every night's gap evidence. **[enforced:
   `//talOS/launcher:host_stalls_test` (frozen time is the probe's stalls
   intersected with the graph's silences, the residual judged against the
   bound, an unqualified probe excusing nothing, and the overrun through a
   freeze pinned as host-explained) and `//talOS/launcher:host_probe_test`
   (the probe's stalls and qualification); that the soak judges each span
   through them remains review]**
8. **Statistics over single samples.** A lateness or gap assertion uses the
   quantity the requirement names (the maximum inside a window, or a
   percentile over at least 50 samples), as
   `PollerTest.PeriodicDeadlinesWakeOnTimeWithEpollPwait2` does.

## 7. The node test matrix

Every node gets a `Sim`/`SimHardware` (C++) or `talos.testing` (Python) test
file with these cases, under these names (Python: `test_<snake_case>`).
`bazel run //tools:check_node_matrix -- [PATH...]` reports each node test's
cases as present, may skip (case 12, below), n/a, parity (below) or missing
and fails on a missing one. **[enforced:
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

The lint checks the node packages under `examples`,
`tools/scaffold_testdata` and every in-tree robot's root (a tracked
top-level directory other than `talOS` holding
`main_processor/configuration/robot.toml`, as `new_robot` writes it: `bench`
and any robot it generated), and every package their configs' manifests
launch. A
package is an actuator when any TOML config runs its node with a motor,
digital output or PWM output, resolving the node as config load does (its
subsystem file merged over that file's `defaults`, or the entry's, either
file naming the node in `[subsystem]` or at its top level; a robot config's
`[subsystems]` entry after its `include`s, whose `node` wins), or when its
sources construct a `Motor`, `DigitalOutput`, `PwmOutput` or a
`talos::mechanisms` block owning a motor, however the namespace is spelled;
else a producer when they hold a `TargetLane`, `OperatorArming` or
`detail::TargetAccess`; else an observer. A
`// matrix: role <role> (reason)` comment overrides it, never away from
actuator; a Python package that only wraps C++ nodes (`talos.cpp_node`) is
checked in its C++ package. A case is present only when its test asserts
and is never skipped: the part of it that runs (up to an unconditional
`return`) holds an assertion (`EXPECT_*`, `ASSERT_*`, `FAIL`,
`ADD_FAILURE`; in Python `assert`, an `assert*` or `fail` call, `raises`;
an assertion of a literal truth, such as `EXPECT_TRUE(true)` or
`assert True`, is none) or calls a function that does, and nothing
disables it (`DISABLED_`) or always skips it (a `GTEST_SKIP` in a
statement that runs whenever the body does, directly, through a function it
calls, or in its fixture's `SetUp`; in Python a skip decorator, or a skip
in the test, a function it calls or its class's `setUp`). A function
called is one of the test file, by name, or one whose body the lint finds
in another file: in C++ a free function or fixture method in a header a
quoted `#include` of the test (or of a header or paired source file it
reaches) names, or in that header's paired `.cc`/`.cpp`/`.cxx`
implementation file, resolved from the including file's directory, its
Bazel repository's root or the workspace (a name the test file defines
being the test file's, one two headers define asserting only when both
do, a class member counting only for `TEST_F`/`TEST_P` of that class or a
derived class, and a declaration-only header with no definition in a
paired source file never borrowing another header's definition); in
Python a module-level function of a module a module-level import names,
or a method inherited from an imported base class or mixin
(`self.check()`, `super().check()`, following MRO, overrides,
`setUp`/`setUpClass`, and class skip decorators). A helper it cannot find
(an include or import that resolves to no workspace file, a declaration
with no paired source file defining it, or a method of an unrelated
imported class) is not followed, and the case is missing. A C++ case
counts only when a test of its name is compiled, and runs, on both Linux
and macOS: the lint decides a preprocessor condition only when it is a
literal (`#if 0`, `#if 1`) or tests the host's platform macro
(`__linux__`, `__APPLE__`), so a case under a build macro, a compound
condition or one platform alone (without a twin for the other, or the
`#else`) is missing. A case whose skip is decided at run time (a
`GTEST_SKIP`, or a call of a function holding one, under a condition or a
loop, or in its fixture's `SetUp` so), as `tools/trace.py` reads one
(§3), is missing, but for case 12, whose skip under a sanitizer is
expected (below): the lint counts it and marks it `ok?`, may skip.
A package whose node rules all set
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
held at `talos/` as its README's submodule would be; the same script runs
`bazel run //tools:new_robot -- <name> --mechanism <mech> --lang cpp` in a
copy of the talOS checkout and `bazel test //<name>/...` on what it wrote,
its configuration `BUILD` included, and first fails, naming every
drifting file, when a file `new_subsystem` writes for the fixture's
`roller/` and `gate/` (their sources, tests and `testdata/`, subsystem
files, `robot.toml` and manifest) differs from the fixture's, outside the
script's commented `example_exclusions` **[enforced: CI's robot-repo job
and `tools/prepush.sh`]**.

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
   `no_asan`/`no_tsan`/`no_macos_sanitizer`, written as that literal, with
   its reason, five words or more (a word is two or more letters; three of
   them different words of four or more), in a comment on the tag's line or
   directly above it (above the `tags` list that holds it included; the
   rule's own leading comment does not count). **[enforced:
   `tools/check_testing_rules.py` (CI lint job and `tools/prepush.sh` via
   `tools/source_lints.sh`)]**

   Under `./gradlew phoenixTest -Ptsan`, CTRE's prebuilt simulator library
   (`libCTRE_PhoenixTools_Sim.so`) is not built with ThreadSanitizer, and
   [`tsan_suppressions.txt`](../controller_processor/rio/tsan_suppressions.txt)
   suppresses races with a frame in that library without hiding its mutexes
   (`called_from_lib` breaks its condition-variable waits). ThreadSanitizer
   still models those simulator mutex locks as happens-before synchronization,
   so a data race on talOS memory can be hidden whenever both threads pass
   through a Phoenix simulator call sharing a vendor mutex between the two
   accesses. A `-Ptsan` test guarding a race beside Phoenix calls must hold
   the racing accesses concurrent with no intervening Phoenix call (as
   `PhoenixBackendFoc.ARestoreRunsOnItsWorkerBesideTheLoopsTicks` holds the
   restore worker before its next Phoenix call) and be verified with a mutant
   that fails red under `-Ptsan`. **[review]**

## 9. Lanes and CI

A **lane** is a set of tests run together at one cost. Lanes, by tier:

| Lane | Tiers | Budget per test action |
|---|---|---|
| fast | unit, component, contract, bounded fuzz | 5 s |
| heavy | CPU-bound deterministic component or contract (calibration, render-and-detect) | 120 s |
| integration | integration | 30 s |
| e2e | e2e, `exclusive` | 180 s |
| perf | perf, `exclusive` | 60 s |
| soak | soak, `manual` | set by `TALOS_SOAK_SECONDS` |

A budget holds for each test action: one run of a target, or one shard of
a sharded target (`shard_count`), so a sharded target's total time may be
its shard count times the budget.

A target's lane is its tag: `heavy`, `integration`, `e2e` or `perf`. An
untagged test is in the fast lane, so a new test lands there unless its rule
says otherwise; the soak is `manual`. Choose the tag from what the test does:
waits on real time with real processes (integration), runs a whole robot graph
through the launcher (e2e), CPU-bound calibration or render-and-detect
(heavy), measures timing (perf). Other tags only exclude a target from a
configuration (`manual`, `no_asan`, `no_tsan`, `no_macos_sanitizer`),
serialize it (`exclusive`) or run it unsandboxed (`local`).

Each lane has a config in [`talos.bazelrc`](../talos.bazelrc), which talOS's
`.bazelrc` and a robot repository's import: `bazel test --config=fast //...` is the
everyday loop at default `-O3`, and `bazel test --config=dev //...` runs the
same fast lane with `-O1` for faster C++ edit-compile-test iteration (it uses
separate analysis and action cache keys from the default `-O3` build, so
alternating between `--config=dev` and default `-O3` builds or `tools/tidy.sh`
discards and rebuilds Bazel's analysis cache); `--config=heavy`, `--config=integration`, `--config=e2e` and `--config=perf`
run one lane, `--config=ci` runs every deterministic lane (omitting host-timing
`perf` and `manual` soak), `--config=ci_macos` omits both `e2e` and `perf`,
and `--config=no_e2e` runs every lane but `e2e`.
`bazel test //...` runs every lane locally (including `perf`, excluding `manual`
soak); it is what runs before a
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
failed query or one finding no lane-tagged test is an error); run it locally
on a quiet workstation when profiling slow tests rather than as a CI failure
gate, so cloud VM CPU speed variance never breaks deterministic CI.

CI policy:

- CI runs on pushes to `main`, on pull requests to `main`, `hardening/**`, or
  `feature/**`, and on manual `workflow_dispatch`. A pushed branch without a
  pull request gets no automatic CI; open a draft pull request or dispatch the
  workflow manually when you want CI on a branch.
- Every commit pushed to `main` gets its own run, which a later push
  neither cancels nor replaces (its concurrency group carries the commit),
  so each commit on `main` is judged. On a pull request or manual dispatch
  a newer run on the same ref cancels the older run, and the newer run's
  diff-scoped checks cover the whole branch (since the merge base with the
  pull request's base branch, or with `main` on a manual dispatch).
- Linux carries the full deterministic CI gate: build, suite, sanitizers, lint.
  When the repository's GCP variables are set and the ref is trusted (pushes to
  `main`, same-repo pull requests, or `workflow_dispatch`), the intense Bazel
  C++ jobs (`linux`, `sanitizers`, `robot-repo`, and nightly `linux-soak`) run
  on ephemeral Google Cloud Spot VMs booted from the pre-baked `talos-ci-linux`
  image against the private `bazel-remote` cache (`scripts/README.md`,
  uploading only from `main`); external fork pull requests fall back to
  GitHub's hosted `ubuntu-latest` runners with no GCP access. Lightweight and
  self-contained jobs (`changes`, `lint`, `buildifier`, `clang-format`,
  `rio-adapter`, `rio-in-the-loop`, `gate`) stay on GitHub `ubuntu-latest` so
  GCP Spot vCPU quota remains reserved for heavy Bazel builds.
- CI runs deterministic lanes only, keeping compute- and host-timing-dependent
  `perf` tests for quiet local workstations / bench hosts (`bazel test
  --config=perf //...`) and wall-clock soaks for `nightly.yaml` and manual
  `soak.yaml`: Linux runs `--config=ci //...` plain and under `--config=asan`
  and `--config=tsan` (including the pure-C++ full-graph simulation test
  `//bench/main_processor/simulation:cpp_full_graph_sim_test`, while excluding
  `perf`); hosted macOS runs the build and `--config=ci_macos //...` (excluding
  `e2e` and `perf`); macOS sanitizers and the multi-seed Linux and macOS soaks
  (seeds `0`, `1`, `2`) run nightly.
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

CI and nightly test steps reuse a shared Bazel build cache (the private
`bazel-remote` cache on trusted Linux GCP Spot VMs, or a GitHub Actions Bazel
disk cache on hosted Linux fallback and macOS, both populated by runs on
`main`) while passing `--nocache_test_results`, so every test action executes
fresh (matching `tools/prepush.sh`).
A workstation run misses what only CI's conditions expose: a clean checkout
with no untracked or uncommitted file, every tracked file read-only (a test
that copies a source with its mode and then writes the copy fails there;
copy contents, `shutil.copyfile`), and no host package headers: Bazel's autodetected toolchain
searches `/usr/include`, so an include that no declared dependency provides
compiles against a workstation's installed package and fails in CI
(`tools/check_host_includes.py`, which CI's Linux job runs after its
build, reads the build's `.d` files for it).
`tools/prepush.sh`, the pre-push rung
([DEVELOPMENT.md §5](DEVELOPMENT.md#5-verification-ladder)), reproduces
them. CI's source lints (test time (its frozen baseline held to the diff base),
testing rules (`perf` host qualification,
`e2e`/`soak` failure artifacts, no number or shared name from a process
id), links, TODO.md citations
(`tools/check_todo_citations.py`, its baseline held to the diff base), requirement trace, node test
matrix, METHODOLOGY.md §13's `bazel_dep` table, `layers-src`
(`tools/check_layers.py --source-only`), the wire codecs' byte order
(`tools/check_wire_byte_order.py`), the lines naming a game or a robot
repository (`tools/check_year_agnostic.py`, REQ-CONTRACT-48; it reports
counts without failing the run until TODO.md ARCH-5 closes), and the RULES.md 4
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
a short soak seed. The main clang-tidy pass covers what Bazel builds: the
sources in its `compile_commands.json`, and the headers they include where
`.clang-tidy`'s `HeaderFilterRegex` matches them. It reads only the entries
Bazel built (not those of a configuration it built nothing in, such as an
analysis test's transition, nor one naming a missing `_virtual_includes`
directory), and fails naming a changed file left with none ("no built
compile entry"). It fails naming any changed first-party header
the filter does not match, and
`//tools:run_clang_tidy_header_filter_test` verifies that every tracked
first-party header is covered. The RoboRIO program's own
sources under `controller_processor/rio/src` are built by Gradle with compiler
warnings (`-Wall -Wextra -pedantic -Werror -Wno-unused-parameter` for the
RoboRIO and the Linux and macOS desktop builds, macOS adding
`-Wno-unknown-warning-option -Wno-character-conversion`; `/W3 /WX` on Windows),
and the CI `rio-adapter` job also runs `tools/run_rio_clang_tidy.py`
against GradleRIO's `setupCompileCommands` desktop database over
`controller_processor/rio/src/main/cpp` and `src/test/cpp` (with header
filtering covering `controller_processor/rio/src/main/include` and included
`talOS/` headers), failing on any clang-tidy finding or setup, tool, or parse
error. When each runs,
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
