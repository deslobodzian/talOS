# Hardware Bridge (`talOS/bridge`)

`//talOS/bridge:hardware_node` is the main-processor courier between the robot's
nodes (shared-memory topics) and the controller processor (RoboRIO or
`sim_gateway`, over UDP). It merges each actuator-owning subsystem's
`/hw/request/<node>` into one `hardware::Command`, enforces identity, ownership,
and per-owner timeout neutralization (`talOS/hardware/merge.h`), forwards `/hw/state` and
`/hw/state/driver_station`, maintains the gateway-to-node clock mapping
(`talOS/hardware/clock_offset.h`), and publishes link and controller health on `/hw/status`
(`talOS/hardware/status/bridge_status.fbs`).

## Why `HardwareNode` Composes `WakeChannelWait` Instead of `RealtimeEventLoop`

Both `HardwareNode` and `RealtimeEventLoop` sleep on an OS `Poller` waiting for
cross-process `WakeReceiver` notifications from RTMS topics, and both need the
exact same wake-receiver initialization, polling fallback, per-reader
`StallGuard`, `drain()`, and `WakeLoss` accounting. That shared logic lives once
in [`talOS/events/wake_channel_wait.h`](../events/wake_channel_wait.h), composed
by both loops.

`HardwareNode` deliberately keeps its own outer loop (`Run()` / `Pass()` /
`Tick()`) rather than running on `RealtimeEventLoop` for four architectural
reasons:

1. **Dynamic UDP descriptor lifecycle.** `RealtimeEventLoop::watch_fd()` fixes
   its watched file descriptors once before `run()` starts. `HardwareNode`
   defers opening a pinned `local_address` that is not yet on the host, closes
   its UDP socket on permanent send/receive errors
   (`SendErrorNeedsNewSocket` / `ReceiveErrorNeedsNewSocket`), removes the dead
   fd from `poller_`, and reopens and re-adds a new fd without restarting the
   loop: on the next pass, then on the `kReopenRetryUs` cadence until the
   outage ends, when an open socket has sent successfully and then received a
   decodable gateway datagram (a send alone does not: a route that answers
   each send with ICMP net unreachable fails the next receive).
2. **Single-pass merge and seven dynamic deadlines.** Every pass runs one
   ordered `Tick()` (receive UDP frames up to `min(kReceiveBudget, remaining
   window datagram budget)`, read every request topic, enforce trust gates and
   owner timeouts, send one merged command if due, publish `/hw/status`). Rather
   than arming and re-arming separate event-loop timers on every state change,
   `NextDutyUs()` solves the exact next wake instant directly from current state
   across seven dynamic deadlines: (1) immediate completion of a pending echoed
   clock probe, (2) closed-socket reopen retry, (3) next periodic clock probe,
   (4) unanswered clock-probe retry, (5) `/hw/status` period, (6) each merged
   owner's `ExpiresAtUs()`, and (7) `CommandDueUs()` (immediate on merge change,
   else command heartbeat), with `kRetryUs` backoff on failed sends and `Pass()`
   bounding waits by liveness, introspection, and `max_wait_us_`. On clean loop
   exit, `Run()` calls `SendShutdownNeutral()`, closes its waits and UDP socket
   (`peer_.Close()`), publishes introspection, and sets `kFlagQuiesced` on its
   registry row before flushing its `.tlog` (then republishes introspection and
   flushes `stdout`), so a gateway with a fresh ready State matching `config_id_`
   immediately receives a neutral command stamped with the latest observed
   identity and sample time and the launcher can stop actuator owners without
   waiting for disk I/O inside `kBridgeStopTimeout`.
3. **`kBridge` CPU-budget throttling.** Because `hardware_node` runs in the
   highest realtime tier (`LoopTier::kBridge`, above control nodes on Linux),
   a UDP or request flood would starve control loops if the poller stayed
   immediately readable. `Pass()` resets the `kCpuWindowUs` (1 ms) window before
   each tick, caps `Tick()`'s UDP receive loop to the remaining `kDatagramBudget`
   (64) so no 1 ms window exceeds 64 received datagrams, and enforces
   `kPassBudget` (8); when either is spent, `Run()` uses `sleep_for`
   (`wait.ignore_input`) to sleep through input until the window ends or a timed
   duty falls due—a mode `RealtimeEventLoop` does not have.
4. **Selective `.tlog` recording and synthetic-time tests.**
   `HardwareNode` records only its outbound `/hw/state`, `/hw/command`, and
   `/hw/status` `SEND`s (omitting `/hw/state/driver_station` and raw UDP
   reads), and its tests drive `Tick(now_us)` and `Pass(now_us)` directly on
   deterministic synthetic microsecond timestamps—without event-loop
   scheduling overhead: component tests in `trust_test.cc`
   (`//talOS/bridge:trust_test`) use the in-process gateway
   (`in_process_gateway.h`) with no socket, while integration tests in
   `hardware_node_test.cc` (`//talOS/bridge:node_test`) run against a fake
   gateway over real loopback UDP (`node_test_support.h`,
   `talOS/protocol/udp_test_helpers.h`) to prove the socket reaches the same
   frame handler (see [docs/TESTING.md](../../docs/TESTING.md#where-a-behaviour-is-tested)).

## Boot Admission

Every gateway program start picks a new random boot id (`REQ-SAFE-11`). The
first `State` the bridge receives after it starts enters its boot. From then
on a `State` of a boot the bridge has left (the last four,
[`boot_history.h`](../hardware/boot_history.h)) is dropped whatever it
carries, and a `State` of an unseen boot enters that boot, retiring the
current one, only when it answers a clock probe: its `clock_probe_time_us` is
the send time of one of the last 32 probes the bridge sent
(`HardwareNode::recent_probes_us_`), sent less than `command_timeout_us`
before the `State` arrived and after the probe the current boot was entered
on (none for the first boot). Every gateway runs `hardware::Endpoint`, which
echoes the latest probe it received on every `State`, so only the gateway the
bridge's datagrams reach now can answer, and a delayed `State` of a gateway
that stopped before the current one was entered cannot retire it. A `State`
that does not answer is dropped
whole and counted in `/hw/status` `clock_ignored_count`, and the boot the
bridge is in keeps its window, its ordering and its merges: one stray or
forged datagram, a burst of them, or a second gateway at the address that
never received a probe cannot cut the bridge off the live boot.

While a `State` of an unseen boot has gone unanswered within
`command_timeout_us`, an unanswered probe is replaced after 20 ms
(`kProbePeriodUs`) instead of 100 ms (`kProbeRetryUs`); probes still go out
at most every 20 ms. A rebooted gateway, whose first `State`s echo no probe
(0) until it has received one, is therefore entered, absent loss, within
20 ms plus two gateway periods (it echoes a probe on the tick after the one
that drains it) plus one round trip of its first `State` reaching the
bridge. Until then its `State`s and Driver Station packets are not
forwarded and the nodes' link goes stale, so outputs are neutral (they
would be anyway: the new boot refuses every command built for the old
one). The entering `State`'s sample was taken after the probe it echoes was
sent, so it is less than `command_timeout_us` old: a boot entered this way
never starts from a stale buffered `State`. The first such `State` of an
episode (one after none for `command_timeout_us`) prints one line, at most
one every 10 s, `hardware_node: gateway boot <id> answers none of this
bridge's recent clock probes; ...`, followed by the usual `gateway boot
<id>: ... build ...` line once it is entered. A gateway whose `State`s never
answer (probes lost in one direction only, or a program that does not echo)
leaves only that line and a `clock_ignored_count` rising at the `State`
rate; it is entered on the first answer after probes get through. An older
gateway build of another protocol version is refused before this, with
`alert_error_protocol_mismatch`.

What this does not cover, on an unauthenticated link
([trust](../protocol/README.md#trust)):

- the first `State` after `hardware_node` starts is entered unanswered. A
  stray one that arrives first after a restart of `hardware_node` is
  entered; the real gateway's next `State` answers a probe and is entered in
  turn, but nodes that were already in the real boot followed the bridge to
  the stray and now ignore the real boot as retired: they stay neutral until
  they restart;
- a host that sees the probes (on the path) or guesses a recent probe's
  microsecond send time can answer one, and its boot is entered;
- two gateways at one address: the bridge enters the one its datagrams
  reach, at most once per boot; if they then reach the other one, that boot
  is retired, so the bridge stays on the last and every command is refused
  (neutral) until `hardware_node` restarts.

## `State` Ordering and Forward-Jump Gate

Every decoded `kHardwareState` frame with a nonzero `boot_id` passes through
`ClockOffsetEstimator::Observe(boot_id, sample_time_us, now_us,
answers_probe)` ([`talOS/hardware/clock_offset.h`](../hardware/clock_offset.h))
before `HardwareNode::HandleGatewayFrame` updates identity, freshness, active
merges, configuration pushes, or `/hw/state` (`REQ-RT-27`):

- **Retired boot, unseen boot that answers no probe
  ([boot admission](#boot-admission)) or non-increasing `sample_time_us`**:
  dropped whole and counted in `/hw/status` `clock_ignored_count`.
- **Forward-jump bound and two-frame re-sync within an active boot**: once a
  boot's first `State` establishes its clock baseline
  `(anchor_sample_us, anchor_receipt_us)`, a subsequent `State` of that boot is
  accepted directly when
  `sample_time_us - anchor_sample_us <= receipt_delta + receipt_delta / 500 + 1_000_000`
  (saturating unsigned arithmetic, with
  `receipt_delta = max(0, now_us - anchor_receipt_us)`): at most
  `kMaxSampleJumpMarginUs` (1 s) of jitter / burst catch-up plus 2000 ppm
  (`1 / kMaxClockDriftDivisor`, twice the estimator's 1000 ppm relative
  oscillator drift assumption) of elapsed bridge time. A `State` that exceeds
  this bound is held in a single-slot forward-jump candidate, dropped whole,
  and counted in `clock_ignored_count` without advancing `last_sample_time_us`,
  invalidating active subsystems, or refreshing `state_age_us`. Any normal
  accepted `State` or boot change clears the candidate (a duplicate or reordered
  `State` with `sample_time_us <= last_sample_time_us` returns early before
  touching it). Only the next `State` past the bound strictly advancing past the
  candidate with non-decreasing bridge receipt time and a symmetrically
  consistent physical clock rate (both `cand_sample_delta` against
  `cand_receipt_delta` and `cand_receipt_delta` against `cand_sample_delta`
  within the same 2000 ppm + 1 s bound) re-syncs the anchor and is accepted,
  recovering on the second live frame when the first boot after the bridge
  starts was entered on a stale buffered `State` (a `SIGSTOP` / `SO_RCVBUF`
  tail-drop; a later boot is entered only on a `State` less than
  `command_timeout_us` old, [boot admission](#boot-admission)), while
  rejecting isolated far-future timestamps (including `UINT64_MAX`) and
  inconsistent jump pairs.
- **Residual risk**:
  - A single corrupt `State` *inside* the bound (`<= 1 s + 0.2% * receipt_delta`
    ahead of the prompt anchor — e.g. up to ~1 s while streaming, ~2.2 s on the
    first frame after a 600 s outage, ~8.2 s after a 1 h outage) is accepted
    directly and blanks the link until real gateway time catches up
    (`sample_time_us > last_sample_time_us`).
  - Two far-future `State` frames past the bound that agree with each other
    within 2000 ppm + 1 s (e.g. `+1 h` followed by `+1 h + 5 ms`, with no normal
    accepted `State` or boot change between them) confirm the jump candidate and
    lock out the boot until real gateway time catches up or the gateway reboots
    — the accepted trade-off for recovering a stale first boot on the second
    live frame.
- **Prompt-anchor tracking**: on a normal accepted `State`, the anchor advances
  immediately only when the sample is at least as prompt as it
  (`sample_delta >= receipt_delta`), so a delayed buffered frame or drained
  burst after a pause or >500 s outage cannot pull the anchor back and reject
  live frames behind it. When sustained bridge-fast oscillator drift (or an
  unusually prompt early sample) keeps accepted frames slower than the anchor,
  the estimator tracks the most prompt accepted sample of the spell and
  promotes it once at least `kConvergedSamples` (8) accepted frames span
  `kAnchorRefreshUs` (1 s) of bridge receipt time, keeping the drift allowance
  bounded over long runs. Arbitrarily long link outages recover on the same
  boot because both clocks advance together.
- **The `State` that enters a boot**: gateway and bridge clocks are
  independent monotonic clocks with an arbitrary constant offset, so the
  `State` that enters a boot ([boot admission](#boot-admission)) establishes
  its baseline and resets the guard, whatever its time. Strict monotonicity
  within a boot never rolls back (`REQ-SAFE-11`), so a corrupt sample time on
  that `State` fails safe (link goes stale, robot stays neutral) until the
  gateway reboots.

Driver Station packets pass a gate of the same shape. A decoded
`kDriverStation` frame is forwarded on `/hw/state/driver_station` only when
its `boot_id` is the accepted `State`'s, its `sample_time_us` is above that
of the last packet forwarded in this boot, and each of its `sample_time_us`
and `mode_since_us` is at most the last accepted `State`'s `sample_time_us`
or ahead of it by
`delta <= elapsed + elapsed / 500 + 1_000_000` (inclusive, saturating
unsigned arithmetic; `WithinDriverStationForwardBound`, `node.cc`). Here
`elapsed` is the bridge time since that `State`'s receipt
(`max(0, now_us - receipt)`) plus its lag: how far its one-way delay
(`receipt - sample_time_us`) exceeds `ClockOffsetEstimator::offset_us()`,
the window's minimum one-way delay, or 0 if it does not. So the bound is
the `State` gate's 2000 ppm and 1 s (`kMaxSampleJumpMarginUs`), measured
from the last accepted `State` rather than the prompt anchor. Any other
packet is dropped, so a corrupt far-future timestamp cannot hold back the
rest of the boot's packets.
