# RoboRIO Hardware Gateway (`controller_processor/rio`)

The RoboRIO program is a thin, deterministic hardware I/O bridge over UDP to
the main processor. Control, localization, and autonomy live on the main
processor; the RoboRIO enforces command timeouts, fails outputs closed on link
or loop failure, reads Phoenix 6 / WPILib hardware, and reports health and
diagnostics without letting slow vendor or OS calls block the 5 ms loop.

## Threading, Scheduling, and Real-Time Isolation

| Thread | Name | Scheduling | Role |
| --- | --- | --- | --- |
| Loop watchdog | — | `SCHED_FIFO` (strictly above loop) | Backstops a stalled loop thread (`LoopWatchdog.h`) |
| Main gateway loop | — | `SCHED_FIFO` (`SCHED_RESET_ON_FORK`, below watchdog) | 5 ms UDP tick, `Gateway::Tick`, `PhoenixBackend::Read`/`Apply`/`Neutral` |
| Driver Station reader | `talos-ds` | `SCHED_FIFO` (`SCHED_RESET_ON_FORK`) | Owns all `HAL_RefreshDSData` / NetComm calls (`DriverStationReader.h`) |
| CAN bus health reader | `talos-canbus` | `SCHED_OTHER` (nice 0) | Polls `HAL_CAN_GetCANStatus` and `CANBus::GetStatus` (`CanBusHealth.h`) |
| Configure / restore workers | — | Default (`std::async`) | Runs Phoenix config apply, Pro licence checks, and post-reset restores (`PhoenixBackend.h`) |
| Watchdog reporter | — | Default | Delivers queued stall reports to Driver Station (`LoopWatchdog.h`) |
| Config persister | — | Default (nice 19 on Linux) | Atomic `fsync` writes of acknowledged configs (`ConfigStore.h`) |
| Diagnostics logger | — | Default (nice 19 on Linux) | Coalesces and writes console diagnostics & telemetry (`RioLog.h`) |

The loop thread raises itself to `SCHED_FIFO` only strictly below the watchdog's
kernel-verified `held_priority()` (`LoopMayRunRealtime`), ensuring the watchdog
can always preempt a runaway loop.

## Subsystem Design Notes

### Loop Watchdog (`src/main/include/LoopWatchdog.h`)

The loop thread is the sole thread enforcing command timeouts and output
neutralization (`Gateway::Tick`). If it stalls or is CPU-starved right after
applying a command, TalonFX one-shot controls have unmeasured device-side
expiry and DIO/PWM outputs hold their last value.

Each tick ends with `Beat(now_us, deadline_us)`, carrying the deadline by which
the loop's next tick would have neutralized the active command (expiry plus two
loop periods: one for the tick observing expiry and one for that tick's work
before its beat; `WatchdogDeadlineUs` in `RobotSafety.h`), or `0` when already
neutralized. Once a deadline passes, the watchdog thread neutralizes every
output on every `kPollPeriod` (5 ms) poll until a beat advances it, covering
even a loop that resumes on a stale clock, re-applies a command, and stalls
again.

Driver Station error reports are NetComm round trips that can block for
milliseconds, so the watchdog thread never sends them directly; it copies each
report into a lock-free SPSC ring (`kReportSlots = 4`) drained by a
default-scheduled reporter thread every 20 ms.

In `PhoenixBackend::WatchdogNeutral()`, the watchdog only try-locks
`devices_mutex_` and never touches loop bookkeeping or logging. Note that
Phoenix's per-device control mutex and the HAL DIO mutex do not inherit
priority; a loop preempted inside a device call can delay that call until the
loop runs again.

### Driver Station Reader (`src/main/include/DriverStationReader.h`)

WPILib's `frc::DriverStation::RefreshData` (`HAL_RefreshDSData`) queries
`FRC_NetCommDaemon` (`SCHED_OTHER`), serialized with every other thread's
NetComm calls; with no Driver Station attached, bench measurements showed round
trips up to 13.5 ms.

To keep NetComm completely off the loop thread:

- **`talos-ds` helper thread** waits on WPILib's new-data event or
  `kWaitTimeoutUs` (20 ms), calls `HAL_RefreshDSData`, snapshots the HAL cache
  (`SnapshotDriverStation`), and publishes the snapshot with its steady-clock
  completion timestamp. While the loop has called `Read()` within
  `kLoopTickWindowUs` (20 ms), the helper also reports `HAL_ObserveUserProgram*`
  so a stalled loop stops user-program heartbeats.
- **One-refresher rule**: in `src/main`, `HAL_RefreshDSData` is called only by
  `DriverStationReader::WpilibCalls()`. Desktop simulation (`SimDriverStation`)
  hands off updates via `HALSIM_NotifyDriverStationNewData`, which only queues
  data and signals the new-data event rather than refreshing on the caller's
  thread.
- **Lock-free triple buffer & fail-closed staleness**: the helper owns one slot,
  the loop owns `front_`, and an atomic `middle` index with a `kFresh` bit swaps
  whole snapshots in one atomic exchange. Every snapshot comes from a single
  `HAL_RefreshDSData` call (joysticks from one `HAL_GetAllJoystickData` call).
  If no refresh has completed within `stale_us` (`command_timeout_us`), `Read()`
  returns a neutral `DriverStationData{}` (flags 0 -> disabled, joysticks
  disconnected), so a wedged NetComm daemon disables the gateway within
  `command_timeout_us` plus one tick and produces a fresh mode generation on
  recovery.
- **Bounded shutdown**: `Stop()` wakes the helper and waits up to `kStopBound`
  (100 ms: one wait + worst-case 13.5 ms bench refresh with margin). A helper
  still blocked inside NetComm is abandoned (detached); everything it touches is
  owned through `std::shared_ptr<Shared>`.

### CAN Bus Health Sampling (`src/main/include/CanBusHealth.h`)

`HealthSample::can_bus` exposes one slot per configured bus in
`hardware::CanBuses` order: `"rio"` always occupies slot 0 (shared by power
distribution / pneumatics modules even when unnamed), followed by each
configured CANivore.

- `"rio"` is read via `HAL_CAN_GetCANStatus` (avoiding
  `frc::RobotController::GetCANStatus`, which throws on error).
- CANivores are read via `ctre::phoenix6::CANBus::GetStatus()`, which Phoenix
  26.3 documents as blocking up to 1 ms (measured ~1 ms on the bench).
- `CanBusSampler` runs `talos-canbus` on `SCHED_OTHER` (nice 0 — not nice 19
  like the logger, since a starved reader triggers stale status), polling one
  bus every `kSamplePeriodUs` (100 ms) into a per-configuration
  `std::shared_ptr<CanBusHealth::Board>`. The loop thread try-locks the board in
  `Poll()` and never calls vendor libraries.
- Slot read states judged on the loop clock: `kOk` (OK status, finite
  non-negative utilization, fresh), `kPending` (never read within `StaleUs`),
  `kFailed` (last read failed and fresh), or `kStale` (older than
  `StaleUs = kStaleReads * bus_count * kSamplePeriodUs`). Under desktop
  simulation all slots report `kSimulated`; an empty config reports `kNone`;
  neither starts a reader thread.
- **Bounded abandonment**: `Stop()` waits up to `kStopBound` (50 ms) before
  abandoning a reader stuck inside a vendor call, capped at `kMaxStuckReaders =
  2` concurrent abandoned readers. Abandoned readers write only to their
  detached `Board` and decrement `StuckReaders` on exit; exited abandoned threads
  are reaped at the next `Reconfigure()` or detached at destruction. Note that
  `CANBus::GetStatus()` constructs a `std::string` from the bus name (SSO for
  <= 15-byte names) before entering the vendor library.

### Configuration Persistence (`src/main/include/ConfigStore.h`)

The RoboRIO persists the last acknowledged `hardware::Config` so a mid-match
brownout reboot resumes driving without waiting for a companion push. Invalid,
corrupt-CRC, or mismatched-protocol-version files are never migrated; the RIO
boots unconfigured and stays neutral until the bridge pushes a matching config.

`ConfigFile::Save()` writes durably and atomically (write temp file, `fsync`
file, `rename`, `fsync` directory; raw syscalls with zero heap allocations off
Windows). Because two `fsync`s can take hundreds of milliseconds on flash,
`ConfigPersister` offloads saves to a nice-19 background thread sharing one
`mutex_` and three preallocated `kMaxPersistedConfigSize` slots (`unsaved`,
`pending`, `saving`) swapped by index with zero allocations or 10 KB copies
under lock:

- The loop thread only ever try-locks `mutex_` in `Tick()` and hands over a new
  config only on disabled ticks (`REQ-CONTRACT-06`); an in-flight save may
  finish after enabling.
- Newer acknowledged configs supersede queued pending configs so an older config
  never overwrites a newer one.
- `Stop()` flushes any newest unsaved config and joins the saver thread
  unboundedly (Linux will not finish process exit while a thread is in
  uninterruptible `fsync`, and returning early would race destruction);
  `Robot.cpp` calls `Stop()` only after neutralizing all outputs. Redeploys or
  process signals interrupt saves safely thanks to atomic rename.

### UDP Socket Retry & Send Spells (`src/main/include/SocketRetry.h`)

The UDP socket connects to the companion address; right after boot before the
network has an address/route, `connect()` fails with `ENETUNREACH`. Until the
socket opens, the loop ticks the gateway disabled with all outputs neutral and
retries non-blockingly at most once per `kPeriodUs` (100 ms).

- Permanent errors (`protocol::SendErrorNeedsNewSocket` /
  `ReceiveErrorNeedsNewSocket`, e.g., shutdown, invalid fd, or `ENETUNREACH`
  when a source address disappears) drop the socket and trigger `Endpoint::Reopen`
  on the same ports (preserving frame sequence) on the `kPeriodUs` cadence —
  usually the very next tick (a 1-tick link gap).
- Transient errors (`ENOBUFS`, `ECONNREFUSED`, etc.) keep the socket open;
  `EAGAIN`/`EWOULDBLOCK` is reported as `kWouldBlock` (counted in
  `RuntimeUdpPeer::stats().send_would_block`) without reopening or ending an
  active failing spell.
- Console output coalesces runs of failed sends into a spell, ended once sends
  succeed for `kSpellQuietUs` (1 s) after the last failure.

### Diagnostics, Phase Profiling, and Latency Histograms (`src/main/include/RioLog.h`)

`std::cerr` is unit-buffered and can block on the console, and TalonFX
`FaultField` bits (e.g., current limits) can toggle rapidly under hard
acceleration. `RioLog` isolates all formatting and writes onto a nice-19 logger
thread draining a bounded lock-free queue (`kCapacity = 256`) every 20 ms:

- Per-`(kind, device)` console events emit immediately on the first change and
  coalesce subsequent changes into at most one summary line per second
  (`kWindowUs = 1 s`).
- Once per second when faults occur, the logger prints dropped events, overruns
  (work > period), late ticks (interval > 1.5 periods), worst work with its
  8-phase breakdown (`TickPhase`, published lock-free via double-buffered atomic
  seqlocks), and worst interval.
- Every 10 s (`kPhaseWindowUs`) and on `Flush()`/`Stop()`, it prints mean and
  max time per `TickPhase` (where `ClosePhase` subtracts nested `AddPhase`
  backend timings so all 8 phases sum to total tick work) alongside the
  `REQ-RT-25` latency line (p50/p99/max of accepted/refused command observation
  age and sent Driver Station snapshot refresh age, collected in double-buffered
  512 x 100 us histograms with an overflow bucket and exact max).

### Phoenix 6 Backend (`src/main/include/PhoenixBackend.h`)

- **Pro licence policy**: Motors with `foc` enabled, `FusedCANcoder`/`SyncCANcoder`
  feedback, or following a `foc` master require a Phoenix Pro licence. Unread
  licences (device absent/timeout) stay in `unavailable_` and are re-checked on
  restore; motors confirmed unlicensed (and their followers) are moved into
  `foc_unlicensed_`, pruned from `unavailable_` so restore does not churn,
  reported invalid in `Read()`, and held `NeutralOut` in `Apply()` until the
  next `Configure()`.
- **Network refresh grouping**: `BaseStatusSignal::RefreshAll` rejects signals
  spanning multiple CAN networks (`InvalidNetwork`), so `Configure()` partitions
  `signals_` into contiguous per-bus spans (`refresh_signals_`, `refresh_groups_`)
  for zero-allocation per-bus refreshes in `Read()`.
- **Member destruction order**: `owned_log_` is declared first (destroyed last
  after workers exit); `can_health_` precedes `can_sampler_` which precedes
  `configure_`; `devices_mutex_` precedes `configure_` so a running configure
  finishes before the mutex or sampler is destroyed.

### Desktop Simulation Driver Station (`src/main/include/SimDriverStation.h`)

Compiled only outside `#ifdef __FRC_ROBORIO__` (never present on a real
RoboRIO). Inactive unless `TALOS_SIM_DS` or `TALOS_SIM_DS_SCHEDULE` is set, so
interactive `./gradlew simulateNative` starts disabled like a normal WPILib
robot.

| Environment Variable | Behavior |
| --- | --- |
| `TALOS_SIM_DS=1` | Enable in teleop at startup |
| `TALOS_SIM_DS=0` | Attach a Driver Station, stay disabled |
| `TALOS_SIM_DS=auto` | Stay disabled until a pushed config is acknowledged, then enable in teleop |
| `TALOS_SIM_DS_DISABLE_AFTER_MS=<ms>` | Disable `<ms>` after program start (incompatible with `TALOS_SIM_DS_SCHEDULE`) |
| `TALOS_SIM_DS_SCHEDULE=teleop:60,auto:15,disabled:5` | Wait for acknowledged config push, run `mode:seconds` phases, hold the last (replaces `TALOS_SIM_DS`) |
| `TALOS_SIM_JOYSTICK_SCHEDULE='2:axes=0,-0.5;buttons=0;pov=-1'` | Script joystick 0 as `seconds:fields` events timed from config acknowledgement (requires `TALOS_SIM_DS` or schedule) |
| `TALOS_SIM_DS_ALLIANCE=red` | Alliance (`blue` or `red`, default `blue`), station 1 |
| `TALOS_SIM_RUN_MS=<ms>` | Stop after `<ms>` and print summary (read by `Robot.cpp`) |

Both schedules follow `talOS/driver_station/schedule.h` syntax. Joystick 0 is
disconnected until the first joystick event (and until config acknowledgement),
then remains reported in every mode just like a real Driver Station (disabling
is what neutralizes the robot).
