// The RoboRIO loop's Driver Station view without NetComm on the loop thread.
// WPILib's refresh asks FRC_NetCommDaemon for the control word, a round trip
// that took up to 13.5 ms on the bench with no Driver Station attached and
// made the 5 ms loop overrun; DriverStationReader moves it, the snapshot of
// what it refreshed and the mode report to a helper thread, and the loop
// reads whole snapshots. These tests run that thread for real, with its
// WPILib calls replaced by a Gate the test steers, and wait on the Gate's
// events, never on time (TESTING.md §6.3); the clock is injected.
#include "DriverStationReader.h"

#include <frc/DriverStation.h>
#include <frc/simulation/DriverStationSim.h>
#include <gtest/gtest.h>
#include <hal/HAL.h>
#include <hal/simulation/DriverStationData.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "driver_station/driver_station.h"

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace {

namespace ds = talos::driver_station;
using talos::rio::DriverStationReader;
using talos::rio::ProgramMode;

// The default Config's command_timeout_us, the loop's staleness bound.
constexpr uint64_t kTimeoutUs = 100'000;
// An arbitrary steady-clock time.
constexpr uint64_t kT0 = 1'000'000'000;
constexpr uint32_t kTeleopEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kTeleop;
constexpr uint32_t kAutonomousEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kAutonomous;
// A stop bound that never abandons on a slow host.
constexpr auto kNeverAbandon = std::chrono::seconds{10};

// One refresh's Driver Station: `flags`, and stick 0 with two axes and
// `buttons`.
ds::DriverStationData Sample(uint32_t flags, float axis0, float axis1,
                             uint32_t buttons) {
  ds::DriverStationData sample{};
  sample.fms.flags = flags;
  sample.fms.alliance = ds::Alliance::kBlue;
  sample.fms.station = 1;
  auto& stick = sample.joysticks[0];
  stick.connected = true;
  stick.axis_count = 2;
  stick.axes[0] = axis0;
  stick.axes[1] = axis1;
  stick.button_count = 4;
  stick.buttons = buttons;
  return sample;
}

// Two refreshes that any field-by-field mix of them differs from: enabled
// with the stick at (0, 0.9), then disabled with it at (0.9, 0) and a button
// down. Mixed at the gate below (A's fields under B's flags and first axis)
// they read disabled at (0.9, 0.9) with no button.
const ds::DriverStationData kA = Sample(kTeleopEnabled, 0.0f, 0.9f, 0);
const ds::DriverStationData kB = Sample(ds::kDsAttached, 0.9f, 0.0f, 1);
const ds::DriverStationData kNoDriverStation{};

std::string Describe(const ds::DriverStationData& view) {
  const auto& stick = view.joysticks[0];
  return "flags=" + std::to_string(view.fms.flags) +
         " connected=" + std::to_string(stick.connected) + " axes=(" +
         std::to_string(stick.axes[0]) + ", " + std::to_string(stick.axes[1]) +
         ") buttons=" + std::to_string(stick.buttons);
}

// The helper's WPILib calls, for a test to steer and wait on. `wait` returns
// once per packet the test posts (at once in `free_run`, or for good once
// Stop wakes it). `refresh` writes `sample` (in `free_run`, kA and kB in
// turn) one field at a time, as the HAL's cache would be read: the flags and
// stick 0's first axis, then, unless the test holds it there (a NetComm call
// that has not returned, mid-snapshot), the rest. Shared (std::shared_ptr)
// with the calls, so a helper the reader abandoned keeps it alive;
// `destroyed` is told how many modes it saw when the last holder lets go.
// Every wait is on an event; the 10 s bound only fails a test that would
// otherwise hang.
struct Gate {
  std::mutex mutex;
  std::condition_variable changed;
  int posted = 0;
  int taken = 0;
  bool woken = false;
  bool free_run = false;
  int waits = 0;
  std::atomic<int> refreshes{0};
  bool hold = false;
  bool held = false;
  ds::DriverStationData sample{};
  std::vector<ProgramMode> observed;
  std::shared_ptr<std::promise<std::size_t>> destroyed;

  ~Gate() {
    if (destroyed) destroyed->set_value(observed.size());
  }

  // The helper's side.
  void Wait() {
    std::unique_lock lock{mutex};
    ++waits;
    changed.notify_all();
    changed.wait(lock, [this] { return free_run || woken || taken < posted; });
    if (taken < posted) ++taken;
  }
  void Wake() {
    {
      const std::lock_guard lock{mutex};
      woken = true;
    }
    changed.notify_all();
  }
  void Refresh(ds::DriverStationData& out) {
    std::unique_lock lock{mutex};
    const int count = refreshes.load() + 1;
    const ds::DriverStationData& next =
        free_run ? (count % 2 == 1 ? kA : kB) : sample;
    out.fms.flags = next.fms.flags;
    out.joysticks[0].axes[0] = next.joysticks[0].axes[0];
    if (hold) {
      held = true;
      changed.notify_all();
      changed.wait(lock, [this] { return !hold; });
      held = false;
    }
    out = next;
    refreshes.store(count);
  }
  void Observe(ProgramMode mode) {
    const std::lock_guard lock{mutex};
    observed.push_back(mode);
  }

  // The test's side.
  template <typename Predicate>
  bool WaitUntil(Predicate predicate) {
    std::unique_lock lock{mutex};
    return changed.wait_for(lock, std::chrono::seconds{10}, predicate);
  }
  void Post() {
    {
      const std::lock_guard lock{mutex};
      ++posted;
    }
    changed.notify_all();
  }
  // Waits until the helper has handled every posted packet (refreshed,
  // published, reported or not) and is waiting for the next one.
  bool WaitIdle() {
    return WaitUntil([this] { return waits > posted; });
  }
  bool Step() {
    Post();
    return WaitIdle();
  }
  void SetSample(const ds::DriverStationData& value) {
    const std::lock_guard lock{mutex};
    sample = value;
  }
  void FreeRun() {
    {
      const std::lock_guard lock{mutex};
      free_run = true;
    }
    changed.notify_all();
  }
  void Hold() {
    const std::lock_guard lock{mutex};
    hold = true;
  }
  bool WaitHeld() {
    return WaitUntil([this] { return held; });
  }
  void Release() {
    {
      const std::lock_guard lock{mutex};
      hold = false;
    }
    changed.notify_all();
  }
  std::vector<ProgramMode> Observed() {
    const std::lock_guard lock{mutex};
    return observed;
  }
};

DriverStationReader::Calls CallsThrough(const std::shared_ptr<Gate>& gate) {
  DriverStationReader::Calls calls;
  calls.wait = [gate] { gate->Wait(); };
  calls.wake = [gate] { gate->Wake(); };
  calls.refresh = [gate](ds::DriverStationData& out) { gate->Refresh(out); };
  calls.observe = [gate](ProgramMode mode) { gate->Observe(mode); };
  return calls;
}

// The loop's clock, set by the test.
using TestClock = std::shared_ptr<std::atomic<uint64_t>>;

TestClock MakeClock() { return std::make_shared<std::atomic<uint64_t>>(kT0); }

DriverStationReader::Clock ClockThrough(const TestClock& clock) {
  return [clock] { return clock->load(); };
}

// A report from a reader started at priority 0 can only be an abandonment,
// which these tests must not see.
void NoReport(std::string_view line) { ADD_FAILURE() << line; }

// The packet the loop sends must be one Driver Station refresh, never a mix
// of two: a mixed sample can show every input neutral although no packet
// did (stick 0 moving from (0, 0.9) to (0.9, 0), read half before and half
// after, is (0, 0) or (0.9, 0.9)), and right after a new mode generation
// OperatorArming arms on an all-neutral sample, so the next packet drives
// on a stick being held. And the loop must not wait for a refresh: with the
// helper stopped mid-snapshot (B's flags and first axis written, a NetComm
// call that has not returned), the loop's Read returns at once with the last
// whole snapshot, A; once the helper finishes, B whole.
// REQ-RT-24
TEST(DriverStationReader, ALoopReadIsOneWholeRefreshAndNeverWaitsForOne) {
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  gate->SetSample(kA);
  ASSERT_TRUE(gate->Step());
  const ds::DriverStationData first = reader.Read(kT0, kTimeoutUs);
  EXPECT_TRUE(first == kA) << Describe(first);

  gate->SetSample(kB);
  gate->Hold();
  gate->Post();
  ASSERT_TRUE(gate->WaitHeld());
  auto read = std::async(std::launch::async, [&] {
    return ds::DriverStationData{reader.Read(kT0 + 5'000, kTimeoutUs)};
  });
  const bool returned =
      read.wait_for(std::chrono::seconds{10}) == std::future_status::ready;
  gate->Release();
  ASSERT_TRUE(returned) << "the loop's Read waited for the refresh in flight";
  const ds::DriverStationData during = read.get();
  EXPECT_TRUE(during == kA) << "read mid-snapshot: " << Describe(during)
                            << ", expected " << Describe(kA);

  ASSERT_TRUE(gate->WaitIdle());
  const ds::DriverStationData after = reader.Read(kT0 + 5'000, kTimeoutUs);
  EXPECT_TRUE(after == kB) << Describe(after);
}

// The same, across threads with the helper refreshing as fast as it can,
// writing kA and kB in turn field by field: every Read the loop makes is one
// of them whole (or no Driver Station, before the first), its flags and its
// inputs from the same refresh, so the protocol as implemented hands over no
// torn or mixed snapshot on this host. It cannot catch a memory-ordering
// error: on the x86-64 test host a relaxed exchange compiles like an
// acquire-release one. Ordering is covered only by a thread sanitizer run or
// an ARM host (TODO.md BENCH-3).
// REQ-RT-24
TEST(DriverStationReader, ReadsDuringConstantRefreshesSeeOnlyWholeRefreshes) {
  constexpr int kRefreshes = 10'000;
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  gate->FreeRun();
  int reads = 0;
  int mixed = 0;
  ds::DriverStationData first_mixed{};
  while (gate->refreshes.load() < kRefreshes) {
    const ds::DriverStationData& view = reader.Read(kT0, kTimeoutUs);
    ++reads;
    if (!(view == kA || view == kB || view == kNoDriverStation)) {
      if (mixed++ == 0) first_mixed = view;
    }
  }
  EXPECT_EQ(mixed, 0) << "of " << reads
                      << " reads; the first: " << Describe(first_mixed);
}

// A refresh that does not return (a wedged NetComm daemon) must not leave
// the gateway enabled on the last snapshot it saw: once the last completed
// refresh is command_timeout_us old, the loop reads no Driver Station (flags
// 0, so the gateway disables; every stick disconnected, no axis or button),
// and when the refresh returns, the mode comes back as a new mode
// generation, never the one issued before the gap, so no target stamped
// with the old generation can drive (ARCHITECTURE.md "Targets"). The loop's
// sequence here is Robot.cpp's: Read, then the ModeTracker observes the
// flags and stamps the packet built from the same view.
// REQ-SAFE-10, REQ-RT-24
TEST(DriverStationReader, AViewNotRefreshedWithinTheTimeoutHasNoDriverStation) {
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  ds::ModeTracker tracker;
  const auto tick = [&](uint64_t now_us) {
    ds::DriverStationData packet = reader.Read(now_us, kTimeoutUs);
    tracker.Observe(packet.fms.flags, now_us);
    packet.sample_time_us = now_us;
    tracker.Stamp(packet);
    return packet;
  };

  gate->SetSample(kA);
  ASSERT_TRUE(gate->Step());
  const ds::DriverStationData enabled = tick(kT0);
  ASSERT_EQ(enabled.fms.flags, kTeleopEnabled);

  gate->Hold();
  gate->Post();
  ASSERT_TRUE(gate->WaitHeld());
  const ds::DriverStationData last_fresh = tick(kT0 + kTimeoutUs - 1);
  EXPECT_EQ(last_fresh.fms.flags, kTeleopEnabled)
      << "a refresh younger than the timeout read as stale";
  EXPECT_EQ(last_fresh.mode_since_us, enabled.mode_since_us);
  ds::DriverStationData stale = tick(kT0 + kTimeoutUs);
  EXPECT_EQ(stale.fms.flags, 0u)
      << "a refresh " << kTimeoutUs << " us old still drives the gateway";
  stale.sample_time_us = 0;
  stale.mode_since_us = 0;
  EXPECT_TRUE(stale == kNoDriverStation)
      << "a stale view carries inputs: " << Describe(stale);

  clock->store(kT0 + kTimeoutUs + 5'000);
  gate->Release();
  ASSERT_TRUE(gate->WaitIdle());
  const ds::DriverStationData resumed = tick(kT0 + kTimeoutUs + 5'000);
  EXPECT_EQ(resumed.fms.flags, kTeleopEnabled);
  EXPECT_GT(resumed.mode_since_us, enabled.mode_since_us)
      << "the mode came back under the generation issued before the gap";
}

// The loop ages each Driver Station packet it sends by the refresh of the
// snapshot that packet carries. The neutral snapshot no refresh made (none
// yet, or the last one stale) has no refresh time: aged by its stale
// refresh, a dead reader would read as a 100 ms Driver Station age.
// REQ-RT-25
TEST(DriverStationReader, RefreshTimeIsTheReturnedSnapshotsAndNoneForNeutral) {
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  reader.Read(kT0, kTimeoutUs);
  EXPECT_EQ(reader.refreshed_us(), 0u) << "before any refresh";

  clock->store(kT0 + 2'000);
  gate->SetSample(kA);
  ASSERT_TRUE(gate->Step());
  reader.Read(kT0 + 5'000, kTimeoutUs);
  EXPECT_EQ(reader.refreshed_us(), kT0 + 2'000);

  reader.Read(kT0 + 2'000 + kTimeoutUs, kTimeoutUs);
  EXPECT_EQ(reader.refreshed_us(), 0u) << "a stale view";
}

// The Driver Station shows the mode robot code reports (TimedRobot reports
// it each iteration). The helper reports it after each refresh only while the
// loop's last Read is at most 20 ms old, so a stalled loop stops the reports,
// as it did when the loop made them; and it reports the mode of the flags it
// just refreshed.
// REQ-RT-24
TEST(DriverStationReader, ReportsTheModeOnlyWhileTheLoopTicks) {
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  gate->SetSample(Sample(kAutonomousEnabled, 0.0f, 0.0f, 0));
  ASSERT_TRUE(gate->Step());
  EXPECT_TRUE(gate->Observed().empty()) << "reported before the loop ticked";

  reader.Read(kT0, kTimeoutUs);
  clock->store(kT0 + DriverStationReader::kLoopTickWindowUs);
  ASSERT_TRUE(gate->Step());
  EXPECT_EQ(gate->Observed(), std::vector{ProgramMode::kAutonomous});

  clock->store(kT0 + DriverStationReader::kLoopTickWindowUs + 1);
  ASSERT_TRUE(gate->Step());
  EXPECT_EQ(gate->Observed().size(), 1u)
      << "reported with the loop's last tick 20.001 ms old";

  gate->SetSample(Sample(ds::kDsAttached | ds::kAutonomous, 0.0f, 0.0f, 0));
  reader.Read(kT0 + DriverStationReader::kLoopTickWindowUs + 1, kTimeoutUs);
  ASSERT_TRUE(gate->Step());
  EXPECT_EQ(gate->Observed(),
            (std::vector{ProgramMode::kAutonomous, ProgramMode::kDisabled}));
}

// Stopping the program (EndCompetition, or a test's end) must not hang on a
// NetComm call that never returns: past its bound (here 0, so the test waits
// on nothing) Stop abandons the helper with one console line and returns,
// and so does the destructor. The abandoned helper owns what it still
// touches: once its refresh returns it exits, reporting no mode although the
// loop had ticked, and lets its calls go.
TEST(DriverStationReader, StopAbandonsARefreshThatDoesNotReturn) {
  auto destroyed = std::make_shared<std::promise<std::size_t>>();
  std::future<std::size_t> released = destroyed->get_future();
  std::weak_ptr<Gate> weak;
  std::vector<std::string> lines;
  {
    auto gate = std::make_shared<Gate>();
    gate->destroyed = destroyed;
    weak = gate;
    const TestClock clock = MakeClock();
    DriverStationReader reader{
        CallsThrough(gate), ClockThrough(clock),
        [&lines](std::string_view line) { lines.emplace_back(line); },
        std::chrono::microseconds{0}};
    reader.Start(0);
    reader.Read(kT0, kTimeoutUs);
    gate->SetSample(kA);
    gate->Hold();
    gate->Post();
    ASSERT_TRUE(gate->WaitHeld());
    gate.reset();
    reader.Stop();
    EXPECT_EQ(lines.size(), 1u);
  }
  EXPECT_EQ(lines.size(), 1u) << "the destructor stopped the helper again";
  if (const auto gate = weak.lock()) gate->Release();
  ASSERT_EQ(released.wait_for(std::chrono::seconds{10}),
            std::future_status::ready)
      << "the abandoned helper never exited";
  EXPECT_EQ(released.get(), 0u) << "the abandoned helper reported a mode";
}

// The real WPILib backend wiring: both timing bounds are 20 ms, the talos-ds
// helper refreshes periodically on kWaitTimeoutUs without any Driver Station
// notification, and HALSIM_NotifyDriverStationNewData wakes it to refresh and
// publish the updated control word and joystick snapshot.
// REQ-RT-24
TEST(DriverStationReader, WpilibCallsRefreshPeriodicallyAndOnNewData) {
  static_assert(DriverStationReader::kWaitTimeoutUs == 20'000);
  static_assert(DriverStationReader::kLoopTickWindowUs == 20'000);

  HAL_Initialize(500, 0);
  struct ResetSimDs {
    ~ResetSimDs() {
      frc::sim::DriverStationSim::SetAutonomous(false);
      frc::sim::DriverStationSim::SetTest(false);
      frc::sim::DriverStationSim::SetEnabled(false);
      frc::sim::DriverStationSim::SetJoystickAxisCount(0, 0);
      frc::sim::DriverStationSim::SetJoystickButtonCount(0, 0);
      frc::sim::DriverStationSim::SetJoystickPOVCount(0, 0);
      frc::sim::DriverStationSim::NotifyNewData();
    }
  } reset_sim_ds;

  frc::sim::DriverStationSim::SetDsAttached(true);
  frc::sim::DriverStationSim::SetAutonomous(false);
  frc::sim::DriverStationSim::SetTest(false);
  frc::sim::DriverStationSim::SetEnabled(false);
  frc::sim::DriverStationSim::SetJoystickAxisCount(0, 0);
  frc::sim::DriverStationSim::SetJoystickButtonCount(0, 0);
  frc::sim::DriverStationSim::SetJoystickPOVCount(0, 0);
  frc::sim::DriverStationSim::NotifyNewData();

  struct Probe {
    std::mutex mutex;
    std::condition_variable changed;
    int refreshes{0};
    int published_refreshes{0};
    bool saw_enabled{false};
    bool published_enabled{false};
    std::string thread_name;
  };
  auto probe = std::make_shared<Probe>();
  const auto wpilib = DriverStationReader::WpilibCalls();
  DriverStationReader::Calls wrapped = wpilib;
  wrapped.wait = [probe, wait = wpilib.wait] {
    {
      const std::lock_guard lock{probe->mutex};
      probe->published_refreshes = probe->refreshes;
      if (probe->saw_enabled) probe->published_enabled = true;
    }
    probe->changed.notify_all();
    wait();
  };
  wrapped.refresh = [probe,
                     refresh = wpilib.refresh](ds::DriverStationData& out) {
    refresh(out);
    {
      const std::lock_guard lock{probe->mutex};
#ifdef __linux__
      if (probe->thread_name.empty()) {
        char name[16] = {};
        if (pthread_getname_np(pthread_self(), name, sizeof(name)) == 0) {
          probe->thread_name = name;
        }
      }
#endif
      ++probe->refreshes;
      if ((out.fms.flags &
           (ds::kDsAttached | ds::kEnabled | ds::kAutonomous)) ==
              (ds::kDsAttached | ds::kEnabled | ds::kAutonomous) &&
          out.joysticks[0].connected) {
        probe->saw_enabled = true;
      }
    }
    probe->changed.notify_all();
  };

  const TestClock clock = MakeClock();
  {
    DriverStationReader reader{std::move(wrapped), ClockThrough(clock),
                               NoReport, std::chrono::seconds{5}};
    reader.Start(0);
    reader.Read(kT0, kTimeoutUs);

    // Without any new-data notification, kWaitTimeoutUs (20 ms) still drives
    // periodic refreshes and publishes a fresh snapshot.
    {
      std::unique_lock lock{probe->mutex};
      ASSERT_TRUE(probe->changed.wait_for(lock, std::chrono::seconds{5}, [&] {
        return probe->published_refreshes >= 2;
      })) << "WpilibCalls did not refresh periodically on kWaitTimeoutUs";
    }
    const ds::DriverStationData periodic = reader.Read(kT0, kTimeoutUs);
    EXPECT_EQ(reader.refreshed_us(), kT0);
    EXPECT_EQ(periodic.fms.flags & ds::kEnabled, 0u);
#ifdef __linux__
    {
      const std::lock_guard lock{probe->mutex};
      EXPECT_EQ(probe->thread_name, "talos-ds");
    }
#endif

    // HALSIM_NotifyDriverStationNewData wakes the helper to refresh and
    // publish the new control word and joystick snapshot.
    clock->store(kT0 + 5'000);
    frc::sim::DriverStationSim::SetDsAttached(true);
    frc::sim::DriverStationSim::SetAutonomous(true);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::SetJoystickAxisCount(0, 2);
    frc::sim::DriverStationSim::SetJoystickAxis(0, 0, 0.5);
    frc::sim::DriverStationSim::SetJoystickAxis(0, 1, -0.25);
    frc::sim::DriverStationSim::SetJoystickButtonCount(0, 2);
    frc::sim::DriverStationSim::SetJoystickButtons(0, 1u);
    HALSIM_NotifyDriverStationNewData();

    {
      std::unique_lock lock{probe->mutex};
      ASSERT_TRUE(probe->changed.wait_for(lock, std::chrono::seconds{5}, [&] {
        return probe->published_enabled;
      })) << "WpilibCalls did not publish HALSIM_NotifyDriverStationNewData";
    }
    const ds::DriverStationData notified = reader.Read(kT0 + 5'000, kTimeoutUs);
    EXPECT_EQ(reader.refreshed_us(), kT0 + 5'000);
    EXPECT_EQ(
        notified.fms.flags & (ds::kDsAttached | ds::kEnabled | ds::kAutonomous),
        ds::kDsAttached | ds::kEnabled | ds::kAutonomous);
    ASSERT_TRUE(notified.joysticks[0].connected);
    EXPECT_FLOAT_EQ(notified.joysticks[0].axes[0], 0.5f);
    EXPECT_FLOAT_EQ(notified.joysticks[0].axes[1], -0.25f);
    EXPECT_EQ(notified.joysticks[0].buttons, 1u);

    reader.Stop();
  }
}

// An e-stopped control word must always map to ProgramMode::kDisabled even if
// kEnabled is also set, matching Robot.cpp's gateway enable gate (RULES.md 1).
// REQ-SAFE-10
TEST(DriverStationReader, ProgramModeOfTreatsEStoppedAsDisabled) {
  using talos::rio::ProgramModeOf;
  EXPECT_EQ(
      ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kEStop | ds::kTeleop),
      ProgramMode::kDisabled);
  EXPECT_EQ(ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kEStop |
                          ds::kAutonomous),
            ProgramMode::kDisabled);
  EXPECT_EQ(
      ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kEStop | ds::kTest),
      ProgramMode::kDisabled);
  EXPECT_EQ(ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kTeleop),
            ProgramMode::kTeleop);
  EXPECT_EQ(ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kAutonomous),
            ProgramMode::kAutonomous);
  EXPECT_EQ(ProgramModeOf(ds::kDsAttached | ds::kEnabled | ds::kTest),
            ProgramMode::kTest);
}

// A detached control word (!kDsAttached) must always map to
// ProgramMode::kDisabled even if kEnabled and mode bits are set (matching
// Robot.cpp's gateway enable gate and talOS/devices DsModeOf, RULES.md 1).
// REQ-SAFE-10
TEST(DriverStationReader, ProgramModeOfRequiresDsAttached) {
  using talos::rio::ProgramModeOf;
  EXPECT_EQ(ProgramModeOf(ds::kEnabled | ds::kTeleop), ProgramMode::kDisabled);
  EXPECT_EQ(ProgramModeOf(ds::kEnabled | ds::kAutonomous),
            ProgramMode::kDisabled);
  EXPECT_EQ(ProgramModeOf(ds::kEnabled | ds::kTest), ProgramMode::kDisabled);
}

// ProgramModeOf reports disabled exactly when driver_station::GatewayEnabled
// is false: for every combination of the Driver Station flag bits it returns
// what the expression it held before calling GatewayEnabled (attached,
// enabled, not e-stopped; then autonomous, test, teleop) returns. A gate that
// ignored the e-stop or attachment bit, or read another bit, fails here.
// REQ-SAFE-10
TEST(DriverStationReader, ProgramModeOfDisablesExactlyWhenTheGatewayIs) {
  constexpr auto kOldProgramModeOf = [](uint32_t flags) {
    if ((flags & ds::kDsAttached) == 0 || (flags & ds::kEnabled) == 0 ||
        (flags & ds::kEStop) != 0) {
      return ProgramMode::kDisabled;
    }
    if ((flags & ds::kAutonomous) != 0) return ProgramMode::kAutonomous;
    if ((flags & ds::kTest) != 0) return ProgramMode::kTest;
    return ProgramMode::kTeleop;
  };
  constexpr uint32_t kAllFlags = ds::kDsAttached | ds::kFmsAttached |
                                 ds::kEnabled | ds::kAutonomous | ds::kTeleop |
                                 ds::kTest | ds::kEStop;
  static_assert(kAllFlags == 0x7fu, "a new DsFlags bit: widen the sweep");
  int enabled_count = 0;
  for (uint32_t flags = 0; flags <= kAllFlags; ++flags) {
    SCOPED_TRACE(testing::Message() << "flags " << flags);
    const ProgramMode mode = talos::rio::ProgramModeOf(flags);
    EXPECT_EQ(mode, kOldProgramModeOf(flags));
    EXPECT_EQ(mode != ProgramMode::kDisabled, ds::GatewayEnabled(flags));
    enabled_count += mode != ProgramMode::kDisabled ? 1 : 0;
  }
  // Attached and enabled, not e-stopped, any of the other four bits.
  EXPECT_EQ(enabled_count, 16);
}

// A zero staleness bound must fail closed to kNoDriverStation even when the
// snapshot was refreshed at the exact tick timestamp.
// REQ-SAFE-10, REQ-RT-24
TEST(DriverStationReader, ZeroStaleBoundFailsClosedToNoDriverStation) {
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();
  DriverStationReader reader{CallsThrough(gate), ClockThrough(clock), NoReport,
                             kNeverAbandon};
  reader.Start(0);
  gate->SetSample(kA);
  ASSERT_TRUE(gate->Step());
  const ds::DriverStationData view = reader.Read(kT0, /*stale_us=*/0);
  EXPECT_TRUE(view == kNoDriverStation) << Describe(view);
  EXPECT_EQ(reader.refreshed_us(), 0u);
}

// SnapshotDriverStation clamps out-of-range finite joystick axes to [-1, 1]
// and masks button bits past button_count so corrupted or stale HAL values
// cannot emit unbounded setpoints or phantom button presses.
// REQ-SAFE-10
TEST(DriverStationReader,
     SnapshotDriverStationClampsAxesAndMasksPhantomButtons) {
  HAL_Initialize(500, 0);
  struct ResetSim {
    ~ResetSim() {
      frc::sim::DriverStationSim::SetJoystickAxisCount(0, 0);
      frc::sim::DriverStationSim::SetJoystickButtonCount(0, 0);
      frc::sim::DriverStationSim::SetJoystickButtons(0, 0u);
      frc::sim::DriverStationSim::NotifyNewData();
    }
  } reset_sim;

  frc::sim::DriverStationSim::SetJoystickAxisCount(0, 2);
  frc::sim::DriverStationSim::SetJoystickAxis(0, 0, 2.5);
  frc::sim::DriverStationSim::SetJoystickAxis(0, 1, -3.25);
  frc::sim::DriverStationSim::SetJoystickButtonCount(0, 3);
  frc::sim::DriverStationSim::SetJoystickButtons(
      0, (1u << 0) | (1u << 2) | (1u << 3) | (1u << 15) | (1u << 31));
  frc::sim::DriverStationSim::NotifyNewData();

  ds::DriverStationData snapshot{};
  ds::SnapshotDriverStation(snapshot);
  ASSERT_TRUE(snapshot.joysticks[0].connected);
  ASSERT_EQ(snapshot.joysticks[0].axis_count, 2u);
  EXPECT_FLOAT_EQ(snapshot.joysticks[0].axes[0], 1.0f);
  EXPECT_FLOAT_EQ(snapshot.joysticks[0].axes[1], -1.0f);
  EXPECT_EQ(snapshot.joysticks[0].button_count, 3u);
  EXPECT_EQ(snapshot.joysticks[0].buttons, (1u << 0) | (1u << 2));
}

// SnapshotDriverStation sanitizes non-finite HAL axes/match_time and invalid
// match types into safe finite defaults.
// REQ-SAFE-10
TEST(DriverStationReader, SnapshotDriverStationSanitizesNonFiniteHalFields) {
  HAL_Initialize(500, 0);
  struct ResetSim {
    ~ResetSim() {
      frc::sim::DriverStationSim::SetMatchTime(-1.0);
      frc::sim::DriverStationSim::SetMatchType(
          frc::DriverStation::MatchType::kNone);
      frc::sim::DriverStationSim::SetJoystickAxisCount(0, 0);
      frc::sim::DriverStationSim::NotifyNewData();
    }
  } reset_sim;

  frc::sim::DriverStationSim::SetMatchTime(
      std::numeric_limits<double>::quiet_NaN());
  frc::sim::DriverStationSim::SetJoystickAxisCount(0, 2);
  frc::sim::DriverStationSim::SetJoystickAxis(
      0, 0, std::numeric_limits<double>::quiet_NaN());
  frc::sim::DriverStationSim::SetJoystickAxis(
      0, 1, std::numeric_limits<double>::infinity());
  frc::sim::DriverStationSim::NotifyNewData();

  ds::DriverStationData snapshot{};
  ds::SnapshotDriverStation(snapshot);
  EXPECT_TRUE(std::isfinite(snapshot.fms.match_time_s));
  EXPECT_FLOAT_EQ(snapshot.fms.match_time_s, 0.0f);
  ASSERT_TRUE(snapshot.joysticks[0].connected);
  ASSERT_EQ(snapshot.joysticks[0].axis_count, 2u);
  EXPECT_TRUE(std::isfinite(snapshot.joysticks[0].axes[0]));
  EXPECT_FLOAT_EQ(snapshot.joysticks[0].axes[0], 0.0f);
  EXPECT_TRUE(std::isfinite(snapshot.joysticks[0].axes[1]));
  EXPECT_FLOAT_EQ(snapshot.joysticks[0].axes[1], 0.0f);
}

// The HAL control word's bits, as the HAL simulation sets them, reach the
// snapshot as the flags WPILib's getters of them read: attached, FMS,
// enabled, autonomous, test, teleop (neither) and e-stop. So the gateway's
// gate drives exactly while attached, enabled and not e-stopped, an e-stop
// beside the enabled bit included (NetComm may never report both, but the
// decode must not depend on it). Every one of the 64 control words; a
// detached Driver Station's word reads all zero from the HAL, as on the
// RoboRIO, so only the attached half pins the bits beyond the gate.
// REQ-SAFE-02, REQ-SAFE-10
TEST(DriverStationReader, SnapshotDecodesEveryHalControlWordBit) {
  HAL_Initialize(500, 0);
  struct ResetSim {
    ~ResetSim() {
      frc::sim::DriverStationSim::SetDsAttached(true);
      frc::sim::DriverStationSim::SetFmsAttached(false);
      frc::sim::DriverStationSim::SetEnabled(false);
      frc::sim::DriverStationSim::SetEStop(false);
      frc::sim::DriverStationSim::SetAutonomous(false);
      frc::sim::DriverStationSim::SetTest(false);
      frc::sim::DriverStationSim::NotifyNewData();
    }
  } reset_sim;

  int gateway_enabled_count = 0;
  for (uint32_t word = 0; word < 64; ++word) {
    const bool attached = (word & 1u) != 0;
    const bool fms = (word & 2u) != 0;
    const bool enabled = (word & 4u) != 0;
    const bool estop = (word & 8u) != 0;
    const bool autonomous = (word & 16u) != 0;
    const bool test = (word & 32u) != 0;
    SCOPED_TRACE(testing::Message()
                 << "attached " << attached << " fms " << fms << " enabled "
                 << enabled << " estop " << estop << " autonomous "
                 << autonomous << " test " << test);
    frc::sim::DriverStationSim::SetFmsAttached(fms);
    frc::sim::DriverStationSim::SetEnabled(enabled);
    frc::sim::DriverStationSim::SetEStop(estop);
    frc::sim::DriverStationSim::SetAutonomous(autonomous);
    frc::sim::DriverStationSim::SetTest(test);
    // A new-data notification is a Driver Station packet, so it marks the
    // Driver Station attached; detach after it, then refresh as the reader's
    // WPILib calls do.
    frc::sim::DriverStationSim::NotifyNewData();
    frc::sim::DriverStationSim::SetDsAttached(attached);
    frc::DriverStation::RefreshData();

    ds::DriverStationData snapshot{};
    ds::SnapshotDriverStation(snapshot);
    const uint32_t flags = snapshot.fms.flags;
    EXPECT_EQ((flags & ds::kDsAttached) != 0, attached);
    EXPECT_EQ((flags & ds::kEnabled) != 0, enabled && attached);
    const bool gateway_enabled = ds::GatewayEnabled(flags);
    EXPECT_EQ(gateway_enabled, attached && enabled && !estop);
    gateway_enabled_count += gateway_enabled ? 1 : 0;
    if (attached) {
      EXPECT_EQ((flags & ds::kFmsAttached) != 0, fms);
      EXPECT_EQ((flags & ds::kEStop) != 0, estop);
      EXPECT_EQ((flags & ds::kAutonomous) != 0, autonomous);
      EXPECT_EQ((flags & ds::kTest) != 0, test);
      EXPECT_EQ((flags & ds::kTeleop) != 0, !autonomous && !test);
    }
  }
  // Attached, enabled, not e-stopped; FMS, autonomous and test either way.
  EXPECT_EQ(gateway_enabled_count, 8);
}

// Each HAL alliance station reaches the snapshot as its alliance and station
// number, and an unknown one as no alliance and station 0: a swapped
// alliance would run every autonomous path mirrored onto the other side of
// the field.
// REQ-CONTRACT-45
TEST(DriverStationReader, SnapshotNamesEachHalAllianceStation) {
  HAL_Initialize(500, 0);
  struct ResetSim {
    ~ResetSim() {
      frc::sim::DriverStationSim::SetAllianceStationId(
          HAL_AllianceStationID_kRed1);
      frc::sim::DriverStationSim::NotifyNewData();
    }
  } reset_sim;

  struct Case {
    HAL_AllianceStationID hal;
    ds::Alliance alliance;
    uint8_t station;
  };
  constexpr std::array<Case, 7> kCases{{
      {HAL_AllianceStationID_kRed1, ds::Alliance::kRed, 1},
      {HAL_AllianceStationID_kRed2, ds::Alliance::kRed, 2},
      {HAL_AllianceStationID_kRed3, ds::Alliance::kRed, 3},
      {HAL_AllianceStationID_kBlue1, ds::Alliance::kBlue, 1},
      {HAL_AllianceStationID_kBlue2, ds::Alliance::kBlue, 2},
      {HAL_AllianceStationID_kBlue3, ds::Alliance::kBlue, 3},
      {HAL_AllianceStationID_kUnknown, ds::Alliance::kUnknown, 0},
  }};
  for (const auto& c : kCases) {
    SCOPED_TRACE(testing::Message() << "HAL station " << c.hal);
    frc::sim::DriverStationSim::SetAllianceStationId(c.hal);
    frc::sim::DriverStationSim::NotifyNewData();
    ds::DriverStationData snapshot{};
    ds::SnapshotDriverStation(snapshot);
    EXPECT_EQ(snapshot.fms.alliance, c.alliance);
    EXPECT_EQ(snapshot.fms.station, c.station);
  }
}

// Robot.cpp starts the talos-ds helper at SCHED_FIFO priority 5 (below the
// loop thread's priority 10 and above default-scheduled threads, REQ-RT-24)
// with SCHED_RESET_ON_FORK so forked children do not inherit realtime
// scheduling. On Linux, Start(5) attempts SCHED_FIFO | SCHED_RESET_ON_FORK at
// priority 5 and reports the outcome: when granted, the helper runs under
// SCHED_FIFO | SCHED_RESET_ON_FORK at priority 5 and logs that policy and
// priority; when unprivileged (EPERM), the refusal log names priority 5 and
// errno EPERM, and the reader still serves snapshots.
// REQ-RT-24
TEST(DriverStationReader, StartRequestsRealtimePriorityAndReportsOutcome) {
  constexpr int kPriority = 5;
  auto gate = std::make_shared<Gate>();
  const TestClock clock = MakeClock();

  std::mutex report_mutex;
  std::vector<std::string> reports;
#ifdef __linux__
  int observed_policy = -1;
  int observed_priority = -1;
#endif
  DriverStationReader::Calls calls = CallsThrough(gate);
#ifdef __linux__
  calls.refresh = [gate, &report_mutex, &observed_policy,
                   &observed_priority](ds::DriverStationData& out) {
    {
      const std::lock_guard lock{report_mutex};
      if (observed_policy < 0) {
        observed_policy = sched_getscheduler(0);
        sched_param param{};
        if (sched_getparam(0, &param) == 0) {
          observed_priority = param.sched_priority;
        }
      }
    }
    gate->Refresh(out);
  };
#endif

  DriverStationReader reader{std::move(calls), ClockThrough(clock),
                             [&](std::string_view line) {
                               const std::lock_guard lock{report_mutex};
                               reports.emplace_back(line);
                             },
                             kNeverAbandon};
  reader.Start(kPriority);
  gate->SetSample(kA);
  ASSERT_TRUE(gate->Step());
  const ds::DriverStationData view = reader.Read(kT0, kTimeoutUs);
  EXPECT_TRUE(view == kA) << Describe(view);
  reader.Stop();

#ifdef __linux__
  ASSERT_EQ(reports.size(), 1u);
  if (reports[0].find("refused") != std::string::npos) {
    EXPECT_NE(
        reports[0].find("SCHED_FIFO 5 refused, errno " + std::to_string(EPERM)),
        std::string::npos)
        << reports[0];
  } else {
    EXPECT_EQ(observed_policy & ~SCHED_RESET_ON_FORK, SCHED_FIFO)
        << "policy=" << observed_policy << " report=" << reports[0];
    EXPECT_NE(observed_policy & SCHED_RESET_ON_FORK, 0)
        << "missing SCHED_RESET_ON_FORK; policy=" << observed_policy
        << " report=" << reports[0];
    EXPECT_EQ(observed_priority, kPriority) << reports[0];
    EXPECT_EQ(reports[0], "driver station reader SCHED_FIFO 5");
  }
#else
  EXPECT_TRUE(reports.empty());
#endif
}

}  // namespace
