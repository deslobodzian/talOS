#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string_view>
#include <thread>

#include "driver_station/driver_station.h"

namespace talos::driver_station {

// Copies WPILib's HAL cache (flags, alliance, match info, joysticks) into
// `out` via HAL getters only (no NetComm call). Call on the single refresher
// thread between HAL_RefreshDSData calls so every field matches one refresh.
// Leaves `sample_time_us`, `mode_since_us`, and `boot_id` at 0.
void SnapshotDriverStation(DriverStationData& out);

// SnapshotDriverStation stamped with `now_us`: a desktop test's view of the
// packet after its own refresh.
DriverStationData SampleDriverStation(uint64_t now_us);

}  // namespace talos::driver_station

namespace talos::rio {

// The mode the program reports to the Driver Station (HAL_ObserveUserProgram*),
// which it displays.
enum class ProgramMode : uint8_t { kDisabled, kAutonomous, kTeleop, kTest };

// The mode to report for Driver Station flags (DsFlags): disabled unless
// driver_station::GatewayEnabled (the gateway's enable gate, which the link
// tick runs), else autonomous, test or teleop, in that order, as TimedRobot
// reports them.
constexpr ProgramMode ProgramModeOf(uint32_t flags) {
  if (!driver_station::GatewayEnabled(flags)) return ProgramMode::kDisabled;
  if ((flags & driver_station::kAutonomous) != 0) {
    return ProgramMode::kAutonomous;
  }
  if ((flags & driver_station::kTest) != 0) return ProgramMode::kTest;
  return ProgramMode::kTeleop;
}

// Lock-free Driver Station view for the RoboRIO loop thread (see README.md).
//
// A helper thread (`talos-ds`) owns every NetComm call (`HAL_RefreshDSData`,
// `HAL_ObserveUserProgram*`) so NetComm never blocks the loop thread. One-
// refresher rule: only WpilibCalls() refreshes HAL DS data; desktop sim
// (`SimDriverStation`) queues data via HALSIM_NotifyDriverStationNewData.
// Snapshots cross from helper to loop via a lock-free triple buffer (one atomic
// exchange per publish/take). Read() fails closed to a neutral snapshot when no
// refresh completed within `stale_us`. Stop() waits up to `stop_bound` before
// abandoning a blocked helper, whose state is isolated in `shared_`.
class DriverStationReader {
 public:
  // Helper callbacks: `wait` blocks until a DS packet or kWaitTimeoutUs; `wake`
  // unblocks `wait` from Stop(); `refresh` updates HAL cache and snapshots into
  // `out`; `observe` reports ProgramMode. `refresh` and `observe` may block.
  struct Calls {
    std::function<void()> wait;
    std::function<void()> wake;
    std::function<void(driver_station::DriverStationData& out)> refresh;
    std::function<void(ProgramMode)> observe;
  };
  // Microseconds on the loop's clock (steady_clock).
  using Clock = std::function<uint64_t()>;
  // Console line reporter (called from helper start or Start/Stop caller).
  using Report = std::function<void(std::string_view line)>;

  // Max wait before refreshing anyway (keeps view fresh with no DS attached).
  static constexpr uint64_t kWaitTimeoutUs = 20'000;
  // Report ProgramMode only while the loop's last Read is within this window.
  static constexpr uint64_t kLoopTickWindowUs = 20'000;
  // Max Stop() wait before abandoning a helper stuck inside NetComm.
  static constexpr std::chrono::microseconds kStopBound{100'000};

  DriverStationReader(Calls calls, Clock clock, Report report,
                      std::chrono::microseconds stop_bound = kStopBound);
  ~DriverStationReader();
  DriverStationReader(const DriverStationReader&) = delete;
  DriverStationReader& operator=(const DriverStationReader&) = delete;

  // WPILib HAL new-data event wait, RefreshData + SnapshotDriverStation, and
  // HAL_ObserveUserProgram*.
  static Calls WpilibCalls();

  // Starts `talos-ds`. `realtime_priority` 1-99 requests SCHED_FIFO with
  // SCHED_RESET_ON_FORK on Linux (0 keeps caller scheduling). Thread creation
  // failure is reported and Read() stays neutral. Not restartable after Stop().
  void Start(int realtime_priority);
  void Stop();

  // Loop thread, once per tick (wait-free, lock-free): returns latest snapshot
  // or neutral if older than `stale_us`. Reference valid until next Read().
  const driver_station::DriverStationData& Read(uint64_t now_us,
                                                uint64_t stale_us);
  // Refresh timestamp (loop clock) of the last Read(), or 0 if neutral
  // (REQ-RT-25).
  uint64_t refreshed_us() const { return refreshed_us_; }

 private:
  // No Read yet.
  static constexpr uint64_t kNever = std::numeric_limits<uint64_t>::max();
  // The middle slot's index, and the bit that says the helper has put a
  // snapshot there the loop has not taken.
  static constexpr uint8_t kIndexMask = 0x3;
  static constexpr uint8_t kFresh = 0x4;

  struct Snapshot {
    bool refreshed{false};
    uint64_t refreshed_us{0};
    driver_station::DriverStationData data{};
  };

  struct Shared {
    Calls calls;
    Clock clock;
    Report report;
    int realtime_priority{0};
    // The triple buffer. The helper owns one slot (it starts with 0), the
    // loop one (front_, 2), and `middle` names the third, with kFresh while
    // it holds a snapshot the loop has not taken. Each side writes or reads
    // only the slot it owns; the exchanges on `middle` hand slots over.
    std::array<Snapshot, 3> slots{};
    std::atomic<uint8_t> middle{1};
    // The loop's last Read time, or kNever.
    std::atomic<uint64_t> tick_us{kNever};
    std::atomic<bool> stop{false};
    std::mutex mutex;
    std::condition_variable exit;
    bool exited{false};  // under mutex
  };

  // The helper. Touches only `shared`, so it can be abandoned.
  static void Run(const std::shared_ptr<Shared>& shared);

  const std::shared_ptr<Shared> shared_;
  const std::chrono::microseconds stop_bound_;
  // The loop's slot.
  uint8_t front_{2};
  // The loop's: refreshed_us().
  uint64_t refreshed_us_{0};
  std::thread thread_;
};

}  // namespace talos::rio
