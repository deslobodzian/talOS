#pragma once

// Shared test harness, stub builders, manifest/registry readers, and
// supervision event waits for the launcher supervision test suites.

#include <sys/types.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <initializer_list>
#include <stop_token>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/testdata/supervision_events.h"
#include "talOS/process/test_support.h"

namespace talos::launcher::supervision_testing {

// A session that ends on an event, not a duration, sets this to bound hangs.
inline constexpr int kHangSeconds = 20;
inline constexpr std::array<const char*, 3> kCoreNodes{"hardware_node", "alpha",
                                                       "beta"};

// Stop trap paired with kLoopUntilStopped: exits 0 on SIGINT or SIGTERM and
// terminates the background sleep so it cannot linger or hold pipes open.
inline constexpr std::string_view kStopTrap =
    "trap 'p=${_sleep_pid:-$!}; [ -n \"$p\" ] && kill \"$p\" 2>/dev/null; "
    "exit 0' INT TERM\n";

// Tail that runs until stopped; only safe after an active INT/TERM trap.
inline constexpr std::string_view kLoopUntilStopped =
    "while :; do sleep 86400 </dev/null >/dev/null 2>&1 & _sleep_pid=$!; "
    "wait $_sleep_pid; done\n";

inline constexpr std::string_view kRunUntilStopped =
    "trap 'p=${_sleep_pid:-$!}; [ -n \"$p\" ] && kill \"$p\" 2>/dev/null; "
    "exit 0' INT TERM\n"
    "while :; do sleep 86400 </dev/null >/dev/null 2>&1 & _sleep_pid=$!; "
    "wait $_sleep_pid; done\n";

std::string ReadIfExists(const std::filesystem::path& path);
std::vector<std::string> ReadLines(const std::filesystem::path& path);
std::string MemberTarget(std::string_view node);
introspect::Description EmptyDescription(std::string_view node);
std::string NodeStubScript(std::string_view node, std::string_view body,
                           bool answers_describe = true);
std::string RecordLogArgThen(const std::string& record,
                             std::string_view ending);
std::string TrappedRun(const std::string& record, std::string_view then);
std::string BridgeRun(const std::string& record, std::string_view then);
std::string ManifestEntry(const std::string& manifest, std::string_view name);
std::vector<std::string> ManifestRuns(const std::string& manifest,
                                      std::string_view name);
int64_t EntryInteger(const std::string& entry, std::string_view key);
bool HasReason(std::string_view run, std::string_view reason);
bool IsRunning(std::string_view run);
std::chrono::nanoseconds SessionLength(const std::string& manifest);
bool Running(const std::string& manifest);
bool Registered(std::string_view name, uint64_t session);
bool RegisteredPid(std::string_view name, uint64_t session, pid_t pid);
pid_t ParsePidLine(std::string_view line);

[[nodiscard]] bool WaitFor(const std::stop_token& stop,
                           const std::function<bool()>& done,
                           std::chrono::steady_clock::duration bound =
                               std::chrono::seconds{kHangSeconds});

[[nodiscard]] bool ObserveTwoPasses(const std::stop_token& stop,
                                    testing::SupervisionPasses& passes);

[[nodiscard]] bool SessionEndedWhileHeld(const std::stop_token& stop);

bool AdvanceClockWithHealthyNodes(const std::stop_token& stop,
                                  testing::SteppedClock& clock,
                                  testing::SupervisionPasses& passes,
                                  uint64_t session, SupervisionTime& now,
                                  SupervisionTime target);

// Self-cleaning test harness for Launcher supervision sessions.
struct SupervisionEnv {
  talos::testing::ScopedTempDir dir;
  LauncherOptions options;

  explicit SupervisionEnv(std::string_view robot_keys = {});

  std::string file(std::string_view name) const;
  std::string run_dir() const;
  std::string manifest_path() const;
  std::string talos_log_path() const;
  std::string manifest() const;
  std::string talos_log() const;

  std::string SetStub(std::string_view node, std::string_view body,
                      bool answers_describe = true);
  void SetStubs(std::initializer_list<std::string_view> nodes,
                std::string_view body);
  std::string SetDescribedStub(std::string_view node,
                               const introspect::Description& desc,
                               std::string_view body);

  void MakeAlphaNonCritical();
  void SetAlphaInt(std::string_view key, int value);
  void SetNoDeadlines(int duration_s = 3600);
  void SetHourPlusDeadlines();

  void UseDeliveryLoss(std::string_view node, std::string_view spec,
                       std::string_view prefix = {},
                       bool extra_log_null = false);
  void UseHealthyRegisteringNodes();

  int Run() const;
  int RunUntil(const std::function<bool(const std::string&)>& ready,
               std::string& seen) const;
};

// RAII systemd NOTIFY_SOCKET capture with optional WATCHDOG_USEC env binding.
class NotifySocket {
 public:
  explicit NotifySocket(const char* watchdog_usec = nullptr,
                        bool set_env = true);
  ~NotifySocket();
  NotifySocket(const NotifySocket&) = delete;
  NotifySocket& operator=(const NotifySocket&) = delete;

  int fd() const { return fd_; }
  const std::string& path() const { return path_; }

  std::string Receive(int timeout_ms) const;
  void Drain() const;

 private:
  testing::SocketDir dir_;
  std::string path_ = dir_.Path("notify");
  int fd_{-1};
  bool set_env_{false};
  bool set_watchdog_{false};
};

}  // namespace talos::launcher::supervision_testing
