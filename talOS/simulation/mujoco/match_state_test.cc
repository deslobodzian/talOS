// Integration tier (fork/exec, loopback UDP, shared memory, the live
// registry), REQ-DEV-40: the MuJoCo gateway on the 2026 field referees the
// match its mode schedule plays. /sim/state/match reports the periods in order
// and a countdown, the Driver Station packets carry the match time and game
// message, and the live registry row declares what --describe declares, as
// the launcher's live-endpoint check requires. REQ-DEV-43: the same run
// publishes /sim/telemetry/pieces, the field's 504 FUEL every 50 ms.
#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/sim_descriptor.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/protocol/frame.h"

namespace talos {
namespace {

namespace ds = driver_station;

// 0.2 s disabled, 0.4 s of AUTO, then TELEOP until the test stops the
// gateway (RunGateway, once it holds what the cases judge).
constexpr const char* kModeSchedule = "disabled:0.2,auto:0.4,teleop:30";
// A hang bound only, counted from the schedule start: a gateway that never
// gives the data after it ends here, and the cases fail on what it gave. A
// run that gives it is stopped well before.
constexpr const char* kDurationS = "30";
// The rover config's [robot] period_us (testdata/rover/robot.toml).
constexpr uint64_t kPeriodNs = 5'000'000;
// The schedule starts once the gateway keeps time: this many consecutive
// /sim/state/match gaps, each shorter than one and a half periods (no tick
// missed). While the field's FUEL settle a tick can take hundreds of
// milliseconds on a slow host, and a schedule started then would spend
// AUTO's 0.4 s on a handful of ticks.
constexpr int kOnTimeGaps = 20;
// How long RunGateway waits for those gaps, in /sim/state/match sample time
// from the first drained tick. --duration-s counts from the schedule start,
// so until then only this ends a run on a host that never keeps time, with
// a failure saying so, well inside the test's own timeout (size small, 60 s).
constexpr uint64_t kOnTimeWaitNs = 20'000'000'000;
// Before any /sim/state/match tick is read that sample time does not run:
// this many gateway datagrams with no tick read end the run instead, with a
// failure saying so. The gateway sends at least a Driver Station packet
// every 20 ms of its ticks (50 Hz, State on top), so 1000 is at most 20 s of
// an on-time gateway, inside the test's 60 s.
constexpr int kNoTickDatagrams = 1000;

std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}

std::string TempPath(const std::string& name) {
  const char* dir = std::getenv("TEST_TMPDIR");
  return (std::filesystem::path{dir != nullptr ? dir : "/tmp"} / name).string();
}

std::string ReadFile(const std::string& path) {
  std::ifstream file{path};
  return {std::istreambuf_iterator<char>{file}, {}};
}

int BoundUdpSocket(uint16_t* port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) throw std::runtime_error("socket failed");
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t length = sizeof address;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0 ||
      ::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) != 0) {
    ::close(fd);
    throw std::runtime_error("bind failed");
  }
  *port = ntohs(address.sin_port);
  return fd;
}

// A free UDP port below the OS ephemeral range, probed and released, as
// talOS/build/udp_ports.py picks one (docs/TESTING.md §6.4).
uint16_t FreePortBelowEphemeral() {
  constexpr int kBase = 20000;
  constexpr int kSpan = 12000;
  const int start = static_cast<int>(std::random_device{}() % kSpan);
  for (int offset = 0; offset < kSpan; ++offset) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) throw std::runtime_error("socket failed");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    const auto port = static_cast<uint16_t>(kBase + (start + offset) % kSpan);
    address.sin_port = htons(port);
    const bool free =
        ::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof address) == 0;
    ::close(fd);
    if (free) return port;
  }
  throw std::runtime_error("no free UDP port in 20000..31999");
}

class ScopedFd {
 public:
  explicit ScopedFd(int fd) : fd_(fd) {}
  ~ScopedFd() { reset(); }
  ScopedFd(const ScopedFd&) = delete;
  ScopedFd& operator=(const ScopedFd&) = delete;
  int get() const { return fd_; }
  void reset() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

 private:
  int fd_{-1};
};

pid_t WaitNoEintr(pid_t pid, int* status, int options) {
  pid_t waited = -1;
  do {
    waited = ::waitpid(pid, status, options);
  } while (waited < 0 && errno == EINTR);
  return waited;
}

class ScopedChild {
 public:
  explicit ScopedChild(pid_t pid) : pid_(pid) {}
  ~ScopedChild() { KillAndReap(); }
  ScopedChild(const ScopedChild&) = delete;
  ScopedChild& operator=(const ScopedChild&) = delete;

  pid_t pid() const { return pid_; }

  bool TryReap(int* exit_code) {
    if (pid_ <= 0) return true;
    int status = 0;
    if (WaitNoEintr(pid_, &status, WNOHANG) == pid_) {
      pid_ = -1;
      *exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
      return true;
    }
    return false;
  }

  void KillAndReap() {
    if (pid_ > 0) {
      ::kill(pid_, SIGKILL);
      (void)WaitNoEintr(pid_, nullptr, 0);
      pid_ = -1;
    }
  }

 private:
  pid_t pid_{-1};
};

// Removes the gateway's shared-memory segments when running in a test
// namespace (ShmObjectName returns "/~...", matching
// talOS/build/registry_unlink.cc).
void UnlinkTestShm() {
  if (!ShmObjectName(introspect::kRegistryPath).starts_with("/~")) return;
  ::shm_unlink(ShmObjectName(::sim::topics::kState).c_str());
  ::shm_unlink(ShmObjectName(::sim::topics::kMatchState).c_str());
  ::shm_unlink(ShmObjectName(::sim::topics::kPieces).c_str());
  introspect::RegistryMapping::unlink();
}

class ShmCleanupGuard {
 public:
  ShmCleanupGuard() = default;
  ~ShmCleanupGuard() { UnlinkTestShm(); }
  ShmCleanupGuard(const ShmCleanupGuard&) = delete;
  ShmCleanupGuard& operator=(const ShmCleanupGuard&) = delete;
};

int RunDescribe(const std::string& binary, const std::string& out_path) {
  std::string prog = binary;
  std::string flag = "--describe";
  std::array<char*, 3> argv = {prog.data(), flag.data(), nullptr};
  const pid_t pid = ::fork();
  if (pid < 0) throw std::runtime_error("fork failed");
  if (pid == 0) {
    const int fd = ::open(out_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0 || ::dup2(fd, STDOUT_FILENO) < 0) ::_exit(126);
    if (fd != STDOUT_FILENO) ::close(fd);
    ::execv(argv[0], argv.data());
    ::_exit(127);
  }
  int status = 0;
  if (WaitNoEintr(pid, &status, 0) != pid) return -1;
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

using Endpoint = std::tuple<std::string, int, uint32_t, uint32_t, uint32_t>;

// What the launcher's live-endpoint check (EndpointMismatch) compares: kind,
// name, size, alignment and the linted flags, timers left out, sorted.
template <typename Source>
std::vector<Endpoint> Endpoints(const std::vector<Source>& sources) {
  constexpr uint32_t kLinted =
      introspect::naming::kSourceFlagExternal |
      introspect::naming::kSourceFlagOptional |
      introspect::naming::kSourceFlagObserver |
      introspect::naming::kSourceFlagUntargetedOutputs |
      introspect::naming::kSourceFlagOperatorArming |
      introspect::naming::kSourceFlagInternalDriverStation;
  std::vector<Endpoint> out;
  for (const auto& source : sources) {
    if (source.kind == event::SourceKind::TIMER) continue;
    out.emplace_back(source.name, static_cast<int>(source.kind),
                     source.message_bytes, source.alignment,
                     source.flags & kLinted);
  }
  std::sort(out.begin(), out.end());
  return out;
}

// One run on the 2026 field. It starts with no schedule start; the first
// Driver Station packet received attaches the /sim/state/match and
// /sim/telemetry/pieces subscribers, and once the drained /sim/state/match
// ticks show the gateway keeping time (kOnTimeGaps), the newest sets the
// schedules' time zero 100 ms past that tick.
struct MatchRun {
  std::vector<ds::DriverStationData> packets;  // from time zero on
  std::vector<::sim::MatchState> matches;
  std::vector<::sim::GamePieces> pieces;
  std::optional<introspect::NodeSnapshot> row;  // with the topics counted
  uint64_t start_us{0};
  int status{-1};
  std::string log;
  // Set when the gateway never kept time (kOnTimeWaitNs): the run then has
  // no schedule start, and the cases have nothing to judge.
  std::string never_kept_time;
};

// The rover's config with `[simulation.mujoco] sleeping = true`, beside a
// copy of its model, so resting FUEL sleeps and a tick costs what the awake
// trees cost, as a user's config does (README.md "When the host cannot hold
// real time"). Until the dropped FUEL have settled and slept, a tick on a
// slow host (a sanitizer build) can still overrun its period many times
// over, which is why RunGateway starts the schedule only once the gateway
// keeps time. Nothing judged here reads a FUEL's motion: the periods and their
// countdown, the Driver Station packets against their tick's match, the
// pieces message's count and cadence and the live row are the same asleep.
std::string SleepingRoverConfig() {
  const std::filesystem::path source{Runfile("ROVER_CONFIG")};
  const std::filesystem::path dir{TempPath("rover")};
  std::filesystem::create_directories(dir);
  std::filesystem::copy_file(source.parent_path() / "rover.xml",
                             dir / "rover.xml",
                             std::filesystem::copy_options::overwrite_existing);
  const std::string toml = ReadFile(source.string());
  // [simulation.mujoco] is the file's last table; the key goes into it.
  const std::size_t table = toml.rfind("[simulation.mujoco]\n");
  if (table == std::string::npos ||
      toml.find('[', table + 1) != std::string::npos) {
    throw std::runtime_error("rover config: [simulation.mujoco] is not last");
  }
  {
    std::ofstream out{dir / "robot.toml"};
    out << toml << (!toml.empty() && toml.back() != '\n' ? "\n" : "")
        << "sleeping = true\n";
    if (!out.good()) {
      throw std::runtime_error("failed to write " +
                               (dir / "robot.toml").string());
    }
  }
  return (dir / "robot.toml").string();
}

MatchRun RunGateway() {
  MatchRun run;
  // Unlink the test-namespaced segments last, after subscribers are closed and
  // the child is reaped, on both normal exit and exceptions.
  ShmCleanupGuard shm_cleanup;
  const std::string start_file = TempPath("schedule_start");
  std::filesystem::remove(start_file);
  uint16_t receive_port = 0;
  ScopedFd receiver(BoundUdpSocket(&receive_port));
  timeval timeout{.tv_sec = 0, .tv_usec = 50'000};
  ::setsockopt(receiver.get(), SOL_SOCKET, SO_RCVTIMEO, &timeout,
               sizeof timeout);

  const std::string log = TempPath("gateway.log");
  std::vector<std::string> args{Runfile("MUJOCO_GATEWAY"),
                                "--config",
                                SleepingRoverConfig(),
                                "--port",
                                std::to_string(FreePortBelowEphemeral()),
                                "--remote-port",
                                std::to_string(receive_port),
                                "--schedule-start-file",
                                start_file,
                                "--mode-schedule",
                                kModeSchedule,
                                "--duration-s",
                                kDurationS};
  std::vector<char*> argv;
  argv.reserve(args.size() + 1);
  for (auto& arg : args) argv.push_back(arg.data());
  argv.push_back(nullptr);

  const pid_t pid = ::fork();
  if (pid < 0) throw std::runtime_error("fork failed");
  if (pid == 0) {
    const int log_fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (log_fd < 0 || ::dup2(log_fd, STDOUT_FILENO) < 0 ||
        ::dup2(log_fd, STDERR_FILENO) < 0) {
      ::_exit(126);
    }
    if (log_fd != STDOUT_FILENO && log_fd != STDERR_FILENO) ::close(log_fd);
    ::close(receiver.get());
    ::execv(argv[0], argv.data());
    ::_exit(127);
  }
  ScopedChild child(pid);
  std::optional<ipc::Subscriber<::sim::MatchState>> subscriber;
  std::optional<ipc::Subscriber<::sim::GamePieces>> pieces;
  // Consecutive on-time gaps at the end of run.matches (kOnTimeGaps), and
  // the longest such run seen.
  int on_time_gaps = 0;
  int longest_on_time_gaps = 0;
  const auto drain = [&] {
    if (subscriber) {
      while (const auto message = subscriber->read_next()) {
        if (!run.matches.empty()) {
          const uint64_t gap_ns = message->message.sample_time_ns() -
                                  run.matches.back().sample_time_ns();
          on_time_gaps =
              gap_ns > 0 && gap_ns < kPeriodNs * 3 / 2 ? on_time_gaps + 1 : 0;
          longest_on_time_gaps = std::max(longest_on_time_gaps, on_time_gaps);
        }
        run.matches.push_back(message->message);
      }
    }
    if (pieces) {
      while (const auto message = pieces->read_next()) {
        run.pieces.push_back(message->message);
      }
    }
  };
  // The run ends on data, not on the clock, so a slow host (a sanitizer
  // build) gives the cases the same sample, only later. It holds enough
  // once it has:
  // - at least two TELEOP messages in /sim/state/match
  //   (PublishesThePeriodsInOrderCountingDown: None, AUTO and TELEOP, each
  //   counting down);
  // - a TELEOP Driver Station packet (DriverStationPacketsCarryTheirTicksMatch
  //   judges the first one; every packet's match comes with the last drain);
  // - the live registry row (LiveRowDeclaresWhatDescribeDeclares);
  // - 11 pieces messages stamped at or after the first recorded tick
  //   (PublishesThePiecesEveryTenthTick: 10 checked gaps).
  const auto holds_enough = [&] {
    const auto teleop_matches = std::count_if(
        run.matches.begin(), run.matches.end(),
        [](const auto& m) { return m.period() == ::sim::MatchPeriod::Teleop; });
    const bool teleop_packet = std::any_of(
        run.packets.begin(), run.packets.end(),
        [](const auto& p) { return (p.fms.flags & ds::kTeleop) != 0; });
    const auto recorded = std::count_if(
        run.pieces.begin(), run.pieces.end(), [&](const auto& message) {
          return !run.matches.empty() &&
                 message.sample_time_ns() >=
                     run.matches.front().sample_time_ns();
        });
    return teleop_matches >= 2 && teleop_packet && run.row.has_value() &&
           recorded >= 11;
  };
  // The counts only bound a hang: 200 receives that time out (10 s without
  // a datagram), or 20000 datagrams (at least 80 s of State at 200 Hz and
  // Driver Station packets at 50 Hz). Inside the test's 60 s, a run ends
  // first on kNoTickDatagrams before any tick is read, then on kOnTimeWaitNs
  // of sample time, then on --duration-s.
  int idle = 0;
  int received = 0;
  bool stopped = false;
  std::array<uint8_t, protocol::kMaxFrameSize> buffer{};
  while (idle < 200 && received < 20000) {
    drain();
    // Write schedule_start only after the subscriber has read kOnTimeGaps
    // consecutive on-time /sim/state/match gaps (the gateway keeps time, so
    // AUTO's 0.4 s spans its ticks), anchored 100 ms past the newest tick so
    // a host stall cannot put start_us before the subscriber's first tick or
    // in the past. Until then --duration-s does not run: kOnTimeWaitNs of
    // sample time ends the wait once ticks are read, kNoTickDatagrams before.
    if (run.matches.empty() && received >= kNoTickDatagrams) {
      run.never_kept_time = "the gateway never published /sim/state/match: " +
                            std::to_string(received) +
                            " datagrams without a tick read";
      break;
    }
    if (run.start_us == 0 && !run.matches.empty() &&
        run.matches.back().sample_time_ns() -
                run.matches.front().sample_time_ns() >=
            kOnTimeWaitNs) {
      run.never_kept_time =
          "the gateway never kept time: " +
          std::to_string(kOnTimeWaitNs / 1'000'000'000) +
          " s of /sim/state/match sample time without " +
          std::to_string(kOnTimeGaps) +
          " consecutive gaps under 1.5 periods; the longest run was " +
          std::to_string(longest_on_time_gaps) + " gaps, in " +
          std::to_string(run.matches.size()) + " ticks";
      break;
    }
    if (run.start_us == 0 && on_time_gaps >= kOnTimeGaps) {
      run.start_us = run.matches.back().sample_time_ns() / 1000 + 100'000;
      const std::string partial = start_file + ".partial";
      {
        std::ofstream out{partial};
        out << run.start_us * 1000 << "\n";
        if (!out.good()) {
          throw std::runtime_error("failed to write " + partial);
        }
      }
      std::filesystem::rename(partial, start_file);
    }
    if (!stopped && holds_enough()) {
      // The launcher's stop (talOS/launcher kStopSignal); the gateway's stop
      // handlers end its loop and it exits 0.
      ::kill(child.pid(), SIGINT);
      stopped = true;
    }
    if (!run.row) {
      if (const auto reader = introspect::RegistryReader::open()) {
        for (const auto& row : reader->nodes()) {
          if (row.pid != static_cast<uint64_t>(child.pid()) || !row.alive) {
            continue;
          }
          int counted = 0;
          for (const auto& source : row.sources) {
            if ((source.name == ::sim::topics::kMatchState ||
                 source.name == ::sim::topics::kPieces) &&
                source.events > 0) {
              ++counted;
            }
          }
          if (counted == 2) run.row = row;
        }
      }
    }
    const ssize_t n = ::recv(receiver.get(), buffer.data(), buffer.size(), 0);
    if (n > 0) {
      ++received;
      protocol::DecodedFrame frame;
      ds::DriverStationData data;
      if (protocol::DecodeFrame(buffer.data(), static_cast<std::size_t>(n),
                                &frame) == protocol::DecodeStatus::kOk &&
          frame.header.type == protocol::FrameType::kDriverStation &&
          ds::Decode({frame.payload, frame.payload_size}, data)) {
        if (!subscriber) {
          subscriber.emplace(::sim::topics::kMatchState);
          pieces.emplace(
              ::sim::topics::kPieces,
              RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                          .read_mode = ReadMode::SEQUENCE},
              hardware::sim::kPiecesSlots);
        }
        if (run.start_us != 0 && data.sample_time_us >= run.start_us) {
          run.packets.push_back(data);
        }
      }
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    ++idle;
    if (child.TryReap(&run.status)) break;
  }
  child.KillAndReap();
  drain();
  pieces.reset();
  subscriber.reset();
  receiver.reset();
  run.log = ReadFile(log);
  return run;
}

class MujocoGatewayMatch : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    run_ = new MatchRun(RunGateway());
    // gtest then fails the suite and skips its cases.
    if (!run_->never_kept_time.empty()) {
      ADD_FAILURE() << run_->never_kept_time << "\n" << run_->log;
    }
  }
  static void TearDownTestSuite() {
    delete run_;
    run_ = nullptr;
  }
  static MatchRun* run_;
};
MatchRun* MujocoGatewayMatch::run_ = nullptr;

// /sim/state/match walks the schedule's match: None, then AUTO and TELEOP,
// each counting its time down.
TEST_F(MujocoGatewayMatch, PublishesThePeriodsInOrderCountingDown) {
  ASSERT_EQ(run_->status, 0) << run_->log;
  std::vector<::sim::MatchPeriod> periods;
  for (const auto& match : run_->matches) {
    if (periods.empty() || periods.back() != match.period()) {
      periods.push_back(match.period());
    }
  }
  EXPECT_EQ(periods,
            (std::vector<::sim::MatchPeriod>{::sim::MatchPeriod::None,
                                             ::sim::MatchPeriod::Autonomous,
                                             ::sim::MatchPeriod::Teleop}))
      << run_->log;
  int auto_countdowns = 0;
  int teleop_countdowns = 0;
  for (std::size_t i = 1; i < run_->matches.size(); ++i) {
    const auto& before = run_->matches[i - 1];
    const auto& now = run_->matches[i];
    if (now.period() != before.period() ||
        now.period() == ::sim::MatchPeriod::None) {
      continue;
    }
    EXPECT_LT(now.period_remaining_us(), before.period_remaining_us())
        << "message " << i;
    EXPECT_GT(now.sample_time_ns(), before.sample_time_ns()) << "message " << i;
    if (now.period() == ::sim::MatchPeriod::Autonomous) ++auto_countdowns;
    if (now.period() == ::sim::MatchPeriod::Teleop) ++teleop_countdowns;
  }
  EXPECT_GT(auto_countdowns, 0) << run_->log;
  EXPECT_GT(teleop_countdowns, 0) << run_->log;
}

// Every Driver Station packet carries the match of the tick it went out on
// (the /sim/state/match message of the same node-clock time): its period's
// time left and, in TELEOP, the alliance inactive first. The first TELEOP
// packet, sent on the tick the mode changes, already carries TELEOP's.
TEST_F(MujocoGatewayMatch, DriverStationPacketsCarryTheirTicksMatch) {
  ASSERT_EQ(run_->status, 0) << run_->log;
  std::map<uint64_t, ::sim::MatchState> by_time;
  for (const auto& match : run_->matches) {
    by_time.emplace(match.sample_time_ns(), match);
  }
  bool first_teleop = true;
  int teleop = 0;
  for (const auto& packet : run_->packets) {
    const auto it = by_time.find(packet.sample_time_us * 1000);
    ASSERT_NE(it, by_time.end())
        << "no /sim/state/match at " << packet.sample_time_us << " us";
    const ::sim::MatchState& match = it->second;
    // As the game converts it (fields/rebuilt_2026/rules.cc Fms).
    EXPECT_EQ(packet.fms.match_time_s,
              static_cast<float>(
                  static_cast<double>(match.period_remaining_us()) / 1e6))
        << packet.sample_time_us << " us";
    const std::string message = packet.fms.game_specific_message;
    if (match.period() == ::sim::MatchPeriod::Teleop) {
      EXPECT_EQ(message, match.blue_inactive_first() ? "B" : "R");
    } else {
      EXPECT_EQ(message, "");
    }
    if ((packet.fms.flags & ds::kTeleop) == 0) continue;
    ++teleop;
    if (first_teleop) {
      first_teleop = false;
      // Sound whatever the tick's step count: the rules observe the input
      // when the plant gets it (WorldRules::ObserveMatch), before any step.
      EXPECT_EQ(match.period(), ::sim::MatchPeriod::Teleop);
      EXPECT_GT(packet.fms.match_time_s, 140.0F - 0.0101F)
          << "TELEOP's time, less at most two 5 ms steps";
    }
  }
  EXPECT_GT(teleop, 0) << run_->log;
}

// REQ-DEV-43: /sim/telemetry/pieces carries the field's 504 FUEL on every
// 10th tick: each message is stamped with a tick's /sim/state/match time,
// and nine ticks' matches lie between two messages (50 ms at 5 ms ticks;
// the run's real-time jitter moves the stamps, not the count).
TEST_F(MujocoGatewayMatch, PublishesThePiecesEveryTenthTick) {
  ASSERT_EQ(run_->status, 0) << run_->log;
  ASSERT_GE(run_->pieces.size(), 10u) << run_->log;
  std::vector<uint64_t> ticks;
  ticks.reserve(run_->matches.size());
  for (const auto& match : run_->matches)
    ticks.push_back(match.sample_time_ns());
  int checked = 0;
  for (std::size_t i = 0; i < run_->pieces.size(); ++i) {
    EXPECT_EQ(run_->pieces[i].pieces_count(), 504u) << "message " << i;
    if (i == 0) continue;
    const uint64_t from = run_->pieces[i - 1].sample_time_ns();
    const uint64_t to = run_->pieces[i].sample_time_ns();
    if (ticks.empty() || from < ticks.front()) continue;
    ASSERT_TRUE(std::binary_search(ticks.begin(), ticks.end(), to))
        << "message " << i << " is stamped with no tick's time";
    const auto between = std::upper_bound(ticks.begin(), ticks.end(), from);
    const auto at = std::lower_bound(ticks.begin(), ticks.end(), to);
    EXPECT_EQ(at - between, 9) << "message " << i;
    ++checked;
  }
  EXPECT_GE(checked, 10) << run_->log;
}

// The launcher refuses a run whose live endpoints differ from its --describe
// probe: /sim/state/match and /sim/telemetry/pieces are in both, with their
// schemas, and the row counts what was published on each.
TEST_F(MujocoGatewayMatch, LiveRowDeclaresWhatDescribeDeclares) {
  ASSERT_EQ(run_->status, 0) << run_->log;
  const std::string out_path = TempPath("describe.out");
  ASSERT_EQ(RunDescribe(Runfile("MUJOCO_GATEWAY"), out_path), 0);
  introspect::Description described;
  std::string error;
  ASSERT_TRUE(
      introspect::DescribeReader::Parse(ReadFile(out_path), described, error))
      << error;
  const auto expect_topic = [&described](std::string_view name,
                                         const schema::Identity& schema,
                                         std::size_t bytes) {
    const auto topic = std::find_if(
        described.sources.begin(), described.sources.end(),
        [name](const auto& source) { return source.name == name; });
    ASSERT_NE(topic, described.sources.end()) << name;
    EXPECT_EQ(topic->schema, schema.name) << name;
    EXPECT_EQ(topic->schema_hash, schema.hash) << name;
    EXPECT_EQ(topic->message_bytes, bytes) << name;
  };
  expect_topic(::sim::topics::kMatchState, schema::Of<::sim::MatchState>(),
               sizeof(::sim::MatchState));
  expect_topic(::sim::topics::kPieces, schema::Of<::sim::GamePieces>(),
               sizeof(::sim::GamePieces));
  ASSERT_TRUE(run_->row.has_value()) << run_->log;
  EXPECT_EQ(Endpoints(run_->row->sources), Endpoints(described.sources));
}

}  // namespace
}  // namespace talos
