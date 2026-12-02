// hardware_node --describe, the launcher's probe of the bridge, run as the
// launcher runs it: a child process, on real loopback ports. Integration tier
// (docs/TESTING.md §2).
#include "talOS/introspection/describe.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "bridge/topics.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/bridge/node_test_support.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/registry.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware {
namespace {

using bridge_test::kTrustToml;
using bridge_test::Release;
using bridge_test::ReservePort;

// For its scope, a segment no process can open under each of `topics` in
// namespace `ns`: empty and with no permissions, so a create finds the name
// taken and an attach is refused. A process that opens one fails; one that
// unlinks one removes it. A segment created and unlinked again within one run
// leaves no trace afterwards; a trap catches that open while it happens.
class ShmTraps {
 public:
  ShmTraps(const std::string& ns, const std::vector<std::string>& topics) {
    for (const std::string& topic : topics) {
      const std::string shm = ShmObjectName(topic, ns);
      const int fd = ::shm_open(shm.c_str(), O_CREAT | O_EXCL | O_RDWR, 0);
      if (fd < 0) {
        throw std::runtime_error("cannot place a trap at " + topic + " (" +
                                 shm + "): " + std::strerror(errno));
      }
      ::close(fd);
      traps_.emplace_back(topic, shm);
    }
  }
  ~ShmTraps() {
    for (const auto& [topic, shm] : traps_) ::shm_unlink(shm.c_str());
  }
  ShmTraps(const ShmTraps&) = delete;
  ShmTraps& operator=(const ShmTraps&) = delete;
  ShmTraps(ShmTraps&&) = delete;
  ShmTraps& operator=(ShmTraps&&) = delete;

  // The topics whose trap is gone.
  std::vector<std::string> removed() const {
    std::vector<std::string> out;
    for (const auto& [topic, shm] : traps_) {
      errno = 0;
      const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
      if (fd >= 0) ::close(fd);
      if (fd < 0 && errno == ENOENT) out.push_back(topic);
    }
    return out;
  }

 private:
  std::vector<std::pair<std::string, std::string>> traps_;
};

// The names in `directory`, sorted.
std::vector<std::string> Entries(const std::string& directory) {
  std::vector<std::string> names;
  for (const auto& entry : std::filesystem::directory_iterator{directory}) {
    names.push_back(entry.path().filename().string());
  }
  std::sort(names.begin(), names.end());
  return names;
}

// The launcher probes the bridge with --describe before it spawns anything,
// and may do so while a session's bridge runs. The probe must hold nothing
// that bridge holds: it answers with its endpoints while its UDP port is
// already bound (by this test, as a running bridge would bind it), sends
// nothing to the controller, opens none of the topics it declares (each
// trapped in a namespace no other process uses), and leaves no registry row
// or lock file. Without --sim, as on the robot.
// REQ-CONTRACT-12
TEST(HardwareNodeDescribe, OpensNoSocketSharedMemoryOrRegistry) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  ASSERT_TRUE(runfiles) << error;
  const char* location = std::getenv("HARDWARE_NODE");
  ASSERT_NE(location, nullptr);
  const std::string executable = runfiles->Rlocation(location);

  const std::string base = ::testing::TempDir();
  const std::string config_path = base + "describe_test.toml";
  std::ofstream{config_path} << kTrustToml;
  // The child's namespace: its TEST_TMPDIR, which with TALOS_SHM_NAMESPACE
  // unset names its shared memory and holds its lock files.
  std::string ns = base + "describe_ns_XXXXXX";
  ASSERT_NE(::mkdtemp(ns.data()), nullptr) << std::strerror(errno);
  const std::vector<std::string> before = Entries(ns);

  // The controller's end, to catch a datagram, and the bridge's own port,
  // held for the probe's whole run.
  std::uint16_t gateway_port = 0;
  std::uint16_t node_port = 0;
  int gateway_reservation = ReservePort(gateway_port);
  int node_reservation = ReservePort(node_port);
  const bool reserved = gateway_reservation >= 0 && node_reservation >= 0;
  Release(gateway_reservation);
  if (!reserved) Release(node_reservation);
  ASSERT_TRUE(reserved);
  protocol::RuntimeUdpPeer gateway;
  ASSERT_EQ(gateway.Open("127.0.0.1", gateway_port, "127.0.0.1", node_port),
            protocol::UdpStatus::kOk);

  const std::vector<std::string> trapped{kStateTopic,
                                         kCommandTopic,
                                         kDriverStationTopic,
                                         ::bridge::topics::kStatus,
                                         RequestTopic("drivetrain"),
                                         RequestTopic("intake")};
  std::optional<ShmTraps> traps{std::in_place, ns, trapped};

  const std::string output_path = base + "describe_output.json";
  const std::vector<std::string> args{executable,
                                      "--config",
                                      config_path,
                                      "--remote",
                                      "127.0.0.1",
                                      "--remote-port",
                                      std::to_string(gateway_port),
                                      "--local-port",
                                      std::to_string(node_port),
                                      "--describe"};
  std::vector<char*> argv;
  argv.reserve(args.size() + 1);
  for (const auto& arg : args) argv.push_back(const_cast<char*>(arg.c_str()));
  argv.push_back(nullptr);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    const int out =
        ::open(output_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (out < 0 || ::dup2(out, STDOUT_FILENO) < 0 ||
        ::dup2(out, STDERR_FILENO) < 0 ||
        ::setenv("TEST_TMPDIR", ns.c_str(), 1) != 0 ||
        ::unsetenv("TALOS_SHM_NAMESPACE") != 0) {
      ::_exit(126);
    }
    ::execv(executable.c_str(), argv.data());
    ::_exit(127);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  const std::vector<std::string> removed = traps->removed();
  traps.reset();
  Release(node_reservation);
  std::string output;
  {
    std::ifstream in{output_path};
    output.assign(std::istreambuf_iterator<char>{in}, {});
  }

  ASSERT_TRUE(WIFEXITED(status))
      << "killed by signal " << (WIFSIGNALED(status) ? WTERMSIG(status) : 0);
  ASSERT_EQ(WEXITSTATUS(status), 0) << output;
  introspect::Description described;
  ASSERT_TRUE(introspect::DescribeReader::Parse(output, described, error))
      << error << "\n"
      << output;
  EXPECT_EQ(described.name, "hardware_node");
  // Every topic it declared was trapped, and every trap is still in place.
  for (const auto& source : described.sources) {
    EXPECT_NE(std::find(trapped.begin(), trapped.end(), source.name),
              trapped.end())
        << source.name << " declared but not trapped";
  }
  EXPECT_EQ(removed, std::vector<std::string>{}) << output;
  const std::string registry = ShmObjectName(introspect::kRegistryPath, ns);
  errno = 0;
  const int registry_fd = ::shm_open(registry.c_str(), O_RDONLY, 0);
  if (registry_fd >= 0) {
    ::close(registry_fd);
    introspect::RemoveRegistryUnlessHeld(0, registry);
  }
  EXPECT_EQ(registry_fd, -1) << "the registry (" << registry << ") exists";
  EXPECT_EQ(errno, ENOENT) << registry;
  EXPECT_EQ(Entries(ns), before);
  // Exact, not a wait: the child has exited, and a datagram it sent over
  // loopback was queued on this socket before its send returned.
  protocol::DecodedFrame frame;
  EXPECT_EQ(gateway.TryReceive(&frame), protocol::UdpStatus::kWouldBlock)
      << "the probe sent a frame to the controller";
}

}  // namespace
}  // namespace talos::hardware
