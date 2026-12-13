#pragma once

// Shared fixture environment, shell-stub builders, and session helpers for the
// launcher's process-level integration test suites.

#include <sys/types.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/process/test_support.h"

namespace talos::launcher::testing {

// A wait for an event gives up after this, and a session that ends on an
// event sets it as its duration: it only bounds a hang (docs/TESTING.md §6.3).
inline constexpr std::chrono::seconds kHang{20};
inline constexpr std::uint64_t kDefaultTestSessionId = 0x0123456789ABCDEFULL;
inline constexpr std::string_view kSimGatewayKey =
    "sim_gateway = \"//example/sim:gateway\"\n";
inline constexpr std::string_view kStubWithoutDescribe =
    "#!/bin/sh\n"
    "for arg in \"$@\"; do\n"
    "  if [ \"$arg\" = \"--describe\" ]; then\n"
    "    echo \"usage: node [--sim] [--log PATH]\" >&2\n"
    "    exit 1\n"
    "  fi\n"
    "done\n"
    "exit 0\n";
inline constexpr std::string_view kStubThatHangsOnDescribe =
    "#!/bin/sh\n"
    "for arg in \"$@\"; do\n"
    "  if [ \"$arg\" = \"--describe\" ]; then\n"
    "    exec sleep 60\n"
    "  fi\n"
    "done\n"
    "exit 0\n";

std::string ReadIfExists(const std::filesystem::path& path);

std::string FixtureTomlText(std::string_view extra_robot_keys = {},
                            std::string_view extra_tail = {});

std::string WriteFixtureConfig(const talos::testing::ScopedTempDir& dir,
                               std::string_view extra_robot_keys = {},
                               std::string_view extra_tail = {},
                               std::string_view file_name = "robot.toml");

introspect::Description MakeDescription(
    std::string_view node, std::string_view target,
    std::vector<introspect::naming::SourceShape> sources = {});

std::string DescribingStub(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources = {},
    std::string_view body = "exit 0\n");

std::string NodeDescribeThenSleep(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources, int sleep_s);

std::string BridgeDescribeThen(std::string_view runtime);

std::string RecordingStub(
    std::string_view node, std::string_view target, const std::string& record,
    const std::vector<introspect::naming::SourceShape>& sources = {});

std::string DescribeThenRecord(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources,
    const std::string& record);

// Self-cleaning scratch directory + pre-wired LauncherOptions with fixture
// config and stubs.
struct SessionEnv {
  talos::testing::ScopedTempDir dir;
  LauncherOptions options;
  std::string out_dir;  // <output_dir>/<session_id>

  explicit SessionEnv(std::uint64_t session_id = kDefaultTestSessionId,
                      std::string_view alpha_script = {},
                      std::string_view beta_script = {});

  void SetConfig(std::string_view extra_robot_keys,
                 std::string_view extra_tail = {});

  void SetRecordingAll(
      const std::string& record,
      const std::vector<introspect::naming::SourceShape>& alpha_sources = {},
      const std::vector<introspect::naming::SourceShape>& beta_sources = {});

  void MakeAlphaNonCritical();

  std::string session_path(std::uint64_t id) const;
  std::string graph_json() const;
  bool has_manifest() const;
  std::string manifest_text() const;
};

void WriteTestLog(const std::string& path, const std::string& process_name,
                  std::uint64_t session_id,
                  const std::vector<std::int64_t>& event_times_ns);

std::vector<std::string> GraphErrors(const std::string& graph);

std::vector<std::string> GraphFindings(const std::string& graph,
                                       std::string_view severity,
                                       std::string_view subject);

// Asserts a launch is refused before any probe runs or session directory is
// created.
void ExpectPreProbeRefusal(const std::function<void(SessionEnv&)>& configure);

pid_t ForkLauncher(const LauncherOptions& options);

bool SegmentLeft(const std::string& topic);

}  // namespace talos::launcher::testing
