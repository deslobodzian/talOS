#include "talOS/launcher/launcher_process_test_support.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <csignal>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/log/log_writer.h"
#include "talOS/memory/shm_name.h"
#include "toml.hpp"

namespace talos::launcher::testing {
namespace {

constexpr std::string_view kShebang = "#!/bin/sh\n";
constexpr std::uint32_t kTestLogMessageBytes = 8;
constexpr std::int64_t kTestLogPeriodNs = 1'000'000;
constexpr std::size_t kTestLogPoolBytes = 4096;
constexpr std::int64_t kTestLogDispatchLatencyNs = 100;

event::Manifest MakeTestManifest(std::string_view name) {
  event::Registration reg;
  reg.id = 1;
  reg.kind = event::SourceKind::TIMER;
  reg.name = std::string{name};
  reg.message_bytes = kTestLogMessageBytes;
  reg.period_ns = kTestLogPeriodNs;
  return {reg};
}

}  // namespace

std::string ReadIfExists(const std::filesystem::path& path) {
  std::ifstream in{path, std::ios::binary};
  if (!in) return {};
  return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

std::string FixtureTomlText(std::string_view extra_robot_keys,
                            std::string_view extra_tail) {
  std::string toml{kFixtureToml};
  const std::string_view header = "[robot]\n";
  toml.insert(toml.find(header) + header.size(),
              std::string{kSimGatewayKey} + std::string{extra_robot_keys});
  toml += extra_tail;
  return toml;
}

std::string WriteFixtureConfig(const talos::testing::ScopedTempDir& dir,
                               std::string_view extra_robot_keys,
                               std::string_view extra_tail,
                               std::string_view file_name) {
  return dir.write(file_name, FixtureTomlText(extra_robot_keys, extra_tail))
      .string();
}

introspect::Description MakeDescription(
    std::string_view node, std::string_view target,
    std::vector<introspect::naming::SourceShape> sources) {
  introspect::Description d;
  d.name = std::string{node};
  d.target = std::string{target};
  d.sources = std::move(sources);
  return d;
}

std::string DescribingStub(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources,
    std::string_view body) {
  return DescribingScript(MakeDescription(node, target, sources), body);
}

std::string NodeDescribeThenSleep(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources, int sleep_s) {
  return DescribingStub(node, target, sources,
                        "exec sleep " + std::to_string(sleep_s) + "\n");
}

std::string BridgeDescribeThen(std::string_view runtime) {
  return DescribingStub("studio_bridge", "//studio/bridge:studio_bridge",
                        {Watcher("/alpha/state")}, runtime);
}

std::string RecordingStub(
    std::string_view node, std::string_view target, const std::string& record,
    const std::vector<introspect::naming::SourceShape>& sources) {
  const std::string stub = DescribingStub(node, target, sources);
  return std::string{kShebang} + "echo \"" + std::string{node} + " $*\" >> '" +
         record + "'\n" + stub.substr(kShebang.size());
}

std::string DescribeThenRecord(
    std::string_view node, std::string_view target,
    const std::vector<introspect::naming::SourceShape>& sources,
    const std::string& record) {
  return DescribingStub(
      node, target, sources,
      "echo " + std::string{node} + " >> '" + record + "'\nexit 0\n");
}

SessionEnv::SessionEnv(std::uint64_t session_id, std::string_view alpha_script,
                       std::string_view beta_script) {
  options.output_dir = dir.file("logs").string();
  options.session_id = session_id;
  out_dir = options.output_dir + "/" + std::to_string(session_id);
  options.config_path = WriteFixtureConfig(dir);
  options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      dir, "hw.sh",
      DescribingStub("hardware_node", "//talOS/bridge:hardware_node"));
  options.binary_overrides["//example/alpha:node"] = WriteStub(
      dir, "alpha.sh",
      alpha_script.empty() ? DescribingStub("alpha", "//example/alpha:node")
                           : alpha_script);
  options.binary_overrides["//example/beta:node"] = WriteStub(
      dir, "beta.sh",
      beta_script.empty() ? DescribingStub("beta", "//example/beta:node")
                          : beta_script);
  options.available_bytes = [](const std::filesystem::path&) {
    return std::optional{std::numeric_limits<std::uint64_t>::max()};
  };
}

void SessionEnv::SetConfig(std::string_view extra_robot_keys,
                           std::string_view extra_tail) {
  options.config_path = WriteFixtureConfig(dir, extra_robot_keys, extra_tail);
}

void SessionEnv::SetRecordingAll(
    const std::string& record,
    const std::vector<introspect::naming::SourceShape>& alpha_sources,
    const std::vector<introspect::naming::SourceShape>& beta_sources) {
  options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      dir, "hw_rec.sh",
      RecordingStub("hardware_node", "//talOS/bridge:hardware_node", record));
  options.binary_overrides["//example/alpha:node"] = WriteStub(
      dir, "alpha_rec.sh",
      RecordingStub("alpha", "//example/alpha:node", record, alpha_sources));
  options.binary_overrides["//example/beta:node"] = WriteStub(
      dir, "beta_rec.sh",
      RecordingStub("beta", "//example/beta:node", record, beta_sources));
}

void SessionEnv::MakeAlphaNonCritical() {
  auto config = toml::parse_file(options.config_path);
  auto* alpha = config["subsystems"]["alpha"].as_table();
  alpha->erase("motors");
  alpha->insert_or_assign("critical", false);
  std::ofstream{options.config_path} << config;
}

std::string SessionEnv::session_path(std::uint64_t id) const {
  return options.output_dir + "/" + std::to_string(id);
}

std::string SessionEnv::graph_json() const {
  return ReadIfExists(out_dir + "/graph.json");
}

bool SessionEnv::has_manifest() const {
  return std::filesystem::exists(out_dir + "/manifest.json");
}

std::string SessionEnv::manifest_text() const {
  return ReadIfExists(out_dir + "/manifest.json");
}

void WriteTestLog(const std::string& path, const std::string& process_name,
                  std::uint64_t session_id,
                  const std::vector<std::int64_t>& event_times_ns) {
  event::log::LogWriter writer{
      path, process_name,
      event::log::LogWriterOptions{kTestLogPoolBytes, 1, /*background=*/false},
      session_id};
  writer.start(MakeTestManifest(process_name + "_src"),
               event::MonotonicTime::from_nanos(
                   event_times_ns.empty() ? 0 : event_times_ns.front()));
  for (std::size_t i = 0; i < event_times_ns.size(); ++i) {
    event::Context ctx{};
    ctx.kind = event::EventKind::TIMER;
    ctx.source_id = 1;
    ctx.dispatch_index = i + 1;
    ctx.event_time = event::MonotonicTime::from_nanos(event_times_ns[i]);
    ctx.now = event::MonotonicTime::from_nanos(event_times_ns[i] +
                                               kTestLogDispatchLatencyNs);
    ctx.sequence = i + 1;
    const std::uint64_t payload_val = i;
    writer.dispatch(ctx, std::as_bytes(std::span{&payload_val, 1}));
  }
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
}

std::vector<std::string> GraphErrors(const std::string& graph) {
  std::vector<std::string> errors;
  std::istringstream lines{graph};
  for (std::string line; std::getline(lines, line);) {
    if (line.find("\"severity\": \"error\"") != std::string::npos) {
      errors.push_back(line);
    }
  }
  return errors;
}

std::vector<std::string> GraphFindings(const std::string& graph,
                                       std::string_view severity,
                                       std::string_view subject) {
  std::vector<std::string> found;
  std::istringstream lines{graph};
  const std::string sev = "\"severity\": \"" + std::string{severity} + "\"";
  const std::string sub = "\"subject\": \"" + std::string{subject} + "\"";
  for (std::string line; std::getline(lines, line);) {
    if (line.find(sev) != std::string::npos &&
        line.find(sub) != std::string::npos) {
      found.push_back(line);
    }
  }
  return found;
}

void ExpectPreProbeRefusal(const std::function<void(SessionEnv&)>& configure) {
  SessionEnv env;
  const std::string invoked = env.dir.file("invoked").string();
  env.SetRecordingAll(invoked);
  configure(env);
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(invoked)) << ReadIfExists(invoked);
  EXPECT_FALSE(std::filesystem::exists(env.out_dir)) << env.out_dir;
}

pid_t ForkLauncher(const LauncherOptions& options) {
  const pid_t child = ::fork();
  if (child == 0) {
    ::signal(SIGINT, SIG_DFL);
    ::_exit(Launcher{options}.Run());
  }
  return child;
}

bool SegmentLeft(const std::string& topic) {
  const std::string name = ShmObjectName(topic);
  const int fd = ::shm_open(name.c_str(), O_RDONLY, 0);
  if (fd < 0) return false;
  ::close(fd);
  ::shm_unlink(name.c_str());
  return true;
}

}  // namespace talos::launcher::testing
