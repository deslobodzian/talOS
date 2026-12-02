#include "talOS/launcher/describe_graph.h"

#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>

#include "bridge/topics.h"
#include "talOS/hardware/config.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/session.h"
#include "talOS/launcher/spawn.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/unit_suffix.h"
#include "talOS/telemetry/config_validation.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "toml.hpp"

namespace talos::launcher {
namespace {

// One key of a parameter value as Node::param names it, and what the
// config holds there, which decides what a read under it covers.
struct ParameterKey {
  enum class Kind { kValue, kArray, kEmptyTable };
  std::string key;
  Kind kind{Kind::kValue};
};

// The keys of one parameter value: a nested table's keys dotted
// ("detector.sigma"), an array of tables' elements indexed
// ("geometry.modules[0].x_m"). An empty table is one key, so an unknown
// table is refused like an unknown key.
void ParameterKeys(const toml::node& value, const std::string& path,
                   std::vector<ParameterKey>& out) {
  if (const toml::table* table = value.as_table()) {
    if (table->empty()) {
      out.push_back({path, ParameterKey::Kind::kEmptyTable});
      return;
    }
    for (const auto& [key, child] : *table) {
      ParameterKeys(child, path + "." + std::string{key.str()}, out);
    }
    return;
  }
  if (const toml::array* array = value.as_array()) {
    if (!array->empty() && array->is_array_of_tables()) {
      for (std::size_t i = 0; i < array->size(); ++i) {
        ParameterKeys((*array)[i], path + "[" + std::to_string(i) + "]", out);
      }
      return;
    }
    out.push_back({path, ParameterKey::Kind::kArray});
    return;
  }
  out.push_back({path, ParameterKey::Kind::kValue});
}

// Levenshtein distance, for the nearest declared key a finding suggests.
std::size_t EditDistance(std::string_view a, std::string_view b) {
  std::vector<std::size_t> row(b.size() + 1);
  for (std::size_t j = 0; j <= b.size(); ++j) row[j] = j;
  for (std::size_t i = 1; i <= a.size(); ++i) {
    std::size_t diagonal = row[0];
    row[0] = i;
    for (std::size_t j = 1; j <= b.size(); ++j) {
      const std::size_t above = row[j];
      row[j] = std::min({row[j] + 1, row[j - 1] + 1,
                         diagonal + (a[i - 1] == b[j - 1] ? 0 : 1)});
      diagonal = above;
    }
  }
  return row[b.size()];
}

// Calls `run(i)` for every i below `count`, on up to one thread per hardware
// thread, and returns when all have returned. `run` must not throw.
void ForEachInParallel(std::size_t count,
                       const std::function<void(std::size_t)>& run) {
  const std::size_t width = std::min<std::size_t>(
      count, std::max(1u, std::thread::hardware_concurrency()));
  std::atomic<std::size_t> next{0};
  const auto work = [&] {
    for (std::size_t i = next++; i < count; i = next++) run(i);
  };
  std::vector<std::thread> threads;
  threads.reserve(width > 0 ? width - 1 : 0);
  for (std::size_t t = 1; t < width; ++t) {
    try {
      threads.emplace_back(work);
    } catch (const std::system_error&) {
      break;  // Fewer threads still run every index.
    }
  }
  work();
  for (auto& thread : threads) thread.join();
}

// The shape each declared topic's segment is created with: its publisher's
// (the first SENDER), else its first end's. Ends that disagree are a lint
// error the session was told to ignore (--allow-graph-errors); the ends that
// differ from the segment then fail at attach, naming both shapes.
std::vector<naming::SourceShape> SessionTopics(
    const std::vector<NodeDescription>& described) {
  std::vector<naming::SourceShape> topics;
  for (const auto& node : described) {
    if (!node.answered) continue;
    for (const auto& source : node.declared.sources) {
      if (source.kind == event::SourceKind::TIMER) continue;
      const auto known = std::find_if(
          topics.begin(), topics.end(),
          [&source](const auto& topic) { return topic.name == source.name; });
      if (known == topics.end()) {
        topics.push_back(source);
      } else if (source.kind == event::SourceKind::SENDER &&
                 known->kind != event::SourceKind::SENDER) {
        *known = source;
      }
    }
  }
  return topics;
}

// Waits up to `wait` for `stop_fd` to read ready, and says whether it did:
// a stop was requested. Without one (-1) it only waits.
bool StopWithin(int stop_fd, std::chrono::milliseconds wait) {
  if (stop_fd < 0) {
    if (wait.count() > 0) std::this_thread::sleep_for(wait);
    return false;
  }
  const int poll_ms = static_cast<int>(std::clamp<std::int64_t>(
      wait.count(), 0, std::numeric_limits<int>::max()));
  ::pollfd stop{stop_fd, POLLIN, 0};
  // EINTR ends the wait early, which every caller's loop absorbs.
  return ::poll(&stop, 1, poll_ms) > 0 && (stop.revents & POLLIN) != 0;
}

}  // namespace

bool ProbeDescribe(const std::vector<std::string>& args,
                   std::chrono::milliseconds timeout,
                   introspect::Description& out, std::string& error,
                   int injected_spawn_failures, int stop_fd) {
  out = {};
  error.clear();
  if (timeout <= std::chrono::milliseconds{0}) {
    error = "describe timeout must be positive (" +
            std::to_string(timeout.count()) + "ms)";
    return false;
  }
  const std::string stopped_error = "the launch was stopped";
  if (StopWithin(stop_fd, std::chrono::milliseconds{0})) {
    error = stopped_error;
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto max_delta = std::chrono::steady_clock::time_point::max() - now;
  const auto clamped_timeout = std::chrono::nanoseconds{timeout} > max_delta
                                   ? max_delta
                                   : std::chrono::nanoseconds{timeout};
  const auto deadline = now + clamped_timeout;
  int answer = -1;
  pid_t pid = -1;
  auto backoff = kProbeSpawnRetryFirst;
  for (int attempt = 1;; ++attempt) {
    SpawnFailure failure;
    if (injected_spawn_failures > 0) {
      --injected_spawn_failures;
      failure = {std::string{kGuardianForkStep}, EAGAIN};
      error = failure.step + ": " + std::strerror(EAGAIN);
    } else {
      pid = SpawnProcess(args, error, SpawnOutput::kStdoutPipe, &answer,
                         &failure);
      if (pid >= 0) {
        // Absorbed, but said: how often the process limit is reached.
        if (attempt > 1)
          ConsoleLine(std::cerr)
              << "[launcher] probe of " << args.front() << " spawned on "
              << "attempt " << attempt << " (after " << error << ")\n";
        error.clear();
        break;
      }
    }
    if (!IsTransientSpawnFailure(failure)) return false;
    if (std::chrono::steady_clock::now() + backoff >= deadline) {
      error += " (" + std::to_string(attempt) + " attempts within " +
               std::to_string(timeout.count()) + "ms)";
      return false;
    }
    if (StopWithin(stop_fd, backoff)) {
      error = stopped_error;
      return false;
    }
    backoff = std::min(backoff * 2, kProbeSpawnRetryMax);
  }

  std::string text;
  bool timed_out = false;
  bool stopped = false;
  int active_stop_fd = stop_fd;
  constexpr std::size_t kMaxDescribeBytes = std::size_t{4} * 1024 * 1024;
  for (;;) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0) {
      timed_out = true;
      break;
    }
    const int poll_ms = static_cast<int>(std::clamp<std::int64_t>(
        left.count(), 0, std::numeric_limits<int>::max()));
    // A negative active_stop_fd is ignored.
    std::array<::pollfd, 2> waiting{
        {{answer, POLLIN, 0}, {active_stop_fd, POLLIN, 0}}};
    const int ready = ::poll(waiting.data(), waiting.size(), poll_ms);
    if (ready < 0) {
      if (errno == EINTR) continue;
      error = std::string{"poll() failed: "} + std::strerror(errno);
      break;
    }
    if (ready == 0) {
      timed_out = true;
      break;
    }
    if ((waiting[1].revents & POLLIN) != 0) {
      stopped = true;
      break;
    }
    if ((waiting[1].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      active_stop_fd = -1;
    }
    if (waiting[0].revents == 0) continue;
    char buffer[4096];
    const ssize_t got = ::read(answer, buffer, sizeof(buffer));
    if (got < 0) {
      if (errno == EINTR) continue;
      error = std::string{"read() failed: "} + std::strerror(errno);
      break;
    }
    if (got == 0) break;  // EOF does not imply that the child has exited.
    if (static_cast<std::size_t>(got) > kMaxDescribeBytes - text.size()) {
      error = "describe output exceeds the 4 MiB limit";
      break;
    }
    text.append(buffer, static_cast<std::size_t>(got));
  }
  ::close(answer);

  int status = 0;
  if (!timed_out && !stopped && error.empty()) {
    for (;;) {
      const pid_t result = ::waitpid(pid, &status, WNOHANG);
      if (result == pid) break;
      if (result < 0) {
        if (errno == EINTR) continue;
        error = std::string{"waitpid() failed: "} + std::strerror(errno);
        break;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        timed_out = true;
        break;
      }
      if (StopWithin(active_stop_fd, std::chrono::milliseconds{1})) {
        stopped = true;
        break;
      }
    }
  }
  if (timed_out || stopped || !error.empty()) {
    SignalProcessGroup(pid, SIGKILL);
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
    }
  }
  FinishProcessGroup(pid);

  if (stopped) {
    error = stopped_error;
    return false;
  }
  if (timed_out) {
    error = "no answer within " + std::to_string(timeout.count()) +
            "ms; the probe was killed";
    return false;
  }
  if (!error.empty()) return false;

  std::string parse_error;
  if (!introspect::DescribeReader::Parse(text, out, parse_error)) {
    error = parse_error;
    if (WIFEXITED(status) && WEXITSTATUS(status) != 0) {
      error += "; exit code " + std::to_string(WEXITSTATUS(status));
    } else if (WIFSIGNALED(status)) {
      error += "; killed by signal " + SignalText(WTERMSIG(status));
    }
    out = {};
    return false;
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    error = "describe probe failed (" + ExitReason(status) + ")";
    out = {};
    return false;
  }
  return true;
}

naming::TargetSources TargetSourcesOf(const config::RobotConfig& robot_config) {
  naming::TargetSources sources;
  for (const auto& [subsystem, policy] : robot_config.subsystem_targets) {
    sources.emplace(subsystem, policy.Sources());
  }
  return sources;
}

naming::TargetModeSources TargetModeSourcesOf(
    const config::RobotConfig& robot_config) {
  naming::TargetModeSources sources;
  for (const auto& [subsystem, policy] : robot_config.subsystem_targets) {
    sources.emplace(subsystem, naming::TargetModeSources::mapped_type{
                                   {"teleop", policy.teleop},
                                   {"autonomous", policy.autonomous},
                                   {"test", policy.test}});
  }
  return sources;
}

std::vector<std::string> CanBusNamesOf(
    const config::RobotConfig& robot_config) {
  const hardware::CanBusList buses = hardware::CanBuses(robot_config.hardware);
  std::vector<std::string> names;
  names.reserve(buses.count);
  for (std::size_t i = 0; i < buses.count; ++i) {
    names.emplace_back(buses.names[i]);
  }
  return names;
}

std::vector<naming::Diagnostic> LintParameterUnits(
    const config::RobotConfig& robot_config) {
  std::vector<naming::Diagnostic> findings;
  const toml::table* subsystems =
      robot_config.toml_data["subsystems"].as_table();
  if (subsystems == nullptr) return findings;
  const auto number = [](const toml::node& value) {
    return value.is_integer() || value.is_floating_point();
  };
  const auto numeric = [&number](const toml::node& value) {
    if (number(value)) return true;
    const toml::array* array = value.as_array();
    return array != nullptr && !array->empty() &&
           std::all_of(array->begin(), array->end(), number);
  };
  for (const auto& [subsystem, table] : *subsystems) {
    const toml::table* params = table.as_table();
    if (params == nullptr) continue;
    std::string unitless;
    for (const auto& [key, value] : *params) {
      if (!numeric(value) || schema::has_unit_suffix(key.str())) continue;
      unitless += unitless.empty() ? "" : ", ";
      unitless += key.str();
    }
    if (unitless.empty()) continue;
    findings.push_back(
        {naming::Severity::WARNING, std::string{subsystem.str()},
         "numeric parameters without a unit suffix (docs/METHODOLOGY.md "
         "§6): " +
             unitless});
  }
  return findings;
}

std::vector<naming::Diagnostic> LintParameterKeys(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described,
    const std::string& config_path) {
  std::vector<naming::Diagnostic> findings;
  const toml::table* subsystems =
      robot_config.toml_data["subsystems"].as_table();
  if (subsystems == nullptr) return findings;

  std::map<std::string, std::vector<std::string>, std::less<>> reads;
  std::vector<std::string> unchecked;  // Subsystems whose node's reads are
                                       // unknown.
  std::string failed;                  // Did not answer --describe.
  std::string silent;                  // Answered, without params.
  const auto append = [](std::string& list, const std::string& name) {
    list += (list.empty() ? "" : ", ") + name;
  };
  for (const auto& node : described) {
    // The hardware bridge is always the launcher's own member, never a
    // subsystem's node (Launcher::Run refuses a subsystem of its name), so
    // its describe without params says nothing about any subsystem's keys.
    if (!subsystems->contains(node.roster_name) ||
        node.roster_name == kHardwareNodeName) {
      continue;
    }
    if (!node.answered || !node.declared.params) {
      unchecked.push_back(node.roster_name);
      append(node.answered ? silent : failed, node.roster_name);
      if (node.answered) {
        findings.push_back(
            {naming::Severity::WARNING, node.roster_name,
             "its --describe reports no parameters (a binary built before "
             "they were reported?), so its subsystem keys are not checked"});
      }
      continue;
    }
    for (const auto& read : *node.declared.params) {
      reads[read.subsystem].push_back(read.key);
    }
  }

  static const std::vector<std::string> kNone;
  for (const auto& [name_key, value] : *subsystems) {
    const std::string name{name_key.str()};
    const toml::table* table = value.as_table();
    if (table == nullptr ||
        std::ranges::find(unchecked, name) != unchecked.end()) {
      continue;
    }
    const auto found = reads.find(name);
    const std::vector<std::string>& read =
        found == reads.end() ? kNone : found->second;
    const auto covered = [&read](const ParameterKey& set) {
      const std::string& key = set.key;
      const char under = set.kind == ParameterKey::Kind::kArray        ? '['
                         : set.kind == ParameterKey::Kind::kEmptyTable ? '.'
                                                                       : '\0';
      return std::ranges::any_of(read, [&key, under](const std::string& r) {
        return r == key || (under != '\0' && r.size() > key.size() &&
                            r.starts_with(key) && r[key.size()] == under);
      });
    };
    std::vector<ParameterKey> keys;
    for (const auto& [key, child] : *table) {
      if (config::IsFrameworkSubsystemKey(key.str())) continue;
      ParameterKeys(child, std::string{key.str()}, keys);
    }
    for (const auto& set : keys) {
      if (covered(set)) continue;
      const std::string& key = set.key;
      std::string message = "parameter '" + key + "'";
      if (!config_path.empty()) {
        const auto files = config::SubsystemKeyFiles(config_path, name, key);
        for (std::size_t i = 0; i < files.size(); ++i) {
          message += (i == 0 ? " (" : ", ") + files[i];
        }
        if (!files.empty()) message += ")";
      }
      message +=
          " is read by no node's constructor; delete it from the config, or "
          "read it in the node's constructor with Node::param (node.param in "
          "Python)";
      const std::string* nearest = nullptr;
      std::size_t distance = std::max<std::size_t>(2, key.size() / 3) + 1;
      for (const auto& candidate : read) {
        const std::size_t d = EditDistance(key, candidate);
        if (d < distance) {
          distance = d;
          nearest = &candidate;
        }
      }
      if (nearest != nullptr) message += "; did you mean '" + *nearest + "'?";
      if (!failed.empty()) {
        message += " (" + failed +
                   " did not answer --describe; if it reads this key with "
                   "param_of, fix its probe)";
      }
      if (!silent.empty()) {
        message += " (a warning while " + silent + " reports no parameters)";
      }
      findings.push_back(
          {silent.empty() ? naming::Severity::ERROR : naming::Severity::WARNING,
           name, std::move(message)});
    }
  }
  return findings;
}

std::vector<naming::Diagnostic> LintRemapEntries(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  for (const auto& node : described) {
    if (!node.answered || node.roster_name == kHardwareNodeName) continue;
    const toml::table* table = robot_config.GetSubsystemTable(node.roster_name);
    const toml::table* remap =
        table != nullptr ? (*table)["remap"].as_table() : nullptr;
    if (remap == nullptr) continue;
    for (const auto& [key, value] : *remap) {
      const auto* to = value.as_string();
      if (to == nullptr) continue;
      std::string topic = to->get();
      if (!topic.starts_with('/')) topic = "/" + node.roster_name + "/" + topic;
      const bool used = std::ranges::any_of(
          node.declared.sources, [&topic](const naming::SourceShape& source) {
            return source.kind != event::SourceKind::TIMER &&
                   source.name == topic;
          });
      if (used) continue;
      findings.push_back(
          {naming::Severity::WARNING, node.roster_name,
           "remap entry '" + std::string{key.str()} + "' = '" + to->get() +
               "' changes no topic: the node opens nothing at " + topic +
               ", so it opens no topic named '" + std::string{key.str()} +
               "'; fix the key or delete the entry"});
    }
  }
  return findings;
}

std::vector<naming::Diagnostic> LintPythonActuatorPeriods(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  for (const auto& node : described) {
    if (!node.answered || !node.declared.abi_update) continue;
    const hardware::Devices* devices =
        robot_config.GetDevices(node.roster_name);
    if (devices == nullptr || !devices->owns_actuators()) continue;
    // As the node reads it (Node's constructor), and config load has
    // already refused a period_us that is not an integer.
    std::int64_t period_us = robot_config.hardware.period_us;
    if (const toml::table* table =
            robot_config.GetSubsystemTable(node.roster_name)) {
      period_us = (*table)["period_us"].value_or(period_us);
    }
    if (period_us >= kMinPythonActuatorPeriodUs) continue;
    findings.push_back(
        {naming::Severity::ERROR, node.roster_name,
         "a Python node owning a motor, digital output or PWM output runs at "
         "period_us " +
             std::to_string(period_us) + ", below the minimum of " +
             std::to_string(kMinPythonActuatorPeriodUs) +
             " us for one (docs/METHODOLOGY.md §10); set its period_us to " +
             std::to_string(kMinPythonActuatorPeriodUs) +
             " or slower, or write the node in C++"});
  }
  return findings;
}

std::vector<naming::Diagnostic> LintCriticalNodes(
    const std::vector<NodeSpec>& specs,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  const std::size_t count = std::min(specs.size(), described.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& spec = specs[i];
    const auto& node = described[i];
    const bool writes_targets =
        node.answered &&
        std::any_of(node.declared.sources.begin(), node.declared.sources.end(),
                    [](const auto& source) {
                      return source.kind == event::SourceKind::SENDER &&
                             naming::IsTargetLane(source.name);
                    });
    if (!spec.critical && (spec.owns_actuators || writes_targets)) {
      findings.push_back(
          {naming::Severity::ERROR,
           node.roster_name.empty() ? spec.name : node.roster_name,
           "critical=false is forbidden for an actuator owner or target-lane "
           "producer"});
    }
  }
  return findings;
}

namespace {

bool IsTelemetryNodeTarget(std::string_view target) {
  return target == "//talOS/telemetry:node" ||
         target.ends_with("//talOS/telemetry:node");
}

std::string StripTelemetryPrefix(std::string_view message) {
  constexpr std::string_view kPrefix = "telemetry: ";
  if (message.starts_with(kPrefix)) message.remove_prefix(kPrefix.size());
  return std::string{message};
}

// Builds the DeclaredGraph that a telemetry node observes (matching
// DescribeGraph Pass 2): every answered non-reader node (excluding
// `exclude_roster_name`) plus the static non-`telemetry`-role SENDER endpoints
// of other answered graph readers (such as teleop's `/teleop/status`).
// Sets `have_graph` to false only when no non-telemetry, non-Studio-bridge
// roster member answered while at least one such member exists (e.g. before
// binaries are built), and lists in `unanswered` every such member that did
// not answer (the graph is then incomplete).
introspect::DeclaredGraph DeclaredGraphForTelemetry(
    const std::vector<NodeDescription>& described,
    const std::vector<std::string>& telemetry_names,
    std::string_view studio_bridge_target, bool& have_graph,
    std::vector<std::string>& unanswered) {
  auto is_telemetry = [&](std::string_view name) {
    return std::ranges::find(telemetry_names, name) != telemetry_names.end();
  };
  const std::string_view bridge_suffix = studio_bridge_target.empty()
                                             ? "//studio/bridge:studio_bridge"
                                             : studio_bridge_target;
  introspect::DeclaredGraph graph;
  std::size_t answered_other = 0;
  unanswered.clear();
  for (const auto& node : described) {
    if (is_telemetry(node.roster_name)) continue;
    const bool is_studio_bridge =
        node.roster_name == kStudioBridgeName &&
        (node.target == bridge_suffix || node.target.ends_with(bridge_suffix) ||
         node.declared.target == bridge_suffix ||
         node.declared.target.ends_with(bridge_suffix));
    if (!node.answered) {
      if (!is_studio_bridge) unanswered.push_back(node.roster_name);
      continue;
    }
    if (!is_studio_bridge) ++answered_other;
    if (!node.declared.reads_graph) {
      graph.push_back(node.declared);
      continue;
    }
    introspect::Description static_pub = node.declared;
    static_pub.sources.clear();
    for (const auto& source : node.declared.sources) {
      if (source.kind == event::SourceKind::SENDER &&
          naming::Role(source.name) != "telemetry") {
        static_pub.sources.push_back(source);
      }
    }
    if (!static_pub.sources.empty()) {
      graph.push_back(std::move(static_pub));
    }
  }
  have_graph = (answered_other > 0) || unanswered.empty();
  return graph;
}

// A finding that depends on the dictionary being complete: an error when
// every node answered --describe, else a warning naming those that did not,
// since their channels are missing from the dictionary it was checked against.
naming::Diagnostic DictionaryFinding(
    std::string subject, std::string message,
    const std::vector<std::string>& unanswered) {
  if (unanswered.empty()) {
    return {naming::Severity::ERROR, std::move(subject), std::move(message)};
  }
  std::string names;
  for (const std::string& name : unanswered) {
    if (!names.empty()) names += ", ";
    names += name;
  }
  message += " (a warning, not an error: the declared graph is incomplete, " +
             names + " did not answer --describe)";
  return {naming::Severity::WARNING, std::move(subject), std::move(message)};
}

}  // namespace

std::vector<naming::Diagnostic> LintTelemetryConfig(
    const config::RobotConfig& robot_config,
    const std::vector<NodeDescription>& described) {
  std::vector<naming::Diagnostic> findings;
  std::vector<std::string> telemetry_subsystems;
  if (const toml::table* subsystems =
          robot_config.toml_data["subsystems"].as_table()) {
    for (const auto& [key, value] : *subsystems) {
      const auto* table = value.as_table();
      if (table == nullptr) continue;
      const std::string name{key.str()};
      const std::string target = (*table)["node"].value_or(std::string{});
      bool is_telemetry = IsTelemetryNodeTarget(target) ||
                          (name == "telemetry" && table->contains("labels"));
      if (!is_telemetry) {
        for (const auto& node : described) {
          if (node.roster_name == name &&
              (IsTelemetryNodeTarget(node.target) ||
               IsTelemetryNodeTarget(node.declared.target))) {
            is_telemetry = true;
            break;
          }
        }
      }
      if (is_telemetry) telemetry_subsystems.push_back(name);
    }
  }

  bool have_graph = false;
  std::vector<std::string> unanswered;
  const introspect::DeclaredGraph graph = DeclaredGraphForTelemetry(
      described, telemetry_subsystems, robot_config.studio.bridge, have_graph,
      unanswered);

  std::vector<std::vector<telemetry::ChannelDef>> dictionaries;
  for (const std::string& name : telemetry_subsystems) {
    std::vector<std::string> include_globs{"*"};
    std::vector<std::string> exclude_globs;
    bool globs_ok = true;
    try {
      include_globs = telemetry::ReadTelemetryGlobParam(
          robot_config, name, "include", std::vector<std::string>{"*"});
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
      globs_ok = false;
    }
    try {
      exclude_globs = telemetry::ReadTelemetryGlobParam(
          robot_config, name, "exclude", std::vector<std::string>{});
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
      globs_ok = false;
    }

    std::vector<telemetry::LabelSpec> label_specs;
    bool labels_parsed = false;
    try {
      label_specs = telemetry::ParseLabelSpecs(robot_config, name);
      labels_parsed = true;
    } catch (const std::invalid_argument& error) {
      findings.push_back(
          {naming::Severity::ERROR, name, StripTelemetryPrefix(error.what())});
    }

    if (!have_graph || !globs_ok) continue;
    try {
      std::map<std::string, std::size_t> uncounted;
      std::vector<telemetry::ChannelDef> dict =
          telemetry::BuildTelemetryDictionary(graph, include_globs,
                                              exclude_globs, &uncounted);
      if (labels_parsed) {
        try {
          telemetry::ApplyLabelSpecs(label_specs, dict);
        } catch (const std::invalid_argument& error) {
          findings.push_back(DictionaryFinding(
              name, StripTelemetryPrefix(error.what()), unanswered));
        }
      }
      telemetry::CheckDictionaryChannelCap(dict, uncounted);
      static_cast<void>(telemetry::CheckDictionaryPageBudget(dict));
      dictionaries.push_back(std::move(dict));
    } catch (const std::exception& error) {
      findings.push_back(DictionaryFinding(
          name, StripTelemetryPrefix(error.what()), unanswered));
    }
  }

  if (!robot_config.studio.dashboard.empty()) {
    try {
      const telemetry::DashboardLayout layout =
          telemetry::ParseDashboardLayout(robot_config.studio.dashboard);
      if (have_graph) {
        if (!dictionaries.empty()) {
          for (const auto& dict : dictionaries) {
            try {
              telemetry::CheckDashboardAgainstDictionary(layout, dict);
            } catch (const telemetry::DashboardLayoutError& error) {
              findings.push_back(
                  DictionaryFinding("studio", error.what(), unanswered));
            }
          }
        } else if (telemetry_subsystems.empty()) {
          try {
            const std::vector<telemetry::ChannelDef> dict =
                telemetry::BuildTelemetryDictionary(graph, {"*"}, {});
            telemetry::CheckDashboardAgainstDictionary(layout, dict);
          } catch (const std::exception& error) {
            findings.push_back(
                DictionaryFinding("studio", error.what(), unanswered));
          }
        }
      }
    } catch (const telemetry::DashboardLayoutError& error) {
      findings.push_back({naming::Severity::ERROR, "studio", error.what()});
    }
  }

  return findings;
}

std::string DeclaredGraphPath(const LauncherOptions& options) {
  const std::filesystem::path dir =
      options.output_dir.empty()
          ? std::filesystem::temp_directory_path() /
                ("talos_describe_" + std::to_string(::getpid()))
          : std::filesystem::path{options.output_dir};
  return (dir / "declared_graph.json").string();
}

std::vector<naming::Diagnostic> DescribeGraph(
    const std::vector<NodeSpec>& specs, const LauncherOptions& options,
    std::vector<NodeDescription>& out,
    const naming::TargetSources& target_sources,
    const naming::TargetModeSources& target_mode_sources,
    bool require_target_coverage, int stop_fd) {
  out.clear();
  out.reserve(specs.size());

  std::vector<naming::Diagnostic> probe_findings;
  const auto probe = [&](const NodeSpec& spec, NodeDescription& described,
                         const std::string& graph_path, int probe_stop_fd) {
    // A node whose topics depend on its configuration must describe the
    // configuration this session will use.
    std::vector<std::string> args{spec.binary_path, "--describe", "--config",
                                  options.config_path};
    if (options.simulation) args.push_back("--sim");
    if (!graph_path.empty()) args.insert(args.end(), {"--graph", graph_path});
    args.insert(args.end(), spec.extra_args.begin(), spec.extra_args.end());
    if (described.missing) return;
    described.declared = {};
    described.error.clear();
    const auto injected = options.probe_spawn_failures.find(spec.name);
    try {
      described.answered = ProbeDescribe(
          args, std::chrono::milliseconds{options.describe_timeout_ms},
          described.declared, described.error,
          injected == options.probe_spawn_failures.end() ? 0 : injected->second,
          probe_stop_fd);
    } catch (const std::exception& e) {
      described.answered = false;
      described.error = e.what();
    }
    if (!described.answered) {
      described.declared = {};
    }
  };

  for (const auto& spec : specs) {
    NodeDescription& described = out.emplace_back();
    described.roster_name = spec.name;
    described.target = spec.target;
    described.binary_path = spec.binary_path;
    std::error_code ignored;
    described.missing =
        std::filesystem::status(spec.binary_path, ignored).type() ==
        std::filesystem::file_type::not_found;
    if (described.missing) {
      described.error = "no binary at " + spec.binary_path;
    }
  }
  // The Studio bridge, an observer, is probed beside the roster but not
  // joined with it (REQ-OPS-30): once the other first probes have returned,
  // its own is waited for at most options.studio_probe_grace, then cut short
  // through a stop pipe of its own, and it is left out like any probe that
  // did not answer. A launch stop cuts it short at once.
  std::vector<std::size_t> roster;
  std::optional<std::size_t> studio;
  for (std::size_t i = 0; i < specs.size(); ++i) {
    if (!studio && specs[i].studio_bridge && !out[i].missing) {
      studio = i;
    } else {
      roster.push_back(i);
    }
  }
  int cut[2] = {-1, -1};
  int done[2] = {-1, -1};
  std::thread studio_probe;
  if (studio) {
    bool piped = false;
    std::string unprobed;
    {
      // No probe has spawned yet, but a spawn's pipes are made under it.
      const std::lock_guard<std::mutex> spawning{SpawnMutex()};
      piped = CloseOnExecPipe(cut) && CloseOnExecPipe(done);
      if (!piped) unprobed = std::string{"pipe: "} + std::strerror(errno);
    }
    if (piped) {
      try {
        studio_probe = std::thread{[&, index = *studio] {
          probe(specs[index], out[index], "", cut[0]);
          const char byte = 0;
          while (::write(done[1], &byte, 1) < 0 && errno == EINTR) {
          }
        }};
      } catch (const std::system_error& e) {
        unprobed = std::string{"thread: "} + e.what();
      }
    }
    if (!studio_probe.joinable()) {
      // Without a pipe or thread its probe could not be cut short, so it is
      // left out unprobed rather than probed with the roster, which it could
      // hold for the whole describe timeout.
      out[*studio].answered = false;
      out[*studio].error = "not probed (" + unprobed + ")";
      studio.reset();
    }
  }
  ForEachInParallel(roster.size(), [&](std::size_t k) {
    probe(specs[roster[k]], out[roster[k]], "", stop_fd);
  });
  if (studio_probe.joinable()) {
    std::array<::pollfd, 2> waiting{
        {{done[0], POLLIN, 0}, {stop_fd, POLLIN, 0}}};
    int ready = 0;
    do {
      ready = ::poll(waiting.data(), waiting.size(),
                     static_cast<int>(options.studio_probe_grace.count()));
    } while (ready < 0 && errno == EINTR);
    const bool answered_in_time =
        ready > 0 && (waiting[0].revents & POLLIN) != 0;
    if (!answered_in_time) {
      const char byte = 0;
      while (::write(cut[1], &byte, 1) < 0 && errno == EINTR) {
      }
    }
    studio_probe.join();
    if (!answered_in_time && !out[*studio].answered &&
        !StopWithin(stop_fd, std::chrono::milliseconds{0})) {
      out[*studio].error =
          "no answer within " +
          std::to_string(options.studio_probe_grace.count()) +
          " ms of the other members' probes; the probe was killed";
    }
  }
  for (int& fd : cut) {
    if (fd >= 0) ::close(fd);
  }
  for (int& fd : done) {
    if (fd >= 0) ::close(fd);
  }
  const bool any_reader =
      std::any_of(out.begin(), out.end(), [](const NodeDescription& node) {
        return node.answered && node.declared.reads_graph;
      });

  // A stop leaves the readers undescribed rather than writing a graph of
  // the probes it cut short.
  if (any_reader && !StopWithin(stop_fd, std::chrono::milliseconds{0})) {
    introspect::DeclaredGraph graph;
    for (const auto& described : out) {
      if (!described.answered) continue;
      if (!described.declared.reads_graph) {
        graph.push_back(described.declared);
        continue;
      }
      // Include Pass-1 static senders declared by graph-reading nodes (such as
      // teleop's /teleop/status) so other graph readers (such as telemetry) can
      // observe them without cycles; omit telemetry-role outputs and readers
      // that declare no static senders.
      introspect::Description static_pub = described.declared;
      static_pub.sources.clear();
      for (const auto& source : described.declared.sources) {
        if (source.kind == event::SourceKind::SENDER &&
            naming::Role(source.name) != "telemetry") {
          static_pub.sources.push_back(source);
        }
      }
      if (!static_pub.sources.empty()) {
        graph.push_back(std::move(static_pub));
      }
    }
    const std::string graph_path = DeclaredGraphPath(options);
    std::filesystem::create_directories(
        std::filesystem::path{graph_path}.parent_path());
    std::string error;
    if (!WriteFileAtomically(graph_path, introspect::DeclaredGraphToJson(graph),
                             options.sync_file, error)) {
      throw std::runtime_error("cannot write the declared graph " + graph_path +
                               " (" + error + ")");
    }
    // The Studio bridge keeps its one probe: a second, joined, could hold
    // the roster as the first may not.
    std::vector<std::size_t> readers;
    for (std::size_t i = 0; i < specs.size(); ++i) {
      if (out[i].answered && out[i].declared.reads_graph &&
          !specs[i].studio_bridge)
        readers.push_back(i);
    }
    ForEachInParallel(readers.size(), [&](std::size_t k) {
      probe(specs[readers[k]], out[readers[k]], graph_path, stop_fd);
    });
  }

  std::vector<naming::NodeShape> shapes;
  std::vector<NodeSpec> missing;
  auto critical_findings = LintCriticalNodes(specs, out);
  probe_findings.insert(probe_findings.end(),
                        std::make_move_iterator(critical_findings.begin()),
                        std::make_move_iterator(critical_findings.end()));
  for (std::size_t i = 0; i < out.size(); ++i) {
    const auto& described = out[i];
    const auto& spec = specs[i];
    if (described.answered) {
      // The bridge is known by its roster name, `hardware_node`, which no
      // subsystem can take (Launcher::Run refuses a subsystem of that name),
      // so a replacement bridge binary that describes itself by another
      // name still owns `hw`.
      auto sources = described.declared.sources;
      if (spec.name == kHardwareNodeName) {
        // The launcher opens `/hw/status` as an observer reader at runtime to
        // check `protocol_version_id` against its own build, consuming one
        // RTMS reader slot; account for it in LintGraph's MAX_READERS check
        // without altering `out` (graph.json / EndpointMismatch).
        for (const auto& source : described.declared.sources) {
          if (source.kind == event::SourceKind::SENDER &&
              source.name == ::bridge::topics::kStatus) {
            naming::SourceShape observer = source;
            observer.kind = event::SourceKind::FETCHER;
            observer.flags = naming::kSourceFlagObserver;
            sources.push_back(std::move(observer));
            break;
          }
        }
      }
      shapes.push_back({described.declared.name, described.declared.target,
                        std::move(sources), spec.name == kHardwareNodeName});
      if (described.declared.name != described.roster_name) {
        // A subsystem's node runs under the name it was built with, so it
        // reads another subsystem's table (none: not its period_us, params
        // or target policy) and target coverage, keyed by the subsystem,
        // never judges it. The launcher's own members are known by their
        // roster slot whatever their binary calls itself.
        const bool subsystem = spec.name != kHardwareNodeName &&
                               !spec.sim_gateway && !spec.studio_bridge;
        std::string message = "the config calls this node '" +
                              described.roster_name +
                              "' but the binary describes itself as '" +
                              described.declared.name + "'";
        if (subsystem) {
          message +=
              ", the name it runs as: it reads no [subsystems." +
              described.roster_name +
              "] table (period_us, parameters, target policy) and target "
              "coverage does not judge it; name the node '" +
              described.roster_name + "' (node_name in its BUILD rule)";
          if (require_target_coverage)
            message +=
                "; [robot] require_target_coverage (which commissioned = "
                "true sets) refuses it";
        }
        probe_findings.push_back({subsystem && require_target_coverage
                                      ? naming::Severity::ERROR
                                      : naming::Severity::WARNING,
                                  described.roster_name, std::move(message)});
      }
    } else if (spec.studio_bridge) {
      probe_findings.push_back(StudioBridgeFinding(
          spec, described.missing, described.error, options.bundle_dir));
    } else if (described.missing) {
      missing.push_back(spec);
    } else {
      probe_findings.push_back(
          {spec.critical || spec.owns_actuators ? naming::Severity::ERROR
                                                : naming::Severity::WARNING,
           described.roster_name,
           "did not answer --describe (" + described.error +
               "), so its topics are missing from the declared graph; " +
               (spec.critical || spec.owns_actuators
                    ? "critical node requires a successful probe"
                    : "NON-CRITICAL NODE: launching under restart "
                      "supervision")});
    }
  }

  if (auto finding = MissingBinariesFinding(missing, options.bundle_dir)) {
    probe_findings.push_back(std::move(*finding));
  }

  auto diagnostics = naming::LintGraph(
      shapes, target_sources, target_mode_sources, require_target_coverage);
  diagnostics.insert(diagnostics.end(), probe_findings.begin(),
                     probe_findings.end());
  return diagnostics;
}

namespace {

// Why the nonempty `missing` cannot be probed, and the cure: the bundle to
// rebuild, or outside one, the `bazel build` of their labels.
std::string MissingBinariesMessage(const std::vector<NodeSpec>& missing,
                                   const std::string& bundle_dir) {
  std::string labels;
  for (const auto& spec : missing) {
    if (spec.target.starts_with("//") || spec.target.starts_with("@")) {
      labels += " " + spec.target;
    }
  }
  const std::string& first = missing.front().binary_path;
  std::string where = "no binary at " + first;
  if (missing.size() > 1) {
    where += " and " + std::to_string(missing.size() - 1) + " more";
  }
  if (std::filesystem::path{first}.is_relative()) {
    std::error_code ignored;
    where += ", relative to " + std::filesystem::current_path(ignored).string();
  }
  std::string message;
  if (!bundle_dir.empty()) {
    message = "missing from the bundle " + bundle_dir + " (" + where +
              "); rebuild and deploy the bundle";
  } else {
    message = "not built (" + where + ")";
    if (!labels.empty()) message += "; build them first: bazel build" + labels;
  }
  return message;
}

}  // namespace

std::optional<naming::Diagnostic> MissingBinariesFinding(
    const std::vector<NodeSpec>& missing, const std::string& bundle_dir) {
  if (missing.empty()) return std::nullopt;
  std::string names;
  bool fatal = false;
  for (const auto& spec : missing) {
    names += (names.empty() ? "" : ", ") + spec.name;
    fatal = fatal || spec.critical || spec.owns_actuators;
  }
  std::string message = MissingBinariesMessage(missing, bundle_dir);
  if (!fatal) {
    message += "; NON-CRITICAL: launching the rest under restart supervision";
  }
  return naming::Diagnostic{
      fatal ? naming::Severity::ERROR : naming::Severity::WARNING,
      std::move(names), std::move(message)};
}

naming::Diagnostic StudioBridgeFinding(const NodeSpec& spec, bool missing,
                                       const std::string& error,
                                       const std::string& bundle_dir) {
  return {naming::Severity::WARNING, spec.name,
          (missing ? MissingBinariesMessage({spec}, bundle_dir)
                   : "did not answer --describe (" + error + ")") +
              "; the session runs without Studio"};
}

std::string EndpointMismatch(const std::vector<naming::SourceShape>& declared,
                             const std::vector<naming::SourceShape>& live,
                             bool live_complete) {
  using Key =
      std::tuple<std::string, int, std::uint32_t, std::uint32_t, std::uint32_t>;
  constexpr std::uint32_t kLinted =
      naming::kSourceFlagExternal | naming::kSourceFlagOptional |
      naming::kSourceFlagObserver | naming::kSourceFlagHardwareRequest |
      naming::kSourceFlagUntargetedOutputs | naming::kSourceFlagOperatorArming |
      naming::kSourceFlagInternalDriverStation;
  const auto keys = [](const std::vector<naming::SourceShape>& sources) {
    std::vector<Key> out;
    for (const auto& source : sources) {
      if (source.kind == event::SourceKind::TIMER) continue;
      out.emplace_back(source.name, static_cast<int>(source.kind),
                       source.message_bytes, source.alignment,
                       source.flags & kLinted);
    }
    std::sort(out.begin(), out.end());
    return out;
  };
  const auto text = [](const std::vector<Key>& ends) {
    std::string out;
    for (const auto& [name, kind, bytes, alignment, flags] : ends) {
      if (!out.empty()) out += ", ";
      out += event::to_string(static_cast<event::SourceKind>(kind));
      out += " " + name + " (" + std::to_string(bytes) + " B, align " +
             std::to_string(alignment);
      if ((flags & naming::kSourceFlagExternal) != 0) out += ", external";
      if ((flags & naming::kSourceFlagOptional) != 0) out += ", optional";
      if ((flags & naming::kSourceFlagObserver) != 0) out += ", observer";
      if ((flags & naming::kSourceFlagHardwareRequest) != 0) {
        out += ", hardware_request";
      }
      if ((flags & naming::kSourceFlagUntargetedOutputs) != 0) {
        out += ", untargeted_outputs";
      }
      if ((flags & naming::kSourceFlagOperatorArming) != 0) {
        out += ", operator_arming";
      }
      if ((flags & naming::kSourceFlagInternalDriverStation) != 0) {
        out += ", internal_driver_station";
      }
      out += ")";
    }
    return out;
  };
  const auto described = keys(declared);
  const auto running = keys(live);
  std::vector<Key> live_only;
  std::vector<Key> described_only;
  std::set_difference(running.begin(), running.end(), described.begin(),
                      described.end(), std::back_inserter(live_only));
  if (live_complete) {
    std::set_difference(described.begin(), described.end(), running.begin(),
                        running.end(), std::back_inserter(described_only));
  }
  std::string out;
  if (!live_only.empty()) out = "live only: " + text(live_only);
  if (!described_only.empty()) {
    out += (out.empty() ? "" : "; ") + std::string{"described only: "} +
           text(described_only);
  }
  return out;
}

std::size_t CountDeclaredTopics(const std::vector<NodeDescription>& described) {
  std::vector<std::string> topics;
  for (const auto& node : described) {
    if (!node.answered) continue;
    for (const auto& source : node.declared.sources) {
      if (source.kind == event::SourceKind::TIMER) continue;
      if (std::find(topics.begin(), topics.end(), source.name) ==
          topics.end()) {
        topics.push_back(source.name);
      }
    }
  }
  return topics.size();
}

std::vector<RTMSQueue> CreateSessionSegments(
    const std::vector<NodeDescription>& described) {
  std::vector<RTMSQueue> segments;
  for (const auto& topic : SessionTopics(described)) {
    try {
      segments.emplace_back(
          topic.name, topic.message_bytes, topic.alignment,
          schema::Identity{topic.schema, topic.schema_hash, {}}, topic.slots,
          RTMSOptions{.session_owner = true});
    } catch (const std::exception& e) {
      throw std::runtime_error("cannot create the segment of " + topic.name +
                               ": " + e.what());
    }
  }
  return segments;
}

std::string GraphToJson(uint64_t session_id, const std::string& config_path,
                        const std::vector<NodeDescription>& described,
                        const std::vector<naming::Diagnostic>& diagnostics,
                        const std::string& config_sha256,
                        const std::vector<std::string>& can_buses) {
  std::ostringstream ss;
  ss << "{\n";
  ss << "  \"describe_version\": " << introspect::kDescribeVersion << ",\n";
  ss << "  \"session_id\": \"" << session_id << "\",\n";
  ss << "  \"config_path\": " << Quoted(config_path) << ",\n";
  ss << "  \"config_sha256\": " << Quoted(config_sha256) << ",\n";
  if (!can_buses.empty()) {
    ss << "  \"can_buses\": [";
    for (std::size_t i = 0; i < can_buses.size(); ++i) {
      if (i > 0) ss << ", ";
      ss << Quoted(can_buses[i]);
    }
    ss << "],\n";
  }
  ss << "  \"nodes\": [\n";
  for (std::size_t i = 0; i < described.size(); ++i) {
    const auto& node = described[i];
    ss << "    {\n";
    ss << "      \"name\": "
       << Quoted(node.answered ? node.declared.name : node.roster_name)
       << ",\n";
    ss << "      \"target\": "
       << Quoted(node.answered ? node.declared.target : node.target) << ",\n";
    ss << "      \"described\": " << (node.answered ? "true" : "false")
       << ",\n";
    if (!node.answered) {
      ss << "      \"describe_error\": " << Quoted(node.error) << ",\n";
    }
    ss << "      \"sources\": [";
    const std::size_t source_count =
        node.answered ? node.declared.sources.size() : 0;
    for (std::size_t j = 0; j < source_count; ++j) {
      const auto& source = node.declared.sources[j];
      ss << (j ? ",\n        {" : "\n        {");
      ss << "\"kind\": " << Quoted(event::to_string(source.kind));
      ss << ", \"name\": " << Quoted(source.name);
      ss << ", \"message_bytes\": " << source.message_bytes;
      ss << ", \"external\": " << (source.external() ? "true" : "false");
      ss << ", \"optional\": " << (source.optional() ? "true" : "false");
      ss << ", \"observer\": " << (source.observer() ? "true" : "false");
      if (source.kind != event::SourceKind::TIMER) {
        // As describe writes them: the hash a hex string, not a double.
        ss << ", \"schema\": " << Quoted(source.schema);
        ss << ", \"schema_hash\": "
           << Quoted(introspect::HexHash(source.schema_hash));
        ss << ", \"alignment\": " << source.alignment;
        ss << ", \"slots\": " << source.slots;
      }
      ss << "}";
    }
    ss << (source_count == 0 ? "]\n" : "\n      ]\n");
    ss << "    }" << (i + 1 < described.size() ? "," : "") << "\n";
  }
  ss << "  ],\n";
  ss << "  \"diagnostics\": [\n";
  for (std::size_t i = 0; i < diagnostics.size(); ++i) {
    const auto& diagnostic = diagnostics[i];
    ss << "    {\"severity\": "
       << Quoted(diagnostic.severity == naming::Severity::ERROR ? "error"
                                                                : "warning")
       << ", \"subject\": " << Quoted(diagnostic.subject)
       << ", \"message\": " << Quoted(diagnostic.message) << "}"
       << (i + 1 < diagnostics.size() ? "," : "") << "\n";
  }
  ss << "  ]\n";
  ss << "}\n";
  return ss.str();
}

}  // namespace talos::launcher
