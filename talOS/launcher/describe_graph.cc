#include "talOS/launcher/describe_graph.h"

#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "bridge/topics.h"
#include "talOS/introspection/endpoint_key.h"
#include "talOS/launcher/console_line.h"
#include "talOS/launcher/session.h"
#include "talOS/launcher/spawn.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

constexpr std::size_t kMaxDescribeBytes = std::size_t{4} * 1024 * 1024;
constexpr std::size_t kProbeReadBufferBytes = 4096;
constexpr std::chrono::milliseconds kWaitPidPollMs{1};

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
    char buffer[kProbeReadBufferBytes];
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
      if (StopWithin(active_stop_fd, kWaitPidPollMs)) {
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
    bool require_target_coverage, const naming::TargetLanes& target_lanes,
    int stop_fd) {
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
  if (studio && studio_probe.joinable()) {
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
                        std::move(sources), spec.name == kHardwareNodeName,
                        spec.name});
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

  auto diagnostics =
      naming::LintGraph(shapes, target_sources, target_mode_sources,
                        require_target_coverage, target_lanes);
  diagnostics.insert(diagnostics.end(), probe_findings.begin(),
                     probe_findings.end());
  return diagnostics;
}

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
  return naming::LiveEndpointMismatch(declared, live, live_complete);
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
