#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/session_manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/reporter.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/node_impl.h"
#include "talOS/process/process.h"

namespace talos::detail {

// Tests only: when set, called with the options of the event log a run
// writes (a live run's, or --replay-inputs' output log) just before that
// writer is made, so an in-process test can hold the writer thread
// (LogWriterOptions::before_write) and see what a run whose own log has a
// gap reports. Empty otherwise. node_test declares it where it uses it.
std::function<void(event::log::LogWriterOptions&)> log_options_for_test;
// Tests only, likewise: called with a live run's Reporter options before the
// Reporter is made (a test turns off its copy of the event log flags).
// Empty otherwise.
std::function<void(introspect::Reporter::Options&)> reporter_options_for_test;

// Tests only: snapshot of this process's newest alive registry row for `name`
// (empty if none is published yet).
std::vector<introspect::naming::SourceShape> RegistrySourcesForTest(
    std::string_view name) {
  const auto reader = introspect::RegistryReader::open();
  if (!reader) return {};
  std::uint64_t best_gen = 0;
  std::vector<introspect::naming::SourceShape> out;
  const auto self_pid = static_cast<std::uint64_t>(
#if defined(_WIN32)
      ::_getpid()
#else
      ::getpid()
#endif
  );
  for (const auto& row : reader->nodes()) {
    if (row.name != name || row.pid != self_pid || !row.alive ||
        row.generation < best_gen) {
      continue;
    }
    best_gen = row.generation;
    out.clear();
    for (const auto& s : row.sources) {
      out.push_back(
          {s.kind, s.name, s.message_bytes, s.flags, {}, 0, s.alignment});
    }
  }
  return out;
}

namespace {

constexpr double kNsPerS = 1e9;

// Flags every node binary accepts.
struct Flags {
  std::string log_path;
  std::string replay_path;
  std::string replay_inputs;
  std::string config_path;
  std::string graph_path;
  int duration_s = 0;
  std::uint64_t session_id = 0;
  std::uint64_t log_max_bytes = 0;  // --log-max-bytes; 0 is unbounded
  // --log-window-us: LogWriterOptions::window; 0 ends segments on bytes only.
  std::chrono::nanoseconds log_window{0};
  bool simulation = false;
  bool describe = false;
  bool targeted_outputs = false;
  bool allow_capped_replay = false;
  bool log_set = false;  // --log was passed (vs. the /tmp default)
};

Flags ParseFlags(int argc, char** argv, const char* node_name) {
  if (node_name == nullptr) throw std::invalid_argument("null node_name");
  if (argc < 0 || (argc > 0 && argv == nullptr)) {
    throw std::invalid_argument("invalid argc/argv");
  }
  for (int i = 0; i < argc; ++i) {
    if (argv[i] == nullptr) {
      throw std::invalid_argument("null argv[" + std::to_string(i) + "]");
    }
  }
  Flags flags;
#if defined(_WIN32)
  flags.log_path = (std::filesystem::temp_directory_path() /
                    (std::string{node_name} + ".tlog"))
                       .string();
#else
  flags.log_path = std::string{"/tmp/"} + node_name + ".tlog";
#endif
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--sim") {
      flags.simulation = true;
    } else if (arg == "--describe") {
      flags.describe = true;
    } else if (arg == "--targeted-outputs") {
      flags.targeted_outputs = true;
    } else if (arg == "--allow-capped-replay") {
      flags.allow_capped_replay = true;
    } else if (arg == "--log" && i + 1 < argc) {
      flags.log_path = argv[++i];
      flags.log_set = true;
    } else if (arg == "--log-max-bytes" && i + 1 < argc) {
      flags.log_max_bytes =
          config::ParseUint64Flag("--log-max-bytes", argv[++i]);
    } else if (arg == "--log-window-us" && i + 1 < argc) {
      flags.log_window = event::log::ParseLogWindowUs(argv[++i]);
    } else if (arg == "--session-id" && i + 1 < argc) {
      flags.session_id = config::ParseUint64Flag("--session-id", argv[++i]);
    } else if (arg == "--config" && i + 1 < argc) {
      flags.config_path = argv[++i];
    } else if (arg == "--graph" && i + 1 < argc) {
      flags.graph_path = argv[++i];
    } else if (arg == "--replay" && i + 1 < argc) {
      flags.replay_path = argv[++i];
    } else if (arg == "--replay-inputs" && i + 1 < argc) {
      flags.replay_inputs = argv[++i];
    } else if (arg == "--duration-s" && i + 1 < argc) {
      flags.duration_s = config::ParseIntFlag("--duration-s", argv[++i], 0);
    } else {
      throw std::invalid_argument(
          "usage: node [--sim] [--describe] [--targeted-outputs] "
          "[--duration-s N] [--log PATH] "
          "[--log-max-bytes N] [--log-window-us N] [--session-id ID] "
          "[--config PATH] "
          "[--graph PATH] [--replay PATH] [--replay-inputs SESSION_DIR "
          "[--allow-capped-replay]]");
    }
  }
  if (!flags.replay_path.empty() && !flags.replay_inputs.empty()) {
    throw std::invalid_argument(
        "--replay and --replay-inputs exclude each other");
  }
  if (flags.allow_capped_replay && flags.replay_inputs.empty()) {
    throw std::invalid_argument(
        "--allow-capped-replay requires --replay-inputs SESSION_DIR");
  }
  if (flags.duration_s < 0) {
    throw std::invalid_argument("duration must be nonnegative");
  }
  if (flags.config_path.empty()) {
    throw std::invalid_argument("missing --config PATH");
  }
  return flags;
}

// The declared graph from --graph, read on first use, with this node's own
// entry stripped (declared_graph.json carries Pass-1 static senders of
// graph-reading nodes for other graph readers, so a reader never sees itself).
// Without the flag: under --replay-inputs, the one the replayed session was
// launched with (<session dir>/declared_graph.json, which the launcher writes
// into a session that runs a graph reader); none yet under --describe (the
// launcher's first pass); and an error otherwise, since a node that reads the
// graph cannot be built without one.
GraphSource GraphFromFlags(const Flags& flags, std::string_view node_name) {
  std::string path = flags.graph_path;
  std::string unreadable = "cannot read --graph " + path;
  if (path.empty() && !flags.replay_inputs.empty()) {
    path = (std::filesystem::path{flags.replay_inputs} / "declared_graph.json")
               .string();
    unreadable = std::string{node_name} +
                 " reads the declared graph, and the replayed session has "
                 "none: cannot read " +
                 path +
                 " (a session without a graph reader has none); pass --graph";
  }
  if (path.empty()) {
    if (flags.describe) return [] { return nullptr; };
    return [name = std::string{node_name}]() -> const DeclaredGraph* {
      throw std::runtime_error(
          name +
          " reads the declared graph: run it under the launcher, which "
          "passes --graph, or pass --graph <session dir>/declared_graph.json");
    };
  }
  auto graph = std::make_shared<std::optional<DeclaredGraph>>();
  return [graph, path = std::move(path), unreadable = std::move(unreadable),
          self_name = std::string{node_name}]() -> const DeclaredGraph* {
    if (!graph->has_value()) {
      std::ifstream file{path};
      if (!file) throw std::runtime_error(unreadable);
      const std::string text{std::istreambuf_iterator<char>{file}, {}};
      DeclaredGraph parsed;
      std::string error;
      if (!introspect::DescribeReader::ParseGraph(text, parsed, error)) {
        throw std::runtime_error("--graph " + path + ": " + error);
      }
      std::erase_if(parsed, [&](const introspect::Description& described) {
        return described.name == self_name;
      });
      graph->emplace(std::move(parsed));
    }
    return &**graph;
  };
}

// One node as the runner holds it. Members destroy in reverse: the user's
// object, then the Node its handles point into, then the loop port.
struct Hosted {
  std::unique_ptr<LoopPort> port;
  std::unique_ptr<Node> node;
  Instance user;
};

// Built the same way on every loop, so --describe reports, and replay
// checks, exactly what the live constructor registers.
Hosted Host(std::unique_ptr<LoopPort> port, const char* node_name,
            const Flags& flags, const InstanceFactory& make) {
  Hosted hosted;
  hosted.port = std::move(port);
  // An offline run has no session, even with --log (--replay-inputs always
  // has one): state a node keeps per session or across restarts must not be
  // read or written by a replay or a probe.
  const bool offline = flags.describe || !flags.replay_path.empty() ||
                       !flags.replay_inputs.empty();
  std::optional<std::filesystem::path> session_dir;
  if (flags.log_set && !offline) {
    session_dir.emplace(std::filesystem::path{flags.log_path}.parent_path());
  }
  NodeSetup setup;
  setup.name = node_name;
  setup.config_path = flags.config_path;
  setup.config = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfig(flags.config_path));
  setup.simulation = flags.simulation;
  setup.describing = flags.describe;
  // Ignored under --describe so a probe always reports the opt-out it declares
  // for the graph lint to judge; enforced on every run started with the flag.
  setup.require_targeted_outputs = flags.targeted_outputs && !flags.describe;
  setup.loop = hosted.port.get();
  setup.graph = GraphFromFlags(flags, node_name);
  setup.session_dir = std::move(session_dir);
  hosted.node = NodeAccess::create(std::move(setup));
  hosted.user = make(*hosted.node);
  NodeAccess::start(*hosted.node);
  return hosted;
}

template <class Loop>
Hosted Host(Loop& loop, const char* node_name, const Flags& flags,
            const InstanceFactory& make) {
  return Host(std::make_unique<LoopPortFor<Loop>>(loop), node_name, flags,
              make);
}

// A byte topic that goes nowhere, for runs that must leave a robot that may
// be running on this machine alone: --describe (the launcher's probe) must
// not claim its writers, and a node replayed offline must not attach to or
// write into its shared memory. The loop never logged byte topics, so replay
// cannot verify them anyway.
class DiscardedByteTopic final : public ByteTopic {
 public:
  bool write(std::span<const std::byte>) override { return true; }
};

// The loop port under --describe, --replay and --replay-inputs: the loop,
// with byte topics discarded.
template <class Loop>
class OfflinePort final : public LoopPortFor<Loop> {
 public:
  using LoopPortFor<Loop>::LoopPortFor;
  std::unique_ptr<ByteTopic> open_byte_topic(
      std::string_view, std::size_t, const BytePublishOptions&) override {
    return std::make_unique<DiscardedByteTopic>();
  }
};

// A node that reads its simulation flag diverges, or aborts, far from the cause
// when replayed with the other one: say so first. Only a warning, because a
// node that never reads it replays exactly either way.
void WarnOfOtherSimulationFlag(const Flags& flags,
                               const std::filesystem::path& session) {
  std::optional<bool> recorded;
  if (const auto text = event::session_manifest::ReadText(session)) {
    try {
      recorded = event::session_manifest::Parse(*text).simulation;
    } catch (const event::session_manifest::ManifestError&) {
      return;
    }
  }
  if (!recorded || *recorded == flags.simulation) return;
  std::fprintf(stderr, "warning: %s\n",
               *recorded
                   ? "the session was recorded with --sim and this replay is "
                     "without it; if it diverges or aborts, add --sim"
                   : "the session was recorded without --sim and this replay "
                     "is with it; if it diverges or aborts, drop --sim");
}

// --replay-inputs: this node, on a simulated loop on the recorded clock, fed
// every message the session logged on a topic it watches at its recorded
// time (talOS/events/input_replay.h). Its path must be a session directory
// (SESSION_DIR); a non-directory is refused naming the path as given, and any
// other filesystem error (such as EACCES) names the path and OS error. A node
// the session logged runs on its own recorded timeline (origin and run start,
// so its timers fire at the recorded deadlines, with loop_end() clamped before
// an unfired armed deadline for a lossless single-run log; see input_replay.h
// for the ARM_TIMER live-latency and backlog-drain-exit exceptions) and is
// handed what it received live, at the drains it received it in. What it sends
// is logged to --log. A topic recorded with another schema fails before
// anything runs; topics nobody recorded are listed. The run ends before the
// earliest gap or damaged stretch in a log it is fed from, says where, and
// exits 1 (event::ReplayInputs), as does a run whose own output log has a gap.
// Recorded timer firings it could not make where they were recorded are
// counted in a warning naming the first; the exit status is unchanged.
// A log it would be fed from that may have lost records nothing in it marks or
// bounds is refused before anything runs (a ReplayError, exit 1): one with a
// `.capped` marker or whose member the session manifest marks log_capped, a
// run's log without its EXIT record of a member it marks log_gap or
// recorder_failed, one with a missing or incomplete-header segment (including
// a first segment gone without a marker when a later numbered segment remains
// or the unnumbered active file's first intact record has dispatch_index > 1,
// or a missing segment before the unnumbered active file whose boundary jumps
// in dispatch_index (> prev + 1) or repeated-sender accepted-SEND sequence
// (> prev + 1)), and one whose damaged stretch nothing bounds. So is the
// node's own first-run log when it arms a timer and its first segment, or a
// segment before its first firing read, is gone or unreadable: the firing its
// run start is read from may have been in it; and, with no firing that gives
// the run start, when it holds no record of its run or a loss that may hold
// its firings.
int RunOnRecordedInputs(const char* node_name, const Flags& flags,
                        const InstanceFactory& make) {
  std::error_code ec;
  if (!std::filesystem::is_directory(flags.replay_inputs, ec)) {
    if (ec && ec != std::errc::no_such_file_or_directory &&
        ec != std::errc::not_a_directory) {
      throw std::invalid_argument("--replay-inputs " + flags.replay_inputs +
                                  ": " + ec.message());
    }
    throw std::invalid_argument("--replay-inputs " + flags.replay_inputs +
                                " is not a session directory");
  }
  WarnOfOtherSimulationFlag(flags, flags.replay_inputs);
  using Loop = event::SimulatedEventLoop<event::log::LogWriter>;
  const event::InputReplayOptions replay_options{.allow_capped =
                                                     flags.allow_capped_replay};
  const event::RecordedSession session{flags.replay_inputs, node_name,
                                       replay_options};
  event::SimulationEnvironment environment;
  event::log::LogWriterOptions log_options;
  if (log_options_for_test) log_options_for_test(log_options);
  Loop loop{environment,
            event::log::LogWriter{flags.log_path, node_name, log_options,
                                  flags.session_id},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  const Hosted hosted =
      Host(std::make_unique<OfflinePort<Loop>>(loop), node_name, flags, make);
  const event::InputReplayReport report =
      event::ReplayInputs(loop, environment, session, replay_options);

  std::printf(
      "replay-inputs: %zu logs of session %llu, %.3f s\n",
      session.log_paths().size(),
      static_cast<unsigned long long>(session.session_id()),
      static_cast<double>((session.end() - session.start()).count()) / kNsPerS);
  for (const auto& fed : report.fed) {
    std::printf("  fed %s: %zu messages (recorded by %s)\n", fed.topic.c_str(),
                fed.messages, fed.recorded_by.c_str());
  }
  for (const auto& topic : report.unrecorded) {
    std::printf("  not recorded: %s\n", topic.c_str());
  }
  // A log it was fed from lost records there: the run ended before them.
  if (report.stopped_at_gap.has_value()) {
    const event::InputReplayReport::Gap& gap = *report.stopped_at_gap;
    const double at =
        static_cast<double>((gap.at - session.start()).count()) / kNsPerS;
    if (gap.damage_offset.has_value()) {
      std::printf(
          "replay-inputs: stopped before damaged records in %s at byte %llu, "
          "%.6f s after the session start (topic %s)\n",
          gap.log.c_str(), static_cast<unsigned long long>(*gap.damage_offset),
          at, gap.topic.c_str());
    } else {
      std::printf(
          "replay-inputs: stopped before a log gap in %s at %.6f s after the "
          "session start (topic %s)\n",
          gap.log.c_str(), at, gap.topic.c_str());
    }
  }
  // Recorded firings the replayed loop could not make where they were
  // recorded: what ran around them is not in the recorded order. A warning,
  // not a failure: an undamaged log of an unchanged program has them (a
  // restart, a timer armed from a handler).
  if (report.first_unmade_firing.has_value()) {
    const event::RecordedFiring& firing = *report.first_unmade_firing;
    const event::Manifest& manifest = loop.manifest();
    const std::string timer = firing.timer < manifest.size()
                                  ? manifest[firing.timer].name
                                  : std::to_string(firing.timer);
    std::printf(
        "replay-inputs: WARNING: %zu recorded timer firings were not made at "
        "their recorded deadlines (first: timer '%s' at %.6f s after the "
        "session start), so the dispatches around them did not replay in "
        "recorded order: the program arms its timers otherwise than it did "
        "live (a restart, a timer armed from a handler, or changed timers)\n",
        report.unmade_firings, timer.c_str(),
        static_cast<double>((firing.deadline - session.start()).count()) /
            kNsPerS);
  }
  std::printf(
      "%s: dispatches=%llu recording_failed=%d recording_gaps=%llu "
      "records_lost=%llu log=%s\n",
      node_name, static_cast<unsigned long long>(loop.dispatch_count()),
      loop.recorder().failed(),
      static_cast<unsigned long long>(loop.recorder().gaps()),
      static_cast<unsigned long long>(loop.recorder().lost_records()),
      flags.log_path.c_str());
  if (loop.recorder().failed()) {
    std::fprintf(stderr, "%s\n", loop.recorder().error().c_str());
    return 1;
  }
  // An output log with a gap is incomplete evidence, like a failed one; and
  // a run that stopped before a gap did not replay the whole session.
  if (loop.recorder().incomplete() || report.stopped_at_gap.has_value()) {
    return 1;
  }
  return 0;
}

// Endpoint attributes of the loop's sources, each tagged with its exact
// manifest source_id so flags never smear across distinct endpoints sharing a
// topic name: optional subscriptions, observers, armed target-lane publishers,
// internal-only Driver Station subscriptions, and the devices layer's hardware
// request (marked when the node lifted the flush's live-target gate via
// mark_untargeted_outputs).
std::vector<introspect::EndpointAttribute> Endpoints(const Node& node) {
  return NodeEndpointAttributes(node);
}

std::uint32_t ByteTopicFlags(const NodeAccess::ByteTopicShape& topic) {
  return topic.external ? introspect::naming::kSourceFlagExternal : 0u;
}

// Byte topics bypass the loop, so its manifest misses them; they are
// declared to the registry here, with their own counters, wake failures
// included (the loop's wake_loss() sums only its own senders).
std::vector<introspect::Reporter::ExtraSource> ByteTopicSources(
    const Node& node) {
  std::vector<introspect::Reporter::ExtraSource> sources;
  const auto topics = NodeAccess::byte_topics(node);
  sources.reserve(topics.size());
  for (std::size_t i = 0; i < topics.size(); ++i) {
    sources.push_back({
        .kind = event::SourceKind::SENDER,
        .name = std::string{topics[i].topic},
        .message_bytes = static_cast<std::uint32_t>(topics[i].max_bytes),
        .alignment = static_cast<std::uint32_t>(kMessageAlignment),
        .flags = ByteTopicFlags(topics[i]),
        .events = [&node,
                   i] { return NodeAccess::byte_topic_published(node, i); },
        .dropped = [&node,
                    i] { return NodeAccess::byte_topic_dropped(node, i); },
        .wake_failures =
            [&node, i] {
              return NodeAccess::byte_topic_wake_failures(node, i);
            },
    });
  }
  return sources;
}

// Who drives the subsystem: each Target's policy and its latest selection.
std::vector<introspect::Reporter::Selection> Selections(const Node& node) {
  std::vector<introspect::Reporter::Selection> selections;
  const std::size_t count = NodeAccess::selection_count(node);
  selections.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const auto sources = NodeAccess::selection_sources(node, i);
    selections.push_back({
        .sources = {sources.begin(), sources.end()},
        .selected = [&node, i] { return NodeAccess::selected(node, i); },
    });
  }
  return selections;
}

}  // namespace

introspect::Description DescribeNode(
    const Node& node, std::string_view target, const event::Manifest& manifest,
    const std::vector<std::uint32_t>& source_flags) {
  auto description = introspect::DescribeManifest(
      std::string{node.name()}, std::string{target}, manifest,
      static_cast<std::uint32_t>(event::RealtimeEventLoop<>::Options{}.slots),
      Endpoints(node), source_flags);
  const schema::Identity bytes = schema::Bytes();
  for (const auto& topic : NodeAccess::byte_topics(node)) {
    introspect::naming::SourceShape source{
        event::SourceKind::SENDER, std::string{topic.topic},
        static_cast<std::uint32_t>(topic.max_bytes), ByteTopicFlags(topic)};
    source.schema = bytes.name;
    source.schema_hash = bytes.hash;
    source.alignment = static_cast<std::uint32_t>(kMessageAlignment);
    source.slots = static_cast<std::uint32_t>(topic.slots);
    description.sources.push_back(std::move(source));
  }
  description.reads_graph = NodeAccess::reads_graph(node);
  description.abi_update = NodeAccess::abi_update(node);
  description.params = NodeAccess::params_read(node);
  return description;
}

int RunMain(int argc, char** argv, const char* node_name,
            const char* node_target, const InstanceFactory& make) {
  try {
    const Flags flags = ParseFlags(argc, argv, node_name);
    // --describe builds the node for real and prints what its constructor
    // registered. The loop and Node::describing() are the only differences:
    // a simulated loop's channels live in this process and its byte topics
    // are discarded, so no shared memory, no hardware and no network is
    // touched, and the launcher can ask what a node is without starting a
    // robot, or while one runs. The loop never runs, so no update() or
    // callback sees a node built without its backends.
    if (flags.describe) {
      event::SimulationEnvironment environment;
      event::SimulatedEventLoop<> loop{environment};
      const Hosted hosted =
          Host(std::make_unique<OfflinePort<event::SimulatedEventLoop<>>>(loop),
               node_name, flags, make);
      introspect::Description description =
          DescribeNode(*hosted.node, node_target, loop.manifest(),
                       introspect::LoopSourceFlags(loop));
      // A run installs the stop handlers below, right after its flags parse
      // and before anything that can wait, and they unblock what a launcher
      // holds: a stop sent while this binary (or the Python interpreter
      // hosting it) was starting is held until then, then taken as one
      // during construction.
      description.holds_stop = true;
      std::printf("%s", introspect::DescribeToJson(description).c_str());
      return 0;
    }
    if (!flags.replay_path.empty()) {
      WarnOfOtherSimulationFlag(
          flags, std::filesystem::path{flags.replay_path}.parent_path());
      event::log::LogReader reader{flags.replay_path};
      event::ReplayEventLoop<> loop{reader};
      const Hosted hosted =
          Host(std::make_unique<OfflinePort<event::ReplayEventLoop<>>>(loop),
               node_name, flags, make);
      loop.run();
      // The log ends at its first gap for replay: what came before it
      // replayed, and nothing after it did. A gap outside any dispatch
      // (index 0, during construction) stops it before the first. A log
      // without its EXIT ends the same way at the dispatch it was cut in.
      const std::optional<event::log::LogGap>& gap = loop.stopped_at_gap();
      if (gap.has_value()) {
        std::printf(
            "replay: stopped at a log gap in %s before dispatch %llu: "
            "%s\n",
            flags.replay_path.c_str(),
            static_cast<unsigned long long>(
                std::max<std::uint64_t>(gap->first_dispatch_index, 1)),
            event::log::DescribeGap(*gap).c_str());
      }
      if (const std::optional<std::uint64_t>& cut = loop.ended_in_dispatch()) {
        std::printf(
            "replay: %s ends without its EXIT (cut short, its writer "
            "killed, or a segment its byte cap rotated out) %s %llu: "
            "replayed every dispatch before it\n",
            flags.replay_path.c_str(),
            *cut == 0 ? "before dispatch" : "in dispatch",
            static_cast<unsigned long long>(std::max<std::uint64_t>(*cut, 1)));
      }
      std::printf("replay: diverged=%d clean_exit=%d stopped_at_gap=%d\n",
                  loop.diverged(), loop.reached_exit(), gap.has_value());
      return loop.diverged() || !loop.reached_exit() ? 1 : 0;
    }
    if (!flags.replay_inputs.empty()) {
      return RunOnRecordedInputs(node_name, flags, make);
    }
    // Before anything slow: a stop (SIGINT/SIGTERM) during construction is
    // recorded instead of killing the process, and honoured once the
    // constructor returns. A constructor blocked in a restartable system call
    // stays blocked (the handlers restart it); the launcher's SIGKILL after its
    // grace bounds that.
    process::InstallStopHandlers();
    const int stop_fd = process::StopFd();
    if (stop_fd < 0) {
      throw std::runtime_error(
          std::string{node_name} +
          ": cannot create the stop pipe: " + std::strerror(errno));
    }
    // The launcher bounds each node's share of the session's log budget; at
    // the cap the log drops its oldest segments to keep the newest records
    // (LogWriterOptions::max_bytes) and `<log>.capped` marks it incomplete.
    // It also passes the session's log window, so every capped member keeps
    // about the same record time (LogWriterOptions::window).
    event::log::LogWriterOptions log_options;
    log_options.max_bytes = flags.log_max_bytes;
    log_options.window = flags.log_window;
    if (log_options_for_test) log_options_for_test(log_options);
    // The loop reads the stop flag between dispatches, so a stop takes effect
    // after the current dispatch even when overdue timers never let it wait
    // (an update() that overruns its period).
    event::RealtimeEventLoop<event::log::LogWriter>::Options loop_options;
    loop_options.stop = &process::stop_requested;
    event::RealtimeEventLoop<event::log::LogWriter> loop{
        event::log::LogWriter{flags.log_path, node_name, log_options,
                              flags.session_id},
        loop_options};
    // Keep the hosted node alive until the reporting thread has joined, while
    // publishing identity before any user constructor or backend
    // initialization.
    std::optional<Hosted> hosted;
    introspect::Reporter::Options reporter_options{
        .name = node_name,
        .target = node_target,
        .session_id = flags.session_id,
        .simulation = flags.simulation};
    if (reporter_options_for_test) reporter_options_for_test(reporter_options);
    introspect::Reporter reporter{std::move(reporter_options)};
    // The log marks its row as a gap opens (kFlagLogGap), not at the
    // reporter's next refresh, so a run killed during a gap is marked. The
    // row is claimed only now, after the loop and its writer exist, so the
    // writer takes it here, on the loop's thread, before any send; and lets
    // go of it before the Reporter (and the row's mapping) goes, ahead of
    // the node's destruction, which may still send.
    const introspect::NodeRegistration::FlagsWord row = reporter.row_flags();
    loop.recorder().set_gap_flags({.flags = row.flags,
                                   .bit = introspect::kFlagLogGap,
                                   .owner = row.generation,
                                   .expected = row.claimed});
    struct GapFlagsRelease {
      event::log::LogWriter& writer;
      ~GapFlagsRelease() { writer.set_gap_flags({}); }
    } const gap_flags_release{loop.recorder()};
    hosted.emplace(Host(loop, node_name, flags, make));
    if (process::stop_requested.load()) {
      // Stopped while constructing: a clean stop, without running the loop.
      std::printf("%s: stopped during construction\n", node_name);
      return 0;
    }
    // A stop from here on also makes the stop pipe readable, which ends the
    // loop's wait wherever it waits, and the loop exits from its own thread:
    // no thread polls for a stop, so an idle node is woken only by its own
    // timers and publications. A stop that lands before the run starts is
    // seen by the run's first flag check.
    loop.watch_fd(stop_fd, [&loop] {
      if (process::ConsumeStopWake()) loop.exit();
    });
    reporter.start(
        loop, ByteTopicSources(*hosted->node), Endpoints(*hosted->node),
        Selections(*hosted->node),
        [&node = *hosted->node] { return NodeAccess::outputs_held(node); });

    // Last, from this thread: the reporter is bookkeeping and must not
    // inherit the loop's realtime policy. The row carries the outcome, where
    // the launcher and session_report look for a loop that runs without its
    // grant.
    process::RealtimeOutcome realtime{.tier =
                                          NodeAccess::loop_tier(*hosted->node)};
    if (process::RealtimeRequested(flags.simulation)) {
      realtime = process::ConfigureRealtime(
          {.period = hosted->node->period(), .tier = realtime.tier});
    }
    reporter.set_realtime(realtime);
    if (flags.duration_s) {
      loop.run_for(std::chrono::seconds{flags.duration_s});
    } else {
      loop.run();
    }
    std::printf(
        "%s: dispatches=%llu recording_failed=%d recording_capped=%d "
        "recording_gaps=%llu records_lost=%llu\n",
        node_name, static_cast<unsigned long long>(loop.dispatch_count()),
        loop.recorder().failed(), loop.recorder().capped(),
        static_cast<unsigned long long>(loop.recorder().gaps()),
        static_cast<unsigned long long>(loop.recorder().lost_records()));
    if (loop.recorder().failed()) {
      std::fprintf(stderr, "%s\n", loop.recorder().error().c_str());
    }
    // A log with a gap is incomplete evidence, like a failed one.
    return loop.recorder().incomplete() ? 1 : 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
}

}  // namespace talos::detail
