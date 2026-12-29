#include "talOS/node/testing.h"

#if !defined(_WIN32)
#include <unistd.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/names.h"
#include "talOS/node/internal.h"

namespace talos::testing {
namespace {

// An inline config written to a file, so config_path() means the same thing
// in a test as under talos::Run. Removed with the Sim.
std::string WriteTempConfig(std::string_view toml) {
  const char* dir = std::getenv("TEST_TMPDIR");
#if defined(_WIN32)
  const std::filesystem::path base =
      (dir != nullptr && *dir != '\0') ? std::filesystem::path{dir}
                                       : std::filesystem::temp_directory_path();
  std::random_device rng;
  constexpr int kMaxAttempts = 128;
  constexpr char kHex[] = "0123456789abcdef";
  for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
    const std::uint64_t val =
        (static_cast<std::uint64_t>(rng()) << 32U) ^ rng();
    std::string name = "talos_sim_";
    for (int i = 0; i < 12; ++i) {
      name.push_back(kHex[(val >> (4U * i)) & 0xFU]);
    }
    name += ".toml";
    const std::filesystem::path candidate = base / name;
    if (std::filesystem::exists(candidate)) continue;
    std::ofstream out{candidate, std::ios::binary | std::ios::trunc};
    if (!out) continue;
    out.write(toml.data(), static_cast<std::streamsize>(toml.size()));
    out.close();
    if (out) return candidate.string();
  }
  throw std::runtime_error("Sim: cannot create temp config in " +
                           base.string());
#else
  std::string pattern = (std::filesystem::path{dir != nullptr ? dir : "/tmp"} /
                         "talos_sim_XXXXXX.toml")
                            .string();
  const int fd = ::mkstemps(pattern.data(), 5);
  if (fd < 0) throw std::runtime_error("Sim: cannot create " + pattern);
  ::close(fd);
  std::ofstream{pattern} << toml;
  return pattern;
#endif
}

// Byte topics by name: the newest message on each, once there is one.
using ByteTopics =
    std::map<std::string, std::optional<std::vector<std::byte>>, std::less<>>;

class LatestBytes final : public detail::ByteTopic {
 public:
  explicit LatestBytes(std::optional<std::vector<std::byte>>& latest)
      : latest_{latest} {}
  // Reuses the held message's buffer, so a steady stream of messages no
  // larger than the largest seen allocates nothing (AllocationProbe windows).
  bool write(std::span<const std::byte> message) override {
    if (latest_) {
      latest_->assign(message.begin(), message.end());
    } else {
      latest_.emplace(message.begin(), message.end());
    }
    return true;
  }

 private:
  std::optional<std::vector<std::byte>>& latest_;
};

// A node's port in the Sim: byte topics stay in memory, where latest_bytes
// reads them, rather than in shared memory. The loop records nothing, so the
// port keeps what a dispatch log's READ records would say, bounded to a
// count and the newest (SimAccess::reads).
class SimPort final : public detail::LoopPortFor<event::SimulatedEventLoop<>> {
 public:
  SimPort(event::SimulatedEventLoop<>& loop, ByteTopics& byte_topics)
      : LoopPortFor{loop}, loop_{loop}, byte_topics_{byte_topics} {}

  std::unique_ptr<detail::ByteTopic> open_byte_topic(
      std::string_view topic, std::size_t, const BytePublishOptions&) override {
    return std::make_unique<LatestBytes>(
        byte_topics_.try_emplace(std::string{topic}).first->second);
  }

  void record_read(std::uint16_t source_id, Time now, Time publish_time,
                   std::uint64_t sequence) override {
    LoopPortFor::record_read(source_id, now, publish_time, sequence);
    // As the loop does: only inside a dispatch, only for a watcher.
    const event::Manifest& manifest = loop_.manifest();
    if (!loop_.in_dispatch() || source_id >= manifest.size() ||
        manifest[source_id].kind != event::SourceKind::WATCHER) {
      return;
    }
    ++reads_.count;
    reads_.topic = manifest[source_id].name;
    reads_.now = now;
    reads_.publish_time = publish_time;
    reads_.sequence = sequence;
  }
  const detail::SimReads& reads() const { return reads_; }

 private:
  event::SimulatedEventLoop<>& loop_;
  ByteTopics& byte_topics_;
  detail::SimReads reads_;
};

}  // namespace

struct Sim::Impl {
  struct Hosted {
    std::string name;
    std::unique_ptr<event::SimulatedEventLoop<>> loop;
    std::unique_ptr<SimPort> port;
    std::unique_ptr<Node> node;
    detail::Instance user;
    // What this node got from NodeAccess::declared_graph, if it asked.
    detail::DeclaredGraph graph;
    // Pass-1 static non-telemetry-role senders registered before this node
    // first asked for the declared graph, matching DescribeGraph's Pass-1
    // export to other graph readers.
    std::optional<introspect::Description> pass1_static_senders;
    std::optional<Time> paused_until;
    ~Hosted() {
      user.reset();
      node.reset();
    }
  };
  struct Periodic {
    Duration period;
    Duration next;
    std::function<bool()> fn;
  };

  std::string config_path;
  bool owns_config_file = false;
  std::shared_ptr<const config::RobotConfig> config;
  std::optional<std::filesystem::path> session_dir;
  // Declared before the nodes: their loops and byte topics write here until
  // they are gone.
  event::SimulationEnvironment environment;
  ByteTopics byte_topics;
  std::vector<std::unique_ptr<Hosted>> nodes;
  std::vector<Periodic> periodic;
  Duration now{0};
  bool stepping = false;

  // Rounds at one instant before step() gives up on nodes that keep
  // publishing to each other's prompt subscriptions without time passing.
  static constexpr int kMaxRoundsPerInstant = 1000;

  ~Impl() {
    nodes.clear();
    if (owns_config_file) {
      std::error_code ec;
      std::filesystem::remove(config_path, ec);
    }
  }

  // Runs every node's loop up to `until` in the order the nodes were added,
  // ending a pause that ends by then, and then the periodic hooks due by
  // then. `now` advances to `until` before node dispatches so callbacks that
  // read sim.now() or inject via sim.publish() see the frontier instant.
  void Round(Duration until) {
    now = until;
    const Time at = Time::from_nanos(until.count());
    for (const auto& hosted : nodes) {
      if (hosted->paused_until) {
        hosted->loop->advance_until(at);
        if (at < *hosted->paused_until) continue;
        hosted->paused_until.reset();
      }
      hosted->loop->run_until(at);
    }
    RunPeriodic();
  }

  // Whether a running node has something due by now: a prompt publication
  // made at this instant after the node had run, by a node added after it,
  // a hook or the harness.
  bool Due(const Hosted& hosted) const {
    return !hosted.paused_until && hosted.loop->started() &&
           hosted.loop->next_deadline() <= Time::from_nanos(now.count());
  }

  // Starts every loop not yet started and not paused at now, in add order,
  // arming its timers and delivering what it is due there. A loop's start
  // can run prompt handlers that publish to a loop started before it, so
  // Settle() must follow before any next deadline is read.
  void StartLoops() {
    const Time at = Time::from_nanos(now.count());
    for (const auto& hosted : nodes) {
      if (!hosted->paused_until && !hosted->loop->started()) {
        hosted->loop->run_until(at);
      }
    }
  }

  // Runs rounds at now until no node is due there.
  void Settle() {
    for (int rounds = 0;; ++rounds) {
      bool due = false;
      for (const auto& hosted : nodes) due = due || Due(*hosted);
      if (!due) return;
      if (rounds == kMaxRoundsPerInstant) {
        throw std::runtime_error(NotSettling());
      }
      Round(now);
    }
  }

  std::string NotSettling() const {
    const Time at = Time::from_nanos(now.count());
    std::string message = "Sim: " + std::to_string(kMaxRoundsPerInstant) +
                          " rounds at " + std::to_string(now.count()) +
                          " ns did not settle (a zero-time publish cycle?); "
                          "still due:";
    for (const auto& hosted : nodes) {
      if (!Due(*hosted)) continue;
      message += " node '" + hosted->name + "' (";
      const char* separator = "";
      for (const std::string& topic : hosted->loop->due_prompt_topics(at)) {
        message += separator + topic;
        separator = ", ";
      }
      message += ")";
    }
    return message;
  }

  void RunPeriodic() {
    for (std::size_t i = 0; i < periodic.size();) {
      bool keep = true;
      while (keep && now >= periodic[i].next) {
        // Move out rather than copying `std::function` so Sim::step() never
        // heap-allocates under AllocationProbe while still staying safe if
        // `fn()` appends to `periodic` via SimAccess::every().
        auto fn = std::move(periodic[i].fn);
        struct RestoreFn {
          std::vector<Periodic>& vec;
          std::size_t idx;
          std::function<bool()>& fn;
          ~RestoreFn() { vec[idx].fn = std::move(fn); }
        };
        {
          RestoreFn restore{periodic, i, fn};
          keep = fn();
        }
        if (periodic[i].period > Duration::max() - periodic[i].next) {
          periodic[i].next = Duration::max();
          break;
        }
        periodic[i].next += periodic[i].period;
      }
      if (keep) {
        ++i;
      } else {
        periodic.erase(periodic.begin() + static_cast<std::ptrdiff_t>(i));
      }
    }
  }
};

Sim::Sim() : impl_{std::make_unique<Impl>()} {}

Sim::Sim(std::string config_path)
    : Sim{config_path, config::ParseRobotConfig(config_path)} {}

Sim::Sim(std::string config_path, config::RobotConfig config) : Sim{} {
  impl_->config =
      std::make_shared<const config::RobotConfig>(std::move(config));
  impl_->config_path = std::move(config_path);
}

Sim Sim::FromToml(std::string_view robot_toml) {
  Sim sim;
  sim.impl_->config_path = WriteTempConfig(robot_toml);
  sim.impl_->owns_config_file = true;
  sim.impl_->config = std::make_shared<const config::RobotConfig>(
      config::ParseRobotConfig(sim.impl_->config_path));
  return sim;
}

Sim::~Sim() = default;
Sim::Sim(Sim&&) noexcept = default;
Sim& Sim::operator=(Sim&&) noexcept = default;

Time Sim::now() const { return Time::from_nanos(impl_->now.count()); }

void Sim::set_session_dir(std::optional<std::filesystem::path> dir) {
  impl_->session_dir = std::move(dir);
}

Node& Sim::node(std::string_view node_name) {
  for (const auto& hosted : impl_->nodes) {
    if (hosted->name == node_name) return *hosted->node;
  }
  throw std::invalid_argument("Sim: no node named '" + std::string{node_name} +
                              "'");
}

void Sim::remove(std::string_view node_name) {
  Impl& impl = *impl_;
  if (impl.stepping) {
    throw std::logic_error("Sim: remove() cannot be called inside step()");
  }
  const auto it = std::find_if(
      impl.nodes.begin(), impl.nodes.end(),
      [&](const auto& hosted) { return hosted->name == node_name; });
  if (it == impl.nodes.end()) {
    throw std::invalid_argument("Sim: no node named '" +
                                std::string{node_name} + "'");
  }
  impl.nodes.erase(it);
}

void Sim::pause(std::string_view node_name, Duration duration) {
  Impl& impl = *impl_;
  if (impl.stepping) {
    throw std::logic_error("Sim: pause() cannot be called inside step()");
  }
  if (duration < Duration::zero()) {
    throw std::invalid_argument("Sim: negative pause");
  }
  if (duration > Duration::max() - impl.now) {
    throw std::invalid_argument("Sim: pause duration overflows clock");
  }
  for (const auto& hosted : impl.nodes) {
    if (hosted->name == node_name) {
      hosted->paused_until = now() + duration;
      return;
    }
  }
  throw std::invalid_argument("Sim: no node named '" + std::string{node_name} +
                              "'");
}

namespace {

struct Stepping {
  bool& flag;
  explicit Stepping(bool& f) : flag{f} { flag = true; }
  ~Stepping() { flag = false; }
};

}  // namespace

void Sim::resume(std::string_view node_name) {
  Impl& impl = *impl_;
  if (impl.stepping) {
    throw std::logic_error("Sim: resume() cannot be called inside step()");
  }
  for (const auto& hosted : impl.nodes) {
    if (hosted->name == node_name) {
      if (hosted->paused_until) {
        hosted->paused_until.reset();
        const Stepping stepping{impl.stepping};
        hosted->loop->run_until(now());
        impl.Settle();
      }
      return;
    }
  }
  throw std::invalid_argument("Sim: no node named '" + std::string{node_name} +
                              "'");
}

std::optional<std::vector<std::byte>> Sim::latest_bytes(
    std::string_view topic) const {
  const auto found = impl_->byte_topics.find(topic);
  if (found == impl_->byte_topics.end()) return std::nullopt;
  return found->second;
}

// One chronological frontier: each round finds the earliest pending instant
// across every hosted loop (a timer, or a prompt publication), Sim::every
// hooks and pause ends, and runs each loop exactly up to it, in the order the
// nodes were added, then the hooks. No loop therefore runs past a time
// another has not reached, and at one instant an earlier-added node's
// publications are visible to later ones. Rounds then repeat at that instant
// while a node is due there, so a prompt publication reaches an earlier-added
// node (or arrives from a hook or the harness) at the instant it was made.
void Sim::step(Duration d) {
  if (d < Duration::zero()) throw std::invalid_argument("Sim: negative step");
  Impl& impl = *impl_;
  if (impl.stepping) {
    throw std::logic_error("Sim: step() cannot be called inside step()");
  }
  if (d > Duration::max() - impl.now) {
    throw std::invalid_argument("Sim: step duration overflows clock");
  }
  const Stepping stepping{impl.stepping};
  const Duration end = impl.now + d;
  impl.RunPeriodic();
  impl.StartLoops();
  for (;;) {
    impl.Settle();
    if (impl.now >= end) break;
    Duration next = end;
    for (const auto& p : impl.periodic) next = std::min(next, p.next);
    for (const auto& hosted : impl.nodes) {
      if (hosted->paused_until) {
        next = std::min(next, Duration{hosted->paused_until->nanos()});
        continue;
      }
      next = std::min(next, Duration{hosted->loop->next_deadline().nanos()});
    }
    impl.Round(std::max(next, impl.now));
  }
}

}  // namespace talos::testing

namespace talos::detail {

using testing::Sim;

void* SimAccess::add_instance(Sim& sim, std::string_view node_name,
                              const InstanceFactory& make) {
  Sim::Impl& impl = *sim.impl_;
  if (impl.stepping) {
    throw std::logic_error("Sim: add() cannot be called inside step()");
  }
  for (const auto& hosted : impl.nodes) {
    if (hosted->name == node_name) {
      throw std::invalid_argument("Sim: node '" + std::string{node_name} +
                                  "' added twice");
    }
  }
  auto hosted = std::make_unique<Sim::Impl::Hosted>();
  hosted->name = std::string{node_name};
  hosted->loop = std::make_unique<event::SimulatedEventLoop<>>(
      impl.environment, event::SimulatedEventLoop<>::Options{
                            .start = Time::from_nanos(impl.now.count()),
                        });
  hosted->port =
      std::make_unique<testing::SimPort>(*hosted->loop, impl.byte_topics);
  // The declared graph, as the launcher builds it: every node added before
  // this one that does not read the graph itself, plus the Pass-1 static
  // non-telemetry-role senders of earlier graph-reading nodes (excluding
  // self). Add a graph-reading node (telemetry, teleop) after the nodes it
  // should see.
  Sim::Impl::Hosted* self = hosted.get();
  hosted->node = NodeAccess::create(NodeSetup{
      .name = hosted->name,
      .config_path = impl.config_path,
      .config = impl.config,
      .simulation = true,
      .loop = hosted->port.get(),
      .graph = [&impl, self]() -> const detail::DeclaredGraph* {
        if (!self->pass1_static_senders.has_value()) {
          introspect::Description static_pub =
              detail::DescribeNode(*self->node, "", self->loop->manifest(),
                                   introspect::LoopSourceFlags(*self->loop));
          std::erase_if(static_pub.sources,
                        [](const introspect::naming::SourceShape& source) {
                          return source.kind != event::SourceKind::SENDER ||
                                 introspect::naming::Role(source.name) ==
                                     "telemetry";
                        });
          self->pass1_static_senders.emplace(std::move(static_pub));
        }
        self->graph.clear();
        for (const auto& other : impl.nodes) {
          if (other.get() == self || other->name == self->name) continue;
          if (!NodeAccess::reads_graph(*other->node)) {
            self->graph.push_back(detail::DescribeNode(
                *other->node, "", other->loop->manifest(),
                introspect::LoopSourceFlags(*other->loop)));
            continue;
          }
          if (other->pass1_static_senders &&
              !other->pass1_static_senders->sources.empty()) {
            self->graph.push_back(*other->pass1_static_senders);
          }
        }
        return &self->graph;
      },
      .session_dir = impl.session_dir,
  });
  hosted->user = make(*hosted->node);
  NodeAccess::start(*hosted->node);
  void* user = hosted->user.get();
  impl.nodes.push_back(std::move(hosted));
  return user;
}

const std::string& SimAccess::config_path(const Sim& sim) {
  return sim.impl_->config_path;
}

const config::RobotConfig& SimAccess::config(const Sim& sim) {
  return *sim.impl_->config;
}

void SimAccess::every(Sim& sim, Duration period, std::function<bool()> fn) {
  if (period <= Duration::zero() || !fn) {
    throw std::invalid_argument("Sim::every needs a positive period and a fn");
  }
  sim.impl_->periodic.push_back({period, sim.impl_->now, std::move(fn)});
}

namespace {

std::uint32_t CheckRawSize(std::string_view topic, std::size_t bytes) {
  if (bytes == 0 || bytes > std::numeric_limits<std::uint32_t>::max()) {
    throw std::invalid_argument("Sim: bad message size " +
                                std::to_string(bytes) + " on '" +
                                std::string{topic} + "'");
  }
  return static_cast<std::uint32_t>(bytes);
}

}  // namespace

void SimAccess::publish_raw(Sim& sim, std::string_view topic, const void* data,
                            std::size_t bytes) {
  const std::uint32_t size = CheckRawSize(topic, bytes);
  if (data == nullptr) {
    throw std::invalid_argument("Sim: null message on '" + std::string{topic} +
                                "'");
  }
  sim.impl_->environment.channel(topic, size)
      .publish(std::span<const std::byte>{static_cast<const std::byte*>(data),
                                          bytes},
               sim.now());
}

std::uint64_t SimAccess::message_count(const Sim& sim, std::string_view topic,
                                       std::size_t bytes) {
  return sim.impl_->environment.channel(topic, CheckRawSize(topic, bytes))
      .next_sequence();
}

void SimAccess::read_raw(const Sim& sim, std::string_view topic,
                         std::size_t bytes, std::uint64_t sequence, void* out) {
  const std::uint32_t size = CheckRawSize(topic, bytes);
  if (out == nullptr) {
    throw std::invalid_argument("Sim: null output buffer on '" +
                                std::string{topic} + "'");
  }
  auto& channel = sim.impl_->environment.channel(topic, size);
  if (sequence >= channel.next_sequence()) {
    throw std::out_of_range("Sim: no message " + std::to_string(sequence) +
                            " on '" + std::string{topic} + "'");
  }
  channel.copy_to(sequence,
                  std::span<std::byte>{static_cast<std::byte*>(out), bytes});
}

SimReads SimAccess::reads(const Sim& sim, std::string_view node_name) {
  for (const auto& hosted : sim.impl_->nodes) {
    if (hosted->name == node_name) return hosted->port->reads();
  }
  throw std::invalid_argument("Sim: no node named '" + std::string{node_name} +
                              "'");
}

Time SimAccess::publish_time(const Sim& sim, std::string_view topic,
                             std::size_t bytes, std::uint64_t sequence) {
  return sim.impl_->environment.channel(topic, CheckRawSize(topic, bytes))
      .publish_time(sequence);
}

}  // namespace talos::detail
