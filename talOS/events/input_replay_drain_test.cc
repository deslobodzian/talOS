// Input replay (input_replay.h): realtime-shaped own-run recordings, drain
// ordering under caps and dual watchers, late/unmade firings, self-echoed
// topics, and latest-value drop/sequence replay.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <optional>
#include <ostream>
#include <random>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/input_replay_test_support.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/replay_event_loop.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/time.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using input_replay_test::FinishLog;
using input_replay_test::kOrigin;
using input_replay_test::kSessionMs;
using input_replay_test::kTopics;
using input_replay_test::Loop;
using input_replay_test::ManifestOf;
using input_replay_test::Producer;
using input_replay_test::ReadBackLogOptions;
using input_replay_test::SensorWriter;
using input_replay_test::WriteTickAndSend;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::ThrowsContaining;

// --- realtime-shaped recordings of the replayed program's own run ---------

constexpr std::string_view kProbeLatest = "/probe/latest";
constexpr std::string_view kProbePrompt = "/probe/prompt";
constexpr std::string_view kProbeQuiet = "/probe/quiet";
constexpr Duration kProbePeriod = 1ms;

struct ProbeSeen {
  std::uint16_t source{0};
  std::int64_t value{0};
  std::array<int, 3> values{};
  bool operator==(const ProbeSeen&) const = default;
};

std::ostream& operator<<(std::ostream& out, const ProbeSeen& seen) {
  return out << "{source " << seen.source << ", value " << seen.value
             << ", sees " << seen.values[0] << "/" << seen.values[1] << "/"
             << seen.values[2] << "}";
}

template <typename L, auto Handler, typename Obj>
void WatchLatestSensor(L& loop, std::string_view topic, Obj* obj) {
  loop.register_watcher(
      topic, sizeof(EventsTest::SensorMessage),
      alignof(EventsTest::SensorMessage),
      schema::Of<EventsTest::SensorMessage>(),
      make_message_thunk<EventsTest::SensorMessage, Handler>(obj),
      /*latest_only=*/true);
}

template <typename L>
class Probe {
 public:
  explicit Probe(L& loop)
      : tick_{make_timer<&Probe::on_tick>(loop, "tick", this)} {
    WatchLatestSensor<L, &Probe::on_message>(loop, kProbeLatest, this);
    prompt_ = watch<EventsTest::SensorMessage, &Probe::on_message>(
        loop, kProbePrompt, this);
    watch<EventsTest::SensorMessage, &Probe::on_message>(loop, kProbeQuiet,
                                                         this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }
  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<ProbeSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({context.source_id, context.event_time.nanos(), values_});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - 1U) = message.sensor_id();
    seen.push_back({context.source_id, message.sensor_id(), values_});
  }
  Timer<L> tick_;
  std::uint16_t prompt_{0};
  std::array<int, 3> values_{};
};

template <typename L>
class TwiceWatcher {
 public:
  explicit TwiceWatcher(L& loop)
      : tick_{make_timer<&TwiceWatcher::on_tick>(loop, "tick", this)} {
    WatchLatestSensor<L, &TwiceWatcher::on_message>(loop, kProbeLatest, this);
    prompt_ = watch<EventsTest::SensorMessage, &TwiceWatcher::on_message>(
        loop, kProbeLatest, this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }
  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<ProbeSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({context.source_id, context.event_time.nanos(), values_});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - 1U) = message.sensor_id();
    seen.push_back({context.source_id, message.sensor_id(), values_});
  }
  Timer<L> tick_;
  std::uint16_t prompt_{0};
  std::array<int, 3> values_{};
};

struct LiveDispatch {
  std::uint16_t source{0};
  MonotonicTime event_time;
  MonotonicTime now;
  MonotonicTime published;
  std::uint64_t sequence{0};
  int value{0};
  int sent{0};
  std::uint64_t dropped{0};
};

template <template <typename> class P>
void WriteLiveLog(const std::string& dir, const std::vector<LiveDispatch>& run,
                  const std::string& file = "probe.tlog",
                  MonotonicTime origin = kOrigin) {
  log::LogWriter writer{dir + "/" + file, "probe", ReadBackLogOptions()};
  const Manifest manifest = ManifestOf<P<Loop>>(dir + "/unused.tlog");
  const auto sender = std::find_if(
      manifest.begin(), manifest.end(), [](const Registration& registration) {
        return registration.kind == SourceKind::SENDER;
      });
  writer.start(manifest, origin);
  std::uint64_t index = 0;
  std::uint64_t sends = 0;
  for (const LiveDispatch& live : run) {
    const bool firing = live.published == MonotonicTime{};
    const EventsTest::SensorMessage message{live.value, 0.0F, 0.0F};
    const Context context{
        .kind = firing ? EventKind::TIMER : EventKind::MESSAGE,
        .source_id = live.source,
        .dispatch_index = ++index,
        .event_time = live.event_time,
        .now = live.now,
        .publish_time = firing ? MonotonicTime{} : live.published,
        .sequence =
            firing ? std::max<std::uint64_t>(live.sequence, 1) : live.sequence,
        .dropped = firing ? 0 : live.dropped};
    writer.dispatch(context, firing ? std::span<const std::byte>{}
                                    : std::as_bytes(std::span{&message, 1}));
    if (live.sent != 0 && sender != manifest.end()) {
      const EventsTest::SensorMessage sent{live.sent, 0.0F, 0.0F};
      writer.send(context, sender->id, std::as_bytes(std::span{&sent, 1}),
                  /*status=*/0, sends++);
    }
  }
  FinishLog(writer, ++index, run.back().now + 1us);
}

template <template <typename> class P>
auto LiveOf(const std::string& dir, const std::string& file = "probe.tlog") {
  log::LogReader reader{dir + "/" + file};
  ReplayEventLoop<> replay{reader};
  P<ReplayEventLoop<>> program{replay};
  replay.run();
  EXPECT_FALSE(replay.diverged());
  EXPECT_TRUE(replay.reached_exit());
  return program.seen;
}

template <template <typename> class P>
auto ReplayedOf(const std::string& dir, std::size_t cap = 64,
                Delivery delivery = Delivery::ON_PUBLISH,
                InputReplayReport* report = nullptr) {
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .max_messages_per_tick = cap,
                                             .delivery = delivery,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  P<SimulatedEventLoop<>> program{loop};
  for (const std::uint16_t id : program.prompts()) loop.set_prompt(id);
  const InputReplayReport replayed = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(replayed.stopped_at_gap.has_value());
  if (report != nullptr) *report = replayed;
  return program.seen;
}

// REQ-OPS-14
TEST(InputReplay, AProgramsOwnRunReplaysInItsRecordedDispatchOrder) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const std::vector<Row> rows = {
      {"a wake drains a latest value before the prompt callback",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2600us), at(2600us), at(2300us), 0, 1},
        {2, at(2500us), at(2602us), at(2500us), 0, 2}}},
      {"a prompt message published after a deadline wakes before the timer",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {0, at(3ms), at(3005us)},
        {2, at(4020us), at(4050us), at(4020us), 0, 1},
        {2, at(4ms), at(4070us), at(4060us), 1, 2},
        {0, at(4ms), at(4080us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<Probe>(dir.path().string(), row.run);
    const std::vector<ProbeSeen> live = LiveOf<Probe>(dir.path().string());
    ASSERT_EQ(live.size(), row.run.size());
    EXPECT_EQ(ReplayedOf<Probe>(dir.path().string()), live);
  }
}

// REQ-OPS-14
TEST(InputReplay, ALatestWatcherOfATopicWatchedTwiceSeesOnlyWhatItTookLive) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<TwiceWatcher>(dir.path().string(),
                             {{0, at(1ms), at(1005us)},
                              {1, at(2ms), at(2001us), at(1600us), 1, 2},
                              {2, at(2ms), at(2002us), at(1500us), 0, 1},
                              {2, at(2ms), at(2003us), at(1600us), 1, 2},
                              {0, at(2ms), at(2004us)}});
  const std::vector<ProbeSeen> live = LiveOf<TwiceWatcher>(dir.path().string());
  ASSERT_EQ(live.size(), 5U);
  EXPECT_EQ(ReplayedOf<TwiceWatcher>(dir.path().string()), live);
}

template <typename L>
class Flooded {
 public:
  explicit Flooded(L& loop)
      : tick_{make_timer<&Flooded::on_tick>(loop, "tick", this)} {
    prompt_ = watch<EventsTest::SensorMessage, &Flooded::on_message>(
        loop, kProbePrompt, this);
    watch<EventsTest::SensorMessage, &Flooded::on_message>(loop, kProbeQuiet,
                                                           this);
    WatchLatestSensor<L, &Flooded::on_message>(loop, kProbeLatest, this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }
  std::vector<std::uint16_t> prompts() const { return {prompt_}; }
  std::vector<std::pair<std::uint16_t, int>> seen;

 private:
  void on_tick(const Context& context) {
    seen.emplace_back(context.source_id, 0);
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.source_id, message.sensor_id());
  }
  Timer<L> tick_;
  std::uint16_t prompt_{0};
};

// REQ-OPS-14
TEST(InputReplay, ADrainTheReplayLoopCannotTakeWholeReplaysInOrder) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::size_t cap;
    std::vector<LiveDispatch> run;
  };
  std::vector<LiveDispatch> capped = {
      {0, at(1ms), at(1005us)}, {1, at(1500us), at(1500us), at(1500us), 0, 1}};
  for (int i = 0; i < 5; ++i) {
    capped.push_back({2, at(1500us), at(1501us + i * 1us), at(1400us),
                      static_cast<std::uint64_t>(i), 10 + i});
  }
  capped.push_back({1, at(1600us), at(1600us), at(1600us), 1, 2});
  capped.push_back({0, at(2ms), at(2005us)});
  std::vector<LiveDispatch> latest = {{0, at(1ms), at(1005us)}};
  for (int i = 0; i < 64; ++i) {
    latest.push_back({2, at(2ms), at(2001us), at(1500us),
                      static_cast<std::uint64_t>(i), 100 + i});
  }
  latest.push_back({3, at(2ms), at(2002us), at(1600us), 0, 1});
  latest.push_back({3, at(2ms), at(2003us), at(2002us), 1, 2});
  latest.push_back({0, at(2ms), at(2004us)});
  std::vector<LiveDispatch> flooded = {
      {0, at(1ms), at(1005us)}, {1, at(2ms), at(2001us), at(1900us), 0, 1}};
  for (int i = 0; i < 65; ++i) {
    flooded.push_back({2, at(2ms), at(2002us), at(1800us),
                       static_cast<std::uint64_t>(i), 100 + i});
  }
  flooded.push_back({0, at(2ms), at(2003us)});
  const std::vector<Row> rows = {
      {"a replay loop with a smaller cap than the live loop's", 2, capped},
      {"two receipts of a latest-value topic in one recorded drain", 64,
       latest},
      {"a timer pass's catch-up drain, on the live cap", 64, flooded},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<Flooded>(dir.path().string(), row.run);
    const auto live = LiveOf<Flooded>(dir.path().string());
    ASSERT_EQ(live.size(), row.run.size());
    EXPECT_EQ(ReplayedOf<Flooded>(dir.path().string(), row.cap), live);
  }
}

enum class Reads : std::uint8_t { kLatest, kPrompt, kQuiet };
struct Watching {
  Reads reads;
  std::size_t topic;
};
using Layout = std::array<Watching, 3>;
constexpr std::size_t kEchoTopic = 3;
constexpr std::array<Layout, 6> kLayouts = {{
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 1}, {Reads::kQuiet, 2}}},
    {{{Reads::kPrompt, 0}, {Reads::kQuiet, 1}, {Reads::kLatest, 2}}},
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 0}, {Reads::kQuiet, 1}}},
    {{{Reads::kQuiet, 1}, {Reads::kLatest, 0}, {Reads::kPrompt, 0}}},
    {{{Reads::kPrompt, 0}, {Reads::kQuiet, kEchoTopic}, {Reads::kLatest, 1}}},
    {{{Reads::kLatest, 0}, {Reads::kPrompt, 0}, {Reads::kPrompt, 1}}},
}};
constexpr std::array<std::string_view, 4> kShapedTopics = {
    "/shaped/first", "/shaped/second", "/shaped/third", "/shaped/echo"};
constexpr int kEchoed = 1000;
constexpr std::array<Duration, 2> kShapedPeriods = {1ms, 2ms};
constexpr std::uint16_t kShapedTimers = 2;

struct ShapedSeen {
  ProbeSeen seen;
  std::int64_t event_ns{0};
  std::uint64_t cycles{0};
  std::uint64_t sequence{0};
  std::uint64_t dropped{0};
  bool operator==(const ShapedSeen&) const = default;
};

std::ostream& operator<<(std::ostream& out, const ShapedSeen& seen) {
  return out << seen.seen << " at " << seen.event_ns << " cycles "
             << seen.cycles << " sequence " << seen.sequence << " dropped "
             << seen.dropped;
}

template <typename L, std::size_t kLayout>
class Shaped {
 public:
  explicit Shaped(L& loop)
      : ticks_{make_timer<&Shaped::on_tick>(loop, "tick", this),
               make_timer<&Shaped::on_tick>(loop, "slow_tick", this)} {
    for (const Watching& watching : kLayouts.at(kLayout)) {
      const std::string_view topic = kShapedTopics.at(watching.topic);
      if (watching.reads == Reads::kLatest) {
        WatchLatestSensor<L, &Shaped::on_message>(loop, topic, this);
        continue;
      }
      const std::uint16_t id =
          watch<EventsTest::SensorMessage, &Shaped::on_message>(loop, topic,
                                                                this);
      if (watching.reads == Reads::kPrompt) prompts_.push_back(id);
    }
    for (const Watching& watching : kLayouts.at(kLayout)) {
      if (watching.topic == kEchoTopic) {
        echo_ = make_sender<EventsTest::SensorMessage>(
            loop, kShapedTopics.at(kEchoTopic));
      }
    }
    for (std::size_t timer = 0; timer < ticks_.size(); ++timer) {
      ticks_.at(timer).setup_periodic(
          loop.monotonic_now() + kShapedPeriods.at(timer),
          kShapedPeriods.at(timer));
    }
  }
  const std::vector<std::uint16_t>& prompts() const { return prompts_; }
  std::vector<ShapedSeen> seen;

 private:
  void on_tick(const Context& context) {
    seen.push_back({{context.source_id, context.event_time.nanos(), values_},
                    context.event_time.nanos(),
                    context.sequence});
    if (context.source_id == 0 && echo_.valid()) {
      echo_.send(EventsTest::SensorMessage{kEchoed + ++echoes_, 0.0F, 0.0F});
    }
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    values_.at(context.source_id - kShapedTimers) = message.sensor_id();
    seen.push_back({{context.source_id, message.sensor_id(), values_},
                    context.event_time.nanos(),
                    0,
                    context.sequence,
                    context.dropped});
  }
  std::array<Timer<L>, 2> ticks_;
  Sender<L, EventsTest::SensorMessage> echo_;
  int echoes_{0};
  std::vector<std::uint16_t> prompts_;
  std::array<int, 3> values_{};
};

template <typename L>
using ShapedProbe = Shaped<L, 0>;
template <typename L>
using LatestLast = Shaped<L, 1>;
template <typename L>
using WatchedTwice = Shaped<L, 2>;
template <typename L>
using QuietFirst = Shaped<L, 3>;
template <typename L>
using Echoing = Shaped<L, 4>;
template <typename L>
using TwoPrompts = Shaped<L, 5>;

struct Generation {
  Delivery delivery{Delivery::ON_PUBLISH};
  bool restart{false};
  bool late{false};
};

struct ShapedLog {
  MonotonicTime origin;
  std::vector<LiveDispatch> run;
  std::vector<bool> masked;
};

constexpr Duration kShapedSpan = 20ms;
constexpr Duration kRestartAfter = 30ms;

std::int64_t UniformInt(std::mt19937& random, std::int64_t low,
                        std::int64_t high) {
  if (low > high) throw std::logic_error("UniformInt: low > high");
  const std::uint64_t diff =
      static_cast<std::uint64_t>(high) - static_cast<std::uint64_t>(low);
  constexpr std::uint64_t kRange = std::uint64_t{1} << 32;
  if (diff >= kRange)
    throw std::logic_error("UniformInt: span exceeds 32 bits");
  const std::uint64_t span_size = diff + 1u;
  const std::uint64_t limit = kRange - (kRange % span_size);
  std::uint64_t draw = 0;
  do {
    draw = random();
  } while (draw >= limit);
  return low + static_cast<std::int64_t>(draw % span_size);
}

std::vector<ShapedLog> GenerateShapedRun(const Layout& layout, std::size_t cap,
                                         std::uint32_t seed,
                                         const Generation& generation = {}) {
  const bool polled = generation.delivery == Delivery::POLL;
  constexpr Duration kPollPeriod = 333us;
  std::mt19937 random{seed};
  const auto uniform = [&](std::int64_t low, std::int64_t high) {
    return UniformInt(random, low, high);
  };
  const Duration span =
      generation.restart ? kRestartAfter + kShapedSpan : kShapedSpan;
  struct Pending {
    MonotonicTime published;
    MonotonicTime readable;
    std::uint64_t sequence{0};
    int value{0};
  };
  std::array<std::vector<Pending>, kShapedTopics.size()> topics;
  int value = 0;
  for (std::size_t index = 0; index < kEchoTopic; ++index) {
    std::vector<Pending>& topic = topics.at(index);
    std::vector<std::int64_t> times;
    const auto count = uniform(5, 40);
    for (std::int64_t k = 0; k < count; ++k) {
      std::int64_t time = uniform(100'000, span.count());
      times.push_back(time);
      if (uniform(0, 1) == 0) {
        for (auto burst = uniform(1, 4); burst > 0; --burst) {
          time += uniform(1'000, 10'000);
          times.push_back(time);
        }
      }
    }
    std::sort(times.begin(), times.end());
    MonotonicTime readable = kOrigin;
    for (const std::int64_t time : times) {
      const MonotonicTime published = kOrigin + Duration{time};
      readable = std::max(readable, published + Duration{uniform(0, 30'000)});
      topic.push_back({published, readable, topic.size(), ++value});
    }
  }
  const bool echoes = std::any_of(
      layout.begin(), layout.end(),
      [](const Watching& watching) { return watching.topic == kEchoTopic; });
  std::vector<ShapedLog> logs;
  const auto generate = [&](MonotonicTime origin) {
    ShapedLog& shaped = logs.emplace_back(ShapedLog{.origin = origin});
    std::vector<LiveDispatch>& run = shaped.run;
    std::array<std::size_t, 3> next{};
    for (std::size_t w = 0; w < layout.size(); ++w) {
      const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
      next.at(w) = static_cast<std::size_t>(
          std::partition_point(topic.begin(), topic.end(),
                               [&](const Pending& message) {
                                 return message.published <= origin;
                               }) -
          topic.begin());
    }
    int echoed = 0;
    MonotonicTime now = origin;
    const auto dispatch = [&](LiveDispatch live) {
      run.push_back(live);
      shaped.masked.push_back(false);
      now = now + Duration{uniform(1'000, 4'000)};
    };
    std::array<MonotonicTime, 2> deadlines = {origin + kShapedPeriods[0],
                                              origin + kShapedPeriods[1]};
    const auto drain = [&](MonotonicTime tick, bool woken) {
      const std::size_t start = run.size();
      bool capped = false;
      std::array<std::optional<MonotonicTime>, kShapedTopics.size()> horizons;
      for (std::size_t w = 0; w < layout.size(); ++w) {
        const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
        const MonotonicTime horizon =
            horizons.at(layout.at(w).topic).value_or(now);
        horizons.at(layout.at(w).topic) = horizon;
        std::size_t& unread = next.at(w);
        const auto source = static_cast<std::uint16_t>(w + kShapedTimers);
        if (layout.at(w).reads == Reads::kLatest) {
          std::size_t newest = unread;
          while (newest < topic.size() && topic[newest].readable <= horizon) {
            ++newest;
          }
          if (newest == unread) continue;
          const std::uint64_t skipped = newest - 1 - unread;
          unread = newest;
          const Pending& message = topic[newest - 1];
          dispatch({source, tick, now, message.published, message.sequence,
                    message.value, 0, skipped});
          continue;
        }
        const bool prompt = layout.at(w).reads == Reads::kPrompt;
        std::size_t taken = 0;
        while (taken < cap && unread < topic.size() &&
               topic[unread].readable <= horizon) {
          const Pending& message = topic[unread++];
          ++taken;
          dispatch({source,
                    woken && prompt ? std::min(message.published, now) : tick,
                    now, message.published, message.sequence, message.value});
        }
        capped = capped || taken == cap;
      }
      if (woken) {
        bool elsewhere = tick > std::min(deadlines[0], deadlines[1]);
        for (std::size_t k = start; k < run.size(); ++k) {
          elsewhere = elsewhere || run[k].published > tick;
        }
        for (std::size_t k = start; k < run.size(); ++k) {
          shaped.masked[k] = elsewhere;
        }
      }
      return capped;
    };
    const std::size_t max_passes = 1023 / cap + 2;
    const auto prompt_readable = [&]() -> std::optional<MonotonicTime> {
      std::optional<MonotonicTime> earliest;
      for (std::size_t w = 0; w < layout.size(); ++w) {
        const std::vector<Pending>& topic = topics.at(layout.at(w).topic);
        if (layout.at(w).reads != Reads::kPrompt ||
            next.at(w) >= topic.size()) {
          continue;
        }
        const MonotonicTime readable = topic[next.at(w)].readable;
        if (!earliest || readable < *earliest) earliest = readable;
      }
      return earliest;
    };
    std::optional<bool> backlog;
    MonotonicTime poll = origin + kPollPeriod;
    while (true) {
      while (true) {
        const std::size_t timer = deadlines[1] < deadlines[0] ? 1 : 0;
        if (polled && poll < deadlines.at(timer) && poll <= now) {
          drain(poll, false);
          while (poll <= now) poll = poll + kPollPeriod;
          continue;
        }
        if (deadlines.at(timer) > now) break;
        const Duration period = kShapedPeriods.at(timer);
        const Duration late = now - deadlines.at(timer);
        if (!generation.late && late >= period) {
          throw std::logic_error("generated run overslept a period");
        }
        const auto cycles = static_cast<std::uint64_t>(late / period) + 1;
        for (std::size_t pass = 0; pass < max_passes; ++pass) {
          if (!drain(deadlines.at(timer), false)) break;
        }
        LiveDispatch firing{.source = static_cast<std::uint16_t>(timer),
                            .event_time = deadlines.at(timer),
                            .now = now,
                            .sequence = cycles};
        if (timer == 0 && echoes) {
          std::vector<Pending>& echo = topics.at(kEchoTopic);
          firing.sent = kEchoed + ++echoed;
          echo.push_back({now, now, echo.size(), firing.sent});
        }
        dispatch(firing);
        deadlines.at(timer) =
            deadlines.at(timer) + period * static_cast<std::int64_t>(cycles);
      }
      if (now >= origin + kShapedSpan) break;
      if (backlog) {
        backlog = drain(now, *backlog) ? backlog : std::nullopt;
        continue;
      }
      if (polled) {
        now = std::max(now, std::min({deadlines[0], deadlines[1], poll}) +
                                Duration{uniform(0, 300'000)});
        continue;
      }
      const std::optional<MonotonicTime> readable = prompt_readable();
      if (!readable || *readable > now) {
        const MonotonicTime deadline = std::min(deadlines[0], deadlines[1]);
        const MonotonicTime wake =
            readable ? std::min(deadline, *readable) : deadline;
        if (wake - now > 2us && uniform(0, 3) == 0) {
          now = now + Duration{uniform(1'000, (wake - now).count() - 1'000)};
          if (drain(now, true)) backlog = true;
          continue;
        }
        now = std::max(now, wake + Duration{uniform(0, 300'000)});
        if (generation.late && uniform(0, 7) == 0) {
          now = now + Duration{uniform(1'000'000, 2'500'000)};
        }
      }
      if (const auto ready = prompt_readable(); ready && *ready <= now) {
        if (drain(now, true)) backlog = true;
      }
    }
  };
  generate(kOrigin);
  if (generation.restart) generate(kOrigin + kRestartAfter);
  return logs;
}

void Mask(const std::vector<bool>& masked, std::vector<ShapedSeen>& live,
          std::vector<ShapedSeen>& replayed) {
  for (std::size_t k = 0; k < masked.size(); ++k) {
    if (masked[k] && k < live.size() && k < replayed.size()) {
      live[k].event_ns = 0;
      replayed[k].event_ns = 0;
    }
  }
}

using Firing = std::pair<std::uint16_t, std::int64_t>;

std::multiset<Firing> UnrecordedFirings(const std::vector<ShapedLog>& logs) {
  std::multiset<Firing> unrecorded;
  for (std::uint16_t timer = 0; timer < kShapedTimers; ++timer) {
    const Duration period = kShapedPeriods.at(timer);
    std::optional<MonotonicTime> next;
    for (const ShapedLog& log : logs) {
      bool first = true;
      for (const LiveDispatch& dispatch : log.run) {
        if (dispatch.published != MonotonicTime{} || dispatch.source != timer) {
          continue;
        }
        for (; first && next && *next < dispatch.event_time;
             next = *next + period) {
          unrecorded.emplace(timer, next->nanos());
        }
        first = false;
        const auto cycles = std::max<std::uint64_t>(dispatch.sequence, 1);
        next = dispatch.event_time + period * static_cast<std::int64_t>(cycles);
      }
    }
    const MonotonicTime exit = logs.back().run.back().now + 1us;
    for (; logs.size() > 1 && next && *next <= exit; next = *next + period) {
      unrecorded.emplace(timer, next->nanos());
    }
  }
  return unrecorded;
}

template <template <typename> class P>
void ExpectShapedRunsReplayAsRecorded(const char* label, std::size_t layout,
                                      std::size_t small_cap,
                                      const Generation& generation = {}) {
  SCOPED_TRACE(label);
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  for (std::uint32_t seed = 1; seed <= 100; ++seed) {
    const std::size_t cap = seed % 2 == 0 ? 64 : small_cap;
    SCOPED_TRACE("seed " + std::to_string(seed) + ", cap " +
                 std::to_string(cap));
    const std::vector<ShapedLog> logs =
        GenerateShapedRun(kLayouts.at(layout), cap, seed, generation);
    std::vector<ShapedSeen> live;
    std::vector<bool> masked;
    std::set<Firing> recorded;
    std::size_t first_run = 0;
    for (std::size_t k = 0; k < logs.size(); ++k) {
      const std::string file =
          k == 0 ? "probe.tlog" : "probe.restart" + std::to_string(k) + ".tlog";
      WriteLiveLog<P>(dir, logs[k].run, file, logs[k].origin);
      const std::vector<ShapedSeen> seen = LiveOf<P>(dir, file);
      ASSERT_EQ(seen.size(), logs[k].run.size());
      live.insert(live.end(), seen.begin(), seen.end());
      masked.insert(masked.end(), logs[k].masked.begin(), logs[k].masked.end());
      for (const LiveDispatch& dispatch : logs[k].run) {
        if (dispatch.published == MonotonicTime{}) {
          recorded.emplace(dispatch.source, dispatch.event_time.nanos());
        }
      }
      if (k == 0) first_run = seen.size();
    }
    std::vector<ShapedSeen> replayed =
        ReplayedOf<P>(dir, cap, generation.delivery);
    std::multiset<Firing> unrecorded;
    std::erase_if(replayed, [&](const ShapedSeen& seen) {
      const Firing firing{seen.seen.source, seen.event_ns};
      if (seen.seen.source >= kShapedTimers || recorded.contains(firing)) {
        return false;
      }
      unrecorded.insert(firing);
      return true;
    });
    EXPECT_EQ(unrecorded, UnrecordedFirings(logs));
    std::array<bool, 3> fed{};
    for (std::size_t k = first_run; logs.size() > 1 && k < replayed.size();
         ++k) {
      ProbeSeen& seen = replayed[k].seen;
      if (seen.source >= kShapedTimers) {
        fed.at(seen.source - kShapedTimers) = true;
      }
      for (std::size_t w = 0; w < fed.size(); ++w) {
        if (!fed.at(w)) seen.values.at(w) = 0;
      }
    }
    Mask(masked, live, replayed);
    const auto differs = std::mismatch(live.begin(), live.end(),
                                       replayed.begin(), replayed.end());
    const auto first = std::distance(live.begin(), differs.first);
    std::ostringstream around;
    for (auto k = std::max<std::ptrdiff_t>(first - 6, 0); k < first + 6; ++k) {
      const auto at = static_cast<std::size_t>(k);
      around << "\n  " << k << " live ";
      if (at < live.size()) around << live[at];
      around << " | replayed ";
      if (at < replayed.size()) around << replayed[at];
    }
    ASSERT_EQ(replayed, live)
        << "first difference at dispatch " << first << ":" << around.str();
    std::filesystem::remove(dir + "/probe.tlog");
    std::filesystem::remove(dir + "/probe.restart1.tlog");
  }
}

// REQ-OPS-14
TEST(InputReplay, GeneratedRunsOfEveryDrainShapeReplayAsRecorded) {
  ExpectShapedRunsReplayAsRecorded<ShapedProbe>("latest, prompt, quiet", 0, 2);
  ExpectShapedRunsReplayAsRecorded<LatestLast>("prompt, quiet, latest", 1, 2);
  ExpectShapedRunsReplayAsRecorded<WatchedTwice>("a topic watched twice, cap 2",
                                                 2, 2);
  ExpectShapedRunsReplayAsRecorded<WatchedTwice>("a topic watched twice, cap 3",
                                                 2, 3);
  ExpectShapedRunsReplayAsRecorded<QuietFirst>(
      "a topic watched twice after a quiet topic, cap 2", 3, 2);
  ExpectShapedRunsReplayAsRecorded<ShapedProbe>(
      "latest, sequence, quiet, under POLL", 0, 2,
      {.delivery = Delivery::POLL});
  ExpectShapedRunsReplayAsRecorded<LatestLast>(
      "sequence, quiet, latest, under POLL", 1, 2,
      {.delivery = Delivery::POLL});
  ExpectShapedRunsReplayAsRecorded<Echoing>(
      "a topic the program sends and watches", 4, 2);
  ExpectShapedRunsReplayAsRecorded<ShapedProbe>("a restarted program", 0, 2,
                                                {.restart = true});
  ExpectShapedRunsReplayAsRecorded<LatestLast>(
      "a restarted program, under POLL", 1, 2,
      {.delivery = Delivery::POLL, .restart = true});
  ExpectShapedRunsReplayAsRecorded<ShapedProbe>("late firings", 0, 2,
                                                {.late = true});
  ExpectShapedRunsReplayAsRecorded<WatchedTwice>(
      "a topic watched twice, restarted, with late firings", 2, 3,
      {.restart = true, .late = true});
  ExpectShapedRunsReplayAsRecorded<TwoPrompts>(
      "a topic watched twice before a second prompt watcher, cap 2", 5, 2);
}

// REQ-OPS-14: UniformInt produces the exact same sequence across libstdc++
// and libc++ for fixed seeds, keeping generated shaped runs host-independent.
TEST(InputReplay, PortableUniformDrawsMatchFixedSeeds) {
  auto draw_six = [](std::uint32_t seed) {
    std::mt19937 rng{seed};
    std::array<std::int64_t, 6> out{};
    for (std::int64_t& value : out) value = UniformInt(rng, 5, 40);
    return out;
  };
  EXPECT_EQ(draw_six(1), (std::array<std::int64_t, 6>{18, 28, 5, 37, 12, 6}));
  EXPECT_EQ(draw_six(33), (std::array<std::int64_t, 6>{5, 12, 37, 15, 11, 22}));
}

// REQ-OPS-14
TEST(InputReplay, ATopicWatchedTwiceKeepsTheDrainsOfOneTimerPassApart) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  const std::vector<LiveDispatch> run = {
      {0, at(1ms), at(1005us)},
      {2, at(2ms), at(2001us), at(1500us), 0, 10},
      {2, at(2ms), at(2002us), at(1510us), 1, 11},
      {3, at(2ms), at(2003us), at(1600us), 0, 1},
      {4, at(2ms), at(2004us), at(1600us), 0, 1},
      {3, at(2ms), at(2005us), at(2004us), 1, 2},
      {4, at(2ms), at(2006us), at(2004us), 1, 2},
      {0, at(2ms), at(2007us)},
      {1, at(2ms), at(2008us)}};
  WriteLiveLog<QuietFirst>(dir.path().string(), run);
  const std::vector<ShapedSeen> live = LiveOf<QuietFirst>(dir.path().string());
  ASSERT_EQ(live.size(), run.size());
  EXPECT_EQ(ReplayedOf<QuietFirst>(dir.path().string(), 2), live);
}

// REQ-OPS-14
TEST(InputReplay, EachWatcherOfATopicWatchedTwiceTakesWhatItTookLive) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const std::vector<Row> rows = {
      {"a wake and the drains it made at once",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {2, at(1405us), at(1405us), at(1403us), 5, 6},
        {3, at(1200us), at(1406us), at(1200us), 2, 3},
        {3, at(1300us), at(1407us), at(1300us), 3, 4},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {3, at(1403us), at(1411us), at(1403us), 5, 6},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"a wake whose next drain also takes a quiet topic's message",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1404us), at(1407us), at(1390us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"a timer pass",
       {{0, at(1ms), at(1005us)},
        {2, at(2ms), at(2001us), at(1340us), 4, 5, 0, 4},
        {3, at(2ms), at(2002us), at(1100us), 0, 1},
        {3, at(2ms), at(2003us), at(1150us), 1, 2},
        {3, at(2ms), at(2004us), at(1200us), 2, 3},
        {3, at(2ms), at(2005us), at(1300us), 3, 4},
        {3, at(2ms), at(2006us), at(1340us), 4, 5},
        {0, at(2ms), at(2008us)},
        {1, at(2ms), at(2009us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<WatchedTwice>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<WatchedTwice>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    ASSERT_EQ(live.at(1).seen.value, 5);
    ASSERT_EQ(live.at(1).dropped, 4U);
    EXPECT_EQ(ReplayedOf<WatchedTwice>(dir, 2), live);
  }
  const std::vector<Row> two_prompt_rows = {
      {"second prompt message published before drain began",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1404us), at(1407us), at(1404us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
      {"second prompt message published during drain after first dispatch",
       {{0, at(1ms), at(1005us)},
        {2, at(1400us), at(1400us), at(1340us), 4, 5, 0, 4},
        {3, at(1100us), at(1401us), at(1100us), 0, 1},
        {3, at(1150us), at(1402us), at(1150us), 1, 2},
        {3, at(1200us), at(1405us), at(1200us), 2, 3},
        {3, at(1300us), at(1406us), at(1300us), 3, 4},
        {4, at(1406us), at(1407us), at(1406us), 0, 100},
        {3, at(1340us), at(1410us), at(1340us), 4, 5},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2006us)}}},
  };
  for (const Row& row : two_prompt_rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<TwoPrompts>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<TwoPrompts>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    ASSERT_EQ(live.at(1).dropped, 4U);
    EXPECT_EQ(ReplayedOf<TwoPrompts>(dir, 2), live);
  }
  {
    SCOPED_TRACE("multi-node session with unsubscribed topic between drains");
    WriteLiveLog<TwoPrompts>(dir, two_prompt_rows.front().run);
    {
      log::LogWriter other{dir + "/other.tlog", "other", ReadBackLogOptions()};
      other.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
      const std::array<Duration, 2> times = {1402us, 1404us};
      for (std::size_t idx = 0; idx < times.size(); ++idx) {
        WriteTickAndSend(other, idx + 1, at(times[idx]), idx,
                         static_cast<int>(idx) + 1);
      }
      FinishLog(other, 3, at(2010us));
    }
    const std::vector<ShapedSeen> live = LiveOf<TwoPrompts>(dir);
    ASSERT_EQ(live.size(), two_prompt_rows.front().run.size());
    EXPECT_EQ(ReplayedOf<TwoPrompts>(dir, 2), live);
  }
}

// REQ-OPS-14
TEST(InputReplay, CountsTheRecordedFiringsItCouldNotMake) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<Probe>(dir.path().string(),
                      {{0, at(1ms), at(1005us)},
                       {0, at(2ms), at(2005us)},
                       {0, at(2500us), at(2505us)},
                       {2, at(2600us), at(2600us), at(2600us), 0, 1}});
  InputReplayReport report;
  ReplayedOf<Probe>(dir.path().string(), 64, Delivery::ON_PUBLISH, &report);
  EXPECT_EQ(report.unmade_firings, 1U);
  ASSERT_TRUE(report.first_unmade_firing.has_value());
  EXPECT_EQ(report.first_unmade_firing->timer, 0U);
  EXPECT_EQ(report.first_unmade_firing->deadline, at(2500us));
}

// REQ-OPS-14
TEST(InputReplay, AFiringAfterADrainThatFeedsNothingIsStillJudged) {
  ScopedTempDir dir;
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<WatchedTwice>(dir.path().string(),
                             {{0, at(1ms), at(1005us)},
                              {2, at(2ms), at(2001us), at(1700us), 2, 3},
                              {3, at(2ms), at(2002us), at(1500us), 0, 1},
                              {3, at(2ms), at(2003us), at(1600us), 1, 2},
                              {4, at(2ms), at(2004us), at(1550us), 0, 10},
                              {3, at(2ms), at(2005us), at(1700us), 2, 3},
                              {0, at(2ms), at(2006us)},
                              {1, at(2ms), at(2007us)},
                              {0, at(2500us), at(2505us)}});
  InputReplayReport report;
  ReplayedOf<WatchedTwice>(dir.path().string(), 2, Delivery::ON_PUBLISH,
                           &report);
  EXPECT_EQ(report.unmade_firings, 1U);
  ASSERT_TRUE(report.first_unmade_firing.has_value());
  EXPECT_EQ(report.first_unmade_firing->deadline, at(2500us));
}

// REQ-OPS-14
TEST(InputReplay, ALateFiringReplaysOnceWithItsCyclesOnItsPhase) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const auto at = [](Duration offset) { return kOrigin + offset; };
  struct Row {
    const char* name;
    std::vector<LiveDispatch> run;
  };
  const MonotonicTime none{};
  const std::vector<Row> rows = {
      {"cycles 2, the other timer on time",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(3200us), none, 2},
        {1, at(2ms), at(3205us)},
        {0, at(4ms), at(4005us)},
        {1, at(4ms), at(4010us)},
        {0, at(5ms), at(5005us)}}},
      {"cycles 3",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {0, at(3ms), at(5200us), none, 3},
        {1, at(4ms), at(5205us)},
        {0, at(6ms), at(6005us)},
        {1, at(6ms), at(6010us)},
        {0, at(7ms), at(7005us)}}},
      {"a stall of a second",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {0, at(3ms), at(1003200us), none, 1001},
        {1, at(4ms), at(1003205us), none, 500},
        {0, at(1004ms), at(1004005us)},
        {1, at(1004ms), at(1004010us)},
        {0, at(1005ms), at(1005005us)}}},
      {"drains between the coalesced deadlines",
       {{0, at(1ms), at(1005us)},
        {0, at(2ms), at(2005us)},
        {1, at(2ms), at(2010us)},
        {2, at(3ms), at(5201us), at(4200us), 0, 2},
        {4, at(3ms), at(5202us), at(3500us), 0, 1},
        {0, at(3ms), at(5203us), none, 3},
        {4, at(4ms), at(5204us), at(4800us), 1, 3},
        {1, at(4ms), at(5205us)},
        {3, at(4500us), at(5300us), at(4500us), 0, 4},
        {0, at(6ms), at(6005us)},
        {1, at(6ms), at(6010us)}}},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    WriteLiveLog<ShapedProbe>(dir, row.run);
    const std::vector<ShapedSeen> live = LiveOf<ShapedProbe>(dir);
    ASSERT_EQ(live.size(), row.run.size());
    InputReplayReport report;
    EXPECT_EQ(ReplayedOf<ShapedProbe>(dir, 64, Delivery::ON_PUBLISH, &report),
              live);
    EXPECT_EQ(report.unmade_firings, 0U);
  }
}

// REQ-OPS-14
TEST(InputReplay, ALateFiringInARestartedRunReplaysOnceOnItsPhase) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const auto at = [](Duration offset) { return kOrigin + offset; };
  const MonotonicTime none{};
  WriteLiveLog<ShapedProbe>(dir, {{0, at(1ms), at(1005us)},
                                  {0, at(2ms), at(2005us)},
                                  {1, at(2ms), at(2010us)}});
  WriteLiveLog<ShapedProbe>(dir,
                            {{0, at(5ms), at(5005us)},
                             {0, at(6ms), at(8200us), none, 3},
                             {1, at(6ms), at(8205us), none, 2},
                             {0, at(9ms), at(9005us)},
                             {0, at(10ms), at(10005us)},
                             {1, at(10ms), at(10010us)}},
                            "probe.restart1.tlog", at(4ms));
  std::vector<ShapedSeen> expected = LiveOf<ShapedProbe>(dir);
  ASSERT_EQ(expected.size(), 3U);
  const auto on_time = [](std::uint16_t timer, MonotonicTime deadline) {
    return ShapedSeen{{timer, deadline.nanos(), {}}, deadline.nanos(), 1};
  };
  expected.push_back(on_time(0, at(3ms)));
  expected.push_back(on_time(0, at(4ms)));
  expected.push_back(on_time(1, at(4ms)));
  const std::vector<ShapedSeen> restarted =
      LiveOf<ShapedProbe>(dir, "probe.restart1.tlog");
  ASSERT_EQ(restarted.size(), 6U);
  expected.insert(expected.end(), restarted.begin(), restarted.end());

  InputReplayReport report;
  EXPECT_EQ(ReplayedOf<ShapedProbe>(dir, 64, Delivery::ON_PUBLISH, &report),
            expected);
  EXPECT_EQ(report.unmade_firings, 0U);
}

template <typename L>
class Echo {
 public:
  explicit Echo(L& loop)
      : tick_{make_timer<&Echo::on_tick>(loop, "tick", this)},
        echo_{make_sender<EventsTest::SensorMessage>(loop, kProbeEcho)} {
    watch<EventsTest::SensorMessage, &Echo::on_message>(loop, kProbeEcho, this);
    watch<EventsTest::SensorMessage, &Echo::on_message>(loop, kProbeQuiet,
                                                        this);
    tick_.setup_periodic(loop.monotonic_now() + kProbePeriod, kProbePeriod);
  }
  std::vector<std::tuple<std::uint16_t, int, std::int64_t>> seen;

 private:
  static constexpr std::string_view kProbeEcho = "/probe/echo";
  void on_tick(const Context& context) {
    ++ticks_;
    seen.emplace_back(context.source_id, ticks_, context.event_time.nanos());
    echo_.send(EventsTest::SensorMessage{100 + ticks_, 0.0F, 0.0F});
  }
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.source_id, message.sensor_id(),
                      context.event_time.nanos());
  }
  Timer<L> tick_;
  Sender<L, EventsTest::SensorMessage> echo_;
  int ticks_{0};
};

// REQ-OPS-14
TEST(InputReplay, ATopicTheProgramSendsAndWatchesCarriesWhatItSendsNow) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<Echo>(dir, {{0, at(1ms), at(1005us)},
                           {2, at(2ms), at(2001us), at(1005us), 0, 555},
                           {3, at(2ms), at(2002us), at(1500us), 0, 7},
                           {0, at(2ms), at(2003us)}});
  const RecordedSession session{dir, "probe"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{environment, SimulatedEventLoop<>::Options{
                                             .delivery = Delivery::ON_PUBLISH,
                                             .start = session.loop_start(),
                                             .run_start = session.run_start()}};
  Echo<SimulatedEventLoop<>> program{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_EQ(report.fed.size(), 1U);
  const std::vector<std::tuple<std::uint16_t, int, std::int64_t>> expected = {
      {0, 1, at(1ms).nanos()},
      {2, 101, at(2ms).nanos()},
      {3, 7, at(2ms).nanos()},
      {0, 2, at(2ms).nanos()}};
  EXPECT_EQ(program.seen, expected);
}

// REQ-OPS-14
TEST(InputReplay, ASequenceThatRestartedBetweenRunsIsRefused) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  const auto at = [](Duration offset) { return kOrigin + offset; };
  WriteLiveLog<Probe>(dir, {{0, at(1ms), at(1005us)},
                            {3, at(2ms), at(2001us), at(1500us), 5, 50},
                            {0, at(2ms), at(2002us)}});
  WriteLiveLog<Probe>(dir,
                      {{0, at(11ms), at(11005us)},
                       {3, at(12ms), at(12001us), at(11500us), 2, 20},
                       {0, at(12ms), at(12002us)}},
                      "probe.restart1.tlog", at(10ms));
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayedOf<Probe>(dir); },
      {dir + "/probe.restart1.tlog", kProbeQuiet, "sequence 2"}));
}

template <typename L>
class LatestReader {
 public:
  explicit LatestReader(L& loop)
      : tick_{make_timer<&LatestReader::on_tick>(loop, "tick", this)} {
    WatchLatestSensor<L, &LatestReader::on_message>(loop, kTopics.sensor, this);
    tick_.setup_periodic(loop.monotonic_now() + 5ms, 5ms);
  }
  std::vector<std::tuple<std::uint64_t, std::uint64_t, int>> seen;

 private:
  void on_tick(const Context&) {}
  void on_message(const Context& context,
                  const EventsTest::SensorMessage& message) {
    seen.emplace_back(context.sequence, context.dropped, message.sensor_id());
  }
  Timer<L> tick_;
};

// REQ-OPS-14
TEST(InputReplay, ALatestValueWatcherIsFedTheDropsAndSequencesItSawLive) {
  ScopedTempDir tmp;
  const std::string dir = tmp.path().string();
  constexpr MonotonicTime kAttach = kOrigin + 7ms;
  constexpr MonotonicTime kStop = kOrigin + 30ms;
  constexpr MonotonicTime kRestart = kOrigin + 37ms;
  std::vector<std::tuple<std::uint64_t, std::uint64_t, int>> live;
  {
    SimulationEnvironment environment;
    Loop producer_loop{environment,
                       log::LogWriter{dir + "/producer.tlog", "producer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Producer producer{producer_loop};
    producer_loop.run_until(kAttach);
    std::optional<Loop> reader_loop;
    std::optional<LatestReader<Loop>> reader;
    const auto start = [&](const std::string& file, MonotonicTime origin) {
      reader_loop.emplace(
          environment,
          log::LogWriter{dir + "/" + file, "reader", ReadBackLogOptions()},
          Loop::Options{.delivery = Delivery::BEFORE_TIMERS, .start = origin});
      reader.emplace(*reader_loop);
    };
    start("reader.tlog", kAttach);
    for (int ms = 8; ms <= kSessionMs; ++ms) {
      const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
      if (now == kRestart) start("reader.restart1.tlog", kRestart);
      producer_loop.run_until(now);
      if (reader_loop) reader_loop->run_until(now);
      if (now == kStop) {
        reader_loop->finish();
        live.insert(live.end(), reader->seen.begin(), reader->seen.end());
        reader.reset();
        reader_loop.reset();
      }
    }
    producer_loop.finish();
    reader_loop->finish();
    live.insert(live.end(), reader->seen.begin(), reader->seen.end());
  }
  using Receipt = std::tuple<std::uint64_t, std::uint64_t, int>;
  ASSERT_EQ(live.size(), 8U);
  EXPECT_EQ(live.front(), Receipt(5, 2, 6));
  EXPECT_EQ(live.at(4), Receipt(20, 2, 21));

  const RecordedSession session{dir, "reader"};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment,
      SimulatedEventLoop<>::Options{.delivery = Delivery::BEFORE_TIMERS,
                                    .start = session.loop_start(),
                                    .run_start = session.run_start()}};
  LatestReader<SimulatedEventLoop<>> reader{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  EXPECT_EQ(reader.seen, live);
}

}  // namespace
}  // namespace talos::event
