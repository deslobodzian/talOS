// Input replay (input_replay.h): a program that was not in a recorded
// session, driven from the topics the session logged, computes what it would
// have computed had it been there -- and computes it the same way every time.

#include "talOS/events/input_replay.h"

#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <limits>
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
#include "talOS/events/handles.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/session_manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/process/test_support.h"

namespace talos::event {
namespace {

using namespace std::chrono_literals;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::ThrowsContaining;
using ::talos::testing::WriteTextFile;
using testing::TestRobot;
using testing::Topics;
using Loop = SimulatedEventLoop<log::LogWriter>;

constexpr MonotonicTime kOrigin = MonotonicTime::from_nanos(7'000'000'000);
constexpr int kSessionMs = 60;
constexpr float kGain = 2.5F;
constexpr Duration kLateRun = 5ms;
const Topics kTopics{"/input/sensor", "/input/setpoint", "/consumer/command"};
const MonotonicTime kDrain = kOrigin + 10ms;

// Isolated session + output directory pair backed by a self-cleaning temp dir.
struct SessionDirs {
  ScopedTempDir root;
  std::string dir;
  std::string out;

  SessionDirs()
      : dir{root.file("session").string()}, out{root.file("out").string()} {
    std::filesystem::create_directories(dir);
    std::filesystem::create_directories(out);
  }
};

log::LogWriterOptions ReadBackLogOptions() {
  return {.chunk_bytes = 4096,
          .chunk_count = 1,
          .background = false,
          .sink_ops = {.durable_sync = [](int) { return 0; }}};
}

void CreateEmptyFile(const std::string& path) { WriteTextFile(path, ""); }

class Producer {
 public:
  explicit Producer(Loop& loop)
      : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)},
        tick_{make_timer<&Producer::on_tick>(loop, "tick", this)} {
    tick_.setup_periodic(loop.monotonic_now() + 2ms, 2ms);
  }

 private:
  void on_tick(const Context&) {
    ++count_;
    sensor_.send(EventsTest::SensorMessage{count_,
                                           0.25F * static_cast<float>(count_),
                                           0.05F * static_cast<float>(count_)});
  }

  Sender<Loop, EventsTest::SensorMessage> sensor_;
  Timer<Loop> tick_;
  int count_{0};
};

class Observer {
 public:
  explicit Observer(Loop& loop) {
    watch<EventsTest::SensorMessage, &Observer::on_sensor>(loop, kTopics.sensor,
                                                           this);
    watch<EventsTest::SetpointMessage, &Observer::on_setpoint>(
        loop, kTopics.setpoint, this);
  }

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {}
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&) {}
};

class SetpointWatcher {
 public:
  explicit SetpointWatcher(Loop& loop) {
    watch<EventsTest::SetpointMessage, &SetpointWatcher::on_setpoint>(
        loop, kTopics.setpoint, this);
  }

 private:
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&) {}
};

class Ticker {
 public:
  explicit Ticker(Loop& loop)
      : tick_{make_timer<&Ticker::on_tick>(loop, "tick", this)} {
    tick_.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
  }

 private:
  void on_tick(const Context&) {}
  Timer<Loop> tick_;
};

class SensorWatcher {
 public:
  explicit SensorWatcher(Loop& loop) {
    watch<EventsTest::SensorMessage, &SensorWatcher::on_sensor>(
        loop, kTopics.sensor, this);
  }
  int readings{0};

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
};

struct SensorWriter {
  explicit SensorWriter(Loop& loop) {
    make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor);
    loop.register_timer("tick", Thunk{});
  }
};

struct SensorWatcherWithTimer {
  explicit SensorWatcherWithTimer(Loop& loop) {
    watch<EventsTest::SensorMessage, &SensorWatcherWithTimer::on_sensor>(
        loop, kTopics.sensor, this);
    loop.register_timer("tick", Thunk{});
  }
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {}
};

struct Sent {
  std::int64_t now_ns;
  std::vector<std::byte> payload;
  bool operator==(const Sent&) const = default;
};

std::vector<Sent> Sends(const std::string& log_path) {
  log::LogReader reader{log_path};
  std::vector<Sent> sent;
  log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind == static_cast<std::uint16_t>(EventKind::SEND)) {
      sent.push_back({record.header.now_ns,
                      {record.payload.begin(), record.payload.end()}});
    }
  }
  return sent;
}

std::vector<float> RecordSession(const std::string& session_dir,
                                 const std::string& live_log) {
  SimulationEnvironment environment;
  const Loop::Options options{.start = kOrigin};
  Loop producer_loop{environment,
                     log::LogWriter{session_dir + "/producer.tlog", "producer",
                                    ReadBackLogOptions()},
                     options};
  Loop observer_loop{environment,
                     log::LogWriter{session_dir + "/observer.tlog", "observer",
                                    ReadBackLogOptions()},
                     options};
  Loop consumer_loop{environment,
                     log::LogWriter{live_log, "consumer", ReadBackLogOptions()},
                     options};
  Producer producer{producer_loop};
  Observer observer{observer_loop};
  TestRobot<Loop> consumer{consumer_loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);

  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    if (ms % 10 == 5) {
      producer_loop.run_until(now - 500us);
      producer_loop.inject(
          kTopics.setpoint,
          EventsTest::SetpointMessage{ms, 0.1F * static_cast<float>(ms)});
    }
    producer_loop.run_until(now);
    observer_loop.run_until(now);
    consumer_loop.run_until(now);
  }
  producer_loop.finish();
  observer_loop.finish();
  consumer_loop.finish();
  return consumer.efforts();
}

struct Replayed {
  std::vector<float> efforts;
  InputReplayReport report;
};

Replayed ReplayConsumer(const RecordedSession& session,
                        const std::string& log_path,
                        const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{log_path, "consumer", ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(session.loop_start() + 1ms, 1ms);
  InputReplayReport report = ReplayInputs(loop, environment, session, opts);
  EXPECT_FALSE(loop.recorder().failed()) << loop.recorder().error();
  return {consumer.efforts(), std::move(report)};
}

void ExpectConsumerRefused(const RecordedSession& session,
                           const std::string& out,
                           std::initializer_list<std::string_view> substrings,
                           const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/consumer.tlog", "consumer", ReadBackLogOptions()},
      Loop::Options{.start = session.start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(session.start() + 1ms, 1ms);
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayInputs(loop, environment, session, opts); }, substrings));
  EXPECT_EQ(loop.dispatch_count(), 0u);
}

InputReplayReport ReplaySetpointWatcher(const RecordedSession& session,
                                        const std::string& out) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{out + "/setpoints.tlog", "setpoints",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  SetpointWatcher watcher{loop};
  return ReplayInputs(loop, environment, session);
}

struct WatcherRun {
  InputReplayReport report;
  int readings{0};
};

WatcherRun ReplayWatcher(const RecordedSession& session, const std::string& out,
                         const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
      Loop::Options{.start = session.start()}};
  SensorWatcher watcher{loop};
  InputReplayReport report = ReplayInputs(loop, environment, session, opts);
  return {std::move(report), watcher.readings};
}

void ExpectWatcherRefused(const RecordedSession& session,
                          const std::string& out,
                          std::initializer_list<std::string_view> substrings,
                          const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/watcher.tlog", "watcher", ReadBackLogOptions()},
      Loop::Options{.start = session.start()}};
  SensorWatcher watcher{loop};
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayInputs(loop, environment, session, opts); }, substrings));
  EXPECT_EQ(watcher.readings, 0);
}

InputReplayReport ReplayTicker(const RecordedSession& session,
                               const std::string& out,
                               const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
      Loop::Options{.start = session.loop_start(),
                    .run_start = session.run_start()}};
  const Ticker ticker{loop};
  return ReplayInputs(loop, environment, session, opts);
}

void ExpectTickerRefused(const RecordedSession& session, const std::string& out,
                         std::initializer_list<std::string_view> substrings,
                         const InputReplayOptions& opts = {}) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
      Loop::Options{.start = session.loop_start(),
                    .run_start = session.run_start()}};
  const Ticker ticker{loop};
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayInputs(loop, environment, session, opts); }, substrings));
  EXPECT_EQ(loop.dispatch_count(), 0u);
}

template <typename Program>
Manifest ManifestOf(const std::string& unused) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{
                unused, "manifest",
                log::LogWriterOptions{.chunk_bytes = 4096, .chunk_count = 1}}};
  Program program{loop};
  return loop.manifest();
}

void WriteSensorReceipt(log::LogWriter& writer, std::uint64_t dispatch_index,
                        MonotonicTime now, MonotonicTime publish_time,
                        std::uint64_t seq, int value,
                        MonotonicTime event_time = kDrain,
                        std::uint16_t source_id = 0) {
  const EventsTest::SensorMessage reading{value, 1.0F, 1.0F};
  writer.dispatch(Context{.kind = EventKind::MESSAGE,
                          .source_id = source_id,
                          .dispatch_index = dispatch_index,
                          .event_time = event_time,
                          .now = now,
                          .publish_time = publish_time,
                          .sequence = seq},
                  std::as_bytes(std::span{&reading, 1}));
}

void WriteTickAndSend(log::LogWriter& writer, std::uint64_t dispatch_index,
                      MonotonicTime at, std::uint64_t seq, int value,
                      std::uint32_t status = 0) {
  const Context tick{.kind = EventKind::TIMER,
                     .source_id = 1,
                     .dispatch_index = dispatch_index,
                     .event_time = at,
                     .now = at,
                     .sequence = 1};
  writer.dispatch(tick, {});
  const EventsTest::SensorMessage reading{value, 1.0F, 1.0F};
  writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}), status, seq);
}

void FinishLog(log::LogWriter& writer, std::uint64_t dispatch_index,
               MonotonicTime at) {
  writer.finish(Context{.kind = EventKind::EXIT,
                        .dispatch_index = dispatch_index,
                        .event_time = at,
                        .now = at});
  writer.flush();
}

std::vector<std::uint64_t> RecordOffsets(const std::string& path) {
  log::LogReader reader{path};
  std::vector<std::uint64_t> offsets;
  log::LogReader::Record record;
  while (reader.next(record)) offsets.push_back(record.offset);
  return offsets;
}

void DamageRecord(const std::string& path, std::uint64_t offset) {
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const auto at = static_cast<std::streamoff>(
      offset + offsetof(log::RecordHeader, dispatch_index));
  char byte = 0;
  file.seekg(at);
  file.read(&byte, 1);
  byte = static_cast<char>(byte ^ 1);
  file.seekp(at);
  file.write(&byte, 1);
}

void ZeroFileHeader(const std::string& path) {
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const std::array<char, sizeof(log::FileHeader::magic)> zeros{};
  file.write(zeros.data(), zeros.size());
}

void RotateAt(const std::string& path, const std::vector<MonotonicTime>& cuts) {
  std::vector<std::uint64_t> ends;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (ends.size() < cuts.size() && reader.next(record)) {
      while (ends.size() < cuts.size() &&
             record.header.now_ns >= cuts[ends.size()].nanos()) {
        ends.push_back(record.offset);
      }
    }
  }
  ASSERT_EQ(ends.size(), cuts.size()) << path << " ends before a cut";
  const std::uint64_t prefix = RecordOffsets(path).front();
  std::vector<char> bytes;
  {
    std::ifstream in{path, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in},
                 std::istreambuf_iterator<char>{});
  }
  const auto write = [&](const std::string& to, std::uint64_t from,
                         std::uint64_t end) {
    std::ofstream out{to, std::ios::binary | std::ios::trunc};
    out.write(bytes.data(), static_cast<std::streamsize>(prefix));
    out.write(bytes.data() + from, static_cast<std::streamsize>(end - from));
  };
  std::uint64_t from = prefix;
  for (std::size_t k = 0; k < ends.size(); ++k) {
    ASSERT_GT(ends[k], from) << "segment " << k << " would be empty";
    write(log::LogSegmentPath(path, k), from, ends[k]);
    from = ends[k];
  }
  ASSERT_LT(from, bytes.size());
  write(path, from, bytes.size());
}

log::LogGap MarkGap(const std::string& path, MonotonicTime at) {
  std::vector<log::RecordHeader> headers;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) headers.push_back(record.header);
  }
  const auto starts = [&](std::size_t i) {
    const auto kind = static_cast<EventKind>(headers[i].kind);
    return (kind == EventKind::TIMER || kind == EventKind::MESSAGE) &&
           (i == 0 ||
            headers[i].dispatch_index != headers[i - 1].dispatch_index);
  };
  std::size_t first = 0;
  while (first < headers.size() &&
         !(starts(first) && headers[first].now_ns >= at.nanos())) {
    ++first;
  }
  std::size_t end = first + 1;
  for (int dispatches = 0; end < headers.size(); ++end) {
    if (starts(end) && ++dispatches == 3) break;
  }
  if (end >= headers.size()) {
    throw std::invalid_argument("MarkGap: " + path + " ends before the gap");
  }
  const std::string copy = path + ".gap";
  const log::LogGap gap = log::CopyWithGap(path, copy, first, end);
  std::filesystem::rename(copy, path);
  return gap;
}

std::size_t TicksBefore(MonotonicTime at) {
  std::size_t ticks = 0;
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    if (kOrigin + std::chrono::milliseconds{ms} < at) ++ticks;
  }
  return ticks;
}

void RecordLateConsumer(const std::string& session_dir) {
  SimulationEnvironment environment;
  Loop producer_loop{environment,
                     log::LogWriter{session_dir + "/producer.tlog", "producer",
                                    ReadBackLogOptions()},
                     Loop::Options{.start = kOrigin}};
  Loop consumer_loop{
      environment,
      log::LogWriter{session_dir + "/consumer.tlog", "consumer",
                     ReadBackLogOptions()},
      Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
  Producer producer{producer_loop};
  TestRobot<Loop> consumer{consumer_loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    producer_loop.run_until(now);
    consumer_loop.run_until(now);
  }
  producer_loop.finish();
  consumer_loop.finish();
}

std::vector<std::uint64_t> ReaderLog(const std::string& dir) {
  const std::string path = dir + "/reader.tlog";
  log::LogWriter writer{path, "reader", ReadBackLogOptions()};
  writer.start(ManifestOf<SensorWatcher>(dir + "/unused.tlog"), kOrigin);
  for (int i = 1; i <= 4; ++i) {
    WriteSensorReceipt(writer, static_cast<std::uint64_t>(i),
                       kDrain + std::chrono::microseconds{5 * i},
                       kOrigin + std::chrono::milliseconds{i},
                       static_cast<std::uint64_t>(i - 1), i);
  }
  FinishLog(writer, 5, kDrain + 25us);
  return RecordOffsets(path);
}

std::vector<std::uint64_t> WriterLog(const std::string& dir) {
  const std::string path = dir + "/writer.tlog";
  log::LogWriter writer{path, "writer", ReadBackLogOptions()};
  writer.start(ManifestOf<SensorWriter>(dir + "/unused.tlog"), kOrigin);
  for (int i = 1; i <= 4; ++i) {
    WriteTickAndSend(writer, static_cast<std::uint64_t>(i),
                     kOrigin + std::chrono::milliseconds{i},
                     static_cast<std::uint64_t>(i - 1), i);
  }
  FinishLog(writer, 5, kOrigin + 5ms);
  return RecordOffsets(path);
}

void WriteManifest(const std::string& dir, const std::string& observer) {
  const std::uint64_t id = log::LogReader{dir + "/observer.tlog"}.session_id();
  WriteTextFile(dir + "/manifest.json",
                "{\n  \"session_id\": " + std::to_string(id) +
                    ",\n  \"nodes\": [\n"
                    "    {\"name\": \"producer\", \"log_paths\": "
                    "[\"/robot/logs/7/producer.tlog\"], \"log_gap\": false, "
                    "\"log_capped\": false},\n"
                    "    {\"name\": \"observer\", \"log_paths\": "
                    "[\"/robot/logs/7/observer.tlog\"], " +
                    observer + "}\n  ]\n}\n");
}

void WriteSingleNodeManifest(const std::string& dir,
                             const std::string& log_for_id,
                             const std::string& node_json) {
  const std::uint64_t id = log::LogReader{log_for_id}.session_id();
  WriteTextFile(dir + "/manifest.json",
                "{\"session_id\": " + std::to_string(id) + ", \"nodes\": [" +
                    node_json + "]}\n");
}

std::vector<std::int64_t> TimerFirings(const std::string& path) {
  log::LogReader reader{path};
  std::vector<std::int64_t> firings;
  log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind == static_cast<std::uint16_t>(EventKind::TIMER)) {
      firings.push_back(record.header.event_time_ns);
    }
  }
  return firings;
}

std::vector<std::int64_t> LogTimerFirings(const std::string& path) {
  std::vector<std::int64_t> firings;
  for (const std::string& file : log::LogSegmentFiles(path)) {
    const std::vector<std::int64_t> more = TimerFirings(file);
    firings.insert(firings.end(), more.begin(), more.end());
  }
  return firings;
}

void RecordLateTicker(const std::string& dir) {
  SimulationEnvironment environment;
  Loop loop{
      environment,
      log::LogWriter{dir + "/ticker.tlog", "ticker", ReadBackLogOptions()},
      Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
  const Ticker ticker{loop};
  loop.run_until(kOrigin + std::chrono::milliseconds{kSessionMs});
  loop.finish();
}

TEST(InputReplay, ANewConsumerComputesWhatItWouldHaveLiveAndDeterministically) {
  SessionDirs s;
  const std::vector<float> live = RecordSession(s.dir, s.out + "/live.tlog");

  const RecordedSession session{s.dir};
  EXPECT_EQ(session.log_paths().size(), 2u);
  EXPECT_EQ(session.start(), kOrigin);
  EXPECT_EQ(session.end(), kOrigin + std::chrono::milliseconds{kSessionMs});
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  const RecordedTopic* setpoint = session.find(kTopics.setpoint);
  ASSERT_NE(sensor, nullptr);
  ASSERT_NE(setpoint, nullptr);
  EXPECT_EQ(sensor->recorded_by, "producer");
  EXPECT_EQ(sensor->message_count, static_cast<std::size_t>(kSessionMs / 2));
  EXPECT_EQ(setpoint->recorded_by, "observer");
  EXPECT_EQ(setpoint->message_count, 6u);
  EXPECT_EQ(session.find(kTopics.command), nullptr);

  const Replayed first = ReplayConsumer(session, s.out + "/first.tlog");
  const Replayed second = ReplayConsumer(session, s.out + "/second.tlog");

  ASSERT_EQ(first.report.fed.size(), 2u);
  EXPECT_EQ(first.report.fed[0].topic, kTopics.sensor);
  EXPECT_EQ(first.report.fed[0].messages, sensor->message_count);
  EXPECT_EQ(first.report.fed[1].topic, kTopics.setpoint);
  EXPECT_EQ(first.report.fed[1].messages, setpoint->message_count);
  EXPECT_TRUE(first.report.unrecorded.empty());

  ASSERT_EQ(first.efforts.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_NE(first.efforts.front(), first.efforts.back());
  EXPECT_EQ(first.efforts, live);
  EXPECT_EQ(Sends(s.out + "/first.tlog"), Sends(s.out + "/live.tlog"));
  EXPECT_EQ(second.efforts, first.efforts);
  const std::vector<Sent> sends = Sends(s.out + "/first.tlog");
  EXPECT_EQ(sends.size(), static_cast<std::size_t>(kSessionMs));
  EXPECT_EQ(Sends(s.out + "/second.tlog"), sends);
}

struct MessageTimes {
  std::vector<Context> contexts;
  void receive(const Context& context, const EventsTest::SensorMessage&) {
    contexts.push_back(context);
  }
};

TEST(InputReplay, ReaderOnlyLogFeedsAtPublicationRatherThanDelayedReceipt) {
  SessionDirs s;
  {
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.dir + "/reader.tlog", "reader", ReadBackLogOptions()},
        Loop::Options{.tick_period = 10ms, .start = kOrigin}};
    MessageTimes observed;
    watch<EventsTest::SensorMessage, &MessageTimes::receive>(
        loop, kTopics.sensor, &observed);
    loop.run_for(2ms);
    loop.inject(kTopics.sensor, EventsTest::SensorMessage{1, 2.0F, 3.0F});
    loop.run_until(kOrigin + 10ms);
    loop.finish();
    ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    ASSERT_EQ(observed.contexts.size(), 1u);
    EXPECT_EQ(observed.contexts[0].now, kOrigin + 10ms);
    EXPECT_EQ(observed.contexts[0].publish_time, kOrigin + 2ms);
  }
  const RecordedSession session{s.dir};
  ASSERT_EQ(session.messages().size(), 1u);
  EXPECT_EQ(session.messages()[0].time, kOrigin + 2ms);

  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment, SimulatedEventLoop<>::Options{.start = session.start()}};
  MessageTimes replayed;
  watch<EventsTest::SensorMessage, &MessageTimes::receive>(loop, kTopics.sensor,
                                                           &replayed);
  const auto report = ReplayInputs(loop, environment, session);
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(report.fed[0].messages, 1u);
  ASSERT_EQ(replayed.contexts.size(), 1u);
  EXPECT_EQ(replayed.contexts[0].now, kOrigin + 2ms);
  EXPECT_EQ(replayed.contexts[0].publish_time, kOrigin + 2ms);
}

class InitialSender {
 public:
  InitialSender(Loop& loop, int value)
      : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)} {
    sensor_.send(EventsTest::SensorMessage{value, 1.0F, 1.0F});
  }

 private:
  Sender<Loop, EventsTest::SensorMessage> sensor_;
};

// REQ-OPS-14
TEST(InputReplay, FeedsAConstructorSendAtItsRunsOrigin) {
  SessionDirs s;
  const MonotonicTime restart = kOrigin + 50ms;
  {
    SimulationEnvironment environment;
    for (const auto& [name, start, value] :
         {std::tuple{"/writer.tlog", kOrigin, 1},
          std::tuple{"/writer_restarted.tlog", restart, 2}}) {
      Loop loop{environment,
                log::LogWriter{s.dir + name, "writer", ReadBackLogOptions()},
                Loop::Options{.start = start}};
      const InitialSender sender{loop, value};
      loop.run_until(start + 10ms);
      loop.finish();
      ASSERT_FALSE(loop.recorder().failed()) << loop.recorder().error();
    }
  }
  const RecordedSession session{s.dir};
  SimulationEnvironment environment;
  SimulatedEventLoop<> loop{
      environment, SimulatedEventLoop<>::Options{.start = session.start()}};
  MessageTimes replayed;
  watch<EventsTest::SensorMessage, &MessageTimes::receive>(loop, kTopics.sensor,
                                                           &replayed);
  ReplayInputs(loop, environment, session);
  ASSERT_EQ(replayed.contexts.size(), 2u);
  EXPECT_EQ(replayed.contexts[0].publish_time, kOrigin);
  EXPECT_EQ(replayed.contexts[1].publish_time, restart);
  EXPECT_EQ(replayed.contexts[1].now, restart);
}

class Misreader {
 public:
  explicit Misreader(Loop& loop) {
    watch<EventsTest::OtherSensorMessage, &Misreader::on_sensor>(
        loop, kTopics.sensor, this);
  }

 private:
  void on_sensor(const Context&, const EventsTest::OtherSensorMessage&) {}
};

// REQ-OPS-14
TEST(InputReplay, RefusesATopicRecordedWithAnotherSchemaBeforeDispatch) {
  static_assert(sizeof(EventsTest::OtherSensorMessage) ==
                sizeof(EventsTest::SensorMessage));
  SessionDirs s;
  RecordSession(s.dir, s.out + "/live.tlog");
  const RecordedSession session{s.dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/misreader.tlog", "misreader",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Misreader misreader{loop};
  EXPECT_TRUE(ThrowsContaining<ReplayError>(
      [&] { ReplayInputs(loop, environment, session); },
      {talos::schema::Of<EventsTest::SensorMessage>().name,
       talos::schema::Of<EventsTest::OtherSensorMessage>().name}));
  EXPECT_EQ(loop.dispatch_count(), 0u);
}

class Wanderer {
 public:
  explicit Wanderer(Loop& loop) {
    watch<EventsTest::SensorMessage, &Wanderer::on_sensor>(loop, kTopics.sensor,
                                                           this);
    watch<EventsTest::SensorMessage, &Wanderer::on_sensor>(
        loop, "/elsewhere/sensor", this);
  }
  int readings{0};

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
};

TEST(InputReplay, ReportsTopicsTheSessionNeverRecorded) {
  SessionDirs s;
  RecordSession(s.dir, s.out + "/live.tlog");
  const RecordedSession session{s.dir};

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/wanderer.tlog", "wanderer",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.start()}};
  Wanderer wanderer{loop};
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  ASSERT_EQ(report.unrecorded.size(), 1u);
  EXPECT_EQ(report.unrecorded[0], "/elsewhere/sensor");
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(wanderer.readings, kSessionMs / 2);
}

// REQ-OPS-14
TEST(InputReplay, EndsBeforeTheFirstGapOfALogItIsFedFrom) {
  {
    SCOPED_TRACE("another process's log");
    SessionDirs s;
    const std::vector<float> live = RecordSession(s.dir, s.out + "/live.tlog");
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 20ms);
    const MonotonicTime at = MonotonicTime::from_nanos(gap.start_ns);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_EQ(replayed.report.stopped_at_gap->topic, kTopics.setpoint);
    const std::size_t ticks = TicksBefore(at);
    ASSERT_GT(ticks, 0u);
    ASSERT_LT(ticks, live.size());
    EXPECT_EQ(
        replayed.efforts,
        std::vector<float>(live.begin(),
                           live.begin() + static_cast<std::ptrdiff_t>(ticks)));
    const std::vector<Sent> live_sends = Sends(s.out + "/live.tlog");
    EXPECT_EQ(Sends(s.out + "/replayed.tlog"),
              std::vector<Sent>(
                  live_sends.begin(),
                  live_sends.begin() + static_cast<std::ptrdiff_t>(ticks)));
  }
  {
    SCOPED_TRACE("a log that feeds it nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/producer.tlog", kOrigin + 20ms);
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
  {
    SCOPED_TRACE("its own log");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/producer.tlog", kOrigin + 10ms);
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    std::size_t received = 0;
    {
      log::LogReader reader{s.dir + "/observer.tlog"};
      log::LogReader::Record record;
      while (reader.next(record)) {
        if (record.header.kind ==
                static_cast<std::uint16_t>(EventKind::MESSAGE) &&
            record.header.event_time_ns < gap.start_ns) {
          ++received;
        }
      }
    }
    ASSERT_GT(received, 0u);
    const RecordedSession session{s.dir, "observer"};
    SimulationEnvironment environment;
    Loop loop{environment,
              log::LogWriter{s.out + "/observer.tlog", "observer",
                             ReadBackLogOptions()},
              Loop::Options{.start = session.loop_start(),
                            .run_start = session.run_start()}};
    Observer observer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    ASSERT_TRUE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(report.stopped_at_gap->at.nanos(), gap.start_ns);
    ASSERT_EQ(report.fed.size(), 2u);
    EXPECT_EQ(report.fed[0].messages + report.fed[1].messages, received);
  }
  {
    SCOPED_TRACE("two gaps");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(s.dir + "/producer.tlog", kOrigin + 14ms);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/producer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->topic, kTopics.sensor);
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_EQ(replayed.efforts.size(),
              TicksBefore(MonotonicTime::from_nanos(gap.start_ns)));
  }
  {
    SCOPED_TRACE("two gaps in one log");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    MarkGap(s.dir + "/observer.tlog", kOrigin + 30ms);
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 14ms);
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
  }
  {
    SCOPED_TRACE("its own log, a gap before its first timer firing");
    SessionDirs s;
    RecordLateConsumer(s.dir);
    const log::LogGap gap = MarkGap(s.dir + "/consumer.tlog", kOrigin);
    const RecordedSession session{s.dir, "consumer"};
    EXPECT_EQ((session.run_start() - kOrigin).count(),
              std::chrono::nanoseconds{kLateRun}.count());
    const Replayed replayed = ReplayConsumer(session, s.out + "/consumer.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    ASSERT_LT(gap.start_ns, (kOrigin + kLateRun + 1ms).nanos());
    EXPECT_TRUE(replayed.efforts.empty())
        << replayed.efforts.size() << " control firings before the stop";
    EXPECT_TRUE(Sends(s.out + "/consumer.tlog").empty());
  }
}

// REQ-OPS-14
TEST(InputReplay, AGapAfterTheReplayedRunsExitDoesNotStopIt) {
  constexpr MonotonicTime kExit = kOrigin + 30ms;
  SessionDirs s;
  {
    SimulationEnvironment environment;
    Loop producer_loop{environment,
                       log::LogWriter{s.dir + "/producer.tlog", "producer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Loop consumer_loop{environment,
                       log::LogWriter{s.dir + "/consumer.tlog", "consumer",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
    Producer producer{producer_loop};
    Ticker ticker{consumer_loop};
    consumer_loop.run_until(kExit);
    consumer_loop.finish();
    producer_loop.run_until(kOrigin + std::chrono::milliseconds{kSessionMs});
    producer_loop.finish();
  }
  const log::LogGap gap = MarkGap(s.dir + "/producer.tlog", kOrigin + 40ms);
  ASSERT_GT(gap.start_ns, kExit.nanos());
  const RecordedSession session{s.dir, "consumer"};
  ASSERT_EQ(session.loop_end(), kExit);
  const RecordedTopic* sensor = session.find(kTopics.sensor);
  ASSERT_NE(sensor, nullptr);
  ASSERT_TRUE(sensor->first_gap.has_value());
  EXPECT_EQ(sensor->first_gap->nanos(), gap.start_ns);

  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{s.out + "/consumer.tlog", "consumer",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TestRobot<Loop> consumer{loop, kTopics, kGain};
  consumer.control_timer().setup_periodic(kOrigin + 1ms, 1ms);
  const InputReplayReport report = ReplayInputs(loop, environment, session);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  ASSERT_EQ(report.fed.size(), 1u);
  EXPECT_EQ(report.fed[0].topic, kTopics.sensor);
  EXPECT_EQ(report.fed[0].messages, 15u);
  EXPECT_EQ(consumer.efforts().size(), TicksBefore(kExit + 1ns));
  EXPECT_EQ(loop.monotonic_now(), kExit);
}

// REQ-OPS-14
TEST(InputReplay, StopsAtOrRefusesDamageByWhenItsLostRecordsWereFed) {
  {
    SCOPED_TRACE("a reader's receipts");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", offsets[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, offsets[2]);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("a reader's receipts, its first one lost");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", offsets[0]);
    ExpectWatcherRefused(
        RecordedSession{s.dir}, s.out,
        {s.dir + "/reader.tlog", "byte " + std::to_string(offsets[0])});
  }
  {
    SCOPED_TRACE("a writer's sends");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
    DamageRecord(s.dir + "/writer.tlog", offsets[5]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 3ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, offsets[5]);
    EXPECT_EQ(run.readings, 2);
  }
  {
    SCOPED_TRACE("a writer's sends, at a later segment's head");
    SessionDirs s;
    WriterLog(s.dir);
    const std::string path = s.dir + "/writer.tlog";
    RotateAt(path, {kOrigin + 3ms});
    const std::vector<std::uint64_t> offsets = RecordOffsets(path);
    DamageRecord(path, offsets[0]);
    DamageRecord(path, offsets[1]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, path);
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, offsets[0]);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("its own receipts");
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", offsets[2]);
    const RecordedSession session{s.dir, "reader"};
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/reader.tlog", "reader", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    SensorWatcher watcher{loop};
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { ReplayInputs(loop, environment, session); },
        {s.dir + "/reader.tlog", "byte " + std::to_string(offsets[2])}));
    EXPECT_EQ(watcher.readings, 0);
  }
}

// REQ-OPS-14
TEST(InputReplay, AReadersDamageDoesNotStopATopicTheOtherLogsHoldInFull) {
  {
    SCOPED_TRACE("the writer holds every send");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    ASSERT_EQ(run.report.fed.size(), 1u);
    EXPECT_EQ(run.report.fed[0].recorded_by, "writer");
    EXPECT_EQ(run.report.fed[0].messages, 4u);
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("the writer holds every send, the reader's first lost");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[0]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("the writer lost the same send");
    SessionDirs s;
    DamageRecord(s.dir + "/writer.tlog", WriterLog(s.dir)[5]);
    const std::uint64_t damaged = ReaderLog(s.dir)[2];
    DamageRecord(s.dir + "/reader.tlog", damaged);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("the writer's log ends before the stretch");
    SessionDirs s;
    std::filesystem::resize_file(s.dir + "/writer.tlog", WriterLog(s.dir)[5]);
    const std::uint64_t damaged = ReaderLog(s.dir)[2];
    DamageRecord(s.dir + "/reader.tlog", damaged);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 1);
  }
  {
    SCOPED_TRACE("no receipt follows the reader's stretch, incomplete writer");
    SessionDirs s;
    std::filesystem::resize_file(s.dir + "/writer.tlog",
                                 WriterLog(s.dir).back());
    const std::uint64_t damaged = ReaderLog(s.dir)[3];
    DamageRecord(s.dir + "/reader.tlog", damaged);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 3ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, damaged);
    EXPECT_EQ(run.readings, 2);
  }
  {
    SCOPED_TRACE("no receipt follows the reader's stretch, complete writer");
    SessionDirs s;
    WriterLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[3]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("a held stretch, then one not held");
    SessionDirs s;
    std::filesystem::resize_file(s.dir + "/writer.tlog", WriterLog(s.dir)[5]);
    const std::vector<std::uint64_t> offsets = ReaderLog(s.dir);
    DamageRecord(s.dir + "/reader.tlog", offsets[0]);
    DamageRecord(s.dir + "/reader.tlog", offsets[2]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->log, s.dir + "/reader.tlog");
    EXPECT_EQ(run.report.stopped_at_gap->at, kOrigin + 2ms);
    EXPECT_EQ(run.report.stopped_at_gap->damage_offset, offsets[2]);
    EXPECT_EQ(run.readings, 1);
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesToFeedFromACappedLogOrALogGapRunCutShort) {
  struct Row {
    const char* name;
    const char* refused;
    const char* sign;
  };
  for (const Row& row :
       {Row{"capped", "observer.tlog", "observer.tlog.capped"},
        Row{"a capped log's segment", "observer.segment2.tlog",
            "observer.tlog.capped"},
        Row{"log_capped", "observer.tlog", "log_capped"},
        Row{"log_gap, without its EXIT", "observer.tlog", "log_gap"}}) {
    SCOPED_TRACE(row.name);
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string sign{row.sign};
    if (sign == "log_capped") {
      WriteManifest(s.dir, "\"log_gap\": false, \"log_capped\": true");
    } else if (sign == "log_gap") {
      WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": false");
      std::filesystem::resize_file(
          s.dir + "/observer.tlog",
          RecordOffsets(s.dir + "/observer.tlog").back());
    } else {
      if (std::string_view{row.refused} != "observer.tlog") {
        std::filesystem::rename(s.dir + "/observer.tlog",
                                s.dir + "/" + row.refused);
      }
      CreateEmptyFile(s.dir + "/" + sign);
    }
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out,
                          {s.dir + "/" + row.refused, sign});
  }
  for (const bool rotated : {false, true}) {
    SCOPED_TRACE(rotated ? "log_gap, rotated, with its GAP record and its EXIT"
                         : "log_gap, with its GAP record and its EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const log::LogGap gap = MarkGap(s.dir + "/observer.tlog", kOrigin + 20ms);
    if (rotated) RotateAt(s.dir + "/observer.tlog", {kOrigin + 10ms});
    WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": false");
    const Replayed replayed =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/replayed.tlog");
    ASSERT_TRUE(replayed.report.stopped_at_gap.has_value());
    EXPECT_EQ(replayed.report.stopped_at_gap->log, s.dir + "/observer.tlog");
    EXPECT_EQ(replayed.report.stopped_at_gap->at.nanos(), gap.start_ns);
    EXPECT_FALSE(replayed.report.stopped_at_gap->damage_offset.has_value());
  }
  {
    SCOPED_TRACE("a capped log that feeds it nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/producer.tlog.capped");
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
}

// REQ-OPS-14
TEST(InputReplay, ARunWhoseLogRotatedPastTenSegmentsKeepsItsTimeline) {
  SessionDirs s;
  RecordLateConsumer(s.dir);
  const std::string path = s.dir + "/consumer.tlog";
  std::size_t receipts = 0;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind ==
          static_cast<std::uint16_t>(EventKind::MESSAGE)) {
        ++receipts;
      }
    }
  }
  const std::vector<Sent> live = Sends(path);
  std::vector<MonotonicTime> cuts;
  cuts.reserve(11);
  for (int k = 0; k < 11; ++k) {
    cuts.push_back(kOrigin + 10ms + std::chrono::milliseconds{4 * k});
  }
  RotateAt(path, cuts);
  ASSERT_TRUE(std::filesystem::exists(log::LogSegmentPath(path, 10)));

  const RecordedSession session{s.dir, "consumer"};
  EXPECT_EQ((session.run_start() - kOrigin).count(),
            std::chrono::nanoseconds{kLateRun}.count());
  const Replayed replayed = ReplayConsumer(session, s.out + "/consumer.tlog");
  EXPECT_FALSE(replayed.report.stopped_at_gap.has_value());
  std::size_t fed = 0;
  for (const InputReplayReport::Fed& topic : replayed.report.fed) {
    fed += topic.messages;
  }
  EXPECT_EQ(fed, receipts);
  EXPECT_EQ(Sends(s.out + "/consumer.tlog"), live);
}

// REQ-OPS-14
TEST(InputReplay, RefusesARunStartFromALogWhoseFirstSegmentIsGone) {
  {
    SCOPED_TRACE("its first segment deleted by the byte cap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    ASSERT_FALSE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    ExpectTickerRefused(
        RecordedSession{s.dir, "ticker"}, s.out,
        {log::LogSegmentPath(path, 1), log::CappedMarkerPath(path)});
  }
  {
    SCOPED_TRACE("capture stopped at the cap, its first segment kept");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    const std::size_t live = TimerFirings(path).size();
    std::filesystem::resize_file(path, RecordOffsets(path)[20]);
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept = TimerFirings(path);
    ASSERT_LT(kept.size(), live);
    const RecordedSession session{s.dir, "ticker"};
    EXPECT_EQ(session.run_start(), kOrigin + kLateRun);
    const InputReplayReport report = ReplayTicker(session, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), kept);
  }
}

// REQ-OPS-14
TEST(InputReplay, OneFileOfARotatedLogReadsTheWholeLog) {
  SessionDirs s;
  RecordLateTicker(s.dir);
  const std::string path = s.dir + "/ticker.tlog";
  const std::vector<std::int64_t> live = TimerFirings(path);
  RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
  for (const std::string& named : {path, log::LogSegmentPath(path, 1)}) {
    SCOPED_TRACE(named);
    const RecordedSession session{named, "ticker"};
    EXPECT_EQ(session.log_paths(), log::LogSegmentFiles(path));
    const InputReplayReport report = ReplayTicker(session, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
  }
  EXPECT_EQ(
      RecordedSession(s.dir + "//ticker.segment1.tlog", "ticker").log_paths(),
      log::LogSegmentFiles(path));
}

class SlowTicker {
 public:
  explicit SlowTicker(Loop& loop, std::optional<Duration> rearm = {})
      : tick_{make_timer<&SlowTicker::on_tick>(loop, "tick", this)},
        rearm_{rearm} {
    loop.set_prompt(watch<EventsTest::SensorMessage, &SlowTicker::on_sensor>(
        loop, kTopics.sensor, this));
    tick_.setup_periodic(loop.monotonic_now() + 20ms, 1ms);
  }

 private:
  void on_tick(const Context&) {}
  void on_sensor(const Context& context, const EventsTest::SensorMessage&) {
    if (rearm_) tick_.setup_periodic(context.now + *rearm_, 1ms);
    rearm_.reset();
  }

  Timer<Loop> tick_;
  std::optional<Duration> rearm_;
};

void RecordSlowTicker(const std::string& dir, MonotonicTime exit,
                      std::optional<Duration> rearm = {},
                      Duration late = kLateRun) {
  SimulationEnvironment environment;
  Loop producer_loop{
      environment,
      log::LogWriter{dir + "/producer.tlog", "producer", ReadBackLogOptions()},
      Loop::Options{.start = kOrigin}};
  Loop slow_loop{
      environment,
      log::LogWriter{dir + "/slow.tlog", "slow", ReadBackLogOptions()},
      Loop::Options{.delivery = Delivery::ON_PUBLISH,
                    .start = kOrigin,
                    .run_start = kOrigin + late}};
  const Producer producer{producer_loop};
  SlowTicker slow{slow_loop, rearm};
  for (int ms = 1; ms <= kSessionMs; ++ms) {
    const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
    producer_loop.run_until(now);
    if (now <= exit) slow_loop.run_until(now);
  }
  producer_loop.finish();
  slow_loop.finish();
}

std::optional<std::string> ReplaySlowTicker(
    const std::string& dir, const std::string& out,
    std::optional<Duration> rearm = {}) {
  const RecordedSession session{dir, "slow"};
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{out + "/slow.tlog", "slow", ReadBackLogOptions()},
            Loop::Options{.delivery = Delivery::ON_PUBLISH,
                          .start = session.loop_start(),
                          .run_start = session.run_start()}};
  SlowTicker slow{loop, rearm};
  try {
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
  } catch (const ReplayError& e) {
    EXPECT_EQ(loop.dispatch_count(), 0u);
    return e.what();
  }
  return std::nullopt;
}

using Receipt =
    std::tuple<std::int64_t, std::int64_t, std::int64_t, std::uint64_t>;
std::vector<Receipt> Receipts(const std::string& path) {
  std::vector<Receipt> receipts;
  for (const std::string& file : log::LogSegmentFiles(path)) {
    log::LogReader reader{file};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind ==
          static_cast<std::uint16_t>(EventKind::MESSAGE)) {
        receipts.emplace_back(record.header.now_ns, record.header.event_time_ns,
                              record.header.publish_time_ns,
                              record.header.sequence);
      }
    }
  }
  return receipts;
}

// REQ-OPS-14
TEST(InputReplay, ARunStartIsReadFromTheFirstSegmentWithAFiring) {
  {
    SCOPED_TRACE("its first firing in its second segment");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms, kOrigin + 40ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_EQ(LogTimerFirings(path), live);
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), live);
  }
  {
    SCOPED_TRACE("re-armed in its first segment, fired in its second");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs},
                     30ms);
    const std::string path = s.dir + "/slow.tlog";
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_FALSE(live.empty());
    RotateAt(path, {kOrigin + 15ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out, 30ms), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), live);
  }
  {
    SCOPED_TRACE("its first segment's header incomplete");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 30ms, kOrigin + 45ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 0)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("the segment holding its first firing unread");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms, kOrigin + 45ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    ZeroFileHeader(log::LogSegmentPath(path, 1));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(log::LogSegmentPath(path, 2)),
              std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("exited before its first deadline");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + 21ms);
    const std::string path = s.dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(s.out + "/slow.tlog"), Receipts(path));
  }
  {
    SCOPED_TRACE("no record of its run");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    std::filesystem::resize_file(path, RecordOffsets(path).front());
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("every firing in a gap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    ASSERT_FALSE(TimerFirings(path).empty());
    log::CopyWithGap(path, path + ".gap", 0, RecordOffsets(path).size());
    std::filesystem::rename(path + ".gap", path);
    ASSERT_TRUE(TimerFirings(path).empty());
    ExpectTickerRefused(RecordedSession{s.dir, "ticker"}, s.out, {path});
  }
}

bool CloseLogDescriptor(const std::string& path) {
  struct stat target {};
  if (::stat(path.c_str(), &target) != 0) return false;
  const auto limit = ::sysconf(_SC_OPEN_MAX);
  for (int fd = 0; fd < limit; ++fd) {
    struct stat candidate {};
    if (::fstat(fd, &candidate) == 0 && candidate.st_dev == target.st_dev &&
        candidate.st_ino == target.st_ino) {
      return ::close(fd) == 0;
    }
  }
  return false;
}

// REQ-OPS-14
TEST(InputReplay, RefusesALogWhoseRecorderFailedBeforeItsExit) {
  SessionDirs s;
  const std::string path = s.dir + "/reader.tlog";
  {
    log::LogWriter writer{path, "reader",
                          log::LogWriterOptions{.background = false}};
    writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 4; ++i) {
      if (i == 3) {
        writer.flush();
        ASSERT_TRUE(CloseLogDescriptor(path));
      }
      const MonotonicTime t = kOrigin + std::chrono::milliseconds{i};
      WriteSensorReceipt(writer, static_cast<std::uint64_t>(i), t, t,
                         static_cast<std::uint64_t>(i), i, t);
    }
    FinishLog(writer, 5, kOrigin + 5ms);
    ASSERT_TRUE(writer.failed());
    EXPECT_EQ(writer.gaps(), 0u);
  }
  std::size_t receipts = 0;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) {
      const auto kind = static_cast<EventKind>(record.header.kind);
      EXPECT_FALSE(log::GapOf(record.header, record.payload).has_value());
      EXPECT_NE(kind, EventKind::EXIT);
      if (kind == EventKind::MESSAGE) ++receipts;
    }
  }
  EXPECT_EQ(receipts, 2u);
  WriteSingleNodeManifest(
      s.dir, path,
      "{\"name\": \"reader\", \"log_paths\": [\"/robot/logs/7/reader.tlog\"], "
      "\"recorder_failed\": true, \"log_gap\": false, \"log_capped\": false}");
  ExpectWatcherRefused(RecordedSession{s.dir}, s.out,
                       {path, "recorder_failed"});
}

class ImmediateTicker {
 public:
  explicit ImmediateTicker(Loop& loop, bool watch_sensor = false)
      : tick_{make_timer<&ImmediateTicker::on_tick>(loop, "tick", this)} {
    if (watch_sensor) {
      loop.set_prompt(
          watch<EventsTest::SensorMessage, &ImmediateTicker::on_sensor>(
              loop, kTopics.sensor, this));
    }
    tick_.setup_periodic(loop.monotonic_now(), 1ms);
  }
  int ticks{0};
  int readings{0};

 private:
  void on_tick(const Context&) { ++ticks; }
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
  Timer<Loop> tick_;
};

// REQ-OPS-14
TEST(InputReplay, LateExitAndOffsetZeroExitOnlyDoNotFabricateTimerFirings) {
  {
    SCOPED_TRACE("late EXIT after a timer that fired");
    SessionDirs s;
    const std::string path = s.dir + "/ticker.tlog";
    {
      log::LogWriter writer{path, "ticker", ReadBackLogOptions()};
      writer.start(ManifestOf<Ticker>(s.dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 10; ++i) {
        const MonotonicTime deadline =
            kOrigin + kLateRun + std::chrono::milliseconds{i};
        writer.dispatch(Context{.kind = EventKind::TIMER,
                                .source_id = 0,
                                .dispatch_index = static_cast<std::uint64_t>(i),
                                .event_time = deadline,
                                .now = deadline,
                                .sequence = 1},
                        {});
      }
      FinishLog(writer, 11, kOrigin + kLateRun + 11ms + 500us);
    }
    const std::vector<std::int64_t> live = TimerFirings(path);
    ASSERT_EQ(live.size(), 10u);
    const InputReplayReport report =
        ReplayTicker(RecordedSession{s.dir, "ticker"}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
  }
  {
    SCOPED_TRACE("late EXIT after no timer fired, with a message dispatch");
    SessionDirs s;
    const std::string path = s.dir + "/slow.tlog";
    {
      log::LogWriter writer{path, "slow", ReadBackLogOptions()};
      writer.start(ManifestOf<SlowTicker>(s.dir + "/unused.tlog"), kOrigin);
      WriteSensorReceipt(writer, 1, kOrigin + 10ms, kOrigin + 10ms, 0, 1,
                         kOrigin + 10ms, /*source_id=*/1);
      FinishLog(writer, 2, kOrigin + 31ms);
    }
    EXPECT_EQ(ReplaySlowTicker(s.dir, s.out), std::nullopt);
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    EXPECT_EQ(Receipts(s.out + "/slow.tlog"), Receipts(path));
  }
  {
    SCOPED_TRACE("offset-0 timer whose only dispatch record is its EXIT");
    SessionDirs s;
    WriterLog(s.dir);
    const std::string path = s.dir + "/immediate.tlog";
    {
      log::LogWriter writer{path, "immediate", ReadBackLogOptions()};
      writer.start(ManifestOf<ImmediateTicker>(s.dir + "/unused.tlog"),
                   kOrigin);
      FinishLog(writer, 1, kOrigin + kLateRun);
    }
    for (const bool watch_sensor : {false, true}) {
      SCOPED_TRACE(watch_sensor ? "watching another log's topic"
                                : "no watched topics");
      const RecordedSession session{s.dir, "immediate"};
      SimulationEnvironment environment;
      Loop loop{environment,
                log::LogWriter{s.out + "/immediate.tlog", "immediate",
                               ReadBackLogOptions()},
                Loop::Options{.delivery = Delivery::ON_PUBLISH,
                              .start = session.loop_start(),
                              .run_start = session.run_start()}};
      const ImmediateTicker ticker{loop, watch_sensor};
      const InputReplayReport report = ReplayInputs(loop, environment, session);
      EXPECT_FALSE(report.stopped_at_gap.has_value());
      EXPECT_EQ(ticker.ticks, 0);
      EXPECT_EQ(ticker.readings, 0);
      EXPECT_EQ(loop.dispatch_count(), 1u);
      EXPECT_EQ(TimerFirings(s.out + "/immediate.tlog"),
                std::vector<std::int64_t>{});
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsAcrossAnIncompleteHeaderMiddleSegment) {
  {
    SCOPED_TRACE("incomplete middle segment in a log feeding a watched topic");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string mid = log::LogSegmentPath(path, 1);
    ZeroFileHeader(mid);
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path, mid});
  }
  {
    SCOPED_TRACE("incomplete middle segment in a log that feeds nothing");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/producer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 1));
    const InputReplayReport report =
        ReplaySetpointWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    ASSERT_EQ(report.fed.size(), 1u);
    EXPECT_EQ(report.fed[0].messages, 6u);
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesTopicFeedsFromALogMissingItsFirstSegmentWithoutMarks) {
  {
    SCOPED_TRACE("segment0 deleted, segment1 and active file remain");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    const std::string head = log::LogSegmentPath(path, 0);
    std::filesystem::remove(head);
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out,
                          {log::LogSegmentPath(path, 1), head});
  }
  {
    SCOPED_TRACE("segment0 deleted, only active unnumbered file remains");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path});
  }
  {
    SCOPED_TRACE("segment0 deleted, only active file remains, run_start check");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    ExpectTickerRefused(RecordedSession{s.dir, "ticker"}, s.out, {path});
  }
}

// REQ-OPS-14
TEST(InputReplay, RefusesALogMissingTheSegmentBeforeItsUnnumberedFile) {
  {
    SCOPED_TRACE("event-loop log feeding a watched topic");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string path = s.dir + "/observer.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {path});
  }
  {
    SCOPED_TRACE("event-loop log run_start across missing segment1");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + std::chrono::milliseconds{kSessionMs});
    const std::string path = s.dir + "/slow.tlog";
    RotateAt(path, {kOrigin + 15ms, kOrigin + 30ms});
    ASSERT_TRUE(TimerFirings(log::LogSegmentPath(path, 0)).empty());
    ASSERT_FALSE(TimerFirings(log::LogSegmentPath(path, 1)).empty());
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    const std::optional<std::string> refused = ReplaySlowTicker(s.dir, s.out);
    EXPECT_NE(refused.value_or("").find(path), std::string::npos)
        << refused.value_or("replayed, not refused");
  }
  {
    SCOPED_TRACE("dispatch_index == 0 bridge-style log (sequence jump)");
    SessionDirs s;
    const std::string path = s.dir + "/bridge.tlog";
    {
      log::LogWriter writer{path, "hardware_node", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 12; ++i) {
        const MonotonicTime at = kOrigin + std::chrono::milliseconds{i};
        const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
        writer.send(Context{.event_time = at, .now = at}, 0,
                    std::as_bytes(std::span{&reading, 1}), 0,
                    static_cast<std::uint64_t>(i - 1));
      }
      FinishLog(writer, 0, kOrigin + 13ms);
    }
    RotateAt(path, {kOrigin + 5ms, kOrigin + 9ms});
    std::filesystem::remove(log::LogSegmentPath(path, 1));
    ExpectWatcherRefused(RecordedSession{s.dir}, s.out, {path});
  }
}

class DisarmingTicker {
 public:
  explicit DisarmingTicker(Loop& loop, bool watch_sensor = false)
      : tick_{make_timer<&DisarmingTicker::on_tick>(loop, "tick", this)} {
    if (watch_sensor) {
      watch<EventsTest::SensorMessage, &DisarmingTicker::on_sensor>(
          loop, kTopics.sensor, this);
    }
    tick_.setup_periodic(loop.monotonic_now() + 5ms, 5ms);
  }
  int ticks{0};
  int readings{0};

 private:
  void on_tick(const Context&) {
    ++ticks;
    tick_.disable();
  }
  void on_sensor(const Context&, const EventsTest::SensorMessage&) {
    ++readings;
  }
  Timer<Loop> tick_;
};

class ArmingTicker {
 public:
  explicit ArmingTicker(Loop& loop)
      : first_{make_timer<&ArmingTicker::on_first>(loop, "first", this)},
        second_{make_timer<&ArmingTicker::on_second>(loop, "second", this)} {
    first_.setup(loop.monotonic_now() + 5ms);
  }
  int first_ticks{0};
  int second_ticks{0};

 private:
  void on_first(const Context& context) {
    ++first_ticks;
    second_.setup(context.now + 5ms);
  }
  void on_second(const Context&) { ++second_ticks; }
  Timer<Loop> first_;
  Timer<Loop> second_;
};

// REQ-OPS-14
TEST(InputReplay, OwnLogGapBeforeExitDoesNotClampAwayRealFirings) {
  SessionDirs s;
  const std::string path = s.dir + "/ticker.tlog";
  const MonotonicTime exit_at = kOrigin + kLateRun + 10ms;
  {
    SimulationEnvironment environment;
    Loop loop{environment, log::LogWriter{path, "ticker", ReadBackLogOptions()},
              Loop::Options{.start = kOrigin, .run_start = kOrigin + kLateRun}};
    const Ticker ticker{loop};
    loop.run_until(exit_at);
    loop.finish();
  }
  const std::vector<std::int64_t> live = TimerFirings(path);
  ASSERT_EQ(live.size(), 10u);
  const std::string gapped = path + ".gap";
  log::CopyWithGap(path, gapped, 5, RecordOffsets(path).size());
  std::filesystem::rename(gapped, path);
  ASSERT_EQ(TimerFirings(path).size(), 5u);

  const RecordedSession session{s.dir, "ticker"};
  EXPECT_EQ(session.loop_end(), exit_at);
  const InputReplayReport report = ReplayTicker(session, s.out);
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), live);
}

// REQ-OPS-14
TEST(InputReplay, ArmAndDisarmTimerTrackingBeforeLateExit) {
  {
    SCOPED_TRACE("DISARM_TIMER clears the timer so later inputs are not cut");
    SessionDirs s;
    const MonotonicTime exit_at = kOrigin + 20ms;
    {
      SimulationEnvironment environment;
      Loop producer_loop{environment,
                         log::LogWriter{s.dir + "/producer.tlog", "producer",
                                        ReadBackLogOptions()},
                         Loop::Options{.start = kOrigin}};
      Loop ticker_loop{environment,
                       log::LogWriter{s.dir + "/ticker.tlog", "ticker",
                                      ReadBackLogOptions()},
                       Loop::Options{.start = kOrigin}};
      const Producer producer{producer_loop};
      DisarmingTicker ticker{ticker_loop};
      for (int ms = 1; ms <= 20; ++ms) {
        const MonotonicTime now = kOrigin + std::chrono::milliseconds{ms};
        producer_loop.run_until(now);
        ticker_loop.run_until(now);
      }
      producer_loop.finish();
      ticker_loop.finish();
      ASSERT_EQ(ticker.ticks, 1);
    }
    const RecordedSession session{s.dir, "ticker"};
    EXPECT_EQ(session.loop_end(), exit_at);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/ticker.tlog", "ticker", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    DisarmingTicker ticker{loop, /*watch_sensor=*/true};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(ticker.ticks, 1);
    EXPECT_EQ(ticker.readings, 10);
  }
  {
    SCOPED_TRACE("ARM_TIMER clamps a late EXIT before the armed one-shot");
    SessionDirs s;
    const std::string path = s.dir + "/armer.tlog";
    {
      log::LogWriter writer{path, "armer", ReadBackLogOptions()};
      writer.start(ManifestOf<ArmingTicker>(s.dir + "/unused.tlog"), kOrigin);
      const MonotonicTime first_at = kOrigin + 5ms;
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 0,
                              .dispatch_index = 1,
                              .event_time = first_at,
                              .now = first_at,
                              .sequence = 1},
                      {});
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = kOrigin + 10ms,
                              .now = first_at,
                              .sequence = 0},
                      {});
      FinishLog(writer, 2, kOrigin + 12ms);
    }
    const RecordedSession session{s.dir, "armer"};
    EXPECT_EQ(session.loop_end(), kOrigin + 10ms - 1ns);
    SimulationEnvironment environment;
    Loop loop{
        environment,
        log::LogWriter{s.out + "/armer.tlog", "armer", ReadBackLogOptions()},
        Loop::Options{.start = session.loop_start(),
                      .run_start = session.run_start()}};
    ArmingTicker armer{loop};
    const InputReplayReport report = ReplayInputs(loop, environment, session);
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(armer.first_ticks, 1);
    EXPECT_EQ(armer.second_ticks, 0);
    EXPECT_EQ(TimerFirings(s.out + "/armer.tlog"),
              (std::vector<std::int64_t>{(kOrigin + 5ms).nanos()}));
  }
  {
    SCOPED_TRACE("extreme crafted offset and deadline saturate cleanly");
    SessionDirs s;
    const std::string path = s.dir + "/crafted.tlog";
    {
      Manifest manifest{
          Registration{.id = 0,
                       .kind = SourceKind::TIMER,
                       .name = "huge_offset",
                       .period_ns = 0,
                       .offset_ns = std::numeric_limits<std::int64_t>::max(),
                       .armed = true},
          Registration{.id = 1,
                       .kind = SourceKind::TIMER,
                       .name = "min_deadline",
                       .period_ns = 0,
                       .offset_ns = 0,
                       .armed = false}};
      log::LogWriter writer{path, "crafted", ReadBackLogOptions()};
      writer.start(manifest, kOrigin);
      writer.dispatch(Context{.kind = EventKind::ARM_TIMER,
                              .source_id = 1,
                              .dispatch_index = 1,
                              .event_time = MonotonicTime::min(),
                              .now = kOrigin + 1ms,
                              .sequence = 0},
                      {});
      FinishLog(writer, 2, kOrigin + 2ms);
    }
    const RecordedSession session{s.dir, "crafted"};
    EXPECT_EQ(session.loop_end(), MonotonicTime::min());
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedReplaysFromKeptWindowAndWarns) {
  const InputReplayOptions opts{.allow_capped = true};
  {
    SCOPED_TRACE("rotated capped feed log (.capped marker)");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));
    ExpectConsumerRefused(RecordedSession{s.dir}, s.out, {});

    const RecordedSession session{s.dir, {}, opts};
    const auto run_once = [&](const std::string& log_path,
                              std::string& stderr_out) {
      ::testing::internal::CaptureStderr();
      Replayed res = ReplayConsumer(session, log_path, opts);
      stderr_out = ::testing::internal::GetCapturedStderr();
      return res;
    };
    std::string err1;
    std::string err2;
    const Replayed first = run_once(s.out + "/first.tlog", err1);
    const Replayed second = run_once(s.out + "/second.tlog", err2);
    EXPECT_FALSE(first.report.stopped_at_gap.has_value());
    EXPECT_EQ(first.report.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err1.find(observer), std::string::npos) << err1;
    EXPECT_NE(err1.find("kept window"), std::string::npos) << err1;
    EXPECT_EQ(first.efforts, second.efforts);
    EXPECT_EQ(Sends(s.out + "/first.tlog"), Sends(s.out + "/second.tlog"));
    ASSERT_EQ(first.report.fed.size(), 2u);
    EXPECT_EQ(first.report.fed[1].topic, kTopics.setpoint);
    EXPECT_EQ(first.report.fed[1].messages, 4u);
  }
  {
    SCOPED_TRACE("manifest log_capped without .capped file");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    WriteManifest(s.dir, "\"log_gap\": false, \"log_capped\": true");

    ::testing::internal::CaptureStderr();
    const Replayed res =
        ReplayConsumer(RecordedSession{s.dir}, s.out + "/consumer.tlog", opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(res.report.stopped_at_gap.has_value());
    EXPECT_EQ(res.report.capped_logs, std::vector<std::string>{observer});
    EXPECT_NE(err.find(observer), std::string::npos) << err;
  }
  {
    SCOPED_TRACE("timed node whose segment0 was rotated out by byte cap");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
    ASSERT_FALSE(kept_firings.empty());

    ::testing::internal::CaptureStderr();
    const InputReplayReport report =
        ReplayTicker(RecordedSession{s.dir, "ticker", opts}, s.out, opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{path});
    EXPECT_NE(err.find(path), std::string::npos) << err;
    EXPECT_NE(err.find("kept window"), std::string::npos) << err;
    EXPECT_EQ(TimerFirings(s.out + "/ticker.tlog"), kept_firings);
  }
  {
    SCOPED_TRACE(
        "timed node with no firing in kept window starts at earliest dispatch");
    SessionDirs s;
    RecordSlowTicker(s.dir, kOrigin + 21ms);
    const std::string path = s.dir + "/slow.tlog";
    ASSERT_TRUE(TimerFirings(path).empty());
    RotateAt(path, {kOrigin + 10ms});
    std::filesystem::remove(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    const std::vector<Receipt> kept_receipts = Receipts(path);
    ASSERT_FALSE(kept_receipts.empty());

    const RecordedSession session{s.dir, "slow", opts};
    EXPECT_EQ(session.run_start(), kOrigin + 10ms);
    SimulationEnvironment env;
    Loop loop{
        env, log::LogWriter{s.out + "/slow.tlog", "slow", ReadBackLogOptions()},
        Loop::Options{.delivery = Delivery::ON_PUBLISH,
                      .start = session.loop_start(),
                      .run_start = session.run_start()}};
    SlowTicker slow{loop};
    ::testing::internal::CaptureStderr();
    const InputReplayReport report = ReplayInputs(loop, env, session, opts);
    const std::string err = ::testing::internal::GetCapturedStderr();
    EXPECT_FALSE(report.stopped_at_gap.has_value());
    EXPECT_EQ(report.capped_logs, std::vector<std::string>{path});
    EXPECT_NE(err.find(path), std::string::npos) << err;
    EXPECT_EQ(TimerFirings(s.out + "/slow.tlog"), std::vector<std::int64_t>{});
    const std::vector<Receipt> replayed = Receipts(s.out + "/slow.tlog");
    ASSERT_EQ(replayed.size(), kept_receipts.size());
    for (std::size_t i = 0; i < kept_receipts.size(); ++i) {
      EXPECT_EQ(std::get<0>(replayed[i]), std::get<0>(kept_receipts[i]));
      EXPECT_EQ(std::get<1>(replayed[i]), std::get<1>(kept_receipts[i]));
      EXPECT_EQ(std::get<2>(replayed[i]), std::get<2>(kept_receipts[i]));
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedStillRefusesUncappedGapsDamageAndBrokenSegments) {
  const InputReplayOptions allow{.allow_capped = true};
  {
    SCOPED_TRACE("capped AND log_gap without EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/observer.tlog.capped");
    WriteManifest(s.dir, "\"log_gap\": true, \"log_capped\": true");
    std::filesystem::resize_file(
        s.dir + "/observer.tlog",
        RecordOffsets(s.dir + "/observer.tlog").back());
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("capped AND recorder_failed without EXIT");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    CreateEmptyFile(s.dir + "/observer.tlog.capped");
    WriteManifest(
        s.dir,
        "\"log_gap\": false, \"log_capped\": true, \"recorder_failed\": true");
    std::filesystem::resize_file(
        s.dir + "/observer.tlog",
        RecordOffsets(s.dir + "/observer.tlog").back());
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("capped with incomplete header on segment0");
    SessionDirs s;
    RecordLateTicker(s.dir);
    const std::string path = s.dir + "/ticker.tlog";
    RotateAt(path, {kOrigin + 20ms, kOrigin + 40ms});
    ZeroFileHeader(log::LogSegmentPath(path, 0));
    CreateEmptyFile(log::CappedMarkerPath(path));
    ExpectTickerRefused(RecordedSession{s.dir, "ticker", allow}, s.out, {},
                        allow);
  }
  {
    SCOPED_TRACE("capped with unbounded damage");
    SessionDirs s;
    DamageRecord(s.dir + "/reader.tlog", ReaderLog(s.dir)[0]);
    CreateEmptyFile(s.dir + "/reader.tlog.capped");
    ExpectWatcherRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE("missing segment0 without .capped or manifest log_capped");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    RotateAt(observer, {kOrigin + 20ms, kOrigin + 40ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    ExpectConsumerRefused(RecordedSession{s.dir, {}, allow}, s.out, {}, allow);
  }
  {
    SCOPED_TRACE(
        "capped log with a GAP record in the kept window still stops at gap");
    SessionDirs s;
    RecordSession(s.dir, s.out + "/live.tlog");
    const std::string observer = s.dir + "/observer.tlog";
    const log::LogGap gap = MarkGap(observer, kOrigin + 45ms);
    RotateAt(observer, {kOrigin + 20ms});
    std::filesystem::remove(log::LogSegmentPath(observer, 0));
    CreateEmptyFile(log::CappedMarkerPath(observer));
    const Replayed res = ReplayConsumer(RecordedSession{s.dir, {}, allow},
                                        s.out + "/consumer.tlog", allow);
    ASSERT_TRUE(res.report.stopped_at_gap.has_value());
    EXPECT_EQ(res.report.stopped_at_gap->log, observer);
    EXPECT_EQ(res.report.stopped_at_gap->at.nanos(), gap.start_ns);
  }
}

// REQ-OPS-14
TEST(InputReplay, SessionManifestParsesPerRunLogArrays) {
  const std::string json = R"({
    "session_id": 42,
    "nodes": [
      {
        "name": "modern",
        "log_paths": ["/s/modern.tlog", "/s/modern.restart1.tlog"],
        "log_gap": true,
        "gap_logs": ["/s/modern.tlog"],
        "recorder_failed": true,
        "recorder_failed_logs": ["/s/modern.restart1.tlog"],
        "log_capped": false
      },
      {
        "name": "empty_arrays",
        "log_paths": ["/s/empty.tlog"],
        "log_gap": false,
        "gap_logs": [],
        "recorder_failed": true,
        "recorder_failed_logs": [],
        "log_capped": false
      },
      {
        "name": "legacy",
        "log_paths": ["/s/legacy.tlog"],
        "log_gap": true,
        "recorder_failed": true,
        "log_capped": false
      },
      {
        "name": "malformed",
        "log_paths": ["/s/malformed.tlog"],
        "log_gap": true,
        "gap_logs": [123],
        "recorder_failed": true,
        "recorder_failed_logs": "not_an_array",
        "log_capped": false
      }
    ]
  })";
  const session_manifest::Fields fields = session_manifest::Parse(json);
  ASSERT_EQ(fields.session_id, 42u);
  ASSERT_EQ(fields.nodes.size(), 4u);
  ASSERT_TRUE(fields.nodes[0].gap_logs.has_value());
  EXPECT_EQ(*fields.nodes[0].gap_logs,
            std::vector<std::string>{"/s/modern.tlog"});
  ASSERT_TRUE(fields.nodes[0].recorder_failed_logs.has_value());
  EXPECT_EQ(*fields.nodes[0].recorder_failed_logs,
            std::vector<std::string>{"/s/modern.restart1.tlog"});
  ASSERT_TRUE(fields.nodes[1].gap_logs.has_value());
  EXPECT_TRUE(fields.nodes[1].gap_logs->empty());
  ASSERT_TRUE(fields.nodes[1].recorder_failed_logs.has_value());
  EXPECT_TRUE(fields.nodes[1].recorder_failed_logs->empty());
  EXPECT_FALSE(fields.nodes[2].gap_logs.has_value());
  EXPECT_FALSE(fields.nodes[2].recorder_failed_logs.has_value());
  EXPECT_FALSE(fields.nodes[3].gap_logs.has_value());
  EXPECT_FALSE(fields.nodes[3].recorder_failed_logs.has_value());
}

// REQ-OPS-14
TEST(InputReplay, WritersDamageCoveredByReadersReplaysInFull) {
  for (const auto& [label, idx] :
       {std::pair{"middle send damaged in writer, held by reader", 5u},
        std::pair{"first send damaged in writer (from=0), held by reader",
                  1u}}) {
    SCOPED_TRACE(label);
    SessionDirs s;
    const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
    ReaderLog(s.dir);
    DamageRecord(s.dir + "/writer.tlog", offsets[idx]);
    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE("refused send (aux != 0) after damage does not close stretch");
    for (const bool reader_has_all : {false, true}) {
      SCOPED_TRACE(reader_has_all ? "reader holds seq 2"
                                  : "reader lacks seq 2");
      SessionDirs s;
      const std::string wpath = s.dir + "/writer.tlog";
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
        for (int i = 1; i <= 4; ++i) {
          const MonotonicTime at = kOrigin + std::chrono::milliseconds{i};
          const Context tick{.kind = EventKind::TIMER,
                             .source_id = 1,
                             .dispatch_index = static_cast<std::uint64_t>(i),
                             .event_time = at,
                             .now = at,
                             .sequence = 1};
          writer.dispatch(tick, {});
          const EventsTest::SensorMessage reading{i, 1.0F, 1.0F};
          if (i == 4) {
            writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                        /*status=*/1, /*sequence=*/0);
          }
          writer.send(tick, 0, std::as_bytes(std::span{&reading, 1}),
                      /*status=*/0, static_cast<std::uint64_t>(i - 1));
        }
        FinishLog(writer, 5, kOrigin + 5ms);
      }
      const std::uint64_t third_send_offset = RecordOffsets(wpath)[5];
      DamageRecord(wpath, third_send_offset);
      if (reader_has_all) ReaderLog(s.dir);
      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      if (reader_has_all) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, wpath);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, third_send_offset);
        EXPECT_EQ(run.readings, 2);
      }
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, DamagedStretchClosesAcrossContiguousSegmentBoundary) {
  {
    SCOPED_TRACE("reader stretch at segment0 tail closed in active segment");
    for (const bool writer_holds_seq1 : {true, false}) {
      SCOPED_TRACE(writer_holds_seq1 ? "writer holds seq 1"
                                     : "writer lacks seq 1");
      SessionDirs s;
      const std::vector<std::uint64_t> woff = WriterLog(s.dir);
      std::filesystem::resize_file(s.dir + "/writer.tlog",
                                   writer_holds_seq1 ? woff.back() : woff[2]);
      const std::string rpath = s.dir + "/reader.tlog";
      {
        log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWatcherWithTimer>(s.dir + "/unused.tlog"),
                     kOrigin);
        for (int i = 1; i <= 2; ++i) {
          WriteSensorReceipt(writer, static_cast<std::uint64_t>(i),
                             kDrain + std::chrono::microseconds{5 * i},
                             kOrigin + std::chrono::milliseconds{i},
                             static_cast<std::uint64_t>(i - 1), i);
        }
        writer.dispatch(Context{.kind = EventKind::TIMER,
                                .source_id = 1,
                                .dispatch_index = 3,
                                .event_time = kDrain + 12us,
                                .now = kDrain + 12us,
                                .sequence = 1},
                        {});
        for (int i = 3; i <= 4; ++i) {
          WriteSensorReceipt(writer, static_cast<std::uint64_t>(i) + 1,
                             kDrain + std::chrono::microseconds{5 * i},
                             kOrigin + std::chrono::milliseconds{i},
                             static_cast<std::uint64_t>(i - 1), i);
        }
        FinishLog(writer, 6, kDrain + 25us);
      }
      RotateAt(rpath, {kDrain + 15us});
      const std::string seg0 = log::LogSegmentPath(rpath, 0);
      const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
      ASSERT_EQ(seg0_offsets.size(), 3u);
      DamageRecord(seg0, seg0_offsets[1]);

      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      if (writer_holds_seq1) {
        EXPECT_FALSE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.readings, 4);
      } else {
        ASSERT_TRUE(run.report.stopped_at_gap.has_value());
        EXPECT_EQ(run.report.stopped_at_gap->log, seg0);
        EXPECT_EQ(run.report.stopped_at_gap->damage_offset, seg0_offsets[1]);
      }
    }
  }
  {
    SCOPED_TRACE("writer stretch at segment0 tail closed in active segment");
    SessionDirs s;
    std::filesystem::resize_file(s.dir + "/reader.tlog",
                                 ReaderLog(s.dir).back());
    const std::string wpath = s.dir + "/writer.tlog";
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      for (int i = 1; i <= 2; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i),
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 1,
                              .dispatch_index = 3,
                              .event_time = kOrigin + 2500us,
                              .now = kOrigin + 2500us,
                              .sequence = 1},
                      {});
      for (int i = 3; i <= 4; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i) + 1,
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      FinishLog(writer, 6, kOrigin + 5ms);
    }
    RotateAt(wpath, {kOrigin + 3ms});
    const std::string seg0 = log::LogSegmentPath(wpath, 0);
    const std::vector<std::uint64_t> seg0_offsets = RecordOffsets(seg0);
    ASSERT_EQ(seg0_offsets.size(), 5u);
    DamageRecord(seg0, seg0_offsets[3]);

    const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
    EXPECT_FALSE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.readings, 4);
  }
  {
    SCOPED_TRACE(
        "missing middle segment refuses and does not close carried stretch");
    SessionDirs s;
    std::filesystem::resize_file(s.dir + "/writer.tlog",
                                 WriterLog(s.dir).back());
    const std::string rpath = s.dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcherWithTimer>(s.dir + "/unused.tlog"),
                   kOrigin);
      for (int i = 1; i <= 4; ++i) {
        WriteSensorReceipt(writer, static_cast<std::uint64_t>(2 * i - 1),
                           kDrain + std::chrono::microseconds{10 * i},
                           kOrigin + std::chrono::milliseconds{i},
                           static_cast<std::uint64_t>(i - 1), i);
        const MonotonicTime t = kDrain + std::chrono::microseconds{10 * i + 2};
        writer.dispatch(
            Context{.kind = EventKind::TIMER,
                    .source_id = 1,
                    .dispatch_index = static_cast<std::uint64_t>(2 * i),
                    .event_time = t,
                    .now = t,
                    .sequence = 1},
            {});
      }
      FinishLog(writer, 9, kDrain + 50us);
    }
    RotateAt(rpath, {kDrain + 20us, kDrain + 30us});
    const std::string seg0 = log::LogSegmentPath(rpath, 0);
    DamageRecord(seg0, RecordOffsets(seg0)[0]);
    std::filesystem::remove(log::LogSegmentPath(rpath, 1));
    EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
  }
}

// REQ-OPS-14
TEST(InputReplay, CompleteWriterRescuesCappedMarkedOrGappedReader) {
  enum class ReaderFault {
    kCappedMarker,
    kManifestCapped,
    kManifestLogGapNoExit,
    kManifestRecorderFailedNoExit,
    kGapRecord,
  };
  for (const ReaderFault fault :
       {ReaderFault::kCappedMarker, ReaderFault::kManifestCapped,
        ReaderFault::kManifestLogGapNoExit,
        ReaderFault::kManifestRecorderFailedNoExit, ReaderFault::kGapRecord}) {
    SessionDirs s;
    WriterLog(s.dir);
    ReaderLog(s.dir);
    const std::string rpath = s.dir + "/reader.tlog";
    switch (fault) {
      case ReaderFault::kCappedMarker:
        CreateEmptyFile(log::CappedMarkerPath(rpath));
        break;
      case ReaderFault::kManifestCapped:
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": true, \"log_gap\": false, "
            "\"recorder_failed\": false}");
        break;
      case ReaderFault::kManifestLogGapNoExit:
        std::filesystem::resize_file(rpath, RecordOffsets(rpath).back());
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": false, \"log_gap\": true, "
            "\"gap_logs\": [\"/s/reader.tlog\"], \"recorder_failed\": true, "
            "\"recorder_failed_logs\": []}");
        break;
      case ReaderFault::kManifestRecorderFailedNoExit:
        std::filesystem::resize_file(rpath, RecordOffsets(rpath).back());
        WriteSingleNodeManifest(
            s.dir, rpath,
            "{\"name\": \"reader\", \"log_paths\": [\"/s/reader.tlog\"], "
            "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
            "\"recorder_failed\": true, "
            "\"recorder_failed_logs\": [\"/s/reader.tlog\"]}");
        break;
      case ReaderFault::kGapRecord:
        MarkGap(rpath, kDrain + 5us);
        break;
    }

    {
      const WatcherRun run = ReplayWatcher(RecordedSession{s.dir}, s.out);
      EXPECT_FALSE(run.report.stopped_at_gap.has_value());
      EXPECT_TRUE(run.report.capped_logs.empty());
      EXPECT_EQ(run.readings, 4);
    }
    {
      const RecordedSession session{s.dir, "reader"};
      SimulationEnvironment env;
      Loop loop{env,
                log::LogWriter{s.out + "/reader.tlog", "reader",
                               ReadBackLogOptions()},
                Loop::Options{.start = session.loop_start(),
                              .run_start = session.run_start()}};
      SensorWatcher watcher{loop};
      if (fault == ReaderFault::kGapRecord) {
        EXPECT_TRUE(
            ReplayInputs(loop, env, session).stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayInputs(loop, env, session), ReplayError);
      }
    }
  }

  enum class WriterDefect {
    kNoExit,
    kTruncated,
    kGapped,
    kCapped,
    kMissingSeq0
  };
  for (const WriterDefect defect :
       {WriterDefect::kNoExit, WriterDefect::kTruncated, WriterDefect::kGapped,
        WriterDefect::kCapped, WriterDefect::kMissingSeq0}) {
    SessionDirs s;
    const std::string wpath = s.dir + "/writer.tlog";
    if (defect == WriterDefect::kMissingSeq0) {
      {
        log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
        WriteTickAndSend(writer, 1, kOrigin + 2ms, 1, 2);
        FinishLog(writer, 2, kOrigin + 3ms);
      }
      {
        log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                              ReadBackLogOptions()};
        writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"),
                     kOrigin);
        WriteSensorReceipt(writer, 1, kDrain + 5us, kOrigin + 2ms, 1, 2);
        FinishLog(writer, 2, kDrain + 10us);
      }
    } else {
      const std::vector<std::uint64_t> woff = WriterLog(s.dir);
      ReaderLog(s.dir);
      if (defect == WriterDefect::kNoExit) {
        std::filesystem::resize_file(wpath, woff.back());
      } else if (defect == WriterDefect::kTruncated) {
        std::ofstream append{wpath, std::ios::binary | std::ios::app};
        const char garbage[16] = {1, 2, 3, 4};
        append.write(garbage, sizeof(garbage));
      } else if (defect == WriterDefect::kGapped) {
        MarkGap(wpath, kOrigin + 1ms);
      } else if (defect == WriterDefect::kCapped) {
        CreateEmptyFile(log::CappedMarkerPath(wpath));
      }
    }
    CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
    EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
  }
}

// REQ-OPS-14
TEST(InputReplay, FailClosedOnConflictingOrNonMonotonicSequences) {
  {
    SCOPED_TRACE("conflicting payload across logs on same (topic, sequence)");
    SessionDirs s;
    WriterLog(s.dir);
    {
      log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      const EventsTest::SensorMessage different{999, 9.0F, 9.0F};
      writer.dispatch(Context{.kind = EventKind::MESSAGE,
                              .source_id = 0,
                              .dispatch_index = 1,
                              .event_time = kDrain,
                              .now = kDrain + 5us,
                              .publish_time = kOrigin + 1ms,
                              .sequence = 0},
                      std::as_bytes(std::span{&different, 1}));
      FinishLog(writer, 2, kDrain + 10us);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir, "reader"}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "conflicting publish_time_ns across logs on same (topic, sequence)");
    SessionDirs s;
    WriterLog(s.dir);
    {
      log::LogWriter writer{s.dir + "/reader.tlog", "reader",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      WriteSensorReceipt(writer, 1, kDrain + 5us, kOrigin + 9ms, 0, 1);
      FinishLog(writer, 2, kDrain + 10us);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single sender log (restarted at 0)");
    SessionDirs s;
    {
      log::LogWriter writer{s.dir + "/writer.tlog", "writer",
                            ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i) + 1,
                         kOrigin + std::chrono::milliseconds{i + 1}, seqs[i],
                         i + 1);
      }
      FinishLog(writer, 4, kOrigin + 5ms);
    }
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
  {
    SCOPED_TRACE(
        "non-monotonic sequence in single reader log across segment boundary");
    SessionDirs s;
    const std::string rpath = s.dir + "/reader.tlog";
    {
      log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
      const std::uint64_t seqs[] = {0, 1, 0};
      for (int i = 0; i < 3; ++i) {
        WriteSensorReceipt(writer, static_cast<std::uint64_t>(i) + 1,
                           kDrain + std::chrono::microseconds{5 * (i + 1)},
                           kOrigin + std::chrono::milliseconds{i + 1}, seqs[i],
                           i + 1);
      }
      FinishLog(writer, 4, kDrain + 25us);
    }
    RotateAt(rpath, {kDrain + 15us});
    EXPECT_TRUE(ThrowsContaining<ReplayError>(
        [&] { const RecordedSession session{s.dir}; },
        {kTopics.sensor, "sequence 0"}));
  }
}

// REQ-OPS-14
TEST(InputReplay, AllowCappedClampsLateExitWhenSegmentZeroRotatedOut) {
  struct TwoTimers {
    explicit TwoTimers(Loop& loop)
        : fast{make_timer<&TwoTimers::on_fast>(loop, "fast", this)},
          disarmed_early{
              make_timer<&TwoTimers::on_early>(loop, "early", this)} {
      fast.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
      disarmed_early.setup_periodic(loop.monotonic_now() + 6500us, 6500us);
    }
    void on_fast(const Context&) {}
    void on_early(const Context&) {}
    Timer<Loop> fast;
    Timer<Loop> disarmed_early;
  };
  SessionDirs s;
  const std::string path = s.dir + "/two_timers.tlog";
  {
    log::LogWriter writer{path, "two_timers", ReadBackLogOptions()};
    writer.start(ManifestOf<TwoTimers>(s.dir + "/unused.tlog"), kOrigin);
    std::uint64_t dispatch = 0;
    const MonotonicTime first = kOrigin + kLateRun + 1ms;
    writer.dispatch(Context{.kind = EventKind::TIMER,
                            .source_id = 0,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1},
                    {});
    writer.dispatch(Context{.kind = EventKind::TIMER,
                            .source_id = 1,
                            .dispatch_index = ++dispatch,
                            .event_time = first,
                            .now = first,
                            .sequence = 1},
                    {});
    writer.dispatch(Context{.kind = EventKind::DISARM_TIMER,
                            .source_id = 1,
                            .dispatch_index = dispatch,
                            .event_time = first,
                            .now = first},
                    {});
    for (int i = 2; i <= 10; ++i) {
      const MonotonicTime deadline =
          kOrigin + kLateRun + std::chrono::milliseconds{i};
      writer.dispatch(Context{.kind = EventKind::TIMER,
                              .source_id = 0,
                              .dispatch_index = ++dispatch,
                              .event_time = deadline,
                              .now = deadline,
                              .sequence = 1},
                      {});
    }
    FinishLog(writer, ++dispatch, kOrigin + kLateRun + 11ms + 500us);
  }
  RotateAt(path, {kOrigin + kLateRun + 5ms});
  std::filesystem::remove(log::LogSegmentPath(path, 0));
  CreateEmptyFile(log::CappedMarkerPath(path));

  const std::vector<std::int64_t> kept_firings = LogTimerFirings(path);
  ASSERT_EQ(kept_firings.size(), 6u);
  const InputReplayOptions opts{.allow_capped = true};
  const RecordedSession session{s.dir, "two_timers", opts};
  EXPECT_EQ(session.loop_end(), kOrigin + kLateRun + 11ms - Duration{1});

  SimulationEnvironment env;
  Loop loop{env,
            log::LogWriter{s.out + "/two_timers.tlog", "two_timers",
                           ReadBackLogOptions()},
            Loop::Options{.start = session.loop_start(),
                          .run_start = session.run_start()}};
  TwoTimers prog{loop};
  ::testing::internal::CaptureStderr();
  const InputReplayReport report = ReplayInputs(loop, env, session, opts);
  static_cast<void>(::testing::internal::GetCapturedStderr());
  EXPECT_FALSE(report.stopped_at_gap.has_value());
  std::vector<std::int64_t> fast_firings;
  {
    log::LogReader reader{s.out + "/two_timers.tlog"};
    log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind == static_cast<std::uint16_t>(EventKind::TIMER) &&
          record.header.source_id == 0) {
        fast_firings.push_back(record.header.event_time_ns);
      }
    }
  }
  EXPECT_EQ(fast_firings, kept_firings);
}

// REQ-OPS-14
TEST(InputReplay, MissingOrIncompleteRestartedWriterDoesNotRescueReader) {
  {
    SCOPED_TRACE("unconsumed IncompleteLogHeader prevents writer rescue");
    for (const bool gapped_reader : {false, true}) {
      SCOPED_TRACE(gapped_reader ? "gapped reader" : "capped reader");
      SessionDirs s;
      WriterLog(s.dir);
      ReaderLog(s.dir);
      if (gapped_reader) {
        MarkGap(s.dir + "/reader.tlog", kDrain + 5us);
      } else {
        CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
      }
      CreateEmptyFile(s.dir + "/writer.restart1.tlog");
      ::testing::internal::CaptureStderr();
      const RecordedSession session{s.dir};
      static_cast<void>(::testing::internal::GetCapturedStderr());
      if (gapped_reader) {
        EXPECT_TRUE(
            ReplayWatcher(session, s.out).report.stopped_at_gap.has_value());
      } else {
        EXPECT_THROW(ReplayWatcher(session, s.out), ReplayError);
      }
    }
  }
  {
    SCOPED_TRACE("manifest writer defect prevents rescue");
    const char* const node_jsons[] = {
        "{\"name\": \"writer\", \"log_paths\": "
        "[\"/s/writer.tlog\", \"/s/writer.restart1.tlog\"], "
        "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": true, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": false, \"log_gap\": false, \"gap_logs\": [], "
        "\"recorder_failed\": true, "
        "\"recorder_failed_logs\": [\"/s/writer.restart1.tlog\"]}",
        "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
        "\"log_capped\": false, \"log_gap\": true, "
        "\"gap_logs\": [\"/s/writer.restart1.tlog\"], "
        "\"recorder_failed\": false, \"recorder_failed_logs\": []}",
    };
    for (const char* node_json : node_jsons) {
      SCOPED_TRACE(node_json);
      SessionDirs s;
      WriterLog(s.dir);
      ReaderLog(s.dir);
      CreateEmptyFile(log::CappedMarkerPath(s.dir + "/reader.tlog"));
      WriteSingleNodeManifest(s.dir, s.dir + "/writer.tlog", node_json);
      EXPECT_THROW(ReplayWatcher(RecordedSession{s.dir}, s.out), ReplayError);
    }
  }
}

// REQ-OPS-14
TEST(InputReplay, InconsistentLogGapTrueWithEmptyGapLogsFailsClosed) {
  SessionDirs s;
  const std::string wpath = s.dir + "/writer.tlog";
  std::filesystem::resize_file(wpath, WriterLog(s.dir).back());
  WriteSingleNodeManifest(
      s.dir, wpath,
      "{\"name\": \"writer\", \"log_paths\": [\"/s/writer.tlog\"], "
      "\"log_capped\": false, \"log_gap\": true, \"gap_logs\": [], "
      "\"recorder_failed\": false, \"recorder_failed_logs\": []}");
  ExpectWatcherRefused(RecordedSession{s.dir}, s.out, {"log_gap"});
}

// REQ-OPS-14
TEST(InputReplay, WrongPayloadSizeRecordDoesNotCloseOpenStretch) {
  SessionDirs s;
  std::filesystem::resize_file(s.dir + "/writer.tlog", WriterLog(s.dir).back());
  const std::string rpath = s.dir + "/reader.tlog";
  {
    log::LogWriter writer{rpath, "reader", ReadBackLogOptions()};
    writer.start(ManifestOf<SensorWatcher>(s.dir + "/unused.tlog"), kOrigin);
    for (int i = 1; i <= 2; ++i) {
      WriteSensorReceipt(writer, static_cast<std::uint64_t>(i),
                         kDrain + std::chrono::microseconds{5 * i},
                         kOrigin + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
    }
    const std::byte bogus{0x42};
    writer.dispatch(Context{.kind = EventKind::MESSAGE,
                            .source_id = 0,
                            .dispatch_index = 3,
                            .event_time = kDrain,
                            .now = kDrain + 15us,
                            .publish_time = kOrigin + 3ms,
                            .sequence = 2},
                    std::span{&bogus, 1});
    FinishLog(writer, 4, kDrain + 20us);
  }
  const std::vector<std::uint64_t> roff = RecordOffsets(rpath);
  ASSERT_EQ(roff.size(), 4u);
  DamageRecord(rpath, roff[1]);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{s.dir};
  static_cast<void>(::testing::internal::GetCapturedStderr());
  const WatcherRun run = ReplayWatcher(session, s.out);
  ASSERT_TRUE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.report.stopped_at_gap->damage_offset, roff[1]);
}

// REQ-OPS-12
// REQ-OPS-14
TEST(InputReplay, TailOnlyDamageWarnsOnStderrNamingLogAndTailBytes) {
  constexpr std::uint64_t kTailBytes = 10;
  SessionDirs s;
  const std::vector<std::uint64_t> offsets = WriterLog(s.dir);
  ASSERT_EQ(offsets.size(), 9u);
  const std::string wpath = s.dir + "/writer.tlog";
  std::filesystem::resize_file(wpath, offsets[7] + kTailBytes);

  ::testing::internal::CaptureStderr();
  const RecordedSession session{s.dir};
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(stderr_text.find("warning:"), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(wpath), std::string::npos) << stderr_text;
  EXPECT_NE(stderr_text.find(std::to_string(kTailBytes) + " bytes"),
            std::string::npos)
      << stderr_text;

  const WatcherRun run = ReplayWatcher(session, s.out);
  EXPECT_FALSE(run.report.stopped_at_gap.has_value());
  EXPECT_EQ(run.readings, 3);
}

// REQ-OPS-14
TEST(InputReplay, ExtremeGapTimestampsStopAtInt64MinAndDetectInt64Max) {
  const auto append_gap = [](const std::string& path, std::int64_t start_ns,
                             std::int64_t now_ns) {
    log::RecordHeader header{};
    header.kind = static_cast<std::uint16_t>(EventKind::GAP);
    header.source_id = log::GAP_SOURCE_ID;
    header.dispatch_index = 1;
    header.event_time_ns = start_ns;
    header.now_ns = now_ns;
    log::GapRecord detail{};
    detail.cause = static_cast<std::uint16_t>(log::GapCause::POOL_FULL);
    detail.first_lost_ns = start_ns;
    detail.last_lost_ns = start_ns;
    detail.last_dispatch_index = 1;
    detail.records = 1;
    detail.bytes = sizeof(log::RecordHeader);
    const auto stored = log::SealRecord(
        header,
        std::span<const std::byte>{reinterpret_cast<const std::byte*>(&detail),
                                   sizeof(detail)});
    std::ofstream out{path, std::ios::binary | std::ios::app};
    ASSERT_TRUE(out.is_open());
    out.write(reinterpret_cast<const char*>(&header), sizeof(header));
    out.write(reinterpret_cast<const char*>(stored.data()),
              static_cast<std::streamsize>(stored.size()));
    ASSERT_TRUE(out.good());
  };

  {
    SCOPED_TRACE("GAP timestamp at INT64_MIN");
    SessionDirs s;
    WriterLog(s.dir);
    append_gap(s.dir + "/writer.tlog", std::numeric_limits<std::int64_t>::min(),
               (kOrigin + 6ms).nanos());
    const RecordedSession session{s.dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    EXPECT_EQ(sensor->first_gap, MonotonicTime::min());
    const WatcherRun run = ReplayWatcher(session, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::min());
    EXPECT_EQ(run.readings, 0);
  }
  {
    SCOPED_TRACE("GAP timestamp at INT64_MAX");
    SessionDirs s;
    const std::string wpath = s.dir + "/writer.tlog";
    const MonotonicTime near_max = MonotonicTime::max() - 10ms;
    {
      log::LogWriter writer{wpath, "writer", ReadBackLogOptions()};
      writer.start(ManifestOf<SensorWriter>(s.dir + "/unused.tlog"), near_max);
      for (int i = 1; i <= 2; ++i) {
        WriteTickAndSend(writer, static_cast<std::uint64_t>(i),
                         near_max + std::chrono::milliseconds{i},
                         static_cast<std::uint64_t>(i - 1), i);
      }
      writer.flush();
    }
    append_gap(wpath, std::numeric_limits<std::int64_t>::max(),
               std::numeric_limits<std::int64_t>::max());
    const RecordedSession session{s.dir};
    const RecordedTopic* sensor = session.find(kTopics.sensor);
    ASSERT_NE(sensor, nullptr);
    EXPECT_EQ(sensor->first_gap, MonotonicTime::max());
    const WatcherRun run = ReplayWatcher(session, s.out);
    ASSERT_TRUE(run.report.stopped_at_gap.has_value());
    EXPECT_EQ(run.report.stopped_at_gap->at, MonotonicTime::max());
    EXPECT_EQ(run.readings, 2);
  }
}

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
