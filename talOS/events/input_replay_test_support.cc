#include "talOS/events/input_replay_test_support.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/process/test_support.h"

namespace talos::event::input_replay_test {

using namespace std::chrono_literals;
using ::talos::testing::ThrowsContaining;
using ::talos::testing::WriteTextFile;
using testing::TestRobot;

const testing::Topics kTopics{"/input/sensor", "/input/setpoint",
                              "/consumer/command"};

SessionDirs::SessionDirs()
    : dir{root.file("session").string()}, out{root.file("out").string()} {
  std::filesystem::create_directories(dir);
  std::filesystem::create_directories(out);
}

log::LogWriterOptions ReadBackLogOptions() {
  return {.chunk_bytes = kManifestLogChunkBytes,
          .chunk_count = 1,
          .background = false,
          .sink_ops = {.durable_sync = [](int) { return 0; }}};
}

void CreateEmptyFile(const std::string& path) { WriteTextFile(path, ""); }

Producer::Producer(Loop& loop)
    : sensor_{make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor)},
      tick_{make_timer<&Producer::on_tick>(loop, "tick", this)} {
  tick_.setup_periodic(loop.monotonic_now() + 2ms, 2ms);
}

void Producer::on_tick(const Context&) {
  ++count_;
  sensor_.send(EventsTest::SensorMessage{count_,
                                         0.25F * static_cast<float>(count_),
                                         0.05F * static_cast<float>(count_)});
}

Observer::Observer(Loop& loop) {
  watch<EventsTest::SensorMessage, &Observer::on_sensor>(loop, kTopics.sensor,
                                                         this);
  watch<EventsTest::SetpointMessage, &Observer::on_setpoint>(
      loop, kTopics.setpoint, this);
}

void Observer::on_sensor(const Context&, const EventsTest::SensorMessage&) {}
void Observer::on_setpoint(const Context&, const EventsTest::SetpointMessage&) {
}

SetpointWatcher::SetpointWatcher(Loop& loop) {
  watch<EventsTest::SetpointMessage, &SetpointWatcher::on_setpoint>(
      loop, kTopics.setpoint, this);
}

void SetpointWatcher::on_setpoint(const Context&,
                                  const EventsTest::SetpointMessage&) {}

Ticker::Ticker(Loop& loop)
    : tick_{make_timer<&Ticker::on_tick>(loop, "tick", this)} {
  tick_.setup_periodic(loop.monotonic_now() + 1ms, 1ms);
}

void Ticker::on_tick(const Context&) {}

SensorWatcher::SensorWatcher(Loop& loop) {
  watch<EventsTest::SensorMessage, &SensorWatcher::on_sensor>(
      loop, kTopics.sensor, this);
}

void SensorWatcher::on_sensor(const Context&,
                              const EventsTest::SensorMessage&) {
  ++readings;
}

SensorWriter::SensorWriter(Loop& loop) {
  make_sender<EventsTest::SensorMessage>(loop, kTopics.sensor);
  loop.register_timer("tick", Thunk{});
}

SensorWatcherWithTimer::SensorWatcherWithTimer(Loop& loop) {
  watch<EventsTest::SensorMessage, &SensorWatcherWithTimer::on_sensor>(
      loop, kTopics.sensor, this);
  loop.register_timer("tick", Thunk{});
}

void SensorWatcherWithTimer::on_sensor(const Context&,
                                       const EventsTest::SensorMessage&) {}

SlowTicker::SlowTicker(Loop& loop, std::optional<Duration> rearm)
    : tick_{make_timer<&SlowTicker::on_tick>(loop, "tick", this)},
      rearm_{rearm} {
  loop.set_prompt(watch<EventsTest::SensorMessage, &SlowTicker::on_sensor>(
      loop, kTopics.sensor, this));
  tick_.setup_periodic(loop.monotonic_now() + 20ms, 1ms);
}

void SlowTicker::on_tick(const Context&) {}

void SlowTicker::on_sensor(const Context& context,
                           const EventsTest::SensorMessage&) {
  if (rearm_) tick_.setup_periodic(context.now + *rearm_, 1ms);
  rearm_.reset();
}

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

Replayed ReplayConsumer(const RecordedSession& session,
                        const std::string& log_path,
                        const InputReplayOptions& opts) {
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
                           const InputReplayOptions& opts) {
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

WatcherRun ReplayWatcher(const RecordedSession& session, const std::string& out,
                         const InputReplayOptions& opts) {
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
                          const InputReplayOptions& opts) {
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
                               const InputReplayOptions& opts) {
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
                         const InputReplayOptions& opts) {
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

void WriteSensorReceipt(log::LogWriter& writer, std::uint64_t dispatch_index,
                        MonotonicTime now, MonotonicTime publish_time,
                        std::uint64_t seq, int value, MonotonicTime event_time,
                        std::uint16_t source_id) {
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
                      std::uint32_t status) {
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

std::uint64_t DamageRecord(const std::string& path, std::uint64_t offset) {
  std::uint32_t format_version = 0;
  std::size_t target = std::numeric_limits<std::size_t>::max();
  {
    log::LogReader reader{path};
    format_version = reader.format_version();
    if (format_version >= log::FORMAT_VERSION) {
      log::LogReader::Record record;
      std::size_t idx = 0;
      while (reader.next(record)) {
        if (record.offset == offset) {
          target = idx;
          break;
        }
        ++idx;
      }
    }
  }
  if (format_version >= log::FORMAT_VERSION) {
    EXPECT_NE(target, std::numeric_limits<std::size_t>::max())
        << "DamageRecord: offset " << offset << " not found in " << path;
    if (target == std::numeric_limits<std::size_t>::max()) return 0;
    const std::vector<std::uint64_t> damaged =
        DamageRecordsByIndex(path, {target});
    return damaged.empty() ? 0 : damaged.front();
  }

  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const auto at = static_cast<std::streamoff>(
      offset + offsetof(log::RecordHeader, dispatch_index));
  char byte = 0;
  file.seekg(at);
  file.read(&byte, 1);
  byte = static_cast<char>(byte ^ 1);
  file.seekp(at);
  file.write(&byte, 1);
  return offset;
}

std::vector<std::uint64_t> DamageRecordsByIndex(
    const std::string& path, std::initializer_list<std::size_t> indices) {
  struct StoredRec {
    log::RecordHeader header;
    std::vector<std::byte> stored;
  };
  std::vector<StoredRec> records;
  {
    log::LogReader reader{path};
    log::LogReader::Record record;
    while (reader.next(record)) {
      records.push_back(
          {record.header,
           std::vector<std::byte>(
               record.payload.begin(),
               record.payload.begin() +
                   static_cast<std::ptrdiff_t>(record.header.stored_bytes))});
    }
  }
  std::vector<char> bytes;
  {
    std::ifstream in{path, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in},
                 std::istreambuf_iterator<char>{});
  }
  log::FileHeader fh{};
  EXPECT_GE(bytes.size(), sizeof(fh));
  if (bytes.size() < sizeof(fh)) return {};
  std::memcpy(&fh, bytes.data(), sizeof(fh));
  const std::size_t prefix_bytes =
      std::size_t{fh.header_bytes} +
      std::size_t{fh.manifest_count} * sizeof(log::ManifestEntry) +
      static_cast<std::size_t>(fh.schema_bytes);
  EXPECT_LE(prefix_bytes, bytes.size());

  std::vector<std::size_t> sorted(indices.begin(), indices.end());
  std::sort(sorted.begin(), sorted.end());
  sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());

  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
  std::uint64_t cursor = prefix_bytes;
  log::BlockEncoder encoder;
  std::vector<std::byte> block;
  const auto emit_range = [&](std::size_t first, std::size_t last,
                              bool corrupt) -> std::uint64_t {
    if (first >= last) return cursor;
    std::vector<log::PackedRecordRef> refs;
    refs.reserve(last - first);
    for (std::size_t i = first; i < last; ++i) {
      refs.push_back({records[i].header, records[i].stored});
    }
    EXPECT_TRUE(encoder.Encode(refs, block));
    if (corrupt && block.size() > sizeof(log::BlockHeader)) {
      block[sizeof(log::BlockHeader)] ^= std::byte{1};
    }
    const std::uint64_t start_offset = cursor;
    out.write(reinterpret_cast<const char*>(block.data()),
              static_cast<std::streamsize>(block.size()));
    cursor += block.size();
    return start_offset;
  };

  std::vector<std::uint64_t> damaged_offsets;
  std::size_t pos = 0;
  for (const std::size_t idx : sorted) {
    EXPECT_LT(idx, records.size());
    if (idx >= records.size()) continue;
    emit_range(pos, idx, false);
    damaged_offsets.push_back(emit_range(idx, idx + 1, true));
    pos = idx + 1;
  }
  emit_range(pos, records.size(), false);
  return damaged_offsets;
}

void TruncateToRecords(const std::string& path, std::size_t keep_count,
                       std::size_t extra_tail_bytes) {
  struct StoredRec {
    log::RecordHeader header;
    std::vector<std::byte> stored;
    std::uint64_t offset;
  };
  std::uint32_t format_version = 0;
  std::vector<StoredRec> records;
  {
    log::LogReader reader{path};
    format_version = reader.format_version();
    log::LogReader::Record record;
    while (reader.next(record)) {
      records.push_back(
          {record.header,
           std::vector<std::byte>(
               record.payload.begin(),
               record.payload.begin() +
                   static_cast<std::ptrdiff_t>(record.header.stored_bytes)),
           record.offset});
    }
  }
  std::vector<char> bytes;
  {
    std::ifstream in{path, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in},
                 std::istreambuf_iterator<char>{});
  }
  log::FileHeader fh{};
  ASSERT_GE(bytes.size(), sizeof(fh));
  std::memcpy(&fh, bytes.data(), sizeof(fh));
  const std::size_t prefix_bytes =
      std::size_t{fh.header_bytes} +
      std::size_t{fh.manifest_count} * sizeof(log::ManifestEntry) +
      static_cast<std::size_t>(fh.schema_bytes);
  ASSERT_LE(prefix_bytes, bytes.size());

  if (format_version < log::FORMAT_VERSION) {
    const std::uint64_t cut =
        keep_count < records.size() ? records[keep_count].offset : bytes.size();
    std::filesystem::resize_file(path, cut + extra_tail_bytes);
    return;
  }

  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
  log::BlockEncoder encoder;
  std::vector<std::byte> block;
  const std::size_t kept = std::min(keep_count, records.size());
  if (kept > 0) {
    std::vector<log::PackedRecordRef> refs;
    refs.reserve(kept);
    for (std::size_t i = 0; i < kept; ++i) {
      refs.push_back({records[i].header, records[i].stored});
    }
    ASSERT_TRUE(encoder.Encode(refs, block));
    out.write(reinterpret_cast<const char*>(block.data()),
              static_cast<std::streamsize>(block.size()));
  }
  if (extra_tail_bytes > 0) {
    std::vector<std::byte> tail(extra_tail_bytes, std::byte{0xAB});
    if (kept < records.size()) {
      const log::PackedRecordRef next_ref{records[kept].header,
                                          records[kept].stored};
      if (encoder.Encode(std::span<const log::PackedRecordRef>{&next_ref, 1},
                         block) &&
          block.size() > extra_tail_bytes) {
        tail.assign(block.begin(), block.begin() + static_cast<std::ptrdiff_t>(
                                                       extra_tail_bytes));
      }
    }
    out.write(reinterpret_cast<const char*>(tail.data()),
              static_cast<std::streamsize>(tail.size()));
  }
}

void ZeroFileHeader(const std::string& path) {
  std::fstream file{path, std::ios::binary | std::ios::in | std::ios::out};
  const std::array<char, sizeof(log::FileHeader::magic)> zeros{};
  file.write(zeros.data(), zeros.size());
}

void RotateAt(const std::string& path, const std::vector<MonotonicTime>& cuts) {
  struct StoredRec {
    log::RecordHeader header;
    std::vector<std::byte> stored;
    std::uint64_t offset;
  };
  std::uint32_t format_version = 0;
  std::vector<StoredRec> records;
  std::vector<std::size_t> cut_indices;
  std::vector<std::uint64_t> ends;
  {
    log::LogReader reader{path};
    format_version = reader.format_version();
    log::LogReader::Record record;
    while (reader.next(record)) {
      while (cut_indices.size() < cuts.size() &&
             record.header.now_ns >= cuts[cut_indices.size()].nanos()) {
        cut_indices.push_back(records.size());
        ends.push_back(record.offset);
      }
      if (format_version >= log::FORMAT_VERSION) {
        records.push_back(
            {record.header,
             std::vector<std::byte>(
                 record.payload.begin(),
                 record.payload.begin() +
                     static_cast<std::ptrdiff_t>(record.header.stored_bytes)),
             record.offset});
      }
    }
  }
  ASSERT_EQ(cut_indices.size(), cuts.size()) << path << " ends before a cut";
  std::vector<char> bytes;
  {
    std::ifstream in{path, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in},
                 std::istreambuf_iterator<char>{});
  }
  if (format_version >= log::FORMAT_VERSION) {
    log::FileHeader fh{};
    ASSERT_GE(bytes.size(), sizeof(fh));
    std::memcpy(&fh, bytes.data(), sizeof(fh));
    const std::size_t prefix_bytes =
        std::size_t{fh.header_bytes} +
        std::size_t{fh.manifest_count} * sizeof(log::ManifestEntry) +
        static_cast<std::size_t>(fh.schema_bytes);
    ASSERT_LE(prefix_bytes, bytes.size());
    log::BlockEncoder encoder;
    std::vector<std::byte> block;
    const auto write_seg = [&](const std::string& to, std::size_t first,
                               std::size_t last) {
      ASSERT_GT(last, first) << "segment would be empty";
      std::ofstream out{to, std::ios::binary | std::ios::trunc};
      out.write(bytes.data(), static_cast<std::streamsize>(prefix_bytes));
      std::vector<log::PackedRecordRef> refs;
      refs.reserve(last - first);
      for (std::size_t i = first; i < last; ++i) {
        refs.push_back({records[i].header, records[i].stored});
      }
      ASSERT_TRUE(encoder.Encode(refs, block));
      out.write(reinterpret_cast<const char*>(block.data()),
                static_cast<std::streamsize>(block.size()));
    };
    std::size_t from = 0;
    for (std::size_t k = 0; k < cut_indices.size(); ++k) {
      ASSERT_GT(cut_indices[k], from) << "segment " << k << " would be empty";
      write_seg(log::LogSegmentPath(path, k), from, cut_indices[k]);
      from = cut_indices[k];
    }
    ASSERT_LT(from, records.size());
    write_seg(path, from, records.size());
    return;
  }

  const std::uint64_t prefix = RecordOffsets(path).front();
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

void RecordSlowTicker(const std::string& dir, MonotonicTime exit,
                      std::optional<Duration> rearm, Duration late) {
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

std::optional<std::string> ReplaySlowTicker(const std::string& dir,
                                            const std::string& out,
                                            std::optional<Duration> rearm) {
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

}  // namespace talos::event::input_replay_test
