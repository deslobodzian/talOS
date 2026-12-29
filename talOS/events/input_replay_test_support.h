#pragma once

// Shared test fixtures, stub programs, and log builders for the input replay
// test targets (input_replay_test, input_replay_gaps_test,
// input_replay_rotation_test, and input_replay_drain_test).

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/handles.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/events/time.h"
#include "talOS/process/test_support.h"

namespace talos::event::input_replay_test {

using Loop = SimulatedEventLoop<log::LogWriter>;

inline constexpr MonotonicTime kOrigin =
    MonotonicTime::from_nanos(7'000'000'000);
inline constexpr int kSessionMs = 60;
inline constexpr float kGain = 2.5F;
inline constexpr Duration kLateRun = std::chrono::milliseconds{5};
inline constexpr MonotonicTime kDrain = kOrigin + std::chrono::milliseconds{10};
inline constexpr std::size_t kManifestLogChunkBytes = 4096;

extern const testing::Topics kTopics;

// Isolated session + output directory pair backed by a self-cleaning temp dir.
struct SessionDirs {
  ::talos::testing::ScopedTempDir root;
  std::string dir;
  std::string out;

  SessionDirs();
};

log::LogWriterOptions ReadBackLogOptions();
void CreateEmptyFile(const std::string& path);

class Producer {
 public:
  explicit Producer(Loop& loop);

 private:
  void on_tick(const Context&);

  Sender<Loop, EventsTest::SensorMessage> sensor_;
  Timer<Loop> tick_;
  int count_{0};
};

class Observer {
 public:
  explicit Observer(Loop& loop);

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&);
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&);
};

class SetpointWatcher {
 public:
  explicit SetpointWatcher(Loop& loop);

 private:
  void on_setpoint(const Context&, const EventsTest::SetpointMessage&);
};

class Ticker {
 public:
  explicit Ticker(Loop& loop);

 private:
  void on_tick(const Context&);

  Timer<Loop> tick_;
};

class SensorWatcher {
 public:
  explicit SensorWatcher(Loop& loop);

  int readings{0};

 private:
  void on_sensor(const Context&, const EventsTest::SensorMessage&);
};

struct SensorWriter {
  explicit SensorWriter(Loop& loop);
};

struct SensorWatcherWithTimer {
  explicit SensorWatcherWithTimer(Loop& loop);
  void on_sensor(const Context&, const EventsTest::SensorMessage&);
};

class SlowTicker {
 public:
  explicit SlowTicker(Loop& loop, std::optional<Duration> rearm = {});

 private:
  void on_tick(const Context&);
  void on_sensor(const Context& context, const EventsTest::SensorMessage&);

  Timer<Loop> tick_;
  std::optional<Duration> rearm_;
};

struct Sent {
  std::int64_t now_ns;
  std::vector<std::byte> payload;
  bool operator==(const Sent&) const = default;
};

struct Replayed {
  std::vector<float> efforts;
  InputReplayReport report;
};

struct WatcherRun {
  InputReplayReport report;
  int readings{0};
};

using Receipt =
    std::tuple<std::int64_t, std::int64_t, std::int64_t, std::uint64_t>;

std::vector<Sent> Sends(const std::string& log_path);

std::vector<float> RecordSession(const std::string& session_dir,
                                 const std::string& live_log);

Replayed ReplayConsumer(const RecordedSession& session,
                        const std::string& log_path,
                        const InputReplayOptions& opts = {});

void ExpectConsumerRefused(const RecordedSession& session,
                           const std::string& out,
                           std::initializer_list<std::string_view> substrings,
                           const InputReplayOptions& opts = {});

InputReplayReport ReplaySetpointWatcher(const RecordedSession& session,
                                        const std::string& out);

WatcherRun ReplayWatcher(const RecordedSession& session, const std::string& out,
                         const InputReplayOptions& opts = {});

void ExpectWatcherRefused(const RecordedSession& session,
                          const std::string& out,
                          std::initializer_list<std::string_view> substrings,
                          const InputReplayOptions& opts = {});

InputReplayReport ReplayTicker(const RecordedSession& session,
                               const std::string& out,
                               const InputReplayOptions& opts = {});

void ExpectTickerRefused(const RecordedSession& session, const std::string& out,
                         std::initializer_list<std::string_view> substrings,
                         const InputReplayOptions& opts = {});

template <typename Program>
Manifest ManifestOf(const std::string& unused) {
  SimulationEnvironment environment;
  Loop loop{environment,
            log::LogWriter{
                unused, "manifest",
                log::LogWriterOptions{.chunk_bytes = kManifestLogChunkBytes,
                                      .chunk_count = 1}}};
  Program program{loop};
  return loop.manifest();
}

void WriteSensorReceipt(log::LogWriter& writer, std::uint64_t dispatch_index,
                        MonotonicTime now, MonotonicTime publish_time,
                        std::uint64_t seq, int value,
                        MonotonicTime event_time = kDrain,
                        std::uint16_t source_id = 0);

void WriteTickAndSend(log::LogWriter& writer, std::uint64_t dispatch_index,
                      MonotonicTime at, std::uint64_t seq, int value,
                      std::uint32_t status = 0);

void FinishLog(log::LogWriter& writer, std::uint64_t dispatch_index,
               MonotonicTime at);

std::vector<std::uint64_t> RecordOffsets(const std::string& path);
// Corrupts the record at `offset` (isolating it in its own block on v9) and
// returns the file byte offset of the damaged record/block.
std::uint64_t DamageRecord(const std::string& path, std::uint64_t offset);
// Corrupts multiple records by 0-based index in one rewrite (preserving
// surrounding records intact) and returns the file byte offset of each
// damaged record/block.
std::vector<std::uint64_t> DamageRecordsByIndex(
    const std::string& path, std::initializer_list<std::size_t> indices);
// Keeps only the first `keep_count` records of `path` (dropping the rest),
// optionally appending `extra_tail_bytes` of truncated partial-block bytes.
void TruncateToRecords(const std::string& path, std::size_t keep_count,
                       std::size_t extra_tail_bytes = 0);
void ZeroFileHeader(const std::string& path);
void RotateAt(const std::string& path, const std::vector<MonotonicTime>& cuts);
log::LogGap MarkGap(const std::string& path, MonotonicTime at);
std::size_t TicksBefore(MonotonicTime at);

void RecordLateConsumer(const std::string& session_dir);
std::vector<std::uint64_t> ReaderLog(const std::string& dir);
std::vector<std::uint64_t> WriterLog(const std::string& dir);
void WriteManifest(const std::string& dir, const std::string& observer);
void WriteSingleNodeManifest(const std::string& dir,
                             const std::string& log_for_id,
                             const std::string& node_json);

std::vector<std::int64_t> TimerFirings(const std::string& path);
std::vector<std::int64_t> LogTimerFirings(const std::string& path);
void RecordLateTicker(const std::string& dir);

void RecordSlowTicker(const std::string& dir, MonotonicTime exit,
                      std::optional<Duration> rearm = {},
                      Duration late = kLateRun);
std::optional<std::string> ReplaySlowTicker(const std::string& dir,
                                            const std::string& out,
                                            std::optional<Duration> rearm = {});
std::vector<Receipt> Receipts(const std::string& path);

}  // namespace talos::event::input_replay_test
