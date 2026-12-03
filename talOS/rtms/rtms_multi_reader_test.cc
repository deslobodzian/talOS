// RTMS DROP_NEWEST backpressure across separate shared-memory mappings:
// one writer thread and four reader threads, each on its own RTMSQueue mapping
// of one 16-slot segment, exchange 640 messages (40 ring wraps). Reader 0
// intentionally holds the tail until the writer hits WriteResult::BUFFER_FULL
// across separate mappings, proving DROP_NEWEST blocks rather than lapping a
// slow reader and resumes cleanly with zero drops, exact transport sequences,
// and exact publish timestamps once that reader drains. (ring_handoff_test
// covers OVERWRITE_OLDEST without wraps on one mapping; ring_lap_test covers
// slot reuse on one mapping for ThreadSanitizer.)
// 5 s steady_clock deadlines only bound a hang (docs/TESTING.md §6.3): the
// integration lane (docs/TESTING.md §2).

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <future>
#include <latch>
#include <optional>
#include <span>
#include <string>
#include <thread>

#include "talOS/rtms/rtms.h"
#include "talOS/rtms/rtms_test_support.h"
#include "talOS/rtms/test_message_generated.h"

namespace {

using namespace std::chrono_literals;
using talos::rtms_test::BytesOf;
using talos::rtms_test::kSchema;
using talos::rtms_test::make_test_path;
using talos::rtms_test::sequence_options;

constexpr std::size_t kSlots = 16;
constexpr int kIterations = 640;  // 40 wraps of the 16-slot ring
constexpr std::size_t kNumReaders = 4;
constexpr auto kTestTimeout = 5s;

std::int64_t PublishTimeNs(int sequence) {
  return (static_cast<std::int64_t>(sequence) + 1) * 1'000;
}

void WriteThread(const std::string& path,
                 const std::shared_future<void>& start_signal,
                 std::atomic<bool>& failed, std::atomic<bool>& writer_done,
                 std::atomic<bool>& saw_buffer_full,
                 std::atomic<int>& buffer_full_count, std::atomic<int>& written,
                 std::string& failure) {
  try {
    RTMSOptions options = sequence_options();
    options.publisher = true;
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        kSlots,
        options,
    };

    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;

    for (int sequence = 0;
         sequence < kIterations && !failed.load(std::memory_order_acquire);
         ++sequence) {
      const Message::TestMessage message{
          sequence,
          static_cast<float>(sequence),
      };
      const auto rtms_message = BytesOf(message);
      const std::int64_t publish_time = PublishTimeNs(sequence);

      for (;;) {
        const WriteStatus status = queue.write(rtms_message, publish_time);

        if (status.result == WriteResult::SUCCESS) {
          written.store(sequence + 1, std::memory_order_release);
          break;
        }

        // In reliable DROP_NEWEST mode, retry until the slowest reader on its
        // own mapping advances its cursor and frees a slot.
        if (status.result != WriteResult::BUFFER_FULL) {
          failure = std::format("message {}: unexpected write result {}",
                                sequence, static_cast<int>(status.result));
          failed.store(true, std::memory_order_release);
          writer_done.store(true, std::memory_order_release);
          return;
        }

        buffer_full_count.fetch_add(1, std::memory_order_relaxed);
        saw_buffer_full.store(true, std::memory_order_release);

        if (std::chrono::steady_clock::now() >= deadline) {
          failure = std::format("message {}: timed out waiting on BUFFER_FULL",
                                sequence);
          failed.store(true, std::memory_order_release);
          writer_done.store(true, std::memory_order_release);
          return;
        }

        std::this_thread::yield();
      }
    }
  } catch (const std::exception& e) {
    failure = std::string{"exception: "} + e.what();
    failed.store(true, std::memory_order_release);
  } catch (...) {
    failure = "unknown exception";
    failed.store(true, std::memory_order_release);
  }

  writer_done.store(true, std::memory_order_release);
}

void ReadThread(const std::string& path, bool hold_until_backpressure,
                std::latch& readers_ready,
                const std::shared_future<void>& start_signal,
                std::atomic<bool>& failed, const std::atomic<bool>& writer_done,
                const std::atomic<bool>& saw_buffer_full, int& received_out,
                std::string& failure) {
  std::optional<std::size_t> reader_id;

  try {
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        kSlots,
        sequence_options(),
    };

    reader_id = queue.register_reader();
    if (!reader_id.has_value()) {
      failure = "register_reader returned nullopt";
      failed.store(true, std::memory_order_release);
      readers_ready.count_down();
      return;
    }

    // The writer cannot begin until every reader has a cursor on its mapping.
    readers_ready.count_down();
    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;
    const auto timed_out = [&] {
      return std::chrono::steady_clock::now() >= deadline;
    };

    int received_count = 0;

    while (received_count < kIterations &&
           !failed.load(std::memory_order_acquire)) {
      if (hold_until_backpressure && received_count == 0 &&
          !saw_buffer_full.load(std::memory_order_acquire) &&
          !writer_done.load(std::memory_order_acquire)) {
        if (timed_out()) {
          failure = "timed out waiting for writer to hit BUFFER_FULL";
          failed.store(true, std::memory_order_release);
          break;
        }
        std::this_thread::yield();
        continue;
      }

      // Check writer completion before reading so a final publication released
      // before writer_done is always observable on this attempt.
      const bool final_read = writer_done.load(std::memory_order_acquire);

      Message::TestMessage received{};
      MessageInfo info{};
      const ReadResult result = queue.read_next(
          *reader_id, std::as_writable_bytes(std::span{&received, 1}), info);

      if (result == ReadResult::OK) {
        const auto expected_seq = static_cast<std::uint64_t>(received_count);
        const std::int64_t expected_time = PublishTimeNs(received_count);
        if (info.sequence != expected_seq || info.dropped != 0 ||
            info.publish_time_ns != expected_time ||
            received.id() != received_count ||
            received.value() != static_cast<float>(received_count)) {
          failure = std::format(
              "message {}: seq={}, dropped={}, publish_time_ns={} (expected "
              "{}), id={}, value={}",
              received_count, info.sequence, info.dropped, info.publish_time_ns,
              expected_time, received.id(), received.value());
          failed.store(true, std::memory_order_release);
          break;
        }
        ++received_count;
        continue;
      }

      if (result != ReadResult::EMPTY) {
        failure = std::format("message {}: unexpected read result {}",
                              received_count, static_cast<int>(result));
        failed.store(true, std::memory_order_release);
        break;
      }

      if (final_read) {
        failure = std::format("writer finished early at message {} of {}",
                              received_count, kIterations);
        failed.store(true, std::memory_order_release);
        break;
      }

      if (timed_out()) {
        failure =
            std::format("timed out waiting for message {}", received_count);
        failed.store(true, std::memory_order_release);
        break;
      }

      std::this_thread::yield();
    }

    received_out = received_count;
    queue.release_reader(*reader_id);
  } catch (const std::exception& e) {
    failure = std::string{"exception: "} + e.what();
    failed.store(true, std::memory_order_release);
    if (!reader_id.has_value()) readers_ready.count_down();
  } catch (...) {
    failure = "unknown exception";
    failed.store(true, std::memory_order_release);
    if (!reader_id.has_value()) readers_ready.count_down();
  }
}

}  // namespace

// REQ-CONTRACT-36: under DROP_NEWEST across separate shared-memory mappings,
// a slow reader holds back the writer with BUFFER_FULL instead of losing
// messages across ring wraps, and every reader receives every message intact
// with exact sequence, zero drops, and exact publish_time_ns.
TEST(MultiReader, DropNewestBackpressureDeliversEveryMessageAcrossMappings) {
  const std::string path = make_test_path("multi_reader");

  // Keeps the shared-memory object alive while every thread opens and closes
  // its own independent mapping.
  RTMSQueue owner{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      kSlots,
      sequence_options(),
  };

  std::latch readers_ready{static_cast<std::ptrdiff_t>(kNumReaders)};
  std::promise<void> start_promise;
  std::shared_future<void> start_signal = start_promise.get_future().share();

  std::atomic<bool> failed{false};
  std::atomic<bool> writer_done{false};
  std::atomic<bool> saw_buffer_full{false};
  std::atomic<int> buffer_full_count{0};
  std::atomic<int> written{0};
  std::string writer_failure;
  std::array<int, kNumReaders> received{};
  std::array<std::string, kNumReaders> reader_failures{};

  std::thread writer{
      WriteThread,
      std::cref(path),
      start_signal,
      std::ref(failed),
      std::ref(writer_done),
      std::ref(saw_buffer_full),
      std::ref(buffer_full_count),
      std::ref(written),
      std::ref(writer_failure),
  };

  std::array<std::thread, kNumReaders> readers;
  for (std::size_t r = 0; r < kNumReaders; ++r) {
    readers[r] = std::thread{
        ReadThread,
        std::cref(path),
        /*hold_until_backpressure=*/r == 0,
        std::ref(readers_ready),
        start_signal,
        std::ref(failed),
        std::cref(writer_done),
        std::cref(saw_buffer_full),
        std::ref(received[r]),
        std::ref(reader_failures[r]),
    };
  }

  // All reader slots must be ACTIVE before publication starts.
  readers_ready.wait();
  start_promise.set_value();

  writer.join();
  for (auto& reader : readers) reader.join();

  EXPECT_EQ(writer_failure, "");
  EXPECT_EQ(written.load(), kIterations);
  EXPECT_GT(buffer_full_count.load(), 0)
      << "DROP_NEWEST backpressure across separate mappings never triggered";
  for (std::size_t r = 0; r < kNumReaders; ++r) {
    SCOPED_TRACE(std::format("reader {}", r));
    EXPECT_EQ(reader_failures[r], "");
    EXPECT_EQ(received[r], kIterations);
  }
  EXPECT_FALSE(failed.load());
}
