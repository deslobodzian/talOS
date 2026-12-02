// RTMS across threads: one writer and four reader threads, each on its own
// mapping of one segment, spin on the ring until every reader has every
// message, with 5 s steady_clock deadlines that only bound a hang
// (docs/TESTING.md §6.3): the integration lane (docs/TESTING.md §2). The rest
// of RTMS's single-process tests are test.cc.

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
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

constexpr auto kTestTimeout = 5s;

}  // namespace

namespace {

void WriteThread(const std::string& path, int iterations,
                 const std::shared_future<void>& start_signal,
                 std::atomic<bool>& failed, std::atomic<bool>& writer_done) {
  try {
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        64,
        sequence_options(),
    };

    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;

    for (int sequence = 0; sequence < iterations && !failed.load();
         ++sequence) {
      const Message::TestMessage message{
          sequence,
          static_cast<float>(sequence),
      };

      const auto rtms_message = BytesOf(message);

      for (;;) {
        const WriteResult result = queue.write(rtms_message).result;

        if (result == WriteResult::SUCCESS) {
          break;
        }

        // In reliable sequence mode, retry until readers make room.
        if (result != WriteResult::BUFFER_FULL) {
          failed.store(true);
          writer_done.store(true);
          return;
        }

        if (std::chrono::steady_clock::now() >= deadline) {
          failed.store(true);
          writer_done.store(true);
          return;
        }

        std::this_thread::yield();
      }
    }
  } catch (...) {
    failed.store(true);
  }

  writer_done.store(true);
}

void ReadThread(const std::string& path, int iterations,
                std::latch& readers_ready,
                const std::shared_future<void>& start_signal,
                std::atomic<bool>& failed,
                const std::atomic<bool>& writer_done) {
  std::optional<std::size_t> reader_id;

  try {
    RTMSQueue queue{
        path,
        sizeof(Message::TestMessage),
        alignof(Message::TestMessage),
        kSchema,
        64,
        sequence_options(),
    };

    reader_id = queue.register_reader();

    if (!reader_id.has_value()) {
      failed.store(true);
      readers_ready.count_down();
      return;
    }

    // The writer cannot begin until every reader has a cursor.
    readers_ready.count_down();
    start_signal.wait();

    const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;

    int received_count = 0;

    while (received_count < iterations && !failed.load()) {
      Message::TestMessage received{};

      MessageInfo info{};
      const bool did_read =
          queue.read_next(*reader_id,
                          std::as_writable_bytes(std::span{&received, 1}),
                          info) == ReadResult::OK;

      if (did_read) {
        const int expected_sequence = received_count;

        if (received.id() != expected_sequence ||
            received.value() != static_cast<float>(expected_sequence)) {
          failed.store(true);
          break;
        }

        ++received_count;
        continue;
      }

      if (std::chrono::steady_clock::now() >= deadline) {
        failed.store(true);
        break;
      }

      // An unsuccessful read only means this reader is currently caught
      // up. The writer may publish another message afterward.
      if (writer_done.load() && received_count < iterations) {
        // Give the final writer release-store one more opportunity
        // to become visible before declaring failure.
        std::this_thread::yield();

        if (queue.read_next(*reader_id,
                            std::as_writable_bytes(std::span{&received, 1}),
                            info) != ReadResult::OK) {
          failed.store(true);
          break;
        }

        const int expected_sequence = received_count;

        if (received.id() != expected_sequence ||
            received.value() != static_cast<float>(expected_sequence)) {
          failed.store(true);
          break;
        }

        ++received_count;
        continue;
      }

      std::this_thread::yield();
    }

    if (received_count != iterations) {
      failed.store(true);
    }

    queue.release_reader(*reader_id);
  } catch (...) {
    // Ensure the main thread does not wait forever if construction or
    // reader registration throws before the latch is decremented.
    failed.store(true);

    if (!reader_id.has_value()) {
      readers_ready.count_down();
    }
  }
}

}  // namespace

TEST(MultiReader, EveryReaderReceivesEveryMessage) {
  const std::string path = make_test_path("multi_reader");

  constexpr int iterations = 640;
  constexpr int num_readers = 4;

  // Create the shared-memory object before launching attaching threads.
  // The owner remains alive for the entire test.
  //
  RTMSQueue owner{
      path,
      sizeof(Message::TestMessage),
      alignof(Message::TestMessage),
      kSchema,
      64,
      sequence_options(),
  };

  std::latch readers_ready{num_readers};

  std::promise<void> start_promise;
  std::shared_future<void> start_signal = start_promise.get_future().share();

  std::atomic<bool> failed{false};
  std::atomic<bool> writer_done{false};

  std::thread writer{
      WriteThread,           path, iterations, start_signal, std::ref(failed),
      std::ref(writer_done),
  };

  std::array<std::thread, num_readers> readers;

  for (auto& reader : readers) {
    reader = std::thread{
        ReadThread,
        path,
        iterations,
        std::ref(readers_ready),
        start_signal,
        std::ref(failed),
        std::cref(writer_done),
    };
  }

  // All reader slots must be ACTIVE before publication starts.
  readers_ready.wait();
  start_promise.set_value();

  writer.join();

  for (auto& reader : readers) {
    reader.join();
  }

  EXPECT_FALSE(failed.load());
}
