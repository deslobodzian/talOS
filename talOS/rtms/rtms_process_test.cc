// Real-process and multi-thread RTMS tests (forked children for crashed-writer,
// dead-reader, process-identity, descriptor-limit, and 32-reader fan-out cases,
// and the concurrent publisher-thread wake race): the integration lane,
// kept out of fast-lane //talOS/rtms:rtms_test.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <random>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "talOS/rtms/process_liveness.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/rtms_test_support.h"
#include "talOS/rtms/test_message_generated.h"
#include "talOS/rtms/wake.h"

namespace {

using talos::rtms_test::BytesOf;
using talos::rtms_test::kSchema;
using talos::rtms_test::make_test_path;
using talos::rtms_test::sequence_options;

// Never blocks the writer; read_next() reports laps via MessageInfo::dropped
// instead of the reader silently missing them.
RTMSOptions overwrite_sequence_options() {
  return RTMSOptions{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
  };
}

RTMSOptions publisher_options() {
  RTMSOptions options = sequence_options();
  options.publisher = true;
  return options;
}

// Runs `body` in a child process that then dies by SIGKILL, with whatever it
// opened still held: the way a crashed node leaves shared memory.
template <class Body>
void RunInChildThenKill(Body body) {
  int ready[2];
  ASSERT_EQ(::pipe(ready), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(ready[0]);
    body();
    const char done = 1;
    (void)!::write(ready[1], &done, 1);
    for (;;) ::pause();
  }
  ::close(ready[1]);
  char done = 0;
  ASSERT_EQ(::read(ready[0], &done, 1), 1)
      << "the child failed before signalling";
  ::close(ready[0]);
  ASSERT_EQ(::kill(child, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
}

Message::TestMessage ReadOne(RTMSQueue& queue, std::size_t reader) {
  Message::TestMessage received{};
  MessageInfo info{};
  EXPECT_EQ(
      queue.read_next(
          reader, {reinterpret_cast<std::byte*>(&received), sizeof(received)},
          info),
      ReadResult::OK);
  return received;
}

// Bounds a hang only; never the assertion.
constexpr int kWakeHangBoundMs = 10'000;
// The lost-wake race: how long the writer busy-waits for the reader before
// yielding (so one core still makes progress), and the spread of the
// reader's delay between a read and its next attempt.
constexpr std::uint32_t kSpinsBeforeYield = 1U << 16;
constexpr std::uint32_t kMaxJitterSpins = 1024;

// poll(2) on the receiver's fd: 1 when readable, 0 when not within `ms`, -1
// on an error or an fd that turned ready without being readable.
int WakeReadable(const talos::WakeReceiver& receiver, int ms) {
  pollfd entry{.fd = receiver.fd(), .events = POLLIN, .revents = 0};
  const int ready = ::poll(&entry, 1, ms);
  if (ready != 1) return ready;
  return (entry.revents & POLLIN) != 0 ? 1 : -1;
}

RTMSQueue WakeQueue(const std::string& path, RTMSOptions options) {
  return RTMSQueue{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   16,
                   options};
}

std::size_t RegisterReader(RTMSQueue& queue) {
  const auto reader = queue.register_reader();
  EXPECT_TRUE(reader.has_value()) << "no free reader slot";
  return reader.value_or(0);
}

// The reader count REQ-CONTRACT-36 states, written out rather than taken
// from MAX_READERS so that a smaller table fails here.
constexpr std::size_t kRequiredReaders = 32;

// One reader process of the full-table test: claims a slot, arms it on its
// own receiver, reports that on `armed_fd`, waits for the parent to close
// `go_fd` (every reader armed), sleeps until a publication wakes it, then
// reads `burst` messages in order with none dropped, sleeping again whenever
// it catches up. Returns 0, or the step that failed.
//
// The hang bound starts at the go, not at the arm: the first publication
// follows the last of 32 forks, which under a sanitizer on a slow host
// (about 375 ms each) can come after an early reader's bound would have run
// out. Waiting for the go first loses no wake: the receiver's fd is a
// datagram socket, readable while a notification is queued (wake.h, fd()),
// so a notification that arrived before the wait still shows.
int ReadBurstOnceWoken(const std::string& path, std::size_t slots, int burst,
                       int armed_fd, int go_fd) {
  try {
    RTMSQueue queue{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    slots,
                    overwrite_sequence_options()};
    const auto reader = queue.register_reader();
    if (!reader) return 1;
    talos::WakeReceiver receiver;
    queue.set_reader_wake(*reader, receiver.id());
    if (!queue.arm_wake(*reader)) return 2;
    const char armed = 1;
    if (::write(armed_fd, &armed, 1) != 1) return 3;
    // End of file once the parent closes its end; a byte is never written.
    char go = 0;
    ssize_t got = 0;
    do {
      got = ::read(go_fd, &go, 1);
    } while (got < 0 && errno == EINTR);
    if (got != 0) return 9;
    if (WakeReadable(receiver, kWakeHangBoundMs) != 1) return 4;
    receiver.drain();
    for (int expected = 0; expected < burst;) {
      Message::TestMessage received{};
      MessageInfo info{};
      const ReadResult result = queue.read_next(
          *reader, std::as_writable_bytes(std::span{&received, 1}), info);
      if (result == ReadResult::OK) {
        if (received.id() != expected || info.dropped != 0) return 5;
        ++expected;
      } else if (result != ReadResult::EMPTY) {
        return 6;
      } else if (queue.arm_wake(*reader)) {
        if (WakeReadable(receiver, kWakeHangBoundMs) != 1) return 7;
        receiver.drain();
      }
    }
    return 0;
  } catch (...) {
    return 8;
  }
}

}  // namespace

// REQ-CONTRACT-36, REQ-SAFE-31
TEST(WriterOwnership, ReclaimsCrashedWriterWithoutLosingReaders) {
  const auto path = make_test_path("crash_writer");
  // A sequence reader: one that keeps every message, as a node's callback
  // subscription does.
  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    64,
                    {.read_mode = ReadMode::SEQUENCE, .session_owner = true}};
  const auto reader = session.register_reader();
  if (!reader.has_value()) {
    FAIL() << "Expected a registered reader";
  }
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    RTMSQueue writer{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     64,
                     {.publisher = true}};
    writer.write(BytesOf(Message::TestMessage{1, 1.0F}));
    ::_exit(0);  // Skip destruction, like a crash.
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0);
  ASSERT_EQ(session.writer_sequence(), 1u);
  RTMSQueue restarted{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      64,
                      {.publisher = true}};
  const auto late = session.register_reader();
  ASSERT_TRUE(late.has_value());
  EXPECT_EQ(restarted.write(BytesOf(Message::TestMessage{2, 2.0F})),
            WriteResult::SUCCESS);
  EXPECT_EQ(session.writer_sequence(), 2u);
  // The kept reader reads what the crashed writer published, then what the
  // restarted one did, losing nothing; one registered after the crash
  // reads only what was published after it registered.
  Message::TestMessage received{};
  MessageInfo info{};
  const auto read = [&](std::size_t id) {
    return session.read_next(
        id, std::as_writable_bytes(std::span{&received, 1}), info);
  };
  for (const std::int32_t id : {1, 2}) {
    SCOPED_TRACE(id);
    ASSERT_EQ(read(*reader), ReadResult::OK);
    EXPECT_EQ(received.id(), id);
    EXPECT_EQ(info.dropped, 0u);
  }
  EXPECT_EQ(read(*reader), ReadResult::EMPTY);
  ASSERT_EQ(read(*late), ReadResult::OK);
  EXPECT_EQ(received.id(), 2);
  EXPECT_EQ(read(*late), ReadResult::EMPTY);
  session.release_reader(*late);
  session.release_reader(*reader);
}

// The last holder of a standalone segment can be killed between marking it
// closing and unlinking it. The next queue to open the name then unlinks it
// itself and starts a fresh segment, rather than every open failing.
TEST(RTMSLifetime, ASegmentLeftClosingByAKilledHolderIsReclaimed) {
  const std::string path = make_test_path("left_closing");
  ::shm_unlink(ShmObjectName(path).c_str());
  RunInChildThenKill([&path] {
    // Leaked on purpose: the child dies inside its last close.
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                16,
                                publisher_options()};
    if (queue->write(BytesOf({1, 1.0F})) != WriteResult::SUCCESS) ::_exit(1);
    SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
    static_cast<RTMSHeader*>(mapping.ptr())
        ->lifetime.store(kLifetimeClosing, std::memory_order_release);
  });
  RTMSQueue reopened{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     16,
                     sequence_options()};
  // A fresh segment, not the abandoned one holding the child's message.
  EXPECT_EQ(reopened.writer_sequence(), 0u);
}

// A subscriber killed while holding its reader slot would hold a reliable
// (drop-newest) writer back forever.
TEST(RTMSDeadReader, AKilledReaderNoLongerHoldsADropNewestWriterBack) {
  const std::string path = make_test_path("dead_reader");
  ::shm_unlink(ShmObjectName(path).c_str());
  constexpr std::size_t kSlots = 4;
  RTMSQueue publisher{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      kSlots,
                      publisher_options()};
  RunInChildThenKill([&path] {
    // Leaked on purpose: the child dies holding the slot.
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                kSlots,
                                sequence_options()};
    if (!queue->register_reader()) ::_exit(1);
  });
  // With the dead reader at sequence 0 the writer may fill the ring and no
  // further; its slot is then freed and writing continues.
  for (int i = 0; i < 3 * static_cast<int>(kSlots); ++i) {
    EXPECT_EQ(publisher.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS) << i;
  }
}

// A table filled by a reader that was killed (every one of the MAX_READERS
// slots) does not lock the topic: the next claim frees the dead slots.
// REQ-CONTRACT-36
TEST(RTMSDeadReader, SlotsOfKilledReadersAreReclaimedWhenNoneAreFree) {
  const std::string path = make_test_path("dead_slots");
  ::shm_unlink(ShmObjectName(path).c_str());
  RTMSQueue publisher{path,
                      sizeof(Message::TestMessage),
                      alignof(Message::TestMessage),
                      kSchema,
                      16,
                      publisher_options()};
  RunInChildThenKill([&path] {
    auto* queue = new RTMSQueue{path,
                                sizeof(Message::TestMessage),
                                alignof(Message::TestMessage),
                                kSchema,
                                16,
                                overwrite_sequence_options()};
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      if (!queue->register_reader()) ::_exit(1);
    }
  });
  const auto reader = publisher.register_reader();
  if (!reader.has_value()) {
    FAIL() << "Expected registered reader";
  }
  const auto& reader_id = reader.value();
  ASSERT_EQ(publisher.write(BytesOf({9, 9.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(ReadOne(publisher, reader_id).id(), 9);
  // A live reader is never reclaimed.
  EXPECT_EQ(publisher.reclaim_dead_readers(), 0u);
  publisher.release_reader(reader_id);
}

// A pid alone does not identify a process. A node killed mid-session can have
// its pid reused by the time it restarts (macOS wraps at 99,999), and a child
// that exited stays a zombie until it is reaped; neither may keep the topic's
// writer claim or a reader slot.
// REQ-CONTRACT-21
TEST(RTMSProcessIdentity, NeitherAReusedPidNorAZombieKeepsAClaim) {
  const std::string path = make_test_path("identity");
  RTMSQueue session{path,
                    sizeof(Message::TestMessage),
                    alignof(Message::TestMessage),
                    kSchema,
                    16,
                    {.session_owner = true}};
  SharedMemoryPtr mapping{path, sizeof(RTMSHeader)};
  auto* header = static_cast<RTMSHeader*>(mapping.ptr());
  ASSERT_NE(header, nullptr);

  std::uint64_t live = 0;
  {
    RTMSQueue writer{path,
                     sizeof(Message::TestMessage),
                     alignof(Message::TestMessage),
                     kSchema,
                     16,
                     publisher_options()};
    live = header->writer.owner_pid.load();
  }
  ASSERT_EQ(live & ((1ULL << kProcessPidBits) - 1),
            static_cast<std::uint64_t>(::getpid()));
  ASSERT_NE((live >> kProcessPidBits) & kProcessStartMask, 0u)
      << "no process start time recorded";
  // A writer that died, whose pid this process has since been given: the same
  // pid, started at another time.
  header->writer.owner_pid.store(live ^ (1ULL << kProcessPidBits));
  EXPECT_NO_THROW((RTMSQueue{path, sizeof(Message::TestMessage),
                             alignof(Message::TestMessage), kSchema, 16,
                             publisher_options()}));

  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    try {
      RTMSQueue reader{path,
                       sizeof(Message::TestMessage),
                       alignof(Message::TestMessage),
                       kSchema,
                       16,
                       sequence_options()};
      // Skips destruction, so the slot is never released.
      ::_exit(reader.register_reader().has_value() ? 0 : 1);
    } catch (...) {
      ::_exit(2);
    }
  }
  // Exited but not reaped: a zombie still holding its reader slot.
  siginfo_t exited{};
  ASSERT_EQ(
      ::waitid(P_PID, static_cast<id_t>(child), &exited, WEXITED | WNOWAIT), 0);
  EXPECT_EQ(session.reclaim_dead_readers(), 1u);
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

// A hint lost for a reason other than a gone receiver -- here no descriptor
// is left for the sender's socket -- is counted (and logged once), so a
// reader left to its backstop is visible; a receiver that is gone is not a
// failure. The descriptor limit is lowered in a child, which owns the
// whole scenario.
// REQ-RT-19
TEST(RTMSWake, ANotificationLostForAnotherReasonThanAGoneReceiverIsCounted) {
  const std::string path = make_test_path("wake_fail");
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    int code = 1;
    try {
      // Lazy publisher claim happens on write() after RLIMIT_NOFILE is
      // lowered, so OpenSocket() fails with EMFILE and degrades gracefully.
      RTMSQueue writer = WakeQueue(path, overwrite_sequence_options());
      RTMSQueue subscriber = WakeQueue(path, sequence_options());
      const auto reader = subscriber.register_reader();
      talos::WakeReceiver receiver;
      // The lowest free descriptor: with the limit there, none can open.
      const int lowest = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
      rlimit limit{};
      if (reader && lowest >= 0 && ::close(lowest) == 0 &&
          ::getrlimit(RLIMIT_NOFILE, &limit) == 0) {
        subscriber.set_reader_wake(*reader, receiver.id());
        limit.rlim_cur = static_cast<rlim_t>(lowest);
        code = 2;
        if (subscriber.arm_wake(*reader) &&
            ::setrlimit(RLIMIT_NOFILE, &limit) == 0 &&
            writer.write(BytesOf({1, 1.0F})) == WriteResult::SUCCESS) {
          const bool counted =
              writer.wakes_sent() == 1 && writer.wake_failures() == 1;
          code = counted ? 0 : 3;
        }
      }
    } catch (...) {
      code = 4;
    }
    ::_exit(code);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0)
      << "1: setup, 2: limit or write, 3: failure not counted, 4: threw";

  const std::string gone_path = make_test_path("wake_gone");
  RTMSQueue writer = WakeQueue(gone_path, publisher_options());
  RTMSQueue subscriber = WakeQueue(gone_path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  {
    talos::WakeReceiver receiver;
    subscriber.set_reader_wake(reader, receiver.id());
    ASSERT_TRUE(subscriber.arm_wake(reader));
  }
  ASSERT_EQ(writer.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), 1u);
  EXPECT_EQ(writer.wake_failures(), 0u) << "a gone receiver is not a failure";
}

// A slot's receiver belongs to its holder: once the slot is released, or
// freed because its holder died, no publication notifies that receiver.
// REQ-RT-19
TEST(RTMSWake, AFreedSlotIsNotWoken) {
  const std::string path = make_test_path("wake_freed");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  talos::WakeReceiver receiver;
  {
    SCOPED_TRACE("released");
    RTMSQueue subscriber = WakeQueue(path, sequence_options());
    const std::size_t reader = RegisterReader(subscriber);
    subscriber.set_reader_wake(reader, receiver.id());
    ASSERT_TRUE(subscriber.arm_wake(reader));
    subscriber.release_reader(reader);
    ASSERT_EQ(writer.write(BytesOf({1, 1.0F})), WriteResult::SUCCESS);
    EXPECT_EQ(writer.wakes_sent(), 0u);
    EXPECT_EQ(WakeReadable(receiver, 0), 0);
  }
  {
    SCOPED_TRACE("reclaimed from a killed reader");
    const std::uint64_t receiver_id = receiver.id();
    RunInChildThenKill([&path, receiver_id] {
      // Leaked on purpose: the child dies armed, holding the slot.
      auto* subscriber = new RTMSQueue{WakeQueue(path, sequence_options())};
      const auto reader = subscriber->register_reader();
      if (!reader) ::_exit(1);
      subscriber->set_reader_wake(*reader, receiver_id);
      if (!subscriber->arm_wake(*reader)) ::_exit(1);
    });
    ASSERT_EQ(writer.reclaim_dead_readers(), 1u);
    ASSERT_EQ(writer.write(BytesOf({2, 2.0F})), WriteResult::SUCCESS);
    EXPECT_EQ(writer.wakes_sent(), 0u);
    EXPECT_EQ(WakeReadable(receiver, 0), 0);
  }
}

// The lost-wake property: a reader that reads only after poll(2) reports its
// receiver readable sees every publication of a concurrent writer, never
// sleeping past one. Each round the writer publishes as soon as the reader
// has read the previous message, and the reader waits a seeded random spin
// before reading again, so the publication lands before, during and after
// its arm. Without the sequentially consistent store-then-load on both sides
// a round ends with the reader asleep beside an unread message until the
// hang bound: with the writer's sequence store made release and its waiters
// load relaxed, an x86-64 run oversleeps within the first few thousand
// rounds.
// REQ-RT-19
TEST(RTMSWake, AReaderThatSleepsBetweenReadsMissesNoPublication) {
  const std::string path = make_test_path("wake_race");
  RTMSQueue writer = WakeQueue(path, publisher_options());
  RTMSQueue subscriber = WakeQueue(path, sequence_options());
  const std::size_t reader = RegisterReader(subscriber);
  talos::WakeReceiver receiver;
  subscriber.set_reader_wake(reader, receiver.id());

  constexpr int kRounds = 20'000;
  // TALOS_WAKE_SEED replays a failing run's seed.
  const char* seed_text = std::getenv("TALOS_WAKE_SEED");
  const std::uint32_t seed =
      seed_text != nullptr
          ? static_cast<std::uint32_t>(std::strtoul(seed_text, nullptr, 10))
          : std::random_device{}();
  SCOPED_TRACE("TALOS_WAKE_SEED=" + std::to_string(seed));
  std::atomic<int> consumed{0};
  std::atomic<bool> stop{false};
  std::atomic<int> write_failures{0};
  std::thread publisher{[&] {
    for (int i = 0; i < kRounds; ++i) {
      // Publish only once the previous message is read, so the publication
      // meets the reader going to sleep rather than reading. Spin first:
      // a yield would let the reader fall asleep every round.
      for (std::uint32_t spins = 0;
           consumed.load(std::memory_order_acquire) < i; ++spins) {
        if (stop.load(std::memory_order_acquire)) return;
        if (spins >= kSpinsBeforeYield) std::this_thread::yield();
      }
      if (writer.write(BytesOf({i, 0.0F})) != WriteResult::SUCCESS) {
        write_failures.fetch_add(1);
      }
    }
  }};

  std::minstd_rand jitter{seed};
  int expected = 0;
  int sleeps = 0;
  bool overslept = false;
  ReadResult last = ReadResult::OK;
  while (expected < kRounds) {
    Message::TestMessage received{};
    MessageInfo info{};
    last = subscriber.read_next(
        reader, std::as_writable_bytes(std::span{&received, 1}), info);
    if (last == ReadResult::OK) {
      if (received.id() != expected) break;
      consumed.store(++expected, std::memory_order_release);
      // An atomic load per spin, which the compiler cannot elide.
      for (std::uint32_t spin = jitter() % kMaxJitterSpins; spin > 0; --spin) {
        (void)stop.load(std::memory_order_relaxed);
      }
      continue;
    }
    if (last != ReadResult::EMPTY) break;
    if (!subscriber.arm_wake(reader)) continue;
    ++sleeps;
    if (WakeReadable(receiver, kWakeHangBoundMs) != 1) {
      overslept = true;
      break;
    }
    receiver.drain();
  }
  stop.store(true, std::memory_order_release);
  publisher.join();

  EXPECT_FALSE(overslept) << "asleep past publication " << expected << " of "
                          << kRounds << " for " << kWakeHangBoundMs << " ms";
  EXPECT_EQ(expected, kRounds)
      << "stopped on read result " << static_cast<int>(last);
  EXPECT_EQ(write_failures.load(), 0);
  // Otherwise the race was never run.
  EXPECT_GT(sleeps, 0);
}

// A topic read by 32 processes, as the Driver Station topic of a robot with
// six mechanisms is: every reader holds a slot at once, the first
// publication wakes all 32 armed on it (one still on its way to poll()
// finds the wake pending), each reads every message of the burst, and a
// 33rd claim finds no slot.
// REQ-CONTRACT-36
TEST(RTMSReaderTable, ThirtyTwoReaderProcessesAreEachWokenAndReadEverything) {
  constexpr std::size_t kSlots = 64;
  constexpr int kBurst = 48;  // fewer than kSlots: no reader can be lapped
  const std::string path = make_test_path("full_table");
  RTMSQueue writer{path,
                   sizeof(Message::TestMessage),
                   alignof(Message::TestMessage),
                   kSchema,
                   kSlots,
                   publisher_options()};

  int armed[2];
  ASSERT_EQ(::pipe(armed), 0);
  // Closed once every reader has armed (or the count fell short), so each
  // reader's wake bound starts with the publication, not with its own fork.
  int go[2];
  ASSERT_EQ(::pipe(go), 0);
  std::vector<pid_t> children;
  for (std::size_t i = 0; i < kRequiredReaders; ++i) {
    const pid_t child = ::fork();
    if (child == 0) {
      ::close(armed[0]);
      ::close(go[1]);
      ::_exit(ReadBurstOnceWoken(path, kSlots, kBurst, armed[1], go[0]));
    }
    if (child < 0) break;
    children.push_back(child);
  }
  const int fork_error = errno;
  ::close(armed[1]);
  ::close(go[0]);
  if (children.size() != kRequiredReaders) ::close(go[1]);
  ASSERT_EQ(children.size(), kRequiredReaders) << std::strerror(fork_error);

  // Each byte is one reader holding its slot, armed. A reader that failed
  // first closes its end without writing, so the count falls short instead
  // of hanging.
  std::size_t armed_readers = 0;
  pollfd entry{.fd = armed[0], .events = POLLIN, .revents = 0};
  while (armed_readers < kRequiredReaders &&
         ::poll(&entry, 1, kWakeHangBoundMs) == 1) {
    std::array<char, kRequiredReaders> bytes{};
    const ssize_t got = ::read(armed[0], bytes.data(), bytes.size());
    if (got <= 0) break;
    armed_readers += static_cast<std::size_t>(got);
  }
  ::close(armed[0]);
  ::close(go[1]);
  EXPECT_EQ(armed_readers, kRequiredReaders);
  EXPECT_FALSE(writer.register_reader().has_value())
      << "a 33rd reader claimed a slot";

  ASSERT_EQ(writer.write(BytesOf({0, 0.0F})), WriteResult::SUCCESS);
  EXPECT_EQ(writer.wakes_sent(), kRequiredReaders)
      << "the first publication must wake every armed reader once";
  for (int i = 1; i < kBurst; ++i) {
    ASSERT_EQ(writer.write(BytesOf({i, 0.0F})), WriteResult::SUCCESS);
  }

  for (std::size_t i = 0; i < children.size(); ++i) {
    int status = 0;
    ASSERT_EQ(::waitpid(children[i], &status, 0), children[i]);
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "reader " << i << " exited with " << WEXITSTATUS(status)
        << " (1: no slot, 2: arm, 3: report, 4: never woken, 5: wrong or "
           "dropped message, 6: read failed, 7: not woken again, 8: threw, "
           "9: go pipe)";
  }
}
