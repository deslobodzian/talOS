#include "talOS/introspection/registry.h"

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <span>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry_test_support.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/process/process.h"

namespace talos::introspect {
namespace {

using namespace std::chrono_literals;

using registry_test::kCountSchema;
using registry_test::Registry;
using registry_test::sample_manifest;
using registry_test::temp_registry;

// The registry the `mapped` hook below removes, and how often it ran; a hook
// is a plain function.
std::string removal_path;
int removal_attempts = 0;

// REQ-OPS-17, REQ-OPS-03
TEST_F(Registry, AClaimIsSeenThoughASessionRemovesTheRegistryAfterTheMap) {
  // A node outside any session has mapped the registry and not yet claimed;
  // a namespaced launcher session (99) ends then, holding no row, and
  // removes the registry as it does once its members are reaped
  // (RemoveRegistryUnlessHeld, which the launcher calls). The claim
  // that follows must land in a segment a later reader maps, not in the
  // unlinked one: else the node is invisible to Studio and to liveness.
  removal_path = path_;
  removal_attempts = 0;
  const RegistryTestHooks hooks{.mapped = [](RegistryHeader*) {
    ++removal_attempts;
    static_cast<void>(RemoveRegistryUnlessHeld(99, removal_path));
  }};
  NodeRegistration registration{{.name = "outsider"}, path_, &hooks};
  ASSERT_EQ(removal_attempts, 1);

  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value())
      << "the claim landed in a registry no later reader maps";
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().name, "outsider");
  EXPECT_TRUE(nodes.front().alive);
}

// What Reporter::Selection carries into publish_selections: a policy's
// sources.
struct Policy {
  std::vector<std::string> sources;
};

// REQ-OPS-18
TEST_F(Registry, ATargetsSelectedSourceReadsBackAndClearsToNone) {
  NodeRegistration registration{{.name = "lift"}, path_};
  registration.publish(sample_manifest());
  registration.publish_selections(
      std::vector<Policy>{{{"align", "teleop", "auto"}}});
  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();

  const auto selection = [&registry] {
    const auto nodes = registry.nodes();
    EXPECT_EQ(nodes.size(), 1u);
    EXPECT_EQ(nodes.front().selections.size(), 1u);
    return nodes.front().selections.front();
  };

  // Nothing has selected yet: nobody drives.
  EXPECT_EQ(selection().sources,
            (std::vector<std::string>{"align", "teleop", "auto"}));
  EXPECT_EQ(selection().selected_source(), std::nullopt);

  registration.set_selected(0, 1);
  EXPECT_EQ(selection().selected_source(), "teleop");
  registration.set_selected(0, 2);
  EXPECT_EQ(selection().selected_source(), "auto");
  registration.set_selected(0, -1);
  EXPECT_EQ(selection().selected, -1);
  EXPECT_EQ(selection().selected_source(), std::nullopt);
}

// The flag Studio shows as "outputs held" sets and clears with the node's
// answer, and clearing it leaves the bits written once beside it (the
// realtime outcome, the event log flags).
// REQ-SAFE-41
TEST_F(Registry, OutputsHeldSetsAndClearsWithoutTouchingTheOtherFlags) {
  NodeRegistration registration{{.name = "gate"}, path_};
  registration.publish(sample_manifest());
  registration.set_realtime({.tier = process::LoopTier::kControl});
  registration.set_recording(/*failed=*/false, /*capped=*/true, /*gap=*/false);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto row = [&reader] {
    const auto nodes = reader->nodes();
    EXPECT_EQ(nodes.size(), 1u);
    return nodes.front();
  };
  const std::uint32_t before = row().flags;
  EXPECT_FALSE(row().outputs_held());

  registration.set_outputs_held(true);
  EXPECT_TRUE(row().outputs_held());
  EXPECT_EQ(row().flags, before | kFlagOutputsHeld);
  registration.set_outputs_held(false);
  EXPECT_FALSE(row().outputs_held());
  EXPECT_EQ(row().flags, before);
}

// REQ-OPS-18
TEST_F(Registry, SelectionsBeyondTheSlotAreCountedAndARecycledSlotHasNone) {
  std::size_t crowded = 0;
  {
    std::vector<Policy> policies(kMaxSelectionsPerNode + 1,
                                 Policy{{"teleop", "auto"}});
    // One policy longer than the slot's name table.
    for (std::size_t i = 0; i < kMaxSelectionSources + 2; ++i) {
      policies.front().sources.push_back("s" + std::to_string(i));
    }
    NodeRegistration registration{{.name = "crowded"}, path_};
    registration.publish({});
    registration.publish_selections(policies);
    crowded = registration.slot();
    const std::int32_t last =
        static_cast<std::int32_t>(policies.front().sources.size() - 1);
    registration.set_selected(0, last);

    auto reader = RegistryReader::open(path_);
    if (!reader.has_value()) {
      FAIL() << "Expected registry reader";
    }
    const auto& registry = reader.value();
    const auto nodes = registry.nodes();
    ASSERT_EQ(nodes.size(), 1u);
    const NodeSnapshot& node = nodes.front();
    EXPECT_EQ(node.declared_selection_count, kMaxSelectionsPerNode + 1);
    ASSERT_EQ(node.selections.size(), kMaxSelectionsPerNode);
    const SelectionSnapshot& first = node.selections.front();
    EXPECT_EQ(first.sources.size(), kMaxSelectionSources);
    EXPECT_EQ(first.declared_source_count, kMaxSelectionSources + 4);
    // Selected, but its name did not fit: still says something drives.
    EXPECT_EQ(first.selected_source(), "#" + std::to_string(last));
    for (std::size_t i = 1; i < node.selections.size(); ++i) {
      EXPECT_EQ(node.selections[i].selected_source(), std::nullopt);
    }
  }

  // The slot is free again, released long enough ago to be the next claim's
  // (claim): a node without Targets must not inherit the previous owner's.
  {
    RegistryMapping mapping{path_};
    mapping.header()->nodes[crowded].heartbeat_monotonic_ns.store(
        monotonic_now_ns() -
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                kLivenessTimeout)
                .count() -
            1,
        std::memory_order_relaxed);
  }
  NodeRegistration next{{.name = "plain"}, path_};
  ASSERT_EQ(next.slot(), crowded);
  next.publish({});
  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_TRUE(nodes.front().selections.empty());
  EXPECT_EQ(nodes.front().declared_selection_count, 0u);
}

// REQ-OPS-17
TEST_F(Registry, ReclaimedSlotRejectsUpdatesFromItsPreviousOwner) {
  auto old = std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "old"}, path_);
  old->publish(sample_manifest());
  old->publish_selections(std::vector<Policy>{{{"teleop", "auto"}}});
  RegistryMapping mapping{path_};
  NodeRecord& slot = mapping.header()->nodes[old->slot()];
  const auto timeout =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
          .count();
  slot.heartbeat_monotonic_ns.store(monotonic_now_ns() - timeout - 1,
                                    std::memory_order_relaxed);

  NodeRegistration next{{.name = "new"}, path_};
  ASSERT_EQ(next.slot(), old->slot());
  next.publish(sample_manifest());
  next.publish_selections(std::vector<Policy>{{{"teleop", "auto"}}});
  next.set_dispatch_count(42);
  next.set_source(0, 1, 2, 3, 4, 5, 6);
  next.set_selected(0, 1);
  const auto heartbeat =
      slot.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
  const auto sequence = slot.sample_seq.load(std::memory_order_relaxed);

  old->begin_sample();
  EXPECT_EQ(slot.sample_seq.load(std::memory_order_relaxed), sequence);
  old->heartbeat();
  old->set_dispatch_count(999);
  old->set_source(0, 999, 999, 999, 999, 999, 999);
  old->set_selected(0, 0);
  old->end_sample();
  old.reset();  // Destruction must not free the reclaimed slot either.

  EXPECT_EQ(slot.sample_seq.load(std::memory_order_relaxed), sequence);
  EXPECT_EQ(slot.heartbeat_monotonic_ns.load(std::memory_order_relaxed),
            heartbeat);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().name, "new");
  EXPECT_EQ(nodes.front().dispatch_count, 42u);
  ASSERT_EQ(nodes.front().sources.size(), 3u);
  const auto& source = nodes.front().sources.front();
  EXPECT_EQ(source.events, 1u);
  EXPECT_EQ(source.dropped, 2u);
  EXPECT_EQ(source.sequence, 3u);
  EXPECT_EQ(source.last_monotonic_ns, 4);
  EXPECT_EQ(source.last_latency_ns, 5);
  EXPECT_EQ(source.max_latency_ns, 6);
  ASSERT_EQ(nodes.front().selections.size(), 1u);
  EXPECT_EQ(nodes.front().selections.front().selected, 1);
}

TEST_F(Registry, ReaderReportsNothingBeforeAnyNodeStarts) {
  EXPECT_FALSE(RegistryReader::open(temp_registry("none")).has_value());
}

// REQ-OPS-17
TEST_F(Registry, ANewClaimSweepsSlotsLeftBehindByACrashedNode) {
  // A node that died without releasing (SIGKILL, crash) leaves an ACTIVE
  // slot whose heartbeat ages out. The next session's first claim must sweep
  // it, or the viewer reports it as "stopped heartbeating" forever.
  auto ghost = std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "intake", .session_id = 777}, path_);
  ghost->publish(sample_manifest());

  // Age the ghost past the liveness timeout without releasing its slot.
  const std::int64_t timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
          .count();
  RegistryMapping mapping{path_};
  mapping.header()->nodes[ghost->slot()].heartbeat_monotonic_ns.store(
      monotonic_now_ns() - timeout_ns - 1, std::memory_order_relaxed);

  {
    auto stale = RegistryReader::open(path_);
    if (!stale.has_value()) {
      FAIL() << "Expected registry reader";
    }
    const auto& registry = stale.value();
    ASSERT_EQ(registry.nodes().size(), 1u);
    EXPECT_FALSE(registry.nodes().front().alive);
  }

  NodeRegistration newcomer({.name = "intake", .session_id = 1788}, path_);
  newcomer.publish(sample_manifest());

  auto view = RegistryReader::open(path_);
  if (!view.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = view.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().session_id, 1788u);
  EXPECT_TRUE(nodes.front().alive);

  // Destroying the swept owner must not yank the new owner's row.
  ghost.reset();
  const auto after = registry.nodes();
  ASSERT_EQ(after.size(), 1u);
  EXPECT_EQ(after.front().session_id, 1788u);
}

// The launcher prepares the registry before it starts a node. Created under a
// service's restrictive umask, the segment and its writer lock file still get
// the modes another user's nodes and tools need, and a node registers in it.
TEST_F(Registry, PreparedRegistryIsOpenableWhateverTheUmask) {
  const std::string mapped = ShmObjectName(path_);
  const std::string lock = LockFilePath(mapped);
  ::unlink(lock.c_str());  // An earlier test's file has its mode already.
  const mode_t previous = ::umask(077);
  PrepareRegistry(path_);
  ::umask(previous);

  const int fd = ::shm_open(mapped.c_str(), O_RDONLY, 0);
  ASSERT_GE(fd, 0);
  struct stat segment {};
  ASSERT_EQ(::fstat(fd, &segment), 0);
  ::close(fd);
  EXPECT_EQ(segment.st_mode & 0777, kRegistryMode);
  struct stat file {};
  ASSERT_EQ(::stat(lock.c_str(), &file), 0);
  EXPECT_EQ(file.st_mode & 0777, kLockFileMode);

  NodeRegistration registration{{.name = "node"}, path_};
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  EXPECT_EQ(reader->nodes().size(), 1u);
}

// Raised by the waiter below once it has opened the lock file, before it
// locks it; a hook is a plain function.
std::atomic<bool> lock_file_opened{false};

// A writer that wins the lock on a file a /tmp cleaner unlinked while it
// waited takes the lock again on the file the path now names, so a writer
// opening the path anew is still excluded. A Bazel test's lock files live in
// its TEST_TMPDIR, which Bazel removes, rather than accumulating in /dev/shm.
TEST_F(Registry, AWriterNeverHoldsAnUnlinkedLockFile) {
  const std::string mapped = ShmObjectName(path_);
  const std::string lock = LockFilePath(mapped);
  const char* test_tmpdir = std::getenv("TEST_TMPDIR");
  ASSERT_NE(test_tmpdir, nullptr);
  EXPECT_TRUE(lock.starts_with(std::string{test_tmpdir} + "/")) << lock;
  int holder = OpenLockFile(lock, O_RDONLY);
  ASSERT_GE(holder, 0);
  ASSERT_EQ(::flock(holder, LOCK_EX), 0);
  lock_file_opened = false;
  const RegistryTestHooks hooks{.lock_file_opened = [] {
    lock_file_opened = true;
    lock_file_opened.notify_all();
  }};
  std::atomic<bool> locked{false};
  std::atomic<bool> release{false};
  std::jthread waiter{[&] {
    const RegistryLock writer{mapped, std::nullopt, &hooks};
    locked = true;
    locked.notify_all();
    // Released once the main thread has tried the path's file.
    release.wait(false);
  }};
  // Destroyed before `waiter` joins, so a failed ASSERT below unblocks the
  // waiter (its lock freed, its hold released) instead of hanging the test.
  struct Unblock {
    int& holder;
    std::atomic<bool>& release;
    ~Unblock() {
      if (holder >= 0) ::close(holder);
      release = true;
      release.notify_all();
    }
  } unblock{holder, release};
  // The waiter holds a descriptor of `holder`'s file from here, so whether
  // its flock already blocks or starts after the close below, it wins that
  // file only once the path names another one.
  lock_file_opened.wait(false);
  ASSERT_EQ(::unlink(lock.c_str()), 0);
  ::close(holder);
  // Read by `unblock`'s destructor, which the analyzer cannot see.
  holder = -1;  // NOLINT(clang-analyzer-deadcode.DeadStores)
  locked.wait(false);
  const int newcomer = OpenLockFile(lock, O_RDONLY);
  ASSERT_GE(newcomer, 0);
  EXPECT_NE(::flock(newcomer, LOCK_EX | LOCK_NB), 0);
  ::close(newcomer);
}

// A registry this user cannot write -- another user's, created 0644 -- would
// leave every node unregistered and killed; preparing it refuses, naming it.
TEST_F(Registry, AnUnwritableRegistryRefusesPreparation) {
  if (::geteuid() == 0) GTEST_SKIP() << "root writes any segment";
  const std::string mapped = ShmObjectName(path_);
  const int fd = ::shm_open(mapped.c_str(), O_CREAT | O_EXCL | O_RDWR, 0444);
  ASSERT_GE(fd, 0);
  ::close(fd);
  try {
    PrepareRegistry(path_);
    ADD_FAILURE() << "an unwritable registry was accepted";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string{e.what()}.find(mapped), std::string::npos)
        << e.what();
  }
}

// REQ-OPS-17
TEST_F(Registry, HeartbeatAndSweepUseHostMonotonicTime) {
  const auto before = monotonic_now_ns();
  NodeRegistration healthy{{.name = "healthy"}, path_};
  healthy.heartbeat();
  const auto after = monotonic_now_ns();
  RegistryMapping mapping{path_};
  NodeRecord& row = mapping.header()->nodes[healthy.slot()];
  const auto beat = row.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
  EXPECT_GE(beat, before);
  EXPECT_LE(beat, after);

  // Human-facing wall timestamps may be arbitrarily far in either direction.
  // A claim sweeps existing rows; neither that sweep nor reader liveness may
  // mistake the monotonic heartbeat for a wall-clock timestamp.
  for (const auto wall : {int64_t{0}, int64_t{8'000'000'000'000'000'000}}) {
    row.start_wall_ns = wall;
    NodeRegistration newcomer{{.name = "newcomer"}, path_};
    EXPECT_NE(newcomer.slot(), healthy.slot());
    auto reader = RegistryReader::open(path_);
    ASSERT_TRUE(reader.has_value());
    const auto nodes = reader->nodes();
    const auto found =
        std::find_if(nodes.begin(), nodes.end(),
                     [](const auto& n) { return n.name == "healthy"; });
    ASSERT_NE(found, nodes.end());
    EXPECT_TRUE(found->alive);
    EXPECT_EQ(found->heartbeat_monotonic_ns, beat);
  }
}

TEST_F(Registry, SourcesBeyondCapacityAreCountedButNotStored) {
  event::Manifest manifest;
  for (std::size_t i = 0; i < kMaxSourcesPerNode + 5; ++i) {
    manifest.push_back({.id = static_cast<std::uint16_t>(i),
                        .kind = event::SourceKind::TIMER,
                        .name = "t" + std::to_string(i)});
  }

  NodeRegistration registration{{.name = "busy"}, path_};
  registration.publish(manifest);

  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().sources.size(), kMaxSourcesPerNode);
  EXPECT_EQ(nodes.front().declared_source_count, manifest.size());
}

// A control loop the OS kept at timeshare must be visible to the launcher and
// session_report, which read only the row: the tier, that it asked, and which
// step the OS refused, beside the event log flags. A row whose node has not
// asked yet reads as unreported, never as a full grant.
// REQ-RT-09, REQ-OPS-18
TEST_F(Registry, ARefusedRealtimeGrantIsVisibleInTheRow) {
  NodeRegistration registration{{.name = "lift", .flags = kFlagSimulation},
                                path_};
  registration.publish(sample_manifest());
  registration.set_recording(/*failed=*/false, /*capped=*/true, /*gap=*/false);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto row = [&reader] {
    const auto nodes = reader->nodes();
    EXPECT_EQ(nodes.size(), 1u);
    return nodes.front();
  };
  EXPECT_EQ(row().realtime(), std::nullopt);

  registration.set_realtime(
      {.tier = process::LoopTier::kControl,
       .requested = true,
       .refused = process::kStepPolicy | process::kStepRingLock});
  const NodeSnapshot node = row();
  ASSERT_TRUE(node.realtime().has_value());
  EXPECT_EQ(node.realtime()->tier, process::LoopTier::kControl);
  EXPECT_EQ(node.realtime()->grant(), process::RealtimeGrant::kRefused);
  EXPECT_EQ(process::RefusedStepNames(node.realtime()->refused),
            "policy, ring mlock");
  EXPECT_NE(node.flags & kFlagSimulation, 0u);
  EXPECT_NE(node.flags & kFlagLogCapped, 0u);
  EXPECT_EQ(node.flags & kFlagRecorderFailed, 0u);
}

// A log with a gap is not a failed one: the launcher reads kFlagLogGap from
// the row to mark the member log_gap, and kFlagRecorderFailed only for a log
// whose capture is over. The bit stays once the gap has closed, since the
// records it marks stay lost.
// REQ-OPS-52
TEST_F(Registry, ALogGapIsItsOwnFlagAndOutlivesTheGap) {
  NodeRegistration registration{{.name = "lift"}, path_};
  registration.publish(sample_manifest());
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto row = [&reader] {
    const auto nodes = reader->nodes();
    EXPECT_EQ(nodes.size(), 1u);
    return nodes.front();
  };
  registration.set_recording(/*failed=*/false, /*capped=*/false,
                             /*gap=*/false);
  EXPECT_FALSE(row().log_gap());

  registration.set_recording(/*failed=*/false, /*capped=*/false,
                             /*gap=*/true);
  registration.set_recording(/*failed=*/false, /*capped=*/false,
                             /*gap=*/false);
  const NodeSnapshot node = row();
  EXPECT_TRUE(node.log_gap());
  EXPECT_EQ(node.flags & (kFlagRecorderFailed | kFlagLogCapped), 0u);
}

// A run that exits right after its row showed a log gap is marked only from
// the row it released, which the launcher reads when it reaps the run. A
// claim made before that reap (a peer starting) must not take that row while
// a row unused or released earlier is free, or the run's last sample, its
// gap bit among it, is gone before the launcher reads it.
// REQ-OPS-52
TEST_F(Registry, AClaimTakesARecentlyReleasedRowOnlyWhenNoOtherIsFree) {
  std::size_t released = 0;
  {
    NodeRegistration ended{{.name = "ended", .session_id = 7}, path_};
    ended.publish(sample_manifest());
    ended.set_recording(/*failed=*/false, /*capped=*/false, /*gap=*/true);
    released = ended.slot();
  }
  NodeRegistration next{{.name = "next", .session_id = 7}, path_};
  next.publish(sample_manifest());
  EXPECT_NE(next.slot(), released);
  RegistryMapping mapping{path_};
  const NodeRecord& row = mapping.header()->nodes[released];
  EXPECT_NE(row.flags.load(std::memory_order_relaxed) & kFlagLogGap, 0u)
      << "the released row's last sample was overwritten";

  // With every other row taken, the released one is reused.
  std::vector<std::unique_ptr<NodeRegistration>> others;
  while (others.size() + 2 < kMaxNodes) {
    others.push_back(std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name =
                                       "other" + std::to_string(others.size())},
        path_));
  }
  NodeRegistration last{{.name = "last"}, path_};
  EXPECT_EQ(last.slot(), released);
}

// When rows released in the last kLivenessTimeout are all that is free (a
// restart storm), a claim takes the one released longest ago: a run's row is
// overwritten before its reap only if every other row is held or was
// released after it. Here the higher of two such rows was released first.
// REQ-OPS-52
TEST_F(Registry, AClaimTakesTheRecentRowReleasedLongestAgo) {
  std::vector<std::unique_ptr<NodeRegistration>> rows;
  while (rows.size() < kMaxNodes) {
    rows.push_back(std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "row" + std::to_string(rows.size())},
        path_));
  }
  const std::size_t later = rows[5]->slot();
  const std::size_t earlier = rows[20]->slot();
  ASSERT_LT(later, earlier);
  rows[20].reset();
  rows[5].reset();
  // Released 2 s and 1 s ago: both younger than kLivenessTimeout.
  RegistryMapping mapping{path_};
  const std::int64_t now = monotonic_now_ns();
  mapping.header()->nodes[earlier].heartbeat_monotonic_ns.store(
      now - 2'000'000'000, std::memory_order_relaxed);
  mapping.header()->nodes[later].heartbeat_monotonic_ns.store(
      now - 1'000'000'000, std::memory_order_relaxed);
  NodeRegistration next{{.name = "next"}, path_};
  EXPECT_EQ(next.slot(), earlier);
}

// The counters the reporter copies into the row, kept by the loop base every
// loop shares, on simulated time: the last tick is dispatched 500 us late, so
// the latency the timer's counter keeps is one a dispatch really saw.
TEST_F(Registry, LoopCountsPublishesAndTimerDispatchesPerSource) {
  const std::string topic = "/tc/state";
  event::SimulationEnvironment environment;
  event::SimulatedEventLoop<> loop{environment};

  // The run ends on an event, the kTicks-th publish.
  static constexpr std::uint64_t kTicks = 5;
  struct Publisher {
    event::SimulatedEventLoop<>* loop{nullptr};
    std::uint16_t sender{0};
    std::uint64_t sent{0};
    std::int64_t last_latency_ns{-1};
    void OnTick(const event::Context& context) {
      last_latency_ns = context.latency().count();
      if (loop->send_message(sender, std::as_bytes(std::span{&sent, 1}))) {
        ++sent;
      }
      if (sent == kTicks) loop->exit();
    }
  } publisher;

  publisher.loop = &loop;
  publisher.sender = loop.register_sender(topic, sizeof(std::uint64_t),
                                          alignof(std::uint64_t), kCountSchema);
  auto timer = event::make_timer<&Publisher::OnTick>(loop, "pub", &publisher);
  // Ticks at 1, 3, 5, 7 and 9 ms from the loop's origin.
  const event::MonotonicTime origin = loop.monotonic_now();
  timer.setup_periodic(origin + 1ms, 2ms);
  loop.run_until(origin + 7ms);
  ASSERT_EQ(publisher.sent, kTicks - 1);
  ASSERT_EQ(publisher.last_latency_ns, 0);
  // Held past the last tick's deadline, as a stalled process is.
  loop.advance_until(origin + 9ms + 500us);
  loop.run_for(10s);  // Exits at the kTicks-th publish.
  loop.finish();      // Records the EXIT, as a realtime run's end does.
  EXPECT_EQ(publisher.last_latency_ns, std::chrono::nanoseconds{500us}.count());

  ASSERT_EQ(loop.source_counter_count(), 2u);
  const event::SourceCounters* counters = loop.source_counters();
  ASSERT_NE(counters, nullptr);

  // Source 0 is the sender, 1 the timer: registration order, which is also
  // the order the manifest and the log use.
  EXPECT_EQ(publisher.sent, kTicks);
  EXPECT_EQ(counters[0].events.load(), kTicks);

  // Every tick published once, so the timer fired exactly as often as the
  // sender wrote. The loop's own dispatch count is one higher because it also
  // records the run's EXIT.
  EXPECT_EQ(counters[1].events.load(), kTicks);
  EXPECT_EQ(loop.dispatch_count(), kTicks + 1);
  // The timer's latency is its last dispatch's, as that dispatch saw it.
  EXPECT_EQ(counters[1].last_latency_ns.load(), publisher.last_latency_ns);
}

// The point of the flags word: a reader gets back exactly what the node
// declared, so a graph tool can tell a designed dead end from a fault without
// asking the node again.
TEST_F(Registry, EndpointAttributesSurviveTheSegment) {
  event::Manifest manifest;
  manifest.push_back({.id = 0,
                      .kind = event::SourceKind::SENDER,
                      .name = "/hw/command",
                      .message_bytes = 16,
                      .alignment = 8});
  manifest.push_back({.id = 1,
                      .kind = event::SourceKind::WATCHER,
                      .name = "/drivetrain/target/auto",
                      .message_bytes = 24,
                      .alignment = 8});
  manifest.push_back({.id = 2,
                      .kind = event::SourceKind::SENDER,
                      .name = "/autonomous/request/shooter",
                      .message_bytes = 32,
                      .alignment = 8});
  manifest.push_back({.id = 3,
                      .kind = event::SourceKind::SENDER,
                      .name = "/autonomous/state",
                      .message_bytes = 8,
                      .alignment = 8});

  const std::vector<EndpointAttribute> endpoints = {
      // Consumed by the RoboRIO over UDP: no shared-memory subscriber, ever.
      {"/hw/command", naming::kSourceFlagExternal},
      // Autonomous is not written yet, so nothing publishes this.
      {"/drivetrain/target/auto", naming::kSourceFlagOptional},
      // Two entries for one topic, which is how a node says both things
      // without having to OR the constants at the call site.
      {"/autonomous/request/shooter", naming::kSourceFlagExternal},
      {"/autonomous/request/shooter", naming::kSourceFlagOptional},
  };

  NodeRegistration registration{{.name = "autonomous"}, path_};
  registration.publish(manifest, endpoints);

  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  const auto& sources = nodes.front().sources;
  ASSERT_EQ(sources.size(), 4u);

  EXPECT_EQ(sources[0].name, "/hw/command");
  EXPECT_TRUE(sources[0].external());
  EXPECT_FALSE(sources[0].optional());

  EXPECT_EQ(sources[1].name, "/drivetrain/target/auto");
  EXPECT_FALSE(sources[1].external());
  EXPECT_TRUE(sources[1].optional());

  EXPECT_EQ(sources[2].name, "/autonomous/request/shooter");
  EXPECT_TRUE(sources[2].external());
  EXPECT_TRUE(sources[2].optional());

  // Declared nothing, so it reads as an ordinary topic: the attribute is
  // keyed by name and must not leak to its neighbours.
  EXPECT_EQ(sources[3].name, "/autonomous/state");
  EXPECT_EQ(sources[3].flags, 0u);

  // The descriptive fields the flags word sits between are unaffected, which
  // is the claim that let the version stay at 1.
  EXPECT_EQ(sources[0].message_bytes, 16u);
  EXPECT_EQ(sources[0].alignment, 8u);
  EXPECT_EQ(sources[1].kind, event::SourceKind::WATCHER);
}

// A misspelled topic is reported and then published anyway. Taking the node off
// the robot to punish a name would be a worse failure than the name, and the
// registry showing the spelling the node actually used is the whole point: that
// is how the two ends are found not to meet.
TEST_F(Registry, AMisnamedTopicIsStillPublished) {
  event::Manifest manifest;
  manifest.push_back({.id = 0,
                      .kind = event::SourceKind::TIMER,
                      .name = "tick",
                      .period_ns = 5'000'000});
  manifest.push_back({.id = 1,
                      .kind = event::SourceKind::SENDER,
                      .name = "/hw/cmd",
                      .message_bytes = 8,
                      .alignment = 8});

  NodeRegistration registration{{.name = "hardware_bridge"}, path_};

  registration.publish(manifest);
  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  ASSERT_EQ(nodes.front().sources.size(), 2u);
  EXPECT_EQ(nodes.front().sources[1].name, "/hw/cmd");
}

// A sample parked open -- the heartbeat advanced but the sample never closed
// -- must not wedge or drop the reader. The bounded retries give up and return
// the plain copy an older reader would have taken; once the sample closes,
// the whole new sample is visible at once.
TEST_F(Registry, ReaderMakesProgressWhileASampleIsOpen) {
  NodeRegistration registration{{.name = "parked"}, path_};
  registration.publish(sample_manifest());
  registration.set_dispatch_count(7);
  registration.set_source(2, /*events=*/7, /*dropped=*/0, /*sequence=*/7,
                          /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                          /*max_latency_ns=*/0);

  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();

  registration.begin_sample();
  registration.heartbeat();

  // The sequence stays odd for as long as the sample stays open; the reader
  // still terminates and still reports the node.
  const auto mid = registry.nodes();
  ASSERT_EQ(mid.size(), 1u);
  EXPECT_EQ(mid.front().name, "parked");

  registration.set_dispatch_count(8);
  registration.set_source(2, /*events=*/8, /*dropped=*/0, /*sequence=*/8,
                          /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                          /*max_latency_ns=*/0);
  registration.end_sample();

  const auto after = registry.nodes();
  ASSERT_EQ(after.size(), 1u);
  EXPECT_EQ(after.front().dispatch_count, 8u);
  ASSERT_EQ(after.front().sources.size(), 3u);
  EXPECT_EQ(after.front().sources[2].events, 8u);
}

// A writer that predates the guard never touches the sequence word, which
// reads back as the zero its segment was created with: undisturbed zero is
// even, so old writers unconditionally read as stable.
TEST_F(Registry, WriterWithoutTheGuardReadsAsStable) {
  NodeRegistration registration{{.name = "legacy"}, path_};
  registration.publish(sample_manifest());

  // Bypass the guard exactly as an older build does: store the counters and
  // the heartbeat straight into the slot, leaving the sequence word alone.
  RegistryMapping mapping{path_};
  NodeRecord& record = mapping.header()->nodes[registration.slot()];
  record.dispatch_count.store(41, std::memory_order_relaxed);
  record.sources[2].events.store(41, std::memory_order_relaxed);
  record.heartbeat_monotonic_ns.store(monotonic_now_ns(),
                                      std::memory_order_relaxed);
  EXPECT_EQ(record.sample_seq.load(std::memory_order_relaxed), 0u);

  auto reader = RegistryReader::open(path_);
  if (!reader.has_value()) {
    FAIL() << "Expected registry reader";
  }
  const auto& registry = reader.value();
  const auto nodes = registry.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().dispatch_count, 41u);
  ASSERT_EQ(nodes.front().sources.size(), 3u);
  EXPECT_EQ(nodes.front().sources[2].events, 41u);
  EXPECT_TRUE(nodes.front().alive);
}

// REQ-OPS-17 / REQ-RT-18: held_rows() reads each active row through the same
// generation-verified seqlock copy as nodes(), so concurrent slot recycling or
// sample updates cannot yield torn snapshots and the snapshot carries its slot
// generation.
TEST_F(Registry, HeldRowsUsesGenerationVerifiedCopy) {
  NodeRegistration registration{{.name = "held_node"}, path_};
  registration.publish(sample_manifest());
  registration.begin_sample();
  registration.set_dispatch_count(12);
  registration.set_source(2, /*events=*/12, /*dropped=*/0, /*sequence=*/12,
                          /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                          /*max_latency_ns=*/0);
  registration.heartbeat();
  registration.end_sample();

  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  const auto held = reader->held_rows();
  ASSERT_EQ(nodes.size(), 1u);
  ASSERT_EQ(held.size(), 1u);
  EXPECT_GT(nodes.front().generation, 0u);
  EXPECT_EQ(held.front().generation, nodes.front().generation);
  EXPECT_EQ(held.front().name, "held_node");
  EXPECT_EQ(held.front().dispatch_count, 12u);
  EXPECT_TRUE(held.front().alive);

  // A sample parked open still terminates via copy_stable's bounded fallback.
  registration.begin_sample();
  const auto mid = reader->held_rows();
  ASSERT_EQ(mid.size(), 1u);
  EXPECT_EQ(mid.front().generation, nodes.front().generation);
  registration.end_sample();

  // A stale heartbeat is no longer held.
  RegistryMapping mapping{path_};
  mapping.header()->nodes[registration.slot()].heartbeat_monotonic_ns.store(
      monotonic_now_ns() - std::chrono::duration_cast<std::chrono::nanoseconds>(
                               kLivenessTimeout + 1s)
                               .count(),
      std::memory_order_relaxed);
  EXPECT_TRUE(reader->held_rows().empty());
}

// REQ-RT-18: readers take no lock (open, nodes, and held_rows all complete
// while RegistryLock is held on another thread/fd), and a writer updating and
// sampling its own slot leaves every byte of another node's slot untouched.
TEST_F(Registry, ReadersTakeNoLockAndWritersTouchOnlyTheirOwnSlot) {
  NodeRegistration writer_a{{.name = "writer_a"}, path_};
  NodeRegistration writer_b{{.name = "writer_b"}, path_};
  ASSERT_NE(writer_a.slot(), writer_b.slot());
  writer_a.publish(sample_manifest());
  writer_b.publish(sample_manifest());
  writer_b.publish_selections(std::vector<Policy>{{{"teleop", "auto"}}});

  RegistryMapping mapping{path_, /*read_only=*/true};
  const auto snapshot_slot_bytes = [&](std::size_t slot) {
    const auto* bytes =
        reinterpret_cast<const std::byte*>(&mapping.header()->nodes[slot]);
    return std::vector<std::byte>(bytes, bytes + sizeof(NodeRecord));
  };
  const std::vector<std::byte> slot_b_before =
      snapshot_slot_bytes(writer_b.slot());

  const std::string mapped = ShmObjectName(path_);
  std::atomic<bool> locked{false};
  std::atomic<bool> release{false};
  std::jthread holder{[&] {
    const RegistryLock lock{mapped};
    locked = true;
    locked.notify_all();
    release.wait(false);
  }};
  struct Unblock {
    std::atomic<bool>& release;
    ~Unblock() {
      release = true;
      release.notify_all();
    }
  } unblock{release};
  locked.wait(false);

  // Confirm the writer lock is actually held on another fd before reading.
  EXPECT_THROW((RegistryLock{mapped, 0ms}), std::runtime_error);

  // Writing and sampling slot A takes no lock and leaves slot B byte-identical.
  writer_a.publish_selections(std::vector<Policy>{{{"teleop", "auto"}}});
  writer_a.begin_sample();
  writer_a.heartbeat();
  writer_a.set_dispatch_count(123);
  writer_a.set_source(0, /*events=*/10, /*dropped=*/1, /*sequence=*/20,
                      /*last_monotonic_ns=*/30, /*last_latency_ns=*/40,
                      /*max_latency_ns=*/50);
  writer_a.set_selected(0, 1);
  writer_a.set_wake_loss(1, 2, 3);
  writer_a.set_recording(/*failed=*/false, /*capped=*/true, /*gap=*/true);
  writer_a.set_outputs_held(true);
  writer_a.set_realtime(
      {.tier = process::LoopTier::kControl, .requested = true});
  writer_a.end_sample();

  // Readers must return without blocking while RegistryLock is held.
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  const auto held = reader->held_rows();
  ASSERT_EQ(nodes.size(), 2u);
  ASSERT_EQ(held.size(), 2u);
  const auto find_a = [](const std::vector<NodeSnapshot>& list) {
    return std::find_if(list.begin(), list.end(),
                        [](const auto& n) { return n.name == "writer_a"; });
  };
  const auto node_a = find_a(nodes);
  ASSERT_NE(node_a, nodes.end());
  EXPECT_EQ(node_a->dispatch_count, 123u);
  ASSERT_FALSE(node_a->sources.empty());
  EXPECT_EQ(node_a->sources[0].events, 10u);
  ASSERT_EQ(node_a->selections.size(), 1u);
  EXPECT_EQ(node_a->selections[0].selected, 1);
  EXPECT_NE(find_a(held), held.end());

  EXPECT_EQ(snapshot_slot_bytes(writer_b.slot()), slot_b_before);
}

// State for the release() TOCTOU hook below; hooks are plain function pointers.
struct ReleaseRaceState {
  std::string path;
  bool lock_held{false};
  std::unique_ptr<NodeRegistration> reclaimed;
}* release_race_state = nullptr;

// REQ-OPS-17: NodeRegistration::release() must hold RegistryLock across
// owns_slot() and the SlotState::FREE store so a concurrent claim cannot sweep
// and reclaim a stale slot in between and then have its live ACTIVE slot
// clobbered back to FREE.
TEST_F(Registry, ReleaseHoldsRegistryLockAgainstConcurrentReclaim) {
  ReleaseRaceState state{.path = path_};
  release_race_state = &state;
  const RegistryTestHooks hooks{.releasing = [](NodeRecord*) {
    const std::string mapped = ShmObjectName(release_race_state->path);
    try {
      const RegistryLock probe{mapped, 0ms};
      release_race_state->lock_held = false;
    } catch (const std::runtime_error&) {
      release_race_state->lock_held = true;
      return;
    }
    // Without RegistryLock held during release(), a concurrent writer sweeps
    // and reclaims the stale slot right before release() stores
    // SlotState::FREE.
    release_race_state->reclaimed = std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "reclaimed"},
        release_race_state->path);
  }};

  auto old = std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "stale"}, path_, &hooks);
  const std::size_t slot_index = old->slot();
  {
    RegistryMapping mapping{path_};
    const auto timeout =
        std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
            .count();
    mapping.header()->nodes[slot_index].heartbeat_monotonic_ns.store(
        monotonic_now_ns() - timeout - 1, std::memory_order_relaxed);
  }
  old.reset();
  release_race_state = nullptr;

  EXPECT_TRUE(state.lock_held) << "release() ran without holding RegistryLock";
  if (!state.reclaimed) {
    state.reclaimed = std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "reclaimed"}, path_);
  }
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), 1u);
  EXPECT_EQ(nodes.front().name, "reclaimed");
  EXPECT_TRUE(nodes.front().alive);
}

// REQ-CONTRACT-09, REQ-SAFE-14: source_id-scoped EndpointAttribute attaches
// only to the matching registration id in NodeRegistration::publish().
TEST_F(Registry, SourceIdScopedEndpointAttributesDoNotSmearAcrossSameTopic) {
  event::Manifest manifest;
  manifest.push_back({.id = 0,
                      .kind = event::SourceKind::WATCHER,
                      .name = "/foo/state",
                      .message_bytes = 16,
                      .alignment = 8});
  manifest.push_back({.id = 1,
                      .kind = event::SourceKind::WATCHER,
                      .name = "/foo/state",
                      .message_bytes = 16,
                      .alignment = 8});
  const std::vector<EndpointAttribute> endpoints = {
      {"/foo/state", naming::kSourceFlagOptional, 0u},
  };
  NodeRegistration registration{{.name = "reader"}, path_};
  registration.publish(manifest, endpoints);
  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), 1u);
  ASSERT_EQ(nodes.front().sources.size(), 2u);
  EXPECT_EQ(nodes.front().sources[0].flags, naming::kSourceFlagOptional);
  EXPECT_EQ(nodes.front().sources[1].flags, 0u);
}

// REQ-RT-18, REQ-OPS-17: begin_sample() fences counter stores behind turning
// sample_seq odd so non-fallback snapshots from RegistryReader::nodes()
// observe consistent correlated counters.
TEST_F(Registry,
       SeqlockKeepsCorrelatedCountersConsistentAcrossConcurrentSamples) {
  NodeRegistration registration{{.name = "sampled"}, path_};
  registration.publish(sample_manifest());
  RegistryMapping mapping{path_, /*read_only=*/true};
  const NodeRecord& record = mapping.header()->nodes[registration.slot()];
  RegistryReader reader{path_};

  constexpr std::uint64_t kRounds = 1000;
  std::atomic<std::uint64_t> start_round{0};
  std::atomic<std::uint64_t> finished_round{0};
  std::jthread writer{[&](const std::stop_token& stop) {
    for (std::uint64_t k = 1; k <= kRounds; ++k) {
      while (start_round.load(std::memory_order_acquire) < k) {
        if (stop.stop_requested()) return;
        std::this_thread::yield();
      }
      registration.begin_sample();
      registration.set_source(0, /*events=*/k, /*dropped=*/0, /*sequence=*/k,
                              /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                              /*max_latency_ns=*/0);
      registration.set_wake_loss(/*wake_failures=*/k, /*stalled_arms=*/k,
                                 /*wake_fallbacks=*/k);
      registration.end_sample();
      finished_round.store(k, std::memory_order_release);
    }
  }};

  for (std::uint64_t k = 1; k <= kRounds; ++k) {
    start_round.store(k, std::memory_order_release);
    const std::uint32_t seq_before =
        record.sample_seq.load(std::memory_order_acquire);
    const auto nodes = reader.nodes();
    const std::uint32_t seq_after =
        record.sample_seq.load(std::memory_order_acquire);

    ASSERT_EQ(nodes.size(), 1u);
    const NodeSnapshot& node = nodes.front();
    ASSERT_EQ(node.sources.size(), 3u);
    EXPECT_GE(node.sources[0].events, k - 1);
    EXPECT_LE(node.sources[0].events, k);
    EXPECT_GE(node.sources[0].sequence, k - 1);
    EXPECT_LE(node.sources[0].sequence, k);
    EXPECT_GE(node.wake_failures, k - 1);
    EXPECT_LE(node.wake_failures, k);
    EXPECT_GE(node.stalled_arms, k - 1);
    EXPECT_LE(node.stalled_arms, k);
    EXPECT_GE(node.wake_fallbacks, k - 1);
    EXPECT_LE(node.wake_fallbacks, k);

    if ((seq_before & 1u) == 0u && seq_after == seq_before) {
      const std::uint64_t expected = seq_before / 2u;
      EXPECT_EQ(node.sources[0].events, expected);
      EXPECT_EQ(node.sources[0].sequence, expected);
      EXPECT_EQ(node.wake_failures, expected);
      EXPECT_EQ(node.stalled_arms, expected);
      EXPECT_EQ(node.wake_fallbacks, expected);
    }

    while (finished_round.load(std::memory_order_acquire) < k) {
      std::this_thread::yield();
    }
  }
  writer.join();

  const auto final_nodes = reader.nodes();
  ASSERT_EQ(final_nodes.size(), 1u);
  ASSERT_EQ(final_nodes.front().sources.size(), 3u);
  EXPECT_EQ(final_nodes.front().sources[0].events, kRounds);
  EXPECT_EQ(final_nodes.front().sources[0].sequence, kRounds);
  EXPECT_EQ(final_nodes.front().wake_failures, kRounds);
  EXPECT_EQ(final_nodes.front().stalled_arms, kRounds);
  EXPECT_EQ(final_nodes.front().wake_fallbacks, kRounds);
}

// REQ-RT-18, REQ-OPS-17: RegistryReader::copy() loads flags with acquire
// ordering so any snapshot observing kFlagConstructing cleared after
// activate() also observes the full sources and selections published before
// it.
TEST_F(Registry, ActivatedRowAlwaysExposesPublishedSourcesAndSelections) {
  const event::Manifest manifest = sample_manifest();
  const std::vector<Policy> policies{{{"teleop", "auto"}}};
  const std::vector<std::string> expected_selection{"teleop", "auto"};
  constexpr int kBatches = 32;
  constexpr std::size_t kClaimsPerBatch = 8;

  std::uint64_t total_active_reads = 0;
  std::atomic<std::uint64_t> bad_sources{0};
  std::atomic<std::uint64_t> bad_selections{0};

  for (int batch = 0; batch < kBatches; ++batch) {
    RegistryMapping::unlink(path_);
    PrepareRegistry(path_);
    RegistryReader reader{path_};
    std::atomic<std::uint64_t> active_in_batch{0};
    std::atomic<bool> batch_done{false};

    std::jthread poller{[&](const std::stop_token& stop) {
      while (!batch_done.load(std::memory_order_acquire) &&
             !stop.stop_requested()) {
        const auto nodes = reader.nodes();
        for (const NodeSnapshot& node : nodes) {
          if (node.name != "activating") continue;
          if ((node.flags & kFlagConstructing) != 0u) continue;
          active_in_batch.fetch_add(1, std::memory_order_release);
          if (node.sources.size() != 3u || node.declared_source_count != 3u ||
              node.sources[0].name != "tick" ||
              node.sources[1].name != "/drivetrain/state" ||
              node.sources[2].name != "/odometry/state") {
            bad_sources.fetch_add(1, std::memory_order_relaxed);
          }
          if (node.selections.size() != 1u ||
              node.declared_selection_count != 1u ||
              node.selections[0].sources != expected_selection) {
            bad_selections.fetch_add(1, std::memory_order_relaxed);
          }
        }
      }
    }};

    // Keep registrations alive until the poller joins so no slot is recycled
    // while the poller is reading.
    std::vector<std::unique_ptr<NodeRegistration>> registrations;
    registrations.reserve(kClaimsPerBatch);
    for (std::size_t i = 0; i < kClaimsPerBatch; ++i) {
      registrations.push_back(std::make_unique<NodeRegistration>(
          NodeRegistration::Identity{.name = "activating",
                                     .flags = kFlagConstructing},
          path_));
      registrations.back()->publish(manifest);
      registrations.back()->publish_selections(policies);
      registrations.back()->activate();
    }
    while (active_in_batch.load(std::memory_order_acquire) == 0u) {
      std::this_thread::yield();
    }

    batch_done.store(true, std::memory_order_release);
    poller.join();
    total_active_reads += active_in_batch.load(std::memory_order_relaxed);
  }

  EXPECT_GE(total_active_reads, static_cast<std::uint64_t>(kBatches));
  EXPECT_EQ(bad_sources.load(std::memory_order_relaxed), 0u);
  EXPECT_EQ(bad_selections.load(std::memory_order_relaxed), 0u);
}

// REQ-RT-06, REQ-OPS-17: SourceRecord / SourceSnapshot round-trip handler
// execution duration (last_exec_ns, max_exec_ns), timer_overrun_count, and
// source_max_latency_ns() across the shared-memory registry.
TEST_F(Registry, SourceExecNsAndTimerOverrunRoundTrip) {
  NodeRegistration registration{{.name = "exec_node"}, path_};
  registration.publish(sample_manifest());
  registration.activate();

  EXPECT_EQ(registration.source_max_latency_ns(0), 0);
  registration.begin_sample();
  registration.set_source(/*index=*/0, /*events=*/10, /*dropped=*/3,
                          /*sequence=*/4, /*last_monotonic_ns=*/100'000,
                          /*last_latency_ns=*/5'000, /*max_latency_ns=*/12'000,
                          /*last_exec_ns=*/45'000, /*max_exec_ns=*/180'000,
                          /*timer_overrun_count=*/3);
  registration.end_sample();

  EXPECT_EQ(registration.source_max_latency_ns(0), 12'000);
  EXPECT_EQ(registration.source_max_latency_ns(99), 0);

  const RegistryReader reader{path_};
  const auto nodes = reader.nodes();
  ASSERT_EQ(nodes.size(), 1u);
  ASSERT_GE(nodes.front().sources.size(), 2u);
  const SourceSnapshot& timer = nodes.front().sources[0];
  EXPECT_EQ(timer.last_monotonic_ns, 100'000);
  EXPECT_EQ(timer.last_latency_ns, 5'000);
  EXPECT_EQ(timer.max_latency_ns, 12'000);
  EXPECT_EQ(timer.last_exec_ns, 45'000);
  EXPECT_EQ(timer.max_exec_ns, 180'000);
  EXPECT_EQ(timer.timer_overrun_count, 3u);
  // Untouched sources stay zero-initialized by publish().
  const SourceSnapshot& other = nodes.front().sources[1];
  EXPECT_EQ(other.last_exec_ns, 0);
  EXPECT_EQ(other.max_exec_ns, 0);
  EXPECT_EQ(other.timer_overrun_count, 0u);
}

struct ClaimRaceState {
  std::string path;
  NodeRegistration* stale{nullptr};
  std::uint64_t prev_generation{0};
  bool saw_claiming{false};
  bool saw_bumped_generation{false};
  bool reader_skipped_claiming{false};
  std::uint64_t dispatch_during_claiming{0};
}* claim_race_state = nullptr;

// REQ-OPS-34: ClaimSlot increments generation immediately after CAS-claiming
// SlotState::CLAIMING, before writing pid/name/sources or publishing ACTIVE, so
// concurrent owns_slot() and CopyStable() observers never treat a partially
// claimed slot as belonging to the previous owner.
TEST_F(Registry, ClaimSlotBumpsGenerationBeforeWritingIdentityWhileClaiming) {
  auto stale = std::make_unique<NodeRegistration>(
      NodeRegistration::Identity{.name = "stale_owner"}, path_);
  stale->set_dispatch_count(17);
  const std::size_t slot_index = stale->slot();

  RegistryMapping mapping{path_};
  NodeRecord& record = mapping.header()->nodes[slot_index];
  const std::uint64_t prev_generation =
      record.generation.load(std::memory_order_acquire);
  const std::int64_t timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
          .count();
  record.heartbeat_monotonic_ns.store(monotonic_now_ns() - timeout_ns - 1,
                                      std::memory_order_relaxed);

  ClaimRaceState state{
      .path = path_, .stale = stale.get(), .prev_generation = prev_generation};
  claim_race_state = &state;
  const RegistryTestHooks hooks{.claiming = [](NodeRecord* rec) {
    ClaimRaceState* s = claim_race_state;
    s->saw_claiming = rec->state.load(std::memory_order_acquire) ==
                      static_cast<std::uint64_t>(SlotState::CLAIMING);
    s->saw_bumped_generation =
        rec->generation.load(std::memory_order_acquire) > s->prev_generation;
    // Previous owner's owns_slot() must reject mutations while CLAIMING.
    s->stale->set_dispatch_count(999);
    s->dispatch_during_claiming =
        rec->dispatch_count.load(std::memory_order_relaxed);
    auto reader = RegistryReader::open(s->path);
    s->reader_skipped_claiming = reader.has_value() && reader->nodes().empty();
  }};

  NodeRegistration newcomer{{.name = "new_owner"}, path_, &hooks};
  claim_race_state = nullptr;

  EXPECT_EQ(newcomer.slot(), slot_index);
  EXPECT_TRUE(state.saw_claiming);
  EXPECT_TRUE(state.saw_bumped_generation);
  EXPECT_EQ(state.dispatch_during_claiming, 17u);
  EXPECT_TRUE(state.reader_skipped_claiming);
}

// REQ-OPS-34: concurrent ClaimSlot/ReleaseSlot churn and stale-owner
// owns_slot() calls remain race-free under TSan and never hijack a live slot.
TEST_F(Registry, ConcurrentClaimReleaseAndStaleOwnsSlotStress) {
  PrepareRegistry(path_);
  constexpr std::size_t kStaleOwners = 4;
  constexpr std::size_t kWorkers = 4;
  constexpr int kRoundsPerWorker = 40;
  const event::Manifest manifest = sample_manifest();
  const std::int64_t timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kLivenessTimeout)
          .count();

  std::vector<std::unique_ptr<NodeRegistration>> stale_owners;
  stale_owners.reserve(kStaleOwners);
  {
    RegistryMapping mapping{path_};
    for (std::size_t i = 0; i < kStaleOwners; ++i) {
      stale_owners.push_back(std::make_unique<NodeRegistration>(
          NodeRegistration::Identity{.name = "stale_" + std::to_string(i)},
          path_));
      stale_owners.back()->publish(manifest);
      stale_owners.back()->set_dispatch_count(11);
      mapping.header()
          ->nodes[stale_owners.back()->slot()]
          .heartbeat_monotonic_ns.store(monotonic_now_ns() - timeout_ns - 1,
                                        std::memory_order_relaxed);
    }
  }

  std::atomic<bool> stop_stale{false};
  std::jthread stale_hammer{[&] {
    while (!stop_stale.load(std::memory_order_acquire)) {
      for (const auto& owner : stale_owners) {
        owner->begin_sample();
        owner->heartbeat();
        owner->set_dispatch_count(999);
        owner->set_source(0, 999, 999, 999, 999, 999, 999);
        owner->set_outputs_held(true);
        owner->end_sample();
      }
      std::this_thread::yield();
    }
  }};

  std::vector<std::jthread> workers;
  workers.reserve(kWorkers);
  for (std::size_t w = 0; w < kWorkers; ++w) {
    workers.emplace_back([&, w] {
      for (int r = 0; r < kRoundsPerWorker; ++r) {
        NodeRegistration reg{
            {.name = "worker_" + std::to_string(w) + "_" + std::to_string(r)},
            path_};
        reg.publish(manifest);
        reg.begin_sample();
        reg.set_dispatch_count(42);
        reg.end_sample();
        reg.activate();
      }
    });
  }
  workers.clear();

  // Keep live registrations on all slots and confirm stale owners cannot
  // mutate.
  std::vector<std::unique_ptr<NodeRegistration>> live;
  live.reserve(kStaleOwners);
  for (std::size_t i = 0; i < kStaleOwners; ++i) {
    live.push_back(std::make_unique<NodeRegistration>(
        NodeRegistration::Identity{.name = "live_" + std::to_string(i)},
        path_));
    live.back()->publish(manifest);
    live.back()->set_dispatch_count(42);
  }
  stop_stale.store(true, std::memory_order_release);
  stale_hammer.join();
  stale_owners.clear();

  auto reader = RegistryReader::open(path_);
  ASSERT_TRUE(reader.has_value());
  const auto nodes = reader->nodes();
  ASSERT_EQ(nodes.size(), kStaleOwners);
  for (const auto& node : nodes) {
    EXPECT_EQ(node.dispatch_count, 42u);
    EXPECT_FALSE(node.outputs_held());
  }
}

}  // namespace
}  // namespace talos::introspect
