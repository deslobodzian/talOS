#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/progress.h"
#include "frc/autonomous/selection.h"
#include "talOS/configuration/field_config.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/allocation_probe.h"

namespace frc::autonomous {
namespace {

constexpr double kFieldLengthM = 16.0;
constexpr double kFieldWidthM = 8.0;
constexpr double kAngleEpsRad = 1e-12;
constexpr double kCoordEpsM = 1e-12;
constexpr std::uint64_t kSigA = 0x1122334455667788ULL;
constexpr std::uint64_t kSigB = 0x8877665544332211ULL;
constexpr std::uint64_t kBootA = 0x1010101010101011ULL;
constexpr std::uint64_t kBootB = 0x2020202020202021ULL;
constexpr std::size_t kRoutineCount = 5;
constexpr std::size_t kSelectionRecordBytes = 16;
constexpr std::size_t kSelectionIndexOffset = 8;
constexpr std::size_t kSelectionInverseOffset = 9;
constexpr std::size_t kHashedShmNameLen = 18;
constexpr std::size_t kMultiPagePayloadPadBytes = 32768;
constexpr off_t kUndersizedShmBytes = 8;
constexpr mode_t kTestShmMode = S_IRUSR | S_IWUSR;

// Exceeds host page sizes (4 KiB x86/Linux, 16 KiB Apple Silicon, 64 KiB
// arm64 Linux) so a 1-page SHM object is strictly undersized even on macOS,
// where ftruncate() rounds POSIX SHM lengths up to the host page size.
struct MultiPagePayload {
  std::uint64_t step = 0;
  std::array<std::uint8_t, kMultiPagePayloadPadBytes> padding = {};

  bool operator==(const MultiPagePayload&) const = default;
};
static_assert(sizeof(MultiPagePayload) ==
                  sizeof(std::uint64_t) + kMultiPagePayloadPadBytes &&
              std::is_trivially_copyable_v<MultiPagePayload> &&
              std::has_unique_object_representations_v<MultiPagePayload>);

struct CompactPayload {
  std::uint32_t step = 0;

  bool operator==(const CompactPayload&) const = default;
};
static_assert(sizeof(CompactPayload) == 4 &&
              std::is_trivially_copyable_v<CompactPayload> &&
              std::has_unique_object_representations_v<CompactPayload>);

// Creates an isolated subdirectory inside Bazel's TEST_TMPDIR for the current
// test case and removes it on destruction.
class ScopedSessionDir {
 public:
  ScopedSessionDir() {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const std::string leaf =
        std::string{info->test_suite_name()} + "_" + info->name();
    path_ = std::filesystem::path{::testing::TempDir()} / leaf;
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }

  ~ScopedSessionDir() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }

  ScopedSessionDir(const ScopedSessionDir&) = delete;
  ScopedSessionDir& operator=(const ScopedSessionDir&) = delete;

  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

// Ensures a per-test logical SHM object starts clean and is unlinked afterward.
class ScopedShmObject {
 public:
  ScopedShmObject() {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    object_ = "/autonomous/" + std::string{info->test_suite_name()} + "/" +
              info->name();
    UnlinkProgressShm(object_);
  }

  ~ScopedShmObject() { UnlinkProgressShm(object_); }

  ScopedShmObject(const ScopedShmObject&) = delete;
  ScopedShmObject& operator=(const ScopedShmObject&) = delete;

  std::string_view name() const { return object_; }

 private:
  std::string object_;
};

// Maps a test's existing progress SHM segment so tests can mutate individual
// slot bytes to exercise corruption recovery.
template <typename T>
void MutateProgressShm(std::string_view object_name,
                       void (*mutator)(ProgressFile<T>&)) {
  const std::string shm_name = ProgressShmName(object_name);
  const int fd = ::shm_open(shm_name.c_str(), O_RDWR, 0);
  ASSERT_GE(fd, 0);
  void* mem = ::mmap(nullptr, sizeof(ProgressFile<T>), PROT_READ | PROT_WRITE,
                     MAP_SHARED, fd, 0);
  ::close(fd);
  ASSERT_NE(mem, MAP_FAILED);
  mutator(*static_cast<ProgressFile<T>*>(mem));
  ::munmap(mem, sizeof(ProgressFile<T>));
}

RoutineProgress MakeSampleProgress(std::uint32_t action_index,
                                   std::uint8_t routine_index) {
  RoutineProgress p{};
  p.signature = kSigA;
  p.armed_at_ns = 1'000'000'000LL;
  p.step_started_ns = 1'500'000'000LL;
  p.step_elapsed_ns = 250'000'000LL;
  p.action_index = action_index;
  p.match_number = 42;
  p.routine_index = routine_index;
  p.match_type = 2;
  p.replay_number = 0;
  p.armed = 1;
  p.aborted = 0;
  constexpr std::string_view kEvent = "district_event";
  std::memcpy(p.event_name.data(), kEvent.data(), kEvent.size());
  return p;
}

// ---------------------------------------------------------------------------
// Wire message contract
// ---------------------------------------------------------------------------

TEST(AutonomousMessages, WireLayoutAndTopicsMatchContract) {
  static_assert(sizeof(::autonomous::AutonomousState) == 4);
  static_assert(sizeof(::autonomous::AutonomousStatus) == 1);

  EXPECT_STREQ(::autonomous::topics::kState, "/autonomous/state");
  EXPECT_STREQ(::autonomous::topics::kStatus, "/autonomous/status");

  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::IDLE), 0u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::SPINUP), 1u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::FEED), 2u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::DRIVE), 3u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::HOLD), 4u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::ABORTED), 5u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::INHIBITED), 6u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::RUNNING), 7u);
  EXPECT_EQ(static_cast<std::uint8_t>(::autonomous::Phase::WAIT), 8u);

  const ::autonomous::AutonomousState state(::autonomous::Phase::DRIVE, 3, 300);
  EXPECT_EQ(state.phase(), ::autonomous::Phase::DRIVE);
  EXPECT_EQ(state.routine_index(), 3u);
  EXPECT_EQ(state.step_index(), 300u);

  const ::autonomous::AutonomousStatus status(true);
  EXPECT_TRUE(status.alert_warning_start_pose_mismatch());
}

// ---------------------------------------------------------------------------
// Selection tests
// ---------------------------------------------------------------------------

TEST(Selection, PersistsAcrossReopen) {
  ScopedSessionDir dir;
  {
    Selection sel(dir.path(), kSigA, kRoutineCount, 1);
    EXPECT_TRUE(sel.persisted());
    EXPECT_EQ(sel.get(), 1u);
    sel.set(3);
    EXPECT_EQ(sel.get(), 3u);
  }
  {
    Selection reopened(dir.path(), kSigA, kRoutineCount, 1);
    EXPECT_EQ(reopened.get(), 3u);
  }
}

TEST(Selection, ZeroSignatureFreshFileUsesFallbackNotZero) {
  ScopedSessionDir dir;
  // Freshly zero-extended file has signature=0, index=0, inverse=0 (!= ~0).
  // The inverse byte must reject it and apply fallback.
  Selection sel(dir.path(), /*signature=*/0, kRoutineCount, /*fallback=*/4);
  EXPECT_EQ(sel.get(), 4u);

  Selection reopened(dir.path(), /*signature=*/0, kRoutineCount,
                     /*fallback=*/1);
  EXPECT_EQ(reopened.get(), 4u);
}

TEST(Selection, SignatureMismatchResetsToFallback) {
  ScopedSessionDir dir;
  {
    Selection sel(dir.path(), kSigA, kRoutineCount, 0);
    sel.set(4);
  }
  {
    Selection reopened(dir.path(), kSigB, kRoutineCount, 2);
    EXPECT_EQ(reopened.get(), 2u);
  }
  // Reopening again with the new signature retains the reset fallback.
  {
    Selection after_reset(dir.path(), kSigB, kRoutineCount, 0);
    EXPECT_EQ(after_reset.get(), 2u);
  }
}

TEST(Selection, OutOfRangeIndexResetsToFallback) {
  ScopedSessionDir dir;
  {
    Selection sel(dir.path(), kSigA, kRoutineCount, 0);
    sel.set(4);
  }
  {
    // Shrink count to 3 so index 4 is now out of range.
    Selection reopened(dir.path(), kSigA, /*count=*/3, /*fallback=*/1);
    EXPECT_EQ(reopened.get(), 1u);
  }
  {
    // Zero count rejects every stored index and falls back.
    Selection zero_count(dir.path(), kSigA, /*count=*/0, /*fallback=*/0);
    EXPECT_EQ(zero_count.get(), 0u);
  }
}

TEST(Selection, CorruptedInverseByteResetsToFallback) {
  ScopedSessionDir dir;
  {
    Selection sel(dir.path(), kSigA, kRoutineCount, 0);
    sel.set(3);
  }
  const auto file_path = dir.path() / kSelectionFilename;
  {
    std::fstream file(file_path,
                      std::ios::in | std::ios::out | std::ios::binary);
    ASSERT_TRUE(file.good());
    file.seekp(static_cast<std::streamoff>(kSelectionInverseOffset));
    const char bad_inverse = static_cast<char>(0x00);
    file.write(&bad_inverse, 1);
    file.flush();
    ASSERT_TRUE(file.good());
  }
  {
    Selection reopened(dir.path(), kSigA, kRoutineCount, /*fallback=*/2);
    EXPECT_EQ(reopened.get(), 2u);
  }
  // Verify the file now carries valid index=2 and inverse=~2.
  {
    std::ifstream file(file_path, std::ios::binary);
    std::array<std::uint8_t, kSelectionRecordBytes> raw{};
    file.read(reinterpret_cast<char*>(raw.data()),
              static_cast<std::streamsize>(raw.size()));
    EXPECT_EQ(raw[kSelectionIndexOffset], 2u);
    EXPECT_EQ(raw[kSelectionInverseOffset],
              static_cast<std::uint8_t>(~2u & 0xffu));
  }
}

TEST(Selection, NulloptSessionFallsBackInMemory) {
  Selection sel(std::nullopt, kSigA, kRoutineCount, 2);
  EXPECT_FALSE(sel.persisted());
  EXPECT_EQ(sel.get(), 2u);
  sel.set(4);
  EXPECT_EQ(sel.get(), 4u);
}

TEST(Selection, MissingSessionDirectoryThrows) {
  ScopedSessionDir dir;
  const auto missing = dir.path() / "does_not_exist";
  EXPECT_THROW(Selection(missing, kSigA, kRoutineCount, 0), std::runtime_error);
}

// REQ-RT-06: Selection::get() and set() allocate nothing in steady state.
TEST(Selection, GetAndSetAllocateNothing) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  ScopedSessionDir dir;
  Selection sel(dir.path(), kSigA, kRoutineCount, 0);

  talos::testing::AllocationProbe probe;
  probe.start();
  for (std::uint8_t i = 0; i < 64; ++i) {
    sel.set(i % kRoutineCount);
    const std::uint8_t read_back = sel.get();
    EXPECT_EQ(read_back, i % kRoutineCount);
  }
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

// ---------------------------------------------------------------------------
// ProgressStore<T> tests
// ---------------------------------------------------------------------------

TEST(ProgressStore, RoundTripAcrossReopenAndNewerSequenceWins) {
  ScopedSessionDir dir;
  ScopedShmObject shm;
  const RoutineProgress first = MakeSampleProgress(/*action_index=*/1, 2);
  const RoutineProgress second = MakeSampleProgress(/*action_index=*/3, 2);
  const RoutineProgress third = MakeSampleProgress(/*action_index=*/5, 4);

  {
    ProgressStore<RoutineProgress> store(dir.path(), shm.name());
    EXPECT_TRUE(store.enabled());
    EXPECT_EQ(store.status(), ProgressLoadStatus::kNone);
    EXPECT_FALSE(store.Load().has_value());

    store.Save(first);
    EXPECT_EQ(store.sequence(), 1u);
    // Identical consecutive Save() is deduplicated and does not bump sequence.
    store.Save(first);
    EXPECT_EQ(store.sequence(), 1u);

    store.Save(second);
    EXPECT_EQ(store.sequence(), 2u);
    store.Save(third);
    EXPECT_EQ(store.sequence(), 3u);
  }

  {
    ProgressStore<RoutineProgress> reopened(dir.path(), shm.name());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    EXPECT_EQ(reopened.sequence(), 3u);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(*loaded, third);
  }
}

TEST(ProgressStore, SupportsNonEightByteAlignedPayloadStruct) {
  ScopedSessionDir dir;
  ScopedShmObject shm;
  {
    ProgressStore<CompactPayload> store(dir.path(), shm.name());
    store.Save(CompactPayload{.step = 7});
    store.Save(CompactPayload{.step = 11});
  }
  {
    ProgressStore<CompactPayload> reopened(dir.path(), shm.name());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->step, 11u);
  }
}

TEST(ProgressStore, SingleSlotCorruptionFallsBackToOtherValidSlot) {
  ScopedSessionDir dir;
  ScopedShmObject shm;
  const RoutineProgress p1 = MakeSampleProgress(/*action_index=*/1, 0);
  const RoutineProgress p2 = MakeSampleProgress(/*action_index=*/2, 1);
  const RoutineProgress p3 = MakeSampleProgress(/*action_index=*/3, 2);

  {
    ProgressStore<RoutineProgress> store(dir.path(), shm.name());
    store.Save(p1);  // seq 1 -> slots[1]
    store.Save(p2);  // seq 2 -> slots[0]
  }

  // Corrupt the newer slot (slots[0], seq 2) payload byte.
  MutateProgressShm<RoutineProgress>(
      shm.name(), [](ProgressFile<RoutineProgress>& file) {
        file.slots[0].payload.action_index ^= 0xffu;
      });

  {
    ProgressStore<RoutineProgress> reopened(dir.path(), shm.name());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    EXPECT_EQ(reopened.sequence(), 1u);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(*loaded, p1);

    // Next Save() writes seq 2 into slots[0] (replacing the corrupted slot
    // while keeping intact slots[1] untouched).
    reopened.Save(p3);
    EXPECT_EQ(reopened.sequence(), 2u);
  }

  // Now corrupt slots[1] (older slot) magic and verify slots[0] (p3) survives.
  MutateProgressShm<RoutineProgress>(shm.name(),
                                     [](ProgressFile<RoutineProgress>& file) {
                                       file.slots[1].header.magic ^= 0x1u;
                                     });

  {
    ProgressStore<RoutineProgress> reopened(dir.path(), shm.name());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(*loaded, p3);
  }
}

TEST(ProgressStore, BothSlotsCorruptedReturnsNulloptAndCorruptStatus) {
  ScopedSessionDir dir;
  ScopedShmObject shm;
  {
    ProgressStore<RoutineProgress> store(dir.path(), shm.name());
    store.Save(MakeSampleProgress(1, 0));
    store.Save(MakeSampleProgress(2, 1));
  }

  MutateProgressShm<RoutineProgress>(shm.name(),
                                     [](ProgressFile<RoutineProgress>& file) {
                                       file.slots[0].checksum ^= 0x1ULL;
                                       file.slots[1].header.version += 1u;
                                     });

  {
    ProgressStore<RoutineProgress> reopened(dir.path(), shm.name());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kCorrupt);
    EXPECT_FALSE(reopened.Load().has_value());
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kCorrupt);

    // Writing fresh valid progress heals the store cleanly.
    const RoutineProgress fresh = MakeSampleProgress(9, 3);
    reopened.Save(fresh);
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(*loaded, fresh);
  }
}

TEST(ProgressStore, UndersizedShmObjectIsReplacedAndReportedCorrupt) {
  const long raw_page_bytes = ::sysconf(_SC_PAGESIZE);
  ASSERT_GT(raw_page_bytes, 0);
  ASSERT_LT(static_cast<std::size_t>(raw_page_bytes),
            sizeof(ProgressFile<MultiPagePayload>));

  ScopedSessionDir dir;
  ScopedShmObject shm;
  const std::string shm_name = ProgressShmName(shm.name());
  {
    const int fd = ::shm_open(shm_name.c_str(), O_RDWR | O_CREAT, kTestShmMode);
    ASSERT_GE(fd, 0);
    ASSERT_EQ(::ftruncate(fd, kUndersizedShmBytes), 0);
    ::close(fd);
  }

  ProgressStore<MultiPagePayload> store(dir.path(), shm.name());
  EXPECT_EQ(store.status(), ProgressLoadStatus::kCorrupt);
  EXPECT_FALSE(store.Load().has_value());
  EXPECT_EQ(store.status(), ProgressLoadStatus::kCorrupt);

  MultiPagePayload fresh{};
  fresh.step = 4;
  fresh.padding.back() = 0x5A;
  store.Save(fresh);
  EXPECT_EQ(store.status(), ProgressLoadStatus::kValid);
  const auto loaded = store.Load();
  ASSERT_TRUE(loaded.has_value());
  EXPECT_EQ(*loaded, fresh);
}

TEST(ProgressStore, BootIdMismatchIsRejectedAndNewBootSupersedes) {
  ScopedSessionDir dir;
  ScopedShmObject shm;
  const RoutineProgress prev_boot = MakeSampleProgress(2, 1);
  const RoutineProgress curr_boot = MakeSampleProgress(1, 0);

  {
    ProgressStore<RoutineProgress> old_store(dir.path(), shm.name(), kBootA);
    EXPECT_EQ(old_store.boot_id(), kBootA);
    old_store.Save(prev_boot);
    old_store.Save(MakeSampleProgress(3, 1));
    EXPECT_EQ(old_store.sequence(), 2u);
  }

  {
    ProgressStore<RoutineProgress> new_store(dir.path(), shm.name(), kBootB);
    EXPECT_EQ(new_store.boot_id(), kBootB);
    EXPECT_EQ(new_store.status(), ProgressLoadStatus::kStaleBoot);
    EXPECT_FALSE(new_store.Load().has_value());
    EXPECT_EQ(new_store.status(), ProgressLoadStatus::kStaleBoot);
    // Sequence advances past the stale boot's record so our next Save wins.
    EXPECT_EQ(new_store.sequence(), 2u);
    new_store.Save(curr_boot);
    EXPECT_EQ(new_store.sequence(), 3u);
  }

  {
    ProgressStore<RoutineProgress> reopened(dir.path(), shm.name(), kBootB);
    EXPECT_EQ(reopened.status(), ProgressLoadStatus::kValid);
    const auto loaded = reopened.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(*loaded, curr_boot);
  }
}

TEST(ProgressStore, NulloptSessionDisablesStore) {
  ScopedShmObject shm;
  ProgressStore<RoutineProgress> store(std::nullopt, shm.name());
  EXPECT_FALSE(store.enabled());
  EXPECT_EQ(store.boot_id(), 0u);
  EXPECT_EQ(store.status(), ProgressLoadStatus::kNone);
  EXPECT_FALSE(store.Load().has_value());
  store.Save(MakeSampleProgress(1, 0));
  EXPECT_EQ(store.sequence(), 0u);
  EXPECT_FALSE(store.Load().has_value());
}

TEST(ProgressStore, BootIdIsNonZeroAndStable) {
  const std::uint64_t id1 = BootId();
  const std::uint64_t id2 = BootId();
  EXPECT_NE(id1, 0u);
  EXPECT_EQ(id1, id2);
}

TEST(ProgressStore, ProgressShmNameNamespaceIsolationAndContract) {
  // Unnamespaced form strips leading slashes and replaces interior '/' -> '.'.
  EXPECT_EQ(ProgressShmName("/autonomous/progress", ""),
            "/autonomous.progress");
  EXPECT_EQ(ProgressShmName("///autonomous/progress", ""),
            "/autonomous.progress");

  // Already-hashed names pass through unchanged regardless of namespace.
  EXPECT_EQ(ProgressShmName("/~0123456789abcdef", "ns-a"),
            "/~0123456789abcdef");

  // Namespaced names isolate cleanly into "/~<16 lowercase hex>".
  const std::string ns_a = ProgressShmName("/autonomous/progress", "ns-a");
  const std::string ns_b = ProgressShmName("/autonomous/progress", "ns-b");
  const std::string other_obj = ProgressShmName("/autonomous/other", "ns-a");

  EXPECT_EQ(ns_a.size(), kHashedShmNameLen);
  EXPECT_TRUE(ns_a.starts_with("/~"));
  EXPECT_EQ(ns_b.size(), kHashedShmNameLen);
  EXPECT_TRUE(ns_b.starts_with("/~"));
  EXPECT_NE(ns_a, ns_b);
  EXPECT_NE(ns_a, other_obj);
  EXPECT_EQ(ns_a, ProgressShmName("/autonomous/progress", "ns-a"));

  // Cross-check exact FNV-1a-64 derivation: ns + '\0' + "/autonomous.progress".
  const std::string preimage =
      std::string{"ns-a"} + '\0' + "/autonomous.progress";
  const std::uint64_t expected_hash =
      Fnv1a64(std::as_bytes(std::span<const char>{preimage}));
  constexpr char kHex[] = "0123456789abcdef";
  std::string expected = "/~";
  for (int shift = 60; shift >= 0; shift -= 4) {
    expected.push_back(kHex[(expected_hash >> shift) & 0xfu]);
  }
  EXPECT_EQ(ns_a, expected);
}

// REQ-RT-06: ProgressStore::Save() and Load() allocate nothing in steady state.
TEST(ProgressStore, SaveAndLoadAllocateNothing) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  ScopedSessionDir dir;
  ScopedShmObject shm;
  ProgressStore<RoutineProgress> store(dir.path(), shm.name());

  talos::testing::AllocationProbe probe;
  probe.start();
  for (std::uint32_t step = 0; step < 32; ++step) {
    const RoutineProgress record = MakeSampleProgress(step, 1);
    store.Save(record);
    const auto loaded = store.Load();
    ASSERT_TRUE(loaded.has_value());
    EXPECT_EQ(loaded->action_index, step);
  }
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

// ---------------------------------------------------------------------------
// FieldMirror tests
// ---------------------------------------------------------------------------

TEST(FieldMirror, ValidateFieldRejectsNonPositiveAndNonFinite) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  EXPECT_TRUE(FieldMirror::ValidateField({kFieldLengthM, kFieldWidthM}));
  EXPECT_FALSE(FieldMirror::ValidateField({0.0, kFieldWidthM}));
  EXPECT_FALSE(FieldMirror::ValidateField({kFieldLengthM, 0.0}));
  EXPECT_FALSE(FieldMirror::ValidateField({-1.0, kFieldWidthM}));
  EXPECT_FALSE(FieldMirror::ValidateField({kFieldLengthM, -2.0}));
  EXPECT_FALSE(FieldMirror::ValidateField({nan, kFieldWidthM}));
  EXPECT_FALSE(FieldMirror::ValidateField({kFieldLengthM, nan}));
  EXPECT_FALSE(FieldMirror::ValidateField({inf, kFieldWidthM}));
  EXPECT_FALSE(FieldMirror::ValidateField({kFieldLengthM, -inf}));
}

TEST(FieldMirror, CoordinateBoundsGuard) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double max_dbl = std::numeric_limits<double>::max();

  EXPECT_TRUE(
      FieldMirror::IsUsableCoordinate(-1.5 * kFieldLengthM, kFieldLengthM));
  EXPECT_TRUE(FieldMirror::IsUsableCoordinate(0.0, kFieldLengthM));
  EXPECT_TRUE(FieldMirror::IsUsableCoordinate(kFieldLengthM, kFieldLengthM));
  EXPECT_TRUE(
      FieldMirror::IsUsableCoordinate(1.5 * kFieldLengthM, kFieldLengthM));

  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(-1.5 * kFieldLengthM - 1e-6,
                                               kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.5 * kFieldLengthM + 1e-6,
                                               kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(nan, kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(inf, kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(-inf, kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.0, 0.0));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.0, -kFieldLengthM));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.0, nan));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.0, inf));
  EXPECT_FALSE(FieldMirror::IsUsableCoordinate(1.0, max_dbl));

  const FieldMirror mirror({kFieldLengthM, kFieldWidthM});
  EXPECT_TRUE(mirror.valid());
  EXPECT_TRUE(mirror.IsUsablePose(
      FieldMirror::Pose2d(0.5, FieldMirror::Point2d(3.0, 4.0))));
  EXPECT_FALSE(mirror.IsUsablePose(
      FieldMirror::Pose2d(nan, FieldMirror::Point2d(3.0, 4.0))));
  EXPECT_FALSE(mirror.IsUsablePose(FieldMirror::Pose2d(
      0.0, FieldMirror::Point2d(1.5 * kFieldLengthM + 1.0, 4.0))));
}

TEST(FieldMirror, RotationalFlipInvolutionAndExactValues) {
  const FieldMirror mirror({kFieldLengthM, kFieldWidthM});

  const auto pt = mirror.FlipPoint(2.5, 1.5);
  ASSERT_TRUE(pt.has_value());
  EXPECT_NEAR(pt->x(), -2.5, kCoordEpsM);
  EXPECT_NEAR(pt->y(), -1.5, kCoordEpsM);

  const auto pt_back = mirror.FlipPoint(*pt);
  ASSERT_TRUE(pt_back.has_value());
  EXPECT_NEAR(pt_back->x(), 2.5, kCoordEpsM);
  EXPECT_NEAR(pt_back->y(), 1.5, kCoordEpsM);

  const double angles[] = {0.0,
                           std::numbers::pi / 4.0,
                           std::numbers::pi / 2.0,
                           -std::numbers::pi / 2.0,
                           -3.0 * std::numbers::pi / 4.0,
                           std::numbers::pi,
                           -std::numbers::pi,
                           3.0 * std::numbers::pi,
                           -2.5 * std::numbers::pi};
  for (const double yaw : angles) {
    const auto expected_norm = FieldMirror::NormalizeAngle(yaw);
    ASSERT_TRUE(expected_norm.has_value());

    const auto flipped = mirror.FlipPose(3.25, 2.75, yaw);
    ASSERT_TRUE(flipped.has_value());
    EXPECT_GT(flipped->angle(), -std::numbers::pi);
    EXPECT_LE(flipped->angle(), std::numbers::pi);
    EXPECT_NEAR(flipped->translation().x(), -3.25, kCoordEpsM);
    EXPECT_NEAR(flipped->translation().y(), -2.75, kCoordEpsM);

    const auto se2_flipped = mirror.FlipPose(
        FieldMirror::Pose2d(yaw, FieldMirror::Point2d(3.25, 2.75)));
    ASSERT_TRUE(se2_flipped.has_value());
    EXPECT_NEAR(se2_flipped->translation().x(), flipped->translation().x(),
                kCoordEpsM);
    EXPECT_NEAR(se2_flipped->translation().y(), flipped->translation().y(),
                kCoordEpsM);
    EXPECT_NEAR(se2_flipped->angle(), flipped->angle(), kAngleEpsRad);

    const auto round_trip = mirror.FlipPose(*flipped);
    ASSERT_TRUE(round_trip.has_value());
    EXPECT_NEAR(round_trip->translation().x(), 3.25, kCoordEpsM);
    EXPECT_NEAR(round_trip->translation().y(), 2.75, kCoordEpsM);
    EXPECT_NEAR(round_trip->angle(), *expected_norm, kAngleEpsRad);
  }
}

TEST(FieldMirror, ReflectionMirrorInvolutionAndExactValues) {
  const FieldMirror mirror({kFieldLengthM, kFieldWidthM});

  const auto pt = mirror.MirrorPoint(2.5, 1.5);
  ASSERT_TRUE(pt.has_value());
  EXPECT_NEAR(pt->x(), -2.5, kCoordEpsM);
  EXPECT_NEAR(pt->y(), 1.5, kCoordEpsM);

  const auto pt_back = mirror.MirrorPoint(*pt);
  ASSERT_TRUE(pt_back.has_value());
  EXPECT_NEAR(pt_back->x(), 2.5, kCoordEpsM);
  EXPECT_NEAR(pt_back->y(), 1.5, kCoordEpsM);

  // Headings along +Y and -Y are invariant under reflection across x = 0.
  const auto plus_y = mirror.MirrorPose(1.0, 2.0, std::numbers::pi / 2.0);
  ASSERT_TRUE(plus_y.has_value());
  EXPECT_NEAR(plus_y->angle(), std::numbers::pi / 2.0, kAngleEpsRad);

  const auto minus_y = mirror.MirrorPose(1.0, 2.0, -std::numbers::pi / 2.0);
  ASSERT_TRUE(minus_y.has_value());
  EXPECT_NEAR(minus_y->angle(), -std::numbers::pi / 2.0, kAngleEpsRad);

  // Heading along +X flips to +pi (facing -X).
  const auto plus_x = mirror.MirrorPose(1.0, 2.0, 0.0);
  ASSERT_TRUE(plus_x.has_value());
  EXPECT_NEAR(plus_x->angle(), std::numbers::pi, kAngleEpsRad);

  const double angles[] = {0.0,
                           std::numbers::pi / 6.0,
                           std::numbers::pi / 2.0,
                           -std::numbers::pi / 2.0,
                           -std::numbers::pi / 3.0,
                           std::numbers::pi,
                           -std::numbers::pi,
                           3.0 * std::numbers::pi,
                           -2.5 * std::numbers::pi};
  for (const double yaw : angles) {
    const auto expected_norm = FieldMirror::NormalizeAngle(yaw);
    ASSERT_TRUE(expected_norm.has_value());

    const auto mirrored = mirror.MirrorPose(4.5, 6.25, yaw);
    ASSERT_TRUE(mirrored.has_value());
    EXPECT_GT(mirrored->angle(), -std::numbers::pi);
    EXPECT_LE(mirrored->angle(), std::numbers::pi);
    EXPECT_NEAR(mirrored->translation().x(), -4.5, kCoordEpsM);
    EXPECT_NEAR(mirrored->translation().y(), 6.25, kCoordEpsM);

    const auto se2_mirrored = mirror.MirrorPose(
        FieldMirror::Pose2d(yaw, FieldMirror::Point2d(4.5, 6.25)));
    ASSERT_TRUE(se2_mirrored.has_value());
    EXPECT_NEAR(se2_mirrored->translation().x(), mirrored->translation().x(),
                kCoordEpsM);
    EXPECT_NEAR(se2_mirrored->translation().y(), mirrored->translation().y(),
                kCoordEpsM);
    EXPECT_NEAR(se2_mirrored->angle(), mirrored->angle(), kAngleEpsRad);

    const auto round_trip = mirror.MirrorPose(*mirrored);
    ASSERT_TRUE(round_trip.has_value());
    EXPECT_NEAR(round_trip->translation().x(), 4.5, kCoordEpsM);
    EXPECT_NEAR(round_trip->translation().y(), 6.25, kCoordEpsM);
    EXPECT_NEAR(round_trip->angle(), *expected_norm, kAngleEpsRad);
  }
}

TEST(FieldMirror, RejectsNonFiniteInputsInvalidFieldAndOverflow) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double max_dbl = std::numeric_limits<double>::max();

  const FieldMirror valid_mirror({kFieldLengthM, kFieldWidthM});
  EXPECT_FALSE(valid_mirror.FlipPoint(nan, 1.0).has_value());
  EXPECT_FALSE(valid_mirror.FlipPoint(1.0, inf).has_value());
  EXPECT_FALSE(valid_mirror.FlipPoint(1.0, -inf).has_value());
  EXPECT_FALSE(valid_mirror.FlipPose(1.0, 2.0, nan).has_value());
  EXPECT_FALSE(valid_mirror.FlipPose(1.0, 2.0, inf).has_value());
  EXPECT_FALSE(valid_mirror.FlipPose(nan, 2.0, 0.0).has_value());
  EXPECT_FALSE(valid_mirror.MirrorPoint(nan, 1.0).has_value());
  EXPECT_FALSE(valid_mirror.MirrorPoint(inf, 1.0).has_value());
  EXPECT_FALSE(valid_mirror.MirrorPose(1.0, 2.0, nan).has_value());
  EXPECT_FALSE(valid_mirror.MirrorPose(1.0, 2.0, -inf).has_value());
  EXPECT_FALSE(FieldMirror::NormalizeAngle(nan).has_value());
  EXPECT_FALSE(FieldMirror::NormalizeAngle(inf).has_value());

  const FieldMirror invalid_mirror({0.0, kFieldWidthM});
  EXPECT_FALSE(invalid_mirror.valid());
  EXPECT_FALSE(invalid_mirror.IsUsablePoint(1.0, 1.0));
  EXPECT_FALSE(invalid_mirror.FlipPoint(1.0, 1.0).has_value());
  EXPECT_FALSE(invalid_mirror.FlipPose(1.0, 1.0, 0.0).has_value());
  EXPECT_FALSE(invalid_mirror.MirrorPoint(1.0, 1.0).has_value());
  EXPECT_FALSE(invalid_mirror.MirrorPose(1.0, 1.0, 0.0).has_value());

  // Flips about the origin only negate, so no finite point overflows.
  const FieldMirror huge_field({max_dbl, max_dbl});
  const auto flipped = huge_field.FlipPoint(-max_dbl, 0.0);
  ASSERT_TRUE(flipped.has_value());
  EXPECT_EQ(flipped->x(), max_dbl);
  const auto mirrored = huge_field.MirrorPoint(-max_dbl, 0.0);
  ASSERT_TRUE(mirrored.has_value());
  EXPECT_EQ(mirrored->x(), max_dbl);
}

}  // namespace
}  // namespace frc::autonomous
