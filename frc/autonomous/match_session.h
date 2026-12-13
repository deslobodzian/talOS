#pragma once

// Match-safety harness for FRC autonomous routines.
//
// Wraps Selection, ProgressStore, and FieldMirror to enforce:
//  - disabled-only, edge-triggered POV routine selection with session backing
//  - write-ahead shared-memory progress so a same-match restart never refires
//  - FMS match-key & autonomous_period_us new-match detection
//  - start-pose tolerance gating & start-pose mismatch warning
//
// Owns no topics, target lanes, or DriverStation handles.

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <type_traits>

#include "frc/autonomous/field_mirror.h"
#include "frc/autonomous/progress.h"
#include "frc/autonomous/selection.h"
#include "frc/trajectory/alliance_flip.h"
#include "geometry/geometry_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace frc::autonomous {

inline constexpr int kDefaultAutonomousPeriodUs = 20000000;
inline constexpr int kDefaultSelectionPort = 0;
inline constexpr int kDefaultSelectionPov = 0;
inline constexpr int kDefaultSelectionNextDir = 2;
inline constexpr int kDefaultSelectionPreviousDir = 6;
inline constexpr double kDefaultStartPoseToleranceM = 0.5;
inline constexpr double kDefaultStartHeadingToleranceRad = 0.35;
inline constexpr std::size_t kMatchProgressReservedBytes = 4;
inline constexpr std::size_t kMatchProgressBytes = 88;

// Padding-free 88-byte payload stored in ProgressStore<MatchProgress> under
// kProgressObject ("/autonomous/progress").
struct MatchProgress {
  std::uint64_t signature = 0;
  std::int64_t armed_at_ns = 0;
  std::int64_t action_started_ns = 0;
  std::int64_t drive_started_ns = 0;
  std::int64_t user_elapsed_ns = 0;
  std::uint32_t action = 0;
  std::uint16_t match_number = 0;
  std::uint8_t routine = 0;
  std::uint8_t match_type = 0;
  std::uint8_t replay_number = 0;
  std::uint8_t armed = 0;
  std::uint8_t aborted = 0;
  std::uint8_t alliance = 0;  // talos::driver_station::Alliance; 0 = kUnknown
  std::array<std::uint8_t, kMatchProgressReservedBytes> reserved{};
  std::array<char, talos::driver_station::kMaxEventNameLength> event_name{};

  bool operator==(const MatchProgress&) const = default;
};
static_assert(sizeof(MatchProgress) == kMatchProgressBytes &&
                  std::is_trivially_copyable_v<MatchProgress> &&
                  std::has_unique_object_representations_v<MatchProgress>,
              "MatchProgress is hashed bytewise and must have no padding");

// Tracks active action time across ticks without counting disabled or
// disconnected intervals. Persisted in MatchProgress::user_elapsed_ns.
class ActiveTimer {
 public:
  void BeginTick(talos::Time now) noexcept;
  void MarkActive(talos::Time now) noexcept;
  void Reset() noexcept;
  void RestoreElapsed(talos::Duration elapsed) noexcept;

  bool Completed(talos::Duration target) const noexcept {
    return elapsed_ >= target;
  }
  talos::Duration elapsed() const noexcept { return elapsed_; }
  bool active() const noexcept { return active_; }

 private:
  talos::Duration elapsed_{};
  talos::Time last_update_{};
  bool active_ = false;
};

struct StartPose {
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
};

struct StartPoseCheck {
  std::optional<StartPose> pose;
  double pose_tolerance_m = kDefaultStartPoseToleranceM;
  double heading_tolerance_rad = kDefaultStartHeadingToleranceRad;
};

struct MatchKey {
  talos::driver_station::MatchType type{};
  std::uint16_t number = 0;
  std::uint8_t replay = 0;
  std::array<char, talos::driver_station::kMaxEventNameLength> event{};

  bool operator==(const MatchKey&) const = default;
  static MatchKey Of(const talos::driver_station::FmsData& fms) noexcept;
  static MatchKey Of(const MatchProgress& progress) noexcept;
};

struct MatchSessionConfig {
  talos::Duration autonomous_period{};
  talos::Duration command_timeout{};
  int selection_port = kDefaultSelectionPort;
  int selection_pov = kDefaultSelectionPov;
  int selection_next = kDefaultSelectionNextDir;
  int selection_previous = kDefaultSelectionPreviousDir;
  std::uint64_t routine_signature = 0;
  std::size_t routine_count = 0;
  std::uint8_t default_routine = 0;
  frc::trajectory::AllianceFlip alliance_flip =
      frc::trajectory::AllianceFlip::kRotate;
  std::string progress_object{kProgressObject};
};

struct RestoreDecision {
  enum class Outcome : std::uint8_t { kNone, kRestored, kHoldForMatch };
  Outcome outcome = Outcome::kNone;
  MatchProgress progress{};
};

class MatchSession {
 public:
  static std::uint64_t ComputeRoutineSignature(
      std::span<const std::string> names) noexcept;

  static MatchSessionConfig LoadConfig(const talos::Node& node,
                                       std::uint64_t signature,
                                       std::size_t routine_count,
                                       std::uint8_t default_routine,
                                       talos::Duration command_timeout);

  MatchSession(const std::optional<std::filesystem::path>& session_dir,
               const MatchSessionConfig& config,
               const FieldMirror& field_mirror);

  MatchSession(const MatchSession&) = delete;
  MatchSession& operator=(const MatchSession&) = delete;
  MatchSession(MatchSession&&) = delete;
  MatchSession& operator=(MatchSession&&) = delete;

  void OnDriverStationDisconnected() noexcept { selection_seeded_ = false; }

  // Runs once on the first connected Driver Station packet. Treats kNone,
  // kStaleBoot, and unarmed kValid records as clean startup (stay INHIBITED);
  // treats kCorrupt or mismatched signature/indices as HoldForMatch.
  RestoreDecision CheckRestore(
      const talos::DriverStation& ds, talos::Time now,
      std::span<const std::size_t> routine_step_counts) noexcept;

  void AdoptFmsMatchIfMissing(const talos::DriverStation& ds,
                              bool armed) noexcept;
  void UpdateSelection(const talos::DriverStation& ds) noexcept;
  // Selects a routine directly while disabled and unarmed (e.g., from
  // /autonomous/command/select). Fails closed while enabled, armed, or out of
  // range (REQ-SAFE-49).
  bool SelectRoutine(std::uint8_t index, const talos::DriverStation& ds,
                     bool armed) noexcept;
  bool IsNewMatch(const talos::DriverStation& ds,
                  talos::Time now) const noexcept;

  bool PoseWithinStartTolerance(const StartPoseCheck& check, bool red,
                                const geometry::Pose2d& pose) const noexcept;
  bool ShouldWarnStartPoseMismatch(const talos::DriverStation& ds,
                                   const StartPoseCheck& selected_check,
                                   bool has_usable_pose,
                                   const geometry::Pose2d* pose) const noexcept;
  bool CanArmAtStartPose(const talos::DriverStation& ds,
                         const StartPoseCheck& selected_check,
                         bool has_usable_pose,
                         const geometry::Pose2d* pose) const noexcept;

  void Arm(const talos::DriverStation& ds, talos::Time now) noexcept;
  void HoldForMatch(const talos::DriverStation& ds, talos::Time now) noexcept;
  void ResumeGeneration(const talos::DriverStation& ds) noexcept;
  void Reset() noexcept {
    generation_ = 0;
    alliance_ = talos::driver_station::Alliance::kUnknown;
  }

  bool HasGenerationChanged(const talos::DriverStation& ds) const noexcept {
    return generation_ != ds.data().mode_since_us;
  }

  void Persist(bool inhibited, bool armed, bool aborted,
               std::size_t action_index, talos::Time action_started,
               talos::Time drive_started, talos::Duration user_elapsed,
               bool user_active) noexcept;

  std::uint8_t selected_routine() const noexcept { return selection_.get(); }
  std::uint8_t latched_routine() const noexcept { return latched_routine_; }
  std::uint8_t reported_routine(bool armed) const noexcept {
    return armed ? latched_routine_ : selection_.get();
  }
  bool red() const noexcept {
    return alliance_ == talos::driver_station::Alliance::kRed;
  }
  talos::driver_station::Alliance alliance() const noexcept {
    return alliance_;
  }

 private:
  bool IsNewMatchFor(const talos::DriverStation& ds, talos::Time now,
                     talos::Time armed_at,
                     const MatchKey& match) const noexcept;

  MatchSessionConfig config_;
  FieldMirror field_mirror_;
  Selection selection_;
  ProgressStore<MatchProgress> progress_;
  ProgressLoadStatus initial_status_ = ProgressLoadStatus::kNone;
  std::optional<MatchProgress> initial_progress_;
  bool restore_checked_ = false;
  bool selection_seeded_ = false;
  bool next_was_pressed_ = false;
  bool previous_was_pressed_ = false;
  std::uint8_t latched_routine_ = 0;
  std::uint64_t generation_ = 0;
  talos::Time armed_at_{};
  MatchKey match_{};
  talos::driver_station::Alliance alliance_ =
      talos::driver_station::Alliance::kUnknown;
};

}  // namespace frc::autonomous
