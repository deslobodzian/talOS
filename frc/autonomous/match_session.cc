#include "frc/autonomous/match_session.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>

#include "frc/autonomous/params.h"
#include "frc/trajectory/alliance_flip.h"
#include "talOS/geometry/se2.h"

namespace frc::autonomous {
namespace {

constexpr int kMaxJoystickPortIndex = 5;
constexpr int kMaxPovIndex = 3;
constexpr int kPovDirectionCount = 8;
constexpr int kDegreesPerPovStep = 45;
constexpr int kFullCircleDeg = 360;
constexpr std::uint64_t kFnv1a64Prime = 1099511628211ULL;
constexpr std::uint64_t kRoutineSignatureSeparator = 0xffULL;

bool ValidPovDirection(int value) noexcept {
  return value >= 0 && value < kPovDirectionCount;
}

bool ValidCompassAngleDeg(int value) noexcept {
  return value >= 0 && value < kFullCircleDeg &&
         value % kDegreesPerPovStep == 0;
}

struct ResolvedPovDirection {
  int direction_index = 0;
  std::string_view active_key;
};

ResolvedPovDirection LoadPovDirectionParam(const talos::Node& node,
                                           std::string_view index_key,
                                           std::string_view deg_key,
                                           int default_direction) {
  const std::optional<int> index_val = node.optional_param<int>(index_key);
  const std::optional<int> deg_val = node.optional_param<int>(deg_key);
  if (index_val.has_value() && deg_val.has_value()) {
    BadParameter(node, deg_key,
                 "cannot be set alongside " + std::string{index_key});
  }
  if (deg_val.has_value()) {
    if (!ValidCompassAngleDeg(*deg_val)) {
      BadParameter(node, deg_key,
                   "must be a compass angle (0, 45, 90, 135, 180, 225, 270, "
                   "315)");
    }
    return ResolvedPovDirection{
        .direction_index = *deg_val / kDegreesPerPovStep,
        .active_key = deg_key,
    };
  }
  const int dir = index_val.value_or(default_direction);
  if (!ValidPovDirection(dir)) {
    BadParameter(node, index_key, "must be in [0, 7]");
  }
  return ResolvedPovDirection{
      .direction_index = dir,
      .active_key = index_key,
  };
}

bool IsKnownAlliance(talos::driver_station::Alliance alliance) noexcept {
  return alliance == talos::driver_station::Alliance::kBlue ||
         alliance == talos::driver_station::Alliance::kRed;
}

bool IsValidAllianceValue(std::uint8_t raw) noexcept {
  const auto alliance = static_cast<talos::driver_station::Alliance>(raw);
  return alliance == talos::driver_station::Alliance::kUnknown ||
         IsKnownAlliance(alliance);
}

}  // namespace

void ActiveTimer::BeginTick(talos::Time now) noexcept {
  if (active_ && now >= last_update_) {
    elapsed_ += now - last_update_;
  }
  active_ = false;
}

void ActiveTimer::MarkActive(talos::Time now) noexcept {
  active_ = true;
  last_update_ = now;
}

void ActiveTimer::Reset() noexcept {
  active_ = false;
  elapsed_ = talos::Duration::zero();
}

void ActiveTimer::RestoreElapsed(talos::Duration elapsed) noexcept {
  active_ = false;
  elapsed_ =
      elapsed > talos::Duration::zero() ? elapsed : talos::Duration::zero();
}

MatchKey MatchKey::Of(const talos::driver_station::FmsData& fms) noexcept {
  MatchKey key{fms.match_type, fms.match_number, fms.replay_number, {}};
  std::copy_n(fms.event_name, ::strnlen(fms.event_name, sizeof fms.event_name),
              key.event.begin());
  return key;
}

MatchKey MatchKey::Of(const MatchProgress& progress) noexcept {
  MatchKey key{
      static_cast<talos::driver_station::MatchType>(progress.match_type),
      progress.match_number,
      progress.replay_number,
      {}};
  std::copy_n(progress.event_name.data(),
              ::strnlen(progress.event_name.data(), progress.event_name.size()),
              key.event.begin());
  return key;
}

std::uint64_t MatchSession::ComputeRoutineSignature(
    std::span<const std::string> names) noexcept {
  std::uint64_t hash = kFnv1a64OffsetBasis;
  for (const std::string& name : names) {
    for (const unsigned char c : name) {
      hash = (hash ^ c) * kFnv1a64Prime;
    }
    hash = (hash ^ kRoutineSignatureSeparator) * kFnv1a64Prime;
  }
  return hash;
}

MatchSessionConfig MatchSession::LoadConfig(const talos::Node& node,
                                            std::uint64_t signature,
                                            std::size_t routine_count,
                                            std::uint8_t default_routine,
                                            talos::Duration command_timeout) {
  MatchSessionConfig cfg{};
  cfg.autonomous_period = std::chrono::microseconds{PositiveIntParam(
      node, "autonomous_period_us", kDefaultAutonomousPeriodUs)};
  cfg.command_timeout = command_timeout;
  cfg.selection_port =
      node.param("selection_port_index", kDefaultSelectionPort);
  cfg.selection_pov = node.param("selection_pov_index", kDefaultSelectionPov);
  const ResolvedPovDirection next =
      LoadPovDirectionParam(node, "selection_next_direction_index",
                            "selection_next_deg", kDefaultSelectionNextDir);
  const ResolvedPovDirection previous = LoadPovDirectionParam(
      node, "selection_previous_direction_index", "selection_previous_deg",
      kDefaultSelectionPreviousDir);
  cfg.selection_next = next.direction_index;
  cfg.selection_previous = previous.direction_index;
  cfg.routine_signature = signature;
  cfg.routine_count = routine_count;
  cfg.default_routine = default_routine;

  if (cfg.selection_port < 0 || cfg.selection_port > kMaxJoystickPortIndex) {
    BadParameter(node, "selection_port_index", "must be in [0, 5]");
  }
  if (cfg.selection_pov < 0 || cfg.selection_pov > kMaxPovIndex) {
    BadParameter(node, "selection_pov_index", "must be in [0, 3]");
  }
  if (cfg.selection_next == cfg.selection_previous) {
    BadParameter(node, previous.active_key,
                 "must differ from " + std::string{next.active_key});
  }
  return cfg;
}

MatchSession::MatchSession(
    const std::optional<std::filesystem::path>& session_dir,
    const MatchSessionConfig& config, const FieldMirror& field_mirror)
    : config_(config),
      field_mirror_(field_mirror),
      selection_(session_dir, config.routine_signature, config.routine_count,
                 config.default_routine),
      progress_(session_dir, config.progress_object.empty()
                                 ? kProgressObject
                                 : std::string_view{config.progress_object}) {
  initial_progress_ = progress_.Load();
  initial_status_ = progress_.status();
}

RestoreDecision MatchSession::CheckRestore(
    const talos::DriverStation& ds, talos::Time now,
    std::span<const std::size_t> routine_step_counts) noexcept {
  if (restore_checked_) return {};
  restore_checked_ = true;

  using Status = ProgressLoadStatus;
  if (initial_status_ == Status::kNone ||
      initial_status_ == Status::kStaleBoot) {
    return {};
  }
  if (initial_status_ == Status::kCorrupt) {
    HoldForMatch(ds, now);
    return RestoreDecision{.outcome = RestoreDecision::Outcome::kHoldForMatch};
  }
  // ProgressStore returns kValid for any intact record from this boot,
  // including an unarmed record cleared by a previous match; treat unarmed
  // records identically to kNone (stay INHIBITED).
  if (!initial_progress_ || !initial_progress_->armed) {
    return {};
  }
  const MatchProgress& p = *initial_progress_;
  if (p.signature != config_.routine_signature ||
      p.routine >= routine_step_counts.size() ||
      p.action >= routine_step_counts[p.routine] ||
      !IsValidAllianceValue(p.alliance)) {
    HoldForMatch(ds, now);
    return RestoreDecision{.outcome = RestoreDecision::Outcome::kHoldForMatch};
  }
  const talos::Time candidate_armed = talos::Time::from_nanos(p.armed_at_ns);
  const MatchKey candidate_match = MatchKey::Of(p);
  if (now < candidate_armed ||
      IsNewMatchFor(ds, now, candidate_armed, candidate_match)) {
    return {};
  }
  const auto saved_alliance =
      static_cast<talos::driver_station::Alliance>(p.alliance);
  const auto ds_alliance = ds.alliance();
  const bool saved_known = IsKnownAlliance(saved_alliance);
  const bool ds_known = IsKnownAlliance(ds_alliance);
  if (saved_known && ds_known && saved_alliance != ds_alliance) {
    HoldForMatch(ds, now);
    return RestoreDecision{.outcome = RestoreDecision::Outcome::kHoldForMatch};
  }
  armed_at_ = candidate_armed;
  match_ = candidate_match;
  latched_routine_ = p.routine;
  // Keep the persisted alliance when DS reconnects with kUnknown so a
  // Red-alliance restart never silently resets to Blue.
  alliance_ = saved_known ? saved_alliance
              : ds_known  ? ds_alliance
                          : talos::driver_station::Alliance::kUnknown;
  generation_ = 0;
  return RestoreDecision{
      .outcome = RestoreDecision::Outcome::kRestored,
      .progress = p,
  };
}

void MatchSession::AdoptFmsMatchIfMissing(const talos::DriverStation& ds,
                                          bool armed) noexcept {
  if (armed && match_ == MatchKey{}) {
    match_ = MatchKey::Of(ds.data().fms);
  }
}

void MatchSession::UpdateSelection(const talos::DriverStation& ds) noexcept {
  if (config_.routine_count == 0) return;
  const auto stick = ds.joystick(config_.selection_port);
  if (!stick.connected()) {
    selection_seeded_ = false;
    return;
  }
  const bool next = stick.pov(config_.selection_pov) ==
                    config_.selection_next * kDegreesPerPovStep;
  const bool previous = stick.pov(config_.selection_pov) ==
                        config_.selection_previous * kDegreesPerPovStep;
  // Any disabled mode: FMS holds the robot disabled-autonomous pre-match.
  if (selection_seeded_ && !ds.enabled()) {
    const int step =
        (next && !next_was_pressed_) - (previous && !previous_was_pressed_);
    if (step != 0) {
      const int count = static_cast<int>(config_.routine_count);
      selection_.set(
          static_cast<std::uint8_t>((selection_.get() + step + count) % count));
    }
  }
  next_was_pressed_ = next;
  previous_was_pressed_ = previous;
  selection_seeded_ = true;
}

bool MatchSession::SelectRoutine(std::uint8_t index,
                                 const talos::DriverStation& ds,
                                 bool armed) noexcept {
  if (!ds.connected() || armed || ds.enabled() ||
      index >= config_.routine_count) {
    return false;
  }
  selection_.set(index);
  return true;
}

bool MatchSession::IsNewMatch(const talos::DriverStation& ds,
                              talos::Time now) const noexcept {
  return IsNewMatchFor(ds, now, armed_at_, match_);
}

bool MatchSession::IsNewMatchFor(const talos::DriverStation& ds,
                                 talos::Time now, talos::Time armed_at,
                                 const MatchKey& match) const noexcept {
  const auto& fms = ds.data().fms;
  const bool attached = (fms.flags & talos::driver_station::kDsAttached) != 0;
  const auto key = MatchKey::Of(fms);
  return (attached && (ds.teleop() || ds.test())) ||
         (key != MatchKey{} && match != MatchKey{} && key != match) ||
         now - armed_at >= config_.autonomous_period;
}

bool MatchSession::PoseWithinStartTolerance(
    const StartPoseCheck& check, bool red,
    const geometry::Pose2d& pose) const noexcept {
  if (!check.pose) return true;
  if (!std::isfinite(pose.x_m()) || !std::isfinite(pose.y_m()) ||
      !std::isfinite(pose.yaw_rad())) {
    return false;
  }
  using talos::geometry::SE2;
  SE2<double> expected{check.pose->yaw_rad,
                       SE2<double>::Vector2{check.pose->x_m, check.pose->y_m}};
  if (red) {
    const auto flipped = frc::trajectory::TryFlipPose(
        check.pose->x_m, check.pose->y_m, check.pose->yaw_rad,
        config_.alliance_flip, field_mirror_.dimensions());
    if (!flipped) return false;
    expected = *flipped;
  }
  const double dist_m = std::hypot(pose.x_m() - expected.translation().x(),
                                   pose.y_m() - expected.translation().y());
  const auto yaw_diff =
      FieldMirror::NormalizeAngle(pose.yaw_rad() - expected.angle());
  if (!std::isfinite(dist_m) || !yaw_diff) return false;
  return dist_m <= check.pose_tolerance_m &&
         std::abs(*yaw_diff) <= check.heading_tolerance_rad;
}

bool MatchSession::ShouldWarnStartPoseMismatch(
    const talos::DriverStation& ds, const StartPoseCheck& selected_check,
    bool has_usable_pose, const geometry::Pose2d* pose) const noexcept {
  if (ds.enabled() || !selected_check.pose || !has_usable_pose ||
      pose == nullptr) {
    return false;
  }
  const auto alliance = ds.alliance();
  if (!IsKnownAlliance(alliance)) return false;
  return !PoseWithinStartTolerance(
      selected_check, alliance == talos::driver_station::Alliance::kRed, *pose);
}

bool MatchSession::CanArmAtStartPose(
    const talos::DriverStation& ds, const StartPoseCheck& selected_check,
    bool has_usable_pose, const geometry::Pose2d* pose) const noexcept {
  if (!selected_check.pose) return true;
  if (!has_usable_pose || pose == nullptr) return false;
  const auto alliance = ds.alliance();
  if (!IsKnownAlliance(alliance)) return false;
  return PoseWithinStartTolerance(
      selected_check, alliance == talos::driver_station::Alliance::kRed, *pose);
}

void MatchSession::Arm(const talos::DriverStation& ds,
                       talos::Time now) noexcept {
  generation_ = ds.data().mode_since_us;
  armed_at_ = now;
  match_ = MatchKey::Of(ds.data().fms);
  const auto ds_alliance = ds.alliance();
  alliance_ = IsKnownAlliance(ds_alliance)
                  ? ds_alliance
                  : talos::driver_station::Alliance::kUnknown;
  latched_routine_ = selection_.get();
}

void MatchSession::HoldForMatch(const talos::DriverStation& ds,
                                talos::Time now) noexcept {
  latched_routine_ = selection_.get();
  armed_at_ = now;
  match_ = MatchKey::Of(ds.data().fms);
  alliance_ = talos::driver_station::Alliance::kUnknown;
  generation_ = 0;
}

void MatchSession::ResumeGeneration(const talos::DriverStation& ds) noexcept {
  generation_ = ds.data().mode_since_us;
}

void MatchSession::Persist(bool inhibited, bool armed, bool aborted,
                           std::size_t action_index, talos::Time action_started,
                           talos::Time drive_started,
                           talos::Duration user_elapsed,
                           bool user_active) noexcept {
  // INHIBITED writes nothing: the predecessor's record stays until this
  // process observes a clean disabled/non-auto state.
  if (inhibited) return;
  MatchProgress p{};
  if (armed) {
    p.armed = 1;
    p.aborted = aborted ? 1 : 0;
    p.alliance = static_cast<std::uint8_t>(alliance_);
    p.signature = config_.routine_signature;
    p.armed_at_ns = armed_at_.nanos();
    p.action_started_ns = action_started.nanos();
    p.drive_started_ns = drive_started.nanos();
    // An active timed action commanded this tick counts as elapsed until its
    // lane goes stale (command_timeout_us), so a restart never exceeds target.
    p.user_elapsed_ns = (user_elapsed + (user_active ? config_.command_timeout
                                                     : talos::Duration{}))
                            .count();
    p.action = static_cast<std::uint32_t>(action_index);
    p.routine = latched_routine_;
    p.match_type = static_cast<std::uint8_t>(match_.type);
    p.match_number = match_.number;
    p.replay_number = match_.replay;
    p.event_name = match_.event;
  }
  progress_.Save(p);
}

}  // namespace frc::autonomous
