#pragma once

// Fail-closed, zero-allocation (REQ-RT-06) autonomous routine executor.
// Routine parsing, asset/action resolution, split extraction, and red-alliance
// flipping happen in Compile()/construction; Start/ResumeAt/Step/Cancel/Reset
// index fixed tables with zero heap allocations.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "frc/autonomous/action.h"
#include "frc/autonomous/field_mirror.h"
#include "frc/trajectory/holonomic_follower.h"
#include "frc/trajectory/mpcc_controller.h"
#include "frc/trajectory/routine_grammar.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/straight_line.h"
#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {

inline constexpr std::size_t kMaxBackgroundActions = 16;
inline constexpr std::size_t kMaxCompoundBranches =
    frc::trajectory::kMaxCompoundBranches;
inline constexpr std::size_t kInvalidAssetIndex = static_cast<std::size_t>(-1);

inline constexpr double kDefaultStraightLineMaxLinearMps = 3.0;
inline constexpr double kDefaultStraightLineMaxLinearAccelMps2 = 4.0;
inline constexpr double kDefaultStraightLineMaxAngularRadps = 3.0;
inline constexpr double kDefaultStraightLineMaxAngularAccelRadps2 = 6.0;

// Startup-owned asset catalog copied (and pre-flipped when `field_mirror` is
// set) into each CompiledRoutine by RoutineRunner::Compile().
struct RoutineAssets {
  std::map<std::string, frc::trajectory::SpatialPath, std::less<>> paths;
  std::map<std::string, frc::trajectory::Trajectory, std::less<>> trajectories;
  std::map<std::string, talos::geometry::SE2<double>, std::less<>> poses;
  // Slower top speed, m/s, for `drive_to` some of `poses` (onto a game piece,
  // say); the others use RoutineMotionConfig::straight_line's.
  std::map<std::string, double, std::less<>> pose_max_linear_mps;
  // How close, m, `drive_to` must come to some of `poses` to have arrived, when
  // that is closer than RoutineMotionConfig::follower's position_tolerance_m.
  std::map<std::string, double, std::less<>> pose_position_tolerance_m;
  std::optional<FieldMirror> field_mirror;
  frc::trajectory::AllianceFlip alliance_flip =
      frc::trajectory::AllianceFlip::kRotate;
  // Extra subsystem names accepted by `stop <subsystem>`.
  std::vector<std::string> subsystems;
  // Non-owning pointer; must outlive any RoutineRunner executing its actions.
  ActionRegistry* actions = nullptr;
};

// Motion controller parameters and optional subsystem-lane stop hook.
// Constructed once at startup; validated by RoutineRunner's constructor.
struct RoutineMotionConfig {
  frc::trajectory::MpccConfig mpcc{};
  frc::trajectory::FollowerConfig follower{};
  frc::trajectory::StraightLineLimits straight_line{
      .max_linear_mps = kDefaultStraightLineMaxLinearMps,
      .max_linear_accel_mps2 = kDefaultStraightLineMaxLinearAccelMps2,
      .max_angular_radps = kDefaultStraightLineMaxAngularRadps,
      .max_angular_accel_radps2 = kDefaultStraightLineMaxAngularAccelRadps2,
  };
  // Optional callback invoked for `stop <subsystem>` or
  // `stop <subsystem>:<source>` lane releases (`source` is empty when omitted).
  std::function<void(std::string_view subsystem, std::string_view source)>
      on_stop_subsystem;
  // Velocity-explained pose jump thresholds for `drive_to` replanning
  // (0.0 disables jump replanning on that axis).
  double drive_to_replan_step_m = 0.0;
  double drive_to_replan_step_rad = 0.0;
  // Optional phase tag reported for steps containing a motion branch.
  std::optional<std::uint8_t> motion_phase_tag;
  // Optional phase tag reported for pure wait steps (nullopt keeps untagged).
  std::optional<std::uint8_t> wait_phase_tag;
};

// Authored autonomous routine specification (e.g. loaded from autonomous.toml).
struct RoutineSpec {
  std::string name;
  std::vector<std::string> steps;
};

enum class RunnerPhase : std::uint8_t {
  kIdle,
  kRunning,
  kFinished,
  kAborted,
};

// Robot-frame chassis speeds ready to forward to drivetrain::ChassisTarget.
struct DriveCommand {
  bool active = false;
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
};

// Per-tick observations fed into RoutineRunner::Step(). `pose` is field-frame;
// `vx_mps`/`vy_mps` default to robot frame (`velocity_frame`). Alliance color
// is latched for the run by Start()/ResumeAt().
struct RunnerInput {
  talos::Time now{};
  talos::geometry::SE2<double> pose{};
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  bool pose_valid = false;
  frc::trajectory::SpeedsFrame velocity_frame =
      frc::trajectory::SpeedsFrame::kRobot;
  // Pose estimator sample timestamp in ns (0 if unavailable).
  std::uint64_t pose_sample_time_ns = 0;
  // Optional measured battery bus voltage in Volts forwarded to dynamic MPCC.
  std::optional<double> supply_voltage_v;
  // Optional live acceleration limit on paths (MpccInput), such as a robot with
  // an arm works out from where its weight is.
  std::optional<double> max_linear_accel_mps2;
};

struct RunnerOutput {
  RunnerPhase phase = RunnerPhase::kIdle;
  std::size_t step_index = 0;
  DriveCommand drive{};
  std::size_t active_background_actions = 0;
  std::optional<std::uint8_t> phase_tag;
};

namespace detail {

enum class MarkerActionKind : std::uint8_t {
  kNone,
  kStartAction,
  kDoAction,
  kStopAction,
  kStopSubsystem,
};

struct CompiledMarkerAction {
  MarkerActionKind kind = MarkerActionKind::kNone;
  ActionId action_id = kInvalidActionId;
  std::int64_t timeout_ns = 0;
  std::size_t stop_target_index = kInvalidAssetIndex;
};

struct SubsystemStopTarget {
  std::string subsystem;
  std::string source;
};

struct CompiledSpatialPath {
  frc::trajectory::SpatialPath blue;
  std::optional<frc::trajectory::SpatialPath> red;
  std::vector<CompiledMarkerAction> marker_actions;
};

struct CompiledTrajectory {
  frc::trajectory::Trajectory blue;
  std::optional<frc::trajectory::Trajectory> red;
  // Dense per-EventMarker action IDs (kInvalidActionId when unmatched).
  std::vector<ActionId> event_actions;
};

struct CompiledPose {
  talos::geometry::SE2<double> blue;
  std::optional<talos::geometry::SE2<double>> red;
  std::optional<double> max_linear_mps;
  std::optional<double> position_tolerance_m;
};

struct CompiledLeafStep {
  frc::trajectory::RoutineStepKind kind =
      frc::trajectory::RoutineStepKind::kWait;
  std::size_t asset_index = kInvalidAssetIndex;
  ActionId action_id = kInvalidActionId;
  std::int64_t duration_ns = 0;
  std::size_t stop_target_index = kInvalidAssetIndex;
};

struct CompiledStep {
  frc::trajectory::RoutineStepKind kind =
      frc::trajectory::RoutineStepKind::kWait;
  std::size_t branch_count = 0;
  std::array<CompiledLeafStep, kMaxCompoundBranches> branches{};
};

}  // namespace detail

// Immutable, pre-validated, pre-flipped routine produced by
// RoutineRunner::Compile().
class CompiledRoutine {
 public:
  CompiledRoutine() = default;

  std::string_view name() const noexcept { return name_; }
  std::size_t step_count() const noexcept { return steps_.size(); }
  bool has_red_assets() const noexcept { return has_red_assets_; }
  bool requires_motion() const noexcept { return requires_motion_; }

 private:
  friend class RoutineRunner;

  std::string name_;
  std::vector<detail::CompiledStep> steps_;
  std::vector<detail::CompiledSpatialPath> paths_;
  std::vector<detail::CompiledTrajectory> trajectories_;
  std::vector<detail::CompiledPose> poses_;
  std::vector<detail::SubsystemStopTarget> stop_targets_;
  bool has_red_assets_ = false;
  bool requires_motion_ = false;
};

// Executes pre-compiled autonomous routines against an ActionRegistry with
// zero per-tick heap allocations (REQ-RT-06).
class RoutineRunner {
 public:
  // Parses, validates, resolves assets/actions/markers, extracts splits, and
  // pre-flips red-alliance assets; returns nullopt and sets `error` on failure.
  static std::optional<CompiledRoutine> Compile(const RoutineSpec& spec,
                                                const RoutineAssets& assets,
                                                std::string* error = nullptr);

  // Compiles `specs` and constructs a validated RoutineRunner (nullopt on err).
  static std::optional<RoutineRunner> Create(std::span<const RoutineSpec> specs,
                                             const RoutineAssets& assets,
                                             RoutineMotionConfig config = {},
                                             std::string* error = nullptr);

  // Throws std::invalid_argument on null `actions`, OOB ActionId, or bad cfg.
  RoutineRunner(std::vector<CompiledRoutine> routines, ActionRegistry* actions,
                RoutineMotionConfig config = {});

  ~RoutineRunner() = default;

  RoutineRunner(const RoutineRunner&) = delete;
  RoutineRunner& operator=(const RoutineRunner&) = delete;
  RoutineRunner(RoutineRunner&&) noexcept = default;
  RoutineRunner& operator=(RoutineRunner&&) noexcept = default;

  // Starts `routines_[routine_index]` at step 0; delegates to ResumeAt().
  void Start(std::size_t routine_index, talos::Time now, bool alliance_red);

  // Starts `routines_[routine_index]` at `step_index`, latching `alliance_red`
  // and cancelling any active routine cleanly. Fails closed to kAborted on
  // out-of-range routine/step or missing red assets for motion routines;
  // `step_index == step_count()` finishes cleanly on the next Step(). Zero
  // allocations (REQ-RT-06).
  void ResumeAt(std::size_t routine_index, std::size_t step_index,
                talos::Time now, bool alliance_red) noexcept;

  // Advances active background actions and the current step. Zero allocations.
  RunnerOutput Step(const RunnerInput& in);

  // Cancels active step branches and background actions; returns to kIdle.
  void Cancel(talos::Time now);

  // Equivalent to Cancel() at the most recent tick timestamp. Zero allocations.
  void Reset();

  // Breaks motion continuity so disabled/outage/resume ticks force `drive_to`
  // to replan from rest without resetting `step_index_`.
  void ResetMotionContinuity() noexcept;

  // Returns the default phase tag for `step_index` (`motion_phase_tag` if any
  // branch is motion, else the first `do` branch's metadata tag, else nullopt).
  std::optional<std::uint8_t> StepPhaseTag(
      std::size_t routine_index, std::size_t step_index) const noexcept;

  RunnerPhase phase() const noexcept { return phase_; }
  std::size_t step_index() const noexcept { return step_index_; }
  std::size_t active_background_actions() const noexcept {
    return active_background_count_;
  }
  std::size_t routine_count() const noexcept { return routines_.size(); }
  std::string_view routine_name(std::size_t routine_index) const noexcept;

 private:
  enum class BranchStatus : std::uint8_t {
    kRunning,
    kSucceeded,
    kFailed,
  };

  struct BackgroundSlot {
    bool active = false;
    ActionId action_id = kInvalidActionId;
    talos::Time start_time{};
    talos::Time last_step_time{};
    std::int64_t timeout_ns = 0;
    bool abort_on_failure = false;
  };

  struct BranchState {
    bool initialized = false;
    bool finished = false;
    talos::Time start_time{};
    talos::Time last_step_time{};
  };

  struct MotionState {
    bool initialized = false;
    bool prev_valid = false;
    std::int64_t elapsed_ns = 0;
    talos::Time last_follow_time{};
    talos::geometry::SE2<double> prev_pose{};
    std::uint64_t prev_sample_time_ns = 0;
    double prev_field_vx_mps = 0.0;
    double prev_field_vy_mps = 0.0;
    double prev_omega_radps = 0.0;
    double mpcc_progress_s_m = 0.0;
    std::size_t mpcc_next_stop_idx = 0;
    bool mpcc_dwelling = false;
    bool mpcc_end_dwell_pending = false;
    std::int64_t mpcc_dwell_elapsed_ns = 0;
    std::int64_t mpcc_dwell_target_ns = 0;
  };

  bool StepBackgroundActions(talos::Time now);
  bool LaunchBackgroundAction(ActionId action_id, std::int64_t timeout_ns,
                              bool abort_on_failure, talos::Time now);
  void CancelBackgroundAction(ActionId action_id, talos::Time now);
  void CancelBackgroundConflicts(ActionId action_id, talos::Time now);
  void CancelBackgroundBySubsystem(std::string_view subsystem, talos::Time now);
  void CancelAllBackground(talos::Time now);
  void InvokeStopSubsystem(const CompiledRoutine& routine,
                           std::size_t stop_target_index) const;

  BranchStatus StepCurrentStep(const CompiledRoutine& routine,
                               const RunnerInput& in, std::int64_t dt_ns,
                               DriveCommand& drive_out,
                               std::optional<std::uint8_t>* step_phase_tag);
  BranchStatus StepLeaf(const CompiledRoutine& routine,
                        const detail::CompiledLeafStep& leaf,
                        BranchState& state, const RunnerInput& in,
                        std::int64_t dt_ns, bool motion_paused,
                        std::optional<std::uint8_t>* step_phase_tag,
                        DriveCommand& drive_out);
  BranchStatus StepMpcc(const CompiledRoutine& routine,
                        const detail::CompiledLeafStep& leaf,
                        const RunnerInput& in, std::int64_t dt_ns,
                        DriveCommand& drive_out);
  BranchStatus StepFollow(const CompiledRoutine& routine,
                          const detail::CompiledLeafStep& leaf,
                          const RunnerInput& in, DriveCommand& drive_out);
  BranchStatus StepDriveTo(const CompiledRoutine& routine,
                           const detail::CompiledLeafStep& leaf,
                           const RunnerInput& in, DriveCommand& drive_out);
  bool HasEstimateStepped(const RunnerInput& in, double curr_field_vx_mps,
                          double curr_field_vy_mps,
                          std::int64_t step_ns) const noexcept;
  bool FireSpatialMarkers(const CompiledRoutine& routine,
                          const detail::CompiledSpatialPath& compiled_path,
                          const frc::trajectory::SpatialPath& path,
                          double progress_s_m, talos::Time now);

  void CancelBranch(const detail::CompiledLeafStep& leaf, BranchState& state,
                    talos::Time now);
  void CancelActiveStep(talos::Time now);
  void ResetStepRuntime() noexcept;
  void Abort(talos::Time now);
  RunnerOutput MakeOutput(
      const DriveCommand& drive,
      std::optional<std::uint8_t> phase_tag = std::nullopt) const noexcept;

  std::vector<CompiledRoutine> routines_;
  ActionRegistry* actions_ = nullptr;
  RoutineMotionConfig config_;
  std::int64_t max_path_step_ns_ = 0;

  frc::trajectory::MpccController mpcc_;
  frc::trajectory::HolonomicFollower follower_;
  frc::trajectory::SpatialEventCursor spatial_event_cursor_{};
  frc::trajectory::EventCursor event_cursor_{};
  // Pre-reserved at construction to kStraightLineSamples (0 runtime allocs).
  frc::trajectory::Trajectory straight_line_traj_;

  std::array<BackgroundSlot, kMaxBackgroundActions> background_slots_{};
  std::size_t active_background_count_ = 0;
  std::array<BranchState, kMaxCompoundBranches> branch_states_{};
  MotionState motion_{};

  RunnerPhase phase_ = RunnerPhase::kIdle;
  std::size_t active_routine_index_ = 0;
  std::size_t step_index_ = 0;
  bool alliance_red_ = false;
  bool has_last_tick_time_ = false;
  talos::Time last_tick_time_{};
};

}  // namespace frc::autonomous
