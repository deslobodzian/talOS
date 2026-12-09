#pragma once

// Fail-closed, zero-allocation (REQ-RT-06) autonomous routine executor.
//
// All routine parsing, asset/action resolution, split extraction, and
// red-alliance flipping happen during RoutineRunner::Compile() and
// RoutineRunner construction. Per-tick execution (Start(), Step(), Cancel(),
// Reset()) indexes dense tables and fixed-size slots with zero heap
// allocations.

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

// Startup-owned asset catalog passed to RoutineRunner::Compile().
// Referenced paths, trajectories (including pre-extracted splits), and poses
// are copied (and pre-flipped for red alliance when `field_mirror` is set) into
// each CompiledRoutine so Start() and Step() never allocate or dangle.
struct RoutineAssets {
  std::map<std::string, frc::trajectory::SpatialPath, std::less<>> paths;
  std::map<std::string, frc::trajectory::Trajectory, std::less<>> trajectories;
  std::map<std::string, talos::geometry::SE2<double>, std::less<>> poses;
  // Optional field geometry used to pre-compute red-alliance paths,
  // trajectories, and poses during Compile().
  std::optional<FieldMirror> field_mirror;
  frc::trajectory::AllianceFlip alliance_flip =
      frc::trajectory::AllianceFlip::kRotate;
  // Optional extra subsystem names accepted by bare `stop <subsystem>` steps
  // in addition to subsystems declared on registered ActionMetadata entries.
  std::vector<std::string> subsystems;
  // Non-owning pointer to the action registry; must outlive any RoutineRunner
  // that executes compiled routines referencing these actions.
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

// Per-tick observations fed into RoutineRunner::Step().
// `pose` is in the field frame; `vx_mps` / `vy_mps` default to robot frame
// (matching DrivetrainState and DriveCommand), configurable via
// `velocity_frame`. Alliance color is latched once for the entire routine run
// by `RoutineRunner::Start(routine_index, now, alliance_red)`.
struct RunnerInput {
  talos::Time now{};
  talos::geometry::SE2<double> pose{};
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double omega_radps = 0.0;
  bool pose_valid = false;
  frc::trajectory::SpeedsFrame velocity_frame =
      frc::trajectory::SpeedsFrame::kRobot;
};

struct RunnerOutput {
  RunnerPhase phase = RunnerPhase::kIdle;
  std::size_t step_index = 0;
  DriveCommand drive{};
  std::size_t active_background_actions = 0;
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
  // Parses, validates, resolves all assets/actions/event markers, extracts
  // trajectory splits, and pre-computes red-alliance variants. Returns
  // std::nullopt and writes a diagnostic into `error` (when non-null) on any
  // syntax error, missing asset/action, invalid split, or dual-motion compound
  // step.
  static std::optional<CompiledRoutine> Compile(const RoutineSpec& spec,
                                                const RoutineAssets& assets,
                                                std::string* error = nullptr);

  // Compiles every spec in `specs` and constructs a validated RoutineRunner.
  // Fails closed with std::nullopt and sets `error` (when non-null) if any
  // spec, asset, action, or motion configuration is invalid.
  static std::optional<RoutineRunner> Create(std::span<const RoutineSpec> specs,
                                             const RoutineAssets& assets,
                                             RoutineMotionConfig config = {},
                                             std::string* error = nullptr);

  // Constructs a runner over pre-compiled routines. Throws
  // std::invalid_argument if `actions` is null, any referenced ActionId is out
  // of range for `actions`, or any field in `config` is invalid.
  RoutineRunner(std::vector<CompiledRoutine> routines, ActionRegistry* actions,
                RoutineMotionConfig config = {});

  ~RoutineRunner() = default;

  RoutineRunner(const RoutineRunner&) = delete;
  RoutineRunner& operator=(const RoutineRunner&) = delete;
  RoutineRunner(RoutineRunner&&) noexcept = default;
  RoutineRunner& operator=(RoutineRunner&&) noexcept = default;

  // Starts executing `routines_[routine_index]` and latches `alliance_red` for
  // the duration of the routine run (subsequent Step() ticks and ActionContext
  // callbacks use this latched alliance). Cancels any previously running
  // routine cleanly. Fails closed to kAborted if `routine_index` is out of
  // range or `alliance_red` is requested for a routine with motion steps
  // compiled without a FieldMirror. Zero allocations.
  void Start(std::size_t routine_index, talos::Time now, bool alliance_red);

  // Advances active background actions and the current routine step by one
  // tick. Zero heap allocations (REQ-RT-06).
  RunnerOutput Step(const RunnerInput& in);

  // Cancels any active step branches and all active background actions cleanly
  // and returns the runner to kIdle. Zero heap allocations (REQ-RT-06).
  void Cancel(talos::Time now);

  // Equivalent to Cancel() using the most recent tick timestamp. Zero
  // allocations (REQ-RT-06).
  void Reset();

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
  void CancelAllBackground(talos::Time now);
  void InvokeStopSubsystem(const CompiledRoutine& routine,
                           std::size_t stop_target_index) const;

  BranchStatus StepCurrentStep(const CompiledRoutine& routine,
                               const RunnerInput& in, std::int64_t dt_ns,
                               DriveCommand& drive_out);
  BranchStatus StepLeaf(const CompiledRoutine& routine,
                        const detail::CompiledLeafStep& leaf,
                        BranchState& state, const RunnerInput& in,
                        std::int64_t dt_ns, DriveCommand& drive_out);
  BranchStatus StepMpcc(const CompiledRoutine& routine,
                        const detail::CompiledLeafStep& leaf,
                        const RunnerInput& in, std::int64_t dt_ns,
                        DriveCommand& drive_out);
  BranchStatus StepFollow(const CompiledRoutine& routine,
                          const detail::CompiledLeafStep& leaf,
                          const RunnerInput& in, std::int64_t dt_ns,
                          DriveCommand& drive_out);
  BranchStatus StepDriveTo(const CompiledRoutine& routine,
                           const detail::CompiledLeafStep& leaf,
                           const RunnerInput& in, std::int64_t dt_ns,
                           DriveCommand& drive_out);
  bool FireSpatialMarkers(const CompiledRoutine& routine,
                          const detail::CompiledSpatialPath& compiled_path,
                          const frc::trajectory::SpatialPath& path,
                          double progress_s_m, talos::Time now);

  void CancelBranch(const detail::CompiledLeafStep& leaf, BranchState& state,
                    talos::Time now);
  void CancelActiveStep(talos::Time now);
  void ResetStepRuntime() noexcept;
  void Abort(talos::Time now);
  RunnerOutput MakeOutput(const DriveCommand& drive) const noexcept;

  std::vector<CompiledRoutine> routines_;
  ActionRegistry* actions_ = nullptr;
  RoutineMotionConfig config_;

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
