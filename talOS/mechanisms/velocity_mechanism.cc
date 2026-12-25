#include "talOS/mechanisms/velocity_mechanism.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

namespace talos::mechanisms {
namespace {

constexpr double kDefaultAtSpeedEntryRps = 2.0;
constexpr double kDefaultAtSpeedExitFrac = 0.1;
constexpr double kMaxAtSpeedExitFrac = 1.0;
constexpr int kDefaultAtSpeedEntryTickCount = 3;
constexpr double kMinPositiveParam = std::numeric_limits<double>::min();
constexpr double kMaxFiniteParam = std::numeric_limits<double>::max();

}  // namespace

namespace detail {

double StepSpinDown(double goal_rps, double previous_rps, double max_rps,
                    double spin_down_rps2, double dt_s) {
  double commanded = goal_rps;
  if (spin_down_rps2 > 0) {
    const bool opposite_sign = (goal_rps < 0.0 && previous_rps > 0.0) ||
                               (goal_rps > 0.0 && previous_rps < 0.0);
    const bool winding_down =
        std::abs(goal_rps) < std::abs(previous_rps) || opposite_sign;
    if (winding_down) {
      const double step = spin_down_rps2 * (dt_s > 0.0 ? dt_s : 0.0);
      commanded = goal_rps > previous_rps
                      ? std::min(goal_rps, previous_rps + step)
                      : std::max(goal_rps, previous_rps - step);
    }
  }
  return std::clamp(commanded, -max_rps, max_rps);
}

bool StepVelocityReadiness(bool was_at_speed, int& entry_ticks,
                           double velocity_rps, double goal_rps,
                           double entry_rps, double exit_rps,
                           int entry_tick_count, bool velocity_recent) {
  const double error_rps = std::abs(velocity_rps - goal_rps);
  if (!velocity_recent) {
    entry_ticks = 0;
    return false;
  }
  if (was_at_speed) {
    if (!(error_rps <= exit_rps)) {
      entry_ticks = 0;
      return false;
    }
    return true;
  }
  if (error_rps <= entry_rps) {
    return ++entry_ticks >= entry_tick_count;
  }
  entry_ticks = 0;
  return false;
}

}  // namespace detail

VelocityMechanism::VelocityMechanism(Node& node, std::string_view name)
    : node_{&node},
      label_{"VelocityMechanism '" + std::string{name} + "'"},
      motor_{node, name},
      link_{&node.extension<HardwareLink>()},
      velocity_age_bound_{ReadinessAgeBound(link_->config().hardware)},
      period_{node.period()},
      ramp_gap_{ObservationGap(node)},
      max_rps_{MotorConfigOf(node, name).max_velocity_rps} {
  const Params params{node, name};
  static_cast<void>(
      params.positive("at_speed_entry_rps", kDefaultAtSpeedEntryRps));
  entry_rps_ = TunableDouble{node, params.key("at_speed_entry_rps"),
                             kDefaultAtSpeedEntryRps, kMinPositiveParam,
                             kMaxFiniteParam};
  const double initial_exit_frac =
      params.positive("at_speed_exit_frac", kDefaultAtSpeedExitFrac);
  if (initial_exit_frac > kMaxAtSpeedExitFrac) {
    params.fail("at_speed_exit_frac", "must be in (0, 1]");
  }
  exit_frac_ = TunableDouble{node, params.key("at_speed_exit_frac"),
                             kDefaultAtSpeedExitFrac, kMinPositiveParam,
                             kMaxAtSpeedExitFrac};
  entry_tick_count_ = params.get<int>("at_speed_entry_tick_count",
                                      kDefaultAtSpeedEntryTickCount);
  if (entry_tick_count_ < 1) {
    params.fail("at_speed_entry_tick_count", "must be >= 1");
  }
  const double initial_spin_down_rps2 = params.number("spin_down_rps2", 0.0);
  if (initial_spin_down_rps2 < 0) params.fail("spin_down_rps2", "must be >= 0");
  const Duration robot_period =
      std::chrono::microseconds{link_->config().hardware.period_us};
  if (initial_spin_down_rps2 > 0 && robot_period >= velocity_age_bound_) {
    params.fail("spin_down_rps2",
                "requires [robot] period_us (" +
                    std::to_string(link_->config().hardware.period_us) +
                    " us) < ReadinessAgeBound (" +
                    std::to_string(
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            velocity_age_bound_)
                            .count()) +
                    " us)");
  }
  // Keep spin_down_rps2 locked at 0 when robot_period >= ReadinessAgeBound so
  // live tuning cannot re-enable spin-down on a slow robot period.
  const double max_spin_down_rps2 =
      robot_period < velocity_age_bound_ ? kMaxFiniteParam : 0.0;
  spin_down_rps2_ = TunableDouble{node, params.key("spin_down_rps2"), 0.0, 0.0,
                                  max_spin_down_rps2};
  slot_ = params.get<int>("slot", 0);
  if (slot_ < 0 || slot_ > 2) params.fail("slot", "must be 0, 1 or 2");
}

void VelocityMechanism::set_goal(double velocity_rps, double feedforward_v) {
  RequireInUpdate(*node_, label_);
  forgotten_update_.requested(node_->tick(), label_);
  requested_ = true;
  request_rps_ = velocity_rps;
  request_ff_v_ = feedforward_v;
  request_tick_ = node_->tick();
}

void VelocityMechanism::stop() {
  RequireInUpdate(*node_, label_);
  requested_ = false;
}

void VelocityMechanism::update() {
  RequireInUpdate(*node_, label_);
  forgotten_update_.updated();
  // A request lasts the update() it was made in (see set_goal()).
  const bool requested = requested_ && request_tick_ == node_->tick();
  requested_ = false;
  const Time now = node_->now();
  connected_ = motor_.connected();
  const bool spin = requested && robot_enabled(*node_) && connected_ &&
                    std::isfinite(request_rps_) && std::isfinite(request_ff_v_);
  driving_ = false;
  goal_rps_ = 0;
  commanded_rps_ = 0;
  // Spin-down: a live goal smaller than (or opposite to) the last command is
  // approached at no more than spin_down_rps2. A tick that drove nothing
  // left the wheel spinning, so the first goal after it starts from the
  // measured velocity. More than ramp_gap_ (two periods) since the last
  // driving tick, or an advance of HardwareLink::output_interruptions() (a
  // gateway boot/epoch change or owner timeout), also restarts from the
  // measured velocity: outputs may have gone neutral and the wheel slowed, so
  // a ramp from the last command would spin it back up. The start is taken
  // only from a sample recent at this tick (velocity_recent): a CAN gap
  // freezes the frame, and a link gap the State, both valid until
  // command_timeout_us, while a braking wheel slows on, and a ramp from the
  // old speed would spin the wheel back up toward it. Without one the wheel's
  // speed is unknown, so the tick sends neutral (commanding the goal at once
  // could reverse a spinning wheel) and drives nothing, and the next tick
  // tries again. Without spin_down_rps2 the goal is commanded at once.
  //
  // A restart after a stall or output interruption still steps one period
  // toward the goal from the measured velocity: a node whose ticks land
  // persistently past ramp_gap_ (or past the owner timeout) restarts on every
  // tick, and a restart that stepped nothing would command the measured speed
  // each tick and hold the wheel there instead of winding it down. One
  // period's step is a normal tick's; the real gap's could jump. After a
  // tick that drove nothing the wheel was neutral, the next tick continues
  // the ramp, so its restart steps nothing.
  const std::uint64_t interruptions = link_->output_interruptions();
  const bool after_gap = last_drive_ && now - *last_drive_ > ramp_gap_;
  const bool interrupted =
      last_drive_.has_value() && interruptions != last_drive_interruptions_;
  const bool restart = after_gap || interrupted;
  const double spin_down_rps2 = spin_down_rps2_.value();
  std::optional<double> commanded;
  if (spin) {
    const double goal_rps = std::clamp(request_rps_, -max_rps_, max_rps_);
    if (last_drive_ && !restart) {
      commanded = detail::StepSpinDown(
          goal_rps, last_commanded_rps_, max_rps_, spin_down_rps2,
          std::chrono::duration<double>(now - *last_drive_).count());
    } else if (!(spin_down_rps2 > 0)) {
      commanded = goal_rps;
    } else if (const double measured_rps = motor_.velocity();
               velocity_recent() && std::isfinite(measured_rps)) {
      const double step_s =
          last_drive_ ? std::chrono::duration<double>(period_).count() : 0.0;
      commanded = detail::StepSpinDown(goal_rps, measured_rps, max_rps_,
                                       spin_down_rps2, step_s);
    }
    if (commanded) goal_rps_ = goal_rps;
  }
  if (!commanded) {
    last_drive_.reset();
  } else {
    commanded_rps_ = *commanded;
    last_commanded_rps_ = *commanded;
    last_drive_ = now;
    last_drive_interruptions_ = interruptions;
    motor_.set_velocity(*commanded, request_ff_v_, slot_);
    driving_ = true;
  }
  velocity_rps_ = motor_.velocity();
  velocity_recent_ = velocity_recent();
  current_a_ = motor_.current();
  readiness(goal_rps_, restart);
}

// The velocity's age at this tick, its age at its State plus that State's
// (HardwareLink::age, by the node's clock), against ReadinessAgeBound; an
// unknown age is never recent.
bool VelocityMechanism::velocity_recent() const {
  return SampleRecentAtTick(motor_.velocity_age(), link_->age(),
                            velocity_age_bound_);
}

// The shooter's readiness rule: consecutive ticks inside the entry band of
// the clamped goal to enter, the wider exit band to stay. A driving tick
// after a gap (more than ramp_gap_ since the last driving tick: a stalled
// node) or an output interruption (HardwareLink::output_interruptions()
// advanced: gateway neutral or owner timeout) loses at speed and starts the
// count over at itself, as a changed goal does: at speed is a permit, and
// ticks across a gap or neutral are not consecutive powered observations.
void VelocityMechanism::readiness(double requested_rps,
                                  bool after_gap_or_interruption) {
  bool at_speed = phase_ == VelocityPhase::kAtSpeed;
  if (!driving_ || std::abs(goal_rps_) <= kTargetEpsilonRps) {
    at_speed = false;
    entry_ticks_ = 0;
    readiness_goal_rps_ = 0;
  } else {
    if (after_gap_or_interruption ||
        std::abs(requested_rps - readiness_goal_rps_) > kTargetEpsilonRps) {
      at_speed = false;
      entry_ticks_ = 0;
      readiness_goal_rps_ = requested_rps;
    }
    const double entry_rps = entry_rps_.value();
    const double exit_rps =
        std::max(entry_rps, exit_frac_.value() * std::abs(goal_rps_));
    at_speed = detail::StepVelocityReadiness(
        at_speed, entry_ticks_, velocity_rps_, goal_rps_, entry_rps, exit_rps,
        entry_tick_count_, velocity_recent_);
  }
  phase_ = !driving_  ? VelocityPhase::kStopped
           : at_speed ? VelocityPhase::kAtSpeed
                      : VelocityPhase::kSpinningUp;
}

control::VelocityState VelocityMechanism::state() const {
  return control::VelocityState{velocity_rps_, goal_rps_, current_a_, driving_,
                                connected_};
}

}  // namespace talos::mechanisms
