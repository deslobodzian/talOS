#include <cmath>
#include <stdexcept>

#include "examples/mujoco_auto/main_processor/shooter_intake/shooter_intake.h"
#include "shooter_intake/topics.h"

namespace shooter_intake {
namespace {

constexpr double kDefaultFlywheelToleranceRps = 3.0;

double FiniteVelocityOrZero(const talos::Motor& motor) noexcept {
  if (!motor.connected()) return 0.0;
  const double vel_rps = motor.velocity();
  return std::isfinite(vel_rps) ? vel_rps : 0.0;
}

}  // namespace

double ShooterIntake::ReadToleranceRps(const talos::Node& node) {
  const double tol_rps = node.param<double>("flywheel_tolerance_rps",
                                            kDefaultFlywheelToleranceRps);
  if (!std::isfinite(tol_rps) || tol_rps <= 0.0) {
    throw std::invalid_argument(
        "shooter_intake: parameter 'flywheel_tolerance_rps' must be positive "
        "and finite");
  }
  return tol_rps;
}

ShooterIntake::ShooterIntake(talos::Node& node)
    : roller_{node, "roller"},
      feeder_{node, "feeder"},
      flywheel_{node, "flywheel"},
      intake_beam_{node, "intake_beam"},
      beam_break_{node, "beam_break"},
      target_{node},
      state_pub_{node.publish<State>(topics::kState)},
      flywheel_tolerance_rps_{ReadToleranceRps(node)} {}

void ShooterIntake::update() {
  const bool connected =
      roller_.connected() && feeder_.connected() && flywheel_.connected();
  const Target* target = target_.get();
  const bool all_finite = target != nullptr &&
                          std::isfinite(target->roller_rps()) &&
                          std::isfinite(target->feeder_rps()) &&
                          std::isfinite(target->flywheel_rps());
  const bool live = connected && all_finite;

  bool enabled = false;
  bool flywheel_at_speed = false;
  const double roller_rps = FiniteVelocityOrZero(roller_);
  const double feeder_rps = FiniteVelocityOrZero(feeder_);
  const double flywheel_rps = FiniteVelocityOrZero(flywheel_);

  if (live) {
    if (target->roller_rps() != 0.0) {
      roller_.set_velocity(target->roller_rps());
      enabled = true;
    }
    if (target->feeder_rps() != 0.0) {
      feeder_.set_velocity(target->feeder_rps());
      enabled = true;
    }
    if (target->flywheel_rps() != 0.0) {
      flywheel_.set_velocity(target->flywheel_rps());
      enabled = true;
      flywheel_at_speed = std::abs(flywheel_rps - target->flywheel_rps()) <=
                          flywheel_tolerance_rps_;
    }
  }

  // Beam-break DIOs read false when obstructed (active-low / sim_closed_reads).
  const bool intake_beam_closed =
      intake_beam_.connected() && !intake_beam_.get();
  const bool beam_break_closed = beam_break_.connected() && !beam_break_.get();

  state_pub_.send(State{enabled, connected, roller_rps, feeder_rps,
                        flywheel_rps, flywheel_at_speed, intake_beam_closed,
                        beam_break_closed});
}

}  // namespace shooter_intake
