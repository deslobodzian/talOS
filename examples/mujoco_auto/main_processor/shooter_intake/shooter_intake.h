#pragma once

// Combined intake roller, hopper feeder, and flywheel shooter node.
// Owns roller, feeder, flywheel motors and intake_beam, beam_break DIOs.

#include "shooter_intake/shooter_intake_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace shooter_intake {

class ShooterIntake {
 public:
  using Target = ShooterIntakeTarget;
  using State = ShooterIntakeState;

  explicit ShooterIntake(talos::Node& node);

  // Drives each requested non-zero motor velocity when enabled, connected, and
  // all demands are finite; fails closed to neutral across all motors on any
  // disconnect, stale/disabled lane, or non-finite demand. Zero allocations.
  void update();

 private:
  static double ReadToleranceRps(const talos::Node& node);

  talos::Motor roller_;
  talos::Motor feeder_;
  talos::Motor flywheel_;
  talos::DigitalInput intake_beam_;
  talos::DigitalInput beam_break_;
  talos::Target<Target> target_;
  talos::Publisher<State> state_pub_;
  double flywheel_tolerance_rps_ = 0.0;
};

}  // namespace shooter_intake
