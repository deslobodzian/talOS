// Test-only drivetrain node wrapper for cross-host integration
// (//frc/integration/cross_host:drivetrain).

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/drivetrain/swerve_drivetrain.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "world/world_generated.h"

namespace {

class DrivetrainNode {
 public:
  explicit DrivetrainNode(talos::Node& node)
      : swerve_{node},
        target_{node},
        state_{node.publish<drivetrain::DrivetrainState>(
            drivetrain::topics::kState)},
        attitude_{node.publish<world::ChassisAttitude>(
            drivetrain::topics::kAttitude)} {}

  void update() {
    const drivetrain::DrivetrainState& state = swerve_.Sample();
    if (const drivetrain::ChassisTarget* target = target_.get()) {
      swerve_.Drive(*target);
    } else {
      swerve_.Stop();
    }
    state_.send(state);
    attitude_.send(swerve_.SampleAttitude());
  }

 private:
  drivetrain::SwerveDrivetrain swerve_;
  talos::Target<drivetrain::ChassisTarget> target_;
  talos::Publisher<drivetrain::DrivetrainState> state_;
  talos::Publisher<world::ChassisAttitude> attitude_;
};

}  // namespace

TALOS_NODE(DrivetrainNode)
