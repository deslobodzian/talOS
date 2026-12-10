// Test-only reference drivetrain node composing drivetrain::SwerveDrivetrain.
// Used by //frc/drivetrain:swerve_drivetrain_test for --describe and
// --sim/--replay subprocess checks; robot repos own their own drivetrain node.

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/drivetrain/swerve_drivetrain.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace {

class DrivetrainFixture {
 public:
  explicit DrivetrainFixture(talos::Node& node)
      : swerve_{node},
        target_{node},
        state_{node.publish<drivetrain::DrivetrainState>(
            drivetrain::topics::kState)} {}

  void update() {
    const drivetrain::DrivetrainState& state = swerve_.Sample();
    if (const drivetrain::ChassisTarget* target = target_.get()) {
      swerve_.Drive(*target);
    } else {
      swerve_.Stop();
    }
    state_.send(state);
  }

 private:
  drivetrain::SwerveDrivetrain swerve_;
  talos::Target<drivetrain::ChassisTarget> target_;
  talos::Publisher<drivetrain::DrivetrainState> state_;
};

}  // namespace

TALOS_NODE(DrivetrainFixture)
