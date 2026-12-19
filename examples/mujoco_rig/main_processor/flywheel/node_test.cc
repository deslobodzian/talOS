#include "examples/mujoco_rig/main_processor/single_motor_matrix_fixture.h"
#include "flywheel/flywheel.h"

namespace flywheel {
namespace {

constexpr char kSubsystem[] = "flywheel";
constexpr char kMotor[] = "flywheel_motor";
constexpr char kStateTopic[] = "/flywheel/state";

// The node test matrix (//tools:check_node_matrix) in the talos repository.
class FlywheelTest : public mujoco_rig::testing::SingleMotorMatrixFixture<
                         Flywheel, kSubsystem, kMotor, kStateTopic> {};

// REQ-SAFE-07
TEST_F(FlywheelTest, DrivesAtALiveLane) { CheckDrivesAtALiveLane(); }

// REQ-CONTRACT-25
TEST_F(FlywheelTest, DisabledRobotGoesNeutral) {
  CheckDisabledRobotGoesNeutral();
}

// REQ-CONTRACT-25
TEST_F(FlywheelTest, StaleLaneGoesNeutral) { CheckStaleLaneGoesNeutral(); }

TEST_F(FlywheelTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneGoesNeutral();
}

// REQ-CONTRACT-25
TEST_F(FlywheelTest, NeverSentGoesNeutral) { CheckNeverSentGoesNeutral(); }

TEST_F(FlywheelTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossGoesNeutral();
}

// REQ-CONTRACT-25
TEST_F(FlywheelTest, DisconnectedFeedbackGoesNeutral) {
  CheckDisconnectedFeedbackGoesNeutral();
}

// REQ-SAFE-04
TEST_F(FlywheelTest, NonFiniteDemandGoesNeutral) {
  CheckNonFiniteDemandGoesNeutral();
}

// matrix: n/a 9 (the flywheel reads no parameters)

// REQ-SAFE-07
TEST_F(FlywheelTest, OtherModesLaneIsIgnored) {
  CheckOtherModesLaneIsIgnored();
}

TEST_F(FlywheelTest, EarlierGenerationTargetIsIgnored) {
  CheckEarlierGenerationTargetIsIgnored();
}

// REQ-RT-06
TEST_F(FlywheelTest, UpdateDoesNotAllocate) { CheckUpdateDoesNotAllocate(); }

}  // namespace
}  // namespace flywheel
