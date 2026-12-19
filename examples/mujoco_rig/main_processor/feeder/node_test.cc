#include "examples/mujoco_rig/main_processor/single_motor_matrix_fixture.h"
#include "feeder/feeder.h"

namespace feeder {
namespace {

constexpr char kSubsystem[] = "feeder";
constexpr char kMotor[] = "feeder_motor";
constexpr char kStateTopic[] = "/feeder/state";

// The node test matrix (//tools:check_node_matrix) in the talos repository.
class FeederTest : public mujoco_rig::testing::SingleMotorMatrixFixture<
                       Feeder, kSubsystem, kMotor, kStateTopic> {};

// REQ-SAFE-07
TEST_F(FeederTest, DrivesAtALiveLane) { CheckDrivesAtALiveLane(); }

// REQ-CONTRACT-25
TEST_F(FeederTest, DisabledRobotGoesNeutral) {
  CheckDisabledRobotGoesNeutral();
}

// REQ-CONTRACT-25
TEST_F(FeederTest, StaleLaneGoesNeutral) { CheckStaleLaneGoesNeutral(); }

TEST_F(FeederTest, ReleasedLaneGoesNeutral) { CheckReleasedLaneGoesNeutral(); }

// REQ-CONTRACT-25
TEST_F(FeederTest, NeverSentGoesNeutral) { CheckNeverSentGoesNeutral(); }

TEST_F(FeederTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossGoesNeutral();
}

// REQ-CONTRACT-25
TEST_F(FeederTest, DisconnectedFeedbackGoesNeutral) {
  CheckDisconnectedFeedbackGoesNeutral();
}

// REQ-SAFE-04
TEST_F(FeederTest, NonFiniteDemandGoesNeutral) {
  CheckNonFiniteDemandGoesNeutral();
}

// matrix: n/a 9 (the feeder reads no parameters)

// REQ-SAFE-07
TEST_F(FeederTest, OtherModesLaneIsIgnored) { CheckOtherModesLaneIsIgnored(); }

TEST_F(FeederTest, EarlierGenerationTargetIsIgnored) {
  CheckEarlierGenerationTargetIsIgnored();
}

// REQ-RT-06
TEST_F(FeederTest, UpdateDoesNotAllocate) { CheckUpdateDoesNotAllocate(); }

}  // namespace
}  // namespace feeder
