// Test-only SE(2) pose estimator node wrapper for cross-host integration
// (//frc/integration/cross_host:pose_estimator).

#include "frc/pose_estimator/pose_estimator_node.h"
#include "talOS/node/node.h"

TALOS_NODE(frc::pose_estimator::PoseEstimatorNode)
