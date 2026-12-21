// Test-only 3D ego pose node wrapper for cross-host integration
// (//frc/integration/cross_host:ego_pose3d).

#include "frc/pose_estimator/ego_pose3d_node.h"
#include "talOS/node/node.h"

TALOS_NODE(frc::pose_estimator::EgoPose3dNode)
