// Compile-time checks of the shared messages: building this file is the
// check, so a message that stops being one or changes layout fails the build.

#include "control/control_generated.h"
#include "geometry/geometry_generated.h"
#include "talOS/node/node.h"
#include "tuning/tuning_generated.h"
#include "world/world_generated.h"

namespace talos::msgs {

// Size and alignment contracts for every shared message (REQ-DEV-35;
// PoseObservation, PoseEstimate, and OdometrySample slots are pinned below).
static_assert(sizeof(geometry::Translation2d) == 16);
static_assert(alignof(geometry::Translation2d) == 8);
static_assert(sizeof(geometry::Rotation2d) == 8);
static_assert(alignof(geometry::Rotation2d) == 8);
static_assert(sizeof(geometry::Pose2d) == 24);
static_assert(alignof(geometry::Pose2d) == 8);
static_assert(sizeof(geometry::Pose3d) == 48);
static_assert(alignof(geometry::Pose3d) == 8);
static_assert(sizeof(geometry::Twist2d) == 24);
static_assert(alignof(geometry::Twist2d) == 8);
static_assert(sizeof(geometry::SwerveModulePosition) == 16);
static_assert(alignof(geometry::SwerveModulePosition) == 8);
static_assert(
    sizeof(geometry::OdometrySample) == 56,
    "OdometrySample size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(geometry::OdometrySample) == 8,
    "OdometrySample alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(
    sizeof(geometry::PoseObservation) == 64,
    "PoseObservation size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(geometry::PoseObservation) == 8,
    "PoseObservation alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(
    sizeof(geometry::PoseEstimate) == 72,
    "PoseEstimate size changed; update tools/data_flow_sizes_test.cc");
static_assert(
    alignof(geometry::PoseEstimate) == 8,
    "PoseEstimate alignment changed; update tools/data_flow_sizes_test.cc");
static_assert(sizeof(control::VelocityTarget) == 16);
static_assert(alignof(control::VelocityTarget) == 8);
static_assert(sizeof(control::VelocityState) == 32);
static_assert(alignof(control::VelocityState) == 8);
static_assert(sizeof(control::PositionTarget) == 16);
static_assert(alignof(control::PositionTarget) == 8);
static_assert(sizeof(control::PositionState) == 32);
static_assert(alignof(control::PositionState) == 8);
static_assert(sizeof(tuning::MotorTuningCommand) == 104);
static_assert(alignof(tuning::MotorTuningCommand) == 8);
static_assert(sizeof(tuning::MotorTuningStatus) == 112);
static_assert(alignof(tuning::MotorTuningStatus) == 8);
static_assert(sizeof(tuning::ParamTuningCommand) == 32);
static_assert(alignof(tuning::ParamTuningCommand) == 8);
static_assert(sizeof(world::ChassisAttitude) == 32);
static_assert(alignof(world::ChassisAttitude) == 8);
static_assert(sizeof(world::ChassisAltitude) == 32);
static_assert(alignof(world::ChassisAltitude) == 8);
static_assert(sizeof(world::Pose3d) == 112);
static_assert(alignof(world::Pose3d) == 8);
static_assert(sizeof(world::ObjectDetection) == 44);
static_assert(alignof(world::ObjectDetection) == 4);
static_assert(sizeof(world::ObjectDetectionFrame) == 1432);
static_assert(alignof(world::ObjectDetectionFrame) == 8);
static_assert(sizeof(world::WorldObject) == 64);
static_assert(alignof(world::WorldObject) == 8);
static_assert(sizeof(world::WorldState) == 2072);
static_assert(alignof(world::WorldState) == 8);
static_assert(sizeof(world::WorldTrackerStatus) == 16);
static_assert(alignof(world::WorldTrackerStatus) == 4);

// Every shared message can cross a topic (talos::Message).
static_assert(Message<geometry::Translation2d>);
static_assert(Message<geometry::Rotation2d>);
static_assert(Message<geometry::Pose2d>);
static_assert(Message<geometry::Pose3d>);
static_assert(Message<geometry::Twist2d>);
static_assert(Message<geometry::OdometrySample>);
static_assert(Message<geometry::SwerveModulePosition>);
static_assert(Message<geometry::PoseObservation>);
static_assert(Message<geometry::PoseEstimate>);
static_assert(Message<control::VelocityTarget>);
static_assert(Message<control::VelocityState>);
static_assert(Message<control::PositionTarget>);
static_assert(Message<control::PositionState>);
static_assert(Message<tuning::MotorTuningCommand>);
static_assert(Message<tuning::MotorTuningStatus>);
static_assert(Message<tuning::ParamTuningCommand>);
static_assert(Message<world::ChassisAttitude>);
static_assert(Message<world::ChassisAltitude>);
static_assert(Message<world::Pose3d>);
static_assert(Message<world::ObjectDetection>);
static_assert(Message<world::ObjectDetectionFrame>);
static_assert(Message<world::WorldObject>);
static_assert(Message<world::WorldState>);
static_assert(Message<world::WorldTrackerStatus>);

}  // namespace talos::msgs

int main() { return 0; }
