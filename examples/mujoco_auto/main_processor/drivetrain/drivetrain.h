#pragma once

// Four-module swerve drivetrain node with onboard wheel-odometry + IMU yaw
// SE(2) pose estimation and disabled alliance-aware start-pose seeding.

#include <cstdint>
#include <optional>
#include <string_view>

#include "drivetrain/drive_message_generated.h"
#include "frc/drivetrain/swerve_drivetrain.h"
#include "frc/pose_estimator/se2_ekf.h"
#include "frc/trajectory/alliance_flip.h"
#include "geometry/geometry_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"

namespace mujoco_auto {

inline constexpr std::string_view kDrivetrainPoseTopic =
    "/drivetrain/state/pose";

class Drivetrain {
 public:
  explicit Drivetrain(talos::Node& node);

  // Samples swerve modules + gyro, drives the live target (or stops neutral),
  // advances wheel-odometry SE(2) pose estimation, and publishes both
  // /drivetrain/state and /drivetrain/state/pose with zero heap allocations.
  void update();

  double max_steer_radps() const noexcept { return cfg_.max_steer_radps; }

 private:
  struct Config {
    double max_steer_radps = 0.0;
    frc::pose_estimator::SE2d initial_pose{};
    frc::trajectory::FieldDimensions field{};
    frc::trajectory::AllianceFlip alliance_flip =
        frc::trajectory::AllianceFlip::kRotate;
    bool seed_alliance_flip = true;
    frc::pose_estimator::Se2EkfConfig ekf_config{};
  };

  static Config ParseConfig(const talos::Node& node,
                            const ::drivetrain::SwerveGeometry& geometry);

  void ObserveDriverStation() noexcept;
  void UpdateOdometry(const ::drivetrain::DrivetrainState& state) noexcept;
  void ApplySeedIfNeeded() noexcept;

  talos::Node& node_;
  ::drivetrain::SwerveDrivetrain swerve_;
  Config cfg_;
  talos::Target<::drivetrain::ChassisTarget> target_;
  talos::DriverStation ds_;
  talos::Publisher<::drivetrain::DrivetrainState> state_pub_;
  talos::Publisher<geometry::PoseEstimate> pose_pub_;
  frc::pose_estimator::Se2Ekf ekf_;

  bool seed_open_ = true;
  bool seeded_ = false;
  std::optional<talos::driver_station::Alliance> seed_alliance_;
  std::optional<talos::driver_station::Alliance> seeded_alliance_;
  std::uint64_t latest_sample_ns_ = 0;
};

}  // namespace mujoco_auto
