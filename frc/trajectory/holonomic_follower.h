#pragma once

// Follows a Trajectory with a holonomic (swerve) drive: the sampled field
// velocities as feedforward plus PID on the field-frame x and y errors and on
// the heading error (the shorter way round). See README.md.

#include "frc/trajectory/trajectory.h"
#include "talOS/geometry/se2.h"

namespace frc::trajectory {

// One PID axis. Output units are the controlled rate's (m/s for x and y,
// rad/s for heading); the gains convert from the error's units (m or rad).
struct PidGains {
  double kp = 0;  // output per unit error
  double ki = 0;  // output per unit error-second
  double kd = 0;  // output per unit error per second
  // |ki * integral| is held at or below this, in output units (anti-windup);
  // 0 turns the integral term off.
  double integral_limit = 0;
};

struct FollowerConfig {
  PidGains translation{.kp = 2.0};  // applied to x and y alike
  PidGains heading{.kp = 3.0};
  double max_linear_mps = 4.0;  // the command's speed is scaled down to this
  double max_angular_radps = 6.0;
  double position_tolerance_m = 0.05;
  double heading_tolerance_rad = 0.05;
  // The longest step (dt_s) the integral and derivative act across: set it
  // to two of the caller's periods. A longer step is a stalled caller: it
  // restarts the integral and takes no derivative across the gap, so its
  // command is the feedforward plus the proportional term alone. Required
  // (positive) when any ki or kd is set; with neither there is nothing to
  // restart, and 0 is accepted.
  double max_step_s = 0;
};

// Planar chassis velocity with the fields of a robot's chassis target
// message (a drivetrain's ChassisTarget, for one), so `as<M>()` builds one
// without this library depending on the robot.
struct ChassisSpeeds {
  double vx_mps = 0;
  double vy_mps = 0;
  double omega_radps = 0;

  template <class M>
  M as() const {
    return M{vx_mps, vy_mps, omega_radps};
  }
};

enum class SpeedsFrame {
  kField,  // x downfield, y left (the trajectory's frame)
  kRobot,  // x forward, y left of the measured heading (drivetrain targets)
};

struct FollowerOutput {
  ChassisSpeeds speeds;        // zero when !valid
  TrajectorySample reference;  // the trajectory's state at the step's time
  double x_error_m = 0;        // reference minus measured, field frame
  double y_error_m = 0;
  double heading_error_rad = 0;  // wrapped to (-pi, pi]
  // The step's time has reached the end of the trajectory and the measured
  // pose is within both tolerances of its final pose.
  bool finished = false;
  // False when the time, period or measured pose is not finite, the period
  // is negative, the trajectory is empty, or its sample at the step's time is
  // not finite: the speeds are zero and the controller's state is left
  // unchanged.
  bool valid = false;
};

class HolonomicFollower {
 public:
  // The D term differentiates over at least this long: a step whose time
  // since the last derivative update is shorter holds the last derivative
  // (a near-zero dt would otherwise turn noise into a huge command).
  static constexpr double kMinDerivativePeriod_s = 1e-3;

  // Throws std::invalid_argument naming the field when a gain, limit,
  // tolerance or max_step_s is negative or not finite, a maximum speed is
  // zero, or max_step_s is zero while a ki or kd is set.
  explicit HolonomicFollower(const FollowerConfig& config = {});

  // Clears the integrators and derivative history. Call when starting a
  // trajectory or after the drive was disabled.
  void reset();

  // One control step at `t_s` along `trajectory`, with the pose measured now
  // and `dt_s` since the previous step. The integral accumulates error * dt_s.
  // The derivative is the change in error (the heading's wrapped, so crossing
  // +-pi is not a 2 pi step) over the time since it was last taken, held
  // while that time is under kMinDerivativePeriod_s; the first step after
  // construction or reset() only records the error. A `dt_s` over
  // config().max_step_s (a stalled caller) is such a first step: the
  // integral restarts at 0 and only the error is recorded, so the command is
  // the feedforward plus P. Deterministic; no allocation. The reference is
  // the sample at `t_s` whatever the previous step's was: when `t_s` is
  // elapsed time and the node stalled, it jumps along the path by the stall,
  // and the error the jump leaves is commanded at once (up to
  // max_linear_mps); see docs/NODE_DEVELOPMENT_GUIDE.md "Durations across a
  // stall".
  FollowerOutput step(const Trajectory& trajectory, double t_s,
                      const talos::geometry::SE2<double>& measured, double dt_s,
                      SpeedsFrame frame);

  // The same, for any pose with x_m(), y_m() and yaw_rad() accessors
  // (talos::geometry::Pose2d from talOS/msgs).
  template <class Pose>
  FollowerOutput step_pose(const Trajectory& trajectory, double t_s,
                           const Pose& measured, double dt_s,
                           SpeedsFrame frame) {
    const talos::geometry::SE2<double>::Vector2 translation(measured.x_m(),
                                                            measured.y_m());
    return step(trajectory, t_s,
                talos::geometry::SE2<double>(measured.yaw_rad(), translation),
                dt_s, frame);
  }

  const FollowerConfig& config() const { return config_; }

 private:
  struct Axis {
    double integral = 0;
    double previous_error = 0;
    double pending_dt_s = 0;  // time since previous_error was taken
    double derivative = 0;    // held between updates of the D term
    bool has_previous = false;

    // `angular`: the error is an angle, so its change is wrapped before it
    // is differentiated. `stall`: dt_s exceeds max_step_s, so the axis
    // starts over at this step (P only).
    double update(const PidGains& gains, double error, double dt_s,
                  bool angular, bool stall);
  };

  FollowerConfig config_;
  Axis x_;
  Axis y_;
  Axis heading_;
};

}  // namespace frc::trajectory
