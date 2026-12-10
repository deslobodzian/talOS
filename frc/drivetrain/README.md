# Swerve Drivetrain Library

Reusable four-module, robot-relative swerve building blocks (`//frc/drivetrain:swerve_drivetrain`, `field_frame_slew`, `signal_anchor`, and `//frc/drivetrain:messages`). Compose `drivetrain::SwerveDrivetrain` inside your robot repository's drivetrain node (no production `talos_cc_node` lives under `frc/`):

```text
ChassisTarget publisher -> drivetrain node -> hardware bridge -> RoboRIO
                              ^                    ^               |
                              |                    |               |
                              +---- hardware state +----- UDP -----+
```

The drivetrain discretizes chassis velocity by taking the SE2 logarithm of
the desired finite-period translation and rotation, compensating motion skew.
It takes each module's shorter steering path and cosine-scaled drive speed
from `talos::geometry::OptimizeSwerveModule`
([`swerve_module.h`](../kinematics/swerve_module.h)), and
desaturates wheel speeds. A wheel asked for less than 0.25% of
its own top speed (its drive `max_velocity_rps` at its wheel radius)
holds the measured steering angle at zero wheel speed
(its drive still takes the [steer coupling](#steer-coupling)'s part), so
heading-hold noise does not re-steer the modules. That is a dead band for any
pose controller: an autonomous controller's feedback at its `yaw_tolerance_rad`
and `position_tolerance_m` must exceed it. Drive requests
use TalonFX velocity control; steering uses position control with continuous
wrapping. Pose estimation and vision run as separate nodes.

Optional `[subsystem]` parameters `max_linear_accel_mps2` and
`max_angular_accel_radps2` limit commanded chassis acceleration before
discretization. Translation uses a vector-magnitude limit in the field frame,
preserving the direction of the velocity change, so a constant field velocity
held while rotating is reached rather than chased in the turning robot frame;
the previous command is rotated by the heading change since the last tick
(robot-frame limiting while the heading is invalid on either tick). Rotation is
limited independently. Each must be finite and nonnegative and defaults to
`0.0`, which leaves that limit disabled; any other value fails construction
naming the key.
The period is the configured node update period, not elapsed wall time.
Disabled, stale/released, non-finite, overflowing or kinematics-rejected targets
and fewer than two live modules neutralize immediately and reset both ramps to
zero. Re-enabling starts a new ramp rather than resuming the previous command.

## Steer coupling

On a coaxial module the drive's gearing runs through the steering axis, so
steering the module with its wheel held still turns the drive motor.
`[geometry] couple_ratio` (one value for the drivetrain; a module's own
`couple_ratio` overrides it, like `wheel_radius_m`) is that coupling in
CTRE's units, its swerve API's `CoupleRatio`: drive-motor **rotor**
rotations per module rotation with the wheel held, signed. Its magnitude
comes from the module's gearing: the drive stages between the motor pinion
and the gear on the coaxial (steering-axis) shaft, e.g. 50/14 = 3.571 on
SDS MK4 and MK4i, the value CTRE's Tuner X swerve generator writes as
`kCoupleRatio`; the node divides it by the drive's
`sensor_to_mechanism_ratio` to get wheel rotations, so it needs the drive
motor's `feedback = "Rotor"`. Construction refuses a non-finite value or one
beyond +-10 rotor rotations per module rotation, naming the key. The
default, 0.0, changes nothing.

With it set, three values exclude or include the steering's part
(`SteerInducedDrive` in [`swerve.h`](../kinematics/swerve.h), coupling times
steering, written once):

- the wheel travel in `/drivetrain/state`'s module positions is the drive
  count minus the coupling times the module's steering since the node
  started. The steering is the steer motor's position (the module's
  absolute azimuth), each step taken the short way round, so a reading that
  wraps is never a turn of steering. The removal happens before the travel
  anchor, and a coupled module's count moves only on ticks where both its
  drive and its steer report, so a step across a silence of either is
  judged once, as one step: a silence longer than 100 ms drops the drive's
  part and the steering's together, whichever returns first. A steer
  silence longer than 100 ms therefore also drops the drive's travel made
  during it (as any unbridged gap does; the pose estimator invalidates its
  estimate across gaps longer than `drivetrain_timeout_us`, releasing
  autonomous);
- the measured wheel speed behind the published chassis motion is the drive
  speed minus the coupling times the steer motor's measured speed, whose
  acquisition time then counts toward `modules_valid`;
- the drive velocity demand is the wheel speed the kinematics ask for plus
  the coupling times the steer's measured speed, so a held wheel's zero
  speed still turns its drive while the module steers. It is added only to
  a demand the node sends: with no live target, while disabled or with no
  setpoint every motor stays neutral, and the devices layer clamps the sum
  to the drive's limits. A non-finite steer speed drops the term.

The sign is per module. What the node sees is the physical coupling times
the drive's `inverted` sign (the drive count's direction) and the azimuth's
sign, set by the module's CANcoder `inverted`; a layout that inverts one
side's drives inverts their coupling too. So a module whose drive or
encoder `inverted` differs from the others takes the opposite sign, through
its own `couple_ratio` entry in `[geometry] modules`. The node does not derive
that sign itself: it would also need every module to be the same model and
handedness, which the config does not say. A wrong sign doubles that
module's odometry error and drives its wheel at twice the coupling times
the steer speed during every steering transient.

Checking the sign at the robot, disabled, on **all four** modules: watch
each module's travel in `/drivetrain/state` (its `distance_m` in Studio),
hold its wheel against the floor and steer the module a quarter turn by
hand. With `couple_ratio = 0.0` the travel moves; with the right value it
stays still, and it moves twice as far if that module's sign is wrong
(negate it for that module). After enabling, watch for steer buzz: the
compensation takes away the damping the drive loop gave the azimuth.

## Code

- [`swerve_drivetrain.h`](swerve_drivetrain.h) / [`swerve_drivetrain.cc`](swerve_drivetrain.cc):
  `drivetrain::SwerveDrivetrain`, a reusable hardware/kinematics component with
  eight `talos::Motor`s, four `talos::CANcoder`s, and a `talos::Gyro`
  (`drivetrain_imu` by default). Exposes `Sample()`, `Drive()`, `LockX()`,
  `SetModuleStates()`, and `Stop()` for composition inside a robot's drivetrain
  node (see [`../integration/drivetrain_fixture.cc`](../integration/drivetrain_fixture.cc)).
- [`field_frame_slew.h`](field_frame_slew.h): pure field-frame linear and
  angular acceleration slew limiter (`FieldFrameSlewLimiter`).
- [`signal_anchor.h`](signal_anchor.h): `ContinuousAnchor`, `SteerTurnTracker`,
  and `MeasurementWindow` for reset-safe odometry and bounded measurement skew.
- [`../kinematics/swerve.h`](../kinematics/swerve.h): inverse and full
  least-squares forward kinematics (including off-center layouts), using
  `talos::geometry::SO2` for principal-valued steering deltas and
  `SE2::Discretize` for finite-period pose matching. The unit boundary
  (`ToRadians`, `ToRotations`, `WheelTravel`, `WheelSpeed`, `WheelRps`,
  and the coupling's `SteerInducedDrive`, `WheelFromDrive`, `DriveFromWheel`)
  uses plain doubles in radians/meters and mechanism rotations. Wheel speeds
  are desaturated together against each module's wheel radius and drive maximum.
- [`../kinematics/geometry.h`](../kinematics/geometry.h): the geometry, read
  from `[subsystems.drivetrain.geometry]`; each module names its drive, steer
  and encoder devices, checked against this subsystem's devices at startup.
  A steer motor must have `continuous_wrap = true`,
  `feedback = "RemoteCANcoder"` with `feedback_sensor` naming its own module's
  encoder, `position_frame = "absolute"` and `sensor_to_mechanism_ratio = 1`
  (the encoder's azimuth then survives a reset, so steering needs no rezero;
  see [position frames](../../talOS/devices/devices.h)); anything else is
  refused.
- `drive_message.fbs` and the `topics` in `BUILD`: `drivetrain::ChassisTarget`,
  `drivetrain::DrivetrainState` and `drivetrain::topics::k*`,
  `//frc/drivetrain:messages`.

`/drivetrain/state` (`DrivetrainState`) is published every tick, whatever
the hardware says:

- A module is live only when its drive motor, steer motor and CANcoder report.
  A missing device neutralizes both motors on that module. Two or more live
  modules can translate and rotate using their own inverse-kinematics setpoints
  and common desaturation; measured chassis speeds use a least-squares solve
  over only those live modules (precomputed fixed-size subset factorizations).
  Coincident or ill-conditioned subsets are not driven or solved. With fewer
  than two modules every motor is neutral. This minimum assumes a failed module
  can passively roll; a mechanically jammed wheel still requires
  the driver to stop. Hardware health identifies missing devices.
- `modules_valid` requires all four complete modules and usable acquisition
  times for each drive position, drive velocity and steer position.
  Partial odometry is deliberately not offered to four-module consumers;
  missing module positions hold their last values while live ones update.
  Wheel distance and Pigeon yaw stay continuous. A sample's step from the
  last published value is motion, including motion made while feedback was
  invalid, unless the device's count may have restarted: a
  `gateway_device_reset_count` change on `/hw/status` since the previous
  sample, more than 100 ms of acquisition time since it (a reset can reach
  `/hw/status` after the device's first new sample), or a step faster than
  four times the drive's `max_velocity_rps` (wheels) or 25 rad/s (yaw) over
  that time plus one control period. Such a sample re-anchors instead of
  moving the value. A wheel sample without an acquisition time (before the
  clock mapping converges) counts tick time.
- `yaw_rad` is the Pigeon's yaw converted from rotations, and `yaw_valid`
  requires usable yaw acquisition timing (including the skew check below).
  Otherwise `yaw_rad` holds the last valid heading (0 before the first).
  Under `--sim` the default instead integrates heading from module rotation,
  valid while the modules are, because WPILib/ideal sims report a valid,
  permanently zero Pigeon yaw. `integrate_heading = true|false` in
  `[subsystem]` overrides that choice; a physics-sim robot config sets
  `[subsystems.drivetrain] integrate_heading = false` to use modeled Pigeon yaw.
- `sample_time_ns` is the oldest relevant **signal acquisition** time, not
  packet assembly or tick time: `Motor::position_time()` and
  `Motor::velocity_time()` for drive motors, `Motor::position_time()` for
  steer motors, and `Gyro::yaw_time()` when using the Pigeon. These APIs
  subtract the signal's reported age from `HardwareLink::sample_time()`,
  mapped into the node clock by the bridge's min-filtered offset
  (`talOS/hardware/`), plus `Motor::velocity_time()` for a steer
  motor whose module has a [steer coupling](#steer-coupling). Steer
  velocity without one, CANcoder measurements and gyro rate do not affect
  timing validity.
  Each consumed time must be known, strictly positive, no later than the
  tick, and at most **50 ms old**. Module acquisition times must span at most
  **20 ms**. These fixed bounds permit normal asynchronous status updates
  without claiming a coherent solution from arbitrarily old/skewed values;
  no extrapolation is performed.
  A bad module time clears `modules_valid` and module-integrated `yaw_valid`,
  but an independently usable Pigeon yaw can remain valid. A bad yaw time
  clears only `yaw_valid`; if otherwise usable modules and Pigeon yaw together
  span more than 20 ms, modules take priority and yaw is rejected.
  The timestamp is the oldest time contributing to either valid product
  (modules or yaw), or 0 when neither is valid. No negative time is cast to
  the unsigned message timestamp. Before clock convergence or with stale
  hardware, neither product is valid.
  Timing rejection does **not** alter connectivity-based degraded driving,
  target freshness or enable gating. Any signal of a motor or the Pigeon
  (used or not) `command_timeout_us` old or older, or of unknown age, is not
  a timing rejection: the gateway marks that device invalid, so it counts as
  disconnected (a motor's module goes neutral). Rejected module times stop
  heading integration; ideal simulation still accumulates an untrusted heading
  during initial clock convergence.

## Local Topics

Topic and target-lane conventions are defined in
[`names.h`](../../talOS/introspection/names.h) and
[`README.md`](../../README.md). This node consumes
`ChassisTarget` targets and publishes `/drivetrain/state`.
Chassis units are meters/second and radians/second; axes are forward X,
left Y, CCW yaw.

See [`data_flow_sizes.cc`](../../tools/data_flow_sizes.cc) for the hardware
bridge and transport contracts.

## Interactive Tools

- `bazel run //frc/drivetrain:send_target -- 1 0 0 2` (or `@talos//frc/drivetrain:send_target`
  from a robot repository) writes a chassis target lane (`--source NAME`,
  default `teleop`) directly for sim/bench testing. Its envelopes use the mode
  generation from `/hw/state/driver_station`; without it they stamp 0 and the
  drivetrain stays neutral. On a robot, drive through the operator interface.
- `bazel run //frc/drivetrain:monitor` (or `@talos//frc/drivetrain:monitor`)
  subscribes to `/hw/status`, `/drivetrain/state` and one target lane
  (`--source NAME`, default `teleop`) and redraws them in the terminal. It
  publishes nothing and holds no hardware.

Follow [hardware configuration](../../talOS/hardware/config.h) and
the [bring-up procedure](../../docs/BRINGUP.md).
A successful build and simulated replay do not validate physical inversion,
steering alignment, gearing, PID tuning, or CAN timing.
