# talOS trajectory

Time-indexed and position-based (arc-length) holonomic trajectories, loaders
for [Choreo](https://choreo.autos) `.traj` files and version-1 `.path.json`
spatial paths, a straight-line generator, alliance flips, `SwerveDynamicModel`,
`HolonomicFollower`, and `MpccController` (online Model Predictive Contouring
Control). A library beside the node stack: it depends on
[`talOS/geometry`](../geometry/README.md), `//talOS/dynamics:dc_motor_model`,
`@eigen3` and `@nlohmann_json` only, never on `talOS/node` or a robot. REQ-DEV-13 (loading), REQ-DEV-14 (markers,
flip), REQ-DEV-15 (followers) and REQ-DEV-20 (straight lines) state what it
does; REQ-RT-06 covers the per-tick calls.

```cpp
#include "talOS/trajectory/choreo.h"
#include "talOS/trajectory/holonomic_follower.h"
#include "talOS/trajectory/mpcc_controller.h"
#include "talOS/trajectory/spatial_path.h"
#include "talOS/trajectory/straight_line.h"
#include "talOS/trajectory/swerve_dynamics.h"
```

`//talOS/trajectory` (`cc_library`, public).

## Frames and units

Field frame, as in `talOS/msgs/geometry.fbs`: origin at the blue-alliance
corner, x downfield, y left, headings CCW+ in radians. SI throughout, with the
unit in every name: `t_s`, `x_m`, `heading_rad`, `vx_mps`, `omega_radps`,
`ax_mps2`, `alpha_radps2`. Choreo writes the same frame and units, so nothing
is converted on load. Velocities are field-relative. Headings are continuous
along the path, as Choreo writes them (not normalised to (-pi, pi]):
`sample()`, `Flip()` and the stored samples never wrap them; wrap only a
difference (`WrapAngle`), as `HolonomicFollower` does for its heading error.
`pose()` wraps its heading to (-pi, pi]; an `SE2` keeps the angle it was
built with ([geometry conventions](../geometry/README.md#conventions)), so
wrap an `SE2`'s `angle()` before comparing it with a heading.

## `Trajectory`

A `TrajectorySample` is `{t_s, x_m, y_m, heading_rad, vx_mps, vy_mps,
omega_radps, ax_mps2, ay_mps2, alpha_radps2}` with `pose()` as a
`geometry::SE2<double>`.

| Call | Does |
|---|---|
| `Trajectory(samples, interpolation, events, split_starts)` | validates (non-empty, finite, times non-negative and strictly increasing, splits in range) and throws `std::invalid_argument` otherwise |
| `sample(t_s)` | the state at `t_s`; at or before the first sample's time (or NaN) the first sample, at or after the total time the last |
| `total_time_s()`, `initial_sample()`, `final_sample()`, `initial_pose()`, `final_pose()` | ends of the path |
| `events()` | event markers (`{name, t_s}`) in time order |
| `EventCursor::advance(trajectory, t_s)` | fires markers: the first call after construction or `reset()` returns every marker at or before `t_s` (one at 0.0 fires on the first tick), each later call those after the previous call's up to `t_s`; it counts markers, so none is skipped or repeated |
| `split_count()`, `split_starts()`, `split(i)` | Choreo splits; `split(i)` is segment `i` re-timed to start at 0 with the markers from its start up to, not including, its end (the last segment also keeps one at its end), so a marker on a boundary is in the later segment only and fires once when the segments run in turn |
| `reserve(n)`, `assign(samples, interpolation)`, `clear()` | rebuild in place for a trajectory made inside `update()`: `assign()` validates like the constructor (unchanged on a throw), clears markers and splits, and allocates nothing while `samples.size() <= capacity()`; `clear()` empties it and keeps the capacity |
| `flipped(flip, field)`, `Flip(sample/pose, flip, field)` | the other alliance's path |

Interpolation between stored samples:

- `kConstantAcceleration` (every sample has `ax`, `ay`, `alpha`): exactly
  ChoreoLib's interpolation. From the earlier sample `a`, with
  `tau = t - a.t`: `x = a.x + a.vx tau + a.ax tau^2 / 2` (likewise `y`, and
  `heading` with `omega`, `alpha`), `vx = a.vx + a.ax tau`, accelerations
  copied. A Choreo solve obeys this model, so it lands on the next sample; a
  file that does not (hand-edited, rounded) can step at a sample, as it
  does in ChoreoLib (`TrajectoryTest.ConstantAccelerationSamplingIsExact`).
- `kHermite` (no accelerations; not something Choreo writes): cubic Hermite
  on positions and velocities, heading taken the short way to the next
  sample; accelerations are its second derivative.

Storage is allocated when the trajectory is built. `sample()`,
`EventCursor::advance()`, `Flip(sample)`, `HolonomicFollower::step()`,
`assign()` within `reserve()` and `MakeStraightLine()` into a trajectory with
`kStraightLineSamples` reserved never allocate (`no_allocation_test`), so they
belong in `update()`; loading, the constructor, `split()` and `flipped()`
allocate and belong in the node's constructor or on a mode change.

## Straight lines

`MakeStraightLine(start, end, limits, out)` fills `out` with a move from
`start` to `end` (field-frame `SE2` poses) along the segment between them,
for a path built from the live pose (taxi, drive to a pose):

```cpp
talos::trajectory::Trajectory line_;            // member
line_.reserve(talos::trajectory::kStraightLineSamples);   // constructor
// update():
const talos::trajectory::StraightLineLimits limits{
    .max_linear_mps = 2.0, .max_linear_accel_mps2 = 3.0,
    .max_angular_radps = 3.0, .max_angular_accel_radps2 = 6.0};
if (const auto made = MakeStraightLine(pose, goal, limits, line_); !made) {
  log(ToString(made.error));   // line_ is empty: the follower commands zero
}
```

- Translation (distance along the segment) and heading each run a
  trapezoidal profile from rest to rest within their speed and acceleration
  limits, triangular when the move is too short to reach the speed limit.
- The duration is the longer of the two axes' minimum times. The other axis
  keeps its acceleration limit and lowers its cruise speed, so both arrive
  together; the heading is therefore not proportional to the distance
  covered.
- The heading turns the short way (`WrapAngle` of the difference; exactly
  pi turns CCW), continuous from `start.angle()`.
- The last sample is `end`'s position, at rest, at the total time; a move
  with no translation and no turn is one sample at t = 0.
- Samples sit at every acceleration change of either axis (at most
  `kStraightLineSamples`, 6) with `kConstantAcceleration`, so `sample()`
  reproduces the profile between them to rounding: the reference adds no
  discretisation error, and tracking error is the follower's alone.
- A non-finite pose (`kNonFinitePose`), a limit that is not finite and
  positive (`kInvalidLimits`), a capacity below `kStraightLineSamples`
  (`kCapacity`, checked whatever the move, so a short move in a test cannot
  hide it) or an overflowing move (`kUnrepresentable`) returns that error and
  leaves `out` empty, so `HolonomicFollower::step` gives zero speeds and
  `valid` false rather than the previous path. It never throws.

The line follows unchanged with `HolonomicFollower`, and flipping it gives
the line between the flipped poses, so a node may flip the goal
(`Flip(pose, ...)`) before building instead of flipping the trajectory.

## Alliance flip

| Flip | Position | Heading | Velocity, acceleration |
|---|---|---|---|
| `AllianceFlip::kRotate` (180 degrees about the field centre) | `x -> L - x`, `y -> W - y` | `pi + heading` | `vx, vy, ax, ay` negated; `omega, alpha` kept |
| `AllianceFlip::kMirror` (across the centre line) | `x -> L - x`, `y` kept | `pi - heading` | `vx, ax, omega, alpha` negated |

Field size is passed in (`FieldDimensions{length_m, width_m}`), never assumed
by the maths, and talOS holds no game's field: the robot supplies its field's
dimensions and the flip its symmetry needs (a rotationally symmetric field
rotates, a mirror-symmetric field mirrors):
`trajectory.flipped(AllianceFlip::kRotate, field)`. Flipping twice returns
the original (rotate: heading plus 2 pi).

## Choreo files

`LoadChoreoFile(path)` and `ParseChoreo(json, source)` return a `LoadResult`:
`trajectory` and `ok()`, or an empty trajectory and `error`, a message that
starts with the file name and names the JSON location
(`auto/two_piece.traj: trajectory.samples[3]: missing "vx"`), or, for text
that is not JSON, the line and column where parsing stopped
(`auto/two_piece.traj: invalid JSON at line 12, column 9: number overflow`).
They never throw or crash on malformed input, however deep or large: an error
never echoes a JSON value or token, only its type or the first 64 bytes of a
string, and what follows the file name is at most 200 bytes, so a node that
logs it on every restart cannot be taken down by its own file.

Plausibility: a sample with `|x|` or `|y|` above 100 m (`kMaxCoordinate_m`),
a time outside 0 to 3600 s (`kMaxTime_s`), or a time not after the previous
sample's is refused, naming the sample.

Accelerations: interpolation is `kConstantAcceleration` only when every
sample has `ax`, `ay` and `alpha`. If any sample lacks one, the whole file
is interpolated with `kHermite`, and `LoadResult::note` says so, naming the
first such sample, for the node to log. `note` is empty for a file Choreo
wrote.

Versions: `version` is an integer; 1 (Choreo v2025.0.x), 2 (v2026.0.0-beta-1)
and 3 (v2026.0.0 to v2026.0.3 and current) are accepted
(`kChoreoMinVersion`..`kChoreoMaxVersion`). Their sample layout is the same;
3 adds `trajectory.config`, which is not read. Any other value (0, 4, a
fraction, a string) or a missing `version` is refused with an error naming
`version`. `testdata/choreo_v3_swerve.traj` is trimmed from Choreo's own
`test-jsons/trajectory/3/swerve.traj`; the other fixtures are generated.

Top-level keys are `name`, `version`, `snapshot`, `params`, `trajectory`,
`events`. Fields read:

| Field | Use |
|---|---|
| `version` | integer 1, 2 or 3 |
| `trajectory.sampleType` | `"Swerve"`; `"Differential"` (or any other value) is refused: holonomic only |
| `trajectory.samples[]` | `t` (s), `x`, `y` (m), `heading` (rad), `vx`, `vy` (m/s), `omega` (rad/s) required; `ax`, `ay` (m/s^2), `alpha` (rad/s^2) read when present in every sample (Choreo always writes them); `fx[4]`, `fy[4]` (N) ignored, neither required nor refused |
| `trajectory.splits` | sample indices where each segment starts; 0 is prepended when the first is not 0; segment `i` runs from `splits[i]` to `splits[i+1]` inclusive of the shared sample |
| `events[]` (top level) | `{name, from: {target, targetTimestamp, offset: {exp, val}}, event}`; time `from.targetTimestamp + from.offset.val` s. As in ChoreoLib, an event whose `targetTimestamp` is not a number, whose time is negative or whose name is empty is dropped, not an error, and `LoadResult::dropped_event_count` counts them; a time past the end is kept |

`trajectory.waypoints` (the waypoints' times), `trajectory.config`,
`snapshot`, `params`, `name` and the event's command payload are ignored: the robot
decides what a marker's name does.

## `HolonomicFollower`

```cpp
talos::trajectory::FollowerConfig config;   // defaults: kp 2 (x, y), 3 (heading)
config.translation.ki = 0.5;
config.translation.integral_limit = 0.5;    // m/s
config.max_step_s = 2 * 0.020;              // two of the node's periods
talos::trajectory::HolonomicFollower follower{config};

const auto out = follower.step(trajectory, elapsed_s, measured_pose, dt_s,
                               talos::trajectory::SpeedsFrame::kRobot);
drive_.send(out.speeds.as<drivetrain::ChassisTarget>());
if (out.finished) ...
```

Per step: the sampled `vx`, `vy`, `omega` as feedforward, plus PID on the
field-frame x and y errors (same gains) and on the heading error taken the
short way across +-pi. The linear command is scaled down to `max_linear_mps`
(keeping its direction) and omega clamped to `max_angular_radps`. `kRobot`
rotates the command into the measured heading's frame, the robot-relative
`ChassisTarget` a robot's drivetrain takes; `kField` leaves it in the field
frame. `ChassisSpeeds::as<M>()` builds any `{vx_mps, vy_mps, omega_radps}`
struct (`drivetrain::ChassisTarget`), and
`step_pose()` takes any pose with `x_m()`, `y_m()`, `yaw_rad()`
(`geometry::Pose2d`).

`FollowerOutput` also carries the reference sample, the errors, `finished`
(the time has reached the end and the pose is within `position_tolerance_m`
and `heading_tolerance_rad` of the final pose) and `valid` (false, with zero
speeds and the controller state untouched, in the cases
`FollowerOutput::valid` lists in
[`holonomic_follower.h`](holonomic_follower.h)). The integral is held within
`integral_limit` (output units); 0 turns it off. The derivative is the
change in error since it was last taken
(the heading's wrapped, so crossing +-pi is not a 2 pi step) over the time
since then; while that time is under `kMinDerivativePeriod_s` (1 ms) it holds
its last value, so a near-zero `dt_s` cannot turn noise into a huge command.
The first step after construction or `reset()` only records the error.
So does a step whose `dt_s` exceeds `max_step_s`, a stalled caller's: the
integral restarts at 0, no derivative spans the gap, and the command is the
feedforward plus P. Set `max_step_s` to two of the caller's periods; it is
required (positive) when a `ki` or `kd` is set.
`reset()` clears the integral and derivative when a trajectory starts or the
robot was disabled. The constructor throws `std::invalid_argument` naming a
negative or non-finite gain, limit, tolerance or `max_step_s`, or a zero
`max_step_s` beside a `ki` or `kd`. Same inputs, same outputs:
the follower is plain arithmetic, with no clock or global state.

## Using it from a node

Trajectory files live in the robot's configuration directory,
`<robot>/main_processor/configuration/trajectories/` (the Choreo project
`.chor` beside its `.traj` files). The routine's subsystem file names each
one under `[trajectories]`, relative to that subsystem file:

```toml
[trajectories]
two_piece = "../trajectories/two_piece.traj"
```

Config load checks each entry and the bundle ships each file
([Configuration](../../ARCHITECTURE.md#configuration)); regenerate the
manifest after adding one. The node opens it by name:
`node.trajectory_path(name)` (the same in Python, as a `str`) returns the
absolute path, or throws naming `trajectories.<name>`
when the subsystem does not declare it:

```cpp
auto loaded = talos::trajectory::LoadChoreoFile(
    node.trajectory_path("two_piece"));
if (!loaded) throw std::invalid_argument(loaded.error);   // constructor
if (!loaded.note.empty()) log(loaded.note);
// The robot's own field: its size, and the flip its symmetry needs.
const talos::trajectory::FieldDimensions field{field_length_m, field_width_m};
const auto flip = talos::trajectory::AllianceFlip::kRotate;
trajectory_ = red ? loaded.trajectory.flipped(flip, field)
                  : std::move(loaded.trajectory);
```

Load and flip in the constructor (or once when the alliance is known). When
the trajectory starts, `follower.reset()` and `cursor.reset()`; then per
tick: `follower.step(...)`, send the speeds on the drivetrain's `auto` lane,
act on each marker in `cursor.advance(trajectory_, elapsed_s)`, and
`release()` the lane once `finished`. A trajectory built from the live pose
inside `update()` uses `reserve()` once and `assign()` (or
`MakeStraightLine()`) per rebuild. Pass `dt_s` as `now()` minus the
previous step, so the follower sees a stall as one step over `max_step_s`.
`elapsed_s` taken as `now()` minus the start includes the stall: on the
first tick back the reference jumps along the path by it, the follower
commands the error that leaves (up to `max_linear_mps`), and `advance()`
returns every marker in the skipped span in that one call, in time order.
Advanced instead by each tick's gap capped at `max_step_s`, `elapsed_s`
counts only observed time and the reference waits where the robot stopped
([durations across a stall](../../docs/NODE_DEVELOPMENT_GUIDE.md#durations-across-a-stall)).
The trajectory library does no actuation gating: the
drivetrain's `Target` and `robot_enabled` still decide whether anything moves.

## Spatial paths (`SpatialPath`, `.path.json`, `SpatialEventCursor`)

`SpatialPath` parameterizes a holonomic path by arc length `s_m` in `[0, L]`
rather than wall-clock time, so shoves, wheel slip, or vision pose corrections
re-project onto the nearest point on the active leg instead of fighting a
runaway clock.

| Call | Does |
|---|---|
| `SpatialPath::FromWaypoints(waypoints, zones, obstacles, markers, hint_limits, sample_step_m)` | fits a smooth cubic Hermite / centripetal Catmull-Rom spline (honoring explicit `tangent_rad` and splitting tangents cleanly at `stop = true` waypoints without an explicit tangent), resamples uniformly in arc length at `<= sample_step_m`, unwraps headings continuously, applies zone corridor/speed/accel tightening, and computes `speed_hint_mps` via a 1D forward-backward curvature and acceleration pass stopping at `stop = true` waypoints and always at the final waypoint |
| `SpatialPath::FromTrajectory(trajectory, corridor_m, hint_limits, sample_step_m)` | extracts arc-length geometry `(x(s), y(s), heading(s))`, tangent, curvature and `dheading_ds` from any time-indexed `Trajectory` (such as a Choreo file) and maps its timed `EventMarker`s to exact arc lengths `s(t_marker)` |
| `sample(s_m)` | O(1) uniform-grid interpolation clamped to `[0, L]` (NaN clamps to 0); 0 allocations |
| `id()` | monotonic non-zero atomic generation counter assigned on every non-empty construction (`FromWaypoints`, `FromSpec`, `FromTrajectory`, `flipped`); `0` for an empty path, so controllers detect in-place flips/rebuilds regardless of buffer address reuse |
| `project(x_m, y_m, s_hint_m, backward_window_m, forward_window_m)` | O(1) continuous piecewise-segment local search in `[max(0, s_hint - back), min(L, s_hint + fwd)]` + golden-section refinement to `< 0.5 mm`, staying on the active branch of self-intersecting paths (figure-8, out-and-back); 0 allocations |
| `estimated_duration_s()` | integral of `ds / max(speed_hint_mps, 0.25)` for finite autonomous step deadlines |
| `flipped(flip, field)` | flips poses, tangents, headings, curvatures (`kMirror` negates curvature and `dheading_ds`; `kRotate` preserves both), and circular obstacles while preserving arc lengths and spatial markers |
| `SpatialEventCursor::advance(s_m, on_event)` | fires every `SpatialEventMarker` with `marker.s_m <= s_m` at most once in `s_m` order (including `s_m == 0.0` on the first tick); holds a non-owning span into the path passed to construction or `reset()`; 0 allocations |

### `.path.json` schema (`SpatialPathSpec`, `ParseSpatialPathSpec`, `SerializeSpatialPathSpec`)

Version-1 JSON schema (`kSpatialPathSchemaVersion = 1`). `ParseSpatialPathSpec`
and `ParseSpatialPath` never throw; error messages start with `<source>: ` and
cap what follows at 200 bytes. `SerializeSpatialPathSpec` writes canonical JSON
with fixed key order, trimmed `%.6f` formatting, and one waypoint/zone/obstacle/
event per line so editing a single waypoint produces a 1-line diff and
`Serialize(Parse(Serialize(s))) == Serialize(s)` holds byte-for-byte.

```json
{
  "version": 1,
  "name": "example_path",
  "sample_spacing_m": 0.02,
  "default_corridor_m": 0.25,
  "default_max_speed_mps": 4,
  "default_max_accel_mps2": 4,
  "waypoints": [
    {"x_m": 0, "y_m": 0, "yaw_rad": 0, "corridor_m": 0.25, "tangent_rad": 0},
    {"x_m": 4, "y_m": 1, "yaw_rad": 1.57, "corridor_m": 0.2, "stop": true}
  ],
  "zones": [
    {"name": "approach", "s_start_m": 1.0, "s_end_m": 3.0, "max_linear_mps": 1.8, "max_linear_accel_mps2": 2.5, "corridor_m": 0.12}
  ],
  "obstacles": [
    {"name": "pillar", "x_m": 2, "y_m": 0.5, "radius_m": 0.35}
  ],
  "events": [
    {"name": "start", "s_m": 0},
    {"name": "prep", "s_m": 3.5, "action": "do prep"}
  ]
}
```

- Top-level optional defaults: `name`, `sample_spacing_m` (default `0.02`,
  minimum `kMinSampleSpacing_m = 0.005 m` so `SpatialPath::project()`'s 2 m
  default window spans at most 400 segments, enforcing bounded O(1) work per
  `RULES.md 3`), `default_corridor_m` (`0.25`), `default_max_speed_mps`
  (`4.0`), `default_max_accel_mps2` (`4.0`).
- `waypoints` (required, `>= 2`): `x_m`, `y_m` (within `kMaxCoordinate_m`), and
  one of `yaw_rad` or `heading_rad` required; `corridor_m` (`> 0`),
  `tangent_rad`, `tangent_strength` (`> 0`), `stop` (`bool`, default `false`),
  `stop_dwell_s` (`>= 0`), and `provenance` (`{source, timestamp_iso,
  pose_std_m}`) optional.
- `zones` (optional): optional `name`, exactly one of `s_start_m` /
  `s_start_frac` and one of `s_end_m` / `s_end_frac`, plus optional positive
  `max_linear_mps` (or `max_speed_mps`), `max_linear_accel_mps2` (or
  `max_accel_mps2`), and `corridor_m`.
- `obstacles` (optional): optional `name`, `x_m`, `y_m` (within
  `kMaxCoordinate_m`), `radius_m > 0`.
- `events` (or `markers`, never both; optional): non-empty `name`, optional
  `action`, and exactly one of `s_m`, `at_s_m`, `at_frac` (`[0, 1]`), or
  `at_distance_before_end_m` (`[0, L]`).
- Unknown versions, duplicate JSON keys, unknown keys, non-finite or
  out-of-range values (positive scalars outside `[1e-5, 1e6]`, non-negative
  scalars outside `[0, 1e6]`, angles outside `[-1e6, 1e6]`), or conflicting
  aliases / position keys are refused.

## `SwerveDynamicModel` and `BatteryVoltageEstimator`

`SwerveDynamicModel` (`swerve_dynamics.h`) shares its electrical motor
constants, winding voltage limiter, and quasi-static weight-transfer equations
directly with `talOS/hardware/sim_physics.h` through the zero-dependency leaf
header [`talOS/dynamics/dc_motor_model.h`](../dynamics/dc_motor_model.h), so
simulation and trajectory/MPCC planning share one single source of truth without
depending on `talOS/hardware` or `talOS/node`.

- `DriveMotorSpec`: factory helpers `KrakenX60`, `KrakenX44`, `Falcon500`
  (backed by `talos::dynamics::DcMotorSpec`) plus gear ratio, stator/supply
  current limits, voltage ceiling, and optional `max_wheel_rps`.
- `cg_height_m` (`>= 0`, default `0.0`): center-of-gravity height for
  quasi-static load transfer (`talos::dynamics::QuasiStaticNormalForces`),
  unloading the front axle during forward launch and loading it during braking.
- `BatterySpec`: `nominal_voltage_v`, `internal_resistance_ohm`,
  `base_current_a`, `brownout_voltage_v`, and `non_drive_current_a` (`>= 0`,
  default `0.0`) reserving bus-voltage headroom for concurrent superstructure
  mechanisms (e.g. shooter/intake spinup).
- `BatteryVoltageEstimator`: zero-allocation first-order low-pass filter
  (default `tau_s = 2.0 s`) reconstructing open-circuit battery voltage
  `V_oc = V_meas + I_total * R_int` clamped to `[brownout_voltage_v + 0.5,
  nominal_voltage_v + 1.0]` so instantaneous drive-current sag never creates a
  positive feedback loop in MPCC.
- `ProjectDiskIntersectStrip`: exact closed-form Euclidean projection of a 2D
  wheel force onto `Disk(0, R) ∩ Strip(u, [f_min, f_max])`, `noexcept` and 0
  allocations.
- `EvaluateSpatialPath` (`spatial_path_eval.h`): evaluates a `SpatialPath`
  against a `SwerveDynamicModel` to report predicted `duration_s`, dynamically
  feasible speed profile, per-wheel grip utilization (`wheel_grip[4]` FL/FR/RL/
  RR including `cg_height_m`), sagged bus voltage, obstacle clearances /
  collisions, and event marker field poses.

## `MpccController`

`MpccController` (`mpcc_controller.h`) tracks a `SpatialPath` online using a
fixed-horizon (`kMpccHorizon = 20`) **Single-Factorization Riccati-ADMM**
solver with fixed-size Eigen matrices and zero external QP dependencies.

```cpp
talos::trajectory::MpccConfig cfg;
cfg.dynamics = swerve_model;  // optional exact per-wheel RTI-ADMM dynamics
talos::trajectory::MpccController mpcc{cfg};

const auto out = mpcc.step(path, measured_pose, vx_mps, vy_mps, omega_radps,
                           cmd_dt_s, talos::trajectory::SpeedsFrame::kRobot);
```

- **Measured velocity frame:** `measured_vx_mps` and `measured_vy_mps` default
  to `SpeedsFrame::kField` (matching `TrajectorySample` and simulation truth);
  pass `SpeedsFrame::kRobot` as `measured_frame` (or via `MpccInput`) when
  supplying robot-relative chassis velocity.
- **Unconditional feasibility, soft constraints, & zero allocations:**
  Circular obstacles and spatial corridors in `MpccController` are **soft L1
  constraints** solved via exact closed-form 2D proximal operators — they
  express preferred avoidance and lateral tracking rather than a hard geometric
  clearance guarantee. Under large disturbances, conflicting geometry, or
  actuator/traction limits, the solver stays unconditionally feasible by
  allowing slack instead of failing; the autonomous node's `max_path_error_m`
  enforces the hard safety bound. `step()`, `reset()`, and `predicted_horizon()`
  perform zero heap allocations (`no_allocation_test`).
- **Bounded-iteration convex per-wheel RTI-ADMM (`config.dynamics`):** When
  `config.dynamics` is set, the controller solves a 7-state, 9-input
  (`u = [f_0x, f_0y, ..., f_3x, f_3y, v_s]`, with wheel forces internally
  normalized by `mass_kg * g / module_count` to `O(1)` dimensionless units)
  time-varying LQR Riccati-ADMM with a single per-tick Cholesky factorization,
  frozen per-stage `B_k(yaw_k)`, `cg_height_m` quasi-static load transfer scaled
  by `dynamics_margin` (default `0.90`), optional `wheel_force_balance_weight`
  (default `0.0`), self-consistent load-transfer and battery-sag tightening, and
  exact per-wheel `ProjectDiskIntersectStrip` projection (omnidirectional disk
  near rest, `v_p < 0.05 m/s`). Under `cg_height_m > 0`, the optimizer shifts
  launch force onto loaded rear wheels and braking force onto loaded front
  wheels automatically. Without `config.dynamics`, it runs the fast 4-input
  scalar-disk solver.
- **Bounded compute, stalled-caller clamp, and path identity:**
  `MpccConfig::max_iterations` (default `30`) is capped at
  `kMaxMpccIterations = 100` in the constructor (`RULES.md 3`).
  `MpccConfig::max_step_s` (default `0.1 s`, validated in `(0, 1.0]`) clamps
  `cmd_dt_s` inside `step()` so a stalled caller cannot integrate an unbounded
  velocity jump. Path changes (including in-place alliance flips with the same
  sample buffer and length) are detected via `SpatialPath::id()`, resetting
  `s_hint_` and warm-start state immediately.
- **Diagnostics and fallback contract:** `MpccOutput` reports `iterations`,
  dimensionless Boyd/OSQP-normalized infinity-norm residuals `primal_residual =
  r_prim / (1 + norm_prim)` and `dual_residual = r_dual / (1 + norm_dual)`
  (computed over O(1) solver coordinates — local position/progress error in m,
  velocity/progress rate in m/s, yaw rate in rad/s, scalar accelerations in
  m/s^2 and rad/s^2, and dynamic wheel forces as dimensionless g-fractions
  `f / (m*g/M)` — in the exact same dimensionless units as `primal_tolerance` /
  `dual_tolerance`, default `3e-3`), and `iteration_cap_hit`. Hitting `max_iterations` sets `iteration_cap_hit = true`
  while still returning the feasible projected stage-0 iterate (`used_fallback =
  false`), which satisfies the linearized stage-0 dynamics/force bounds even
  though a truncated iterate may be suboptimal relative to the converged QP
  solution. `used_fallback = true` is reserved for invalid/non-finite inputs, an
  empty path, or numerical breakdown, falling back deterministically to the
  closed-form contouring law projected into the dynamic envelope (or zero
  velocity on invalid inputs).
- **Stop waypoints and completion:** Interior `stop = true` waypoints latch as
  temporary horizon caps until reached at low speed (preventing shortcutting on
  self-intersecting out-and-back paths). `finished` becomes true once within
  `position_tolerance_m`, `yaw_tolerance_rad`, `end_speed_tolerance_mps`, and
  `end_omega_tolerance_radps` of `final_pose()`.

## `RoutineGrammar`

`routine_grammar.h` provides the canonical parser (`ParseRoutineStep`) and
formatter (`FormatRoutineStep`) for autonomous routine step strings shared
between runtime autonomous nodes and Studio tooling: `mpcc <path>`,
`follow <traj> [split <index>]`, `drive_to <pose>`, `wait <seconds>`,
`do <action>`, `start <action>`, and `stop <subsystem>[:<source>]`. Wait
durations must be finite in `[kMinRoutineWait_s, kMaxTime_s]` (`[1e-5, 3600] s`,
matching `FormatRoutineStep`'s `%.6f` rounding floor so
`FormatRoutineStep(*ParseRoutineStep(s).step)` is total, with no sign prefix or
hex floats) and are parsed strictly with `std::strtod` (no floating-point
`std::from_chars`, preserving macOS 13.4+ portability). For `stop`, both
`<subsystem>` and optional `<source>` must satisfy `NAMING.md` segment rules
(`IsValidRoutineSegment`: 1..24 bytes, starts with `[a-z]`, only `[a-z0-9_]`,
no `__` or trailing `_`).

## Tests

`bazel test //talOS/dynamics:all //talOS/trajectory:all //talOS/simulation:swerve_dynamics_parity_test`.
`dc_motor_model_test` checks shared DC motor constants, winding voltage
limiting, and quasi-static normal-force transfer.
`straight_line_test` checks generated lines against trapezoids worked by hand.
`spatial_path_test` covers spline arc-length accuracy, `FromTrajectory`,
`.path.json` parsing/rejection and 600+ seeded fuzz/malformed inputs, canonical
JSON round-trip idempotence and 1-line waypoint diff stability,
`SpatialPath::id()` monotonicity, `EvaluateSpatialPath`, alliance flip
double-flip identity, monotone projection on out-and-back and figure-8 paths,
and `SpatialEventCursor`.
`routine_grammar_test` covers parsing, canonical formatting, round-trips,
totality across the `1e-5 s` floor, and rejection across all seven routine step
verbs.
`mpcc_controller_test` runs closed-loop simulations across straight, square,
S-curve, out-and-back, corner-cutting corridors, 0.8 m mid-path shoves,
circular obstacle avoidance, alliance flip symmetry, non-finite fallbacks,
`max_iterations` and `max_step_s` bounds, in-place path flip reset via
`SpatialPath::id()`, `ProjectDiskIntersectStrip` variational inequality on 2000
randomized cases, `BatteryVoltageEstimator` load-sag + noise stability,
bounded-iteration per-wheel RTI-ADMM dynamics, `Disk ∩ Strip`, `cg_height_m`
weight-transfer load shifting, and default-config (`max_iterations = 30`)
nominal closed-loop convergence across dynamic and scalar modes. `no_allocation_test` proves zero heap
allocations across all per-tick calls. `swerve_dynamics_parity_test` checks 1:1
agreement (`< 5%`) against `PhysicsSimBackend::StepChassisDynamic` including
`cg_height_m = 0.25` weight transfer.
`testdata/choreo_v3_swerve.traj` is Choreo's own output (trimmed); the rest are
generated: `curve.traj` (version 3) a half circle sampled from an analytic path
with a continuous heading past pi (the follower's path), `splits_events.traj`
(version 2) two constant-acceleration segments with a split and
waypoint-anchored events (the allocation test's).
