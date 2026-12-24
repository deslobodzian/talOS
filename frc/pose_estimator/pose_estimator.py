"""Pose estimator: swerve odometry fused with camera pose observations.

The estimator folds every drivetrain sample (module positions and gyro yaw,
taken at sample_time_ns) into its estimate, in sequence; every tick it adds
every camera observation that arrived since the previous tick and passes the
checks below, in capture-time order, and publishes the field pose on
/pose_estimator/state. It owns no actuators and runs whether the robot is
enabled or not.

Both inputs arrive through at-drain callback subscriptions, which deliver
every message in sequence at the drain right before update() and wake
nothing. A latest-value read would keep one drivetrain sample of the four the
drivetrain publishes per tick, integrating odometry over 20 ms steps that
cannot follow a robot turning while it drives, and would lose all but the
newest camera frame per tick (and an invalid frame could hide a valid one).
The drivetrain callback integrates each sample; the camera callback only
queues valid, tagged frames, at most MAX_PENDING_OBSERVATIONS per camera, and
update() fuses the queue.

The estimate is valid while its newest usable drivetrain sample is at most
drivetrain_timeout_us old (and a drivetrain state was published within that
time). A state that carries no usable measurement (invalid modules or yaw, a
non-finite value, no sample time, out of order, stale at delivery) changes
nothing: the pose and the velocity stay those of the last usable sample, and
sample_time_ns stays its time. So through a short CAN silence, which the
drivetrain reports as invalid modules past its own 50 ms age bound, the
estimate stays valid and unmoved, never extrapolated, and the first usable
sample after it folds in the wheel travel of the gap in one step; if that
first usable sample is more than drivetrain_timeout_us after the held one
while the estimate was still valid (past the drivetrain's kMaxBridgedGapNs,
where it re-anchors and drops gap travel), the tick publishes invalid (and
drops the held sample until a newer usable sample arrives) so autonomous
releases its drive lane cleanly (README.md, "Rules (both backends)").
A state rejected as implausible invalidates the estimate until the next
usable one.

The configured initial_* pose is the startup seed in the blue-origin field
frame. It is trusted (localized) only once a fresh, attached, disabled Driver
Station view reports a known alliance; on red the seed is the field-flipped
pose (the rotation by pi about the field centre that autonomous applies to its
blue-origin targets). While the robot has not been enabled and cameras have
not confirmed a pose, an alliance change re-seeds. The first enabled view
fixes the decision; an enabled-first restart never trusts the seed.

Two backends share this shell, its checks and its tests; `backend` picks one:

- "kalman": wpimath's SwerveDrive4PoseEstimator, a steady-state Kalman gain
  with latency compensation by odometry replay. Odometry goes in through
  updateWithTime(sample time), never update(), which reads a wall clock.
- "factor_graph": a GTSAM fixed-lag smoother (iSAM2) over one Pose2 per
  integrated drivetrain sample: wheel-odometry BetweenFactors, a prior on the
  first pose, and one PriorFactor per accepted observation. The lag window
  is max_observation_age_us. No GTSAM exception leaves update(): the
  smoother restarts at the last good estimate, and an observation whose
  update failed is rejected.

Invalid/no-tag camera states carry no measurement and are skipped. A measurement
is rejected (and counted) when its camera's queue overflowed before update()
ran, or when it carries a non-finite value or a standard deviation below
MIN_OBSERVATION_STD_M / MIN_OBSERVATION_STD_RAD, arrives before any odometry,
was taken before the first odometry sample, is too old or too far in the
future, or is outside the field. A measurement too far ahead of odometry
but not of the node's clock waits one tick for drivetrain states still in
the backlog (awaits_odometry) before that check rejects it.
Once localized, measurements pass position and wrapped-yaw innovation gates
against the estimate at their sample time. An untrusted startup seed does not
gate measurements. Localization (and large innovations once localized) requires
three consecutive, mutually consistent measurements within 0.5 s; agreement
uses the same gates after compensating for intervening odometry. With multiple
configured cameras, at least two distinct cameras must supply that evidence.
A confirmed large innovation resets the backend to that measurement, so the
evidence for the old pose cannot outvote it.

While the node is built for the launcher's --describe probe
(node.describing), it validates its configuration and declares its endpoints
but builds no backend and imports neither wpimath nor gtsam: those imports
are most of a cold describe. The probe never runs update().
"""

import bisect
import collections
import importlib
import math
import operator

import numpy as np
import talos
from drivetrain import topics as drivetrain_topics
from drivetrain.DrivetrainState import DrivetrainState
from geometry.PoseEstimate import PoseEstimate
from geometry.PoseObservation import PoseObservation
from pose_estimator import topics
from pose_estimator.PoseEstimatorStatus import PoseEstimatorStatus
from pose_estimator.PoseSeed import PoseSeed

# wpimath, bound by _load_wpimath() when the backend is built.
Pose2d = Rotation2d = Transform2d = Translation2d = Twist2d = None
SwerveDrive4PoseEstimator = SwerveDrive4Kinematics = SwerveModulePosition = None

# wpimath's pose buffer (SwerveDrivePoseEstimator kBufferDuration): an older
# observation could not be replayed against odometry.
MAX_OBSERVATION_AGE_LIMIT_US = 1_500_000
MODULE_COUNT = 4
# The subsystem whose state this node reads and whose geometry it uses.
DRIVETRAIN = "drivetrain"
# Relocalization requires sustained evidence, independent of reported confidence.
RELOCALIZATION_COUNT = 3
RELOCALIZATION_WINDOW_S = 0.5
VISION_BLIND_WARNING_S = 5.0
# A smaller observation standard deviation is no camera's real precision; in
# the factor graph it would only make the linear system ill-conditioned.
MIN_OBSERVATION_STD_M = 1e-4
MIN_OBSERVATION_STD_RAD = 1e-4
# GTSAM's C++ exceptions as pybind11 raises them: its own (an indeterminant
# linear system, a missing or duplicate key) as RuntimeError, std::out_of_range
# key lookups as IndexError. Either leaves the smoother unusable.
_GTSAM_ERRORS = (RuntimeError, IndexError)
_NS = 1e9
_US = 1e6
_SAMPLE_TIME = operator.attrgetter("time_s")
# Observations queued per camera between two update()s: over a second of a
# 60 fps camera, and the framework's per-topic, per-drain delivery cap. A
# longer stall drops (and counts as rejected) the oldest, which the age limit
# would mostly reject anyway; it also bounds the work of one update().
MAX_PENDING_OBSERVATIONS = 64
# Accepted drivetrain samples kept to judge plausibility over an update
# period: about five at 200 Hz; the cap only bounds pathological sample
# times.
MAX_REFERENCE_SAMPLES = 64
_KNOWN_ALLIANCES = (talos.Alliance.BLUE, talos.Alliance.RED)
_ALLIANCE_FLIPS = ("rotate", "mirror")


def _load_wpimath():
    global Pose2d, Rotation2d, Transform2d, Translation2d, Twist2d
    global SwerveDrive4PoseEstimator, SwerveDrive4Kinematics
    global SwerveModulePosition
    from wpimath.estimator import SwerveDrive4PoseEstimator
    from wpimath.geometry import (Pose2d, Rotation2d, Transform2d,
                                  Translation2d, Twist2d)
    from wpimath.kinematics import (SwerveDrive4Kinematics,
                                    SwerveModulePosition)


def _positive(node, key, default):
    value = node.param(key, default)
    if isinstance(value, bool) or not (math.isfinite(value) and value > 0):
        raise ValueError(f"pose_estimator: {key} must be positive and "
                         f"finite, got {value}")
    return value


def _initial_pose(node):
    """(x_m, y_m, yaw_rad) of the configured startup seed."""
    values = []
    for key in ("initial_x_m", "initial_y_m", "initial_yaw_rad"):
        value = node.param(key, 0.0)
        if isinstance(value, bool) or not math.isfinite(value):
            raise ValueError(f"pose_estimator: {key} must be finite, got {value}")
        values.append(value)
    return tuple(values)


def _std_devs(node, table, prefix, defaults):
    return tuple(_positive(node, f"{table}.{prefix}_{axis}", default)
                 for axis, default in zip(("x_m", "y_m", "yaw_rad"), defaults))


def _drivetrain_period_s(node):
    """The drivetrain's period_us, the shortest interval its states'
    readings span. Required in the drivetrain's own table: without one the
    drivetrain runs at [robot] period_us, which a node cannot read, and the
    estimator's own period is a different number on the robot."""
    period_us = node.param_of(DRIVETRAIN, "period_us")
    if isinstance(period_us, bool) or not (math.isfinite(period_us) and period_us > 0):
        raise ValueError(f"pose_estimator: {DRIVETRAIN} period_us must be "
                         f"positive, got {period_us}")
    return period_us / _US


def _module_offsets(node):
    """(x_m, y_m) per module, read from the drivetrain's own geometry.

    [subsystems.drivetrain.geometry].modules is the one source: its order is
    the order of the module fields in DrivetrainState.
    """
    offsets = []
    while True:
        prefix = f"geometry.modules[{len(offsets)}]"
        x = node.param_of(DRIVETRAIN, f"{prefix}.x_m", None)
        if x is None:
            break
        y = node.param_of(DRIVETRAIN, f"{prefix}.y_m")
        if (isinstance(x, bool) or isinstance(y, bool)
                or not (math.isfinite(x) and math.isfinite(y))):
            raise ValueError(f"pose_estimator: {DRIVETRAIN} {prefix} offset "
                             f"must be finite, got ({x}, {y})")
        offsets.append((x, y))
    if len(offsets) != MODULE_COUNT:
        raise ValueError(f"pose_estimator: [subsystems.{DRIVETRAIN}.geometry] "
                         f"must list {MODULE_COUNT} modules with x_m, got "
                         f"{len(offsets)}")
    return offsets


def module_positions(state):
    """The four SwerveModulePositions of a DrivetrainState, or None when a
    value is non-finite."""
    raw = (
        (state.module0_distance_m, state.module0_angle_rad),
        (state.module1_distance_m, state.module1_angle_rad),
        (state.module2_distance_m, state.module2_angle_rad),
        (state.module3_distance_m, state.module3_angle_rad),
    )
    positions = []
    for distance, angle in raw:
        if not (math.isfinite(distance) and math.isfinite(angle)):
            return None
        positions.append(SwerveModulePosition(distance, Rotation2d(angle)))
    return tuple(positions)


def _bracket(samples, time_s):
    """(before, after): the retained samples around time_s (equal at the
    ends). Sample times strictly increase, so a binary search finds them."""
    index = min(bisect.bisect_left(samples, time_s, key=_SAMPLE_TIME),
                len(samples) - 1)
    after = samples[index]
    return (samples[index - 1] if index else after), after


def _odometry_at(samples, time_s):
    """Interpolate retained odometry with the samples' constant-twist arc."""
    before, after = _bracket(samples, time_s)
    span = after.time_s - before.time_s
    if span <= 0:
        return after.odometry
    fraction = min(max((time_s - before.time_s) / span, 0.0), 1.0)
    twist = before.odometry.log(after.odometry)
    return before.odometry.exp(Twist2d(twist.dx * fraction,
                                      twist.dy * fraction,
                                      twist.dtheta * fraction))


def _is_finite_pose(pose):
    return all(map(math.isfinite, (pose.X(), pose.Y(), pose.rotation().radians())))


class KalmanBackend:
    """wpimath.estimator.SwerveDrive4PoseEstimator."""

    def __init__(self, kinematics, initial, state_std):
        self.kinematics = kinematics
        self.state_std = state_std
        self.estimator = None
        self.initial_pose = Pose2d(initial[0], initial[1],
                                   Rotation2d(initial[2]))
        self.samples = collections.deque()
        self.yaw = Rotation2d()
        self.positions = None
        self.reset_s = -math.inf  # sample time of the last reset
        self.odometry_failure_count = 0
        self.observation_failure_count = 0

    def start(self, time_s, yaw, positions):
        self.estimator = SwerveDrive4PoseEstimator(
            self.kinematics, yaw, positions, self.initial_pose,
            self.state_std, (1.0, 1.0, 1.0))
        self.estimator.updateWithTime(time_s, yaw, positions)
        self.samples.append(_Sample(0, time_s, self.initial_pose))
        self.yaw, self.positions = yaw, positions

    def add_odometry(self, time_s, yaw, positions):
        self.estimator.updateWithTime(time_s, yaw, positions)
        wheels = self.kinematics.toTwist2d(self.positions, positions)
        twist = Twist2d(wheels.dx, wheels.dy, (yaw - self.yaw).radians())
        self.samples.append(_Sample(
            0, time_s, self.samples[-1].odometry.exp(twist)))
        cutoff = time_s - MAX_OBSERVATION_AGE_LIMIT_US / _US
        while len(self.samples) > 1 and self.samples[1].time_s < cutoff:
            self.samples.popleft()
        self.yaw, self.positions = yaw, positions

    def add_observation(self, time_s, pose, std_devs):
        if time_s < self.reset_s:
            # wpimath's buffer starts at the reset: an older observation is
            # moved by the odometry since its time and fused at the reset
            # sample, as the factor graph attaches it to its restart sample.
            pose = pose.transformBy(Transform2d(
                _odometry_at(self.samples, time_s),
                _odometry_at(self.samples, self.reset_s)))
            time_s = self.reset_s
        self.estimator.addVisionMeasurement(pose, time_s, std_devs)
        return True

    def reset(self, yaw, positions, pose=None):
        """Adopts (yaw, positions) as the odometry baseline without
        integrating the step to them; with `pose`, the estimate continues
        from there. wpimath clears its pose buffer, so the newest sample's
        time is recorded at the reset pose again: an observation fused
        after the reset (in the same tick or later) is not dropped."""
        self.estimator.resetPosition(
            yaw, positions, self.pose() if pose is None else pose)
        self.reset_s = self.samples[-1].time_s
        self.estimator.updateWithTime(self.reset_s, yaw, positions)
        self.yaw, self.positions = yaw, positions

    def pose(self):
        return self.estimator.getEstimatedPosition()

    def pose_at(self, time_s):
        sample_at = getattr(self.estimator, "sampleAt", None)
        if sample_at is not None and time_s >= self.reset_s:
            sampled = sample_at(time_s)
            if isinstance(sampled, Pose2d):
                return sampled
        return self.pose().transformBy(
            Transform2d(self.samples[-1].odometry,
                        _odometry_at(self.samples, time_s)))


# One integrated drivetrain sample: its graph key, when it was taken and the
# dead-reckoned pose there (odometry alone, before any observation).
_Sample = collections.namedtuple("_Sample", "key time_s odometry")


class FactorGraphBackend:
    """gtsam.IncrementalFixedLagSmoother over one Pose2 per odometry sample.

    An observation taken between two samples is attached to the nearer one
    as a PriorFactorPose2, after moving it by the odometry between its own
    time and that sample's. The dead-reckoned pose at the observation time
    follows the constant twist between the two samples (the same arc the
    odometry step assumes), so the attachment adds no error for motion of
    constant velocity across one sample interval; otherwise it adds the
    deviation from that arc over at most half an interval (millimetres only
    under extreme acceleration at the drivetrain's 5 ms samples), plus
    nothing of the time offset, which nearest-key attachment alone would
    cost: speed times half an interval, 1 cm at 4 m/s.

    A GTSAM exception leaves iSAM2 unusable (the failed factor stays in its
    graph and every later update fails), so none escapes: the smoother
    restarts (_restart) at the last good estimate. A failed odometry step
    is kept; a failed observation is dropped and reported as not fused.

    odometry_std is the odometry's uncertainty accumulated over one update
    period of the node. Each BetweenFactor covers one drivetrain sample
    interval dt and gets that sigma scaled by sqrt(dt / period) (white noise:
    variance grows with time), so the odometry weighs the same against the
    cameras whatever the drivetrain's rate, and a longer step after a gap
    is trusted less. dt is floored at the drivetrain's period: a state's
    sample time is its oldest reading, so when the most-lagging device
    changes a step can be microseconds long while its wheel travel spans at
    least one refresh, and a sigma scaled by that dt would be over-confident
    (and, at nanoseconds, makes iSAM2 fail and restart).
    """

    def __init__(self, kinematics, update_period_s, min_step_s, lag_s,
                 initial, odometry_std, prior_std):
        # Loaded here, for this backend only, so a kalman configuration never
        # loads gtsam's ~150 MB of native code.
        self.gtsam = importlib.import_module("gtsam")
        self.kinematics = kinematics
        self.lag_s = lag_s
        self.update_period_s = update_period_s
        self.min_step_s = min_step_s
        self.odometry_std = np.array(odometry_std)
        self.prior_noise = self.gtsam.noiseModel.Diagonal.Sigmas(
            np.array(prior_std))
        self.smoother = None
        # The samples whose keys are still in the smoother, plus the newest
        # marginalized one as the interpolation anchor just past the window
        # and, after a restart, older ones kept for their odometry only.
        self.samples = collections.deque()
        self.origin = None  # the sample the smoother (re)started at
        self.next_key = 0
        self.yaw = Rotation2d()
        self.positions = None
        self.estimate = Pose2d()
        self.initial_pose = Pose2d(initial[0], initial[1],
                                   Rotation2d(initial[2]))
        self.odometry_failure_count = 0
        self.observation_failure_count = 0

    def start(self, time_s, yaw, positions):
        self._append(time_s, self.initial_pose)
        self._restart(self.initial_pose)
        self.yaw, self.positions = yaw, positions

    def add_odometry(self, time_s, yaw, positions):
        # wpimath SwerveDriveOdometry's step: the wheels' twist, with the
        # gyro's heading change in place of the wheels'.
        wheels = self.kinematics.toTwist2d(self.positions, positions)
        twist = Twist2d(wheels.dx, wheels.dy, (yaw - self.yaw).radians())
        previous = self.samples[-1]
        guess = self.estimate.exp(twist)
        odometry = previous.odometry.exp(twist)
        finite_odometry = _is_finite_pose(odometry)
        sample = self._append(time_s, odometry if finite_odometry else previous.odometry)
        if not (finite_odometry and _is_finite_pose(guess)) or self.smoother is None:
            self._restart(guess if finite_odometry else odometry, "odometry")
        else:
            g = self.gtsam
            graph, values = g.NonlinearFactorGraph(), g.Values()
            stamps = g.FixedLagSmootherKeyTimestampMap()
            noise = g.noiseModel.Diagonal.Sigmas(self.odometry_std * math.sqrt(
                max(time_s - previous.time_s, self.min_step_s) / self.update_period_s))
            graph.add(g.BetweenFactorPose2(
                previous.key, sample.key, self._pose2(Pose2d().exp(twist)), noise))
            values.insert(sample.key, self._pose2(guess))
            stamps.insert((sample.key, time_s))
            if not self._update(graph, values, stamps, "odometry"):
                self._restart(guess, "odometry")
        self.yaw, self.positions = yaw, positions

    def add_observation(self, time_s, pose, std_devs):
        if self.smoother is None:
            self._restart(self.estimate, "observation")
            if self.smoother is None:
                return False
        sample = self._attach(time_s)
        moved = pose.transformBy(Transform2d(self._odometry_at(time_s), sample.odometry))
        if not _is_finite_pose(moved):
            self._count_failure("observation")
            return False
        g = self.gtsam
        graph = g.NonlinearFactorGraph()
        graph.add(g.PriorFactorPose2(
            sample.key, self._pose2(moved), g.noiseModel.Diagonal.Sigmas(np.array(std_devs))))
        if self._update(graph, g.Values(), g.FixedLagSmootherKeyTimestampMap(), "observation"):
            return True
        self._restart(self.estimate, "observation")
        return False

    def reset(self, yaw, positions, pose=None):
        """Adopts (yaw, positions) as the odometry baseline; restarts at `pose` if given."""
        if pose is not None:
            self._restart(pose)
        self.yaw, self.positions = yaw, positions

    def pose(self):
        return self.estimate

    def pose_at(self, time_s):
        return self.estimate.transformBy(
            Transform2d(self.samples[-1].odometry, self._odometry_at(time_s)))

    def _pose2(self, pose):
        return self.gtsam.Pose2(pose.X(), pose.Y(), pose.rotation().radians())

    def _append(self, time_s, odometry):
        sample = _Sample(self.next_key, time_s, odometry)
        self.samples.append(sample)
        self.next_key += 1
        # The smoother marginalizes keys stamped before latest - lag.
        cutoff = time_s - self.lag_s
        while len(self.samples) > 1 and self.samples[1].time_s < cutoff:
            self.samples.popleft()
        return sample

    def _count_failure(self, kind):
        if kind == "odometry":
            self.odometry_failure_count += 1
        else:
            self.observation_failure_count += 1

    def _restart(self, pose, kind="odometry"):
        """A new smoother holding only the newest sample, at `pose` under the
        prior_std prior; falls back to the last finite estimate (or origin)."""
        self.origin = self.samples[-1]
        fallback = self.estimate if _is_finite_pose(self.estimate) else Pose2d()
        failed = not _is_finite_pose(pose)
        for candidate in ((fallback,) if failed else (pose, fallback)):
            try:
                g = self.gtsam
                self.smoother = g.IncrementalFixedLagSmoother(self.lag_s, g.ISAM2Params())
                pose2 = self._pose2(candidate)
                graph, values = g.NonlinearFactorGraph(), g.Values()
                stamps = g.FixedLagSmootherKeyTimestampMap()
                graph.add(g.PriorFactorPose2(self.origin.key, pose2, self.prior_noise))
                values.insert(self.origin.key, pose2)
                stamps.insert((self.origin.key, self.origin.time_s))
                self.smoother.update(graph, values, stamps)
                self._read_estimate()
                if failed:
                    self._count_failure(kind)
                return
            except _GTSAM_ERRORS:
                failed = True
        self.estimate, self.smoother = fallback, None
        self._count_failure(kind)

    def _update(self, graph, values, stamps, kind):
        """Folds the factors into the smoother and reads the new estimate;
        False, after counting the failure, when GTSAM raised."""
        try:
            self.smoother.update(graph, values, stamps)
            self._read_estimate()
        except _GTSAM_ERRORS:
            self._count_failure(kind)
            return False
        return True

    def _alive(self, sample):
        """Whether sample's key is in the smoother: neither older than its
        (re)start nor marginalized."""
        return (sample.key >= self.origin.key
                and sample.time_s >= self.samples[-1].time_s - self.lag_s)

    def _attach(self, time_s):
        before, after = _bracket(self.samples, time_s)
        nearer = (before if time_s - before.time_s <= after.time_s - time_s
                  else after)
        if self._alive(nearer):
            return nearer
        # nearer was marginalized, or the smoother restarted after it: the
        # next live sample stands in (the restart sample when after
        # predates the restart too).
        return after if self._alive(after) else self.origin

    def _odometry_at(self, time_s):
        return _odometry_at(self.samples, time_s)

    def _read_estimate(self):
        latest = self.smoother.calculateEstimatePose2(self.samples[-1].key)
        x, y, theta = latest.x(), latest.y(), latest.theta()
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(theta)):
            raise RuntimeError(f"non-finite estimate ({x}, {y}, {theta})")
        self.estimate = Pose2d(x, y, Rotation2d(theta))


class PoseEstimator:
    def __init__(self, node):
        self.node = node
        module_offsets = _module_offsets(node)
        max_age_us = node.param("max_observation_age_us",
                                MAX_OBSERVATION_AGE_LIMIT_US)
        if (isinstance(max_age_us, bool)
                or not (math.isfinite(max_age_us)
                        and 0 < max_age_us <= MAX_OBSERVATION_AGE_LIMIT_US)):
            raise ValueError(
                f"pose_estimator: max_observation_age_us must be in "
                f"(0, {MAX_OBSERVATION_AGE_LIMIT_US}] (wpimath's pose "
                f"buffer), got {max_age_us}")
        self.max_age_s = max_age_us / _US
        self.future_tolerance_s = _positive(
            node, "observation_future_tolerance_us", 20_000) / _US
        drivetrain_timeout_us = _positive(
            node, "drivetrain_timeout_us", 100_000)
        self.drivetrain_timeout_s = drivetrain_timeout_us / _US
        self.drivetrain_timeout_ns = round(drivetrain_timeout_us * 1000)
        # Typical swerve wheel free speed is ~4.6 m/s; default includes >2x margin.
        self.max_odometry_speed_mps = _positive(
            node, "max_odometry_speed_mps", 10.0)
        self.max_odometry_yaw_rate_radps = _positive(
            node, "max_odometry_yaw_rate_radps", 25.0)
        field = node.field
        if field is None:
            raise ValueError(
                "pose_estimator: [field] length_m and width_m are required "
                "in robot.toml")
        self.field_length_m = field.length_m
        self.field_width_m = field.width_m
        self.max_innovation_m = _positive(node, "max_innovation_m", 3.0)
        self.max_yaw_innovation_rad = _positive(
            node, "max_yaw_innovation_rad", 0.2618)
        initial = _initial_pose(node)
        self.alliance_flip = node.param("alliance_flip", "rotate")
        if self.alliance_flip not in _ALLIANCE_FLIPS:
            raise ValueError(
                f"pose_estimator: alliance_flip must be \"rotate\" or "
                f"\"mirror\", got {self.alliance_flip!r}")
        backend = node.param("backend")
        # Both backends' tables are read and validated whichever is
        # selected: reading declares the keys (the launcher refuses a key no
        # node reads), and switching backends cannot surface a bad value.
        kalman_args = (initial, _std_devs(node, "kalman", "state_std",
                                          (0.1, 0.1, 0.1)))
        factor_graph_args = (
            node.period, _drivetrain_period_s(node), self.max_age_s, initial,
            _std_devs(node, "factor_graph", "odometry_std",
                      (0.01, 0.01, 0.005)),
            _std_devs(node, "factor_graph", "prior_std", (1.0, 1.0, 0.5)))
        if backend == "kalman":
            backend_args = kalman_args
        elif backend == "factor_graph":
            backend_args = factor_graph_args
        else:
            raise ValueError(f"pose_estimator: backend must be \"kalman\" or "
                             f"\"factor_graph\", got {backend!r}")
        # The --describe probe never runs update(), so it needs no backend.
        self.backend = None
        if not node.describing:
            _load_wpimath()
            kinematics = SwerveDrive4Kinematics(*(
                Translation2d(x, y) for x, y in module_offsets))
            backend_class = (KalmanBackend if backend == "kalman"
                             else FactorGraphBackend)
            self.backend = backend_class(kinematics, *backend_args)
        # Every drivetrain sample, in sequence, integrated by the drain before
        # update() (AT_DRAIN: the drivetrain's 200 Hz ticks wake nothing).
        self.drive = node.subscribe(
            DrivetrainState, drivetrain_topics.STATE,
            callback=self.on_drivetrain_state, wake=talos.Wake.AT_DRAIN)
        cameras = node.param("cameras")
        if (not isinstance(cameras, list)
                or not all(isinstance(c, str) and c for c in cameras)):
            raise ValueError(f"pose_estimator: cameras must list camera node "
                             f"names, got {cameras!r}")
        self.relocalization_camera_count = min(2, len(set(cameras)))
        # One sequence-delivering subscription and queue per distinct camera.
        # Only update() reads the queues, so the frames wait for the drain
        # before it (AT_DRAIN) instead of waking the node one by one.
        self.pending = {}
        for camera in dict.fromkeys(cameras):
            queue = self.pending[camera] = collections.deque()
            node.subscribe(
                PoseObservation, f"/{camera}/state", optional=True,
                callback=lambda o, queue=queue: self.enqueue(queue, o),
                wake=talos.Wake.AT_DRAIN)
        self.state = node.publish(PoseEstimate, topics.STATE)
        self.status = node.publish(PoseEstimatorStatus, topics.STATUS)
        self.seed_sub = node.subscribe(
            PoseSeed, topics.SEED, optional=True,
            callback=self.on_pose_seed, wake=talos.Wake.AT_DRAIN)
        self.last_reported_factor_graph_failures = 0
        self.last_reported_odometry_rejected_count = 0
        self.first_ns, self.latest_ns, self.last_vision_s = None, 0, None
        self.accepted, self.rejected, self.consecutive_vision_rejects = 0, 0, 0
        self.odometry_rejected_count, self.odometry_integrated_count = 0, 0
        # Held usable drivetrain state, validity, and gap-invalidation state.
        self.drive_sample, self.last_valid = None, False
        self.gap_invalidated, self.checked_ns = False, 0
        # Accepted drivetrain samples over >= one update period for plausibility.
        self.update_period_ns = round(node.period * _NS)
        self.reference, self.relocalization_candidates = collections.deque(), []
        self.localized = False
        # The startup seed: open to the Driver Station until its first
        # enabled view; trusted for seed_alliance once a disabled view
        # names one; applied to the backend for seeded_alliance.
        self.seed_open, self.seed_alliance, self.seeded_alliance = True, None, None
        self.seed_pose, self.seed_flip, self.seed_anchor = initial, True, None
        self.seed_dirty, self.pending_seed = False, None
        self.vision_localized = False  # cameras confirmed a field pose
        # No packet listener: update() reads the Driver Station each tick,
        # and the DS topic is drained before every update().
        self.ds = talos.DriverStation(node)

    def enqueue(self, queue, o):
        """Camera callback, every arrival in sequence, at the drain before
        the next update(): queue a measurement for it."""
        if not o.valid or o.tag_count < 1:
            return  # no measurement: neither fused nor counted
        self.queue(queue, o, False)

    def queue(self, queue, o, deferred):
        """Queues o (deferred: already held back once), dropping and
        counting the oldest on overflow."""
        if len(queue) >= MAX_PENDING_OBSERVATIONS:
            queue.popleft()
            self.rejected += 1
        queue.append((o, deferred))

    def on_drivetrain_state(self, d):
        """Drivetrain callback, every state in sequence, at the drain before
        the next update(): integrate it. An unusable state leaves the last
        usable one held (integrate() drops it on a rejection)."""
        if self.integrate(d):
            self.drive_sample = d

    def on_pose_seed(self, seed):
        """Captures a fresh runtime PoseSeed at drain for update() to gate."""
        if self.seed_sub.fresh(self.drivetrain_timeout_s):
            self.pending_seed = seed

    def update(self):
        self.observe_driver_station()
        self.consume_pose_seed()
        drive = self.drive_sample
        # Valid while the held sample is at most drivetrain_timeout_us old by
        # its sample time (a sample the gateway stopped refreshing ages like
        # no message), the newest delivered state (usable or not) was
        # published within that time, and no newly integrated sample bridged
        # an unbridged gap (> drivetrain_timeout_us) while valid. Integer
        # nanoseconds: in float seconds a sample exactly the timeout old can
        # read a few ulps older.
        if self.gap_invalidated:
            self.drive_sample, drive, self.gap_invalidated = None, None, False
        elif (drive is not None
              and (not self.drive.fresh(self.drivetrain_timeout_s)
                   or self.node.now_ns - self.latest_ns
                   > self.drivetrain_timeout_ns)):
            drive = None
        can_seed = (not self.seed_flip) or (self.seed_alliance is not None)
        if self.first_ns is not None and can_seed:
            alliance_changed = (self.seed_flip
                                and self.seed_alliance != self.seeded_alliance
                                and not self.vision_localized)
            if self.seed_dirty or alliance_changed:
                self.apply_seed()
            self.localized = True
        # Every queued observation, oldest capture first (stable: ties keep
        # camera, then arrival order).
        batch = sorted(
            ((o.sample_time_ns, camera, o, deferred)
             for camera, queue in self.pending.items()
             for o, deferred in queue),
            key=operator.itemgetter(0))
        for queue in self.pending.values():
            queue.clear()
        for _, camera, o, deferred in batch:
            if not deferred and self.awaits_odometry(o):
                self.queue(self.pending[camera], o, True)
            else:
                self.observe(o, camera)
        pose = self.backend.pose() if self.first_ns is not None else Pose2d()
        valid = drive is not None
        self.last_valid = valid
        vel = (drive.vx_mps, drive.vy_mps, drive.omega_radps) if drive else ()
        vx, vy, omega = vel if vel and all(map(math.isfinite, vel)) else (0.0, 0.0, 0.0)
        self.state.send(
            sample_time_ns=self.latest_ns, pose_x_m=pose.X(), pose_y_m=pose.Y(),
            pose_yaw_rad=pose.rotation().radians(), velocity_vx_mps=vx,
            velocity_vy_mps=vy, velocity_omega_radps=omega, valid=valid,
            localized=self.localized, observation_accepted_count=self.accepted,
            observation_rejected_count=self.rejected)
        if self.first_ns is not None and self.last_vision_s is None:
            self.last_vision_s = self.node.now
        odom_failures = self.backend.odometry_failure_count
        obs_failures = self.backend.observation_failure_count
        total_failures = odom_failures + obs_failures
        alert_failure = total_failures > self.last_reported_factor_graph_failures
        self.last_reported_factor_graph_failures = total_failures
        odom_rejected_now = (
            self.odometry_rejected_count > self.last_reported_odometry_rejected_count)
        self.last_reported_odometry_rejected_count = self.odometry_rejected_count
        vision_blind_s = (
            max(0.0, self.node.now - self.last_vision_s)
            if self.pending and self.last_vision_s is not None else 0.0)
        self.status.send(
            factor_graph_odometry_failure_count=odom_failures,
            factor_graph_observation_failure_count=obs_failures,
            alert_warning_factor_graph_failure=alert_failure,
            alert_warning_vision_blind=bool(self.pending) and vision_blind_s > VISION_BLIND_WARNING_S,
            alert_warning_odometry_fault=odom_rejected_now or (self.first_ns is not None and not valid),
            consecutive_vision_rejects_count=self.consecutive_vision_rejects,
            odometry_rejected_count=self.odometry_rejected_count,
            vision_blind_us=int(vision_blind_s * 1_000_000), max_pos_std_m=0.0,
            last_odometry_sigma_xy_m=0.0, last_kinematic_slip_residual_m=0.0,
            outlier_rejected_count=0, outlier_recovery_count=0)

    def observe_driver_station(self):
        """Decides the startup seed. Missing/stale/detached DS data reads
        disabled, but cannot authorize it, nor can a disabled view without a
        known alliance. The first enabled view closes the decision: a later
        disable cannot trust an enabled-first restart's seed, and nothing
        revokes established localization."""
        if not self.seed_open or not self.ds.connected:
            return
        if self.ds.enabled:
            self.seed_open = False
            return
        alliance = self.ds.alliance
        if alliance in _KNOWN_ALLIANCES:
            self.seed_alliance = alliance

    def consume_pose_seed(self):
        """Accepts a fresh, finite PoseSeed only while connected and disabled."""
        seed, self.pending_seed = self.pending_seed, None
        if seed is None or not self.ds.connected or self.ds.enabled:
            return
        values = (seed.x_m, seed.y_m, seed.yaw_rad)
        if not all(map(math.isfinite, values)):
            return
        flip = bool(seed.alliance_flip)
        if flip:
            if self.ds.alliance in _KNOWN_ALLIANCES:
                self.seed_alliance = self.ds.alliance
            elif not self.seed_open:
                return
            else:
                self.seed_alliance = None
        self.seed_pose, self.seed_flip, self.seed_dirty = values, flip, True
        self.seed_anchor = (self.backend.samples[-1].odometry
                            if self.first_ns is not None else None)
        self.vision_localized, self.consecutive_vision_rejects = False, 0
        self.relocalization_candidates.clear()

    def apply_seed(self):
        """Restarts the backend at the active seed moved by odometry since anchor."""
        x_m, y_m, yaw_rad = self.seed_pose
        if self.seed_flip and self.seed_alliance == talos.Alliance.RED:
            if self.alliance_flip == "mirror":
                x_m, yaw_rad = self.field_length_m - x_m, math.pi - yaw_rad
            else:
                x_m, y_m, yaw_rad = (
                    self.field_length_m - x_m, self.field_width_m - y_m,
                    yaw_rad + math.pi)
        anchor = (self.backend.initial_pose if self.seed_anchor is None
                  else self.seed_anchor)
        pose = Pose2d(x_m, y_m, Rotation2d(yaw_rad)).transformBy(
            Transform2d(anchor, self.backend.samples[-1].odometry))
        self.backend.reset(self.backend.yaw, self.backend.positions, pose)
        self.seeded_alliance, self.seed_dirty = self.seed_alliance, False

    def integrate(self, d):
        """Folds in one delivered drivetrain state; whether it is usable
        (fresh at delivery, valid, in order, plausible). A state older than
        drivetrain_timeout_us when delivered (a backlog after a stall) is
        not integrated: the next fresh one folds in the wheel travel since
        the last integrated sample in one step. A rejected (implausible)
        state also drops the held sample, so the tick is invalid."""
        if not self.drive.fresh(self.drivetrain_timeout_s):
            return False  # age counts from this state's publication
        positions = module_positions(d)
        if not (d.modules_valid and d.yaw_valid and d.sample_time_ns > 0
                and positions is not None and math.isfinite(d.yaw_rad)
                and all(map(math.isfinite, (d.vx_mps, d.vy_mps, d.omega_radps)))):
            return False
        if (d.sample_time_ns < self.checked_ns
                or (d.sample_time_ns == self.checked_ns
                    and self.checked_ns > self.latest_ns)):
            return False
        if d.sample_time_ns > self.latest_ns:
            time_s, yaw = d.sample_time_ns / _NS, Rotation2d(d.yaw_rad)
            if self.first_ns is None:
                self.backend.start(time_s, yaw, positions)
                self.first_ns = d.sample_time_ns
            elif not self.plausible(d.sample_time_ns, yaw, positions):
                self.odometry_rejected_count += 1
                self.drive_sample = None
                # Adopt the new frame without integrating its jump.
                self.backend.reset(yaw, positions)
                self.reference.clear()
                self.reference.append((d.sample_time_ns, yaw, positions))
                self.checked_ns = d.sample_time_ns
                return False
            else:
                if (self.last_valid
                        and d.sample_time_ns - self.latest_ns
                        > self.drivetrain_timeout_ns):
                    self.gap_invalidated = True
                self.backend.add_odometry(time_s, yaw, positions)
            self.remember(d.sample_time_ns, yaw, positions)
            self.odometry_integrated_count += 1
            self.latest_ns = d.sample_time_ns
            self.checked_ns = d.sample_time_ns
        return True

    def plausible(self, time_ns, yaw, positions):
        """Whether the step from the reference sample (the newest accepted
        one at least an update period older, else the oldest since the last
        start or reset) stays within the wheel speed and yaw rate limits.
        Judged over at least one update period (update_period_ns; 20 ms on
        the robot, equal to signal_anchor.h's kDefaultMaxMeasurementSkewNs at this
        period), as when one sample was integrated per tick:
        sample_time_ns is a state's oldest reading and a wheel may be read
        up to the drivetrain's skew bound later, so between two 5 ms states
        a wheel catching up after a missed refresh can show far more travel
        than the sample times' difference. Flooring dt at update_period_ns
        applies the same update-period budget during the first period after
        a start or rejection, when self.reference holds no sample that old
        yet, without weakening steady-state jump rejection."""
        reference = self.reference[0]
        for candidate in reversed(self.reference):
            if time_ns - candidate[0] >= self.update_period_ns:
                reference = candidate
                break
        reference_ns, reference_yaw, reference_positions = reference
        # Floor dt at one update period (update_period_ns; 20 ms on the
        # robot, equal to signal_anchor.h's kDefaultMaxMeasurementSkewNs at this
        # period, and the same window steady state uses) so a microsecond
        # sample_time_ns advance right after start or reset is judged by
        # the same budget as steady state.
        dt = max(time_ns - reference_ns, self.update_period_ns) / _NS
        distance = max(abs(new.distance - old.distance)
                       for old, new in zip(reference_positions, positions))
        yaw_step = abs(math.remainder(
            (yaw - reference_yaw).radians(), 2 * math.pi))
        return (distance <= self.max_odometry_speed_mps * dt
                and yaw_step <= self.max_odometry_yaw_rate_radps * dt)

    def remember(self, time_ns, yaw, positions):
        """Adds an accepted sample to the reference window and drops those
        no later sample can need: older than the newest one at least an
        update period before time_ns."""
        reference = self.reference
        reference.append((time_ns, yaw, positions))
        while len(reference) > 1 and (
                time_ns - reference[1][0] >= self.update_period_ns
                or len(reference) > MAX_REFERENCE_SAMPLES):
            reference.popleft()

    def awaits_odometry(self, o):
        """Whether o is ahead of the integrated odometry by more than the
        future tolerance but not of the node's clock: the drivetrain
        states up to its time can still be undelivered (after a stall the
        drain before update() delivers only the 64 oldest of the backlog;
        the rest follow at once after it). Such a frame waits one tick
        instead of being rejected as future; the next tick judges it by the
        usual rules, so a frame still ahead of odometry then is rejected."""
        time_s = o.sample_time_ns / _NS
        return (self.first_ns is not None
                and time_s - self.latest_ns / _NS > self.future_tolerance_s
                and time_s <= self.node.now)

    def observe(self, o, camera):
        if self.acceptable(o, camera) and self.backend.add_observation(
                o.sample_time_ns / _NS,
                Pose2d(o.pose_x_m, o.pose_y_m, Rotation2d(o.pose_yaw_rad)),
                (o.x_std_m, o.y_std_m, o.yaw_std_rad)):
            self.accepted += 1
            self.consecutive_vision_rejects = 0
            self.last_vision_s = self.node.now
        else:
            self.rejected += 1
            self.consecutive_vision_rejects += 1

    def acceptable(self, o, camera):
        values = (o.pose_x_m, o.pose_y_m, o.pose_yaw_rad,
                  o.x_std_m, o.y_std_m, o.yaw_std_rad)
        if (not all(map(math.isfinite, values))
                or min(o.x_std_m, o.y_std_m) < MIN_OBSERVATION_STD_M
                or o.yaw_std_rad < MIN_OBSERVATION_STD_RAD
                or self.first_ns is None
                or not 0.0 <= o.pose_x_m <= self.field_length_m
                or not 0.0 <= o.pose_y_m <= self.field_width_m
                or o.sample_time_ns < self.first_ns):
            return False
        latest_s, time_s = self.latest_ns / _NS, o.sample_time_ns / _NS
        if (time_s - latest_s > self.future_tolerance_s
                or latest_s - time_s > self.max_age_s):
            return False
        reference_time = min(time_s, latest_s)
        pose = Pose2d(o.pose_x_m, o.pose_y_m, Rotation2d(o.pose_yaw_rad))
        if not self.localized:
            if self.relocalizes(o.sample_time_ns, reference_time, pose, camera):
                self.localized = self.vision_localized = True
            return True  # never gate a field observation against an untrusted seed
        reference = self.backend.pose_at(reference_time)
        if self.poses_agree(pose, reference):
            self.relocalization_candidates.clear()
            return True
        if not self.relocalizes(o.sample_time_ns, reference_time, pose, camera):
            return False
        self.vision_localized = True
        # A confirmed new pose: the backend restarts there (moved by the
        # odometry since, to the newest sample), so the evidence for the old
        # pose cannot outvote it.
        samples = self.backend.samples
        self.backend.reset(self.backend.yaw, self.backend.positions,
                           pose.transformBy(Transform2d(
                               _odometry_at(samples, reference_time),
                               samples[-1].odometry)))
        return True

    def poses_agree(self, pose, reference):
        yaw_delta = (pose.rotation() - reference.rotation()).radians()
        return (math.hypot(pose.X() - reference.X(),
                           pose.Y() - reference.Y()) <= self.max_innovation_m
                and abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)))
                <= self.max_yaw_innovation_rad)

    def relocalizes(self, sample_ns, time_s, pose, camera):
        """Confirm distinct, mutually consistent candidates, not a replayed frame.

        Every candidate must agree with every other one, not just its neighbour,
        so a chain of individually small disagreements cannot authorize a jump.
        Both capture and arrival times must fit the confirmation window.
        With multiple configured cameras, at least two must confirm the jump.
        Independent cameras may capture at the same instant, or arrive out of
        capture order; only a camera repeating (or going back to) a capture
        time it already contributed is a replay, and it adds no evidence.
        """
        candidates = self.relocalization_candidates
        now = self.node.now
        if any(c[4] == camera and sample_ns <= c[0] for c in candidates):
            return False
        if candidates:
            times = [c[0] for c in candidates] + [sample_ns]
            if ((max(times) - min(times)) / _NS > RELOCALIZATION_WINDOW_S
                    or now - candidates[0][2] > RELOCALIZATION_WINDOW_S):
                candidates.clear()
        odometry = _odometry_at(self.backend.samples, time_s)
        for _, candidate_odometry, _, candidate_pose, _ in candidates:
            moved = candidate_pose.transformBy(Transform2d(
                candidate_odometry, odometry))
            if not self.poses_agree(pose, moved):
                candidates.clear()
                break
        candidates.append((sample_ns, odometry, now, pose, camera))
        if len(candidates) > RELOCALIZATION_COUNT:
            candidates.pop(0)
        if (len(candidates) < RELOCALIZATION_COUNT
                or len({candidate[4] for candidate in candidates})
                < self.relocalization_camera_count):
            return False
        candidates.clear()
        return True
