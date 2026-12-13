"""Shared test fixtures for frc/pose_estimator tests.

Provides a closed-form simulated swerve chassis, synthetic TOML config
builder, and unittest base class used by both node_test.py and
backend_test.py.
"""

import math
import os
import unittest

import talos
from drivetrain import topics as drivetrain_topics
from drivetrain.DrivetrainState import DrivetrainState
from geometry.PoseEstimate import PoseEstimate
from geometry.PoseObservation import PoseObservation
from pose_estimator import topics
from pose_estimator.PoseEstimatorStatus import PoseEstimatorStatus
from pose_estimator.PoseSeed import PoseSeed
from talos.testing import Sim, SimHardware

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "testdata", "robot.toml")
estimator = talos.load(os.path.join(HERE, "pose_estimator.py"))

BACKENDS = ("kalman", "factor_graph")
DT = 0.02
# The drivetrain's own period: it publishes /drivetrain/state at 200 Hz.
DRIVETRAIN_DT = 0.005
# Synthetic field bounds for estimator tests.
FIELD_LENGTH_M = 16.0
FIELD_WIDTH_M = 8.0
# Four-module swerve layout, in [subsystems.drivetrain.geometry].modules order.
MODULES = ((-0.30, 0.30), (-0.30, -0.30), (0.30, 0.30), (0.30, -0.30))


class RaisingSmoother:
    """In place of the factor graph's smoother: update() raises the way GTSAM
    reports an indeterminant linear system or a marginalized key."""

    def update(self, *_):
        raise RuntimeError("Indeterminant linear system detected")


def robot_toml(
    backend,
    *,
    cameras=("front_camera", "back_camera"),
    max_observation_age_us=500_000,
    extra="",
    modules=MODULES,
    field=f"[field]\nlength_m = {FIELD_LENGTH_M}\nwidth_m = {FIELD_WIDTH_M}\n",
):
    names = ", ".join(f'"{c}"' for c in cameras)
    module_rows = "".join(f"  {{ x_m = {x}, y_m = {y} }},\n"
                          for x, y in modules)
    return f"""
[robot]
name = "pose_estimator_test"
period_us = 20000
command_timeout_us = 100000

{field}
[subsystems.pose_estimator]
period_us = 20000
backend = "{backend}"
cameras = [{names}]
max_observation_age_us = {max_observation_age_us}
{extra}

# The estimator reads the module offsets from the drivetrain's geometry and
# its period. A robot config needs one motor: the drivetrain's, whose state
# the tests publish themselves.
[subsystems.drivetrain]
period_us = 5000

[subsystems.drivetrain.geometry]
modules = [
{module_rows}]

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "test"
can_id = 1
"""


class Chassis:
    """A swerve chassis on the Sim: integrates robot-frame (vx, vy, omega)
    in closed form and publishes what the drivetrain would report."""

    def __init__(self, sim):
        self.sim = sim
        self.x = self.y = self.yaw = 0.0
        self.distances = [0.0] * len(MODULES)
        self.angles = [0.0] * len(MODULES)
        self.velocity = (0.0, 0.0, 0.0)

    def advance(self, vx, vy, omega, slip=1.0, dt=DT):
        """One dt of constant robot-frame velocity; `slip` scales what the
        wheels report (1: no slip)."""
        if omega == 0.0:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            self.x += (vx * c - vy * s) * dt
            self.y += (vx * s + vy * c) * dt
        else:  # exact constant-twist arc
            yaw_end = self.yaw + omega * dt
            self.x += (vx * (math.sin(yaw_end) - math.sin(self.yaw))
                       + vy * (math.cos(yaw_end) - math.cos(self.yaw))) / omega
            self.y += (vx * (math.cos(self.yaw) - math.cos(yaw_end))
                       + vy * (math.sin(yaw_end) - math.sin(self.yaw))) / omega
        self.yaw += omega * dt
        for i, (mx, my) in enumerate(MODULES):
            wx, wy = vx - omega * my, vy + omega * mx
            speed = math.hypot(wx, wy)
            if speed > 0.0:
                self.angles[i] = math.atan2(wy, wx)
            self.distances[i] += speed * dt * slip
        self.velocity = (vx, vy, omega)

    def publish(self, *, sample_time_ns=None, modules_valid=True,
                yaw_valid=True, distance_m=None,
                vx_mps=None, vy_mps=None, omega_radps=None):
        fields = dict(
            sample_time_ns=(self.sim.now_ns
                            if sample_time_ns is None else sample_time_ns),
            enabled=False, modules_valid=modules_valid, yaw_valid=yaw_valid,
            vx_mps=self.velocity[0] if vx_mps is None else vx_mps,
            vy_mps=self.velocity[1] if vy_mps is None else vy_mps,
            omega_radps=self.velocity[2] if omega_radps is None else omega_radps,
            yaw_rad=self.yaw)
        for i in range(len(MODULES)):
            fields[f"module{i}_distance_m"] = (
                self.distances[i] if distance_m is None else distance_m)
            fields[f"module{i}_angle_rad"] = self.angles[i]
        self.sim.publish(DrivetrainState, drivetrain_topics.STATE, **fields)

    def drive(self, vx, vy, omega, seconds, slip=1.0, dt=DT, **publish):
        """Publishes every dt (DT by default)."""
        for _ in range(round(seconds / dt)):
            self.advance(vx, vy, omega, slip, dt=dt)
            self.publish(**publish)
            self.sim.step(dt)

    def hold(self, seconds, **publish):
        """Stationary, still publishing every DT."""
        self.drive(0.0, 0.0, 0.0, seconds, **publish)

    def spin_while_translating(self, speed, omega, seconds):
        """Field-frame velocity (speed, 0) held while the chassis spins at
        omega, published every DRIVETRAIN_DT. The robot-frame velocity turns
        at -omega, so the wheels follow no constant twist: the truth is
        integrated in 0.5 ms arcs, and the analytic pose is the straight
        line (x + speed * t, y) with yaw + omega * t."""
        substeps = 10
        for _ in range(round(seconds / DRIVETRAIN_DT)):
            for _ in range(substeps):
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.advance(speed * c, -speed * s, omega,
                             dt=DRIVETRAIN_DT / substeps)
            self.publish()
            self.sim.step(DRIVETRAIN_DT)


class EstimatorTestCase(unittest.TestCase):
    def start(self, backend, *, enabled=False, driver_station=True,
              attached=True, alliance=talos.Alliance.BLUE, **config):
        self.sim = Sim.from_toml(robot_toml(backend, **config))
        self.node = self.sim.add(estimator.PoseEstimator, "pose_estimator")
        self.hw = SimHardware(self.sim)
        self.hw.enable(enabled)
        if driver_station:
            self.hw.set_driver_station(
                enabled=enabled, teleop=True, attached=attached,
                alliance=alliance)
        self.chassis = Chassis(self.sim)
        self.sim.step(DT)  # sample time 0 means "unknown"
        self.chassis.publish()
        self.sim.step(DT)
        return self.chassis

    def assertPoseHeld(self, held):
        for value, expected in zip(self.pose(), held):
            self.assertAlmostEqual(value, expected, delta=1e-9)

    def assertPose(self, expected, delta=1e-4):
        x, y, yaw = self.pose()
        self.assertAlmostEqual(x, expected[0], delta=delta)
        self.assertAlmostEqual(y, expected[1], delta=delta)
        self.assertAlmostEqual(math.remainder(yaw - expected[2], 2 * math.pi),
                               0.0, delta=delta)

    def estimate(self):
        return self.sim.latest(PoseEstimate, topics.STATE)

    def status(self):
        return self.sim.latest(PoseEstimatorStatus, topics.STATUS)

    def pose(self):
        e = self.estimate()
        return (e.pose_x_m, e.pose_y_m, e.pose_yaw_rad)

    def observe(self, camera="front_camera", *, age_s=0.0, x=None, y=None,
                yaw=None, std=(0.05, 0.05, 0.05), valid=True, time_ns=None,
                tag_count=2):
        """Publishes one observation taken `age_s` before the newest
        drivetrain sample, by default of the chassis' current true pose."""
        if time_ns is None:
            latest = self.estimate().sample_time_ns
            time_ns = latest - round(age_s * 1e9)
        self.sim.publish(
            PoseObservation, f"/{camera}/state", sample_time_ns=time_ns,
            pose_x_m=self.chassis.x if x is None else x,
            pose_y_m=self.chassis.y if y is None else y,
            pose_yaw_rad=self.chassis.yaw if yaw is None else yaw,
            x_std_m=std[0], y_std_m=std[1], yaw_std_rad=std[2],
            tag_count=tag_count, valid=valid)

    def counts(self):
        e = self.estimate()
        return (e.observation_accepted_count, e.observation_rejected_count)

    def send_seed(self, x_m, y_m, yaw_rad, *, alliance_flip=True):
        self.sim.publish(
            PoseSeed, topics.SEED,
            x_m=x_m, y_m=y_m, yaw_rad=yaw_rad, alliance_flip=alliance_flip)
