"""Shared test configuration fixture for //talOS/python:talos_*_test."""

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.planner]
height_rot = 1.25

[subsystems.follower]
gain = 2.0
mode = "fast"
retries = 3
verbose = true

[subsystems.vision]
cameras = ["front", "back"]
offsets_m = [0.5, 1, -2.25]
no_cameras = []
mixed = [1.0, "back"]
flags = [true]
exposure_s = 0.01

[subsystems.lift.motors.lift]
can_id = 1
[subsystems.lift.targets]
teleop = ["align", "teleop"]
"""
