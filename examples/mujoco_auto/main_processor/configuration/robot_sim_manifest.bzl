"""Generated from robot_sim.toml by //tools:sync_manifest. Do not edit.

Regenerate after changing the config:

    bazel run //tools:sync_manifest -- examples/mujoco_auto/main_processor/configuration/robot_sim.toml
"""

# Every node label robot_sim.toml launches.
NODES = [
    "//examples/mujoco_auto/main_processor/autonomous:node",
    "//examples/mujoco_auto/main_processor/drivetrain:node",
    "//examples/mujoco_auto/main_processor/shooter_intake:node",
    "//talOS/telemetry:node",
]

# Every file robot_sim.toml reads besides itself.
CONFIG_FILES = [
    "//examples/mujoco_auto/main_processor/configuration:mujoco/field.xml",
    "//examples/mujoco_auto/main_processor/configuration:mujoco/robot.xml",
    "//examples/mujoco_auto/main_processor/configuration:robot.toml",
    "//examples/mujoco_auto/main_processor/configuration:subsystems/autonomous.toml",
    "//examples/mujoco_auto/main_processor/configuration:subsystems/drivetrain.toml",
    "//examples/mujoco_auto/main_processor/configuration:subsystems/shooter_intake.toml",
    "//examples/mujoco_auto/main_processor/configuration:subsystems/telemetry.toml",
    "//examples/mujoco_auto/main_processor/configuration:trajectories/baseline_score.path.json",
    "//examples/mujoco_auto/main_processor/configuration:trajectories/choreo_approach.traj",
]
