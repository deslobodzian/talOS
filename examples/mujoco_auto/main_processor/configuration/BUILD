load("//talOS/build:contract.bzl", "talos_graph_test")
load("//talOS/build:robot_model.bzl", "robot_model_sync_test")
load("//tools:sync_manifest.bzl", "manifest_sync_test")
load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")
load(":robot_sim_manifest.bzl", SIM_CONFIG_FILES = "CONFIG_FILES", SIM_NODES = "NODES")

package(default_visibility = ["//visibility:public"])

exports_files([
    "auto_actions.json",
    "mujoco/field.xml",
    "mujoco/robot.xml",
    "mujoco/robot_params.toml",
    "robot.toml",
    "robot_sim.toml",
] + glob([
    "subsystems/*.toml",
    "trajectories/*",
]))

# REQ-DEV-41: mujoco/robot.xml stays byte-identical to what mujoco/robot_params.toml generates.
robot_model_sync_test(
    name = "robot_model_sync_test",
    model = "mujoco/robot.xml",
    parameters = "mujoco/robot_params.toml",
)

manifest_sync_test(
    name = "manifest_sync_test",
    config = "robot.toml",
    config_files = CONFIG_FILES,
    manifest = "robot_manifest.bzl",
)

# All nodes are pure C++ (no Python nodes), so sanitizer lanes run cleanly.
talos_graph_test(
    name = "graph_test",
    config = "robot.toml",
    data = CONFIG_FILES,
    nodes = NODES,
)

manifest_sync_test(
    name = "sim_manifest_sync_test",
    config = "robot_sim.toml",
    config_files = SIM_CONFIG_FILES,
    manifest = "robot_sim_manifest.bzl",
)

talos_graph_test(
    name = "sim_graph_test",
    config = "robot_sim.toml",
    data = SIM_CONFIG_FILES,
    nodes = SIM_NODES,
)
