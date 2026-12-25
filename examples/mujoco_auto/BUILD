load("@rules_python//python:defs.bzl", "py_test")
load("//examples/mujoco_auto/main_processor/configuration:robot_sim_manifest.bzl", "CONFIG_FILES", "NODES")
load("//talOS/build:contract.bzl", "talos_sim", "talos_sim_test")

# Full robot graph against the MuJoCo arena gateway:
#   bazel run //examples/mujoco_auto:sim -- --duration-s 20 \
#     --sim-gateway-arg --mode-schedule --sim-gateway-arg disabled:0.5,auto:19,disabled:0.5
talos_sim(
    name = "sim",
    config = "//examples/mujoco_auto/main_processor/configuration:robot_sim.toml",
    data = CONFIG_FILES + ["//talOS/simulation/mujoco/arena:sim_gateway"],
    nodes = NODES,
)

# e2e: the simulated robot graph starts, connects to the MuJoCo gateway, runs
# every node once, and stops cleanly with exit code 0.
talos_sim_test(
    name = "sim_test",
    sim = ":sim",
)

# REQ-DEV-41: the example's robot and arena models match talOS's canonical
# swerve_robot.xml and arena.xml.
py_test(
    name = "model_twin_test",
    size = "small",
    srcs = ["model_twin_test.py"],
    data = [
        "//examples/mujoco_auto/main_processor/configuration:mujoco/field.xml",
        "//examples/mujoco_auto/main_processor/configuration:mujoco/robot.xml",
        "//talOS/simulation/mujoco/arena:arena.xml",
        "//talOS/simulation/mujoco/robots:examples/swerve_robot.xml",
    ],
    env = {
        "EXAMPLE_FIELD": "$(rlocationpath //examples/mujoco_auto/main_processor/configuration:mujoco/field.xml)",
        "EXAMPLE_MODEL": "$(rlocationpath //examples/mujoco_auto/main_processor/configuration:mujoco/robot.xml)",
        "TWIN_FIELD": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)",
        "TWIN_MODEL": "$(rlocationpath //talOS/simulation/mujoco/robots:examples/swerve_robot.xml)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# e2e (REQ-DEV-13, REQ-DEV-14, REQ-DEV-37, REQ-DEV-39, REQ-DEV-40, REQ-DEV-41,
# REQ-DEV-46): headless end-to-end physics verification proving paths,
# routines, event markers, compound actions (parallel/deadline/race), Choreo
# import/rename, follow, drive_to, and Red alliance flips authored/saved via
# //studio/auto:auto_builder execute accurately in real MuJoCo rigid-body
# physics (//talOS/simulation/mujoco/arena:sim_gateway + //talOS/launcher +
# real C++ robot nodes).
py_test(
    name = "auto_builder_mujoco_e2e_test",
    size = "medium",
    srcs = [
        "auto_builder_mujoco_e2e_test.py",
        "//talOS/build:sim_check.py",
    ],
    data = [
        "//examples/mujoco_auto/main_processor/configuration:auto_actions.json",
        "//examples/mujoco_auto/main_processor/configuration:robot_sim.toml",
        "//studio/auto:auto_builder",
        "//talOS/bridge:hardware_node",
        "//talOS/build:registry_unlink",
        "//talOS/launcher",
        "//talOS/launcher:log_dump",
        "//talOS/launcher:session_report",
        "//talOS/simulation/mujoco/arena:sim_gateway",
    ] + CONFIG_FILES + NODES,
    env = {
        "AUTO_BUILDER": "$(rlocationpath //studio/auto:auto_builder)",
        "AUTO_ACTIONS": "$(rlocationpath //examples/mujoco_auto/main_processor/configuration:auto_actions.json)",
        "CONFIG": "$(rlocationpath //examples/mujoco_auto/main_processor/configuration:robot_sim.toml)",
        "LAUNCHER": "$(rlocationpath //talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath //talOS/launcher:log_dump)",
        "REGISTRY_UNLINK": "$(rlocationpath //talOS/build:registry_unlink)",
        "SESSION_REPORT": "_main/talOS/launcher/session_report.py",
    },
    legacy_create_init = False,
    main = "auto_builder_mujoco_e2e_test.py",
    # Under TSan the physics runs slower than real time and the gateway drops
    # over half its steps, so a match ends before the drive it checks does.
    # :sim_test runs these nodes and this gateway under TSan.
    tags = [
        "cpu:4",
        "e2e",
        "no_tsan",
    ],
    deps = ["@rules_python//python/runfiles"],
)
