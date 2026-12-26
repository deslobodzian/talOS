load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
load("//talOS/build:contract.bzl", "talos_messages")
load("//talOS/build:mujoco.bzl", "talos_mujoco_stepped_sim")
load("//talOS/build:robot_model.bzl", "robot_model_sync_test")

# Robot models for the MuJoCo gateway, generated from a parameter file
# (README.md). REQ-DEV-41.

# robot_model_sync_test (//talOS/build:robot_model.bzl) runs the script as
# its main.
exports_files(["generate_robot.py"])

# Cohesive parameter validation and MJCF builder modules backing
# generate_robot and robot_model_sync_test (pure Python stdlib, no @mujoco).
py_library(
    name = "generate_robot_lib",
    srcs = [
        "robot_builder.py",
        "robot_geometry.py",
        "robot_params.py",
    ],
    visibility = ["//visibility:public"],
)

# bazel run //talOS/simulation/mujoco/robots:generate_robot -- \
#   --parameters <robot_params.toml> --out <robot.xml>
# From a robot repository: @talos//talOS/simulation/mujoco/robots:generate_robot.
py_binary(
    name = "generate_robot",
    srcs = ["generate_robot.py"],
    visibility = ["//visibility:public"],
    deps = [":generate_robot_lib"],
)

# The two example models are checked in beside their parameter files, as a
# robot repository keeps its own.
robot_model_sync_test(
    name = "swerve_robot_sync_test",
    model = "examples/swerve_robot.xml",
    parameters = "examples/swerve_robot.toml",
)

robot_model_sync_test(
    name = "shooter_rig_sync_test",
    model = "examples/shooter_rig.xml",
    parameters = "examples/shooter_rig.toml",
)

# The generated example models and MuJoCo rig model, exposed to sibling MuJoCo
# package tests (model_audit_test, swerve_mujoco_parity_test, rig_shot_test).
exports_files([
    "examples/shooter_rig.xml",
    "examples/swerve_robot.xml",
    "testdata/mujoco_rig/robot.xml",
])

robot_model_sync_test(
    name = "mujoco_rig_sync_test",
    model = "testdata/mujoco_rig/robot.xml",
    parameters = "testdata/mujoco_rig/robot_params.toml",
)

# REQ-DEV-37, REQ-DEV-39, REQ-DEV-40, REQ-DEV-41: the rig example's shot
# without processes: its model on the test arena, assembled as the MuJoCo
# gateway assembles it and given its nodes' commands, launches all eight
# preloads and scores at least seven in TELEOP, the same every run; each
# launch leaves at efficiency x the flywheel's surface speed and flies the
# drag-free ballistic of its launch velocity under 9.81 m/s^2.
cc_test(
    name = "rig_shot_test",
    size = "small",
    srcs = ["rig_shot_test.cc"],
    data = [
        "testdata/mujoco_rig/robot.xml",
        "//talOS/simulation/mujoco/arena:arena.xml",
    ],
    env = {
        "FIELD_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)",
        "RIG_XML": "$(rlocationpath testdata/mujoco_rig/robot.xml)",
    },
    deps = [
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/simulation/mujoco:gateway_extension",
        "//talOS/simulation/mujoco:plant",
        "//talOS/simulation/mujoco/arena:rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

talos_messages(
    name = "stepped_rig_message",
    srcs = ["testdata/stepped_rig.fbs"],
    include_prefix = "stepped_rig",
    visibility = ["//visibility:private"],
)

# The rig on the arena, on one simulated clock (stepped_rig_main.cc).
talos_mujoco_stepped_sim(
    name = "stepped_rig",
    srcs = ["stepped_rig_main.cc"],
    field_model = "//talOS/simulation/mujoco/arena:arena.xml",
    rules = "//talOS/simulation/mujoco/arena:rules",
    deps = [
        ":stepped_rig_message",
        "//talOS/devices",
        "//talOS/hardware:sim_messages",
        "//talOS/node",
    ],
)

# component (REQ-DEV-63): the stepped rig scores its preloads, two runs write
# the same trace, and settings reach the simulated motors.
py_test(
    name = "stepped_rig_test",
    size = "small",
    srcs = ["stepped_rig_test.py"],
    data = [
        "testdata/mujoco_rig/robot.toml",
        "testdata/mujoco_rig/robot.xml",
        ":stepped_rig",
    ],
    env = {
        "CONFIG": "$(rlocationpath testdata/mujoco_rig/robot.toml)",
        "STEPPED_SIM": "$(rlocationpath :stepped_rig)",
    },
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# REQ-DEV-41, REQ-DEV-53: bad parameter files are refused naming the key,
# config names pass through, composite CG/MOI balance, wheel contact overrides
# and bevel couple_ratio fixed tendons are generated and fail closed on invalid
# inputs, the examples carry their scripted-shooter parameters, the output is
# the same bytes from run to run, and --check fails on an edited parameter.
py_test(
    name = "generate_robot_test",
    size = "small",
    srcs = [
        "generate_robot.py",
        "generate_robot_test.py",
    ],
    data = [
        "examples/shooter_rig.toml",
        "examples/shooter_rig.xml",
        "examples/swerve_robot.toml",
        "examples/swerve_robot.xml",
        "testdata/mujoco_rig/robot.xml",
        "testdata/mujoco_rig/robot_params.toml",
    ],
    legacy_create_init = False,
    main = "generate_robot_test.py",
    deps = [":generate_robot_lib"],
)

genrule(
    name = "climber_robot_xml",
    srcs = ["testdata/climber_robot/robot_params.toml"],
    outs = ["climber_robot.xml"],
    cmd = "$(location :generate_robot) --parameters $(location testdata/climber_robot/robot_params.toml) --out $@",
    tools = [":generate_robot"],
)

genrule(
    name = "coupled_swerve_robot_xml",
    srcs = ["examples/swerve_robot.toml"],
    outs = ["coupled_swerve_robot.xml"],
    cmd = (
        "sed 's/^module_mass_kg = 1.5.*/&\\ncouple_ratio = 3.571/' " +
        "$(location examples/swerve_robot.toml) > $(RULEDIR)/coupled_swerve_robot.toml && " +
        "$(location :generate_robot) --parameters $(RULEDIR)/coupled_swerve_robot.toml --out $@"
    ),
    tools = [":generate_robot"],
)

# REQ-DEV-41, REQ-DEV-53, REQ-DEV-54: each example model assembles on the flat
# carpet and the test arena, binds every motor its parameters name, gives each
# motor's joint the inertia worked by hand from its parameters (its parts about
# the axis plus gear² × rotor inertia), carries a scripted-shooter contract the
# shooter accepts, launches clear of itself, steers a swerve module
# counter-clockwise on a positive steer motor, matches CTRE coaxial
# couple_ratio sign & units (WheelFromDrive wheel travel < 1 mm when steering
# +0.25 rot on carpet), closes each beam on a piece in its path, rests still
# with its beams open and only its wheels on the carpet, holds a piece in the
# pocket for 0.5 s while the feeder spins, feeds every preload to its inlet,
# telescopes a parametric [climber] slide joint up to its stroke limit and back
# down, and ignores robot child bodies in vision rays.
cc_test(
    name = "robot_model_test",
    size = "small",
    srcs = ["robot_model_test.cc"],
    data = [
        "examples/shooter_rig.xml",
        "examples/swerve_robot.xml",
        ":climber_robot_xml",
        ":coupled_swerve_robot_xml",
        "//talOS/simulation/mujoco/arena:arena.xml",
    ],
    env = {
        "CLIMBER_ROBOT_XML": "$(rlocationpath :climber_robot_xml)",
        "COUPLED_SWERVE_ROBOT_XML": "$(rlocationpath :coupled_swerve_robot_xml)",
        "FIELD_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)",
        "SHOOTER_RIG_XML": "$(rlocationpath examples/shooter_rig.xml)",
        "SWERVE_ROBOT_XML": "$(rlocationpath examples/swerve_robot.xml)",
    },
    shard_count = 4,
    deps = [
        "//talOS/hardware:sim_physics",
        "//talOS/simulation/mujoco:plant",
        "//talOS/simulation/mujoco:scripted_shooter",
        "//talOS/simulation/mujoco:world_rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)
