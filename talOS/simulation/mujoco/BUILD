load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:mujoco.bzl", "talos_mujoco_gateway")

# Compiled in the caller binary of talos_mujoco_gateway so that
# BAZEL_CURRENT_REPOSITORY resolves the caller's Bzlmod repository.
exports_files(
    ["gateway_entry.cc"],
    visibility = ["//visibility:public"],
)

# Standalone gtest runner invoked by `talos_field_glb_parity_test`
# (//talOS/build:mujoco.bzl); keeps @mujoco strictly confined to this package.
cc_binary(
    name = "field_glb_parity_test_runner",
    testonly = True,
    srcs = ["field_glb_parity_test.cc"],
    visibility = ["//visibility:public"],
    deps = [
        "@googletest//:gtest_main",
        "@mujoco",
        "@nlohmann_json//:json",
        "@rules_cc//cc/runfiles",
    ],
)

# MuJoCo rigid-body physics (README.md). Only this package and its
# subpackages may depend on @mujoco (tools/check_layers.py --source-only).

# The MuJoCo world behind the MuJoCo gateway (REQ-DEV-37): the robot MJCF
# attached to a field MJCF or a flat carpet, stepped as an ExternalPlant of
# PhysicsSimBackend. Visible only inside this package tree, so @mujoco stays
# behind it (the full tools/check_layers.py run refuses a library here that
# is visible outside the tree).
cc_library(
    name = "plant",
    srcs = [
        "plant.cc",
        "plant_internal.h",
        "plant_queries.cc",
        "plant_spec.cc",
        "plant_step.cc",
    ],
    hdrs = [
        "plant.h",
        "static_scene.h",
    ],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [
        ":world_rules",
        ":world_rules_internal",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_physics",
        "//talOS/simulation:schedules",
        "@mujoco",
    ],
)

# Testonly access to plant.h for external GameRules component tests (e.g. a
# robot repository's game rules test). Non-testonly targets cannot link it.
cc_library(
    name = "plant_testing",
    testonly = True,
    visibility = ["//visibility:public"],
    deps = [":plant"],
)

# What changes the MuJoCo world after a step besides physics (a scripted
# shot, a game's referee): the interface MujocoPlant::Step runs.
# @mujoco stays in implementation_deps so external rules headers see no MuJoCo.
cc_library(
    name = "world_rules",
    srcs = [
        "world_rules.cc",
        "world_rules_internal.h",
    ],
    hdrs = ["world_rules.h"],
    implementation_deps = ["@mujoco"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "world_rules_internal",
    hdrs = ["world_rules_internal.h"],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [":world_rules"],
)

# A field's game (game.h): the GameRules a rules library implements for
# talos_mujoco_gateway (REQ-DEV-40).
cc_library(
    name = "game",
    hdrs = ["game.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":world_rules",
        "//talOS/hardware:sim_messages",
    ],
)

# Reusable FRC match-period FSM, FrcMatchRulesBase, and MuJoCo piece helpers
# shared by arena and season game-rules plugins (REQ-DEV-40, REQ-DEV-43).
# @mujoco stays in implementation_deps so external rules headers see no MuJoCo.
cc_library(
    name = "frc_match_rules",
    srcs = ["frc_match_rules.cc"],
    hdrs = ["frc_match_rules.h"],
    implementation_deps = ["@mujoco"],
    visibility = ["//visibility:public"],
    deps = [
        ":game",
        ":world_rules",
        "//talOS/hardware:sim_messages",
    ],
)

# REQ-DEV-40, REQ-DEV-43: FrcMatchClock transitions/hooks, FrcMatchRulesBase
# MatchState/FmsReport population with zero allocations, and MuJoCo piece/site
# helpers.
cc_test(
    name = "frc_match_rules_test",
    size = "small",
    srcs = ["frc_match_rules_test.cc"],
    deps = [
        ":frc_match_rules",
        ":plant",
        "//talOS/hardware:sim_messages",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

# Default MakeGatewayGameRules (returns nullptr) linked by talos_mujoco_gateway
# when no custom `rules` library is supplied.
cc_library(
    name = "no_game_rules",
    srcs = ["no_game_rules.cc"],
    visibility = ["//visibility:public"],
    deps = [":game"],
)

# The bundled field model of a talos_mujoco_gateway or stepped simulator.
cc_library(
    name = "default_field",
    srcs = ["default_field.cc"],
    hdrs = ["default_field.h"],
    deps = ["@rules_cc//cc/runfiles"],
)

# A robot's nodes and its MuJoCo world on one simulated clock (stepped_sim.h;
# talos_mujoco_stepped_sim in //talOS/build:mujoco.bzl).
cc_library(
    name = "stepped_sim",
    testonly = True,
    srcs = ["stepped_sim.cc"],
    hdrs = ["stepped_sim.h"],
    implementation_deps = [
        ":default_field",
        ":gateway_extension",
        ":plant",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/driver_station:schedule",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/msgs:geometry",
        "//talOS/simulation:gateway_main",
        "//talOS/simulation:schedules",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":game",
        "//talOS/node:testing",
    ],
)

# REQ-DEV-63: RunSteppedSim null/empty argv guards, --seed noise propagation
# and overflow rejection, --speed validation, and same-tick FmsStamp delivery.
cc_test(
    name = "stepped_sim_test",
    size = "small",
    srcs = ["stepped_sim_test.cc"],
    deps = [
        ":game",
        ":stepped_sim",
        ":world_rules",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

# Public entry point for talos_mujoco_gateway binaries. Confined gateway and
# MuJoCo dependencies stay in implementation_deps so external callers receive
# only game.h and gateway_runner.h.
cc_library(
    name = "gateway_runner",
    srcs = ["gateway_runner.cc"],
    hdrs = ["gateway_runner.h"],
    implementation_deps = [
        ":default_field",
        ":gateway_extension",
        ":plant",
        "//talOS/simulation:gateway_main",
    ],
    visibility = ["//visibility:public"],
    deps = [":game"],
)

# The robot model's scripted shooters (README.md "Scripted shooter";
# REQ-DEV-39), a WorldRules.
cc_library(
    name = "scripted_shooter",
    srcs = [
        "scripted_shooter.cc",
        "scripted_shooter_internal.h",
        "scripted_shooter_overlap.cc",
    ],
    hdrs = ["scripted_shooter.h"],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [
        ":world_rules",
        "//talOS/hardware:sim_physics",
        "@mujoco",
    ],
)

# Reusable hybrid MuJoCo manipulation WorldRules (`mode = "hopper"` bulk
# multi-piece hopper and `mode = "grasp"` compliant 6-DoF spring-damper grasp).
cc_library(
    name = "manipulator",
    srcs = [
        "manipulator.cc",
        "manipulator_grasp.cc",
        "manipulator_hopper.cc",
        "manipulator_internal.h",
    ],
    hdrs = ["manipulator.h"],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [
        ":world_rules",
        "//talOS/configuration",
        "@mujoco",
    ],
)

cc_test(
    name = "manipulator_test",
    size = "small",
    srcs = ["manipulator_test.cc"],
    deps = [
        ":gateway_extension",
        ":manipulator",
        ":plant",
        ":plant_test_support",
        ":scripted_shooter",
        ":world_rules",
        "//talOS/configuration",
        "//talOS/hardware:sim_physics",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

# REQ-DEV-39: launches from a stationary and from a moving, turning robot,
# the flywheel's momentum debit, robot bodies never launched, one body at a
# time, no launch into or through a world geom, each such hold reported once,
# the contract's refusals, bit-identical runs and no allocation.
cc_test(
    name = "scripted_shooter_test",
    size = "small",
    srcs = ["scripted_shooter_test.cc"],
    deps = [
        ":plant",
        ":plant_test_support",
        ":scripted_shooter",
        ":world_rules",
        "//talOS/hardware:sim_physics",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

cc_library(
    name = "plant_test_support",
    testonly = True,
    hdrs = ["plant_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":plant",
        "//talOS/hardware:sim_physics",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@mujoco",
    ],
)

cc_test(
    name = "plant_test",
    size = "small",
    srcs = ["plant_test.cc"],
    deps = [
        ":plant",
        ":plant_test_support",
        ":world_rules",
        "//talOS/hardware:sim_physics",
        "//talOS/node:allocation_probe",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

cc_test(
    name = "plant_adaptive_test",
    size = "small",
    srcs = ["plant_adaptive_test.cc"],
    deps = [
        ":plant",
        ":plant_test_support",
        "//talOS/node:allocation_probe",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

cc_test(
    name = "plant_spec_test",
    size = "small",
    srcs = ["plant_spec_test.cc"],
    deps = [
        ":plant",
        ":plant_test_support",
        "//talOS/hardware:sim_physics",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

cc_test(
    name = "plant_queries_test",
    size = "small",
    srcs = ["plant_queries_test.cc"],
    deps = [
        ":plant",
        ":plant_test_support",
        "//talOS/hardware:sim_physics",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

# REQ-DEV-37: [simulation.mujoco] sleeping on the test arena: resting pieces
# sleep, the robot never, a struck piece wakes and moves.
cc_test(
    name = "sleeping_test",
    size = "small",
    srcs = ["sleeping_test.cc"],
    data = ["//talOS/simulation/mujoco/arena:arena.xml"],
    env = {"FIELD_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)"},
    deps = [
        ":plant",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

# The stock MuJoCo gateway (README.md): sim_gateway --physics with a MuJoCo
# world as the plant and no game rules (REQ-DEV-37). A config names it in
# [robot] sim_gateway, whose roster member is sim_gateway, hence the rule's
# name (the node label rule, talOS/NAMING.md "Nodes").
talos_mujoco_gateway(
    name = "sim_gateway",
    visibility = ["//visibility:public"],
)

# The program's GatewayExtension: assembles the world from the config's
# [simulation.mujoco] with the robot's scripted shooters and optional game
# rules, applies pre-compile perturbations, checks config [simulation.start_pose]
# against `field_centre`, exports bounded sim_scene.json when requested, feeds
# the rules the match, publishes /sim/state/match, /sim/telemetry/pieces,
# /sim/state/wheels, and /sim/state/vision, and reports the plant's clock.
# A library so the component tests drive it in process.
cc_library(
    name = "gateway_extension",
    srcs = [
        "gateway_extension.cc",
        "gateway_extension_tick.cc",
        "tag_layout_origin.cc",
        "tag_layout_origin.h",
        "plant_internal.h",
        "synthetic_detections.cc",
    ],
    hdrs = [
        "gateway_extension.h",
        "synthetic_detections.h",
    ],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [
        ":game",
        ":manipulator",
        ":plant",
        ":scripted_shooter",
        ":world_rules",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/hardware:sim_rings",
        "//talOS/hardware:sim_vision_id",
        "//talOS/ipc",
        "//talOS/msgs:world",
        "//talOS/simulation:gateway_main",
        "//talOS/simulation:plant_clock",
        "@mujoco",
        "@nlohmann_json//:json",
    ],
)

# REQ-DEV-37: a bound motor against the analytic rigid-body mechanism of the
# same inertia, tick for tick through two Gateways (the design note's
# bounds; intended differences in the test's header).
cc_test(
    name = "gateway_differential_test",
    size = "small",
    srcs = ["gateway_differential_test.cc"],
    deps = [
        ":plant",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_physics",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)

# REQ-DEV-37: two compiles of one model, ticked at the same jittered times
# with the same commands and faults, give identical encoded States; a 1 us
# change at one tick does not; with sleeping on, two game runs end in the
# same world. Five shards, so each has its own timeout under
# --config=tsan: gtest gives case i, in the file's order, to shard i % 5,
# which leaves GameRunsGiveIdenticalStatesAndMatches (two game runs) alone
# in its shard. A case added above it moves every later one.
cc_test(
    name = "gateway_bit_identity_test",
    size = "small",
    srcs = ["gateway_bit_identity_test.cc"],
    data = ["//talOS/simulation/mujoco/arena:arena.xml"],
    env = {"FIELD_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)"},
    shard_count = 5,
    deps = [
        ":gateway_extension",
        ":plant",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/simulation/mujoco/arena:rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

# REQ-DEV-43: /sim/telemetry/pieces against the stepped model's bodies on
# the test arena (positions, count, radius, a scored piece out of play), the
# 10th-tick rule, identical bytes across runs, a free robot never a piece,
# and the refusals of a field the message cannot carry.
cc_test(
    name = "pieces_test",
    size = "small",
    srcs = ["pieces_test.cc"],
    data = ["//talOS/simulation/mujoco/arena:arena.xml"],
    env = {"FIELD_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)"},
    deps = [
        ":gateway_extension",
        ":plant",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/simulation/mujoco/arena:rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

# REQ-DEV-37: the program as a child process: --describe against
# sim_gateway --physics, refusals naming the key or flag, a model file
# robot_model_files omits, a diverging model, a short run on the test arena,
# and a bundled-default-field gateway via talos_mujoco_gateway.
# Integration lane: real-time runs over loopback UDP.
py_test(
    name = "mujoco_gateway_test",
    size = "small",
    srcs = ["mujoco_gateway_test.py"],
    data = [
        ":sim_gateway",
        "//talOS/simulation:sim_gateway",
        "//talOS/simulation/mujoco/arena:sim_gateway",
    ] + glob(["testdata/**"]),
    env = {
        "ARENA_GATEWAY": "$(rlocationpath //talOS/simulation/mujoco/arena:sim_gateway)",
        "ARM_XML": "$(rlocationpath testdata/arm/arm.xml)",
        "MUJOCO_GATEWAY": "$(rlocationpath :sim_gateway)",
        "ROVER_CONFIG": "$(rlocationpath testdata/rover/robot.toml)",
        "SIM_GATEWAY": "$(rlocationpath //talOS/simulation:sim_gateway)",
        "UNLISTED_MESH_CONFIG": "$(rlocationpath testdata/unlisted_mesh/robot.toml)",
    },
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        "//talOS/build:udp_ports",
        "@rules_python//python/runfiles",
    ],
)

# REQ-DEV-37: the launcher accepts a config whose [robot] sim_gateway is
# the program: its roster member passes the node label rule and is
# described with /sim/state/match. Integration lane: the launcher probes
# the bridge and the program (--describe-only).
py_test(
    name = "launcher_describe_test",
    size = "small",
    srcs = ["launcher_describe_test.py"],
    data = [
        "testdata/arm/arm.xml",
        ":sim_gateway",
        "//talOS/bridge:hardware_node",
        "//talOS/launcher",
    ],
    env = {
        "ARM_XML": "$(rlocationpath testdata/arm/arm.xml)",
        "LAUNCHER": "$(rlocationpath //talOS/launcher)",
    },
    legacy_create_init = False,
    tags = ["integration"],
    deps = ["@rules_python//python/runfiles"],
)

# REQ-DEV-37, REQ-DEV-40: field_model loading, default_field fallback, compiled
# `field_centre` start-pose bounds checking, and custom GameRulesFactory.
cc_test(
    name = "fields_test",
    size = "small",
    srcs = ["fields_test.cc"],
    data = ["//talOS/simulation/mujoco/arena:arena.xml"],
    env = {"ARENA_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)"},
    deps = [
        ":game",
        ":gateway_extension",
        ":plant",
        "//talOS/configuration",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/simulation/mujoco/arena:rules",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

# REQ-DEV-37, REQ-DEV-40, REQ-DEV-43, REQ-DEV-53, REQ-DEV-54, REQ-DEV-56:
# Configure refuses each analytic chassis key and flag when the model owns the
# chassis, and accepts them with a welded root; the robot starts at
# --start-pose, else the config's start pose, else the default; pre-compile
# perturbations, 20 Hz /sim/state/wheels, FNV-1a /sim/state/vision occlusion
# bitmasks, and bounded atomic sim_scene.json export.
cc_test(
    name = "gateway_extension_test",
    size = "small",
    srcs = [
        "gateway_extension_test.cc",
        "gateway_extension_vision_test.cc",
    ],
    data = [
        "testdata/arm/arm.xml",
        "testdata/rover/rover.xml",
    ],
    env = {
        "ARM_XML": "$(rlocationpath testdata/arm/arm.xml)",
        "ROVER_XML": "$(rlocationpath testdata/rover/rover.xml)",
    },
    deps = [
        ":gateway_extension",
        ":plant",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/hardware:sim_rings",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/simulation:gateway_main",
        "@googletest//:gtest_main",
        "@mujoco",
        "@nlohmann_json//:json",
        "@rules_cc//cc/runfiles",
    ],
)

# REQ-DEV-40: the arena gateway referees its mode schedule's match on the test
# arena: /sim/state/match's periods in order and counting down, the Driver
# Station's match time and game message, the live registry row against
# --describe, and (REQ-DEV-43) /sim/telemetry/pieces every 50 ms. Integration
# lane: fork/exec, loopback UDP, shared memory; one run the test stops once it
# holds its sample (about 1 s of real time; a 30 s hang bound).
cc_test(
    name = "match_state_test",
    size = "small",
    srcs = ["match_state_test.cc"],
    data = [
        "testdata/rover/field.xml",
        "testdata/rover/robot.toml",
        "testdata/rover/rover.xml",
        "//talOS/simulation/mujoco/arena:sim_gateway",
    ],
    env = {
        "MUJOCO_GATEWAY": "$(rlocationpath //talOS/simulation/mujoco/arena:sim_gateway)",
        "ROVER_CONFIG": "$(rlocationpath testdata/rover/robot.toml)",
    },
    tags = ["integration"],
    deps = [
        "//talOS/driver_station",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_rings",
        "//talOS/introspection:describe",
        "//talOS/introspection:endpoint_key",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/protocol:frame",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_library(
    name = "model_audit",
    testonly = True,
    srcs = [
        "model_audit.cc",
        "plant_internal.h",
    ],
    hdrs = ["model_audit.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":plant",
        "@mujoco",
    ],
)

# REQ-DEV-37, REQ-DEV-51, REQ-DEV-53: static compiled-model audit and dynamic
# physics scenarios (S1 drop/settle, S2 dual-axis tilt sweep, S3 push & passive
# energy monotonicity, S6 articulation sweep, S10 18 m/s thin-slab impact).
cc_test(
    name = "model_audit_test",
    size = "small",
    srcs = ["model_audit_test.cc"],
    data = [
        "testdata/arm/arm.xml",
        "testdata/rover/rover.xml",
        "//talOS/simulation/mujoco/arena:arena.xml",
        "//talOS/simulation/mujoco/robots:examples/shooter_rig.xml",
        "//talOS/simulation/mujoco/robots:examples/swerve_robot.xml",
        "//talOS/simulation/mujoco/robots:testdata/mujoco_rig/robot.xml",
    ],
    env = {
        "ARENA_XML": "$(rlocationpath //talOS/simulation/mujoco/arena:arena.xml)",
        "ARM_XML": "$(rlocationpath testdata/arm/arm.xml)",
        "RIG_XML": "$(rlocationpath //talOS/simulation/mujoco/robots:testdata/mujoco_rig/robot.xml)",
        "ROVER_XML": "$(rlocationpath testdata/rover/rover.xml)",
        "SHOOTER_RIG_XML": "$(rlocationpath //talOS/simulation/mujoco/robots:examples/shooter_rig.xml)",
        "SWERVE_ROBOT_XML": "$(rlocationpath //talOS/simulation/mujoco/robots:examples/swerve_robot.xml)",
    },
    deps = [
        ":model_audit",
        ":plant",
        ":plant_test_support",
        "//talOS/hardware:sim_physics",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "swerve_mujoco_parity_test",
    size = "small",
    srcs = ["swerve_mujoco_parity_test.cc"],
    data = ["//talOS/simulation/mujoco/robots:examples/swerve_robot.xml"],
    env = {"SWERVE_ROBOT_XML": "$(rlocationpath //talOS/simulation/mujoco/robots:examples/swerve_robot.xml)"},
    deps = [
        ":plant",
        "//talOS/dynamics:dc_motor_model",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_physics",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "synthetic_detections_test",
    size = "small",
    srcs = ["synthetic_detections_test.cc"],
    deps = [
        ":gateway_extension",
        ":plant",
        ":plant_test_support",
        ":world_rules",
        "//talOS/configuration",
        "//talOS/hardware:sim_vision_id",
        "@googletest//:gtest_main",
        "@mujoco",
    ],
)
