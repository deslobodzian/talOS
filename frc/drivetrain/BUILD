load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

# ChassisTarget / DrivetrainState (namespace drivetrain) and the drivetrain's
# topics. Odometry, the operator interface and telemetry consume them. The
# drivetrain reads its target through talos::Target: teleop and autonomous
# publish on their own lanes, /drivetrain/target/<source>, and the robot's
# [robot.targets] policy picks one per match mode.
talos_messages(
    name = "messages",
    srcs = ["drive_message.fbs"],
    topics = {
        "state": "/drivetrain/state",
    },
    deps = ["//talOS/msgs:geometry"],
)

# One swerve module's setpoint optimization (shortest-path steering with drive
# reversal and cosine scaling), built on talOS SO2.
cc_library(
    name = "swerve_module",
    hdrs = ["swerve_module.h"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/geometry"],
)

# Swerve kinematics on talOS geometry, with module locations read from config.
cc_library(
    name = "swerve",
    hdrs = [
        "geometry.h",
        "swerve.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":swerve_module",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/geometry",
        "//talOS/node",
    ],
)

cc_library(
    name = "drivetrain",
    hdrs = ["drivetrain.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        ":swerve",
        "//talOS/bridge:messages",
        "//talOS/devices",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["drivetrain.cc"],
    node_name = "drivetrain",
    visibility = ["//visibility:public"],
    deps = [":drivetrain"],
)

# Dev tools: publish a chassis target lane by hand (sim/bench only: it
# bypasses the operator interface), and watch the drivetrain link.
cc_binary(
    name = "send_target",
    srcs = ["send_target.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        "//talOS/devices",
        "//talOS/introspection:names",
        "//talOS/node",
    ],
)

cc_binary(
    name = "monitor",
    srcs = ["monitor.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        ":swerve",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/introspection:names",
        "//talOS/node",
    ],
)

cc_test(
    name = "swerve_module_test",
    size = "small",
    srcs = ["swerve_module_test.cc"],
    deps = [
        ":swerve_module",
        "//talOS/geometry",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "swerve_kinematics_test",
    size = "small",
    srcs = ["swerve_kinematics_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":swerve",
        "//talOS/configuration",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
        ":node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath :node)",
    },
    deps = [
        ":drivetrain",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/introspection:describe",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)
