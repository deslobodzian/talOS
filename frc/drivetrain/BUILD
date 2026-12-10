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

cc_library(
    name = "drivetrain",
    hdrs = ["drivetrain.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        "//frc/kinematics:swerve",
        "//talOS/bridge:messages",
        "//talOS/devices",
        "//talOS/geometry",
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
        "//frc/kinematics:swerve",
        "//talOS/bridge:messages",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/introspection:names",
        "//talOS/node",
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
