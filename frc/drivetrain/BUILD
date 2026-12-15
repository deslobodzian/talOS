load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

# ChassisTarget / DrivetrainState (namespace drivetrain) and the drivetrain's
# topics. Odometry, the operator interface, autonomous, and telemetry consume
# them. Robot drivetrain nodes read their target through talos::Target: teleop
# and autonomous publish on their own lanes, /drivetrain/target/<source>, and
# the robot's [robot.targets] policy picks one per match mode.
talos_messages(
    name = "messages",
    srcs = ["drive_message.fbs"],
    topics = {
        "state": "/drivetrain/state",
        "attitude": "/drivetrain/state/attitude",
    },
    deps = [
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
    ],
)

# Pure field-frame chassis acceleration slew limiter (no talOS/node dep).
cc_library(
    name = "field_frame_slew",
    hdrs = ["field_frame_slew.h"],
    visibility = ["//visibility:public"],
    deps = ["//frc/kinematics:swerve_kinematics"],
)

# Signal continuity anchors, azimuth turn unwrapping, and bounded acquisition
# time windows for hardware odometry.
cc_library(
    name = "signal_anchor",
    hdrs = ["signal_anchor.h"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/geometry"],
)

# Reusable four-module swerve component built on talOS/devices and
# frc/kinematics. Compose inside your robot's drivetrain node (no production
# talos_cc_node lives in frc/).
cc_library(
    name = "swerve_drivetrain",
    srcs = ["swerve_drivetrain.cc"],
    hdrs = ["swerve_drivetrain.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":field_frame_slew",
        ":messages",
        ":signal_anchor",
        "//frc/kinematics:swerve",
        "//talOS/bridge:messages",
        "//talOS/devices",
        "//talOS/msgs:world",
        "//talOS/node",
    ],
)

# Convenience umbrella exporting swerve_drivetrain and its utilities.
cc_library(
    name = "drivetrain",
    visibility = ["//visibility:public"],
    deps = [
        ":field_frame_slew",
        ":signal_anchor",
        ":swerve_drivetrain",
    ],
)

# Dev CLIs (not robot nodes): publish a chassis target lane by hand (sim/bench
# only: bypasses the operator interface), and watch the drivetrain link.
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
    name = "swerve_utils_test",
    size = "small",
    srcs = ["swerve_utils_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":field_frame_slew",
        ":messages",
        ":signal_anchor",
        ":swerve_drivetrain",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/msgs:world",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "swerve_drivetrain_test",
    size = "small",
    srcs = ["swerve_drivetrain_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
        "//frc/integration:drivetrain_fixture_node",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
        "TALOS_TEST_NODE": "$(rlocationpath //frc/integration:drivetrain_fixture_node)",
    },
    deps = [
        ":messages",
        ":swerve_drivetrain",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/introspection:describe",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)
