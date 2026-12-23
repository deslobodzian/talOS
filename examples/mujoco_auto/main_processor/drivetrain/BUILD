load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node")

cc_library(
    name = "drivetrain",
    srcs = ["drivetrain_lib.cc"],
    hdrs = ["drivetrain.h"],
    visibility = ["//visibility:private"],
    deps = [
        "//frc/drivetrain:messages",
        "//frc/drivetrain:swerve_drivetrain",
        "//frc/pose_estimator:se2_ekf",
        "//frc/trajectory:alliance_flip",
        "//talOS/devices",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["drivetrain.cc"],
    node_name = "drivetrain",
    visibility = ["//examples/mujoco_auto:__subpackages__"],
    deps = [":drivetrain"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":drivetrain",
        "//frc/drivetrain:messages",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:geometry",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)
