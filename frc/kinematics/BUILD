load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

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
