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

# Pure four-module swerve kinematics, unit conversions, and coaxial steer
# coupling math (no talOS/node, devices, or config dependencies).
cc_library(
    name = "swerve_kinematics",
    hdrs = ["swerve.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":swerve_module",
        "//talOS/geometry",
    ],
)

# Loads and validates [subsystems.<name>.geometry] into SwerveGeometry.
cc_library(
    name = "swerve_geometry",
    srcs = ["geometry.cc"],
    hdrs = [
        "geometry.h",
        "geometry_toml.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":swerve_kinematics",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/node",
    ],
)

# Convenience umbrella exporting both pure swerve kinematics and config loading.
cc_library(
    name = "swerve",
    visibility = ["//visibility:public"],
    deps = [
        ":swerve_geometry",
        ":swerve_kinematics",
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
