load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["autonomous_message.fbs"],
    topics = {
        "select": "/autonomous/command/select",
        "state": "/autonomous/state",
        "status": "/autonomous/status",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "selection",
    srcs = ["selection.cc"],
    hdrs = ["selection.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "progress",
    srcs = ["progress.cc"],
    hdrs = ["progress.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "action",
    srcs = ["action.cc"],
    hdrs = ["action.h"],
    implementation_deps = [
        "@nlohmann_json//:json",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/devices",
        "//talOS/node",
    ],
)

cc_library(
    name = "field_mirror",
    hdrs = ["field_mirror.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/trajectory:alliance_flip",
        "//talOS/configuration:field_config",
        "//talOS/geometry",
    ],
)

cc_library(
    name = "params",
    srcs = ["params.cc"],
    hdrs = ["params.h"],
    implementation_deps = [
        ":field_mirror",
        "//talOS/configuration",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/node",
    ],
)

cc_library(
    name = "routine_runner",
    srcs = [
        "routine_runner.cc",
        "routine_runner_compile.cc",
        "routine_runner_internal.h",
        "routine_runner_motion.cc",
    ],
    hdrs = ["routine_runner.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":action",
        ":field_mirror",
        "//frc/trajectory",
        "//talOS/geometry",
        "//talOS/node",
    ],
)

cc_library(
    name = "swerve_dynamics_config",
    srcs = ["swerve_dynamics_config.cc"],
    hdrs = ["swerve_dynamics_config.h"],
    implementation_deps = [
        "//talOS/configuration",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/trajectory",
    ],
)

cc_library(
    name = "drive_controller",
    srcs = ["drive_controller.cc"],
    hdrs = ["drive_controller.h"],
    implementation_deps = [
        ":params",
        "//talOS/geometry",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":field_mirror",
        ":messages",
        ":routine_runner",
        ":swerve_dynamics_config",
        "//frc/trajectory",
        "//talOS/configuration:field_config",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

cc_library(
    name = "match_session",
    srcs = ["match_session.cc"],
    hdrs = ["match_session.h"],
    implementation_deps = [
        ":params",
        "//talOS/geometry",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":field_mirror",
        ":progress",
        ":selection",
        "//frc/trajectory:alliance_flip",
        "//talOS/devices",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

cc_library(
    name = "auto_coordinator",
    srcs = ["auto_coordinator.cc"],
    hdrs = ["auto_coordinator.h"],
    implementation_deps = [
        ":params",
        "//frc/trajectory",
        "//talOS/configuration",
        "//talOS/geometry",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":action",
        ":drive_controller",
        ":match_session",
        ":messages",
        ":routine_runner",
        "//frc/trajectory:alliance_flip",
        "//talOS/configuration:field_config",
        "//talOS/devices",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

cc_library(
    name = "autonomous",
    visibility = ["//visibility:public"],
    deps = [
        ":action",
        ":auto_coordinator",
        ":drive_controller",
        ":field_mirror",
        ":match_session",
        ":messages",
        ":params",
        ":progress",
        ":routine_runner",
        ":selection",
        ":swerve_dynamics_config",
    ],
)

cc_library(
    name = "autonomous_test_support",
    testonly = True,
    hdrs = ["autonomous_test_support.h"],
    deps = [
        ":action",
        ":progress",
        ":routine_runner",
        "//frc/trajectory",
        "//talOS/geometry",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:testing",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "routine_runner_test",
    size = "small",
    srcs = ["routine_runner_test.cc"],
    deps = [
        ":action",
        ":autonomous",
        ":autonomous_test_support",
        ":field_mirror",
        ":routine_runner",
        "//frc/trajectory",
        "//talOS/configuration:field_config",
        "//talOS/geometry",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "routine_runner_drive_test",
    size = "small",
    srcs = ["routine_runner_drive_test.cc"],
    deps = [
        ":action",
        ":autonomous",
        ":autonomous_test_support",
        ":field_mirror",
        ":routine_runner",
        "//frc/trajectory",
        "//talOS/configuration:field_config",
        "//talOS/geometry",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "action_test",
    size = "small",
    srcs = ["action_test.cc"],
    deps = [
        ":action",
        ":autonomous",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@nlohmann_json//:json",
    ],
)

cc_test(
    name = "autonomous_test",
    size = "small",
    srcs = ["autonomous_test.cc"],
    deps = [
        ":autonomous",
        ":field_mirror",
        ":messages",
        ":progress",
        ":selection",
        "//talOS/configuration:field_config",
        "//talOS/geometry",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "auto_coordinator_test",
    size = "small",
    srcs = ["auto_coordinator_test.cc"],
    deps = [
        ":action",
        ":auto_coordinator",
        ":autonomous",
        ":autonomous_test_support",
        ":drive_controller",
        ":field_mirror",
        ":match_session",
        ":messages",
        ":params",
        ":progress",
        ":routine_runner",
        "//talOS/configuration",
        "//talOS/configuration:field_config",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "auto_coordinator_features_test",
    size = "small",
    srcs = ["auto_coordinator_features_test.cc"],
    deps = [
        ":action",
        ":auto_coordinator",
        ":autonomous_test_support",
        ":drive_controller",
        ":messages",
        ":progress",
        ":routine_runner",
        "//frc/trajectory",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/geometry",
        "//talOS/msgs:control",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "auto_coordinator_lifecycle_test",
    size = "small",
    srcs = ["auto_coordinator_lifecycle_test.cc"],
    deps = [
        ":action",
        ":auto_coordinator",
        ":autonomous_test_support",
        ":messages",
        ":progress",
        "//talOS/configuration:field_config",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)
