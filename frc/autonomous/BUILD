load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["autonomous_message.fbs"],
    topics = {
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
    name = "autonomous",
    visibility = ["//visibility:public"],
    deps = [
        ":action",
        ":field_mirror",
        ":messages",
        ":progress",
        ":routine_runner",
        ":selection",
    ],
)

cc_test(
    name = "routine_runner_test",
    size = "small",
    srcs = ["routine_runner_test.cc"],
    deps = [
        ":action",
        ":autonomous",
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
