load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["shooter_intake_message.fbs"],
    include_prefix = "shooter_intake",
    topics = {
        "state": "/shooter_intake/state",
    },
    visibility = ["//examples/mujoco_auto:__subpackages__"],
)

cc_library(
    name = "shooter_intake",
    srcs = ["shooter_intake_lib.cc"],
    hdrs = ["shooter_intake.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":messages",
        "//talOS/devices",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["shooter_intake.cc"],
    node_name = "shooter_intake",
    visibility = ["//examples/mujoco_auto:__subpackages__"],
    deps = [":shooter_intake"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/robot.toml",
        "testdata/shooter_intake.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":messages",
        ":shooter_intake",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)
