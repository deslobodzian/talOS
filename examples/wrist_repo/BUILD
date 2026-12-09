load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@talos//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

exports_files(["defaults.toml"])

# WristTarget / WristState (namespace wrist) and the wrist's topics.
# Producers write their own lanes, /wrist/target/<source>, through
# talos::TargetLane / talos.TargetLane; the wrist reads them with
# talos::Target, whose policy comes from [robot.targets] and the subsystem's
# [targets].
talos_messages(
    name = "messages",
    srcs = ["wrist_message.fbs"],
    include_prefix = "wrist",
    topics = {
        "state": "/wrist/state",
    },
)

cc_library(
    name = "wrist",
    srcs = ["wrist.cc"],
    hdrs = ["wrist.h"],
    include_prefix = "wrist",
    strip_include_prefix = ".",
    visibility = ["//visibility:private"],
    deps = [
        ":messages",
        "@talos//talOS/devices",
        "@talos//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["wrist_main.cc"],
    node_name = "wrist",
    deps = [":wrist"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        "testdata/wrist.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    # Run from the consuming workspace too (//examples/external_subsystem).
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        ":wrist",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
        "@talos//talOS/devices:testing",
        "@talos//talOS/node:allocation_probe",
        "@talos//talOS/node:testing",
    ],
)

# The files //tools:new_subsystem_test compares with plan_standalone's
# output; only this target is not generated.
filegroup(
    name = "scaffold_files",
    srcs = [
        ".bazelrc",
        ".bazelversion",
        "BUILD",
        "MODULE.bazel",
        "defaults.toml",
        "node_test.cc",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        "testdata/wrist.toml",
        "wrist.cc",
        "wrist.h",
        "wrist_main.cc",
        "wrist_message.fbs",
    ],
    visibility = ["@talos//tools:__pkg__"],
)
