load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

# RollerCppTarget / RollerCppState (namespace roller_cpp) and the roller_cpp's topics.
# Producers write their own lanes, /roller_cpp/target/<source>, through
# talos::TargetLane / talos.TargetLane; the roller_cpp reads them with
# talos::Target, whose policy comes from [robot.targets] and the subsystem's
# [targets].
talos_messages(
    name = "messages",
    srcs = ["roller_cpp_message.fbs"],
    include_prefix = "roller_cpp",
    topics = {
        "state": "/roller_cpp/state",
    },
)

cc_library(
    name = "roller_cpp",
    srcs = ["roller_cpp.cc"],
    hdrs = ["roller_cpp.h"],
    include_prefix = "roller_cpp",
    strip_include_prefix = ".",
    visibility = ["//visibility:private"],
    deps = [
        ":messages",
        "//talOS/devices",
        "//talOS/mechanisms",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["roller_cpp_main.cc"],
    node_name = "roller_cpp",
    deps = [":roller_cpp"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        "testdata/roller_cpp.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":messages",
        ":roller_cpp",
        "//talOS/devices:testing",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Golden copy of //tools:new_subsystem output; only this target is not generated.
filegroup(
    name = "golden",
    srcs = glob(["**"]),
    visibility = ["//tools:__pkg__"],
)
