load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node")

cc_library(
    name = "autonomous",
    srcs = ["autonomous_lib.cc"],
    hdrs = ["autonomous.h"],
    visibility = ["//visibility:private"],
    deps = [
        "//examples/mujoco_auto/main_processor/shooter_intake:messages",
        "//frc/autonomous:action",
        "//frc/autonomous:auto_coordinator",
        "//frc/autonomous:messages",
        "//frc/drivetrain:messages",
        "//talOS/devices",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["autonomous.cc"],
    node_name = "autonomous",
    visibility = ["//examples/mujoco_auto:__subpackages__"],
    deps = [":autonomous"],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    data = [
        "testdata/autonomous.toml",
        "testdata/robot.toml",
        "testdata/test_path.path.json",
        "//examples/mujoco_auto/main_processor/configuration:auto_actions.json",
    ],
    env = {
        "TALOS_TEST_ACTIONS": "$(rlocationpath //examples/mujoco_auto/main_processor/configuration:auto_actions.json)",
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        ":autonomous",
        "//examples/mujoco_auto/main_processor/shooter_intake:messages",
        "//frc/autonomous:messages",
        "//frc/autonomous:progress",
        "//frc/drivetrain:messages",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:geometry",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@nlohmann_json//:json",
    ],
)
