load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_graph_test")

package(default_visibility = ["//visibility:public"])

exports_files([
    "testdata/linux_rt.toml",
    "testdata/linux_rt_theia.toml",
    "testdata/mac_theia_vision.toml",
    "testdata/mac_vision.toml",
])

talos_cc_node(
    name = "drivetrain",
    testonly = True,
    srcs = ["drivetrain_node_main.cc"],
    node_name = "drivetrain",
    deps = [
        "//frc/drivetrain:messages",
        "//frc/drivetrain:swerve_drivetrain",
        "//talOS/devices",
        "//talOS/msgs:world",
    ],
)

talos_cc_node(
    name = "pose_estimator",
    testonly = True,
    srcs = ["pose_estimator_node_main.cc"],
    node_name = "pose_estimator",
    deps = [
        "//frc/pose_estimator:pose_estimator_cc",
    ],
)

talos_cc_node(
    name = "ego_pose3d",
    testonly = True,
    srcs = ["ego_pose3d_node_main.cc"],
    node_name = "ego_pose3d",
    deps = [
        "//frc/pose_estimator:ego_pose3d_cc",
    ],
)

talos_cc_node(
    name = "world",
    testonly = True,
    srcs = ["world_tracker_node_main.cc"],
    node_name = "world",
    deps = [
        "//frc/perception/world_tracker:world_tracker_node",
    ],
)

cc_library(
    name = "synthetic_vision_lib",
    testonly = True,
    srcs = ["synthetic_vision.cc"],
    hdrs = ["synthetic_vision.h"],
    deps = [
        "//frc/drivetrain:messages",
        "//frc/perception/world_tracker:camera_model",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node",
        "@eigen3//:eigen",
    ],
)

talos_cc_node(
    name = "vision",
    testonly = True,
    srcs = ["synthetic_vision_node.cc"],
    node_name = "vision",
    deps = [":synthetic_vision_lib"],
)

cc_library(
    name = "world_observer_lib",
    testonly = True,
    srcs = ["world_observer.cc"],
    hdrs = ["world_observer.h"],
    deps = [
        "//frc/perception/world_tracker:topics",
        "//talOS/msgs:world",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "world_observer",
    testonly = True,
    srcs = ["world_observer_node.cc"],
    node_name = "world_observer",
    deps = [":world_observer_lib"],
)

cc_test(
    name = "cross_host_test",
    size = "small",
    srcs = ["cross_host_test.cc"],
    data = [
        "testdata/linux_rt.toml",
        "testdata/mac_vision.toml",
    ],
    env = {
        "LINUX_RT_TOML": "$(rlocationpath testdata/linux_rt.toml)",
        "MAC_VISION_TOML": "$(rlocationpath testdata/mac_vision.toml)",
    },
    tags = ["fast"],
    deps = [
        ":synthetic_vision_lib",
        ":world_observer_lib",
        "//frc/drivetrain:messages",
        "//frc/perception/world_tracker:topics",
        "//frc/perception/world_tracker:world_tracker_node",
        "//frc/pose_estimator:ego_pose3d_cc",
        "//frc/pose_estimator:pose_estimator_cc",
        "//talOS/configuration",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

talos_graph_test(
    name = "linux_rt_graph_test",
    config = "testdata/linux_rt.toml",
    nodes = [
        ":drivetrain",
        ":ego_pose3d",
        ":pose_estimator",
        ":world_observer",
        "//talOS/rtms_udp:rtms_udp_node",
    ],
    tags = ["fast"],
)

talos_graph_test(
    name = "mac_vision_graph_test",
    config = "testdata/mac_vision.toml",
    nodes = [
        ":vision",
        ":world",
        "//talOS/rtms_udp:rtms_udp_node",
    ],
    tags = ["fast"],
)
