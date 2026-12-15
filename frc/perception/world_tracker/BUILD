load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

# World tracker's topics (/world/state and /world/status). Messages come from
# //talOS/msgs:world so simulation, external vision, tracker, and Studio share
# one schema without coupling packages.
talos_messages(
    name = "topics",
    srcs = [],
    include_prefix = "world_tracker",
    topics = {
        "state": "/world/state",
        "status": "/world/status",
    },
    visibility = ["//visibility:public"],
    deps = ["//talOS/msgs:world"],
)

# Pure C++23 camera geometry, ray un-tilting, monocular depth, floor-plane
# intersection, size-prior range, and two-camera ray triangulation.
cc_library(
    name = "camera_model",
    srcs = ["camera_model.cc"],
    hdrs = ["camera_model.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/msgs:world",
        "@eigen3//:eigen",
    ],
)

# Deterministic, zero-allocation 3D multi-object tracker (Pose3d SLERP ring,
# 6-state damped CV Joseph-form Kalman filter, 32x32 Hungarian solver).
cc_library(
    name = "world_tracker",
    srcs = ["world_tracker.cc"],
    hdrs = ["world_tracker.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":camera_model",
        "//talOS/geometry",
        "//talOS/msgs:world",
        "@eigen3//:eigen",
    ],
)

# Native C++23 node wrapper around WorldTracker (zero-alloc update()). Wrap
# WorldTrackerNode in a thin talos_cc_node inside your robot repository.
cc_library(
    name = "world_tracker_node",
    srcs = ["world_tracker_node.cc"],
    hdrs = ["world_tracker_node.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":camera_model",
        ":topics",
        ":world_tracker",
        "//talOS/msgs:world",
        "//talOS/node",
    ],
)

cc_test(
    name = "camera_model_test",
    size = "small",
    srcs = ["camera_model_test.cc"],
    deps = [
        ":camera_model",
        "//talOS/msgs:world",
        "@eigen3//:eigen",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "world_tracker_test",
    size = "small",
    srcs = ["world_tracker_test.cc"],
    deps = [
        ":camera_model",
        ":world_tracker",
        "//talOS/msgs:world",
        "@eigen3//:eigen",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "world_tracker_node_test",
    size = "small",
    srcs = ["world_tracker_node_test.cc"],
    deps = [
        ":topics",
        ":world_tracker_node",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)
