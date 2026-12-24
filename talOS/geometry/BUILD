load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

# Header-only Lie groups (SO2/SE2/SO3/SE3) on Eigen. No sources, no state:
# every consumer pays only for what it inlines.
cc_library(
    name = "geometry",
    hdrs = [
        "lie.h",
        "se2.h",
        "se3.h",
        "so2.h",
        "so3.h",
    ],
    deps = ["@eigen3//:eigen"],
)

cc_test(
    name = "geometry_test",
    size = "small",
    srcs = ["geometry_test.cc"],
    deps = [
        ":geometry",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "lie_property_test",
    size = "small",
    srcs = ["lie_property_test.cc"],
    deps = [
        ":geometry",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Exact signed-distance clearance between a rotated rectangular robot bumper
# and a field's perimeter walls + static keep-out boxes/polygons (REQ-DEV-57).
# Zero external dependencies (pure C++ STL + //talOS/configuration:field_config).
cc_library(
    name = "footprint_clearance",
    srcs = ["footprint_clearance.cc"],
    hdrs = ["footprint_clearance.h"],
    deps = ["//talOS/configuration:field_config"],
)

cc_test(
    name = "footprint_clearance_test",
    size = "small",
    srcs = ["footprint_clearance_test.cc"],
    deps = [
        ":footprint_clearance",
        "//talOS/configuration:field_config",
        "//talOS/configuration:field_keepouts",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)
