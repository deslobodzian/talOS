load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# WPILib's compile-time-checked units for robot code (`45_deg`, `3000_rpm`).
cc_library(
    name = "units",
    hdrs = ["units.h"],
    visibility = ["//visibility:public"],
    deps = ["@wpi_units//:units"],
)

cc_test(
    name = "units_test",
    size = "small",
    srcs = ["units_test.cc"],
    deps = [
        ":units",
        "@googletest//:gtest_main",
    ],
)
