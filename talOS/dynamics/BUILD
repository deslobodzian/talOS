load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

# Zero-dependency leaf header for shared electrical DC motor, winding voltage
# limiter, and quasi-static chassis load-transfer equations used by both
# hardware physics simulation and trajectory/MPCC planning.
cc_library(
    name = "dc_motor_model",
    hdrs = ["dc_motor_model.h"],
)

cc_test(
    name = "dc_motor_model_test",
    size = "small",
    srcs = ["dc_motor_model_test.cc"],
    deps = [
        ":dc_motor_model",
        "@googletest//:gtest_main",
    ],
)
