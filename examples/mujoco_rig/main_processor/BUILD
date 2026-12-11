load("@rules_cc//cc:cc_library.bzl", "cc_library")

cc_library(
    name = "single_motor_matrix_fixture",
    testonly = True,
    hdrs = ["single_motor_matrix_fixture.h"],
    visibility = ["//examples/mujoco_rig/main_processor:__subpackages__"],
    deps = [
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "@googletest//:gtest",
    ],
)
