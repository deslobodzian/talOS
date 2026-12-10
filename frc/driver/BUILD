load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node")

cc_library(
    name = "driver",
    hdrs = ["driver.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/drivetrain:messages",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/geometry",
        "//talOS/node",
        "//talOS/teleop:deadband",
    ],
)

talos_cc_node(
    name = "node",
    srcs = ["driver.cc"],
    node_name = "driver",
    visibility = ["//visibility:public"],
    deps = [":driver"],
)

# The driver on its own; the teleop chain through the drivetrain is
# //frc/integration:teleop_chain_test.
cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    deps = [
        ":driver",
        "//frc/drivetrain:messages",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)
