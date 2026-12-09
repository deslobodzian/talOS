load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

talos_messages(
    name = "messages",
    srcs = ["autonomous_message.fbs"],
    topics = {
        "state": "/autonomous/state",
        "status": "/autonomous/status",
    },
    visibility = ["//visibility:public"],
)

cc_library(
    name = "selection",
    srcs = ["selection.cc"],
    hdrs = ["selection.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "progress",
    srcs = ["progress.cc"],
    hdrs = ["progress.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "field_mirror",
    hdrs = ["field_mirror.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/configuration:field_config",
        "//talOS/geometry",
    ],
)

cc_library(
    name = "autonomous",
    visibility = ["//visibility:public"],
    deps = [
        ":field_mirror",
        ":messages",
        ":progress",
        ":selection",
    ],
)

cc_test(
    name = "autonomous_test",
    size = "small",
    srcs = ["autonomous_test.cc"],
    deps = [
        ":autonomous",
        ":field_mirror",
        ":messages",
        ":progress",
        ":selection",
        "//talOS/configuration:field_config",
        "//talOS/geometry",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)
