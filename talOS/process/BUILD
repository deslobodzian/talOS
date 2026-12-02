load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

cc_library(
    name = "process",
    srcs = ["process.cc"],
    hdrs = ["process.h"],
    implementation_deps = ["//talOS/memory:residency"],
    visibility = ["//visibility:public"],
    deps = [":realtime_outcome"],
)

# The loop tier and ConfigureRealtime's outcome, without the code that applies
# it: the live registry carries it in each node's row, and its readers (the
# launcher, Studio's bridge) need only the types.
cc_library(
    name = "realtime_outcome",
    hdrs = ["realtime_outcome.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "durable_sync",
    hdrs = ["durable_sync.h"],
    visibility = ["//visibility:public"],
)

# Host scheduling-noise probe and latency percentile helper for timed perf and
# integration tests (docs/TESTING.md §6.7, §6.8). Only tests may depend on it,
# directly, carrying no_macos_sanitizer; its visibility lists each package
# whose tests use it, so a new user is an edit here
# (tools/check_testing_rules.py holds both).
cc_library(
    name = "host_qualification",
    testonly = True,
    hdrs = ["host_qualification.h"],
    visibility = [
        "//bench/main_processor:__pkg__",
        "//talOS/bridge:__pkg__",
        "//talOS/events:__pkg__",
    ],
)

cc_test(
    name = "process_test",
    size = "small",
    srcs = ["process_test.cc"],
    deps = [
        ":durable_sync",
        ":process",
        "//talOS/memory:residency",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "host_qualification_test",
    size = "small",
    srcs = ["host_qualification_test.cc"],
    deps = [
        ":host_qualification",
        "@googletest//:gtest_main",
    ],
)
