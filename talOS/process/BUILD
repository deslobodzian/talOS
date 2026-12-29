load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

cc_library(
    name = "process",
    srcs = ["process.cc"],
    hdrs = ["process.h"],
    implementation_deps = [
        ":stop_drain_hook",
        "//talOS/memory:residency",
    ],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = ["//visibility:public"],
    deps = [":realtime_outcome"],
)

# ConsumeStopWake's drain seam: private to this package, for process_test to
# request a stop between two reads of the drain.
cc_library(
    name = "stop_drain_hook",
    hdrs = ["stop_drain_hook.h"],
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

# Zero-dep RAII signal-mask blocker for spawning background helper threads
# without letting them intercept process stop signals (REQ-SAFE-35 clean).
cc_library(
    name = "signals_blocked",
    hdrs = ["signals_blocked.h"],
    visibility = ["//talOS:__subpackages__"],
)

# Host scheduling-noise probe and latency percentile helper for timed perf and
# integration tests (REQ-RT-07).
cc_library(
    name = "host_qualification",
    testonly = True,
    hdrs = ["host_qualification.h"],
    visibility = ["//visibility:public"],
)

# Scratch directories, whole-file text I/O, and the throw-with-text check
# every C++ test shares; GoogleTest and the standard library only, so any
# test target may link it.
cc_library(
    name = "test_support",
    testonly = True,
    hdrs = ["test_support.h"],
    visibility = ["//visibility:public"],
    deps = ["@googletest//:gtest"],
)

# Bazel runfile lookup that fails naming the missing file.
cc_library(
    name = "runfile_test_support",
    testonly = True,
    srcs = ["runfile_test_support.cc"],
    hdrs = ["runfile_test_support.h"],
    implementation_deps = ["@rules_cc//cc/runfiles"],
    visibility = ["//visibility:public"],
)

cc_test(
    name = "test_support_test",
    size = "small",
    srcs = ["test_support_test.cc"],
    data = ["runfile_test_support.h"],
    env = {"TALOS_RUNFILE_PROBE": "$(rlocationpath runfile_test_support.h)"},
    deps = [
        ":runfile_test_support",
        ":test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "process_test",
    size = "small",
    srcs = ["process_test.cc"],
    deps = [
        ":durable_sync",
        ":process",
        ":signals_blocked",
        ":stop_drain_hook",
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

# StallMeter against a real stop of the test process: a child holds it
# stopped (SIGSTOP/SIGCONT) for 200 ms twice, about 0.5 s of real time.
cc_test(
    name = "stall_meter_test",
    size = "small",
    srcs = ["stall_meter_test.cc"],
    tags = ["integration"],
    deps = [
        ":host_qualification",
        "@googletest//:gtest_main",
    ],
)
