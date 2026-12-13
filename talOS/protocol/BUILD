load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# Wire framing and protocol version constants: no sockets, so log readers and
# studio/review decode recorded packets without linking UDP transport
# (REQ-SAFE-35).
cc_library(
    name = "frame",
    srcs = ["frame.cc"],
    hdrs = [
        "frame.h",
        "types.h",
    ],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "protocol",
    srcs = ["udp.cc"],
    hdrs = [
        "socket_retry.h",
        "udp.h",
    ],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = ["//visibility:public"],
    deps = [":frame"],
)

cc_test(
    name = "frame_test",
    size = "small",
    srcs = ["frame_test.cc"],
    deps = [
        ":frame",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "udp_errors_test",
    size = "small",
    srcs = ["udp_errors_test.cc"],
    deps = [
        ":protocol",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "socket_retry_test",
    size = "small",
    srcs = ["socket_retry_test.cc"],
    deps = [
        ":protocol",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Real loopback sockets, a kernel ICMP report waited on with a deadline, a
# SIGALRM interval timer and a death-test child (integration).
cc_test(
    name = "udp_test",
    size = "small",
    srcs = ["udp_test.cc"],
    tags = ["integration"],
    deps = [
        ":protocol",
        ":udp_test_helpers",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# A child process in its own user and network namespace (integration: it
# forks). Skipped where the host refuses an unprivileged one, unless
# TALOS_REQUIRE_NETNS=1, which CI's Linux job sets after allowing them.
cc_test(
    name = "udp_address_change_test",
    size = "small",
    srcs = ["udp_address_change_test.cc"],
    tags = ["integration"],
    deps = [
        ":protocol",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "udp_test_helpers",
    testonly = True,
    hdrs = ["udp_test_helpers.h"],
    visibility = ["//visibility:public"],
    deps = [":protocol"],
)

cc_library(
    name = "fuzz_corpus",
    testonly = True,
    hdrs = ["fuzz_corpus.h"],
    visibility = ["//visibility:public"],
)

cc_test(
    name = "frame_fuzz_test",
    size = "small",
    srcs = ["frame_fuzz_test.cc"],
    deps = [
        ":frame",
        ":fuzz_corpus",
        "@googletest//:gtest_main",
    ],
)
