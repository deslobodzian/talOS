load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

package(default_visibility = ["//talOS/rtms_udp:__subpackages__"])

_FRAMEWORK_VISIBILITY = [
    "//talOS:__subpackages__",
    "//tools:__pkg__",
]

talos_messages(
    name = "rtms_udp_message",
    srcs = ["rtms_udp_message.fbs"],
    include_prefix = "rtms_udp",
    visibility = ["//visibility:public"],
)

cc_library(
    name = "wire",
    srcs = ["wire.cc"],
    hdrs = ["wire.h"],
    implementation_deps = ["//talOS/driver_station"],
)

cc_library(
    name = "reassembler",
    srcs = ["reassembler.cc"],
    hdrs = ["reassembler.h"],
    deps = [":wire"],
)

cc_library(
    name = "timestamp_rewriter",
    srcs = ["timestamp_rewriter.cc"],
    hdrs = ["timestamp_rewriter.h"],
    implementation_deps = [
        "//talOS/schema:identity",
        "//talOS/schema:verify",
        "@flatbuffers//:runtime_cc",
    ],
)

cc_test(
    name = "wire_test",
    size = "small",
    srcs = ["wire_test.cc"],
    deps = [
        ":rtms_udp_message",
        ":wire",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "reassembler_test",
    size = "small",
    srcs = ["reassembler_test.cc"],
    deps = [
        ":reassembler",
        ":wire",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "timestamp_rewriter_test",
    size = "small",
    srcs = ["timestamp_rewriter_test.cc"],
    deps = [
        ":rtms_udp_message",
        ":timestamp_rewriter",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/schema:identity",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "udp_link",
    srcs = ["udp_link.cc"],
    hdrs = ["udp_link.h"],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [":wire"],
)

cc_library(
    name = "relay",
    srcs = ["relay.cc"],
    hdrs = ["relay.h"],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":reassembler",
        ":rtms_udp_message",
        ":timestamp_rewriter",
        ":udp_link",
        ":wire",
        "//talOS/hardware:clock_offset",
    ],
)

cc_library(
    name = "node",
    srcs = ["node.cc"],
    hdrs = ["node.h"],
    implementation_deps = [
        ":timestamp_rewriter",
        ":wire",
        "//talOS/events:events_core",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/node:access",
        "//talOS/schema:identity",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":relay",
        ":rtms_udp_message",
        ":udp_link",
        "//talOS/node",
    ],
)

talos_cc_node(
    name = "rtms_udp_node",
    srcs = ["node_main.cc"],
    node_name = "rtms_udp",
    visibility = ["//visibility:public"],
    deps = [":node"],
)

cc_test(
    name = "udp_link_test",
    size = "small",
    srcs = ["udp_link_test.cc"],
    deps = [
        ":udp_link",
        ":wire",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "relay_test",
    size = "small",
    srcs = ["relay_test.cc"],
    deps = [
        ":relay",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "loopback_test",
    size = "small",
    srcs = ["loopback_test.cc"],
    deps = [
        ":node",
        ":rtms_udp_message",
        "//talOS/configuration",
        "//talOS/events",
        "//talOS/events:events_core",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)
