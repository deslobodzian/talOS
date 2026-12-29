load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# Compatibility aliases for BridgeStatus (//talOS/hardware/status:messages) so
# existing C++ and Python consumers of //talOS/bridge:messages[_py] keep their
# labels and `bridge/bridge_status_generated.h` / `bridge.BridgeStatus` paths.
alias(
    name = "messages",
    actual = "//talOS/hardware/status:messages",
    visibility = ["//visibility:public"],
)

alias(
    name = "messages_py",
    actual = "//talOS/hardware/status:messages_py",
    visibility = ["//visibility:public"],
)

cc_library(
    name = "node_lib",
    srcs = [
        "command_merge.cc",
        "gateway_ingest.cc",
        "link_health.cc",
        "node.cc",
        "node_internal.h",
        "run_loop.cc",
    ],
    hdrs = ["node.h"],
    implementation_deps = [
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/hardware:can_buses",
        "//talOS/hardware:merge",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/memory:residency",
        "//talOS/process",
        "//talOS/protocol",
    ],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = [
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = [
        "//talOS/events:events_core",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:clock_offset",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/ipc",
        "//talOS/msgs:tuning",
        "//talOS/protocol:frame",
        "//talOS/rtms:wake",
    ],
)

cc_binary(
    name = "hardware_node",
    srcs = ["main.cc"],
    visibility = ["//visibility:public"],
    deps = [
        ":node_lib",
        "//talOS/events:events_log",
        "//talOS/introspection:describe",
    ],
)

# The trust config and the requests, States and commands the bridge and
# gateway exchange, with no wait: all trust_test takes, so the fast lane
# compiles no real-clock wait (synthetic-time fast lane).
cc_library(
    name = "trust_test_support",
    testonly = True,
    hdrs = ["trust_test_support.h"],
    deps = [
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/ipc",
    ],
)

# The bridge and fake gateway on loopback ports and the waits for the frames
# the two ends exchange, which read the real clock: for the integration tests
# below.
cc_library(
    name = "node_test_support",
    testonly = True,
    hdrs = ["node_test_support.h"],
    deps = [
        ":node_lib",
        ":trust_test_support",
        "//talOS/configuration",
        "//talOS/ipc",
        "//talOS/process",
        "//talOS/protocol",
        "//talOS/protocol:udp_test_helpers",
    ],
)

# The gateway end of a HardwareNode's link in process (HardwareNode's
# friend), for trust_test: testonly and private to this package, so no
# production code can reach it.
cc_library(
    name = "in_process_gateway",
    testonly = True,
    hdrs = ["in_process_gateway.h"],
    deps = [
        ":node_lib",
        "//talOS/hardware:codecs",
        "//talOS/protocol",
    ],
)

# Shared in-process gateway fixture and helpers for the bridge trust tests
# (trust_test, trust_cadence_test, trust_alerts_and_edge_test): no socket,
# synthetic time only.
cc_library(
    name = "trust_test_fixture",
    testonly = True,
    hdrs = ["trust_test_fixture.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":in_process_gateway",
        ":messages",
        ":node_lib",
        ":trust_test_support",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/ipc",
        "@googletest//:gtest",
    ],
)

# The request trust rules on HardwareNode through the in-process gateway:
# no socket, synthetic time, so the component tier and the fast lane.
cc_test(
    name = "trust_test",
    size = "small",
    srcs = ["trust_test.cc"],
    deps = [
        ":in_process_gateway",
        ":messages",
        ":node_lib",
        ":trust_test_fixture",
        ":trust_test_support",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/ipc",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "trust_cadence_test",
    size = "small",
    srcs = ["trust_cadence_test.cc"],
    deps = [
        ":in_process_gateway",
        ":messages",
        ":node_lib",
        ":trust_test_fixture",
        ":trust_test_support",
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/ipc",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "trust_alerts_and_edge_test",
    size = "small",
    srcs = ["trust_alerts_and_edge_test.cc"],
    deps = [
        ":in_process_gateway",
        ":messages",
        ":node_lib",
        ":trust_test_fixture",
        ":trust_test_support",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/ipc",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "tuning_bridge_test",
    size = "small",
    srcs = ["tuning_bridge_test.cc"],
    deps = [
        ":in_process_gateway",
        ":node_lib",
        ":trust_test_support",
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/ipc",
        "//talOS/msgs:tuning",
        "//talOS/protocol",
        "@googletest//:gtest_main",
    ],
)

# Shared loopback-UDP helpers for HardwareNode integration tests.
cc_library(
    name = "hardware_node_test_helpers",
    testonly = True,
    hdrs = ["hardware_node_test_helpers.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":node_lib",
        ":node_test_support",
        "//talOS/hardware:codecs",
        "//talOS/introspection:registry",
        "//talOS/process",
        "//talOS/protocol",
        "//talOS/protocol:udp_test_helpers",
        "@googletest//:gtest",
    ],
)

# The UDP path: logging/replay, --sim enforcement, status, protocol logging,
# clock probes, config retry, and NextDutyUs through a loopback fake gateway.
cc_test(
    name = "node_test",
    size = "small",
    srcs = ["hardware_node_test.cc"],
    data = [":hardware_node"],
    env = {"HARDWARE_NODE": "$(rlocationpath :hardware_node)"},
    tags = ["integration"],
    deps = [
        ":hardware_node_test_helpers",
        ":in_process_gateway",
        ":messages",
        ":node_lib",
        ":node_test_support",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/events:input_replay",
        "//talOS/hardware:codecs",
        "//talOS/hardware:endpoint",
        "//talOS/hardware:merge",
        "//talOS/ipc",
        "//talOS/process:test_support",
        "//talOS/protocol:udp_test_helpers",
        "//talOS/rtms",
        "//talOS/schema:identity",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Pass budgets, wake/poll loop arming, socket send/receive reopen recovery,
# registry liveness/log-gap reporting, and steady-state zero-allocation checks
# over loopback UDP.
cc_test(
    name = "node_loop_and_socket_test",
    size = "small",
    srcs = ["hardware_node_loop_and_socket_test.cc"],
    tags = ["integration"],
    deps = [
        ":hardware_node_test_helpers",
        ":messages",
        ":node_lib",
        ":node_test_support",
        "//talOS/driver_station",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/node:allocation_probe",
        "//talOS/process",
        "//talOS/process:test_support",
        "//talOS/protocol:udp_test_helpers",
        "//talOS/rtms",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Driver Station validation, gateway health/fault/CAN-bus reporting, protocol
# mismatch and exit-summary counters, 50 Hz status cadence, and state ordering
# recovery over loopback UDP.
cc_test(
    name = "node_health_and_ordering_test",
    size = "small",
    srcs = ["hardware_node_health_and_ordering_test.cc"],
    tags = ["integration"],
    deps = [
        ":hardware_node_test_helpers",
        ":messages",
        ":node_lib",
        ":node_test_support",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:endpoint",
        "//talOS/hardware:merge",
        "//talOS/hardware:sim_backend",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/protocol:udp_test_helpers",
        "//talOS/rtms",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# hardware_node --describe as the launcher runs it, a child process beside
# a held UDP port, trapped shared-memory names and a loopback controller:
# the integration tier.
cc_test(
    name = "describe_test",
    size = "small",
    srcs = ["describe_test.cc"],
    data = [":hardware_node"],
    env = {"HARDWARE_NODE": "$(rlocationpath :hardware_node)"},
    tags = ["integration"],
    deps = [
        ":messages",
        ":node_test_support",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/introspection:registry",
        "//talOS/memory:shared_memory",
        "//talOS/protocol",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

# Run() on real time and loopback UDP: the integration tier, kept out of
# node_test's synthetic-time logic tests.
# Its bounds are ratios of counts and event-driven waits; the wall-clock
# bounds, host-qualified by StallMeter, live in run_timing_test with
# `exclusive`.
cc_test(
    name = "run_test",
    size = "medium",
    srcs = ["run_test.cc"],
    tags = ["integration"],
    deps = [
        ":messages",
        ":node_lib",
        ":node_test_support",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/process",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Run() wall-clock timing on real time and loopback UDP: isolated from
# run_test in the exclusive `perf` lane so parallel Bazel jobs do not starve
# its 1 ms StallMeter host-qualification probe (talOS/process/host_qualification.h).
cc_test(
    name = "run_timing_test",
    size = "medium",
    srcs = ["run_timing_test.cc"],
    tags = [
        "exclusive",
        "perf",
    ],
    deps = [
        ":node_lib",
        ":node_test_support",
        "//talOS/hardware:merge",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/process",
        "//talOS/process:host_qualification",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Clean shutdown neutral (REQ-SAFE-01, REQ-OPS-20) and hard 64-datagram/ms
# receive cap (REQ-RT-20), driven deterministically over loopback UDP without
# signals or wall-clock sleeps.
cc_test(
    name = "shutdown_budget_test",
    size = "small",
    srcs = ["shutdown_budget_test.cc"],
    tags = ["integration"],
    deps = [
        ":node_lib",
        ":node_test_support",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/hardware:codecs",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/process",
        "//talOS/protocol",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)
