load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

_FRAMEWORK_VISIBILITY = [
    "//studio:__subpackages__",
    "//talOS:__subpackages__",
    "//tools:__pkg__",
]

# Types shared by every loop: time, dispatch context, callbacks, the source
# manifest, the timer queue, the wake-arm stall guard, the recorder policy and
# the delivery policy.
# Header only, no OS calls.
cc_library(
    name = "events_core",
    hdrs = [
        "callback.h",
        "context.h",
        "delivery.h",
        "dispatch_observer.h",
        "manifest.h",
        "recorder.h",
        "scheduler.h",
        "stall_guard.h",
        "time.h",
    ],
    visibility = ["//visibility:public"],
    deps = ["//talOS/schema:identity"],
)

cc_test(
    name = "scheduler_test",
    size = "small",
    srcs = ["scheduler_test.cc"],
    deps = [
        ":events_core",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Dispatch log: on-disk format, the recorder that writes it, the reader that
# replays it.
cc_library(
    name = "events_log",
    srcs = [
        "log/block_codec.cc",
        "log/log_file_sink.cc",
        "log/log_files.cc",
        "log/log_reader.cc",
        "log/log_writer.cc",
        "log/log_writer_internal.h",
        "log/log_writer_thread.cc",
    ],
    hdrs = [
        "log/block_codec.h",
        "log/format.h",
        "log/gap_tracker.h",
        "log/log_file_sink.h",
        "log/log_reader.h",
        "log/log_writer.h",
    ],
    implementation_deps = [
        "@miniz",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":events_core",
        "//talOS/process",
        "//talOS/process:durable_sync",
    ],
)

# Tests only: a copy of a log with a stretch of records replaced by the GAP
# record the writer would write for them (log/gap_testing.h).
cc_library(
    name = "gap_testing",
    testonly = True,
    srcs = ["log/gap_testing.cc"],
    hdrs = ["log/gap_testing.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":events_core",
        ":events_log",
    ],
)

cc_library(
    name = "log_test_support",
    testonly = True,
    hdrs = ["log/log_test_support.h"],
    deps = [
        ":events_core",
        ":events_log",
        "//talOS/schema:identity",
        "@googletest//:gtest",
    ],
)

cc_library(
    name = "log_fixture_test_support",
    testonly = True,
    srcs = ["log/log_fixture_test_support.cc"],
    hdrs = ["log/log_fixture_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":events_core",
        ":events_log",
        ":log_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "block_codec_test",
    size = "small",
    srcs = ["log/block_codec_test.cc"],
    deps = [
        ":events_core",
        ":events_log",
        ":log_fixture_test_support",
        ":log_test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "log_test",
    size = "small",
    srcs = ["log/log_test.cc"],
    deps = [
        ":events_core",
        ":events_log",
        ":log_fixture_test_support",
        ":log_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "log_writer_test",
    size = "small",
    srcs = ["log/log_writer_test.cc"],
    deps = [
        ":events_core",
        ":events_log",
        ":gap_testing",
        ":log_fixture_test_support",
        ":log_test_support",
        "//talOS/process",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "log_capture_test",
    size = "small",
    srcs = ["log/log_capture_test.cc"],
    deps = [
        ":events_core",
        ":events_log",
        ":log_fixture_test_support",
        ":log_test_support",
        "//talOS/process:durable_sync",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# The log's cases that depend on the background writer's write_interval and
# sync_interval, or on a write completing, on a clock the test drives
# (ManualLogClock): the fast lane.
cc_test(
    name = "log_writer_clock_test",
    size = "small",
    srcs = ["log/log_writer_clock_test.cc"],
    deps = [
        ":events_log",
        ":log_test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# The log's cases that need the real clock: the writer's semaphore timing out
# on the steady clock, and an idle writer's context switches over a real
# window (integration lane), kept out of log_test.
cc_test(
    name = "log_real_clock_test",
    size = "small",
    srcs = ["log/log_real_clock_test.cc"],
    tags = ["integration"],
    deps = [
        ":events_log",
        ":log_test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "log_fuzz_test",
    size = "small",
    srcs = ["log/log_fuzz_test.cc"],
    deps = [
        ":events_core",
        ":events_log",
        ":session_manifest",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Perf lane (fork, SIGKILL, 10 ms write-interval + scheduling delay): its own
# exclusive target with StallMeter host qualification so parallel Bazel jobs
# do not starve the background writer or the 1 ms host-qualification probe
# talOS/process/host_qualification.h.
cc_test(
    name = "log_kill_test",
    size = "small",
    srcs = ["log/log_kill_test.cc"],
    tags = [
        "exclusive",
        "perf",
    ],
    deps = [
        ":events_log",
        "//talOS/process:host_qualification",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Platform readiness backend. kqueue on macOS, epoll_pwait2 on Linux, Win32
# WaitForMultipleObjects + WSAPoll on Windows; the concrete type is picked at
# compile time so there is no virtual dispatch.
cc_library(
    name = "events_os",
    srcs = select({
        "@platforms//os:macos": ["os/kqueue_poller.cc"],
        "@platforms//os:linux": ["os/epoll_poller.cc"],
        "@platforms//os:windows": ["os/win32_poller.cc"],
    }),
    hdrs = select({
        "@platforms//os:macos": ["os/kqueue_poller.h"],
        "@platforms//os:linux": ["os/epoll_poller.h"],
        "@platforms//os:windows": ["os/win32_poller.h"],
    }) + [
        "os/poller.h",
        "wake_channel_wait.h",
    ],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":events_core",
        "//talOS/rtms:wake",
    ],
)

# The kernel's timers and wakes on the real clock across threads: the
# integration tier.
cc_test(
    name = "poller_test",
    size = "small",
    srcs = ["os/poller_test.cc"],
    tags = ["integration"],
    deps = [
        ":events_os",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Loop messages carry a schema descriptor, so the test messages come from
# talos_messages like every node's.
talos_messages(
    name = "events_test_message",
    srcs = ["events_test_message.fbs"],
    include_prefix = "events_test",
    visibility = ["//visibility:private"],
)

# The loops themselves.
cc_library(
    name = "events",
    srcs = [
        "event_loop_base.cc",
        "realtime_event_loop.cc",
        "replay_event_loop.cc",
        "simulated_event_loop.cc",
    ],
    hdrs = [
        "event_loop_base.h",
        "handles.h",
        "realtime_event_loop.h",
        "replay_event_loop.h",
        "simulated_event_loop.h",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":events_core",
        ":events_log",
        ":events_os",
        "//talOS/ipc:concepts",
        "//talOS/rtms",
        "//talOS/rtms:wake",
    ],
)

# Drives a program that was not in a recorded session from that session's
# logged topics, on a simulated loop (input_replay.h).
cc_library(
    name = "input_replay",
    srcs = [
        "input_replay.cc",
        "input_replay_analysis.cc",
        "input_replay_driver.cc",
        "input_replay_internal.h",
        "input_replay_load.cc",
    ],
    hdrs = ["input_replay.h"],
    implementation_deps = [
        ":events_log",
        ":session_manifest",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":events",
        ":events_core",
        "//talOS/schema:identity",
    ],
)

# The session manifest's reader and its key names, which the launcher's
# writer uses too (session_manifest.h).
cc_library(
    name = "session_manifest",
    srcs = ["session_manifest.cc"],
    hdrs = ["session_manifest.h"],
    implementation_deps = ["@nlohmann_json//:json"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "input_replay_test_support",
    testonly = True,
    srcs = ["input_replay_test_support.cc"],
    hdrs = ["input_replay_test_support.h"],
    deps = [
        ":events",
        ":events_core",
        ":events_log",
        ":events_test_message",
        ":gap_testing",
        ":input_replay",
        ":test_robot",
        "//talOS/process:test_support",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "input_replay_test",
    size = "small",
    srcs = ["input_replay_test.cc"],
    deps = [
        ":events",
        ":events_core",
        ":events_log",
        ":events_test_message",
        ":gap_testing",
        ":input_replay",
        ":input_replay_test_support",
        ":session_manifest",
        "//talOS/process:test_support",
        "//talOS/schema:identity",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "input_replay_gaps_test",
    size = "small",
    srcs = ["input_replay_gaps_test.cc"],
    deps = [
        ":events",
        ":events_core",
        ":events_log",
        ":events_test_message",
        ":input_replay",
        ":input_replay_test_support",
        ":test_robot",
        "//talOS/process:test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "input_replay_rotation_test",
    size = "small",
    srcs = ["input_replay_rotation_test.cc"],
    deps = [
        ":events",
        ":events_core",
        ":events_log",
        ":events_test_message",
        ":gap_testing",
        ":input_replay",
        ":input_replay_test_support",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "input_replay_drain_test",
    size = "small",
    srcs = ["input_replay_drain_test.cc"],
    deps = [
        ":events",
        ":events_core",
        ":events_log",
        ":events_test_message",
        ":input_replay",
        ":input_replay_test_support",
        "//talOS/process:test_support",
        "//talOS/schema:identity",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# A tiny robot built on the loop API, shared by the determinism tests.
cc_library(
    name = "test_robot",
    testonly = True,
    hdrs = ["test_robot.h"],
    deps = [
        ":events",
        ":events_test_message",
    ],
)

cc_test(
    name = "simulated_event_loop_test",
    size = "small",
    srcs = ["simulated_event_loop_test.cc"],
    deps = [
        ":events",
        ":events_test_message",
        ":input_replay",
        ":test_robot",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "replay_test",
    size = "small",
    srcs = ["replay_test.cc"],
    deps = [
        ":events",
        ":events_test_message",
        ":gap_testing",
        ":test_robot",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "realtime_event_loop_test_support",
    testonly = True,
    hdrs = ["realtime_event_loop_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":events",
        ":events_core",
        ":events_test_message",
        ":test_robot",
        "//talOS/rtms",
        "//talOS/schema:identity",
    ],
)

# The realtime loop on the real clock, its threads and its wakes: the
# integration tier.
cc_test(
    name = "realtime_event_loop_test",
    size = "small",
    srcs = ["realtime_event_loop_test.cc"],
    tags = ["integration"],
    deps = [
        ":events",
        ":events_log",
        ":events_test_message",
        ":realtime_event_loop_test_support",
        ":test_robot",
        "//talOS/ipc",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# Delivery policy (POLL, BEFORE_TIMERS, ON_PUBLISH), wake-channel, backstop,
# and flood-draining behavior on the real clock: the integration tier
# integration tier.
cc_test(
    name = "realtime_event_loop_delivery_test",
    size = "small",
    srcs = ["realtime_event_loop_delivery_test.cc"],
    tags = ["integration"],
    deps = [
        ":events",
        ":events_test_message",
        ":realtime_event_loop_test_support",
        ":test_robot",
        "//talOS/ipc",
        "//talOS/rtms",
        "//talOS/rtms:wake",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)
