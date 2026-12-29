load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

genrule(
    name = "test_message_fbs_srcs",
    srcs = ["test_message.fbs"],
    outs = ["test_message_generated.h"],
    cmd = "$(execpath //third_party:flatc) --gen-object-api --gen-compare " +
          "--no-includes --gen-mutable --reflect-names " +
          "--cpp-ptr-type flatbuffers::unique_ptr -c -o $(RULEDIR) $(SRCS)",
    tools = ["//third_party:flatc"],
    visibility = ["//visibility:private"],
)

cc_library(
    name = "test_message_fbs",
    hdrs = [":test_message_fbs_srcs"],
    features = ["-parse_headers"],
    deps = ["@flatbuffers//:runtime_cc"],
)

_TRANSPORT_VISIBILITY = [
    "//studio:__subpackages__",
    "//talOS:__subpackages__",
    "//tools:__pkg__",
]

# Whether a process recorded in shared memory (pid, start time and pid
# namespace) still runs: RTMS claims and the live registry's rows share this
# one check.
cc_library(
    name = "process_liveness",
    srcs = ["process_liveness.cc"],
    hdrs = ["process_liveness.h"],
    visibility = _TRANSPORT_VISIBILITY,
)

# The cross-process wake channel a publisher uses to wake a reader asleep on
# its topic (README.md "Wake channel").
cc_library(
    name = "wake",
    srcs = ["wake.cc"],
    hdrs = ["wake.h"],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    visibility = _TRANSPORT_VISIBILITY,
)

cc_library(
    name = "rtms",
    srcs = [
        "rtms.cc",
        "rtms_internal.h",
        "rtms_lifecycle.cc",
    ],
    hdrs = [
        "rtms.h",
        "rtms_layout.h",
    ],
    implementation_deps = [
        ":process_liveness",
        "//talOS/memory:lock_file",
    ],
    visibility = _TRANSPORT_VISIBILITY,
    deps = [
        ":wake",
        "//talOS/memory:shared_memory",
        "//talOS/schema:identity",
    ],
)

cc_test(
    name = "process_liveness_test",
    size = "small",
    srcs = ["process_liveness_test.cc"],
    deps = [
        ":process_liveness",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "wake_test",
    size = "small",
    srcs = ["wake_test.cc"],
    deps = [
        ":wake",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "rtms_layout_test",
    size = "small",
    srcs = ["rtms_layout_test.cc"],
    deps = [
        ":rtms",
        ":wake",
        "//talOS/memory:shared_memory",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

# The schema variants are //talOS/schema's same-size type change fixtures.
_VARIANTS = [
    "float_level",
    "int_level",
]

cc_test(
    name = "rtms_test",
    size = "small",
    srcs = ["test.cc"],
    data = ["//talOS/schema:variants/%s.bfbs" % v for v in _VARIANTS],
    env = {
        "TALOS_VARIANT_" + v.upper(): "$(rlocationpath //talOS/schema:variants/%s.bfbs)" % v
        for v in _VARIANTS
    },
    deps = [
        ":process_liveness",
        ":rtms",
        ":rtms_test_support",
        ":test_message_fbs",
        ":wake",
        "//talOS/schema:schema_hash",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_library(
    name = "rtms_test_support",
    testonly = True,
    hdrs = ["rtms_test_support.h"],
    deps = [
        ":rtms",
        ":test_message_fbs",
        "//talOS/schema:identity",
    ],
)

# Real-process and multi-thread RTMS cases (forked children for crashed-writer,
# dead-reader, process-identity, descriptor-limit, and 32-reader fan-out cases,
# plus the threaded wake race) (integration lane), kept
# out of fast-lane rtms_test.
cc_test(
    name = "rtms_process_test",
    size = "small",
    srcs = ["rtms_process_test.cc"],
    tags = ["integration"],
    deps = [
        ":process_liveness",
        ":rtms",
        ":rtms_test_support",
        ":test_message_fbs",
        ":wake",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

# One writer and four reader threads, each on its own mapping of one 16-slot
# DROP_NEWEST segment across 40 wraps (exercising cross-mapping BUFFER_FULL
# backpressure under 5 s steady_clock hang bounds) (integration lane),
# kept out of rtms_test.
cc_test(
    name = "rtms_multi_reader_test",
    size = "small",
    srcs = ["rtms_multi_reader_test.cc"],
    tags = ["integration"],
    deps = [
        ":rtms",
        ":rtms_test_support",
        ":test_message_fbs",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "ring_test_payload",
    testonly = True,
    hdrs = ["ring_test_payload.h"],
)

# Writer and reader threads on one mapping, so the thread sanitizer sees the
# ring's slot accesses as accesses to the same bytes.
cc_test(
    name = "ring_handoff_test",
    size = "small",
    srcs = ["ring_handoff_test.cc"],
    deps = [
        ":ring_test_payload",
        ":rtms",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "ring_registration_test_support",
    testonly = True,
    srcs = ["ring_registration_test_support.cc"],
    hdrs = ["ring_registration_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":ring_test_payload",
        ":rtms",
        "//talOS/memory:shared_memory",
        "//talOS/schema:identity",
        "@googletest//:gtest",
    ],
)

# Deterministic reader-registration boundary cases (<1 ms; fast lane).
cc_test(
    name = "ring_registration_test",
    size = "small",
    srcs = ["ring_registration_test.cc"],
    deps = [
        ":ring_registration_test_support",
        ":ring_test_payload",
        ":rtms",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest_main",
    ],
)

# Deterministic closing-segment reclamation and claimant handoff cases
# (<1 ms; fast lane).
cc_test(
    name = "ring_registration_reclaim_test",
    size = "small",
    srcs = ["ring_registration_reclaim_test.cc"],
    deps = [
        ":process_liveness",
        ":ring_registration_test_support",
        ":ring_test_payload",
        ":rtms",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest_main",
    ],
)

# Deterministic session-owner wait-bound, creation-lock, and outright-unlink
# safety cases (<1 ms; fast lane).
cc_test(
    name = "ring_registration_session_test",
    size = "small",
    srcs = ["ring_registration_session_test.cc"],
    deps = [
        ":process_liveness",
        ":ring_registration_test_support",
        ":rtms",
        "//talOS/memory:lock_file",
        "//talOS/memory:shared_memory",
        "@googletest//:gtest_main",
    ],
)

# Over 5 s on 4-vCPU Linux CI (5.1 s): runs three 4-thread busy-spin
# contention loops totaling 304k atomic-word slot writes; heavy lane.
cc_test(
    name = "ring_lap_test",
    size = "medium",
    srcs = ["ring_lap_test.cc"],
    tags = ["heavy"],
    deps = [
        ":ring_test_payload",
        ":rtms",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)
