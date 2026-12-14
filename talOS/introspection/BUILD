load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_library", "py_test")

package(default_visibility = ["//visibility:private"])

exports_files(
    ["names.h"],
    visibility = ["//tools:__pkg__"],
)

_FRAMEWORK_VISIBILITY = [
    "//studio:__subpackages__",
    "//talOS:__subpackages__",
    "//tools:__pkg__",
]

# The naming protocol, as code: the topic grammar, the closed role vocabulary
# and the graph-level checks. Pins kMaxTopicReaders to RTMS's MAX_READERS in
# names_test.cc so :names stays independent of //talOS/rtms, and reads each
# writer's message schema for the alert-field grammar (names.cc).
cc_library(
    name = "names",
    srcs = [
        "names.cc",
        "names_internal.h",
        "names_lint.cc",
    ],
    hdrs = ["names.h"],
    implementation_deps = [
        "//talOS/schema:identity",
        "//talOS/schema:verify",
        "@flatbuffers//:runtime_cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/events:events_core",
    ],
)

# Advisory hardware-config lint (CAN bus load, sensor velocity limits), run by
# the launcher beside LintGraph. Separate from :names so talOS/node never
# reaches talOS/hardware through talOS/introspection.
cc_library(
    name = "hardware_lint",
    hdrs = ["hardware_lint.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":names",
        "//talOS/hardware:config",
    ],
)

# What a node's shape is before it runs: `--describe` writes it, the launcher
# reads it.
cc_library(
    name = "describe",
    srcs = ["describe.cc"],
    hdrs = ["describe.h"],
    implementation_deps = ["@nlohmann_json//:json"],
    visibility = ["//visibility:public"],
    deps = [
        ":names",
        "//talOS/events:events_core",
    ],
)

# The live endpoint check's key and comparison: the launcher's EndpointMismatch
# and the tests holding a binary's registry row to its --describe share it.
cc_library(
    name = "endpoint_key",
    hdrs = ["endpoint_key.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":names",
        "//talOS/events:events_core",
    ],
)

# The live registry: what is running, and which topics each node publishes and
# subscribes to. Depends only on the manifest types, so a reader (Studio's
# bridge, a command-line tool) does not pull in an event loop.
cc_library(
    name = "registry",
    srcs = [
        "registry.cc",
        "registry_reader.cc",
    ],
    hdrs = ["registry.h"],
    implementation_deps = [
        ":lock_file",
        "//talOS/memory:shared_memory",
        "//talOS/rtms:process_liveness",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":names",
        "//talOS/events:events_core",
        "//talOS/process:realtime_outcome",
    ],
)

# Lock files beside a shared-memory namespace, for the registry's writer lock
# and the launcher's one-session-per-namespace lock: //talOS/memory:lock_file's
# helpers under talos::introspect.
cc_library(
    name = "lock_file",
    hdrs = ["lock_file.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = ["//talOS/memory:lock_file"],
)

# Python twin of introspect::LockDirectory and LockFilePath (lock_file.h),
# for tools that hold or clean up a session's lock files.
py_library(
    name = "lock_file_py",
    srcs = ["lock_file.py"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/memory:shm_name"],
)

cc_binary(
    name = "lock_file_probe",
    testonly = True,
    srcs = ["testdata/lock_file_probe.cc"],
    deps = [
        ":lock_file",
        "//talOS/memory:shared_memory",
    ],
)

py_test(
    name = "lock_file_test",
    size = "small",
    srcs = ["lock_file_test.py"],
    data = [":lock_file_probe"],
    legacy_create_init = False,
    deps = [
        ":lock_file_py",
        "@rules_python//python/runfiles",
    ],
)

# Publishes a running loop into the registry. Separate target because a reader
# never needs it.
cc_library(
    name = "reporter",
    srcs = ["reporter.cc"],
    hdrs = ["reporter.h"],
    implementation_deps = [
        "//talOS/memory:residency",
        "//talOS/process",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":describe",
        ":registry",
        "//talOS/events:events_core",
        "//talOS/process:realtime_outcome",
    ],
)

cc_library(
    name = "names_test_support",
    testonly = True,
    hdrs = ["names_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":names",
        "//talOS/events:events_core",
    ],
)

cc_test(
    name = "names_test",
    size = "small",
    srcs = ["names_test.cc"],
    deps = [
        ":hardware_lint",
        ":names",
        ":names_test_support",
        "//talOS/hardware:codecs",
        "//talOS/rtms",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "names_lint_test",
    size = "small",
    srcs = ["names_lint_test.cc"],
    deps = [
        ":names",
        ":names_test_support",
        "//talOS/events:events_core",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "names_policy_test",
    size = "small",
    srcs = ["names_policy_test.cc"],
    deps = [
        ":names",
        ":names_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "describe_test",
    size = "small",
    srcs = ["describe_test.cc"],
    deps = [
        ":describe",
        "//talOS/events",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "registry_test_support",
    testonly = True,
    hdrs = ["registry_test_support.h"],
    deps = [
        ":registry",
        "//talOS/events:events_core",
        "//talOS/schema:identity",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "registry_test",
    size = "small",
    srcs = ["registry_test.cc"],
    deps = [
        ":describe",
        ":lock_file",
        ":names",
        ":registry",
        ":registry_test_support",
        "//talOS/events",
        "//talOS/events:events_core",
        "//talOS/memory:shared_memory",
        "//talOS/process",
        "@googletest//:gtest_main",
    ],
)

# The reporter on its own thread in real time (its construction heartbeat,
# refresh cadence, stop(), what a sample copies into the row, its priority),
# under a running RealtimeEventLoop: the integration lane (docs/TESTING.md
# §2), kept out of registry_test.
cc_test(
    name = "registry_real_clock_test",
    size = "small",
    srcs = ["registry_real_clock_test.cc"],
    tags = ["integration"],
    deps = [
        ":names",
        ":registry",
        ":registry_test_support",
        ":reporter",
        "//talOS/events",
        "//talOS/events:events_log",
        "//talOS/process",
        "@googletest//:gtest_main",
    ],
)

# The registry across processes (fork, signals, a pid namespace, a child's
# realtime loop): the integration lane (docs/TESTING.md §2), kept out of
# registry_test.
cc_test(
    name = "registry_process_test",
    size = "small",
    srcs = ["registry_process_test.cc"],
    tags = ["integration"],
    deps = [
        ":lock_file",
        ":registry",
        ":registry_test_support",
        ":reporter",
        "//talOS/events",
        "//talOS/rtms",
        "//talOS/rtms:wake",
        "@googletest//:gtest_main",
    ],
)
