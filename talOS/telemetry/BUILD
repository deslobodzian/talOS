load("@aspect_bazel_lib//lib:copy_to_bin.bzl", "copy_to_bin")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_messages")

package(default_visibility = ["//visibility:private"])

_FRAMEWORK_VISIBILITY = [
    "//studio:__subpackages__",
    "//talOS:__subpackages__",
    "//tools:__pkg__",
]

exports_files(
    ["telemetry.fbs"],
    visibility = ["//visibility:public"],
)

# The Studio feed contract: the telemetry frame FlatBuffers schema plus the
# slot-geometry wire header. Its only dependency is flatbuffers, so robot
# nodes produce telemetry and Studio consumes it without either depending on
# the other.
genrule(
    name = "schema_srcs",
    srcs = ["telemetry.fbs"],
    outs = ["telemetry_generated.h"],
    cmd = "$(execpath //third_party:flatc) --gen-object-api --gen-compare " +
          "--no-includes --gen-mutable --reflect-names " +
          "--cpp-ptr-type flatbuffers::unique_ptr -c -o $(RULEDIR) $(SRCS)",
    tools = ["//third_party:flatc"],
    visibility = ["//visibility:private"],
)

cc_library(
    name = "schema",
    hdrs = [":schema_srcs"],
    features = ["-parse_headers"],
    visibility = ["//visibility:public"],
    deps = ["@flatbuffers//:runtime_cc"],
)

# The slot geometry is a contract between the bridge and whatever produces
# telemetry, so producers outside the bridge package need it too.
cc_library(
    name = "wire",
    hdrs = ["wire.h"],
    visibility = ["//visibility:public"],
)

# How the dashboard layout and the Studio bridge write a JSON string.
cc_library(
    name = "json_string",
    hdrs = ["json_string.h"],
    visibility = ["//studio/bridge:__pkg__"],
)

# Page encoding: the producer, the Studio bridge and the mock build every
# TLM3 page through it.
cc_library(
    name = "frames",
    hdrs = ["frames.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":schema",
        ":wire",
        "@flatbuffers//:runtime_cc",
    ],
)

cc_test(
    name = "frames_test",
    size = "small",
    srcs = ["tests/frames_test.cc"],
    deps = [
        ":frames",
        ":schema",
        ":wire",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

# The golden telemetry stream's message: a field of every channel kind.
talos_messages(
    name = "golden_message",
    srcs = ["testdata/golden_message.fbs"],
    include_prefix = "telemetry_golden",
    visibility = ["//visibility:private"],
)

# The golden telemetry streams (testdata/golden/): stream.bin, dictionary
# pages, a keyframe and a change-only update over every channel kind, written
# by the channel model and frames.h; node_stream.bin, what the telemetry
# node's update() publishes over a scripted source. :golden_test regenerates
# and compares them, and //studio:telemetry_golden_test decodes them with
# Studio's TelemetryDecoder, so an encoding change on either side fails the
# other side's test (README.md, "Pages", says how to update them).
# copy_to_bin, not rules_js's js_library: talOS loads nothing from
# aspect_rules_js, a development dependency a dependent module does not get.
# The copies sit in the output tree, where //studio's js_test reads data.
copy_to_bin(
    name = "golden",
    srcs = glob(["testdata/golden/*"]),
    visibility = ["//studio:__pkg__"],
)

cc_test(
    name = "golden_test",
    size = "small",
    srcs = ["tests/golden_test.cc"],
    data = glob(["testdata/golden/*"]),
    env = {
        "TALOS_GOLDEN_NODE_STREAM": "$(rlocationpath testdata/golden/node_stream.bin)",
        "TALOS_GOLDEN_STREAM": "$(rlocationpath testdata/golden/stream.bin)",
    },
    deps = [
        ":channels",
        ":config_validation",
        ":frames",
        ":golden_message",
        ":schema",
        ":telemetry",
        "//talOS/configuration",
        "//talOS/events",
        "//talOS/introspection:describe",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:testing",
        "//talOS/schema:identity",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "wire_test",
    srcs = ["tests/wire_test.cc"],
    deps = [":wire"],
)

# The channel model: a topic's channels from its schema (names by field
# path, kinds, units, enum labels) and each one's value from a message's
# bytes, plus the Driver Station and target-envelope channels. The node
# builds its dictionary with it, and a reader of recorded messages names
# channels the same way.
cc_library(
    name = "channels",
    srcs = ["channels.cc"],
    hdrs = ["channels.h"],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":frames",
        ":schema",
        ":wire",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/introspection:names",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
        "//talOS/schema:unit_suffix",
        "@flatbuffers//:runtime_cc",
    ],
)

cc_test(
    name = "channels_test",
    size = "small",
    srcs = ["tests/channels_test.cc"],
    deps = [
        ":channels",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "config_validation",
    srcs = ["config_validation.cc"],
    hdrs = ["config_validation.h"],
    implementation_deps = [
        "//talOS/configuration",
        "@tomlplusplus//:toml++",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":channels",
        ":dashboard_layout",
        ":frames",
        ":schema",
        ":wire",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
    ],
)

cc_test(
    name = "config_validation_test",
    size = "small",
    srcs = ["tests/config_validation_test.cc"],
    deps = [
        ":config_validation",
        ":wire",
        "//talOS/configuration",
        "//talOS/events:events_core",
        "//talOS/introspection:describe",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "telemetry",
    srcs = ["node.cc"],
    hdrs = ["node.h"],
    implementation_deps = [
        ":config_validation",
        ":schema",
        "//talOS/configuration",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/node:access",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
        "@flatbuffers//:runtime_cc",
    ],
    visibility = _FRAMEWORK_VISIBILITY,
    deps = [
        ":channels",
        ":dashboard_layout",
        ":frames",
        ":wire",
        "//talOS/node",
    ],
)

# Test helper for robot/bench Sim tests to add the telemetry node without
# exposing talOS/telemetry/node.h or talOS/node/access.h.
cc_library(
    name = "testing",
    testonly = True,
    srcs = ["testing.cc"],
    hdrs = ["testing.h"],
    implementation_deps = [
        ":telemetry",
        "//talOS/node",
        "//talOS/node:testing",
    ],
    visibility = ["//visibility:public"],
)

talos_cc_node(
    name = "node",
    srcs = ["node_main.cc"],
    node_name = "telemetry",
    visibility = ["//visibility:public"],
    deps = [":telemetry"],
)

cc_library(
    name = "node_test_support",
    testonly = True,
    srcs = ["node_test_support.cc"],
    hdrs = ["node_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":frames",
        ":schema",
        ":telemetry",
        ":wire",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_messages",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:testing",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    deps = [
        ":channels",
        ":dashboard_layout",
        ":frames",
        ":node_test_support",
        ":schema",
        ":telemetry",
        ":wire",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/events",
        "//talOS/hardware:codecs",
        "//talOS/introspection:describe",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "//talOS/rtms",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "node_budget_test",
    size = "small",
    srcs = ["node_budget_test.cc"],
    deps = [
        ":channels",
        ":frames",
        ":node_test_support",
        ":schema",
        ":telemetry",
        ":wire",
        "//talOS/configuration",
        "//talOS/events",
        "//talOS/introspection:describe",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "//talOS/rtms",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "node_pose_test",
    size = "small",
    srcs = ["node_pose_test.cc"],
    deps = [
        ":node_test_support",
        ":telemetry",
        "//talOS/hardware:sim_messages",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "//talOS/schema:identity",
        "//talOS/schema:test_messages",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)

# The driver dashboard's layout ([studio] dashboard): parsed and validated
# without the telemetry dictionary, its channel list and worst-case feed
# bytes, and the JSON the Studio bridge serves as /drive/layout.json.
cc_library(
    name = "dashboard_layout",
    srcs = ["dashboard_layout.cc"],
    hdrs = ["dashboard_layout.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":json_string",
        ":wire",
        "//talOS/introspection:names",
        "@tomlplusplus//:toml++",
    ],
)

cc_test(
    name = "dashboard_layout_test",
    size = "small",
    srcs = ["tests/dashboard_layout_test.cc"],
    deps = [
        ":dashboard_layout",
        ":wire",
        "@googletest//:gtest_main",
    ],
)
