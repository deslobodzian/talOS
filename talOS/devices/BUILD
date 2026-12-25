load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

# Safe, non-privileged thunks behind target.h's templates.
cc_library(
    name = "target_detail",
    hdrs = ["target_detail.h"],
    visibility = ["//visibility:private"],
    deps = ["//talOS/schema:identity"],
)

# Private header target for devices.cc/target.cc's implementation_deps so
# talOS/devices/access.h never enters downstream robot-node compile sandboxes
# (AGENTS.md#hard-boundaries, REQ-SAFE-27).
cc_library(
    name = "access_hdr",
    hdrs = ["access.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":target_detail",
        "//talOS/events:events_core",
        "//talOS/hardware:codecs",
        "//talOS/schema:identity",
    ],
)

# Robot hardware for talos::Node: Motor, CANcoder, Gyro, digital/analog I/O,
# encoders and PWM through the bridge, attached as a Node extension, the
# Driver Station the bridge forwards, target lanes (Target, TargetLane,
# OperatorArming) resolved by that Driver Station's mode, and declarative
# reflection-backed actions (DynamicActions).
# Hardware wire/packet/access deps stay in implementation_deps so their
# headers are excluded from downstream robot-node compile sandboxes
# (AGENTS.md#hard-boundaries, REQ-SAFE-27).
cc_library(
    name = "devices",
    srcs = [
        "devices.cc",
        "devices_internal.h",
        "driver_station.cc",
        "dynamic_action.cc",
        "handles.cc",
        "target.cc",
        "tuning.cc",
    ],
    hdrs = [
        "devices.h",
        "driver_station.h",
        "dynamic_action.h",
        "handles.h",
        "target.h",
        "tuning.h",
    ],
    implementation_deps = [
        ":access_hdr",
        "//talOS/configuration",
        "//talOS/events:events_core",
        "//talOS/hardware:boot_history",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/msgs:tuning",
        "//talOS/node:access",
        "//talOS/schema:field_path",
        "//talOS/schema:schema_hash",
        "//talOS/schema:verify",
        "@flatbuffers//:runtime_cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":target_detail",
        "//talOS/driver_station",
        "//talOS/node",
        "//talOS/schema:identity",
        "//talOS/units",
    ],
)

# Privileged hardware-link plumbing (HardwareAccess, including note_live_target
# and device_id, and DriverStationAccess). Restricted to framework layers only
# so robot node code cannot include or link it.
cc_library(
    name = "access",
    hdrs = ["access.h"],
    visibility = [
        "//talOS/devices:__pkg__",
        "//talOS/mechanisms:__pkg__",
        "//talOS/node_api:__pkg__",
    ],
    deps = [
        ":devices",
        "//talOS/events:events_core",
        "//talOS/hardware:codecs",
        "//talOS/schema:identity",
    ],
)

# talos::testing::SimHardware: plays the bridge for a testing::Sim.
cc_library(
    name = "testing",
    testonly = True,
    srcs = [
        "testing.cc",
        "testing_backend.cc",
        "testing_gateway.cc",
        "testing_internal.h",
    ],
    hdrs = ["testing.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":access",
        ":devices",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:can_buses",
        "//talOS/hardware:clock_offset",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/introspection:names",
        "//talOS/node:testing",
        "//talOS/protocol",
    ],
)

cc_library(
    name = "testing_test_support",
    testonly = True,
    hdrs = ["testing_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":testing",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "testing_test",
    size = "small",
    srcs = ["testing_test.cc"],
    deps = [
        ":access",
        ":devices",
        ":target_test_message",
        ":testing",
        ":testing_test_support",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "testing_faults_and_restart_test",
    size = "small",
    srcs = ["testing_faults_and_restart_test.cc"],
    deps = [
        ":access",
        ":devices",
        ":target_test_message",
        ":testing",
        ":testing_test_support",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

# SimHardware against hardware::Gateway over SimBackend on generated
# follower groups (REQ-DEV-07, REQ-SAFE-22).
cc_test(
    name = "follower_differential_test",
    size = "small",
    srcs = ["follower_differential_test.cc"],
    deps = [
        ":access",
        ":testing",
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_backend",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

# SimHardware against hardware::Gateway over SimBackend on remote-CANcoder
# motion and request latency (REQ-DEV-07).
cc_test(
    name = "simhardware_differential_test",
    size = "small",
    srcs = ["simhardware_differential_test.cc"],
    deps = [
        ":access",
        ":testing",
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/hardware:sim_backend",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "devices_test_support",
    testonly = True,
    hdrs = ["devices_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":devices",
        ":testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "devices_test",
    size = "small",
    srcs = ["devices_test.cc"],
    deps = [
        ":devices",
        ":devices_test_support",
        ":testing",
        "//talOS/configuration",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "devices_motion_and_guards_test",
    size = "small",
    srcs = ["devices_motion_and_guards_test.cc"],
    deps = [
        ":access",
        ":devices",
        ":devices_test_support",
        ":testing",
        "//talOS/configuration",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "devices_link_and_ds_test",
    size = "small",
    srcs = ["devices_link_and_ds_test.cc"],
    deps = [
        ":devices",
        ":devices_test_support",
        ":testing",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/node",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "phoenix6_devices_test",
    size = "small",
    srcs = ["phoenix6_devices_test.cc"],
    deps = [
        ":devices",
        ":testing",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "driver_station_fms_test",
    size = "small",
    srcs = ["driver_station_fms_test.cc"],
    deps = [
        ":devices",
        ":testing",
        "//talOS/driver_station",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

talos_messages(
    name = "target_test_message",
    srcs = ["target_test_message.fbs"],
    include_prefix = "target_test",
    visibility = ["//visibility:private"],
)

cc_library(
    name = "target_test_support",
    testonly = True,
    hdrs = ["target_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":devices",
        ":target_test_message",
        ":testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "target_test",
    size = "small",
    srcs = ["target_test.cc"],
    deps = [
        ":devices",
        ":target_test_message",
        ":target_test_support",
        ":testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:access",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "target_spell_test",
    size = "small",
    srcs = ["target_spell_test.cc"],
    deps = [
        ":devices",
        ":target_test_message",
        ":target_test_support",
        ":testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "target_arming_and_gate_test",
    size = "small",
    srcs = ["target_arming_and_gate_test.cc"],
    deps = [
        ":devices",
        ":target_test_message",
        ":target_test_support",
        ":testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:access",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "dynamic_action_teleop_test",
    size = "small",
    srcs = ["dynamic_action_teleop_test.cc"],
    deps = [
        ":devices",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "dynamic_action_test_support",
    testonly = True,
    hdrs = ["dynamic_action_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":devices",
        "//talOS/driver_station",
        "//talOS/node",
    ],
)

cc_test(
    name = "dynamic_action_test",
    size = "small",
    srcs = ["dynamic_action_test.cc"],
    deps = [
        ":devices",
        ":dynamic_action_test_support",
        ":testing",
        "//talOS/driver_station",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/msgs:control",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "dynamic_action_runtime_test",
    size = "small",
    srcs = ["dynamic_action_runtime_test.cc"],
    deps = [
        ":devices",
        ":dynamic_action_test_support",
        ":testing",
        "//talOS/driver_station",
        "//talOS/msgs:control",
        "//talOS/msgs:geometry",
        "//talOS/node",
        "//talOS/node:access",
        "//talOS/node:testing",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "tuning_test",
    size = "small",
    srcs = ["tuning_test.cc"],
    deps = [
        ":devices",
        ":testing",
        "//talOS/msgs:tuning",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)
