load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# //tools:new_subsystem_test compares new_subsystem's copy of the subsystem
# file keys with the header's.
exports_files(
    ["config_parser.h"],
    visibility = ["//tools:__pkg__"],
)

# Lightweight `[field]` dimensions and keep-out geometry structs + pure
# geometry validators; zero external dependencies so //talOS/node and
# //talOS/geometry can consume FieldConfig without pulling TOML or hardware
# headers into compile sandboxes.
cc_library(
    name = "field_config",
    srcs = ["field_config.cc"],
    hdrs = ["field_config.h"],
    visibility = ["//visibility:public"],
)

# Standalone TOML parser for `[field] keepouts` geometry files (REQ-DEV-51).
cc_library(
    name = "field_keepouts",
    srcs = ["field_keepouts.cc"],
    hdrs = ["field_keepouts.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":field_config",
        "@tomlplusplus//:toml++",
    ],
)

# Zero-dependency Xbox symbolic button/axis lookup shared by config parsing
# and frc/driver controls.
cc_library(
    name = "xbox_symbols",
    hdrs = ["xbox_symbols.h"],
    visibility = ["//visibility:public"],
)

# Zero-dependency target-lane arbitration policy and teleop binding types.
cc_library(
    name = "target_policy",
    srcs = ["target_policy.cc"],
    hdrs = ["target_policy.h"],
    visibility = ["//visibility:public"],
)

# Zero-dependency `[studio]` table config struct.
cc_library(
    name = "studio_config",
    hdrs = ["studio_config.h"],
    visibility = ["//visibility:public"],
)

# Zero-dependency strict numeric CLI flag parsers (ports, bounded ints, u64).
cc_library(
    name = "cli_flags",
    srcs = ["cli_flags.cc"],
    hdrs = ["cli_flags.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "configuration",
    srcs = [
        "config_parser.cc",
        "config_parser_internal.h",
        "parse_field_mujoco.cc",
        "parse_hardware.cc",
        "parse_primitives.cc",
        "parse_simulation.cc",
        "parse_subsystems.cc",
    ],
    hdrs = [
        "config_parser.h",
        "config_toml.h",
        "simulation_config.h",
    ],
    implementation_deps = [
        "//talOS/driver_station",
        "//talOS/introspection:names",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":cli_flags",
        ":field_config",
        ":field_keepouts",
        ":studio_config",
        ":target_policy",
        ":xbox_symbols",
        "//talOS/hardware:config",
        "@tomlplusplus//:toml++",
    ],
)

cc_binary(
    name = "resolve",
    srcs = ["resolve.cc"],
    visibility = ["//visibility:public"],
    deps = [":configuration"],
)

# Config trees with the expected parse decision, nodes and read files. The
# parser (:test) and //tools:sync_manifest_test both run every case.
filegroup(
    name = "resolution_cases",
    srcs = glob(["testdata/**"]),
    visibility = ["//tools:__pkg__"],
)

cc_library(
    name = "config_test_support",
    testonly = True,
    hdrs = ["config_test_support.h"],
    deps = [
        ":configuration",
        "//talOS/hardware:codecs",
        "//talOS/process:test_support",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "test",
    size = "small",
    srcs = ["config_test.cc"],
    data = [":resolution_cases"],
    deps = [
        ":config_test_support",
        ":configuration",
        "//talOS/hardware:config",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "config_manifest_test",
    size = "small",
    srcs = ["config_manifest_test.cc"],
    deps = [
        ":config_test_support",
        ":configuration",
        "//talOS/hardware:config",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "config_simulation_test",
    size = "small",
    srcs = ["config_simulation_test.cc"],
    data = [":resolution_cases"],
    deps = [
        ":config_test_support",
        ":configuration",
        "//talOS/hardware:codecs",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "manipulator_config_test",
    size = "small",
    srcs = ["manipulator_config_test.cc"],
    deps = [
        ":config_test_support",
        ":configuration",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "config_fuzz_test",
    size = "small",
    srcs = ["config_fuzz_test.cc"],
    deps = [
        ":configuration",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/protocol:fuzz_corpus",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "teleop_config_test",
    size = "small",
    srcs = ["teleop_config_test.cc"],
    deps = [
        ":configuration",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "phoenix6_config_test",
    size = "small",
    srcs = ["phoenix6_config_test.cc"],
    deps = [
        ":configuration",
        "//talOS/hardware:config",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "studio_config_test",
    size = "small",
    srcs = ["studio_config_test.cc"],
    deps = [
        ":configuration",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "field_keepouts_test",
    size = "small",
    srcs = ["field_keepouts_test.cc"],
    deps = [
        ":config_test_support",
        ":configuration",
        ":field_config",
        ":field_keepouts",
        "@googletest//:gtest",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "leaf_headers_test",
    size = "small",
    srcs = ["leaf_headers_test.cc"],
    deps = [
        ":cli_flags",
        ":field_config",
        ":studio_config",
        ":target_policy",
        "@googletest//:gtest_main",
    ],
)
