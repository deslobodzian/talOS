load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

config_setting(
    name = "is_systemcore",
    constraint_values = ["//talOS/build/toolchains/systemcore:systemcore"],
)

cc_library(
    name = "ds_adapter",
    srcs = ["ds_adapter.cc"],
    hdrs = ["ds_adapter.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        "//talOS/driver_station",
        "//talOS/hardware:config",
    ],
)

cc_library(
    name = "hal_interface",
    hdrs = ["hal_interface.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":ds_adapter",
        "//talOS/hardware:codecs",
    ],
)

cc_library(
    name = "can_budget",
    hdrs = [
        "can_budget.h",
        "voltage_duty_cap.h",
    ],
    visibility = ["//talOS/systemcore:__pkg__"],
    deps = [
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
    ],
)

cc_library(
    name = "can_fd_setup",
    hdrs = ["can_fd_setup.h"],
    visibility = ["//talOS/systemcore:__pkg__"],
)

cc_library(
    name = "can_bus_status",
    hdrs = ["can_bus_status.h"],
    visibility = ["//talOS/systemcore:__pkg__"],
    deps = [
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
    ],
)

cc_library(
    name = "hal_backend",
    srcs = select({
        ":is_systemcore": [
            "phoenix_backend.cc",
            "phoenix_backend.h",
            "phoenix_can_fd.h",
            "phoenix_config.h",
            "phoenix_controls.h",
            "systemcore_hal_backend.cc",
        ],
        "//conditions:default": ["host_stub_backend.cc"],
    }),
    visibility = ["//talOS/systemcore:__pkg__"],
    deps = [
        ":can_budget",
        ":can_bus_status",
        ":can_fd_setup",
        ":ds_adapter",
        ":hal_interface",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
    ] + select({
        ":is_systemcore": [
            "//talOS/driver_station",
            "@systemcore_sdk//:hal",
            "@systemcore_sdk//:mrclib",
            "@systemcore_sdk//:phoenix6_tools",
            "@systemcore_sdk//:phoenix6_wpi",
        ],
        "//conditions:default": [],
    }),
)

cc_library(
    name = "node_lib",
    srcs = [
        "node.cc",
        "node_cli.cc",
    ],
    hdrs = ["node.h"],
    implementation_deps = [
        ":hal_backend",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/hardware:can_buses",
        "//talOS/hardware:codecs",
        "//talOS/hardware:merge",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/memory:residency",
        "//talOS/process",
        "//talOS/protocol:frame",
    ],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":ds_adapter",
        ":hal_interface",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/introspection:describe",
    ],
)

cc_binary(
    name = "hardware_node",
    srcs = ["main.cc"],
    linkopts = select({
        ":is_systemcore": ["-Wl,-rpath,$$ORIGIN/../lib"],
        "//conditions:default": [],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":node_lib",
    ],
)

alias(
    name = "systemcore_node",
    actual = ":hardware_node",
    visibility = ["//visibility:public"],
)

cc_test(
    name = "can_budget_test",
    size = "small",
    srcs = ["can_budget_test.cc"],
    deps = [
        ":can_budget",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "can_fd_setup_test",
    size = "small",
    srcs = ["can_fd_setup_test.cc"],
    deps = [
        ":can_fd_setup",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "can_bus_status_test",
    size = "small",
    srcs = ["can_bus_status_test.cc"],
    deps = [
        ":can_bus_status",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "ds_adapter_test",
    size = "small",
    srcs = ["ds_adapter_test.cc"],
    deps = [
        ":ds_adapter",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    deps = [
        ":ds_adapter",
        ":hal_interface",
        ":node_lib",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/hardware:bridge_messages",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "@googletest//:gtest_main",
    ],
)
