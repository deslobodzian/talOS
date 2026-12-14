load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_cc_shared_node")

package(default_visibility = ["//visibility:private"])

cc_library(
    name = "deadband",
    hdrs = ["deadband.h"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "teleop",
    srcs = ["node.cc"],
    hdrs = ["node.h"],
    implementation_deps = [
        ":deadband",
        "//talOS/configuration",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/introspection:describe",
        "//talOS/introspection:names",
        "//talOS/node:access",
        "//talOS/schema:field_path",
        "//talOS/schema:identity",
        "//talOS/schema:schema_hash",
        "//talOS/teleop/messages",
        "@flatbuffers//:runtime_cc",
    ],
    # Keep cc_library from generating talOS/teleop/libteleop.so, which collides
    # with talos_cc_shared_node(name = "libteleop.so") in this package.
    linkstatic = True,
    visibility = [
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = ["//talOS/node"],
)

# Test helper for robot/bench Sim tests to add the declarative teleop node
# without exposing talOS/teleop/node.h or talOS/node/access.h.
cc_library(
    name = "testing",
    testonly = True,
    srcs = ["testing.cc"],
    hdrs = ["testing.h"],
    implementation_deps = [
        ":teleop",
        "//talOS/node",
        "//talOS/node:testing",
    ],
    visibility = ["//visibility:public"],
)

talos_cc_node(
    name = "node",
    srcs = ["node_main.cc"],
    node_name = "teleop",
    visibility = ["//visibility:public"],
    deps = [":teleop"],
)

talos_cc_shared_node(
    name = "libteleop.so",
    srcs = ["teleop_abi.cc"],
    visibility = ["//talOS:__subpackages__"],
    deps = [":teleop"],
)

py_test(
    name = "python_test",
    size = "small",
    srcs = ["teleop_test.py"],
    legacy_create_init = False,
    main = "teleop_test.py",
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        "//talOS/msgs:control_py",
        "//talOS/python:teleop",
        "//talOS/python:testing",
        "//talOS/teleop/messages:messages_py",
    ],
)

cc_test(
    name = "deadband_test",
    size = "small",
    srcs = ["deadband_test.cc"],
    deps = [
        ":deadband",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "node_test_support",
    testonly = True,
    srcs = ["node_test_support.cc"],
    hdrs = ["node_test_support.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":teleop",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:testing",
        "//talOS/teleop/messages",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.cc"],
    deps = [
        ":node_test_support",
        ":teleop",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "//talOS/schema:field_path",
        "//talOS/schema:test_messages",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "node_arming_status_test",
    size = "small",
    srcs = ["node_arming_status_test.cc"],
    deps = [
        ":node_test_support",
        ":teleop",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/teleop/messages",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "teleop_bindings_test",
    size = "small",
    srcs = ["teleop_bindings_test.cc"],
    deps = [
        ":teleop",
        "//talOS/devices",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/teleop/messages",
        "@googletest//:gtest_main",
    ],
)
