load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_shared_library.bzl", "cc_shared_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_cc_shared_node")

package(default_visibility = ["//visibility:private"])

exports_files(
    ["node_api.cc"],
    visibility = ["//talOS/python:__pkg__"],
)

_NODE_API_HDRS = [
    "node_api.h",
    "node_api_core.h",
    "node_api_devices.h",
    "node_api_mechanisms.h",
    "node_api_testing.h",
]

# Read by //talOS/python:api_parity_test and //tools:check_layers (standalone
# robot C ABI symbol scan).
exports_files(
    _NODE_API_HDRS,
    visibility = [
        "//talOS/python:__pkg__",
        "//tools:__pkg__",
    ],
)

filegroup(
    name = "abi_headers",
    srcs = _NODE_API_HDRS,
    visibility = [
        "//talOS/python:__pkg__",
        "//tools:__pkg__",
    ],
)

cc_library(
    name = "internal",
    hdrs = ["internal.h"],
    visibility = ["//visibility:private"],
    deps = [
        ":node_api_h",
        "//talOS/node",
        "//talOS/schema:identity",
    ],
)

cc_library(
    name = "node_api_h",
    hdrs = _NODE_API_HDRS,
    visibility = ["//visibility:private"],
)

# C ABI over talos::Node, the devices layer and talOS/mechanisms, for nodes
# written in other languages (//talOS/python:talos).
cc_library(
    name = "node_api",
    srcs = [
        "devices_api.cc",
        "driver_station_api.cc",
        "dynamic_actions_api.cc",
        "mechanisms_api.cc",
        "node_api.cc",
        "target_api.cc",
    ],
    hdrs = _NODE_API_HDRS,
    implementation_deps = [
        "@nlohmann_json//:json",
    ],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":internal",
        "//talOS/devices",
        "//talOS/devices:access",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/mechanisms",
        "//talOS/msgs:control",
        "//talOS/node",
        "//talOS/node:access",
    ],
    # Every exported symbol must reach the shared objects below, even though
    # nothing in them references them.
    alwayslink = True,
)

# The Sim / SimHardware section of node_api.h.
cc_library(
    name = "node_api_testing",
    testonly = True,
    srcs = ["node_api_testing.cc"],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":internal",
        ":node_api",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/hardware:codecs",
        "//talOS/node:testing",
    ],
    alwayslink = True,
)

# Loaded via ctypes by the `talos` Python package: the process's one copy of
# the framework. Every C++ library hosted in the same process (the testing
# library below, talos_cc_shared_node) links it dynamically instead of
# carrying its own node, devices and transport code; the exports_filter
# claims the closure it links, so such a library cannot link any of it again.
#
# A library in `deps` is linked whole; the rest of the closure only as far as
# node_api reaches into it. So `deps` lists every framework library with
# sources in that closure: a hosted node may call any of their functions
# (Gateway::Reconfigure, say) that node_api never does. A library missing
# here fails the hosted library's link (an undefined symbol), not its load.
# The third-party closure is header-only except @tomlplusplus//:toml++
# (compiled once with TOML_HEADER_ONLY=0), linked whole below so any hosted
# library using TOML symbols resolves them from this image.
#
# The soname (Linux; macOS sets the install name @rpath/libtalos_node.so
# already) is how the loader matches a hosted library's DT_NEEDED to the image
# Python loaded by path. talos_bundle copies the runfiles, so the library's
# runfiles path and its _solib path become two files; without a soname a
# hosted library would load the second one, a second framework.
cc_shared_library(
    name = "libtalos_node.so",
    exports_filter = [
        "//talOS:__subpackages__",
        "@flatbuffers//:__subpackages__",
        "@miniz//:__subpackages__",
        "@tomlplusplus//:__subpackages__",
    ],
    features = ["set_soname"],
    shared_lib_name = "libtalos_node.so",
    visibility = ["//visibility:public"],
    deps = [
        ":node_api",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/events:events_log",
        "//talOS/events:events_os",
        "//talOS/events:input_replay",
        "//talOS/hardware:codecs",
        "//talOS/hardware:config",
        "//talOS/hardware:merge",
        "//talOS/mechanisms",
        "//talOS/memory:residency",
        "//talOS/node",
        "//talOS/process",
        "//talOS/protocol",
        "//talOS/rtms",
        "//talOS/rtms:process_liveness",
        "//talOS/schema:field_path",
        "//talOS/schema:schema_hash",
        "@miniz",
        "@tomlplusplus//:toml++",
    ],
)

cc_shared_library(
    name = "libtalos_node_testing.so",
    testonly = True,
    dynamic_deps = [":libtalos_node.so"],
    features = ["set_soname"],
    shared_lib_name = "libtalos_node_testing.so",
    visibility = ["//talOS:__subpackages__"],
    deps = [":node_api_testing"],
)

cc_test(
    name = "node_config_api_test",
    size = "small",
    srcs = ["node_config_api_test.cc"],
    deps = [
        ":node_api_testing",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "node_api_test_support",
    testonly = True,
    hdrs = ["node_api_test_support.h"],
    deps = [
        ":node_api_testing",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "node_api_test",
    size = "small",
    srcs = ["node_api_test.cc"],
    deps = [
        ":node_api_test_support",
        ":node_api_testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "devices_api_test",
    size = "small",
    srcs = ["devices_api_test.cc"],
    deps = [
        ":node_api_test_support",
        ":node_api_testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "mechanisms_and_actions_api_test",
    size = "small",
    srcs = ["mechanisms_and_actions_api_test.cc"],
    deps = [
        ":node_api_test_support",
        ":node_api_testing",
        "//talOS/msgs:control",
        "//talOS/schema:identity",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "phoenix6_api_test",
    size = "small",
    srcs = ["phoenix6_api_test.cc"],
    deps = [
        ":node_api_testing",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "fms_api_test",
    size = "small",
    srcs = ["fms_api_test.cc"],
    deps = [
        ":node_api_testing",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "tuning_api_test",
    size = "small",
    srcs = ["tuning_api_test.cc"],
    deps = [
        ":node_api_testing",
        "//talOS/devices",
        "//talOS/msgs:tuning",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
    ],
)

# A C ABI node's steady-state update() allocates nothing (REQ-RT-06).
cc_test(
    name = "allocation_test",
    size = "small",
    srcs = ["allocation_test.cc"],
    deps = [
        ":node_api_testing",
        "//talOS/msgs:control",
        "//talOS/node:allocation_probe",
        "//talOS/schema:descriptor",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "safety_abi_test",
    size = "small",
    srcs = ["safety_abi_test.cc"],
    deps = [
        ":node_api_testing",
        "//talOS/hardware:codecs",
        "//talOS/node",
        "@googletest//:gtest_main",
    ],
)

# An exported C++ node for cpp_node_test.
talos_cc_shared_node(
    name = "libframework_probe.so",
    testonly = True,
    srcs = ["testdata/framework_probe.cc"],
    deps = [
        "//talOS/devices",
        "//talOS/hardware:codecs",
        "//talOS/node:access",
        "//talOS/python:test_messages",
    ],
)

# Exported C++ twin nodes for //talOS/python:differential_parity_test (lives in
# talOS/node_api so talOS/python reaches talOS only through talOS/node_api).
talos_cc_shared_node(
    name = "libdifferential_parity_nodes.so",
    testonly = True,
    srcs = ["testdata/differential_parity_nodes.cc"],
    visibility = ["//talOS/python:__pkg__"],
    deps = [
        "//talOS/devices",
        "//talOS/mechanisms",
        "//talOS/msgs:control",
        "//talOS/msgs:geometry",
        "//talOS/python:test_messages",
    ],
)

# talos.cpp_node hosts a talos_cc_shared_node library on the process's one
# libtalos_node: the library's node, devices and hardware calls land in that
# image, both under talos.testing and with TALOS_NODE_LIB naming a copy of
# libtalos_node.so (a bundle's lib/).
py_test(
    name = "cpp_node_test",
    size = "small",
    srcs = ["cpp_node_test.py"],
    data = [
        ":libframework_probe.so",
        ":libtalos_node.so",
    ],
    env = {
        "TALOS_FRAMEWORK_LIB": "$(rlocationpath :libtalos_node.so)",
        "TALOS_PROBE_LIB": "$(rlocationpath :libframework_probe.so)",
    },
    legacy_create_init = False,
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        "//talOS/python:test_messages_py",
        "//talOS/python:testing",
        "@rules_python//python/runfiles",
    ],
)
