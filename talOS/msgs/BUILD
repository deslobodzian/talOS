load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_messages")

package(default_visibility = ["//visibility:public"])

# Shared geometry and control message contracts (ROS *_msgs style), so
# subsystems, target producers, odometry, and operator interfaces can
# interoperate without depending on each other's packages or repos.
talos_messages(
    name = "geometry",
    srcs = ["geometry.fbs"],
    include_prefix = "geometry",
)

talos_messages(
    name = "control",
    srcs = ["control.fbs"],
    include_prefix = "control",
)

talos_messages(
    name = "tuning",
    srcs = ["tuning.fbs"],
    include_prefix = "tuning",
    topics = {
        "motor_command": "/talos/command/tuning",
        "motor_status": "/talos/status/tuning",
        "param_command": "/talos/command/param",
    },
)

talos_messages(
    name = "world",
    srcs = ["world.fbs"],
    include_prefix = "world",
)

# Compile-time checks: building and running this test verifies every shared
# message's sizeof/alignof and talos::Message contract (layout_asserts.cc).
cc_test(
    name = "layout_asserts_test",
    size = "small",
    srcs = ["layout_asserts.cc"],
    deps = [
        ":control",
        ":geometry",
        ":tuning",
        ":world",
        "//talOS/node",
    ],
)

py_test(
    name = "world_python_test",
    size = "small",
    srcs = ["world_python_test.py"],
    legacy_create_init = False,
    # ctypes loads libtalos_node.so without sanitizer runtime instrumentation.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":world_py",
        "//talOS/python:testing",
    ],
)
