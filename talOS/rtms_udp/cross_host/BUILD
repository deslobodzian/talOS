load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_cc_node")

package(default_visibility = ["//talOS/rtms_udp:__subpackages__"])

talos_cc_node(
    name = "synthetic_peer_node",
    testonly = True,
    srcs = ["synthetic_peer_node.cc"],
    node_name = "synthetic_peer_node",
    deps = [
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
    ],
)

py_test(
    name = "soak_test",
    size = "medium",
    srcs = ["soak_test.py"],
    data = [
        ":synthetic_peer_node",
        "//talOS/bridge:hardware_node",
        "//talOS/launcher:launcher",
        "//talOS/launcher:log_dump",
        "//talOS/rtms_udp:rtms_udp_node",
        "//talOS/simulation:sim_gateway",
    ],
    legacy_create_init = False,
    tags = ["e2e"],
    deps = [
        "//talOS/build:udp_ports",
        "@rules_python//python/runfiles",
    ],
)
