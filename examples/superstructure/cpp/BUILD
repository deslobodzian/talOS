load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_cc_shared_node")

# The three node classes, header-only so the test can host them all in one
# simulated robot. Each <name>.cc is just TALOS_NODE(<Class>). The intake and
# elevator are thin wrappers over //talOS/mechanisms building blocks.
cc_library(
    name = "mechanisms",
    hdrs = [
        "elevator.h",
        "intake.h",
        "superstructure.h",
    ],
    deps = [
        "//examples/superstructure/messages",
        "//talOS/devices",
        "//talOS/mechanisms",
        "//talOS/msgs:control",
        "//talOS/node",
    ],
)

talos_cc_shared_node(
    name = "libmechanisms.so",
    srcs = ["mechanisms_abi.cc"],
    visibility = ["//examples/superstructure/py:__pkg__"],
    deps = [":mechanisms"],
)

talos_cc_node(
    name = "intake",
    srcs = ["intake.cc"],
    node_name = "intake",
    deps = [":mechanisms"],
)

talos_cc_node(
    name = "elevator",
    srcs = ["elevator.cc"],
    node_name = "elevator",
    deps = [":mechanisms"],
)

talos_cc_node(
    name = "superstructure",
    srcs = ["superstructure.cc"],
    node_name = "superstructure",
    deps = [":mechanisms"],
)

cc_test(
    name = "superstructure_test",
    size = "small",
    srcs = ["superstructure_test.cc"],
    data = [
        "//examples/superstructure/config:robot.toml",
        "//examples/superstructure/config:subsystems",
    ],
    env = {"TALOS_TEST_CONFIG": "$(rlocationpath //examples/superstructure/config:robot.toml)"},
    deps = [
        ":mechanisms",
        "//talOS/devices:testing",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:runfile_test_support",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)
