load("@rules_cc//cc:cc_test.bzl", "cc_test")

# Multi-node integration tests under talos::Sim. No node lives here: only a
# testonly target outside a node package links more than one node's library.

# The teleop chain: Driver Station packet, driver, drivetrain, module
# requests.
cc_test(
    name = "teleop_chain_test",
    size = "small",
    srcs = ["teleop_chain_test.cc"],
    data = [
        "testdata/driver.toml",
        "testdata/drivetrain.toml",
        "testdata/robot.toml",
    ],
    env = {
        "TALOS_TEST_CONFIG": "$(rlocationpath testdata/robot.toml)",
    },
    deps = [
        "//frc/driver",
        "//frc/drivetrain",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)
