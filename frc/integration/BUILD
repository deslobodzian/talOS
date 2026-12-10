load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_cc_node", "talos_py_node")

# Test-only reference fixture nodes composing the pure frc/ libraries.
# Production robot nodes live in each robot repository, never in frc/.
talos_cc_node(
    name = "drivetrain_fixture_node",
    testonly = True,
    srcs = ["drivetrain_fixture.cc"],
    node_name = "drivetrain",
    visibility = ["//frc:__subpackages__"],
    deps = [
        "//frc/drivetrain:messages",
        "//frc/drivetrain:swerve_drivetrain",
        "//talOS/devices",
    ],
)

talos_cc_node(
    name = "driver_fixture_node",
    testonly = True,
    srcs = ["driver_fixture.cc"],
    node_name = "driver",
    visibility = ["//frc:__subpackages__"],
    deps = [
        "//frc/driver:teleop_drive",
        "//frc/drivetrain:messages",
        "//talOS/devices",
        "//talOS/driver_station",
    ],
)

talos_py_node(
    name = "pose_estimator_fixture_node",
    testonly = True,
    class_name = "PoseEstimator",
    main = "pose_estimator_fixture.py",
    node_name = "pose_estimator",
    visibility = ["//frc:__subpackages__"],
    deps = ["//frc/pose_estimator"],
)

# Multi-node integration test under talos::Sim: Driver Station packet ->
# driver::TeleopDrive -> drivetrain::SwerveDrivetrain -> module requests.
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
        "//frc/driver:teleop_drive",
        "//frc/drivetrain:messages",
        "//frc/drivetrain:swerve_drivetrain",
        "//talOS/configuration",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)
