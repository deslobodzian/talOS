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

# Multi-node 3D world perception integration test under talos::Sim:
# PoseEstimate + ChassisAttitude -> EgoPose3dNode -> WorldTrackerNode ->
# /world/state + TLM3 telemetry flattening.
cc_test(
    name = "world_perception_test",
    size = "small",
    srcs = ["world_perception_test.cc"],
    deps = [
        "//frc/perception/world_tracker:camera_model",
        "//frc/perception/world_tracker:topics",
        "//frc/perception/world_tracker:world_tracker_node",
        "//frc/pose_estimator:ego_pose3d_cc",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/telemetry:schema",
        "//talOS/telemetry:testing",
        "//talOS/telemetry:wire",
        "@eigen3//:eigen",
        "@flatbuffers//:runtime_cc",
        "@googletest//:gtest_main",
    ],
)
