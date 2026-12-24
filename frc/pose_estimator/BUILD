load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("//talOS/build:contract.bzl", "talos_messages")

exports_files(["pose_estimator.py"])

# The estimator's topics. Its state is the shared geometry.PoseEstimate and its
# camera inputs are geometry.PoseObservation (//talOS/msgs:geometry); its
# status is the package-local pose_estimator.PoseEstimatorStatus. Telemetry and
# Studio find the pose through their `pose_topic` config, not through this
# package.
talos_messages(
    name = "messages",
    srcs = ["pose_estimator_message.fbs"],
    topics = {
        "state": "/pose_estimator/state",
        "status": "/pose_estimator/status",
        "seed": "/pose_estimator/command/seed",
    },
    deps = ["//talOS/msgs:geometry"],
)

# Shared physics-calibrated, 4-wheel slip-adaptive swerve odometry noise model.
cc_library(
    name = "odometry_noise",
    srcs = ["odometry_noise.cc"],
    hdrs = ["odometry_noise.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/geometry",
        "@eigen3//:eigen",
    ],
)

# Deterministic, zero-allocation C++23 SE(2) EKF math backend.
cc_library(
    name = "se2_ekf",
    srcs = ["se2_ekf.cc"],
    hdrs = ["se2_ekf.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":odometry_noise",
        "//talOS/geometry",
        "@eigen3//:eigen",
    ],
)

# Deterministic, zero-allocation C++23 fixed-lag SE(2) factor-graph smoother.
cc_library(
    name = "se2_factor_graph",
    srcs = ["se2_factor_graph.cc"],
    hdrs = ["se2_factor_graph.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":odometry_noise",
        "//talOS/geometry",
        "@eigen3//:eigen",
    ],
)

# Native C++23 swerve pose estimator node library (zero-alloc update(),
# ASan/TSan-clean). Wrap PoseEstimatorNode in a thin talos_cc_node inside your
# robot repository.
cc_library(
    name = "pose_estimator_cc",
    srcs = [
        "pose_estimator_config.cc",
        "pose_estimator_node.cc",
    ],
    hdrs = [
        "pose_backend.h",
        "pose_estimator_config.h",
        "pose_estimator_node.h",
    ],
    implementation_deps = [
        "//talOS/introspection:names",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":messages",
        ":odometry_noise",
        ":se2_ekf",
        ":se2_factor_graph",
        "//frc/drivetrain:messages",
        "//talOS/devices",
        "//talOS/msgs:geometry",
        "//talOS/node",
    ],
)

# Decoupled 3D ego pose node library (zero-alloc update(), fuses SE(2)
# PoseEstimate with optional ChassisAttitude and ChassisAltitude into
# world.Pose3d). Wrap EgoPose3dNode in a thin talos_cc_node in your robot repo.
cc_library(
    name = "ego_pose3d_cc",
    srcs = ["ego_pose3d_node.cc"],
    hdrs = ["ego_pose3d_node.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/geometry",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node",
    ],
)

cc_test(
    name = "se2_ekf_test",
    size = "small",
    srcs = ["se2_ekf_test.cc"],
    deps = [
        ":se2_ekf",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "se2_factor_graph_test",
    size = "small",
    srcs = ["se2_factor_graph_test.cc"],
    deps = [
        ":se2_ekf",
        ":se2_factor_graph",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "pose_estimator_node_test",
    size = "small",
    srcs = ["pose_estimator_node_test.cc"],
    deps = [
        ":messages",
        ":pose_estimator_cc",
        "//frc/drivetrain:messages",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/msgs:geometry",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "ego_pose3d_node_test",
    size = "small",
    srcs = ["ego_pose3d_node_test.cc"],
    deps = [
        ":ego_pose3d_cc",
        "//talOS/msgs:geometry",
        "//talOS/msgs:world",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "@googletest//:gtest_main",
    ],
)

# Importable swerve pose estimator library (Kalman + GTSAM fixed-lag smoother).
# Wrap PoseEstimator in a thin talos_py_node inside your robot repository (no
# production talos_py_node lives in frc/).
py_library(
    name = "pose_estimator",
    srcs = ["pose_estimator.py"],
    visibility = ["//visibility:public"],
    deps = [
        ":messages_py",
        "//frc/drivetrain:messages_py",
        "//talOS/python:talos",
        "@pypi//gtsam",
        "@pypi//numpy",
        "@pypi//robotpy_wpimath",
    ],
)

cc_binary(
    name = "replay_session_tool",
    testonly = True,
    srcs = ["replay_session_tool.cc"],
    deps = [
        ":messages",
        "//frc/drivetrain:messages",
        "//talOS/events:events_core",
        "//talOS/events:events_log",
        "//talOS/msgs:geometry",
        "//talOS/schema:identity",
    ],
)

py_library(
    name = "pose_estimator_test_support",
    testonly = True,
    srcs = ["pose_estimator_test_support.py"],
    data = [
        "pose_estimator.py",
        "testdata/robot.toml",
    ],
    deps = [
        ":messages_py",
        "//frc/drivetrain:messages_py",
        "//talOS/python:testing",
        "@pypi//gtsam",
        "@pypi//numpy",
        "@pypi//robotpy_wpimath",
    ],
)

py_test(
    name = "node_test",
    size = "small",
    srcs = ["node_test.py"],
    legacy_create_init = False,
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":pose_estimator_test_support",
        "//talOS/python:testing",
    ],
)

py_test(
    name = "backend_test",
    size = "small",
    srcs = ["backend_test.py"],
    data = [
        "testdata/robot.toml",
        ":replay_session_tool",
        "//frc/integration:pose_estimator_fixture_node",
    ],
    env = {
        "POSE_ESTIMATOR_BINARY": "$(rlocationpath //frc/integration:pose_estimator_fixture_node)",
        "REPLAY_SESSION_TOOL_BINARY": "$(rlocationpath :replay_session_tool)",
    },
    legacy_create_init = False,
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [
        ":messages_py",
        ":pose_estimator_test_support",
        "//frc/drivetrain:messages_py",
        "@rules_python//python/runfiles",
    ],
)
