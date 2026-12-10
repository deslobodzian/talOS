load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")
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

py_library(
    name = "update_benchmark_lib",
    testonly = True,
    srcs = ["update_benchmark.py"],
    data = [
        "pose_estimator.py",
        "testdata/benchmark/robot.toml",
        "testdata/benchmark/subsystems/drivetrain.toml",
        "testdata/benchmark/subsystems/pose_estimator.toml",
    ],
    deps = [
        ":messages_py",
        "//frc/drivetrain:messages_py",
        "//talOS/python:testing",
        "@pypi//gtsam",
        "@pypi//numpy",
        "@pypi//robotpy_wpimath",
        "@rules_python//python/runfiles",
    ],
)

# Wall-clock update() duration per backend under a synthetic match load; see
# README.md "Update benchmark".
py_binary(
    name = "update_benchmark",
    testonly = True,
    srcs = ["update_benchmark.py"],
    legacy_create_init = False,
    deps = [":update_benchmark_lib"],
)

# The benchmark still drives both backends through its intended workload
# (every observation accepted, estimate valid and localized); timing is not
# judged.
py_test(
    name = "update_benchmark_test",
    size = "small",
    srcs = ["update_benchmark.py"],
    args = ["--seconds=3"],
    legacy_create_init = False,
    main = "update_benchmark.py",
    # ctypes cannot initialize sanitizer runtimes inside the Python host.
    tags = [
        "no_asan",
        "no_tsan",
    ],
    deps = [":update_benchmark_lib"],
)
