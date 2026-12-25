load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

# Header-only planar FRC alliance-flip symmetries (FieldDimensions,
# AllianceFlip, TryFlipPoint, TryFlipPose) shared by trajectories, spatial
# paths, and frc/autonomous/field_mirror without pulling in JSON or dynamics.
cc_library(
    name = "alliance_flip",
    hdrs = ["alliance_flip.h"],
    deps = ["//talOS/geometry"],
)

# Time-indexed and spatial (arc-length) holonomic trajectories, the Choreo
# .traj and spatial .path.json loaders, straight lines, alliance flips,
# SwerveDynamicModel, HolonomicFollower, and MpccController (README.md).
# Beside the node stack: no dependency on talOS/node or any robot.
cc_library(
    name = "trajectory",
    srcs = [
        "choreo.cc",
        "holonomic_follower.cc",
        "json_parse_internal.cc",
        "json_parse_internal.h",
        "mpcc_config_builder.cc",
        "mpcc_controller.cc",
        "mpcc_controller_admm_internal.h",
        "mpcc_controller_internal.h",
        "mpcc_controller_lag.cc",
        "mpcc_controller_solver.cc",
        "mpcc_controller_solver_dynamic.cc",
        "mpcc_rollout.cc",
        "routine_grammar.cc",
        "spatial_path.cc",
        "spatial_path_convert.cc",
        "spatial_path_eval.cc",
        "spatial_path_gates.cc",
        "spatial_path_internal.cc",
        "spatial_path_internal.h",
        "spatial_path_json.cc",
        "spatial_path_spline.cc",
        "straight_line.cc",
        "swerve_dynamics.cc",
        "swerve_dynamics_support.cc",
        "trajectory.cc",
    ],
    hdrs = [
        "choreo.h",
        "holonomic_follower.h",
        "mpcc_config_builder.h",
        "mpcc_controller.h",
        "mpcc_rollout.h",
        "mpcc_types.h",
        "routine_grammar.h",
        "spatial_gate.h",
        "spatial_path.h",
        "spatial_path_eval.h",
        "straight_line.h",
        "swerve_dynamics.h",
        "trajectory.h",
    ],
    implementation_deps = [
        "@nlohmann_json//:json",
    ],
    deps = [
        ":alliance_flip",
        "//talOS/dynamics:dc_motor_model",
        "//talOS/geometry",
        "@eigen3//:eigen",
    ],
)

cc_library(
    name = "test_fixtures",
    testonly = True,
    hdrs = ["test_fixtures.h"],
    # BAZEL_CURRENT_REPOSITORY, which the header uses, is defined only for a
    # target that depends on the runfiles library directly, so every test
    # including this header also lists @rules_cc//cc/runfiles.
    visibility = ["//visibility:private"],
    deps = [
        ":trajectory",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "trajectory_test",
    size = "small",
    srcs = ["trajectory_test.cc"],
    deps = [
        ":trajectory",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "straight_line_test",
    size = "small",
    srcs = ["straight_line_test.cc"],
    deps = [
        ":trajectory",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "choreo_test",
    size = "small",
    srcs = ["choreo_test.cc"],
    data = ["testdata/choreo_v3_swerve.traj"],
    env = {
        "TALOS_TRAJECTORY_CHOREO_V3_SWERVE": "$(rlocationpath testdata/choreo_v3_swerve.traj)",
    },
    deps = [
        ":test_fixtures",
        ":trajectory",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "holonomic_follower_test",
    size = "small",
    srcs = ["holonomic_follower_test.cc"],
    data = ["testdata/curve.traj"],
    env = {
        "TALOS_TRAJECTORY_CURVE": "$(rlocationpath testdata/curve.traj)",
    },
    deps = [
        ":test_fixtures",
        ":trajectory",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "spatial_path_test",
    size = "small",
    srcs = ["spatial_path_test.cc"],
    data = [
        "testdata/choreo_v3_swerve.traj",
        "testdata/curve.traj",
        "testdata/splits_events.traj",
    ],
    env = {
        "TALOS_TRAJECTORY_CHOREO_V3_SWERVE": "$(rlocationpath testdata/choreo_v3_swerve.traj)",
        "TALOS_TRAJECTORY_CURVE": "$(rlocationpath testdata/curve.traj)",
        "TALOS_TRAJECTORY_SPLITS_EVENTS": "$(rlocationpath testdata/splits_events.traj)",
    },
    deps = [
        ":test_fixtures",
        ":trajectory",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "spatial_path_version_test",
    size = "small",
    srcs = ["spatial_path_version_test.cc"],
    deps = [
        ":trajectory",
        "@googletest//:gtest_main",
    ],
)

cc_library(
    name = "mpcc_test_support",
    testonly = True,
    hdrs = ["mpcc_test_support.h"],
    deps = [
        ":trajectory",
        "//talOS/geometry",
    ],
)

cc_test(
    name = "mpcc_command_limits_test",
    size = "small",
    srcs = ["mpcc_command_limits_test.cc"],
    deps = [
        ":mpcc_test_support",
        ":trajectory",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "mpcc_controller_test",
    size = "small",
    srcs = ["mpcc_controller_test.cc"],
    deps = [
        ":mpcc_test_support",
        ":trajectory",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "mpcc_rollout_test",
    size = "small",
    srcs = ["mpcc_rollout_test.cc"],
    deps = [
        ":mpcc_test_support",
        ":trajectory",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "mpcc_lag_compensation_test",
    # Under ASan on a CI machine its closed-loop runs outlast small's 60 s.
    size = "medium",
    srcs = ["mpcc_lag_compensation_test.cc"],
    deps = [
        ":mpcc_test_support",
        ":trajectory",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "spatial_gate_test",
    size = "small",
    srcs = ["spatial_gate_test.cc"],
    deps = [
        ":mpcc_test_support",
        ":trajectory",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "routine_grammar_test",
    size = "small",
    srcs = ["routine_grammar_test.cc"],
    deps = [
        ":trajectory",
        "@googletest//:gtest_main",
    ],
)

# Its own binary: the allocation probe replaces malloc on glibc. Test-only
# use of talOS/node's probe; the library itself never depends on talOS/node.
cc_test(
    name = "no_allocation_test",
    size = "small",
    srcs = ["no_allocation_test.cc"],
    data = ["testdata/splits_events.traj"],
    env = {
        "TALOS_TRAJECTORY_SPLITS_EVENTS": "$(rlocationpath testdata/splits_events.traj)",
    },
    deps = [
        ":test_fixtures",
        ":trajectory",
        "//talOS/node:allocation_probe",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)
