load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# Pure joystick shaping (circular deadband, power/expo response curve,
# slow-mode scaling, non-finite fail-closed detection).
cc_library(
    name = "stick_shaper",
    hdrs = ["stick_shaper.h"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/teleop:deadband"],
)

# Coast-settled yaw heading hold controller (no talOS/node dep).
cc_library(
    name = "heading_hold",
    hdrs = ["heading_hold.h"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/geometry"],
)

# Safe field-oriented frame state machine and field-to-robot rotation.
cc_library(
    name = "field_oriented",
    hdrs = ["field_oriented.h"],
    visibility = ["//visibility:public"],
)

# Reusable teleop drive component combining StickShaper, FieldOrientedFrame,
# HeadingHold, OperatorArming, and /drivetrain/state heading tracking. Compose
# inside your robot's driver node (no production talos_cc_node lives in frc/).
cc_library(
    name = "teleop_drive",
    srcs = ["teleop_drive.cc"],
    hdrs = ["teleop_drive.h"],
    implementation_deps = [
        "//talOS/configuration:target_policy",
        "//talOS/configuration:xbox_symbols",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":field_oriented",
        ":heading_hold",
        ":stick_shaper",
        "//frc/drivetrain:messages",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/node",
    ],
)

# Config-driven joystick mapping and fail-closed TeleopDriveInput builder.
cc_library(
    name = "driver_controls",
    srcs = ["driver_controls.cc"],
    hdrs = ["driver_controls.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":teleop_drive",
        "//talOS/configuration:xbox_symbols",
        "//talOS/devices",
        "//talOS/driver_station",
        "//talOS/node",
    ],
)

# Convenience umbrella exporting teleop_drive and all driver utilities.
cc_library(
    name = "driver",
    visibility = ["//visibility:public"],
    deps = [
        ":driver_controls",
        ":field_oriented",
        ":heading_hold",
        ":stick_shaper",
        ":teleop_drive",
    ],
)

cc_test(
    name = "driver_utils_test",
    size = "small",
    srcs = ["driver_utils_test.cc"],
    deps = [
        ":field_oriented",
        ":heading_hold",
        ":stick_shaper",
        "@googletest//:gtest_main",
    ],
)

# TeleopDrive and its arming/frame/hold invariants; the full teleop chain
# through SwerveDrivetrain is //frc/integration:teleop_chain_test.
cc_test(
    name = "teleop_drive_test",
    size = "small",
    srcs = ["teleop_drive_test.cc"],
    deps = [
        ":teleop_drive",
        "//frc/drivetrain:messages",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "driver_controls_test",
    size = "small",
    srcs = ["driver_controls_test.cc"],
    deps = [
        ":driver_controls",
        ":teleop_drive",
        "//frc/drivetrain:messages",
        "//talOS/devices:testing",
        "//talOS/driver_station",
        "//talOS/node:allocation_probe",
        "//talOS/node:testing",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)
