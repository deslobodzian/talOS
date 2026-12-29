"""SystemCore (aarch64 Linux) target platform and cross-compilation toolchains."""

package(default_visibility = ["//visibility:public"])

exports_files([
    "cc_toolchain_config.bzl",
    "extension.bzl",
    "versions.bzl",
])

# Board constraint so SystemCore toolchains are selected only when explicitly
# targeting `:linux_aarch64_systemcore` (--config=systemcore), never for
# native Linux aarch64 host builds.
constraint_setting(
    name = "target_board",
)

constraint_value(
    name = "systemcore",
    constraint_setting = ":target_board",
)

platform(
    name = "linux_aarch64_systemcore",
    constraint_values = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
        ":systemcore",
    ],
    flags = [
        "--copt=-Wno-psabi",
        "--cxxopt=-std=c++23",
        "--cxxopt=-O3",
        "--linkopt=-pthread",
        "--per_file_copt=external/(?:.*[+~])?(mujoco|ccd|miniz)[+]?/.*[.]c$@-O2",
        "--per_file_copt=external/(?:.*[+~])?tomlplusplus[+]?/.*[.]cc$@-O1",
    ],
)

toolchain(
    name = "cc_toolchain_linux_x86_64",
    exec_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:x86_64",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
        ":systemcore",
    ],
    toolchain = "@systemcore_toolchain_linux_x86_64//:cc_toolchain",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)

toolchain(
    name = "cc_toolchain_linux_aarch64",
    exec_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
        ":systemcore",
    ],
    toolchain = "@systemcore_toolchain_linux_aarch64//:cc_toolchain",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)

toolchain(
    name = "cc_toolchain_macos_arm64",
    exec_compatible_with = [
        "@platforms//os:macos",
        "@platforms//cpu:aarch64",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
        ":systemcore",
    ],
    toolchain = "@systemcore_toolchain_macos_arm64//:cc_toolchain",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)

# Runs on both Windows x86_64 and Windows ARM64 (via Windows Prism x64
# emulation), so exec_compatible_with intentionally omits a CPU constraint.
toolchain(
    name = "cc_toolchain_windows",
    exec_compatible_with = [
        "@platforms//os:windows",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:aarch64",
        ":systemcore",
    ],
    toolchain = "@systemcore_toolchain_windows_x86_64//:cc_toolchain",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)
