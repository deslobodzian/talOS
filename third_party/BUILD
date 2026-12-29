load("//third_party:flatc.bzl", "flatc_binary")

# Marks third_party as a package so http_archive build_file labels like
# //third_party:eigen.BUILD.bazel resolve. Third-party shims only; no
# first-party code here.
package(default_visibility = ["//visibility:public"])

exports_files([
    "aspect_rules_js_root_package.patch",
    "mujoco_compile_error_stack.patch",
    "mujoco_flex_interpolated_init.patch",
    "mujoco_mesh_transformed_init.patch",
    "mujoco_stack_bytes_available_atomic.patch",
    "mujoco_vector_copy_empty.patch",
    "mujoco_win_mul_overflow.patch",
    "tomlplusplus_parser_ub.patch",
    "uws_security_and_ub.patch",
])

# talOS's patched toml++ (MODULE.bazel), for a repository that depends on
# talOS and reads TOML itself (`#include "toml.hpp"`): the repository's own
# name for it, @tomlplusplus, is visible only inside talOS.
alias(
    name = "tomlplusplus",
    actual = "@tomlplusplus//:toml++",
)

config_setting(
    name = "linux_x86_64",
    constraint_values = [
        "@platforms//os:linux",
        "@platforms//cpu:x86_64",
    ],
    visibility = ["//visibility:private"],
)

flatc_binary(
    name = "flatc_linux_x86_64",
    src = "@flatc_linux_x86_64//:flatc",
    visibility = ["//visibility:private"],
)

flatc_binary(
    name = "flatc_macos",
    src = "@flatc_macos//:flatc",
    visibility = ["//visibility:private"],
)

flatc_binary(
    name = "flatc_windows_x86_64",
    src = "@flatc_windows_x86_64//:flatc.exe",
    visibility = ["//visibility:private"],
)

# Host FlatBuffers compiler (25.9.23): prebuilt binary on Linux x86_64,
# macOS (universal arm64/x86_64), and Windows (x86_64 and arm64), source
# fallback on other hosts.
alias(
    name = "flatc",
    actual = select({
        ":linux_x86_64": ":flatc_linux_x86_64",
        "@platforms//os:macos": ":flatc_macos",
        "@platforms//os:windows": ":flatc_windows_x86_64",
        "//conditions:default": "@flatbuffers//:flatc",
    }),
)

# Pure-Python FlatBuffers 25.9.23 runtime for talos_messages *_py libraries
# (platform-independent; does not depend on rules_python's global pip hub).
alias(
    name = "flatbuffers_py",
    actual = "@flatbuffers_py//:flatbuffers",
)
