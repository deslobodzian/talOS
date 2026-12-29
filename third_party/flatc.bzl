"""Hermetic prebuilt FlatBuffers compiler (flatc 25.9.23) per host OS/arch.

Avoids compiling flatc's 40+ C++ source files (25+ unused language generators)
on cold builds for Linux x86_64 and macOS (universal arm64/x86_64), falling
back to building @flatbuffers//:flatc from source on other hosts. Pinned to the
exact version of MODULE.bazel's `flatbuffers` bazel_dep and verified by
//tools:flatbuffers_versions_test.
"""

load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")

_FLATC_VERSION = "25.9.23"

_BUILD_FILE_CONTENT = """\
package(default_visibility = ["//visibility:public"])

exports_files(["flatc"])
"""

_WINDOWS_BUILD_FILE_CONTENT = """\
package(default_visibility = ["//visibility:public"])

exports_files(["flatc.exe"])
"""

def _flatc_ext_impl(_module_ctx):
    http_archive(
        name = "flatc_linux_x86_64",
        build_file_content = _BUILD_FILE_CONTENT,
        patch_cmds = ["chmod +x flatc"],
        sha256 = "de0c6ad114a5a686ecf64322528c602c7d4512446a93f290f54f00ee5abea487",
        urls = [
            "https://github.com/google/flatbuffers/releases/download/v{v}/Linux.flatc.binary.g%2B%2B-13.zip".format(v = _FLATC_VERSION),
        ],
    )
    http_archive(
        name = "flatc_macos",
        build_file_content = _BUILD_FILE_CONTENT,
        patch_cmds = ["chmod +x flatc"],
        sha256 = "1e14d2feade6d109fa9c102e6e5ead68f325ed3da1d3022ce08d3222f828d983",
        urls = [
            "https://github.com/google/flatbuffers/releases/download/v{v}/Mac.flatc.binary.zip".format(v = _FLATC_VERSION),
        ],
    )
    http_archive(
        name = "flatc_windows_x86_64",
        build_file_content = _WINDOWS_BUILD_FILE_CONTENT,
        sha256 = "3d6383193ecd274f5de544a6e03464a87f581befb9fc1dda9cf508fa3cce3127",
        urls = [
            "https://github.com/google/flatbuffers/releases/download/v{v}/Windows.flatc.binary.zip".format(v = _FLATC_VERSION),
        ],
    )

flatc_ext = module_extension(
    implementation = _flatc_ext_impl,
)

def _flatc_binary_impl(ctx):
    ext = ".exe" if ctx.file.src.extension == "exe" else ""
    out = ctx.actions.declare_file(ctx.label.name + ext)
    ctx.actions.symlink(
        output = out,
        target_file = ctx.file.src,
        is_executable = True,
    )
    return [DefaultInfo(executable = out, files = depset([out]))]

flatc_binary = rule(
    implementation = _flatc_binary_impl,
    executable = True,
    attrs = {
        "src": attr.label(
            allow_single_file = True,
            mandatory = True,
        ),
    },
)
