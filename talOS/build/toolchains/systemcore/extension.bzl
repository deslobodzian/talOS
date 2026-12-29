"""Bzlmod module extension fetching WPILib OpenSDK SystemCore cross-compilers."""

load(
    ":versions.bzl",
    "SYSTEMCORE_HOSTS",
)

_WINDOWS_CLANG_CL_BUILD = """load("@platforms//host:constraints.bzl", "HOST_CONSTRAINTS")

package(default_visibility = ["//visibility:public"])

# Prioritize rules_cc's autoconfigured clang-cl toolchains ahead of MSVC cl.exe
# on Windows hosts (both ARM64 and x86_64). MuJoCo 3.17.0 and several C++23
# targets require clang-cl on Windows.
toolchain(
    name = "cc_toolchain_arm64_windows_clang_cl",
    exec_compatible_with = HOST_CONSTRAINTS,
    target_compatible_with = [
        "@platforms//cpu:arm64",
        "@platforms//os:windows",
    ],
    toolchain = "@local_config_cc//:cc-compiler-arm64_windows-clang-cl",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)

toolchain(
    name = "cc_toolchain_x64_windows_clang_cl",
    exec_compatible_with = HOST_CONSTRAINTS,
    target_compatible_with = [
        "@platforms//cpu:x86_64",
        "@platforms//os:windows",
    ],
    toolchain = "@local_config_cc//:cc-compiler-x64_windows-clang-cl",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)
"""

_REPO_BUILD_TEMPLATE = """load("@rules_cc//cc/toolchains:cc_toolchain.bzl", "cc_toolchain")
load("@talos//talOS/build/toolchains/systemcore:cc_toolchain_config.bzl", "systemcore_cc_toolchain_config")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "all_files",
    srcs = glob(
        [
            "bin/**",
            "lib/**",
            "libexec/**",
            "aarch64-linux-gnu/**",
        ],
        allow_empty = True,
    ),
)

systemcore_cc_toolchain_config(
    name = "cc_toolchain_config",
    host_name = "{host_name}",
    host_system_name = "{host_system_name}",
)

cc_toolchain(
    name = "cc_toolchain",
    all_files = ":all_files",
    ar_files = ":all_files",
    as_files = ":all_files",
    compiler_files = ":all_files",
    dwp_files = ":all_files",
    linker_files = ":all_files",
    objcopy_files = ":all_files",
    strip_files = ":all_files",
    supports_param_files = True,
    toolchain_config = ":cc_toolchain_config",
    toolchain_identifier = "systemcore-{host_name}",
)
"""

def _patch_sysroot_linker_scripts(rctx):
    """Rewrite absolute paths in glibc GNU ld scripts to `=` sysroot-relative paths.

    GNU ld only auto-prepends `--sysroot` to bare `/lib64/...` entries when the
    script's resolved path shares a prefix with `--sysroot`. Under Bazel's
    sandbox, `--sysroot` is execroot-relative while GCC/ld resolves symlinks to
    the external repo, breaking prefix matching. Prefixing with `=` (standard
    GNU ld sysroot syntax) resolves relative to `--sysroot` unconditionally on
    Linux, macOS, and Windows with zero wrapper scripts.
    """
    for rel in (
        "aarch64-linux-gnu/sysroot/lib64/libc.so",
        "aarch64-linux-gnu/sysroot/lib64/libm.so",
        "aarch64-linux-gnu/sysroot/lib64/libm.a",
    ):
        path = rctx.path(rel)
        if not path.exists:
            continue
        text = rctx.read(path)
        patched = (
            text
            .replace(" /lib64/", " =/lib64/")
            .replace(" /usr/lib64/", " =/usr/lib64/")
            .replace(" /lib/", " =/lib/")
            .replace("(/lib64/", "(=/lib64/")
            .replace("(/usr/lib64/", "(=/usr/lib64/")
            .replace("(/lib/", "(=/lib/")
        )
        if patched != text:
            rctx.file(rel, content = patched, executable = False)


def _systemcore_toolchain_repo_impl(rctx):
    rctx.download_and_extract(
        url = rctx.attr.url,
        sha256 = rctx.attr.sha256,
        stripPrefix = "systemcore",
    )
    _patch_sysroot_linker_scripts(rctx)
    rctx.file(
        "BUILD.bazel",
        content = _REPO_BUILD_TEMPLATE.format(
            host_name = rctx.attr.host_name,
            host_system_name = rctx.attr.host_system_name,
        ),
        executable = False,
    )

_systemcore_toolchain_repo = repository_rule(
    implementation = _systemcore_toolchain_repo_impl,
    attrs = {
        "host_name": attr.string(mandatory = True),
        "host_system_name": attr.string(mandatory = True),
        "sha256": attr.string(mandatory = True),
        "url": attr.string(mandatory = True),
    },
)

def _windows_clang_cl_toolchains_impl(rctx):
    if rctx.os.name.lower().find("windows") != -1:
        rctx.file("BUILD.bazel", content = _WINDOWS_CLANG_CL_BUILD, executable = False)
    else:
        rctx.file(
            "BUILD.bazel",
            content = "# Windows clang-cl toolchains (inactive on non-Windows hosts).\n",
            executable = False,
        )

_windows_clang_cl_toolchains = repository_rule(
    implementation = _windows_clang_cl_toolchains_impl,
    configure = True,
    local = True,
)

_HOST_SYSTEM_NAMES = {
    "linux_x86_64": "x86_64-unknown-linux-gnu",
    "linux_aarch64": "aarch64-unknown-linux-gnu",
    "macos_arm64": "arm64-apple-darwin",
    "windows_x86_64": "x86_64-w64-mingw32",
}

def _systemcore_toolchain_ext_impl(_mctx):
    for host_name, spec in SYSTEMCORE_HOSTS.items():
        _systemcore_toolchain_repo(
            name = "systemcore_toolchain_" + host_name,
            host_name = host_name,
            host_system_name = _HOST_SYSTEM_NAMES[host_name],
            sha256 = spec["sha256"],
            url = spec["url"],
        )
    _windows_clang_cl_toolchains(name = "talos_windows_clang_cl_toolchains")

systemcore_toolchain_ext = module_extension(
    implementation = _systemcore_toolchain_ext_impl,
)
