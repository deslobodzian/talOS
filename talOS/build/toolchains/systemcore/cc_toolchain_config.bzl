"""Bazel C++ toolchain config for WPILib OpenSDK SystemCore (aarch64 Linux)."""

load("@rules_cc//cc:action_names.bzl", "ACTION_NAMES")
load(
    "@rules_cc//cc:cc_toolchain_config_lib.bzl",
    "feature",
    "flag_group",
    "flag_set",
    "tool_path",
    "with_feature_set",
)
load("@rules_cc//cc/common:cc_common.bzl", "cc_common")
load(
    ":versions.bzl",
    "SYSTEMCORE_GCC_MAJOR",
    "SYSTEMCORE_GCC_VERSION",
    "SYSTEMCORE_TOOL_PREFIX",
)

ALL_COMPILE_ACTIONS = [
    ACTION_NAMES.c_compile,
    ACTION_NAMES.cpp_compile,
    ACTION_NAMES.linkstamp_compile,
    ACTION_NAMES.assemble,
    ACTION_NAMES.preprocess_assemble,
    ACTION_NAMES.cpp_header_parsing,
    ACTION_NAMES.cpp_module_compile,
    ACTION_NAMES.cpp_module_codegen,
    ACTION_NAMES.clif_match,
    ACTION_NAMES.lto_backend,
]

ALL_CPP_COMPILE_ACTIONS = [
    ACTION_NAMES.cpp_compile,
    ACTION_NAMES.linkstamp_compile,
    ACTION_NAMES.cpp_header_parsing,
    ACTION_NAMES.cpp_module_compile,
    ACTION_NAMES.cpp_module_codegen,
    ACTION_NAMES.clif_match,
]

ALL_LINK_ACTIONS = [
    ACTION_NAMES.cpp_link_executable,
    ACTION_NAMES.cpp_link_dynamic_library,
    ACTION_NAMES.cpp_link_nodeps_dynamic_library,
]

def _impl(ctx):
    repo_root = ctx.label.workspace_root
    sysroot_rel = repo_root + "/aarch64-linux-gnu/sysroot"
    gcc_major = SYSTEMCORE_GCC_MAJOR
    prefix = SYSTEMCORE_TOOL_PREFIX
    is_windows = ctx.attr.host_name.startswith("windows_")

    if is_windows:
        tool_paths = [
            tool_path(name = "gcc", path = "wrappers/gcc_wrapper.cmd"),
            tool_path(name = "cpp", path = "wrappers/cpp_wrapper.cmd"),
            tool_path(name = "ar", path = "bin/" + prefix + "ar.exe"),
            tool_path(name = "ld", path = "bin/" + prefix + "ld.exe"),
            tool_path(name = "nm", path = "bin/" + prefix + "nm.exe"),
            tool_path(name = "objcopy", path = "bin/" + prefix + "objcopy.exe"),
            tool_path(name = "objdump", path = "bin/" + prefix + "objdump.exe"),
            tool_path(name = "strip", path = "bin/" + prefix + "strip.exe"),
            tool_path(name = "gcov", path = "bin/" + prefix + "gcov.exe"),
        ]
    else:
        tool_paths = [
            tool_path(name = "gcc", path = "wrappers/gcc_wrapper.sh"),
            tool_path(name = "cpp", path = "wrappers/cpp_wrapper.sh"),
            tool_path(name = "ar", path = "bin/" + prefix + "ar"),
            tool_path(name = "ld", path = "bin/" + prefix + "ld"),
            tool_path(name = "nm", path = "bin/" + prefix + "nm"),
            tool_path(name = "objcopy", path = "bin/" + prefix + "objcopy"),
            tool_path(name = "objdump", path = "bin/" + prefix + "objdump"),
            tool_path(name = "strip", path = "bin/" + prefix + "strip"),
            tool_path(name = "gcov", path = "bin/" + prefix + "gcov"),
        ]

    default_compile_flags_feature = feature(
        name = "default_compile_flags",
        enabled = True,
        flag_sets = [
            flag_set(
                actions = ALL_COMPILE_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-no-canonical-prefixes",
                            "-fno-canonical-system-headers",
                            "-Wno-builtin-macro-redefined",
                            "-Wno-psabi",
                            '-D__DATE__="redacted"',
                            '-D__TIMESTAMP__="redacted"',
                            '-D__TIME__="redacted"',
                            "-fPIC",
                            "-pthread",
                        ],
                    ),
                ],
            ),
            flag_set(
                actions = ALL_COMPILE_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-g",
                        ],
                    ),
                ],
                with_features = [with_feature_set(features = ["dbg"])],
            ),
            flag_set(
                actions = ALL_COMPILE_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-O2",
                            "-DNDEBUG",
                            "-ffunction-sections",
                            "-fdata-sections",
                        ],
                    ),
                ],
                with_features = [with_feature_set(features = ["opt"])],
            ),
        ],
    )

    default_link_flags_feature = feature(
        name = "default_link_flags",
        enabled = True,
        flag_sets = [
            flag_set(
                actions = ALL_LINK_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-no-canonical-prefixes",
                            "-pthread",
                            "-lstdc++",
                            "-lm",
                            "-ldl",
                            "-lrt",
                            "-Wl,-no-as-needed",
                            "-Wl,-z,relro,-z,now",
                            "-pass-exit-codes",
                        ],
                    ),
                ],
            ),
            flag_set(
                actions = ALL_LINK_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-Wl,--gc-sections",
                        ],
                    ),
                ],
                with_features = [with_feature_set(features = ["opt"])],
            ),
        ],
    )

    unfiltered_compile_flags_feature = feature(
        name = "unfiltered_compile_flags",
        enabled = True,
        flag_sets = [
            flag_set(
                actions = ALL_COMPILE_ACTIONS,
                flag_groups = [
                    flag_group(
                        flags = [
                            "-isystem",
                            sysroot_rel + "/usr/include/c++/" + gcc_major,
                            "-isystem",
                            sysroot_rel + "/usr/include/c++/" + gcc_major + "/aarch64-linux-gnu",
                            "-isystem",
                            sysroot_rel + "/usr/include/c++/" + gcc_major + "/backward",
                            "-isystem",
                            sysroot_rel + "/usr/lib/gcc/aarch64-linux-gnu/" + gcc_major + "/include",
                            "-isystem",
                            sysroot_rel + "/usr/lib/gcc/aarch64-linux-gnu/" + gcc_major + "/include-fixed",
                            "-isystem",
                            sysroot_rel + "/usr/include/aarch64-linux-gnu",
                            "-isystem",
                            sysroot_rel + "/usr/include",
                        ],
                    ),
                ],
            ),
        ],
    )

    features = [
        feature(name = "opt"),
        feature(name = "dbg"),
        feature(name = "fastbuild"),
        feature(name = "supports_pic", enabled = True),
        feature(name = "supports_dynamic_linker", enabled = True),
        default_compile_flags_feature,
        default_link_flags_feature,
        unfiltered_compile_flags_feature,
    ]
    if is_windows:
        # Keep compile and archive command lines under Windows cmd.exe's
        # 8,191-character limit by passing flags through @params files.
        features.extend([
            feature(name = "compiler_param_file", enabled = True),
            feature(name = "archive_param_file", enabled = True),
        ])

    cxx_builtin_include_directories = [
        "%sysroot%/usr/include/c++/" + gcc_major,
        "%sysroot%/usr/include/c++/" + gcc_major + "/aarch64-linux-gnu",
        "%sysroot%/usr/include/c++/" + gcc_major + "/backward",
        "%sysroot%/usr/lib/gcc/aarch64-linux-gnu/" + gcc_major + "/include",
        "%sysroot%/usr/lib/gcc/aarch64-linux-gnu/" + gcc_major + "/include-fixed",
        "%sysroot%/usr/include/aarch64-linux-gnu",
        "%sysroot%/usr/include",
    ]

    return cc_common.create_cc_toolchain_config_info(
        ctx = ctx,
        features = features,
        cxx_builtin_include_directories = cxx_builtin_include_directories,
        toolchain_identifier = "systemcore-" + ctx.attr.host_name + "-gcc-" + SYSTEMCORE_GCC_VERSION,
        host_system_name = ctx.attr.host_system_name,
        target_system_name = "aarch64-systemcore2027-linux-gnu",
        target_cpu = "aarch64",
        target_libc = "glibc",
        compiler = "gcc",
        abi_version = "gcc",
        abi_libc_version = "glibc",
        tool_paths = tool_paths,
        builtin_sysroot = sysroot_rel,
    )

systemcore_cc_toolchain_config = rule(
    implementation = _impl,
    attrs = {
        "host_name": attr.string(mandatory = True),
        "host_system_name": attr.string(mandatory = True),
    },
    provides = [CcToolchainConfigInfo],
)
