"""Bzlmod module extension fetching WPILib OpenSDK SystemCore cross-compilers."""

load(
    ":versions.bzl",
    "SYSTEMCORE_HOSTS",
    "SYSTEMCORE_TOOL_PREFIX",
)

_WRAPPER_TEMPLATE = """#!/bin/sh
set -eu
SELF="$0"
while [ -L "$SELF" ]; do
  LINK="$(readlink "$SELF")"
  case "$LINK" in
    /*) SELF="$LINK" ;;
    *) SELF="$(dirname -- "$SELF")/$LINK" ;;
  esac
done
SCRIPT_DIR="$(CDPATH= cd -P -- "$(dirname -- "$SELF")" && pwd -P)"
TOOLCHAIN_ROOT="$(CDPATH= cd -P -- "$SCRIPT_DIR/.." && pwd -P)"
SYSROOT="$TOOLCHAIN_ROOT/aarch64-linux-gnu/sysroot"
# Strip Apple-only flags injected by build:macos when cross-compiling from macOS
# (both direct argv flags and lines inside Bazel @params files).
TMP_PARAMS=""
FIRST=1
for arg in "$@"; do
  if [ "$FIRST" -eq 1 ]; then
    set --
    FIRST=0
  fi
  case "$arg" in
    -fexperimental-library)
      ;;
    @*)
      pf="${{arg#@}}"
      if [ -f "$pf" ] && grep -qx -- '-fexperimental-library' "$pf"; then
        tmp_pf="$(mktemp "${{TMPDIR:-/tmp}}/sc_params.XXXXXX")"
        grep -vx -- '-fexperimental-library' "$pf" > "$tmp_pf" || true
        TMP_PARAMS="$TMP_PARAMS $tmp_pf"
        set -- "$@" "@$tmp_pf"
      else
        set -- "$@" "$arg"
      fi
      ;;
    *)
      set -- "$@" "$arg"
      ;;
  esac
done
if [ -z "$TMP_PARAMS" ]; then
  exec "$TOOLCHAIN_ROOT/bin/{tool}" "$@" "--sysroot=$SYSROOT"
fi
rc=0
"$TOOLCHAIN_ROOT/bin/{tool}" "$@" "--sysroot=$SYSROOT" || rc=$?
for tmp_pf in $TMP_PARAMS; do
  rm -f "$tmp_pf"
done
exit "$rc"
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
            "wrappers/**",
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

def _systemcore_toolchain_repo_impl(rctx):
    rctx.download_and_extract(
        url = rctx.attr.url,
        sha256 = rctx.attr.sha256,
        stripPrefix = "systemcore",
    )
    rctx.file(
        "wrappers/gcc_wrapper.sh",
        content = _WRAPPER_TEMPLATE.format(tool = SYSTEMCORE_TOOL_PREFIX + "gcc"),
        executable = True,
    )
    rctx.file(
        "wrappers/cpp_wrapper.sh",
        content = _WRAPPER_TEMPLATE.format(tool = SYSTEMCORE_TOOL_PREFIX + "cpp"),
        executable = True,
    )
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

_HOST_SYSTEM_NAMES = {
    "linux_x86_64": "x86_64-unknown-linux-gnu",
    "linux_aarch64": "aarch64-unknown-linux-gnu",
    "macos_arm64": "arm64-apple-darwin",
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

systemcore_toolchain_ext = module_extension(
    implementation = _systemcore_toolchain_ext_impl,
)
