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

_WIN_WRAPPER_TEMPLATE = """@echo off\r
setlocal EnableExtensions DisableDelayedExpansion\r
for %%I in ("%~dp0..") do set "TOOLCHAIN_ROOT=%%~fI"\r
set "SYSROOT=%TOOLCHAIN_ROOT%\\aarch64-linux-gnu\\sysroot"\r
set "SYSROOT=%SYSROOT:\\=/%"\r
set "TOOL=%TOOLCHAIN_ROOT%\\bin\\{tool}"\r
set "TMP_PF="\r
\r
REM Fast path: single @params file (compiler_param_file / link params).\r
REM Uses pure cmd.exe (no external findstr, which fails /X on LF-only files\r
REM and may be absent from PATH under --incompatible_strict_action_env).\r
set "ARG1=%~1"\r
if not "%~2"=="" goto :multi_arg\r
if not "%ARG1:~0,1%"=="@" goto :multi_arg\r
set "PF=%ARG1:~1%"\r
if not exist "%PF%" (\r
  "%TOOL%" %* "--sysroot=%SYSROOT%"\r
  exit /b %ERRORLEVEL%\r
)\r
set "TMP_PF=%PF%.sc_filtered"\r
call :filter_param_file "%PF%" "%TMP_PF%"\r
"%TOOL%" "@%TMP_PF%" "--sysroot=%SYSROOT%"\r
set "RC=%ERRORLEVEL%"\r
if exist "%TMP_PF%" del /f /q "%TMP_PF%" >nul 2>&1\r
exit /b %RC%\r
\r
:multi_arg\r
REM Strip MSVC-only flags injected by build:windows when cross-compiling from\r
REM Windows (both direct argv flags and any Bazel @params file).\r
set "ARGS= %* "\r
set "ARGS=%ARGS: /std:c++latest = %"\r
set "ARGS=%ARGS: /EHsc = %"\r
set "ARGS=%ARGS: /O1 = %"\r
set "ARGS=%ARGS: /O1 = %"\r
set "ARGS=%ARGS: /O2 = %"\r
set "ARGS=%ARGS: /O2 = %"\r
set "ARGS=%ARGS: /Od = %"\r
set "ARGS=%ARGS: /Od = %"\r
set "PF="\r
for %%A in (%*) do call :check_param "%%~A"\r
if defined TMP_PF (\r
  call set "ARGS=%%ARGS:@%PF%=@%TMP_PF%%%"\r
)\r
"%TOOL%" %ARGS% "--sysroot=%SYSROOT%"\r
set "RC=%ERRORLEVEL%"\r
if defined TMP_PF if exist "%TMP_PF%" del /f /q "%TMP_PF%" >nul 2>&1\r
exit /b %RC%\r
\r
:check_param\r
set "TOK=%~1"\r
if not "%TOK:~0,1%"=="@" exit /b 0\r
set "CAND=%TOK:~1%"\r
if not exist "%CAND%" exit /b 0\r
set "PF=%CAND%"\r
set "TMP_PF=%CAND%.sc_filtered"\r
call :filter_param_file "%CAND%" "%TMP_PF%"\r
exit /b 0\r
\r
:filter_param_file\r
set "IN_PF=%~1"\r
set "OUT_PF=%~2"\r
(\r
  for /f "usebackq delims=" %%L in ("%IN_PF%") do (\r
    set "LINE=%%L"\r
    call :emit_if_ok\r
  )\r
) > "%OUT_PF%"\r
exit /b 0\r
\r
:emit_if_ok\r
setlocal EnableDelayedExpansion\r
set "CHK=!LINE:"=!"\r
if "!CHK!"=="/std:c++latest" (endlocal & exit /b 0)\r
if "!CHK!"=="/EHsc" (endlocal & exit /b 0)\r
if "!CHK!"=="/O1" (endlocal & exit /b 0)\r
if "!CHK!"=="/O2" (endlocal & exit /b 0)\r
if "!CHK!"=="/Od" (endlocal & exit /b 0)\r
echo(!LINE!\r
endlocal & exit /b 0\r
"""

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
    if rctx.attr.host_name.startswith("windows_"):
        rctx.file(
            "wrappers/gcc_wrapper.cmd",
            content = _WIN_WRAPPER_TEMPLATE.format(tool = SYSTEMCORE_TOOL_PREFIX + "gcc.exe"),
            executable = True,
        )
        rctx.file(
            "wrappers/cpp_wrapper.cmd",
            content = _WIN_WRAPPER_TEMPLATE.format(tool = SYSTEMCORE_TOOL_PREFIX + "cpp.exe"),
            executable = True,
        )
    else:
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
