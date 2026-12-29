"""Windows 11 developer environment checks and installers for tools/setup.py.

Loaded lazily by tools/setup.py on Windows hosts (REQ-DEV-12).
Strictly Python 3.9+ stdlib syntax.
"""

import os
import re
import shutil
import subprocess
import sys
import urllib.request
from typing import Dict, List, Optional, Tuple


def _capture(
    argv: List[str], env: Optional[Dict[str, str]] = None
) -> Tuple[int, str, str]:
    try:
        proc = subprocess.run(
            argv,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
            check=False,
        )
        return proc.returncode, proc.stdout, proc.stderr
    except OSError as exc:
        return 127, "", str(exc)


def _is_admin() -> bool:
    try:
        import ctypes

        return bool(ctypes.windll.shell32.IsUserAnAdmin())  # type: ignore[attr-defined]
    except Exception:
        return False


def _reg_dword(subkey: str, value_name: str) -> Optional[int]:
    import winreg  # type: ignore[import-not-found]

    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, subkey) as key:
            val, _ = winreg.QueryValueEx(key, value_name)
            return int(val)
    except OSError:
        return None


def _set_hklm_dword(subkey: str, value_name: str, value: int) -> bool:
    import winreg  # type: ignore[import-not-found]

    try:
        with winreg.CreateKey(winreg.HKEY_LOCAL_MACHINE, subkey) as key:
            winreg.SetValueEx(key, value_name, 0, winreg.REG_DWORD, value)
        return True
    except OSError:
        return False


def _broadcast_env_change() -> None:
    """Notify Windows shells (Explorer/Terminal) of HKCU\\Environment updates."""
    try:
        import ctypes

        hwnd_broadcast = 0xFFFF
        wm_settingchange = 0x001A
        smto_abortifhung = 0x0002
        ctypes.windll.user32.SendMessageTimeoutW(  # type: ignore[attr-defined]
            hwnd_broadcast,
            wm_settingchange,
            0,
            "Environment",
            smto_abortifhung,
            2000,
            None,
        )
    except Exception:
        pass


def _set_user_env(runner, name: str, value: str) -> None:
    import winreg  # type: ignore[import-not-found]

    os.environ[name] = value
    try:
        with winreg.CreateKey(winreg.HKEY_CURRENT_USER, "Environment") as key:
            winreg.SetValueEx(key, name, 0, winreg.REG_SZ, value)
        _broadcast_env_change()
    except OSError as exc:
        runner.warn(f"could not persist User env {name}: {exc}")


def add_user_path(runner, directory: str) -> None:
    import winreg  # type: ignore[import-not-found]

    changed = False
    try:
        with winreg.CreateKey(winreg.HKEY_CURRENT_USER, "Environment") as key:
            try:
                current, reg_type = winreg.QueryValueEx(key, "Path")
            except OSError:
                current, reg_type = "", winreg.REG_EXPAND_SZ
            parts = [p for p in str(current).split(";") if p]
            if not any(
                os.path.normcase(p) == os.path.normcase(directory) for p in parts
            ):
                parts.append(directory)
                winreg.SetValueEx(key, "Path", 0, reg_type, ";".join(parts))
                changed = True
    except OSError as exc:
        runner.warn(f"could not persist User PATH entry {directory}: {exc}")
    if changed:
        _broadcast_env_change()
    cur_env = os.environ.get("PATH", "").split(";")
    if not any(
        os.path.normcase(p) == os.path.normcase(directory) for p in cur_env if p
    ):
        os.environ["PATH"] = directory + ";" + os.environ.get("PATH", "")


def _install_winget(runner, pkg_id: str, override: str = "") -> bool:
    if not shutil.which("winget"):
        runner.warn(f"winget not found; install {pkg_id} manually.")
        return False
    cmd = [
        "winget",
        "install",
        "--id",
        pkg_id,
        "-e",
        "--source",
        "winget",
        "--accept-package-agreements",
        "--accept-source-agreements",
    ]
    if runner.yes:
        cmd.append("--silent")
    if override:
        cmd.extend(["--override", override])
    return runner.run(cmd) == 0


def detect_dev_mode() -> Tuple[str, str]:
    val = _reg_dword(
        r"SOFTWARE\Microsoft\Windows\CurrentVersion\AppModelUnlock",
        "AllowDevelopmentWithoutDevLicense",
    )
    if val == 1:
        return "ok", "AllowDevelopmentWithoutDevLicense=1"
    return (
        "missing",
        "Developer Mode disabled (required for Bazel/rules_python symlinks)",
    )


def install_dev_mode(runner) -> bool:
    if not _is_admin():
        runner.hint(
            "Enable Developer Mode: Settings -> System -> For developers -> Developer Mode "
            "(or re-run `python talos\\tools\\setup.py` as Administrator), then reboot."
        )
        return False
    ok = _set_hklm_dword(
        r"SOFTWARE\Microsoft\Windows\CurrentVersion\AppModelUnlock",
        "AllowDevelopmentWithoutDevLicense",
        1,
    )
    if ok:
        runner.hint(
            "Developer Mode was newly enabled; reboot Windows once before running Bazel."
        )
    return ok


def detect_long_paths() -> Tuple[str, str]:
    val = _reg_dword(
        r"SYSTEM\CurrentControlSet\Control\FileSystem",
        "LongPathsEnabled",
    )
    if val == 1:
        return "ok", "LongPathsEnabled=1"
    return "missing", "LongPathsEnabled is not 1"


def install_long_paths(runner) -> bool:
    if not _is_admin():
        runner.hint(
            r"Enable Win32 Long Paths (as Admin): reg add "
            r"HKLM\SYSTEM\CurrentControlSet\Control\FileSystem /v LongPathsEnabled /t REG_DWORD /d 1 /f"
        )
        return False
    return _set_hklm_dword(
        r"SYSTEM\CurrentControlSet\Control\FileSystem",
        "LongPathsEnabled",
        1,
    )


def _find_git_bash() -> Optional[str]:
    candidates = [
        os.environ.get("BAZEL_SH", ""),
        r"C:\Program Files\Git\usr\bin\bash.exe",
        r"C:\Program Files\Git\bin\bash.exe",
        r"C:\Program Files (x86)\Git\usr\bin\bash.exe",
    ]
    for cand in candidates:
        if cand and os.path.isfile(cand):
            return cand
    return None


def detect_git(runner) -> Tuple[str, str]:
    if not shutil.which("git"):
        return "missing", "git not on PATH"
    _, out, _ = _capture(["git", "--version"])
    ver = out.strip().removeprefix("git version ")
    bash = _find_git_bash()
    if not bash:
        return "missing", f"git {ver} found, but Git Bash (bash.exe) not found"
    if not os.environ.get("BAZEL_SH") or not os.path.isfile(
        os.environ.get("BAZEL_SH", "")
    ):
        if not runner.check:
            _set_user_env(runner, "BAZEL_SH", bash)
        else:
            runner.hint(f"Set User environment variable BAZEL_SH={bash}")
            return "warn", f"git {ver}; BAZEL_SH unset (found {bash})"
    return "ok", f"git {ver} (BAZEL_SH={bash})"


def install_git(runner) -> bool:
    if not _install_winget(runner, "Git.Git"):
        return False
    bash = _find_git_bash()
    if bash:
        _set_user_env(runner, "BAZEL_SH", bash)
    add_user_path(runner, r"C:\Program Files\Git\cmd")
    return True


def detect_python(min_python_version: Tuple[int, int]) -> Tuple[str, str]:
    ver = "%d.%d.%d" % sys.version_info[:3]
    if sys.version_info >= min_python_version:
        return "ok", f"{sys.executable} ({ver})"
    return (
        "wrong-version",
        f"Python {ver} (need >= {min_python_version[0]}.{min_python_version[1]})",
    )


def detect_bazel(runner) -> Tuple[str, str]:
    p = shutil.which("bazel")
    if p:
        return "ok", p
    p2 = shutil.which("bazelisk")
    if p2:
        runner.hint(f"bazelisk is at {p2}; ensure 'bazel.exe' is on PATH")
        return "warn", f"bazelisk at {p2} (no 'bazel' shim)"
    return "missing", "bazel / bazelisk not on PATH"


def install_bazel(runner, bazelisk_version: str) -> bool:
    tools_dir = r"C:\tools"
    os.makedirs(tools_dir, exist_ok=True)
    dest = os.path.join(tools_dir, "bazel.exe")
    url = (
        f"https://github.com/bazelbuild/bazelisk/releases/download/"
        f"{bazelisk_version}/bazelisk-windows-{runner.arch}.exe"
    )
    runner.say(f"downloading {url} -> {dest}")
    try:
        urllib.request.urlretrieve(url, dest)
    except OSError as exc:
        runner.warn(f"failed to download bazelisk: {exc}")
        return False
    add_user_path(runner, tools_dir)
    return os.path.isfile(dest)


def detect_bazel_root() -> Tuple[str, str]:
    rc_path = os.path.join(os.path.expanduser("~"), ".bazelrc")
    if os.path.isfile(rc_path):
        try:
            with open(rc_path, encoding="utf-8") as fh:
                text = fh.read()
            if re.search(r"(?m)^\s*startup\s+--output_user_root=", text):
                return "ok", f"configured in {rc_path}"
        except OSError:
            pass
    return (
        "missing",
        f"no short --output_user_root in {rc_path} (required for Win32 260-char DLL paths)",
    )


def install_bazel_root() -> bool:
    rc_path = os.path.join(os.path.expanduser("~"), ".bazelrc")
    snippet = (
        "\n# Keep Bazel execroot/runfiles paths under Win32 LoadLibrary 260-char MAX_PATH\n"
        "startup --output_user_root=C:/_b\n"
    )
    with open(rc_path, "a", encoding="utf-8") as fh:
        fh.write(snippet)
    return True


def _find_llvm_root(arch: str) -> Optional[str]:
    sub = "ARM64" if arch == "arm64" else "x64"
    candidates = [
        os.environ.get("BAZEL_LLVM", ""),
        rf"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Tools\Llvm\{sub}",
        rf"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\Llvm\{sub}",
        rf"C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Tools\Llvm\{sub}",
        rf"C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Tools\Llvm\{sub}",
        r"C:\Program Files\LLVM",
    ]
    for cand in candidates:
        if cand and os.path.isfile(os.path.join(cand, "bin", "clang-cl.exe")):
            return cand
    return None


def detect_clang_cl(runner) -> Tuple[str, str]:
    vswhere = (
        r"C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe"
    )
    vs_path = ""
    if os.path.isfile(vswhere):
        for comp in (
            "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
            "Microsoft.VisualStudio.Component.VC.Tools.ARM64",
        ):
            rc, out, _ = _capture(
                [
                    vswhere,
                    "-products",
                    "*",
                    "-requires",
                    comp,
                    "-property",
                    "installationPath",
                ]
            )
            if rc == 0 and out.strip():
                vs_path = out.splitlines()[0].strip()
                break
    llvm = _find_llvm_root(runner.arch)
    if not vs_path or not llvm:
        why = []
        if not vs_path:
            why.append("VS 2022 Build Tools (C++ MSVC + Win11 SDK)")
        if not llvm:
            why.append("LLVM clang-cl + lld-link")
        return "missing", "missing: " + ", ".join(why)
    for tool in ("clang-cl.exe", "lld-link.exe", "llvm-lib.exe"):
        if not os.path.isfile(os.path.join(llvm, "bin", tool)):
            return "missing", f"{tool} not found under {llvm}\\bin"
    env_llvm = os.environ.get("BAZEL_LLVM", "")
    if not env_llvm or not os.path.isfile(
        os.path.join(env_llvm, "bin", "clang-cl.exe")
    ):
        if not runner.check:
            _set_user_env(runner, "BAZEL_LLVM", llvm)
        else:
            runner.hint(f"Set User environment variable BAZEL_LLVM={llvm}")
            return "warn", f"clang-cl at {llvm}, but BAZEL_LLVM is unset"
    return "ok", f"VS Build Tools + clang-cl (BAZEL_LLVM={llvm})"


def install_clang_cl(runner) -> bool:
    vc_comp = (
        "--add Microsoft.VisualStudio.Component.VC.Tools.ARM64 "
        "--add Microsoft.VisualStudio.Component.VC.Llvm.Clang "
        "--add Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset"
        if runner.arch == "arm64"
        else "--add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 "
        "--add Microsoft.VisualStudio.Component.VC.Llvm.Clang "
        "--add Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset"
    )
    override = (
        f"--quiet --wait --norestart --add Microsoft.VisualStudio.Workload.VCTools "
        f"--includeRecommended {vc_comp}"
    )
    if not _install_winget(
        runner, "Microsoft.VisualStudio.2022.BuildTools", override=override
    ):
        runner.hint(
            "Install Visual Studio 2022 Build Tools with 'Desktop development with C++' "
            "and 'C++ Clang Compiler for Windows'."
        )
        return False
    llvm = _find_llvm_root(runner.arch)
    if llvm:
        _set_user_env(runner, "BAZEL_LLVM", llvm)
    return bool(llvm)


def _prepend_env_path(directory: str) -> None:
    if not directory or not os.path.isdir(directory):
        return
    cur = os.environ.get("PATH", "").split(";")
    if not any(os.path.normcase(p) == os.path.normcase(directory) for p in cur if p):
        os.environ["PATH"] = directory + ";" + os.environ.get("PATH", "")


def _npm_global_bin_dir() -> str:
    appdata = os.environ.get("APPDATA", "")
    if appdata:
        return os.path.join(appdata, "npm")
    return os.path.join(os.path.expanduser("~"), "AppData", "Roaming", "npm")


def detect_node_pnpm(node_major: int, pnpm_version: str) -> Tuple[str, str]:
    if not shutil.which("node"):
        return "missing", f"node >= {node_major} not found"
    _, out, _ = _capture(["node", "--version"])
    ver = out.strip().lstrip("v")
    major_str = ver.split(".", 1)[0]
    if not (major_str.isdigit() and int(major_str) >= node_major):
        return "wrong-version", f"node v{ver} (need >= {node_major})"
    pnpm_exe = shutil.which("pnpm")
    if not pnpm_exe:
        return "missing", f"node v{ver} found, pnpm {pnpm_version} missing"
    _, pout, _ = _capture([pnpm_exe, "--version"])
    return "ok", f"node v{ver}, pnpm {pout.strip()}"


def install_node_pnpm(runner, pnpm_version: str) -> bool:
    node_dir = r"C:\Program Files\nodejs"
    if not shutil.which("node"):
        if not os.path.isfile(os.path.join(node_dir, "node.exe")):
            if not _install_winget(runner, "OpenJS.NodeJS.LTS"):
                return False
        if os.path.isfile(os.path.join(node_dir, "node.exe")):
            add_user_path(runner, node_dir)
    if not shutil.which("node"):
        _prepend_env_path(node_dir)
    if not shutil.which("node"):
        return False

    npm_bin = _npm_global_bin_dir()
    os.makedirs(npm_bin, exist_ok=True)
    add_user_path(runner, npm_bin)

    npm = shutil.which("npm")
    if npm:
        if runner.run([npm, "install", "-g", f"pnpm@{pnpm_version}"]) == 0:
            return bool(shutil.which("pnpm"))

    corepack = shutil.which("corepack")
    if corepack:
        runner.run([corepack, "enable", "--install-directory", npm_bin])
        env = dict(os.environ, COREPACK_ENABLE_DOWNLOAD_PROMPT="0")
        return (
            runner.run(
                [corepack, "prepare", f"pnpm@{pnpm_version}", "--activate"],
                env=env,
            )
            == 0
        )
    return False


def run_windows_setup(
    runner,
    *,
    min_python_version: Tuple[int, int],
    bazelisk_version: str,
    node_major: int,
    pnpm_version: str,
) -> None:
    runner.component(
        "Developer Mode", detect_dev_mode, lambda: install_dev_mode(runner)
    )
    runner.component(
        "Long Paths", detect_long_paths, lambda: install_long_paths(runner)
    )
    runner.component(
        "Git + BAZEL_SH",
        lambda: detect_git(runner),
        lambda: install_git(runner),
    )
    runner.component(
        "Python 3.9+", lambda: detect_python(min_python_version), lambda: False
    )
    runner.component(
        "Bazelisk",
        lambda: detect_bazel(runner),
        lambda: install_bazel(runner, bazelisk_version),
    )
    runner.component("Bazel Root", detect_bazel_root, install_bazel_root)
    runner.component(
        "VS + clang-cl",
        lambda: detect_clang_cl(runner),
        lambda: install_clang_cl(runner),
    )
    if runner.studio:
        runner.component(
            "Node + pnpm",
            lambda: detect_node_pnpm(node_major, pnpm_version),
            lambda: install_node_pnpm(runner, pnpm_version),
        )
    else:
        runner.record("Node + pnpm", "skipped", "--no-studio")
    if runner.cli:
        runner.component("robot cli", runner.detect_cli, runner.install_cli)
    else:
        runner.record("robot cli", "skipped", "--no-cli")
