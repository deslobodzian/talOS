#!/usr/bin/env python3
"""Unified cross-platform talOS developer environment setup (macOS, Linux, Windows).

Replaces `tools/setup.sh` and `tools/setup.ps1`. Checks and optionally installs
prerequisites for building, testing, simulating, and deploying talOS and FRC
robot repositories, AND installs the zero-dependency `talos-cli` Python package
(`robot`, `talos-workspace-status`, `talos-ssh-askpass`) onto PATH.

Usage:
  python3 tools/setup.py [--check] [--yes] [--no-studio] [--no-lint] [--no-cli] [--verify]
  python  talos\\tools\\setup.py [--check] [--yes] [--no-studio] [--no-lint] [--no-cli]
  robot setup [--check] [--yes] [--no-studio] [--no-lint] [--no-cli] [--verify]

Strictly Python 3.9+ stdlib syntax.
"""

import argparse
import hashlib
import importlib.util
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import urllib.request
from typing import Callable, Dict, List, Optional, Tuple

# Pins. Bazel itself, Python 3.11, Node 22.14.0 and pnpm inside Bazel are
# hermetic (MODULE.bazel); these are the tools that live outside it.
# CI (.github/workflows/continuous-integration.yaml) reads BUILDIFIER_VERSION
# and BUILDIFIER_SHA256_amd64 from these lines, and scripts/build-ci-image.sh
# reads BAZELISK_*, BUILDIFIER_*, PNPM_VERSION, and NODE_MAJOR.
BAZELISK_VERSION = "v1.30.0"
BUILDIFIER_VERSION = "8.2.1"
BAZELISK_SHA256_amd64 = "a248ae2b2b62b5baebb748f6fba7203bff1a27e5d01b55399a8406744cb539e8"
BAZELISK_SHA256_arm64 = "b2bcc040c213b44586b121bda6d983c35df121b917c3a7a66fb16f2fa0df1a4f"
BUILDIFIER_SHA256_amd64 = "6ceb7b0ab7cf66fceccc56a027d21d9cc557a7f34af37d2101edb56b92fcfa1a"
BUILDIFIER_SHA256_arm64 = "3baa1cf7eb41d51f462fdd1fff3a6a4d81d757275d05b2dd5f48671284e9a1a5"
PNPM_VERSION = "9.15.9"
NODE_MAJOR = 22
LLVM_MAJOR = 18
GCC_MIN = 13

ROBOT_CONFIG = "bench/main_processor/configuration/robot.toml"
MIN_MACOS_VERSION = (13, 4)
MIN_PYTHON_VERSION = (3, 9)
CLI_COMMANDS = ("robot", "talos-workspace-status", "talos-ssh-askpass")


def _release_sha(tool: str, arch: str) -> str:
    return {
        ("bazelisk", "amd64"): BAZELISK_SHA256_amd64,
        ("bazelisk", "arm64"): BAZELISK_SHA256_arm64,
        ("buildifier", "amd64"): BUILDIFIER_SHA256_amd64,
        ("buildifier", "arm64"): BUILDIFIER_SHA256_arm64,
    }.get((tool, arch), "")


def _normalize_arch() -> str:
    m = platform.machine().lower()
    if m in ("x86_64", "amd64"):
        return "amd64"
    if m in ("aarch64", "arm64"):
        return "arm64"
    return m


def _capture(argv: List[str], env: Optional[Dict[str, str]] = None) -> Tuple[int, str, str]:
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


def _is_bazelisk(path: str) -> bool:
    real = os.path.realpath(path)
    if "bazelisk" in os.path.basename(real).lower():
        return True
    try:
        with open(real, "rb") as fh:
            data = fh.read()
        return b"BAZELISK_SKIP_WRAPPER" in data
    except OSError:
        return False


def _load_win_module():
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)), "setup_win.py")
    spec = importlib.util.spec_from_file_location("_talos_setup_win", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _read_clang18_version(root: str) -> str:
    clang18_path = os.path.join(root, "tools", "clang18.sh")
    try:
        with open(clang18_path, encoding="utf-8") as fh:
            for line in fh:
                m = re.match(r'^CLANG18_VERSION="([^"]+)"', line.strip())
                if m:
                    return m.group(1)
    except OSError:
        pass
    return "18.1.8"


class SetupRunner:
    def __init__(self, root: str, args: argparse.Namespace) -> None:
        self.root = os.path.realpath(root)
        self.check = bool(args.check)
        self.yes = bool(args.yes)
        self.studio = not bool(args.no_studio)
        self.lint = not bool(args.no_lint)
        self.cli = not bool(args.no_cli)
        self.verify_flag = bool(args.verify)
        self.arch = _normalize_arch()
        self.orig_path = os.environ.get("PATH", "")
        self.os_kind = ""
        self.pm = ""
        self.distro = ""
        self.apt_updated = False
        self.clt_ok = True
        self.results: List[Tuple[str, str, str]] = []
        self.hints: List[str] = []

    def say(self, msg: str) -> None:
        sys.stdout.write(f"setup: {msg}\n")
        sys.stdout.flush()

    def warn(self, msg: str) -> None:
        sys.stderr.write(f"setup: warning: {msg}\n")
        sys.stderr.flush()

    def die(self, msg: str) -> None:
        sys.stderr.write(f"setup: error: {msg}\n")
        sys.stderr.flush()
        raise SystemExit(1)

    def hint(self, msg: str) -> None:
        if msg not in self.hints:
            self.hints.append(msg)

    def record(self, name: str, status: str, detail: str = "") -> None:
        self.results.append((name, status, detail))

    def run(self, argv: List[str], env: Optional[Dict[str, str]] = None, cwd: Optional[str] = None) -> int:
        if self.check:
            self.die(f"internal: refusing to run under --check: {' '.join(argv)}")
        sys.stdout.write("+ " + " ".join(argv) + "\n")
        sys.stdout.flush()
        proc = subprocess.run(argv, env=env, cwd=cwd, check=False)
        return proc.returncode

    def as_root(self, argv: List[str], env: Optional[Dict[str, str]] = None) -> int:
        if os.name == "nt":
            return self.run(argv, env=env)
        if hasattr(os, "geteuid") and os.geteuid() == 0:
            return self.run(argv, env=env)
        if shutil.which("sudo"):
            return self.run(["sudo", *argv], env=env)
        self.die(f"root needed for: {' '.join(argv)} (install sudo or re-run as root)")
        return 1

    def confirm(self, prompt: str) -> bool:
        if self.yes:
            return True
        if not sys.stdin.isatty():
            return False
        try:
            ans = input(f"setup: {prompt} [y/N] ").strip().lower()
        except EOFError:
            return False
        return ans in ("y", "yes")

    def component(
        self,
        name: str,
        detect_fn: Callable[[], Tuple[str, str]],
        install_fn: Callable[[], bool],
    ) -> None:
        status, detail = detect_fn()
        if status in ("ok", "warn", "skipped"):
            self.record(name, status, detail)
            return
        if self.check:
            self.record(name, status, detail)
            return
        self.say(f"--- {name}: {detail or status} ---")
        if not install_fn():
            self.record(name, "failed", f"install failed; {detail or status}")
            return
        after_status, after_detail = detect_fn()
        if after_status == "ok":
            self.record(name, "installed", after_detail)
        elif after_status == "warn":
            self.record(name, "warn", after_detail)
        else:
            self.record(name, "failed", f"still not acceptable after install: {after_detail}")

    # --- Platform detection --------------------------------------------------

    def detect_os(self) -> None:
        if sys.platform == "win32":
            self.os_kind = "windows"
            self.pm = "winget"
            self.distro = f"Windows {platform.release()}"
            return
        if sys.platform == "darwin":
            self.os_kind = "macos"
            self.pm = "brew"
            rc, out, _ = _capture(["sw_vers", "-productVersion"])
            ver = out.strip() if rc == 0 else platform.mac_ver()[0]
            self.distro = f"macOS {ver}"
            parts = [int(p) for p in ver.split(".")[:2] if p.isdigit()]
            major = parts[0] if len(parts) > 0 else 0
            minor = parts[1] if len(parts) > 1 else 0
            if (major, minor) < MIN_MACOS_VERSION:
                self.die(f"macOS 13.4 or newer is required (C++23 libc++); this is {ver}")
            return
        if sys.platform.startswith("linux"):
            self.os_kind = "linux"
            os_rel = "/etc/os-release"
            if not os.path.isfile(os_rel):
                self.die("no /etc/os-release; cannot tell which package manager to use")
            kv: Dict[str, str] = {}
            with open(os_rel, encoding="utf-8") as fh:
                for line in fh:
                    line = line.strip()
                    if not line or line.startswith("#") or "=" not in line:
                        continue
                    k, v = line.split("=", 1)
                    kv[k] = v.strip().strip('"').strip("'")
            distro_id = kv.get("ID", "")
            like = kv.get("ID_LIKE", "")
            self.distro = kv.get("PRETTY_NAME", distro_id or "Linux")
            tokens = f" {distro_id} {like} "
            if " ubuntu " in tokens or " debian " in tokens:
                self.pm = "apt"
            elif " fedora " in tokens:
                self.pm = "dnf"
            elif " arch " in tokens:
                self.pm = "pacman"
            else:
                self.die(
                    f"unsupported distribution: {self.distro}. Supported: "
                    "Ubuntu 24.04+, Debian 13+, Fedora 39+, Arch (apt/dnf/pacman), "
                    "macOS (brew), Windows 11 (winget)."
                )
            return
        self.die(f"unsupported OS: {sys.platform}")

    # --- Shared package / download helpers -----------------------------------

    def pkg_install(self, packages: List[str]) -> bool:
        if self.pm == "apt":
            if not self.apt_updated:
                if self.as_root(["apt-get", "update"]) != 0:
                    return False
                self.apt_updated = True
            if self.yes:
                env = dict(os.environ, DEBIAN_FRONTEND="noninteractive")
                return self.as_root(["apt-get", "install", "-y", *packages], env=env) == 0
            return self.as_root(["apt-get", "install", *packages]) == 0
        if self.pm == "dnf":
            cmd = ["dnf", "install"] + (["-y"] if self.yes else []) + packages
            return self.as_root(cmd) == 0
        if self.pm == "pacman":
            cmd = ["pacman", "-S", "--needed"] + (["--noconfirm"] if self.yes else []) + packages
            return self.as_root(cmd) == 0
        if self.pm == "brew":
            if not shutil.which("brew"):
                self.warn("Homebrew missing")
                return False
            return self.run(["brew", "install", *packages]) == 0
        return False

    def download_bin(self, url: str, sha: str, dest: str) -> bool:
        if not sha:
            self.warn(f"no pinned sha256 for {url} (arch {self.arch})")
            return False
        tmp_fd, tmp_path = tempfile.mkstemp(prefix="talos-dl-")
        os.close(tmp_fd)
        try:
            self.say(f"downloading {url}")
            urllib.request.urlretrieve(url, tmp_path)
            h = hashlib.sha256()
            with open(tmp_path, "rb") as fh:
                for chunk in iter(lambda: fh.read(65536), b""):
                    h.update(chunk)
            if h.hexdigest().lower() != sha.lower():
                self.warn(f"sha256 mismatch for {url}: got {h.hexdigest()}, want {sha}")
                return False
            os.chmod(tmp_path, 0o755)
            if self.as_root(["mkdir", "-p", os.path.dirname(dest)]) != 0:
                return False
            return self.as_root(["install", "-m", "0755", tmp_path, dest]) == 0
        except OSError as exc:
            self.warn(f"download failed for {url}: {exc}")
            return False
        finally:
            try:
                os.remove(tmp_path)
            except OSError:
                pass

    # --- Shared `robot` CLI package (talos-cli) ------------------------------

    def _python_scripts_dirs(self) -> List[str]:
        dirs: List[str] = []
        for scheme in (None, "nt_user", "posix_user", "osx_framework_user"):
            try:
                p = sysconfig.get_path("scripts") if scheme is None else sysconfig.get_path("scripts", scheme)
            except KeyError:
                p = None
            if p and p not in dirs:
                dirs.append(p)
        exe_dir = os.path.dirname(os.path.abspath(sys.executable))
        for cand in (exe_dir, os.path.join(exe_dir, "Scripts")):
            if cand not in dirs:
                dirs.append(cand)
        return dirs

    def detect_cli(self) -> Tuple[str, str]:
        missing = [cmd for cmd in CLI_COMMANDS if not shutil.which(cmd)]
        if not missing:
            robot_path = shutil.which("robot") or "robot"
            return "ok", f"robot, talos-workspace-status, talos-ssh-askpass ({robot_path})"
        return "missing", f"missing on PATH: {', '.join(missing)}"

    def install_cli(self) -> bool:
        pyproject = os.path.join(self.root, "pyproject.toml")
        if not os.path.isfile(pyproject):
            self.warn(f"pyproject.toml not found at {pyproject}")
            return False
        base_cmd = [
            sys.executable,
            "-m",
            "pip",
            "install",
            "--no-build-isolation",
            "--no-deps",
            "-e",
            self.root,
        ]
        attempts = [
            base_cmd,
            [*base_cmd[:4], "--break-system-packages", *base_cmd[4:]],
            [*base_cmd[:4], "--user", "--break-system-packages", *base_cmd[4:]],
            [*base_cmd[:4], "--user", *base_cmd[4:]],
        ]
        installed = False
        for cmd in attempts:
            if self.run(cmd) == 0:
                installed = True
                break
        if not installed:
            return False

        if shutil.which("pyenv"):
            self.run(["pyenv", "rehash"])

        # Ensure installed console scripts directory is on PATH for this session (and User PATH on Windows).
        for d in self._python_scripts_dirs():
            if os.path.isfile(os.path.join(d, "robot.exe" if os.name == "nt" else "robot")):
                if os.name == "nt":
                    _load_win_module().add_user_path(self, d)
                elif d not in os.environ.get("PATH", "").split(os.pathsep):
                    os.environ["PATH"] = d + os.pathsep + os.environ.get("PATH", "")
                    self.hint(f"Add '{d}' to your shell PATH so `robot` and `talos-workspace-status` are available")
                break
        return True

    # --- macOS components ----------------------------------------------------

    def _load_brew_env(self) -> bool:
        for b in ("/opt/homebrew/bin/brew", "/usr/local/bin/brew"):
            if os.path.isfile(b) and os.access(b, os.X_OK):
                bin_dir = os.path.dirname(b)
                if bin_dir not in os.environ.get("PATH", "").split(os.pathsep):
                    os.environ["PATH"] = bin_dir + os.pathsep + os.environ.get("PATH", "")
                return True
        return False

    def detect_clt(self) -> Tuple[str, str]:
        rc, out, _ = _capture(["xcode-select", "-p"])
        p = out.strip()
        if rc == 0 and p and os.path.isdir(p):
            self.clt_ok = True
            return "ok", p
        self.clt_ok = False
        return "missing", "xcode-select -p: not installed"

    def install_clt(self) -> bool:
        self.run(["xcode-select", "--install"])
        self.die("finish the Command Line Tools installer that just opened, then re-run tools/setup.py")
        return False

    def detect_brew(self) -> Tuple[str, str]:
        if not shutil.which("brew") and not self._load_brew_env():
            return "missing", "brew not found"
        rc, out, _ = _capture(["brew", "--version"])
        first = out.splitlines()[0].strip() if rc == 0 and out.splitlines() else "brew"
        return "ok", first

    def install_brew(self) -> bool:
        if not self.confirm("Homebrew is not installed. Install it from https://brew.sh?"):
            self.hint("Install Homebrew (https://brew.sh) or re-run with --yes")
            return False
        env = dict(os.environ)
        if self.yes:
            if self.run(["sudo", "-v"]) != 0:
                return False
            env["NONINTERACTIVE"] = "1"
        script_rc = self.run(
            ["/bin/bash", "-c", "curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh | /bin/bash"],
            env=env,
        )
        if script_rc != 0 or not self._load_brew_env():
            return False
        brew = shutil.which("brew") or "/opt/homebrew/bin/brew"
        self.hint(f'Add Homebrew to your shell: eval "$({brew} shellenv)" in ~/.zprofile')
        return True

    # --- Linux base tools & C++ compiler -------------------------------------

    def detect_base_linux(self) -> Tuple[str, str]:
        missing = [c for c in ("git", "curl", "unzip", "zip") if not shutil.which(c)]
        if missing:
            return "missing", "missing: " + " ".join(missing)
        _, out, _ = _capture(["git", "--version"])
        ver = out.strip().removeprefix("git version ")
        return "ok", f"git {ver}, curl, unzip, zip"

    def install_base_linux(self) -> bool:
        pkgs = ["git", "curl", "unzip", "zip"]
        if self.pm == "apt":
            pkgs.extend(["ca-certificates", "gnupg"])
        return self.pkg_install(pkgs)

    def detect_cxx_linux(self) -> Tuple[str, str]:
        cxx = os.environ.get("CXX") or "g++"
        if not shutil.which(cxx):
            return "missing", f"{cxx} not found"
        _, out, _ = _capture([cxx, "-dumpfullversion", "-dumpversion"])
        ver = out.strip()
        major_str = ver.split(".", 1)[0]
        if major_str.isdigit() and int(major_str) >= GCC_MIN:
            return "ok", f"{cxx} {ver}"
        detail = f"{cxx} {ver} (need >= {GCC_MIN})"
        if not os.environ.get("CXX"):
            for n in (15, 14, 13):
                if shutil.which(f"g++-{n}"):
                    self.hint(
                        f"Default g++ is {ver}; export CC=gcc-{n} CXX=g++-{n} "
                        f"(e.g. in ~/.bashrc) so Bazel uses g++-{n}"
                    )
                    return "warn", f"{detail}; g++-{n} present"
        self.hint(
            f"GCC >= {GCC_MIN} is required (C++23: std::format, std::jthread); "
            f"found {cxx} {ver} on {self.distro}."
        )
        return "wrong-version", detail

    def install_cxx_linux(self) -> bool:
        cxx = os.environ.get("CXX") or "g++"
        if shutil.which(cxx):
            return False
        if self.pm == "apt":
            return self.pkg_install(["build-essential"])
        if self.pm == "dnf":
            return self.pkg_install(["gcc-c++", "make"])
        if self.pm == "pacman":
            return self.pkg_install(["base-devel"])
        return False

    # --- POSIX Python, Bazelisk, Node, pnpm, LLVM 18, Buildifier -------------

    def detect_python_posix(self) -> Tuple[str, str]:
        py = shutil.which("python3")
        if not py:
            return "missing", "python3 not found"
        if self.os_kind == "macos" and not self.clt_ok and py == "/usr/bin/python3":
            return "missing", "needs Xcode Command Line Tools"
        rc, out, _ = _capture([py, "-c", 'import sys; print("%d.%d.%d" % sys.version_info[:3])'])
        ver = out.strip()
        if rc != 0 or not ver:
            return "missing", "python3 does not run"
        rc_ok, _, _ = _capture([py, "-c", f"import sys; sys.exit(sys.version_info < {MIN_PYTHON_VERSION!r})"])
        if rc_ok != 0:
            return "wrong-version", f"python {ver} (need >= {MIN_PYTHON_VERSION[0]}.{MIN_PYTHON_VERSION[1]})"
        return "ok", f"python {ver}"

    def install_python_posix(self) -> bool:
        pkg = "python" if self.pm in ("pacman", "brew") else "python3"
        return self.pkg_install([pkg])

    def detect_bazel_posix(self) -> Tuple[str, str]:
        pin_path = os.path.join(self.root, ".bazelversion")
        pin = "?"
        try:
            with open(pin_path, encoding="utf-8") as fh:
                pin = fh.read().strip() or "?"
        except OSError:
            pass
        p = shutil.which("bazel")
        if not p:
            return "missing", "bazel not on PATH"
        if _is_bazelisk(p):
            return "ok", f"bazelisk at {p} (runs Bazel {pin} from .bazelversion)"
        return "wrong-version", f"{p} is not bazelisk (.bazelversion pins {pin})"

    def install_bazel_posix(self) -> bool:
        if self.os_kind == "macos":
            return self.pkg_install(["bazelisk"])
        dest = "/usr/local/bin/bazel"
        if os.path.exists(dest) and not _is_bazelisk(dest):
            if not self.confirm(f"replace non-bazelisk {dest} with bazelisk?"):
                self.hint(f"Remove the plain Bazel at {dest}; bazelisk must be 'bazel'")
                return False
        url = f"https://github.com/bazelbuild/bazelisk/releases/download/{BAZELISK_VERSION}/bazelisk-linux-{self.arch}"
        if not self.download_bin(url, _release_sha("bazelisk", self.arch), dest):
            return False
        found = shutil.which("bazel")
        if found and os.path.realpath(found) != os.path.realpath(dest):
            self.hint(f"'bazel' resolves to {found} ahead of {dest}; remove it or fix PATH")
        return True

    def _use_node_keg(self) -> None:
        if self.os_kind != "macos" or not shutil.which("brew"):
            return
        rc, out, _ = _capture(["brew", "--prefix", f"node@{NODE_MAJOR}"])
        if rc != 0 or not out.strip():
            return
        keg = os.path.join(out.strip(), "bin")
        if not (os.path.isfile(os.path.join(keg, "node")) and os.access(os.path.join(keg, "node"), os.X_OK)):
            return
        if keg not in os.environ.get("PATH", "").split(os.pathsep):
            os.environ["PATH"] = keg + os.pathsep + os.environ.get("PATH", "")
        if keg not in self.orig_path.split(os.pathsep):
            self.hint(f'node@{NODE_MAJOR} is keg-only: add \'export PATH="{keg}:$PATH"\' to your shell profile')

    def detect_node_posix(self) -> Tuple[str, str]:
        self._use_node_keg()
        if not shutil.which("node"):
            return "missing", "node not found"
        _, out, _ = _capture(["node", "--version"])
        raw = out.strip()
        ver = raw.lstrip("v")
        major_str = ver.split(".", 1)[0]
        if major_str.isdigit() and int(major_str) >= NODE_MAJOR:
            return "ok", f"node {raw}"
        return "wrong-version", f"node v{ver} (need >= {NODE_MAJOR})"

    def install_node_posix(self) -> bool:
        if self.pm in ("apt", "dnf"):
            host = "rpm.nodesource.com" if self.pm == "dnf" else "deb.nodesource.com"
            tmp_fd, tmp_path = tempfile.mkstemp(prefix="talos-node-")
            os.close(tmp_fd)
            try:
                urllib.request.urlretrieve(f"https://{host}/setup_{NODE_MAJOR}.x", tmp_path)
                if os.path.getsize(tmp_path) == 0:
                    return False
                if self.as_root(["bash", tmp_path]) != 0:
                    return False
                return self.pkg_install(["nodejs"])
            except OSError:
                return False
            finally:
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass
        if self.pm == "pacman":
            return self.pkg_install(["nodejs-lts-jod", "npm"])
        if self.pm == "brew":
            return self.pkg_install([f"node@{NODE_MAJOR}"])
        return False

    def detect_pnpm_posix(self) -> Tuple[str, str]:
        if not shutil.which("node"):
            return "missing", "needs node"
        p = shutil.which("pnpm")
        if not p:
            return "missing", "pnpm not on PATH (corepack not enabled)"
        real = os.path.realpath(p)
        if "corepack" in real:
            xdg = os.environ.get("XDG_CACHE_HOME") or os.path.join(os.path.expanduser("~"), ".cache")
            cp_home = os.environ.get("COREPACK_HOME") or os.path.join(xdg, "node", "corepack")
            lkg = os.path.join(cp_home, "lastKnownGood.json")
            try:
                with open(lkg, encoding="utf-8") as fh:
                    data = json.load(fh)
                pinned = str(data.get("pnpm", ""))
                if pinned == PNPM_VERSION or pinned.startswith(PNPM_VERSION + "+"):
                    return "ok", f"pnpm {PNPM_VERSION} via corepack"
            except (OSError, ValueError):
                pass
            return "wrong-version", f"corepack pnpm not pinned to {PNPM_VERSION}"
        _, out, _ = _capture(["pnpm", "--version"])
        ver = out.strip()
        if ver == PNPM_VERSION:
            return "ok", f"pnpm {ver} at {p}"
        return "wrong-version", f"pnpm {ver} at {p} (want {PNPM_VERSION} via corepack)"

    def _node_dir_run(self, tool: str, args: List[str]) -> int:
        exe = shutil.which(tool)
        if not exe:
            return 1
        if os.access(os.path.dirname(exe), os.W_OK):
            return self.run([exe, *args])
        return self.as_root([exe, *args])

    def install_pnpm_posix(self) -> bool:
        if not shutil.which("node"):
            return False
        if not shutil.which("corepack"):
            if not shutil.which("npm"):
                self.warn(f"neither corepack nor npm found; reinstall Node {NODE_MAJOR}")
                return False
            if self._node_dir_run("npm", ["install", "-g", "corepack"]) != 0:
                return False
        if self._node_dir_run("corepack", ["enable"]) != 0:
            return False
        env = dict(os.environ, COREPACK_ENABLE_DOWNLOAD_PROMPT="0")
        return self.run(["corepack", "prepare", f"pnpm@{PNPM_VERSION}", "--activate"], env=env) == 0

    def detect_llvm_posix(self) -> Tuple[str, str]:
        xdg = os.environ.get("XDG_CACHE_HOME") or os.path.join(os.path.expanduser("~"), ".cache")
        home = os.path.join(xdg, "talos", "clang-18")
        want_ver = _read_clang18_version(self.root)
        cf = os.path.join(home, "venv", "bin", "clang-format")
        ct = os.path.join(home, "venv", "bin", "clang-tidy")
        vf = os.path.join(home, "version")
        try:
            with open(vf, encoding="utf-8") as fh:
                got_ver = fh.read().strip()
        except OSError:
            got_ver = ""
        if (
            os.path.isfile(cf)
            and os.access(cf, os.X_OK)
            and os.path.isfile(ct)
            and os.access(ct, os.X_OK)
            and got_ver == want_ver
        ):
            return "ok", f"clang-format/clang-tidy {want_ver} ({home})"
        return "missing", f"clang-format/clang-tidy {want_ver} wheels not installed"

    def install_llvm_posix(self) -> bool:
        if not (shutil.which("uv") or shutil.which("python3")):
            self.warn("need uv or python3 for the clang wheels")
            return False
        clang18_path = os.path.join(self.root, "tools", "clang18.sh")
        # Pass clang18_path via positional $1 (never interpolated into shell code, REQ-OPS-15).
        return self.run(["bash", "-c", '. "$1" && clang18_setup', "_", clang18_path]) == 0

    def detect_buildifier_posix(self) -> Tuple[str, str]:
        if not shutil.which("buildifier"):
            return "missing", "buildifier not found"
        _, out, _ = _capture(["buildifier", "--version"])
        ver = "?"
        for line in out.splitlines():
            m = re.match(r"^buildifier version:\s*(\S+)", line.strip())
            if m:
                ver = m.group(1)
                break
        if ver == BUILDIFIER_VERSION:
            return "ok", f"buildifier {ver}"
        detail = f"buildifier {ver} (CI uses {BUILDIFIER_VERSION})"
        if self.os_kind == "macos":
            return "warn", detail
        return "wrong-version", detail

    def install_buildifier_posix(self) -> bool:
        if self.os_kind == "macos":
            return self.pkg_install(["buildifier"])
        url = (
            f"https://github.com/bazelbuild/buildtools/releases/download/"
            f"v{BUILDIFIER_VERSION}/buildifier-linux-{self.arch}"
        )
        return self.download_bin(url, _release_sha("buildifier", self.arch), "/usr/local/bin/buildifier")

    # --- Verify & summary ----------------------------------------------------

    def verify_build(self) -> bool:
        cfg_path = os.path.join(self.root, ROBOT_CONFIG)
        sub_dir = os.path.join(os.path.dirname(cfg_path), "subsystems")
        labels = {"//talOS/bridge:hardware_node"}
        files = [cfg_path]
        if os.path.isdir(sub_dir):
            for name in sorted(os.listdir(sub_dir)):
                if name.endswith(".toml"):
                    files.append(os.path.join(sub_dir, name))
        for fp in files:
            try:
                with open(fp, encoding="utf-8") as fh:
                    for raw in fh:
                        line = raw.split("#", 1)[0]
                        for m in re.finditer(r'node\s*=\s*"(//[^"]+)"', line):
                            labels.add(m.group(1))
            except OSError:
                pass
        if self.run(["bazel", "build", "//talOS/launcher:launcher", *sorted(labels)], cwd=self.root) != 0:
            return False
        return (
            self.run(
                ["bazel", "run", "//talOS/launcher:launcher", "--", "--config", cfg_path, "--describe-only"],
                cwd=self.root,
            )
            == 0
        )

    def print_summary(self) -> int:
        sys.stdout.write(f"\n{'COMPONENT':<22} {'STATUS':<14} DETAIL\n")
        sys.stdout.write(f"{'---------':<22} {'------':<14} ------\n")
        bad = 0
        for name, status, detail in self.results:
            if status in ("missing", "wrong-version", "failed"):
                bad += 1
            sys.stdout.write(f"{name:<22} {status:<14} {detail}\n")
        if self.hints:
            sys.stdout.write("\nNotes:\n")
            for h in self.hints:
                sys.stdout.write(f"  - {h}\n")
        if bad > 0:
            if self.check:
                sys.stdout.write(
                    f"\n{bad} component(s) need attention; run tools/setup.py without --check to install them.\n"
                )
            else:
                sys.stdout.write(f"\n{bad} component(s) failed; see above and README.md.\n")
            sys.stdout.flush()
            return 1
        sys.stdout.write("\nReady! From your robot repository:\n")
        sys.stdout.write("  robot deploy --dry-run         # verify SystemCore deploy plan\n")
        sys.stdout.write("  robot deploy                   # cross-compile & deploy to SystemCore\n")
        sys.stdout.write("  robot sim                      # run simulation + Studio\n")
        sys.stdout.write("  robot lint                     # run source & commissioning lints\n")
        sys.stdout.write("  bazel test --config=fast //... # run fast unit test suite\n")
        sys.stdout.flush()
        return 0

    def execute(self) -> int:
        self.detect_os()
        check_suffix = ", check only" if self.check else ""
        self.say(f"{self.distro} ({self.os_kind}/{self.arch}, {self.pm}){check_suffix}")

        if self.os_kind == "windows":
            _load_win_module().run_windows_setup(
                self,
                min_python_version=MIN_PYTHON_VERSION,
                bazelisk_version=BAZELISK_VERSION,
                node_major=NODE_MAJOR,
                pnpm_version=PNPM_VERSION,
            )
        else:
            if self.os_kind == "linux":
                try:
                    with open("/proc/version", encoding="utf-8") as fh:
                        if "microsoft" in fh.read().lower() and self.root.startswith("/mnt/"):
                            self.warn(
                                f"repo is on the Windows filesystem ({self.root}); "
                                "Bazel is much faster on a clone inside the WSL home"
                            )
                except OSError:
                    pass
            if self.os_kind == "macos":
                self.component("xcode clt", self.detect_clt, self.install_clt)
                self.component("homebrew", self.detect_brew, self.install_brew)
            else:
                self.component("git/curl/unzip/zip", self.detect_base_linux, self.install_base_linux)
                self.component("c++ compiler", self.detect_cxx_linux, self.install_cxx_linux)
            self.component("python3", self.detect_python_posix, self.install_python_posix)
            self.component("bazel (bazelisk)", self.detect_bazel_posix, self.install_bazel_posix)
            if self.studio:
                self.component(f"node {NODE_MAJOR}", self.detect_node_posix, self.install_node_posix)
                self.component(f"pnpm {PNPM_VERSION}", self.detect_pnpm_posix, self.install_pnpm_posix)
            else:
                self.record("studio node/pnpm", "skipped", "--no-studio")
            if self.lint:
                self.component(f"clang-format/tidy {LLVM_MAJOR}", self.detect_llvm_posix, self.install_llvm_posix)
                self.component("buildifier", self.detect_buildifier_posix, self.install_buildifier_posix)
            else:
                self.record("lint tools", "skipped", "--no-lint")
            if self.cli:
                self.component("robot cli", self.detect_cli, self.install_cli)
            else:
                self.record("robot cli", "skipped", "--no-cli")

        if self.verify_flag:
            if self.check:
                self.record("verify", "skipped", "not with --check")
            elif self.verify_build():
                self.record("verify", "ok", f"launcher --describe-only on {ROBOT_CONFIG}")
            else:
                self.record("verify", "failed", "bazel build or --describe-only failed (output above)")

        return self.print_summary()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="setup.py",
        description="Cross-platform talOS developer environment setup (macOS, Linux, Windows).",
    )
    p.add_argument("--check", action="store_true", help="Report component status without installing anything")
    p.add_argument("--yes", "-y", action="store_true", help="Accept prompts non-interactively")
    p.add_argument("--no-studio", action="store_true", help="Skip Node 22 + pnpm checks/install")
    p.add_argument("--no-lint", action="store_true", help="Skip clang-format/clang-tidy 18 and buildifier")
    p.add_argument("--no-cli", action="store_true", help="Skip installing/checking the talos-cli Python package")
    p.add_argument("--verify", action="store_true", help="Build launcher + bench nodes and run --describe-only")
    return p


def main(argv: Optional[List[str]] = None, root: Optional[str] = None) -> int:
    parser = build_parser()
    raw = sys.argv[1:] if argv is None else list(argv)
    args, unknown = parser.parse_known_args(raw)
    if unknown:
        sys.stderr.write(f"setup: error: unknown argument: {unknown[0]}\n")
        return 1
    talos_root = root or os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    return SetupRunner(talos_root, args).execute()


if __name__ == "__main__":
    sys.exit(main())
