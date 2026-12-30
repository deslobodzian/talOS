"""Repository inspection, binary arch verification, SSH config, and workspace rsync.

Strictly Python 3.9+ stdlib syntax.
"""

import ast
import importlib.util
import os
import shutil
import struct
import subprocess
from typing import List, Optional, Tuple

from . import config, transport, web_prebuilt

HEADER_READ_BYTES = 64
MIN_EXECUTABLE_HEADER_BYTES = 20
# Mach-O 64-bit CPU types from <mach/machine.h>:
# CPU_ARCH_ABI64 (0x01000000) | CPU_TYPE_ARM (12) and | CPU_TYPE_X86 (7).
MACHO_CPU_TYPE_ARM64 = 0x0100000C
MACHO_CPU_TYPE_X86_64 = 0x01000007
MACHO_FAT_HEADER_BYTES = 8
MACHO_FAT_ARCH_BYTES = 20
MACHO_MAX_FAT_SLICES = 16
ELF_MACHINE_AARCH64 = 183
ELF_MACHINE_X86_64 = 62

RSYNC_WORKSPACE_EXCLUDES: Tuple[str, ...] = (
    "--exclude", "bazel-*",
    "--exclude", "studio/node_modules",
    "--exclude", "studio/dist",
    "--exclude", ".DS_Store",
)


def discover_sibling_deps(repo_abs: str) -> List[str]:
    module_file = os.path.join(repo_abs, "MODULE.bazel")
    if not os.path.isfile(module_file):
        return []
    parent = os.path.dirname(repo_abs)
    with open(module_file, encoding="utf-8") as f:
        tree = ast.parse(f.read(), filename=module_file)
    seen = set()
    ordered: List[str] = []
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == "local_path_override"):
            continue
        path_val = None
        for kw in node.keywords:
            if kw.arg == "path" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                path_val = kw.value.value
                break
        if not path_val:
            continue
        if os.path.isabs(path_val):
            raise ValueError(f"MODULE.bazel local_path_override uses absolute path {path_val!r}")
        resolved = os.path.realpath(os.path.join(repo_abs, path_val))
        rel = os.path.relpath(resolved, parent)
        if rel == os.pardir or rel.startswith(os.pardir + os.sep):
            raise ValueError(f"MODULE.bazel local_path_override {path_val!r} escapes sibling root {parent}")
        top_dir = os.path.join(parent, rel.split(os.sep, 1)[0])
        if top_dir == repo_abs:
            continue
        if not os.path.isdir(top_dir):
            raise ValueError(f"local_path_override sibling directory does not exist: {top_dir}")
        if top_dir not in seen:
            seen.add(top_dir)
            ordered.append(top_dir)
    return ordered


def discover_studio_web_dir(repo_abs: str) -> Optional[str]:
    module_file = os.path.join(repo_abs, "MODULE.bazel")
    if not os.path.isfile(module_file):
        return None
    with open(module_file, encoding="utf-8") as f:
        tree = ast.parse(f.read(), filename=module_file)
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "studio_web":
            for kw in node.keywords:
                if kw.arg == "path" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                    return os.path.normpath(os.path.join(repo_abs, kw.value.value))
    return None


def _find_talos_dir(repo_abs: str, siblings: List[str], require_qualify: bool = False) -> Optional[str]:
    for cand in [repo_abs, os.path.join(repo_abs, "talos")] + siblings:
        if require_qualify:
            if os.path.isfile(os.path.join(cand, "tools", "mac_qualify.sh")):
                return cand
        elif (os.path.isfile(os.path.join(cand, "studio", "BUILD"))
              or os.path.isfile(os.path.join(cand, "studio", "BUILD.bazel"))
              or os.path.isfile(os.path.join(cand, "tools", "mac_qualify.sh"))):
            return cand
    return None


def talos_bazel_prefix(repo_abs: str) -> str:
    """Return `""` inside a talOS checkout, else `@<talos_repo>` (default `@talos`)."""
    if (os.path.isfile(os.path.join(repo_abs, "talOS", "launcher", "BUILD"))
            or os.path.isfile(os.path.join(repo_abs, "talOS", "launcher", "BUILD.bazel"))):
        return ""
    module_file = os.path.join(repo_abs, "MODULE.bazel")
    if os.path.isfile(module_file):
        try:
            with open(module_file, encoding="utf-8") as fh:
                tree = ast.parse(fh.read(), filename=module_file)
            for node in ast.walk(tree):
                if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)):
                    continue
                if node.func.id == "module":
                    for kw in node.keywords:
                        if kw.arg == "name" and isinstance(kw.value, ast.Constant) and kw.value.value == "talos":
                            return ""
                if node.func.id == "bazel_dep":
                    dep_name = None
                    repo_name = None
                    for kw in node.keywords:
                        if kw.arg == "name" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                            dep_name = kw.value.value
                        elif kw.arg == "repo_name" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                            repo_name = kw.value.value
                    if dep_name == "talos":
                        return f"@{repo_name or 'talos'}"
        except (OSError, SyntaxError):
            pass
    return "@talos"


STUDIO_REQUIRED_FILES: Tuple[str, ...] = ("index.html", "drive.html", "STUDIO_STAMP.txt")


def _studio_web_is_current(studio_web: str, talos_dir: str) -> bool:
    """Return True iff built Studio pages exist and match talOS's source stamp.

    Uses `studio/bridge/webroot_stamp.py` (the same SHA-256 stamp builder as
    `//studio:web_dist` and `studio_web`) and fails closed (returns False so
    the caller rebuilds) whenever any page, stamp, or source input is missing,
    unreadable, malformed, or mismatched.
    """
    for fname in STUDIO_REQUIRED_FILES:
        if not os.path.isfile(os.path.join(studio_web, fname)):
            return False
    stamp_tool = os.path.join(talos_dir, "studio", "bridge", "webroot_stamp.py")
    if not os.path.isfile(stamp_tool):
        return False
    try:
        with open(os.path.join(studio_web, "STUDIO_STAMP.txt"), encoding="utf-8") as fh:
            stamp_text = fh.read()
        spec = importlib.util.spec_from_file_location("_talos_webroot_stamp", stamp_tool)
        if spec is None or spec.loader is None:
            return False
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        actual = mod.parse_stamp(stamp_text)
        if not actual:
            return False
        expected = mod.compute_stamp(talos_dir)
        return bool(expected) and actual == expected
    except Exception:
        return False


WINDOWS_BAZEL_DEFAULT_EXE = r"C:\tools\bazel.exe"


def resolve_bazel_exe() -> str:
    """Resolve the Bazel/Bazelisk executable across POSIX and Windows.

    On Windows, `subprocess.run(["bazel", ...])` fails with WinError 2 if
    `bazel` is a `.cmd`/`.bat` shim, only `bazelisk` is installed, or
    `setup.py` just placed `C:\\tools\\bazel.exe` before the shell restarted.
    """
    if os.name == "nt":
        found = shutil.which("bazel") or shutil.which("bazelisk")
        if found:
            return found
        if os.path.isfile(WINDOWS_BAZEL_DEFAULT_EXE):
            return WINDOWS_BAZEL_DEFAULT_EXE
        raise RuntimeError(
            "bazel not found on PATH; run `python talos\\tools\\setup.py` "
            "and open a new PowerShell window"
        )
    if shutil.which("bazel") is not None:
        return "bazel"
    if shutil.which("bazelisk") is not None:
        return "bazelisk"
    return "bazel"


def _ensure_studio_web_built(repo_abs: str, siblings: List[str], no_studio: bool = False) -> None:
    if no_studio:
        return
    studio_web = discover_studio_web_dir(repo_abs)
    if not studio_web:
        return
    talos_dir = _find_talos_dir(repo_abs, siblings)
    if not talos_dir:
        return
    if _studio_web_is_current(studio_web, talos_dir):
        config.say(f"Studio web pages already up to date ({studio_web})")
        return
    cached = web_prebuilt.fetch_studio_web(talos_dir)
    if cached:
        config.say(f"Studio web pages ready from prebuilt cache ({cached})")
        return
    config.say(f"building //studio:web_dist in {talos_dir}")
    p = subprocess.run([resolve_bazel_exe(), "build", "//studio:web_dist"], cwd=talos_dir)
    if p.returncode != 0:
        raise RuntimeError("failed to build //studio:web_dist")


def check_git_clean(repo_dir: str, allow_dirty: bool, ignore_paths: Optional[set] = None) -> None:
    if allow_dirty:
        return
    p = subprocess.run(["git", "-C", repo_dir, "rev-parse", "--is-inside-work-tree"],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode != 0:
        return
    st = subprocess.run(["git", "-C", repo_dir, "status", "--porcelain"],
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if st.returncode != 0:
        raise RuntimeError(f"git status failed in {repo_dir}")
    ignored = ignore_paths or set()
    dirty: List[str] = []
    suppressed = False
    for raw in st.stdout.splitlines():
        if not raw.strip():
            continue
        path_part = raw[3:].strip()
        if " -> " in path_part:
            path_part = path_part.split(" -> ", 1)[1].strip()
        path_part = path_part.strip('"')
        if path_part in ignored:
            suppressed = True
            continue
        dirty.append(raw)
    if dirty:
        raise RuntimeError(
            f"working tree is dirty in {repo_dir} (commit changes first so the bundle stamps a clean revision, or pass --allow-dirty)"
        )
    if suppressed:
        config.warn("deploy.toml was updated in this run (uncommitted); commit it so future deploys start from a clean tree")


def verify_launcher_binary(launcher_path: str, target_os: str, target_arch: str) -> None:
    with open(launcher_path, "rb") as f:
        hdr = f.read(HEADER_READ_BYTES)
    if len(hdr) < MIN_EXECUTABLE_HEADER_BYTES:
        raise RuntimeError(f"{launcher_path} is too short to be an executable")
    magic = hdr[:4]
    if target_os == "Darwin":
        want_cpu = MACHO_CPU_TYPE_ARM64 if target_arch == "arm64" else MACHO_CPU_TYPE_X86_64
        if magic == b"\xcf\xfa\xed\xfe":
            cputype = struct.unpack("<I", hdr[4:8])[0]
            if cputype == want_cpu:
                return
            raise RuntimeError(f"{launcher_path} Mach-O cputype 0x{cputype:x} != target {target_arch}; use --mode remote-build")
        if magic == b"\xca\xfe\xba\xbe":
            nfat = struct.unpack(">I", hdr[4:8])[0]
            with open(launcher_path, "rb") as f:
                data = f.read(MACHO_FAT_HEADER_BYTES + MACHO_FAT_ARCH_BYTES * min(nfat, MACHO_MAX_FAT_SLICES))
            for i in range(min(nfat, MACHO_MAX_FAT_SLICES)):
                off = MACHO_FAT_HEADER_BYTES + i * MACHO_FAT_ARCH_BYTES
                if off + 4 <= len(data) and struct.unpack(">I", data[off:off + 4])[0] == want_cpu:
                    return
            raise RuntimeError(f"universal binary {launcher_path} lacks {target_arch} slice; use --mode remote-build")
        raise RuntimeError(f"{launcher_path} is not a macOS Mach-O executable; use --mode remote-build")
    if target_os == "Linux":
        if magic != b"\x7fELF":
            raise RuntimeError(f"{launcher_path} is not a Linux ELF executable; use --mode remote-build")
        e_machine = struct.unpack("<H", hdr[18:20])[0]
        want_m = ELF_MACHINE_AARCH64 if target_arch in ("aarch64", "arm64") else ELF_MACHINE_X86_64
        if e_machine != want_m:
            raise RuntimeError(f"{launcher_path} ELF machine {e_machine} != target {target_arch}; use --mode remote-build")


def _find_local_ssh_pubkey() -> Tuple[str, str]:
    ssh_dir = os.path.expanduser("~/.ssh")
    for fn in ("id_ed25519.pub", "id_ecdsa.pub", "id_rsa.pub"):
        p = os.path.join(ssh_dir, fn)
        if os.path.isfile(p):
            with open(p, encoding="utf-8") as f:
                txt = f.read().strip()
            if txt and "\n" not in txt:
                return p, txt
    return "", ""


def _write_or_print_ssh_stanza(alias: str, ip: str, user: str, write_flag: bool) -> None:
    eff_user, bare_host = config._split_user_host(ip, user)
    stanza = f"Host {alias}\n  HostName {bare_host}\n" + (f"  User {eff_user}\n" if eff_user else "")
    if not write_flag:
        config.say("SSH config stanza (add to ~/.ssh/config or re-run with --write-ssh-config):\n" + stanza.rstrip())
        return
    ssh_dir = os.path.expanduser("~/.ssh")
    conf_d = os.path.join(ssh_dir, "config.d")
    os.makedirs(conf_d, mode=0o700, exist_ok=True)
    own_file = os.path.join(conf_d, f"talos-{alias}.conf")
    with open(own_file, "w", encoding="utf-8") as f:
        f.write("# Managed by talOS robot provision\n" + stanza)
    os.chmod(own_file, 0o600)
    main_cfg = os.path.join(ssh_dir, "config")
    inc_line = "Include config.d/talos-*.conf"
    existing = ""
    if os.path.isfile(main_cfg):
        with open(main_cfg, encoding="utf-8") as f:
            existing = f.read()
    if inc_line not in existing.splitlines():
        with open(main_cfg, "w", encoding="utf-8") as f:
            f.write(inc_line + "\n\n" + existing)
        os.chmod(main_cfg, 0o600)
    config.say(f"wrote SSH config snippet {own_file}")


def _sync_workspace_for_remote_build(ssh: transport.SshSession, repo_dir: str) -> List[str]:
    repo_abs = os.path.realpath(repo_dir)
    repo_name = os.path.basename(repo_abs)
    if not config.SAFE_PATH_RE.match(repo_name):
        raise ValueError(f"unsafe repository directory name {repo_name!r}")
    siblings = discover_sibling_deps(repo_abs)
    seen = {repo_name}
    for s in siblings:
        bn = os.path.basename(s)
        if not config.SAFE_PATH_RE.match(bn) or bn in seen:
            raise ValueError(f"invalid or colliding sibling directory name {bn!r}")
        seen.add(bn)

    remote_root = ".cache/talos-remote-build"
    ssh.run_const(["mkdir", "-p", remote_root], check=True)
    excludes = list(RSYNC_WORKSPACE_EXCLUDES)
    config.say(f"syncing {repo_name} -> {ssh.target}:{remote_root}/{repo_name}")
    ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", repo_abs + "/", f"{ssh.target}:{remote_root}/{repo_name}/"])
    for s in siblings:
        bn = os.path.basename(s)
        config.say(f"syncing sibling {bn} -> {ssh.target}:{remote_root}/{bn}")
        ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", s + "/", f"{ssh.target}:{remote_root}/{bn}/"])

    studio_web = discover_studio_web_dir(repo_abs)
    if studio_web and os.path.isfile(os.path.join(studio_web, "index.html")):
        rel_studio = os.path.relpath(studio_web, os.path.dirname(repo_abs)).replace(os.sep, "/")
        if not rel_studio.startswith("..") and config.SAFE_PATH_RE.match(rel_studio):
            r_studio = f"{remote_root}/{rel_studio}"
            ssh.run_const(["mkdir", "-p", r_studio], check=True)
            config.say(f"syncing built Studio pages -> {ssh.target}:{r_studio}")
            ssh.rsync_cmd(["-aL", "--delete", "--", studio_web + "/", f"{ssh.target}:{r_studio}/"])
    return siblings
