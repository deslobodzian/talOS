"""Universal WPILib SystemCore cross-compile, deploy, handover, and cleanup engine.

Provides:
- mDNS / `10.TE.AM.2` / USB-C (`172.27.0.1` macOS, `172.26.0.1` Windows)
  auto-discovery for SystemCore hosts.
- Hermetic `--config=release --config=systemcore` cross-compilation and
  full-bundle 64-bit little-endian Linux `aarch64` ELF verification
  (`launcher`, every native binary under `bin/`, and `studio/studio_bridge`).
- WPILib-style factory password auth (`SSH_ASKPASS`, `TALOS_SYSTEMCORE_PASSWORD`)
  and non-strict host-key option (`--strict-host-key` to enforce `known_hosts`).
- Fresh `/opt/talos` initialization, WPILib `robot.service` handover +
  `limelight_canbusconfig.service` boot-race ordering drop-in, atomic
  `deploy.sh install`, `enable-boot`, live Studio HTTP 200 verification, and
  live CAN FD / Phoenix Pro / `hardware_node.log` health reporting via
  `deploy_ui.DeployUI`.
- Full `--cleanup` / `systemcore-cleanup` restoration of stock WPILib
  `robot.service` and `robotCommand`.

Strictly Python 3.9+ stdlib syntax (REQ-OPS-56).
"""

import argparse
from contextlib import contextmanager
import getpass
import os
import secrets
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Callable, Dict, Iterator, List, Optional, Sequence, Tuple

from . import askpass as _askpass, config, deploy_ui, discovery, transport, workspace

TARGET_OS = "Linux"
TARGET_ARCH = "aarch64"
ACCEPTED_REMOTE_ARCHES = frozenset({"aarch64", "arm64"})
SYSTEMCORE_DEFAULT_USER = "systemcore"
SYSTEMCORE_DEFAULT_PASSWORD = "systemcore"
# 5804 avoids SystemCore's built-in limelight_visionserver on TCP 5800.
SYSTEMCORE_DEFAULT_STUDIO_PORT = 5804
SYSTEMCORE_MDNS_HOST = discovery.SYSTEMCORE_MDNS_HOST
SYSTEMCORE_USB_MAC_IP = discovery.SYSTEMCORE_USB_MAC_IP
SYSTEMCORE_USB_WIN_IP = discovery.SYSTEMCORE_USB_WIN_IP
SYSTEMCORE_SSH_PORT = discovery.SSH_PORT
DISCOVERY_PROBE_TIMEOUT_S = discovery.DISCOVERY_PROBE_TIMEOUT_S
PASSWORD_ENV_VAR = "TALOS_SYSTEMCORE_PASSWORD"
COMPANION_PASSWORD_ENV_VAR = "TALOS_COMPANION_PASSWORD"
ASKPASS_SECRET_ENV_VAR = _askpass.ASKPASS_SECRET_ENV_VAR
SYSTEMCORE_BAZEL_FLAGS: Tuple[str, ...] = ("--config=release", "--config=systemcore")
SYSTEMCORE_NO_HOST_KEY_SSH_OPTS: Tuple[str, ...] = (
    "-o", "StrictHostKeyChecking=no",
    "-o", "UserKnownHostsFile=/dev/null",
    "-o", "GlobalKnownHostsFile=/dev/null",
    "-o", "LogLevel=ERROR",
)

ELF_MAGIC = b"\x7fELF"
ELF_CLASS_64 = 2
ELF_DATA_LSB = 1
ELF_MACHINE_AARCH64 = 183
ELF_HEADER_MIN_BYTES = 20
SHEBANG_PREFIX = b"#!"
STAGE_TOKEN_BYTES = 6
SUDO_PROBE_TIMEOUT_S = 10.0
RESTART_TIMEOUT_S = 180.0
VERIFY_TIMEOUT_S = 20
VERIFY_POLL_INTERVAL_S = 0.25
VERIFY_RPC_TIMEOUT_S = 60.0
REV_DISPLAY_LEN = 12
SHA_DISPLAY_LEN = 16

_STUDIO_HTTP_PROBE_SCRIPT = (
    "import json, sys, urllib.request\n"
    "with urllib.request.urlopen(sys.argv[1], timeout=2.0) as resp:\n"
    "    if getattr(resp, 'status', 200) != 200:\n"
    "        sys.exit(1)\n"
    "    data = json.loads(resp.read().decode('utf-8'))\n"
    "    if not isinstance(data, dict):\n"
    "        sys.exit(1)\n"
)

_WPILIB_HANDOVER_SCRIPT = (
    "set -eu\n"
    "if [ -e /etc/systemd/system/robot.service ] || systemctl cat robot.service >/dev/null 2>&1; then\n"
    "  systemctl stop robot.service || true\n"
    "  if systemctl is-active --quiet robot.service; then\n"
    '    echo "robot.service is still active after stop" >&2\n'
    "    exit 1\n"
    "  fi\n"
    "  systemctl disable robot.service || true\n"
    "fi\n"
    "if [ -e /home/systemcore/robotCommand ] && [ ! -e /home/systemcore/robotCommand.wpilib.bak ]; then\n"
    "  cp -a /home/systemcore/robotCommand /home/systemcore/robotCommand.wpilib.bak\n"
    "fi\n"
    # Work around SystemCore 2027.1-beta boot race where limelight_canbusconfig
    # starts before limelight_canbusprocess renames can0..4 -> can_s0..4, leaving
    # /canbus/s2/* unpublished and breaking CANBus::SetSystemcoreCANSpeed().
    "if [ -e /etc/systemd/system/limelight_canbusconfig.service ] && [ -e /etc/systemd/system/limelight_canbusprocess.service ]; then\n"
    "  _drop=/etc/systemd/system/limelight_canbusconfig.service.d/talos-after-canbusprocess.conf\n"
    "  _want='[Unit]\\nAfter=limelight_canbusprocess.service\\nWants=limelight_canbusprocess.service\\n'\n"
    '  if [ ! -f "$_drop" ] || [ "$(cat "$_drop" 2>/dev/null || true)" != "$(printf "$_want")" ]; then\n'
    "    install -d -m 0755 /etc/systemd/system/limelight_canbusconfig.service.d\n"
    '    printf "$_want" > "$_drop"\n'
    '    chmod 0644 "$_drop"\n'
    "    systemctl daemon-reload\n"
    "    systemctl restart limelight_canbusconfig.service || true\n"
    "  fi\n"
    "fi\n"
)

_CLEANUP_SCRIPT = (
    "set -eu\n"
    "systemctl stop talos.service 2>/dev/null || true\n"
    "systemctl disable talos.service 2>/dev/null || true\n"
    "rm -f /etc/systemd/system/talos.service /etc/systemd/system/multi-user.target.wants/talos.service\n"
    "rm -f /etc/systemd/system/limelight_canbusconfig.service.d/talos-after-canbusprocess.conf\n"
    "rmdir /etc/systemd/system/limelight_canbusconfig.service.d 2>/dev/null || true\n"
    "systemctl daemon-reload\n"
    "systemctl reset-failed talos.service 2>/dev/null || true\n"
    "if [ -e /opt/talos ]; then\n"
    "  chmod -R u+w /opt/talos 2>/dev/null || true\n"
    "  rm -rf /opt/talos\n"
    "fi\n"
    'if [ -n "${1:-}" ] && [ "$1" != "/opt/talos" ] && [ "$1" != "/" ] && [ -e "$1" ]; then\n'
    '  chmod -R u+w "$1" 2>/dev/null || true\n'
    '  rm -rf "$1"\n'
    "fi\n"
    "rm -rf /tmp/talos* /tmp/deploy* /dev/shm/talos-* /dev/shm/autonomous.progress /home/systemcore/talos-m1\n"
    "if [ -e /home/systemcore/robotCommand.wpilib.bak ]; then\n"
    "  mv -f /home/systemcore/robotCommand.wpilib.bak /home/systemcore/robotCommand\n"
    "fi\n"
    "if [ -e /etc/systemd/system/robot.service ] || systemctl cat robot.service >/dev/null 2>&1; then\n"
    "  systemctl enable robot.service\n"
    "  systemctl restart robot.service\n"
    "fi\n"
)

def is_systemcore_config(cfg: Dict[str, Any], explicit_flag: bool = False) -> bool:
    """Return True when config/flags clearly indicate a WPILib SystemCore target."""
    if explicit_flag:
        return True
    plat = cfg.get("platform") or "auto"
    if plat == "systemcore":
        return True
    if plat != "auto":
        return False
    addr = str(cfg.get("address") or "").strip().lower()
    user = str(cfg.get("ssh_user") or "").strip().lower()
    if addr == SYSTEMCORE_MDNS_HOST or addr.endswith("@" + SYSTEMCORE_MDNS_HOST):
        return True
    if user == SYSTEMCORE_DEFAULT_USER or addr.startswith(SYSTEMCORE_DEFAULT_USER + "@"):
        return True
    return False


def build_bazel_command(
    verb: str, bundle: str, extra_flags: Sequence[str] = ()
) -> List[str]:
    """Return the exact Bazel invocation for a SystemCore release build or query."""
    return ["bazel", verb, *SYSTEMCORE_BAZEL_FLAGS, *extra_flags, bundle]


def resolve_bundle_dir(repo_abs: str, cquery_stdout: str) -> str:
    """Pick the bundle directory from `bazel cquery --output=files` output."""
    for raw_line in cquery_stdout.splitlines():
        rel_out = raw_line.strip()
        if not rel_out:
            continue
        candidate = os.path.join(repo_abs, rel_out)
        if (
            os.path.isdir(candidate)
            and os.path.isfile(os.path.join(candidate, "run.sh"))
            and os.path.isfile(os.path.join(candidate, "launcher"))
        ):
            return candidate
    return ""


def _is_script(path: str) -> bool:
    with open(path, "rb") as fh:
        return fh.read(len(SHEBANG_PREFIX)) == SHEBANG_PREFIX


def verify_linux_aarch64_elf(binary_path: str) -> None:
    """Fail closed unless `binary_path` is a 64-bit little-endian Linux aarch64 ELF."""
    with open(binary_path, "rb") as fh:
        hdr = fh.read(ELF_HEADER_MIN_BYTES)
    if len(hdr) < ELF_HEADER_MIN_BYTES:
        raise RuntimeError(f"{binary_path} is too short to be an ELF executable")
    if hdr[:4] != ELF_MAGIC:
        raise RuntimeError(
            f"{binary_path} is not a Linux ELF executable (magic={hdr[:4]!r}); "
            "rebuild with --config=systemcore"
        )
    if hdr[4] != ELF_CLASS_64 or hdr[5] != ELF_DATA_LSB:
        raise RuntimeError(
            f"{binary_path} is not 64-bit little-endian ELF "
            f"(class={hdr[4]}, data={hdr[5]})"
        )
    e_machine = struct.unpack("<H", hdr[18:20])[0]
    if e_machine != ELF_MACHINE_AARCH64:
        raise RuntimeError(
            f"{binary_path} ELF machine {e_machine} != aarch64 ({ELF_MACHINE_AARCH64})"
        )


def verify_systemcore_bundle(bundle_dir: str) -> List[str]:
    """Fail-closed check that every native binary in `bundle_dir` is Linux aarch64 ELF."""
    if not os.path.isdir(bundle_dir):
        raise RuntimeError(f"bundle directory does not exist: {bundle_dir}")
    for required in ("run.sh", "launcher", "bundle_manifest.toml"):
        req_path = os.path.join(bundle_dir, required)
        if not os.path.isfile(req_path):
            raise RuntimeError(f"bundle is missing required file {required}: {bundle_dir}")

    checked: List[str] = []
    verify_linux_aarch64_elf(os.path.join(bundle_dir, "launcher"))
    checked.append("launcher")

    bin_dir = os.path.join(bundle_dir, "bin")
    if os.path.isdir(bin_dir):
        for entry in sorted(os.listdir(bin_dir)):
            path = os.path.join(bin_dir, entry)
            if not os.path.isfile(path) or entry.endswith(".repo_mapping"):
                continue
            if _is_script(path):
                continue
            verify_linux_aarch64_elf(path)
            checked.append(f"bin/{entry}")

    studio_bridge = os.path.join(bundle_dir, "studio", "studio_bridge")
    if os.path.isfile(studio_bridge):
        verify_linux_aarch64_elf(studio_bridge)
        checked.append("studio/studio_bridge")

    return checked


def check_remote_is_systemcore(stage0: Dict[str, Any]) -> None:
    """Refuse deploying SystemCore ELF binaries to any non-Linux or non-aarch64 host."""
    remote_os = str(stage0.get("os") or "")
    remote_arch = str(stage0.get("arch") or "")
    if remote_os != TARGET_OS or remote_arch not in ACCEPTED_REMOTE_ARCHES:
        raise RuntimeError(
            f"remote target reports {remote_os or 'unknown'} {remote_arch or 'unknown'}, "
            f"expected {TARGET_OS} {TARGET_ARCH} (WPILib SystemCore); "
            "for a companion host pass `--companion`"
        )


def resolve_ssh_password(
    eff_user: str,
    disable_default_password: bool = False,
    env: Optional[Dict[str, str]] = None,
) -> Optional[str]:
    """Return the SSH password to supply via SSH_ASKPASS, or None for key/TTY auth."""
    if disable_default_password:
        return None
    source_env = os.environ if env is None else env
    if PASSWORD_ENV_VAR in source_env:
        override = source_env[PASSWORD_ENV_VAR]
        return override if override else None
    if eff_user == SYSTEMCORE_DEFAULT_USER:
        return SYSTEMCORE_DEFAULT_PASSWORD
    return None


def _resolve_askpass_executable() -> str:
    """Locate the cross-platform `talos-ssh-askpass` executable (zero .cmd/.sh scripts)."""
    found = shutil.which("talos-ssh-askpass")
    if found:
        return found
    exe_dir = os.path.dirname(os.path.abspath(sys.executable))
    if sys.platform == "win32":
        for cand in (
            os.path.join(exe_dir, "talos-ssh-askpass.exe"),
            os.path.join(exe_dir, "Scripts", "talos-ssh-askpass.exe"),
        ):
            if os.path.isfile(cand):
                return cand
        raise RuntimeError(
            "talos-ssh-askpass not found on PATH; run `python talos\\tools\\setup.py` "
            "or `python -m pip install --no-build-isolation --no-deps -e talos`"
        )
    for cand in (
        os.path.join(exe_dir, "talos-ssh-askpass"),
        os.path.realpath(_askpass.__file__),
    ):
        if os.path.isfile(cand):
            if not os.access(cand, os.X_OK):
                try:
                    os.chmod(cand, os.stat(cand).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
                except OSError:
                    pass
            if os.access(cand, os.X_OK):
                return cand
    raise RuntimeError(
        "talos-ssh-askpass not found on PATH; run `python3 talos/tools/setup.py` "
        "or `python3 -m pip install --no-build-isolation --no-deps -e talos`"
    )


@contextmanager
def ssh_askpass_env(password: Optional[str]) -> Iterator[Optional[str]]:
    """Temporarily configure OpenSSH SSH_ASKPASS via `talos-ssh-askpass`."""
    if password is None:
        yield None
        return

    askpass_path = _resolve_askpass_executable()
    updates = {
        "SSH_ASKPASS": askpass_path,
        "SSH_ASKPASS_REQUIRE": "force",
        "DISPLAY": os.environ.get("DISPLAY") or "none:0",
        ASKPASS_SECRET_ENV_VAR: password,
    }
    saved: Dict[str, Optional[str]] = {k: os.environ.get(k) for k in updates}
    try:
        os.environ.update(updates)
        yield askpass_path
    finally:
        for key, old_val in saved.items():
            if old_val is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = old_val


def open_systemcore_ssh(
    target: str, dry_run: bool = False, strict_host_key: bool = False
) -> transport.SshSession:
    """Open an SshSession, skipping known_hosts checks by default like WPILib."""
    ssh = transport.SshSession(
        target,
        dry_run=dry_run,
        strict_host_key="yes" if strict_host_key else None,
    )
    if not strict_host_key and hasattr(ssh, "ssh_opts"):
        orig_ssh_opts = ssh.ssh_opts
        ssh.ssh_opts = lambda batch=False: list(orig_ssh_opts(batch=batch)) + list(  # type: ignore[method-assign]
            SYSTEMCORE_NO_HOST_KEY_SSH_OPTS
        )
    return ssh


@contextmanager
def open_host_ssh(
    cfg: Dict[str, Any], target: str, dry_run: bool = False
) -> Iterator[transport.SshSession]:
    """Open `target` the way `deploy` does: SystemCore gets no host-key check and factory password auth.

    Reflashing a SystemCore changes its host key, so a `known_hosts` check would
    fail until `ssh-keygen -R`. Other hosts (e.g. the companion) keep OpenSSH's
    `StrictHostKeyChecking=accept-new` host-key verification and optionally
    honor `TALOS_COMPANION_PASSWORD` via `SSH_ASKPASS`.
    """
    if not is_systemcore_config(cfg):
        comp_pw = (
            os.environ.get(COMPANION_PASSWORD_ENV_VAR)
            if cfg.get("role") == "companion"
            else None
        )
        with ssh_askpass_env(comp_pw or None), transport.SshSession(target, dry_run=dry_run) as ssh:
            yield ssh
        return
    eff_user, _ = config._split_user_host(target, cfg["ssh_user"])
    with ssh_askpass_env(resolve_ssh_password(eff_user)), open_systemcore_ssh(
        target, dry_run=dry_run
    ) as ssh:
        yield ssh


def _redact_secret(text: str, secret: Optional[str]) -> str:
    if not secret:
        return text
    return text.replace(secret, "<redacted>")


def _can_sudo_nopasswd(ssh: Any) -> bool:
    probe = ssh.run_const(["sudo", "-n", "true"], timeout=SUDO_PROBE_TIMEOUT_S)
    return probe.returncode == 0


def _run_remote_sudo(
    ssh: Any,
    argv: Sequence[str],
    ssh_password: Optional[str],
    timeout: float = RESTART_TIMEOUT_S,
    nopasswd: Optional[bool] = None,
    check: bool = True,
    error_prefix: str = "remote sudo command failed",
) -> subprocess.CompletedProcess:
    """Run `argv` via remote sudo, probing `sudo -n true` first to avoid double-execution."""
    use_nopasswd = _can_sudo_nopasswd(ssh) if nopasswd is None else nopasswd
    if use_nopasswd:
        res = ssh.run_const(["sudo", "-n", *argv], timeout=timeout)
        if check and res.returncode != 0:
            err = (res.stderr or b"").decode("utf-8", "replace").strip()
            out = (res.stdout or b"").decode("utf-8", "replace").strip()
            detail = err or out or f"exit {res.returncode}"
            raise RuntimeError(f"{error_prefix}: {detail}")
        return res

    pw = ssh_password
    if pw is None:
        if sys.stdin.isatty():
            try:
                pw = getpass.getpass(f"[sudo] password for {ssh.target}: ")
            except EOFError as exc:
                raise RuntimeError("sudo password prompt cancelled (EOF)") from exc
        else:
            raise RuntimeError(
                "non-interactive sudo failed (sudo -n requires NOPASSWD, "
                "an SSH/sudo password, or an interactive terminal)"
            )

    stdin_data = f"{pw}\n".encode("utf-8")
    raw_res = ssh.run_const(
        ["sudo", "-S", "-p", "", *argv],
        stdin_data=stdin_data,
        timeout=timeout,
    )
    pw_bytes = pw.encode("utf-8")
    stdout_bytes = raw_res.stdout or b""
    stderr_bytes = raw_res.stderr or b""
    if pw_bytes:
        stdout_bytes = stdout_bytes.replace(pw_bytes, b"<redacted>")
        stderr_bytes = stderr_bytes.replace(pw_bytes, b"<redacted>")
    res = subprocess.CompletedProcess(
        getattr(raw_res, "args", ["sudo", "-S", "-p", "", *argv]),
        raw_res.returncode,
        stdout_bytes,
        stderr_bytes,
    )
    if check and res.returncode != 0:
        err = _redact_secret(stderr_bytes.decode("utf-8", "replace").strip(), pw)
        out = _redact_secret(stdout_bytes.decode("utf-8", "replace").strip(), pw)
        detail = err or out or f"exit {res.returncode}"
        raise RuntimeError(f"{error_prefix}: {detail}")
    return res


def _ensure_remote_prefix(
    ssh: Any,
    prefix: str,
    eff_user: str,
    ssh_password: Optional[str] = None,
    pause_ui: Optional[Callable[[], None]] = None,
) -> None:
    """Create `<prefix>` (+ bundles/logs) owned by `eff_user` on fresh SystemCore hosts."""
    probe = ssh.run_const(
        ["sh", "-c", 'test -d "$1" && test ! -L "$1" && test -w "$1"', "_", prefix]
    )
    if probe.returncode == 0:
        return
    if pause_ui is not None and ssh_password is None:
        pause_ui()
    _run_remote_sudo(
        ssh,
        [
            "sh",
            "-c",
            'set -e; u="$1"; g="$(id -gn "$u")"; '
            'for d in "$2" "$2/bundles" "$2/logs"; do '
            '[ ! -L "$d" ] || { echo "refusing symlink: $d" >&2; exit 1; }; '
            'install -d -m 0755 -o "$u" -g "$g" "$d"; '
            "done",
            "_",
            eff_user,
            prefix,
        ],
        ssh_password,
        error_prefix=f"failed to initialize {prefix} on SystemCore",
    )


def _enable_boot_and_restart_via_sudo(
    ssh: Any,
    prefix: str,
    eff_user: str,
    ssh_password: Optional[str],
    nopasswd: Optional[bool] = None,
) -> None:
    """Stage `deploy.sh` + `deploy_helper.py` in a private 0700 dir and run enable-boot + restart."""
    with open(config.find_tool_file("deploy.sh"), "rb") as fh:
        deploy_sh_bytes = fh.read()
    with open(config.find_tool_file("deploy_helper.py"), "rb") as fh:
        deploy_helper_bytes = fh.read()

    mkd = ssh.run_const(
        [
            "sh",
            "-c",
            'd="$(mktemp -d /tmp/talos-deploy-XXXXXX)" && chmod 0700 "$d" && printf %s "$d"',
        ],
        check=True,
    )
    remote_dir = (mkd.stdout or b"").decode("utf-8", "replace").strip()
    if not remote_dir:
        raise RuntimeError("failed to create temporary directory on SystemCore for deploy.sh")
    try:
        ssh.run_const(
            ["sh", "-c", 'cat > "$1" && chmod 0700 "$1"', "_", f"{remote_dir}/deploy.sh"],
            stdin_data=deploy_sh_bytes,
            check=True,
        )
        ssh.run_const(
            ["sh", "-c", 'cat > "$1" && chmod 0600 "$1"', "_", f"{remote_dir}/deploy_helper.py"],
            stdin_data=deploy_helper_bytes,
            check=True,
        )
        _run_remote_sudo(
            ssh,
            [
                "sh",
                "-c",
                'set -eu; bash "$1/deploy.sh" enable-boot --prefix "$2" --user "$3" && systemctl restart talos.service',
                "_",
                remote_dir,
                prefix,
                eff_user,
            ],
            ssh_password,
            timeout=RESTART_TIMEOUT_S,
            nopasswd=nopasswd,
            error_prefix="enable-boot/restart failed",
        )
    finally:
        ssh.run_const(["rm", "-rf", "--", remote_dir])


def _verify_studio_http(
    ssh: Any,
    studio_port: int,
    timeout_s: float = VERIFY_TIMEOUT_S,
    poll_interval_s: float = VERIFY_POLL_INTERVAL_S,
    monotonic: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> None:
    """Bounded poll until SystemCore Studio returns HTTP 200 valid JSON on /manifest.json."""
    port = int(studio_port)
    if port <= 0:
        raise ValueError(f"invalid studio_port {studio_port}")
    url = f"http://127.0.0.1:{port}/manifest.json"
    deadline = monotonic() + timeout_s
    while True:
        res = ssh.run_const(
            ["python3", "-I", "-c", _STUDIO_HTTP_PROBE_SCRIPT, url],
            timeout=SUDO_PROBE_TIMEOUT_S,
        )
        if res.returncode == 0:
            return
        last_err = (res.stderr or b"").decode("utf-8", "replace").strip()
        now = monotonic()
        if now >= deadline:
            raise RuntimeError(
                f"Studio on port {port} did not return HTTP 200 valid JSON "
                f"for /manifest.json within {timeout_s}s"
                + (f": {last_err}" if last_err else "")
            )
        sleep(min(poll_interval_s, max(0.0, deadline - now)))


def systemcore_discovery_candidates(team: Optional[int]) -> List[str]:
    """Ordered WPILib SystemCore auto-discovery targets (mDNS, 10.TE.AM.2, USB-C)."""
    return discovery.systemcore_discovery_candidates(team)


def _tcp_ssh_reachable(host: str, timeout_s: float = DISCOVERY_PROBE_TIMEOUT_S) -> bool:
    return discovery._tcp_ssh_reachable(host, timeout_s)


def resolve_systemcore_address(
    configured_address: str,
    host_override: Optional[str],
    team: Optional[int],
    dry_run: bool,
    probe_fn: Callable[[str, float], bool] = discovery._tcp_ssh_reachable,
) -> Tuple[str, Optional[str]]:
    """Resolve `robot.local` / unset address via mDNS with 10.TE.AM.2 and USB-C fallback."""
    return discovery.resolve_systemcore_address(
        configured_address, host_override, team, dry_run, probe_fn=probe_fn
    )


def resolve_host_address(
    cfg: Dict[str, Any],
    host_override: Optional[str],
    dry_run: bool,
) -> Tuple[str, Optional[str]]:
    """Resolve auto-discoverable addresses for SystemCore or companion hosts."""
    if is_systemcore_config(cfg):
        return resolve_systemcore_address(
            cfg["address"], host_override, cfg.get("team"), dry_run
        )
    if cfg.get("role") == "companion":
        return discovery.resolve_companion_address(
            cfg["address"],
            host_override,
            cfg.get("team"),
            hostname=cfg.get("hostname", ""),
            dry_run=dry_run,
        )
    return cfg["address"], None


def _build_and_verify_bundle(
    repo_abs: str, bundle: str, siblings: List[str], is_no_studio: bool
) -> Tuple[str, List[str]]:
    workspace._ensure_studio_web_built(repo_abs, siblings, no_studio=is_no_studio)
    build_cmd = build_bazel_command("build", bundle)
    proc = subprocess.run(build_cmd, cwd=repo_abs)
    if proc.returncode != 0:
        raise RuntimeError(f"SystemCore cross-compilation failed (exit {proc.returncode})")

    cquery_cmd = build_bazel_command("cquery", bundle, extra_flags=("--output=files",))
    cq = subprocess.run(
        cquery_cmd, cwd=repo_abs, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    if cq.returncode != 0:
        raise RuntimeError(f"bazel cquery failed (exit {cq.returncode}): {cq.stderr.strip()}")
    bundle_dir = resolve_bundle_dir(repo_abs, cq.stdout)
    if not bundle_dir:
        raise RuntimeError(f"built target {bundle} produced no valid bundle directory")
    checked = verify_systemcore_bundle(bundle_dir)
    return bundle_dir, checked


def cleanup_systemcore(
    args: argparse.Namespace, repo_dir: str, role: str = "main_processor"
) -> int:
    """Remove talOS service/artifacts from SystemCore and restore stock WPILib robot.service."""
    ui = deploy_ui.DeployUI(no_color=bool(getattr(args, "no_color", False)))
    cfg = config.resolve_config(repo_dir, host_override=getattr(args, "host", None), role=role)
    addr, disc_note = resolve_systemcore_address(
        cfg["address"], getattr(args, "host", None), cfg.get("team"), bool(getattr(args, "dry_run", False))
    )
    cfg["address"] = addr
    if not cfg["ssh_user"] and "@" not in cfg["address"]:
        cfg["ssh_user"] = SYSTEMCORE_DEFAULT_USER

    target = config._ssh_target(cfg)
    eff_user, _ = config._split_user_host(target, cfg["ssh_user"])
    disable_pw = bool(getattr(args, "no_default_password", False))
    strict_hk = bool(getattr(args, "strict_host_key", False))
    ssh_password = resolve_ssh_password(eff_user, disable_default_password=disable_pw)
    plan_rows = deploy_ui.build_cleanup_plan_rows(
        target=target, prefix=cfg["prefix"], target_os=TARGET_OS, target_arch=TARGET_ARCH,
        disc_note=disc_note, has_ssh_password=(ssh_password is not None),
        strict_host_key=strict_hk, dry_run=bool(getattr(args, "dry_run", False)), arrow=ui.sym_arrow,
    )
    ui.plan_card("SystemCore Cleanup & WPILib Restore", plan_rows, subtitle=deploy_ui.team_subtitle(cfg))
    if getattr(args, "dry_run", False):
        ui.dry_run_done()
        return 0

    with ssh_askpass_env(ssh_password), open_systemcore_ssh(
        target, dry_run=False, strict_host_key=strict_hk
    ) as ssh:
        with ui.step(1, 2, "Connect & verify SystemCore") as st:
            s0 = ssh.stage0_probe()
            check_remote_is_systemcore(s0)
            st.ok(f"{target} ({s0['os']} {s0['arch']})")

        sudo_nopass = _can_sudo_nopasswd(ssh)
        with ui.step(2, 2, "Remove talOS & restore WPILib", spin=(sudo_nopass or ssh_password is not None)) as st:
            _run_remote_sudo(
                ssh, ["sh", "-c", _CLEANUP_SCRIPT, "_", cfg["prefix"]], ssh_password,
                timeout=RESTART_TIMEOUT_S, nopasswd=sudo_nopass,
                error_prefix="SystemCore cleanup/WPILib restore failed",
            )
            st.ok("talos.service removed, robot.service restored")

    ui.summary_card("SystemCore cleanup complete", [
        ("Target", target, "bold"),
        ("talOS", f"removed ({cfg['prefix']} & talos.service)", "ok"),
        ("WPILib", "robot.service enabled & restarted", "ok"),
    ])
    return 0


def deploy_systemcore(
    args: argparse.Namespace, repo_dir: str, role: str = "main_processor"
) -> int:
    """Cross-compile and safely deploy a talOS bundle to WPILib SystemCore with pretty UI."""
    ui = deploy_ui.DeployUI(no_color=bool(getattr(args, "no_color", False)))
    build_only = bool(getattr(args, "build_only", False))
    no_restart = bool(getattr(args, "no_restart", False))
    enable_boot = bool(getattr(args, "enable_boot", False))
    no_studio = bool(getattr(args, "no_studio", False))
    allow_dirty = bool(getattr(args, "allow_dirty", False))
    allow_unknown = bool(getattr(args, "allow_unknown_enabled", False))
    force = bool(getattr(args, "force", False))
    dry_run = bool(getattr(args, "dry_run", False))
    no_warm_up = bool(getattr(args, "no_warm_up", False))
    disable_pw = bool(getattr(args, "no_default_password", False))
    strict_hk = bool(getattr(args, "strict_host_key", False))
    mode = str(getattr(args, "mode", "auto") or "auto")

    if enable_boot and no_restart:
        ui.error("--enable-boot loads and starts the boot service and cannot be combined with --no-restart")
        return 2
    if mode == "remote-build":
        ui.error(
            "SystemCore is an embedded controller and does not support --mode remote-build; "
            "use --mode push (cross-compiles locally with --config=systemcore)"
        )
        return 1

    repo_abs = os.path.realpath(repo_dir)
    if not (os.path.isfile(os.path.join(repo_abs, "MODULE.bazel"))
            or os.path.isfile(os.path.join(repo_abs, "WORKSPACE"))):
        ui.error(f"not a Bazel workspace: {repo_abs}")
        return 1

    cfg = config.resolve_config(
        repo_abs,
        host_override=getattr(args, "host", None),
        target_override=getattr(args, "target", None),
        no_studio=no_studio,
        role=role,
    )
    if "studio_port" not in cfg["raw"].get(role, {}):
        cfg["studio_port"] = SYSTEMCORE_DEFAULT_STUDIO_PORT

    bundle_sec = "companion" if role == "companion" else "bundles"
    bundle_key = "bundle" if role == "companion" else "default"
    if not cfg["bundle"]:
        cfg["bundle"] = config.require_fact(
            cfg, bundle_sec, bundle_key,
            "Bazel bundle target (e.g. //main_processor:robot_bundle_studio)",
            "--target", config.validate_target,
        )

    disc_note: Optional[str] = None
    if not build_only:
        cfg["address"], disc_note = resolve_systemcore_address(
            cfg["address"], getattr(args, "host", None), cfg.get("team"), dry_run
        )

    siblings = workspace.discover_sibling_deps(repo_abs)
    ignore_dirty = {"deploy.toml"} if cfg.get("updated_toml") else set()
    workspace.check_git_clean(repo_abs, allow_dirty, ignore_paths=ignore_dirty)
    for sib in siblings:
        workspace.check_git_clean(sib, allow_dirty)

    is_no_studio = no_studio or bool(
        cfg["no_studio_bundle"] and cfg["bundle"] == cfg["no_studio_bundle"]
    )
    src_text, src_tone = deploy_ui.format_source_summary(*deploy_ui.git_source_summary(repo_abs))
    subtitle = deploy_ui.team_subtitle(cfg)

    if build_only:
        ui.plan_card(
            "SystemCore build-only",
            [
                ("Source", src_text, src_tone),
                ("Build", " ".join(build_bazel_command("build", cfg["bundle"])), "plain"),
                ("Verify", f"every native executable is {TARGET_OS} {TARGET_ARCH} ELF", "dim"),
            ],
            subtitle=subtitle,
        )
        if dry_run:
            ui.dry_run_done("dry-run complete: no build run")
            return 0
        with ui.step(1, 1, "Cross-compile & verify ELF", spin=False, streaming_note=cfg["bundle"]) as st:
            bundle_dir, checked = _build_and_verify_bundle(repo_abs, cfg["bundle"], siblings, is_no_studio)
            bundle_bytes = deploy_ui.compute_dir_size_bytes(bundle_dir)
            st.ok(f"{len(checked)} Linux {TARGET_ARCH} ELFs {ui.sym_dot} {deploy_ui.format_bytes(bundle_bytes)}")
        ui.summary_card("SystemCore bundle ready", [
            ("Bundle", bundle_dir, "bold"),
            ("Binaries", f"{len(checked)} verified Linux {TARGET_ARCH} ELFs", "ok"),
            ("Size", deploy_ui.format_bytes(bundle_bytes), "plain"),
        ])
        return 0

    if not cfg["ssh_user"] and "@" not in cfg["address"]:
        cfg["ssh_user"] = SYSTEMCORE_DEFAULT_USER

    target = config._ssh_target(cfg)
    eff_user, bare_host = config._split_user_host(target, cfg["ssh_user"])
    ssh_password = resolve_ssh_password(eff_user, disable_default_password=disable_pw)
    studio_enabled = (not is_no_studio) and (cfg["studio_port"] > 0)
    studio_url = f"http://{bare_host}:{cfg['studio_port']}/"

    plan_rows = deploy_ui.build_deploy_plan_rows(
        target=target, prefix=cfg["prefix"], target_os=TARGET_OS, target_arch=TARGET_ARCH,
        disc_note=disc_note, src_text=src_text, src_tone=src_tone,
        bundle=cfg["bundle"], bazel_flags=SYSTEMCORE_BAZEL_FLAGS,
        build_cmd_str=" ".join(build_bazel_command("build", cfg["bundle"])),
        studio_enabled=studio_enabled, studio_url=studio_url, studio_port=cfg["studio_port"],
        has_ssh_password=(ssh_password is not None), strict_host_key=strict_hk,
        no_restart=no_restart, dry_run=dry_run, arrow=ui.sym_arrow,
    )
    ui.plan_card("talOS SystemCore Deploy", plan_rows, subtitle=subtitle)
    if dry_run:
        ui.dry_run_done()
        return 0

    total_steps = 4 if no_restart else 7
    purpose = "SystemCore deploy (--no-restart)" if no_restart else "SystemCore deploy"
    with ssh_askpass_env(ssh_password), open_systemcore_ssh(
        target, dry_run=False, strict_host_key=strict_hk
    ) as ssh:
        with ui.step(1, total_steps, "Connect & preflight") as st:
            s0 = ssh.stage0_probe()
            check_remote_is_systemcore(s0)
            _ensure_remote_prefix(
                ssh, cfg["prefix"], eff_user or SYSTEMCORE_DEFAULT_USER, ssh_password,
                pause_ui=st.pause_spinner,
            )
            pre_res = ssh.call_agent("gate-and-restart", {
                "prefix": cfg["prefix"], "studio_port": cfg["studio_port"],
                "action": "none", "force": True, "allow_unknown_enabled": True,
            }, use_sudo=False)
            gate = pre_res.get("gate", {})
            if gate.get("classification") != "CONFIRMED_SAFE":
                st.pause_spinner()
            if not config._handle_gate_verdict(gate, force, allow_unknown, purpose):
                st.fail(f"gate {gate.get('code') or 'REFUSED'}")
                return 1
            allow_unknown_confirmed = (
                allow_unknown or gate.get("classification") == "UNKNOWN_ENABLED"
            )
            st.ok(f"{s0['os']} {s0['arch']} {ui.sym_dot} gate {gate.get('classification', 'SAFE')}")

        with ui.step(2, total_steps, "Cross-compile & verify ELF", spin=False, streaming_note=cfg["bundle"]) as st:
            bundle_dir, checked = _build_and_verify_bundle(repo_abs, cfg["bundle"], siblings, is_no_studio)
            bundle_bytes = deploy_ui.compute_dir_size_bytes(bundle_dir)
            st.ok(f"{len(checked)} Linux {TARGET_ARCH} ELFs {ui.sym_dot} {deploy_ui.format_bytes(bundle_bytes)}")

        stage_rel = f".cache/talos-remote-build/stage_{secrets.token_hex(STAGE_TOKEN_BYTES)}"
        with ui.step(3, total_steps, f"Upload bundle ({deploy_ui.format_bytes(bundle_bytes)})") as st:
            up_start = ui.monotonic()
            ssh.run_const(["mkdir", "-p", stage_rel], check=True)
            ssh.upload_dir(bundle_dir, stage_rel, chmod_u_w=True)
            rate = deploy_ui.format_rate(bundle_bytes, ui.monotonic() - up_start)
            st.ok(f"{target}:{stage_rel}" + (f" ({rate})" if rate else ""))

        with ui.step(4, total_steps, "Stage & install bundle", spin=False, streaming_note=f"{cfg['prefix']}/current") as st:
            ires = ssh.call_agent("install", {
                "prefix": cfg["prefix"], "stage_rel": stage_rel,
                "no_warm_up": no_warm_up, "cleanup_stage": True,
                "studio_port": cfg["studio_port"], "hint_bundle": gate.get("running_bundle", ""),
                "force": force, "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False, timeout=None)
            if not ires.get("ok"):
                st.fail("remote install failed")
                ui.error(ires.get("error") or "remote deploy.sh install failed")
                return 1
            st.ok(f"atomic flip {ui.sym_arrow} {cfg['prefix']}/current")

        if no_restart:
            ui.summary_card("SystemCore bundle installed (--no-restart)", [
                ("Target", target, "bold"),
                ("Prefix", f"{cfg['prefix']}/current", "ok"),
                ("Service", "untouched (--no-restart)", "dim"),
            ])
            return 0

        with ui.step(5, total_steps, "Safety gate & WPILib handover") as st:
            post_res = ssh.call_agent("gate-and-restart", {
                "prefix": cfg["prefix"], "studio_port": cfg["studio_port"],
                "hint_bundle": gate.get("running_bundle", ""), "action": "none",
                "force": force, "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False)
            post_gate = post_res.get("gate")
            if not post_res.get("ok"):
                st.pause_spinner()
                if isinstance(post_gate, dict):
                    config._handle_gate_verdict(post_gate, force, allow_unknown_confirmed, purpose)
                else:
                    ui.error(f"post-build safety gate refused: {post_res.get('error') or post_gate}")
                st.fail("post-build gate refused")
                return 1
            if isinstance(post_gate, dict):
                if post_gate.get("classification") != "CONFIRMED_SAFE":
                    st.pause_spinner()
                if not config._handle_gate_verdict(post_gate, force, allow_unknown_confirmed, purpose):
                    st.fail("post-build gate refused")
                    return 1
            sudo_nopass = _can_sudo_nopasswd(ssh)
            if not sudo_nopass and ssh_password is None:
                st.pause_spinner()
            _run_remote_sudo(
                ssh, ["sh", "-c", _WPILIB_HANDOVER_SCRIPT], ssh_password,
                timeout=RESTART_TIMEOUT_S, nopasswd=sudo_nopass,
                error_prefix="WPILib robot.service handover failed",
            )
            st.ok("gate safe, WPILib robot.service handed over")

        with ui.step(6, total_steps, "Enable boot & restart service", spin=(sudo_nopass or ssh_password is not None)) as st:
            if sudo_nopass or (ssh_password is None and sys.stdin.isatty()):
                rres = ssh.call_agent("gate-and-restart", {
                    "prefix": cfg["prefix"], "studio_port": cfg["studio_port"],
                    "hint_bundle": gate.get("running_bundle", ""), "action": "enable-boot",
                    "user": eff_user, "force": force,
                    "allow_unknown_enabled": bool(allow_unknown_confirmed),
                }, use_sudo=True, timeout=RESTART_TIMEOUT_S)
                if not rres.get("ok"):
                    st.fail("restart failed")
                    ui.error(f"enable-boot/restart refused or failed: {rres.get('error') or rres.get('gate')}")
                    return 1
            else:
                _enable_boot_and_restart_via_sudo(
                    ssh, cfg["prefix"], eff_user or SYSTEMCORE_DEFAULT_USER,
                    ssh_password, nopasswd=sudo_nopass,
                )
            st.ok("talos.service enabled & restarted")

        studio_verified = False
        health: Optional[Dict[str, Any]] = None
        with ui.step(7, total_steps, "Verify live robot & Studio") as st:
            vres = ssh.call_agent("verify-session", {
                "prefix": cfg["prefix"], "studio_port": cfg["studio_port"],
                "timeout_s": VERIFY_TIMEOUT_S, "pre_session_id": gate.get("session_id", ""),
                "pre_start_wall_ns": gate.get("start_wall_ns", 0),
            }, use_sudo=False, timeout=VERIFY_RPC_TIMEOUT_S)
            if not vres.get("ok"):
                st.fail("session verification failed")
                ui.error(
                    vres.get("error", "live verification failed"),
                    tail_lines=vres.get("stderr_tail", []),
                    hints=("Inspect live logs with `./robot logs` or `./robot diagnose`.",),
                )
                return 1
            if ssh.run_const(["systemctl", "is-active", "--quiet", "talos.service"]).returncode != 0:
                st.fail("talos.service inactive")
                ui.error(
                    "talos.service is not active after restart",
                    hints=("Inspect service logs with `./robot logs` or `ssh systemcore@robot.local journalctl -u talos.service -n 50`.",),
                )
                return 1
            if ("studio/studio_bridge" in checked) and studio_enabled:
                _verify_studio_http(ssh, cfg["studio_port"])
                studio_verified = True
            health = deploy_ui.probe_systemcore_health(ssh, cfg["prefix"], str(vres.get("session_id") or ""))
            detail = f"session {vres.get('session_id')}" + (
                f" {ui.sym_dot} Studio :{cfg['studio_port']} HTTP 200" if studio_verified else ""
            )
            st.ok(detail)

        summary_rows, health_notices = deploy_ui.build_deploy_summary(
            bare_host=bare_host, studio_url=studio_url, studio_enabled=studio_enabled,
            studio_verified=studio_verified, vres=vres, rev_len=REV_DISPLAY_LEN,
            sha_len=SHA_DISPLAY_LEN, health=health,
        )
        ui.summary_card(
            "SystemCore deployed and verified",
            summary_rows,
            status="warn" if health_notices else "ok",
            notices=health_notices,
        )
        return 0
