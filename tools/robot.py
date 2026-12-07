#!/usr/bin/env python3
"""Universal talOS robot provisioning, deployment, and operations front door.

Invoked from any robot repository via its `./robot` launcher (or directly via
`bazel run @talos//tools:robot -- ...` or `python3 tools/robot.py ...`).
Reads static robot facts from `<repo>/deploy.toml` (outside `robot.toml` so
`config_sha256` never changes) and probes host capabilities automatically.

Verbs:
  provision [host]   Harden main processor, bootstrap SSH key, transactional net
  deploy [host]      Build, gate, install, restart & verify (or --rio for RoboRIO)
  status [host]      Read-only main processor, live session & protocol status
  check [host]       Read-only audit with exact fix commands (--qualify runs mac_qualify)
  rollback [host]    Safe pre-gated rollback to previous bundle + live verify
  logs [host]        Inspect remote session logs (read-only)
  fetch <dest> [h]   Fetch remote session directories to local machine
  clean [host]       Show sizes and prune old bundles (via deploy.sh) & build caches

Zero third-party dependencies (stdlib only; hermetic Python 3.11 under Bazel,
compatible with Python 3.9+ when invoked directly).
"""

import argparse
import ast
import difflib
import hashlib
import ipaddress
import json
import os
import platform
import re
import secrets
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple


# --- Formatting (minimal ANSI bold/red, plain when non-TTY or NO_COLOR) ------

def _use_color() -> bool:
    return sys.stderr.isatty() and not os.environ.get("NO_COLOR")


def _bold(s: str) -> str:
    return f"\033[1m{s}\033[0m" if _use_color() else s


def _red(s: str) -> str:
    return f"\033[31;1m{s}\033[0m" if _use_color() else s


def _yellow(s: str) -> str:
    return f"\033[33m{s}\033[0m" if _use_color() else s


def say(msg: str) -> None:
    sys.stdout.write(f"robot: {msg}\n")
    sys.stdout.flush()


def warn(msg: str) -> None:
    sys.stderr.write(f"robot: {_yellow('WARN')} {msg}\n")
    sys.stderr.flush()


def fail(msg: str) -> None:
    sys.stderr.write(f"robot: {_red('error:')} {msg}\n")
    sys.stderr.flush()


# --- Strict validation -------------------------------------------------------

SAFE_PATH_RE = re.compile(r"^[A-Za-z0-9._/+-]+$")
USER_RE = re.compile(r"^[a-z_][a-z0-9_.-]*$")
HOST_RE = re.compile(r"^[A-Za-z0-9._:\[\]-]+$")
HOSTNAME_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?$")
TARGET_RE = re.compile(r"^(?:@[A-Za-z0-9_.-]*)?//[A-Za-z0-9_./-]*(?::[A-Za-z0-9_./+-]+)?$")
IFACE_RE = re.compile(r"^[A-Za-z0-9 ._()/-]{1,64}$")

ALLOWED_DEPLOY_TOML = {
    "robot": {"team"},
    "main_processor": {
        "address", "ssh_user", "hostname", "prefix", "interface", "mask",
        "router", "studio_port", "build_host", "disk_cache_max_gb",
    },
    "bundles": {"default", "no_studio"},
}


def validate_prefix(p: str) -> str:
    if not isinstance(p, str) or not p.startswith("/") or "/../" in ("/" + p + "/") or not SAFE_PATH_RE.match(p):
        raise ValueError(f"invalid prefix {p!r}: must be an absolute path of A-Za-z0-9._/+-")
    return p


def validate_user(u: str) -> str:
    if not isinstance(u, str) or u == "root" or not USER_RE.match(u):
        raise ValueError(f"invalid ssh_user {u!r}: must be a non-root POSIX username")
    return u


def validate_host(raw: str) -> str:
    if not isinstance(raw, str) or not raw or raw.startswith("-"):
        raise ValueError(f"invalid host {raw!r}")
    if raw.count("@") > 1:
        raise ValueError(f"invalid host {raw!r}: multiple '@'")
    h = raw
    if "@" in raw:
        u, h = raw.split("@", 1)
        validate_user(u)
    if not h or h.startswith("-") or not HOST_RE.match(h):
        raise ValueError(f"invalid host {raw!r}")
    return raw


def validate_ipv4_host(addr: str, field: str = "address") -> str:
    parts = addr.split(".")
    if len(parts) != 4:
        raise ValueError(f"invalid {field} {addr!r}: expected dotted IPv4")
    for p in parts:
        if not p.isdigit() or (len(p) > 1 and p.startswith("0")) or int(p) > 255:
            raise ValueError(f"invalid {field} {addr!r}: bad octet {p!r}")
    first = int(parts[0])
    if first in (0, 127) or first >= 224 or addr == "255.255.255.255":
        raise ValueError(f"invalid {field} {addr!r}: reserved or loopback address")
    return str(ipaddress.IPv4Address(addr))


def is_ipv4_literal(s: str) -> bool:
    try:
        validate_ipv4_host(s)
        return True
    except ValueError:
        return False


def validate_target(t: str) -> str:
    if (not isinstance(t, str) or not TARGET_RE.match(t)
            or t.endswith("//") or t.endswith("/") or t.endswith(":")):
        raise ValueError(f"invalid Bazel bundle target {t!r}: expected //pkg:target")
    return t


def validate_team(team: Any) -> int:
    if isinstance(team, bool) or not isinstance(team, int) or not (1 <= team <= 25599):
        raise ValueError(f"invalid team {team!r}: must be an integer in [1, 25599]")
    return team


# --- Tool path & deploy.toml resolution --------------------------------------

def find_tool_file(name: str) -> str:
    here = os.path.dirname(os.path.realpath(__file__))
    direct = os.path.join(here, name)
    if os.path.isfile(direct):
        return direct
    try:
        from python.runfiles import runfiles  # type: ignore[import-not-found]
        rf = runfiles.Create()
        for repo in ("_main", "talos"):
            p = rf.Rlocation(f"{repo}/tools/{name}")
            if p and os.path.isfile(p):
                return p
    except Exception:
        pass
    raise FileNotFoundError(f"could not locate talOS tool '{name}' beside {here}")


def _strip_toml_comment(raw: str) -> str:
    in_str = False
    esc = False
    for idx, ch in enumerate(raw):
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
        else:
            if ch == '"':
                in_str = True
            elif ch == "#":
                return raw[:idx]
    return raw


def parse_deploy_toml(text: str) -> Dict[str, Any]:
    """Single deterministic strict TOML subset parser used across all Python 3.9+ versions."""
    root: Dict[str, Any] = {}
    cur: Optional[Dict[str, Any]] = None
    seen_sections: set = set()
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = _strip_toml_comment(raw).strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            sec = line[1:-1].strip()
            if not sec or sec in seen_sections:
                raise ValueError(f"deploy.toml:{lineno}: invalid or duplicate section [{sec}]")
            seen_sections.add(sec)
            cur = {}
            root[sec] = cur
            continue
        k, sep, v = line.partition("=")
        if not sep:
            raise ValueError(f"deploy.toml:{lineno}: invalid line {raw!r}")
        if cur is None:
            raise ValueError(f"deploy.toml:{lineno}: key {k.strip()!r} must be inside a [section]")
        k = k.strip()
        if not re.match(r"^[A-Za-z0-9_-]+$", k) or k in cur:
            raise ValueError(f"deploy.toml:{lineno}: invalid or duplicate key {k!r}")
        vs = v.strip()
        if vs in ("true", "false"):
            val: Any = (vs == "true")
        elif re.match(r"^-?\d+$", vs):
            val = int(vs)
        elif vs.startswith('"') and vs.endswith('"'):
            val = json.loads(vs)
        else:
            raise ValueError(f"deploy.toml:{lineno}: unsupported literal {vs!r}")
        cur[k] = val
    return root


def load_deploy_toml(repo_dir: str) -> Tuple[Dict[str, Any], str]:
    path = os.path.join(repo_dir, "deploy.toml")
    if not os.path.isfile(path):
        return {}, path
    with open(path, encoding="utf-8") as f:
        text = f.read()
    data = parse_deploy_toml(text)
    for sec, keys in data.items():
        if sec not in ALLOWED_DEPLOY_TOML:
            raise ValueError(f"{path}: unknown section [{sec}]")
        if not isinstance(keys, dict):
            raise ValueError(f"{path}: [{sec}] must be a table")
        unknown = set(keys.keys()) - ALLOWED_DEPLOY_TOML[sec]
        if unknown:
            raise ValueError(f"{path}: unknown key(s) in [{sec}]: {', '.join(sorted(unknown))}")
    return data, path


def resolve_config(repo_dir: str, host_override: Optional[str] = None,
                   target_override: Optional[str] = None,
                   no_studio: bool = False) -> Dict[str, Any]:
    raw, toml_path = load_deploy_toml(repo_dir)
    r_sec = raw.get("robot", {})
    m_sec = raw.get("main_processor", {})
    b_sec = raw.get("bundles", {})

    team = validate_team(r_sec["team"]) if "team" in r_sec else None
    configured_addr = str(m_sec.get("address") or "")
    address = host_override or configured_addr
    ssh_user = str(m_sec.get("ssh_user") or "")
    if ssh_user:
        validate_user(ssh_user)
    hostname = str(m_sec.get("hostname") or "")
    if hostname and not HOSTNAME_RE.match(hostname):
        raise ValueError(f"{toml_path}: invalid main_processor.hostname {hostname!r}")
    prefix = validate_prefix(str(m_sec.get("prefix") or "/opt/talos"))
    iface = str(m_sec.get("interface") or "Ethernet")
    if not IFACE_RE.match(iface) or iface.startswith("-"):
        raise ValueError(f"{toml_path}: invalid main_processor.interface {iface!r}")

    # No silent talOS IP defaults: static_ip and router come only from deploy.toml.
    static_ip = configured_addr if (configured_addr and is_ipv4_literal(configured_addr)) else ""
    mask = str(m_sec.get("mask") or "255.255.255.0")
    router = str(m_sec.get("router") or "")
    if router:
        validate_ipv4_host(router, "router")
    studio_port = int(m_sec.get("studio_port", 5800))
    if not (0 <= studio_port <= 65535):
        raise ValueError(f"{toml_path}: invalid main_processor.studio_port {studio_port}")
    build_host = bool(m_sec.get("build_host", False))
    disk_cache_max_gb = int(m_sec.get("disk_cache_max_gb", 20))

    bundle = target_override or ""
    if not bundle:
        bundle = str(b_sec.get("no_studio") or "") if no_studio else str(b_sec.get("default") or "")
    if bundle:
        validate_target(bundle)

    return {
        "toml_path": toml_path,
        "raw": raw,
        "team": team,
        "address": address,
        "static_ip": static_ip,
        "mask": mask,
        "router": router,
        "ssh_user": ssh_user,
        "hostname": hostname,
        "prefix": prefix,
        "interface": iface,
        "studio_port": studio_port,
        "build_host": build_host,
        "disk_cache_max_gb": disk_cache_max_gb,
        "bundle": bundle,
        "no_studio_bundle": str(b_sec.get("no_studio") or ""),
        "updated_toml": False,
    }


def _format_toml_value(val: Any) -> str:
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, int):
        return str(val)
    return json.dumps(str(val))


def _insert_toml_key(old_text: str, section: str, key: str, val: Any) -> str:
    """Insert or update a single key in deploy.toml while preserving all comments and order."""
    assign_line = f"{key} = {_format_toml_value(val)}"
    if not old_text.strip():
        return f"[{section}]\n{assign_line}\n"

    lines = old_text.splitlines()
    sec_start = -1
    sec_end = len(lines)
    for idx, raw in enumerate(lines):
        stripped = _strip_toml_comment(raw).strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            name = stripped[1:-1].strip()
            if name == section:
                sec_start = idx
                continue
            if sec_start >= 0:
                sec_end = idx
                break

    if sec_start < 0:
        out = old_text.rstrip("\n")
        return f"{out}\n\n[{section}]\n{assign_line}\n"

    # Replace existing live key in this section if present.
    for idx in range(sec_start + 1, sec_end):
        stripped = _strip_toml_comment(lines[idx]).strip()
        if "=" in stripped and stripped.split("=", 1)[0].strip() == key:
            lines[idx] = assign_line
            return "\n".join(lines) + "\n"

    # Otherwise insert right after the [section] header (preserving comments below it).
    lines.insert(sec_start + 1, assign_line)
    return "\n".join(lines) + "\n"


def require_fact(cfg: Dict[str, Any], section: str, key: str, prompt_label: str,
                 override_hint: str, parse_fn: Any = str) -> Any:
    """Ask once in a TTY for a missing fact and offer to save a minimal diff to deploy.toml."""
    if not sys.stdin.isatty():
        raise ValueError(
            f"missing {section}.{key} in {cfg['toml_path']} (set it in deploy.toml or pass {override_hint})"
        )
    raw_in = input(f"{prompt_label}: ").strip()
    if not raw_in:
        raise ValueError(f"missing {section}.{key}")
    val = parse_fn(raw_in)

    old_text = ""
    if os.path.isfile(cfg["toml_path"]):
        with open(cfg["toml_path"], encoding="utf-8") as f:
            old_text = f.read()
    new_text = _insert_toml_key(old_text, section, key, val)
    diff = "".join(difflib.unified_diff(
        old_text.splitlines(keepends=True),
        new_text.splitlines(keepends=True),
        fromfile="deploy.toml (before)",
        tofile="deploy.toml (after)",
    ))
    sys.stdout.write("\n" + diff + "\n")
    ans = input(f"Write {section}.{key} to {cfg['toml_path']}? (never auto-committed) [y/N]: ").strip().lower()
    if ans in ("y", "yes"):
        with open(cfg["toml_path"], "w", encoding="utf-8") as f:
            f.write(new_text)
        cfg["raw"].setdefault(section, {})[key] = val
        cfg["updated_toml"] = True
        say(f"updated {cfg['toml_path']} (uncommitted)")
    return val


def confirm_action(prompt: str) -> bool:
    if not sys.stdin.isatty():
        return False
    ans = input(f"{prompt} [y/N]: ").strip().lower()
    return ans in ("y", "yes")


# --- SSH ControlMaster transport & fixed-argv remote agent RPC ---------------

def _quote_remote_argv(argv: List[str]) -> str:
    """Quote an argv vector into one POSIX-shell command string for OpenSSH.

    OpenSSH concatenates trailing arguments with spaces and passes the result
    to `$LOGIN_SHELL -c`. Quoting each element preserves spaces, quotes, and
    `sh -c` scripts verbatim across bash/zsh/sh.
    """
    return " ".join(shlex.quote(a) for a in argv)


def _split_user_host(addr: str, default_user: str = "") -> Tuple[str, str]:
    if "@" in addr:
        user, host = addr.split("@", 1)
        return user, host
    return default_user, addr


class SshSession:
    """Manages one SSH ControlMaster socket and fixed-argv remote_agent calls."""

    def __init__(self, target: str, dry_run: bool = False):
        validate_host(target)
        self.target = target
        self.dry_run = dry_run
        self._ctl_dir = tempfile.mkdtemp(prefix="talos-ssh-")
        os.chmod(self._ctl_dir, 0o700)
        self._ctl_path = os.path.join(self._ctl_dir, "ctl")
        self._staged_agent: Optional[str] = None
        self._staged_tools_dir: Optional[str] = None
        self._opened = False

    def __enter__(self) -> "SshSession":
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.close()

    def close(self) -> None:
        if self._opened and not self.dry_run:
            self._opened = False
            try:
                subprocess.run(
                    ["ssh", "-o", f"ControlPath={self._ctl_path}", "-O", "exit", "--", self.target],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                )
            except subprocess.TimeoutExpired:
                pass
        shutil.rmtree(self._ctl_dir, ignore_errors=True)

    def ssh_opts(self, batch: bool = False) -> List[str]:
        opts = [
            "-o", "ConnectTimeout=10",
            "-o", "ServerAliveInterval=5",
            "-o", "ServerAliveCountMax=3",
            "-o", "ControlMaster=auto",
            "-o", "ControlPersist=120",
            "-o", f"ControlPath={self._ctl_path}",
        ]
        if batch:
            opts.extend(["-o", "BatchMode=yes"])
        return opts

    def run_const(self, remote_argv: List[str], stdin_data: Optional[bytes] = None,
                  timeout: float = 30.0, check: bool = False) -> subprocess.CompletedProcess:
        """Run a constant remote argv (shell-quoted for OpenSSH, zero user interpolation)."""
        self._opened = True
        cmd = ["ssh"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        if self.dry_run:
            say(f"[dry-run] {' '.join(cmd)}")
            return subprocess.CompletedProcess(cmd, 0, b"", b"")
        p = subprocess.run(cmd, input=stdin_data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
        if check and p.returncode != 0:
            raise RuntimeError(f"ssh command failed ({p.returncode}): {p.stderr.decode('utf-8', 'replace').strip()}")
        return p

    def scp_put(self, local_path: str, remote_path: str) -> None:
        self._opened = True
        cmd = ["scp", "-q"] + self.ssh_opts() + ["--", local_path, f"{self.target}:{remote_path}"]
        if self.dry_run:
            say(f"[dry-run] {' '.join(cmd)}")
            return
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=60)
        if p.returncode != 0:
            raise RuntimeError(f"scp upload failed: {p.stderr.strip()}")

    def scp_get(self, remote_path: str, local_path: str) -> None:
        self._opened = True
        cmd = ["scp", "-q"] + self.ssh_opts() + ["--", f"{self.target}:{remote_path}", local_path]
        if self.dry_run:
            return
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=60)
        if p.returncode != 0:
            raise RuntimeError(f"scp download failed: {p.stderr.strip()}")

    def rsync_cmd(self, args: List[str], timeout: float = 600.0) -> None:
        self._opened = True
        ssh_e = " ".join(shlex.quote(x) for x in (["ssh"] + self.ssh_opts()))
        cmd = ["rsync", "-e", ssh_e] + args
        if self.dry_run:
            say(f"[dry-run] {' '.join(cmd)}")
            return
        p = subprocess.run(cmd, timeout=timeout)
        if p.returncode != 0:
            raise RuntimeError(f"rsync failed (exit {p.returncode})")

    def stage0_probe(self) -> Dict[str, Any]:
        """Constant-command Stage 0 probe that runs BEFORE /usr/bin/python3 exists."""
        p = self.run_const(["uname", "-s"])
        if p.returncode != 0:
            err = p.stderr.decode("utf-8", "replace").strip()
            if "REMOTE HOST IDENTIFICATION HAS CHANGED" in err:
                raise RuntimeError(
                    f"SSH host key changed for {self.target} (expected after an OS reinstall). "
                    f"Verify the host and update ~/.ssh/known_hosts yourself: ssh-keygen -R {self.target.split('@')[-1]}"
                )
            raise RuntimeError(f"cannot reach {self.target} over SSH: {err or 'connection failed'}")
        os_name = p.stdout.decode("utf-8", "replace").strip()
        arch = self.run_const(["uname", "-m"]).stdout.decode("utf-8", "replace").strip()
        home = self.run_const(["sh", "-c", 'printf %s "$HOME"']).stdout.decode("utf-8", "replace").strip()
        # Capture SSH_CONNECTION outside sudo (real sudo Defaults env_reset strips it).
        ssh_conn = self.run_const(["sh", "-c", 'printf %s "$SSH_CONNECTION"']).stdout.decode("utf-8", "replace").strip()
        out: Dict[str, Any] = {
            "os": os_name,
            "arch": arch,
            "home": home,
            "ssh_connection": ssh_conn,
            "clt_ok": True,
            "filevault": "",
        }
        if os_name == "Darwin":
            sv = self.run_const(["sw_vers", "-productVersion"])
            out["macos_version"] = sv.stdout.decode("utf-8", "replace").strip()
            clt = self.run_const(["xcode-select", "-p"])
            out["clt_ok"] = (clt.returncode == 0 and bool(clt.stdout.strip()))
            fv = self.run_const(["fdesetup", "status"])
            fv_lines = fv.stdout.decode("utf-8", "replace").splitlines()
            out["filevault"] = fv_lines[0].strip() if fv_lines else ""
        return out

    def ensure_staged(self, need_setup_sh: bool = False) -> Tuple[str, str]:
        if self._staged_agent and self._staged_tools_dir and not need_setup_sh:
            return self._staged_agent, self._staged_tools_dir

        agent_local = find_tool_file("remote_agent.py")
        deploy_local = find_tool_file("deploy.sh")
        with open(agent_local, "rb") as f:
            sha12 = hashlib.sha256(f.read()).hexdigest()[:12]

        cache_rel = ".cache/talos"
        tools_rel = f"{cache_rel}/tools"
        agent_rel = f"{cache_rel}/agent-{sha12}.py"

        self.run_const(["mkdir", "-p", cache_rel, tools_rel], check=True)
        self.run_const(["chmod", "700", cache_rel], check=True)
        has_agent = (not self.dry_run) and (self.run_const(["test", "-x", agent_rel]).returncode == 0)
        if not has_agent:
            self.scp_put(agent_local, agent_rel)
        self.scp_put(deploy_local, f"{tools_rel}/deploy.sh")
        self.run_const(["chmod", "755", agent_rel, f"{tools_rel}/deploy.sh"], check=True)
        if need_setup_sh:
            for extra in ("setup.sh", "clang18.sh"):
                try:
                    lp = find_tool_file(extra)
                except FileNotFoundError:
                    continue
                self.scp_put(lp, f"{tools_rel}/{extra}")
                self.run_const(["chmod", "755", f"{tools_rel}/{extra}"], check=True)

        home = self.run_const(["sh", "-c", 'printf %s "$HOME"']).stdout.decode("utf-8", "replace").strip()
        self._staged_agent = f"{home}/{agent_rel}" if home else agent_rel
        self._staged_tools_dir = f"{home}/{tools_rel}" if home else tools_rel
        return self._staged_agent, self._staged_tools_dir

    def call_agent(self, verb: str, request: Dict[str, Any], use_sudo: bool = False,
                   need_setup_sh: bool = False, timeout: Optional[float] = 300.0,
                   tty_if_interactive: bool = False) -> Dict[str, Any]:
        """Run remote_agent.py <verb> with JSON request/result files over fixed argv."""
        agent_path, tools_dir = self.ensure_staged(need_setup_sh=need_setup_sh)
        req_payload = dict(request)
        req_payload.setdefault("deploy_sh", f"{tools_dir}/deploy.sh")
        if need_setup_sh:
            req_payload.setdefault("setup_sh", f"{tools_dir}/setup.sh")

        if self.dry_run:
            say(f"[dry-run] remote_agent {verb} (sudo={use_sudo}) request={json.dumps(req_payload)}")
            return {"ok": True, "dry_run": True}

        call_id = secrets.token_hex(8)
        home_dir = os.path.dirname(agent_path)
        remote_req_rel = f".cache/talos/req-{call_id}.json"
        remote_res_rel = f".cache/talos/res-{call_id}.json"
        remote_req_abs = f"{home_dir}/req-{call_id}.json"
        remote_res_abs = f"{home_dir}/res-{call_id}.json"
        local_req = os.path.join(self._ctl_dir, f"req-{call_id}.json")
        local_res = os.path.join(self._ctl_dir, f"res-{call_id}.json")

        with open(local_req, "w", encoding="utf-8") as f:
            json.dump(req_payload, f)

        try:
            self.scp_put(local_req, remote_req_rel)
            py_bin = os.environ.get("TALOS_REMOTE_PYTHON3", "/usr/bin/python3")
            remote_argv = [py_bin, agent_path, verb, "--request", remote_req_abs, "--result", remote_res_abs]
            ssh_cmd = ["ssh"]
            if use_sudo:
                if sys.stdin.isatty():
                    ssh_cmd.append("-tt")
                    remote_argv = ["sudo"] + remote_argv
                else:
                    remote_argv = ["sudo", "-n"] + remote_argv
            elif tty_if_interactive and sys.stdin.isatty():
                ssh_cmd.append("-tt")
            ssh_cmd.extend(self.ssh_opts())
            ssh_cmd.extend(["--", self.target, _quote_remote_argv(remote_argv)])

            self._opened = True
            proc = subprocess.run(ssh_cmd, timeout=timeout)
            if use_sudo and not sys.stdin.isatty() and proc.returncode != 0:
                try:
                    self.scp_get(remote_res_rel, local_res)
                except RuntimeError:
                    raise RuntimeError(
                        "non-interactive sudo failed (sudo -n requires NOPASSWD or an interactive terminal)"
                    )
            else:
                self.scp_get(remote_res_rel, local_res)
            with open(local_res, encoding="utf-8") as f:
                return json.load(f)
        finally:
            self.run_const(["rm", "-f", remote_req_rel, remote_res_rel])


# --- Repository / binary inspection helpers ----------------------------------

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


def _ensure_studio_web_built(repo_abs: str, siblings: List[str], no_studio: bool = False) -> None:
    if no_studio:
        return
    studio_web = discover_studio_web_dir(repo_abs)
    if not studio_web or os.path.isfile(os.path.join(studio_web, "index.html")):
        return
    talos_dir = _find_talos_dir(repo_abs, siblings)
    if not talos_dir:
        return
    say(f"building //studio:web_dist in {talos_dir}")
    p = subprocess.run(["bazel", "build", "//studio:web_dist"], cwd=talos_dir)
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
        warn("deploy.toml was updated in this run (uncommitted); commit it so future deploys start from a clean tree")


def verify_launcher_binary(launcher_path: str, target_os: str, target_arch: str) -> None:
    with open(launcher_path, "rb") as f:
        hdr = f.read(64)
    if len(hdr) < 20:
        raise RuntimeError(f"{launcher_path} is too short to be an executable")
    magic = hdr[:4]
    if target_os == "Darwin":
        CPU_TYPE_ARM64 = 0x01000007
        CPU_TYPE_X86_64 = 0x01000007 - 5
        want_cpu = CPU_TYPE_ARM64 if target_arch == "arm64" else CPU_TYPE_X86_64
        if magic == b"\xcf\xfa\xed\xfe":
            cputype = struct.unpack("<I", hdr[4:8])[0]
            if cputype == want_cpu:
                return
            raise RuntimeError(f"{launcher_path} Mach-O cputype 0x{cputype:x} != target {target_arch}; use --mode remote-build")
        if magic == b"\xca\xfe\xba\xbe":
            nfat = struct.unpack(">I", hdr[4:8])[0]
            with open(launcher_path, "rb") as f:
                data = f.read(8 + 20 * min(nfat, 16))
            for i in range(min(nfat, 16)):
                off = 8 + i * 20
                if off + 4 <= len(data) and struct.unpack(">I", data[off:off + 4])[0] == want_cpu:
                    return
            raise RuntimeError(f"universal binary {launcher_path} lacks {target_arch} slice; use --mode remote-build")
        raise RuntimeError(f"{launcher_path} is not a macOS Mach-O executable; use --mode remote-build")
    if target_os == "Linux":
        if magic != b"\x7fELF":
            raise RuntimeError(f"{launcher_path} is not a Linux ELF executable; use --mode remote-build")
        e_machine = struct.unpack("<H", hdr[18:20])[0]
        want_m = 183 if target_arch in ("aarch64", "arm64") else 62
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
    eff_user, bare_host = _split_user_host(ip, user)
    stanza = f"Host {alias}\n  HostName {bare_host}\n" + (f"  User {eff_user}\n" if eff_user else "")
    if not write_flag:
        say("SSH config stanza (add to ~/.ssh/config or re-run with --write-ssh-config):\n" + stanza.rstrip())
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
    say(f"wrote SSH config snippet {own_file}")


def _ssh_target(cfg: Dict[str, Any]) -> str:
    addr = cfg["address"]
    if "@" in addr:
        return validate_host(addr)
    if cfg["ssh_user"]:
        return validate_host(f"{cfg['ssh_user']}@{addr}")
    return validate_host(addr)


def _print_probe_items(items: List[Dict[str, Any]]) -> None:
    for r in items:
        st = r.get("status", "info")
        tag = {"ok": "ok       ", "warn": _yellow("WARN     "), "fail": _red("FAIL     "),
               "unmanaged": "unmanaged", "info": "info     "}.get(st, st)
        exp = f" (want: {r['expected']})" if st in ("fail", "warn") and r.get("expected") else ""
        say(f"  {tag}  {r['id']}: {r.get('actual', '')}{exp}")
        if st in ("fail", "warn") and r.get("fix"):
            say(f"             fix: {r['fix']}")


def _handle_gate_verdict(gate: Dict[str, Any], force: bool, allow_unknown: bool, purpose: str) -> bool:
    """Return True if allowed to proceed; may prompt once for UNKNOWN_ENABLED in a TTY."""
    cls = gate["classification"]
    code = gate["code"]
    detail = gate.get("detail", "")
    if cls == "CONFIRMED_SAFE":
        say(f"safety gate: {code}{f' ({detail})' if detail else ''}")
        return True
    if cls == "UNKNOWN_ENABLED":
        warn(f"enabled state unknown ({code}{f': {detail}' if detail else ''}) before {purpose}")
        if allow_unknown or force:
            return True
        if confirm_action(f"Cannot confirm robot is disabled ({code}). Proceed with {purpose}?"):
            return True
        fail(f"refused {purpose}: enabled state unknown ({code}); pass --allow-unknown-enabled to confirm")
        return False
    # REFUSED (ENABLED / STALE / BRIDGE_NO_TELEMETRY / UNREACHABLE / UNKNOWN)
    if force:
        warn(f"bypassing safety refusal ({code}{f': {detail}' if detail else ''}) because --force was passed")
        return True
    fail(f"REFUSED {purpose}: {code}{f' ({detail})' if detail else ''}; disable the robot and run the same command again (or pass --force)")
    return False


def _local_ipv4_addresses() -> List[str]:
    ips: List[str] = []
    for cmd in (["ip", "-o", "-4", "addr", "show"], ["ifconfig"]):
        try:
            p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=5)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue
        if p.returncode != 0:
            continue
        for m in re.finditer(r"\binet\s+(\d+\.\d+\.\d+\.\d+)", p.stdout):
            ip = m.group(1)
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
        if ips:
            break
    return ips


def _check_local_subnet_reachable(target_ip: str, mask: str) -> None:
    """Refuse --network before mutating the host if this laptop has no IP in target_ip/mask."""
    if os.environ.get("TALOS_SKIP_SUBNET_CHECK") == "1":
        return
    net = ipaddress.IPv4Network(f"{target_ip}/{mask}", strict=False)
    local_ips = _local_ipv4_addresses()
    if not local_ips:
        return
    for lip in local_ips:
        try:
            if ipaddress.IPv4Address(lip) in net:
                return
        except ValueError:
            continue
    raise ValueError(
        f"refusing --network: this workstation has no IPv4 address in {net} "
        f"(local addresses: {', '.join(local_ips)}); connect to the robot subnet first "
        "or omit --network while on a shop LAN"
    )


# --- Verbs -------------------------------------------------------------------

def cmd_provision(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host",
                                      "<host>", validate_host)
    build_host = bool(args.build_host or cfg["build_host"])
    do_network = bool(args.network)
    if do_network and not (cfg["static_ip"] or cfg["hostname"]):
        fail("--network requires an IPv4 [main_processor].address and/or hostname in deploy.toml")
        return 1
    if do_network and cfg["static_ip"]:
        _check_local_subnet_reachable(cfg["static_ip"], cfg["mask"])
    target = _ssh_target(cfg)

    plan = [
        f"Target main processor: {target} (prefix {cfg['prefix']})",
        "Stage 0: constant-command preflight (OS, arch, Xcode CLT, FileVault)",
    ]
    if build_host:
        plan.append("Stage 1 [user TTY, streaming]: install build toolchain via tools/setup.sh --yes")
    plan.append(
        "Stage 2 [sudo]: append SSH public key, harden power/OS/storage"
        + (" + disable competition radios" if args.radios_off else "")
    )
    if build_host and cfg["bundle"]:
        plan.append(f"Stage 3 [streaming]: warm Bazel cache and verify offline `--nofetch` build of {cfg['bundle']}")
    if do_network:
        plan.append(
            f"Stage 4 [sudo apply + non-root confirm, 45s auto-rollback]: set {cfg['interface']} "
            f"{cfg['static_ip'] or '(unchanged)'} / {cfg['mask']}"
            + (f" gw {cfg['router']}" if cfg["router"] else "")
            + (f", hostname={cfg['hostname']}" if cfg["hostname"] else "")
        )
    if args.write_ssh_config:
        plan.append("Write ~/.ssh/config.d/talos-<hostname>.conf snippet")
    say(_bold("Plan:"))
    for step in plan:
        say(f"  - {step}")

    if args.dry_run:
        say("dry-run complete: no changes made to laptop or main processor")
        return 0

    with SshSession(target, dry_run=False) as ssh:
        s0 = ssh.stage0_probe()
        say(f"connected: {s0['os']} {s0['arch']}" + (f" macOS {s0.get('macos_version', '')}" if s0["os"] == "Darwin" else ""))

        if s0["os"] == "Darwin":
            manual_items: List[str] = []
            if s0.get("filevault") and s0["filevault"] != "FileVault is Off.":
                manual_items.append(
                    f"FileVault is '{s0['filevault']}': turn off in System Settings > Privacy & Security > FileVault, "
                    "wait for decryption, reboot, then run the same command again."
                )
            if not s0["clt_ok"]:
                say("Xcode Command Line Tools are not installed (macOS /usr/bin/python3 stub cannot run yet).")
                if args.yes or confirm_action("Attempt headless Command Line Tools install via softwareupdate (needs internet + sudo)?"):
                    clt_script = (
                        "touch /tmp/.com.apple.dt.CommandLineTools.installondemand.in-progress && "
                        "pkg=$(softwareupdate -l 2>/dev/null | awk -F'* ' '/Command Line Tools/{print $2}' | sed 's/^Label: //' | tail -n 1) && "
                        "[ -n \"$pkg\" ] && softwareupdate -i \"$pkg\" --verbose; "
                        "rc=$?; rm -f /tmp/.com.apple.dt.CommandLineTools.installondemand.in-progress; exit $rc"
                    )
                    tty = ["-tt"] if sys.stdin.isatty() else []
                    sudo_argv = (["sudo"] if sys.stdin.isatty() else ["sudo", "-n"]) + ["sh", "-c", clt_script]
                    p = subprocess.run(["ssh"] + tty + ssh.ssh_opts() + ["--", target, _quote_remote_argv(sudo_argv)])
                    if p.returncode != 0:
                        fail("headless CLT install failed; run `xcode-select --install` on the Mini, then run the same command again")
                        return 1
                else:
                    fail("run `xcode-select --install` on the Mini, then run the same command again")
                    return 1
            if manual_items:
                warn("Manual macOS steps still required (cannot be bypassed by script):")
                for m in manual_items:
                    warn("  * " + m)

        # Stage 1: build-host toolchain in the user's own TTY session (streams live;
        # Homebrew needs non-root user + own sudo -v, and must run before SoftwareUpdate off).
        if build_host:
            say("installing/checking build toolchain via tools/setup.sh (user session)...")
            bh_res = ssh.call_agent(
                "setup-build-host",
                {},
                use_sudo=False,
                need_setup_sh=True,
                timeout=None,
                tty_if_interactive=True,
            )
            if not bh_res.get("ok"):
                fail(bh_res.get("error") or "tools/setup.sh failed")
                return 1

        key_path, pubkey = _find_local_ssh_pubkey()
        if key_path:
            say(f"using existing SSH public key {key_path}")

        eff_user, _ = _split_user_host(target, cfg["ssh_user"])
        apply_req = {
            "prefix": cfg["prefix"],
            "user": eff_user,
            "ip": cfg["static_ip"] if do_network else "",
            "mask": cfg["mask"],
            "router": cfg["router"] if do_network else "",
            "interface": cfg["interface"],
            "hostname": cfg["hostname"] if do_network else "",
            "competition_radios_off": bool(args.radios_off),
            "build_host": build_host,
            "check_cameras": bool(args.cameras),
            "studio_port": cfg["studio_port"],
            "ssh_public_key": pubkey,
            "ssh_connection": s0.get("ssh_connection", ""),
        }
        res = ssh.call_agent("apply", apply_req, use_sudo=True, need_setup_sh=build_host, timeout=300.0)
        _print_probe_items(res.get("items", []))
        for err in res.get("errors", []):
            fail(err)

        # Stage 3: verify offline pit build if --build-host and bundle known (streams live).
        if build_host and cfg["bundle"] and not res.get("errors"):
            repo_abs = os.path.realpath(repo_dir)
            siblings = discover_sibling_deps(repo_abs)
            _ensure_studio_web_built(
                repo_abs,
                siblings,
                no_studio=bool(cfg["no_studio_bundle"] and cfg["bundle"] == cfg["no_studio_bundle"]),
            )
            say(f"warming Bazel cache and proving offline `--nofetch` build of {cfg['bundle']} on {target}")
            _sync_workspace_for_remote_build(ssh, repo_dir)
            repo_name = os.path.basename(repo_abs)
            bres = ssh.call_agent("remote-build", {
                "repo_name": repo_name,
                "bundle": cfg["bundle"],
                "disk_cache_max_gb": cfg["disk_cache_max_gb"],
                "verify_nofetch": True,
                "install": False,
            }, use_sudo=False, timeout=None)
            if not bres.get("ok"):
                fail(f"offline --nofetch verification build failed: {bres.get('error', 'unknown error')}")
                return 1
            say("verified offline `--nofetch` bundle build succeeded")

        # Stage 4: transactional static Ethernet + hostname ONLY when explicitly requested via --network.
        if do_network and s0["os"] == "Darwin" and (cfg["static_ip"] or cfg["hostname"]):
            tx_id = secrets.token_hex(12)
            apply_delay_s = int(os.environ.get("TALOS_TEST_APPLY_DELAY_S", "2"))
            net_req = {
                "user": eff_user,
                "interface": cfg["interface"],
                "ip": cfg["static_ip"],
                "mask": cfg["mask"],
                "router": cfg["router"],
                "hostname": cfg["hostname"],
                "tx_id": tx_id,
                "rollback_timeout_s": 45,
                "apply_delay_s": apply_delay_s,
            }
            say("applying transactional network change (auto-reverts in 45s unless confirmed)...")
            nres = ssh.call_agent("apply-network", net_req, use_sudo=True, timeout=60.0)
            if not nres.get("ok"):
                fail(f"network change failed: {nres.get('error')}")
                return 1
            if nres.get("changed"):
                # Close old ControlMaster cleanly while the previous Ethernet IP is still alive
                # (the detached _commit-network helper applies the new IP after apply_delay_s).
                ssh.close()
                if apply_delay_s > 0:
                    time.sleep(apply_delay_s)
                if cfg["static_ip"]:
                    new_target = f"{eff_user}@{cfg['static_ip']}" if eff_user else cfg["static_ip"]
                else:
                    new_target = target
                say(f"reconnecting to {new_target} to confirm network transaction {tx_id} (no sudo required)...")
                confirmed = False
                last_err = "no response before deadline"
                deadline = time.monotonic() + 35.0
                while time.monotonic() < deadline:
                    try:
                        with SshSession(new_target) as ssh2:
                            cres = ssh2.call_agent("confirm-network", {
                                "tx_id": tx_id,
                                "interface": cfg["interface"],
                                "ip": cfg["static_ip"],
                                "hostname": cfg["hostname"],
                            }, use_sudo=False, timeout=15.0)
                            if cres.get("ok") and cres.get("confirmed"):
                                confirmed = True
                                say(f"confirmed static network on {new_target}: {cres.get('actual')}")
                                break
                            last_err = str(cres.get("error") or cres)
                    except Exception as exc:
                        last_err = str(exc)
                    time.sleep(1.0)
                if not confirmed:
                    fail(f"could not confirm network at {new_target} ({last_err}); main processor will auto-revert in <= 45s")
                    return 1
        elif do_network and s0["os"] != "Darwin":
            warn("--network static Ethernet configuration is not managed on Linux yet")

        if cfg["hostname"] and (cfg["static_ip"] or cfg["address"]):
            _write_or_print_ssh_stanza(cfg["hostname"], cfg["static_ip"] or cfg["address"],
                                       eff_user, bool(args.write_ssh_config))

        if not res.get("ok"):
            fail("provisioning finished with failing check(s) above; resolve them and run the same command again")
            return 1
        say(f"main processor {target} provisioned and all required checks passed")
        return 0


def _sync_workspace_for_remote_build(ssh: SshSession, repo_dir: str) -> List[str]:
    repo_abs = os.path.realpath(repo_dir)
    repo_name = os.path.basename(repo_abs)
    if not SAFE_PATH_RE.match(repo_name):
        raise ValueError(f"unsafe repository directory name {repo_name!r}")
    siblings = discover_sibling_deps(repo_abs)
    seen = {repo_name}
    for s in siblings:
        bn = os.path.basename(s)
        if not SAFE_PATH_RE.match(bn) or bn in seen:
            raise ValueError(f"invalid or colliding sibling directory name {bn!r}")
        seen.add(bn)

    remote_root = ".cache/talos-remote-build"
    ssh.run_const(["mkdir", "-p", remote_root], check=True)
    excludes = [
        "--exclude", "bazel-*",
        "--exclude", "studio/node_modules",
        "--exclude", "studio/dist",
        "--exclude", "controller_processor/rio/.gradle",
        "--exclude", "controller_processor/rio/build",
        "--exclude", ".DS_Store",
    ]
    say(f"syncing {repo_name} -> {ssh.target}:{remote_root}/{repo_name}")
    ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", repo_abs + "/", f"{ssh.target}:{remote_root}/{repo_name}/"])
    for s in siblings:
        bn = os.path.basename(s)
        say(f"syncing sibling {bn} -> {ssh.target}:{remote_root}/{bn}")
        ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", s + "/", f"{ssh.target}:{remote_root}/{bn}/"])

    studio_web = discover_studio_web_dir(repo_abs)
    if studio_web and os.path.isfile(os.path.join(studio_web, "index.html")):
        rel_studio = os.path.relpath(studio_web, os.path.dirname(repo_abs))
        if not rel_studio.startswith("..") and SAFE_PATH_RE.match(rel_studio):
            r_studio = f"{remote_root}/{rel_studio}"
            ssh.run_const(["mkdir", "-p", r_studio], check=True)
            say(f"syncing built Studio pages -> {ssh.target}:{r_studio}")
            ssh.rsync_cmd(["-aL", "--delete", "--", studio_web + "/", f"{ssh.target}:{r_studio}/"])
    return siblings


def _cmd_deploy_rio(args: argparse.Namespace, repo_dir: str, cfg: Dict[str, Any]) -> int:
    team = cfg["team"]
    if team is None:
        team = require_fact(cfg, "robot", "team", "FRC team number (1..25599)",
                            "deploy.toml [robot].team", lambda s: validate_team(int(s)))
    # Companion IPv4 must be explicitly stated (either CLI host IPv4 or deploy.toml IPv4), never silently derived.
    _, bare_override = _split_user_host(args.host or "")
    companion = bare_override if (bare_override and is_ipv4_literal(bare_override)) else cfg["static_ip"]
    if not companion:
        if cfg["address"] and not is_ipv4_literal(_split_user_host(cfg["address"])[1]):
            fail(
                f"deploy --rio requires an explicit IPv4 companion address (got {cfg['address']!r}); "
                "set an IPv4 [main_processor].address in deploy.toml or pass an IPv4 host argument"
            )
            return 1
        companion = require_fact(cfg, "main_processor", "address", "Main processor IPv4 address for -Pcompanion",
                                 "deploy.toml [main_processor].address", validate_ipv4_host)
    validate_ipv4_host(companion, "companion")
    cmd = [
        "bazel", "run", "@talos//controller_processor/rio:gradlew", "--",
        "deploy", f"-Pcompanion={companion}", f"-PteamNumber={team}",
    ]
    say(_bold("Plan (RoboRIO):"))
    say(f"  - {' '.join(cmd)}")
    if args.dry_run:
        say("dry-run complete: RoboRIO untouched")
        return 0
    p = subprocess.run(cmd, cwd=repo_dir)
    if p.returncode != 0:
        fail(f"RoboRIO deploy failed (exit {p.returncode})")
        return p.returncode
    say(f"RoboRIO program deployed (team={team}, companion={companion})")
    return 0


def cmd_deploy(args: argparse.Namespace, repo_dir: str) -> int:
    if args.enable_boot and args.no_restart:
        fail("--enable-boot loads and starts the boot service and cannot be combined with --no-restart")
        return 2
    cfg = resolve_config(repo_dir, host_override=args.host,
                         target_override=args.target, no_studio=args.no_studio)
    if args.rio:
        return _cmd_deploy_rio(args, repo_dir, cfg)

    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host",
                                      "<host>", validate_host)
    if not cfg["bundle"]:
        cfg["bundle"] = require_fact(cfg, "bundles", "default", "Bazel bundle target (e.g. //main_processor:robot_bundle_studio)",
                                     "--target", validate_target)

    repo_abs = os.path.realpath(repo_dir)
    if not (os.path.isfile(os.path.join(repo_abs, "MODULE.bazel")) or os.path.isfile(os.path.join(repo_abs, "WORKSPACE"))):
        fail(f"not a Bazel workspace: {repo_abs}")
        return 1

    siblings = discover_sibling_deps(repo_abs)
    ignore_dirty = {"deploy.toml"} if cfg.get("updated_toml") else set()
    check_git_clean(repo_abs, args.allow_dirty, ignore_paths=ignore_dirty)
    for s in siblings:
        check_git_clean(s, args.allow_dirty)

    target = _ssh_target(cfg)
    local_os, local_arch = platform.system(), platform.machine()

    with SshSession(target, dry_run=args.dry_run) as ssh:
        if args.dry_run:
            mode_desc = (
                args.mode
                if args.mode != "auto"
                else f"auto (push if remote matches {local_os}/{local_arch}, else remote-build)"
            )
            say(_bold("Plan:"))
            say(f"  - Target: {target} (prefix {cfg['prefix']})")
            say(f"  - Mode: {mode_desc}, bundle: {cfg['bundle']}")
            say("  - Pre-flight enabled-robot safety gate (blocks build & symlink flip if enabled)")
            say("  - Build + remote tools/deploy.sh install (warm-up + graph check + atomic flip)")
            if not args.no_restart:
                say("  - [sudo] atomic post-auth safety gate + " + ("enable-boot" if args.enable_boot else "service restart") + " + live manifest verification")
            say("dry-run complete: no changes made")
            return 0

        s0 = ssh.stage0_probe()
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            fail("Command Line Tools missing on target; run `./robot provision` first")
            return 1

        mode = args.mode
        if mode == "auto":
            mode = "push" if (local_os == s0["os"] and local_arch == s0["arch"]) else "remote-build"

        say(_bold("Plan:"))
        say(f"  - Target: {target} ({s0['os']} {s0['arch']}, prefix {cfg['prefix']})")
        say(f"  - Mode: {mode}, bundle: {cfg['bundle']}")
        if not args.no_restart:
            say("  - [sudo] atomic enabled-robot gate + " + ("deploy.sh enable-boot" if args.enable_boot else "service restart") + " + live manifest verification")

        # Pre-flight safety gate BEFORE remote-build CPU load or any current/previous flip
        # (including --no-restart, which still flips current/previous).
        pre_res = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "action": "none",
            "force": True,
            "allow_unknown_enabled": True,
        }, use_sudo=False)
        gate = pre_res.get("gate", {})
        purpose = (
            "remote build + deploy"
            if mode == "remote-build"
            else ("deploy (--no-restart)" if args.no_restart else "deploy")
        )
        if not _handle_gate_verdict(gate, args.force, args.allow_unknown_enabled, purpose):
            return 1
        allow_unknown_confirmed = (args.allow_unknown_enabled or gate.get("classification") == "UNKNOWN_ENABLED")

        # Optional local Studio page build when bundle expects studio_web.
        is_no_studio = bool(args.no_studio) or bool(cfg["no_studio_bundle"] and cfg["bundle"] == cfg["no_studio_bundle"])
        _ensure_studio_web_built(repo_abs, siblings, no_studio=is_no_studio)

        if mode == "push":
            say(f"building {cfg['bundle']} locally (--config=release)")
            p = subprocess.run(["bazel", "build", "--config=release", cfg["bundle"]], cwd=repo_abs)
            if p.returncode != 0:
                fail("local bazel build failed")
                return 1
            cq = subprocess.run(["bazel", "cquery", "--config=release", "--output=files", cfg["bundle"]],
                                cwd=repo_abs, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            rel_out = cq.stdout.splitlines()[0].strip() if cq.stdout.strip() else ""
            bundle_dir = os.path.join(repo_abs, rel_out) if rel_out else ""
            if not (bundle_dir and os.path.isfile(os.path.join(bundle_dir, "run.sh"))
                    and os.path.isfile(os.path.join(bundle_dir, "launcher"))):
                fail(f"built target {cfg['bundle']} produced no valid bundle at {bundle_dir!r}")
                return 1
            verify_launcher_binary(os.path.join(bundle_dir, "launcher"), s0["os"], s0["arch"])
            stage_rel = f".cache/talos-remote-build/stage_{secrets.token_hex(6)}"
            ssh.run_const(["mkdir", "-p", stage_rel], check=True)
            say(f"uploading bundle -> {target}:{stage_rel}")
            ssh.rsync_cmd(["-a", "--delete", "--", bundle_dir + "/", f"{target}:{stage_rel}/"])
            ires = ssh.call_agent("install", {
                "prefix": cfg["prefix"],
                "stage_rel": stage_rel,
                "no_warm_up": bool(args.no_warm_up),
                "cleanup_stage": True,
                "studio_port": cfg["studio_port"],
                "hint_bundle": gate.get("running_bundle", ""),
                "force": bool(args.force),
                "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False, timeout=None)
            if not ires.get("ok"):
                fail(ires.get("error") or "remote deploy.sh install failed")
                return 1
        else:
            _sync_workspace_for_remote_build(ssh, repo_dir)
            repo_name = os.path.basename(repo_abs)
            say(f"building {cfg['bundle']} natively on {target} (--config=release)")
            bres = ssh.call_agent("remote-build", {
                "repo_name": repo_name,
                "bundle": cfg["bundle"],
                "disk_cache_max_gb": cfg["disk_cache_max_gb"],
                "verify_nofetch": False,
                "install": True,
                "prefix": cfg["prefix"],
                "no_warm_up": bool(args.no_warm_up),
                "studio_port": cfg["studio_port"],
                "hint_bundle": gate.get("running_bundle", ""),
                "force": bool(args.force),
                "allow_unknown_enabled": bool(allow_unknown_confirmed),
            }, use_sudo=False, timeout=None)
            if not bres.get("ok"):
                fail(bres.get("error") or "remote build/install failed")
                return 1

        if args.no_restart:
            say(f"bundle installed at {cfg['prefix']}/current (--no-restart: boot service untouched)")
            return 0

        # Atomic in-sudo safety gate + restart (or enable-boot), then live session verification.
        eff_user, _ = _split_user_host(target, cfg["ssh_user"])
        action = "enable-boot" if args.enable_boot else "restart"
        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": action,
            "user": eff_user,
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=True, timeout=180.0)
        if not rres.get("ok"):
            fail(f"restart/enable-boot refused or failed: {rres.get('error') or rres.get('gate')}")
            return 1
        if rres.get("action_taken") == "not_loaded":
            warn("boot service is not loaded yet; bundle selected at current — run `./robot deploy --enable-boot` to start on boot")
            return 0

        vres = ssh.call_agent("verify-session", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "timeout_s": 20,
            "pre_session_id": gate.get("session_id", ""),
            "pre_start_wall_ns": gate.get("start_wall_ns", 0),
        }, use_sudo=False, timeout=60.0)
        if not vres.get("ok"):
            fail(vres.get("error", "live verification failed"))
            for ln in vres.get("stderr_tail", []):
                sys.stderr.write(f"  | {ln}\n")
            return 1
        rev = (vres.get("git_revision") or "unstamped")[:12]
        say(f"service running bundle {vres.get('bundle')}, session {vres.get('session_id')}, "
            f"revision {rev}, config_sha256 {vres.get('config_sha256', '')[:16]} matches")
        return 0


def cmd_status(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    if args.dry_run:
        say(f"[dry-run] would read main-processor service, live manifest, protocol version, and boot-check on {target}")
        return 0
    with SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        say(f"host:     {target} ({s0['os']} {s0['arch']})")
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            warn("Xcode Command Line Tools missing; run `./robot provision`")
            return 1
        res = ssh.call_agent("probe", {
            "prefix": cfg["prefix"],
            "user": cfg["ssh_user"],
            "studio_port": cfg["studio_port"],
            "interface": cfg["interface"],
            "ip": cfg["static_ip"],
            "mask": cfg["mask"],
            "router": cfg["router"],
            "hostname": cfg["hostname"],
        }, use_sudo=False)
        rt = res.get("runtime", {})
        svc = rt.get("service", {})
        bm = rt.get("bundle_manifest", {})
        lm = rt.get("live_manifest") or {}
        tel = rt.get("telemetry") or {}
        say(f"current:  {svc.get('current') or '(none)'}")
        if svc.get("previous"):
            say(f"previous: {svc.get('previous')}")
        say(f"service:  state={svc.get('state')} pid={svc.get('pid') or '-'}")
        if bm.get("config_sha256"):
            say(f"bundle:   config_sha256={str(bm['config_sha256'])[:16]} revision={str(bm.get('git_revision') or 'unstamped')[:12]}")
        if lm:
            say(f"live:     session={lm.get('session_id')} config_sha256={str(lm.get('config_sha256') or '')[:16]}")
        if tel:
            say(f"robot:    enabled={tel.get('enabled')} telemetry_age_ms={tel.get('age_ms')} protocol={tel.get('protocol_version_id')}")
            if tel.get("protocol_mismatch") in (1, True, "1"):
                warn(
                    f"PROTOCOL MISMATCH (main processor={tel.get('protocol_version_id')}, "
                    f"RoboRIO={tel.get('mismatched_protocol_version_id')}); fix: ./robot deploy --rio"
                )
        bc = res.get("boot_check") or {}
        say(f"boot:     {'ok' if bc.get('ok') else 'FAIL'}")
        return 0 if bc.get("ok") else 1


def cmd_check(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    with SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        say(f"auditing {target} ({s0['os']} {s0['arch']}, read-only)")
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            fail("Xcode Command Line Tools missing; fix: ./robot provision")
            return 1
        need_setup = bool(args.build_host or cfg["build_host"])
        res = ssh.call_agent("probe", {
            "prefix": cfg["prefix"],
            "user": cfg["ssh_user"],
            "studio_port": cfg["studio_port"],
            "interface": cfg["interface"],
            "ip": cfg["static_ip"],
            "mask": cfg["mask"],
            "router": cfg["router"],
            "hostname": cfg["hostname"],
            "competition_radios_off": bool(args.radios_off),
            "check_cameras": bool(args.cameras),
            "build_host": need_setup,
        }, use_sudo=False, need_setup_sh=need_setup)
        _print_probe_items(res.get("items", []))
        if args.qualify:
            if s0["os"] != "Darwin":
                warn("--qualify runs tools/mac_qualify.sh (macOS only)")
            else:
                repo_abs = os.path.realpath(repo_dir)
                siblings = discover_sibling_deps(repo_abs)
                talos_dir = _find_talos_dir(repo_abs, siblings, require_qualify=True)
                if not talos_dir:
                    fail("--qualify requires a local talOS checkout containing tools/mac_qualify.sh")
                    return 1
                talos_rel = ".cache/talos-remote-build/talos"
                ssh.run_const(["mkdir", "-p", ".cache/talos-remote-build"], check=True)
                excludes = [
                    "--exclude", "bazel-*",
                    "--exclude", "studio/node_modules",
                    "--exclude", "studio/dist",
                    "--exclude", "controller_processor/rio/.gradle",
                    "--exclude", "controller_processor/rio/build",
                    "--exclude", ".DS_Store",
                ]
                say(f"syncing talOS checkout for qualification -> {target}:{talos_rel}")
                ssh.rsync_cmd(["-a", "--delete"] + excludes + ["--", talos_dir + "/", f"{target}:{talos_rel}/"])
                qres = ssh.call_agent(
                    "qualify",
                    {"talos_rel": talos_rel},
                    use_sudo=False,
                    timeout=None,
                    tty_if_interactive=True,
                )
                if not qres.get("ok"):
                    fail(qres.get("error") or "mac_qualify.sh failed")
                    return 1
        if res.get("ok"):
            say("all required checks passed")
            return 0
        fail("one or more required checks failed (see fix lines above)")
        return 1


def cmd_rollback(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    say(_bold("Plan (rollback):"))
    say(f"  - Target: {target} (prefix {cfg['prefix']})")
    say("  - Pre-flight enabled-robot safety gate BEFORE swapping current/previous")
    if args.no_restart:
        say("  - remote deploy.sh rollback (--no-restart: boot service untouched)")
    else:
        say("  - remote deploy.sh rollback + [sudo] atomic gate + service restart + live verify")
    if args.dry_run:
        say("dry-run complete: no changes made")
        return 0

    with SshSession(target) as ssh:
        pre_res = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "action": "none",
            "force": True,
            "allow_unknown_enabled": True,
        }, use_sudo=False)
        gate = pre_res.get("gate", {})
        purpose = "rollback (--no-restart)" if args.no_restart else "rollback"
        if not _handle_gate_verdict(gate, args.force, args.allow_unknown_enabled, purpose):
            return 1
        allow_unknown_confirmed = (args.allow_unknown_enabled or gate.get("classification") == "UNKNOWN_ENABLED")

        rb_res = ssh.call_agent("rollback", {
            "prefix": cfg["prefix"],
            "no_warm_up": bool(args.no_warm_up),
        }, use_sudo=False, timeout=None)
        if not rb_res.get("ok"):
            fail(rb_res.get("error") or "remote deploy.sh rollback failed")
            return 1

        if args.no_restart:
            say(f"rolled back {cfg['prefix']}/current (--no-restart: boot service untouched)")
            return 0

        rres = ssh.call_agent("gate-and-restart", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "hint_bundle": gate.get("running_bundle", ""),
            "action": "restart",
            "force": bool(args.force),
            "allow_unknown_enabled": bool(allow_unknown_confirmed),
        }, use_sudo=True, timeout=180.0)
        if not rres.get("ok"):
            fail(f"restart after rollback refused or failed: {rres.get('error') or rres.get('gate')}")
            return 1
        if rres.get("action_taken") == "not_loaded":
            warn("boot service is not loaded yet; rolled back current — run `./robot deploy --enable-boot` to start on boot")
            return 0

        vres = ssh.call_agent("verify-session", {
            "prefix": cfg["prefix"],
            "studio_port": cfg["studio_port"],
            "timeout_s": 20,
            "pre_session_id": gate.get("session_id", ""),
            "pre_start_wall_ns": gate.get("start_wall_ns", 0),
        }, use_sudo=False, timeout=60.0)
        if not vres.get("ok"):
            fail(vres.get("error", "live verification after rollback failed"))
            return 1
        say(f"service running rolled-back bundle {vres.get('bundle')}, session {vres.get('session_id')}, "
            f"config_sha256 {vres.get('config_sha256', '')[:16]} matches")
        return 0


def cmd_logs(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    if args.dry_run:
        say(f"[dry-run] would read session logs under {target}:{cfg['prefix']}/logs via deploy.sh logs")
        return 0
    with SshSession(target) as ssh:
        s0 = ssh.stage0_probe()
        if s0["os"] == "Darwin" and not s0["clt_ok"]:
            fail("Command Line Tools missing on target; run `./robot provision` first")
            return 1
        lres = ssh.call_agent("logs", {"prefix": cfg["prefix"]}, use_sudo=False, timeout=60.0)
        return 0 if lres.get("ok") else int(lres.get("returncode") or 1)


def cmd_fetch(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    # Resolve relative paths against BUILD_WORKING_DIRECTORY under `bazel run`.
    base_cwd = os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
    dest = args.dest if os.path.isabs(args.dest) else os.path.normpath(os.path.join(base_cwd, args.dest))
    if not args.dry_run:
        os.makedirs(dest, exist_ok=True)
    with SshSession(target, dry_run=args.dry_run) as ssh:
        say(f"fetching sessions from {target}:{cfg['prefix']}/logs/ -> {dest}")
        ssh.rsync_cmd(["-a", "--", f"{target}:{cfg['prefix']}/logs/", dest + "/"])
    return 0


def cmd_clean(args: argparse.Namespace, repo_dir: str) -> int:
    cfg = resolve_config(repo_dir, host_override=args.host)
    if not cfg["address"]:
        cfg["address"] = require_fact(cfg, "main_processor", "address", "Main processor IP or SSH host", "<host>", validate_host)
    target = _ssh_target(cfg)
    with SshSession(target) as ssh:
        preview = ssh.call_agent("clean", {
            "prefix": cfg["prefix"],
            "keep": args.keep,
            "apply": False,
        }, use_sudo=False)
        if not preview.get("ok"):
            fail(preview.get("error", "clean preview failed"))
            return 1
        bundles = preview.get("prunable_bundles", [])
        caches = preview.get("cache_targets", [])
        total_mb = preview.get("total_bytes", 0) / (1024.0 * 1024.0)
        if not bundles and not caches:
            say("nothing to clean (logs are always preserved)")
            return 0
        say(_bold(f"Clean preview ({total_mb:.1f} MiB total; logs at {preview.get('logs_preserved')} are preserved):"))
        for b in bundles:
            say(f"  bundle (deploy.sh prune --keep {args.keep}): {b['path']} ({b['bytes'] / (1024.0 * 1024.0):.1f} MiB)")
        for c in caches:
            say(f"  cache:  {c['path']} ({c['bytes'] / (1024.0 * 1024.0):.1f} MiB)")
        if args.dry_run:
            say("dry-run complete: nothing deleted")
            return 0
        if not args.yes and not confirm_action(f"Remove {len(bundles)} old bundle(s) and {len(caches)} cache path(s)?"):
            say("cancelled; nothing deleted")
            return 1
        res = ssh.call_agent("clean", {
            "prefix": cfg["prefix"],
            "keep": args.keep,
            "apply": True,
        }, use_sudo=False)
        if not res.get("ok"):
            fail(res.get("error", "clean failed"))
            return 1
        say(f"removed {len(res.get('removed', []))} item(s) ({total_mb:.1f} MiB); logs preserved at {res.get('logs_preserved')}")
        return 0


# --- CLI parser (8 verbs, <= 6 primary override flags each) ------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="robot", description="Universal talOS provisioning and deployment front door")
    p.add_argument("--repo", default="", help="Robot repository root (defaults to BUILD_WORKSPACE_DIRECTORY or cwd)")
    sub = p.add_subparsers(dest="verb", required=True)

    p_prov = sub.add_parser("provision", help="Harden main processor, SSH key, build host, and optional static network")
    p_prov.add_argument("host", nargs="?", default=None, help="Override main_processor.address")
    p_prov.add_argument("--dry-run", action="store_true")
    p_prov.add_argument("--build-host", action="store_true", help="Install Bazel/C++/Python toolchain via setup.sh")
    p_prov.add_argument("--network", action="store_true", help="Apply static Ethernet IP/hostname from deploy.toml (45s rollback)")
    p_prov.add_argument("--radios-off", action="store_true", help="Disable competition radios (Wi-Fi/BT)")
    p_prov.add_argument("--cameras", action="store_true", help="Print camera inventory and TCC reminder")
    p_prov.add_argument("--write-ssh-config", action="store_true", help="Write ~/.ssh/config.d/talos-<host>.conf")
    p_prov.add_argument("--yes", action="store_true", help="Accept non-destructive prompts (e.g. headless CLT)")

    p_dep = sub.add_parser("deploy", help="Build, gate, install, restart and verify bundle (or --rio for RoboRIO)")
    p_dep.add_argument("host", nargs="?", default=None, help="Override main_processor.address")
    p_dep.add_argument("--rio", action="store_true", help="Deploy RoboRIO program with derived -Pcompanion/-PteamNumber")
    p_dep.add_argument("--no-studio", action="store_true", help="Use bundles.no_studio target")
    p_dep.add_argument("--target", default=None, help="Override Bazel bundle target")
    p_dep.add_argument("--mode", choices=("auto", "push", "remote-build"), default="auto")
    p_dep.add_argument("--enable-boot", action="store_true", help="Enable/update boot service via deploy.sh enable-boot")
    p_dep.add_argument("--no-restart", action="store_true", help="Install bundle without restarting service")
    p_dep.add_argument("--no-warm-up", action="store_true", help="Pass --no-warm-up to deploy.sh install")
    p_dep.add_argument("--allow-dirty", action="store_true", help="Allow deploying from dirty working tree")
    p_dep.add_argument("--allow-unknown-enabled", action="store_true", help="Confirm restart when enabled state is unknown")
    p_dep.add_argument("--force", action="store_true", help="Override confirmed ENABLED/STALE/503/UNREACHABLE refusal")
    p_dep.add_argument("--dry-run", action="store_true")

    p_st = sub.add_parser("status", help="Inspect main processor, live session, protocol version, and boot-check")
    p_st.add_argument("host", nargs="?", default=None)
    p_st.add_argument("--dry-run", action="store_true")

    p_chk = sub.add_parser("check", help="Read-only host audit with exact fix commands")
    p_chk.add_argument("host", nargs="?", default=None)
    p_chk.add_argument("--qualify", action="store_true", help="Also run tools/mac_qualify.sh")
    p_chk.add_argument("--radios-off", action="store_true")
    p_chk.add_argument("--cameras", action="store_true")
    p_chk.add_argument("--build-host", action="store_true")

    p_rb = sub.add_parser("rollback", help="Safe pre-gated rollback to previous bundle + live verify")
    p_rb.add_argument("host", nargs="?", default=None)
    p_rb.add_argument("--no-restart", action="store_true")
    p_rb.add_argument("--no-warm-up", action="store_true")
    p_rb.add_argument("--allow-unknown-enabled", action="store_true")
    p_rb.add_argument("--force", action="store_true")
    p_rb.add_argument("--dry-run", action="store_true")

    p_logs = sub.add_parser("logs", help="List and summarize remote session logs (read-only)")
    p_logs.add_argument("host", nargs="?", default=None)
    p_logs.add_argument("--dry-run", action="store_true")

    p_fetch = sub.add_parser("fetch", help="Fetch remote session directories to local destination")
    p_fetch.add_argument("dest", help="Local destination directory")
    p_fetch.add_argument("host", nargs="?", default=None)
    p_fetch.add_argument("--dry-run", action="store_true")

    p_clean = sub.add_parser("clean", help="Preview sizes and prune old bundles & build caches (never logs)")
    p_clean.add_argument("host", nargs="?", default=None)
    p_clean.add_argument("--keep", type=int, default=3, help="Number of newest bundles to keep (default: 3)")
    p_clean.add_argument("--yes", action="store_true")
    p_clean.add_argument("--dry-run", action="store_true")

    return p


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    repo_dir = args.repo or os.environ.get("BUILD_WORKSPACE_DIRECTORY") or os.getcwd()
    handlers = {
        "provision": cmd_provision,
        "deploy": cmd_deploy,
        "status": cmd_status,
        "check": cmd_check,
        "rollback": cmd_rollback,
        "logs": cmd_logs,
        "fetch": cmd_fetch,
        "clean": cmd_clean,
    }
    try:
        return handlers[args.verb](args, repo_dir)
    except (ValueError, RuntimeError, FileNotFoundError, subprocess.TimeoutExpired) as exc:
        fail(str(exc))
        return 1
    except KeyboardInterrupt:
        fail("interrupted")
        return 130


if __name__ == "__main__":
    sys.exit(main())
