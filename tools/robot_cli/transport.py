"""SSH ControlMaster transport and stdin-framed isolated (`python3 -I`) RPC.

Streams `remote_agent.build_standalone_source()` plus inline helper scripts and
JSON request payloads over stdin to `python3 -I -c _REMOTE_STDIN_LOADER`, so no
privileged scripts or JSON request/result files are ever staged in user-owned
directories and `cwd`/`PYTHONPATH`/user site-packages can never hijack imports.

Strictly Python 3.9+ stdlib syntax.
"""

import getpass
import json
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional

from . import config

SSH_CLOSE_TIMEOUT_S = 5
SSH_CONST_TIMEOUT_S = 30.0
RSYNC_TIMEOUT_S = 600.0
AGENT_DEFAULT_TIMEOUT_S = 300.0
SUDO_PROBE_TIMEOUT_S = 10.0


def _quote_remote_argv(argv: List[str]) -> str:
    """Quote an argv vector into one POSIX-shell command string for OpenSSH.

    OpenSSH concatenates trailing arguments with spaces and passes the result
    to `$LOGIN_SHELL -c`. Quoting each element preserves spaces, quotes, and
    `sh -c` scripts verbatim across bash/zsh/sh.
    """
    return " ".join(shlex.quote(a) for a in argv)


_REMOTE_STDIN_LOADER = (
    "import json,sys\n"
    "def _rx(n):\n"
    " b=bytearray()\n"
    " while len(b)<n:\n"
    "  c=sys.stdin.buffer.read(n-len(b))\n"
    "  if not c:raise EOFError('truncated agent stdin')\n"
    "  b.extend(c)\n"
    " return bytes(b)\n"
    "h=sys.stdin.buffer.readline().decode('ascii').split()\n"
    "assert len(h)==3 and h[0]=='TALOS_AGENT_STDIN_V1','bad agent framing'\n"
    "ab=_rx(int(h[1]));rb=_rx(int(h[2]))\n"
    "ns={'__name__':'__talos_remote_agent__'}\n"
    "exec(compile(ab,'remote_agent.py','exec'),ns)\n"
    "sys.exit(ns['run_stdin_framed'](sys.argv[1],json.loads(rb.decode('utf-8')),ab.decode('utf-8')))\n"
)

_DEPLOY_SH_VERBS = frozenset({
    "probe",
    "apply",
    "gate-and-restart",
    "clean",
    "install",
    "remote-build",
    "rollback",
    "logs",
})

_STREAMING_VERBS = frozenset({
    "setup-build-host",
    "install",
    "remote-build",
    "rollback",
    "qualify",
})


def _build_framed_agent_stdin(agent_bytes: bytes, payload: Dict[str, Any]) -> bytes:
    req_bytes = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    hdr = f"TALOS_AGENT_STDIN_V1 {len(agent_bytes)} {len(req_bytes)}\n".encode("ascii")
    return hdr + agent_bytes + req_bytes


def _load_standalone_agent_bytes() -> bytes:
    """Assemble the plain-text standalone remote agent source in memory."""
    from tools import remote_agent
    return remote_agent.build_standalone_source().encode("utf-8")


class SshSession:
    """Manages one SSH ControlMaster socket and stdin-framed remote_agent calls."""

    def __init__(self, target: str, dry_run: bool = False,
                 strict_host_key: Optional[str] = "accept-new"):
        config.validate_host(target)
        self.target = target
        self.dry_run = dry_run
        self._strict_host_key = strict_host_key
        self._use_control_master = (sys.platform != "win32")
        self._ctl_dir = tempfile.mkdtemp(prefix="talos-ssh-")
        if os.name != "nt":
            os.chmod(self._ctl_dir, 0o700)
        self._ctl_path = os.path.join(self._ctl_dir, "ctl")
        self._opened = False

    def __enter__(self) -> "SshSession":
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.close()

    def close(self) -> None:
        if self._opened and self._use_control_master and not self.dry_run:
            self._opened = False
            try:
                subprocess.run(
                    ["ssh", "-o", f"ControlPath={self._ctl_path}", "-O", "exit", "--", self.target],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=SSH_CLOSE_TIMEOUT_S,
                )
            except subprocess.TimeoutExpired:
                pass
        shutil.rmtree(self._ctl_dir, ignore_errors=True)

    def ssh_opts(self, batch: bool = False) -> List[str]:
        opts = [
            "-o", "ConnectTimeout=10",
            "-o", "ServerAliveInterval=5",
            "-o", "ServerAliveCountMax=3",
        ]
        if self._strict_host_key:
            opts.extend(["-o", f"StrictHostKeyChecking={self._strict_host_key}"])
        if self._use_control_master:
            opts.extend([
                "-o", "ControlMaster=auto",
                "-o", "ControlPersist=120",
                "-o", f"ControlPath={self._ctl_path}",
            ])
        if batch:
            opts.extend(["-o", "BatchMode=yes"])
        return opts

    def run_const(self, remote_argv: List[str], stdin_data: Optional[bytes] = None,
                  timeout: float = SSH_CONST_TIMEOUT_S, check: bool = False) -> subprocess.CompletedProcess:
        """Run a constant remote argv (shell-quoted for OpenSSH, zero user interpolation)."""
        self._opened = True
        cmd = ["ssh"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        if self.dry_run:
            config.say(f"[dry-run] {' '.join(cmd)}")
            return subprocess.CompletedProcess(cmd, 0, b"", b"")
        p = subprocess.run(cmd, input=stdin_data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
        if check and p.returncode != 0:
            raise RuntimeError(f"ssh command failed ({p.returncode}): {p.stderr.decode('utf-8', 'replace').strip()}")
        return p

    def rsync_cmd(self, args: List[str], timeout: float = RSYNC_TIMEOUT_S) -> None:
        self._opened = True
        ssh_e = " ".join(shlex.quote(x) for x in (["ssh"] + self.ssh_opts()))
        cmd = ["rsync", "-e", ssh_e] + args
        if self.dry_run:
            config.say(f"[dry-run] {' '.join(cmd)}")
            return
        p = subprocess.run(cmd, timeout=timeout)
        if p.returncode != 0:
            raise RuntimeError(f"rsync failed (exit {p.returncode})")

    def upload_dir(self, local_dir: str, remote_rel: str,
                   timeout: float = RSYNC_TIMEOUT_S,
                   chmod_u_w: bool = False) -> None:
        """Upload `local_dir` to `remote_rel` using rsync, falling back to tar-over-SSH.

        Supports Windows workstations and minimal SystemCore images that may
        lack `rsync`. When `chmod_u_w` is True, ensures uploaded staging files
        are user-writable (needed for read-only Bazel output bundles).
        """
        if (not config.SAFE_PATH_RE.match(remote_rel) or remote_rel.startswith("/")
                or remote_rel.startswith("-")
                or "/../" in ("/" + remote_rel + "/") or remote_rel in (".", "..")):
            raise ValueError(f"invalid remote staging path {remote_rel!r}")
        if self.dry_run:
            config.say(f"[dry-run] upload {local_dir} -> {self.target}:{remote_rel}")
            return
        has_local_rsync = shutil.which("rsync") is not None
        has_remote_rsync = (
            has_local_rsync
            and self.run_const(["sh", "-c", "command -v rsync >/dev/null 2>&1"]).returncode == 0
        )
        if has_remote_rsync:
            rsync_args = ["-a"]
            if chmod_u_w:
                rsync_args.append("--chmod=u+w")
            rsync_args.extend(["--delete", "--", local_dir + "/", f"{self.target}:{remote_rel}/"])
            self.rsync_cmd(rsync_args, timeout=timeout)
            return

        # Streaming tar-over-SSH fallback (works with Windows bsdtar + OpenSSH
        # and minimal Linux/SystemCore targets without rsync).
        self._opened = True
        restore_exec = ""
        if sys.platform == "win32":
            # Windows NTFS carries no POSIX +x bit, so bsdtar may record 0644
            # for bundle executables and scripts. Restore +x on the remote side.
            restore_exec = (
                ' && for f in "$1/run.sh" "$1/launcher" "$1/studio/studio_bridge"; do '
                '[ -f "$f" ] && chmod a+rx -- "$f"; done'
                ' && if [ -d "$1/bin" ]; then '
                'find "$1/bin" -maxdepth 1 -type f ! -name "*.repo_mapping" -exec chmod a+rx {} +; fi'
                ' && if [ -d "$1/python" ]; then '
                'find "$1/python" -path "*/bin/*" -type f -exec chmod a+rx {} +; fi'
            )
        extract_cmd = (
            'rm -rf -- "$1" && mkdir -p -- "$1" && tar -xf - -C "$1"'
            + (' && chmod -R u+w -- "$1"' if chmod_u_w else "")
            + restore_exec
        )
        remote_argv = ["sh", "-c", extract_cmd, "_", remote_rel]
        ssh_cmd = ["ssh"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        tar_proc = subprocess.Popen(
            ["tar", "-cf", "-", "-C", local_dir, "."],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            ssh_proc = subprocess.Popen(
                ssh_cmd,
                stdin=tar_proc.stdout,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            if tar_proc.stdout is not None:
                tar_proc.stdout.close()
            _, ssh_err = ssh_proc.communicate(timeout=timeout)
            _, tar_err = tar_proc.communicate(timeout=timeout)
            if tar_proc.returncode != 0:
                raise RuntimeError(
                    f"local tar archive failed (exit {tar_proc.returncode}): "
                    f"{(tar_err or b'').decode('utf-8', 'replace').strip()}"
                )
            if ssh_proc.returncode != 0:
                raise RuntimeError(
                    f"remote tar extract over SSH failed (exit {ssh_proc.returncode}): "
                    f"{(ssh_err or b'').decode('utf-8', 'replace').strip()}"
                )
        finally:
            if tar_proc.poll() is None:
                tar_proc.kill()
                tar_proc.wait()

    def download_dir(self, remote_dir: str, local_dir: str,
                     rsync_extra_args: Optional[List[str]] = None,
                     triage_only: bool = False,
                     timeout: float = RSYNC_TIMEOUT_S) -> None:
        """Download `remote_dir` into `local_dir` via rsync, falling back to tar-over-SSH.

        Supports Windows workstations lacking `rsync` (uses Windows bsdtar + OpenSSH).
        """
        if self.dry_run:
            config.say(f"[dry-run] download {self.target}:{remote_dir} -> {local_dir}")
            return
        os.makedirs(local_dir, exist_ok=True)
        has_local_rsync = shutil.which("rsync") is not None
        has_remote_rsync = (
            has_local_rsync
            and self.run_const(["sh", "-c", "command -v rsync >/dev/null 2>&1"]).returncode == 0
        )
        if has_remote_rsync:
            args = ["-a"] + list(rsync_extra_args or []) + [
                "--", f"{self.target}:{remote_dir.rstrip('/')}/", local_dir + "/",
            ]
            self.rsync_cmd(args, timeout=timeout)
            return

        self._opened = True
        if triage_only:
            tar_script = (
                'cd "$1" && '
                'files=""; '
                'for f in manifest.json graph.json session_class *.log *.txt; do '
                '[ -f "$f" ] && files="$files $f"; done; '
                'if [ -n "$files" ]; then tar -cf - $files; else tar -cf - --files-from /dev/null; fi'
            )
            remote_argv = ["sh", "-c", tar_script, "_", remote_dir]
        else:
            remote_argv = ["tar", "-cf", "-", "-C", remote_dir, "."]
        ssh_cmd = ["ssh"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        ssh_proc = subprocess.Popen(
            ssh_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            tar_proc = subprocess.Popen(
                ["tar", "-xf", "-", "-C", local_dir],
                stdin=ssh_proc.stdout,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            if ssh_proc.stdout is not None:
                ssh_proc.stdout.close()
            _, tar_err = tar_proc.communicate(timeout=timeout)
            _, ssh_err = ssh_proc.communicate(timeout=timeout)
            if ssh_proc.returncode != 0:
                raise RuntimeError(
                    f"remote tar stream over SSH failed (exit {ssh_proc.returncode}): "
                    f"{(ssh_err or b'').decode('utf-8', 'replace').strip()}"
                )
            if tar_proc.returncode != 0:
                raise RuntimeError(
                    f"local tar extract failed (exit {tar_proc.returncode}): "
                    f"{(tar_err or b'').decode('utf-8', 'replace').strip()}"
                )
        finally:
            if ssh_proc.poll() is None:
                ssh_proc.kill()
                ssh_proc.wait()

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
            "systemcore": False,
        }
        if os_name == "Darwin":
            sv = self.run_const(["sw_vers", "-productVersion"])
            out["macos_version"] = sv.stdout.decode("utf-8", "replace").strip()
            clt = self.run_const(["xcode-select", "-p"])
            out["clt_ok"] = (clt.returncode == 0 and bool(clt.stdout.strip()))
            fv = self.run_const(["fdesetup", "status"])
            fv_lines = fv.stdout.decode("utf-8", "replace").splitlines()
            out["filevault"] = fv_lines[0].strip() if fv_lines else ""
        elif os_name == "Linux":
            sc = self.run_const([
                "sh", "-c",
                "test -e /dev/mrccan/enabledro -o -e /usr/lib/libMrcLib.so "
                "-o -e /usr/lib/aarch64-linux-gnu/libMrcLib.so",
            ])
            out["systemcore"] = (sc.returncode == 0)
        return out

    def _stage_user_setup_scripts(self) -> str:
        """Stage setup.py (+ clang18.sh) in user cache solely for non-sudo interactive TTY setup."""
        cache_rel = ".cache/talos"
        tools_rel = f"{cache_rel}/tools"
        self.run_const(["mkdir", "-p", tools_rel], check=True)
        self.run_const(["chmod", "700", cache_rel], check=True)
        for name, mode in (("setup.py", "755"), ("clang18.sh", "644")):
            try:
                lp = config.find_tool_file(name)
            except FileNotFoundError:
                if name == "setup.py":
                    raise
                continue
            with open(lp, "rb") as f:
                raw = f.read()
            self.run_const(
                ["sh", "-c", 'cat > "$1" && chmod "$2" "$1"', "_", f"{tools_rel}/{name}", mode],
                stdin_data=raw,
                check=True,
            )
        return f"{tools_rel}/setup.py"

    def _run_interactive_user_tty(self, verb: str, request: Dict[str, Any],
                                  timeout: Optional[float]) -> Dict[str, Any]:
        """Run non-sudo interactive user-session TTY verbs without staging remote_agent.py."""
        path_wrap = (
            'for d in /opt/homebrew/bin /usr/local/bin; do '
            'case ":$PATH:" in *":$d:"*) ;; *) PATH="$PATH:$d" ;; esac; '
            'done; export PATH; exec "$@"'
        )
        if verb == "setup-build-host":
            setup_rel = self._stage_user_setup_scripts()
            remote_argv = [
                "sh", "-c", path_wrap, "_",
                "python3", "--", setup_rel, "--yes", "--no-studio", "--no-lint", "--no-cli",
            ]
            label = "setup.py"
        elif verb == "qualify":
            talos_rel = str(request.get("talos_rel") or ".cache/talos-remote-build/talos")
            if (not config.SAFE_PATH_RE.match(talos_rel) or talos_rel.startswith("/")
                    or talos_rel.startswith("-")
                    or "/../" in ("/" + talos_rel + "/") or talos_rel in (".", "..")):
                raise ValueError(f"invalid talos_rel {talos_rel!r}")
            remote_argv = [
                "sh", "-c", path_wrap, "_",
                "bash", "--", f"{talos_rel}/tools/mac_qualify.sh",
            ]
            label = "mac_qualify.sh"
        else:
            raise ValueError(f"unsupported interactive TTY verb {verb!r}")
        ssh_cmd = ["ssh", "-tt"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        self._opened = True
        proc = subprocess.run(ssh_cmd, timeout=timeout)
        return {
            "ok": proc.returncode == 0,
            "returncode": proc.returncode,
            "error": "" if proc.returncode == 0 else f"{label} failed (exit {proc.returncode})",
        }

    def call_agent(self, verb: str, request: Dict[str, Any], use_sudo: bool = False,
                   need_setup_sh: bool = False, timeout: Optional[float] = AGENT_DEFAULT_TIMEOUT_S,
                   tty_if_interactive: bool = False) -> Dict[str, Any]:
        """Stream standalone remote agent, helper scripts, and JSON request over stdin; read JSON from stdout."""
        if use_sudo and tty_if_interactive:
            raise ValueError("privileged agent calls cannot use tty_if_interactive")

        if self.dry_run:
            config.say(f"[dry-run] remote_agent {verb} (sudo={use_sudo}) request={json.dumps(request)}")
            return {"ok": True, "dry_run": True}

        if not use_sudo and tty_if_interactive and sys.stdin.isatty():
            return self._run_interactive_user_tty(verb, request, timeout)

        req_payload = dict(request)
        if verb in _DEPLOY_SH_VERBS and "deploy_sh" not in req_payload and "deploy_sh_source" not in req_payload:
            with open(config.find_tool_file("deploy.sh"), encoding="utf-8") as f:
                req_payload["deploy_sh_source"] = f.read()
            if "deploy_helper_py_source" not in req_payload:
                with open(config.find_tool_file("deploy_helper.py"), encoding="utf-8") as f:
                    req_payload["deploy_helper_py_source"] = f.read()
            if "deploy_vision_sign_py_source" not in req_payload:
                try:
                    with open(config.find_tool_file("deploy_vision_sign.py"), encoding="utf-8") as f:
                        req_payload["deploy_vision_sign_py_source"] = f.read()
                except FileNotFoundError:
                    pass
        if need_setup_sh and "setup_sh" not in req_payload and "setup_sh_source" not in req_payload:
            with open(config.find_tool_file("setup.py"), encoding="utf-8") as f:
                req_payload["setup_sh_source"] = f.read()
            try:
                with open(config.find_tool_file("clang18.sh"), encoding="utf-8") as f:
                    req_payload["clang18_sh_source"] = f.read()
            except FileNotFoundError:
                pass

        agent_bytes = _load_standalone_agent_bytes()
        stdin_bytes = _build_framed_agent_stdin(agent_bytes, req_payload)

        # Isolated mode (-I) ignores PYTHON* env vars, skips user site-packages,
        # and keeps cwd off sys.path so user-owned files cannot hijack sudo python3.
        py_bin = os.environ.get("TALOS_REMOTE_PYTHON3", "/usr/bin/python3")
        py_cmd = [py_bin, "-I", "-c", _REMOTE_STDIN_LOADER, verb]
        sudo_pw = ""
        if use_sudo:
            if (sys.stdin.isatty()
                    and self.run_const(["sudo", "-n", py_bin, "-I", "-c", "pass"],
                                       timeout=SUDO_PROBE_TIMEOUT_S).returncode != 0):
                try:
                    sudo_pw = getpass.getpass(f"[sudo] password for {self.target}: ")
                except EOFError:
                    raise RuntimeError("sudo password prompt cancelled (EOF)")
                remote_argv = ["sudo", "-S", "-p", ""] + py_cmd
                stdin_bytes = sudo_pw.encode("utf-8") + b"\n" + stdin_bytes
            else:
                remote_argv = ["sudo", "-n"] + py_cmd
        else:
            remote_argv = py_cmd

        ssh_cmd = ["ssh"] + self.ssh_opts() + ["--", self.target, _quote_remote_argv(remote_argv)]
        self._opened = True
        stream_output = (verb in _STREAMING_VERBS)
        if stream_output:
            proc = subprocess.run(
                ssh_cmd,
                input=stdin_bytes,
                stdout=subprocess.PIPE,
                stderr=None,
                timeout=timeout,
            )
            stderr_text = ""
        else:
            proc = subprocess.run(
                ssh_cmd,
                input=stdin_bytes,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=timeout,
            )
            stderr_text = (proc.stderr or b"").decode("utf-8", "replace").strip()

        stdout_text = (proc.stdout or b"").decode("utf-8", "replace")
        if sudo_pw:
            stdout_text = stdout_text.replace(sudo_pw, "<redacted>")
            stderr_text = stderr_text.replace(sudo_pw, "<redacted>")

        if not stdout_text.strip():
            if use_sudo and not sys.stdin.isatty() and proc.returncode != 0:
                raise RuntimeError(
                    "non-interactive sudo failed (sudo -n requires NOPASSWD or an interactive terminal)"
                    + (f": {stderr_text}" if stderr_text else "")
                )
            return {
                "ok": False,
                "error": f"remote agent ({verb}) exited {proc.returncode} without writing result"
                + (f": {stderr_text}" if stderr_text else ""),
            }
        try:
            data = json.loads(stdout_text)
        except ValueError as exc:
            err_detail = stderr_text or stdout_text.strip()
            return {
                "ok": False,
                "error": f"remote agent ({verb}) returned invalid JSON ({exc}): {err_detail}",
            }
        return data if isinstance(data, dict) else {"ok": False, "error": "non-object agent result"}
