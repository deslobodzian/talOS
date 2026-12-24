"""Pretty terminal UI, spinners, and live SystemCore health formatting for `./robot`.

Zero third-party dependencies (Python 3.9+ stdlib only, REQ-OPS-56).
Automatically degrades to plain, carriage-return-free text when stdout is not a
TTY, when `NO_COLOR` is set, when `TERM=dumb`, or when `--no-color` is passed.
"""

from contextlib import contextmanager
import ipaddress
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Dict, Iterator, List, Optional, Sequence, TextIO, Tuple

RULE_WIDTH_CHARS = 62
MIN_KEY_COL_WIDTH = 11
SPINNER_INTERVAL_S = 0.1
SPINNER_JOIN_TIMEOUT_S = 0.5
GIT_TIMEOUT_S = 3.0
GIT_SHORT_REV_LEN = 12
HEALTH_PROBE_TIMEOUT_S = 4.0
HEALTH_LOG_TAIL_BYTES = 65536
HEALTH_SAMPLE_ERRORS_MAX = 2
HEALTH_UNLICENSED_PREVIEW_MAX = 4
BYTES_PER_KIB = 1024.0
BYTES_PER_MIB = 1024.0 * 1024.0
BYTES_PER_GIB = 1024.0 * 1024.0 * 1024.0
SECONDS_PER_MINUTE = 60.0
HZ_PER_MHZ = 1_000_000.0
HZ_PER_KHZ = 1_000.0
MIN_RATE_ELAPSED_S = 0.05

_SPINNER_FRAMES_UTF8: Tuple[str, ...] = (
    "\u280b", "\u2819", "\u2839", "\u2838", "\u283c",
    "\u2834", "\u2826", "\u2827", "\u2807", "\u280f",
)
_SPINNER_FRAMES_ASCII: Tuple[str, ...] = ("|", "/", "-", "\\")

# Single-shot, read-only SystemCore health collector run over SSH after deploy
# or during `./robot status`. Uses `http.client` (no proxies, avoids colliding
# with urllib test matchers) and fails open per section so an absent diagnostic
# service never aborts deploy.
SYSTEMCORE_HEALTH_PROBE_SCRIPT = (
    "import http.client, json, os, re, subprocess, sys\n"
    "prefix = sys.argv[1] if len(sys.argv) > 1 else '/opt/talos'\n"
    "session_id = sys.argv[2] if len(sys.argv) > 2 else ''\n"
    "out = {'can': [], 'phoenix': None, 'hardware_log': None}\n"
    "try:\n"
    "    p = subprocess.run(['ip', '-s', '-details', 'link', 'show', 'type', 'can'],\n"
    "                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=1.5)\n"
    "    if p.returncode == 0 and p.stdout:\n"
    "        blocks = re.split(r'(?=^\\d+:\\s+)', p.stdout, flags=re.M)\n"
    "        for blk in blocks:\n"
    "            m_if = re.match(r'^\\d+:\\s+([^:@]+):\\s+<([^>]*)>.*\\bstate\\s+(\\S+)', blk)\n"
    "            if not m_if:\n"
    "                continue\n"
    "            iface, flags, oper = m_if.group(1).strip(), m_if.group(2), m_if.group(3)\n"
    "            if 'UP' not in flags.split(',') and oper != 'UP':\n"
    "                continue\n"
    "            m_st = re.search(r'\\bcan\\s+(?:<([^>]*)>\\s+)?state\\s+(\\S+)', blk)\n"
    "            can_flags = (m_st.group(1) or '') if m_st else ''\n"
    "            can_state = m_st.group(2) if m_st else oper\n"
    "            m_br = re.search(r'\\bbitrate\\s+(\\d+)', blk)\n"
    "            m_dbr = re.search(r'\\bdbitrate\\s+(\\d+)', blk)\n"
    "            errs = 0\n"
    "            m_rx = re.search(r'RX:\\s+bytes\\s+packets\\s+errors\\s+dropped[^\\n]*\\n\\s*\\d+\\s+\\d+\\s+(\\d+)\\s+(\\d+)', blk)\n"
    "            if m_rx:\n"
    "                errs += int(m_rx.group(1)) + int(m_rx.group(2))\n"
    "            m_tx = re.search(r'TX:\\s+bytes\\s+packets\\s+errors\\s+dropped[^\\n]*\\n\\s*\\d+\\s+\\d+\\s+(\\d+)\\s+(\\d+)', blk)\n"
    "            if m_tx:\n"
    "                errs += int(m_tx.group(1)) + int(m_tx.group(2))\n"
    "            m_be = re.search(r're-started\\s+bus-errors[^\\n]*\\n\\s*\\d+\\s+(\\d+)', blk)\n"
    "            if m_be:\n"
    "                errs += int(m_be.group(1))\n"
    "            out['can'].append({\n"
    "                'name': iface,\n"
    "                'fd': 'FD' in can_flags.split(','),\n"
    "                'state': can_state,\n"
    "                'bitrate': int(m_br.group(1)) if m_br else 0,\n"
    "                'dbitrate': int(m_dbr.group(1)) if m_dbr else 0,\n"
    "                'errors': errs,\n"
    "            })\n"
    "except Exception:\n"
    "    pass\n"
    "try:\n"
    "    conn = http.client.HTTPConnection('127.0.0.1', 1250, timeout=1.5)\n"
    "    conn.request('GET', '/?action=getdevices')\n"
    "    resp = conn.getresponse()\n"
    "    body = resp.read()\n"
    "    conn.close()\n"
    "    if resp.status == 200:\n"
    "        devs = json.loads(body.decode('utf-8', 'replace')).get('DeviceArray') or []\n"
    "        pro = sum(1 for d in devs if d.get('IsPROLicensed'))\n"
    "        fd = sum(1 for d in devs if d.get('IsCANFD'))\n"
    "        unlic = [\n"
    "            str(d.get('Name') or f\"{d.get('Model', 'dev')}#{d.get('ID', '?')}\")\n"
    "            for d in devs if not d.get('IsPROLicensed')\n"
    "        ]\n"
    "        out['phoenix'] = {'total': len(devs), 'pro': pro, 'fd': fd, 'unlicensed': unlic}\n"
    "except Exception:\n"
    "    pass\n"
    "if session_id:\n"
    "    log_path = os.path.join(prefix, 'logs', session_id, 'hardware_node.log')\n"
    "    if os.path.isfile(log_path):\n"
    "        try:\n"
    "            with open(log_path, 'rb') as fh:\n"
    "                fh.seek(0, os.SEEK_END)\n"
    "                size = fh.tell()\n"
    "                fh.seek(max(0, size - 65536))\n"
    "                text = fh.read().decode('utf-8', 'replace')\n"
    "            err_re = re.compile(r'\\b(error|failed|unlicensed|UsingProFeatureOnUnlicensedDevice|fatal)\\b', re.I)\n"
    "            errs = [ln.strip() for ln in text.splitlines() if ln.strip() and err_re.search(ln)]\n"
    "            out['hardware_log'] = {'error_count': len(errs), 'samples': errs[:2]}\n"
    "        except Exception:\n"
    "            pass\n"
    "sys.stdout.write(json.dumps(out, separators=(',', ':')) + '\\n')\n"
)


def _stream_is_utf8(stream: TextIO) -> bool:
    enc = (getattr(stream, "encoding", None) or "").lower()
    return "utf" in enc


def _stream_supports_color(stream: TextIO, no_color: bool = False) -> bool:
    if no_color or os.environ.get("NO_COLOR"):
        return False
    if os.environ.get("TERM", "").lower() == "dumb":
        return False
    isatty = getattr(stream, "isatty", None)
    return bool(isatty and isatty())


def format_duration(seconds: float) -> str:
    """Format elapsed seconds compactly (`0.4s`, `12.3s`, `1m 14s`)."""
    secs = max(0.0, float(seconds))
    if secs >= SECONDS_PER_MINUTE:
        mins = int(secs // SECONDS_PER_MINUTE)
        rem = secs - mins * SECONDS_PER_MINUTE
        return f"{mins}m {rem:.0f}s"
    return f"{secs:.1f}s"


def format_bytes(num_bytes: int) -> str:
    """Format byte counts in IEC units (`842 B`, `14.2 KiB`, `34.2 MiB`)."""
    n = max(0, int(num_bytes))
    if n >= BYTES_PER_GIB:
        return f"{n / BYTES_PER_GIB:.2f} GiB"
    if n >= BYTES_PER_MIB:
        return f"{n / BYTES_PER_MIB:.1f} MiB"
    if n >= BYTES_PER_KIB:
        return f"{n / BYTES_PER_KIB:.1f} KiB"
    return f"{n} B"


def format_rate(num_bytes: int, elapsed_s: float) -> str:
    """Format upload throughput (`28.5 MiB/s`), or empty string when too fast to measure."""
    if num_bytes <= 0 or elapsed_s < MIN_RATE_ELAPSED_S:
        return ""
    return f"{format_bytes(int(num_bytes / elapsed_s))}/s"


def format_bitrate(bps: int) -> str:
    """Format CAN bitrates concisely (`1M`, `10M`, `500k`)."""
    if bps <= 0:
        return "?"
    if bps >= HZ_PER_MHZ:
        val = bps / HZ_PER_MHZ
        return f"{int(val)}M" if val.is_integer() else f"{val:.1f}M"
    if bps >= HZ_PER_KHZ:
        val = bps / HZ_PER_KHZ
        return f"{int(val)}k" if val.is_integer() else f"{val:.1f}k"
    return f"{bps}"


def compute_dir_size_bytes(path: str) -> int:
    """Sum regular file sizes under `path` without following symlinks outside the bundle."""
    total = 0
    if not os.path.isdir(path):
        return 0
    for root, _, files in os.walk(path):
        for fname in files:
            fpath = os.path.join(root, fname)
            try:
                st = os.lstat(fpath)
                if os.path.isfile(fpath) and not os.path.islink(fpath):
                    total += st.st_size
            except OSError:
                continue
    return total


def git_source_summary(repo_abs: str) -> Tuple[str, str, int]:
    """Return `(short_rev, branch_name, dirty_file_count)` best-effort for display."""
    rev = ""
    branch = ""
    dirty_count = 0
    try:
        p_rev = subprocess.run(
            ["git", "-C", repo_abs, "rev-parse", "HEAD"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=GIT_TIMEOUT_S,
        )
        if p_rev.returncode == 0:
            rev = p_rev.stdout.strip()[:GIT_SHORT_REV_LEN]
        p_br = subprocess.run(
            ["git", "-C", repo_abs, "rev-parse", "--abbrev-ref", "HEAD"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=GIT_TIMEOUT_S,
        )
        if p_br.returncode == 0:
            br = p_br.stdout.strip()
            if br and br != "HEAD":
                branch = br
        p_st = subprocess.run(
            ["git", "-C", repo_abs, "status", "--porcelain"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=GIT_TIMEOUT_S,
        )
        if p_st.returncode == 0:
            dirty_count = sum(1 for ln in p_st.stdout.splitlines() if ln.strip())
    except (OSError, subprocess.TimeoutExpired):
        pass
    return rev, branch, dirty_count


def format_source_summary(rev: str, branch: str, dirty_count: int) -> Tuple[str, str]:
    """Format `(display_text, tone)` for the Plan card's Source row."""
    if not rev:
        return "nogit", "dim"
    base = f"{branch} @ {rev}" if branch else rev
    if dirty_count > 0:
        noun = "change" if dirty_count == 1 else "changes"
        return f"{base} ({dirty_count} uncommitted {noun})", "warn"
    return f"{base} (clean)", "ok"


def resolve_display_ip(host: str) -> str:
    """Resolve a hostname like `robot.local` to IPv4 for display; empty for IPv4 literals."""
    bare = (host or "").strip()
    if not bare:
        return ""
    try:
        ipaddress.IPv4Address(bare)
        return ""
    except ValueError:
        pass
    try:
        ip = socket.gethostbyname(bare)
        return ip if ip and ip != bare else ""
    except OSError:
        return ""


def parse_systemcore_health(raw_stdout: str) -> Optional[Dict[str, Any]]:
    """Parse JSON emitted by `SYSTEMCORE_HEALTH_PROBE_SCRIPT`; None on empty/invalid data."""
    text = (raw_stdout or "").strip()
    if not text:
        return None
    try:
        data = json.loads(text)
    except ValueError:
        return None
    return data if isinstance(data, dict) else None


def format_health_rows(health: Optional[Dict[str, Any]]) -> Tuple[List[Tuple[str, str, str]], List[str]]:
    """Convert parsed SystemCore health snapshot into `(summary_rows, warning_notices)`."""
    rows: List[Tuple[str, str, str]] = []
    notices: List[str] = []
    if not isinstance(health, dict):
        return rows, notices

    can_list = health.get("can")
    if isinstance(can_list, list) and can_list:
        parts: List[str] = []
        all_healthy = True
        for entry in can_list:
            if not isinstance(entry, dict):
                continue
            name = str(entry.get("name") or "can")
            is_fd = bool(entry.get("fd"))
            state = str(entry.get("state") or "UNKNOWN")
            br = int(entry.get("bitrate") or 0)
            dbr = int(entry.get("dbitrate") or 0)
            errs = int(entry.get("errors") or 0)
            speed = (
                f"CAN FD {format_bitrate(br)}/{format_bitrate(dbr)}"
                if is_fd and dbr > 0
                else (f"CAN 2.0 {format_bitrate(br)}" if br > 0 else "CAN")
            )
            parts.append(f"{name} ({speed}, {state}, {errs} err)")
            if state != "ERROR-ACTIVE" or errs > 0 or not is_fd:
                all_healthy = False
        if parts:
            rows.append(("CAN bus", "; ".join(parts), "ok" if all_healthy else "warn"))

    phoenix = health.get("phoenix")
    if isinstance(phoenix, dict) and int(phoenix.get("total") or 0) > 0:
        total = int(phoenix["total"])
        pro = int(phoenix.get("pro") or 0)
        fd = int(phoenix.get("fd") or 0)
        unlic = [str(u) for u in (phoenix.get("unlicensed") or []) if u]
        ok = (pro == total and fd == total)
        val = f"{pro}/{total} Pro licensed, {fd}/{total} CAN FD"
        rows.append(("Phoenix", val, "ok" if ok else "warn"))
        if unlic:
            preview = ", ".join(unlic[:HEALTH_UNLICENSED_PREVIEW_MAX])
            extra = (
                f" (+{len(unlic) - HEALTH_UNLICENSED_PREVIEW_MAX} more)"
                if len(unlic) > HEALTH_UNLICENSED_PREVIEW_MAX
                else ""
            )
            notices.append(f"Unlicensed Phoenix device(s): {preview}{extra}")

    hw_log = health.get("hardware_log")
    if isinstance(hw_log, dict) and "error_count" in hw_log:
        err_count = int(hw_log.get("error_count") or 0)
        samples = [str(s) for s in (hw_log.get("samples") or []) if s]
        if err_count == 0:
            rows.append(("Hardware", "0 errors in hardware_node.log", "ok"))
        else:
            noun = "error" if err_count == 1 else "errors"
            rows.append(("Hardware", f"{err_count} {noun} in hardware_node.log", "warn"))
            for sample in samples[:HEALTH_SAMPLE_ERRORS_MAX]:
                notices.append(f"hardware_node.log: {sample}")

    return rows, notices


class _LiveSpinner:
    """Lightweight TTY-only background spinner that cleanly erases itself on stop."""

    def __init__(
        self,
        stream: TextIO,
        prefix: str,
        frames: Sequence[str],
        dim_fn: Callable[[str], str],
        accent_fn: Callable[[str], str],
        monotonic: Callable[[], float],
    ) -> None:
        self._stream = stream
        self._prefix = prefix
        self._frames = frames
        self._dim = dim_fn
        self._accent = accent_fn
        self._monotonic = monotonic
        self._start = monotonic()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._active = False

    def start(self) -> None:
        self._active = True
        self._render(0)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _render(self, idx: int) -> None:
        frame = self._accent(self._frames[idx % len(self._frames)])
        elapsed = self._dim(format_duration(self._monotonic() - self._start))
        with self._lock:
            if not self._active:
                return
            self._stream.write(f"\r\033[K  {frame} {self._prefix}  {elapsed}")
            self._stream.flush()

    def _loop(self) -> None:
        idx = 1
        while not self._stop_evt.wait(SPINNER_INTERVAL_S):
            self._render(idx)
            idx += 1

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=SPINNER_JOIN_TIMEOUT_S)
            self._thread = None
        with self._lock:
            if self._active:
                self._active = False
                self._stream.write("\r\033[K")
                self._stream.flush()


class StepHandle:
    """Mutable handle yielded by `DeployUI.step(...)` to record step outcome & detail."""

    def __init__(self, ui: "DeployUI", index: int, total: int, label: str, start_s: float) -> None:
        self._ui = ui
        self.index = index
        self.total = total
        self.label = label
        self.start_s = start_s
        self.status: Optional[str] = None
        self.detail: str = ""
        self._spinner: Optional[_LiveSpinner] = None

    def set_spinner(self, spinner: Optional[_LiveSpinner]) -> None:
        self._spinner = spinner

    def pause_spinner(self) -> None:
        """Stop any live spinner before interactive input or child terminal output."""
        if self._spinner is not None:
            self._spinner.stop()
            self._spinner = None

    def ok(self, detail: str = "") -> None:
        self.status = "ok"
        self.detail = detail

    def warn(self, detail: str = "") -> None:
        self.status = "warn"
        self.detail = detail

    def fail(self, detail: str = "") -> None:
        self.status = "fail"
        self.detail = detail


class DeployUI:
    """Structured terminal renderer for SystemCore deploy, build-only, and cleanup."""

    def __init__(
        self,
        *,
        stdout: Optional[TextIO] = None,
        stderr: Optional[TextIO] = None,
        no_color: bool = False,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self.stdout = stdout if stdout is not None else sys.stdout
        self.stderr = stderr if stderr is not None else sys.stderr
        self.monotonic = monotonic
        self.color = _stream_supports_color(self.stdout, no_color=no_color)
        self.stderr_color = _stream_supports_color(self.stderr, no_color=no_color)
        self.is_tty = bool(getattr(self.stdout, "isatty", lambda: False)())
        self.utf8 = _stream_is_utf8(self.stdout)
        self.started_at = monotonic()

        self.sym_ok = "\u2713" if self.utf8 else "[ok]"
        self.sym_fail = "\u2717" if self.utf8 else "[FAIL]"
        self.sym_warn = "!" if self.utf8 else "[!]"
        self.sym_run = "\u25b8" if self.utf8 else ">"
        self.sym_dot = "\u00b7" if self.utf8 else "-"
        self.sym_arrow = "\u2192" if self.utf8 else "->"
        self.sym_rule = "\u2500" if self.utf8 else "-"

    def _style(self, code: str, text: str, *, on_stderr: bool = False) -> str:
        use = self.stderr_color if on_stderr else self.color
        return f"\033[{code}m{text}\033[0m" if use else text

    def bold(self, s: str) -> str:
        return self._style("1", s)

    def dim(self, s: str) -> str:
        return self._style("2", s)

    def cyan(self, s: str) -> str:
        return self._style("36", s)

    def bold_cyan(self, s: str) -> str:
        return self._style("1;36", s)

    def green(self, s: str) -> str:
        return self._style("32", s)

    def bold_green(self, s: str) -> str:
        return self._style("1;32", s)

    def yellow(self, s: str) -> str:
        return self._style("33", s)

    def bold_yellow(self, s: str) -> str:
        return self._style("1;33", s)

    def red(self, s: str, *, on_stderr: bool = False) -> str:
        return self._style("1;31", s, on_stderr=on_stderr)

    def _apply_tone(self, text: str, tone: str) -> str:
        if tone == "ok":
            return self.green(text)
        if tone == "warn":
            return self.yellow(text)
        if tone == "fail":
            return self.red(text)
        if tone == "accent":
            return self.bold_cyan(text)
        if tone == "bold":
            return self.bold(text)
        if tone == "dim":
            return self.dim(text)
        return text

    def _write(self, line: str) -> None:
        self.stdout.write(line + "\n")
        self.stdout.flush()

    def _write_err(self, line: str) -> None:
        self.stderr.write(line + "\n")
        self.stderr.flush()

    def rule(self, indent: int = 2) -> None:
        self._write((" " * indent) + self.dim(self.sym_rule * RULE_WIDTH_CHARS))

    def banner(self, title: str, subtitle: str = "") -> None:
        head = self.bold_cyan(title)
        if subtitle:
            head = f"{head}  {self.dim(self.sym_dot)}  {self.dim(subtitle)}"
        self._write("")
        self._write(f"  {head}")
        self.rule()

    def kv_table(self, rows: Sequence[Tuple[str, str, str]], indent: int = 2) -> None:
        if not rows:
            return
        width = max(MIN_KEY_COL_WIDTH, max(len(k) for k, _, _ in rows) + 2)
        pad = " " * indent
        for key, value, tone in rows:
            k_str = self.dim(f"{key:<{width}}")
            v_str = self._apply_tone(value, tone)
            self._write(f"{pad}{k_str}{v_str}")

    def plan_card(self, title: str, rows: Sequence[Tuple[str, str, str]], subtitle: str = "") -> None:
        self.banner(title, subtitle=subtitle)
        self.kv_table(rows)
        self.rule()

    def note(self, msg: str) -> None:
        self._write(f"  {self.dim(self.sym_dot)} {msg}")

    def warn(self, msg: str) -> None:
        tag = self._style("1;33", "WARN", on_stderr=True)
        self._write_err(f"  {tag}  {msg}")

    def error(self, msg: str, tail_lines: Sequence[str] = (), hints: Sequence[str] = ()) -> None:
        sym = self.red(self.sym_fail, on_stderr=True)
        tag = self.red("error:", on_stderr=True)
        self._write_err(f"  {sym} {tag} {msg}")
        for ln in tail_lines:
            self._write_err(f"      | {ln}")
        for hint in hints:
            htag = self._style("36", "hint:", on_stderr=True)
            self._write_err(f"      {htag} {hint}")

    def _emit_step_result(self, handle: StepHandle, elapsed_s: float) -> None:
        status = handle.status or "ok"
        badge = self.dim(f"[{handle.index}/{handle.total}]")
        dur = self.dim(f"({format_duration(elapsed_s)})")
        if status == "fail":
            sym = self.red(self.sym_fail)
            label_s = self.red(handle.label)
            detail_s = f"  {self.red(handle.detail)}" if handle.detail else ""
        elif status == "warn":
            sym = self.bold_yellow(self.sym_warn)
            label_s = self.bold(handle.label)
            detail_s = f"  {self.yellow(handle.detail)}" if handle.detail else ""
        else:
            sym = self.bold_green(self.sym_ok)
            label_s = self.bold(handle.label)
            detail_s = f"  {self.dim(handle.detail)}" if handle.detail else ""
        self._write(f"  {sym} {badge} {label_s}{detail_s}  {dur}")

    @contextmanager
    def step(
        self,
        index: int,
        total: int,
        label: str,
        *,
        spin: bool = True,
        streaming_note: str = "",
    ) -> Iterator[StepHandle]:
        """Run one numbered deploy step with optional TTY spinner and elapsed timer."""
        start_s = self.monotonic()
        handle = StepHandle(self, index, total, label, start_s)
        badge = self.dim(f"[{index}/{total}]")
        prefix = f"{badge} {self.bold(label)}"

        spinner: Optional[_LiveSpinner] = None
        if spin and self.is_tty:
            frames = _SPINNER_FRAMES_UTF8 if self.utf8 else _SPINNER_FRAMES_ASCII
            spinner = _LiveSpinner(
                self.stdout, prefix, frames, self.dim, self.cyan, self.monotonic
            )
            handle.set_spinner(spinner)
            spinner.start()
        elif not spin:
            note_s = f"  {self.dim(streaming_note)}" if streaming_note else ""
            self._write(f"  {self.cyan(self.sym_run)} {prefix}{note_s}")

        try:
            yield handle
        except BaseException:
            handle.pause_spinner()
            if handle.status is None:
                handle.fail()
            self._emit_step_result(handle, self.monotonic() - start_s)
            raise
        else:
            handle.pause_spinner()
            self._emit_step_result(handle, self.monotonic() - start_s)

    def summary_card(
        self,
        title: str,
        rows: Sequence[Tuple[str, str, str]],
        *,
        status: str = "ok",
        notices: Sequence[str] = (),
        elapsed_s: Optional[float] = None,
    ) -> None:
        total_s = (self.monotonic() - self.started_at) if elapsed_s is None else elapsed_s
        dur = self.dim(f"({format_duration(total_s)})")
        if status == "warn":
            head = f"{self.bold_yellow(self.sym_warn)} {self.bold_yellow(title)}  {dur}"
        elif status == "fail":
            head = f"{self.red(self.sym_fail)} {self.red(title)}  {dur}"
        else:
            head = f"{self.bold_green(self.sym_ok)} {self.bold_green(title)}  {dur}"
        self._write("")
        self._write(f"  {head}")
        self.rule()
        self.kv_table(rows)
        self.rule()
        for msg in notices:
            self._write(f"  {self.bold_yellow(self.sym_warn)} {self.yellow(msg)}")
        self._write("")

    def dry_run_done(self, msg: str = "dry-run complete: no changes made") -> None:
        self._write(f"  {self.dim(msg)}")
        self._write("")


def team_subtitle(cfg: Dict[str, Any]) -> str:
    """Return banner subtitle (`Team 1234` or `WPILib SystemCore`)."""
    team = cfg.get("team")
    return f"Team {team}" if team else "WPILib SystemCore"


def probe_systemcore_health(ssh: Any, prefix: str, session_id: str) -> Optional[Dict[str, Any]]:
    """Best-effort read-only snapshot of CAN bus, Phoenix licensing, and hardware_node.log."""
    try:
        res = ssh.run_const(
            ["python3", "-I", "-c", SYSTEMCORE_HEALTH_PROBE_SCRIPT, prefix, session_id],
            timeout=HEALTH_PROBE_TIMEOUT_S,
        )
    except (OSError, RuntimeError, subprocess.TimeoutExpired):
        return None
    if res.returncode != 0:
        return None
    raw = (res.stdout or b"").decode("utf-8", "replace")
    return parse_systemcore_health(raw)


def _format_discovery_note(disc_note: str, arrow: str = "->") -> str:
    prefix = "auto-discover order: "
    if disc_note.startswith(prefix):
        items = [p.strip() for p in disc_note[len(prefix):].split(",") if p.strip()]
        if items:
            return f" {arrow} ".join(items)
    return disc_note


def build_cleanup_plan_rows(
    *,
    target: str,
    prefix: str,
    target_os: str,
    target_arch: str,
    disc_note: Optional[str],
    has_ssh_password: bool,
    strict_host_key: bool,
    dry_run: bool,
    arrow: str = "->",
) -> List[Tuple[str, str, str]]:
    """Build aligned KV rows for the SystemCore cleanup & WPILib restore plan card."""
    target_desc = (
        f"{target} (expect {target_os} {target_arch}, prefix {prefix})"
        if dry_run
        else f"{target} (prefix {prefix})"
    )
    rows: List[Tuple[str, str, str]] = [("Target", target_desc, "bold")]
    if disc_note:
        rows.append(("Discovery", _format_discovery_note(disc_note, arrow), "dim" if dry_run else "warn"))
    if dry_run:
        extra_prefix = f" (and {prefix})" if prefix != "/opt/talos" else ""
        if has_ssh_password:
            rows.append(("Auth", "SSH key first, WPILib SystemCore password fallback via SSH_ASKPASS", "dim"))
        if not strict_host_key:
            rows.append(("Host key", "skipped like WPILib (no known_hosts / ssh-keygen -R required)", "dim"))
        rows.extend([
            ("Service", "[sudo] stop, disable & remove /etc/systemd/system/talos.service + daemon-reload", "plain"),
            (
                "Remove",
                f"[sudo] /opt/talos{extra_prefix}, /tmp/talos*, /tmp/deploy*, /dev/shm/talos-*, "
                "/dev/shm/autonomous.progress, /home/systemcore/talos-m1",
                "plain",
            ),
            (
                "Restore",
                "[sudo] /home/systemcore/robotCommand.wpilib.bak -> /home/systemcore/robotCommand & restart robot.service",
                "plain",
            ),
        ])
    else:
        rows.append(("Action", "Remove talOS service/artifacts & restore stock WPILib robot.service", "plain"))
    return rows


def build_deploy_plan_rows(
    *,
    target: str,
    prefix: str,
    target_os: str,
    target_arch: str,
    disc_note: Optional[str],
    src_text: str,
    src_tone: str,
    bundle: str,
    bazel_flags: Sequence[str],
    build_cmd_str: str,
    studio_enabled: bool,
    studio_url: str,
    studio_port: int,
    has_ssh_password: bool,
    strict_host_key: bool,
    no_restart: bool,
    dry_run: bool,
    arrow: str = "->",
) -> List[Tuple[str, str, str]]:
    """Build aligned KV rows for the SystemCore deploy plan card (dry-run or live)."""
    target_desc = (
        f"{target} (expect {target_os} {target_arch}, prefix {prefix})"
        if dry_run
        else f"{target} (prefix {prefix})"
    )
    rows: List[Tuple[str, str, str]] = [("Target", target_desc, "bold")]
    if disc_note:
        rows.append(("Discovery", _format_discovery_note(disc_note, arrow), "dim" if dry_run else "warn"))
    rows.append(("Source", src_text, src_tone))
    if dry_run:
        if has_ssh_password:
            rows.append(("Auth", "SSH key first, WPILib SystemCore password fallback via SSH_ASKPASS", "dim"))
        if not strict_host_key:
            rows.append(("Host key", "skipped like WPILib (no known_hosts / ssh-keygen -R required)", "dim"))
        rows.append(("Build", build_cmd_str, "plain"))
        rows.append(("Studio", studio_url if studio_enabled else "disabled (--no-studio)", "accent" if studio_enabled else "dim"))
        rows.append(("Safety", "pre-flight enabled-robot gate, aarch64 ELF check, upload (--chmod=u+w), atomic deploy.sh install", "plain"))
        if not no_restart:
            rows.append(("Handover", "[sudo] post-build gate, stop/disable WPILib robot.service & backup robotCommand.wpilib.bak", "plain"))
            rows.append((
                "Activate",
                "[sudo] deploy.sh enable-boot, systemctl restart talos.service & live"
                + (f" Studio :{studio_port} HTTP 200" if studio_enabled else "")
                + " verification",
                "plain",
            ))
    else:
        rows.append(("Bundle", f"{bundle} ({' '.join(bazel_flags)})", "plain"))
        rows.append(("Studio", studio_url if studio_enabled else "disabled (--no-studio)", "accent" if studio_enabled else "dim"))
    return rows


def build_deploy_summary(
    *,
    bare_host: str,
    studio_url: str,
    studio_enabled: bool,
    studio_verified: bool,
    vres: Dict[str, Any],
    rev_len: int,
    sha_len: int,
    health: Optional[Dict[str, Any]],
) -> Tuple[List[Tuple[str, str, str]], List[str]]:
    """Build `(rows, warning_notices)` for the post-deploy live verification summary card."""
    rev = (vres.get("git_revision") or "unstamped")[:rev_len]
    sha = str(vres.get("config_sha256") or "")[:sha_len]
    resolved_ip = resolve_display_ip(bare_host)
    studio_val = f"{studio_url} ({resolved_ip})" if resolved_ip else studio_url

    rows: List[Tuple[str, str, str]] = []
    if studio_verified:
        rows.append(("Studio", studio_val, "accent"))
    elif studio_enabled:
        rows.append(("Studio", f"{studio_val} (bridge not in bundle)", "dim"))
    rows.extend([
        ("Bundle", str(vres.get("bundle") or "?"), "bold"),
        ("Revision", rev, "plain"),
        ("Session", str(vres.get("session_id") or "?"), "plain"),
        ("Config SHA", f"{sha} (matches)" if sha else "unknown", "ok" if sha else "dim"),
        ("Service", "talos.service active", "ok"),
    ])
    health_rows, health_notices = format_health_rows(health)
    rows.extend(health_rows)
    return rows, health_notices
