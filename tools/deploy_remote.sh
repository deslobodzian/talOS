#!/usr/bin/env bash
#
# Pit-laptop to Mac mini remote deployment wrapper for talOS bundles.
#
# Works from Linux, WSL2, and macOS laptops without duplicating tools/deploy.sh:
# mutating commands stage tools/deploy.sh, tools/mac_mini_setup.sh (and when
# present setup.sh/clang18.sh) onto the Mini and delegate install (warm-up,
# graph check, atomic current/previous flip), enable-boot, rollback, and host
# checks to them; read-only status/logs stream deploy.sh over stdin without
# writing to the Mini's disk.
#
#   ./tools/deploy_remote.sh deploy <host> <bundle_target> [options]
#   ./tools/deploy_remote.sh status <host> [options]
#   ./tools/deploy_remote.sh rollback <host> [options]
#   ./tools/deploy_remote.sh logs <host> [options]
#   ./tools/deploy_remote.sh fetch <host> <local_dest> [options]
#   ./tools/deploy_remote.sh check <host> [options] [-- <mac_mini_setup args>]
#
# Build/transport modes for `deploy`:
#   --mode auto          push on Apple Silicon macOS; remote-build on Linux,
#                        WSL2, or Intel macOS (default)
#   --mode remote-build  syncs the repository (and local_path_override sibling
#                        repos from MODULE.bazel) to the Mini and runs
#                        `bazel build --config=release <bundle_target>` natively
#                        on the M4, then installs via deploy.sh
#   --mode push          builds `bazel build --config=release <bundle_target>`
#                        locally, verifies the launcher is macOS arm64 Mach-O,
#                        rsyncs the bundle to the Mini, and installs via deploy.sh
#
# Options:
#   --repo DIR               Robot repository root (default: current directory)
#   --mode auto|remote-build|push
#   --prefix DIR             Remote install prefix (default: /opt/talos)
#   --remote-build-root DIR  Remote workspace cache for remote-build
#                            (default: .cache/talos-remote-build)
#   --studio-port PORT       Remote Studio bridge loopback port for enabled-robot
#                            gating and live manifest checks (default: 5800; 0 off)
#   --verify-timeout-s N     Seconds to wait for live manifest after restart
#                            (default: 20)
#   --user NAME              SSH user (unless <host> already has user@host)
#   --ssh-opt OPT            Repeatable SSH -o option (e.g. IdentityFile=~/.ssh/k)
#   --sync-dep DIR           Repeatable extra sibling repo to sync in remote-build
#   --build-studio           Build //studio:web_dist before assembling the bundle
#   --service-user NAME      Robot account for --enable-boot (default: remote user)
#   --enable-boot            After install, run deploy.sh enable-boot on the Mini
#                            (cannot be combined with --no-restart)
#   --no-restart             Install and flip current without restarting launchd
#   --no-warm-up             Pass --no-warm-up to remote deploy.sh
#   --allow-dirty            Allow deploying from a dirty git working tree
#   --force                  Bypass the enabled-robot / stale / unreachable-bridge gate
#   --dry-run                Validate inputs and print local/remote steps without
#                            modifying the laptop or Mac mini
#   -h, --help               Show this help
#
# Portable to Linux bash 5+, macOS bash 3.2, openrsync, and Python 3.9+.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
DEPLOY_SH="$SCRIPT_DIR/deploy.sh"
SETUP_SH="$SCRIPT_DIR/mac_mini_setup.sh"
DEV_SETUP_SH="$SCRIPT_DIR/setup.sh"
CLANG18_SH="$SCRIPT_DIR/clang18.sh"

CMD=""
HOST=""
TARGET=""
LOCAL_DEST=""

REPO_DIR=""
MODE="auto"
PREFIX="/opt/talos"
REMOTE_BUILD_ROOT=".cache/talos-remote-build"
REMOTE_TOOLS_DIR=".cache/talos-deploy-tools"
STUDIO_PORT="5800"
VERIFY_TIMEOUT_S="20"
SSH_USER=""
SERVICE_USER=""
ENABLE_BOOT=0
NO_RESTART=0
NO_WARM_UP=0
ALLOW_DIRTY=0
FORCE=0
DRY_RUN=0
BUILD_STUDIO=0

SSH_EXTRA_OPTS=()
SYNC_DEPS=()
PASS_THROUGH=()

# Pre-mutation snapshot of the live session before install/rollback flips links.
PRE_RUNNING_BUNDLE=""
PRE_SESSION_ID=""
PRE_START_WALL_NS="0"
PRE_SERVICE_ACTION=""

say()  { printf 'deploy-remote: %s\n' "$*"; }
warn() { printf 'deploy-remote: WARN: %s\n' "$*" >&2; }
die()  { printf 'deploy-remote: error: %s\n' "$*" >&2; exit 1; }

usage() {
  sed -n '2,55p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

# POSIX single-quote escaping so remote shells never expand untrusted text.
sh_quote() {
  local s="$1"
  printf "'%s'" "$(printf '%s' "$s" | sed "s/'/'\\\\''/g")"
}

# Quote a remote path safely, anchoring relative paths to remote "$HOME" so
# they remain valid after `cd` into a remote build workspace.
remote_path_expr() {
  local p="$1"
  case "$p" in
    /*) sh_quote "$p" ;;
    *)  printf '"$HOME"/%s' "$(sh_quote "$p")" ;;
  esac
}

# --- Input validation (strict allowlist, fail closed) -----------------------

validate_prefix() {
  local p="$1"
  [ -n "$p" ] || die "invalid --prefix: must not be empty"
  case "$p" in
    /*) ;;
    *) die "invalid --prefix '$p': must be an absolute path" ;;
  esac
  case "/$p/" in
    */../*) die "invalid --prefix '$p': must not contain '..'" ;;
  esac
  if (
    LC_ALL=C
    case "$p" in
      *[!A-Za-z0-9._/+-]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --prefix '$p': allowed characters are A-Za-z0-9._/+-"
  fi
}

validate_remote_path() {
  local name="$1" p="$2"
  [ -n "$p" ] || die "invalid $name: must not be empty"
  case "/$p/" in
    */../*) die "invalid $name '$p': must not contain '..'" ;;
  esac
  case "$p" in
    -*) die "invalid $name '$p': must not start with '-'" ;;
  esac
  if (
    LC_ALL=C
    case "$p" in
      *[!A-Za-z0-9._/+-]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid $name '$p': allowed characters are A-Za-z0-9._/+-"
  fi
}

validate_user() {
  local name="$1" u="$2"
  if (
    LC_ALL=C
    case "$u" in
      [a-z_]*)
        case "$u" in
          *[!a-z0-9_.-]*) exit 0 ;;
          *) exit 1 ;;
        esac
        ;;
      *) exit 0 ;;
    esac
  ); then
    die "invalid $name '$u': must match ^[a-z_][a-z0-9_.-]*$"
  fi
}

validate_host() {
  local raw="$1"
  [ -n "$raw" ] || die "host must not be empty"
  case "$raw" in
    -*) die "invalid host '$raw': must not start with '-'" ;;
  esac
  local u="" h="$raw"
  case "$raw" in
    *@*@*) die "invalid host '$raw': multiple '@' characters" ;;
    *@*)
      u="${raw%%@*}"
      h="${raw#*@}"
      validate_user "host user" "$u"
      ;;
  esac
  [ -n "$h" ] || die "invalid host '$raw': missing hostname"
  case "$h" in
    -*) die "invalid host '$raw': hostname must not start with '-'" ;;
  esac
  if (
    LC_ALL=C
    case "$h" in
      *[!A-Za-z0-9._:\[\]-]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid host '$raw': contains disallowed characters"
  fi
}

validate_target() {
  local t="$1"
  [ -n "$t" ] || die "bundle target must not be empty"
  if (
    LC_ALL=C
    case "$t" in
      //*|@*//*)
        case "$t" in
          *[!A-Za-z0-9_./:@-]*) exit 0 ;;
          *) exit 1 ;;
        esac
        ;;
      *) exit 0 ;;
    esac
  ); then
    die "invalid Bazel bundle target '$t': expected //pkg:target"
  fi
}

validate_uint() {
  local name="$1" val="$2" min="$3" max="$4"
  case "$val" in
    0) ;;
    ''|*[!0-9]*|0?*) die "invalid $name '$val': expected decimal integer" ;;
  esac
  if [ "${#val}" -gt 9 ] || [ "$val" -lt "$min" ] || [ "$val" -gt "$max" ]; then
    die "invalid $name '$val': must be in [$min, $max]"
  fi
}

validate_ssh_opt() {
  local opt="$1"
  [ -n "$opt" ] || die "invalid --ssh-opt: must not be empty"
  case "$opt" in
    *=*) ;;
    *) die "invalid --ssh-opt '$opt': expected Key=Value" ;;
  esac
  if (
    LC_ALL=C
    case "$opt" in
      *[[:space:][:cntrl:]]*|*[\'\"\\\`\$\;\&\|\<\>\(\)\{\}\[\]\*\?]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --ssh-opt '$opt': must not contain whitespace or shell metacharacters"
  fi
  local key_lower
  key_lower="$(printf '%s' "${opt%%=*}" | tr 'A-Z' 'a-z')"
  case "$key_lower" in
    proxycommand|localcommand|remotecommand|knownhostscommand|match)
      die "invalid --ssh-opt '$opt': command-executing SSH option '$key_lower' is disallowed"
      ;;
  esac
}

# --- Transport helpers ------------------------------------------------------

SSH_TARGET=""
SSH_BASE_ARGS=()
RSYNC_SSH_CMD=""

init_transport() {
  validate_host "$HOST"
  if [ -n "$SSH_USER" ]; then
    validate_user "--user" "$SSH_USER"
    case "$HOST" in
      *@*) die "specify SSH user either in '$HOST' or via --user, not both" ;;
      *) SSH_TARGET="${SSH_USER}@${HOST}" ;;
    esac
  else
    SSH_TARGET="$HOST"
  fi

  SSH_BASE_ARGS=(-o ConnectTimeout=10)
  RSYNC_SSH_CMD="ssh -o ConnectTimeout=10"
  local opt
  for opt in ${SSH_EXTRA_OPTS[@]+"${SSH_EXTRA_OPTS[@]}"}; do
    SSH_BASE_ARGS+=(-o "$opt")
    RSYNC_SSH_CMD="$RSYNC_SSH_CMD -o $opt"
  done
}

ssh_exec() {
  local remote_cmd="$1"
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ ssh %s -- %s %s\n' "${SSH_BASE_ARGS[*]}" "$SSH_TARGET" "$(sh_quote "$remote_cmd")"
    return 0
  fi
  ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" "$remote_cmd"
}

# Allocate a PTY only when stdin is an interactive terminal (for sudo password
# prompts in the pit) and never in automated tests/pipes.
ssh_exec_sudo() {
  local remote_cmd="$1"
  local tty_flag=()
  if [ -t 0 ]; then
    tty_flag=(-t)
  fi
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ ssh %s%s -- %s %s\n' \
      "${tty_flag[*]:+${tty_flag[*]} }" "${SSH_BASE_ARGS[*]}" "$SSH_TARGET" "$(sh_quote "$remote_cmd")"
    return 0
  fi
  ssh ${tty_flag[@]+"${tty_flag[@]}"} "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" "$remote_cmd"
}

rsync_to_remote() {
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ rsync -e %s %s\n' "$(sh_quote "$RSYNC_SSH_CMD")" "$*"
    return 0
  fi
  rsync -e "$RSYNC_SSH_CMD" "$@"
}

# Stages matching helper scripts onto the Mini for mutating commands (deploy,
# rollback, check) so even a bare coprocessor runs the exact matching tools.
stage_remote_tools() {
  [ -x "$DEPLOY_SH" ] || die "missing $DEPLOY_SH"
  [ -x "$SETUP_SH" ] || die "missing $SETUP_SH"
  local q_dir
  q_dir="$(remote_path_expr "$REMOTE_TOOLS_DIR")"
  ssh_exec "mkdir -p $q_dir"
  local files=("$DEPLOY_SH" "$SETUP_SH")
  [ -f "$DEV_SETUP_SH" ] && files+=("$DEV_SETUP_SH")
  [ -f "$CLANG18_SH" ] && files+=("$CLANG18_SH")
  rsync_to_remote -a -- "${files[@]}" "${SSH_TARGET}:${REMOTE_TOOLS_DIR}/"
}

# --- Repository inspection (Python 3.9 compatible) --------------------------

resolve_mode() {
  case "$MODE" in
    remote-build|push) printf '%s\n' "$MODE" ;;
    auto)
      if [ "$(uname -s)" = "Darwin" ] && [ "$(uname -m)" = "arm64" ]; then
        printf 'push\n'
      else
        printf 'remote-build\n'
      fi
      ;;
    *) die "invalid --mode '$MODE': expected auto, remote-build, or push" ;;
  esac
}

# Prints one absolute sibling directory path per line for every relative
# `local_path_override(path = "../...")` declared in <repo>/MODULE.bazel,
# normalized to the top-level sibling directory under dirname(<repo>).
discover_sibling_deps() {
  local repo="$1"
  python3 - "$repo" <<'EOF'
import ast
import os
import sys

repo = os.path.realpath(sys.argv[1])
parent = os.path.dirname(repo)
module_file = os.path.join(repo, "MODULE.bazel")
if not os.path.isfile(module_file):
    sys.exit(0)

try:
    with open(module_file, encoding="utf-8") as f:
        tree = ast.parse(f.read(), filename=module_file)
except (OSError, SyntaxError) as exc:
    sys.exit(f"deploy-remote: error: failed to parse {module_file}: {exc}")

seen = set()
ordered = []
for node in ast.walk(tree):
    if not isinstance(node, ast.Call):
        continue
    if not isinstance(node.func, ast.Name) or node.func.id != "local_path_override":
        continue
    path_val = None
    for kw in node.keywords:
        if kw.arg == "path" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
            path_val = kw.value.value
            break
    if not path_val:
        continue
    if os.path.isabs(path_val):
        sys.exit(f"deploy-remote: error: MODULE.bazel local_path_override uses absolute path '{path_val}'; pass --sync-dep or use a sibling ../ path")
    resolved = os.path.realpath(os.path.join(repo, path_val))
    try:
        rel_from_parent = os.path.relpath(resolved, parent)
    except ValueError:
        sys.exit(f"deploy-remote: error: local_path_override '{path_val}' leaves parent directory")
    if rel_from_parent == os.pardir or rel_from_parent.startswith(os.pardir + os.sep):
        sys.exit(f"deploy-remote: error: local_path_override '{path_val}' escapes sibling root '{parent}'")
    top_name = rel_from_parent.split(os.sep, 1)[0]
    top_dir = os.path.join(parent, top_name)
    if top_dir == repo:
        continue
    if not os.path.isdir(top_dir):
        sys.exit(f"deploy-remote: error: local_path_override sibling directory does not exist: {top_dir}")
    if top_dir not in seen:
        seen.add(top_dir)
        ordered.append(top_dir)

for d in ordered:
    print(d)
EOF
}

# Prints the normalized path of any `studio_web(path = "...")` declared in
# <repo>/MODULE.bazel, or empty if none.
discover_studio_web_dir() {
  local repo="$1"
  python3 - "$repo" <<'EOF'
import ast
import os
import sys

repo = os.path.realpath(sys.argv[1])
module_file = os.path.join(repo, "MODULE.bazel")
if not os.path.isfile(module_file):
    sys.exit(0)
try:
    with open(module_file, encoding="utf-8") as f:
        tree = ast.parse(f.read(), filename=module_file)
except (OSError, SyntaxError) as exc:
    sys.exit(f"deploy-remote: error: failed to parse {module_file}: {exc}")
for node in ast.walk(tree):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "studio_web":
        for kw in node.keywords:
            if kw.arg == "path" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                print(os.path.normpath(os.path.join(repo, kw.value.value)))
                sys.exit(0)
EOF
}

check_git_clean() {
  local dir="$1"
  if [ "$ALLOW_DIRTY" = "1" ]; then
    return 0
  fi
  if ! git -C "$dir" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    return 0
  fi
  local dirty
  if ! dirty="$(git -C "$dir" status --porcelain 2>/dev/null)"; then
    die "git status failed in $dir"
  fi
  if [ -n "$dirty" ]; then
    die "working tree is dirty in $dir (commit changes first so the bundle stamps a clean revision, or pass --allow-dirty)"
  fi
}

# Verify a local bundle's launcher is a macOS arm64 Mach-O binary (thin or fat).
verify_arm64_macho() {
  local launcher="$1"
  python3 - "$launcher" <<'EOF'
import struct
import sys

path = sys.argv[1]
CPU_TYPE_ARM64 = 0x01000007
try:
    with open(path, "rb") as f:
        hdr = f.read(64)
except OSError as exc:
    sys.exit(f"deploy-remote: error: cannot read {path}: {exc}")

if len(hdr) < 8:
    sys.exit(f"deploy-remote: error: {path} is too short to be an executable")

magic = hdr[:4]
if magic == b"\xcf\xfa\xed\xfe":  # MH_MAGIC_64 (little-endian)
    cputype = struct.unpack("<I", hdr[4:8])[0]
    if cputype == CPU_TYPE_ARM64:
        sys.exit(0)
    sys.exit(f"deploy-remote: error: {path} is macOS Mach-O cputype 0x{cputype:x}, not arm64; use --mode remote-build")
if magic == b"\xca\xfe\xba\xbe":  # FAT_MAGIC (big-endian)
    nfat = struct.unpack(">I", hdr[4:8])[0]
    with open(path, "rb") as f:
        data = f.read(8 + 20 * min(nfat, 16))
    for i in range(min(nfat, 16)):
        off = 8 + i * 20
        if off + 4 <= len(data):
            cputype = struct.unpack(">I", data[off:off + 4])[0]
            if cputype == CPU_TYPE_ARM64:
                sys.exit(0)
    sys.exit(f"deploy-remote: error: universal binary {path} contains no arm64 slice; use --mode remote-build")
if magic == b"\x7fELF":
    sys.exit(f"deploy-remote: error: {path} is a Linux ELF binary, not macOS arm64; use --mode remote-build")
sys.exit(f"deploy-remote: error: {path} is not a macOS arm64 Mach-O executable (magic {magic.hex()})")
EOF
}

# --- Remote safety gate, atomic restart/enable-boot, and verification -------

# Python 3.9-compatible remote safety probe shared by both preflight checks and
# the post-sudo-auth atomic re-check immediately before launchctl mutations.
# Prints JSON: {status, detail, running_bundle, session_id, start_wall_ns}.
# Telemetry must be fresh (age_ms <= 2000), HTTP 503 fails closed, and
# has_studio is read from the RUNNING bundle (never a newly flipped symlink).
SAFETY_PROBE_PY='
import json, math, os, socket, subprocess, sys, urllib.error, urllib.request

prefix = sys.argv[1]
port = int(sys.argv[2])
hint_bundle = sys.argv[3] if len(sys.argv) > 3 else ""

def emit(status, detail="", running_bundle="", session_id="", start_wall_ns=0):
    print(json.dumps({
        "status": status,
        "detail": detail,
        "running_bundle": running_bundle,
        "session_id": session_id,
        "start_wall_ns": start_wall_ns,
    }))
    sys.exit(0)

def fetch_json(url, timeout=2.5):
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))

def snapshot_session(port_num, pref):
    sid, start_ns = "", 0
    if port_num > 0:
        try:
            m = fetch_json(f"http://127.0.0.1:{port_num}/manifest.json", timeout=1.5)
            if isinstance(m, dict):
                sid = str(m.get("session_id") or "")
                sw = m.get("start_wall_ns")
                if isinstance(sw, int):
                    start_ns = sw
        except (urllib.error.URLError, urllib.error.HTTPError, OSError, socket.timeout, TimeoutError, ValueError):
            pass
    logs_dir = os.path.join(pref, "logs")
    if os.path.isdir(logs_dir):
        for entry in os.scandir(logs_dir):
            if not entry.is_dir(follow_symlinks=False):
                continue
            try:
                with open(os.path.join(entry.path, "manifest.json"), encoding="utf-8") as f:
                    m = json.load(f)
            except (OSError, ValueError):
                continue
            if not isinstance(m, dict):
                continue
            sw = m.get("start_wall_ns")
            if isinstance(sw, int) and sw > start_ns:
                start_ns = sw
                sid = str(m.get("session_id") or sid)
    return sid, start_ns

def detect_running_bundle(lc_stdout, pref, hint):
    if hint and os.path.isdir(hint):
        return hint
    pid = ""
    for line in lc_stdout.splitlines():
        st = line.strip()
        if st.startswith("pid = "):
            pid = st.split(" = ", 1)[1].strip()
            break
    if pid.isdigit():
        ps = subprocess.run(["ps", "-p", pid, "-o", "args="], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if ps.returncode == 0:
            parts = ps.stdout.strip().split()
            for i, tok in enumerate(parts):
                if tok == "--bundle" and i + 1 < len(parts) and os.path.isdir(parts[i + 1]):
                    return os.path.realpath(parts[i + 1])
    cur = os.path.join(pref, "current")
    if os.path.exists(cur):
        return os.path.realpath(cur)
    return ""

lc = subprocess.run(["launchctl", "print", "system/org.talos.robot"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
pre_sid, pre_start = snapshot_session(port, prefix)
if lc.returncode != 0:
    emit("NOT_LOADED", "", "", pre_sid, pre_start)

running = any(line.strip() == "state = running" for line in lc.stdout.splitlines())
running_bundle = detect_running_bundle(lc.stdout, prefix, hint_bundle)
if not running:
    emit("STOPPED", "", running_bundle, pre_sid, pre_start)

if port == 0:
    emit("PORT_DISABLED", "", running_bundle, pre_sid, pre_start)

has_studio = False
if running_bundle:
    bm = os.path.join(running_bundle, "bundle_manifest.toml")
    try:
        with open(bm, encoding="utf-8") as f:
            for line in f:
                if line.strip() == "[studio]":
                    has_studio = True
                    break
    except OSError:
        pass

try:
    data = fetch_json(f"http://127.0.0.1:{port}/telemetry.json", timeout=2.5)
except urllib.error.HTTPError as exc:
    if exc.code == 503:
        emit("BRIDGE_NO_TELEMETRY", "http_503", running_bundle, pre_sid, pre_start)
    emit("UNKNOWN", f"http_{exc.code}", running_bundle, pre_sid, pre_start)
except (urllib.error.URLError, OSError, socket.timeout, TimeoutError):
    if not has_studio:
        emit("NO_STUDIO", "", running_bundle, pre_sid, pre_start)
    emit("UNREACHABLE", "", running_bundle, pre_sid, pre_start)
except ValueError:
    emit("UNKNOWN", "bad_json", running_bundle, pre_sid, pre_start)

if not isinstance(data, dict):
    emit("UNKNOWN", "non_object_json", running_bundle, pre_sid, pre_start)
channels = data.get("channels")
if not isinstance(channels, dict):
    emit("UNKNOWN", "missing_channels", running_bundle, pre_sid, pre_start)

age_ms = data.get("age_ms")
if not isinstance(age_ms, (int, float)) or isinstance(age_ms, bool) or not math.isfinite(age_ms) or age_ms < 0:
    emit("STALE", f"bad_age_ms={age_ms!r}", running_bundle, pre_sid, pre_start)
if age_ms > 2000:
    emit("STALE", f"age_ms={age_ms}", running_bundle, pre_sid, pre_start)

entry = channels.get("hw/state/driver_station/enabled")
if entry is None:
    emit("NO_DS", f"age_ms={age_ms}", running_bundle, pre_sid, pre_start)
val = entry.get("value") if isinstance(entry, dict) else entry
if val in (1, True, "1"):
    emit("ENABLED", f"age_ms={age_ms}", running_bundle, pre_sid, pre_start)
if val in (0, False, "0"):
    emit("DISABLED", f"age_ms={age_ms}", running_bundle, pre_sid, pre_start)
emit("UNKNOWN", f"enabled={val!r}", running_bundle, pre_sid, pre_start)
'

# Evaluate a safety-probe status locally, setting PRE_* globals and returning
# 0 if safe to proceed (or exiting non-zero on refusal).
preflight_restart_safety() {
  if [ "$DRY_RUN" = "1" ]; then
    say "[dry-run] would probe 127.0.0.1:${STUDIO_PORT}/telemetry.json on $SSH_TARGET before mutating bundles or restarting org.talos.robot"
    PRE_SERVICE_ACTION="restart"
    return 0
  fi
  local q_prefix q_port q_py
  q_prefix="$(sh_quote "$PREFIX")"
  q_port="$(sh_quote "$STUDIO_PORT")"
  q_py="$(sh_quote "$SAFETY_PROBE_PY")"

  local raw rc=0
  raw="$(ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" "python3 -c $q_py $q_prefix $q_port ''")" || rc=$?
  [ "$rc" -eq 0 ] || die "failed to query robot service state on $SSH_TARGET"

  local parsed
  parsed="$(python3 - "$raw" <<'EOF'
import json, sys
d = json.loads(sys.argv[1])
for k in ("status", "detail", "running_bundle", "session_id", "start_wall_ns"):
    print(d.get(k, ""))
EOF
  )" || die "invalid safety probe output from $SSH_TARGET: $raw"

  local status="" detail="" rbundle="" sid="" sw="0"
  {
    IFS= read -r status
    IFS= read -r detail
    IFS= read -r rbundle
    IFS= read -r sid
    IFS= read -r sw
  } <<EOF
$parsed
EOF

  PRE_RUNNING_BUNDLE="$rbundle"
  PRE_SESSION_ID="$sid"
  PRE_START_WALL_NS="${sw:-0}"

  case "$status" in
    NOT_LOADED)
      PRE_SERVICE_ACTION="not_loaded"
      ;;
    STOPPED)
      say "service org.talos.robot is loaded but stopped; safe to start"
      PRE_SERVICE_ACTION="restart"
      ;;
    DISABLED)
      say "confirmed robot is DISABLED ($detail); safe to proceed"
      PRE_SERVICE_ACTION="restart"
      ;;
    NO_DS)
      say "confirmed no Driver Station packet active ($detail); safe to proceed"
      PRE_SERVICE_ACTION="restart"
      ;;
    NO_STUDIO|PORT_DISABLED)
      say "no Studio bridge telemetry gate active ($status); proceeding"
      PRE_SERVICE_ACTION="restart"
      ;;
    ENABLED)
      if [ "$FORCE" = "1" ]; then
        warn "robot reports ENABLED ($detail), bypassing safety refusal because --force was passed"
        PRE_SERVICE_ACTION="restart"
      else
        die "REFUSED: robot is currently ENABLED ($detail); disable the robot before restarting org.talos.robot (or pass --force)"
      fi
      ;;
    STALE|BRIDGE_NO_TELEMETRY|UNREACHABLE|UNKNOWN)
      if [ "$FORCE" = "1" ]; then
        warn "could not confirm fresh disabled telemetry ($status${detail:+ $detail}), proceeding because --force was passed"
        PRE_SERVICE_ACTION="restart"
      else
        die "REFUSED: could not confirm robot is disabled with fresh telemetry via 127.0.0.1:${STUDIO_PORT}/telemetry.json ($status${detail:+ $detail}); check 'deploy_remote.sh status' or pass --force"
      fi
      ;;
    *)
      die "unexpected remote safety probe status: '$status'"
      ;;
  esac
}

# Performs the post-sudo-auth atomic safety re-check and launchd activation
# inside ONE sudo invocation (eliminating the sudo password prompt TOCTOU
# window), then polls for live session manifest verification.
activate_and_verify_remote() {
  local do_enable_boot="$1"

  if [ "$do_enable_boot" = "0" ] && [ "$PRE_SERVICE_ACTION" = "not_loaded" ]; then
    warn "LaunchDaemon system/org.talos.robot is not loaded; bundle is selected at $PREFIX/current but not started (enable with --enable-boot or remote deploy.sh enable-boot)"
    return 0
  fi

  local q_tools q_prefix q_port q_hint q_py q_force
  q_tools="$(remote_path_expr "$REMOTE_TOOLS_DIR")"
  q_prefix="$(sh_quote "$PREFIX")"
  q_port="$(sh_quote "$STUDIO_PORT")"
  q_hint="$(sh_quote "$PRE_RUNNING_BUNDLE")"
  q_py="$(sh_quote "$SAFETY_PROBE_PY")"
  q_force="$(sh_quote "$FORCE")"

  # Build the privileged action to execute IMMEDIATELY after the in-sudo safety check.
  local action_cmd=""
  if [ "$do_enable_boot" = "1" ]; then
    local suser_expr
    if [ -n "$SERVICE_USER" ]; then
      suser_expr="$(sh_quote "$SERVICE_USER")"
    else
      suser_expr='"${SUDO_USER:-$(id -un)}"'
    fi
    action_cmd="$q_tools/deploy.sh enable-boot --prefix $q_prefix --user $suser_expr"
    say "enabling and starting LaunchDaemon system/org.talos.robot on $SSH_TARGET"
  else
    action_cmd="launchctl kickstart -k system/org.talos.robot"
    say "restarting system/org.talos.robot on $SSH_TARGET"
  fi

  # Single sudo invocation: authenticate first, then re-verify robot is still
  # safe immediately before mutating launchd (closes sudo-prompt TOCTOU).
  local inner_cmd
  inner_cmd="if [ $q_force != 1 ]; then "
  inner_cmd+="res=\$(python3 -c $q_py $q_prefix $q_port $q_hint) || exit 1; "
  inner_cmd+="st=\$(python3 -c 'import json,sys; d=json.loads(sys.argv[1]); print(d[\"status\"], d.get(\"detail\",\"\"))' \"\$res\"); "
  inner_cmd+="code=\${st%% *}; "
  inner_cmd+="case \"\$code\" in NOT_LOADED|STOPPED|DISABLED|NO_DS|NO_STUDIO|PORT_DISABLED) ;; "
  inner_cmd+="*) printf 'deploy-remote: error: REFUSED right before restart: %s\\n' \"\$st\" >&2; exit 1 ;; esac; "
  inner_cmd+="fi; "
  inner_cmd+="$action_cmd"

  local q_inner
  q_inner="$(sh_quote "$inner_cmd")"
  # Export HOME explicitly through sudo so relative REMOTE_TOOLS_DIR resolves to
  # the deploying SSH user's home, never /var/root.
  ssh_exec_sudo "sudo env HOME=\"\$HOME\" bash -c $q_inner"

  if [ "$DRY_RUN" = "1" ]; then
    say "[dry-run] would verify live manifest config_sha256 and git_revision match $PREFIX/current/bundle_manifest.toml (timeout ${VERIFY_TIMEOUT_S}s)"
    return 0
  fi

  local q_timeout q_pre_sid q_pre_ns
  q_timeout="$(sh_quote "$VERIFY_TIMEOUT_S")"
  q_pre_sid="$(sh_quote "$PRE_SESSION_ID")"
  q_pre_ns="$(sh_quote "$PRE_START_WALL_NS")"

  say "waiting up to ${VERIFY_TIMEOUT_S}s for live session manifest verification"
  ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" \
    "python3 - $q_prefix $q_port $q_timeout $q_pre_sid $q_pre_ns" <<'EOF'
import collections
import json
import os
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

prefix = sys.argv[1]
port = int(sys.argv[2])
timeout_s = float(sys.argv[3])
pre_session_id = sys.argv[4]
pre_start_ns = int(sys.argv[5] or "0")

manifest_toml = os.path.join(prefix, "current", "bundle_manifest.toml")
want_sha = ""
want_rev = ""
try:
    with open(manifest_toml, encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("["):
                break
            k, sep, v = line.partition("=")
            if not sep:
                continue
            k = k.strip()
            try:
                val = json.loads(v.strip())
            except ValueError:
                continue
            if k == "config_sha256" and isinstance(val, str):
                want_sha = val
            elif k == "git_revision" and isinstance(val, str):
                want_rev = val
except OSError as exc:
    sys.exit(f"deploy-remote: error: cannot read {manifest_toml}: {exc}")

if not want_sha:
    sys.exit(f"deploy-remote: error: {manifest_toml} has no config_sha256")


def fetch_json(url):
    try:
        with urllib.request.urlopen(url, timeout=1.5) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, urllib.error.HTTPError, OSError, socket.timeout, TimeoutError, ValueError):
        return None


def newest_disk_manifest():
    logs_dir = os.path.join(prefix, "logs")
    if not os.path.isdir(logs_dir):
        return None
    best = None
    best_start = -1
    for entry in os.scandir(logs_dir):
        if not entry.is_dir(follow_symlinks=False):
            continue
        mpath = os.path.join(entry.path, "manifest.json")
        try:
            with open(mpath, encoding="utf-8") as f:
                m = json.load(f)
        except (OSError, ValueError):
            continue
        if not isinstance(m, dict):
            continue
        start = m.get("start_wall_ns")
        if not isinstance(start, int):
            continue
        if start > best_start:
            best_start = start
            best = m
    return best


def is_new_session(candidate):
    sid = str(candidate.get("session_id") or "")
    start_ns = candidate.get("start_wall_ns")
    if not pre_session_id and pre_start_ns == 0:
        return True
    if pre_session_id and sid and sid != pre_session_id:
        return True
    if isinstance(start_ns, int) and pre_start_ns > 0 and start_ns > pre_start_ns:
        return True
    return False


deadline = time.monotonic() + timeout_s
while time.monotonic() < deadline:
    if port > 0:
        summary = fetch_json(f"http://127.0.0.1:{port}/drive/summary.json")
        if isinstance(summary, dict) and summary.get("launch_refused"):
            reason = summary.get("refusal_reason") or "unknown"
            sys.exit(f"deploy-remote: error: launcher refused the session: {reason}")
        live = fetch_json(f"http://127.0.0.1:{port}/manifest.json")
    else:
        live = None

    disk = newest_disk_manifest()
    for candidate in (live, disk):
        if not isinstance(candidate, dict):
            continue
        if not is_new_session(candidate):
            continue
        got_sha = str(candidate.get("config_sha256") or "")
        got_rev = str(candidate.get("git_revision") or "")
        if got_sha == want_sha and (not want_rev or got_rev == want_rev):
            sid = candidate.get("session_id", "?")
            print(
                f"deploy-remote: verified live session {sid}: "
                f"config_sha256={got_sha[:16]} git_revision={(got_rev[:12] or 'unstamped')}"
            )
            sys.exit(0)
    time.sleep(0.5)

lc = subprocess.run(
    ["launchctl", "print", "system/org.talos.robot"],
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    text=True,
)
sys.stderr.write(
    "deploy-remote: error: timed out waiting for live session manifest "
    f"matching config_sha256={want_sha[:16]}\n"
)
for line in lc.stdout.splitlines()[:12]:
    sys.stderr.write("  launchd: " + line + "\n")
stderr_log = "/Library/Logs/talos/launchd.stderr.log"
if os.path.isfile(stderr_log):
    sys.stderr.write(f"deploy-remote: tail of {stderr_log}:\n")
    with open(stderr_log, encoding="utf-8", errors="replace") as f:
        for line in collections.deque(f, maxlen=20):
            sys.stderr.write("  | " + line.rstrip() + "\n")
sys.exit(1)
EOF
}

# --- Subcommands ------------------------------------------------------------

cmd_deploy() {
  [ -n "$TARGET" ] || die "usage: deploy_remote.sh deploy <host> <bundle_target> [options]"
  validate_target "$TARGET"

  local repo_abs
  repo_abs="$(cd -- "${REPO_DIR:-$PWD}" 2>/dev/null && pwd -P)" ||
    die "repository directory not found: ${REPO_DIR:-$PWD}"
  if [ ! -f "$repo_abs/MODULE.bazel" ] && [ ! -f "$repo_abs/WORKSPACE" ]; then
    die "not a Bazel workspace (no MODULE.bazel or WORKSPACE in $repo_abs)"
  fi

  local repo_name
  repo_name="$(basename "$repo_abs")"
  validate_remote_path "repository name" "$repo_name"

  local resolved_mode
  resolved_mode="$(resolve_mode)"
  say "mode=$resolved_mode target=$TARGET host=$SSH_TARGET prefix=$PREFIX"

  # Capture discover_sibling_deps into a variable first so `set -e` fires on error.
  local deps_out
  deps_out="$(discover_sibling_deps "$repo_abs")"

  local sibling_deps=()
  local seen_names=" $repo_name "
  local dep dep_abs dep_base existing dup
  if [ -n "$deps_out" ]; then
    while IFS= read -r dep; do
      [ -n "$dep" ] || continue
      dep_base="$(basename "$dep")"
      validate_remote_path "sibling dependency name" "$dep_base"
      case "$seen_names" in
        *" $dep_base "*) die "sibling dependency basename collision: '$dep_base' ($dep)" ;;
      esac
      seen_names="$seen_names$dep_base "
      sibling_deps+=("$dep")
    done <<EOF
$deps_out
EOF
  fi
  for dep in ${SYNC_DEPS[@]+"${SYNC_DEPS[@]}"}; do
    dep_abs="$(cd -- "$dep" 2>/dev/null && pwd -P)" || die "--sync-dep directory not found: $dep"
    [ "$dep_abs" != "$repo_abs" ] || continue
    dup=0
    for existing in ${sibling_deps[@]+"${sibling_deps[@]}"}; do
      [ "$existing" = "$dep_abs" ] && dup=1 && break
    done
    [ "$dup" = "0" ] || continue
    dep_base="$(basename "$dep_abs")"
    validate_remote_path "--sync-dep name" "$dep_base"
    case "$seen_names" in
      *" $dep_base "*) die "sibling dependency basename collision: '$dep_base' ($dep_abs)" ;;
    esac
    seen_names="$seen_names$dep_base "
    sibling_deps+=("$dep_abs")
  done

  check_git_clean "$repo_abs"
  for dep in ${sibling_deps[@]+"${sibling_deps[@]}"}; do
    check_git_clean "$dep"
  done

  # Fail fast BEFORE building or mutating current/previous if the robot is
  # currently enabled (or bridge telemetry is stale/unreachable).
  if [ "$NO_RESTART" = "0" ]; then
    preflight_restart_safety
  fi

  local studio_web_dir
  studio_web_dir="$(discover_studio_web_dir "$repo_abs")"
  if [ "$BUILD_STUDIO" = "1" ]; then
    local talos_dir=""
    if [ -f "$repo_abs/studio/BUILD" ] || [ -f "$repo_abs/studio/BUILD.bazel" ]; then
      talos_dir="$repo_abs"
    elif [ -f "$repo_abs/talos/studio/BUILD" ] || [ -f "$repo_abs/talos/studio/BUILD.bazel" ]; then
      talos_dir="$repo_abs/talos"
    else
      for dep in ${sibling_deps[@]+"${sibling_deps[@]}"}; do
        if [ -f "$dep/studio/BUILD" ] || [ -f "$dep/studio/BUILD.bazel" ]; then
          talos_dir="$dep"
          break
        fi
      done
    fi
    [ -n "$talos_dir" ] || die "--build-studio could not locate talOS studio/ package"
    say "building //studio:web_dist in $talos_dir"
    if [ "$DRY_RUN" = "1" ]; then
      printf '+ (cd -- %s && bazel build //studio:web_dist)\n' "$(sh_quote "$talos_dir")"
    else
      (cd -- "$talos_dir" && bazel build //studio:web_dist)
    fi
  fi

  stage_remote_tools

  local install_flags=(--prefix "$PREFIX")
  [ "$NO_WARM_UP" = "1" ] && install_flags+=(--no-warm-up)

  local q_tools q_target q_install_flags=""
  q_tools="$(remote_path_expr "$REMOTE_TOOLS_DIR")"
  q_target="$(sh_quote "$TARGET")"
  local f
  for f in "${install_flags[@]}"; do
    q_install_flags="$q_install_flags $(sh_quote "$f")"
  done

  if [ "$resolved_mode" = "push" ]; then
    say "building $TARGET locally (--config=release)"
    local bundle_dir=""
    if [ "$DRY_RUN" = "1" ]; then
      printf '+ (cd -- %s && bazel build --config=release %s)\n' "$(sh_quote "$repo_abs")" "$TARGET"
      bundle_dir="<bazel-bin-output>"
    else
      (cd -- "$repo_abs" && bazel build --config=release "$TARGET")
      local rel_out
      rel_out="$(cd -- "$repo_abs" && bazel cquery --config=release --output=files "$TARGET" 2>/dev/null | sed -n 1p)"
      [ -n "$rel_out" ] || die "could not locate built bundle path for $TARGET"
      bundle_dir="$repo_abs/$rel_out"
      [ -d "$bundle_dir" ] && [ -x "$bundle_dir/run.sh" ] ||
        die "built target $TARGET is not a talos_bundle directory (missing run.sh at $bundle_dir)"
      [ -x "$bundle_dir/launcher" ] || die "built bundle missing launcher binary at $bundle_dir/launcher"
      verify_arm64_macho "$bundle_dir/launcher"
    fi

    local stage_id="stage_$(date +%Y%m%d_%H%M%S)_$$"
    local remote_stage="${REMOTE_BUILD_ROOT}/${stage_id}"
    local q_stage
    q_stage="$(remote_path_expr "$remote_stage")"

    say "uploading arm64 bundle to ${SSH_TARGET}:${remote_stage}"
    ssh_exec "mkdir -p $q_stage"
    rsync_to_remote -a --delete -- "${bundle_dir}/" "${SSH_TARGET}:${remote_stage}/"

    say "installing bundle via remote tools/deploy.sh (warm-up + graph check + atomic flip)"
    local install_rc=0
    ssh_exec "$q_tools/deploy.sh install $q_stage$q_install_flags" || install_rc=$?
    ssh_exec "chmod -R u+w $q_stage 2>/dev/null || true; rm -rf $q_stage" || true
    [ "$install_rc" -eq 0 ] || die "remote deploy.sh install failed (exit $install_rc)"
  else
    local q_root q_remote_repo
    q_root="$(remote_path_expr "$REMOTE_BUILD_ROOT")"
    q_remote_repo="$(remote_path_expr "${REMOTE_BUILD_ROOT}/${repo_name}")"

    ssh_exec "mkdir -p $q_root"

    # Exclude bazel-* at any depth so neither root nor submodule Linux bazel-bin
    # symlinks get copied onto the macOS build host.
    local rsync_excludes=(
      --exclude 'bazel-*'
      --exclude 'studio/node_modules'
      --exclude 'studio/dist'
      --exclude 'controller_processor/rio/.gradle'
      --exclude 'controller_processor/rio/build'
      --exclude '.DS_Store'
    )

    say "syncing $repo_name to ${SSH_TARGET}:${REMOTE_BUILD_ROOT}/${repo_name}"
    rsync_to_remote -a --delete "${rsync_excludes[@]}" -- \
      "${repo_abs}/" "${SSH_TARGET}:${REMOTE_BUILD_ROOT}/${repo_name}/"

    local dep_name
    for dep in ${sibling_deps[@]+"${sibling_deps[@]}"}; do
      dep_name="$(basename "$dep")"
      say "syncing sibling dependency $dep_name to ${SSH_TARGET}:${REMOTE_BUILD_ROOT}/${dep_name}"
      rsync_to_remote -a --delete "${rsync_excludes[@]}" -- \
        "${dep}/" "${SSH_TARGET}:${REMOTE_BUILD_ROOT}/${dep_name}/"
    done

    # If MODULE.bazel references studio_web(...) and built static pages exist
    # locally (either in a sibling ../talos or in-repo talos/ submodule), sync
    # them into the matching relative location inside REMOTE_BUILD_ROOT.
    if [ -n "$studio_web_dir" ] && [ -f "$studio_web_dir/index.html" ]; then
      local repo_parent rel_studio
      repo_parent="$(dirname "$repo_abs")"
      rel_studio="$(python3 -c 'import os,sys; print(os.path.relpath(sys.argv[1], sys.argv[2]))' "$studio_web_dir" "$repo_parent")"
      case "$rel_studio" in
        ..*|/*) ;;
        *)
          validate_remote_path "studio_web path" "$rel_studio"
          local remote_studio="${REMOTE_BUILD_ROOT}/${rel_studio}"
          local q_remote_studio
          q_remote_studio="$(remote_path_expr "$remote_studio")"
          say "syncing built Studio pages to ${SSH_TARGET}:${remote_studio}"
          ssh_exec "mkdir -p $q_remote_studio"
          rsync_to_remote -aL --delete -- "${studio_web_dir}/" "${SSH_TARGET}:${remote_studio}/"
          ;;
      esac
    fi

    say "building $TARGET natively on $SSH_TARGET (--config=release)"
    local build_cmd
    build_cmd="export PATH=\"\$PATH:/opt/homebrew/bin:/usr/local/bin\" && "
    build_cmd+="cd -- $q_remote_repo && bazel build --config=release $q_target && "
    build_cmd+="out=\$(bazel cquery --config=release --output=files $q_target 2>/dev/null | sed -n 1p) && "
    build_cmd+="if [ -z \"\$out\" ] || [ ! -x \"\$out/run.sh\" ]; then "
    build_cmd+="printf 'deploy-remote: error: built target %s produced no executable bundle at %s\\n' $q_target \"\$out\" >&2; exit 1; fi && "
    build_cmd+="$q_tools/deploy.sh install \"\$out\"$q_install_flags"
    ssh_exec "$build_cmd"
  fi

  if [ "$NO_RESTART" = "1" ]; then
    say "bundle installed at $PREFIX/current (--no-restart: LaunchDaemon untouched)"
    return 0
  fi

  activate_and_verify_remote "$ENABLE_BOOT"
}

# Read-only status: makes zero filesystem mutations on the remote Mini.
cmd_status() {
  [ -x "$DEPLOY_SH" ] || die "missing $DEPLOY_SH"
  local q_prefix q_port
  q_prefix="$(sh_quote "$PREFIX")"
  q_port="$(sh_quote "$STUDIO_PORT")"

  if [ "$DRY_RUN" = "1" ]; then
    say "[dry-run] would inspect launchd, $PREFIX/current, disk space, Studio /manifest.json, and deploy.sh boot-check on $SSH_TARGET (read-only)"
    return 0
  fi

  ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" \
    "python3 - $q_prefix $q_port" <<'EOF'
import json
import os
import socket
import subprocess
import sys
import urllib.error
import urllib.request

prefix, port_s = sys.argv[1:3]
port = int(port_s)

cur = os.path.join(prefix, "current")
if os.path.islink(cur):
    print(f"current:  {os.readlink(cur)}")
else:
    print(f"current:  (none at {cur})")

prev = os.path.join(prefix, "previous")
if os.path.islink(prev):
    print(f"previous: {os.readlink(prev)}")

bm = os.path.join(cur, "bundle_manifest.toml")
if os.path.isfile(bm):
    with open(bm, encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if s.startswith("["):
                break
            if s.startswith(("config_sha256", "git_revision", "git_dirty", "talos_git_revision")):
                print(f"bundle:   {s}")

lc = subprocess.run(
    ["launchctl", "print", "system/org.talos.robot"],
    stdout=subprocess.PIPE,
    stderr=subprocess.PIPE,
    text=True,
)
if lc.returncode == 0:
    state = "unknown"
    pid = ""
    for line in lc.stdout.splitlines():
        st = line.strip()
        if st.startswith("state = "):
            state = st.split(" = ", 1)[1]
        elif st.startswith("pid = "):
            pid = st.split(" = ", 1)[1]
    print(f"launchd:  system/org.talos.robot state={state}" + (f" pid={pid}" if pid else ""))
else:
    print("launchd:  system/org.talos.robot not loaded")

df = subprocess.run(["df", "-k", "/"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
lines = df.stdout.splitlines()
if len(lines) >= 2:
    parts = lines[1].split()
    if len(parts) >= 4 and parts[3].isdigit():
        print(f"disk /:   {int(parts[3]) // 1048576} GiB available")

if port > 0:
    for ep in ("manifest.json", "telemetry.json"):
        url = f"http://127.0.0.1:{port}/{ep}"
        try:
            with urllib.request.urlopen(url, timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, urllib.error.HTTPError, OSError, socket.timeout, TimeoutError, ValueError) as exc:
            print(f"studio /{ep}: unavailable ({exc})")
            continue
        if not isinstance(data, dict):
            print(f"studio /{ep}: unexpected non-object JSON")
            continue
        if ep == "manifest.json":
            print(
                f"live:     session={data.get('session_id')} "
                f"config_sha256={str(data.get('config_sha256') or '')[:16]} "
                f"git_revision={str(data.get('git_revision') or '')[:12] or 'unstamped'}"
            )
        else:
            ch = data.get("channels")
            ch = ch if isinstance(ch, dict) else {}
            en = ch.get("hw/state/driver_station/enabled")
            en_val = en.get("value") if isinstance(en, dict) else en
            print(f"robot:    enabled={en_val} telemetry_age_ms={data.get('age_ms')}")
EOF

  # Run deploy.sh boot-check over stdin so status writes nothing to remote disk.
  ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" "bash -s -- boot-check" < "$DEPLOY_SH"
}

cmd_rollback() {
  # Check robot safety BEFORE swapping current/previous so a refused rollback
  # never leaves symlinks flipped for the next retry.
  if [ "$NO_RESTART" = "0" ]; then
    preflight_restart_safety
  fi

  stage_remote_tools
  local q_tools q_prefix q_warm=""
  q_tools="$(remote_path_expr "$REMOTE_TOOLS_DIR")"
  q_prefix="$(sh_quote "$PREFIX")"
  [ "$NO_WARM_UP" = "1" ] && q_warm=" --no-warm-up"

  say "rolling back bundle on $SSH_TARGET ($PREFIX)"
  ssh_exec "$q_tools/deploy.sh rollback --prefix $q_prefix$q_warm"

  if [ "$NO_RESTART" = "1" ]; then
    say "rolled back $PREFIX/current (--no-restart: LaunchDaemon untouched)"
    return 0
  fi
  activate_and_verify_remote 0
}

# Read-only logs: streams deploy.sh over stdin without writing to remote disk.
cmd_logs() {
  [ -x "$DEPLOY_SH" ] || die "missing $DEPLOY_SH"
  local q_prefix
  q_prefix="$(sh_quote "$PREFIX")"
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ ssh %s -- %s %s < %s\n' \
      "${SSH_BASE_ARGS[*]}" "$SSH_TARGET" "$(sh_quote "bash -s -- logs --prefix $q_prefix")" "$DEPLOY_SH"
    return 0
  fi
  ssh "${SSH_BASE_ARGS[@]}" -- "$SSH_TARGET" "bash -s -- logs --prefix $q_prefix" < "$DEPLOY_SH"
}

cmd_fetch() {
  [ -n "$LOCAL_DEST" ] || die "usage: deploy_remote.sh fetch <host> <local_dest> [options]"
  if [ "$DRY_RUN" != "1" ]; then
    mkdir -p "$LOCAL_DEST"
  fi
  say "fetching session logs from ${SSH_TARGET}:${PREFIX}/logs/ to $LOCAL_DEST"
  rsync_to_remote -a -- "${SSH_TARGET}:${PREFIX}/logs/" "${LOCAL_DEST}/"
}

cmd_check() {
  stage_remote_tools
  local q_tools q_prefix extra=""
  q_tools="$(remote_path_expr "$REMOTE_TOOLS_DIR")"
  q_prefix="$(sh_quote "$PREFIX")"
  local arg
  for arg in ${PASS_THROUGH[@]+"${PASS_THROUGH[@]}"}; do
    extra="$extra $(sh_quote "$arg")"
  done
  ssh_exec "$q_tools/mac_mini_setup.sh --check --prefix $q_prefix$extra"
}

# --- Argument parsing -------------------------------------------------------

parse_args() {
  [ $# -ge 1 ] || { usage; exit 2; }
  case "$1" in
    -h|--help) usage; exit 0 ;;
    deploy|status|rollback|logs|fetch|check) CMD="$1"; shift ;;
    *) die "unknown subcommand: $1 (see --help)" ;;
  esac

  local pos=()
  while [ $# -gt 0 ]; do
    case "$1" in
      --)
        shift
        while [ $# -gt 0 ]; do
          PASS_THROUGH+=("$1")
          shift
        done
        break
        ;;
      --repo)
        [ $# -ge 2 ] || die "--repo requires a directory"
        REPO_DIR="$2"; shift 2 ;;
      --mode)
        [ $# -ge 2 ] || die "--mode requires auto, remote-build, or push"
        MODE="$2"; shift 2 ;;
      --prefix)
        [ $# -ge 2 ] || die "--prefix requires a directory"
        PREFIX="$2"; shift 2 ;;
      --remote-build-root)
        [ $# -ge 2 ] || die "--remote-build-root requires a path"
        REMOTE_BUILD_ROOT="$2"; shift 2 ;;
      --studio-port)
        [ $# -ge 2 ] || die "--studio-port requires a port (0..65535)"
        STUDIO_PORT="$2"; shift 2 ;;
      --verify-timeout-s)
        [ $# -ge 2 ] || die "--verify-timeout-s requires seconds (1..120)"
        VERIFY_TIMEOUT_S="$2"; shift 2 ;;
      --user)
        [ $# -ge 2 ] || die "--user requires an SSH username"
        SSH_USER="$2"; shift 2 ;;
      --ssh-opt)
        [ $# -ge 2 ] || die "--ssh-opt requires Key=Value"
        validate_ssh_opt "$2"
        SSH_EXTRA_OPTS+=("$2"); shift 2 ;;
      --sync-dep)
        [ $# -ge 2 ] || die "--sync-dep requires a directory"
        SYNC_DEPS+=("$2"); shift 2 ;;
      --build-studio)
        BUILD_STUDIO=1; shift ;;
      --service-user)
        [ $# -ge 2 ] || die "--service-user requires a username"
        SERVICE_USER="$2"; shift 2 ;;
      --enable-boot)
        ENABLE_BOOT=1; shift ;;
      --no-restart)
        NO_RESTART=1; shift ;;
      --no-warm-up)
        NO_WARM_UP=1; shift ;;
      --allow-dirty)
        ALLOW_DIRTY=1; shift ;;
      --force)
        FORCE=1; shift ;;
      --dry-run)
        DRY_RUN=1; shift ;;
      -h|--help)
        usage; exit 0 ;;
      -*)
        die "unknown option: $1 (see --help)" ;;
      *)
        pos+=("$1"); shift ;;
    esac
  done

  validate_prefix "$PREFIX"
  validate_remote_path "--remote-build-root" "$REMOTE_BUILD_ROOT"
  validate_uint "--studio-port" "$STUDIO_PORT" 0 65535
  validate_uint "--verify-timeout-s" "$VERIFY_TIMEOUT_S" 1 120
  [ -z "$SERVICE_USER" ] || validate_user "--service-user" "$SERVICE_USER"
  if [ "$ENABLE_BOOT" = "1" ] && [ "$NO_RESTART" = "1" ]; then
    die "--enable-boot loads and starts LaunchDaemon org.talos.robot and cannot be combined with --no-restart"
  fi

  case "$CMD" in
    deploy)
      [ "${#pos[@]}" -eq 2 ] || die "usage: deploy_remote.sh deploy <host> <bundle_target> [options]"
      HOST="${pos[0]}"
      TARGET="${pos[1]}"
      ;;
    fetch)
      [ "${#pos[@]}" -eq 2 ] || die "usage: deploy_remote.sh fetch <host> <local_dest> [options]"
      HOST="${pos[0]}"
      LOCAL_DEST="${pos[1]}"
      ;;
    status|rollback|logs|check)
      [ "${#pos[@]}" -eq 1 ] || die "usage: deploy_remote.sh $CMD <host> [options]"
      HOST="${pos[0]}"
      ;;
  esac

  if [ "${#PASS_THROUGH[@]}" -gt 0 ] && [ "$CMD" != "check" ]; then
    die "pass-through '-- ...' arguments are supported only by 'check'"
  fi

  init_transport
}

main() {
  parse_args "$@"
  case "$CMD" in
    deploy)   cmd_deploy ;;
    status)   cmd_status ;;
    rollback) cmd_rollback ;;
    logs)     cmd_logs ;;
    fetch)    cmd_fetch ;;
    check)    cmd_check ;;
  esac
}

main "$@"
