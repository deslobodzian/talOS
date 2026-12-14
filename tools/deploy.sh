#!/usr/bin/env bash
#
# talOS coprocessor deployment: install a bundle, start it on boot, inspect
# session logs, roll back, prune old bundles.
#
# Layout under the prefix (default /opt/talos):
#   bundles/<stamp>/   one installed bundle each (immutable after install)
#   current -> bundles/<stamp>   what boot and `run` start
#   previous -> bundles/<stamp>  rollback target
#
#   ./tools/deploy.sh install <bundle> [--prefix DIR] [--no-warm-up] [--dry-run]
#   ./tools/deploy.sh enable-boot [--prefix DIR] [--user NAME] [--dry-run]
#   ./tools/deploy.sh boot-check [--json]
#   ./tools/deploy.sh run [--prefix DIR] [--dry-run] [--] [run.sh arguments]
#   ./tools/deploy.sh logs [--prefix DIR] [--session ID] [--node NAME] [--tail [N]] [LOG_ROOT]
#   ./tools/deploy.sh fetch [--prefix DIR] [--latest | --last N] [--incremental] DEST
#   ./tools/deploy.sh rollback [--prefix DIR] [--no-warm-up] [--verify] [--dry-run]
#   ./tools/deploy.sh prune [--prefix DIR] [--keep N]
#
# install and rollback select a bundle only once its own launcher accepts it
# as the boot service will start it: run.sh --describe-only
# --describe-as-launch (a config with [robot] simulation_only is refused).
# With --dry-run they still run their refusals (install: test-only bundle,
# host interpreters; rollback: current and previous present), then print a
# `+` line for each step after them (copy, warm-up, graph check, link
# replacement) and copy, run and select nothing.
#
# Its Python runs under the `python3` on PATH (the boot service's, for the
# access check), not $TALOS_PYTHON: it runs on the main processor, whose
# python3 may be macOS's 3.9, so it needs nothing newer (tomllib, match,
# `X | Y` annotations, zip(strict=)).
#
set -euo pipefail

PREFIX="/opt/talos"
DRY_RUN=0

say() { printf 'deploy: %s\n' "$*"; }
die() { printf 'deploy: error: %s\n' "$*" >&2; exit 1; }
run() { if [ "$DRY_RUN" = "1" ]; then printf '+ %s\n' "$*"; else "$@"; fi; }

# Reject unsafe prefix paths before writing systemd units or launchd XML plists.
validate_prefix() {
  local p="$1"
  [ -n "$p" ] || die "invalid --prefix: must not be empty"
  case "$p" in
    /*) ;;
    *) die "invalid --prefix '$p': must be an absolute path" ;;
  esac
  if (
    LC_ALL=C
    case "$p" in
      *[[:space:][:cntrl:]]*|*[\<\>\&\"\'\\]*|*'%'*|*'$'*|*';'*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --prefix: must not contain whitespace, control, quote, backslash, semicolon, XML-special, or systemd-expansion (% or \$) characters"
  fi
}

validate_user() {
  local u="$1"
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
    die "invalid --user: must match ^[a-z_][a-z0-9_.-]*$"
  fi
}

# Rename the link itself even when the destination names a directory.
select_bundle() {
  run python3 -I -c '
import os, sys, uuid
target, link = sys.argv[1:]
temporary = link + ".tmp." + uuid.uuid4().hex
try:
    os.symlink(target, temporary)
    os.replace(temporary, link)
finally:
    if os.path.lexists(temporary):
        os.unlink(temporary)
' "$1" "$2"
}

# --- warm-up ----------------------------------------------------------------
# Runs every member of the installed bundle at $1 once, one at a time, before
# anything selects it: each node binary and the Studio bridge as the launcher's
# probe runs them (`--describe --config <config>`), and the launcher itself with
# --help, then on macOS every native library once (below). macOS charges the
# first exec and first load of every newly written executable file (about 100 ms
# each, serialized host-wide), per file and only on a real exec or load; a fresh
# bundle's first launch pays it inside the launcher's parallel 15 s describe
# deadline and, with other new executables on the host, misses it. Paid here, in
# turn and against the files at their final path, it costs seconds once. A
# --describe run opens no topic, socket or registry row, and builds no backend
# (talOS/node RunMain, talOS/bridge main.cc, studio/bridge main.cc), so this
# touches no hardware and no network, and may run beside a live robot; the
# native pass runs only the libraries' static initializers, in a process of its
# own. A member that fails or outlives its bound (TALOS_DEPLOY_WARM_UP_TIMEOUT_S
# seconds, default 60; tests shorten it) is a warning naming it and never fails
# the command: the graph check that follows judges members. The last line counts what
# finished (members that exited 0, native libraries whose load returned) and
# names each member that did not, with how it ended. A stop signal to deploy.sh kills the
# running member's group and selects nothing (stop traps, below). Members run
# as the invoking user
# (root under sudo). Linux pays no such charge but runs the same path, without
# the native pass.
WARM_UP=1
WARM_UP_OK=0
warm_up() {
  local bundle="$1"
  WARM_UP_OK=0
  if [ "$WARM_UP" != "1" ]; then
    # The graph check that follows (install's and rollback's) runs every
    # member and the launcher (all at once, inside the probes' deadline) but
    # loads no native library.
    say "warm-up skipped (--no-warm-up): the graph check pays each member's first run, all at once; on macOS the first launch pays each native library's first load"
    return 0
  fi
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ warm up %s (each member once, in turn)\n' "$bundle"
    return 0
  fi
  say "warming up $bundle: each member's first run, one at a time"
  # In the background so that a stop reaches the warm-up, which kills its
  # member before exiting: bash would otherwise die alone and leave the
  # member running.
  hold_stops "the warm-up"
  save_bg
  python3 -I - "$bundle" "${TALOS_DEPLOY_WARM_UP_TIMEOUT_S:-60}" <<'EOF' &
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

bundle, bound_text = sys.argv[1:]


def warn(message):
    print(f"deploy: warning: warm-up: {message}", file=sys.stderr, flush=True)


try:
    bound = float(bound_text)
except ValueError:
    bound = 0.0
if not bound > 0:
    warn(f"bound {bound_text!r} is not a positive number of seconds; using 60")
    bound = 60.0

# bundle_manifest.toml as talOS/build/bundle_builder.py writes it: one
# `key = <JSON literal>` per line. Read by line, since macOS's python3 (3.9)
# has no tomllib. A manifest the launcher's --bundle refuses (talOS/launcher
# roster.cc LoadBundle: none, not a regular file, no string config_path, a
# config_path, node binary or [studio] bridge or webroot that is absolute or
# leaves the bundle, a [studio] without both) runs no member: the graph
# check that follows refuses the bundle with the launcher's own reason, and
# nothing the launcher would not run, outside the bundle included, runs here.
def refuse(why):
    warn(f"bundle_manifest.toml {why}; nothing warmed, the graph check "
         "judges the bundle")
    sys.exit(42)


def inside(field, raw):
    """`raw` as a path inside the bundle, as the launcher resolves it."""
    if not isinstance(raw, str) or not raw or os.path.isabs(raw):
        refuse(f"{field} is not a relative path inside the bundle: {raw!r}")
    norm = os.path.normpath(raw)
    if norm == os.pardir or norm.startswith(os.pardir + os.sep):
        refuse(f"{field} escapes the bundle: {raw!r}")
    return norm


manifest_path = os.path.join(bundle, "bundle_manifest.toml")
if not os.path.isfile(manifest_path):
    refuse("is missing or not a regular file")
try:
    with open(manifest_path, encoding="utf-8") as f:
        manifest = f.read().splitlines()
except (OSError, ValueError) as e:
    refuse(f"cannot be read ({e})")
config = None
tables = []  # [[nodes]] and [studio]: (section, its keys), in order
section = None
for line in manifest:
    line = line.strip()
    if line.startswith("["):
        section = line
        if section in ("[[nodes]]", "[studio]"):
            tables.append((section, {}))
        continue
    key, sep, value = line.partition(" = ")
    if not sep:
        continue
    try:
        value = json.loads(value)
    except ValueError:
        continue
    if section is None:
        if key == "config_path":
            config = value
    elif section in ("[[nodes]]", "[studio]"):
        tables[-1][1][key] = value
if not isinstance(config, str):
    refuse("names no config_path")
inside("config_path", config)
members = []
for section, table in tables:
    if section == "[[nodes]]":
        # As the launcher: an entry without a string name, or without a
        # string binary, names no member.
        if isinstance(table.get("name"), str) and \
                isinstance(table.get("binary"), str):
            members.append((table["name"],
                            inside("nodes.binary", table["binary"])))
        continue
    if not isinstance(table.get("bridge"), str) or \
            not isinstance(table.get("webroot"), str):
        refuse("has a [studio] without both bridge and webroot")
    inside("[studio].webroot", table["webroot"])
    members.append(("studio_bridge",
                    inside("[studio].bridge", table["bridge"])))
members = [(label, binary, ["--describe", "--config", config])
           for label, binary in members]
members.append(("launcher", "launcher", ["--help"]))

# macOS also charges the first load of each newly written native library (a
# Python extension module, a dylib a node loads; docs/DEPLOYMENT.md "Warm-up"
# has the numbers), and --describe imports no backend. The charge is paid by
# dyld's first mapping of the file, even when the load then fails on an
# unresolved symbol, and not by reading it or `codesign -v`; it belongs to the
# file, so the installed copy pays again. So on macOS one more member loads
# every .so and .dylib in the bundle once, in a process of its own, ignoring
# each failure: their static initializers run there, nothing calls into them,
# and it exits without running any destructor. Linux charges nothing, so it is
# skipped there.
# It writes a line to the descriptor it is given (argv[2]; not stdout,
# which a loaded library may print to) as each load returns, unbuffered,
# so a loader that dies part way says how many it loaded.
NATIVE_LOADER = r"""
import ctypes, os, sys
for root, _, files in os.walk(sys.argv[1]):
    for name in sorted(files):
        path = os.path.join(root, name)
        if name.endswith((".so", ".dylib")) and not os.path.islink(path):
            try:
                ctypes.CDLL(path, mode=os.RTLD_LAZY | os.RTLD_LOCAL)
            except OSError:
                pass
            os.write(int(sys.argv[2]), b"loaded\n")
os._exit(0)
"""
natives = 0
if sys.platform == "darwin":
    for root, _, files in os.walk(bundle):
        natives += sum(1 for name in files
                       if name.endswith((".so", ".dylib"))
                       and not os.path.islink(os.path.join(root, name)))
if natives:
    members.append(("native libraries", sys.executable,
                    ["-c", NATIVE_LOADER, bundle]))

# As run.sh starts the launcher: from the bundle, its bin/ first on PATH,
# nothing of a Bazel run or a Python environment inherited. No .pyc is
# written: the bundle stays as installed even when deploy.sh runs as root.
env = dict(os.environ)
for var in ("BUILD_WORKSPACE_DIRECTORY", "RUNFILES_DIR",
            "RUNFILES_MANIFEST_FILE", "JAVA_RUNFILES", "PYTHON_RUNFILES",
            "PYTHONPATH", "VIRTUAL_ENV", "PYTHONHOME"):
    env.pop(var, None)
env["PATH"] = os.path.join(bundle, "bin") + os.pathsep + env.get("PATH", "")
env["PYTHONDONTWRITEBYTECODE"] = "1"

class Interrupted(Exception):
    pass


interrupted_by = None
defer_interrupt = False


def interrupted(signum, frame):
    global interrupted_by, defer_interrupt
    interrupted_by = signum
    if not defer_interrupt:
        # Once raising, keep deferring so a second signal cannot abort
        # finally: kill_group(proc).
        defer_interrupt = True
        raise Interrupted(signum)


# deploy.sh forwards SIGTERM on its own SIGTERM, SIGINT or SIGHUP; the member
# is in its own session, so no terminal or service stop reaches it.
for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
    signal.signal(number, interrupted)


def kill_group(proc):
    """Kills a member's whole process group while its leader is unreaped,
    so the group id cannot have been reused, and reaps it."""
    global defer_interrupt
    was_deferred = defer_interrupt
    defer_interrupt = True
    try:
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        proc.wait()
    finally:
        defer_interrupt = was_deferred


def ended(code):
    if code < 0:
        try:
            return f"killed by {signal.Signals(-code).name}"
        except ValueError:
            return f"killed by signal {-code}"
    return f"exited {code}"


def warm(label, binary, args, err, marks=None):
    """Runs one member; returns None when it exited 0, else how it ended.
    With `marks`, a file, the member gets its descriptor as its last
    argument."""
    global defer_interrupt
    if interrupted_by is not None:
        raise Interrupted(interrupted_by)
    proc = None
    passed = (marks.fileno(),) if marks else ()
    why = None
    code = None
    # Defer raising everywhere except inside proc.wait() (without masking
    # signals, so children keep an unblocked mask): an interrupt during Popen,
    # TimeoutExpired handling, or teardown always reaches kill_group(proc).
    defer_interrupt = True
    try:
        try:
            # Its own process group, so a hung member is killed whole.
            proc = subprocess.Popen(
                [os.path.join(bundle, binary)] + args
                + [str(fd) for fd in passed], cwd=bundle, env=env,
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=err,
                pass_fds=passed, start_new_session=True)
        except OSError as e:
            warn(f"{label}: cannot run {binary}: {e}")
            why = "could not run"
        else:
            try:
                defer_interrupt = False
                try:
                    if interrupted_by is not None:
                        raise Interrupted(interrupted_by)
                    code = proc.wait(timeout=bound)
                finally:
                    defer_interrupt = True
            except subprocess.TimeoutExpired:
                warn(f"{label}: still running after {bound:g} s; killed")
                why = f"killed at the {bound:g} s bound"
    finally:
        # Whatever ends the wait (the bound, an interrupt), the member and
        # its group go with it.
        if proc is not None:
            kill_group(proc)
        defer_interrupt = False
    if interrupted_by is not None:
        raise Interrupted(interrupted_by)
    if why is not None:
        return why
    if code == 0:
        return None
    err.seek(0)
    lines = err.read()[-4096:].decode(errors="replace").splitlines()
    # Its last line naming an error, else its last line.
    said = [line.strip() for line in lines if line.strip()]
    cause = next((line for line in reversed(said)
                  if "error" in line.lower()), said[-1] if said else "")
    warn(f"{label}: {ended(code)}" + (f": {cause}" if cause else ""))
    return ended(code)


began = time.monotonic()
finished = 0
loaded = 0
missed = []
try:
    for index, (label, binary, args) in enumerate(members):
        native = natives and index == len(members) - 1
        with tempfile.TemporaryFile() as marks, \
                tempfile.TemporaryFile() as err:
            why = warm(label, binary, args, err, marks if native else None)
            if native:
                marks.seek(0)
                loaded = marks.read().count(b"\n")
        if why is not None:
            missed.append(f"{label} ({why})")
        elif not native:
            finished += 1
except Interrupted:
    print("deploy: warm-up interrupted; its member was killed",
          file=sys.stderr, flush=True)
    sys.exit(130)


def of(done, total):
    return f"{done}" if done == total else f"{done} of {total}"


summary = f"deploy: warmed {of(finished, len(members) - bool(natives))} members"
if natives:
    summary += f" and {of(loaded, natives)} native libraries"
summary += f" in {time.monotonic() - began:.1f} s"
if missed:
    summary += "; not warmed: " + ", ".join(missed)
print(summary, flush=True)
sys.exit(42 if missed else 0)
EOF
  STOP_CHILD=$!
  STOP_PREV_BG="$STOP_CHILD"
  local status=0
  wait "$STOP_CHILD" || status=$?
  STOP_CHILD=""
  if [ "$status" = "0" ]; then
    WARM_UP_OK=1
  elif [ "$status" = "42" ]; then
    WARM_UP_OK=0
  else
    WARM_UP_OK=0
    printf 'deploy: warning: warm-up did not finish; the launch pays the rest\n' >&2
  fi
}

# --- graph check ------------------------------------------------------------
# The launch's own first phase, run on the installed copy before anything
# selects it: the copy's run.sh with --describe-only --describe-as-launch, so
# the bundle's launcher probes every member with --describe on the config
# run.sh passes (Studio's bridge included when the bundle carries it), lints
# the graph and exits, and refuses too what the boot service's launch (run.sh
# bare, so without --sim) would refuse before its probes: a config that sets
# `[robot] simulation_only = true`. A graph it refuses (a naming or
# graph-lint error, a critical member that does not answer, a parameter key
# no node reads) would make the boot service restart a refusing launcher
# forever, so install refuses it. Its warnings (the graph's `  warning: `
# lines; a non-critical member that did not answer is one) do not refuse and
# are printed. A bundle's launcher built before --describe-as-launch refuses
# the flag while it parses its arguments, before it reads the config, with
# exactly one line, `launcher error: unknown argument: --describe-as-launch`;
# on that output alone the check runs again with --describe-only only, which
# judges everything but simulation_only, and warns that it did not check
# that (a refusal prints other lines, so it is never retried). Not covered:
# the refusals of a launch that need what the check must not take beside a
# running robot (the session lock, the live registry, the bridges' sockets),
# and the check runs as the installing person with their environment, not
# as the boot service's account (check_interpreters runs what members find
# through the service's PATH). The check needs no controller, shared memory,
# registry, session lock or realtime privilege: --describe-only takes none
# of them and a --describe run opens no device. Its session directory goes
# to a temporary root, removed afterwards. --no-warm-up does not skip it; on
# macOS a fresh bundle's probes then pay the first-run charge inside their
# deadline. There is no override: the launcher accepts --allow-graph-errors
# only with --sim, so a robot could never launch such a bundle. rollback
# runs it too, on `previous`. A stop stops the launcher and removes the
# temporary root (stop traps, below).
AS_LAUNCH=--describe-as-launch
check_graph() {
  local bundle="$1"
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ %s/run.sh --describe-only --output-dir <temporary root> %s\n' \
      "$bundle" "$AS_LAUNCH"
    return 0
  fi
  say "checking the graph: $bundle/run.sh --describe-only $AS_LAUNCH"
  local scratch
  # macOS's TMPDIR ends in a slash; the launcher prints paths under this.
  scratch="${TMPDIR:-/tmp}"
  if ! scratch="$(mktemp -d "${scratch%/}/talos_install_check.XXXXXX")"; then
    # install's copy (STOP_DISCARD; rollback has none) goes as a refused
    # bundle's does.
    local discard="$STOP_DISCARD"
    release_stops
    [ -z "$discard" ] || discard_copy "$discard"
    die "cannot create a temporary directory for the graph check; nothing selected${discard:+, $discard removed}"
  fi
  local status=0
  # In the background, as the warm-up, so that a stop reaches the launcher.
  hold_stops "the graph check"
  STOP_SCRATCH="$scratch"
  save_bg
  PYTHONDONTWRITEBYTECODE=1 "$bundle/run.sh" --describe-only \
    --output-dir "$scratch" "$AS_LAUNCH" </dev/null >"$scratch/output" 2>&1 &
  STOP_CHILD=$!
  STOP_PREV_BG="$STOP_CHILD"
  wait "$STOP_CHILD" || status=$?
  STOP_CHILD=""
  if [ "$status" = "1" ] && [ "$(cat "$scratch/output")" = \
      "launcher error: unknown argument: $AS_LAUNCH" ]; then
    printf "deploy: warning: this bundle's launcher predates %s: checked with --describe-only alone, so a config that sets [robot] simulation_only = true is not refused\n" "$AS_LAUNCH" >&2
    status=0
    save_bg
    PYTHONDONTWRITEBYTECODE=1 "$bundle/run.sh" --describe-only \
      --output-dir "$scratch" </dev/null >"$scratch/output" 2>&1 &
    STOP_CHILD=$!
    STOP_PREV_BG="$STOP_CHILD"
    wait "$STOP_CHILD" || status=$?
    STOP_CHILD=""
  fi
  if [ "$status" = "0" ]; then
    # PrintDeclaredGraph writes each diagnostic as "  warning: <subject>: ...".
    local warnings
    warnings="$(grep '^  warning: ' "$scratch/output" || true)"
    if [ -n "$warnings" ]; then
      say "the launcher accepts the graph, with warnings:"
      printf '%s\n' "$warnings" | sed 's/^/  | /'
    else
      say "the launcher accepts the graph"
    fi
  else
    printf "deploy: the launcher's check of this bundle failed (exit %s); its output:\n" "$status" >&2
    sed 's/^/  | /' "$scratch/output" >&2
  fi
  rm -rf "$scratch"
  STOP_SCRATCH=""
  return "$status"
}

# --- interpreters -----------------------------------------------------------
# A member that starts `#!/usr/bin/env <program>` (run.sh: bash; a Python
# node's entry script under bin/: python3) finds <program> on the PATH it is
# started with, and the boot service starts run.sh with its service
# manager's default PATH, not the installer's: systemd's for a system unit,
# launchd's /usr/bin:/bin:/usr/sbin:/sbin for a LaunchDaemon, where neither
# Homebrew's nor a pyenv python3 is. run.sh puts the bundle's bin/ first. So
# install runs each such program once, `<program> --version` with only that
# PATH and no other environment, and refuses the bundle before writing
# anything when one does not run: absent from that PATH, or macOS's
# /usr/bin/python3 without the Command Line Tools. It runs as the installer;
# the service account reads the same PATH, and enable-boot checks the
# account's access to the bundle with that PATH's python3.
# TALOS_DEPLOY_SERVICE_PATH replaces the service manager's PATH (tests).
service_path() {
  if [ -n "${TALOS_DEPLOY_SERVICE_PATH:-}" ]; then
    printf '%s' "$TALOS_DEPLOY_SERVICE_PATH"
  elif [ "$(uname -s)" = "Darwin" ]; then
    printf '/usr/bin:/bin:/usr/sbin:/sbin'
  else
    printf '/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin'
  fi
}

check_interpreters() {
  local bundle="$1" path file line program rel checked=" "
  path="$bundle/bin:$(service_path)"
  for file in "$bundle/run.sh" "$bundle/launcher" "$bundle"/bin/* \
      "$bundle/studio/studio_bridge"; do
    [ -f "$file" ] || continue
    # The first two bytes, so that no binary is read as a line.
    [ "$(head -c 2 "$file" 2>/dev/null)" = '#!' ] || continue
    line=""
    IFS= read -r line <"$file" || true
    case "$line" in '#!/usr/bin/env '*) ;; *) continue ;; esac
    program="${line#'#!/usr/bin/env '}"
    program="${program%% *}"
    case "$checked" in *" $program "*) continue ;; esac
    checked="$checked$program "
    env -i PATH="$path" "$program" --version </dev/null >/dev/null 2>&1 &&
      continue
    rel="${file#"$bundle/"}"
    die "$rel starts #!/usr/bin/env $program, which the boot service resolves on its PATH, $path, where $program does not run; nothing was written to $PREFIX. Install $program in a directory on that PATH (python3 on macOS: xcode-select --install, whose /usr/bin/python3 launchd finds; on Linux: the distribution's python3 package)"
  done
}

# --- copy -------------------------------------------------------------------
# Copies the bundle at $1 (a real path) to $2, which must not exist, so that
# the copy runs whatever becomes of $1. talos_bundle writes no symlinks
# (docs/DEPLOYMENT.md), but a bundle staged by Bazel's sandbox, or copied
# with its links, is a tree of links into a build tree, which an install
# must not keep: after a `bazel clean` it would dangle. So a link whose
# target leaves the bundle (an absolute target, a relative one climbing out
# of it, or one that resolves outside it) is copied as the file or
# directory it names, and one line counts them; a relative link that stays
# inside is copied as a link, as cp -RP does (GNU and BSD alike), since
# dereferencing it would duplicate its target. Before anything is written,
# every leaving link is checked as the copy will follow it, through each
# directory it names and every link there, and the install is refused,
# naming each, for a link that names nothing (dangling, or a loop of links);
# one naming neither a regular file nor a directory (a FIFO, socket or
# device, which the copy would block on or read forever); and one naming a
# directory that holds the link itself, the bundle or the install (a loop
# the copy would follow until ELOOP or a full disk). Python, as elsewhere
# here: BSD's readlink has no -f before macOS 12.3, and macOS's bash is 3.2.
# Run it only in the background (`copy_bundle ... &`): it execs Python, so
# that $! is the copy's own process, which a stop signals; a subshell in
# between would die of the signal alone and leave the copy running.
copy_bundle() {
  exec python3 -I - "$1" "$2" <<'EOF'
import os
import shutil
import signal
import stat
import subprocess
import sys

bundle, dest = sys.argv[1:]


class Stopped(Exception):
    pass


STOPS = (signal.SIGTERM, signal.SIGINT, signal.SIGHUP)


def stopped(signum, frame):
    # Once: Ctrl-C reaches this process and install's forwarded SIGTERM
    # follows, which must not interrupt stopping `cp`.
    for number in STOPS:
        signal.signal(number, signal.SIG_IGN)
    raise Stopped(signum)


# install forwards its stop as SIGTERM; the copy stops where it is and
# install removes what it wrote.
for number in STOPS:
    signal.signal(number, stopped)


def contains(outer, path):
    return os.path.commonpath([outer, path]) == outer


# The install's real path: the copy must never follow a link into it.
install = os.path.join(os.path.realpath(os.path.dirname(dest)),
                       os.path.basename(dest))
refusals = []


def check_link(rel, path, holders, checked):
    """Checks the link at `path` (`rel` in the bundle) as the copy follows
    it: what it names, and, for a directory, everything in it. `holders`
    are the real directories the copy is inside of when it reaches the
    link; `checked` the directories already walked."""
    target = os.readlink(path)
    try:
        mode = os.stat(path).st_mode
    except OSError as e:
        refusals.append(f"{rel} -> {target}: names nothing ({e.strerror})")
        return
    if stat.S_ISREG(mode):
        return
    if not stat.S_ISDIR(mode):
        refusals.append(f"{rel} -> {target}: names neither a regular file "
                        "nor a directory")
        return
    real = os.path.realpath(path)
    if any(contains(real, d)
           for d in [bundle, install, os.path.realpath(os.path.dirname(path))]
           + holders):
        refusals.append(f"{rel} -> {target}: names a directory holding the "
                        "link, the bundle or the install")
        return
    if real not in checked:
        checked.add(real)
        check_directory(rel, real, holders + [real], checked)


def check_directory(rel, real, holders, checked):
    try:
        entries = sorted(os.scandir(real), key=lambda e: e.name)
    except OSError as e:
        refusals.append(f"{rel}: cannot be read ({e.strerror})")
        return
    for entry in entries:
        sub = os.path.join(rel, entry.name)
        if entry.is_symlink():
            check_link(sub, entry.path, holders, checked)
        elif entry.is_dir(follow_symlinks=False):
            check_directory(sub, entry.path, holders + [entry.path], checked)
        elif not entry.is_file(follow_symlinks=False):
            refusals.append(f"{sub}: is neither a regular file nor a "
                            "directory")


leaving = []
checked = set()
# Does not descend into a linked directory: the link is judged whole.
for parent, dirs, files in os.walk(bundle):
    for name in dirs + files:
        path = os.path.join(parent, name)
        if not os.path.islink(path):
            continue
        rel = os.path.relpath(path, bundle)
        target = os.readlink(path)
        if not os.path.exists(path):
            refusals.append(f"{rel} -> {target}: names nothing")
            continue
        named = os.path.normpath(os.path.join(os.path.dirname(rel), target))
        if (os.path.isabs(target) or named == os.pardir
                or named.startswith(os.pardir + os.sep)
                or not contains(bundle, os.path.realpath(path))):
            before = len(refusals)
            check_link(rel, path, [], checked)
            if len(refusals) == before:
                leaving.append(rel)
for refusal in refusals:
    print(f"deploy: error: {refusal}", file=sys.stderr)
if refusals:
    sys.exit(1)
copier = None
try:
    # Held while `cp` starts, so a stop cannot fall between its start and
    # `copier` naming it; `cp` inherits the mask, and is stopped with
    # SIGKILL.
    signal.pthread_sigmask(signal.SIG_BLOCK, STOPS)
    try:
        copier = subprocess.Popen(["cp", "-RP", bundle, dest])
    finally:
        signal.pthread_sigmask(signal.SIG_UNBLOCK, STOPS)
    if copier.wait() != 0:
        sys.exit(1)
    for rel in leaving:
        path = os.path.join(dest, rel)
        # cp gives a copied directory its source's mode, read-only in a
        # Bazel tree; install makes the whole copy read-only next.
        parent = os.path.dirname(path)
        os.chmod(parent, os.stat(parent).st_mode | stat.S_IWUSR)
        os.unlink(path)
        source = os.path.join(bundle, rel)
        if os.path.isdir(source):
            shutil.copytree(source, path, symlinks=False)
        else:
            shutil.copy2(source, path)
except Stopped:
    if copier is not None and copier.poll() is None:
        copier.kill()
        copier.wait()
    sys.exit(1)
except (OSError, shutil.Error) as e:
    print(f"deploy: error: copying a link's target: {e}", file=sys.stderr)
    sys.exit(1)
if leaving:
    print(f"deploy: copied {len(leaving)} links that leave the bundle as "
          "the files they name", flush=True)
EOF
}

# Removes an install's copy, which install made read-only.
discard_copy() {
  chmod -R u+w "$1" 2>/dev/null || true
  rm -rf "$1"
}

# What stays selected when an install fails.
kept_selection() {
  if [ -L "$PREFIX/current" ]; then
    printf 'current stays %s' "$(readlink "$PREFIX/current")"
  else
    printf 'nothing is selected'
  fi
}

# --- stop traps -------------------------------------------------------------
# install holds them from its copy until it selects, rollback through its
# warm-up and graph check. A stop (SIGTERM, SIGINT or SIGHUP to deploy.sh)
# stops the step running in the background (STOP_CHILD: the copy's Python,
# which kills its `cp`; the warm-up, which kills its member; the graph
# check's launcher) and waits for it, removes the graph check's temporary
# root (STOP_SCRATCH) and install's copy (STOP_DISCARD), selects nothing and
# exits 128 + the signal. Bash runs a background job with SIGINT ignored, so
# every stop is forwarded as SIGTERM. A stop during a foreground command
# (install's chmod and sync) is handled once that command ends.
STOP_PHASE="" STOP_CHILD="" STOP_PREV_BG="" STOP_SCRATCH="" STOP_DISCARD=""
# Snapshot bash's `$!` safely under `set -u` (bash 3.2 treats `$!` as unbound
# before the first background job).
save_bg() {
  set +u
  STOP_PREV_BG="$!"
  set -u
}
on_stop() {
  trap - TERM INT HUP
  local child="$STOP_CHILD" bg=""
  set +u
  bg="$!"
  set -u
  if [ -z "$child" ] && [ -n "$bg" ] && [ "$bg" != "$STOP_PREV_BG" ]; then
    child="$bg"
  fi
  if [ -n "$child" ]; then
    kill -TERM "$child" 2>/dev/null || true
    wait "$child" 2>/dev/null || true
  fi
  [ -z "$STOP_SCRATCH" ] || rm -rf "$STOP_SCRATCH"
  if [ -n "$STOP_DISCARD" ]; then
    discard_copy "$STOP_DISCARD"
    printf 'deploy: error: stopped during %s; %s removed, %s\n' \
      "$STOP_PHASE" "$STOP_DISCARD" "$(kept_selection)" >&2
  else
    printf 'deploy: error: stopped during %s; nothing selected, %s\n' \
      "$STOP_PHASE" "$(kept_selection)" >&2
  fi
  exit "$1"
}

# Holds the stop traps for the step $1 names (the error line says it).
hold_stops() {
  STOP_PHASE="$1"
  trap 'on_stop 143' TERM
  trap 'on_stop 130' INT
  trap 'on_stop 129' HUP
}

release_stops() {
  trap - TERM INT HUP
  STOP_PHASE="" STOP_CHILD="" STOP_SCRATCH="" STOP_DISCARD=""
  save_bg
}

# --- test-only bundles -------------------------------------------------------
# A testonly talos_bundle (one that may carry testonly nodes, test fixtures)
# writes `testonly = true` in its bundle_manifest.toml's top table
# (talOS/build/bundle_builder.py). Install refuses such a bundle before
# writing anything, unless the prefix lies inside the directory TEST_TMPDIR
# names and TEST_TARGET is set, as Bazel sets both for a test: the tests that
# install their fixture bundles do so there, and a stale TEST_TMPDIR left
# exported in a robot's shell is not enough. There is no flag to override it.
refuse_testonly() {
  local bundle="$1" manifest="$1/bundle_manifest.toml"
  [ -f "$manifest" ] || return 0
  [ -r "$manifest" ] || die "cannot read $manifest"
  local rc=0
  awk '/^\[/ { exit } $0 == "testonly = true" { found = 1 } END { exit !found }' \
    "$manifest" || rc=$?
  case "$rc" in
    0) ;;
    1) return 0 ;;
    *) die "cannot read $manifest" ;;
  esac
  if [ -n "${TEST_TMPDIR:-}" ] && [ -n "${TEST_TARGET:-}" ] && python3 -I -c '
import os, sys
test, prefix = map(os.path.realpath, sys.argv[1:])
sys.exit(os.path.commonpath([test, prefix]) != test)
' "$TEST_TMPDIR" "$PREFIX"; then
    return 0
  fi
  die "$bundle is a test-only bundle (its bundle_manifest.toml says testonly = true: a testonly talos_bundle, which may carry test fixtures); install refuses it outside a Bazel test (TEST_TMPDIR and TEST_TARGET), so nothing was written to $PREFIX; install the robot's own bundle"
}

# --- install ---------------------------------------------------------------
# Copies the bundle (copy_bundle), warms it in place, checks its graph and
# flips `current` atomically, keeping `previous` for rollback. Selects only a
# complete copy, synced to disk first: a power cut right after the flip must
# not boot a half-written bundle. A copy that fails, that the launcher
# refuses, or whose later step fails before the selection, is removed, as is one stopped (SIGTERM, SIGINT or SIGHUP to
# deploy.sh) while it is copied, made read-only, synced, warmed or checked
# (stop traps, above): the step's processes are stopped first, and
# deploy.sh exits 128 + the signal. So neither a selection nor prune's
# newest --keep N ever counts it. Not covered: SIGKILL. A bundle whose
# `#!/usr/bin/env` interpreter the boot service cannot run is refused before
# anything is written (check_interpreters).
cmd_install() {
  [ $# -eq 1 ] && [ -n "$1" ] ||
    die "usage: deploy.sh install <bundle> [--prefix DIR] [--no-warm-up] [--dry-run]"
  local bundle="$1"
  [ -x "$bundle/run.sh" ] || die "not a bundle (no executable run.sh): $bundle"
  refuse_testonly "$bundle"
  check_interpreters "$bundle"
  # PID-suffixed: two installs in the same second must not share a dir.
  local stamp; stamp="$(date +%Y%m%d_%H%M%S)_$$"
  local dest="$PREFIX/bundles/$stamp"
  say "installing to $dest"
  run mkdir -p "$PREFIX/bundles"
  # Resolve the operand first: the copy would otherwise be of a symlinked
  # bundle path (a runfiles entry, a link into bazel-out), not the bundle,
  # and copy_bundle judges each link against the bundle's real path.
  bundle="$(cd "$bundle" && pwd -P)" || die "cannot resolve $bundle"
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ copy %s %s\n' "$bundle" "$dest"
  else
    # In the background, as the warm-up, so that a stop reaches the copy;
    # a stop during the foreground chmod or sync below runs once it ends.
    local status=0
    STOP_DISCARD="$dest"
    hold_stops "the copy"
    save_bg
    copy_bundle "$bundle" "$dest" &
    STOP_CHILD=$!
    STOP_PREV_BG="$STOP_CHILD"
    wait "$STOP_CHILD" || status=$?
    STOP_CHILD=""
    if [ "$status" != "0" ]; then
      release_stops
      discard_copy "$dest"
      die "$bundle not installed; $(kept_selection)"
    fi
  fi
  if [ "$DRY_RUN" != "1" ] && [ ! -x "$dest/run.sh" ]; then
    release_stops
    discard_copy "$dest"
    die "copy has no executable run.sh, removed: $dest; $(kept_selection)"
  fi
  if [ "$DRY_RUN" != "1" ] && [ -e "$dest/.warmed" -o -L "$dest/.warmed" ]; then
    # Never trust a .warmed marker copied from a source tree; only a fresh
    # warm_up + check_graph in this install may write it.
    chmod u+w "$dest" 2>/dev/null || true
    rm -f "$dest/.warmed"
  fi
  warm_up "$dest"
  if ! check_graph "$dest"; then
    release_stops
    discard_copy "$dest"
    # The launcher's paths name the removed copy and check directory; the
    # bundle given holds the same files at the same relative paths.
    die "$bundle not installed (the paths above were its removed copy, $dest); $(kept_selection)"
  fi
  if [ "$DRY_RUN" != "1" ] && [ "$WARM_UP_OK" = "1" ]; then
    chmod u+w "$dest" 2>/dev/null || true
    printf 'warmed=1\n' > "$dest/.warmed"
  fi
  run chmod -R a-w "$dest" 2>/dev/null || true
  run sync
  # Selected from here on: a stop must no longer remove the copy.
  release_stops
  if [ -L "$PREFIX/current" ]; then
    select_bundle "$(readlink "$PREFIX/current")" "$PREFIX/previous"
  fi
  select_bundle "$dest" "$PREFIX/current"
  say "current -> $dest (previous kept); restart the service to activate"
}

# --- boot-check -------------------------------------------------------------
# The macOS settings a robot that boots with nobody logged in needs (TODO.md
# DEPLOY-1). enable-boot sets the pmset ones; FileVault and automatic updates
# it leaves to a person at the machine.
PMSET_BOOT=(autorestart 1 sleep 0)
# The LaunchDaemon's stderr. Its directory is root's: newsyslog, as root,
# chowns and chmods rotated copies by path, so a directory the service
# account could write would let it plant a link there to a root file.
# TALOS_LAUNCHD_STDERR moves where `logs` looks (tests); enable-boot ignores it.
LAUNCHD_STDERR_DIR="/Library/Logs/talos"
LAUNCHD_STDERR="$LAUNCHD_STDERR_DIR/launchd.stderr.log"

# The first line `fdesetup status` prints; empty when it says nothing.
filevault_status() { { fdesetup status 2>&1 || true; } | sed -n 1p; }

# Read-only, no sudo. Fails unless FileVault is off (with it on, the
# LaunchDaemon cannot start until someone logs in and unlocks the disk) and
# each PMSET_BOOT setting holds (autorestart: power back on after a power
# loss; sleep 0: never sleep while idle). Reports automatic updates, which
# can download and install a macOS update, and restart, on their own.
cmd_boot_check() {
  local json_out=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --json) json_out=1; shift ;;
      *) die "usage: deploy.sh boot-check [--json]" ;;
    esac
  done
  local os_name
  os_name="$(uname -s)"
  if [ "$os_name" != "Darwin" ]; then
    if [ "$json_out" = "1" ]; then
      python3 -I - "$os_name" <<'EOF'
import json, sys
print(json.dumps({
    "platform": sys.argv[1],
    "ok": True,
    "checks": [],
    "software_update": {},
    "note": "boot-check covers macOS only; on Linux set the firmware to power on after AC loss",
}))
EOF
    else
      say "boot-check covers macOS only; on Linux set the firmware to power on after AC loss"
    fi
    return 0
  fi
  local failed=0 status settings key want have
  status="$(filevault_status)"
  local fv_ok=0
  if [ "$status" = "FileVault is Off." ]; then
    fv_ok=1
    [ "$json_out" = "1" ] || say "ok    FileVault is off"
  else
    [ "$json_out" = "1" ] || say "FAIL  ${status:-fdesetup status gave no answer}: the LaunchDaemon cannot start before a login; turn FileVault off"
    failed=1
  fi
  settings="$(pmset -g 2>&1 || true)"
  local pm_ar="" pm_sleep=""
  local i=0
  while [ "$i" -lt "${#PMSET_BOOT[@]}" ]; do
    key="${PMSET_BOOT[$i]}" want="${PMSET_BOOT[$((i + 1))]}"
    i=$((i + 2))
    have="$(printf '%s\n' "$settings" | awk -v k="$key" '$1 == k { print $2; exit }')"
    [ "$key" = "autorestart" ] && pm_ar="$have"
    [ "$key" = "sleep" ] && pm_sleep="$have"
    if [ "$have" = "$want" ]; then
      [ "$json_out" = "1" ] || say "ok    pmset $key $have"
    else
      [ "$json_out" = "1" ] || say "FAIL  pmset $key is ${have:-not reported}, want $want (deploy.sh enable-boot sets it with sudo pmset -a)"
      failed=1
    fi
  done
  local prefs=/Library/Preferences/com.apple.SoftwareUpdate
  local su_check="" su_dl="" su_auto="" su_crit=""
  for key in AutomaticCheckEnabled AutomaticDownload \
      AutomaticallyInstallMacOSUpdates CriticalUpdateInstall; do
    have="$(defaults read "$prefs" "$key" 2>/dev/null || echo "not set")"
    case "$key" in
      AutomaticCheckEnabled) su_check="$have" ;;
      AutomaticDownload) su_dl="$have" ;;
      AutomaticallyInstallMacOSUpdates) su_auto="$have" ;;
      CriticalUpdateInstall) su_crit="$have" ;;
    esac
    if [ "$json_out" != "1" ]; then
      say "info  automatic updates: $key = $have"
      if [ "$key" = AutomaticallyInstallMacOSUpdates ] && [ "$have" = 1 ]; then
        say "WARN  macOS updates install (and restart the Mini) on their own; turn off in System Settings > General > Software Update"
      fi
    fi
  done
  if [ "$json_out" = "1" ]; then
    python3 -I - "$os_name" "$failed" "$fv_ok" "$status" "$pm_ar" "$pm_sleep" \
      "$su_check" "$su_dl" "$su_auto" "$su_crit" <<'EOF'
import json, sys
os_name, failed, fv_ok, fv_status, pm_ar, pm_sleep, su_c, su_d, su_a, su_cr = sys.argv[1:11]
print(json.dumps({
    "platform": os_name,
    "ok": failed == "0",
    "checks": [
        {"id": "filevault", "ok": fv_ok == "1", "actual": fv_status or "unknown", "expected": "FileVault is Off."},
        {"id": "pmset.autorestart", "ok": pm_ar == "1", "actual": pm_ar or "not reported", "expected": "1"},
        {"id": "pmset.sleep", "ok": pm_sleep == "0", "actual": pm_sleep or "not reported", "expected": "0"},
    ],
    "software_update": {
        "AutomaticCheckEnabled": su_c,
        "AutomaticDownload": su_d,
        "AutomaticallyInstallMacOSUpdates": su_a,
        "CriticalUpdateInstall": su_cr,
    },
}))
EOF
  fi
  return "$failed"
}

# --- enable-boot ------------------------------------------------------------
# Starts the installed bundle on boot as --user: a systemd unit on Linux, a
# launchd LaunchDaemon on macOS (a daemon, not a LaunchAgent, so it starts
# without anyone logging in). --dry-run prints it instead of installing.
cmd_enable_boot() {
  local user="talos"
  while [ $# -gt 0 ]; do
    case "$1" in
      --user) [ $# -ge 2 ] || die "--user requires a user name (usage: deploy.sh enable-boot [--prefix DIR] [--user NAME] [--dry-run])"; user="$2"; shift 2 ;;
      *) die "unknown argument: $1 (usage: deploy.sh enable-boot [--prefix DIR] [--user NAME] [--dry-run])" ;;
    esac
  done
  validate_prefix "$PREFIX"
  validate_user "$user"
  local darwin=0
  [ "$(uname -s)" = "Darwin" ] && darwin=1
  if [ "$darwin" = "1" ]; then
    # Refused before anything is written: a daemon that cannot start until
    # someone logs in is no boot service. --dry-run still shows the rest.
    local filevault; filevault="$(filevault_status)"
    if [ "$filevault" != "FileVault is Off." ]; then
      local why="${filevault:-fdesetup status gave no answer}: the LaunchDaemon could not start before a login; turn FileVault off first"
      [ "$DRY_RUN" = "1" ] || die "$why"
      say "would refuse: $why"
    fi
  fi
  # Check with the actual service identity, including ancestor traversal and
  # symlink targets. Never make the immutable bundle writable to fix access.
  # The python3 the service's PATH resolves, as check_interpreters runs it,
  # not the one on sudo's secure_path.
  run id -u "$user"
  run sudo -u "$user" env -i PATH="$(service_path)" python3 -I -c '
import os, sys
root = sys.argv[1]
def require(path, mode, verb="read/traverse"):
    if not os.access(path, mode):
        sys.exit(f"deploy: error: service account cannot {verb} " + path)
require(root, os.R_OK | os.X_OK)
require(os.path.join(root, "run.sh"), os.R_OK | os.X_OK, "read/execute")
for rel in ("launcher", os.path.join("studio", "studio_bridge")):
    candidate = os.path.join(root, rel)
    if os.path.isfile(candidate):
        require(candidate, os.R_OK | os.X_OK, "read/execute")
bin_dir = os.path.join(root, "bin")
if os.path.isdir(bin_dir):
    for name in sorted(os.listdir(bin_dir)):
        candidate = os.path.join(bin_dir, name)
        if os.path.isfile(candidate) and not name.endswith(".repo_mapping"):
            require(candidate, os.R_OK | os.X_OK, "read/execute")
for parent, dirs, files in os.walk(root, onerror=lambda e: sys.exit(str(e))):
    for name in dirs:
        require(os.path.join(parent, name), os.R_OK | os.X_OK)
    for name in files:
        require(os.path.join(parent, name), os.R_OK)
' "$PREFIX/current"
  # Ensure $PREFIX/logs exists without following symlinks across $PREFIX or
  # running root chown over an already user-owned directory.
  run sudo env -i PATH="$(service_path)" python3 -I -c '
import os, pwd, stat, sys
prefix, user = sys.argv[1].rstrip("/"), sys.argv[2]
if not prefix.startswith("/") or not prefix or "//" in prefix:
    sys.exit("deploy: error: invalid prefix " + sys.argv[1])
parts = prefix.split("/")[1:]
if not parts or any(s in ("", ".", "..") for s in parts):
    sys.exit("deploy: error: invalid prefix " + sys.argv[1])
is_root = (os.geteuid() == 0)
uid = gid = 0
if is_root:
    pw = pwd.getpwnam(user)
    uid, gid = pw.pw_uid, pw.pw_gid
dflags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
cur = os.open("/", dflags)
try:
    for seg in parts:
        try:
            st = os.stat(seg, dir_fd=cur, follow_symlinks=False)
        except FileNotFoundError:
            sys.exit("deploy: error: prefix component missing: " + seg)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
            sys.exit("deploy: error: refusing symlink or non-directory in prefix " + prefix)
        nxt = os.open(seg, dflags, dir_fd=cur)
        os.close(cur)
        cur = nxt
    created = False
    try:
        st = os.stat("logs", dir_fd=cur, follow_symlinks=False)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
            sys.exit("deploy: error: refusing symlink or non-directory " + os.path.join(prefix, "logs"))
    except FileNotFoundError:
        os.mkdir("logs", 0o755, dir_fd=cur)
        created = True
    lfd = os.open("logs", dflags, dir_fd=cur)
    try:
        lst = os.fstat(lfd)
        if not stat.S_ISDIR(lst.st_mode):
            sys.exit("deploy: error: refusing non-directory " + os.path.join(prefix, "logs"))
        os.fchmod(lfd, 0o755)
        if is_root and (created or lst.st_uid == 0) and (lst.st_uid != uid or lst.st_gid != gid):
            os.fchown(lfd, uid, gid)
    finally:
        os.close(lfd)
finally:
    os.close(cur)
' "$PREFIX" "$user"
  run sudo -u "$user" test -w "$PREFIX/logs"
  # StartLimitIntervalSec=0: systemd's default start limit (5 starts in 10 s,
  # manual restarts included) would leave the unit failed and end
  # Restart=always. LimitRTPRIO/LimitMEMLOCK let the unprivileged service
  # take the realtime scheduling nodes request: SCHED_FIFO up to the bridge's
  # priority 49, and mlockall (docs/NODE_DEVELOPMENT_GUIDE.md).
  # KillMode=mixed: `systemctl stop` sends SIGTERM to the launcher alone,
  # which stops its members itself (SIGINT, then SIGKILL after 2 s); systemd
  # SIGKILLs whatever remains once the launcher exits or TimeoutStopSec
  # passes. The default, control-group, SIGTERMs every member too, and one
  # still starting dies of it, failing the session and the unit.
  local unit="[Unit]
Description=talOS robot bundle
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0

[Service]
Type=notify
User=$user
Environment=\"TALOS_LOG_DIR=$PREFIX/logs\"
ExecStart=\"$PREFIX/current/run.sh\" --serve-refusal
TimeoutStartSec=1200
KillMode=mixed
TimeoutStopSec=90
WatchdogSec=3
Restart=always
RestartSec=2
LimitRTPRIO=49
LimitMEMLOCK=infinity

[Install]
WantedBy=multi-user.target
"
  if [ "$darwin" = "1" ]; then
    # ProcessType Interactive: launchd applies no resource limits, as for an
    # app. Left unset, launchd applies light limits that throttle the job's
    # CPU and I/O (launchd.plist(5)); Background throttles more and Adaptive
    # follows XPC activity the launcher has none of.
    # ThrottleInterval 2 matches systemd RestartSec=2 (launchd defaults to 10s).
    # Soft/HardResourceLimits NumberOfFiles 4096 raises launchd's 256 FD default
    # so 13+ robot nodes, SHM mappings, and log files do not hit EMFILE.
    # stderr (launcher errors: a bad config or refused graph, before any
    # session manifest exists) goes to a file newsyslog bounds below; stdout
    # (progress lines and the echo of node output, which is uncapped and
    # already in each <session>/<name>.log) to /dev/null.
    local stderr_log="$LAUNCHD_STDERR"
    local plist="<?xml version=\"1.0\" encoding=\"UTF-8\"?>
<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">
<plist version=\"1.0\">
<dict>
  <key>Label</key>
  <string>org.talos.robot</string>
  <key>UserName</key>
  <string>$user</string>
  <key>ProgramArguments</key>
  <array>
    <string>$PREFIX/current/run.sh</string>
    <string>--serve-refusal</string>
  </array>
  <key>EnvironmentVariables</key>
  <dict>
    <key>TALOS_LOG_DIR</key>
    <string>$PREFIX/logs</string>
  </dict>
  <key>RunAtLoad</key>
  <true/>
  <key>KeepAlive</key>
  <true/>
  <key>ThrottleInterval</key>
  <integer>2</integer>
  <key>ProcessType</key>
  <string>Interactive</string>
  <key>SoftResourceLimits</key>
  <dict>
    <key>NumberOfFiles</key>
    <integer>4096</integer>
  </dict>
  <key>HardResourceLimits</key>
  <dict>
    <key>NumberOfFiles</key>
    <integer>4096</integer>
  </dict>
  <key>ExitTimeOut</key>
  <integer>90</integer>
  <key>StandardOutPath</key>
  <string>/dev/null</string>
  <key>StandardErrorPath</key>
  <string>$stderr_log</string>
</dict>
</plist>
"
    # newsyslog (hourly, as root) rotates the file past 1024 KiB and keeps
    # four old copies, so a crash loop cannot fill the disk. A running
    # launcher keeps appending to the copy it opened until it restarts. N:
    # no process to signal; B: no "turned over" line in the new file, which
    # would read as the launcher's. The new file is the account's, as the
    # one created below, whichever way launchd opens it; safe by path only
    # because the account cannot write the directory.
    local group; group="$(id -gn "$user" 2>/dev/null || echo staff)"
    local rotation="# logfilename [owner:group] mode count size(KiB) when flags
$stderr_log $user:$group 644 4 1024 * NB"
    local plist_dest="/Library/LaunchDaemons/org.talos.robot.plist"
    local rotation_dest="/etc/newsyslog.d/org.talos.robot.conf"
    say "setting power with sudo: power on after a power loss, never sleep"
    run sudo pmset -a "${PMSET_BOOT[@]}"
    if [ "$DRY_RUN" = "1" ]; then
      say "would create $LAUNCHD_STDERR_DIR (root:wheel 0755) and $stderr_log ($user:$group 0644)"
      say "would write $plist_dest:"
      printf '%s\n' "$plist"
      say "would write $rotation_dest:"
      printf '%s\n' "$rotation"
      return 0
    fi
    id -u "$user" >/dev/null 2>&1 || die "no user '$user' (pass --user)"
    sudo install -d -m 0755 -o root -g wheel "$LAUNCHD_STDERR_DIR"
    sudo touch "$stderr_log"
    sudo chown "$user:$group" "$stderr_log"
    sudo chmod 644 "$stderr_log"
    printf '%s\n' "$rotation" | sudo tee "$rotation_dest" >/dev/null
    sudo chown root:wheel "$rotation_dest"
    sudo chmod 644 "$rotation_dest"
    printf '%s' "$plist" | sudo tee "$plist_dest" >/dev/null
    sudo chown root:wheel "$plist_dest"
    sudo chmod 644 "$plist_dest"
    sudo launchctl bootout system/org.talos.robot 2>/dev/null || true
    # bootout returns asynchronously while a running daemon shuts down; wait
    # until launchd reports it unloaded so bootstrap does not race teardown.
    local waited=0
    while launchctl print system/org.talos.robot >/dev/null 2>&1; do
      [ "$waited" -lt 150 ] ||
        die "system/org.talos.robot did not finish unloading after launchctl bootout"
      sleep 0.1
      waited=$((waited + 1))
    done
    sudo launchctl bootstrap system "$plist_dest"
    say "boot start enabled ($plist_dest, as $user; launcher stderr in $stderr_log)"
    cmd_boot_check || die "boot settings above do not hold"
    return 0
  fi
  if [ "$DRY_RUN" = "1" ]; then
    printf '%s\n' "$unit"
    return 0
  fi
  printf '%s' "$unit" | sudo tee /etc/systemd/system/talos.service >/dev/null
  sudo chown root:root /etc/systemd/system/talos.service
  sudo chmod 0644 /etc/systemd/system/talos.service
  sudo systemctl daemon-reload
  sudo systemctl enable talos.service
  say "boot start enabled (talos.service)"
}

# --- run --------------------------------------------------------------------
# Starts the selected bundle by hand, in the foreground, as the boot service
# does: <prefix>/current/run.sh with TALOS_LOG_DIR=<prefix>/logs and every
# argument after `run` (all of them after `--`) passed on, so `--remote
# <address>` reaches the launcher. On Linux it first takes the boot unit's
# LimitRTPRIO=49 and LimitMEMLOCK=infinity with `ulimit` (soft and hard, as
# systemd sets them), which needs no privilege when the caller's hard limits
# already allow them (docs/INSTALL.md gives the one-time grant); otherwise
# it starts nothing. macOS's realtime policy needs no limit. It then execs
# run.sh, which execs the launcher, so the launcher runs in this process:
# the pid printed first is the launcher's, and Ctrl-C reaches it alone.
# Refused while the boot service is running the same run.sh: the launcher
# would refuse a second session in its namespace anyway, but this says why.

# The program the boot service is running, empty when it is not running or
# cannot be asked. Read-only, no sudo.
boot_service_program() {
  if [ "$1" = "1" ]; then
    command -v launchctl >/dev/null 2>&1 || return 0
    local status
    status="$(launchctl print system/org.talos.robot 2>/dev/null)" || return 0
    printf '%s\n' "$status" | grep -q '^[[:space:]]*state = running$' || return 0
    printf '%s\n' "$status" |
      awk '$1 == "program" && $2 == "=" { print $3; exit }'
  else
    command -v systemctl >/dev/null 2>&1 || return 0
    case "$(systemctl show -p ActiveState --value talos.service 2>/dev/null)" in
      active|activating|reloading|deactivating|refreshing) ;;
      *) return 0 ;;
    esac
    systemctl show -p ExecStart --value talos.service 2>/dev/null |
      sed -n 's/.*path=\([^ ;]*\) ;.*/\1/p' | sed -n 1p
  fi
}

cmd_run() {
  local run_sh="$PREFIX/current/run.sh"
  [ -x "$run_sh" ] ||
    die "no bundle selected: $run_sh is not an executable run.sh (deploy.sh install one first)"
  local darwin=0
  [ "$(uname -s)" = "Darwin" ] && darwin=1
  local running; running="$(boot_service_program "$darwin")"
  # -ef: the same file however a link spells it.
  if [ -n "$running" ] && [ "$running" -ef "$run_sh" ]; then
    if [ "$darwin" = "1" ]; then
      die "the boot service is running $run_sh; stop it first (sudo launchctl bootout system/org.talos.robot; deploy.sh enable-boot restores it)"
    fi
    die "the boot service is running $run_sh; stop it first (sudo systemctl stop talos)"
  fi
  # run.sh's own rule: an --output-dir argument replaces TALOS_LOG_DIR.
  local root="$PREFIX/logs" arg
  for arg in "$@"; do
    case "$arg" in --output-dir|--output-dir=*) root="" ;; esac
  done
  if [ -n "$root" ] && [ -d "$root" ] && [ ! -w "$root" ]; then
    die "cannot write the session root $root (enable-boot gives it to the service account); pass --output-dir DIR"
  fi
  if [ "$darwin" = "0" ]; then
    # Through `run`, a function, so the builtin sets this shell's limits
    # and --dry-run prints exactly these commands.
    if ! { run ulimit -r 49 && run ulimit -l unlimited; } 2>/dev/null; then
      die "the realtime limits the boot service has need a one-time grant: your hard rtprio is $(ulimit -H -r) (need 49) and hard memlock $(ulimit -H -l) KiB (need unlimited); add /etc/security/limits.d/talos.conf for $(id -un) and log in again (docs/INSTALL.md \"Realtime grant for deploy.sh run\"), or for this terminal only: sudo prlimit --pid $PPID --rtprio=49:49 --memlock=unlimited:unlimited"
    fi
  fi
  local where="$root"
  [ -n "$where" ] || where="the --output-dir given"
  local pid="launcher pid $$"
  [ "$DRY_RUN" = "0" ] || pid="would start the launcher"
  say "$pid; its session directory is a new <session id>/ under $where (the launcher prints it as Output Dir)"
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ exec env TALOS_LOG_DIR=%s %s' "$PREFIX/logs" "$run_sh"
    [ $# -eq 0 ] || printf ' %s' "$@"
    printf '\n'
    return 0
  fi
  exec env TALOS_LOG_DIR="$PREFIX/logs" "$run_sh" "$@"
}

# --- logs -------------------------------------------------------------------
# List session directories under the output root, oldest first by the start
# time their manifest records (a session id is not a time), and summarize the
# newest manifest. Never search unrelated bundles or the machine-wide /tmp
# logs.
cmd_logs() {
  local synopsis="usage: deploy.sh logs [--prefix DIR] [--session ID] [--node NAME] [--tail [N]] [LOG_ROOT]"
  local session_id="" node_name="" tail_lines="" dir=""
  while [ $# -gt 0 ]; do
    case "$1" in
      --session)
        [ $# -ge 2 ] || die "$synopsis"
        session_id="$2"; shift 2 ;;
      --session=*)
        session_id="${1#--session=}"; shift ;;
      --node)
        [ $# -ge 2 ] || die "$synopsis"
        node_name="$2"; shift 2 ;;
      --node=*)
        node_name="${1#--node=}"; shift ;;
      --tail)
        if [ $# -ge 2 ]; then
          case "$2" in
            -*|'') tail_lines=80; shift ;;
            *)
              if [ -d "$2" ]; then
                tail_lines=80; shift
              else
                tail_lines="$2"; shift 2
              fi ;;
          esac
        else
          tail_lines=80; shift
        fi ;;
      --tail=*)
        tail_lines="${1#--tail=}"; shift ;;
      -*)
        die "unknown argument: $1 ($synopsis)" ;;
      *)
        [ -z "$dir" ] || die "$synopsis"
        dir="$1"; shift ;;
    esac
  done
  if [ -n "$tail_lines" ]; then
    case "$tail_lines" in
      ''|0|*[!0-9]*|??????????*) die "--tail takes a positive integer, not '$tail_lines'" ;;
    esac
  fi
  dir="${dir:-$PREFIX/logs}"
  python3 -I - "$dir" "${TALOS_LAUNCHD_STDERR:-$LAUNCHD_STDERR}" \
    "$session_id" "$node_name" "$tail_lines" <<'EOF'
import collections
import datetime
import json
import os
import re
import sys

root, launchd_log, session_id, node_name, tail_raw = sys.argv[1:6]
SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
DEFAULT_NODE_TAIL = 80
DEFAULT_LAUNCHD_TAIL = 20


def validate_id(value, flag):
    if not SAFE_ID_RE.match(value) or ".." in value:
        sys.exit(f"deploy: error: invalid {flag} {value!r}")


if session_id:
    validate_id(session_id, "--session")
if node_name:
    validate_id(node_name, "--node")
tail_count = int(tail_raw) if tail_raw else None

if not os.path.isdir(root):
    if session_id or node_name:
        sys.exit(f"deploy: error: no session directories at {root}")
    print(f"deploy: no session directories at {root}")
    sys.exit(0)


def manifest_of(path):
    try:
        with open(os.path.join(path, "manifest.json"), encoding="utf-8") as f:
            manifest = json.load(f)
    except (OSError, ValueError):
        return None
    return manifest if isinstance(manifest, dict) else None


def session_class(path):
    """The launcher's cached verdict: match, other or unknown."""
    try:
        with open(os.path.join(path, "session_class"), encoding="utf-8") as f:
            words = f.read().split()
    except OSError:
        words = []
    return words[0] if words else "unclassified"


def when(ns):
    return datetime.datetime.fromtimestamp(ns / 1e9).strftime(
        "%Y-%m-%d %H:%M:%S")


def revision(m):
    rev = str(m.get("git_revision") or "")[:12] or "unstamped"
    text = rev + (" dirty" if m.get("git_dirty") else "")
    talos = str(m.get("talos_git_revision") or "")[:12]
    if talos:
        text += (" talos " + talos
                 + (" dirty" if m.get("talos_git_dirty") else ""))
    return text


def outcomes(m):
    reasons = collections.Counter()
    for n in m.get("nodes", []):
        for run in n.get("runs", []):
            reasons[str(run.get("reason"))] += 1
    dropped = sum(int(n.get("runs_dropped") or 0) for n in m.get("nodes", []))
    text = ", ".join(f"{count} {reason}"
                     for reason, count in sorted(reasons.items()))
    if dropped:
        text += f", {dropped} not kept"
    return text or "none recorded"


def print_manifest_summary(start, path, m, label):
    session_dir = path
    print(f"deploy: {label}: {path}/manifest.json")
    print(f"session {m.get('session_id')} started {when(start)} "
          f"config {m.get('config_path')} "
          f"sha {str(m.get('config_sha256') or '')[:16]} "
          f"revision {revision(m)} class {session_class(path)}")
    for n in m.get("nodes", []):
        signal = n.get("exit_signal") or 0  # Absent before the launcher wrote it.
        ended = f" (signal {signal})" if signal else ""
        runs = n.get("runs") or [{}]
        print(f"  {n.get('name')}: exit={n.get('exit_code')}{ended} "
              f"last={runs[-1].get('reason')} "
              f"restarts={n.get('restart_count')} "
              f"failed={n.get('recorder_failed')} "
              f"records={n.get('record_count')} "
              f"{n.get('log_path')} "
              f"output={os.path.join(session_dir, str(n.get('name')) + '.log')}")


sessions = []
for entry in os.scandir(root):
    if not entry.is_dir(follow_symlinks=False):
        continue
    m = manifest_of(entry.path)
    start = m.get("start_wall_ns") if m else None
    from_manifest = isinstance(start, int) and not isinstance(start, bool) and start > 0
    if not from_manifest:
        start = entry.stat(follow_symlinks=False).st_mtime_ns
    sessions.append((start, entry.path, m, from_manifest))
sessions.sort(key=lambda s: (s[0], s[1]))
with_manifest = [s for s in sessions if s[2] is not None]


def resolve_selected_session():
    if session_id:
        candidate = os.path.join(root, session_id)
        if os.path.islink(candidate):
            sys.exit(f"deploy: error: refusing symlink session {candidate}")
        for item in sessions:
            if os.path.basename(item[1]) == session_id:
                return item
        avail = [os.path.basename(s[1]) for s in sessions]
        sys.exit(
            f"deploy: error: session {session_id!r} not found under {root} "
            f"(available: {', '.join(avail) or 'none'})"
        )
    if not sessions:
        sys.exit(f"deploy: error: no session directories at {root}")
    if node_name:
        newest_any = sessions[-1]
        cand_any = os.path.join(newest_any[1], f"{node_name}.log")
        if os.path.isfile(cand_any) and not os.path.islink(cand_any):
            return newest_any
        if with_manifest:
            return with_manifest[-1]
        return newest_any
    return with_manifest[-1] if with_manifest else sessions[-1]


if node_name:
    _, target_path, _, _ = resolve_selected_session()
    log_path = os.path.join(target_path, f"{node_name}.log")
    if os.path.islink(log_path):
        sys.exit(f"deploy: error: refusing symlink log {log_path}")
    if not os.path.isfile(log_path):
        avail = sorted(
            e.name[:-4] for e in os.scandir(target_path)
            if e.name.endswith(".log") and e.is_file(follow_symlinks=False)
        )
        sys.exit(
            f"deploy: error: no log for node {node_name!r} in {target_path} "
            f"(available: {', '.join(avail) or 'none'})"
        )
    limit = tail_count if tail_count is not None else DEFAULT_NODE_TAIL
    total = 0
    kept = collections.deque(maxlen=limit)
    with open(log_path, encoding="utf-8", errors="replace") as f:
        for line in f:
            total += 1
            kept.append(line)
    if total == 0:
        print(f"deploy: {log_path} (empty)")
    elif total > len(kept):
        print(f"deploy: {log_path} (last {len(kept)} of {total} lines):")
    else:
        print(f"deploy: {log_path} ({total} lines):")
    if kept:
        sys.stdout.writelines(kept)
        if not kept[-1].endswith("\n"):
            sys.stdout.write("\n")
    sys.exit(0)

if session_id:
    start, target_path, m, _ = resolve_selected_session()
    if m is None:
        print(f"deploy: {target_path}  modified {when(start)}  no manifest")
    else:
        print_manifest_summary(start, target_path, m, "session manifest")
    sys.exit(0)

shown_sessions = sessions[-tail_count:] if tail_count is not None else sessions
print(f"deploy: sessions under {root}, oldest first:")
for start, path, m, from_manifest in shown_sessions:
    if m is None:
        print(f"  {path}  modified {when(start)}  no manifest")
        continue
    started = when(start) if from_manifest else f"{when(start)} (modified)"
    print(f"  {path}  started {started}  {revision(m)}  "
          f"{session_class(path)}  runs: {outcomes(m)}")

newest = with_manifest[-1] if with_manifest else None
if not sessions:
    print("deploy: no sessions yet")
elif sessions[-1][2] is None:
    print("deploy: the newest launch left no manifest (a bad config, a "
          "refused graph, or a launch still starting)")
if sessions and newest is None:
    print("deploy: no session manifest yet")
elif newest is not None:
    start, path, m, _ = newest
    print_manifest_summary(start, path, m, "newest session manifest")

# What a launch that died before its manifest said (macOS LaunchDaemon; on
# Linux, journalctl -u talos). Shown when written after the newest session
# started, as by a launch that failed before creating any directory.
launchd_tail = tail_count if tail_count is not None else DEFAULT_LAUNCHD_TAIL
if os.path.isfile(launchd_log):
    modified = os.stat(launchd_log).st_mtime_ns
    if newest is None or modified > newest[0]:
        after = ("," if newest is None else
                 " was written after the newest session started;")
        print(f"deploy: {launchd_log}{after} its last lines:")
        with open(launchd_log, encoding="utf-8", errors="replace") as f:
            for line in collections.deque(f, maxlen=launchd_tail):
                print(f"  | {line.rstrip()}")
    else:
        print(f"deploy: launcher stderr under launchd: {launchd_log}")
elif not sessions or sessions[-1][2] is None:
    print("deploy: launcher errors are in the boot service's log "
          f"(macOS: {launchd_log}; Linux: journalctl -u talos)")
EOF
}

# --- fetch ------------------------------------------------------------------
# Copy whole sessions: manifests, every run's event log and each node's
# output log (<name>.log). With --latest or --last N, copies only the newest
# session(s) by recorded start time. With --incremental, skips unchanged
# existing sessions/files and updates any new or grown files without aborting
# on older sessions already present in DEST.
cmd_fetch() {
  local synopsis="usage: deploy.sh fetch [--prefix DIR] [--latest | --last N] [--incremental] DEST"
  local latest=0 last_n="" incremental=0 dest=""
  while [ $# -gt 0 ]; do
    case "$1" in
      --latest) latest=1; shift ;;
      --last)
        [ $# -ge 2 ] || die "$synopsis"
        last_n="$2"; shift 2 ;;
      --last=*)
        last_n="${1#--last=}"; shift ;;
      --incremental|--update) incremental=1; shift ;;
      -*)
        die "unknown argument: $1 ($synopsis)" ;;
      *)
        [ -z "$dest" ] || die "$synopsis"
        dest="$1"; shift ;;
    esac
  done
  [ -n "$dest" ] || die "$synopsis"
  if [ "$latest" = "1" ] && [ -n "$last_n" ]; then
    die "--latest and --last cannot be combined ($synopsis)"
  fi
  if [ -n "$last_n" ]; then
    case "$last_n" in
      ''|0|*[!0-9]*|??????????*) die "--last takes a positive integer, not '$last_n'" ;;
    esac
  fi
  if [ "$latest" = "1" ]; then
    last_n=1
  fi
  python3 -I - "$PREFIX/logs" "$dest" "$last_n" "$incremental" <<'EOF'
import json
import os
import shutil
import sys

root, dest = map(os.path.realpath, sys.argv[1:3])
last_raw, inc_raw = sys.argv[3:5]
last_count = int(last_raw) if last_raw else None
incremental = (inc_raw == "1")

if not os.path.isdir(root):
    sys.exit(f"deploy: error: no session directories at {root}")
if os.path.commonpath([root, dest]) == root:
    sys.exit("deploy: error: fetch destination must be outside the log root")


def start_key(entry):
    try:
        with open(os.path.join(entry.path, "manifest.json"), encoding="utf-8") as f:
            m = json.load(f)
    except (OSError, ValueError):
        m = None
    start = m.get("start_wall_ns") if isinstance(m, dict) else None
    if isinstance(start, int) and not isinstance(start, bool) and start > 0:
        return (start, entry.name)
    return (entry.stat(follow_symlinks=False).st_mtime_ns, entry.name)


entries = [e for e in os.scandir(root) if e.is_dir(follow_symlinks=False)]
if not entries:
    sys.exit(f"deploy: error: no session directories at {root}")
if last_count is not None:
    entries.sort(key=start_key)
    selected = [e.name for e in entries[-last_count:]]
else:
    selected = sorted(e.name for e in entries)

if not incremental:
    # Refuse collisions before copying anything: fetching must not mix sessions.
    for name in selected:
        if os.path.lexists(os.path.join(dest, name)):
            sys.exit(f"deploy: error: destination session already exists: {name}")
else:
    for name in selected:
        target = os.path.join(dest, name)
        if os.path.lexists(target) and (os.path.islink(target) or not os.path.isdir(target)):
            sys.exit(f"deploy: error: destination session path is not a directory: {name}")


def sync_session_incremental(src_dir, dst_dir):
    updated = 0
    for cur_root, dirs, files in os.walk(src_dir, followlinks=False):
        rel = os.path.relpath(cur_root, src_dir)
        dst_cur = dst_dir if rel == "." else os.path.join(dst_dir, rel)
        if os.path.lexists(dst_cur):
            if os.path.islink(dst_cur) or not os.path.isdir(dst_cur):
                sys.exit(f"deploy: error: refusing non-directory destination path: {dst_cur}")
        else:
            os.makedirs(dst_cur, exist_ok=True)
        for d in list(dirs):
            src_sub = os.path.join(cur_root, d)
            dst_sub = os.path.join(dst_cur, d)
            if os.path.islink(src_sub):
                dirs.remove(d)
                link_target = os.readlink(src_sub)
                if os.path.islink(dst_sub) and os.readlink(dst_sub) == link_target:
                    continue
                if os.path.lexists(dst_sub):
                    sys.exit(f"deploy: error: destination path conflicts with symlink: {dst_sub}")
                os.symlink(link_target, dst_sub)
                updated += 1
        for fn in files:
            src_f = os.path.join(cur_root, fn)
            dst_f = os.path.join(dst_cur, fn)
            if os.path.islink(src_f):
                link_target = os.readlink(src_f)
                if os.path.islink(dst_f) and os.readlink(dst_f) == link_target:
                    continue
                if os.path.lexists(dst_f):
                    sys.exit(f"deploy: error: destination path conflicts with symlink: {dst_f}")
                os.symlink(link_target, dst_f)
                updated += 1
                continue
            if os.path.lexists(dst_f):
                if os.path.islink(dst_f) or not os.path.isfile(dst_f):
                    sys.exit(f"deploy: error: refusing non-file destination path: {dst_f}")
                s_st = os.lstat(src_f)
                d_st = os.lstat(dst_f)
                if s_st.st_size == d_st.st_size and s_st.st_mtime_ns == d_st.st_mtime_ns:
                    continue
            shutil.copy2(src_f, dst_f)
            updated += 1
    return updated


os.makedirs(dest, exist_ok=True)
for name in selected:
    src = os.path.join(root, name)
    dst = os.path.join(dest, name)
    if incremental and os.path.isdir(dst) and not os.path.islink(dst):
        changed = sync_session_incremental(src, dst)
        if changed:
            print(f"deploy: updated {dst} ({changed} file(s))")
        else:
            print(f"deploy: skipped existing {dst}")
    else:
        shutil.copytree(src, dst, symlinks=True)
        print(f"deploy: fetched {dst}")
EOF
}

# --- rollback ---------------------------------------------------------------
# Whole-bundle rollback with its matching configuration and runtime: swaps
# `current` back to `previous`. Never mixes node versions across bundles, and
# never selects a `previous` that no longer holds a bundle. Bundles installed
# with warm-up + graph check carry an immutable `.warmed` marker, allowing
# instant pit rollback without repeating warm-up/graph-check unless `--verify`
# is explicitly passed. Bundles without `.warmed` (installed with --no-warm-up
# or an older deploy.sh) still run warm-up and graph check before swapping.
# A stop selects nothing.
cmd_rollback() {
  local synopsis="usage: deploy.sh rollback [--prefix DIR] [--no-warm-up] [--verify] [--dry-run]"
  local verify=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --verify) verify=1; shift ;;
      *) die "$synopsis" ;;
    esac
  done
  [ -L "$PREFIX/current" ] || die "no current bundle at $PREFIX/current"
  [ -L "$PREFIX/previous" ] ||
    die "no previous bundle to roll back to ($PREFIX/previous missing or not a bundle)"
  local cur prev_target previous
  cur="$(readlink "$PREFIX/current")"
  prev_target="$(readlink "$PREFIX/previous")"
  case "$prev_target" in
    /*) previous="$prev_target" ;;
    *) previous="$PREFIX/$prev_target" ;;
  esac
  [ -x "$previous/run.sh" ] ||
    die "no previous bundle to roll back to ($PREFIX/previous missing or not a bundle)"
  previous="$(cd "$previous" && pwd -P)"
  if [ "$verify" = "0" ] && [ -f "$previous/.warmed" ] && [ ! -L "$previous/.warmed" ]; then
    say "skipping warm-up and graph check ($previous/.warmed present; pass --verify to re-check)"
  else
    warm_up "$previous"
    check_graph "$previous" ||
      die "not rolled back: the launcher refuses $previous; $(kept_selection)"
  fi
  release_stops
  select_bundle "$prev_target" "$PREFIX/current"
  select_bundle "$cur" "$PREFIX/previous"
  if [ "$DRY_RUN" = "1" ]; then
    say "would roll back: current -> $prev_target; restart the service to activate"
  else
    say "rolled back: current -> $prev_target; restart the service to activate"
  fi
}

# --- prune ------------------------------------------------------------------
# Deletes installed bundles except the newest --keep N (default 3) and the
# ones `current` and `previous` select, however old. A running launcher
# restarts nodes from the bundle it started from, so prune only after the
# service has restarted into the current selection.
cmd_prune() {
  local synopsis="usage: deploy.sh prune [--prefix DIR] [--keep N]"
  local keep=3
  while [ $# -gt 0 ]; do
    case "$1" in
      --keep) [ $# -ge 2 ] || die "$synopsis"; keep="$2"; shift 2 ;;
      *) die "$synopsis" ;;
    esac
  done
  # At most nine digits: `[` cannot compare a larger integer, and a failed
  # keep test below would remove the bundle instead of keeping it.
  case "$keep" in ''|*[!0-9]*|??????????*) die "--keep takes a count, not '$keep'" ;; esac
  # Stamps start with a fixed-width install time, so name order is install
  # order. Real directories only: rm -rf must never follow a link out.
  local dir newest_first=()
  for dir in "$PREFIX"/bundles/*; do
    if [ -d "$dir" ] && [ ! -L "$dir" ]; then
      newest_first=("$dir" ${newest_first[@]+"${newest_first[@]}"})
    fi
  done
  local seen=0
  for dir in ${newest_first[@]+"${newest_first[@]}"}; do
    seen=$((seen + 1))
    # -ef compares the directories themselves, however a link spells them.
    if [ "$seen" -le "$keep" ] || [ "$dir" -ef "$PREFIX/current" ] ||
        [ "$dir" -ef "$PREFIX/previous" ]; then
      continue
    fi
    say "removing $dir"
    # Installed read-only; rm needs write access to each directory it empties
    # and reports what it still cannot remove.
    run chmod -R u+w "$dir" 2>/dev/null || true
    run rm -rf "$dir"
  done
}

usage() { sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

main() {
  local cmd="${1:-}"; shift || true
  # Global flags ride anywhere on the command line; subcommand flags
  # (--user, --keep) are consumed by each subcommand below.
  local rest=()
  # After `--` nothing is read here: `run` passes it all to run.sh.
  while [ $# -gt 0 ]; do
    case "$1" in
      --) shift; [ $# -eq 0 ] || rest+=("$@"); break ;;
      --prefix) [ $# -ge 2 ] || die "--prefix requires a directory"; PREFIX="$2"; shift 2 ;;
      --dry-run) DRY_RUN=1; shift ;;
      --no-warm-up) WARM_UP=0; shift ;;
      *) rest+=("$1"); shift ;;
    esac
  done
  # Absolute: install writes it into the `current`/`previous` link targets
  # and enable-boot into the unit; neither may depend on the caller's
  # working directory.
  [ -n "$PREFIX" ] || die "invalid --prefix: must not be empty"
  case "$PREFIX" in /*) ;; *) PREFIX="$(pwd -P)/$PREFIX" ;; esac
  validate_prefix "$PREFIX"
  if [ "${#rest[@]}" -gt 0 ]; then
    set -- "${rest[@]}"
  else
    set --
  fi
  case "$cmd" in
    install) cmd_install "$@" ;;
    enable-boot) cmd_enable_boot "$@" ;;
    boot-check) cmd_boot_check "$@" ;;
    logs) cmd_logs "$@" ;;
    fetch) cmd_fetch "$@" ;;
    run) cmd_run "$@" ;;
    rollback) cmd_rollback "$@" ;;
    prune) cmd_prune "$@" ;;
    *) usage; exit 2 ;;
  esac
}

main "$@"
