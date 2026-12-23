#!/usr/bin/env bash
#
# One command to run a robot in simulation: talOS's bench robot
# (bench/main_processor/configuration/) unless --config names another robot
# in this checkout. A robot in its own repository runs there with
# `bazel run //:sim` (README.md).
#
# Starts talOS's physics simulator (`sim_gateway`), the talOS node graph,
# and Studio, in dependency order. Everything dies together on Ctrl-C.
#
#   ./sim.sh                 physics simulator + node graph + Studio
#   ./sim.sh --mode-schedule teleop:60,auto:20,disabled:5
#                            scripted Driver Station modes
#   ./sim.sh --mode-schedule teleop:30,disabled:5 \
#       --joystick-schedule '0:axes=0,0,0;buttons=0;pov=-1|3:axes=0,-0.5,0;buttons=0;pov=-1'
#                            ... and a scripted joystick 0
#   ./sim.sh --no-gateway    use an existing controller (skip sim_gateway)
#   ./sim.sh --sim-gateway   explicitly start the physics simulator (default)
#   ./sim.sh --gamepad [SPEC]
#                            native Linux USB gamepad (auto, none, or /dev/input/jsN)
#   ./sim.sh --no-studio     robot only, no bridge and no browser
#   ./sim.sh --no-open       Studio without opening a browser
#   ./sim.sh --gateway-arg ARG
#                            forward ARG to the physics simulator
#   ./sim.sh --duration-s 30 stop the node graph after 30 seconds
#   ./sim.sh --config my_robot/main_processor/configuration/robot.toml \
#       --sim-gateway --no-studio
#                            another robot in this checkout
#                            (bazel run //tools:new_robot)
#
set -uo pipefail

# The configs run without --config, relative to the repository root. Studio
# needs no [studio] table: every key it reads has a default
# (talOS/launcher/README.md "Studio bridge").
#   --no-gateway: the bench on an existing loopback controller
DEFAULT_CONFIG="bench/main_processor/configuration/robot.toml"
#   default / --sim-gateway: the bench against the physics simulator
DEFAULT_SIM_CONFIG="bench/main_processor/configuration/robot_physics_sim.toml"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CALLER_DIR="$PWD"
cd "$ROOT" || exit 1

WANT_STUDIO=1
WANT_GATEWAY=1
WANT_OPEN=1
DURATION=""
MODE_SCHEDULE=""
JOYSTICK_SCHEDULE=""
ALLIANCE=""
GAMEPAD=""
GATEWAY_ARGS=()
CONFIG=""
# HTTP port only: defaults to the resolved config's [studio] http_port (else
# 5800) unless --http-port overrides it; the telemetry topic lives in the
# robot config ([subsystems.telemetry] topic), read by the nodes that own
# each end, so this script never spells it twice.
HTTP_PORT=""
HTTP_PORT_EXPLICIT=0

say() { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
die() { printf '\033[1;31msim.sh:\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
  sed -n '3,${/^[^#]/q;p;}' "$0" | sed 's/^# \{0,1\}//'
  cat <<USAGE

Options:
  --config FILE     the robot config to run, inside the repository: absolute,
                    or relative to the repository root, else to the current
                    directory (refused when it names a different file under
                    each); its generated manifest must be current.
                    Default, the bench robot:
                      $DEFAULT_SIM_CONFIG
                    and with --no-gateway:
                      $DEFAULT_CONFIG
                    A robot in its own repository runs there instead:
                    bazel run //:sim
  --mode-schedule S script the Driver Station as mode:seconds phases
                    (disabled, auto, teleop, test; the last is held), counted
                    from sim_gateway's start
  --joystick-schedule S
                    script joystick 0 as 'seconds:axes=A0,...;buttons=MASK;
                    pov=DEG|...' snapshots (syntax: the physics simulator's
                    README), on the same clock as --mode-schedule
  --alliance A      blue or red (default blue), forwarded to sim_gateway
  --no-studio       skip the Studio bridge and the browser
  --sim-gateway     start the physics simulator (default; aliases
                    --with-sim-gateway, --lightweight-sim)
  --no-gateway      use an existing controller (skip sim_gateway); refuses
                    --mode-schedule, --joystick-schedule and --alliance
  --gateway-arg ARG forward one argument verbatim to sim_gateway (repeatable;
                    requires sim_gateway, which always enables --physics)
  --gamepad [SPEC]  enable native Linux USB gamepad input in sim_gateway
                    (SPEC is auto, none, or a device path such as
                    /dev/input/js0; default: auto)
  --no-open         start Studio but do not open a browser
  --duration-s N    pass --duration-s N to the launcher
  --http-port N     Studio HTTP port (default: config [studio] http_port, else 5800)
  -h, --help        this message

Each run's session logs go to /tmp/talos_logs/<session_id> (override the root
with TALOS_SIM_LOG_DIR; launcher and controller output go in its sim/
subdirectory).
USAGE
}

while [ $# -gt 0 ]; do
  case "$1" in
    --config)
      [ $# -ge 2 ] || { echo "sim.sh: --config needs an argument" >&2; exit 2; }
      CONFIG="$2"
      shift
      ;;
    --no-studio)   WANT_STUDIO=0 ;;
    --no-gateway)  WANT_GATEWAY=0 ;;
    --sim-gateway|--with-sim-gateway|--lightweight-sim)
      WANT_GATEWAY=1
      ;;
    --gateway-arg)
      [ $# -ge 2 ] || { echo "sim.sh: --gateway-arg needs an argument" >&2; exit 2; }
      GATEWAY_ARGS+=(--sim-gateway-arg "$2")
      shift
      ;;
    --gamepad)
      if [ $# -ge 2 ]; then
        case "$2" in
          "") echo "sim.sh: --gamepad needs a non-empty spec" >&2; exit 2 ;;
          -*) GAMEPAD="auto" ;;
          *)  GAMEPAD="$2"; shift ;;
        esac
      else
        GAMEPAD="auto"
      fi
      ;;
    --gamepad=*)
      GAMEPAD="${1#--gamepad=}"
      [ -n "$GAMEPAD" ] || { echo "sim.sh: --gamepad needs a non-empty spec" >&2; exit 2; }
      ;;
    --no-open)     WANT_OPEN=0 ;;
    --duration-s)
      [ $# -ge 2 ] || { echo "sim.sh: --duration-s needs an argument" >&2; exit 2; }
      DURATION="$2"
      shift
      ;;
    --mode-schedule)
      [ $# -ge 2 ] || { echo "sim.sh: --mode-schedule needs an argument" >&2; exit 2; }
      MODE_SCHEDULE="$2"
      shift
      ;;
    --joystick-schedule)
      [ $# -ge 2 ] || { echo "sim.sh: --joystick-schedule needs an argument" >&2; exit 2; }
      JOYSTICK_SCHEDULE="$2"
      shift
      ;;
    --alliance)
      [ $# -ge 2 ] || { echo "sim.sh: --alliance needs an argument" >&2; exit 2; }
      ALLIANCE="$2"
      shift
      ;;
    --http-port)
      [ $# -ge 2 ] || { echo "sim.sh: --http-port needs an argument" >&2; exit 2; }
      HTTP_PORT="$2"
      HTTP_PORT_EXPLICIT=1
      shift
      ;;
    -h|--help)     usage; exit 0 ;;
    *) echo "sim.sh: unknown argument '$1'" >&2; usage >&2; exit 2 ;;
  esac
  shift
done
if [ "${#GATEWAY_ARGS[@]}" -gt 0 ] && [ "$WANT_GATEWAY" != "1" ]; then
  echo "sim.sh: --gateway-arg requires --sim-gateway" >&2
  exit 2
fi
if [ -n "$GAMEPAD" ]; then
  if [ "$WANT_GATEWAY" != "1" ]; then
    echo "sim.sh: --gamepad requires --sim-gateway" >&2
    exit 2
  fi
  GATEWAY_ARGS+=(--sim-gateway-arg --gamepad --sim-gateway-arg "$GAMEPAD")
fi
if [ -n "$MODE_SCHEDULE" ]; then
  if [ "$WANT_GATEWAY" = "1" ]; then
    GATEWAY_ARGS+=(--sim-gateway-arg --mode-schedule --sim-gateway-arg "$MODE_SCHEDULE")
  else
    echo "sim.sh: --mode-schedule requires --sim-gateway" >&2
    exit 2
  fi
fi
if [ -n "$JOYSTICK_SCHEDULE" ]; then
  if [ "$WANT_GATEWAY" = "1" ]; then
    GATEWAY_ARGS+=(--sim-gateway-arg --joystick-schedule --sim-gateway-arg "$JOYSTICK_SCHEDULE")
  else
    echo "sim.sh: --joystick-schedule requires --sim-gateway" >&2
    exit 2
  fi
fi
if [ -n "$ALLIANCE" ]; then
  if [ "$WANT_GATEWAY" = "1" ]; then
    GATEWAY_ARGS+=(--sim-gateway-arg --alliance --sim-gateway-arg "$ALLIANCE")
  else
    echo "sim.sh: --alliance requires --sim-gateway" >&2
    exit 2
  fi
fi

# --- the robot config -------------------------------------------------------
# Every target follows the config: the nodes its manifest lists, its [robot]
# hardware_node and sim_gateway, and its [studio] bridge. Bazel and the
# launcher take it relative to the repository root.
if [ -z "$CONFIG" ]; then
  CONFIG="$DEFAULT_CONFIG"
  if [ "$WANT_GATEWAY" = "1" ]; then
    CONFIG="$DEFAULT_SIM_CONFIG"
  fi
else
  # A relative path names the file under the repository root, else the one
  # under the caller's directory; one that names a different file under each
  # is refused rather than silently taking the root's.
  case "$CONFIG" in
    /*) ;;
    *)
      if [ -f "$CONFIG" ] && [ -f "$CALLER_DIR/$CONFIG" ] &&
         ! [ "$CONFIG" -ef "$CALLER_DIR/$CONFIG" ]; then
        die "--config $CONFIG is ambiguous: it names both $ROOT/$CONFIG and $CALLER_DIR/$CONFIG; pass an absolute path"
      fi
      [ -f "$CONFIG" ] || CONFIG="$CALLER_DIR/$CONFIG"
      ;;
  esac
  [ -f "$CONFIG" ] || die "no robot config at $CONFIG"
  CONFIG_DIR="$(cd "$(dirname "$CONFIG")" && pwd)" || die "cannot resolve $CONFIG"
  CONFIG="${CONFIG_DIR}/$(basename "$CONFIG")"
  case "$CONFIG" in
    "$ROOT"/*) CONFIG="${CONFIG#"$ROOT"/}" ;;
    *) die "$CONFIG is outside the repository ($ROOT)" ;;
  esac
fi

# A stale manifest would build the wrong nodes; sync_manifest prints the
# command that regenerates it. Its run also builds the resolver used below.
say "checking $CONFIG"
CHECK_OUTPUT="$(bazel run --noshow_progress --ui_event_filters=-info \
  //tools:sync_manifest -- --check "$CONFIG" 2>&1)" || {
  printf '%s\n' "$CHECK_OUTPUT" >&2
  die "$CONFIG cannot run as it stands (above)"
}
# The effective config, through the launcher's own parser: the manifest's
# node labels (current, per the check) and the labels of [robot] and
# [studio], defaults where unset. A config the parser refuses stops here with
# the parser's reason on one line; its empty output never reaches the reader.
RESOLVE_ERRORS="$(mktemp)" || die "cannot create temporary file"
RESOLVED="$(./bazel-bin/talOS/configuration/resolve "$CONFIG" 2>"$RESOLVE_ERRORS")"
RESOLVE_STATUS=$?
RESOLVE_REASON="$(tr '\n' ' ' < "$RESOLVE_ERRORS" | sed 's/ *$//')"
rm -f "$RESOLVE_ERRORS"
[ "$RESOLVE_STATUS" = 0 ] ||
  die "cannot resolve $CONFIG: ${RESOLVE_REASON:-the resolver exited $RESOLVE_STATUS}"
TARGETS="$(printf '%s\n' "$RESOLVED" | python3 -c '
import json, sys
config = json.load(sys.stdin)
robot = config["effective"].get("robot", {})
studio = config["effective"].get("studio", {})
print("nodes", *config["nodes"])
print("hardware_node", robot.get("hardware_node", "//talOS/bridge:hardware_node"))
print("sim_gateway", robot.get("sim_gateway", ""))
print("studio_bridge", studio.get("bridge", "//studio/bridge:studio_bridge"))
http_port = studio.get("http_port")
print("studio_http_port", 5800 if http_port is None else http_port)
')" || die "cannot resolve $CONFIG"
target() { printf '%s\n' "$TARGETS" | sed -n "s|^$1 ||p"; }
if [ "$HTTP_PORT_EXPLICIT" != "1" ]; then
  HTTP_PORT="$(target studio_http_port)"
  [ -n "$HTTP_PORT" ] || HTTP_PORT=5800
fi
if [ "$WANT_GATEWAY" = "1" ] && [ -z "$(target sim_gateway)" ]; then
  die "$CONFIG sets no [robot] sim_gateway for --sim-gateway to start"
fi

# The launcher takes a number (uint64). The second alone collides for two
# starts in one second; the shell's pid (below 2^22 on Linux, 99999 on macOS,
# so seven digits) makes the key unique among concurrent runs.
SESSION_ID="$(date +%s)$(printf '%07d' "$$")"
OUT_DIR="${TALOS_SIM_LOG_DIR:-/tmp/talos_logs}"
SESSION_DIR="${OUT_DIR}/${SESSION_ID}"
LOG_DIR="${SESSION_DIR}/sim"
mkdir -p "$LOG_DIR" || die "cannot create log directory $LOG_DIR"

PIDS=""
NAMES=""
SLEEP_PID=""

# True while PID exists and is not an exited zombie waiting for wait().
# On Linux, read /proc/$1/stat in-process rather than spawning $(ps ...):
# keeping the graph-wait polling loop free of synchronous child commands
# avoids Bash 5.2's Wait-and-Cooperative-Exit (WCE) discarding a single-PID
# SIGINT when ps exits 0 without seeing the signal.
is_alive() {
  kill -0 "$1" 2>/dev/null || return 1
  local state=""
  if [ -r /proc/self/stat ]; then
    { IFS= read -r -d '' state < "/proc/$1/stat" || [ -n "$state" ]; } 2>/dev/null || return 1
    case "${state##*") "}" in
      ""|Z*|X*|x*) return 1 ;;
    esac
    return 0
  fi
  if state="$(ps -o stat= -p "$1" 2>/dev/null)"; then
    case "$state" in
      ""|Z*|*" "Z*) return 1 ;;
    esac
  else
    kill -0 "$1" 2>/dev/null || return 1
  fi
  return 0
}

# Print a live process and every live process it spawned, children first.
# Gradle and the launcher both fork, and killing only the parent after a
# timeout would orphan a simulation that holds the UDP port against the next
# run.
descendants() {
  local child
  for child in $(pgrep -P "$1" 2>/dev/null); do
    descendants "$child"
  done
  is_alive "$1" && echo "$1"
}

# A stop signal (SIGINT, SIGTERM) does nothing in sim.sh but record the
# status to exit with; the first one decides it. sim.sh acts on it at its
# next stop point (`[ -z "$STOP" ] || exit`: when the current wait, build or
# step returns), and its EXIT trap then tears down once and exits with
# $STOP. A just-forked copy of sim.sh that the signal reaches before it has
# reset its traps dies of it (bash 5.2 and later; see the trap order
# below), loses it (a `( ... )` subshell's copy on bash 5.2 to 5.3.11), or
# runs the handler (bash 3.2 to 5.1, and bash 3.2's command substitutions
# running a pending trap), which only sets that copy's own $STOP.
STOP=""
teardown() {
  # Absorbs bash's deferred job wait: entered while a fork is still being
  # made (in a just-forked copy, say), bash 5.2 and 5.3 can replace the
  # status of the first command run here with 127 ("wait_for: No record of
  # process N"), which would turn the check below into a fall-through.
  :
  # On bash 4 and later only sim.sh's own process tears down. A just-forked
  # child (such as the `sleep 0.5 &` below) that a signal sim.sh does not
  # trap (SIGHUP) reaches before it has reset the copied traps runs this
  # EXIT trap on bash before 5.3.12; it returns here, and the copy then
  # ends, of its signal or, when it inherited a set $STOP, by the trap's
  # `exit "$STOP"`, without signalling the launcher or waiting on what it
  # did not start. bash 3.2 (macOS's /bin/bash) has no BASHPID, and an
  # environment variable of that name is an ordinary one there, so the
  # check is skipped on bash before 4, where such a copy tears down too.
  if [ "${BASH_VERSINFO[0]}" -ge 4 ] && [ "$BASHPID" != "$$" ]; then
    return
  fi
  # Once: the EXIT trap is removed here. A further SIGINT or SIGTERM (a
  # second Ctrl-C, or GNU timeout's signal to the whole process group after
  # its first to sim.sh) is ignored from here. The handlers would only set
  # $STOP, but the ignore is also inherited by what teardown runs (pgrep,
  # ps, sleep 0.1), so a group signal cannot kill those and cut short its
  # snapshot of the process trees or its 5 s poll: after a second SIGINT or
  # SIGTERM sim.sh still stops its launcher and returns only once it has
  # ended its session. Nothing teardown starts needs a signal to end.
  trap - EXIT
  trap '' INT TERM
  if [ -n "$SLEEP_PID" ]; then
    # Reaped here, quietly: bash would otherwise report the killed sleep
    # ("Terminated: 15") when it next collects a child.
    kill "$SLEEP_PID" 2>/dev/null
    wait "$SLEEP_PID" 2>/dev/null
  fi
  echo ""
  echo "sim.sh: shutting down"
  # Reverse start order, so the node graph stops before the controller.
  local ordered="" p live="" tree="" live_any tree_any orphans_signalled=0 i
  for p in $PIDS; do ordered="$p $ordered"; done
  # Snapshot live top-level PIDs and their descendant trees before signalling:
  # a parent that exits on TERM reparents any stray child, so it could no
  # longer be found if a fallback KILL is needed after the timeout.
  for p in $ordered; do
    if is_alive "$p"; then
      live="$live $p"
      tree="$tree $(descendants "$p")"
    fi
  done
  if [ -n "$live" ]; then
    # Signal only live tracked top-level PIDs so the launcher runs its own
    # orderly shutdown (stopping nodes, flushing logs, writing manifest.json,
    # unlinking shared memory) without its children or guardian killed early.
    for p in $live; do kill -TERM "$p" 2>/dev/null; done
    # Poll up to 5 s (50 x 0.1 s), returning immediately once everything exits.
    tree_any=0
    for (( i = 0; i < 50; i++ )); do
      live_any=0
      for p in $live; do
        if is_alive "$p"; then
          live_any=1
          break
        fi
      done
      tree_any=0
      for p in $tree; do
        if is_alive "$p"; then
          tree_any=1
          break
        fi
      done
      [ "$tree_any" = "0" ] && break
      # If every tracked parent has exited but a reparented descendant stayed
      # up, signal the remaining descendants once before the timeout expires.
      if [ "$live_any" = "0" ] && [ "$orphans_signalled" = "0" ]; then
        orphans_signalled=1
        for p in $tree; do
          is_alive "$p" && kill -TERM "$p" 2>/dev/null
        done
      fi
      sleep 0.1
    done
    if [ "$tree_any" = "1" ]; then
      for p in $tree; do
        is_alive "$p" && kill -KILL "$p" 2>/dev/null
      done
    fi
  fi
  # Each pid sim.sh started, not a bare `wait`: in a forked copy, whose job
  # table lists sim.sh's children, that one loops forever on bash 5.3 before
  # 5.3.10.
  for p in $PIDS; do wait "$p" 2>/dev/null; done
  echo "sim.sh: session logs in $SESSION_DIR (launcher output in $LOG_DIR)"
}
# The order is load-bearing for TERM: when the first EXIT trap is set, bash
# records the current handler of every terminating signal not yet trapped
# as that signal's "original" disposition (INT's was recorded, as it then
# was, when the shell started). With TERM trapped first, a just-forked copy that
# TERM reaches before it resets its traps dies of it on bash 5.2 and later;
# with TERM trapped after, on bash 5.2 to 5.3.11 that copy would run this
# EXIT trap instead.
trap ': "${STOP:=130}"' INT
trap ': "${STOP:=143}"' TERM
trap 'teardown; [ -z "$STOP" ] || exit "$STOP"' EXIT

track() { PIDS="$PIDS $1"; NAMES="$NAMES $2"; }

# --- build ------------------------------------------------------------------
# One bazel invocation for everything, so a compile error stops the run before
# any process starts rather than halfway through bringing the system up.
say "building"
BUILD_TARGETS="//talOS/launcher:launcher $(target hardware_node) $(target nodes)"
if [ "$WANT_GATEWAY" = "1" ]; then
  BUILD_TARGETS="$BUILD_TARGETS $(target sim_gateway)"
fi
if [ "$WANT_STUDIO" = "1" ]; then
  BUILD_TARGETS="$BUILD_TARGETS $(target studio_bridge) //studio:web_dist"
fi
# The per-target "up-to-date" lines and progress are not printed. The full
# output goes to the session's build.log; a failure prints its last 60 lines
# (the errors and the compiler output before them) and the log's path.
BUILD_LOG="$LOG_DIR/build.log"
[ -z "$STOP" ] || exit
# shellcheck disable=SC2086
bazel build --noshow_progress --ui_event_filters=-info --show_result=0 \
  $BUILD_TARGETS > "$BUILD_LOG" 2>&1
BUILD_STATUS=$?
[ -z "$STOP" ] || exit
if [ "$BUILD_STATUS" != 0 ]; then
  tail -60 "$BUILD_LOG" >&2
  die "build failed (full output: $BUILD_LOG)"
fi
tail -5 "$BUILD_LOG"

# --- 1. the node graph ------------------------------------------------------
say "starting node graph (log: $LOG_DIR/launcher.log)"
LAUNCH_ARGS=(--config "$CONFIG" --sim --session-id "$SESSION_ID" --output-dir "$OUT_DIR")
[ -n "$DURATION" ] && LAUNCH_ARGS+=(--duration-s "$DURATION")
# Studio's bridge is a declared node in the launcher's graph ([studio] in the
# robot config): the launcher starts and supervises it, so sim.sh only asks
# for it and forwards the HTTP port override.
if [ "$WANT_STUDIO" = "1" ]; then
  LAUNCH_ARGS+=(--start-studio-bridge)
  [ "$HTTP_PORT_EXPLICIT" = "1" ] && LAUNCH_ARGS+=(--studio-http-port "$HTTP_PORT")
fi
# The physics sim gateway stands in for the controller unless --no-gateway
# connects to an existing loopback controller.
if [ "$WANT_GATEWAY" = "1" ]; then
  LAUNCH_ARGS+=(--start-sim-gateway --sim-gateway-arg --physics)
fi
# Bash 3.2 treats an empty array as unset under nounset; the + expansion
# preserves each forwarded argument without expanding an unset array.
[ -z "$STOP" ] || exit
./bazel-bin/talOS/launcher/launcher "${LAUNCH_ARGS[@]}" ${GATEWAY_ARGS[@]+"${GATEWAY_ARGS[@]}"} > "$LOG_DIR/launcher.log" 2>&1 &
LAUNCHER_PID=$!
track "$LAUNCHER_PID" "launcher"

GRAPH="$SESSION_DIR/graph.json"
for (( _i = 0; _i < 60; _i++ )); do
  [ -z "$STOP" ] || exit
  [ -f "$GRAPH" ] && break
  # A launcher that already exited (a refused graph, or another session in
  # this shared-memory namespace) said why in its log: show it now.
  is_alive "$LAUNCHER_PID" || break
  sleep 0.5 &
  SLEEP_PID=$!
  wait "$SLEEP_PID" 2>/dev/null
  [ -z "$STOP" ] || exit
  SLEEP_PID=""
done
if [ ! -f "$GRAPH" ]; then
  tail -25 "$LOG_DIR/launcher.log" >&2
  die "the launcher never wrote $GRAPH (its reason above)"
fi
say "  declared graph: $GRAPH"

# --- 3. Studio --------------------------------------------------------------
# Nothing to spawn: the launcher owns the bridge (see section 2). Wait for
# its HTTP endpoint, then offer the browser. A viewer that never comes up is
# a warning, not a fatal error: the launcher supervises the bridge and the
# robot session runs regardless (bridge log: $SESSION_DIR/studio_bridge.log).
if [ "$WANT_STUDIO" = "1" ]; then
  URL="http://localhost:${HTTP_PORT}"
  STUDIO_UP=0
  for (( _i = 0; _i < 60; _i++ )); do
    [ -z "$STOP" ] || exit
    if (echo > /dev/tcp/127.0.0.1/"$HTTP_PORT") 2>/dev/null; then
      STUDIO_UP=1
      break
    fi
    is_alive "$LAUNCHER_PID" || break
    sleep 1 &
    SLEEP_PID=$!
    wait "$SLEEP_PID" 2>/dev/null
    [ -z "$STOP" ] || exit
    SLEEP_PID=""
  done
  if [ "$STUDIO_UP" = "1" ]; then
    say "Studio on $URL"
  else
    say "Studio bridge not reachable on $URL yet; continuing without it"
  fi
  if [ "$WANT_OPEN" = "1" ] && [ "$STUDIO_UP" = "1" ]; then
    case "$(uname -s)" in
      Darwin) open "$URL" 2>/dev/null ;;
      Linux)  xdg-open "$URL" >/dev/null 2>&1 ;;
    esac
  fi
fi

say "running. Ctrl-C stops everything."
# Wait on the launcher: when the node graph exits (--duration-s, or a fault),
# the whole session is over and the EXIT trap tears down the rest. In sleeps of
# 0.5 s, not one wait on the launcher: bash 3.2 (macOS's /bin/bash) runs the
# trap of a SIGINT or SIGTERM that arrives just before a `wait` starts only
# when that wait returns, which for the launcher is the end of the session.
while [ -z "$STOP" ] && kill -0 "$LAUNCHER_PID" 2>/dev/null; do
  sleep 0.5 &
  SLEEP_PID=$!
  wait "$SLEEP_PID" 2>/dev/null
  [ -z "$STOP" ] || exit
  SLEEP_PID=""
done
[ -z "$STOP" ] || exit
# The launcher's exit status is this script's.
wait "$LAUNCHER_PID" 2>/dev/null
