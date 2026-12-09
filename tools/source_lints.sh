#!/usr/bin/env bash
#
# The source lints, which need no Bazel. CI's
# "Source lints (no Bazel)" job and tools/prepush.sh's source-lints step
# both run this script, so they cannot drift apart.
#
#   tools/source_lints.sh [--base <rev>]
#
# From the workspace that holds this script, whatever the working
# directory, it runs, in order:
#
#   test-time    tools/lint_test_time.py [--base <rev>]: no wall clock in
#                tests or node code, no test retries (docs/TESTING.md §6.1,
#                §8.1; exceptions in tools/lint_test_time_allowlist.txt); with
#                --base, tools/lint_test_time_frozen.txt adds no key and
#                raises no count since the merge base with <rev> (a base
#                without the file holds none)
#   testing-rules  tools/check_testing_rules.py: every perf
#                target carries host qualification (docs/TESTING.md §6.7),
#                every e2e/soak target preserves failure artifacts under
#                TEST_UNDECLARED_OUTPUTS_DIR (docs/TESTING.md §8.2), no
#                test computes a number from a process id or names a
#                shared path or namespace after one (§6.4), and every
#                sanitizer opt-out tag gives its reason (§8.5)
#   links        tools/check_links.py: every relative markdown link and
#                anchor resolves
#   todo-citations  tools/check_todo_citations.py [--base <rev>]: every
#                TODO.md entry a tracked file cites is an open entry there
#                (known citations in tools/todo_citations_baseline.txt); with
#                --base, the baseline adds no line since the merge base with
#                <rev> (a base without the list holds none), so it only
#                shrinks
#   trace        tools/trace.py --check [--base <rev>]: every SAFE,
#                CONTRACT and P0 requirement has a tagged test
#                (docs/TESTING.md §3, docs/DESIGN.md §6; known gaps in
#                tools/trace_waivers.txt, which may only shrink); with
#                --base, tools/trace_unattached.txt adds no line and raises
#                no count since the merge base with <rev>
#   node-matrix  tools/check_node_matrix.py --baseline
#                tools/check_node_matrix_baseline.txt: every node test has
#                its matrix cases (docs/TESTING.md §7; the baseline may only
#                shrink)
#   deps         tools/check_deps_listed.py: every bazel_dep in MODULE.bazel
#                carries a # rationale comment directly above it (REQ-DEV-34)
#   agent-defs   tools/check_agent_defs.py: .agents/agents/*.md and
#                .claude/agents/*.md keep identical role names, descriptions,
#                and prompt bodies (passes cleanly when both have 0 files)
#   gcp-cache-ip tools/check_gcp_cache_ip.py: .bazelrc's build:gcp remote cache
#                IP matches scripts/gcp-cicd.env.sh CACHE_IP
#   layers-src   tools/check_layers.py --source-only: no C++ node source
#                outside talOS/ bypasses the devices layer, and no robot
#                Python reaches past the public talos API (RULES.md 2,
#                REQ-SAFE-27, REQ-CONTRACT-15)
#   wire-byte-order  tools/check_wire_byte_order.py: the wire codecs
#                tools/wire_codecs.txt lists write multi-byte fields by
#                shifts, never as the host's object representation, and
#                every source using a wire byte helper is listed
#                (REQ-CONTRACT-03)
#   year-agnostic  tools/check_year_agnostic.py --check: no tracked file
#                outside its exemptions names a game, its elements or field,
#                or a robot repository (REQ-CONTRACT-48)
#   file-sizes   tools/check_file_sizes.py [--base <rev>]: shrink-only
#                thin-header (<= 400), production (<= 1,000), and test
#                (<= 1,500) file-size ratchet; baseline in
#                tools/check_file_sizes_baseline.txt only shrinks
#   commissioning  tools/check_commissioning.py --base <rev>: no commit
#                since the merge base with <rev> sets `commissioned = true`
#                or changes a CAN id in a robot or bench config (RULES.md 4)
#                unless it carries `Commissioned-By: <name>`; without
#                --base (no history to diff against) the line
#                `source-lints: commissioning not run (no --base)`, which
#                does not fail the run
#
# Each lint runs whatever the others find and prints its own output, then
# `source-lints: <lint> ok` or `source-lints: <lint> FAILED`.
#
# The lints run under $TALOS_PYTHON when it is set (an interpreter path:
# //tools:source_lints_test passes the Python Bazel gave it, so the test
# does not depend on the host's `python3`), else under `python3`.
#
# Exit: 0 every lint passed, 1 one failed, 2 a usage error or the workspace
# is unreachable.
set -uo pipefail

base=
if [ $# -gt 0 ]; then
  case "$1" in
    --base) [ $# -eq 2 ] && [ -n "$2" ] ||
              { echo "source-lints: --base needs one revision" >&2; exit 2; }
            base="$2" ;;
    *) echo "source-lints: unknown argument: $1" >&2; exit 2 ;;
  esac
fi

cd "$(dirname "${BASH_SOURCE[0]}")/.." ||
  { echo "source-lints: cannot enter the workspace" >&2; exit 2; }

python="${TALOS_PYTHON:-python3}"
failed=0
lint() {  # lint NAME COMMAND...
  local name="$1"
  shift
  if "$@"; then
    echo "source-lints: $name ok"
  else
    echo "source-lints: $name FAILED ($*)"
    failed=1
  fi
}

lint test-time "$python" tools/lint_test_time.py ${base:+--base "$base"}
lint testing-rules "$python" tools/check_testing_rules.py
lint links "$python" tools/check_links.py
lint todo-citations "$python" tools/check_todo_citations.py ${base:+--base "$base"}
lint trace "$python" tools/trace.py --check ${base:+--base "$base"}
lint node-matrix "$python" tools/check_node_matrix.py \
  --baseline tools/check_node_matrix_baseline.txt
lint deps "$python" tools/check_deps_listed.py
lint agent-defs "$python" tools/check_agent_defs.py
lint gcp-cache-ip "$python" tools/check_gcp_cache_ip.py
lint layers-src "$python" tools/check_layers.py --source-only
lint wire-byte-order "$python" tools/check_wire_byte_order.py
lint year-agnostic "$python" tools/check_year_agnostic.py --check
lint file-sizes "$python" tools/check_file_sizes.py ${base:+--base "$base"}
if [ -n "$base" ]; then
  lint commissioning "$python" tools/check_commissioning.py --base "$base"
else
  echo "source-lints: commissioning not run (no --base)"
fi
exit "$failed"
