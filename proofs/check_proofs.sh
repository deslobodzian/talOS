#!/usr/bin/env bash
#
# Verifies Lean 4 formal proofs under proofs/ (completely outside Bazel):
#   1. Builds all default Lake targets (`lake build`).
#   2. Rejects any `sorry`, `sorryAx`, `admit`, `axiom`, `native_decide`,
#      `@[implemented_by`, or `unsafe` token in non-comment, non-string Lean
#      code across proofs/**/*.lean.
#   3. Verifies every cited `REQ-<AREA>-<NUM>` tag in proofs/**/*.lean exists
#      in docs/REQUIREMENTS.md's Catalogue table.
#   4. Audits `#print axioms` via `lake env lean` on every exported safety
#      theorem in `TalosProofs`, rejecting any axiom outside
#      `{propext, Classical.choice, Quot.sound}`.
#   5. Runs differential C++20-vs-Lean conformance (`proofs/diff_check.py`)
#      when present, unless `--skip-diff` is passed.
#
# Usage:
#   bash proofs/check_proofs.sh [--skip-diff]
#
set -euo pipefail

skip_diff=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-diff)
      skip_diff=1
      shift
      ;;
    -h|--help)
      echo "Usage: bash proofs/check_proofs.sh [--skip-diff]"
      exit 0
      ;;
    *)
      echo "check_proofs: unknown argument: $1" >&2
      echo "Usage: bash proofs/check_proofs.sh [--skip-diff]" >&2
      exit 2
      ;;
  esac
done

PROOFS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${PROOFS_DIR}/.." && pwd)"

if [[ -d "${HOME:-}/.elan/bin" ]]; then
  export PATH="${HOME}/.elan/bin:${PATH}"
fi

if ! command -v lake >/dev/null 2>&1 || ! command -v lean >/dev/null 2>&1; then
  cat >&2 <<'EOF'
check_proofs: Lean 4 toolchain (`lake` / `lean`) not found on PATH.
Install elan (Lean version manager) and re-run:
  curl https://elan.lean-lang.org/elan-init.sh -sSf | sh -s -- -y --default-toolchain none
  export PATH="$HOME/.elan/bin:$PATH"
Lake will automatically fetch the pinned toolchain from proofs/lean-toolchain.
EOF
  exit 1
fi

if ! command -v python3 >/dev/null 2>&1; then
  echo "check_proofs: python3 not found on PATH." >&2
  exit 1
fi

echo "==> Lean 4 toolchain: $(lean --version)"
echo "==> Running lake build in proofs/"
(
  cd "${PROOFS_DIR}"
  lake build
)

echo "==> Scanning proofs/**/*.lean for forbidden tokens and REQ-* citations"
python3 - "${PROOFS_DIR}" "${REPO_ROOT}" <<'PY'
import os
import re
import sys

proofs_dir = sys.argv[1]
repo_root = sys.argv[2]
req_path = os.path.join(repo_root, "docs", "REQUIREMENTS.md")

REQ_RE = re.compile(r"\bREQ-[A-Z]+-[0-9]+\b")
FORBIDDEN_RE = re.compile(
    r"(?<!\.)\b(sorry|sorryAx|admit|axiom|native_decide|unsafe)\b"
)
IMPLEMENTED_BY_RE = re.compile(r"@\s*\[[^\]]*\bimplemented_by\b")
CELL_BOUNDARY = re.compile(r"(?<!\\)\|")
OPEN_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})(.*)$")
CLOSE_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})[ \t]*$")


def load_defined_requirements(path):
    """Parse defined REQ-* IDs from docs/REQUIREMENTS.md's ## Catalogue table."""
    if not os.path.isfile(path):
        print(f"check_proofs: missing requirement catalogue: {path}", file=sys.stderr)
        sys.exit(1)
    with open(path, encoding="utf-8") as f:
        text = f.read()

    defined = set()
    section = None
    fence_char, fence_len = None, 0
    for line in text.splitlines():
        if fence_char is not None:
            close = CLOSE_FENCE.match(line)
            if close and close.group(1)[0] == fence_char and len(close.group(1)) >= fence_len:
                fence_char, fence_len = None, 0
            continue
        open_m = OPEN_FENCE.match(line)
        if open_m:
            marker, info = open_m.group(1), open_m.group(2)
            if not (marker[0] == "`" and "`" in info):
                fence_char, fence_len = marker[0], len(marker)
                continue
        if line.startswith("## "):
            section = line[3:].strip()
            continue
        if section != "Catalogue" or not line.startswith("|"):
            continue
        cells = [cell.strip() for cell in CELL_BOUNDARY.split(line.strip())]
        if len(cells) > 1 and not cells[0]:
            cells = cells[1:]
        if len(cells) > 1 and not cells[-1]:
            cells = cells[:-1]
        if len(cells) >= 3 and REQ_RE.fullmatch(cells[0]):
            defined.add(cells[0])

    if not defined:
        print(f"check_proofs: no Catalogue requirements parsed from {path}", file=sys.stderr)
        sys.exit(1)
    return defined


def strip_lean_comments_and_strings(text):
    """Replace Lean comments (-- and nested /- ... -/) and string literals with spaces.

    Newlines are preserved so line numbers in findings match the source file.
    """
    out = []
    n = len(text)
    i = 0
    block_depth = 0
    in_line_comment = False
    in_string = False

    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""

        if in_line_comment:
            if ch == "\n":
                in_line_comment = False
                out.append("\n")
            else:
                out.append(" ")
            i += 1
            continue

        if block_depth > 0:
            if ch == "/" and nxt == "-":
                block_depth += 1
                out.append("  ")
                i += 2
                continue
            if ch == "-" and nxt == "/":
                block_depth -= 1
                out.append("  ")
                i += 2
                continue
            out.append("\n" if ch == "\n" else " ")
            i += 1
            continue

        if in_string:
            if ch == "\\" and i + 1 < n:
                out.append(" ")
                out.append("\n" if nxt == "\n" else " ")
                i += 2
                continue
            if ch == '"':
                in_string = False
                out.append(" ")
                i += 1
                continue
            out.append("\n" if ch == "\n" else " ")
            i += 1
            continue

        # Normal code state.
        if ch == "-" and nxt == "-":
            in_line_comment = True
            out.append("  ")
            i += 2
            continue
        if ch == "/" and nxt == "-":
            block_depth = 1
            out.append("  ")
            i += 2
            continue
        # Handle char literal containing a double quote ('"') without starting a string.
        if ch == "'" and i + 2 < n and text[i + 1] == '"' and text[i + 2] == "'":
            out.append("   ")
            i += 3
            continue
        if ch == '"':
            in_string = True
            out.append(" ")
            i += 1
            continue

        out.append(ch)
        i += 1

    return "".join(out)


def find_lean_files(root):
    lean_files = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(
            d for d in dirnames if d != ".lake" and not d.startswith(".")
        )
        for name in sorted(filenames):
            if name.endswith(".lean"):
                lean_files.append(os.path.join(dirpath, name))
    return lean_files


defined_reqs = load_defined_requirements(req_path)
lean_files = find_lean_files(proofs_dir)
if not lean_files:
    print(f"check_proofs: no .lean files found under {proofs_dir}", file=sys.stderr)
    sys.exit(1)

findings = []
cited_reqs = set()

for full_path in lean_files:
    rel_path = os.path.relpath(full_path, repo_root).replace(os.sep, "/")
    with open(full_path, encoding="utf-8") as f:
        raw = f.read()

    stripped = strip_lean_comments_and_strings(raw)
    for lineno, line in enumerate(stripped.splitlines(), 1):
        for match in FORBIDDEN_RE.finditer(line):
            findings.append(
                f"{rel_path}:{lineno}: forbidden Lean token `{match.group(1)}` in proof code"
            )
        if IMPLEMENTED_BY_RE.search(line):
            findings.append(
                f"{rel_path}:{lineno}: forbidden Lean attribute `@[implemented_by]` in proof code"
            )

    for lineno, line in enumerate(raw.splitlines(), 1):
        for match in REQ_RE.finditer(line):
            req_id = match.group(0)
            cited_reqs.add(req_id)
            if req_id not in defined_reqs:
                findings.append(
                    f"{rel_path}:{lineno}: unknown requirement `{req_id}` "
                    "(not defined in docs/REQUIREMENTS.md)"
                )

if findings:
    for msg in findings:
        print(msg, file=sys.stderr)
    print(f"check_proofs: FAILED ({len(findings)} finding(s))", file=sys.stderr)
    sys.exit(1)

print(
    f"check_proofs: static scan ok ({len(lean_files)} Lean file(s), "
    f"0 forbidden tokens, {len(cited_reqs)} requirement ID(s) verified)"
)
PY

echo "==> Verifying exported theorem axioms via lake env lean (#print axioms)"
python3 - "${PROOFS_DIR}" <<'PY'
import os
import re
import subprocess
import sys
import tempfile

proofs_dir = sys.argv[1]
talos_proofs_dir = os.path.join(proofs_dir, "TalosProofs")
ALLOWED_AXIOMS = {"propext", "Classical.choice", "Quot.sound"}

# Reuse comment/string stripping logic so comments never confuse theorem scan.
def strip_lean(text):
    out = []
    n = len(text)
    i = 0
    block_depth = 0
    in_line = False
    in_str = False
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if in_line:
            if ch == "\n":
                in_line = False
                out.append("\n")
            else:
                out.append(" ")
            i += 1
            continue
        if block_depth > 0:
            if ch == "/" and nxt == "-":
                block_depth += 1
                out.append("  ")
                i += 2
                continue
            if ch == "-" and nxt == "/":
                block_depth -= 1
                out.append("  ")
                i += 2
                continue
            out.append("\n" if ch == "\n" else " ")
            i += 1
            continue
        if in_str:
            if ch == "\\" and i + 1 < n:
                out.append(" ")
                out.append("\n" if nxt == "\n" else " ")
                i += 2
                continue
            if ch == '"':
                in_str = False
                out.append(" ")
                i += 1
                continue
            out.append("\n" if ch == "\n" else " ")
            i += 1
            continue
        if ch == "-" and nxt == "-":
            in_line = True
            out.append("  ")
            i += 2
            continue
        if ch == "/" and nxt == "-":
            block_depth = 1
            out.append("  ")
            i += 2
            continue
        if ch == "'" and i + 2 < n and text[i + 1] == '"' and text[i + 2] == "'":
            out.append("   ")
            i += 3
            continue
        if ch == '"':
            in_str = True
            out.append(" ")
            i += 1
            continue
        out.append(ch)
        i += 1
    return "".join(out)

theorems = []
for dirpath, dirnames, filenames in os.walk(talos_proofs_dir):
    dirnames[:] = sorted(d for d in dirnames if not d.startswith("."))
    for name in sorted(filenames):
        if not name.endswith(".lean"):
            continue
        path = os.path.join(dirpath, name)
        with open(path, encoding="utf-8") as f:
            stripped = strip_lean(f.read())
        ns_stack = []
        for line in stripped.splitlines():
            ns_m = re.match(r"^\s*namespace\s+([A-Za-z0-9_.]+)\s*$", line)
            if ns_m:
                ns_stack.append(ns_m.group(1))
                continue
            end_m = re.match(r"^\s*end(?:\s+([A-Za-z0-9_.]+))?\s*$", line)
            if end_m and ns_stack:
                if end_m.group(1) is None or end_m.group(1) == ns_stack[-1]:
                    ns_stack.pop()
                continue
            thm_m = re.match(r"^\s*(?:@\[[^\]]*\]\s*)*theorem\s+([A-Za-z0-9_'.]+)", line)
            if thm_m:
                full_name = ".".join([*ns_stack, thm_m.group(1)])
                theorems.append(full_name)

if not theorems:
    print("check_proofs: no theorems discovered for #print axioms audit", file=sys.stderr)
    sys.exit(1)

snippet = "import TalosProofs\n\n" + "\n".join(f"#print axioms {t}" for t in theorems) + "\n"
with tempfile.NamedTemporaryFile(
    mode="w", suffix=".lean", dir=proofs_dir, prefix=".axiom_audit_", delete=False, encoding="utf-8"
) as tmp:
    tmp.write(snippet)
    tmp_path = tmp.name

try:
    proc = subprocess.run(
        ["lake", "env", "lean", tmp_path],
        cwd=proofs_dir,
        text=True,
        capture_output=True,
    )
finally:
    try:
        os.unlink(tmp_path)
    except OSError:
        pass

if proc.returncode != 0:
    print(proc.stdout, file=sys.stderr)
    print(proc.stderr, file=sys.stderr)
    print("check_proofs: `lake env lean` axiom audit failed", file=sys.stderr)
    sys.exit(proc.returncode)

combined = proc.stdout + "\n" + proc.stderr
parsed = {}
for m in re.finditer(
    r"'([^']+)'\s+(does not depend on any axioms|depends on axioms:\s*\[([^\]]+)\])",
    combined,
):
    thm_name = m.group(1)
    if m.group(2).startswith("does not depend"):
        parsed[thm_name] = []
    else:
        axioms = [a.strip() for a in m.group(3).split(",") if a.strip()]
        parsed[thm_name] = axioms

missing = [t for t in theorems if t not in parsed]
if missing:
    print(f"check_proofs: missing #print axioms output for: {missing}", file=sys.stderr)
    print(combined, file=sys.stderr)
    sys.exit(1)

bad = []
for t in theorems:
    extra = [ax for ax in parsed[t] if ax not in ALLOWED_AXIOMS]
    if extra:
        bad.append((t, extra))

if bad:
    for t, extra in bad:
        print(f"check_proofs: theorem `{t}` uses disallowed axiom(s): {extra}", file=sys.stderr)
    sys.exit(1)

print(f"check_proofs: axiom audit ok ({len(theorems)} theorem(s), only standard axioms)")
PY

if [[ "${skip_diff}" -eq 1 ]]; then
  echo "==> Skipping differential conformance check (--skip-diff)"
elif [[ -f "${PROOFS_DIR}/diff_check.py" ]]; then
  echo "==> Running differential C++20 conformance check (proofs/diff_check.py)"
  python3 "${PROOFS_DIR}/diff_check.py"
else
  echo "==> proofs/diff_check.py not present; skipping differential check"
fi

echo "==> All proof checks passed"
