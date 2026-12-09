"""Shrink-only thin-header and monolith file-size ratchet for tracked sources.

    python3 tools/check_file_sizes.py [--base REV] [--root DIR]
                                      [--baseline PATH] [--update-baseline]

Caps (C++ headers always use the thin-header cap, even in test directories):
  header (.h, .hpp)                                 <= 400 lines
  prod   (.cc, .cpp, .py, .ts, .tsx)                <= 1,000 lines
  test   (*_test.*, *.test.*, *.spec.*, test.*,
          **/tests/**, **/test/**, **/__tests__/**) <= 1,500 lines

Excluded: third_party/, vendor/, vendordeps/, node_modules/,
studio/src/generated/, *_generated.*, *.generated.*, symlinks, binary files,
and non-source/data files. Baseline (`<relpath> <max_lines>`, sorted) may only
shrink; `--base REV` checks against `git merge-base REV HEAD` (when the
baseline file did not yet exist there, only files already oversized at the
merge base may be baselined, at most at their line count there). Exit: 0/1/2.
"""

import os
import subprocess
import sys

HEADER_MAX_LINES = 400
PROD_MAX_LINES = 1000
TEST_MAX_LINES = 1500
DEFAULT_BASELINE_RELPATH = "tools/check_file_sizes_baseline.txt"

HEADER_EXTENSIONS = frozenset({".h", ".hpp"})
SOURCE_EXTENSIONS = frozenset({".cc", ".cpp", ".py", ".ts", ".tsx"})
EXCLUDED_DIR_PARTS = frozenset({"third_party", "vendor", "vendordeps", "node_modules"})
EXCLUDED_PREFIXES = ("studio/src/generated/",)
GENERATED_STEM_SUFFIXES = ("_generated", ".generated")
TEST_DIR_PARTS = frozenset({"test", "tests", "__tests__"})
TEST_STEM_SUFFIXES = ("_test", ".test", ".spec")

EXIT_OK = 0
EXIT_FINDINGS = 1
EXIT_CANNOT_CHECK = 2

BASELINE_HEADER = (
    "# Shrink-only file-size baseline (`<relpath> <max_lines>`, sorted).\n"
    "# Caps: C++ headers (.h/.hpp) <= 400, production sources <= 1000, tests <= 1500.\n"
    "# Entries may only shrink or be removed; run\n"
    "# `python3 tools/check_file_sizes.py --update-baseline` after shrinking a file.\n"
)
USAGE = (
    "usage: check_file_sizes.py [--base REV] [--root DIR] "
    "[--baseline PATH] [--update-baseline]"
)


class CannotCheck(Exception):
    """Raised when the tool cannot safely verify the tree (exit 2)."""


def classify_path(relpath):
    """Returns `(category, max_lines)` for a tracked POSIX path, or None."""
    parts = relpath.split("/")
    if any(p in EXCLUDED_DIR_PARTS for p in parts[:-1]) or relpath.startswith(EXCLUDED_PREFIXES):
        return None
    stem, ext = os.path.splitext(parts[-1])
    if stem.endswith(GENERATED_STEM_SUFFIXES):
        return None
    if ext in HEADER_EXTENSIONS:
        return ("header", HEADER_MAX_LINES)
    if ext not in SOURCE_EXTENSIONS:
        return None
    if (any(p in TEST_DIR_PARTS for p in parts[:-1]) or stem == "test" or
            stem.endswith(TEST_STEM_SUFFIXES)):
        return ("test", TEST_MAX_LINES)
    return ("prod", PROD_MAX_LINES)


def count_lines(data):
    """Line count of raw file bytes, or None for binary content (NUL byte)."""
    return None if b"\0" in data else len(data.splitlines())


def parse_baseline(text, label=DEFAULT_BASELINE_RELPATH):
    """Parses `<relpath> <max_lines>` into `{path: (max_lines, lineno)}`."""
    entries = {}
    for lineno, raw in enumerate(text.removeprefix("\ufeff").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.rsplit(None, 1)
        if len(parts) != 2 or not parts[1].isdigit() or int(parts[1]) < 1:
            raise CannotCheck(f"{label}:{lineno}: expected `<relpath> <max_lines>`: {line}")
        path, limit = parts[0], int(parts[1])
        if path in entries:
            raise CannotCheck(f"{label}:{lineno}: duplicate entry for `{path}`")
        entries[path] = (limit, lineno)
    return entries


def format_baseline(oversized):
    """Renders sorted `{path: line_count}` entries as baseline file text."""
    return BASELINE_HEADER + "".join(f"{p} {oversized[p]}\n" for p in sorted(oversized))


def baseline_growth(current, base_caps, renames=None,
                    label=DEFAULT_BASELINE_RELPATH, base_had_file=True):
    """Findings for baseline entries added or raised relative to `base_caps`."""
    renames, problems = renames or {}, []
    for path, (limit, lineno) in sorted(current.items(), key=lambda kv: kv[1][1]):
        if path in base_caps:
            if limit > base_caps[path]:
                problems.append(
                    f"{label}:{lineno}: `{path}` cap {limit} exceeds {base_caps[path]} "
                    f"at the base; the baseline only shrinks")
            continue
        old = renames.get(path)
        if old is not None and old in base_caps and old not in current:
            if limit > base_caps[old]:
                problems.append(
                    f"{label}:{lineno}: `{path}` (renamed from `{old}`) cap {limit} "
                    f"exceeds {base_caps[old]} at the base; the baseline only shrinks")
            continue
        reason = "not in the baseline at the base" if base_had_file else "not oversized at the base"
        problems.append(f"{label}:{lineno}: `{path} {limit}` is {reason}; the baseline only shrinks")
    return problems


def git(root, *args, stdin_bytes=None, binary=False):
    proc = subprocess.run(["git", *args], cwd=root, input=stdin_bytes, capture_output=True)
    if proc.returncode:
        raise CannotCheck(f"git {' '.join(args)}: {proc.stderr.decode('utf-8', errors='replace').strip()}")
    return proc.stdout if binary else proc.stdout.decode("utf-8", errors="replace")


def tracked_files(root):
    return [path for path in git(root, "ls-files", "-z").split("\0") if path]


def make_reader(root):
    """Returns a bytes reader for tracked files under `root`."""
    def read_bytes(relpath):
        full = os.path.join(root, relpath)
        if os.path.islink(full) or os.path.isdir(full):
            return None
        try:
            with open(full, "rb") as handle:
                return handle.read()
        except FileNotFoundError:
            return None
        except OSError as error:
            raise CannotCheck(f"{relpath}: {error}") from error
    return read_bytes


def _read_git_blob_line_counts(toplevel, rev, relpaths):
    """Returns `{git_relpath: line_count}` for regular non-binary blobs at `rev`."""
    if not relpaths:
        return {}
    oid_to_paths = {}
    for rec in git(toplevel, "ls-tree", "-z", rev, "--", *sorted(set(relpaths))).split("\0"):
        if not rec:
            continue
        meta, _, path = rec.partition("\t")
        parts = meta.split()
        if len(parts) == 3 and parts[1] == "blob" and parts[0] != "120000":
            oid_to_paths.setdefault(parts[2], []).append(path)
    if not oid_to_paths:
        return {}
    oids = sorted(oid_to_paths)
    buf = git(toplevel, "cat-file", "--batch",
              stdin_bytes=("\n".join(oids) + "\n").encode("utf-8"), binary=True)
    pos, counts = 0, {}
    for oid in oids:
        nl = buf.find(b"\n", pos)
        if nl < 0:
            raise CannotCheck(f"truncated git cat-file output for {oid}")
        hdr = buf[pos:nl].decode("utf-8", errors="replace").split()
        pos = nl + 1
        if len(hdr) < 3 or hdr[1] != "blob":
            continue
        size = int(hdr[2])
        lines = count_lines(buf[pos:pos + size])
        pos += size + 1  # Trailing LF emitted after each blob payload.
        if lines is not None:
            for path in oid_to_paths[oid]:
                counts[path] = lines
    return counts


def _strip_prefix(path, prefix):
    if not prefix:
        return path
    return path[len(prefix) + 1:] if path.startswith(prefix + "/") else None


def base_state_from_git(root, baseline_full, base_rev, current_baseline):
    """Loads `(base_caps, renames, base_had_file)` at `merge-base(base_rev, HEAD)`."""
    toplevel = os.path.realpath(git(root, "rev-parse", "--show-toplevel").strip())
    rel_root = os.path.relpath(os.path.realpath(root), toplevel).replace(os.sep, "/")
    prefix = "" if rel_root == "." else rel_root
    if prefix.startswith(".."):
        raise CannotCheck(f"--root is outside git worktree: {root}")
    baseline_norm = os.path.join(
        os.path.realpath(os.path.dirname(baseline_full)), os.path.basename(baseline_full))
    rel_baseline = os.path.relpath(baseline_norm, toplevel).replace(os.sep, "/")
    if rel_baseline.startswith(".."):
        raise CannotCheck(
            f"--base {base_rev}: baseline `{baseline_full}` is outside git repo `{toplevel}`")

    rev = git(toplevel, "merge-base", base_rev, "HEAD").strip()
    fields = git(toplevel, "diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, idx = {}, 0
    while idx < len(fields) and fields[idx]:
        if fields[idx][:1] in ("R", "C"):
            if fields[idx][0] == "R":
                old_p = _strip_prefix(fields[idx + 1], prefix)
                new_p = _strip_prefix(fields[idx + 2], prefix)
                if old_p is not None and new_p is not None:
                    renames[new_p] = old_p
            idx += 3
        else:
            idx += 2

    ls = git(toplevel, "ls-tree", rev, "--", rel_baseline).strip()
    if ls:
        parts = ls.split(None, 3)
        if len(parts) < 3 or parts[1] != "blob" or parts[0] == "120000":
            raise CannotCheck(f"--base {base_rev}: {rel_baseline} at {rev} is not a regular file")
        parsed = parse_baseline(
            git(toplevel, "show", f"{rev}:{rel_baseline}"), label=f"{rev}:{rel_baseline}")
        return ({p: lim for p, (lim, _) in parsed.items()}, renames, True)

    # Baseline absent at `rev`: permit only files already oversized at `rev` (<= their size there).
    cands = set(current_baseline) | {renames[p] for p in current_baseline if p in renames}
    git_paths = [f"{prefix}/{p}" if prefix else p for p in cands]
    base_caps = {}
    for git_path, lines in _read_git_blob_line_counts(toplevel, rev, git_paths).items():
        rel = _strip_prefix(git_path, prefix)
        info = classify_path(rel) if rel is not None else None
        if info is not None and lines > info[1]:
            base_caps[rel] = lines
    return (base_caps, renames, False)


def scan_oversized(files, read_bytes):
    """Scans tracked files; returns `(scanned, oversized)` dicts."""
    scanned, oversized = {}, {}
    for path in sorted(files):
        info = classify_path(path)
        if info is None:
            continue
        data = read_bytes(path)
        lines = None if data is None else count_lines(data)
        if lines is None:
            continue
        scanned[path] = (lines, info[0], info[1])
        if lines > info[1]:
            oversized[path] = lines
    return scanned, oversized


def _category_summary(paths, scanned):
    cats = {"header": 0, "prod": 0, "test": 0}
    for path in paths:
        cats[scanned[path][1]] += 1
    return f"{cats['header']} header, {cats['prod']} prod, {cats['test']} test"


def check(files, read_bytes, baseline_text, baseline_label=DEFAULT_BASELINE_RELPATH,
          out=sys.stdout, base_state=None):
    """Checks all tracked source files against caps and shrink-only baseline."""
    baseline = parse_baseline(baseline_text, label=baseline_label)
    scanned, _ = scan_oversized(files, read_bytes)
    messages = []

    for path, (limit, lineno) in sorted(baseline.items(), key=lambda kv: kv[1][1]):
        if path not in scanned:
            messages.append(
                f"{baseline_label}:{lineno}: `{path}` is not a tracked source file; "
                f"remove stale baseline entry")
            continue
        lines, category, cap = scanned[path]
        if lines <= cap:
            messages.append(
                f"{baseline_label}:{lineno}: `{path}` is now {lines} lines "
                f"(<= {cap} {category} cap); remove stale baseline entry")
        elif lines > limit:
            messages.append(
                f"{path}: {lines} lines exceeds baseline {limit} "
                f"({category} cap {cap}); oversized files may not grow")
        elif lines < limit:
            messages.append(
                f"{baseline_label}:{lineno}: `{path}` shrank to {lines} lines "
                f"(baseline {limit}); lower to {lines} or run `--update-baseline`")

    for path, (lines, category, cap) in scanned.items():
        if path in baseline or lines <= cap:
            continue
        hint = ("move definitions out-of-line to .cc or split"
                if category == "header" else "split into cohesive modules")
        messages.append(f"{path}: {lines} lines exceeds {category} limit of {cap} lines ({hint})")

    if base_state is not None:
        base_caps, renames, base_had_file = base_state
        messages.extend(baseline_growth(
            baseline, base_caps, renames=renames, label=baseline_label,
            base_had_file=base_had_file))

    for msg in messages:
        print(msg, file=out)
    if messages:
        print(f"file-sizes: {len(messages)} finding(s)", file=out)
    else:
        note = "baseline held to base" if base_state is not None else "no --base"
        print(f"file-sizes: ok ({len(scanned)} files; {len(baseline)} baselined: "
              f"{_category_summary(baseline, scanned)}; {note})", file=out)
    return len(messages)


def _parse_args(argv):
    opts, update, idx = {"--base": None, "--root": None, "--baseline": None}, False, 0
    while idx < len(argv):
        flag = argv[idx]
        if flag == "--update-baseline":
            update, idx = True, idx + 1
        elif flag in opts:
            if idx + 1 >= len(argv) or not argv[idx + 1]:
                raise CannotCheck(USAGE)
            opts[flag], idx = argv[idx + 1], idx + 2
        else:
            raise CannotCheck(f"unknown argument: {flag}\n{USAGE}")
    if update and opts["--base"] is not None:
        raise CannotCheck("--update-baseline cannot be combined with --base")
    return opts["--base"], opts["--root"], opts["--baseline"], update


def main(argv=None):
    try:
        base, root_arg, baseline_arg, update = _parse_args(
            list(sys.argv[1:] if argv is None else argv))
        workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
        working = os.environ.get("BUILD_WORKING_DIRECTORY") or None
        if root_arg is None:
            root = git(workspace or os.getcwd(), "rev-parse", "--show-toplevel").strip()
        else:
            root = (root_arg if os.path.isabs(root_arg)
                    else os.path.join(working or os.getcwd(), root_arg))
            if not os.path.isdir(root):
                raise CannotCheck(f"--root is not a directory: {root}")

        baseline_label = baseline_arg or DEFAULT_BASELINE_RELPATH
        baseline_full = (baseline_label if os.path.isabs(baseline_label)
                         else os.path.join(root, baseline_label))
        if os.path.islink(baseline_full):
            raise CannotCheck(f"refusing symlinked baseline: {baseline_full}")

        files, reader = tracked_files(root), make_reader(root)
        if update:
            scanned, oversized = scan_oversized(files, reader)
            try:
                if os.path.dirname(baseline_full):
                    os.makedirs(os.path.dirname(baseline_full), exist_ok=True)
                with open(baseline_full, "w", encoding="utf-8") as handle:
                    handle.write(format_baseline(oversized))
            except OSError as error:
                raise CannotCheck(f"cannot write {baseline_full}: {error}") from error
            print(f"file-sizes: wrote {len(oversized)} entries to {baseline_label} "
                  f"({_category_summary(oversized, scanned)})")
            return EXIT_OK

        if os.path.exists(baseline_full):
            try:
                with open(baseline_full, "r", encoding="utf-8") as handle:
                    baseline_text = handle.read()
            except OSError as error:
                raise CannotCheck(f"cannot read {baseline_full}: {error}") from error
        elif baseline_arg is not None:
            raise CannotCheck(f"baseline not found: {baseline_full}")
        else:
            baseline_text = ""

        current = parse_baseline(baseline_text, label=baseline_label)
        base_state = (base_state_from_git(root, baseline_full, base, current)
                      if base is not None else None)
        findings = check(files, reader, baseline_text,
                         baseline_label=baseline_label, base_state=base_state)
        return EXIT_FINDINGS if findings else EXIT_OK
    except CannotCheck as error:
        print(f"check_file_sizes: {error}", file=sys.stderr)
        return EXIT_CANNOT_CHECK


if __name__ == "__main__":
    sys.exit(main())
