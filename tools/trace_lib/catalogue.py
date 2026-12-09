"""Requirement catalogue, tier policy, scope, citations, waivers, and baselines.

Leaf module of `tools/trace_lib` (standard library only): parses
`docs/REQUIREMENTS.md`, `TODO.md`, `docs/BENCH.md`, `docs/BRINGUP.md`,
`tools/trace_waivers.txt`, and `tools/trace_unattached.txt`, enforces
shrink-only merge-base ratchets, and validates framework catalogues.
"""

import datetime
import os
import re
import subprocess

REQUIREMENTS = "docs/REQUIREMENTS.md"
TODO = "TODO.md"
BENCH = "docs/BENCH.md"
BRINGUP = "docs/BRINGUP.md"
WAIVERS = "tools/trace_waivers.txt"
UNATTACHED = "tools/trace_unattached.txt"

REQ_ID = re.compile(r"\bREQ-[A-Z]+-\d+\b")
TAG_LINE = re.compile(r"^\s*(?:(?://+|#)\s*)?REQ-[A-Z]+-\d+\b")
TEST_SOURCE = re.compile(r"(^|/)(\w+_test\.(cc|cpp|py|ts|tsx)|test_\w*\.py|"
                         r"test\.cc|[\w.-]+\.test\.(ts|tsx))$")
TODO_ITEM = re.compile(r"^- \[ \] \*\*([A-Z][A-Z0-9]*-\d+)\b")
TODO_ID = re.compile(r"(?<![\w-])([A-Z][A-Z0-9]*-\d+)\b")
DATE = re.compile(r"\b(\d{4}-\d{2}-\d{2})\b")
QUARANTINE_DAYS = 14

# Bazel lane -> numeric rank (docs/TESTING.md §9). Lower rank is cheaper.
# `fast` covers unit, component, contract and bounded fuzz; `heavy` covers
# CPU-bound deterministic component/contract tests; `soak`/`manual` and
# `unknown` (a test source wired to no test rule) never satisfy a runnable
# cheapest tier.
LANE_RANK = {
    "fast": 0,
    "heavy": 1,
    "integration": 2,
    "e2e": 3,
    "perf": 4,
    "soak": 5,
}
UNKNOWN_LANE_RANK = 99

# Cheapest-tier token (from docs/REQUIREMENTS.md's "Cheapest tier" column)
# -> (canonical tier name, maximum allowed lane rank, max lane display name).
RUNNABLE_TIERS = {
    "unit": ("unit", 0, "fast"),
    "component": ("component", 1, "heavy"),
    "contract": ("contract", 1, "heavy"),
    "fuzz": ("fuzz/property", 1, "heavy"),
    "property": ("fuzz/property", 1, "heavy"),
    "integration": ("integration", 2, "integration"),
    "e2e": ("e2e", 3, "e2e"),
}

# Explicit non-runnable tier tokens allowed in docs/REQUIREMENTS.md's
# "Cheapest tier" column (outside parenthetical notes). Any other word fails
# closed so typos such as `unt` or `integraton` cannot silently skip tier
# enforcement.
NON_RUNNABLE_TIERS = frozenset({
    "bench",
    "bringup",
    "build",
    "hardware",
    "manual",
    "perf",
    "review",
    "robot",
    "soak",
})


class Requirement:

    def __init__(self, req_id, priority, cells):
        self.id = req_id
        self.priority = priority
        self.area = req_id.split("-")[1]
        self.tier = cells[-1]
        self.row = " | ".join(cells)

    def must_verify(self):
        return self.area in ("SAFE", "CONTRACT") or self.priority == "P0"


# A cell boundary: a pipe Markdown does not escape (`\|` is a pipe in a cell).
CELL_BOUNDARY = re.compile(r"(?<!\\)\|")


def split_row(line):
    """A table row's cells; the outer pipes are optional, as in Markdown."""
    cells = [cell.strip() for cell in CELL_BOUNDARY.split(line.strip())]
    if len(cells) > 1 and not cells[0]:
        cells = cells[1:]
    if len(cells) > 1 and not cells[-1]:
        cells = cells[:-1]
    return cells


OPEN_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})(.*)$")
CLOSE_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})[ \t]*$")


def parse_requirements(text):
    """({id: Requirement}, [package scope entries], [(line_no, req_id)])."""
    catalogue, scope, duplicates, section = {}, [], [], None
    fence_char, fence_len = None, 0
    for number, line in enumerate(text.splitlines(), 1):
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
        if not line.startswith("|"):
            continue
        cells = split_row(line)
        if section == "Catalogue" and len(cells) >= 3 and REQ_ID.fullmatch(cells[0]):
            req_id = cells[0]
            if req_id in catalogue:
                duplicates.append((number, req_id))
            else:
                catalogue[req_id] = Requirement(req_id, cells[2], cells)
        elif (section == "Package scope" and len(cells) >= 2 and
              cells[0] not in ("Package", "---")):
            # A parenthesis qualifies the entry before it; it names no
            # package of its own.
            package_cell = re.sub(r"\([^)]*\)", "", cells[0])
            for token in re.findall(r"`([^`]+)`", package_cell):
                scope.extend(expand_braces(token))
    return catalogue, scope, duplicates


def expand_braces(token):
    match = re.search(r"\{([^}]*)\}", token)
    if not match:
        return [token.rstrip("/")]
    head, tail = token[:match.start()], token[match.end():]
    return [path for part in match.group(1).split(",")
            for path in expand_braces(head + part.strip() + tail)]


def open_todo_items(text):
    """{ID: the item's text} for every open TODO.md item."""
    items, current = {}, None
    for line in text.splitlines():
        match = TODO_ITEM.match(line)
        if match:
            current = match.group(1)
            items[current] = line
        elif line.startswith(("- ", "#")):
            current = None
        elif current:
            items[current] += "\n" + line
    return items


def headings(text):
    return [line.lstrip("#").strip().lower() for line in text.splitlines()
            if line.startswith("#")]


def parse_cheapest_tier(tier_text):
    """(cheapest_runnable, unknown_tokens, has_known_tier) for a
    docs/REQUIREMENTS.md "Cheapest tier" cell.

    Parenthetical qualifiers (including nested parentheses) are stripped; every
    remaining word must appear in RUNNABLE_TIERS or NON_RUNNABLE_TIERS.
    """
    stripped = tier_text
    while True:
        reduced = re.sub(r"\([^()]*\)", "", stripped)
        if reduced == stripped:
            break
        stripped = reduced
    tokens = re.findall(r"[a-z0-9]+", stripped.lower())
    runnable = [RUNNABLE_TIERS[token] for token in tokens
                if token in RUNNABLE_TIERS]
    known_non_runnable = [token for token in tokens
                          if token in NON_RUNNABLE_TIERS]
    unknown = [token for token in tokens
               if token not in RUNNABLE_TIERS
               and token not in NON_RUNNABLE_TIERS]
    cheapest = min(runnable, key=lambda item: item[1]) if runnable else None
    return cheapest, unknown, bool(runnable or known_non_runnable)


def cheapest_runnable_tier(tier_text):
    """(tier_name, max_lane_rank, max_lane_name) for the cheapest
    Bazel-runnable tier named in `tier_text`, or None if it names no
    runnable tier."""
    return parse_cheapest_tier(tier_text)[0]


def cited_verification(req, todo_items, bench_headings, bringup_headings):
    """What the row cites that verifies it (TODO item, bench/bringup section),
    or None.

    An open TODO.md item may appear anywhere in the row. A BRINGUP.md
    (`BR "..."`) or BENCH.md heading counts only when cited in `req.tier` and
    `req.tier` names no runnable tier, never from the Source/Doc column."""
    for todo_id in TODO_ID.findall(req.row):
        if todo_id in todo_items:
            return f"TODO.md {todo_id}"
    if parse_cheapest_tier(req.tier)[0] is None:
        for name in re.findall(r'\bBR "([^"]+)"', req.tier):
            if name.lower() in bringup_headings:
                return f'BRINGUP.md "{name}"'
        for after in re.findall(r"\bBENCH\.md\b([^;|]*)", req.tier):
            for heading in bench_headings:
                if heading and heading in after.lower():
                    return f'BENCH.md "{heading}"'
    return None


def bazel_packages(files):
    packages = set()
    for path in files:
        if os.path.basename(path) not in ("BUILD", "BUILD.bazel"):
            continue
        package = os.path.dirname(path)
        parts = package.split("/")
        if package and parts[0] != "third_party" and not any(
                "testdata" in part for part in parts):
            packages.add(package)
    return packages


def tracked_directories(files):
    dirs = set()
    for path in files:
        parts = path.split("/")[:-1]
        for i in range(1, len(parts) + 1):
            dirs.add("/".join(parts[:i]))
    return dirs


def in_scope(package, scope):
    return any(package == entry or package.startswith(entry + "/")
               for entry in scope)


def parse_waivers(text, today):
    """({subject: (date, todo id, line number)}, [errors])."""
    waivers, errors = {}, []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split(None, 3)
        where = f"{WAIVERS}:{number}"
        if len(fields) < 3:
            errors.append(f"{where}: want `<REQ-ID|package> <YYYY-MM-DD> "
                          f"<TODO-ID> [note]`: {line}")
            continue
        subject, date, todo_id = fields[:3]
        try:
            when = datetime.date.fromisoformat(date)
        except ValueError:
            errors.append(f"{where}: `{date}` is not a YYYY-MM-DD date")
            continue
        if when > today:
            errors.append(f"{where}: {subject} is dated in the future "
                          f"({date})")
        if subject in waivers:
            errors.append(f"{where}: {subject} is waived twice")
        waivers[subject] = (date, todo_id, number)
    return waivers, errors


def parse_unattached_baseline(text):
    """({(path, id): (count, line number)}, [errors]) from UNATTACHED."""
    baseline, errors = {}, []
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        where = f"{UNATTACHED}:{number}"
        if (len(fields) != 3 or not REQ_ID.fullmatch(fields[1]) or
                not fields[2].isdigit() or int(fields[2]) < 1):
            errors.append(f"{where}: want `<path> <REQ-ID> <count>`: {line}")
            continue
        key = (fields[0], fields[1])
        if key in baseline:
            errors.append(f"{where}: {fields[0]} {fields[1]} is listed twice")
        baseline[key] = (int(fields[2]), number)
    return baseline, errors


def baseline_growth(current, base, renames):
    """A failure for each line of UNATTACHED (`current`, as
    `parse_unattached_baseline` gives it) that the list at the merge base
    (`base`, the same) lacks or lists with a lower count: the list only
    shrinks. `renames` maps each path git found renamed since then to its
    old path; the new path's line may carry the old path's entry, at its
    count or lower, once the old path's line is gone."""
    failures = []
    for (path, req_id), (count, number) in sorted(current.items()):
        where = f"{UNATTACHED}:{number}: {path} {req_id}"
        if (path, req_id) in base:
            was = base[(path, req_id)][0]
            if count > was:
                failures.append(
                    f"{where} lists {count} unattached tag(s), {was} at the "
                    f"base; the list only shrinks: attach the tag to the "
                    f"test case it proves (docs/TESTING.md §3)")
            continue
        old = renames.get(path)
        if (old is not None and (old, req_id) in base and
                (old, req_id) not in current and
                count <= base[(old, req_id)][0]):
            continue
        failures.append(
            f"{where} is not in the list at the base; the list only "
            f"shrinks: attach the tag to the test case it proves "
            f"(docs/TESTING.md §3)")
    return failures


def base_baseline(base):
    """(merge base, UNATTACHED's text there, {new path: old path} of the
    renames from it to the work tree) for `--base REV`; ValueError when git
    cannot say or UNATTACHED at the base is not a regular file. A merge
    base with no list holds an empty one (""), so every line a branch
    introduces fails under `--base`."""

    def git(*args):
        proc = subprocess.run(["git", *args], capture_output=True)
        if proc.returncode:
            raise ValueError(f"--base {base}: git {' '.join(args)}: "
                             f"{proc.stderr.decode(errors='replace').strip()}")
        return proc.stdout.decode(errors="replace")

    if not base or base.startswith("-"):
        raise ValueError(f"--base {base!r}: invalid revision")
    rev = git("merge-base", base, "HEAD").strip()
    ls = git("ls-tree", rev, "--", UNATTACHED).strip()
    if not ls:
        text = ""
    else:
        parts = ls.split(None, 3)
        if len(parts) < 3 or parts[1] != "blob" or parts[0] not in (
                "100644", "100755"):
            raise ValueError(
                f"--base {base}: {UNATTACHED} at {rev} is not a regular file")
        text = git("show", f"{rev}:{UNATTACHED}")
    fields = git("diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return rev, text, renames


def framework_ids(catalogue, frameworks, read):
    """({id: the framework catalogue holding it}, [failures]): a framework
    catalogue with no rows, duplicate IDs, or an ID in two catalogues fail."""
    owners, failures = {}, []
    for path in frameworks:
        ids, _, duplicates = parse_requirements(read(path))
        for number, req_id in duplicates:
            failures.append(f"{path}:{number}: duplicate requirement {req_id}")
        if not ids:
            failures.append(f"{path}: framework catalogue holds no "
                            f"requirement")
        for req_id in ids:
            other = REQUIREMENTS if req_id in catalogue else owners.get(req_id)
            if other:
                failures.append(f"{other}: {req_id} is also in {path}; IDs "
                                f"are one numbering across catalogues")
            owners.setdefault(req_id, path)
    return owners, failures
