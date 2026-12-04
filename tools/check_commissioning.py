"""Fails a commit that commissions a robot or changes a physical CAN address.

    python3 tools/check_commissioning.py --base <rev>   # from the workspace
    python3 tools/check_commissioning.py --unpushed
    python3 tools/check_commissioning.py --pre-push [--remote <name>]

RULES.md 4: an agent never sets `commissioned = true` or changes a physical
CAN id (or moves a device to another CAN bus, which changes its physical CAN
address) in a robot config; a person does that at the robot
(docs/BRINGUP.md "Human commissioning"). This checks each commit in
`<rev>..HEAD` (requiring shared history with `<rev>`, a merged branch's commits
included) on its own; with `--unpushed`, each commit reachable from HEAD
(detached or not, through merges) that no remote-tracking branch of the
remote named `origin` (`refs/remotes/origin/`, nested names included)
holds: those are already past the push this guards, and CI judges every
commit that reaches main, a pull request or a branch it runs on (below).
Another remote's branch (a peer's, or one named `origin2`) and the
branch's upstream (which may be on a peer, or a local branch) excuse
nothing. When
`origin` has no remote-tracking branch (no such remote, a renamed one, or
none fetched) it exits 2, since nothing then shows which commits are new
(talOS's own whole history holds config changes older than this rule, so
judging all of it would fail every run). For every robot config
(below) that commit changes, it reads the parent and commit blobs directly
from git
(`git cat-file --batch`), parses both as TOML 1.0 with `tomllib` (failing closed
on invalid UTF-8, TOML parse errors, or non-regular file modes), and reports
any addition, change or removal of:

- `commissioned` at any table path (non-table values),
- `can_id` or `bus` at any table path (non-table values), including table
  header swaps (`[...motors.lead]` <-> `[...motors.follower]`), inline tables,
  multiline or triple-quoted strings, dotted keys and quoted/unicode-escaped
  keys,
- `include` at any table path (non-table values), or
- `[[subsystems]]` `path` or `defaults` entries (and `[subsystem]` `defaults`),
  which re-point device configs.

Because each file is parsed as TOML rather than scanned line by line, comments,
string values, unrelated keys, and tables named like a guarded key (such as
`[subsystems.bus]`) do not trigger findings, while any valid TOML 1.0 spelling
of a guarded key is seen. A config file moved, renamed, deleted, or added
whole with guarded keys is also reported.

For a two-parent merge commit with a single merge base, the check compares the
merged commit's guarded keys against the 3-way merge of its parents relative
to their merge base: a clean merge reports nothing (each parent branch's own
commits are checked on their own), while a resolution that writes or edits a
guarded key, keeps a stale copy that reverts the other side's change, or
resolves a conflict on a guarded key is reported. For a criss-cross merge
(multiple merge bases), an unrelated-history merge (no merge base), or an
octopus merge (more than two parents), the check compares the merge commit
against every parent and reports any guarded key differing from any parent.

Every git tree diff reads attributes from the empty tree and no attributes
file (`--attr-source`), so a committed `.gitattributes` (`-diff`, `binary`,
`-merge`, `merge=<driver>`) has no effect. A local `.git/info/attributes`,
which git reads whatever the attribute source, must hold no rule. The check
needs git 2.40 or later and Python 3.11 or later (`tomllib`); otherwise it
exits 2 naming why.

A robot or bench config is any tracked `*.toml` (matched case-insensitively)
outside an exact-case `examples`, `tests` or `fixtures` directory and outside
any directory whose name ends in `testdata`, any file a tracked symlink
leads to whose path through the symlink is such a name (a `robot.toml` file
symlink's target, whatever its name; a `*.toml` under a directory symlink's
target, even one under an exempt directory), and any file that such a config,
in the commit or one of its parents, points at by the loader's rule (its
top-level `include`, a `[[subsystems]]` entry's `path` or `defaults`, its
`[subsystem] defaults`, each relative to the file naming it, followed through
the files reached and through tracked file and directory symlinks), whatever
that file's name and wherever it lies: the robot launches with a pointed-at
example as it is (config load refuses a pointed-at `motor.conf` or
`base.inc`, but a commit to one is judged all the same). Examples carry
placeholder ids (ARCHITECTURE.md "Configuration"), and test fixtures are
not loaded onto hardware, so a file
under those directories that no robot config reaches is exempt; one a robot
config reaches is not, and an edit meant for the example alone is refused
there too while the pointer stands. Any non-exempt tracked symlink, and any
symlink on a reached pointer's way (file or directory symlink, with or
without a `.toml` suffix), also fails closed with `non-regular file mode
120000` when a commit changes it, since a directory symlink could redirect a
config tree into an exempt path.

The override is the person's own: the commit that makes the change carries
the trailer `Commissioned-By: <name>` (`git commit --trailer
"Commissioned-By: <name>"`), parsed directly from the raw commit message's
final trailer block (`%B`) so local `trailer.*` git config (`trailer.<k>.key`,
`trailer.separators`, ...) has no effect. A trailer on a later commit does not
cover an earlier one, so it marks exactly the commit a person checked at the
robot. Agents never write this trailer.

Accepted bounds:

- Non-exempt `*.toml` files are matched case-insensitively (e.g. `.TOML`,
  `.Toml`), and any non-exempt symlink (file or directory symlink, regardless
  of extension) fails closed; a regular file of another name that no config
  points at, and non-TOML gitlinks (mode `160000`, git submodules; a gitlink
  at a non-exempt `*.toml` path still fails closed as a non-regular file
  mode), are not inspected: config load refuses a robot config, include,
  subsystem or defaults file whose name does not end in `.toml`
  (talOS/configuration/config_parser.cc `ResolveRobotConfig`), so none is
  launched, and `talos_bundle`, `talos_sim` and `talos_graph_test`
  (talOS/build/contract.bzl) fail analysis on a config or config file that
  is not a committed source file (a sim's or graph test's build fails on
  a `.toml` inside a generated directory of its runfiles), so none ships or
  loads a config a rule generated. An absolute pointer or one leaving the repository names no
  tracked file.
- Any path under exact-case `EXEMPT_DIRECTORIES` (`examples`, `tests`,
  `fixtures`) or a `*testdata` directory that no robot config reaches is
  exempt per REQ-DEV-33, even if real config were placed there.
- No diff tells it apart: the trailer vouches for its whole commit, so a
  squash or amend that keeps a person's `Commissioned-By` in its last trailer
  block (the only one read) exempts everything folded into it, whoever wrote
  it. A person's commissioning commit therefore holds nothing but what that
  person checked at the robot.
- Each changed file is compared on its own parsed TOML rather than merging
  it with the files it points at; re-pointing `include`, `[[subsystems]]`
  `path`/`defaults` or `[subsystem]` `defaults` is guarded directly instead.
- `--unpushed` trusts the name `origin` and the refs under it: a ref made by
  hand under `refs/remotes/origin/` (`git update-ref`), or a peer's remote
  renamed to `origin`, cannot be told apart from a fetch of the real one.

Prints each finding as `<commit> <file>: <what>`; exits 1 when there is one,
2 on a usage, environment or git error. CI's lint job and tools/prepush.sh run
it through tools/source_lints.sh --base; prepush runs it with `--unpushed`
itself when it has no base (no origin/main and no upstream). CI's base covers every commit the
event adds (a pull request's or topic branch's merge base with main; on
main, the previous tip, or after a force push its merge base with HEAD),
and the job fails, naming why, when no such base exists
(.github/workflows/continuous-integration.yaml, "Choose the diff base").
A robot repository runs it on its own history through
`examples/robot_repo/prepush.sh` (which `new_robot --standalone` copies):
`bash prepush.sh` runs `--base origin/main` on `HEAD` (exiting 2 if an
earlier `prepush.sh --install` hook without `--hook` is still installed or if
non-tty stdin carries pre-push-shaped lines), while the installed git
`pre-push` hook runs `--pre-push [--remote=<name>]`, reading git's
`<local_ref> <local_oid> <remote_ref> <remote_oid>` lines from stdin and
checking each pushed ref's new commits (skipping deletions, peeling tags to
their commits, using the remote's `main` branch when creating a new ref or
when the remote object is absent locally, exiting 0 without judging `HEAD`
when stdin is empty because git sends no lines when nothing is being pushed,
and failing closed on malformed lines, non-commit objects, or missing or
unrelated history). Git's stdin pipe must reach `--pre-push` unchanged (any
wrapper that drains or drops stdin before it passes silently; `prepush.sh
--install` chains an existing custom hook via `pre-push.local` so stdin is
buffered once, and `prepush.sh --hook` refuses non-pipe stdin). Under
`bazel run` it judges the git repository of the workspace bazel ran in
(`BUILD_WORKSPACE_DIRECTORY`), not its runfiles directory.
"""

import argparse
import json
import math
import os
import posixpath
import re
import subprocess
import sys

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - Python < 3.11 fails closed
    tomllib = None

TRAILER = "Commissioned-By"
TRAILER_LINE_RE = re.compile(r"([A-Za-z0-9-]+):(.*)")
CHERRY_PICK_RE = re.compile(
    r"\(cherry picked from commit [0-9a-fA-F]{4,64}\)"
)
EXEMPT_DIRECTORIES = {"examples", "tests", "fixtures"}
GUARDED_KEYS = frozenset({"commissioned", "can_id", "bus", "include"})
REGULAR_MODES = frozenset({"100644", "100755"})
SYMLINK_MODE = "120000"
BARE_KEY = re.compile(r"^[A-Za-z0-9_-]+$")
KIND_LABEL = {
    "commissioned": "commissioned",
    "can_id": "a CAN id",
    "bus": "a CAN bus",
    "include": "include",
    "subsystem_pointer": "a subsystem config pointer",
}

# `--attr-source` (2.40) reads attributes from a tree instead of the work
# tree, which is HEAD, the commit being checked.
NEEDED_GIT = (2, 40)
OID_RE = re.compile(r"^[0-9a-f]{40}(?:[0-9a-f]{24})?$")
DIFF_FLAGS = (
    "--no-renames",
    "--raw",
    "-z",
    "--no-abbrev",
    "--no-ext-diff",
    "--no-textconv",
    "--no-relative",
    "--ignore-submodules=none",
)
TREE_ENTRY_BATCH = 200


class CannotCheck(Exception):
    pass


def is_exempt_path(path):
    """Whether a tracked path lies under an exempt directory (exact case)."""
    directories = path.split("/")[:-1]
    return any(d in EXEMPT_DIRECTORIES or d.endswith("testdata")
               for d in directories)


def is_robot_config(path, reached=frozenset()):
    """Whether a tracked path is a robot or bench config this rule guards:
    a non-exempt `*.toml`, or a file a robot config points at (`reached`,
    from `Reach`), whatever its name and wherever it lies: an exempt
    directory does not exempt a file the robot launches with."""
    if path in reached:
        return True
    return path.lower().endswith(".toml") and not is_exempt_path(path)


def pointer_targets(doc, path):
    """The tracked paths a config document at `path` makes the loader read
    as TOML (talOS/configuration/config_parser.cc): its top-level `include`,
    each `[[subsystems]]` entry's `path` and `defaults`, and its
    `[subsystem] defaults`, each relative to the directory of the file that
    names it. Absolute paths and paths leaving the tree name no tracked file."""
    named = [doc.get("include")]
    entries = doc.get("subsystems")
    if isinstance(entries, list):
        for entry in entries:
            if isinstance(entry, dict):
                named += [entry.get("path"), entry.get("defaults")]
    header = doc.get("subsystem")
    if isinstance(header, dict):
        named.append(header.get("defaults"))
    directory = posixpath.dirname(path)
    out = set()
    for name in named:
        if not isinstance(name, str) or not name or posixpath.isabs(name):
            continue
        target = posixpath.normpath(posixpath.join(directory, name))
        if target != ".." and not target.startswith("../"):
            out.add(target)
    return out


class Reach:
    """The files the configs of some revisions reach that are not robot
    configs by name: those without the `*.toml` suffix, those under an
    exempt directory, and the symlinks on the way.

    Every non-exempt tracked `*.toml` of a revision is a root, and so is
    every file a symlink leads to whose path through it is one
    (`linked_roots`); the files a root's pointers name (`pointer_targets`),
    then theirs, are reached, a pointer through a tracked symlink (file or
    directory) reaching both the symlink and the file it leads to. Pointer
    targets are cached per blob, so each revision costs one `ls-tree`."""

    # More symlinks than this on one pointer's way name no file.
    MAX_LINKS = 40

    def __init__(self, pinned, read_blob=None):
        self.pinned = pinned
        self._read_blob = (read_blob if read_blob is not None
                           else lambda oid: git_bytes("cat-file", "blob", oid))
        self.targets = {}  # (blob oid, directory) -> pointer targets
        self.link_targets = {}  # symlink blob oid -> its target
        self.by_rev = {}

    def resolve(self, path, tree, links, dirs=frozenset()):
        """The regular file (or, given `dirs`, the directory) `path` names,
        following tracked symlinks in it (None if it names none), and the
        symlinks followed."""
        via = []
        for _ in range(self.MAX_LINKS):
            if path in tree or path in dirs:
                return path, via
            parts = path.split("/")
            for i in range(1, len(parts) + 1):
                link = "/".join(parts[:i])
                if link in links:
                    break
            else:
                return None, via
            via.append(link)
            oid = links[link]
            if oid not in self.link_targets:
                self.link_targets[oid] = self._read_blob(oid).decode(
                    "utf-8", "surrogateescape")
            target = self.link_targets[oid]
            if posixpath.isabs(target):
                return None, via
            path = posixpath.normpath(posixpath.join(
                posixpath.dirname(link), target, *parts[i:]))
            if path == ".." or path.startswith("../"):
                return None, via
        return None, via

    def blob_targets(self, oid, path):
        key = (oid, posixpath.dirname(path))
        if key not in self.targets:
            try:
                doc = tomllib.loads(self._read_blob(oid).decode("utf-8"))
            except (UnicodeDecodeError, tomllib.TOMLDecodeError):
                doc = {}
            self.targets[key] = pointer_targets(doc, path)
        return self.targets[key]

    def of(self, rev):
        """The paths `rev`'s configs reach that are not robot configs by
        name."""
        if rev is None:
            return frozenset()
        if rev not in self.by_rev:
            tree = {}
            links = {}
            raw = git_bytes(*self.pinned, "ls-tree", "-r", "-z",
                            "--full-tree", rev)
            for record in raw.split(b"\0"):
                if not record:
                    continue
                meta, path = record.split(b"\t", 1)
                mode, kind, oid = meta.decode("ascii").split(" ")
                path = path.decode("utf-8", "surrogateescape")
                if kind == "blob" and mode in REGULAR_MODES:
                    tree[path] = oid
                elif kind == "blob" and mode == SYMLINK_MODE:
                    links[path] = oid
            pending = [p for p in tree if is_robot_config(p)]
            seen = set(pending)
            for target, via in self.linked_roots(tree, links):
                seen.update(via)
                if target not in seen:
                    seen.add(target)
                    pending.append(target)
            while pending:
                path = pending.pop()
                for target in self.blob_targets(tree[path], path):
                    target, via = self.resolve(target, tree, links)
                    seen.update(via)
                    if target is not None and target not in seen:
                        seen.add(target)
                        pending.append(target)
            self.by_rev[rev] = frozenset(
                p for p in seen if not is_robot_config(p))
        return self.by_rev[rev]

    def linked_roots(self, tree, links):
        """The regular files the launcher opens as robot configs through a
        tracked symlink, each with the symlinks on its way: a file symlink
        whose own path is a robot config by name leads to one, and a
        directory symlink to every file under the directory it leads to
        whose path through the link is one, nested links included. A link
        is followed once from a non-exempt path: every path through it
        ends in its own name, so a second one finds nothing new. Only the
        exempt links on the way are returned: a change to any other is
        refused by its mode already."""
        dirs = {"."}
        for path in (*tree, *links):
            parts = path.split("/")
            dirs.update("/".join(parts[:i]) for i in range(1, len(parts)))
        work = [(link, link) for link in links]
        followed = set()
        while work:
            virtual, link = work.pop()
            if link in followed or is_exempt_path(virtual + "/"):
                continue
            followed.add(link)
            target, via = self.resolve(link, tree, links, dirs)
            via = [v for v in via if is_exempt_path(v)]
            if target is None:
                continue
            if target in tree:
                if is_robot_config(virtual):
                    yield target, via
                continue
            prefix = "" if target == "." else target + "/"
            for path in tree:
                if (path.startswith(prefix) and
                        is_robot_config(virtual + "/" + path[len(prefix):])):
                    yield path, via
            work.extend((virtual + "/" + nested[len(prefix):], nested)
                        for nested in links
                        if nested.startswith(prefix) and nested != link)

    def union(self, revs):
        out = set()
        for rev in revs:
            out |= self.of(rev)
        return frozenset(out)


def git(*args):
    return subprocess.run(["git", *args], capture_output=True, text=True,
                          encoding="utf-8", errors="replace",
                          check=True).stdout


def git_bytes(*args):
    return subprocess.run(["git", *args], capture_output=True,
                          check=True).stdout


def git_bytes_input(data, *args):
    return subprocess.run(["git", *args], input=data, capture_output=True,
                          check=True).stdout


def _read_exact(stream, size):
    chunks = []
    remaining = size
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            raise CannotCheck("truncated git cat-file --batch output")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


class BlobBatch:
    """Lazy `git cat-file --batch` reader with a per-run OID cache."""

    def __init__(self):
        self._proc = None
        self._cache = {}

    def _start(self):
        if self._proc is None:
            self._proc = subprocess.Popen(
                ["git", "cat-file", "--batch"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
        return self._proc

    def read(self, oid):
        if oid in self._cache:
            return self._cache[oid]
        if not OID_RE.fullmatch(oid):
            raise CannotCheck(f"unexpected blob oid: {oid!r}")
        proc = self._start()
        try:
            proc.stdin.write(f"{oid}\n".encode("ascii"))
            proc.stdin.flush()
            header = proc.stdout.readline()
            if not header:
                stderr = proc.stderr.read().decode("utf-8", "replace").strip()
                raise CannotCheck(
                    f"git cat-file --batch exited unexpectedly: {stderr}")
            parts = header.decode("utf-8", "replace").rstrip("\r\n").split(" ")
            if len(parts) != 3 or parts[0] != oid or parts[1] != "blob":
                raise CannotCheck(
                    f"git cat-file --batch: "
                    f"{header.decode('utf-8', 'replace').strip()}")
            try:
                size = int(parts[2])
            except ValueError as err:
                raise CannotCheck(
                    f"git cat-file --batch: invalid size {parts[2]!r}") from err
            if size < 0:
                raise CannotCheck(
                    f"git cat-file --batch: negative size {size}")
            data = _read_exact(proc.stdout, size + 1)
            if data[-1:] != b"\n":
                raise CannotCheck(
                    "git cat-file --batch: missing trailing newline")
        except (OSError, CannotCheck) as err:
            self.close()
            if isinstance(err, CannotCheck):
                raise
            raise CannotCheck(f"git cat-file --batch failed: {err}") from err
        blob = data[:-1]
        self._cache[oid] = blob
        return blob

    def close(self):
        if self._proc is None:
            return
        proc, self._proc = self._proc, None
        try:
            for stream in (proc.stdin, proc.stdout, proc.stderr):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass
        finally:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def _info_attributes_path():
    """Locate `info/attributes` without spawning git for a standard repo root;
    fall back to `git rev-parse --git-path` for worktrees, subdirs or env
    overrides."""
    if not any(k in os.environ
               for k in ("GIT_DIR", "GIT_COMMON_DIR", "GIT_WORK_TREE")):
        if (os.path.isdir(".git") and not os.path.islink(".git")
                and os.path.isfile(os.path.join(".git", "HEAD"))
                and not os.path.exists(os.path.join(".git", "commondir"))):
            return os.path.join(".git", "info", "attributes")
    return git("rev-parse", "--git-path", "info/attributes").strip()


def pinned_git():
    """The git options every tree diff here runs with: attributes from the
    empty tree (git knows its id without storing it, so nothing is written)
    and from no user file, so neither a committed `.gitattributes` nor
    core.attributesFile affects git's behavior; also checks git >= 2.40 and
    Python tomllib availability."""
    if tomllib is None:
        raise CannotCheck("needs Python 3.11 or later (tomllib)")
    version = git("version")
    match = re.search(r"(\d+)\.(\d+)", version)
    if not match or tuple(map(int, match.groups())) < NEEDED_GIT:
        raise CannotCheck(
            f"needs git {'.'.join(map(str, NEEDED_GIT))} or later "
            f"(--attr-source); this is {version.strip()}")
    info = _info_attributes_path()
    try:
        with open(info, encoding="utf-8", errors="replace") as f:
            rules = [r for r in f.read().splitlines()
                     if r.strip() and not r.lstrip().startswith("#")]
    except FileNotFoundError:
        rules = []
    if rules:
        raise CannotCheck(f"{info} sets attributes, which git applies to every "
                          f"diff whatever the attribute source; empty it")
    empty_tree = git("hash-object", "-t", "tree", os.devnull).strip()
    return (f"--attr-source={empty_tree}",
            "-c", f"core.attributesFile={os.devnull}",
            "-c", "merge.renormalize=false",
            "-c", "merge.conflictStyle=merge")


def canonical(value):
    """Type-preserving canonical key for comparing parsed TOML values
    (prevents Python's True == 1, False == 0, 1 == 1.0, and NaN != NaN)."""
    if isinstance(value, bool):
        return ("bool", value)
    if isinstance(value, int):
        return ("int", value)
    if isinstance(value, float):
        if math.isnan(value):
            return ("float", "nan")
        return ("float", value, math.copysign(1.0, value))
    if isinstance(value, str):
        return ("str", value)
    if isinstance(value, dict):
        return ("table", tuple(sorted((k, canonical(v))
                                      for k, v in value.items())))
    if isinstance(value, list):
        return ("array", tuple(canonical(v) for v in value))
    return (type(value).__name__, repr(value))


def format_path(path):
    """Human-readable TOML path from tagged path segments."""
    parts = []
    for tag, val in path:
        if tag == "key":
            seg = val if BARE_KEY.match(val) else json.dumps(val)
            parts.append(f".{seg}" if parts else seg)
        elif tag == "item":
            seg = val if BARE_KEY.match(val) else json.dumps(val)
            parts.append(f"[{seg}]")
        else:
            parts.append(f"[{val}]")
    return "".join(parts)


def format_value(val):
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, str):
        return json.dumps(val)
    return repr(val)


def extract_guarded(doc):
    """Map tagged key path -> (kind, canonical_value, raw_value) for every
    guarded setting in a parsed TOML document."""
    out = {}

    def record(path, kind, val):
        out[path] = (kind, canonical(val), val)

    def walk_subsystems_manifest(items, base_path):
        names = [
            item.get("name")
            for item in items
            if isinstance(item, dict)
            and isinstance(item.get("name"), str)
            and item.get("name")
        ]
        unique_names = (len(names) == len(items)
                        and len(set(names)) == len(names))
        for idx, item in enumerate(items):
            selector = (("item", item["name"]) if unique_names
                        else ("index", idx))
            entry_path = base_path + (selector,)
            if isinstance(item, dict):
                pointer_keys = (("path", "defaults") if unique_names
                                else ("name", "path", "defaults"))
                for pkey in pointer_keys:
                    if pkey in item:
                        record(entry_path + (("key", pkey),),
                               "subsystem_pointer", item[pkey])
                walk(item, entry_path)
            else:
                record(entry_path, "subsystem_pointer", item)

    def walk(node, path):
        if isinstance(node, dict):
            for key, val in node.items():
                child_path = path + (("key", key),)
                # Tables named like a guarded key (e.g. [subsystems.bus]) are
                # containers, not guarded scalar values; still recurse into
                # them so any guarded keys inside are checked.
                if key in GUARDED_KEYS and not isinstance(val, dict):
                    record(child_path, key, val)
                if path == () and key == "subsystem" and isinstance(val, dict):
                    if "defaults" in val:
                        record(child_path + (("key", "defaults"),),
                               "subsystem_pointer", val["defaults"])
                if path == () and key == "subsystems" and isinstance(val, list):
                    walk_subsystems_manifest(val, child_path)
                    continue
                if isinstance(val, (dict, list)):
                    walk(val, child_path)
        elif isinstance(node, list):
            for idx, item in enumerate(node):
                if isinstance(item, (dict, list)):
                    walk(item, path + (("index", idx),))

    walk(doc, ())
    return out


def rec_equal(a, b):
    if a is None or b is None:
        return a is b
    return a[0] == b[0] and a[1] == b[1]


def describe_change(key_path, old_rec, new_rec):
    where = format_path(key_path)
    if old_rec is None:
        kind, _, new_val = new_rec
        if kind == "commissioned":
            return f"sets commissioned = {format_value(new_val)} at {where}"
        return f"sets {KIND_LABEL[kind]}: {where} = {format_value(new_val)}"
    if new_rec is None:
        kind, _, old_val = old_rec
        if kind == "commissioned":
            return f"removes commissioned = {format_value(old_val)} at {where}"
        return f"removes {KIND_LABEL[kind]}: {where} = {format_value(old_val)}"
    kind, _, new_val = new_rec
    _, _, old_val = old_rec
    if kind == "commissioned":
        return (f"changes commissioned at {where} from "
                f"{format_value(old_val)} to {format_value(new_val)}")
    return (f"changes {KIND_LABEL[kind]}: {where} from "
            f"{format_value(old_val)} to {format_value(new_val)}")


def compare_guarded(before, after):
    findings = []
    for key_path in sorted(set(before) | set(after), key=format_path):
        old_rec = before.get(key_path)
        new_rec = after.get(key_path)
        if not rec_equal(old_rec, new_rec):
            findings.append(describe_change(key_path, old_rec, new_rec))
    return findings


def compare_merge_guarded(base_map, p1_map, p2_map, merged_map):
    findings = []
    keys = set(base_map) | set(p1_map) | set(p2_map) | set(merged_map)
    for key_path in sorted(keys, key=format_path):
        vb = base_map.get(key_path)
        v1 = p1_map.get(key_path)
        v2 = p2_map.get(key_path)
        vm = merged_map.get(key_path)
        if rec_equal(v1, v2):
            if not rec_equal(vm, v1):
                findings.append(describe_change(key_path, v1, vm))
        elif not rec_equal(v1, vb) and rec_equal(v2, vb):
            if not rec_equal(vm, v1):
                findings.append(describe_change(key_path, v1, vm))
        elif not rec_equal(v2, vb) and rec_equal(v1, vb):
            if not rec_equal(vm, v2):
                findings.append(describe_change(key_path, v2, vm))
        else:
            kind = (vm or v1 or v2 or vb)[0]
            where = format_path(key_path)
            s1 = "<absent>" if v1 is None else format_value(v1[2])
            s2 = "<absent>" if v2 is None else format_value(v2[2])
            sm = "<absent>" if vm is None else format_value(vm[2])
            findings.append(
                f"resolves a merge conflict on {KIND_LABEL[kind]}: {where} "
                f"(parents: {s1} vs {s2}, merged: {sm})")
    return findings


def _parse_raw_record(meta, path_bytes):
    if not meta.startswith(b":"):
        raise CannotCheck(
            f"unexpected diff-tree record: {meta.decode('utf-8', 'replace')!r}")
    fields = meta[1:].decode("ascii").split(" ")
    if len(fields) != 5:
        raise CannotCheck(f"unexpected diff-tree fields: {fields!r}")
    old_mode, new_mode, old_oid, new_oid, status = fields
    if status.startswith(("R", "C")):
        raise CannotCheck(f"unexpected rename/copy status {status!r}")
    path = path_bytes.decode("utf-8", "surrogateescape")
    old_entry = (None if old_mode == "000000" or set(old_oid) == {"0"}
                 else (old_mode, old_oid))
    new_entry = (None if new_mode == "000000" or set(new_oid) == {"0"}
                 else (new_mode, new_oid))
    return path, old_entry, new_entry


def _filter_raw_records(records, reached=None):
    """Filter parsed `(:meta, path)` raw diff records into
    `{path: (old_entry, new_entry)}` for robot configs and non-exempt symlinks.
    `reached`, called only when another file changed, returns the paths a
    config points at that are not robot configs by name (`Reach`)."""
    entries = {}
    others = {}
    for meta, path_bytes in records:
        path, old_entry, new_entry = _parse_raw_record(meta, path_bytes)
        if path in entries or path in others:
            raise CannotCheck(f"duplicate diff-tree path: {path!r}")
        old_mode = old_entry[0] if old_entry else "000000"
        new_mode = new_entry[0] if new_entry else "000000"
        is_symlink = old_mode == SYMLINK_MODE or new_mode == SYMLINK_MODE
        if is_robot_config(path) or (is_symlink and not is_exempt_path(path)):
            entries[path] = (old_entry, new_entry)
        else:
            others[path] = (old_entry, new_entry)
    if others and reached is not None:
        pointed_at = reached()
        entries.update((path, pair) for path, pair in others.items()
                       if path in pointed_at)
    return entries


def parse_raw_diff_tree(raw, reached=None):
    """Parse `git diff-tree --no-commit-id -r --no-renames --raw -z
    --no-abbrev` output into {path: (old_entry, new_entry)} for robot configs
    and non-exempt symlinks. `reached`, called only when another file
    changed, returns the paths a config points at that are not robot
    configs by name (`Reach`), which are robot configs too."""
    tokens = raw.split(b"\0")
    records = []
    i = 0
    while i < len(tokens):
        meta = tokens[i]
        i += 1
        if not meta:
            continue
        if not meta.startswith(b":"):
            raise CannotCheck(
                f"unexpected diff-tree record: {meta.decode('utf-8', 'replace')!r}")
        if i >= len(tokens):
            raise CannotCheck("truncated diff-tree output")
        records.append((meta, tokens[i]))
        i += 1
    return _filter_raw_records(records, reached)


def has_commissioned_by_trailer(message):
    """Whether raw commit message `message` (bytes or str) carries a non-empty
    `Commissioned-By: <name>` trailer in its final trailer block.

    Parsed directly from the raw commit message (`%B`) rather than git's
    `%(trailers:...)`, so local `trailer.*` git config (`trailer.<k>.key`,
    `trailer.separators`, ...) has no effect. Only ASCII `:` separates a
    trailer key (`[A-Za-z0-9-]+`) from its value, the trailer block must be
    separated from a non-empty subject/body by a blank line, every logical
    entry in that final block must be a `Key: value` trailer (with optional
    indented RFC-822 continuation lines) or a git cherry-pick line, and the
    `Commissioned-By` value must contain at least one printable non-space
    character."""
    if isinstance(message, bytes):
        text = message.decode("utf-8", "replace")
    else:
        text = message
    # Split strictly on ASCII LF (after CRLF normalization); str.splitlines()
    # splits on bare CR and Unicode line separators, which git does not.
    lines = text.replace("\r\n", "\n").split("\n")

    def is_blank(line):
        return line.strip(" \t") == ""

    end = len(lines)
    while end > 0 and is_blank(lines[end - 1]):
        end -= 1
    if end == 0:
        return False

    start = end
    while start > 0 and not is_blank(lines[start - 1]):
        start -= 1
    if start == 0 or not any(not is_blank(line) for line in lines[:start]):
        return False

    trailers = []
    current_index = None
    for line in lines[start:end]:
        if line[:1] in (" ", "\t"):
            if current_index is None:
                return False
            key, val = trailers[current_index]
            trailers[current_index] = (key, val + "\n" + line)
            continue
        match = TRAILER_LINE_RE.fullmatch(line)
        if match:
            trailers.append((match.group(1), match.group(2)))
            current_index = len(trailers) - 1
            continue
        if CHERRY_PICK_RE.fullmatch(line):
            current_index = None
            continue
        return False

    target = TRAILER.lower()
    return any(
        key.lower() == target
        and any(ch.isprintable() and not ch.isspace() for ch in val)
        for key, val in trailers
    )


def parse_log_stream(raw):
    """Parse NUL-framed `git log --raw -z --diff-merges=off` output into
    `[(commit, parents, has_trailer, raw_records), ...]`. Fails closed on
    any unexpected or truncated framing."""
    if not raw:
        return []
    if not raw.endswith(b"\0"):
        raise CannotCheck("truncated git log output")
    tokens = raw.split(b"\0")
    end = len(tokens) - 1  # trailing NUL leaves one final empty token
    commits = []
    i = 0
    while i < end:
        header = tokens[i]
        i += 1
        if not header.startswith(b"COMMIT "):
            raise CannotCheck(
                f"unexpected git log header: "
                f"{header.decode('utf-8', 'replace')!r}")
        try:
            oids = header[len(b"COMMIT "):].decode("ascii").split()
        except UnicodeDecodeError as err:
            raise CannotCheck(f"non-ASCII git log header: {err}") from err
        if not oids or not all(OID_RE.fullmatch(oid) for oid in oids):
            raise CannotCheck(f"unexpected git log commit ids: {oids!r}")
        commit, parents = oids[0], oids[1:]
        if i >= end:
            raise CannotCheck("truncated git log message")
        message = tokens[i]
        i += 1
        has_trailer = has_commissioned_by_trailer(message)
        records = []
        first_record = True
        while i < end:
            tok = tokens[i]
            if tok == b"":
                i += 1
                if i >= end:
                    raise CannotCheck(
                        "unexpected trailing empty token in git log")
                break
            if first_record and tok.startswith(b"\n:"):
                meta = tok[1:]
            elif not first_record and tok.startswith(b":"):
                meta = tok
            else:
                raise CannotCheck(
                    f"unexpected git log record: "
                    f"{tok.decode('utf-8', 'replace')!r}")
            i += 1
            if i >= end:
                raise CannotCheck("truncated git log diff entry")
            records.append((meta, tokens[i]))
            i += 1
            first_record = False
        if len(parents) > 1 and records:
            raise CannotCheck(
                f"unexpected diff records on merge commit {commit[:12]}")
        commits.append((commit, parents, has_trailer, records))
    return commits


def parse_batch_diff_tree(raw, queries):
    """Parse `git diff-tree -r --raw -z --no-abbrev --always --stdin` output
    for ordered `(commit, parent)` `queries` into `{(commit, parent): records}`."""
    if not queries:
        if raw:
            raise CannotCheck("unexpected batch diff-tree output")
        return {}
    if not raw.endswith(b"\0"):
        raise CannotCheck("truncated batch diff-tree output")
    tokens = raw.split(b"\0")
    end = len(tokens) - 1
    out = {}
    i = 0
    for commit, parent in queries:
        if i >= end:
            raise CannotCheck("missing batch diff-tree record")
        header = tokens[i]
        i += 1
        if header != commit.encode("ascii"):
            raise CannotCheck(
                f"unexpected batch diff-tree header: "
                f"{header.decode('utf-8', 'replace')!r} (expected {commit!r})")
        records = []
        while i < end and tokens[i].startswith(b":"):
            meta = tokens[i]
            i += 1
            if i >= end:
                raise CannotCheck("truncated batch diff-tree entry")
            records.append((meta, tokens[i]))
            i += 1
        out[(commit, parent)] = records
    if i != end:
        raise CannotCheck("trailing batch diff-tree output")
    return out


def batch_diff_tree(pinned, queries):
    """Run one `git diff-tree --stdin --always` for all `(commit, parent)`
    merge queries, returning `{(commit, parent): raw_records}`."""
    unique = list(dict.fromkeys(queries))
    if not unique:
        return {}
    for commit, parent in unique:
        if not OID_RE.fullmatch(commit) or not OID_RE.fullmatch(parent):
            raise CannotCheck(
                f"unexpected diff-tree query: {(commit, parent)!r}")
    stdin_bytes = "".join(
        f"{commit} {parent}\n" for commit, parent in unique).encode("ascii")
    raw = git_bytes_input(
        stdin_bytes, *pinned, "diff-tree", "-r", *DIFF_FLAGS,
        "--root", "--always", "--stdin")
    return parse_batch_diff_tree(raw, unique)


def changed_toml_entries(pinned, rev_a, rev_b, reached=None):
    """Map changed non-exempt *.toml (case-insensitive), pointed-at
    (`reached`, as parse_raw_diff_tree) or symlink path ->
    (old_entry, new_entry). When rev_a is None, diffs root commit rev_b
    against the empty tree."""
    args = [*pinned, "diff-tree", "--no-commit-id", "-r", *DIFF_FLAGS]
    if rev_a is None:
        args.extend(["--root", rev_b])
    else:
        args.extend([rev_a, rev_b])
    return parse_raw_diff_tree(git_bytes(*args), reached)


def tree_entries(pinned, rev, paths):
    """Return `{path: (mode, oid)}` for every non-tree path in `paths` at `rev`."""
    out = {}
    ordered = list(dict.fromkeys(paths))
    for start in range(0, len(ordered), TREE_ENTRY_BATCH):
        chunk = ordered[start:start + TREE_ENTRY_BATCH]
        wanted = set(chunk)
        raw = git_bytes(*pinned, "--literal-pathspecs", "ls-tree", "-z",
                        rev, "--", *chunk)
        for record in raw.split(b"\0"):
            if not record:
                continue
            meta, entry_path = record.split(b"\t", 1)
            decoded = entry_path.decode("utf-8", "surrogateescape")
            if decoded not in wanted:
                continue
            mode, obj_type, oid = meta.decode("ascii").split(" ")
            if obj_type != "tree":
                out[decoded] = (mode, oid)
    return out


def tree_entry(pinned, rev, path):
    """Return (mode, oid) for `path` at `rev`, or None if absent or a tree."""
    return tree_entries(pinned, rev, [path]).get(path)


def load_guarded(entry, side_label=None, parse_toml=True, read_blob=None):
    """Load and parse a git tree entry (mode, oid) into (guarded_map, error).
    Fails closed on non-regular file modes, invalid UTF-8, or invalid TOML."""
    if entry is None:
        return {}, None
    mode, oid = entry
    suffix = f" ({side_label})" if side_label else ""
    if mode not in REGULAR_MODES:
        return None, f"non-regular file mode {mode}{suffix}"
    if not parse_toml:
        return {}, None
    raw = (read_blob(oid) if read_blob is not None
           else git_bytes("cat-file", "blob", oid))
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as err:
        return None, f"invalid TOML{suffix}: invalid UTF-8: {err}"
    try:
        doc = tomllib.loads(text)
    except tomllib.TOMLDecodeError as err:
        return None, f"invalid TOML{suffix}: {err}"
    return extract_guarded(doc), None


def pair_findings(path, old_entry, new_entry, reached=frozenset(),
                  read_blob=None, parse_toml=None):
    """Findings for one changed config between `old_entry` and `new_entry`."""
    if old_entry == new_entry:
        return []
    if parse_toml is None:
        parse_toml = is_robot_config(path, reached)
    new_map, new_err = load_guarded(new_entry, parse_toml=parse_toml,
                                    read_blob=read_blob)
    old_map, old_err = load_guarded(old_entry, side_label="parent",
                                    parse_toml=parse_toml, read_blob=read_blob)
    errors = [err for err in (new_err, old_err) if err is not None]
    if errors:
        return [(path, err) for err in errors]
    return [(path, what) for what in compare_guarded(old_map, new_map)]


def merge_bases(p1, p2):
    proc = subprocess.run(["git", "merge-base", "--all", p1, p2],
                          capture_output=True, text=True, encoding="utf-8",
                          errors="replace", check=False)
    if proc.returncode == 0:
        return proc.stdout.splitlines()
    if proc.returncode == 1:
        return []
    raise subprocess.CalledProcessError(proc.returncode, proc.args,
                                        proc.stdout, proc.stderr)


def merge_findings(pinned, commit, parents, reach, parent_raws=None,
                   read_blob=None):
    """The merge's own changes to guarded TOML keys."""
    reached = lambda: reach.union([commit, *parents])  # noqa: E731
    if parent_raws is None:
        per_parent = [changed_toml_entries(pinned, parent, commit, reached)
                      for parent in parents]
    else:
        per_parent = [_filter_raw_records(records, reached)
                      for records in parent_raws]
    paths = sorted({path for entries in per_parent for path in entries})
    if not paths:
        return []

    def is_config(path):
        return is_robot_config(path) or path in reached()

    if len(parents) == 2:
        bases = merge_bases(parents[0], parents[1])
        if len(bases) == 1:
            base_rev = bases[0]
            base_entries = tree_entries(pinned, base_rev, paths)
            out = []
            for path in paths:
                if path in per_parent[0]:
                    e1, em = per_parent[0][path]
                    e2 = (per_parent[1][path][0] if path in per_parent[1]
                          else em)
                else:
                    e2, em = per_parent[1][path]
                    e1 = em
                eb = base_entries.get(path)
                if (em == e1 and e2 == eb) or (em == e2 and e1 == eb):
                    continue
                parse_toml = is_config(path)
                m_map, m_err = load_guarded(em, parse_toml=parse_toml,
                                            read_blob=read_blob)
                p1_map, p1_err = load_guarded(e1, side_label="first parent",
                                              parse_toml=parse_toml,
                                              read_blob=read_blob)
                p2_map, p2_err = load_guarded(e2, side_label="second parent",
                                              parse_toml=parse_toml,
                                              read_blob=read_blob)
                b_map, b_err = load_guarded(eb, side_label="merge base",
                                            parse_toml=parse_toml,
                                            read_blob=read_blob)
                errors = [e for e in (m_err, p1_err, p2_err, b_err)
                          if e is not None]
                if errors:
                    for err in dict.fromkeys(errors):
                        out.append((path, err))
                    continue
                for what in compare_merge_guarded(b_map, p1_map, p2_map, m_map):
                    out.append((path, what))
            return out

    # Octopus merge (>2 parents), criss-cross merge (>1 merge base), or
    # unrelated-history merge (0 merge bases): compare against every parent.
    seen = set()
    out = []
    for entries in per_parent:
        for path, (old_entry, new_entry) in sorted(entries.items()):
            for finding in pair_findings(path, old_entry, new_entry,
                                         read_blob=read_blob,
                                         parse_toml=is_config(path)):
                if finding not in seen:
                    seen.add(finding)
                    out.append(finding)
    return out


def commit_findings(pinned, commit, parents, reach=None, raw_records=None,
                    read_blob=None):
    reach = reach or Reach(pinned, read_blob=read_blob)
    if len(parents) > 1:
        return merge_findings(pinned, commit, parents, reach,
                              read_blob=read_blob)
    parent = parents[0] if parents else None
    reached = lambda: reach.union([commit, parent])  # noqa: E731
    if raw_records is None:
        entries = changed_toml_entries(pinned, parent, commit, reached)
    else:
        entries = _filter_raw_records(raw_records, reached)
    out = []
    for path in sorted(entries):
        old_entry, new_entry = entries[path]
        parse_toml = is_robot_config(path) or path in reached()
        out.extend(pair_findings(path, old_entry, new_entry,
                                 read_blob=read_blob, parse_toml=parse_toml))
    return out


def _check_commits(pinned, rev_args, require_shared_base=None, seen=None,
                   blobs=None, reach=None):
    """Judge every un-trailered commit in `rev_args` using a single NUL-framed
    `git log` (and one batched `diff-tree --stdin` for any merge commits)."""
    if (require_shared_base is not None
            and (not require_shared_base
                 or require_shared_base.startswith(("-", "^"))
                 or any(tok in require_shared_base
                        for tok in ("..", "^@", "^!", "^-", ":")))):
        git("merge-base", require_shared_base, "HEAD")
    raw_log = git_bytes(
        *pinned, "log", "--reverse", *DIFF_FLAGS,
        "--root", "--no-show-signature", "--diff-merges=off",
        "--encoding=UTF-8",
        "--format=format:COMMIT %H %P%x00%B%x00",
        *rev_args, "--")
    commits = parse_log_stream(raw_log)
    if require_shared_base is not None and (
            not commits or any(not parents for _, parents, _, _ in commits)):
        # A non-empty `base..HEAD` whose commits all have at least one parent
        # in the finite DAG must have a minimal commit whose parent lies in
        # `anc(base)`, proving shared history without a separate `merge-base`.
        # Otherwise (empty range, root commit, or shallow boundary) verify it.
        git("merge-base", require_shared_base, "HEAD")
    unchecked = []
    for commit, parents, has_trailer, raw_records in commits:
        if seen is not None:
            if commit in seen:
                continue
            seen.add(commit)
        if not has_trailer:
            unchecked.append((commit, parents, raw_records))
    if not unchecked:
        return []
    merge_queries = [
        (commit, parent)
        for commit, parents, _ in unchecked
        if len(parents) > 1
        for parent in parents
    ]
    merge_diffs = (batch_diff_tree(pinned, merge_queries)
                   if merge_queries else {})
    own_blobs = blobs is None
    if own_blobs:
        blobs = BlobBatch()
    try:
        if reach is None:
            reach = Reach(pinned, read_blob=blobs.read)
        found = []
        for commit, parents, raw_records in unchecked:
            if len(parents) > 1:
                parent_raws = [merge_diffs[(commit, parent)]
                               for parent in parents]
                findings = merge_findings(pinned, commit, parents, reach,
                                          parent_raws=parent_raws,
                                          read_blob=blobs.read)
            else:
                findings = commit_findings(pinned, commit, parents, reach,
                                           raw_records=raw_records,
                                           read_blob=blobs.read)
            for path, what in findings:
                found.append(f"{commit[:12]} {path}: {what}")
        return found
    finally:
        if own_blobs:
            blobs.close()


def parse_pre_push_lines(text):
    """Parse git pre-push stdin `<local_ref> <local_oid> <remote_ref> <remote_oid>`
    lines into `(local_ref, local_oid, remote_ref, remote_oid)` tuples. Splits
    from the right so local revision expressions containing spaces (such as
    `HEAD^{/a note}`) are preserved, and fails closed on blank, truncated,
    extra-field, tab/padding, mixed-length, or non-hex lines."""
    updates = []
    for lineno, line in enumerate(text.splitlines(), 1):
        if "\t" in line or "\r" in line:
            raise CannotCheck(
                f"--pre-push: malformed stdin line {lineno}: {line!r}")
        parts = line.rsplit(" ", 3)
        if len(parts) != 4 or any(not part for part in parts):
            raise CannotCheck(
                f"--pre-push: malformed stdin line {lineno}: {line!r}")
        local_ref, local_oid, remote_ref, remote_oid = parts
        if local_ref != local_ref.strip():
            raise CannotCheck(
                f"--pre-push: malformed stdin line {lineno}: {line!r}")
        local_oid = local_oid.lower()
        remote_oid = remote_oid.lower()
        if (not OID_RE.fullmatch(local_oid) or
                not OID_RE.fullmatch(remote_oid) or
                len(local_oid) != len(remote_oid)):
            raise CannotCheck(
                f"--pre-push: invalid object id on line {lineno}: {line!r}")
        updates.append((local_ref, local_oid, remote_ref, remote_oid))
    return updates


def _is_zero_oid(oid):
    return set(oid) == {"0"}


def _try_resolve_commit(rev):
    proc = subprocess.run(
        ["git", "rev-parse", "--verify", "--quiet", "--end-of-options",
         f"{rev}^{{commit}}"],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        check=False)
    return proc.stdout.strip() if proc.returncode == 0 else None


def _resolve_commit(rev, label):
    oid = _try_resolve_commit(rev)
    if oid is None:
        raise CannotCheck(f"--pre-push: {label} ({rev}) is not a commit")
    return oid


def _require_shared_history(base, commit, label):
    proc = subprocess.run(
        ["git", "merge-base", base, commit],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        check=False)
    if proc.returncode == 0:
        return
    detail = proc.stderr.strip() or (
        f"no common history between {label} ({commit[:12]}) and {base[:12]}"
        if proc.returncode == 1 else f"git merge-base exited {proc.returncode}")
    raise CannotCheck(f"--pre-push: {detail}")


def _resolve_remote_main(remote):
    candidates = []
    if remote:
        remotes = set(git("remote").splitlines())
        if remote in remotes:
            candidates.append(f"refs/remotes/{remote}/main")
    if "refs/remotes/origin/main" not in candidates:
        candidates.append("refs/remotes/origin/main")
    for ref in candidates:
        oid = _try_resolve_commit(ref)
        if oid is not None:
            return oid
    wanted = " or ".join(candidates)
    raise CannotCheck(
        f"--pre-push: no remote main branch ({wanted}) shows which commits "
        f"are new; fetch first")


def check(base=None):
    """Every finding not covered by a trailer in base..HEAD (with shared
    history), or with no base in the commits reachable from HEAD that no
    branch of the remote `origin` holds (CannotCheck when it has none)."""
    pinned = pinned_git()
    if base is None:
        # `refs/remotes/origin` matches whole segments: refs/remotes/origin/*
        # (nested names included), never refs/remotes/origin2/*.
        held = sorted(set(git("for-each-ref", "--format=%(objectname)",
                              "refs/remotes/origin").split()))
        if not held:
            raise CannotCheck(
                "--unpushed: no remote-tracking branch of origin shows which "
                "commits are new (another remote's, a peer's, has met no CI); "
                "fetch origin, or pass --base <rev>")
        return _check_commits(pinned, ["HEAD", "--not", *held])
    return _check_commits(pinned, ["HEAD", "--not", base],
                          require_shared_base=base)


def check_pre_push(stdin_text, remote=None):
    """Check every pushed ref's new commits from git pre-push stdin lines.

    Deletions (all-zero local OID) are skipped. Empty stdin returns no
    findings (git passes no lines when nothing is being pushed, such as
    "Everything up-to-date"; `--pre-push` never falls back to judging HEAD).
    Existing remote refs check `<remote_oid>..<local_commit>` when
    `<remote_oid>` is present locally as a commit, requiring shared history;
    new remote refs (all-zero remote OID) or unfetched remote OIDs check
    `<remote>/main..<local_commit>` (falling back to `origin/main`, failing
    closed if absent or unrelated)."""
    pinned = pinned_git()
    updates = parse_pre_push_lines(stdin_text)
    if not updates:
        return []

    remote_main = None
    seen = set()
    found = []
    blobs = BlobBatch()
    try:
        reach = Reach(pinned, read_blob=blobs.read)
        for local_ref, local_oid, _remote_ref, remote_oid in updates:
            if _is_zero_oid(local_oid):
                continue
            local_commit = _resolve_commit(local_oid, local_ref)
            base = None
            if not _is_zero_oid(remote_oid):
                base = _try_resolve_commit(remote_oid)
            if base is None:
                if remote_main is None:
                    remote_main = _resolve_remote_main(remote)
                base = remote_main
            _require_shared_history(base, local_commit, local_ref)
            found.extend(_check_commits(
                pinned, [local_commit, "--not", base],
                seen=seen, blobs=blobs, reach=reach))
        return found
    finally:
        blobs.close()


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    which = parser.add_mutually_exclusive_group(required=True)
    which.add_argument("--base",
                       help="check the commits since the merge base with this")
    which.add_argument("--unpushed", action="store_true",
                       help="check the commits on no branch of origin")
    which.add_argument("--pre-push", action="store_true",
                       help="read git pre-push ref lines from stdin and check "
                            "each pushed ref's new commits")
    parser.add_argument("--remote",
                        help="remote name git passed to pre-push "
                             "(with --pre-push)")
    args = parser.parse_args(argv)
    if args.remote is not None and not args.pre_push:
        parser.error("--remote requires --pre-push")
    # `bazel run` starts it in the runfiles directory; the repository to
    # judge is the workspace bazel ran in (a robot repository's prepush.sh).
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if workspace:
        try:
            os.chdir(workspace)
        except OSError as error:
            print(f"check_commissioning: {error}", file=sys.stderr)
            return 2
    try:
        if args.pre_push:
            found = check_pre_push(sys.stdin.read(), remote=args.remote)
        else:
            found = check(args.base)
    except CannotCheck as error:
        print(f"check_commissioning: {error}", file=sys.stderr)
        return 2
    except subprocess.CalledProcessError as error:
        stderr = (error.stderr.decode("utf-8", "replace")
                  if isinstance(error.stderr, bytes) else error.stderr)
        print(f"check_commissioning: git {' '.join(error.cmd[1:])}: "
              f"{stderr.strip()}", file=sys.stderr)
        return 2
    for line in found:
        print(line)
    if found:
        print(f"check_commissioning: RULES.md 4: only a person commissions a "
              f"robot or changes a CAN id or bus, in a commit carrying the "
              f"trailer `{TRAILER}: <name>` (docs/BRINGUP.md "
              f"\"Human commissioning\"); a person also adds it to a commit "
              f"that moves, renames or adds a whole config, or re-points an "
              f"`include` or subsystem config path/defaults")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
