"""Git subprocess I/O, NUL-framed stream parsers, `BlobBatch`, and ref resolution.

Depends only on `.toml_guard` and the Python standard library. Provides pinned
git invocation (`pinned_git`, guarding git >= 2.40, `tomllib`, and empty
`info/attributes`), lazy `git cat-file --batch` blob reading (`BlobBatch`),
fail-closed parsers for NUL-delimited `diff-tree`, `log`, and `ls-tree`
streams, and `--pre-push` stdin parsing and ref resolution.
"""

import os
import re
import subprocess

from .toml_guard import (
    SYMLINK_MODE,
    CannotCheck,
    has_commissioned_by_trailer,
    is_exempt_path,
    is_robot_config,
    tomllib,
)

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
_BATCH_CLOSE_TIMEOUT_S = 5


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
                proc.wait(timeout=_BATCH_CLOSE_TIMEOUT_S)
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
