"""Commit, merge, range, and pre-push commissioning evaluation engine.

Top internal layer of `tools/commissioning`: depends on `.toml_guard`,
`.git_stream`, and `.reach`. Loads git blob entries as TOML (failing closed on
non-regular modes, invalid UTF-8, or invalid TOML), evaluates single-parent
and merge commits, and drives `--base`, `--unpushed`, and `--pre-push` checks.
"""

from . import git_stream
from .reach import Reach
from .toml_guard import (
    REGULAR_MODES,
    CannotCheck,
    compare_guarded,
    compare_merge_guarded,
    extract_guarded,
    is_robot_config,
    tomllib,
)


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
           else git_stream.git_bytes("cat-file", "blob", oid))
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


def merge_findings(pinned, commit, parents, reach, parent_raws=None,
                   read_blob=None):
    """The merge's own changes to guarded TOML keys."""
    reached = lambda: reach.union([commit, *parents])  # noqa: E731
    if parent_raws is None:
        per_parent = [
            git_stream.changed_toml_entries(pinned, parent, commit, reached)
            for parent in parents
        ]
    else:
        per_parent = [
            git_stream._filter_raw_records(records, reached)
            for records in parent_raws
        ]
    paths = sorted({path for entries in per_parent for path in entries})
    if not paths:
        return []

    def is_config(path):
        return is_robot_config(path) or path in reached()

    if len(parents) == 2:
        bases = git_stream.merge_bases(parents[0], parents[1])
        if len(bases) == 1:
            base_rev = bases[0]
            base_entries = git_stream.tree_entries(pinned, base_rev, paths)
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
        entries = git_stream.changed_toml_entries(
            pinned, parent, commit, reached)
    else:
        entries = git_stream._filter_raw_records(raw_records, reached)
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
        git_stream.git("merge-base", require_shared_base, "HEAD")
    raw_log = git_stream.git_bytes(
        *pinned, "log", "--reverse", *git_stream.DIFF_FLAGS,
        "--root", "--no-show-signature", "--diff-merges=off",
        "--encoding=UTF-8",
        "--format=format:COMMIT %H %P%x00%B%x00",
        *rev_args, "--")
    commits = git_stream.parse_log_stream(raw_log)
    if require_shared_base is not None and (
            not commits or any(not parents for _, parents, _, _ in commits)):
        # A non-empty `base..HEAD` whose commits all have at least one parent
        # in the finite DAG must have a minimal commit whose parent lies in
        # `anc(base)`, proving shared history without a separate `merge-base`.
        # Otherwise (empty range, root commit, or shallow boundary) verify it.
        git_stream.git("merge-base", require_shared_base, "HEAD")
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
    merge_diffs = (git_stream.batch_diff_tree(pinned, merge_queries)
                   if merge_queries else {})
    own_blobs = blobs is None
    if own_blobs:
        blobs = git_stream.BlobBatch()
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


def check(base=None):
    """Every finding not covered by a trailer in base..HEAD (with shared
    history), or with no base in the commits reachable from HEAD that no
    branch of the remote `origin` holds (CannotCheck when it has none)."""
    pinned = git_stream.pinned_git()
    if base is None:
        # `refs/remotes/origin` matches whole segments: refs/remotes/origin/*
        # (nested names included), never refs/remotes/origin2/*.
        held = sorted(set(git_stream.git(
            "for-each-ref", "--format=%(objectname)",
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
    pinned = git_stream.pinned_git()
    updates = git_stream.parse_pre_push_lines(stdin_text)
    if not updates:
        return []

    remote_main = None
    seen = set()
    found = []
    blobs = git_stream.BlobBatch()
    try:
        reach = Reach(pinned, read_blob=blobs.read)
        for local_ref, local_oid, _remote_ref, remote_oid in updates:
            if git_stream._is_zero_oid(local_oid):
                continue
            local_commit = git_stream._resolve_commit(local_oid, local_ref)
            base = None
            if not git_stream._is_zero_oid(remote_oid):
                base = git_stream._try_resolve_commit(remote_oid)
            if base is None:
                if remote_main is None:
                    remote_main = git_stream._resolve_remote_main(remote)
                base = remote_main
            git_stream._require_shared_history(base, local_commit, local_ref)
            found.extend(_check_commits(
                pinned, [local_commit, "--not", base],
                seen=seen, blobs=blobs, reach=reach))
        return found
    finally:
        blobs.close()
