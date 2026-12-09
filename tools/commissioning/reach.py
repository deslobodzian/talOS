"""Config pointer and tracked-symlink reachability resolver (`Reach`).

Depends on `.toml_guard` and `.git_stream`. Determines which files outside the
default non-exempt `*.toml` set are still reached by a revision's robot configs
via `include`, `[[subsystems]]` `path`/`defaults`, `[subsystem] defaults`, or
tracked file/directory symlinks.
"""

import posixpath

from . import git_stream
from .toml_guard import (
    REGULAR_MODES,
    SYMLINK_MODE,
    is_exempt_path,
    is_robot_config,
    pointer_targets,
    tomllib,
)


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
        self._read_blob = (
            read_blob
            if read_blob is not None
            else lambda oid: git_stream.git_bytes("cat-file", "blob", oid)
        )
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
            raw = git_stream.git_bytes(*self.pinned, "ls-tree", "-r", "-z",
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
