#!/usr/bin/env python3
"""config_directory_check.py STAMP OWNER DIRECTORY CARRIERS [DIRECTORY CARRIERS]...

The build step of a talos_sim's or talos_graph_test's _talos_config_sources
(bundle.bzl) for each generated directory (tree artifact) its runfiles carry,
with CARRIERS the labels of the targets (data, nodes, hardware node, launcher)
that brought it: analysis cannot see a directory's files, and a config can name
a file in one. Fails, naming each with what brought it, when a directory holds
a file or link named *.toml in any case (config load reads only .toml names as
configs): tools/check_commissioning.py judges only committed configs
(AGENTS.md, REQ-DEV-33). Otherwise writes STAMP. Links are followed; a link
loop fails.
"""

import os
import sys


def _scan_directory(root_dir):
    """Yield paths of *.toml entries (case-insensitive), following symlinks
    and failing on symlink loops."""
    found = []
    ancestors = set()

    def _walk(cur_dir):
        st = os.stat(cur_dir)
        key = (st.st_dev, st.st_ino)
        if key != (0, 0):
            if key in ancestors:
                raise OSError(f"symlink loop detected at {cur_dir}")
            ancestors.add(key)
        try:
            with os.scandir(cur_dir) as it:
                entries = sorted(it, key=lambda e: e.name)
            for entry in entries:
                path = os.path.join(cur_dir, entry.name)
                if entry.is_dir(follow_symlinks=True):
                    _walk(path)
                elif entry.name.lower().endswith(".toml"):
                    found.append(path.replace(os.sep, "/"))
        finally:
            if key != (0, 0):
                ancestors.discard(key)

    _walk(root_dir)
    return found


def main(argv):
    if len(argv) < 4 or len(argv) % 2 != 0:
        sys.stderr.write(
            "usage: config_directory_check.py STAMP OWNER DIRECTORY CARRIERS "
            "[DIRECTORY CARRIERS]...\n"
        )
        return 2
    stamp = argv[0]
    owner = argv[1]
    pairs = list(zip(argv[2::2], argv[3::2]))
    report = []
    for directory, carriers in pairs:
        try:
            matches = _scan_directory(directory)
        except OSError as exc:
            sys.stderr.write(f"{owner}: cannot scan {directory}: {exc}\n")
            return 1
        for match in matches:
            report.append(f"{match}, brought by {carriers}")
    if report:
        sys.stderr.write(
            f"{owner}: a generated directory in its runfiles holds a .toml "
            "file, a config file no check judged: tools/check_commissioning.py "
            "judges only committed .toml files, so it could carry "
            "commissioned = true or physical CAN ids (AGENTS.md, REQ-DEV-33); "
            "commit config files as source files:\n"
            + "\n".join(report)
            + "\n"
        )
        return 1
    parent = os.path.dirname(stamp)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(stamp, "wb"):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
