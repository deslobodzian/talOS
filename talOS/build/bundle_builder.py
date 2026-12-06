#!/usr/bin/env python3
"""Assembles a relocatable Talos bundle directory."""

import argparse
import filecmp
import hashlib
import json
import os
import re
import shlex
import shutil
import stat
import struct
import sys


def make_executable(path):
    mode = os.stat(path).st_mode
    os.chmod(path, mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def make_writable(path):
    if os.path.isdir(path) and not os.path.islink(path):
        os.chmod(path, os.stat(path).st_mode | stat.S_IWUSR)
        for root, dirs, files in os.walk(path):
            for d in dirs:
                p = os.path.join(root, d)
                os.chmod(p, os.stat(p).st_mode | stat.S_IWUSR)
            for f in files:
                p = os.path.join(root, f)
                if not os.path.islink(p):
                    os.chmod(p, os.stat(p).st_mode | stat.S_IWUSR)
    elif os.path.exists(path) and not os.path.islink(path):
        os.chmod(path, os.stat(path).st_mode | stat.S_IWUSR)


def safe_copy(src, dest):
    parent = os.path.dirname(dest)
    if parent and os.path.exists(parent):
        make_writable(parent)
    if os.path.islink(dest) or os.path.exists(dest):
        make_writable(dest)
        if os.path.isdir(dest) and not os.path.islink(dest):
            shutil.rmtree(dest)
        else:
            os.remove(dest)
    if parent:
        os.makedirs(parent, exist_ok=True)
    if os.path.isdir(src):  # a tree artifact, e.g. talos_messages' Python
        shutil.copytree(src, dest, symlinks=False)
    else:
        shutil.copy2(src, dest, follow_symlinks=True)
    make_writable(dest)


# Where a bundle holds the Python runtimes its nodes share, by repository.
RUNTIME_DIR = "python"

# Test-only PyPI distributions pulled in transitively by gtsam's wheel metadata
# (talOS/python/requirements.txt, REQ-OPS-48). Robot bundles never run pytest;
# omitting their external site-packages directories saves ~7 MB per Python node
# that depends on gtsam without touching user code (_main/) or runtime stdlib.
TEST_ONLY_WHEELS = frozenset({
    "pytest",
    "pluggy",
    "iniconfig",
    "pygments",
    "packaging",
})
TEST_ONLY_SITE_ENTRIES = TEST_ONLY_WHEELS | frozenset({"_pytest"})


def is_test_only_wheel_file(rf_rel, runtimes):
    """True when `rf_rel` belongs to one of TEST_ONLY_WHEELS inside an external
    wheel repository's site-packages/ directory (never _main user code and
    never a Python runtime's own repository)."""
    parts = rf_rel.split(os.sep)
    if len(parts) < 3:
        return False
    repo = parts[0]
    if repo == "_main" or repo in runtimes or parts[1] != "site-packages":
        return False
    entry = parts[2]
    if entry in TEST_ONLY_SITE_ENTRIES:
        return True
    if entry.endswith(".dist-info"):
        dist = entry.split("-", 1)[0].lower().replace("_", "-")
        if dist in TEST_ONLY_WHEELS:
            return True
    # pytest's wheel also ships top-level py.py beside pytest/ and _pytest/.
    if entry == "py.py" and "+pip+" in repo and "_pytest_" in repo:
        return True
    return False


def write_exec_script(dest, target, note):
    """Writes `dest` as a script that execs `target` (a path in the bundle)
    by its path relative to `dest`, so the bundle runs wherever it is
    installed. The exec keeps the pid, and the target runs as its own file:
    an interpreter finds its library from where it is."""
    rel = os.path.relpath(target, os.path.dirname(dest))
    if os.path.lexists(dest):
        make_writable(dest)
        os.remove(dest)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    with open(dest, "w", encoding="utf-8") as f:
        f.write("#!/bin/sh\n"
                f"# {note}\n"
                f'exec "$(dirname "$0")"/{shlex.quote(rel)} "$@"\n')
    make_executable(dest)


def link_target(rf_rel, link):
    """The runfile a link at `rf_rel` to `link` (relative to the link's
    directory in the runfiles tree) names, as a runfiles-relative path."""
    return os.path.normpath(os.path.join(os.path.dirname(rf_rel), link))


def stage_link(name, dest, rf_rel, link, target, bundle_root):
    """Stages the runfile `rf_rel` at `dest`, a link Bazel declared to `link`
    whose target the bundle holds at `target`, without a symlink.

    Bazel may restore a tree artifact from its cache with every symlink in
    it replaced by a copy of its target, so the bundle holds none and runs
    the same either way. An executable is staged as a script that execs its
    target where the bundle holds it: an interpreter finds its library from
    its own location, so a copy of it elsewhere would not run (a py_binary
    venv's bin/python3; the node's stage-2 bootstrap then adds the venv's
    site-packages itself). Any other file is staged as a copy."""
    real_root = os.path.realpath(bundle_root)
    real_target = os.path.realpath(target)
    if not (real_target.startswith(real_root + os.sep)
            and os.path.isfile(real_target)):
        sys.exit(f"bundle: node '{name}': runfile {rf_rel} links to {link}, "
                 "which the bundle does not hold")
    if not os.access(real_target, os.X_OK):
        safe_copy(real_target, dest)
        return
    write_exec_script(dest, real_target,
                      f"{rf_rel} -> {link}, kept out of the bundle as a link.")


def is_executable_file(path):
    """A regular file (a directory's X bit means search) that may run."""
    return os.path.isfile(path) and os.access(path, os.X_OK)


def runtime_repositories(files, links):
    """The repositories of a Python node's runfiles that hold its
    interpreter: those a declared link (a venv's bin/python3) names an
    executable file in. `files` maps each staged runfile to its source;
    `links` lists (runfile, link) pairs."""
    repos = set()
    for rf_rel, link in links:
        target = link_target(rf_rel, link)
        repo = target.split(os.sep, 1)[0]
        if (repo not in ("_main", os.pardir) and target in files
                and is_executable_file(files[target])):
            repos.add(repo)
    return repos


def unselected_runtimes(files, runtimes):
    """The repositories of `files` that hold an interpreter, an executable
    bin/python3, which no venv link selected (`runtimes`). Such a runtime
    would be staged whole in the node's runfiles, beside the bundle's one
    copy of it."""
    return sorted({rf_rel.split(os.sep, 1)[0] for rf_rel, src in files.items()
                   if rf_rel.split(os.sep, 1)[1:] == [os.path.join("bin", "python3")]
                   and rf_rel.split(os.sep, 1)[0] not in runtimes
                   and is_executable_file(src)})


def stage_runtime_file(name, src, rf_rel, dest, staged_from):
    """Stages a runtime's file at `dest` in the bundle's one runtime
    directory, once for every node that carries it. `staged_from` maps each
    staged destination to its (source, node). A later node's file from the
    same source is the same file; one from another source must have the
    same bytes, or the build exits: one directory cannot serve both."""
    seen = staged_from.get(dest)
    if seen is None:
        safe_copy(src, dest)
        staged_from[dest] = (src, name)
        return
    first_src, first = seen
    if src == first_src:
        return
    if not (os.path.isfile(src) and os.path.isfile(dest)):
        return  # a tree artifact; filecmp compares only files
    if not filecmp.cmp(src, dest, shallow=False):
        repo = rf_rel.split(os.sep, 1)[0]
        sys.exit(f"bundle: nodes '{first}' and '{name}' carry different "
                 f"Python runtimes named {repo} ({rf_rel} differs)")


def alias_interpreter_copies(interpreter):
    """Restages every other executable file of `interpreter`'s directory
    with its exact bytes (rules_python's runfiles copy it as python,
    python3 and python3.11) as a script that execs it, so the bundle holds
    the interpreter once."""
    size = os.path.getsize(interpreter)
    bin_dir = os.path.dirname(interpreter)
    for entry in sorted(os.listdir(bin_dir)):
        path = os.path.join(bin_dir, entry)
        if (path != interpreter and os.path.isfile(path)
                and os.access(path, os.X_OK)
                and os.path.getsize(path) == size
                and filecmp.cmp(path, interpreter, shallow=False)):
            write_exec_script(path, interpreter,
                              f"{entry}: the interpreter, held once as "
                              f"{os.path.basename(interpreter)}.")


class ElfParseError(Exception):
    """Raised when a file starting with the ELF magic cannot be parsed."""


_ELF_ET_REL = 1
_ELF_ET_EXEC = 2
_ELF_ET_DYN = 3
_ELF_PT_LOAD = 1
_ELF_PT_DYNAMIC = 2
_ELF_DT_NULL = 0
_ELF_DT_NEEDED = 1
_ELF_DT_STRTAB = 5
_ELF_DT_STRSZ = 10
_ELF_DT_AUXILIARY = 0x7FFFFFFD
_ELF_DT_FILTER = 0x7FFFFFFF
_ELF_PN_XNUM = 0xFFFF

# Shared libraries of a Linux CPython runtime that a statically-linked python3
# binary (rules_python's python-build-standalone) ships unused beside it. Never
# matches macOS .dylib files.
LIBPYTHON_SO_RE = re.compile(r"^libpython3(?:\.\d+)?\.so(?:\.\d+)*$")


def _is_libpython_needed(soname):
    return soname.rsplit("/", 1)[-1].startswith("libpython")


def elf_needed_libraries(path):
    """Returns the dynamic dependency names (DT_NEEDED / DT_AUXILIARY /
    DT_FILTER) of an ELF file, or None when `path` is not an ELF file.
    Raises ElfParseError on any malformed or unsupported ELF structure so
    callers fail closed."""
    with open(path, "rb") as f:
        ident = f.read(16)
        if len(ident) < 4 or ident[:4] != b"\x7fELF":
            return None
        if len(ident) < 16:
            raise ElfParseError(f"{path}: truncated ELF ident")
        ei_class, ei_data, ei_version = ident[4], ident[5], ident[6]
        if ei_class not in (1, 2) or ei_data not in (1, 2) or ei_version != 1:
            raise ElfParseError(
                f"{path}: unsupported ELF header "
                f"(class={ei_class}, data={ei_data}, version={ei_version})")
        endian = "<" if ei_data == 1 else ">"
        is64 = ei_class == 2
        f.seek(0, os.SEEK_END)
        file_size = f.tell()
        f.seek(16)
        if is64:
            ehdr_size = 64
            hdr = f.read(48)
            if len(hdr) < 48:
                raise ElfParseError(f"{path}: truncated ELF64 header")
            (e_type, _e_machine, _e_version, _e_entry, e_phoff, _e_shoff,
             _e_flags, _e_ehsize, e_phentsize, e_phnum) = struct.unpack(
                endian + "HHIQQQIHHH", hdr[:42])
            min_phent = 56
        else:
            ehdr_size = 52
            hdr = f.read(36)
            if len(hdr) < 36:
                raise ElfParseError(f"{path}: truncated ELF32 header")
            (e_type, _e_machine, _e_version, _e_entry, e_phoff, _e_shoff,
             _e_flags, _e_ehsize, e_phentsize, e_phnum) = struct.unpack(
                endian + "HHIIIIIHHH", hdr[:30])
            min_phent = 32
        if e_type == _ELF_ET_REL:
            return []
        if e_type not in (_ELF_ET_EXEC, _ELF_ET_DYN):
            raise ElfParseError(f"{path}: unsupported ELF type {e_type}")
        if e_phnum == _ELF_PN_XNUM:
            raise ElfParseError(f"{path}: extended phnum unsupported")
        if e_phnum == 0:
            return []
        if (e_phoff < ehdr_size or e_phentsize < min_phent
                or e_phoff + e_phnum * e_phentsize > file_size):
            raise ElfParseError(f"{path}: invalid program header table")
        loads = []
        dynamic = None
        f.seek(e_phoff)
        ph_data = f.read(e_phnum * e_phentsize)
        if len(ph_data) != e_phnum * e_phentsize:
            raise ElfParseError(f"{path}: truncated program header table")
        for i in range(e_phnum):
            ent = ph_data[i * e_phentsize : i * e_phentsize + min_phent]
            if is64:
                (p_type, _p_flags, p_offset, p_vaddr, _p_paddr, p_filesz,
                 _p_memsz, _p_align) = struct.unpack(endian + "IIQQQQQQ", ent)
            else:
                (p_type, p_offset, p_vaddr, _p_paddr, p_filesz, _p_memsz,
                 _p_flags, _p_align) = struct.unpack(endian + "IIIIIIII", ent)
            if p_type == _ELF_PT_LOAD:
                loads.append((p_vaddr, p_offset, p_filesz))
            elif p_type == _ELF_PT_DYNAMIC:
                if dynamic is not None:
                    raise ElfParseError(f"{path}: multiple PT_DYNAMIC segments")
                dynamic = (p_offset, p_filesz)
        if dynamic is None:
            return []
        dyn_offset, dyn_filesz = dynamic
        entry_size = 16 if is64 else 8
        if (dyn_offset < ehdr_size or dyn_filesz < entry_size
                or dyn_offset + dyn_filesz > file_size):
            raise ElfParseError(f"{path}: invalid PT_DYNAMIC bounds")
        f.seek(dyn_offset)
        dyn_data = f.read(dyn_filesz)
        if len(dyn_data) != dyn_filesz:
            raise ElfParseError(f"{path}: truncated PT_DYNAMIC")
        entry_fmt = endian + ("qQ" if is64 else "iI")
        needed_offsets = []
        strtab_vaddr = None
        strsz = None
        saw_null = False
        for off in range(0, len(dyn_data) - entry_size + 1, entry_size):
            d_tag, d_val = struct.unpack_from(entry_fmt, dyn_data, off)
            if d_tag == _ELF_DT_NULL:
                saw_null = True
                break
            if d_tag in (_ELF_DT_NEEDED, _ELF_DT_AUXILIARY, _ELF_DT_FILTER):
                needed_offsets.append(d_val)
            elif d_tag == _ELF_DT_STRTAB:
                strtab_vaddr = d_val
            elif d_tag == _ELF_DT_STRSZ:
                strsz = d_val
        if not saw_null:
            raise ElfParseError(f"{path}: PT_DYNAMIC missing DT_NULL")
        if not needed_offsets:
            return []
        if strtab_vaddr is None or strsz is None:
            raise ElfParseError(
                f"{path}: DT_NEEDED without DT_STRTAB/DT_STRSZ")
        strtab_offset = None
        for p_vaddr, p_offset, p_filesz in loads:
            if (p_vaddr <= strtab_vaddr
                    and strtab_vaddr + strsz <= p_vaddr + p_filesz):
                strtab_offset = p_offset + (strtab_vaddr - p_vaddr)
                break
        if strtab_offset is None or strtab_offset + strsz > file_size:
            raise ElfParseError(f"{path}: DT_STRTAB outside PT_LOAD")
        f.seek(strtab_offset)
        strtab = f.read(strsz)
        if len(strtab) != strsz:
            raise ElfParseError(f"{path}: truncated DT_STRTAB")
        needed = []
        for off in needed_offsets:
            if off >= strsz:
                raise ElfParseError(
                    f"{path}: DT_NEEDED offset {off} out of range ({strsz})")
            end = strtab.find(b"\x00", off)
            if end == -1:
                raise ElfParseError(f"{path}: unterminated DT_NEEDED string")
            needed.append(
                strtab[off:end].decode("utf-8", errors="surrogateescape"))
        return needed


def strip_unused_libpython(out_dir, interpreters):
    """Removes `libpython3*.so*` from each bundled Linux Python runtime's
    `lib/` when every interpreter of that runtime is an ELF binary that does
    not list `libpython*` in its dynamic dependencies and no other ELF binary
    or shared library in the bundle needs `libpython*`.

    Checks static ELF `DT_NEEDED`/`DT_AUXILIARY`/`DT_FILTER` entries only; a
    native embedder that calls `dlopen("libpython...")` by name at runtime is
    not detected statically (talOS has none). Fails closed: non-ELF runtimes
    (macOS Mach-O / `.dylib`), dynamically linked Python runtimes, bundles with
    any extension needing `libpython*`, and any unparseable ELF file leave
    `libpython3*.so*` untouched (REQ-OPS-48)."""
    if not interpreters:
        return
    runtime_root = os.path.join(out_dir, RUNTIME_DIR)
    by_repo = {}
    for interp in sorted(interpreters):
        rel = os.path.relpath(interp, runtime_root)
        parts = rel.split(os.sep)
        if parts and parts[0] not in (os.curdir, os.pardir):
            by_repo.setdefault(parts[0], []).append(interp)

    all_candidates = set()
    for repo, repo_interps in sorted(by_repo.items()):
        lib_dir = os.path.join(runtime_root, repo, "lib")
        if not os.path.isdir(lib_dir):
            continue
        candidates = {
            os.path.join(lib_dir, entry)
            for entry in os.listdir(lib_dir)
            if LIBPYTHON_SO_RE.match(entry)
            and os.path.isfile(os.path.join(lib_dir, entry))
        }
        if not candidates:
            continue
        try:
            for interp in repo_interps:
                needed = elf_needed_libraries(interp)
                if needed is None or any(_is_libpython_needed(n) for n in needed):
                    candidates = set()
                    break
        except ElfParseError:
            continue
        all_candidates.update(candidates)

    if not all_candidates:
        return

    for root, _, files in os.walk(out_dir):
        for fn in files:
            path = os.path.join(root, fn)
            if path in all_candidates or not os.path.isfile(path):
                continue
            try:
                needed = elf_needed_libraries(path)
            except ElfParseError:
                return
            if needed and any(_is_libpython_needed(n) for n in needed):
                return

    for path in sorted(all_candidates):
        make_writable(path)
        os.remove(path)


def parse_repo_mappings(paths):
    """Reads Bazel 3-column CSV `_repo_mapping` files into
    `{target_canonical: [target_apparent, ...]}` for mappings visible from the
    main repository (`source_canonical == ""`), preserving order."""
    by_canonical = {}
    for path in paths:
        if not path or not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as f:
            for line in f:
                parts = line.rstrip("\r\n").split(",")
                if len(parts) != 3:
                    continue
                source, apparent, canonical = parts
                if source == "" and apparent and canonical:
                    names = by_canonical.setdefault(canonical, [])
                    if apparent not in names:
                        names.append(apparent)
    return by_canonical


def parse_apparent_repos(entries, canonical_to_apparent=None):
    """Merges `apparent=canonical` pairs (from `--apparent-repo`) into
    `{canonical: [apparent, ...]}`."""
    by_canonical = {} if canonical_to_apparent is None else canonical_to_apparent
    for entry in entries:
        apparent, sep, canonical = entry.partition("=")
        if not sep or not apparent or not canonical:
            sys.exit(f"bundle: invalid --apparent-repo value {entry!r}; "
                     "expected apparent=canonical")
        names = by_canonical.setdefault(canonical, [])
        if apparent not in names:
            names.append(apparent)
    return by_canonical


def node_targets(node, canonical_to_apparent=None):
    """Every label the robot config may name `node` by."""
    targets = []
    for label in (node["target"], node.get("label")):
        if not label:
            continue
        targets.append(label)
        if label.startswith("@"):
            repo, package = label.lstrip("@").split("//", 1)
            # The config uses an apparent repository name; node metadata uses
            # Bazel's canonical repository name. Preserve both spellings.
            if repo == "" or repo == "_main":
                targets.append(f"//{package}")
                if canonical_to_apparent and "_main" in canonical_to_apparent:
                    for apparent in canonical_to_apparent["_main"]:
                        targets.append(f"@{apparent}//{package}")
            elif canonical_to_apparent and repo in canonical_to_apparent:
                for apparent in canonical_to_apparent[repo]:
                    targets.append(f"@{apparent}//{package}")
            else:
                targets.append("@" + repo.split("+", 1)[0].split("~", 1)[0]
                               + "//" + package)
        elif label.startswith("//") and canonical_to_apparent and "_main" in canonical_to_apparent:
            package = label[2:]
            for apparent in canonical_to_apparent["_main"]:
                targets.append(f"@{apparent}//{package}")
    return list(dict.fromkeys(targets))


def check_nodes(spec, resolved, canonical_to_apparent=None):
    """Exits unless the bundle's nodes are exactly the ones its config
    launches. `resolved` is the configuration resolver's JSON for the config:
    `nodes` holds every subsystem's node (the generated manifest's NODES), and
    the effective [robot] table's `hardware_node` names the bridge, the
    launcher's default `spec["default_hardware_node"]` when it is unset. The
    launcher finds a node's binary by label and, failing that, by the node's
    name, so a node missing here either stops the robot at boot or silently
    runs another binary of that name: the default bridge in place of a
    [robot] hardware_node, say."""
    hardware = resolved["effective"].get("robot", {}).get("hardware_node")
    if not isinstance(hardware, str):  # as the launcher reads it
        hardware = spec["default_hardware_node"]
    launched = set(resolved["nodes"]) | {hardware}
    bundled = [(node.get("label") or node["target"],
                node_targets(node, canonical_to_apparent))
               for node in spec["nodes"]]
    missing = sorted(label for label in launched
                     if not any(label in targets for _, targets in bundled))
    extra = sorted(label for label, targets in bundled
                   if launched.isdisjoint(targets))
    if missing or extra:
        sys.exit("\n".join(
            [f"bundle: nodes must be what {spec['config']['short_path']} "
             f"launches: its generated manifest's NODES and its hardware node "
             f"{hardware}"] +
            [f"  launched but not in nodes: {label}" for label in missing] +
            [f"  in nodes but not launched: {label}" for label in extra]))


def _is_safe_basename(name):
    """True when `name` is a single safe path component (non-empty, no
    separators or NUL, not '.' or '..')."""
    return (isinstance(name, str) and bool(name) and "/" not in name
            and "\\" not in name and os.sep not in name
            and (os.altsep is None or os.altsep not in name)
            and "\x00" not in name and name not in (os.curdir, os.pardir))


def check_node_names(spec):
    """Exits when any bundled node's name or shared library name is empty,
    escapes `bin/`/`lib/`, or when two bundled nodes share a name."""
    seen = {}
    for node in spec.get("nodes", []):
        name = node.get("name", "")
        label = node.get("label") or node.get("target") or "<unknown>"
        if not _is_safe_basename(name):
            sys.exit(f"bundle: invalid node name {name!r} for {label}")
        if name in seen:
            sys.exit(f"bundle: duplicate node name {name!r} "
                     f"({seen[name]} and {label})")
        seen[name] = label
        for lib in node.get("shared_libs", []):
            lib_name = lib.get("name", "")
            if not _is_safe_basename(lib_name):
                sys.exit(f"bundle: node '{name}': invalid shared library "
                         f"name {lib_name!r}")


def check_studio(spec, resolved, canonical_to_apparent=None):
    """Exits when the bundle carries a Studio bridge other than the one its
    config's `[studio] bridge` names, or a webroot without Studio's pages
    (index.html, and drive.html for the driver dashboard). Unset,
    the launcher's default label is used and falls back to the bundled bridge
    by name."""
    studio = spec.get("studio")
    if not studio:
        return
    configured = resolved["effective"].get("studio", {}).get("bridge")
    targets = node_targets({"target": studio["bridge_label"]},
                           canonical_to_apparent)
    if isinstance(configured, str) and configured not in targets:
        sys.exit(f"bundle: studio_bridge {studio['bridge_label']} is not the "
                 f"[studio] bridge {configured} that "
                 f"{spec['config']['short_path']} names")
    for page in ("index.html", "drive.html"):
        if not os.path.isfile(os.path.join(studio["webroot_path"], page)):
            sys.exit(f"bundle: studio_webroot {studio['webroot_path']} holds "
                     f"no {page}; build Studio's pages with `bazel build "
                     "//studio:web_dist` in talOS's checkout (from a robot "
                     "repository: the checkout its MODULE.bazel `talos` "
                     "override names)")


def source_revision(path):
    """The bundle_manifest.toml lines naming the source revision (and, when a
    separate robot repository builds against a talOS git checkout, talOS's
    revision), from a --stamp build's stable status file
    (tools/workspace_status.sh); none when neither commit key is present."""
    status = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            key, _, value = line.rstrip("\n").partition(" ")
            status[key] = value
    lines = []
    revision = status.get("STABLE_GIT_COMMIT", "")
    if revision:
        dirty = status.get("STABLE_GIT_DIRTY", "0") != "0"
        lines += [f"git_revision = {json.dumps(revision)}",
                  f"git_dirty = {'true' if dirty else 'false'}"]
    talos_revision = status.get("STABLE_TALOS_GIT_COMMIT", "")
    if talos_revision:
        talos_dirty = status.get("STABLE_TALOS_GIT_DIRTY", "0") != "0"
        lines += [f"talos_git_revision = {json.dumps(talos_revision)}",
                  f"talos_git_dirty = {'true' if talos_dirty else 'false'}"]
    return lines


def hash_staged_config_bytes(staged_bytes):
    """Canonical config_sha256 over {rel_path: bytes}, matching bundle_manifest.toml.

    Each entry is hashed as `rel\\0len\\0bytes` sorted by POSIX relative path.
    """
    config_hash = hashlib.sha256()
    for rel in sorted(staged_bytes):
        content = staged_bytes[rel]
        config_hash.update(f"{rel}\0{len(content)}\0".encode("utf-8"))
        config_hash.update(content)
    return config_hash.hexdigest()


def compute_config_sha256(config_path, config_files=()):
    """Computes the exact bundle config_sha256 for `config_path` and
    `config_files` on disk without assembling a bundle."""
    paths = [os.path.normpath(os.path.abspath(config_path))]
    seen = {paths[0]}
    for path in config_files:
        norm = os.path.normpath(os.path.abspath(path))
        if norm not in seen:
            seen.add(norm)
            paths.append(norm)
    common = os.path.commonpath([os.path.dirname(p) or "." for p in paths]) or "."
    staged_bytes = {}
    for path in paths:
        rel = os.path.relpath(path, common).replace(os.sep, "/")
        with open(path, "rb") as f:
            staged_bytes[rel] = f.read()
    return hash_staged_config_bytes(staged_bytes)


def main():
    parser = argparse.ArgumentParser(description="Assemble a Talos robot bundle.")
    parser.add_argument("--config-sha256", action="store_true",
                        help="Compute and print canonical config_sha256 and exit")
    parser.add_argument("--config",
                        help="Root robot.toml path (for --config-sha256)")
    parser.add_argument("--config-file", action="append", default=[],
                        help="Additional config/data file (for --config-sha256)")
    parser.add_argument("--config-dir",
                        help="Optional directory whose regular files join --config-sha256")
    parser.add_argument("--spec", help="Path to JSON specification")
    parser.add_argument("--resolved",
                        help="The configuration resolver's JSON for the config")
    parser.add_argument("--out", help="Output bundle directory")
    parser.add_argument("--stable-status",
                        help="Bazel's stable status file, in a --stamp build")
    parser.add_argument("--repo-mapping", action="append", default=[],
                        help="Bazel `_repo_mapping` manifest (may repeat)")
    parser.add_argument("--apparent-repo", action="append", default=[],
                        help="Caller apparent=canonical repo mapping (may repeat)")
    args = parser.parse_args()

    if args.config_sha256:
        if not args.config:
            sys.exit("bundle: --config-sha256 requires --config PATH")
        files = list(args.config_file)
        if args.config_dir:
            for root_dir, dirnames, filenames in os.walk(args.config_dir):
                dirnames[:] = sorted(d for d in dirnames if not d.startswith("."))
                for name in sorted(filenames):
                    if name.startswith("."):
                        continue
                    full = os.path.join(root_dir, name)
                    if os.path.isfile(full):
                        files.append(full)
        try:
            print(compute_config_sha256(args.config, files))
        except OSError as exc:
            sys.exit(f"bundle: cannot hash config files: {exc}")
        return

    if not args.spec or not args.resolved or not args.out:
        parser.error("--spec, --resolved, and --out are required unless --config-sha256 is set")

    with open(args.spec, "r") as f:
        spec = json.load(f)
    with open(args.resolved, "r") as f:
        resolved = json.load(f)
    canonical_to_apparent = parse_repo_mappings(args.repo_mapping)
    parse_apparent_repos(args.apparent_repo, canonical_to_apparent)
    check_nodes(spec, resolved, canonical_to_apparent)
    check_node_names(spec)
    check_studio(spec, resolved, canonical_to_apparent)

    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)
    out_dir = os.path.realpath(out_dir)

    bin_dir = os.path.join(out_dir, "bin")
    config_dir = os.path.join(out_dir, "config")
    os.makedirs(bin_dir, exist_ok=True)
    os.makedirs(config_dir, exist_ok=True)

    # 1. Launcher binary
    launcher_src = spec["launcher_path"]
    launcher_dest = os.path.join(out_dir, "launcher")
    safe_copy(launcher_src, launcher_dest)
    make_executable(launcher_dest)

    # 2. Config. Every file keeps its path relative to the others under
    # config/, rooted at their deepest common directory, so the config's
    # relative `include`, `path` and `defaults` resolve as in the source tree
    # (a `../shared/x.toml` puts the config one level down).
    config = spec["config"]
    config_files = spec.get("config_files", [])
    common = os.path.commonpath(
        [os.path.dirname(f["short_path"]) or "." for f in [config] + config_files]) or "."

    def staged(entry):
        return os.path.relpath(entry["short_path"], common).replace(os.sep, "/")

    # Config identity (config_sha256): sha256 over every staged file, the
    # robot config included, each as its config/-relative path, its length and
    # its bytes, sorted by path. Absolute and workspace locations never
    # participate, so relocating the tree (or the bundle) keeps the identity;
    # renaming or moving any file relative to the others, the root config
    # too, changes it. Stored in the manifest so a session can say exactly
    # which configuration it ran.
    config_root = config_dir + os.sep
    staged_bytes = {}
    for entry in [config] + config_files:
        rel = staged(entry)
        dest = os.path.normpath(os.path.join(config_dir, rel))
        if not dest.startswith(config_root):
            sys.exit(f"bundle: config file {entry['short_path']} escapes "
                     f"config/ ({rel})")
        safe_copy(entry["src_path"], dest)
        with open(dest, "rb") as f:
            staged_bytes[rel] = f.read()
    config_rel = "config/" + staged(config)
    config_sha256 = hash_staged_config_bytes(staged_bytes)

    # 4. Nodes. A Python node's runfiles carry libtalos_node.so (a data
    # dependency of //talOS/python:talos), which talos._abi finds beside itself.
    manifest_nodes = []
    # lib/: the shared libraries C++ nodes link (talos_cc_node's rpath is
    # ../lib from bin/). One file per name; two nodes may carry the same
    # library, but never two different libraries under one name.
    lib_dir = os.path.join(out_dir, "lib")
    bin_root = bin_dir + os.sep
    lib_root = lib_dir + os.sep
    staged_libs = {}
    # python/: each Python runtime file (and unresolved runtime symlink), with
    # its source/target and the first node that carried it, and the
    # interpreters venv links exec there.
    staged_runtimes = {}
    staged_runtime_links = {}
    interpreters = set()
    bundle_root = out_dir + os.sep
    for node in spec.get("nodes", []):
        name = node["name"]
        lang = node["language"]
        src_path = node["src_path"]
        bin_rel = f"bin/{name}"
        bin_dest = os.path.normpath(os.path.join(bin_dir, name))
        if not bin_dest.startswith(bin_root):
            sys.exit(f"bundle: node '{name}': binary path escapes bin/")
        safe_copy(src_path, bin_dest)
        make_executable(bin_dest)

        # Runfiles. Each is an input of this action, so one that does not
        # exist is a symlink Bazel declared unresolved, such as a py_binary
        # venv's bin/python3. Its target is relative to the runfiles tree, so
        # it is staged after the files (stage_link), and must name one of
        # them. The repository holding the interpreter such a link names is
        # staged once for every node, under python/ (the interpreter and its
        # library are most of a bundle's bytes); the link's script execs it
        # there, and the interpreter finds its library beside it as before.
        rf_entries = node.get("runfiles", [])
        repo_mapping_src = node.get("repo_mapping")
        if rf_entries or repo_mapping_src:
            rf_dir = os.path.normpath(os.path.join(bin_dir, f"{name}.runfiles"))
            if not rf_dir.startswith(bin_root):
                sys.exit(f"bundle: node '{name}': runfiles dir escapes bin/")
            os.makedirs(rf_dir, exist_ok=True)
            files = {}
            links = []
            for rf in rf_entries:
                rf_src = rf["src_path"]
                rf_rel = rf["rf_rel"]
                norm_rel = os.path.normpath(rf_rel)
                if (os.path.isabs(rf_rel) or norm_rel in (os.curdir, os.pardir)
                        or norm_rel.startswith(os.pardir + os.sep)):
                    sys.exit(f"bundle: node '{name}': runfile path {rf_rel!r} "
                             "escapes runfiles root")
                if os.path.islink(rf_src) and not os.path.exists(rf_src):
                    links.append((norm_rel, os.readlink(rf_src)))
                    continue
                if not os.path.exists(rf_src):
                    sys.exit(f"bundle: node '{name}': runfile {rf_rel} is "
                             f"missing: {rf_src}")
                files[norm_rel] = rf_src
            runtimes = runtime_repositories(files, links)
            for repo in unselected_runtimes(files, runtimes):
                sys.exit(f"bundle: node '{name}': its runfiles carry the "
                         f"Python runtime {repo}, but no venv link selects "
                         "it, so the bundle would hold it again in the "
                         "node's runfiles")

            def staged_at(rf_rel):
                if rf_rel.split(os.sep, 1)[0] in runtimes:
                    return os.path.join(out_dir, RUNTIME_DIR, rf_rel)
                return os.path.join(rf_dir, rf_rel)

            for rf_rel, rf_src in files.items():
                if rf_rel.split(os.sep, 1)[0] in runtimes:
                    dest = staged_at(rf_rel)
                    if dest in staged_runtime_links:
                        first_node = staged_runtime_links[dest][1]
                        sys.exit(
                            f"bundle: nodes '{first_node}' and '{name}' "
                            f"conflict on Python runtime entry {rf_rel}")
                    stage_runtime_file(name, rf_src, rf_rel, dest,
                                       staged_runtimes)
                    continue
                if is_test_only_wheel_file(rf_rel, runtimes):
                    continue
                safe_copy(rf_src, os.path.join(rf_dir, rf_rel))
                if not repo_mapping_src and (
                        rf_rel.endswith(".repo_mapping")
                        or rf_rel == "_repo_mapping"):
                    repo_mapping_src = rf_src
            for rf_rel, link in links:
                target = link_target(rf_rel, link)
                if (is_test_only_wheel_file(rf_rel, runtimes)
                        or is_test_only_wheel_file(target, runtimes)):
                    continue
                rf_in_runtime = rf_rel.split(os.sep, 1)[0] in runtimes
                dest = staged_at(rf_rel)
                target_dest = staged_at(target)
                if rf_in_runtime:
                    if dest in staged_runtimes:
                        first_node = staged_runtimes[dest][1]
                        sys.exit(
                            f"bundle: nodes '{first_node}' and '{name}' "
                            f"conflict on Python runtime entry {rf_rel}")
                    seen_link = staged_runtime_links.get(dest)
                    if seen_link is not None:
                        if seen_link[0] != target_dest:
                            sys.exit(
                                f"bundle: nodes '{seen_link[1]}' and '{name}' "
                                f"carry different Python runtime links at "
                                f"{rf_rel}")
                        continue
                    stage_link(name, dest, rf_rel, link, target_dest,
                               bundle_root)
                    staged_runtime_links[dest] = (target_dest, name)
                    continue
                stage_link(name, dest, rf_rel, link, target_dest, bundle_root)
                target_parts = target.split(os.sep)
                if (len(target_parts) >= 3 and target_parts[0] in runtimes
                        and target_parts[1] == "bin"
                        and is_executable_file(target_dest)):
                    interpreters.add(target_dest)

            if repo_mapping_src:
                if not os.path.isfile(repo_mapping_src):
                    sys.exit(f"bundle: node '{name}': repo_mapping is missing: "
                             f"{repo_mapping_src}")
                safe_copy(repo_mapping_src, os.path.join(rf_dir, "_repo_mapping"))
                rm_dest = os.path.normpath(
                    os.path.join(bin_dir, f"{name}.repo_mapping"))
                if not rm_dest.startswith(bin_root):
                    sys.exit(f"bundle: node '{name}': repo_mapping escapes bin/")
                safe_copy(repo_mapping_src, rm_dest)
        for lib in node.get("shared_libs", []):
            lib_name = lib["name"]
            lib_dest = os.path.normpath(os.path.join(lib_dir, lib_name))
            if not lib_dest.startswith(lib_root):
                sys.exit(f"bundle: node '{name}': shared library {lib_name!r} "
                         "escapes lib/")
            with open(lib["src_path"], "rb") as f:
                digest = hashlib.sha256(f.read()).hexdigest()
            seen = staged_libs.get(lib_name)
            if seen is None:
                os.makedirs(lib_dir, exist_ok=True)
                safe_copy(lib["src_path"], lib_dest)
                staged_libs[lib_name] = (digest, name)
            elif seen[0] != digest:
                sys.exit(f"bundle: nodes '{seen[1]}' and '{name}' link different "
                         f"shared libraries named {lib_name}")
        with open(bin_dest, "rb") as f:
            binary_sha256 = hashlib.sha256(f.read()).hexdigest()
        manifest_nodes.append({
            "name": name,
            "targets": node_targets(node, canonical_to_apparent),
            "binary": bin_rel,
            "binary_sha256": binary_sha256,
            "language": lang,
        })

    # 5. Studio: the bridge binary and the built site it serves, which the
    # launcher's LoadBundle registers for --start-studio-bridge.
    studio_lines = []
    studio = spec.get("studio")
    if studio:
        bridge_rel = "studio/studio_bridge"
        bridge_dest = os.path.join(out_dir, bridge_rel)
        safe_copy(studio["bridge_path"], bridge_dest)
        make_executable(bridge_dest)
        with open(bridge_dest, "rb") as f:
            bridge_sha256 = hashlib.sha256(f.read()).hexdigest()
        webroot_rel = "studio/webroot"
        safe_copy(studio["webroot_path"], os.path.join(out_dir, webroot_rel))
        studio_lines = [
            "",
            "[studio]",
            f"bridge = {json.dumps(bridge_rel)}",
            f"bridge_sha256 = {json.dumps(bridge_sha256)}",
            "targets = [" + ", ".join(
                json.dumps(t) for t in
                node_targets({"target": studio["bridge_label"]},
                             canonical_to_apparent)) + "]",
            f"webroot = {json.dumps(webroot_rel)}",
        ]

    # Strip unused libpython3*.so* once every node, library and Studio binary
    # is staged, before alias_interpreter_copies turns duplicate interpreters
    # into exec scripts.
    strip_unused_libpython(out_dir, interpreters)
    for interpreter in sorted(interpreters):
        alias_interpreter_copies(interpreter)

    # 6. bundle_manifest.toml, read by the launcher's LoadBundle. A JSON string
    # literal (ASCII, \uXXXX escapes) is also a valid TOML basic string.
    lines = [
        "bundle_version = 1",
        f"config_path = {json.dumps(config_rel)}",
        f"config_sha256 = {json.dumps(config_sha256)}",
    ]
    # A testonly talos_bundle says so, and tools/deploy.sh install refuses
    # it outside a Bazel test. Before any table: the installer reads only
    # the top table.
    if spec.get("testonly"):
        lines.append("testonly = true")
    if args.stable_status:
        lines += source_revision(args.stable_status)
    lines += studio_lines
    for entry in manifest_nodes:
        lines += [
            "",
            "[[nodes]]",
            f"name = {json.dumps(entry['name'])}",
            f"targets = [{', '.join(json.dumps(t) for t in entry['targets'])}]",
            f"binary = {json.dumps(entry['binary'])}",
            f"binary_sha256 = {json.dumps(entry['binary_sha256'])}",
            f"language = {json.dumps(entry['language'])}",
        ]
    with open(os.path.join(out_dir, "bundle_manifest.toml"), "w") as f:
        f.write("\n".join(lines) + "\n")

    # 7. run.sh. A bundle that carries Studio starts its bridge by default,
    # so a booted robot (deploy.sh enable-boot runs run.sh --serve-refusal)
    # and a run by hand serve the same Studio; --no-studio, which run.sh
    # consumes, declines it. A bridge that cannot run is one warning (REQ-OPS-30).
    start_studio = "true" if studio else "false"
    run_sh_path = os.path.join(out_dir, "run.sh")
    with open(run_sh_path, "w") as f:
        f.write(f"""#!/usr/bin/env bash
set -e
# Physical (pwd -P): started as <prefix>/current/run.sh, the launcher and
# every node it restarts stay in this bundle when deploy.sh moves `current`.
SCRIPT_DIR="$(cd "$(dirname "${{BASH_SOURCE[0]}}")" && pwd -P)"
export PATH="${{SCRIPT_DIR}}/bin:${{PATH}}"

unset BUILD_WORKSPACE_DIRECTORY
unset RUNFILES_DIR RUNFILES_MANIFEST_FILE JAVA_RUNFILES PYTHON_RUNFILES PYTHONPATH VIRTUAL_ENV PYTHONHOME
cd "${{SCRIPT_DIR}}"

has_config=false
has_output_dir=false
start_studio={start_studio}
args=()
for arg in "$@"; do
  case "$arg" in
    --no-studio) start_studio=false; continue ;;
    --config|--config=*) has_config=true ;;
    --output-dir|--output-dir=*) has_output_dir=true ;;
  esac
  args+=("$arg")
done

extra_args=()
if [[ "$has_config" == "false" ]]; then
  extra_args+=(--config {shlex.quote(config_rel)})
fi
if [[ "$has_output_dir" == "false" && -n "${{TALOS_LOG_DIR:-}}" ]]; then
  extra_args+=(--output-dir "${{TALOS_LOG_DIR}}")
fi
if [[ "$start_studio" == "true" ]]; then
  extra_args+=(--start-studio-bridge)
fi

exec "./launcher" --bundle "${{SCRIPT_DIR}}" ${{extra_args[@]+"${{extra_args[@]}}"}} ${{args[@]+"${{args[@]}}"}}
""")
    make_executable(run_sh_path)


if __name__ == "__main__":
    main()
