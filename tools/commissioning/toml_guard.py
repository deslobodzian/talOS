"""Pure TOML/path commissioning policy, guarded-key diffing, and trailer parsing.

Leaf module of `tools/commissioning`: standard library only, no git
subprocesses. Defines path exemptions (`examples`, `tests`, `fixtures`,
`*testdata`), config pointer target extraction, type-preserving TOML value
canonicalization, 2-way and 3-way merge comparison for guarded keys
(`commissioned`, `can_id`, `bus`, `include`, subsystem pointers), and strict
final-block `Commissioned-By:` trailer parsing.
"""

import json
import math
import posixpath
import re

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


class CannotCheck(Exception):
    """Raised when git state, framing, or tooling prevents a fail-closed check."""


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
