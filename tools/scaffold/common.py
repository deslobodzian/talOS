"""Shared naming rules, constants, formatting, and file I/O for scaffolding."""

import difflib
import keyword
import os
import re
import sys

# check_node_name mirrors talOS/introspection/names.h (CheckSegment,
# CheckNodeName): no tool runs those checks on a bare name before its package
# exists. new_subsystem_test parses the header and fails when the two differ,
# and compares check_node_name's verdicts with CheckNodeName's
# (//tools:node_name_verdicts) on probe names; the launcher re-checks every
# name at --describe-only.
MAX_SEGMENT_BYTES = 24
MAX_TOPIC_BYTES = 31
RESERVED_OWNERS = {"hw", "talos", "sim", "replay", "test"}
ABBREVIATIONS = {
    "tgt": "target", "cmd": "command", "req": "request",
    "ds": "driver_station", "st": "state", "stat": "status",
    "pos": "position", "vel": "velocity", "acc": "acceleration",
    "dt": "drivetrain", "drive": "drivetrain", "tlm": "telemetry",
    "odom": "odometry", "msg": "message", "pkt": "packet",
    "cfg": "config", "idx": "index", "cnt": "count",
}
DIRECTION_SUFFIXES = ("_in", "_out", "_pub", "_sub", "_tx", "_rx", "_topic",
                      "_send", "_recv")
# The members the launcher adds to a roster itself, and when; it refuses a
# subsystem of the same name then (talOS/introspection/names.h). Held to
# names.h's kHardwareBridgeNode and talOS/launcher/roster.h's
# kSimGatewayName and kStudioBridgeName by new_subsystem_test.
LAUNCHER_MEMBERS = {
    "hardware_node": "always, as the hardware bridge",
    "sim_gateway": ("with --start-sim-gateway, which ./sim.sh --sim-gateway "
                    "and talos_sim pass"),
    "studio_bridge": ("with --start-studio-bridge, which ./sim.sh passes "
                      "unless --no-studio"),
}

# The name is also a C++ namespace and a top-level Python package (the
# generated messages), so it must not be a keyword or shadow a module every
# node imports.
CPP_KEYWORDS = {
    "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor",
    "bool", "break", "case", "catch", "char", "char8_t", "char16_t",
    "char32_t", "class", "compl", "concept", "const", "consteval",
    "constexpr", "constinit", "const_cast", "continue", "co_await",
    "co_return", "co_yield", "decltype", "default", "delete", "do", "double",
    "dynamic_cast", "else", "enum", "explicit", "export", "extern", "false",
    "float", "for", "friend", "goto", "if", "inline", "int", "long",
    "mutable", "namespace", "new", "noexcept", "not", "not_eq", "nullptr",
    "operator", "or", "or_eq", "private", "protected", "public", "register",
    "reinterpret_cast", "requires", "return", "short", "signed", "sizeof",
    "static", "static_assert", "static_cast", "struct", "switch", "template",
    "this", "thread_local", "throw", "true", "try", "typedef", "typeid",
    "typename", "union", "unsigned", "using", "virtual", "void", "volatile",
    "wchar_t", "while", "xor", "xor_eq", "std",
}
TAKEN_PACKAGES = {"python", "flatbuffers", "talos"}
# Targets the generated BUILD declares besides the cc_library named <name>.
PACKAGE_TARGETS = {"messages", "node", "node_bin", "node_test"}

# The lane a teleop or autonomous producer would add; the name must leave
# room for it.
LONGEST_LANE = "teleop"
PERIOD_US = 20000
MAX_CAN_ID = 62  # 63 is the CAN broadcast id
# talOS/hardware/config.h kMaxDioChannel: the RoboRIO's DIO channels 0..30.
MAX_DIO = 30
# The joystick 0 buttons a scaffold's teleop binding may take, lowest first
# (talOS/teleop/node.cc: buttons 1..32). It starts at 3, the button every
# scaffold took before it skipped the ones a robot already binds.
TELEOP_BUTTONS = range(3, 33)
# The teleop node's own subsystem file, whose comments show a binding as an
# example; no button of its is taken. A robot repository names it with the
# talOS module's prefix (`@talos//talOS/teleop:node`).
TELEOP_NODE = "//talOS/teleop:node"
# Keys of a subsystem file that the framework reads or refuses
# (talOS/configuration/config_parser.h: kFrameworkSubsystemKeys, the
# singular spellings in kSections and the robot config's kRobotConfigSections),
# and its [subsystem] header. A
# position mechanism's parameter table is [<name>], so <name> cannot be one.
# new_subsystem_test parses the header and fails when the two differ.
SUBSYSTEM_FILE_KEYS = {
    "subsystem", "node", "critical", "period_us", "remap", "targets", "teleop",
    "motors", "sensors", "encoders", "digital_inputs", "digital_outputs",
    "analog_inputs", "pwm_outputs", "leds", "trajectories", "target", "motor",
    "sensor", "encoder", "digital_input", "digital_output", "analog_input",
    "pwm_output", "led", "trajectory", "simulation",
}


class Refused(Exception):
    pass


def check_node_name(name):
    """names.h's CheckNodeName: why `name` cannot name a node, or None."""
    quoted = f"node name '{name}'"
    if not name:
        return "node name is empty"
    if len(name) > MAX_SEGMENT_BYTES:
        return (f"{quoted} is {len(name)} characters; the limit is "
                f"{MAX_SEGMENT_BYTES}")
    if not "a" <= name[0] <= "z":
        return f"{quoted} must start with a lowercase letter"
    for c in name:
        if not ("a" <= c <= "z" or "0" <= c <= "9" or c == "_"):
            return (f"{quoted} contains '{c}'; segments are lowercase "
                    "letters, digits and underscores")
    if "__" in name:
        return f"{quoted} has a doubled underscore"
    if name.endswith("_"):
        return f"{quoted} ends with an underscore"
    if name in ABBREVIATIONS:
        return f"{quoted} is an abbreviation; use '{ABBREVIATIONS[name]}'"
    for suffix in DIRECTION_SUFFIXES:
        if len(name) > len(suffix) and name.endswith(suffix):
            return (f"{quoted} encodes direction in '{suffix}'; direction "
                    "belongs to the endpoint, not the name")
    if name in RESERVED_OWNERS:
        return f"{quoted} is a reserved topic namespace"
    return None


def check_name(name):
    """Why `name` cannot name a subsystem, or None: check_node_name, a
    member the launcher adds, then check_package_name."""
    if problem := check_node_name(name):
        return problem
    if name in LAUNCHER_MEMBERS:
        return (f"node name '{name}' is a member the launcher adds itself "
                f"({LAUNCHER_MEMBERS[name]}), and it refuses a subsystem of "
                "the same name")
    return check_package_name(name)


def check_package_name(name):
    """Why a name check_node_name accepts cannot name a scaffold's package,
    or None: it leaves room for a lane and is a name the generated code can
    use."""
    quoted = f"node name '{name}'"
    lane = f"/{name}/target/{LONGEST_LANE}"
    if len(lane) > MAX_TOPIC_BYTES:
        return (f"{quoted} leaves no room for a producer lane: '{lane}' is "
                f"{len(lane)} bytes; topics are at most {MAX_TOPIC_BYTES}")
    if (name in CPP_KEYWORDS or keyword.iskeyword(name)
            or name in sys.stdlib_module_names or name in TAKEN_PACKAGES):
        return (f"{quoted} is a C++/Python keyword or an existing module; "
                "it becomes a namespace and a Python package")
    if name in PACKAGE_TARGETS:
        return f"{quoted} collides with a target the package BUILD declares"
    return None


def check_kind(name, lang, kind, raw=False):
    """Why `name` cannot name a subsystem of this language and kind, or
    None. Both languages' library position and roller nodes take a [<name>]
    table; a --raw position node has none."""
    del lang
    if ((kind == "position" and not raw)
            or kind == "roller") and name in SUBSYSTEM_FILE_KEYS:
        return (f"node name '{name}' would name the {kind} mechanism's "
                f"parameter table [{name}], which the subsystem file "
                "reserves")
    return None


def pascal(name):
    return "".join(part[:1].upper() + part[1:] for part in name.split("_"))


def fill(template, **values):
    for key, value in values.items():
        template = template.replace(f"@{key}@", str(value))
    return template


def label_order(label):
    """Buildifier's list order: files, then :local, //absolute, @external."""
    if label.startswith("@"):
        return 3, label
    if label.startswith("//"):
        return 2, label
    if label.startswith(":"):
        return 1, label
    return 0, label


def buildifier_sorted(labels):
    return sorted(labels, key=label_order)


def string_list(labels, indent):
    pad = " " * indent
    return "".join(f'{pad}    "{label}",\n'
                   for label in buildifier_sorted(labels)) + f"{pad}]"


def bazel_list(labels):
    """A BUILD attribute's multi-line list value, closed at indent 4."""
    return "[\n" + string_list(labels, 4)


def edited(text, replacements):
    """`text` with each (old, new) replaced; every `old` must occur, so a
    template change cannot silently drop a position-only edit."""
    for old, new in replacements:
        if old not in text:
            raise AssertionError(f"template anchor not found: {old!r}")
        text = text.replace(old, new)
    return text


def cc_test_deps(name, talos):
    """node_test's deps in a C++ package of either archetype."""
    return [
        f":{name}",
        ":messages",
        f"{talos}//talOS/devices:testing",
        f"{talos}//talOS/node:allocation_probe",
        f"{talos}//talOS/node:testing",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ]


def import_lines(imports):
    """`from <module> import <names>` per {module: names}, in isort order: by
    module, case-insensitively."""
    return "\n".join(f"from {module} import {imports[module]}"
                     for module in sorted(imports, key=str.lower))


def includes(paths):
    # clang-format's SortIncludes order within one block.
    return "\n".join(f'#include "{path}"' for path in sorted(paths))


# Line ending of each file read, so an edit keeps a CRLF checkout's style.
NEWLINES = {}


def read(path):
    with open(path, encoding="utf-8", newline="") as f:
        text = f.read()
    NEWLINES[path] = "\r\n" if "\r\n" in text else "\n"
    return text.replace("\r\n", "\n")


def rel(root, path):
    return os.path.relpath(path, root).replace(os.sep, "/")


def show(root, writes):
    for path, old, new in writes:
        name = rel(root, path)
        if old is None:
            print(f"=== new file {name}\n{new}")
        else:
            print("".join(difflib.unified_diff(
                old.splitlines(keepends=True), new.splitlines(keepends=True),
                f"a/{name}", f"b/{name}")))


KINDS = {
    "velocity": "a motor held at a speed, such as a flywheel or roller",
    "position": "a motor moved to a position counted from a home switch, "
                "such as an arm, wrist or elevator",
    "roller": "a roller on voltage with a piece sensor, such as an intake "
              "or indexer",
    "estimator": "a pose estimator from camera observations, with no device",
}


# How a position node is written: printed by kind_summary, one line each.
POSITION_CONTROL = {
    False: "on talOS/mechanisms' PositionMechanism: less code, behaviour "
           "shared and tested there",
    True: "every line of homing and limits written in your own file, with "
          "its tests",
}


def kind_summary(kind, kinds=tuple(KINDS), raw=None):
    """The archetype generated and the others of `kinds` (the tool's --type
    choices), printed before `Next:`, since leaving out --type gives a
    velocity node without saying so. `raw` (new_subsystem's --raw; None for
    a tool without it): a position node also names how it was written and
    the other way."""
    others = "".join(f"\n    {other}: {KINDS[other]}"
                     for other in kinds if other != kind)
    control = ""
    if kind == "position" and raw is not None:
        control = (f"\n  Written {'with --raw' if raw else 'without --raw'}: "
                   f"{POSITION_CONTROL[raw]}.\n"
                   f"    {'without' if raw else 'with'} --raw: "
                   f"{POSITION_CONTROL[not raw]}")
    return (f"Type: {kind}, {KINDS[kind]}.{control}\n"
            f"  Other types (--type {'|'.join(kinds)}):{others}")


def shown(base, path):
    """`path` relative to `base` when inside it, else absolute."""
    relative = rel(base, path)
    return os.path.abspath(path) if relative.startswith("../") else relative


def _has_ancestor(path, match):
    """Whether any ancestor of `path` satisfies `match(child, parent)`."""
    ancestor = path
    while (parent := os.path.dirname(ancestor)) != ancestor:
        if match(ancestor, parent):
            return True
        ancestor = parent
    return False


def in_output_base(path):
    """Whether `path` is under a Bazel output base's external/ directory
    (an `external` with an `execroot` beside it)."""
    return _has_ancestor(
        path,
        lambda child, parent: (os.path.basename(child) == "external"
                               and os.path.isdir(os.path.join(parent, "execroot"))),
    )


def in_contents_cache(path):
    """Whether `path` is in Bazel's repository contents cache: under a
    `contents` directory holding the cache's `gc_lock` (by default
    <output user root>/cache/repos/v1/contents/<hash>/<uuid>)."""
    return _has_ancestor(
        path,
        lambda _, parent: (os.path.basename(parent) == "contents"
                           and os.path.isfile(os.path.join(parent, "gc_lock"))),
    )


def checkout_problem(top):
    """Why `top` is no talOS checkout a new repository may point at, or
    None. It needs a MODULE.bazel naming the module talos, and its files
    may not live in Bazel's own storage: its real path (symlinks
    resolved) may be neither under an output base's external/ (a fetched
    module) nor in the repository contents cache, which Bazel replaces
    or removes. Reached through an external/ symlink that ends in a
    checkout (a local_path_override), it is that checkout."""
    try:
        with open(os.path.join(top, "MODULE.bazel"), encoding="utf-8") as f:
            module = f.read()
    except OSError:
        module = ""
    if not re.search(r'name\s*=\s*"talos"', module):
        return 'it has no MODULE.bazel with name = "talos"'
    real = os.path.realpath(top)
    if in_output_base(real):
        return ("it is Bazel's copy of a fetched module, under an output "
                "base's external/ directory")
    if in_contents_cache(real):
        return ("it is Bazel's copy of a fetched module, in its repository "
                "contents cache")
    return None


def talos_checkout(script):
    """The talOS checkout `script` (this file, through its runfiles symlink)
    lives in, or None when checkout_problem refuses it."""
    top = os.path.dirname(os.path.dirname(os.path.realpath(script)))
    return None if checkout_problem(top) else top


def validate_standalone_target(target_dir, talos_root, repo_kind):
    """Validate `target_dir` for a new standalone repository outside `talos_root`.

    Returns `(typed_abs, talos_real, target_real)` or raises `Refused`.
    """
    typed = os.path.abspath(target_dir)
    if os.path.islink(typed):
        raise Refused(f"{target_dir} is a symbolic link")
    talos_real = os.path.realpath(talos_root)
    target_real = os.path.realpath(typed)
    if target_real == talos_real or target_real.startswith(talos_real + os.sep):
        raise Refused(f"{target_dir} is inside the talOS checkout "
                      f"{talos_real}; a {repo_kind} repository is a workspace "
                      "of its own, outside it")
    if os.path.lexists(typed):
        if not os.path.isdir(typed):
            raise Refused(f"{target_dir} already exists and is not a directory")
        if os.listdir(typed):
            raise Refused(f"{target_dir} already exists and is not empty")
    return typed, talos_real, target_real


def write_file_tree(root, files):
    """Write `{rel_path: content}` under `root`, creating parent directories."""
    for path, content in files.items():
        full = os.path.join(root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w", encoding="utf-8") as f:
            f.write(content)


def write_planned(root, writes, *, preserve_newlines=False):
    """Apply `[(path, old, content)]` writes and print each `wrote ...` line."""
    for path, _, content in writes:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        newline = NEWLINES.get(path, "\n") if preserve_newlines else "\n"
        with open(path, "w", encoding="utf-8", newline=newline) as f:
            f.write(content)
        print(f"wrote {shown(root, path)}")


# --- docs/REQUIREMENTS.md Package scope auto-registration --------------------
# Matches tools/trace_lib/catalogue.py's Markdown table and brace-expansion
# rules without adding a cross-library dependency to scaffold_lib.

_REQ_CELL_BOUNDARY = re.compile(r"(?<!\\)\|")
_REQ_OPEN_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})(.*)$")
_REQ_CLOSE_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})[ \t]*$")
_REQ_SEP_CELL = re.compile(r"^:?-{2,}:?$")
_REQ_PACKAGE_SCOPE_ROW = "| `{package}` | REQ-DEV-01: scaffolded by `new_subsystem` |"


def _split_md_row(line):
    cells = [cell.strip() for cell in _REQ_CELL_BOUNDARY.split(line.strip())]
    if len(cells) > 1 and not cells[0]:
        cells = cells[1:]
    if len(cells) > 1 and not cells[-1]:
        cells = cells[:-1]
    return cells


def _expand_scope_braces(token):
    match = re.search(r"\{([^}]*)\}", token)
    if not match:
        return [token.rstrip("/")]
    head, tail = token[:match.start()], token[match.end():]
    return [
        path for part in match.group(1).split(",")
        for path in _expand_scope_braces(head + part.strip() + tail)
    ]


def _parse_package_scope_table(lines):
    """Locate the `## Package scope` Markdown table in `lines` (with endings).

    Returns `(sep_idx, num_cols, data_rows, scope_entries)` where `sep_idx` is
    the separator row index (or None if no table was found), `num_cols` is the
    table's column count, `data_rows` is `[(line_idx, sort_key), ...]`, and
    `scope_entries` is the list of expanded package paths covered by the table.
    """
    section = None
    fence_char, fence_len = None, 0
    header_idx = None
    header_cols = 0
    sep_idx = None
    num_cols = 0
    data_rows = []
    scope_entries = []

    for idx, raw in enumerate(lines):
        line = raw.rstrip("\r\n")
        if fence_char is not None:
            close = _REQ_CLOSE_FENCE.match(line)
            if close and close.group(1)[0] == fence_char and len(close.group(1)) >= fence_len:
                fence_char, fence_len = None, 0
            continue
        open_m = _REQ_OPEN_FENCE.match(line)
        if open_m:
            marker, info = open_m.group(1), open_m.group(2)
            if not (marker[0] == "`" and "`" in info):
                fence_char, fence_len = marker[0], len(marker)
                continue
        if line.startswith("## "):
            if sep_idx is not None:
                break
            section = line[3:].strip()
            header_idx = None
            continue
        if section != "Package scope":
            continue
        if not line.startswith("|"):
            if sep_idx is not None:
                break
            header_idx = None
            continue
        cells = _split_md_row(line)
        if sep_idx is None:
            if header_idx is not None and len(cells) >= 2 and all(_REQ_SEP_CELL.fullmatch(c) for c in cells):
                sep_idx = idx
                num_cols = max(header_cols, len(cells))
            elif len(cells) >= 2:
                header_idx = idx
                header_cols = len(cells)
            else:
                header_idx = None
            continue
        if len(cells) >= 2:
            package_cell = re.sub(r"\([^)]*\)", "", cells[0])
            tokens = re.findall(r"`([^`]+)`", package_cell)
            expanded = [entry for tok in tokens for entry in _expand_scope_braces(tok)]
            scope_entries.extend(expanded)
            sort_key = expanded[0] if expanded else cells[0].strip().strip("`").rstrip("/")
            data_rows.append((idx, sort_key))

    return sep_idx, num_cols, data_rows, scope_entries


def package_in_requirements_scope(text, package_path):
    """Whether `package_path` (or a parent directory) is covered by `text`'s
    `## Package scope` Markdown table."""
    package_path = package_path.strip("/")
    sep_idx, _, _, scope = _parse_package_scope_table(text.splitlines(keepends=True))
    if sep_idx is None:
        return False
    return any(
        package_path == entry or package_path.startswith(entry + "/")
        for entry in scope
    )


def register_package_scope(text, package_path):
    """Insert `package_path` into `docs/REQUIREMENTS.md`'s `## Package scope`
    table in sorted order if not already covered.

    Returns `(status, new_text)` where `status` is one of:
    - `"inserted"`: a new row was inserted in sorted order.
    - `"already_listed"`: `package_path` or a parent directory is already in scope.
    - `"no_table"`: no `## Package scope` Markdown table was found.
    """
    package_path = package_path.strip("/")
    lines = text.splitlines(keepends=True)
    sep_idx, num_cols, data_rows, scope = _parse_package_scope_table(lines)
    if sep_idx is None:
        return "no_table", text
    if any(package_path == entry or package_path.startswith(entry + "/")
           for entry in scope):
        return "already_listed", text

    row = _REQ_PACKAGE_SCOPE_ROW.format(package=package_path)
    if num_cols > 2:
        row += " |" * (num_cols - 2)
    row += "\n"

    insert_at = None
    for idx, sort_key in data_rows:
        if sort_key > package_path:
            insert_at = idx
            break
    if insert_at is None:
        insert_at = (data_rows[-1][0] + 1) if data_rows else (sep_idx + 1)

    if insert_at > 0 and not lines[insert_at - 1].endswith("\n"):
        lines[insert_at - 1] += "\n"
    lines.insert(insert_at, row)
    return "inserted", "".join(lines)
