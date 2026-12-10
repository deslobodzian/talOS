"""Shared naming rules, constants, formatting, and file I/O for scaffolding."""

import difflib
import keyword
import os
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
