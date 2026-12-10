"""Node package discovery, source/config role inference, and target enumeration.

Discovers Bazel node packages via Starlark AST (`talos_cc_node`, `talos_py_node`,
`talos_cc_shared_node`) and `*_manifest.bzl` `NODES` lists, infers each
package's stricter role from non-test sources (`infer_role`) and TOML robot /
subsystem configs (`_Configs`, `output_owners`), and enumerates test targets
across explicit paths or workspace default roots (`default_roots`, `targets`).
"""

import ast
import os
import re
import tomllib

if __package__ and "." in __package__:
    from ..layers import policy as _layers_policy
else:
    from layers import policy as _layers_policy

from .common import (
    FIXTURE,
    NON_ROBOT_ROOTS,
    MatrixError,
    _repository_root,
    callee,
    is_test,
    language,
    read,
)

NODE_RULE_LANG = {
    "talos_cc_node": "cpp",
    "talos_py_node": "py",
    "talos_cc_shared_node": "cpp",
}
NODES = re.compile(r"^NODES = \[(.*?)\]", re.MULTILINE | re.DOTALL)
LABEL = re.compile(r'"//([^:"]*):[^"]*"')
ACTUATORS = r"(?:Motor|DigitalOutput|PwmOutput)"
MECHANISMS = r"(?:PositionMechanism|VelocityMechanism|RollerWithSensor)"
FRC_ACTUATORS = r"(?:SwerveDrivetrain)"
ACTUATOR = (
    re.compile(rf"\btalos(?:::|\.(?:devices\.)?){ACTUATORS}\b"),
    # A talOS/mechanisms block constructs its Motor inside the library.
    re.compile(rf"\btalos(?:::mechanisms::|\.mechanisms\.){MECHANISMS}\b"),
    # A frc/drivetrain component constructs its Motors inside the library.
    re.compile(rf"\b(?:drivetrain::)?{FRC_ACTUATORS}\b"),
    # Python: from talos import Motor / from talos.devices import (Motor, ...)
    re.compile(rf"(?:^|;)[ \t]*from\s+talos(?:\.devices)?\s+import\s+"
               rf"(?:\([^)]*|[^\n(]*)\b{ACTUATORS}\b", re.MULTILINE),
    # Python: from talos.mechanisms import PositionMechanism / (...)
    re.compile(rf"(?:^|;)[ \t]*from\s+talos\.mechanisms\s+import\s+"
               rf"(?:\([^)]*|[^\n(]*)\b{MECHANISMS}\b", re.MULTILINE),
)
PRODUCER = re.compile(r"\b(?:TargetLane|OperatorArming|TargetAccess)\b")
HOSTED = re.compile(r"\btalos\.cpp_node\(")
CLASS = re.compile(r"^class\s", re.MULTILINE)

TALOS_IMPORT_ALIAS = re.compile(
    r"(?:^|;)[ \t]*import\s+(?:[\w.]+(?:\s+as\s+\w+)?\s*,\s*)*"
    r"talos(?:\.(?:devices|mechanisms))?\s+as\s+(\w+)\b",
    re.MULTILINE,
)
TALOS_SUBMODULE_IMPORT = re.compile(
    r"(?:^|;)[ \t]*from\s+talos\s+import\s+"
    r"(?:\([^)]*|[^\n(]*)\b(devices|mechanisms)(?:\s+as\s+(\w+))?\b",
    re.MULTILINE,
)

CC_USING_NAMESPACE = re.compile(r"\busing\s+namespace\s+(?:::)?talos"
                                r"(?:\s*::\s*mechanisms)?\s*;")
CC_USING_DECLARATION = re.compile(
    rf"\busing\s+(?:::)?talos\s*::\s*(?:mechanisms\s*::\s*)?"
    rf"(?:{ACTUATORS}|{MECHANISMS})\s*;")
CC_NAMESPACE_ALIAS = re.compile(r"\bnamespace\s+(\w+)\s*=\s*(?:::)?talos"
                                r"(?:\s*::\s*mechanisms)?\s*;")

# Subsystem sections that give a node an output (ARCHITECTURE.md "The tick":
# a subsystem owning a motor, digital output or PWM output).
OUTPUT_SECTIONS = ("motors", "digital_outputs", "pwm_outputs")
CONFIG_LABEL = re.compile(r"(@talos)?//([\w./+-]*)(?::[\w./+-]+)?")
# Includes and defaults deeper than this are a cycle or a mistake the
# config loader refuses; the lint stops reading there.
CONFIG_DEPTH = 8


def infer_role(sources):
    """The role of a node package from the text of its non-test sources."""
    sources = [text.removeprefix("\ufeff") for text in sources]
    if any(p.search(text) for p in ACTUATOR for text in sources):
        return "actuator"
    for text in sources:
        # C++ that names the device without `talos::` in front.
        if CC_USING_DECLARATION.search(text) or (
                CC_USING_NAMESPACE.search(text) and
                re.search(rf"\b(?:{ACTUATORS}|{MECHANISMS})\b", text)):
            return "actuator"
        for alias in CC_NAMESPACE_ALIAS.findall(text):
            if re.search(rf"\b{re.escape(alias)}\s*::\s*(?:mechanisms\s*::\s*)?"
                         rf"(?:{ACTUATORS}|{MECHANISMS})\b", text):
                return "actuator"
    for text in sources:
        for alias in TALOS_IMPORT_ALIAS.findall(text):
            if re.search(
                    rf"\b{re.escape(alias)}\."
                    rf"(?:(?:devices\.)?{ACTUATORS}"
                    rf"|(?:mechanisms\.)?{MECHANISMS})\b",
                    text):
                return "actuator"
        for submod, alias in TALOS_SUBMODULE_IMPORT.findall(text):
            name = alias or submod
            symbols = ACTUATORS if submod == "devices" else MECHANISMS
            if re.search(rf"\b{re.escape(name)}\.{symbols}\b", text):
                return "actuator"
    if any(PRODUCER.search(text) for text in sources):
        return "producer"
    if any(HOSTED.search(text) for text in sources) and not any(
            CLASS.search(text) for text in sources):
        return "hosted"
    return "observer"


def package_sources(directory):
    return [read(os.path.join(directory, f))
            for f in sorted(os.listdir(directory))
            if f.endswith((".h", ".cc", ".py")) and not is_test(f)
            and os.path.isfile(os.path.join(directory, f))]


def node_rules(directory):
    """[(language, testonly)] of the nodes `directory`'s BUILD file
    declares, parsed via AST (failing closed on SyntaxError)."""
    for build in ("BUILD", "BUILD.bazel"):
        path = os.path.join(directory, build)
        if os.path.isfile(path):
            text = read(path)
            try:
                tree = ast.parse(text, filename=path)
            except SyntaxError as error:
                raise MatrixError(
                    f"{path}: cannot parse BUILD file: {error}") from error
            aliases = dict(NODE_RULE_LANG)
            for node in ast.walk(tree):
                if isinstance(node, ast.Call) and callee(node) == "load":
                    for kw in node.keywords:
                        if (kw.arg and isinstance(kw.value, ast.Constant)
                                and kw.value.value in NODE_RULE_LANG):
                            aliases[kw.arg] = NODE_RULE_LANG[kw.value.value]
            rules = []
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call):
                    continue
                lang = aliases.get(callee(node))
                if lang is None:
                    continue
                is_testonly = any(
                    kw.arg == "testonly"
                    and isinstance(kw.value, ast.Constant)
                    and kw.value.value is True
                    for kw in node.keywords)
                rules.append((lang, is_testonly))
            return rules
    return []


def node_languages(directory):
    """The languages of the nodes `directory`'s BUILD file declares."""
    return {lang for lang, _ in node_rules(directory)}


def declares_node(directory):
    return bool(node_rules(directory))


def is_fixture(directory):
    """Every node rule `directory`'s BUILD file declares is testonly."""
    rules = node_rules(directory)
    return bool(rules) and all(testonly for _, testonly in rules)


def walk(root):
    for directory, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if not d.startswith((".", "bazel-")))
        yield directory, files


def node_packages(workspace, root):
    """Node packages under `root`, then those a manifest under it launches
    from elsewhere in the workspace."""
    found = []
    for directory, files in walk(root):
        if declares_node(directory):
            found.append(directory)
        for f in files:
            if f.endswith("_manifest.bzl"):
                nodes = NODES.search(read(os.path.join(directory, f)))
                for package in LABEL.findall(nodes.group(1) if nodes else ""):
                    full = os.path.join(workspace, package)
                    if os.path.isdir(full) and declares_node(full):
                        found.append(full)
    return found


def _owns_outputs(table):
    return isinstance(table, dict) and any(
        isinstance(table.get(key), dict) and table[key]
        for key in OUTPUT_SECTIONS)


class _Configs:
    """Reads TOML files once each; unreadable ones read as None."""

    def __init__(self):
        self.docs = {}

    def load(self, path):
        path = os.path.normpath(path)
        if path not in self.docs:
            try:
                with open(path, "rb") as f:
                    self.docs[path] = tomllib.load(f)
            except (OSError, ValueError):
                self.docs[path] = None
        return self.docs[path]

    def _own(self, path):
        """(node or None, owns an output) of one subsystem file alone: its
        `node` in its [subsystem] header or at its top level (config load
        refuses both), and an output section in either."""
        doc = self.load(path)
        if not isinstance(doc, dict):
            return None, False
        header = doc.get("subsystem")
        header = header if isinstance(header, dict) else {}
        node = next((value for value in (header.get("node"), doc.get("node"))
                     if isinstance(value, str)), None)
        return node, _owns_outputs(doc) or _owns_outputs(header)

    def subsystem_file(self, path, defaults=None):
        """(node or None, owns an output) of a subsystem file merged over
        its defaults file as config load merges them
        (talOS/configuration/config_parser.cc): `defaults` (a
        `[[subsystems]]` entry's) or else the file's `[subsystem] defaults`,
        whose own defaults config load refuses; the file's node wins over
        the defaults file's, and an output in either counts."""
        node, owns = self._own(path)
        doc = self.load(path)
        header = doc.get("subsystem") if isinstance(doc, dict) else None
        if defaults is None and isinstance(header, dict) and isinstance(
                header.get("defaults"), str):
            defaults = os.path.join(os.path.dirname(path), header["defaults"])
        if defaults is not None:
            base_node, base_owns = self._own(defaults)
            node = node or base_node
            owns = owns or base_owns
        return node, owns

    def robot_config(self, path, depth=0):
        """{name: (node or None, owns an output)} of the subsystems a robot
        config declares, after its `include`s, an entry overriding the
        included entry of its name field by field."""
        doc = self.load(path)
        entries = {}
        if not isinstance(doc, dict) or depth > CONFIG_DEPTH:
            return entries
        here = os.path.dirname(path)
        includes = doc.get("include")
        for include in ([includes] if isinstance(includes, str) else
                        includes if isinstance(includes, list) else []):
            if isinstance(include, str):
                entries.update(self.robot_config(os.path.join(here, include),
                                                 depth + 1))
        subsystems = doc.get("subsystems")
        if isinstance(subsystems, dict):  # [subsystems.<name>] tables
            subsystems = [dict(table, name=name)
                          for name, table in subsystems.items()
                          if isinstance(table, dict)]
        for entry in subsystems if isinstance(subsystems, list) else []:
            if not isinstance(entry, dict):
                continue
            node, owns = entries.get(entry.get("name"), (None, False))
            defaults = entry.get("defaults")
            if isinstance(entry.get("path"), str):
                node, owns = self.subsystem_file(
                    os.path.join(here, entry["path"]),
                    os.path.join(here, defaults)
                    if isinstance(defaults, str) else None)
            owns = owns or _owns_outputs(entry)
            if isinstance(entry.get("node"), str):
                node = entry["node"]
            entries[entry.get("name")] = (node, owns)
        return entries


def output_owners(workspace, files=()):
    """{real path of a node package: True} for every package a subsystem
    in a TOML config (`files` when given, else every `.toml` under
    `workspace`) runs with a motor, digital output or PWM output: in a
    subsystem file merged over its defaults file (`subsystem_file`: the node
    and the outputs may each come from either), a `[subsystems.<name>]`
    table, or a `[[subsystems]]` entry (its `path`, `defaults` and `node`,
    after the config's `include`s). A label names a package of the
    config's own Bazel repository, or with `@talos//` of `workspace`."""
    workspace = os.path.abspath(workspace)
    if files:
        tomls = [os.path.join(workspace, f) for f in files
                 if f.endswith(".toml")]
    else:
        tomls = []
        for directory, dirs, names in os.walk(workspace):
            dirs[:] = [d for d in dirs if not d.startswith((".", "bazel-"))
                       and d not in ("node_modules", "third_party")]
            tomls += [os.path.join(directory, f) for f in names
                      if f.endswith(".toml")]
    configs = _Configs()
    owners = {}
    for path in tomls:
        found = [configs.subsystem_file(path)]
        found += configs.robot_config(path).values()
        for node, owns in found:
            match = CONFIG_LABEL.fullmatch(node or "")
            if not owns or not match:
                continue
            root = (workspace if match.group(1) else
                    _repository_root(workspace, path))
            owners[os.path.realpath(os.path.join(root, match.group(2)))] = True
    return owners


def config_role(role, package, owners):
    """The stricter of the sources' `role` and the config's: a package a
    config runs with an output is an actuator. A fixture stays one, and so
    does a hosted Python package, which the C++ package it wraps answers
    for."""
    if role in (FIXTURE, "hosted"):
        return role
    return "actuator" if owners.get(os.path.realpath(package)) else role


def default_roots(files):
    """The roots checked when no PATH is given: NON_ROBOT_ROOTS and the
    in-tree robots among the tracked `files`."""
    return NON_ROBOT_ROOTS + _layers_policy.robot_roots(files)


def tracked_files():
    """Git-tracked workspace files (delegated to `tools/layers/policy.py`)."""
    return _layers_policy.tracked_files()


def targets(workspace, paths, files=()):
    """[(test file, or a node package without one, its inferred role)] for
    `paths`, or with none for default_roots(files); a package of testonly
    nodes (is_fixture) is listed with FIXTURE."""
    found, seen = [], set()
    owners = output_owners(workspace, files)
    for path in paths or default_roots(files):
        full = os.path.join(workspace, path)
        if os.path.isfile(full):
            package = os.path.dirname(full)
            found.append((full, config_role(
                infer_role(package_sources(package)), package, owners)))
        elif os.path.isdir(full):
            for package in node_packages(workspace, full):
                key = os.path.realpath(package)
                if key in seen:
                    continue
                seen.add(key)
                if is_fixture(package):
                    found.append((package, FIXTURE))
                    continue
                role = config_role(infer_role(package_sources(package)),
                                   package, owners)
                # A test in another language than the package's nodes (a
                # Python test of a C++ node's binding) is not a node test.
                languages = node_languages(package)
                tests = [os.path.join(package, f)
                         for f in sorted(os.listdir(package))
                         if is_test(f) and language(f) in languages]
                found.extend((test, role) for test in tests or [package])
        else:
            raise FileNotFoundError(path)
    return found
