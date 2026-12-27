"""Static BUILD walk preventing public talOS libraries from leaking internals.

Verifies (AGENTS.md / REQ-SAFE-27) that no `deps`/`actual`/file-attribute path
or robot-visible `exports_files` from any non-testonly talOS target visible to
robot code reaches a privileged internal/wire target or its owned files
(`implementation_deps` ends header propagation).
"""

import ast
import posixpath
import sys

if __package__ and "." in __package__:
    from .. import build_ast_eval as _build_ast_eval
else:
    import build_ast_eval as _build_ast_eval

from .policy import (
    PUBLIC_FRAMEWORK_LIBRARIES,
    RESTRICTED_INTERNAL_TARGETS,
    RESTRICTED_WIRE_TARGETS,
    STARLARK_BASENAMES,
    _is_forbidden_include,
)
from .starlark import (
    _collect_starlark_bindings,
    _eval_starlark_str,
    _eval_starlark_str_seq,
)


def _main_repo_label(pkg, label):
    """`package:name` of a label written in `pkg`'s BUILD file, or None for
    one in another repository."""
    return _build_ast_eval.normalize_dep_label(
        pkg, label, keep_external=False, include_leading_slashes=False)


# Rule kinds the public library check knows, each with the files it may be
# loaded from (None: native). HEADER_KINDS are those whose dependents
# receive headers, with the attribute that carries them: a cc_library or
# objc_library hands on its `deps` (not its `implementation_deps`), an alias
# is its `actual`, and the two message macros hand on what
# run_public_library_deps_checks' macro_labels says. Every other kind
# listed makes nothing robot code takes headers from: a binary, a test, a
# shared library (a `dynamic_deps` edge links, it passes no header), a
# Python library, a node, a file copy, a test suite, and these talOS ones,
# read from their definitions: talos_bundle (a rule whose only provider is
# DefaultInfo: the bundle directory and its run script), talos_graph_test
# and talos_sim (macros over a py_test or py_binary, a genrule and a
# private _talos_config_sources rule whose DefaultInfo holds at most the
# stamp of its generated-directory check), talos_sim_test, and
# config_source_test's two (config_source_test, an analysis test rule that
# returns AnalysisTestResultInfo, and config_source_tree, a fixture rule
# that writes a directory of empty files and returns only DefaultInfo),
# hosted_framework_test (an analysis test rule; AnalysisTestResultInfo
# only), link_refusal_test (a test rule whose only provider is
# DefaultInfo: its script and the status and messages of a rerun link), and
# talos_mujoco_gateway and talos_mujoco_stepped_sim (macros over cc_binary). A
# kind not listed, or a listed name loaded from another file,
# fails closed: a macro may make a library.
def _rules_cc(kind):
    return (None, "@rules_cc//cc:defs.bzl", f"@rules_cc//cc:{kind}.bzl")


_TALOS_CONTRACT = ("//talOS/build:contract.bzl",
                   "@talos//talOS/build:contract.bzl")
_TALOS_MESSAGES = _TALOS_CONTRACT + ("//talOS/build:messages.bzl",
                                     "@talos//talOS/build:messages.bzl")
_TALOS_NODE = _TALOS_CONTRACT + ("//talOS/build:node.bzl",
                                 "@talos//talOS/build:node.bzl")
_TALOS_BUNDLE = _TALOS_CONTRACT + ("//talOS/build:bundle.bzl",
                                   "@talos//talOS/build:bundle.bzl")
_TALOS_SIM = _TALOS_CONTRACT + ("//talOS/build:sim.bzl",
                                "@talos//talOS/build:sim.bzl")
_TALOS_MUJOCO = ("//talOS/build:mujoco.bzl",
                 "@talos//talOS/build:mujoco.bzl")
_RULES_PYTHON = (None, "@rules_python//python:defs.bzl")
RULE_SOURCES = {
    "alias": (None,),
    "cc_binary": _rules_cc("cc_binary"),
    "cc_library": _rules_cc("cc_library"),
    "cc_shared_library": _rules_cc("cc_shared_library"),
    "cc_test": _rules_cc("cc_test"),
    "config_setting": (None,),
    "config_source_test": ("//talOS/build:config_source_test.bzl",),
    "config_source_tree": ("//talOS/build:config_source_test.bzl",),
    "constraint_setting": (None,),
    "constraint_value": (None,),
    "copy_to_bin": ("@aspect_bazel_lib//lib:copy_to_bin.bzl",),
    "exports_files": (None,),
    "filegroup": (None,),
    "flatbuffer_cc_library": ("@flatbuffers//:build_defs.bzl",),
    "genrule": (None,),
    "hosted_framework_test": ("//talOS/build:hosted_framework_test.bzl",),
    "link_refusal_test": ("//talOS/build:link_refusal_test.bzl",),
    "objc_library": _rules_cc("objc_library"),
    "platform": (None,),
    "py_binary": _RULES_PYTHON,
    "py_library": _RULES_PYTHON,
    "py_test": _RULES_PYTHON,
    "robot_model_sync_test": ("//talOS/build:robot_model.bzl",),
    "talos_bundle": _TALOS_BUNDLE,
    "talos_cc_node": _TALOS_NODE,
    "talos_cc_shared_node": _TALOS_NODE,
    "talos_graph_test": _TALOS_SIM,
    "talos_messages": _TALOS_MESSAGES,
    "talos_mujoco_gateway": _TALOS_MUJOCO,
    "talos_mujoco_stepped_sim": _TALOS_MUJOCO,
    "talos_py_node": _TALOS_NODE,
    "talos_robot": _TALOS_SIM,
    "talos_sim": _TALOS_SIM,
    "talos_sim_test": _TALOS_SIM,
    "test_suite": (None,),
    "toolchain": (None,),
}
HEADER_KINDS = {"alias": "actual", "cc_library": "deps",
                "flatbuffer_cc_library": "deps", "objc_library": "deps",
                "talos_messages": "deps"}
# The attributes whose files a kind hands on or compiles: a header listed
# in one reaches the compile of whatever depends on the target with no
# `deps` edge, so the walk reads them as well (a filegroup or a genrule's
# outputs in a library's `hdrs` hands on its `srcs`).
FILE_ATTRS = {"cc_library": ("hdrs", "srcs", "textual_hdrs"),
              "filegroup": ("srcs",), "genrule": ("srcs",),
              "objc_library": ("hdrs", "non_arc_srcs", "srcs",
                               "textual_hdrs")}
# The macros among HEADER_KINDS: the targets a call makes besides its own
# name are named `<name>_<suffix>`, and the walk reads each as the call.
MESSAGE_MACROS = ("flatbuffer_cc_library", "talos_messages")
# Where talos_messages is exported (contract.bzl) and implemented (messages.bzl):
# _talos_messages_model follows a single re-export load from contract.bzl into
# messages.bzl and reads def talos_messages from its body.
TALOS_MESSAGES_BZL = "talOS/build/contract.bzl"
TALOS_MESSAGES_IMPL_BZL = "talOS/build/messages.bzl"
# A visibility a macro gives its targets when the call names none, in place
# of the package default (talos_messages passes its own default on).
MACRO_DEFAULT_VISIBILITY = {"talos_messages": ("//visibility:public",)}
# Visibility that admits no robot code: talOS itself, Studio, the RoboRIO
# program and the tools package's own scripts. Any other entry (public, a
# robot, example or bench package, tools/scaffold_testdata's goldens, a
# package_group) lets robot code depend on the target.
_FRAMEWORK_ONLY_VISIBILITY = ("//talOS:", "//talOS/", "//studio:",
                              "//studio/")


def _robot_visible(entries):
    """The entries of a visibility list that admit robot code."""
    admitted = []
    for entry in entries:
        label = entry
        for prefix in ("@@_main//", "@_main//", "@@talos//", "@talos//",
                       "@@//", "@//"):
            if label.startswith(prefix):
                label = "//" + label[len(prefix):]
                break
        if (label in ("//visibility:private", "//tools:__pkg__") or
                label.startswith(":") or
                label.startswith(_FRAMEWORK_ONLY_VISIBILITY)):
            continue
        admitted.append(entry)
    return admitted


def _eval_label_list(node, bindings, globs=None):
    """The labels a BUILD attribute lists: what `_eval_starlark_str_seq`
    reads, with a `select()` of a literal dict read as the union of its
    branches (every label any configuration could take), or None. With a
    `globs` list, a `glob()` adds no label and is appended to it (a file
    attribute's glob matches only its own package's source files)."""
    if (globs is not None and isinstance(node, ast.Call) and
            isinstance(node.func, ast.Name) and node.func.id == "glob"):
        globs.append(node)
        return []
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
            node.func.id == "select" and len(node.args) == 1 and
            isinstance(node.args[0], ast.Dict) and
            None not in node.args[0].keys and
            all(k.arg == "no_match_error" for k in node.keywords)):
        labels = []
        for value in node.args[0].values:
            branch = _eval_label_list(value, bindings, globs)
            if branch is None:
                return None
            labels.extend(branch)
        return labels
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_label_list(node.left, bindings, globs)
        right = _eval_label_list(node.right, bindings, globs)
        if left is not None and right is not None:
            return left + right
        return None
    return _eval_starlark_str_seq(node, bindings)


def _rule_kind(func, loads):
    """The kind of a rule call: its RULE_SOURCES name when it is that rule
    (native, or loaded from a file RULE_SOURCES gives it), else a
    description naming what it really is."""
    if not isinstance(func, ast.Name):
        return f"`{ast.unparse(func)}`"
    if func.id not in loads:
        if None in RULE_SOURCES.get(func.id, ()):
            return func.id
        return f"`{func.id}`"
    source, symbol = loads[func.id]
    if source in RULE_SOURCES.get(symbol, ()):
        return symbol
    return f"`{symbol}` loaded from {source}"


def _macro_dep_parts(node):
    """The parts of a `deps` / `actual` value inside talos_messages' body:
    ("user", None) for the caller's own `deps`, ("sibling", None) for a
    target the macro makes (":" + ...), ("fixed", label) for a label it
    adds itself, or None for anything else."""
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        if (isinstance(node.left, ast.Constant) and
                isinstance(node.left.value, str) and
                node.left.value.startswith(":")):
            return [("sibling", None)]
        left = _macro_dep_parts(node.left)
        right = _macro_dep_parts(node.right)
        return None if left is None or right is None else left + right
    if isinstance(node, (ast.List, ast.Tuple)):
        parts = []
        for elt in node.elts:
            part = _macro_dep_parts(elt)
            if part is None:
                return None
            parts.extend(part)
        return parts
    if isinstance(node, ast.Name) and node.id == "deps":
        return [("user", None)]
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        if (node.func.id == "list" and len(node.args) == 1 and
                not node.keywords and isinstance(node.args[0], ast.Name) and
                node.args[0].id == "deps"):
            return [("user", None)]
        if (node.func.id == "str" and len(node.args) == 1 and
                not node.keywords):
            return _macro_dep_parts(node.args[0])
        if (node.func.id == "Label" and len(node.args) == 1 and
                not node.keywords and
                isinstance(node.args[0], ast.Constant) and
                isinstance(node.args[0].value, str)):
            return [("fixed", node.args[0].value)]
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        if node.value.startswith(":"):
            return [("sibling", None)]
        return [("fixed", node.value)]
    return None


def _loads_talos_messages_from_impl(tree):
    """True when `tree` loads `talos_messages` from `:messages.bzl`."""
    for stmt in tree.body:
        if not (isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)):
            continue
        call = stmt.value
        if not (isinstance(call.func, ast.Name) and call.func.id == "load" and
                call.args and isinstance(call.args[0], ast.Constant) and
                call.args[0].value in (":messages.bzl",
                                       "//talOS/build:messages.bzl")):
            continue
        for arg in call.args[1:]:
            if isinstance(arg, ast.Constant) and arg.value == "talos_messages":
                return True
        for kw in call.keywords:
            if (isinstance(kw.value, ast.Constant) and
                    kw.value.value == "talos_messages"):
                return True
    return False


def _talos_messages_model(tracked, read):
    """The labels talos_messages adds to the `deps` of the libraries it
    makes, read from its definition (TALOS_MESSAGES_BZL, or
    TALOS_MESSAGES_IMPL_BZL when re-exported from it): (labels, None),
    or (None, why) when the body names a dependency any other way. Its
    libraries' other `deps` are the call's own `deps`, and the targets it
    makes itself, whose `deps` are among those read here."""
    if TALOS_MESSAGES_BZL not in tracked:
        return None, f"{TALOS_MESSAGES_BZL} is not tracked"
    source_bzl = TALOS_MESSAGES_BZL
    try:
        tree = ast.parse(read(source_bzl).removeprefix("\ufeff"),
                         filename=source_bzl)
    except (OSError, UnicodeDecodeError, SyntaxError) as exc:
        return None, f"{source_bzl}: cannot read or parse: {exc}"
    defs = [node for node in tree.body if isinstance(node, ast.FunctionDef)
            and node.name == "talos_messages"]
    if not defs and _loads_talos_messages_from_impl(tree):
        if TALOS_MESSAGES_IMPL_BZL not in tracked:
            return None, f"{TALOS_MESSAGES_IMPL_BZL} is not tracked"
        source_bzl = TALOS_MESSAGES_IMPL_BZL
        try:
            tree = ast.parse(read(source_bzl).removeprefix("\ufeff"),
                             filename=source_bzl)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            return None, f"{source_bzl}: cannot read or parse: {exc}"
        defs = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                and node.name == "talos_messages"]
    if len(defs) != 1:
        return None, (f"{source_bzl}: {len(defs)} definitions of "
                      f"talos_messages, expected one")
    fixed = []
    for node in ast.walk(defs[0]):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute) and isinstance(func.value,
                                                          ast.Name):
            callee = func.attr if func.value.id == "native" else None
        else:
            callee = func.id if isinstance(func, ast.Name) else None
        if callee not in HEADER_KINDS:
            continue
        for keyword in node.keywords:
            if keyword.arg is None:
                return None, (f"{source_bzl}:{keyword.lineno}: "
                              f"talos_messages passes **kwargs to {callee}")
            if keyword.arg not in ("deps", "actual"):
                continue
            parts = _macro_dep_parts(keyword.value)
            if parts is None:
                return None, (f"{source_bzl}:{keyword.lineno}: "
                              f"talos_messages' {callee} {keyword.arg} "
                              f"`{ast.unparse(keyword.value)}` is not the "
                              f"caller's deps, a target it makes or a "
                              f"label constant")
            fixed.extend(label for kind, label in parts if kind == "fixed")
    return fixed, None


def run_public_library_deps_checks(files, read, out=sys.stdout):
    """Fails when a privileged target (RESTRICTED_INTERNAL_TARGETS,
    RESTRICTED_WIRE_TARGETS) is reached through the `deps` of a talOS
    library robot code may depend on, rather than through its
    `implementation_deps`: `deps` hands a library's headers, and those of
    everything its own `deps` reach, to every target that depends on it, so
    robot code could include the privileged target's headers (AGENTS.md).
    Every privileged target is visible to every talOS package, so any talOS
    library could wrap one.

    The walk starts from every rule in a tracked talOS BUILD file of a
    kind in HEADER_KINDS or FILE_ATTRS that is not testonly, not
    privileged itself (its visibility is the Bazel visibility check's), and
    whose visibility (its own, else the macro's default, else the package's
    `default_visibility`, else private) admits robot code
    (_robot_visible). //talOS/node:node and //talOS/devices:devices
    (PUBLIC_FRAMEWORK_LIBRARIES) must be among them. A testonly target is
    not a start: only a testonly target can depend on it, so nothing that
    ships does, and a robot's tests may reach framework internals through
    //talOS/node:testing and the other test fixtures by design.

    It follows `deps` transitively through every rule of this repository
    they name, an alias by its `actual` (in the package or another,
    chained), from the BUILD files' text. The message macros are modelled:
    flatbuffer_cc_library hands on its `deps` (its own are @flatbuffers
    targets), and talos_messages hands on its `deps` plus the labels its
    definition in TALOS_MESSAGES_BZL adds, read from that body on every run
    (_talos_messages_model); a target either makes beside its name
    (`<name>_<suffix>`) is read as the call. It also follows the FILE_ATTRS
    attributes (a filegroup, or a genrule by its own or an output's name,
    by its `srcs`) and refuses a file a privileged target lists
    (privileged_files) reached there, and a robot-visible `exports_files`
    of one: a header in a public library's `hdrs` reaches robot code with
    no `deps` edge. It fails closed when a BUILD
    file is missing or does not parse, a talOS BUILD file holds a rule of
    a kind not in RULE_SOURCES (a macro, or a known name loaded from
    another file) or a library with a computed name or visibility, a
    reached rule is not found exactly once (one a comprehension makes),
    its kind is not one of HEADER_KINDS or FILE_ATTRS, its `deps` /
    `actual` / file attributes are not string constants (a name loaded
    from a .bzl file, `**kwargs`, a select() that is not a dict literal of
    such lists; a dict literal's branches count as their union), or a file
    attribute's glob() is in a package holding a privileged target, whose
    files it may match. Another repository's labels end the
    walk. A repository without `talOS/` is not checked."""
    if not any(path.startswith("talOS/") for path in files):
        return 0
    privileged = frozenset(RESTRICTED_INTERNAL_TARGETS +
                           RESTRICTED_WIRE_TARGETS)
    tracked = set(files)
    parsed = {}
    failures = 0

    def violation(message):
        nonlocal failures
        failures += 1
        print(f"VIOLATION {message}", file=out)

    def package_rules(pkg):
        """(build, {name: [call]}, bindings, loads, [rule call],
        default visibility or None when computed, {genrule output: [call]}),
        or (None, why)."""
        if pkg in parsed:
            return parsed[pkg]
        build = next((f"{pkg}/{base}" for base in ("BUILD", "BUILD.bazel")
                      if f"{pkg}/{base}" in tracked), None)
        if build is None:
            parsed[pkg] = (None, f"no BUILD file in {pkg}/")
            return parsed[pkg]
        try:
            tree = ast.parse(read(build).removeprefix("\ufeff"),
                             filename=build)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            parsed[pkg] = (None, f"{build}: cannot read or parse: {exc}")
            return parsed[pkg]
        bindings = _collect_starlark_bindings(tree)
        loads, rules, calls = {}, {}, []
        default_visibility = ["//visibility:private"]
        statements = {id(stmt.value) for stmt in tree.body
                      if isinstance(stmt, ast.Expr)}
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            if (isinstance(node.func, ast.Name) and node.func.id == "load" and
                    node.args and isinstance(node.args[0], ast.Constant)):
                source = node.args[0].value
                if source.startswith(":"):
                    source = f"//{pkg}{source}"
                for arg in node.args[1:]:
                    if isinstance(arg, ast.Constant):
                        loads[arg.value] = (source, arg.value)
                for keyword in node.keywords:
                    if keyword.arg and isinstance(keyword.value, ast.Constant):
                        loads[keyword.arg] = (source, keyword.value.value)
                continue
            if isinstance(node.func, ast.Name) and node.func.id == "package":
                for keyword in node.keywords:
                    if keyword.arg in (None, "default_visibility"):
                        default_visibility = (
                            None if keyword.arg is None else
                            _eval_starlark_str_seq(keyword.value, bindings))
                continue
            named = False
            for keyword in node.keywords:
                if keyword.arg == "name":
                    named = True
                    name = _eval_starlark_str(keyword.value, bindings)
                    if name is not None:
                        rules.setdefault(name, []).append(node)
            if named or id(node) in statements:
                calls.append(node)
        # A genrule's outputs, by name: a label naming one is the genrule.
        outputs = {}
        for name, made in rules.items():
            for call in made:
                if _rule_kind(call.func, loads) != "genrule":
                    continue
                outs = next((k.value for k in call.keywords
                             if k.arg == "outs"), None)
                for out_name in (_eval_starlark_str_seq(outs, bindings) or []
                                 if outs is not None else []):
                    outputs.setdefault(out_name, []).append(call)
        parsed[pkg] = (build, rules, bindings, loads, calls,
                       default_visibility, outputs)
        return parsed[pkg]

    def keyword_value(call, attr):
        return next((k.value for k in call.keywords if k.arg == attr), None)

    starts, exported = [], []
    for build in sorted(f for f in files if f.startswith("talOS/") and
                        posixpath.basename(f) in STARLARK_BASENAMES):
        pkg = posixpath.dirname(build)
        found = package_rules(pkg)
        if found[0] is None:
            violation(f"{found[1]} (fail closed)")
            continue
        _, _, bindings, loads, calls, default_visibility, _ = found
        for call in calls:
            kind = _rule_kind(call.func, loads)
            if kind not in RULE_SOURCES:
                violation(f"{build}:{call.lineno}: a rule of kind {kind}, "
                          f"which the check does not know: it may make a "
                          f"library robot code takes headers from (fail "
                          f"closed)")
                continue
            if kind == "exports_files":
                exported.append((build, pkg, call, bindings,
                                 default_visibility))
                continue
            if kind not in HEADER_KINDS and kind not in FILE_ATTRS:
                continue
            name_node = keyword_value(call, "name")
            name = (None if name_node is None else
                    _eval_starlark_str(name_node, bindings))
            if name is None:
                violation(f"{build}:{call.lineno}: a {kind} whose name is "
                          f"not a string constant, so whether robot code "
                          f"may depend on it cannot be checked (fail "
                          f"closed)")
                continue
            testonly = keyword_value(call, "testonly")
            if (isinstance(testonly, ast.Constant) and
                    testonly.value in (True, 1)):
                continue
            label = f"{pkg}:{name}"
            if label in privileged:
                continue
            if any(k.arg is None for k in call.keywords):
                visibility = None
            elif keyword_value(call, "visibility") is not None:
                visibility = _eval_starlark_str_seq(
                    keyword_value(call, "visibility"), bindings)
            elif kind in MACRO_DEFAULT_VISIBILITY:
                visibility = list(MACRO_DEFAULT_VISIBILITY[kind])
            else:
                visibility = default_visibility
            if visibility is None:
                violation(f"{build}:{call.lineno}: //{label}'s visibility "
                          f"is not a list of string constants, so whether "
                          f"robot code may depend on it cannot be checked "
                          f"(fail closed)")
                continue
            if _robot_visible(visibility):
                starts.append(label)
    for library in PUBLIC_FRAMEWORK_LIBRARIES:
        if library not in starts:
            violation(f"//{library} is not among the libraries robot code "
                      f"may depend on that the walk starts from, so the "
                      f"check would pass without reading it (fail closed)")

    messages_model = None

    def macro_labels(kind, build, target, call, bindings, via):
        """The labels a message macro call hands on, as written, with the
        line of each, or None after reporting why not."""
        nonlocal messages_model
        labels = []
        node = keyword_value(call, "deps")
        if any(k.arg is None for k in call.keywords):
            node = None
        elif node is None:
            node = ast.List(elts=[])
        found = _eval_label_list(node, bindings) if node is not None else None
        if found is None:
            violation(f"{build}:{call.lineno}: the {kind} //{target}'s "
                      f"deps are not a list of string constants, so they "
                      f"cannot be checked ({via}; fail closed)")
            return None
        labels.extend((call.lineno, label) for label in found)
        if kind == "talos_messages":
            if messages_model is None:
                messages_model = _talos_messages_model(tracked, read)
                if messages_model[0] is None:
                    violation(f"{messages_model[1]}, so no talos_messages "
                              f"target can be checked ({via}; fail closed)")
            if messages_model[0] is None:
                return None
            labels.extend((call.lineno, label)
                          for label in messages_model[0])
        return labels

    privileged_packages = {target.split(":", 1)[0] for target in privileged}
    owned = {}

    def edge_labels(pkg, call):
        """The labels `call` lists in deps and implementation_deps, in
        `pkg`'s main-repository form; unreadable lists add none."""
        bindings = package_rules(pkg)[2]
        labels = set()
        for attr in ("deps", "implementation_deps"):
            node = keyword_value(call, attr)
            for label in (_eval_label_list(node, bindings) or []
                          if node is not None else []):
                labels.add(_main_repo_label(pkg, label))
        return labels

    def shared_header_libraries(pkg, target, call):
        """The libraries of `pkg`, not privileged, that a privileged
        target (`call`) depends on or that depend on it, directly."""
        rules, loads = package_rules(pkg)[1], package_rules(pkg)[3]
        mine = edge_labels(pkg, call)
        libraries = []
        for name, made in sorted(rules.items()):
            label = f"{pkg}:{name}"
            if label in privileged or len(made) != 1 or _rule_kind(
                    made[0].func, loads) not in ("cc_library",
                                                 "objc_library"):
                continue
            if label in mine or target in edge_labels(pkg, made[0]):
                libraries.append(made[0])
        return libraries

    def privileged_files(pkg):
        """{file label: the privileged target of `pkg` that lists it in a
        FILE_ATTRS attribute}. A header it shares with the `hdrs` or
        `textual_hdrs` of a library of its package that is not privileged
        and that it depends on, or that depends on it (through deps or
        implementation_deps), is that library's, unless its path is one the
        source scan forbids robot code to include: the library declares
        it, and the privileged target implements it or re-lists it."""
        if pkg in owned:
            return owned[pkg]
        owned[pkg] = {}
        found = package_rules(pkg)
        if pkg not in privileged_packages or found[0] is None:
            return owned[pkg]
        build, rules, bindings, loads = found[:4]
        for target in sorted(t for t in privileged
                             if t.split(":", 1)[0] == pkg):
            calls = rules.get(target.split(":", 1)[1], [])
            if len(calls) > 1:
                violation(f"{build}: {len(calls)} rules named "
                          f"'{target.split(':', 1)[1]}', so the files of the "
                          f"privileged //{target} cannot be told apart "
                          f"(fail closed)")
            if len(calls) != 1:
                # No such target: it lists no file.
                continue
            call = calls[0]
            listed, kind = [], _rule_kind(call.func, loads)
            for attr in FILE_ATTRS.get(kind, ()):
                node = keyword_value(call, attr)
                globs = []
                if any(k.arg is None for k in call.keywords):
                    labels = None
                elif node is None:
                    labels = []
                else:
                    labels = _eval_label_list(node, bindings, globs)
                if labels is None or globs:
                    violation(f"{build}:{call.lineno}: the privileged "
                              f"//{target}'s {attr} are not a list of string "
                              f"constants, so the files it owns cannot be "
                              f"told apart (fail closed)")
                    continue
                listed.extend(labels)
            reused = set()
            for library in shared_header_libraries(pkg, target, call):
                for attr in ("hdrs", "textual_hdrs"):
                    node = keyword_value(library, attr)
                    reused.update(
                        _main_repo_label(pkg, label) for label in
                        (_eval_label_list(node, bindings) or []
                         if node is not None else []))
            for label in listed:
                label = _main_repo_label(pkg, label)
                if label is None or (
                        label in reused and not _is_forbidden_include(
                            label.replace(":", "/", 1))):
                    continue
                owned[pkg].setdefault(label, target)
        return owned[pkg]

    # An exported file robot code may name is handed to it with no rule.
    for build, pkg, call, bindings, default_visibility in exported:
        node = keyword_value(call, "visibility")
        visibility = (["//visibility:public"] if node is None else
                      _eval_starlark_str_seq(node, bindings))
        names = (_eval_starlark_str_seq(call.args[0], bindings)
                 if call.args else None)
        if visibility is None or names is None:
            violation(f"{build}:{call.lineno}: exports_files whose files or "
                      f"visibility are not string constants, so what it "
                      f"hands robot code cannot be checked (fail closed)")
            continue
        if not _robot_visible(visibility):
            continue
        for name in names:
            label = _main_repo_label(pkg, name)
            owner = privileged_files(pkg).get(label)
            if owner is not None:
                violation(f"{build}:{call.lineno}: exports_files hands robot "
                          f"code //{label}, a file of the privileged "
                          f"//{owner} (AGENTS.md / REQ-SAFE-27)")

    # A target is judged once, from the first start that reaches it: the
    # libraries every robot node links first, so a finding names the
    # shortest chain from them. `seen_alias_only` prevents an alias-only walk
    # to a non-header rule (e.g. a public alias to a cc_binary) from masking a
    # later non-alias edge from a cc_library to that same alias/target.
    seen = set()
    seen_alias_only = set()
    for library in dict.fromkeys(PUBLIC_FRAMEWORK_LIBRARIES +
                                 tuple(sorted(starts))):
        if library not in starts:
            continue
        # (target, the chain of labels from the start to it, whether it
        # was reached as a file, whether every step so far was an alias)
        stack = [(library, (f"//{library}",), False, True)]
        while stack:
            target, chain, as_file, via_alias_only = stack.pop()
            if target in seen or (via_alias_only and
                                  target in seen_alias_only):
                continue
            via = " -> ".join(chain)
            pkg, name = target.split(":", 1)
            found = package_rules(pkg)
            if found[0] is None:
                seen.add(target)
                violation(f"{via}: {found[1]} (fail closed)")
                continue
            build, rules, bindings, loads, _, _, outputs = found
            calls = rules.get(name, [])
            if not calls:
                calls = [
                    call for maker, made in rules.items()
                    if name.startswith(maker + "_") for call in made
                    if _rule_kind(call.func, loads) in MESSAGE_MACROS]
            if not calls:
                calls = outputs.get(name, [])
            if not calls and as_file:
                # A source file: whose it is was judged where it is listed.
                seen.add(target)
                continue
            if len(calls) != 1:
                seen.add(target)
                violation(f"{build}: {len(calls)} rules named '{name}', "
                          f"expected one ({via}; fail closed)")
                continue
            call = calls[0]
            kind = _rule_kind(call.func, loads)
            attr = HEADER_KINDS.get(kind)
            if attr is None and kind not in FILE_ATTRS:
                # A public alias to a known non-header rule (e.g. a cc_binary
                # such as //talOS/systemcore:hardware_node) exposes no headers,
                # just like a public cc_binary itself. Non-alias edges (deps or
                # file attrs) and unknown rule kinds still fail closed.
                if via_alias_only and len(chain) > 1 and kind in RULE_SOURCES:
                    seen_alias_only.add(target)
                    continue
                seen.add(target)
                violation(f"{build}:{call.lineno}: //{target} is a {kind}, "
                          f"whose dependencies the check cannot see ({via}; "
                          f"fail closed)")
                continue
            if via_alias_only and kind == "alias":
                seen_alias_only.add(target)
            else:
                seen.add(target)
            # (line, label as written, attribute, whether a file attribute)
            edges = []
            if kind in MESSAGE_MACROS:
                found_labels = macro_labels(kind, build, target, call,
                                            bindings, via)
                if found_labels is None:
                    continue
                edges = [(lineno, label, attr, False)
                         for lineno, label in found_labels]
            for keyword in call.keywords if kind not in MESSAGE_MACROS else ():
                file_attr = keyword.arg in FILE_ATTRS.get(kind, ())
                if keyword.arg is not None and keyword.arg != attr and (
                        not file_attr):
                    continue
                globs = []
                if keyword.arg is None:
                    labels = None
                elif keyword.arg == "actual":
                    actual = _eval_starlark_str(keyword.value, bindings)
                    labels = None if actual is None else [actual]
                else:
                    labels = _eval_label_list(keyword.value, bindings,
                                              globs if file_attr else None)
                if labels is None:
                    what = keyword.arg or attr
                    violation(
                        f"{build}:{keyword.lineno}: //{target}'s {what} "
                        f"{'is' if what == 'actual' else 'are'} not "
                        f"{'a string constant' if what == 'actual' else 'a list of string constants'}, "
                        f"so they cannot be checked ({via}; fail closed)")
                    continue
                if globs and pkg in privileged_packages:
                    violation(f"{build}:{keyword.lineno}: //{target}'s "
                              f"{keyword.arg} glob() the package of a "
                              f"privileged target, whose files it may "
                              f"match ({via}; fail closed)")
                edges.extend((keyword.lineno, label, keyword.arg, file_attr)
                             for label in labels)
            for lineno, label, edge_attr, file_edge in edges:
                reached = _main_repo_label(pkg, label)
                if reached is None:
                    continue
                owner = privileged_files(reached.split(":", 1)[0]).get(
                    reached)
                if reached in privileged and len(chain) == 1:
                    violation(f"{build}:{lineno}: //{library} lists the "
                              f"privileged {label} in {edge_attr}, which "
                              f"hands its headers to robot code that depends "
                              f"on it; it belongs in implementation_deps "
                              f"(AGENTS.md / REQ-SAFE-27)")
                elif reached in privileged:
                    violation(f"{build}:{lineno}: //{library} reaches the "
                              f"privileged //{reached} through {edge_attr} "
                              f"({via} -> //{reached}), which hands its "
                              f"headers to robot code that depends on it; it "
                              f"belongs in "
                              f"implementation_deps (AGENTS.md / "
                              f"REQ-SAFE-27)")
                elif owner is not None:
                    violation(f"{build}:{lineno}: //{library} hands robot "
                              f"code //{reached}, a file of the privileged "
                              f"//{owner}, through //{target}'s {edge_attr} "
                              f"({via} -> //{reached}); a privileged "
                              f"target's files are its own (AGENTS.md / "
                              f"REQ-SAFE-27)")
                else:
                    stack.append((reached, chain + (f"//{reached}",),
                                  file_edge,
                                  via_alias_only and kind == "alias"))
    if not failures:
        print(f"Public library deps check passed ({len(set(starts))} talOS "
              f"targets robot code may depend on and the rules and files "
              f"they reach)", file=out)
    return failures
