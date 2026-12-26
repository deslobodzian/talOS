"""MuJoCo dependency confinement and standalone gateway plugin verification.

Ensures only `talOS/simulation/mujoco/` depends on `@mujoco` inside talOS
(REQ-SIM-01), refuses `MODULE.bazel` repo_name/use_repo aliases,
and fail-closed verifies standalone robot repository MuJoCo gateway plugin
packages (`talos_mujoco_gateway`).
"""

import ast
import os
import posixpath
import re
import sys

from .policy import (
    STARLARK_BASENAMES,
    _is_in_scanned_tree,
    _is_starlark_file,
)
from .starlark import (
    _collect_starlark_bindings,
    _eval_starlark_str,
    _eval_starlark_str_seq,
)


# The MuJoCo dependency (REQ-SIM-01): only packages under
# MUJOCO_PACKAGE may name `@mujoco`, so no node and not the RoboRIO program
# links it. Every tracked BUILD, BUILD.bazel and `.bzl` file elsewhere is
# scanned, talOS/ and tools/ included.
MUJOCO_PACKAGE = "talOS/simulation/mujoco/"
MUJOCO_LABEL_RE = re.compile(
    r"^@{1,2}(?:[^/@:]*[+~])?mujoco(?:[+~][^/:]*)?(?://|:|$)")
MUJOCO_LOAD_RE = re.compile(
    r"^(?:@{1,2}(?:(?:talos|_main)(?:[+~][^/]*)?)?)?"
    r"//talOS/simulation/mujoco(?:[/:]|$)")


def _statement_context(stmt):
    """Names the top-level statement a finding sits in: a rule or macro call
    with its `name`, a `def`, or an assignment."""
    if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
        call = stmt.value
        kind = call.func.id if isinstance(call.func, ast.Name) else "call"
        for kw in call.keywords:
            if kw.arg == "name" and isinstance(kw.value, ast.Constant):
                return f'{kind}(name = "{kw.value.value}")'
        return kind
    if isinstance(stmt, ast.FunctionDef):
        return f"def {stmt.name}"
    if isinstance(stmt, ast.Assign) and isinstance(stmt.targets[0], ast.Name):
        return f"{stmt.targets[0].id} = ..."
    return "top level"


def _is_module_bazel_file(path):
    base = os.path.basename(path)
    return base == "MODULE.bazel" or base.endswith(".MODULE.bazel")


def _scan_module_bazel(path, tree):
    """Refuses a `repo_name` alias or dynamic `bazel_dep` / `use_repo` alias
    for `mujoco` in any `MODULE.bazel` or `*.MODULE.bazel` file."""
    bindings = _collect_starlark_bindings(tree)
    found = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func_id = getattr(node.func, "id", "")
        if func_id == "bazel_dep":
            if (any(k.arg is None for k in node.keywords) or
                    any(isinstance(a, ast.Starred) for a in node.args)):
                found.setdefault(
                    node.lineno,
                    "bazel_dep uses *args or **kwargs splat; cannot verify "
                    "statically that mujoco has no repo_name alias "
                    "(fail closed)")
                continue
            kw = {k.arg: k.value for k in node.keywords}
            name_node = kw.get("name", node.args[0] if node.args else None)
            repo_node = kw.get(
                "repo_name", node.args[3] if len(node.args) > 3 else None)
            if repo_node is None:
                continue
            name_val = (
                _eval_starlark_str(name_node, bindings)
                if name_node is not None else None)
            repo_val = _eval_starlark_str(repo_node, bindings)
            if name_val is None or (name_val == "mujoco" and
                                    repo_val != "mujoco"):
                found.setdefault(
                    node.lineno,
                    "mujoco's bazel_dep sets a repo_name (or dynamic name); "
                    "the @mujoco check would not see its labels")
        elif func_id == "use_repo":
            if any(isinstance(a, ast.Starred) for a in node.args):
                found.setdefault(
                    node.lineno,
                    "use_repo uses *args splat; cannot verify statically "
                    "that mujoco is not aliased (fail closed)")
                continue
            for k in node.keywords:
                if k.arg is None:
                    found.setdefault(
                        node.lineno,
                        "use_repo uses **kwargs splat; cannot verify "
                        "statically that mujoco is not aliased (fail closed)")
                    continue
                val = _eval_starlark_str(k.value, bindings)
                if val is None:
                    found.setdefault(
                        node.lineno,
                        f"use_repo keyword `{k.arg}` has non-static value; "
                        f"cannot verify statically that mujoco is not aliased "
                        f"(fail closed)")
                elif val == "mujoco" and k.arg != "mujoco":
                    found.setdefault(
                        node.lineno,
                        f"use_repo aliases `mujoco` as `{k.arg}`; the "
                        f"@mujoco check would not see its labels")
    return sorted(found.items())


def scan_mujoco_labels(path, tree, *, allow_mujoco_dep=False):
    """Refuses a `@mujoco` label, or a load from `@mujoco` or the MuJoCo
    package, in a Starlark file outside MUJOCO_PACKAGE. When
    `allow_mujoco_dep` is True (verified standalone MuJoCo plugin BUILD files
    only), `@mujoco` dependency labels stay allowed while `load` from
    `@mujoco` or `//talOS/simulation/mujoco` remains refused. Returns
    `(line, detail)` pairs."""
    bindings = _collect_starlark_bindings(tree)
    found = {}
    for stmt in tree.body:
        context = _statement_context(stmt)
        for node in ast.walk(stmt):
            if (isinstance(node, ast.Call) and
                    isinstance(node.func, ast.Name) and
                    node.func.id == "load" and node.args):
                label = _eval_starlark_str(node.args[0], bindings)
                stripped = label.strip() if label is not None else None
                if (stripped is None or MUJOCO_LOAD_RE.match(stripped) or
                        MUJOCO_LABEL_RE.match(stripped)):
                    found.setdefault(getattr(node, "lineno", stmt.lineno), (
                        f"load from MuJoCo ({label}) outside "
                        f"{MUJOCO_PACKAGE}"))
                continue
            if allow_mujoco_dep:
                continue
            if not isinstance(node, (ast.Constant, ast.BinOp, ast.Call)):
                continue
            val = _eval_starlark_str(node, bindings)
            if val is not None and MUJOCO_LABEL_RE.match(val.strip()):
                found.setdefault(getattr(node, "lineno", stmt.lineno), (
                    f"{context} names `{val.strip()}`; only {MUJOCO_PACKAGE} "
                    f"may depend on MuJoCo"))
    return sorted(found.items())


_STANDALONE_MUJOCO_GATEWAY_BZL_RE = re.compile(
    r"^@{1,2}talos(?:\+[^/]*)?//talOS/build:mujoco\.bzl$")
_STANDALONE_NODE_RULE_NAMES = frozenset({
    "talos_cc_node",
    "talos_py_node",
    "talos_cc_shared_node",
})
_STANDALONE_PLUGIN_PRIVATE_CPP_KINDS = frozenset({
    "cc_library",
    "cc_import",
    "cc_shared_library",
    "objc_library",
    "alias",
})
_STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST = frozenset({
    "glob",
    "select",
    "Label",
})


def _standalone_plugin_rule_sources():
    """Allowed rule sources (native or approved external `.bzl`) in a verified
    standalone MuJoCo gateway plugin BUILD file."""
    return {
        "alias": (None,),
        "cc_binary": (None, "@rules_cc//cc:defs.bzl",
                      "@rules_cc//cc:cc_binary.bzl"),
        "cc_import": (None, "@rules_cc//cc:defs.bzl",
                      "@rules_cc//cc:cc_import.bzl"),
        "cc_library": (None, "@rules_cc//cc:defs.bzl",
                       "@rules_cc//cc:cc_library.bzl"),
        "cc_shared_library": (None, "@rules_cc//cc:defs.bzl",
                              "@rules_cc//cc:cc_shared_library.bzl"),
        "cc_test": (None, "@rules_cc//cc:defs.bzl",
                    "@rules_cc//cc:cc_test.bzl"),
        "config_setting": (None,),
        "constraint_value": (None, "@platforms//os:os.bzl",
                             "@platforms//cpu:cpu.bzl"),
        "copy_to_bin": ("@aspect_bazel_lib//lib:copy_to_bin.bzl",),
        "exports_files": (None,),
        "filegroup": (None,),
        "genrule": (None,),
        "objc_library": (None, "@rules_cc//cc:defs.bzl",
                         "@rules_cc//cc:objc_library.bzl"),
        "package": (None,),
        "platform": (None,),
        "py_binary": (None, "@rules_python//python:defs.bzl",
                      "@rules_python//python:py_binary.bzl"),
        "py_library": (None, "@rules_python//python:defs.bzl",
                       "@rules_python//python:py_library.bzl"),
        "py_test": (None, "@rules_python//python:defs.bzl",
                    "@rules_python//python:py_test.bzl"),
        "robot_model_sync_test": ("@talos//talOS/build:robot_model.bzl",),
        "sh_binary": (None, "@rules_shell//shell:sh_binary.bzl"),
        "sh_test": (None, "@rules_shell//shell:sh_test.bzl"),
        "talos_field_glb_parity_test": ("@talos//talOS/build:mujoco.bzl",),
        "talos_mujoco_gateway": ("@talos//talOS/build:mujoco.bzl",),
        "talos_mujoco_stepped_sim": ("@talos//talOS/build:mujoco.bzl",),
        "test_suite": (None,),
    }


def _normalize_external_bzl_source(label):
    """Normalizes Bzlmod `@@repo//...` to `@repo//...` for rule-source lookup."""
    if label.startswith("@@"):
        return "@" + label[2:]
    return label


def _is_package_private_visibility(vis, pkg):
    """True iff every visibility label in `vis` admits only package `pkg`
    (or nothing)."""
    if vis is None:
        return False
    pkg_self = f"//{pkg}:__pkg__" if pkg else "//:__pkg__"
    allowed = {"//visibility:private", ":__pkg__", pkg_self}
    return all(entry in allowed for entry in vis)


def _is_verified_standalone_mujoco_plugin_build(pkg, tree):
    """Fail-closed verifier for a standalone robot repo MuJoCo plugin package.

    Returns True ONLY when `tree` (the AST of `pkg`'s BUILD / BUILD.bazel):
    (a) loads `talos_mujoco_gateway` from `@talos//talOS/build:mujoco.bzl` and
        invokes it at top level,
    (b) loads/invokes no node rule (`talos_cc_node`, `talos_py_node`,
        `talos_cc_shared_node`) and no unverified `.bzl` macro or function, and
    (c) exports no C++ library or alias (`cc_library`, `cc_import`,
        `cc_shared_library`, `objc_library`, `alias`) outside `pkg` (refusing
        external `package(default_visibility = ...)` whenever any such rule
        lacks explicit package-private visibility, and refusing any explicit
        external or non-constant visibility on such a rule).
    """
    if any(isinstance(n, (ast.FunctionDef, ast.Lambda)) for n in ast.walk(tree)):
        return False
    allowed_sources = _standalone_plugin_rule_sources()
    bindings = _collect_starlark_bindings(tree, container_safe=True)
    top_level_calls = {
        stmt.value for stmt in tree.body
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)
    }

    loaded = {}  # local_name -> (raw_bzl_src, orig_symbol)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "load"):
            if node not in top_level_calls or not node.args:
                return False
            if (any(isinstance(a, ast.Starred) for a in node.args) or
                    any(k.arg is None for k in node.keywords)):
                return False
            bzl_src = _eval_starlark_str(node.args[0], bindings)
            if bzl_src is None:
                return False
            bzl_src = bzl_src.strip()
            norm_src = _normalize_external_bzl_source(bzl_src)
            entries = []
            for arg in node.args[1:]:
                sym = _eval_starlark_str(arg, bindings)
                if sym is None:
                    return False
                entries.append((sym, sym))
            for kw in node.keywords:
                sym = _eval_starlark_str(kw.value, bindings)
                if sym is None:
                    return False
                entries.append((kw.arg, sym))
            for local_name, orig_sym in entries:
                if (orig_sym in _STANDALONE_NODE_RULE_NAMES or
                        local_name in _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST or
                        local_name in ("load", "package", "native")):
                    return False
                if orig_sym == "talos_mujoco_gateway":
                    if not _STANDALONE_MUJOCO_GATEWAY_BZL_RE.match(bzl_src):
                        return False
                else:
                    if orig_sym not in allowed_sources:
                        return False
                    if norm_src not in allowed_sources[orig_sym]:
                        return False
                loaded[local_name] = (bzl_src, orig_sym)

    # Refuse shadowing any loaded symbol, recognized rule name, or nested
    # pure-expression builtin, and refuse aliasing rule/macro symbols on the
    # RHS of any assignment (`mk_lib = cc_library`, `pkg_cfg = package`).
    reserved = (set(loaded) | set(allowed_sources) |
                _STANDALONE_NODE_RULE_NAMES |
                _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST |
                {"load", "package", "native"})
    for node in ast.walk(tree):
        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
            if node.id in reserved:
                return False
        elif isinstance(node, ast.Assign):
            for val_node in ast.walk(node.value):
                if (isinstance(val_node, ast.Name) and
                        isinstance(val_node.ctx, ast.Load) and
                        val_node.id in reserved):
                    return False

    # Top-level statements may only be approved calls, simple assignments,
    # pass, or string docstrings (no top-level control flow hiding rules).
    for stmt in tree.body:
        if isinstance(stmt, (ast.Assign, ast.Pass)):
            continue
        if (isinstance(stmt, ast.Expr) and
                isinstance(stmt.value, ast.Constant) and
                isinstance(stmt.value.value, str)):
            continue
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
            continue
        return False

    default_visibility = ["//visibility:private"]
    saw_package = False
    has_gateway_call = False

    # Inspect EVERY call in the AST (fail closed):
    # - reject any attribute call (`native.cc_library`, `ALIAS.append`) or
    #   dynamic call (`funcs[0](...)`);
    # - top-level calls must be `load` or an approved rule from
    #   `allowed_sources`;
    # - non-top-level calls (inside rule args or assignments) must be in
    #   `_STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST` (`glob`, `select`, `Label`).
    for call in (n for n in ast.walk(tree) if isinstance(n, ast.Call)):
        if not isinstance(call.func, ast.Name):
            return False
        fname = call.func.id
        if call not in top_level_calls:
            if (fname in loaded or
                    fname not in _STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST):
                return False
            continue
        if fname == "load":
            continue
        if fname in loaded:
            canonical = loaded[fname][1]
        else:
            canonical = fname
            if (canonical not in allowed_sources or
                    None not in allowed_sources[canonical]):
                return False
        if canonical in _STANDALONE_NODE_RULE_NAMES:
            return False
        if canonical == "package":
            if saw_package:
                return False
            if (any(isinstance(a, ast.Starred) for a in call.args) or
                    any(k.arg is None for k in call.keywords)):
                return False
            saw_package = True
            for kw in call.keywords:
                if kw.arg == "default_visibility":
                    dv = _eval_starlark_str_seq(kw.value, bindings)
                    if dv is None:
                        return False
                    default_visibility = dv
        elif canonical == "talos_mujoco_gateway":
            if fname in loaded:
                has_gateway_call = True

    if not has_gateway_call:
        return False

    for call in top_level_calls:
        fname = call.func.id
        if fname == "load":
            continue
        canonical = loaded[fname][1] if fname in loaded else fname
        if canonical not in _STANDALONE_PLUGIN_PRIVATE_CPP_KINDS:
            continue
        if (any(isinstance(a, ast.Starred) for a in call.args) or
                any(k.arg is None for k in call.keywords)):
            return False
        vis_node = None
        for kw in call.keywords:
            if kw.arg == "visibility":
                vis_node = kw.value
                break
        if vis_node is not None:
            vis = _eval_starlark_str_seq(vis_node, bindings)
        else:
            vis = default_visibility
        if not _is_package_private_visibility(vis, pkg):
            return False

    return True


def discover_standalone_mujoco_plugin_packages(files, read, is_symlink=None):
    """Returns frozenset of package directories (e.g. `'sim/rebuilt'` or `''`)
    in a standalone robot repository whose BUILD/BUILD.bazel passes
    `_is_verified_standalone_mujoco_plugin_build`. Fails closed on symlinks,
    duplicate BUILD/BUILD.bazel files, or read/parse errors."""
    builds_by_pkg = {}
    for path in sorted(files):
        if not _is_in_scanned_tree(path):
            continue
        if posixpath.basename(path) not in STARLARK_BASENAMES:
            continue
        pkg = posixpath.dirname(path)
        builds_by_pkg.setdefault(pkg, []).append(path)

    verified = set()
    for pkg, paths in sorted(builds_by_pkg.items()):
        if len(paths) != 1:
            continue
        path = paths[0]
        if is_symlink is not None and is_symlink(path):
            continue
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"), filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError):
            continue
        if _is_verified_standalone_mujoco_plugin_build(pkg, tree):
            verified.add(pkg)
    return frozenset(verified)


def run_mujoco_checks(files, read, out=sys.stdout, is_symlink=None,
                      mujoco_plugin_packages=frozenset()):
    """Runs scan_mujoco_labels over every tracked Starlark file outside
    MUJOCO_PACKAGE and checks every `MODULE.bazel` / `*.MODULE.bazel` file.
    `BUILD` / `BUILD.bazel` files of verified standalone MuJoCo plugin packages
    (`mujoco_plugin_packages`) may reference `@mujoco` dependency labels while
    remaining forbidden from loading `@mujoco` or `//talOS/simulation/mujoco`.
    Returns the number of failures; fails closed on symlinks or unreadable /
    unparsable files."""
    failures = 0
    scanned = 0
    for path in sorted(files):
        is_mod = _is_module_bazel_file(path)
        is_star = _is_starlark_file(path)
        if is_symlink is not None and (
                is_mod or is_star or path.startswith("talOS/")) and (
                is_symlink(path)):
            failures += 1
            print(f"VIOLATION {path}: symlink cannot be verified statically "
                  f"for @mujoco confinement (fail closed)", file=out)
            continue
        if is_mod:
            try:
                tree = ast.parse(read(path).removeprefix("\ufeff"),
                                 filename=path)
            except (OSError, UnicodeDecodeError, SyntaxError) as exc:
                failures += 1
                print(f"VIOLATION {path}: cannot scan MODULE.bazel for "
                      f"@mujoco: {exc} (fail closed)", file=out)
                continue
            for line, detail in _scan_module_bazel(path, tree):
                failures += 1
                print(f"VIOLATION {path}:{line}: {detail}", file=out)
            for line, detail in scan_mujoco_labels(path, tree):
                failures += 1
                print(f"VIOLATION {path}:{line}: {detail}", file=out)
            continue
        if path.startswith(MUJOCO_PACKAGE) or not is_star:
            continue
        scanned += 1
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"), filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot scan for @mujoco: {exc} "
                  f"(fail closed)", file=out)
            continue
        allow_mujoco_dep = (
            posixpath.basename(path) in STARLARK_BASENAMES and
            posixpath.dirname(path) in mujoco_plugin_packages
        )
        for line, detail in scan_mujoco_labels(
                path, tree, allow_mujoco_dep=allow_mujoco_dep):
            failures += 1
            print(f"VIOLATION {path}:{line}: {detail}", file=out)
    if not failures:
        print(f"MuJoCo dependency check passed ({scanned} Starlark file(s) "
              f"outside {MUJOCO_PACKAGE})", file=out)
    return failures
