"""Python `talos` public API metadata extraction and pass-1 AST scan.

Reads public `talos` module metadata (`talos_python_api`, `c_abi_symbols`,
`talos_private_names`), resolves unmutated literal string-tuple loop bindings
(`_literal_string_tuple_names`), scans robot Python files for private `talos`
reaches, C ABI bypasses, and AGENTS.md safety violations (`scan_python_text`),
and orchestrates `run_python_checks`.
"""

import ast
import re
import sys

from .policy import (
    NON_NODE_CLI_FILES,
    ROBOT_SAFETY_PYTHON_NAMES,
    SourceViolation,
    _is_in_scanned_tree,
    _is_test_or_fixture_path,
)
from .python_objects import scan_python_objects


# Robot Python reaches talOS only through the public `talos` API
# (allowed dependencies and layer isolation; AGENTS.md / REQ-CONTRACT-15). Where that
# API is read from, and the C ABI header whose entry points robot code
# never names.
TALOS_PYTHON_PACKAGE = "talOS/python/talos/"
NODE_API_HEADER = "talOS/node_api/node_api.h"
NODE_API_INCLUDE_RE = re.compile(
    r'^\s*#include\s+"(talOS/node_api/[^"]+)"', re.MULTILINE
)
# A string naming a private module or name under `talos` (an
# importlib.import_module / __import__ / sys.modules literal), and the C
# ABI's library, which robot code would load only to bypass the wrapper.
PRIVATE_TALOS_STRING_RE = re.compile(r"\btalos(?:\.[A-Za-z0-9_]+)*\._")
TALOS_LIBRARY_STRING = "libtalos_node"
C_ABI_SYMBOL_RE = re.compile(r"\b(talos_[a-z0-9_]+)\s*\(")
C_ABI_NAME_RE = re.compile(r"\btalos_[a-z0-9_]+\b")


def talos_python_api(files, read):
    """The names of the public `talos` modules that hand on the C ABI's
    ctypes binding without a leading underscore: ({module: names}, [problem]),
    or (None, []) when this repository holds no talOS/python/talos.

    Each `talos/<name>.py` without a leading underscore is a public module
    (`__init__.py` is `talos`). A name it binds by importing it from
    `talos._abi` (`lib`, the loaded libtalos_node) is the private binding's,
    unless its own `__all__` or talos' exports it (TalosError)."""
    sources = sorted(path for path in files
                     if path.startswith(TALOS_PYTHON_PACKAGE) and
                     path.endswith(".py") and
                     "/" not in path[len(TALOS_PYTHON_PACKAGE):])
    if not sources:
        return None, []
    blocked, exported, problems = {}, {}, []
    for path in sources:
        stem = path[len(TALOS_PYTHON_PACKAGE):-len(".py")]
        if stem.startswith("_") and stem != "__init__":
            continue
        module = "talos" if stem == "__init__" else f"talos.{stem}"
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"),
                             filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError) as exc:
            problems.append(f"{path}: cannot read or parse the talos API: "
                            f"{exc}")
            continue
        names = set()
        exported[module] = set()
        for stmt in tree.body:
            if (isinstance(stmt, ast.ImportFrom) and stmt.level == 0 and
                    stmt.module == "talos._abi"):
                names.update(alias.asname or alias.name
                             for alias in stmt.names)
            elif (isinstance(stmt, ast.Assign) and
                  any(isinstance(t, ast.Name) and t.id == "__all__"
                      for t in stmt.targets)):
                value = stmt.value
                if not (isinstance(value, (ast.List, ast.Tuple)) and all(
                        isinstance(e, ast.Constant) and
                        isinstance(e.value, str) for e in value.elts)):
                    problems.append(f"{path}: __all__ is not a literal list "
                                    f"of strings")
                    continue
                exported[module] = {e.value for e in value.elts}
        blocked[module] = names
    for module, names in blocked.items():
        names -= exported[module] | exported.get("talos", set())
    return blocked, problems


def c_abi_symbols(files, read):
    """The C ABI's entry point names (NODE_API_HEADER and any split sibling
    talOS/node_api/*.h headers it includes), or an empty set when this
    repository holds none."""
    if NODE_API_HEADER not in files:
        return frozenset()
    seen = set()
    stack = [NODE_API_HEADER]
    symbols = set()
    while stack:
        path = stack.pop()
        if path in seen or path not in files:
            continue
        seen.add(path)
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError):
            continue
        symbols.update(C_ABI_SYMBOL_RE.findall(text))
        for inc in NODE_API_INCLUDE_RE.findall(text):
            if inc not in seen:
                stack.append(inc)
    return frozenset(symbols)


def _literal_string_tuple_names(tree, parents, expr):
    """Returns a tuple of literal strings when `expr` is a loop/comprehension
    target iterating directly over a literal tuple of strings or a single-
    assigned module-level constant tuple of strings; otherwise None."""
    if not isinstance(expr, ast.Name):
        return None
    target_name = expr.id
    # Collect single-assigned module-level constant string tuples (excluding
    # any name mutated or reassigned anywhere in the file).
    const_tuples, assign_counts = {}, {}
    mutated = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Global, ast.Nonlocal)):
            mutated.update(node.names)
        elif isinstance(node, (ast.AugAssign, ast.NamedExpr)):
            mutated.update(n.id for n in ast.walk(node.target)
                           if isinstance(n, ast.Name))
        elif isinstance(node, ast.Delete):
            for t in node.targets:
                mutated.update(n.id for n in ast.walk(t)
                               if isinstance(n, ast.Name))
        elif isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Name):
                    assign_counts[t.id] = assign_counts.get(t.id, 0) + 1
    if target_name in mutated:
        return None
    for stmt in tree.body:
        if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1
                and isinstance(stmt.targets[0], ast.Name)):
            name = stmt.targets[0].id
            if (assign_counts.get(name) == 1 and name not in mutated and
                    isinstance(stmt.value, ast.Tuple) and
                    all(isinstance(e, ast.Constant) and isinstance(e.value, str)
                        for e in stmt.value.elts)):
                const_tuples[name] = tuple(e.value for e in stmt.value.elts)

    def resolve_iter(node):
        if isinstance(node, ast.Tuple) and all(
                isinstance(e, ast.Constant) and isinstance(e.value, str)
                for e in node.elts):
            return tuple(e.value for e in node.elts)
        if isinstance(node, ast.Name) and node.id in const_tuples:
            return const_tuples[node.id]
        return None

    cur = expr
    while cur in parents:
        cur = parents[cur]
        if isinstance(cur, (ast.ListComp, ast.SetComp, ast.DictComp,
                            ast.GeneratorExp)):
            for gen in cur.generators:
                if isinstance(gen.target, ast.Name) and gen.target.id == target_name:
                    return resolve_iter(gen.iter)
        elif isinstance(cur, (ast.For, ast.AsyncFor)):
            if isinstance(cur.target, ast.Name) and cur.target.id == target_name:
                return resolve_iter(cur.iter)
        elif isinstance(cur, (ast.FunctionDef, ast.AsyncFunctionDef,
                              ast.Lambda)):
            args = cur.args
            params = {a.arg for a in (args.posonlyargs + args.args + args.kwonlyargs +
                                      [x for x in (args.vararg, args.kwarg) if x])}
            if target_name in params:
                return None
            break
        elif isinstance(cur, ast.ClassDef):
            break
    return None


def talos_private_names(files, read):
    """Every private name (a leading underscore, not a dunder) the talos
    package uses as an attribute, a definition, a variable or a string, with
    each class's `__x` also as its mangled `_<Class>__x`: the names a robot
    class extending a talos class must not use, since they may be the base
    class's own. None when this repository holds no talOS/python/talos or a
    file of it cannot be read (fail closed: every private name is then
    refused in such a class)."""
    sources = sorted(path for path in files
                     if path.startswith(TALOS_PYTHON_PACKAGE) and
                     path.endswith(".py") and
                     "/" not in path[len(TALOS_PYTHON_PACKAGE):])
    if not sources:
        return None
    names = set()
    for path in sources:
        try:
            tree = ast.parse(read(path).removeprefix("\ufeff"),
                             filename=path)
        except (OSError, UnicodeDecodeError, SyntaxError):
            return None
        for cls in ast.walk(tree):
            if not isinstance(cls, ast.ClassDef):
                continue
            for node in ast.walk(cls):
                attr = node.attr if isinstance(node, ast.Attribute) else None
                if attr and attr.startswith("__") and not attr.endswith("__"):
                    names.add(f"_{cls.name.lstrip('_')}{attr}")
        for node in ast.walk(tree):
            if isinstance(node, ast.Attribute):
                names.add(node.attr)
            elif isinstance(node, ast.Name):
                names.add(node.id)
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                   ast.ClassDef)):
                names.add(node.name)
            elif isinstance(node, ast.Constant) and isinstance(node.value,
                                                               str):
                names.add(node.value)
    return frozenset(name for name in names
                     if name.isidentifier() and name.startswith("_") and
                     not (name.startswith("__") and name.endswith("__")))


def _scan_python_objects(path, tree, bound, talos_names=None,
                         talos_modules=frozenset(), *,
                         enforce_node_safety=False):
    """Pass-2 object-graph scan wired with `_literal_string_tuple_names`."""
    return scan_python_objects(
        path, tree, bound, talos_names=talos_names,
        talos_modules=talos_modules, enforce_node_safety=enforce_node_safety,
        literal_tuple_resolver=_literal_string_tuple_names)


def scan_python_text(path, text, api, symbols=frozenset(), talos_names=None,
                     *, exempt_cli=None):
    """Safety and layer-isolation violations in a robot Python file: a reach past
    the public `talos` API into a private name (a leading underscore, or a
    module's C ABI binding, `api` from talos_python_api; None: the leading
    underscore rule alone) or around it to the C ABI (`symbols`), into
    talos state through an object (_scan_python_objects; `talos_names` from
    talos_private_names), or (for non-test, non-CLI files) uses of
    `allow_untargeted_outputs`, `TargetEnvelope`, or `_target_envelope`."""
    violations = []
    in_cli = (path in NON_NODE_CLI_FILES) if exempt_cli is None else bool(
        exempt_cli)
    enforce_node_safety = not _is_test_or_fixture_path(path) and not in_cli

    def refuse(node, detail, rule=""):
        violations.append(SourceViolation(path, getattr(node, "lineno", 1),
                                          "python", detail, rule=rule))

    def refuse_safety(node, name):
        detail, rule = ROBOT_SAFETY_PYTHON_NAMES[name]
        refuse(node, detail, rule=rule)

    try:
        tree = ast.parse(text.removeprefix("\ufeff"), filename=path)
    except SyntaxError as exc:
        return [SourceViolation(path, exc.lineno or 1, "python",
                                f"does not parse as Python ({exc.msg}), so "
                                f"its imports cannot be checked (fail "
                                f"closed)")]

    def private(module, name):
        """Why `name` of `module` is not public, or None."""
        if name.startswith("_"):
            return f"`{module}.{name}` is private (a leading underscore)"
        if api is not None and name in api.get(module, ()):
            return (f"`{module}.{name}` is talos._abi's C ABI binding, "
                    f"which {module} only imports")
        return None

    def is_module(module):
        return module == "talos" or (api is not None and module in api)

    def resolve(node, module, segments):
        """Follows `segments` from `module`; refuses a private one."""
        for segment in segments:
            if enforce_node_safety and segment in ROBOT_SAFETY_PYTHON_NAMES:
                if not isinstance(node, ast.Attribute):
                    refuse_safety(node, segment)
                return None
            if module is None:
                if segment.startswith("_"):
                    refuse(node, f"reaches `{segment}` of an object of the "
                                 f"talos API, which is private")
                    return None
                continue
            why = private(module, segment)
            if why:
                refuse(node, f"{why}: robot Python uses only the public "
                             f"talos API")
                return None
            module = (f"{module}.{segment}" if is_module(
                f"{module}.{segment}") else None)
        return module

    # Every name bound to a talos module, wherever it is bound.
    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
    bound = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                parts = alias.name.split(".")
                if enforce_node_safety:
                    for part in parts:
                        if part in ROBOT_SAFETY_PYTHON_NAMES:
                            refuse_safety(node, part)
                if parts[0] != "talos":
                    continue
                module = resolve(node, "talos", parts[1:])
                if alias.asname:
                    if module is not None:
                        bound[alias.asname] = module
                else:
                    bound["talos"] = "talos"
        elif isinstance(node, ast.ImportFrom):
            parts = (node.module or "").split(".")
            module_blocked = False
            if enforce_node_safety:
                for part in parts:
                    if part in ROBOT_SAFETY_PYTHON_NAMES:
                        refuse_safety(node, part)
                        module_blocked = True
                for alias in node.names:
                    if alias.name in ROBOT_SAFETY_PYTHON_NAMES:
                        refuse_safety(node, alias.name)
            if node.level != 0 or parts[0] != "talos" or module_blocked:
                continue
            before = len(violations)
            resolve(node, "talos", parts[1:])
            if len(violations) > before:
                continue
            module = ".".join(parts)
            for alias in node.names:
                if alias.name == "*":
                    if api is not None and module != "talos" and (
                            module in api):
                        # Without __all__, * also brings what it imports.
                        refuse(node, f"`from {module} import *` brings in "
                                     f"names it only imports; name what "
                                     f"you use")
                    continue
                if enforce_node_safety and (
                        alias.name in ROBOT_SAFETY_PYTHON_NAMES):
                    continue
                before = len(violations)
                resolve(node, module, [alias.name])
                if len(violations) == before:
                    bound[alias.asname or alias.name] = (
                        f"{module}.{alias.name}")
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            if enforce_node_safety and node.attr in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.attr)
            if isinstance(node.ctx, ast.Load):
                chain = []
                root = node
                while isinstance(root, ast.Attribute):
                    chain.append(root.attr)
                    root = root.value
                if node.attr in symbols:
                    refuse(node, f"names the C ABI entry point `{node.attr}`: "
                                 f"robot Python reaches the C ABI only through "
                                 f"the talos API")
                if isinstance(root, ast.Name) and root.id in bound:
                    # Judge each chain once, from its outermost attribute.
                    parent_chain = getattr(node, "_talos_seen", False)
                    if not parent_chain:
                        for inner in ast.walk(node):
                            if isinstance(inner, ast.Attribute):
                                inner._talos_seen = True
                        resolve(node, bound[root.id], list(reversed(chain)))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id in ("getattr", "hasattr", "delattr",
                                "setattr") and node.args and isinstance(
                                    node.args[0], ast.Name) and (
                                        node.args[0].id in bound):
                name = node.args[1] if len(node.args) > 1 else None
                if isinstance(name, ast.Constant) and isinstance(
                        name.value, str):
                    resolve(node, bound[node.args[0].id], [name.value])
                    if node.func.id in ("setattr", "delattr"):
                        refuse(node, f"{node.func.id}() assigns or deletes "
                                     f"`{name.value}` on a talos module or "
                                     f"class, which changes what talos runs")
                else:
                    names = _literal_string_tuple_names(tree, parents, name)
                    if names is not None:
                        for attr_name in names:
                            resolve(node, bound[node.args[0].id], [attr_name])
                        if node.func.id in ("setattr", "delattr"):
                            refuse(node, f"{node.func.id}() assigns or deletes "
                                         f"attributes on a talos module or "
                                         f"class, which changes what talos "
                                         f"runs")
                    else:
                        refuse(node, f"{node.func.id}() on a talos module with a "
                                     f"computed name cannot be checked (fail "
                                     f"closed)")
            elif node.func.id in ("vars", "dir") and node.args and (
                    isinstance(node.args[0], ast.Name) and
                    node.args[0].id in bound):
                refuse(node, f"{node.func.id}() of a talos module reaches "
                             f"its private names")
        elif isinstance(node, ast.Constant) and isinstance(node.value,
                                                           (str, bytes)):
            value = (node.value.decode("latin-1")
                     if isinstance(node.value, bytes) else node.value)
            if PRIVATE_TALOS_STRING_RE.search(value):
                refuse(node, "names a private talos module or name in a "
                             "string (a dynamic import of it)")
            if TALOS_LIBRARY_STRING in value:
                refuse(node, f"names {TALOS_LIBRARY_STRING}, the C ABI's "
                             f"library: robot Python reaches it only "
                             f"through the talos API")
            for name in C_ABI_NAME_RE.findall(value):
                if name in symbols:
                    refuse(node, f"names the C ABI entry point `{name}` in "
                                 f"a string (a symbol lookup of it)")
        elif isinstance(node, ast.Name):
            if enforce_node_safety and node.id in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.id)
            elif node.id in symbols:
                refuse(node, f"names the C ABI entry point `{node.id}`")
        elif enforce_node_safety and isinstance(
                node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if node.name in ROBOT_SAFETY_PYTHON_NAMES:
                refuse_safety(node, node.name)
    talos_modules = {name for name, module in bound.items()
                     if is_module(module)}
    violations.extend(_scan_python_objects(
        path, tree, bound, talos_names, talos_modules,
        enforce_node_safety=enforce_node_safety))
    return violations


def run_python_checks(files, read, out=sys.stdout, is_symlink=None,
                      talos_files=None, talos_read=None,
                      exempt_cli_files=None):
    """Scans every tracked `.py` file in the robot trees the C++ scan reads
    (_is_in_scanned_tree; their tests included, which have talos.testing
    and talos.parity) for a reach past the public `talos` API (AGENTS.md /
    REQ-CONTRACT-15) and for AGENTS.md safety bypasses in non-test, non-CLI
    files. A robot package named `talos` (a vendored copy that
    would shadow it) is refused. Symlinks are the C++ scan's to report.
    `talos_files`/`talos_read`, when given, provide the talOS repository's
    API metadata when checking a standalone robot repository. Returns the
    failure count."""
    if exempt_cli_files is None:
        exempt_cli_files = NON_NODE_CLI_FILES
    failures = 0
    meta_files = files if talos_files is None else talos_files
    meta_read = read if talos_read is None else talos_read
    api, problems = talos_python_api(meta_files, meta_read)
    for problem in problems:
        failures += 1
        print(f"VIOLATION {problem} (fail closed)", file=out)
    symbols = c_abi_symbols(meta_files, meta_read)
    talos_names = talos_private_names(meta_files, meta_read)
    scanned = 0
    for path in sorted(files):
        if not path.endswith(".py") or not _is_in_scanned_tree(path):
            continue
        if is_symlink is not None and is_symlink(path):
            continue
        scanned += 1
        parts = path.split("/")
        if "talos" in parts[:-1] or parts[-1] == "talos.py":
            failures += 1
            print(f"VIOLATION {path}: a robot module named `talos` shadows "
                  f"the framework's (AGENTS.md / REQ-CONTRACT-15)",
                  file=out)
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot read Python file: {exc} (fail "
                  f"closed)", file=out)
            continue
        for violation in scan_python_text(
                path, text, api, symbols, talos_names,
                exempt_cli=(path in exempt_cli_files)):
            failures += 1
            rule = violation.rule or "AGENTS.md / REQ-CONTRACT-15"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)
    if not failures:
        print(f"Python talos API check passed ({scanned} robot Python "
              f"file(s))", file=out)
    return failures
