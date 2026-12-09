"""Python `talos` public API metadata extraction and pass-1 AST scan.

Reads public `talos` module metadata (`talos_python_api`, `c_abi_symbols`,
`talos_private_names`), resolves unmutated literal string-tuple loop bindings
(`_literal_string_tuple_names`), scans robot Python files for private `talos`
reaches, C ABI bypasses, and RULES.md 1/8 safety violations (`scan_python_text`),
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
# (ARCHITECTURE.md "Allowed dependencies"; RULES.md 2 and 7). Where that
# API is read from, and the C ABI header whose entry points robot code
# never names.
TALOS_PYTHON_PACKAGE = "talOS/python/talos/"
NODE_API_HEADER = "talOS/node_api/node_api.h"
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
    """The C ABI's entry point names (NODE_API_HEADER), or an empty set when
    this repository holds none."""
    if NODE_API_HEADER not in files:
        return frozenset()
    try:
        return frozenset(C_ABI_SYMBOL_RE.findall(read(NODE_API_HEADER)))
    except (OSError, UnicodeDecodeError):
        return frozenset()


def _literal_string_tuple_names(tree, parents, expr):
    """When `expr` is a name proven to iterate only literal tuples of strings
    (directly or through an unmutated constant tuple binding) with no other
    binding, parameter shadowing, or global/nonlocal mutation in its scope,
    returns the tuple of those string names; otherwise None."""
    if not isinstance(expr, ast.Name):
        return None
    target_name = expr.id

    mutated_scope_names = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Global, ast.Nonlocal)):
            mutated_scope_names.update(node.names)

    def _scope_params(scope):
        if not isinstance(scope, (ast.FunctionDef, ast.AsyncFunctionDef,
                                  ast.Lambda)):
            return set()
        args = scope.args
        return {a.arg for a in (args.posonlyargs + args.args + args.kwonlyargs +
                                [a for a in (args.vararg, args.kwarg) if a])}

    def _iter_scope_nodes(scope):
        stack = list(ast.iter_child_nodes(scope))
        while stack:
            node = stack.pop()
            yield node
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                 ast.Lambda, ast.ClassDef)):
                continue
            if isinstance(node, (ast.ListComp, ast.SetComp, ast.DictComp,
                                 ast.GeneratorExp)):
                for sub in ast.walk(node):
                    if isinstance(sub, ast.NamedExpr):
                        yield sub
                continue
            stack.extend(ast.iter_child_nodes(node))

    def _bound_names(target):
        return {sub.id for sub in ast.walk(target) if isinstance(sub, ast.Name)}

    def _class_stmt_index(node, cls):
        direct = {id(stmt): idx for idx, stmt in enumerate(cls.body)}
        cur = node
        while cur is not None:
            idx = direct.get(id(cur))
            if idx is not None:
                return idx
            if cur is cls:
                return None
            cur = parents.get(cur)
        return None

    def _tuple_strings(node, scope_chain, seen=frozenset()):
        if isinstance(node, ast.Tuple):
            if all(isinstance(el, ast.Constant) and isinstance(el.value, str)
                   for el in node.elts):
                return tuple(el.value for el in node.elts)
            return None
        if not isinstance(node, ast.Name) or node.id in seen:
            return None
        name = node.id
        if name in mutated_scope_names:
            return None
        for j, scope in enumerate(scope_chain):
            if name in _scope_params(scope):
                return None
            class_body = None
            node_stmt_idx = None
            if isinstance(scope, ast.ClassDef):
                # Class-body statements execute sequentially and fall back to
                # enclosing scopes if a binding has not run yet (a later
                # statement, a conditional branch, or after `del`). Accept
                # class bindings only when every binding of `name` in the class
                # body is an unconditional top-level statement strictly before
                # `node`.
                node_stmt_idx = _class_stmt_index(node, scope)
                if node_stmt_idx is None:
                    return None
                class_body = {id(s): idx for idx, s in enumerate(scope.body)}
            rhs_list = []
            has_other = False
            for st in _iter_scope_nodes(scope):
                if isinstance(st, ast.Assign):
                    matching = [t for t in st.targets
                                if name in _bound_names(t)]
                    if matching:
                        if (class_body is not None and
                                (id(st) not in class_body or
                                 class_body[id(st)] >= node_stmt_idx)):
                            has_other = True
                        elif all(isinstance(t, ast.Name) and t.id == name
                                 for t in matching):
                            rhs_list.append(st.value)
                        else:
                            has_other = True
                elif isinstance(st, ast.AnnAssign):
                    if name in _bound_names(st.target):
                        if (class_body is not None and
                                (id(st) not in class_body or
                                 class_body[id(st)] >= node_stmt_idx)):
                            has_other = True
                        elif (isinstance(st.target, ast.Name) and
                                st.target.id == name and
                                st.value is not None):
                            rhs_list.append(st.value)
                        else:
                            has_other = True
                elif isinstance(st, ast.Delete):
                    if any(isinstance(t, ast.Name) and t.id == name
                           for t in st.targets):
                        has_other = True
                elif isinstance(st, (ast.AugAssign, ast.NamedExpr)):
                    if name in _bound_names(st.target):
                        has_other = True
                elif isinstance(st, (ast.For, ast.AsyncFor)):
                    if name in _bound_names(st.target):
                        has_other = True
                elif isinstance(st, ast.withitem) and st.optional_vars:
                    if name in _bound_names(st.optional_vars):
                        has_other = True
                elif isinstance(st, ast.ExceptHandler) and st.name == name:
                    has_other = True
                elif isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.ClassDef)) and st.name == name:
                    has_other = True
                elif isinstance(st, (ast.Import, ast.ImportFrom)):
                    if any((a.asname or a.name.split(".")[0]) == name
                           for a in st.names):
                        has_other = True
                elif isinstance(st, ast.Match):
                    for case in st.cases:
                        for sub in ast.walk(case.pattern):
                            if getattr(sub, "name", None) == name or (
                                    getattr(sub, "rest", None) == name):
                                has_other = True
            if has_other:
                return None
            if rhs_list:
                out = []
                for rhs in rhs_list:
                    resolved = _tuple_strings(rhs, scope_chain[j:],
                                              seen | {name})
                    if resolved is None:
                        return None
                    out.extend(resolved)
                return tuple(out)
        return None

    scope_chain = []
    cur = expr
    enclosing_comp = None
    while cur in parents:
        cur = parents[cur]
        if (enclosing_comp is None and
                isinstance(cur, (ast.ListComp, ast.SetComp, ast.DictComp,
                                 ast.GeneratorExp))):
            if any(target_name in _bound_names(g.target)
                   for g in cur.generators):
                enclosing_comp = cur
        elif isinstance(cur, (ast.FunctionDef, ast.AsyncFunctionDef,
                              ast.Lambda, ast.Module)):
            scope_chain.append(cur)
        elif isinstance(cur, ast.ClassDef) and not scope_chain:
            # PEP 227: a class body is never an enclosing lexical scope for
            # functions, lambdas, or nested classes defined inside it.
            scope_chain.append(cur)
    if not scope_chain or scope_chain[-1] is not tree:
        scope_chain.append(tree)

    if enclosing_comp is not None:
        if any(isinstance(sub, ast.NamedExpr) and
               target_name in _bound_names(sub.target)
               for sub in ast.walk(enclosing_comp)):
            return None
        out = []
        non_class_scopes = [s for s in scope_chain
                            if not isinstance(s, ast.ClassDef)]
        for gen_idx, g in enumerate(enclosing_comp.generators):
            if target_name not in _bound_names(g.target):
                continue
            if not (isinstance(g.target, ast.Name) and
                    g.target.id == target_name):
                return None
            # Only the outermost generator's iter evaluates in a class body.
            gen_scopes = scope_chain if gen_idx == 0 else non_class_scopes
            resolved = _tuple_strings(g.iter, gen_scopes)
            if resolved is None:
                return None
            out.extend(resolved)
        return tuple(out)

    if target_name in mutated_scope_names:
        return None
    for idx, scope in enumerate(scope_chain):
        if target_name in _scope_params(scope):
            return None
        iters = []
        has_other = False
        for st in _iter_scope_nodes(scope):
            if isinstance(st, (ast.For, ast.AsyncFor)):
                if target_name in _bound_names(st.target):
                    if (isinstance(st.target, ast.Name) and
                            st.target.id == target_name):
                        iters.append(st.iter)
                    else:
                        has_other = True
            elif isinstance(st, ast.Assign):
                if any(target_name in _bound_names(t) for t in st.targets):
                    has_other = True
            elif isinstance(st, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr)):
                if target_name in _bound_names(st.target):
                    has_other = True
            elif isinstance(st, ast.withitem) and st.optional_vars:
                if target_name in _bound_names(st.optional_vars):
                    has_other = True
            elif isinstance(st, ast.ExceptHandler) and st.name == target_name:
                has_other = True
            elif isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef,
                                 ast.ClassDef)) and st.name == target_name:
                has_other = True
            elif isinstance(st, (ast.Import, ast.ImportFrom)):
                if any((a.asname or a.name.split(".")[0]) == target_name
                       for a in st.names):
                    has_other = True
            elif isinstance(st, ast.Match):
                for case in st.cases:
                    for sub in ast.walk(case.pattern):
                        if getattr(sub, "name", None) == target_name or (
                                getattr(sub, "rest", None) == target_name):
                            has_other = True
        if has_other:
            return None
        if iters:
            out = []
            for it in iters:
                resolved = _tuple_strings(it, scope_chain[idx:])
                if resolved is None:
                    return None
                out.extend(resolved)
            return tuple(out)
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
    """RULES.md 1, 2, 7, and 8 violations in a robot Python file: a reach past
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
    and talos.parity) for a reach past the public `talos` API (RULES.md 2
    and 7) and for RULES.md 1 & 8 safety bypasses in non-test, non-CLI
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
                  f"the framework's (RULES.md 7 / REQ-CONTRACT-15)",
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
            rule = violation.rule or "RULES.md 2 / REQ-CONTRACT-15"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)
    if not failures:
        print(f"Python talos API check passed ({scanned} robot Python "
              f"file(s))", file=out)
    return failures
