"""Python AST test discovery, module-level helper propagation, and C3 MRO.

Analyzes Python test files (`unittest` / `pytest`) to find `test_*` functions
and methods (including inherited mixin methods via Python C3 MRO linearization)
that assert outside literal truths and are not skipped by decorators,
`skipTest`/`SkipTest`, imported helpers, or `setUp`/`setUpClass`.
"""

import ast
import re

from .common import (
    FUNCTION,
    MatrixError,
    SKIPS,
    _is_skip_node,
    callee,
    own_nodes,
)

# A Python test asserts with an assert statement, a unittest assertion
# (assertEqual, assertRaises, ...), talos.parity's assert_same_behaviour,
# fail(), or pytest.raises.
PY_ASSERTION_CALL = re.compile(r"^(?:assert\w*|fail|raises)$")
PY_TEST = re.compile(r"^\s*def\s+(test_\w+)\s*\(", re.MULTILINE)


def _py_literal_truth(node):
    """`assert True`, `assertTrue(1)`, `assertFalse(False)`: an assertion
    of a constant, which cannot fail."""
    if isinstance(node, ast.Assert):
        return isinstance(node.test, ast.Constant) and bool(node.test.value)
    if not isinstance(node, ast.Call) or callee(node) not in (
            "assertTrue", "assertFalse"):
        return False
    args = node.args
    return (len(args) == 1 and isinstance(args[0], ast.Constant)
            and bool(args[0].value) == (callee(node) == "assertTrue"))


def _py_live(fn):
    """Nodes of `fn` that run: its statements before its first top-level
    return, outside nested functions and classes."""
    for stmt in fn.body:
        if isinstance(stmt, ast.Return):
            break
        yield stmt
        if not isinstance(stmt, (*FUNCTION, ast.ClassDef)):
            yield from own_nodes(stmt)


def _dotted(node):
    """`a.b.c` for a chain of names and attributes, else None."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        base = _dotted(node.value)
        return base and f"{base}.{node.attr}"
    return None


def _py_imports(tree, path, sources):
    """({local name: (module file, function name)}, {local or dotted name:
    module file}) of the module-level imports of `tree` (the file at
    `path`) that Sources.module resolves: `from m import f [as g]`, `from p
    import m [as n]` (a module), `import m [as n]`."""
    functions, modules = {}, {}
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                found = sources.module(path, alias.name)
                if found:
                    modules[alias.asname or alias.name] = found
        elif isinstance(node, ast.ImportFrom):
            for alias in node.names:
                local = alias.asname or alias.name
                base = f"{node.module}." if node.module else ""
                found = sources.module(path, base + alias.name, node.level)
                if found:
                    modules[local] = found
                elif (found := sources.module(path, node.module or "",
                                              node.level)):
                    functions[local] = (found, alias.name)
    return functions, modules


def _py_top_functions(tree):
    """{name: [def]} of top-level functions in `tree`."""
    found = {}
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            found.setdefault(node.name, []).append(node)
    return found


def _py_module_analysis(tree, path=None, sources=None):
    """(top_functions, top_skips, top_any_skips, top_asserts, outside) for
    module-level functions and imports of `tree`."""
    functions = _py_top_functions(tree)
    imported, modules = (_py_imports(tree, path, sources)
                         if sources is not None and path is not None
                         else ({}, {}))

    def outside(call):
        name = _dotted(call.func)
        if not name or name in functions:
            return False, False, False
        target = imported.get(name)
        if target is None and "." in name:
            prefix, attribute = name.rsplit(".", 1)
            target = prefix in modules and (modules[prefix], attribute)
        if not target:
            return False, False, False
        asserting, skipping, any_skipping = sources.summary(target[0])
        return (target[1] in asserting, target[1] in skipping,
                target[1] in any_skipping)

    skips, any_skips, asserts = set(), set(), set()

    def skipping(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call) and (
            callee(n) in skips or outside(n)[1])) for n in _py_live(fn))

    def has_any_skip(fn):
        return any(_is_skip_node(n) or (isinstance(n, ast.Call) and (
            callee(n) in any_skips or outside(n)[2])) for n in own_nodes(fn))

    def asserting(fn):
        return any(not _py_literal_truth(n) and (isinstance(n, ast.Assert) or (
            isinstance(n, ast.Call) and (
                PY_ASSERTION_CALL.match(callee(n) or "")
                or callee(n) in asserts or outside(n)[0])))
            for n in _py_live(fn))

    changed = True
    while changed:
        changed = False
        for name, fns in functions.items():
            if name not in skips and any(skipping(fn) for fn in fns):
                skips.add(name)
                changed = True
            if name not in any_skips and any(has_any_skip(fn) for fn in fns):
                any_skips.add(name)
                changed = True
            if name not in asserts and any(asserting(fn) for fn in fns):
                asserts.add(name)
                changed = True
    return (functions, skips, any_skips, asserts, outside, skipping,
            has_any_skip, asserting, imported, modules)


def _resolve_py_base(mod_path, base_expr, local_classes, imported, modules,
                     sources, seen=frozenset()):
    """Resolves a base-class expression in `mod_path` to
    `(target_mod_path, ast.ClassDef)`, or None if unresolved."""
    name = _dotted(base_expr)
    if not name:
        return None
    if "." not in name:
        if name in local_classes:
            return mod_path, local_classes[name]
        if sources is None or name not in imported:
            return None
        tgt_file, orig = imported[name]
    else:
        if sources is None:
            return None
        prefix, orig = name.rsplit(".", 1)
        if prefix not in modules:
            return None
        tgt_file = modules[prefix]
    key = (tgt_file, orig)
    if key in seen:
        return None
    info = sources.py_module(tgt_file)
    if info is None:
        return None
    _, tgt_imported, tgt_modules, tgt_classes = info
    if orig in tgt_classes:
        return tgt_file, tgt_classes[orig]
    if orig in tgt_imported:
        return _resolve_py_base(
            tgt_file, ast.Name(id=orig), tgt_classes, tgt_imported,
            tgt_modules, sources, seen | {key})
    return None


def _c3_merge(seqs):
    """Python C3 linearization merge; returns None on an inconsistent MRO."""
    result = []
    seqs = [list(s) for s in seqs if s]
    while seqs:
        for seq in seqs:
            cand = seq[0]
            if all(cand not in other[1:] for other in seqs):
                result.append(cand)
                for other in seqs:
                    if other[0] == cand:
                        other.pop(0)
                seqs = [s for s in seqs if s]
                break
        else:
            return None
    return result


def _py_mro(mod_path, cls_node, local_classes, imported, modules, sources):
    """[(mod_path, ast.ClassDef)] for `cls_node` and its resolved transitive
    base classes in Python C3 MRO order; returns None on a cycle or
    inconsistent hierarchy (fail closed)."""
    by_key = {}
    memo = {}
    active = set()

    def linearize(cur_path, cur_cls, cur_classes, cur_imported, cur_modules):
        key = (cur_path, cur_cls.name)
        if key in memo:
            return memo[key]
        if key in active:
            return None
        active.add(key)
        by_key[key] = (cur_path, cur_cls)
        parent_mros = []
        parent_keys = []
        for base_expr in cur_cls.bases:
            resolved = _resolve_py_base(
                cur_path, base_expr, cur_classes, cur_imported, cur_modules,
                sources)
            if resolved is None:
                continue
            b_path, b_cls = resolved
            b_key = (b_path, b_cls.name)
            if b_path == cur_path:
                b_mro = linearize(
                    b_path, b_cls, cur_classes, cur_imported, cur_modules)
            else:
                info = sources.py_module(b_path) if sources else None
                if info is None:
                    continue
                _, b_imp, b_mod, b_cls_map = info
                b_mro = linearize(b_path, b_cls, b_cls_map, b_imp, b_mod)
            if b_mro is None:
                active.discard(key)
                return None
            parent_mros.append(b_mro)
            parent_keys.append(b_key)
        active.discard(key)
        merged = _c3_merge([*parent_mros, parent_keys]) if parent_keys else []
        if merged is None:
            return None
        memo[key] = [key, *merged]
        return memo[key]

    keys = linearize(mod_path, cls_node, local_classes, imported, modules)
    return None if keys is None else [by_key[k] for k in keys]


def _py_call_kind(call):
    """Classifies a call inside a Python method:
    ('self', attr) for `self.attr(...)` or `cls.attr(...)`,
    ('super', attr) for `super(...).attr(...)`, or ('other', None)."""
    func = call.func
    if isinstance(func, ast.Attribute):
        if isinstance(func.value, ast.Name) and func.value.id in ("self",
                                                                  "cls"):
            return "self", func.attr
        if isinstance(func.value, ast.Call) and callee(func.value) == "super":
            return "super", func.attr
    return "other", None


def _python_test_names(text, path=None, sources=None):
    """The Python `test_*` functions and methods `text` defines (or inherits
    from resolved base classes) that assert something and are not skipped. A
    test asserts when the part of it that runs (up to a `return` among its
    own statements) holds an assert statement, an assertion call
    (PY_ASSERTION_CALL) or a call of a helper that asserts: a module-level
    function of the file or of an imported module, or a method of the test
    class or a resolved base class / mixin (`self.check()`, `super().check()`,
    respecting MRO overrides). It is skipped by a skip decorator on it, its
    class, or a resolved base class, a skip call or `raise SkipTest` in it or
    a helper it calls, or in the winning MRO `setUp` / `setUpClass`."""
    text = text.removeprefix("\ufeff")
    try:
        tree = ast.parse(text)
    except SyntaxError as error:
        raise MatrixError(f"cannot parse the file: {error}") from error
    (_, _, top_any_skips, top_asserts, top_outside, _,
     top_has_any_skip, top_asserting, imported, modules) = _py_module_analysis(
         tree, path, sources)
    local_classes = {node.name: node for node in tree.body
                     if isinstance(node, ast.ClassDef)}
    names = set()

    def is_skipped_scope(node):
        return any(callee(d) in SKIPS
                   for d in getattr(node, "decorator_list", ()))

    mod_cache = {}

    def mod_env(m_path):
        if m_path == path:
            return top_any_skips, top_asserts, top_outside
        if m_path not in mod_cache:
            info = sources.py_module(m_path) if sources else None
            if info is None:
                mod_cache[m_path] = (set(), set(),
                                     lambda c: (False, False, False))
            else:
                m_tree = info[0]
                _, _, m_any, m_ass, m_out, _, _, _, _, _ = _py_module_analysis(
                    m_tree, m_path, sources)
                mod_cache[m_path] = (m_any, m_ass, m_out)
        return mod_cache[m_path]

    def collect_class(cls_node, outer_skipped=False):
        mro = _py_mro(path, cls_node, local_classes, imported, modules,
                      sources)
        if mro is None:
            return  # inconsistent or cyclic MRO (fail closed)
        class_skipped = outer_skipped or any(
            is_skipped_scope(c) for _, c in mro)
        # Collect methods in MRO order (last def per class body wins, matching
        # Python's class dict): name -> [(mro_idx, m_path, fn_node)].
        mro_methods = {}
        entries = []  # (mro_idx, m_path, name, fn_node)
        for mro_idx, (m_path, c_node) in enumerate(mro):
            cls_defs = {}
            for stmt in c_node.body:
                if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    cls_defs[stmt.name] = stmt
            for name, stmt in cls_defs.items():
                mro_methods.setdefault(name, []).append(
                    (mro_idx, m_path, stmt))
                entries.append((mro_idx, m_path, name, stmt))

        m_asserts = set()    # (mro_idx, name)
        m_any_skips = set()  # (mro_idx, name)

        def resolve_method_call(mro_idx, call):
            kind, attr = _py_call_kind(call)
            if kind == "self":
                candidates = mro_methods.get(attr)
                if candidates:
                    return candidates[0][0], attr
                return None
            if kind == "super":
                for c_idx, _, _ in mro_methods.get(attr, ()):
                    if c_idx > mro_idx:
                        return c_idx, attr
                return None
            return None

        def method_asserts(mro_idx, m_path, fn_node):
            _, m_top_asserts, m_outside = mod_env(m_path)
            for n in _py_live(fn_node):
                if _py_literal_truth(n):
                    continue
                if isinstance(n, ast.Assert):
                    return True
                if isinstance(n, ast.Call):
                    if PY_ASSERTION_CALL.match(callee(n) or ""):
                        return True
                    target = resolve_method_call(mro_idx, n)
                    if target is not None:
                        if target in m_asserts:
                            return True
                    else:
                        kind, _ = _py_call_kind(n)
                        if kind == "other":
                            if isinstance(n.func, ast.Name) and (
                                    n.func.id in m_top_asserts):
                                return True
                            if m_outside(n)[0]:
                                return True
            return False

        def method_any_skips(mro_idx, m_path, fn_node):
            m_top_skips, _, m_outside = mod_env(m_path)
            for n in own_nodes(fn_node):
                if _is_skip_node(n):
                    return True
                if isinstance(n, ast.Call):
                    target = resolve_method_call(mro_idx, n)
                    if target is not None:
                        if target in m_any_skips:
                            return True
                    else:
                        kind, _ = _py_call_kind(n)
                        if kind == "other":
                            if isinstance(n.func, ast.Name) and (
                                    n.func.id in m_top_skips):
                                return True
                            if m_outside(n)[2]:
                                return True
            return False

        changed = True
        while changed:
            changed = False
            for mro_idx, m_path, m_name, fn_node in entries:
                key = (mro_idx, m_name)
                if key not in m_any_skips and method_any_skips(
                        mro_idx, m_path, fn_node):
                    m_any_skips.add(key)
                    changed = True
                if key not in m_asserts and method_asserts(
                        mro_idx, m_path, fn_node):
                    m_asserts.add(key)
                    changed = True

        for hook in ("setUp", "setUpClass"):
            if hook in mro_methods:
                top_idx = mro_methods[hook][0][0]
                if (top_idx, hook) in m_any_skips:
                    class_skipped = True

        for m_name, candidates in mro_methods.items():
            if not m_name.startswith("test_"):
                continue
            win_idx, _, win_fn = candidates[0]
            if (class_skipped or is_skipped_scope(win_fn) or
                    (win_idx, m_name) in m_any_skips):
                continue
            if (win_idx, m_name) in m_asserts:
                names.add(m_name)

        # Nested classes inside cls_node.
        for stmt in cls_node.body:
            if isinstance(stmt, ast.ClassDef):
                collect_class(stmt, class_skipped)

    for stmt in tree.body:
        if isinstance(stmt, ast.ClassDef):
            collect_class(stmt, False)
        elif isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if not stmt.name.startswith("test_"):
                continue
            if is_skipped_scope(stmt) or top_has_any_skip(stmt):
                continue
            if top_asserting(stmt):
                names.add(stmt.name)
    return names
