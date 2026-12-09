"""Python (`unittest` / `pytest`) AST test-case tag attachment and skip analysis.

Depends only on `attach_cpp` for `PY_COMMENT` and `_blocks_above`. Resolves
`unittest` import/assignment aliases, platform guards, skip decorators,
`skipTest`/`pytest.skip`/`SkipTest` body calls, class/method shadowing, and
module-level reachability.
"""

import ast
import re

from .attach_cpp import (
    PY_COMMENT,
    _blocks_above,
)

_UNITTEST_SKIPS = frozenset({"skip", "skipIf", "skipUnless",
                             "expectedFailure"})
_UNITTEST_CASES = frozenset({"TestCase", "IsolatedAsyncioTestCase"})


def _dotted(node):
    """`a.b.c` for a name or attribute chain, else None."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        return None
    return ".".join([node.id] + parts[::-1])


def _py_platform(node):
    """Whether `node` is made of `sys.platform`, `os.name`,
    `platform.system()` / `platform.machine()`, constants and comparisons,
    with at least one platform reference."""
    found = []

    def walk(n):
        if isinstance(n, ast.Constant):
            return True
        if isinstance(n, (ast.Tuple, ast.List)):
            return all(isinstance(e, ast.Constant) for e in n.elts)
        if _dotted(n) in ("sys.platform", "os.name"):
            found.append(n)
            return True
        if isinstance(n, ast.Call) and not n.keywords:
            name = _dotted(n.func)
            if name in ("platform.system", "platform.machine") and not n.args:
                found.append(n)
                return True
            return (isinstance(n.func, ast.Attribute) and
                    n.func.attr in ("startswith", "endswith", "lower") and
                    walk(n.func.value) and all(walk(a) for a in n.args))
        if isinstance(n, ast.Compare):
            return walk(n.left) and all(walk(c) for c in n.comparators)
        if isinstance(n, ast.BoolOp):
            return all(walk(v) for v in n.values)
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Not):
            return walk(n.operand)
        return False

    return walk(node) and bool(found)


def _py_condition(node):
    """True or False for a literal condition, "platform" for a platform
    guard, None for anything else."""
    try:
        return bool(ast.literal_eval(node))
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError):
        pass
    return "platform" if _py_platform(node) else None


class _PyNames:
    """What a test file's names mean for unittest: the names bound to the
    module, and names bound to one of its attributes (`from unittest import
    skip as s`, or a module-level `s = unittest.skip`)."""

    def __init__(self, tree):
        self.modules = {"unittest"}
        self.names = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == "unittest" and alias.asname:
                        self.modules.add(alias.asname)
            elif isinstance(node, ast.ImportFrom) and node.module == "unittest":
                for alias in node.names:
                    if alias.name == "*":
                        self.names.update(
                            (n, n) for n in _UNITTEST_SKIPS | _UNITTEST_CASES |
                            {"SkipTest"})
                    else:
                        self.names[alias.asname or alias.name] = alias.name
        for stmt in tree.body:
            if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
                    isinstance(stmt.targets[0], ast.Name)):
                meaning = self.resolve(stmt.value)
                if meaning:
                    self.names[stmt.targets[0].id] = meaning

    def resolve(self, node):
        """The unittest attribute `node` names (`skip`, `TestCase`), or
        None."""
        if isinstance(node, ast.Name):
            return self.names.get(node.id)
        if (isinstance(node, ast.Attribute) and
                isinstance(node.value, ast.Name) and
                node.value.id in self.modules):
            return node.attr
        return None

    def skip_reason(self, decorators):
        """(why these decorators always skip what they decorate, why they
        skip it on a condition decided at run time), each or None."""
        maybe = None
        for decorator in decorators:
            call = decorator if isinstance(decorator, ast.Call) else None
            target = call.func if call else decorator
            kind = self.resolve(target)
            name = ast.unparse(target)
            if kind in ("skip", "expectedFailure") or re.search(
                    r"(?:^|\.)mark\.(?:skip|xfail)$", name):
                return f"decorated `@{name}`", None
            if kind in ("skipIf", "skipUnless") or re.search(
                    r"(?:^|\.)mark\.skipif$", name):
                condition = call.args[0] if call and call.args else None
                value = (_py_condition(condition) if condition is not None
                         else None)
                if value is None:
                    maybe = maybe or (f"`@{name}` skips on a condition "
                                      f"decided at run time")
                    continue
                if value == "platform":
                    continue
                if value != (kind == "skipUnless"):
                    return (f"`@{name}({ast.unparse(condition)})` always "
                            f"skips", None)
        return None, maybe

    def is_skip(self, stmt):
        """Whether a statement skips the running case: a `skipTest(` or
        `pytest.skip(` call, or `raise SkipTest`."""
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
            func = stmt.value.func
            return ((isinstance(func, ast.Attribute) and
                     func.attr == "skipTest") or
                    _dotted(func) == "pytest.skip")
        if isinstance(stmt, ast.Raise) and stmt.exc is not None:
            exc = stmt.exc.func if isinstance(stmt.exc, ast.Call) else stmt.exc
            return self.resolve(exc) == "SkipTest"
        return False

    def body_skip(self, body):
        """(why a function body always skips: a skip among its own
        statements, a `with` block's included; why it may: a skip anywhere
        else in it, under a condition, a loop or a `try`), each or None."""
        def top(stmts):
            for stmt in stmts:
                if self.is_skip(stmt):
                    return stmt
                if isinstance(stmt, (ast.With, ast.AsyncWith)):
                    found = top(stmt.body)
                    if found:
                        return found
            return None

        first = top(body)
        if first is not None:
            return f"a skip on line {first.lineno} always runs", None
        for node in (n for stmt in body for n in ast.walk(stmt)):
            if self.is_skip(node):
                return None, f"a conditional skip on line {node.lineno}"
        return None, None


def _py_bound_names(stmt):
    """Names a module-level statement binds or deletes."""
    if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
        return {stmt.name}
    if isinstance(stmt, (ast.Import, ast.ImportFrom)):
        return {(a.asname or a.name).split(".")[0] for a in stmt.names}
    targets = []
    if isinstance(stmt, (ast.Assign, ast.Delete)):
        targets = stmt.targets
    elif isinstance(stmt, (ast.AnnAssign, ast.AugAssign)):
        targets = [stmt.target]
    return {n.id for t in targets for n in ast.walk(t)
            if isinstance(n, ast.Name)}


def _py_reachable(stmts, why, out):
    """Appends (statement, why it is never collected or None) for the
    module-level statements of `stmts`, through `if` and `try`."""
    for stmt in stmts:
        if isinstance(stmt, ast.If):
            value = _py_condition(stmt.test)
            test = ast.unparse(stmt.test)
            if value is None:
                body_why = else_why = (f"defined under `if {test}`, which the "
                                       f"tool cannot evaluate")
            elif value == "platform":
                body_why = else_why = None
            else:
                body_why = None if value else f"under `if {test}`, never true"
                else_why = f"in the `else` of `if {test}`" if value else None
            _py_reachable(stmt.body, why or body_why, out)
            _py_reachable(stmt.orelse, why or else_why, out)
        elif isinstance(stmt, ast.Try):
            for block in (stmt.body, stmt.orelse, stmt.finalbody):
                _py_reachable(block, why, out)
            for handler in stmt.handlers:
                _py_reachable(handler.body,
                              why or "defined in an `except` handler", out)
        else:
            out.append((stmt, why))


def _python_attachment(text, lines):
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return set(), {}, {}
    names = _PyNames(tree)
    reachable = []
    _py_reachable(tree.body, None, reachable)
    # Each module-level class, and why it is never collected (unreachable,
    # or replaced by a later binding of its name).
    classes, class_why = {}, {}
    for index, (stmt, why) in enumerate(reachable):
        if not isinstance(stmt, ast.ClassDef):
            continue
        later = next((s for s, _ in reachable[index + 1:]
                      if stmt.name in _py_bound_names(s)), None)
        if later is not None and not why:
            why = (f"{stmt.name} is rebound or deleted on line "
                   f"{later.lineno}, so unittest never sees this one")
        class_why[stmt] = why
        if not why:
            classes[stmt.name] = stmt

    def is_case(cls, seen=()):
        for base in cls.bases:
            if names.resolve(base) in _UNITTEST_CASES:
                return True
            dotted = _dotted(base) or ""
            local = classes.get(dotted)
            if local is not None and local not in seen:
                if is_case(local, seen + (cls,)):
                    return True
            elif dotted.split(".")[-1].endswith("TestCase"):
                return True
        return False

    def ancestors(cls, seen=()):
        """`cls` and its base classes defined in this file, nearest first."""
        found = [cls]
        for base in cls.bases:
            local = classes.get(_dotted(base) or "")
            if local is not None and local not in seen and local is not cls:
                found.extend(a for a in ancestors(local, seen + (cls,))
                             if a not in found)
        return found

    def class_skip(cls):
        """(why every case of `cls` never runs, why each may skip at run
        time), each or None."""
        maybe = None
        for klass in ancestors(cls):
            why, may = names.skip_reason(klass.decorator_list)
            if why:
                return f"its class {klass.name} is {why}", None
            maybe = maybe or (may and f"its class {klass.name}: {may}")
            for stmt in klass.body:
                if (isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef))
                        and stmt.name in ("setUp", "setUpClass")):
                    why, may = names.body_skip(stmt.body)
                    if why:
                        return f"{klass.name}.{stmt.name}: {why}", None
                    maybe = maybe or (may and
                                      f"{klass.name}.{stmt.name}: {may}")
        return None, maybe

    def methods(cls):
        """{test method: (why it never runs, why it may skip at run time)}
        of `cls`'s own body."""
        found = {}
        body = cls.body
        for index, stmt in enumerate(body):
            if not (isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef))
                    and stmt.name.startswith("test")):
                continue
            later = next((s for s in body[index + 1:]
                          if stmt.name in _py_bound_names(s)), None)
            if later is not None:
                found[stmt] = (f"{cls.name}.{stmt.name} is defined again on "
                               f"line {later.lineno}", None)
                continue
            why, may = names.skip_reason(stmt.decorator_list)
            if not why:
                in_body, body_may = names.body_skip(stmt.body)
                why = in_body and f"its body: {in_body}"
                may = may or body_may
            found[stmt] = (why, None if why else may)
        return found

    status = {}  # test-like definition -> why it never runs, or None
    # A case that runs -> why it may skip at run time, for each live class
    # that runs it (None when that one runs it whatever happens).
    maybe_of = {}
    live_cases = [cls for cls in classes.values()
                  if is_case(cls) and not class_skip(cls)[0]]
    for cls in live_cases:
        class_maybe = class_skip(cls)[1]
        for klass in ancestors(cls):
            for method, (why, may) in methods(klass).items():
                if status.get(method, "unset") is not None:
                    status[method] = why
                if why is None:
                    maybe_of.setdefault(method, []).append(may or class_maybe)
    for cls in classes.values():
        if not is_case(cls):
            continue
        why, class_maybe = class_skip(cls)
        live = [m for k in ancestors(cls) for m in methods(k)
                if status.get(m, "x") is None]
        if not why and not live:
            why = f"{cls.name} has no test method that runs"
        status[cls] = why
        if not why:
            # The class's tag may skip when every case under it may.
            every = all(all(maybe_of[m]) for m in live)
            maybe_of[cls] = [class_maybe or (maybe_of[live[0]][0]
                                             if every else None)]
    for cls, why in class_why.items():
        if why:
            status.setdefault(cls, why)

    # Every other test-like definition is one unittest never runs.
    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
    for node in ast.walk(tree):
        if node in status:
            continue
        parent = parents.get(node)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if not node.name.startswith("test"):
                continue
            if isinstance(parent, ast.Module):
                status[node] = ("a module-level function: unittest runs only "
                                "the test methods of a TestCase class")
            elif isinstance(parent, ast.ClassDef):
                status[node] = status.get(parent) or (
                    f"{parent.name} is not a unittest.TestCase that runs")
            else:
                status[node] = "defined where no test runner collects it"
        elif isinstance(node, ast.ClassDef) and (
                node.name.startswith("Test") or is_case(node)):
            status[node] = (class_why.get(node) or
                            "not a module-level unittest.TestCase that runs")

    heads, dead = {}, {}
    for node, why in status.items():
        start = min([node.lineno] + [d.lineno for d in node.decorator_list])
        own = {n for n in range(start, node.lineno)
               if PY_COMMENT.match(lines[n - 1])}
        docstring = node.body[0] if node.body else None
        if (isinstance(docstring, ast.Expr) and
                isinstance(docstring.value, ast.Constant) and
                isinstance(docstring.value.value, str)):
            own.update(range(docstring.lineno, docstring.end_lineno + 1))
        own |= _blocks_above(lines, {start}, PY_COMMENT)
        may = maybe_of.get(node, [None])
        may = may[0] if all(may) else None
        for number in own:
            if why is None:
                heads.setdefault(number, []).append(may)
            else:
                dead.setdefault(number, why)
    return (set(heads), {n: w for n, w in dead.items() if n not in heads},
            {n: may[0] for n, may in heads.items() if all(may)})
