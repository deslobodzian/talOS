"""Direct AST checks for robot Python bypasses (AGENTS.md; REQ-SAFE-27/42).

Refuses C-ABI / code-execution modules (`ctypes`, `cffi`, `builtins`, ...),
dynamic code/namespace builtins (`eval`, `exec`, `compile`, `globals`,
`locals`, `vars`), private `talos` attribute access on external objects or
`talos` subclasses, direct module/frame/reflection state dunders
(`__globals__`, `__dict__`, `f_globals`, `__getattribute__`, ...), and dynamic
`importlib.import_module` / `__import__` / `sys.modules` / `inspect` bypasses.
"""

import ast
import re

from .policy import (
    ROBOT_SAFETY_FORMAT_FIELD_RE,
    ROBOT_SAFETY_PYTHON_NAMES,
    SourceViolation,
)

PYTHON_REFUSED_MODULES = frozenset({
    "_ctypes", "builtins", "cffi", "code", "codeop", "ctypes", "imp",
    "importlib.abc", "importlib.machinery", "importlib.util", "pkgutil",
    "runpy", "zipimport",
})
PYTHON_REFUSED_BUILTINS = frozenset({
    "eval", "exec", "compile", "globals", "locals", "vars", "__builtins__",
})
PYTHON_STATE_ATTRS = frozenset({
    "__globals__", "__dict__", "__closure__", "__builtins__",
    "__getattribute__", "__getstate__", "f_globals", "f_locals", "f_builtins",
})
INSPECT_STATE_FUNCS = frozenset({
    "currentframe", "getattr_static", "getclosurevars", "getmembers",
    "getmembers_static", "getmodule", "stack",
})
GETATTR_BUILTINS = frozenset({"getattr", "hasattr", "setattr", "delattr"})
PRIVATE_FORMAT_FIELD_RE = re.compile(r"\{[^{}!:]*\._")


def _str_literal(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None


def _enclosing_class(node, parents):
    while node in parents:
        node = parents[node]
        if isinstance(node, ast.ClassDef):
            return node
    return None


def _class_extends_talos(cls, bound):
    return any(isinstance(n, ast.Name) and n.id in bound
               for base in cls.bases for n in ast.walk(base))


def _is_message_fields_iter(expr, parents):
    """True when `expr` iterates `<obj>.fields` (e.g. `mtype.fields`)."""
    if not isinstance(expr, ast.Name):
        return False
    cur = expr
    while cur in parents:
        cur = parents[cur]
        if isinstance(cur, (ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)):
            gens = cur.generators
        elif isinstance(cur, (ast.For, ast.AsyncFor)):
            gens = (cur,)
        elif isinstance(cur, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda, ast.ClassDef)):
            break
        else:
            continue
        if any(isinstance(g.target, ast.Name) and g.target.id == expr.id
               and isinstance(g.iter, ast.Attribute) and g.iter.attr == "fields"
               for g in gens):
            return True
    return False


def scan_python_objects(path, tree, bound, talos_names=None,
                        talos_modules=frozenset(), *,
                        enforce_node_safety=False,
                        literal_tuple_resolver=None):
    """Direct pass-2 AST checks for C-ABI, private `talos` attribute, and
    dynamic-import bypasses in robot Python files."""
    violations, parents, modules, file_bound = [], {}, {}, set(bound)
    refuse = lambda node, detail, rule="": violations.append(
        SourceViolation(path, getattr(node, "lineno", 1), "python", detail, rule=rule))

    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node
        if isinstance(node, ast.Import):
            for a in node.names:
                local = a.asname or a.name.split(".")[0]
                modules[local] = a.name if a.asname else local
                file_bound.add(local)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            mod = node.module or ""
            for a in node.names:
                if a.name != "*":
                    local = a.asname or a.name
                    if mod in ("inspect", "importlib", "sys", "operator"):
                        modules[local] = f"{mod}.{a.name}"
                    file_bound.add(local)
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            file_bound.add(node.name)
            if not isinstance(node, ast.ClassDef):
                args = node.args
                file_bound.update(x.arg for x in (*args.posonlyargs, *args.args, *args.kwonlyargs,
                                                  *(a for a in (args.vararg, args.kwarg) if a)))
        elif isinstance(node, ast.Assign):
            file_bound.update(t.id for t in node.targets if isinstance(t, ast.Name))

    def qualname(expr):
        if isinstance(expr, ast.Name):
            return modules[expr.id] if expr.id in modules else (None if expr.id in file_bound else expr.id)
        if isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Name):
            base = modules.get(expr.value.id)
            return f"{base}.{expr.attr}" if base else None
        return None

    def judge_module(node, full):
        parts = full.split(".")
        if enforce_node_safety:
            for part in parts:
                if part in ROBOT_SAFETY_PYTHON_NAMES:
                    refuse(node, *ROBOT_SAFETY_PYTHON_NAMES[part])
                    return
        if parts[0] == "talos":
            refuse(node, (f"imports `{full}`, which is private: robot Python uses only the public talos API"
                          if any(p.startswith("_") for p in parts) else
                          f"imports the talos module `{full}` dynamically; use a static import statement"))
        elif full in PYTHON_REFUSED_MODULES or parts[0] in PYTHON_REFUSED_MODULES:
            refuse(node, f"imports `{full}`, which bypasses the public talos API")

    def judge_attr(node, receiver, attr, store=False):
        if enforce_node_safety and not isinstance(node, ast.Attribute) and attr in ROBOT_SAFETY_PYTHON_NAMES:
            refuse(node, *ROBOT_SAFETY_PYTHON_NAMES[attr])
        elif attr in PYTHON_STATE_ATTRS:
            refuse(node, f"uses `{attr}`, which exposes private module/object state")
        elif attr == "__class__" and store:
            refuse(node, "assigns `__class__` on an object")
        elif attr.startswith("_") and not attr.startswith("__"):
            if isinstance(receiver, ast.Name) and receiver.id in bound:
                return
            if isinstance(receiver, ast.Name) and receiver.id in ("self", "cls"):
                cls = _enclosing_class(node, parents)
                if cls is not None and _class_extends_talos(cls, bound) and (talos_names is None or attr in talos_names):
                    refuse(node, f"uses `{attr}` in a class extending talos, which reaches private talos state")
            elif talos_names is None or attr in talos_names:
                refuse(node, f"reaches `{attr}` of an object this file did not make (private talos name): "
                             f"robot Python uses only the public talos API")

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                if a.name in PYTHON_REFUSED_MODULES or a.name.split(".")[0] in PYTHON_REFUSED_MODULES:
                    refuse(node, f"imports `{a.name}`, which is refused in robot Python")
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            mod = node.module or ""
            if mod in PYTHON_REFUSED_MODULES or mod.split(".")[0] in PYTHON_REFUSED_MODULES:
                refuse(node, f"imports `{mod}`, which is refused in robot Python")
            if mod == "sys" and any(a.name == "modules" for a in node.names):
                refuse(node, "imports `sys.modules`, which can reach private talos state")
            if mod == "inspect":
                for a in node.names:
                    if a.name == "*" or a.name in INSPECT_STATE_FUNCS:
                        refuse(node, f"uses `inspect.{a.name}`, which reaches private module/object state")
            if mod == "importlib" and any(a.name == "*" for a in node.names):
                refuse(node, "`from importlib import *` hides dynamic imports")
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
            if (full := qualname(node)) in PYTHON_REFUSED_BUILTINS:
                refuse(node, f"uses `{full}` ({full}() is refused in robot Python)")
        elif isinstance(node, ast.Attribute):
            judge_attr(node, node.value, node.attr, store=not isinstance(node.ctx, ast.Load))
            if not isinstance(node.ctx, ast.Load):
                base = node.value
                while isinstance(base, ast.Attribute):
                    base = base.value
                if isinstance(base, ast.Name) and base.id in bound:
                    refuse(node, f"assigns `{node.attr}` on a talos module or class")
            if node.attr == "from_address":
                refuse(node, "uses `from_address`, which reads arbitrary memory")
            if (full := qualname(node)) and full.startswith("inspect.") and node.attr in INSPECT_STATE_FUNCS:
                refuse(node, f"uses `{full}`, which reaches private state")
            if node.attr == "modules" and isinstance(node.value, ast.Name) and modules.get(node.value.id) == "sys":
                parent = parents.get(node)
                key = (_str_literal(parent.slice)
                       if isinstance(parent, ast.Subscript) and parent.value is node else None)
                if key is None:
                    refuse(node, "uses `sys.modules` with a non-literal key")
                else:
                    judge_module(node, key)
            if node.attr in ("format", "format_map") and (fmt := _str_literal(node.value)) is not None:
                if PRIVATE_FORMAT_FIELD_RE.search(fmt):
                    refuse(node, "a format field reads a private attribute")
                elif enforce_node_safety and ROBOT_SAFETY_FORMAT_FIELD_RE.search(fmt):
                    refuse(node, "a format field reads `allow_untargeted_outputs` or `TargetEnvelope`",
                           rule="AGENTS.md / REQ-SAFE-42")
        elif isinstance(node, ast.Call):
            callee = qualname(node.func)
            if callee in GETATTR_BUILTINS and len(node.args) > 1:
                field, recv = _str_literal(node.args[1]), node.args[0]
                is_store = callee in ("setattr", "delattr")
                if field is not None:
                    judge_attr(node, recv, field, store=is_store)
                elif (literal_tuple_resolver is not None and
                      (names := literal_tuple_resolver(tree, parents, node.args[1])) is not None):
                    if not (isinstance(recv, ast.Name) and recv.id in bound):
                        for attr_name in names:
                            judge_attr(node, recv, attr_name, store=is_store)
                elif _is_message_fields_iter(node.args[1], parents) or (
                        isinstance(recv, ast.Name) and recv.id in bound):
                    pass
                elif (not (isinstance(recv, ast.Name) and recv.id in ("self", "cls")) or
                      ((cls := _enclosing_class(node, parents)) is not None
                       and _class_extends_talos(cls, bound))):
                    refuse(node, f"{callee}() with a computed name cannot be checked (fail closed)")
            elif callee in ("operator.attrgetter", "operator.methodcaller"):
                for arg in (node.args if callee == "operator.attrgetter" else node.args[:1]):
                    text = _str_literal(arg)
                    if text is None or any(p.startswith("_") for p in text.split(".")):
                        refuse(node, f"`{callee}()` with computed or private attribute")
                        break
                    if enforce_node_safety and (bad := next(
                            (p for p in text.split(".") if p in ROBOT_SAFETY_PYTHON_NAMES), None)):
                        refuse(node, *ROBOT_SAFETY_PYTHON_NAMES[bad])
                        break
            elif callee == "importlib.import_module":
                target = _str_literal(node.args[0]) if node.args else None
                pkg = next((k.value for k in node.keywords if k.arg == "package"),
                           node.args[1] if len(node.args) > 1 else None)
                if target is None:
                    refuse(node, "imports a computed module name (fail closed)")
                elif target.startswith("."):
                    base = _str_literal(pkg) if pkg is not None else None
                    if base is None:
                        refuse(node, "relative dynamic import package cannot be checked (fail closed)")
                    else:
                        level = len(target) - len(target.lstrip("."))
                        tail, parts = target[level:], base.split(".")
                        prefix = parts[:len(parts) - (level - 1)] if level > 1 else parts
                        judge_module(node, ".".join(prefix + ([tail] if tail else [])))
                else:
                    judge_module(node, target)
            elif callee == "__import__":
                target = _str_literal(node.args[0]) if node.args else None
                if target is None:
                    refuse(node, "__import__() with computed module name (fail closed)")
                else:
                    judge_module(node, target)
                    fromlist = next((k.value for k in node.keywords if k.arg == "fromlist"),
                                    node.args[3] if len(node.args) > 3 else None)
                    if isinstance(fromlist, (ast.List, ast.Tuple)):
                        for elt in fromlist.elts:
                            if (sub := _str_literal(elt)) is not None:
                                judge_module(node, f"{target}.{sub}")
    return violations
