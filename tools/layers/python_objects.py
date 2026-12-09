"""Pass-2 Python object-graph taint and reflection scanner (RULES.md 1, 2, 7, 8).

Refuses reaches into talos private state through objects, reflection/state
dunders, dynamic code/import primitives, reflective modules, class-bound
methods, and non-literal format strings using a least-fixpoint taint analysis.
"""

import ast
import re

from .policy import (
    ROBOT_SAFETY_FORMAT_FIELD_RE,
    ROBOT_SAFETY_PYTHON_NAMES,
    SourceViolation,
)


# Attributes that hand over a module's or a frame's variables, whatever the
# receiver: a function's globals (talos.devices' `lib` from any talos
# method), its default values, a namespace's __dict__, a closure's cells, a
# frame's globals and locals and the frames that lead to them. __class__,
# __mro__, __bases__ and __module__ lead only to a class or a module's name;
# reaching that module's state from there takes one of these, vars(),
# inspect or sys.modules, which are refused.
PYTHON_STATE_ATTRS = frozenset({
    "__globals__", "__dict__", "__closure__", "__builtins__",
    "__defaults__", "__kwdefaults__",
    "cell_contents", "f_globals", "f_locals", "f_builtins", "f_back",
    "gi_frame", "cr_frame", "ag_frame", "tb_frame",
})
# Methods that read or write an attribute by a name passed at run time, or
# hand over an object's fields as a value (`__getstate__` is its __dict__),
# whatever the receiver (`object.__getattribute__(obj, "_handle")`); and
# what binds a function to another object or lists every class
# (`__get__`, a bound method's or builtin's `__self__`, which for a builtin
# is the builtins module, `__subclasses__`).
PYTHON_REFLECTION_ATTRS = frozenset({
    "__getattribute__", "__getattr__", "__setattr__", "__delattr__",
    "__getstate__", "__setstate__", "__reduce__", "__reduce_ex__",
    "__get__", "__self__", "__subclasses__",
})
# Builtins that run code or hand over a namespace under names the scan
# cannot follow: refused wherever robot Python names them (unless the file
# binds the name itself).
PYTHON_REFUSED_BUILTINS = frozenset({
    "eval", "exec", "compile", "globals", "locals", "vars",
    "__builtins__", "__loader__", "__spec__",
})
# Callables whose arguments name what they reach: judged where called, and
# refused as a value (an alias, a functools.partial, a map), since the call
# made through the value cannot be seen.
PYTHON_DIRECT_CALLS = frozenset({
    "getattr", "hasattr", "setattr", "delattr", "__import__",
    "importlib.import_module", "operator.attrgetter", "operator.methodcaller",
})
GETATTR_BUILTINS = frozenset({"getattr", "hasattr", "setattr", "delattr"})
# Modules robot Python never imports: they load or run code by a name the
# scan cannot follow, hand over the builtins, or read and write the
# process's memory (ctypes and cffi reach any object's fields and every
# loaded symbol, libtalos_node's C ABI among them; a native library is a
# C++ node's).
PYTHON_REFUSED_MODULES = frozenset({
    "_ctypes", "builtins", "cffi", "code", "codeop", "ctypes", "imp",
    "importlib.abc", "importlib.machinery", "importlib.util", "pkgutil",
    "runpy", "zipimport",
})
# Modules some of whose members reach other objects' state: used only as
# `module.member` (never as a value or by `import *`, which would hide the
# member), and these members refused. importlib keeps only IMPORTLIB_MEMBERS.
INSPECT_STATE_FUNCTIONS = frozenset({
    "currentframe", "getattr_static", "getclosurevars", "getinnerframes",
    "getmembers", "getmembers_static", "getmodule", "getouterframes",
    "stack", "trace",
})
REFLECTIVE_MODULE_MEMBERS = {
    # The collector's object walks: every live object, or what one holds.
    "gc": frozenset({"garbage", "get_objects", "get_referents",
                     "get_referrers"}),
    # inspect functions that return a module, an object's members (private
    # ones included), a function's globals or frames.
    "inspect": INSPECT_STATE_FUNCTIONS,
    "importlib": frozenset(),
    "operator": frozenset(),
    # A Formatter reads a field's attributes as str.format does, from a
    # format string the scan does not see.
    "string": frozenset({"Formatter"}),
    "sys": frozenset(),
    # Binds a function to any object as its self.
    "types": frozenset({"MethodType"}),
}
IMPORTLIB_MEMBERS = frozenset({
    "import_module", "invalidate_caches", "metadata", "reload", "resources",
})
# A str.format replacement field that reads a private or dunder attribute
# (`"{0._handle}".format(motor)`).
PRIVATE_FORMAT_FIELD_RE = re.compile(r"\{[^{}!:]*\._")


def scan_python_objects(path, tree, bound, talos_names=None,
                        talos_modules=frozenset(), *,
                        enforce_node_safety=False,
                        literal_tuple_resolver=None):
    """The reaches into talos state that go through an object rather than
    a name bound to a talos module (scan_python_text's second pass). What it
    cannot follow (a name, a module or a call it cannot see through) is
    refused, not passed; `talos_names` is talos_private_names', and
    `talos_modules` the names bound to a talos module."""
    violations = []

    def refuse(node, detail, rule=""):
        violations.append(SourceViolation(path, getattr(node, "lineno", 1),
                                          "python", detail, rule=rule))

    parents = {}
    for node in ast.walk(tree):
        for child in ast.iter_child_nodes(node):
            parents[child] = node

    def method_of(function):
        """The class whose instances (or, for a classmethod, itself) a
        function receives as its first argument: one defined in that class's
        body and not a staticmethod. None otherwise."""
        cls = parents.get(function)
        if not isinstance(cls, ast.ClassDef) or not isinstance(
                function, (ast.FunctionDef, ast.AsyncFunctionDef)):
            return None
        if any(isinstance(d, ast.Name) and d.id == "staticmethod"
               for d in function.decorator_list):
            return None
        return cls

    def self_class(name_node):
        """The class a `self` or `cls` name is the receiver of: the method
        binding it as its first argument. None, not the file's own object,
        when a lambda, a function outside a class body, a staticmethod or a
        later argument binds it, or nothing does."""
        node = name_node
        while node in parents:
            node = parents[node]
            if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.Lambda)):
                continue
            args = node.args
            if name_node.id not in [
                    a.arg for a in (args.posonlyargs + args.args +
                                    args.kwonlyargs +
                                    [a for a in (args.vararg, args.kwarg)
                                     if a])]:
                continue
            first = (args.posonlyargs + args.args)[:1]
            if first and first[0].arg == name_node.id:
                return method_of(node)
            return None
        return None

    def root(expr):
        """The Name or `self.attr` an expression's value is part of: ('name',
        id), ('self', attr), or None."""
        while isinstance(expr, (ast.Attribute, ast.Subscript, ast.Starred)):
            if (isinstance(expr, ast.Attribute) and
                    isinstance(expr.value, ast.Name) and
                    expr.value.id in ("self", "cls")):
                return ("self", expr.attr)
            expr = expr.value
        if isinstance(expr, ast.Name) and expr.id not in ("self", "cls"):
            return ("name", expr.id)
        return None

    # Where each name and each self/cls attribute gets its value in this
    # file. A function parameter (but self or cls) is the caller's object.
    # `stashed` holds what a call may have stored in one (keyed by root()).
    # `attributes` holds every value an attribute of that name is given,
    # on any object or in a class body.
    params, values, self_values, modules = set(), {}, {}, {}
    functions, classes, matches, stashed = {}, {}, [], {}
    attributes, imported_non_talos = {}, set()
    star_talos = False

    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                             ast.Lambda)):
            args = node.args
            for arg in (args.posonlyargs + args.args + args.kwonlyargs +
                        [a for a in (args.vararg, args.kwarg) if a]):
                if arg.arg not in ("self", "cls"):
                    params.add(arg.arg)
            if not isinstance(node, ast.Lambda):
                functions.setdefault(node.name, []).append(node)
        elif isinstance(node, ast.ClassDef):
            classes.setdefault(node.name, []).append(node)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                name = alias.asname or alias.name.split(".")[0]
                modules[name] = alias.name if alias.asname else name
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0:
                for alias in node.names:
                    if alias.name == "*" and (node.module or "").split(
                            ".")[0] == "talos":
                        star_talos = True
                    elif node.module in REFLECTIVE_MODULE_MEMBERS:
                        modules[alias.asname or alias.name] = (
                            f"{node.module}.{alias.name}")
                    elif ((node.module or "").split(".")[0] != "talos" and
                          alias.name != "*"):
                        imported_non_talos.add(alias.asname or alias.name)
            else:
                for alias in node.names:
                    if alias.name != "*":
                        imported_non_talos.add(alias.asname or alias.name)
        elif isinstance(node, ast.ExceptHandler) and node.name:
            # The exception, with its traceback, is not the file's.
            values.setdefault(node.name, []).append(None)
        elif isinstance(node, ast.Match):
            matches.append(node)
        elif isinstance(node, ast.Call):
            # A call may store any argument in its receiver or in another
            # argument (`box.append(motor)`, `keep(box, motor)`).
            items = list(node.args) + [k.value for k in node.keywords]
            keys = [root(item) for item in items]
            if isinstance(node.func, ast.Attribute):
                keys.append(root(node.func.value))
            for key in set(k for k in keys if k is not None):
                if key[0] == "name" and key[1] in bound:
                    continue
                stashed.setdefault(key, []).extend(
                    item for item in items if root(item) != key)
        targets, value = [], None
        if isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
            value = node.value
            targets = (node.targets if isinstance(node, ast.Assign)
                       else [node.target])
        elif isinstance(node, (ast.For, ast.AsyncFor, ast.comprehension)):
            targets, value = [node.target], node.iter
        elif isinstance(node, ast.withitem) and node.optional_vars:
            targets, value = [node.optional_vars], node.context_expr
        elif isinstance(node, ast.NamedExpr):
            targets, value = [node.target], node.value
        in_class_body = isinstance(parents.get(node), ast.ClassDef)
        for target in targets:
            for sub in ast.walk(target):
                if isinstance(sub, ast.Name):
                    values.setdefault(sub.id, []).append(value)
                    if in_class_body:
                        attributes.setdefault(sub.id, []).append(value)
                elif isinstance(sub, ast.Attribute):
                    attributes.setdefault(sub.attr, []).append(value)
                    if (isinstance(sub.value, ast.Name) and
                            sub.value.id in ("self", "cls")):
                        self_values.setdefault(sub.attr, []).append(value)
    # A match statement's captures are its subject, or part of it.
    for match in matches:
        for case in match.cases:
            for sub in ast.walk(case.pattern):
                for name in (getattr(sub, "name", None),
                             getattr(sub, "rest", None)):
                    if isinstance(name, str):
                        values.setdefault(name, []).append(match.subject)

    file_bound = (set(values) | params | set(functions) | set(classes) |
                  set(modules) | set(bound))

    def qualname(expr):
        """The dotted name of a builtin the file does not rebind, of an
        imported module, or of a member reached from one; else None."""
        if isinstance(expr, ast.Name):
            if expr.id in modules:
                return modules[expr.id]
            return None if expr.id in file_bound else expr.id
        if isinstance(expr, ast.Attribute) and isinstance(
                expr.value, (ast.Name, ast.Attribute)):
            inner = expr.value
            if isinstance(inner, ast.Name) and inner.id not in modules:
                return None
            base = qualname(inner)
            return f"{base}.{expr.attr}" if base else None
        return None

    own_attrs, self_classes = {}, {}

    def class_attrs(cls):
        """The attributes a class assigns itself: on self or cls in its
        methods, or in its body."""
        if id(cls) not in own_attrs:
            names = set()
            for node in ast.walk(cls):
                if (isinstance(node, ast.Attribute) and
                        isinstance(node.ctx, (ast.Store, ast.Del)) and
                        isinstance(node.value, ast.Name) and
                        node.value.id in ("self", "cls") and
                        receiver_class(node.value) is cls):
                    names.add(node.attr)
            for stmt in cls.body:
                if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef,
                                     ast.ClassDef)):
                    names.add(stmt.name)
                for target in (stmt.targets if isinstance(stmt, ast.Assign)
                               else [getattr(stmt, "target", None)]):
                    for sub in ast.walk(target) if target else ():
                        if isinstance(sub, ast.Name):
                            names.add(sub.id)
            own_attrs[id(cls)] = names
        return own_attrs[id(cls)]

    def receiver_class(name_node):
        if id(name_node) not in self_classes:
            self_classes[id(name_node)] = self_class(name_node)
        return self_classes[id(name_node)]

    # What may hold an object this file did not make, as the least fixpoint
    # over keys: ("name", n) for a name (with a function's results and a
    # class's bases), ("self", a) for a self/cls attribute and ("attr", a)
    # for any attribute of that name. A key is tainted when one of its
    # values may be foreign under the taint found so far.
    sources = {}
    for name, items in values.items():
        sources.setdefault(("name", name), []).extend(items)
    for key, items in stashed.items():
        sources.setdefault(key, []).extend(items)
    for name, items in self_values.items():
        sources.setdefault(("self", name), []).extend(items)
    for name, items in attributes.items():
        sources.setdefault(("attr", name), []).extend(items)
    for name, nodes in functions.items():
        for function in nodes:
            sources.setdefault(("name", name), []).extend(
                [inner.value for inner in ast.walk(function)
                 if isinstance(inner, (ast.Return, ast.Yield,
                                       ast.YieldFrom)) and
                 inner.value is not None] + function.decorator_list)
    # ("class", n): a class that may extend talos (its bases, metaclass or
    # decorators), whose instances, the class itself included, are then
    # talos objects.
    for name, nodes in classes.items():
        for cls in nodes:
            bases = (cls.bases + [k.value for k in cls.keywords] +
                     cls.decorator_list)
            sources.setdefault(("class", name), []).extend(bases)
            sources.setdefault(("name", name), []).extend(bases)
    known = (set(values) | set(functions) | set(classes) | set(modules) |
             imported_non_talos | {
                 key[1] for key in stashed if key[0] == "name"})

    def may_be_foreign(expr, tainted):
        """Whether `expr` may be an object this file did not make, given the
        tainted keys: one from talos, a parameter, an exception, `super()`,
        self outside a method or in a class that extends talos, an unknown
        name under `from talos import *`, or a tainted key's value."""
        skip = set()
        for sub in ast.walk(expr):
            if id(sub) in skip:
                continue
            if isinstance(sub, ast.Attribute) and isinstance(
                    sub.value, ast.Name) and sub.value.id in ("self", "cls"):
                skip.add(id(sub.value))
                cls = receiver_class(sub.value)
                if cls is None or (("class", cls.name) in tainted and
                                   sub.attr not in class_attrs(cls)):
                    return True
                if sub.attr not in self_values or (
                        ("self", sub.attr) in tainted):
                    return True
            elif isinstance(sub, ast.Attribute):
                # x.name may be what the file gave any x.name.
                if ("attr", sub.attr) in tainted:
                    return True
            elif isinstance(sub, ast.Call) and qualname(
                    sub.func) in GETATTR_BUILTINS:
                # getattr(x, "name") is x.name; a computed name may be any.
                name = sub.args[1] if len(sub.args) > 1 else None
                if not (isinstance(name, ast.Constant) and
                        isinstance(name.value, str)):
                    return True
                if may_be_foreign(ast.Attribute(
                        value=sub.args[0], attr=name.value,
                        ctx=ast.Load()), tainted):
                    return True
                skip.update(id(n) for n in ast.walk(sub))
            elif isinstance(sub, ast.Name):
                if sub.id in ("self", "cls"):
                    cls = receiver_class(sub)
                    if cls is None or ("class", cls.name) in tainted:
                        return True
                    continue
                if sub.id in bound or sub.id in params:
                    return True
                if sub.id == "super" and sub.id not in file_bound:
                    return True
                if ("name", sub.id) in tainted:
                    return True
                if sub.id not in known and star_talos:
                    return True
        return False

    tainted, changed = set(), True
    while changed:
        changed = False
        for key, items in sources.items():
            if key not in tainted and any(
                    item is None or may_be_foreign(item, tainted)
                    for item in items):
                tainted.add(key)
                changed = True

    def extends_talos(cls):
        """Whether a class may extend a talos class: a base (or decorator,
        or metaclass) that may be one."""
        return ("class", cls.name) in tainted

    def foreign_self(name_node):
        """Whether a `self` or `cls` may be an object this file did not
        make: not a method's receiver, or one of a class extending talos."""
        cls = receiver_class(name_node)
        return cls is None or extends_talos(cls)

    def foreign(expr):
        return may_be_foreign(expr, tainted)

    def message_fields(expr):
        """Whether `expr` is a name whose every value iterates a talos
        message type's `fields` (talos.message_type(M).fields), which name
        its schema's fields: a message type no call is given (a setattr
        could change its fields). A str cannot be changed, so what a call
        stores in the name itself does not matter. A name a comprehension
        around `expr` binds takes its values from there alone (its own
        scope); any other from every binding in the file."""
        def message_type(e, seen=frozenset()):
            if isinstance(e, ast.Name) and e.id not in params and (
                    e.id not in seen and values.get(e.id) and
                    ("name", e.id) not in stashed):
                return all(v is not None and message_type(v, seen | {e.id})
                           for v in values[e.id])
            if not isinstance(e, ast.Call):
                return False
            func = e.func
            if isinstance(func, ast.Name):
                return bound.get(func.id) == "talos.message_type"
            return (isinstance(func, ast.Attribute) and
                    func.attr == "message_type" and
                    isinstance(func.value, ast.Name) and
                    bound.get(func.value.id) == "talos")
        if not isinstance(expr, ast.Name) or expr.id in params:
            return False
        bindings = values.get(expr.id)
        scope = expr
        while scope in parents:
            scope = parents[scope]
            if isinstance(scope, (ast.ListComp, ast.SetComp, ast.DictComp,
                                  ast.GeneratorExp)):
                # An unpacked target splits a field name: not proven.
                binds = [g.iter if isinstance(g.target, ast.Name) else None
                         for g in scope.generators
                         if any(isinstance(t, ast.Name) and t.id == expr.id
                                for t in ast.walk(g.target))]
                if binds:
                    bindings = binds
                    break
            elif isinstance(scope, (ast.FunctionDef, ast.AsyncFunctionDef,
                                    ast.Lambda, ast.ClassDef)):
                break
        return bool(bindings) and all(
            isinstance(v, ast.Attribute) and v.attr == "fields" and
            message_type(v.value) for v in bindings)

    # The file's methods that take an instance as self (not static or class
    # methods), and class-body names bound to one: reached through their
    # class, they run with whatever object the caller passes as self.
    plain_methods = set()
    for fn in (f for fs in functions.values() for f in fs):
        if method_of(fn) is not None and not any(
                isinstance(d, ast.Name) and d.id == "classmethod"
                for d in fn.decorator_list):
            plain_methods.add(fn.name)
    for cls_nodes in classes.values():
        for cls in cls_nodes:
            for stmt in cls.body:
                if isinstance(stmt, ast.Assign) and any(
                        isinstance(n, ast.Name) and n.id in plain_methods
                        for n in ast.walk(stmt.value)):
                    plain_methods.update(t.id for t in stmt.targets
                                         if isinstance(t, ast.Name))

    def may_be_class(expr, class_like=None):
        """Whether `expr` may be a class of this file, rather than an
        instance: its name (not called), `type(x)`, `x.__class__`, `cls`, or
        a name or function result whose values may be one (`class_like`, the
        names found to, as a least fixpoint)."""
        if class_like is None:
            class_like = class_names
        for sub in ast.walk(expr):
            if isinstance(sub, ast.Attribute) and sub.attr == "__class__":
                return True
            if isinstance(sub, ast.Call) and qualname(sub.func) == "type":
                return True
            if not isinstance(sub, ast.Name):
                continue
            if sub.id == "cls":  # a classmethod's receiver is a class
                return True
            parent = parents.get(sub)
            called = isinstance(parent, ast.Call) and parent.func is sub
            if sub.id in classes and not called:
                return True
            if sub.id in class_like and (not called or sub.id in functions):
                return True
        return False

    class_sources = {}
    for name, items in values.items():
        class_sources.setdefault(name, []).extend(
            v for v in items if v is not None)
    for name, nodes in functions.items():
        class_sources.setdefault(name, []).extend(
            r.value for f in nodes for r in ast.walk(f)
            if isinstance(r, (ast.Return, ast.Yield)) and r.value is not None)
    class_names, changed = set(), True
    while changed:
        changed = False
        for name, items in class_sources.items():
            if name not in class_names and any(
                    may_be_class(v, class_names) for v in items):
                class_names.add(name)
                changed = True

    def judge_attribute(node, receiver, name, store=False, call=None):
        """Judges `receiver.name` (an attribute, or getattr with a literal
        name); `call` is the call `node` is the function of, if any."""
        if enforce_node_safety and not isinstance(node, ast.Attribute) and (
                name in ROBOT_SAFETY_PYTHON_NAMES):
            detail, rule = ROBOT_SAFETY_PYTHON_NAMES[name]
            refuse(node, detail, rule=rule)
            return
        if name in PYTHON_STATE_ATTRS:
            refuse(node, f"reads `{name}`, which hands over a module's or "
                         f"frame's variables (talos' private ones included)")
            return
        if name in PYTHON_REFLECTION_ATTRS:
            refuse(node, f"uses `{name}`, which reads or writes an object's "
                         f"fields by a name the scan cannot follow")
            return
        if name == "__class__" and store:
            refuse(node, "assigns `__class__`, which gives an object (a talos "
                         "one included) another class's methods")
            return
        if name in plain_methods and may_be_class(receiver):
            first = call.args[0] if call is not None and call.args else None
            if not (isinstance(first, ast.Name) and
                    first.id in ("self", "cls") and
                    not foreign_self(first)):
                refuse(node, f"reaches the method `{name}` through its class "
                             f"other than as `{name}(self, ...)`, so it may "
                             f"run with any object (a talos one included) "
                             f"as self")
                return
        if not name.startswith("_") or name.startswith("__"):
            return
        if isinstance(receiver, ast.Name) and receiver.id in ("self",
                                                              "cls"):
            cls = self_class(receiver)
            if cls is None:
                refuse(node, f"reaches `{name}` of a `{receiver.id}` that is "
                             f"not a method's own receiver, so it may be any "
                             f"object (a talos one included)")
                return
            if not extends_talos(cls):
                return
            if talos_names is None or name in talos_names:
                refuse(node, f"uses `{name}` in a class that extends a talos "
                             f"class, where it may be the base class's "
                             f"private field: robot Python uses only the "
                             f"public talos API (rename it)")
            elif not store and name not in class_attrs(cls):
                refuse(node, f"reads `{name}`, which this class never assigns "
                             f"and so inherits from the talos class it "
                             f"extends: robot Python uses only the public "
                             f"talos API")
            return
        if isinstance(receiver, ast.Name) and receiver.id in bound:
            return
        if foreign(receiver) and (talos_names is None or name in talos_names):
            refuse(node, f"reaches `{name}` of an object this file did not "
                         f"make (a talos object, a parameter or one it "
                         f"stores): robot Python uses only the public talos "
                         f"API")

    def literal(node):
        return (node.value if isinstance(node, ast.Constant) and
                isinstance(node.value, str) else None)

    def judge_module(node, full):
        """Refuses a module imported by name at run time that robot Python
        must not reach that way."""
        parts = full.split(".")
        if enforce_node_safety:
            for part in parts:
                if part in ROBOT_SAFETY_PYTHON_NAMES:
                    detail, rule = ROBOT_SAFETY_PYTHON_NAMES[part]
                    refuse(node, detail, rule=rule)
                    return
        if parts[0] == "talos" and any(p.startswith("_") for p in parts):
            refuse(node, f"imports `{full}`, which is private: robot Python "
                         f"uses only the public talos API")
        elif parts[0] == "talos":
            refuse(node, f"imports the talos module `{full}` by a name at run "
                         f"time, whose attributes the check cannot follow: "
                         f"use an import statement")
        elif full in PYTHON_REFUSED_MODULES or (
                parts[0] in REFLECTIVE_MODULE_MEMBERS):
            refuse(node, f"imports `{full}` by a name at run time, which "
                         f"hides what it reaches")

    def judge_import(node, full):
        if full in PYTHON_REFUSED_MODULES or full.split(".")[0] in (
                PYTHON_REFUSED_MODULES):
            refuse(node, f"imports `{full}`, which loads or runs code by a "
                         f"name the scan cannot follow")

    def judge_member(node, full):
        """Refuses a member of a reflective module that reaches state
        (`full` is `module.member`)."""
        module, _, member = full.partition(".")
        if module == "importlib" and member not in IMPORTLIB_MEMBERS:
            refuse(node, f"uses `importlib.{member}`, which loads code by a "
                         f"name the scan cannot follow")
        elif member in REFLECTIVE_MODULE_MEMBERS.get(module, ()):
            refuse(node, f"uses {module}.{member}, which reaches modules, "
                         f"members, frames or memory (talos' private state "
                         f"included)")

    # sys.modules read by a literal name: what `import name` gives anyway.
    literal_modules = {id(node.value): node for node in ast.walk(tree)
                       if isinstance(node, ast.Subscript) and
                       literal(node.slice) is not None}
    for node in ast.walk(tree):
        parent = parents.get(node)
        called = isinstance(parent, ast.Call) and parent.func is node
        if isinstance(node, ast.Attribute):
            judge_attribute(node, node.value, node.attr,
                            store=not isinstance(node.ctx, ast.Load),
                            call=parent if called else None)
            base = node.value
            while isinstance(base, ast.Attribute):
                base = base.value
            if not isinstance(node.ctx, ast.Load) and isinstance(
                    base, ast.Name) and base.id in bound:
                refuse(node, f"assigns `{node.attr}` on a talos module or "
                             f"class, which changes what talos runs")
            if node.attr == "from_address":
                refuse(node, "uses from_address, which reads any object's "
                             "memory (a ctypes type another module hands "
                             "on)")
            full = qualname(node)
            if full and "." in full:
                if full.count(".") == 1:  # the outer attributes repeat it
                    judge_member(node, full)
                if full in PYTHON_DIRECT_CALLS and not called:
                    refuse(node, f"uses `{full}` as a value, which hides the "
                                 f"name it reaches: call it directly")
            if node.attr in ("format", "format_map"):
                # A format field reads attributes of its arguments.
                text = literal(node.value)
                if text is None:
                    refuse(node, f"calls `{node.attr}` on a format string "
                                 f"that is not a literal, whose fields the "
                                 f"scan cannot read (fail closed)")
                elif PRIVATE_FORMAT_FIELD_RE.search(text):
                    refuse(node, "a format field reads a private or dunder "
                                 "attribute (`{0._name}`), which the scan "
                                 "cannot follow to its object")
                elif (enforce_node_safety and
                      ROBOT_SAFETY_FORMAT_FIELD_RE.search(text)):
                    refuse(node, "a format field reads "
                                 "`allow_untargeted_outputs` or "
                                 "`TargetEnvelope`, which robot nodes must "
                                 "not use",
                           rule="RULES.md 1 / RULES.md 8")
            if (node.attr == "modules" and isinstance(node.value, ast.Name)
                    and modules.get(node.value.id) == "sys"):
                if id(node) not in literal_modules:
                    refuse(node, "uses sys.modules other than by a literal "
                                 "name, which can reach a talos module's "
                                 "private state")
                else:
                    judge_module(node, literal(
                        literal_modules[id(node)].slice))
        elif isinstance(node, ast.Name):
            full = qualname(node)
            if node.id in talos_modules and node.id not in params and (
                    isinstance(node.ctx, ast.Load)) and not (
                    isinstance(parent, ast.Attribute) and
                    parent.value is node) and not (
                        isinstance(parent, ast.Call) and
                        qualname(parent.func) in GETATTR_BUILTINS and
                        parent.args and parent.args[0] is node):
                # Its attributes are judged only as `talos.name`.
                refuse(node, f"uses the talos module `{node.id}` as a value, "
                             f"whose attributes (its C ABI binding among "
                             f"them) the check then cannot follow")
            if full in PYTHON_REFUSED_BUILTINS:
                refuse(node, f"uses `{full}`, which runs code or hands over "
                             f"a namespace under names the scan cannot "
                             f"follow ({full}() is refused in robot Python)")
            elif full in PYTHON_DIRECT_CALLS and not called:
                refuse(node, f"uses `{full}` as a value, which hides the name "
                             f"it reaches: call it directly")
            elif (node.id in modules and full in REFLECTIVE_MODULE_MEMBERS
                  and not (isinstance(parent, ast.Attribute) and
                           parent.value is node)):
                refuse(node, f"uses the `{full}` module as a value, which "
                             f"hides the member it reaches")
        elif isinstance(node, ast.Import):
            for alias in node.names:
                judge_import(node, alias.name)
                if alias.name.startswith("importlib.") and (
                        alias.name not in PYTHON_REFUSED_MODULES):
                    judge_member(node, ".".join(alias.name.split(".")[:2]))
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            module = node.module or ""
            judge_import(node, module)
            if module == "sys" and any(a.name == "modules"
                                       for a in node.names):
                refuse(node, "imports sys.modules, which can reach a talos "
                             "module's private state")
            for alias in node.names:
                if alias.name == "*" and module.split(".")[0] in (
                        REFLECTIVE_MODULE_MEMBERS):
                    refuse(node, f"`from {module} import *` hides which of "
                                 f"its members reach other objects' state: "
                                 f"name what you use")
                elif module in REFLECTIVE_MODULE_MEMBERS:
                    judge_member(node, f"{module}.{alias.name}")
        elif isinstance(node, ast.MatchClass):
            subject = node
            while subject in parents and not isinstance(subject, ast.Match):
                subject = parents[subject]
            for attr in node.kwd_attrs:
                judge_attribute(node, getattr(subject, "subject", node), attr)
        elif isinstance(node, ast.Call):
            name = qualname(node.func)
            if name in GETATTR_BUILTINS and len(node.args) > 1:
                field = literal(node.args[1])
                receiver = node.args[0]
                if field is not None:
                    judge_attribute(node, receiver, field,
                                    store=name in ("setattr", "delattr"))
                elif message_fields(node.args[1]):
                    pass
                elif (literal_tuple_resolver is not None and
                        (tuple_names := literal_tuple_resolver(
                            tree, parents, node.args[1])) is not None):
                    if not (isinstance(receiver, ast.Name) and
                            receiver.id in bound):
                        for attr_name in tuple_names:
                            judge_attribute(
                                node, receiver, attr_name,
                                store=name in ("setattr", "delattr"))
                elif (isinstance(receiver, ast.Name) and
                      receiver.id in bound):
                    pass  # scan_python_text's first pass refuses it
                elif foreign(receiver):
                    refuse(node, f"{name}() with a computed name on an object "
                                 f"this file did not make cannot be checked "
                                 f"(fail closed)")
            elif name in ("operator.attrgetter", "operator.methodcaller"):
                names = (node.args if name == "operator.attrgetter"
                         else node.args[:1])
                for arg in names:
                    text = literal(arg)
                    if text is None or any(
                            part.startswith("_") or
                            part in PYTHON_STATE_ATTRS
                            for part in text.split(".")):
                        refuse(node, f"{name}() of a computed, private or "
                                     f"dunder name reaches what the scan "
                                     f"cannot follow")
                        break
                    if enforce_node_safety:
                        bad = next((part for part in text.split(".")
                                    if part in ROBOT_SAFETY_PYTHON_NAMES),
                                   None)
                        if bad is not None:
                            detail, rule = ROBOT_SAFETY_PYTHON_NAMES[bad]
                            refuse(node, detail, rule=rule)
                            break
            elif name == "importlib.import_module":
                package = next((k.value for k in node.keywords
                                if k.arg == "package"), None)
                if package is None and len(node.args) > 1:
                    package = node.args[1]
                target = literal(node.args[0]) if node.args else None
                if target is None:
                    refuse(node, "imports a computed module name, which "
                                 "cannot be checked (fail closed)")
                elif target.startswith("."):
                    base = literal(package) if package is not None else None
                    if base is None:
                        refuse(node, "imports a relative name against a "
                                     "package that cannot be checked (fail "
                                     "closed)")
                    else:
                        level = len(target) - len(target.lstrip("."))
                        parts = base.split(".")
                        parts = parts[:len(parts) - (level - 1)]
                        judge_module(node, ".".join(
                            parts + [target.lstrip(".")]))
                else:
                    judge_module(node, target)
            elif name == "__import__" and node.args:
                target = literal(node.args[0])
                fromlist = next((k.value for k in node.keywords
                                 if k.arg == "fromlist"), None)
                if fromlist is None and len(node.args) > 3:
                    fromlist = node.args[3]
                if target is None:
                    refuse(node, "imports a computed module name, which "
                                 "cannot be checked (fail closed)")
                    continue
                judge_module(node, target)
                if isinstance(fromlist, (ast.List, ast.Tuple)):
                    for item in fromlist.elts:
                        if literal(item) is not None:
                            judge_module(node, f"{target}.{literal(item)}")
    return violations
