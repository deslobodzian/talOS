"""Bazel BUILD AST evaluator, target reachability graph, and lane verification.

Evaluates BUILD/BUILD.bazel literals, `glob()`, `select()`, dict methods, and
comprehensions fail-closed into `Rule` and `BuildGraph`, and verifies allowlist
lane claims (`fast`, `heavy`, `integration`, `e2e`, `perf`, `soak`, `gradle`,
`script`) against every test rule that compiles or imports a file.
"""

import ast
import os
import re

if __package__ and "." in __package__:
    from ..trace_lib.build_ast import rule_lane as _rule_lane
else:
    from trace_lib.build_ast import rule_lane as _rule_lane

# A test's reviewed reason starts with one of these, the lane of the test
# the line is for (docs/TESTING.md §9).
LANES = ("fast", "heavy", "integration", "e2e", "perf", "soak")
# A test no Bazel rule runs names the build that runs it instead: `gradle`
# for a GradleRIO test (`./gradlew test` under a build.gradle's src/test),
# `script` for a program a CI workflow runs directly.
OUTSIDE_BAZEL = ("gradle", "script")
WORKFLOWS = ".github/workflows/"

# Rule kinds the lane check knows. A kind ending `_test` is a test rule; a
# library's tests are the test rules that depend on it, through other
# libraries and aliases (`deps`, `implementation_deps`, an alias's
# `actual`); an inert rule only names files; any other known kind builds or
# runs code that is no test target of its own. A kind the lint does not
# know may be a test macro, so a claim it may run cannot be verified.
LIBRARY_KINDS = frozenset({"alias", "cc_library", "js_library",
                           "objc_library", "py_library"})
INERT_KINDS = frozenset({"exports_files", "filegroup", "package",
                         "test_suite"})
NOT_TEST_KINDS = frozenset({
    "cc_binary", "cc_shared_library", "copy_to_bin", "flatbuffer_cc_library",
    "genrule", "js_binary", "js_run_binary", "npm_link_all_packages",
    "py_binary", "rio_stage_manifest", "stamped_web_dist", "studio_webroot",
    "talos_bundle", "talos_cc_node", "talos_cc_shared_node", "talos_messages",
    "talos_py_node", "talos_sim", "talos_topic_problem", "vite_binary",
})
# The attributes whose files a rule compiles or runs; `entry_point` and
# `fixed_args` are a js_test's, the first resolved against its `chdir`, the
# second beside its entry point.
LISTING_ATTRS = ("srcs", "hdrs", "textual_hdrs", "main", "entry_point",
                 "fixed_args")
DEP_ATTRS = ("deps", "implementation_deps", "actual")


def claimed_lane(reason):
    """The lane a reason's first word names (`integration: ...`), or None."""
    word = reason.split(None, 1)[0].rstrip(":,;").lower() if reason else ""
    return word if word in LANES + OUTSIDE_BAZEL else None


class Unknown:
    """A BUILD value the lint cannot read, and why."""

    def __init__(self, why):
        self.why = why


class Select:
    """A `select()`: every branch's value, any of which a build may take."""

    def __init__(self, branches):
        self.branches = branches


def _glob(patterns, exclude, package_files):
    """The files of a package (`package_files`, paths relative to it, no
    subpackage's) a Bazel glob matches: `*` within a segment, `**` across
    any number of them."""

    def regex(pattern):
        segments = pattern.split("/")
        out = ""
        for i, segment in enumerate(segments):
            last = i == len(segments) - 1
            if segment == "**":
                out += "(?:[^/]+/)*" + ("[^/]+" if last else "")
            else:
                out += (re.escape(segment).replace(r"\*", "[^/]*") +
                        ("" if last else "/"))
        return re.compile(out + "$")

    include = [regex(p) for p in patterns]
    excluded = [regex(p) for p in exclude]
    return [f for f in sorted(package_files)
            if any(r.match(f) for r in include) and
            not any(r.match(f) for r in excluded)]


def _add(left, right):
    if isinstance(left, Unknown):
        return left
    if isinstance(right, Unknown):
        return right
    if isinstance(left, Select):
        return Select([_add(b, right) for b in left.branches])
    if isinstance(right, Select):
        return Select([_add(left, b) for b in right.branches])
    if isinstance(left, list) and isinstance(right, list):
        return left + right
    if isinstance(left, str) and isinstance(right, str):
        return left + right
    return Unknown("a `+` the lint cannot add")


def _eval(node, env, package_files):
    """The value of a BUILD expression: constants, lists, dicts, the file's
    own names, `+`, `select()`, `glob()` over the tracked files, a dict's
    `get`, `items`, `keys` and `values`; anything else is Unknown."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        items = [_eval(e, env, package_files) for e in node.elts]
        for item in items:
            if isinstance(item, Unknown):
                return item
            if isinstance(item, Select):
                return Unknown("a select() inside a list")
        return items
    if isinstance(node, ast.Dict):
        if any(k is None for k in node.keys):
            return Unknown("a `**` in a dict")
        keys = [_eval(k, env, package_files) for k in node.keys]
        values = [_eval(v, env, package_files) for v in node.values]
        for item in keys + values:
            if isinstance(item, (Unknown, Select)):
                return Unknown("a dict holding a value the lint cannot read")
        if not all(isinstance(k, (str, int, bool)) for k in keys):
            return Unknown("a dict with a key the lint cannot read")
        return dict(zip(keys, values))
    if isinstance(node, ast.Name):
        return env.get(node.id, Unknown(f"`{node.id}`, a name the file does "
                                        f"not define"))
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return _add(_eval(node.left, env, package_files),
                    _eval(node.right, env, package_files))
    if isinstance(node, ast.Call):
        func = node.func
        args = [_eval(a, env, package_files) for a in node.args]
        kws = {kw.arg: _eval(kw.value, env, package_files)
               for kw in node.keywords if kw.arg}
        if any(kw.arg is None for kw in node.keywords) or any(
                isinstance(v, (Unknown, Select))
                for v in args + list(kws.values())):
            return Unknown(f"`{ast.unparse(func)}()` of a value the lint "
                           f"cannot read")
        if isinstance(func, ast.Name) and func.id == "select" and args:
            if isinstance(args[0], dict):
                return Select(list(args[0].values()))
        if (isinstance(func, ast.Name) and func.id == "glob" and
                package_files is not None and args and
                isinstance(args[0], list) and
                all(isinstance(p, str) for p in args[0]) and
                set(kws) <= {"exclude", "allow_empty"} and
                all(isinstance(p, str) for p in kws.get("exclude", []))):
            return _glob(args[0], kws.get("exclude", []), package_files)
        if isinstance(func, ast.Attribute) and not kws:
            obj = _eval(func.value, env, package_files)
            if isinstance(obj, dict):
                if func.attr == "items" and not args:
                    return [[k, v] for k, v in obj.items()]
                if func.attr == "keys" and not args:
                    return list(obj)
                if func.attr == "values" and not args:
                    return list(obj.values())
                if (func.attr == "get" and 1 <= len(args) <= 2 and
                        isinstance(args[0], (str, int, bool))):
                    return obj.get(args[0], args[1] if len(args) == 2 else
                                   None)
        return Unknown(f"`{ast.unparse(func)}()`")
    return Unknown(f"`{ast.unparse(node)}`")


class Rule:
    """One rule a BUILD file instantiates, its attributes evaluated."""

    def __init__(self, kind, package, attrs, splat=False, why=None):
        self.kind = kind
        self.package = package
        self.attrs = attrs
        self.splat = splat
        # Set when the rule's attributes could not be read at all (a
        # comprehension over a value the lint cannot read).
        self.why = why
        name = attrs.get("name")
        self.label = f"//{package}:{name if isinstance(name, str) else '?'}"

    @property
    def is_test(self):
        return self.kind.endswith("_test")

    def lane(self):
        """trace.rule_lane of its tags, `unknown` when they cannot be read
        (not a literal list, a select(), or `**kwargs` may pass them)."""
        tags = self.attrs.get("tags", Unknown("`**kwargs`") if self.splat
                              else [])
        if (self.why or not isinstance(tags, list) or
                not all(isinstance(t, str) for t in tags)):
            return "unknown"
        return _rule_lane(set(tags))

    def _strings(self, value):
        if isinstance(value, Select):
            out = set()
            for branch in value.branches:
                strings = self._strings(branch)
                if isinstance(strings, Unknown):
                    return strings
                out |= strings
            return out
        if isinstance(value, str):
            return {value}
        if isinstance(value, list) and all(isinstance(v, str) for v in value):
            return set(value)
        if isinstance(value, Unknown):
            return value
        return Unknown("not a list of strings")

    def listed(self):
        """(paths, None) of the files the rule names in LISTING_ATTRS, or
        (None, why) when one of them cannot be read."""
        if self.why:
            return None, self.why
        if self.splat and not {"srcs", "main"} <= set(self.attrs):
            return None, "`**kwargs`, which may pass its srcs"
        chdir = self.attrs.get("chdir")
        chdir = chdir if isinstance(chdir, str) else self.package
        entry = self.attrs.get("entry_point")
        # A js_test's runner imports its argument from its own directory
        # (studio/tests/run.mjs).
        runner = (os.path.dirname(_label_path(entry, chdir) or chdir)
                  if isinstance(entry, str) else chdir)
        paths = set()
        for attr in LISTING_ATTRS:
            if attr not in self.attrs:
                continue
            strings = self._strings(self.attrs[attr])
            if isinstance(strings, Unknown):
                return None, f"its {attr}, {strings.why}"
            base = {"entry_point": chdir,
                    "fixed_args": runner}.get(attr, self.package)
            for value in strings:
                path = _label_path(value, base)
                if path:
                    paths.add(path)
        return paths, None

    def own(self):
        """The files that are the test's own source: its `main`, else a
        py_test's `<name>.py`, else a js_test's `fixed_args`, else every
        `srcs`. A module a test only imports is not its own source."""
        paths, _ = self.listed()
        if not paths:
            return set()
        main = self.attrs.get("main")
        name = self.attrs.get("name")
        srcs = self._strings(self.attrs.get("srcs", []))
        if isinstance(main, str):
            return {_label_path(main, self.package)}
        if isinstance(srcs, set) and f"{name}.py" in srcs:
            return {_label_path(f"{name}.py", self.package)}
        if "fixed_args" in self.attrs:
            fixed, _ = Rule(self.kind, self.package, {
                key: self.attrs[key]
                for key in ("fixed_args", "chdir", "entry_point")
                if key in self.attrs}).listed()
            return (fixed or set()) - Rule(self.kind, self.package, {
                key: self.attrs[key] for key in ("chdir", "entry_point")
                if key in self.attrs}).listed()[0] or set()
        return {_label_path(s, self.package)
                for s in (srcs if isinstance(srcs, set) else ())} - {None}

    def deps(self):
        """(labels, None) of what it depends on through DEP_ATTRS, every
        select() branch included, or (None, why)."""
        if self.why:
            return None, self.why
        if self.splat and not {"deps", "implementation_deps"} <= set(
                self.attrs):
            return None, "`**kwargs`, which may pass its deps"
        labels = set()
        for attr in DEP_ATTRS:
            if attr not in self.attrs:
                continue
            strings = self._strings(self.attrs[attr])
            if isinstance(strings, Unknown):
                return None, f"its {attr}, {strings.why}"
            labels |= {lbl for lbl in (_label(s, self.package)
                                       for s in strings) if lbl}
        return labels, None


def _label(value, package):
    """A dependency's label as `//pkg:name`, None for another repository."""
    if value.startswith("@talos//"):
        value = value.removeprefix("@talos")
    if value.startswith("@"):
        return None
    if value.startswith("//"):
        pkg, _, name = value[2:].partition(":")
        return f"//{pkg}:{name or os.path.basename(pkg)}"
    return f"//{package}:{value.removeprefix(':')}"


def _label_path(value, package):
    """The workspace path a file in a rule's attribute names, None for
    another repository's."""
    if value.startswith("@talos//"):
        value = value.removeprefix("@talos")
    if value.startswith("@"):
        return None
    if value.startswith("//"):
        pkg, _, name = value[2:].partition(":")
        return os.path.normpath(os.path.join(pkg, name or
                                             os.path.basename(pkg)))
    return os.path.normpath(os.path.join(package, value.removeprefix(":")))


def _rules_of_build(path, text, package_files):
    """The rules a BUILD file instantiates, at its top level or in a
    comprehension over its own literals, or None when it does not parse."""
    package = os.path.dirname(path)
    try:
        tree = ast.parse(text.removeprefix("\ufeff"))
    except SyntaxError:
        return None
    env, kinds, rules = {}, {}, []

    def kind_of(func):
        if isinstance(func, ast.Name):
            return kinds.get(func.id, func.id)
        if isinstance(func, ast.Attribute):
            return func.attr
        return "?"

    def rule(call, scope):
        attrs = {kw.arg: _eval(kw.value, scope, package_files)
                 for kw in call.keywords if kw.arg}
        return Rule(kind_of(call.func), package, attrs,
                    splat=any(kw.arg is None for kw in call.keywords))

    for stmt in tree.body:
        value = getattr(stmt, "value", None)
        if (isinstance(stmt, ast.Expr) and isinstance(value, ast.Call) and
                isinstance(value.func, ast.Name) and value.func.id == "load"):
            for arg in value.args[1:]:
                if isinstance(arg, ast.Constant):
                    env[arg.value] = Unknown(f"`{arg.value}`, loaded from a "
                                             f".bzl file")
                    kinds[arg.value] = arg.value
            for kw in value.keywords:
                if kw.arg and isinstance(kw.value, ast.Constant):
                    env[kw.arg] = Unknown(f"`{kw.arg}`, loaded from a .bzl "
                                          f"file")
                    kinds[kw.arg] = kw.value.value
        elif (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
              isinstance(stmt.targets[0], ast.Name)):
            env[stmt.targets[0].id] = _eval(value, env, package_files)
        elif isinstance(stmt, ast.Expr) and isinstance(value, ast.Call):
            rules.append(rule(value, env))
        elif (isinstance(stmt, ast.Expr) and
              isinstance(value, ast.ListComp) and
              isinstance(value.elt, ast.Call)):
            rules.extend(_comprehension(value, env, package_files, rule,
                                        kind_of, package))
    return rules


def _comprehension(comp, env, package_files, rule, kind_of, package):
    """One rule per binding of a comprehension over a value the file
    defines; one unreadable rule when its iteration cannot be read."""

    def unreadable(why):
        return [Rule(kind_of(comp.elt.func), package, {},
                     why=f"a comprehension over {why}")]

    if len(comp.generators) != 1 or comp.generators[0].is_async:
        return unreadable("more than one `for`")
    gen = comp.generators[0]
    items = _eval(gen.iter, env, package_files)
    if not isinstance(items, list):
        return unreadable(items.why if isinstance(items, Unknown) else
                          "a value that is not a list")
    if isinstance(gen.target, ast.Name):
        names = [gen.target.id]
    elif (isinstance(gen.target, ast.Tuple) and
          all(isinstance(e, ast.Name) for e in gen.target.elts)):
        names = [e.id for e in gen.target.elts]
    else:
        return unreadable("a target the lint cannot bind")
    rules = []
    for item in items:
        if len(names) == 1:
            values = [item]
        elif isinstance(item, list) and len(item) == len(names):
            values = item
        else:
            return unreadable("items that do not unpack")
        scope = {**env, **dict(zip(names, values))}
        keep = True
        for condition in gen.ifs:
            result = _eval(condition, scope, package_files)
            if isinstance(result, (Unknown, Select)):
                return unreadable("a condition the lint cannot read")
            keep = keep and bool(result)
        if keep:
            rules.append(rule(comp.elt, scope))
    return rules


class BuildGraph:
    """Every rule of the tree's BUILD files, for the lane check."""

    def __init__(self, files, read):
        builds = [p for p in files
                  if os.path.basename(p) in ("BUILD", "BUILD.bazel")]
        self.packages = {os.path.dirname(p) for p in builds}
        by_package = {}
        for path in files:
            package = self.package_of(path)
            if package is not None:
                by_package.setdefault(package, []).append(
                    path[len(package) + 1:] if package else path)
        self.rules = []
        # Packages whose BUILD file does not parse: any file in one may be
        # listed by a rule the lint cannot see.
        self.unparsed = set()
        for path in builds:
            package = os.path.dirname(path)
            rules = _rules_of_build(path, read(path),
                                    by_package.get(package, []))
            if rules is None:
                self.unparsed.add(package)
            else:
                self.rules.extend(rules)
        # {path: [rule]} of the rules naming each file, and {package:
        # [(rule, why)]} of the rules whose files cannot be read.
        self.listing, self.unreadable = {}, {}
        for rule in self.rules:
            paths, why = rule.listed()
            if paths is None:
                if rule.kind not in INERT_KINDS:
                    self.unreadable.setdefault(rule.package, []).append(
                        (rule, why))
                continue
            for path in paths:
                self.listing.setdefault(path, []).append(rule)
        self.dependents = {}
        # Rules whose dependencies cannot be read: any library's test may be
        # one of them.
        self.unread_deps = []
        for rule in self.rules:
            labels, why = rule.deps()
            if labels is None:
                if rule.kind not in INERT_KINDS:
                    self.unread_deps.append((rule, why))
                continue
            for label in labels:
                self.dependents.setdefault(label, []).append(rule)

    def package_of(self, path):
        """The package a file belongs to: its nearest directory holding a
        BUILD file, or None."""
        directory = os.path.dirname(path)
        while True:
            if directory in self.packages:
                return directory
            if not directory:
                return None
            directory = os.path.dirname(directory)

    def reach(self, path):
        """What runs `path`: ({(label, lane)} of test rules that list it or
        depend on a library that does, [why the lint cannot verify],
        [why the lint cannot follow])."""
        tests, unknown, unverified = set(), [], []
        package = self.package_of(path)
        if package in self.unparsed:
            unknown.append(f"{package}'s BUILD file does not parse")
        libraries = []
        # A rule of its package whose files cannot be read may list it.
        for rule, why in self.unreadable.get(package, ()):
            if rule.is_test or rule.kind not in (LIBRARY_KINDS |
                                                 NOT_TEST_KINDS):
                unknown.append(f"{rule.label} may run it: {why}")
            elif rule.kind in LIBRARY_KINDS:
                unverified.append(f"{rule.label} may list it: {why}")
        for rule in self.listing.get(path, ()):
            self._classify(rule, tests, unknown, unverified, libraries)
        seen = set()
        while libraries:
            library = libraries.pop()
            if library.label in seen:
                continue
            seen.add(library.label)
            if self.unread_deps:
                rule, why = self.unread_deps[0]
                unverified.append(
                    f"{rule.label}'s deps cannot be read ({why}), so a test "
                    f"may reach {library.label} through it")
            for rule in self.dependents.get(library.label, ()):
                self._classify(rule, tests, unknown, unverified, libraries,
                               via=library.label)
        return tests, unknown, unverified

    @staticmethod
    def _classify(rule, tests, unknown, unverified, libraries, via=None):
        through = f" through {via}" if via else ""
        if rule.is_test:
            tests.add((rule.label, rule.lane()))
        elif rule.kind in LIBRARY_KINDS:
            libraries.append(rule)
        elif rule.kind in INERT_KINDS:
            pass
        elif rule.kind in NOT_TEST_KINDS:
            unverified.append(f"{rule.label}, a {rule.kind}, builds it"
                              f"{through}, and the lint does not follow it to "
                              f"a test")
        else:
            unknown.append(f"{rule.label}{through} is a {rule.kind}, which "
                           f"the lint cannot tell is a test")

    def owners(self, path):
        """{(label, lane)} of the test rules whose own source `path` is."""
        return {(rule.label, rule.lane()) for rule in self.rules
                if rule.is_test and path in rule.own()}


def test_rule_lanes(files, read):
    """{path: {(label, lane), ...}} for every Bazel test rule's own source
    (Rule.own)."""
    owned = {}
    for rule in BuildGraph(files, read).rules:
        if rule.is_test:
            for path in rule.own():
                owned.setdefault(path, set()).add((rule.label, rule.lane()))
    return owned


def _is_gradle_test(path, files):
    """True when `path` is under a src/test directory beside a tracked
    build.gradle."""
    directory = os.path.dirname(path)
    while directory:
        if (f"{directory}/build.gradle" in files and
                path.startswith(f"{directory}/src/test/")):
            return True
        directory = os.path.dirname(directory)
    return False


def check_lane(path, lane, graph, files, read):
    """([failure], [unverified]) for a test file's claimed lane."""
    tests, unknown, unverified = graph.reach(path)
    owners = graph.owners(path)
    listed = ", ".join(sorted(f"{label} ({rule_lane})"
                              for label, rule_lane in tests))
    if lane == "gradle":
        if not _is_gradle_test(path, files):
            return [f"says gradle, but it is not a GradleRIO test (no "
                    f"build.gradle above a src/test directory holding it)"], []
        if tests or unknown:
            return [f"says gradle, but Bazel may run it: "
                    f"{'; '.join(sorted(unknown) + ([listed] if listed else []))}"], []
        return [], []
    if lane == "script":
        if owners:
            return [f"says script, but "
                    f"{', '.join(sorted(label for label, _ in owners))} runs "
                    f"it; name that test's lane"], []
        if not any(path in read(f) for f in files
                   if f.startswith(WORKFLOWS) and f.endswith((".yaml",
                                                                ".yml"))):
            return [f"says script, but no workflow runs it (no file under "
                    f"{WORKFLOWS} names it)"], []
        notes = sorted(set(unknown + unverified))
        if tests:
            notes.append(f"Bazel tests import it, and may run its hits: "
                         f"{listed}")
        return [], notes
    if unknown:
        return [f"says {lane}, but the lint cannot verify it: "
                f"{'; '.join(sorted(unknown))}. List it literally in its test "
                f"rule's srcs"], []
    if not tests and not unverified:
        return [f"says {lane}, but no Bazel rule runs it: list it literally in "
                f"its test rule's srcs (main), or in a library its tests "
                f"depend on; a test outside Bazel names its build "
                f"({', '.join(OUTSIDE_BAZEL)})"], []
    # The claim is the cheapest lane that runs the file: a real-clock hit
    # is judged by the fastest test that compiles or imports it.
    rank = {name: i for i, name in enumerate(LANES)}
    lanes = {rule_lane for _, rule_lane in tests}
    cheapest = (None if "unknown" in lanes or not lanes else
                min(lanes, key=rank.get))
    wrong = sorted(f"{label} ({rule_lane})" for label, rule_lane in tests
                   if cheapest is None and rule_lane == "unknown" or
                   cheapest is not None and cheapest != lane and
                   rank[rule_lane] <= rank[cheapest])
    if wrong:
        return [f"says {lane}, but its test is in another lane: "
                f"{', '.join(wrong)} (docs/TESTING.md §9: a target's lane is "
                f"its tag). Tag the target or correct the reason."], []
    return [], sorted(set(unverified))
