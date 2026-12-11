"""Bazel BUILD AST evaluator, target reachability graph, and lane verification.

Evaluates BUILD/BUILD.bazel literals, `glob()`, `select()`, dict methods, and
comprehensions fail-closed into `Rule` and `BuildGraph`, and verifies allowlist
lane claims (`fast`, `heavy`, `integration`, `e2e`, `perf`, `soak`, `gradle`,
`script`) against every test rule that compiles or imports a file.
"""

import os

from .. import build_ast_eval as _build_ast_eval
from ..trace_lib.build_ast import rule_lane as _rule_lane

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


Unknown = _build_ast_eval.Unknown
Select = _build_ast_eval.Select


class Rule(_build_ast_eval.BuildRule):
    """One rule a BUILD file instantiates, its attributes evaluated."""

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
            resolved = _label_path(main, self.package)
            return {resolved} if resolved else set()
        if isinstance(srcs, set) and f"{name}.py" in srcs:
            resolved = _label_path(f"{name}.py", self.package)
            return {resolved} if resolved else set()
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
    return _build_ast_eval.normalize_dep_label(
        package, value, keep_external=False, include_leading_slashes=True)


def _label_path(value, package):
    """The workspace path a file in a rule's attribute names, None for
    another repository's."""
    return _build_ast_eval.normalize_src_path(package, value)


def _rules_of_build(path, text, package_files):
    return _build_ast_eval.parse_build_rules(
        path, text, package_files=package_files, rule_cls=Rule)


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
