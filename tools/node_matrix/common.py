"""Shared matrix schema, constants, file/path helpers, and Python AST utilities.

Leaf module of `tools/node_matrix` (standard library only): defines the
docs/TESTING.md §7 role/case tables, `MatrixError`, repository-root and
sibling-file helpers, and shared Python/Starlark AST helpers used across
`py_analysis`, `discovery`, and `matrix`.
"""

import ast
import os
import re

# Roots that hold node packages but no robot; every in-tree robot's root
# (check_layers.robot_roots) is checked besides them.
NON_ROBOT_ROOTS = ("examples", "frc", "tools/scaffold_testdata")

# Case number -> name, per role. The observer's stale-input case takes the
# number of the actuator's stale case.
CASES = {
    "actuator": {
        1: "DrivesAtALiveLane",
        2: "DisabledRobotGoesNeutral",
        3: "StaleLaneGoesNeutral",
        4: "ReleasedLaneGoesNeutral",
        5: "NeverSentGoesNeutral",
        6: "DriverStationLossGoesNeutral",
        7: "DisconnectedFeedbackGoesNeutral",
        8: "NonFiniteDemandGoesNeutral",
        9: "BadParameterFailsConstruction",
        10: "OtherModesLaneIsIgnored",
        11: "EarlierGenerationTargetIsIgnored",
        12: "UpdateDoesNotAllocate",
    },
    "producer": {
        1: "SendsAtALiveInput",
        2: "DisabledRobotReleasesItsLanes",
        6: "DriverStationLossReleasesItsLanes",
        9: "BadParameterFailsConstruction",
        11: "NewGenerationDisarms",
        12: "UpdateDoesNotAllocate",
    },
    "observer": {
        1: "PublishesFromALiveInput",
        3: "StaleInputClearsValidity",
        9: "BadParameterFailsConstruction",
        12: "UpdateDoesNotAllocate",
    },
    "hosted": {},
}
# Not a role: a package of testonly nodes only (is_fixture), skipped.
FIXTURE = "fixture"
PYTHON_EXEMPT = {12: "a Python tick allocates in the interpreter"}
CELL = {"present": "ok", "may skip": "ok?", "n/a": "na", "parity": "pa",
        "missing": "MISSING"}

# Cases whose test may rest on a skip decided at run time: a build that
# cannot count allocations (a sanitizer's) skips case 12, which guards
# REQ-RT-06 (P1). Every other case guards a SAFE, CONTRACT or P0 row, which
# tools/trace.py refuses to rest only on cases that may skip.
MAY_SKIP = {12}

REPOSITORY_MARKERS = ("MODULE.bazel", "REPO.bazel", "WORKSPACE",
                      "WORKSPACE.bazel")

FUNCTION = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)
# unittest's skip decorators, TestCase.skipTest and SkipTest exception, plus
# pytest's skip marks and pytest.skip.
SKIPS = {"skip", "skipIf", "skipUnless", "skipif", "skipTest", "SkipTest"}


class MatrixError(Exception):
    """A test file's matrix comments cannot be honoured."""


def snake(name):
    """DrivesAtALiveLane -> drives_at_a_live_lane."""
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def language(path):
    return "py" if path.endswith(".py") else "cpp"


def reason(text):
    """The reason a directive gives after its operands, or ''."""
    return text.strip().lstrip("(-:–—").rstrip(")").strip()


def read(path):
    with open(path, encoding="utf-8-sig") as f:
        return f.read()


def beside(path):
    """A reader of the files in `path`'s directory: their text, or None."""
    def read_beside(name):
        full = os.path.join(os.path.dirname(path), name)
        return read(full) if os.path.isfile(full) else None
    return read_beside


def is_test(name):
    return name.endswith(("_test.cc", "_test.py"))


def _repository_root(workspace, path):
    """The root of the Bazel repository `path` is in: the nearest directory
    up to `workspace` holding a MODULE.bazel (or REPO.bazel, WORKSPACE)."""
    directory = os.path.dirname(path)
    while (os.path.commonpath([workspace, directory]) == workspace and
           directory != workspace):
        if any(os.path.isfile(os.path.join(directory, marker))
               for marker in REPOSITORY_MARKERS):
            return directory
        directory = os.path.dirname(directory)
    return workspace


def _is_skip_node(node):
    """True for a skip helper/exception call or a bare `raise SkipTest`."""
    if isinstance(node, ast.Call) and callee(node) in SKIPS:
        return True
    if isinstance(node, ast.Raise) and node.exc is not None:
        return callee(node.exc) == "SkipTest"
    return False


def callee(node):
    """The name a call or decorator calls (`unittest.skip(...)` -> skip)."""
    node = node.func if isinstance(node, ast.Call) else node
    return getattr(node, "attr", getattr(node, "id", None))


def own_nodes(scope):
    """The nodes of a function's or module's body outside any function or
    class defined in it."""
    pending = list(ast.iter_child_nodes(scope))
    while pending:
        node = pending.pop()
        yield node
        if not isinstance(node, (*FUNCTION, ast.ClassDef)):
            pending.extend(ast.iter_child_nodes(node))
