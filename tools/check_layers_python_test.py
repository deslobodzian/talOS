"""Unit tests for tools/check_layers.py robot Python API boundary checks."""

import io
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from tools.layers import cpp_scan, mujoco, python_scan

# The talos package as talOS/python/talos writes it: the C ABI binding
# imported into public modules, and a C ABI header.
TALOS_PY = {
    "talOS/python/talos/__init__.py":
        'from talos import _abi\n'
        'from talos._abi import TalosError, lib\n'
        'from talos._messages import Message, message_type\n'
        '__all__ = ["Motor", "TalosError", "Message"]\n'
        'class Motor:\n    def __init__(self):\n        self._handle = 0\n',
    "talOS/python/talos/_abi.py": 'lib = None\n',
    "talOS/python/talos/_messages.py": 'class Message:\n    pass\n',
    "talOS/python/talos/devices.py":
        'from talos import _abi\nfrom talos._abi import TalosError, lib\n'
        'class Motor:\n    pass\nclass _OnNode:\n    pass\n',
    "talOS/python/talos/testing.py":
        'from talos._abi import lib\nclass Sim:\n    pass\n',
    "talOS/node_api/node_api.h":
        'int64_t talos_node_publish(TalosNode* node, const char* topic);\n',
}


def run_python(robot_files):
    files = {**TALOS_PY, **robot_files}
    out = io.StringIO()
    failures = python_scan.run_python_checks(
        sorted(files), files.__getitem__, out=out)
    return failures, out.getvalue()


def python_findings(source, path="bench/arm/arm.py"):
    """The VIOLATION lines run_python prints for one robot file."""
    _, out = run_python({path: source})
    return [line for line in out.splitlines()
            if line.startswith(f"VIOLATION {path}:")]


class CheckRobotPythonTest(unittest.TestCase):
    # REQ-CONTRACT-15: robot Python, its tests
    # included, reaches talOS only through the public talos API: no private
    # module or name (a leading underscore), no module's copy of the C ABI
    # binding (`lib`), no C ABI entry point and no direct load of its
    # library, however the import is spelled.
    def test_a_reach_past_the_public_talos_api_is_refused(self):
        for name, source, said in (
                ("import", "import talos._abi\n", "`talos._abi` is private"),
                ("import as", "import talos._abi as a\n", "`talos._abi`"),
                ("from module", "from talos._abi import lib\n",
                 "`talos._abi`"),
                ("from package", "from talos import _abi\n", "`talos._abi`"),
                ("from package as", "from talos import _messages as m\n",
                 "`talos._messages`"),
                ("attribute", "import talos\ntalos._abi.lib\n",
                 "`talos._abi`"),
                ("alias attribute", "import talos as t\nt._abi\n",
                 "`talos._abi`"),
                ("binding in talos", "import talos\nx = talos.lib\n",
                 "`talos.lib` is talos._abi's C ABI binding"),
                ("binding imported", "from talos import lib\n",
                 "`talos.lib` is talos._abi's C ABI binding"),
                ("binding in a submodule",
                 "import talos.devices\ntalos.devices.lib\n",
                 "`talos.devices.lib`"),
                ("submodule alias", "from talos import devices as d\n"
                 "d._OnNode\n", "`talos.devices._OnNode`"),
                ("underscore on a public class",
                 "import talos\ntalos.Motor._handle\n", "`_handle`"),
                ("star from a module without __all__",
                 "from talos.devices import *\n", "import *` brings in"),
                ("getattr literal", 'import talos\ngetattr(talos, "_abi")\n',
                 "`talos._abi`"),
                ("getattr computed", "import talos\ngetattr(talos, n)\n",
                 "computed name cannot be checked"),
                ("vars", "import talos\nvars(talos)\n", "vars() of a talos"),
                ("import_module",
                 'import importlib\nimportlib.import_module("talos._abi")\n',
                 "names a private talos module"),
                ("__import__", '__import__("talos.devices._x")\n',
                 "names a private talos module"),
                ("sys.modules", 'import sys\nsys.modules["talos._abi"]\n',
                 "names a private talos module"),
                ("library load",
                 'import ctypes\nctypes.CDLL("libtalos_node.so")\n',
                 "names libtalos_node"),
                ("vendored binding", "lib.talos_node_publish(None, b'x')\n",
                 "C ABI entry point `talos_node_publish`"),
                ("a test file", "from talos._abi import lib\n",
                 "`talos._abi`"),
                ("syntax error", "import talos\ndef (\n",
                 "does not parse as Python")):
            with self.subTest(name):
                path = ("bench/arm/node_test.py" if name == "a test file"
                        else "bench/arm/arm.py")
                failures, out = run_python({path: source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)
                self.assertIn(path, out)
        failures, out = run_python({"examples/arm/talos/__init__.py": ""})
        self.assertEqual(failures, 1, out)
        self.assertIn("a robot module named `talos` shadows", out)

    # REQ-CONTRACT-15: a reach into talos' state through an object rather
    # than a talos module name: a function's globals, a frame, a module's
    # or instance's __dict__, inspect's module and member lookups,
    # sys.modules with a computed key, a private field of an object the
    # file did not make itself, and a relative import resolved in talos.
    def test_a_reach_through_a_talos_object_is_refused(self):
        node = ("import talos\nclass A(talos.Node):\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        for name, source, said in (
                ("method globals",
                 node.format('lib = self.publish.__globals__["lib"]'),
                 "`__globals__`"),
                ("stored talos object's private field",
                 node.format("self.m._handle"),
                 "`_handle` of an object this file did not make"),
                ("getattr on a stored talos object",
                 node.format('getattr(self.m, "_handle")'),
                 "`_handle` of an object this file did not make"),
                ("a parameter's private field",
                 "def update(node):\n    node._handle\n",
                 "`_handle` of an object this file did not make"),
                ("inspect.getmodule",
                 "import inspect\nimport talos\n"
                 "inspect.getmodule(talos.Node).lib\n",
                 "inspect.getmodule"),
                ("inspect imported by name",
                 "from inspect import getmembers\n", "inspect.getmembers"),
                ("relative import_module",
                 'import importlib\nimportlib.import_module("._abi", '
                 '"talos")\n', "`talos._abi`"),
                ("relative import_module, package keyword",
                 'from importlib import import_module\n'
                 'import_module("._abi", package="talos.devices")\n',
                 "`talos.devices._abi`"),
                ("relative import_module, computed package",
                 'import importlib\nimportlib.import_module(".x", p)\n',
                 "cannot be checked"),
                ("__import__ fromlist",
                 '__import__("talos", fromlist=["_abi"])\n', "`talos._abi`"),
                ("module __dict__", "import talos\nx = talos.__dict__\n",
                 "`__dict__`"),
                ("vars of an object", "def f(x):\n    vars(x)\n", "vars()"),
                ("frame globals", "import sys\n"
                 "sys._getframe(0).f_globals\n", "`f_globals`"),
                ("sys.modules with a computed key",
                 "import sys\nimport talos\n"
                 "sys.modules[talos.Node.__module__]\n", "sys.modules")):
            with self.subTest(name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-CONTRACT-15: the reach through an object one step further: a
    # literal getattr of a state attribute, __getattribute__ and
    # __getstate__, gc's object walks, a talos subclass's inherited private
    # field, a same-file factory's talos object and a star import of
    # importlib, each refused at its own line.
    def test_a_reach_through_reflection_is_refused_at_its_line(self):
        node = ("import talos\nclass A:\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        for name, source, line, said in (
                ("literal getattr of __globals__",
                 "import talos\n"
                 'lib = getattr(talos.Node.publish, "__globals__")["lib"]\n',
                 2, "`__globals__`"),
                ("literal getattr of __globals__ on a stored object",
                 node.format('getattr(self.m.publish, "__globals__")'), 6,
                 "`__globals__`"),
                ("__getattribute__",
                 node.format('self.m.__getattribute__("_handle")'), 6,
                 "`__getattribute__`"),
                ("__getstate__",
                 node.format('self.m.__getstate__()["_handle"]'), 6,
                 "`__getstate__`"),
                ("a talos subclass's inherited private field",
                 "import talos\nclass M(talos.Motor):\n"
                 "    def raw(self):\n        return self._handle\n", 4,
                 "`_handle`"),
                ("a same-file factory's object",
                 "import talos\ndef mk():\n"
                 "    return talos.Motor(None, 'x')\n"
                 "m = mk()\nm._handle\n", 5,
                 "`_handle` of an object this file did not make"),
                ("star import of importlib",
                 "from importlib import *\n"
                 'import_module("._abi", "talos")\n', 1, "import *")):
            with self.subTest(name):
                findings = python_findings(source)
                at = [f for f in findings
                      if f.startswith(f"VIOLATION bench/arm/arm.py:{line}: ")]
                self.assertTrue(any(said in f for f in at), findings)
                self.assertTrue(all("(AGENTS.md / REQ-CONTRACT-15)" in f
                                    for f in findings), findings)

    # REQ-CONTRACT-15: what the scan cannot follow is refused, not passed:
    # the reflective builtins and modules as values or under another name,
    # computed names on an object it cannot prove is the file's own, run-
    # time code, the module tables, and talos objects passed through a
    # lambda, comprehension, decorator, walrus, match, container or format
    # string.
    def test_a_construct_the_scan_cannot_follow_is_refused(self):
        node = ("import talos\nclass A:\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        motor = 'talos.Motor(None, "x")'
        sub = ("import talos\nclass M(talos.Motor):\n"
               "    def update(self):\n        {}\n")
        for name, source, said in (
                ("operator.attrgetter", "import operator\nimport talos\n"
                 f'operator.attrgetter("_handle")({motor})\n', "attrgetter"),
                ("type(obj).__dict__",
                 f"import talos\ntype({motor}).__dict__\n", "`__dict__`"),
                ("object.__getattribute__", "import talos\n"
                 'object.__getattribute__(talos.Node.publish, "__globals__")'
                 "\n", "`__getattribute__`"),
                ("concatenated name",
                 f'import talos\ngetattr({motor}, "_han" + "dle")\n',
                 "computed name"),
                ("getattr of a getattr", node.format(
                    'getattr(getattr(self, "m"), "_handle")'), "`_handle`"),
                ("eval", "eval(source)\n", "`eval`"),
                ("exec", "exec(source)\n", "`exec`"),
                ("compile", 'compile(source, "x", "exec")\n', "`compile`"),
                ("globals()", 'globals()["talos"]._abi\n', "`globals`"),
                ("locals()", "locals()\n", "`locals`"),
                ("vars()", "vars()\n", "`vars`"),
                ("__builtins__", '__builtins__.getattr\n', "`__builtins__`"),
                ("builtins", "import builtins\n", "`builtins`"),
                ("importlib.util",
                 "import importlib.util\n", "`importlib.util`"),
                ("sys.modules of talos",
                 'import sys\nsys.modules["talos"].lib\n', "talos module"),
                ("import_module of talos", "import importlib\n"
                 'importlib.import_module("talos").lib\n', "talos module"),
                ("__import__ of talos", '__import__("talos").lib\n',
                 "talos module"),
                ("import_module of a computed name",
                 "import importlib\nimportlib.import_module(name)\n",
                 "computed"),
                ("ctypes", "import ctypes\n"
                 "ctypes.CDLL('/usr/lib/libSystem.B.dylib')\n", "`ctypes`"),
                ("ctypes by name", "from ctypes import cast\n", "`ctypes`"),
                ("ctypes at run time", 'import importlib\n'
                 'importlib.import_module("ctypes")\n', "`ctypes`"),
                ("a C ABI name in a string",
                 'symbol = "talos_node_publish"\n', "talos_node_publish"),
                ("a C ABI name in bytes",
                 "symbol = b'talos_node_publish'\n", "talos_node_publish"),
                ("a talos object given a robot class",
                 f"import talos\nm = {motor}\nm.__class__ = object\n",
                 "`__class__`"),
                ("a talos class patched",
                 "import talos\ntalos.Motor.leak = len\n",
                 "assigns `leak` on a talos module or class"),
                ("a class attribute holding a talos object",
                 f"import talos\nclass Holder:\n    m = {motor}\n"
                 "Holder.m._handle\n", "`_handle`"),
                ("an own object's attribute holding a talos object",
                 "import talos\nclass Box:\n    pass\n"
                 f"class A:\n    def __init__(self):\n"
                 f"        self._box = Box()\n"
                 f"        self._box.m = {motor}\n"
                 "    def f(self):\n        return self._box.m._handle\n",
                 "`_handle`"),
                ("a generator",
                 f"import talos\ndef gen():\n    yield {motor}\n"
                 "for m in gen():\n    m._handle\n", "`_handle`"),
                ("an exception", "try:\n    pass\nexcept Exception as e:\n"
                 "    e._handle\n", "`_handle`"),
                ("try import", "try:\n    import talos as t\n"
                 "except ImportError:\n    t = None\nt._abi\n",
                 "`talos._abi`"),
                ("lambda", f"import talos\n(lambda: {motor})()._handle\n",
                 "`_handle`"),
                ("comprehension",
                 f"import talos\n[m._handle for m in [{motor}]]\n",
                 "`_handle`"),
                ("decorator", "import talos\ndef wrap(fn):\n"
                 f"    return {motor}\n@wrap\ndef f():\n    pass\nf._handle\n",
                 "`_handle`"),
                ("walrus", f"import talos\nif (m := {motor}):\n"
                 "    m._handle\n", "`_handle`"),
                ("match capture", f"import talos\nmatch {motor}:\n"
                 "    case m:\n        m._handle\n", "`_handle`"),
                ("container", f"import talos\nbox = []\nbox.append({motor})\n"
                 "box[0]._handle\n", "`_handle`"),
                ("format string",
                 f'import talos\n"{{0._handle}}".format({motor})\n',
                 "format field"),
                ("a talos subclass's super()",
                 sub.format("super()._handle"), "`_handle`"),
                ("a talos subclass's type(self)",
                 sub.format("type(self)._handle"), "`_handle`"),
                ("a talos subclass writing a talos private field",
                 sub.format("self._handle = 0"), "`_handle`"),
                ("a talos subclass's computed getattr",
                 sub.format("getattr(self, name)"), "computed name")):
            with self.subTest(name):
                findings = python_findings(source)
                self.assertTrue(any(said in f for f in findings), findings)

    # REQ-CONTRACT-15: the public API passes, as do the robot's own private
    # names, its own relative imports and talOS' own files.
    def test_the_public_talos_api_passes(self):
        failures, out = run_python({
            "bench/arm/arm.py":
                "import talos\nimport talos.devices as devices\n"
                "from talos import *\nfrom talos import Motor, devices\n"
                "from talos.testing import Sim\nfrom . import _helper\n"
                "from talos import message_type\n"
                "class Arm:\n"
                "    def __init__(self, node):\n"
                "        self._abi = talos.Motor(node, 'm')\n"
                "        self._abi.lib = devices.Motor\n"
                "        getattr(self, '_abi')\n"
                "        talos.TalosError, talos.Message\n"
                "        self._state = Local()\n"
                "        self._state._phase, Local._count, type(self)\n"
                "class Local:\n    _count = 0\n"
                "    def __init__(self):\n        self._phase = 0\n"
                "    def step(self):\n        return self._phase\n"
                "class Child(Local):\n"
                "    def step(self):\n"
                "        return Local.step(self) + self._phase\n"
                "Local().step(), Child()._phase\n"
                "import importlib, sys\n"
                "sys.modules['numpy'], importlib.import_module('numpy')\n"
                "importlib.import_module('._x', 'arm')\n"
                "class Turns(talos.Motor):\n"
                "    def __init__(self, node):\n"
                "        super().__init__(node, 'm')\n"
                "        self._turns = 0\n"
                "    def update(self):\n"
                "        self._turns += 1\n"
                "        return self._turns\n"
                "import gc\ngc.disable()\ngc.collect()\n"
                "def fields(sim, Status):\n"
                "    mtype = talos.message_type(Status)\n"
                "    cur = sim.latest(Status, '/hw/status')\n"
                "    return {f: getattr(cur, f) for f in mtype.fields}\n",
            "talOS/python/other.py": "from talos._abi import lib\n"})
        self.assertEqual(failures, 0, out)
        self.assertIn("Python talos API check passed (1 robot Python", out)

    # REQ-CONTRACT-15: a private attribute that is not a talos private name on
    # a non-talos-module object (`other._x`) and a computed getattr iterating a
    # literal tuple of public names pass, while the talos-private, reflection,
    # and dynamic-name refusals beside them still fail.
    def test_non_talos_private_attr_and_literal_tuple_getattr_pass_while_refusals_hold(self):
        allowed = (
            ("parameter non-talos private attr",
             "def equal(self_val, other):\n    return self_val == other._x\n"),
            ("eq method comparing other._x",
             "class Point:\n"
             "    def __init__(self, x):\n        self._x = x\n"
             "    def __eq__(self, other):\n        return self._x == other._x\n"),
            ("from-imported non-talos object under star talos",
             "from talos import *\nfrom helper import other\nother._x\n"),
            ("relative-imported non-talos object under star talos",
             "from talos import *\nfrom . import other\nother._x\n"),
            ("for-loop literal tuple getattr on parameter",
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in ('x', 'y')]\n"),
            ("for-statement literal tuple getattr on parameter",
             "def read(obj):\n"
             "    out = []\n"
             "    for k in ('position', 'velocity'):\n"
             "        out.append(getattr(obj, k))\n"
             "    return out\n"),
            ("constant literal tuple getattr",
             "FIELDS = ('position', 'velocity')\n"
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in FIELDS]\n"),
            ("separate function reusing loop variable name",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n        getattr(obj, k)\n"
             "def other_fn(d):\n"
             "    for k in d:\n        pass\n"),
            ("literal tuple getattr on talos module (public names)",
             "import talos\n"
             "for k in ('Motor', 'Message'):\n"
             "    getattr(talos, k)\n"),
        )
        for name, source in allowed:
            with self.subTest(allowed=name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertEqual(failures, 0, out)

        refused = (
            ("parameter talos private attr still fails",
             "def update(node):\n    node._handle\n", "`_handle`"),
            ("talos module private _x still fails",
             "import talos\ntalos._x\n", "`talos._x`"),
            ("talos class private _x still fails",
             "import talos\ntalos.Motor._x\n", "`_x`"),
            ("literal tuple containing talos private attr fails",
             "def read(obj):\n"
             "    for k in ('position', '_handle'):\n"
             "        getattr(obj, k)\n", "`_handle`"),
            ("literal tuple containing state attr fails",
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in ('position', '__globals__')]\n",
             "`__globals__`"),
            ("literal tuple setattr __class__ fails",
             "def mutate(obj):\n"
             "    for k in ('__class__',):\n"
             "        setattr(obj, k, object)\n", "`__class__`"),
            ("literal tuple on talos containing _abi fails",
             "import talos\nfor k in ('Motor', '_abi'):\n"
             "    getattr(talos, k)\n", "`talos._abi`"),
            ("literal tuple on talos containing lib fails",
             "import talos\nfor k in ('Motor', 'lib'):\n"
             "    getattr(talos, k)\n", "`talos.lib`"),
            ("literal tuple setattr on talos fails",
             "import talos\nfor k in ('Motor',):\n"
             "    setattr(talos, k, 1)\n", "talos"),
            ("tuple with dynamic element fails",
             "def read(obj, x):\n"
             "    for k in ('a', x):\n        getattr(obj, k)\n",
             "computed name"),
            ("reassigned tuple constant fails",
             "FIELDS = ('a', 'b')\nFIELDS = get_names()\n"
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in FIELDS]\n",
             "computed name"),
            ("reassigned loop var via walrus fails",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n        pass\n"
             "    [0 for _ in [1] if (k := '_handle')]\n"
             "    getattr(obj, k)\n", "computed name"),
            ("nonlocal loop var mutation fails",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n"
             "        def inner():\n            nonlocal k\n            k = '_handle'\n"
             "        inner()\n"
             "        getattr(obj, k)\n", "computed name"),
            ("parameter shadowing loop var fails",
             "def read(obj, k):\n"
             "    for k in ():\n        pass\n"
             "    getattr(obj, k)\n", "computed name"),
            ("mutable list instead of literal tuple fails",
             "FIELDS = ['a', 'b']\n"
             "def read(obj):\n"
             "    for k in FIELDS:\n        getattr(obj, k)\n",
             "computed name"),
        )
        for name, source, said in refused:
            with self.subTest(refused=name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-SAFE-42, REQ-SAFE-41 (AGENTS.md#hard-boundaries)
    def test_robot_python_refuses_allow_untargeted_outputs_and_target_envelope(
            self):
        refused = (
            ("talos.allow_untargeted_outputs call",
             "bench/arm/arm.py",
             "import talos\n"
             "def build(node):\n"
             "    talos.allow_untargeted_outputs(node)\n",
             "talos.Target"),
            ("aliased talos.allow_untargeted_outputs call",
             "examples/arm/arm.py",
             "import talos as t\n"
             "t.allow_untargeted_outputs(node)\n",
             "allow_untargeted_outputs"),
            ("from talos import allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos import allow_untargeted_outputs\n",
             "talos.Target"),
            ("from talos import allow_untargeted_outputs as alias",
             "tools/scaffold_testdata/position_py/position_py.py",
             "from talos import allow_untargeted_outputs as auo\n"
             "auo(node)\n",
             "talos.Target"),
            ("from talos.devices import allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos.devices import allow_untargeted_outputs\n",
             "talos.Target"),
            ("star import calling allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos import *\n"
             "allow_untargeted_outputs(node)\n",
             "talos.Target"),
            ("getattr allow_untargeted_outputs on talos",
             "bench/arm/arm.py",
             "import talos\n"
             'getattr(talos, "allow_untargeted_outputs")(node)\n',
             "talos.Target"),
            ("attrgetter allow_untargeted_outputs on talos",
             "bench/arm/arm.py",
             "import operator\nimport talos\n"
             'operator.attrgetter("allow_untargeted_outputs")(talos)(node)\n',
             "talos.Target"),
            ("TargetEnvelope name",
             "bench/arm/arm.py",
             "env = TargetEnvelope()\n",
             "talos.TargetLane"),
            ("TargetEnvelope attribute",
             "main_processor/arm/arm.py",
             "import talos\nx = talos.TargetEnvelope\n",
             "talos.Target"),
            ("from import TargetEnvelope",
             "bench/arm/arm.py",
             "from helper import TargetEnvelope\n",
             "TargetEnvelope"),
            ("getattr TargetEnvelope",
             "bench/arm/arm.py",
             'def f(obj):\n    return getattr(obj, "TargetEnvelope")\n',
             "talos.TargetLane"),
            ("_target_envelope name",
             "bench/arm/arm.py",
             "_target_envelope(node)\n",
             "talos.TargetLane"),
            ("_target_envelope attribute",
             "bench/arm/arm.py",
             "def f(obj):\n    return obj._target_envelope\n",
             "_target_envelope"),
            ("talos._target_envelope attribute",
             "bench/arm/arm.py",
             "import talos\nx = talos._target_envelope\n",
             "talos.TargetLane"),
            ("from import _target_envelope",
             "bench/arm/arm.py",
             "from helper import _target_envelope\n",
             "_target_envelope"),
            ("getattr _target_envelope",
             "bench/arm/arm.py",
             'def f(obj):\n    return getattr(obj, "_target_envelope")\n',
             "_target_envelope"),
        )
        for name, path, source, said in refused:
            with self.subTest(refused=name):
                failures, out = run_python({path: source})
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(f"VIOLATION {path}:", out)
                self.assertIn(said, out)

        # Comments, docstrings, and normal Target / TargetLane usage pass.
        clean = (
            '"""Robot arm using talos.Target (never TargetEnvelope)."""\n'
            "import talos\n"
            "# talos.allow_untargeted_outputs(node)\n"
            "# TargetEnvelope / _target_envelope\n"
            "class Arm:\n"
            "    def __init__(self, node):\n"
            "        self.target = talos.Target(node, object)\n"
            "        self.lane = talos.TargetLane(\n"
            '            node, object, "arm", "auto")\n'
        )
        failures, out = run_python({"bench/arm/arm.py": clean})
        self.assertEqual(failures, 0, out)

        # Test files and testdata fixtures may call allow_untargeted_outputs
        # and reference TargetEnvelope / _target_envelope, while private API
        # rules (e.g. `from talos._abi import lib`) still hold.
        test_code = (
            "import talos\n"
            "from talos import allow_untargeted_outputs\n"
            "def setup(node, obj):\n"
            "    talos.allow_untargeted_outputs(node)\n"
            "    allow_untargeted_outputs(node)\n"
            "    return (TargetEnvelope, obj._target_envelope)\n"
        )
        for path in (
                "bench/arm/node_test.py",
                "bench/arm/test_arm.py",
                "bench/arm/arm_test_support.py",
                "bench/arm/testdata/fixture.py",
                "testdata/fixture.py",
        ):
            with self.subTest(allowed_test=path):
                failures, out = run_python({path: test_code})
                self.assertEqual(failures, 0, f"{path}: {out}")

        failures, out = run_python({
            "bench/arm/node_test.py": "from talos._abi import lib\n",
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("`talos._abi`", out)

    # Standalone robot repositories (without talOS/) can run --source-only with
    # --root (including relative --root under BUILD_WORKING_DIRECTORY and
    # omitted --root under BUILD_WORKSPACE_DIRECTORY) and still catch C++,
    # Python private-API, and C ABI symbol bypasses.
    def test_standalone_root_source_only_checks_external_robot_repo(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_layers.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            other = os.path.join(tmp, "other")
            os.makedirs(other)
            repo = os.path.join(tmp, "robot")
            os.makedirs(os.path.join(repo, "main_processor", "arm"))
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            # Without --root, `bazel run @talos//tools:check_layers` defaults
            # to BUILD_WORKSPACE_DIRECTORY.
            proc = subprocess.run(
                [sys.executable, script, "--source-only"],
                cwd=other, env={**env, "BUILD_WORKSPACE_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            # Relative --root (`.` or a relative subdir) resolves against
            # BUILD_WORKING_DIRECTORY instead of os.getcwd().
            for rel_root, work_dir in ((".", repo), ("robot", tmp)):
                with self.subTest(rel_root=rel_root):
                    proc = subprocess.run(
                        [sys.executable, script, "--source-only",
                         "--root", rel_root],
                        cwd=other,
                        env={**env, "BUILD_WORKING_DIRECTORY": work_dir},
                        capture_output=True, text=True)
                    self.assertEqual(proc.returncode, 0,
                                     proc.stdout + proc.stderr)
            # Empty --root still fails closed even when BUILD_WORKING_DIRECTORY
            # is set.
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", ""],
                cwd=other, env={**env, "BUILD_WORKING_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos._abi\n")
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("`talos._abi`", proc.stdout + proc.stderr)
            # C ABI symbol strings must also be caught in standalone mode
            # (proves talOS/node_api/node_api.h was actually loaded), including
            # through the exported //tools:check_layers py_binary.
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write('SYM = "talos_node_publish"\n')
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talos_node_publish", proc.stdout + proc.stderr)
            rf = runfiles.Create()
            binary = rf.Rlocation("_main/tools/check_layers")
            self.assertTrue(binary and os.path.exists(binary), binary)
            # Clear the test's own runfiles env so //tools:check_layers must
            # locate talOS API metadata via its own declared `data` runfiles.
            bin_env = {
                k: v for k, v in env.items()
                if not k.startswith("RUNFILES_")
                and k not in ("JAVA_RUNFILES", "PYTHON_RUNFILES")
            }
            bin_env["BUILD_WORKING_DIRECTORY"] = repo
            bin_proc = subprocess.run(
                [binary, "--source-only", "--root", "."],
                cwd=other,
                env=bin_env,
                capture_output=True, text=True)
            self.assertEqual(bin_proc.returncode, 1,
                             bin_proc.stdout + bin_proc.stderr)
            self.assertIn("talos_node_publish",
                          bin_proc.stdout + bin_proc.stderr)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write('#include "talOS/rtms/ring.h"\n')
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talOS/rtms/ring.h", proc.stdout + proc.stderr)
            # Standalone robot repos also enforce REQ-SAFE-42 & REQ-SAFE-41 on non-test
            # C++ and Python sources while allowing them in test files.
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write('#include "talOS/node/node.h"\n')
            with open(os.path.join(repo, "main_processor", "arm",
                                   "node_test.cc"), "w") as f:
                f.write("void t(talos::Node& n) { "
                        "talos::AllowUntargetedOutputs(n); "
                        "talos::TargetEnvelope<int> e{}; }\n")
            with open(os.path.join(repo, "main_processor", "arm",
                                   "node_test.py"), "w") as f:
                f.write("import talos\n"
                        "def t(n, o):\n"
                        "    talos.allow_untargeted_outputs(n)\n"
                        "    return (TargetEnvelope, o._target_envelope)\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\ntalos.allow_untargeted_outputs(n)\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write("void f(talos::Node& n) { "
                        "talos::AllowUntargetedOutputs(n); "
                        "talos::TargetEnvelope<int> e{}; }\n")
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("AllowUntargetedOutputs", proc.stdout + proc.stderr)
            self.assertIn("TargetEnvelope", proc.stdout + proc.stderr)
            self.assertIn("allow_untargeted_outputs",
                          proc.stdout + proc.stderr)

    # REQ-CONTRACT-15: standalone mode fails closed if talOS/node_api/node_api.h
    # or talOS/python/talos/*.py cannot be located (never silently skipping
    # C ABI / private API checks), and resolves them from RUNFILES_MANIFEST_FILE
    # when run outside a checkout (--nobuild_runfile_links / --build_python_zip).
    def test_standalone_fails_closed_without_talos_api_and_loads_manifest(self):
        tools_dir = os.path.dirname(os.path.abspath(__file__))
        clean_env = {
            k: v for k, v in os.environ.items()
            if not k.startswith(("GIT_", "RUNFILES_"))
            and k not in ("BUILD_WORKSPACE_DIRECTORY",
                          "BUILD_WORKING_DIRECTORY",
                          "JAVA_RUNFILES", "PYTHON_RUNFILES", "PYTHONPATH",
                          "PYTHONSAFEPATH")
        }
        clean_env.update(
            GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "robot")
            os.makedirs(os.path.join(repo, "main_processor", "arm"))
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=clean_env, check=True)
            arm_py = os.path.join(repo, "main_processor", "arm", "arm.py")
            with open(arm_py, "w", encoding="utf-8") as f:
                f.write('SYM = "talos_node_publish"\n')
            subprocess.run(["git", "add", "."], cwd=repo, env=clean_env,
                           check=True)

            fake_talos = os.path.join(tmp, "fake_talos")
            fake_tools = os.path.join(fake_talos, "tools")
            shutil.copytree(os.path.join(tools_dir, "layers"), os.path.join(fake_tools, "layers"),
                            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            for name in ("check_layers.py", "bazel_query.py", "build_ast_eval.py", "cpp_lex.py", "git_workspace.py"):
                shutil.copyfile(os.path.join(tools_dir, name), os.path.join(fake_tools, name))
            isolated = os.path.join(fake_tools, "check_layers.py")

            # Missing both talOS/python/talos/*.py and talOS/node_api/node_api.h.
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp, env=clean_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertIn("talOS/node_api/node_api.h", proc.stderr)
            self.assertIn("talOS/python/talos/*.py", proc.stderr)

            # Present talOS/python/talos/__init__.py, still missing node_api.h.
            py_dir = os.path.join(fake_talos, "talOS", "python", "talos")
            os.makedirs(py_dir)
            py_init = os.path.join(py_dir, "__init__.py")
            with open(py_init, "w", encoding="utf-8") as f:
                f.write("__all__ = ['Node']\n")
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp, env=clean_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertIn("talOS/node_api/node_api.h", proc.stderr)

            # Remove fake_talos/talOS so only RUNFILES_MANIFEST_FILE supplies
            # the API files (as under --nobuild_runfile_links).
            shutil.rmtree(os.path.join(fake_talos, "talOS"))
            data_dir = os.path.join(tmp, "rf_data")
            os.makedirs(data_dir)
            manifest_py = os.path.join(data_dir, "init.py")
            manifest_hdr = os.path.join(data_dir, "node_api.h")
            with open(manifest_py, "w", encoding="utf-8") as f:
                f.write("__all__ = ['Node']\n")
            with open(manifest_hdr, "w", encoding="utf-8") as f:
                f.write("void talos_node_publish(void);\n")
            manifest = os.path.join(tmp, "runfiles.manifest")
            with open(manifest, "w", encoding="utf-8") as f:
                f.write(f"talos/talOS/python/talos/__init__.py {manifest_py}\n")
                f.write(f"talos/talOS/node_api/node_api.h {manifest_hdr}\n")
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp,
                env={**clean_env, "RUNFILES_MANIFEST_FILE": manifest},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talos_node_publish", proc.stdout + proc.stderr)

    # REQ-CONTRACT-16, REQ-CONTRACT-48: in a standalone robot repository
    # checked with `--source-only --root`, a verified MuJoCo gateway plugin
    # package passes while every bypass attempt fails closed.
    def test_standalone_mujoco_plugin_packages_pass_and_bypasses_fail_closed(
            self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_layers.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")

        base_files = {
            "MODULE.bazel": (
                'module(name = "robot")\n'
                'bazel_dep(name = "talos", version = "0.1.0")\n'
                'bazel_dep(name = "mujoco", version = "3.17.0")\n'
            ),
            "sim/rebuilt/BUILD": (
                'load("@rules_cc//cc:cc_library.bzl", "cc_library")\n'
                'load("@rules_cc//cc:cc_test.bzl", "cc_test")\n'
                'load("@talos//talOS/build:mujoco.bzl", '
                '"talos_mujoco_gateway")\n'
                'exports_files(["field.xml"])\n'
                'cc_library(\n'
                '    name = "rules",\n'
                '    srcs = ["rules.cc"],\n'
                '    hdrs = ["rules.h"],\n'
                '    deps = [\n'
                '        "@mujoco",\n'
                '        "@talos//talOS/simulation/mujoco:game",\n'
                '        "@talos//talOS/simulation/mujoco:world_rules",\n'
                '    ],\n'
                ')\n'
                'cc_test(\n'
                '    name = "rules_test",\n'
                '    srcs = ["rules_test.cc"],\n'
                '    deps = [\n'
                '        ":rules",\n'
                '        "@mujoco",\n'
                '        "@talos//talOS/simulation/mujoco:plant_testing",\n'
                '    ],\n'
                ')\n'
                'talos_mujoco_gateway(\n'
                '    name = "sim_gateway",\n'
                '    field_model = "field.xml",\n'
                '    rules = ":rules",\n'
                '    visibility = ["//visibility:public"],\n'
                ')\n'
            ),
            "sim/rebuilt/field.xml": "<mujoco/>\n",
            "sim/rebuilt/rules.h": (
                '#include "talOS/simulation/mujoco/game.h"\n'
            ),
            "sim/rebuilt/rules.cc": (
                '#include "sim/rebuilt/rules.h"\n'
                '#include "talOS/simulation/mujoco/world_rules.h"\n'
                '#include <mujoco/mujoco.h>\n'
            ),
            "sim/rebuilt/rules_test.cc": (
                '#include "sim/rebuilt/rules.h"\n'
                '#include "talOS/simulation/mujoco/plant.h"\n'
                '#include <mujoco/mujoco.h>\n'
            ),
            "main_processor/arm/BUILD": (
                'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                'talos_cc_node(name = "node", srcs = ["arm.cc"])\n'
            ),
            "main_processor/arm/arm.cc": (
                '#include "talOS/node/node.h"\n'
            ),
        }

        def run_standalone(file_map):
            files = sorted(file_map.keys())
            reader = lambda p: file_map[p]
            plugins = mujoco.discover_standalone_mujoco_plugin_packages(
                files, reader)
            out = io.StringIO()
            failures = cpp_scan.run_source_checks(
                files, reader, exempt_cli_files={}, out=out,
                mujoco_plugin_packages=plugins)
            failures += mujoco.run_mujoco_checks(
                files, reader, out=out, mujoco_plugin_packages=plugins)
            return failures, plugins, out.getvalue()

        # End-to-end CLI invocation via --source-only --root on a valid repo.
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "robot")
            subprocess.run(["git", "init", "-q", "--template="], cwd=tmp,
                           env=env, check=True)
            os.makedirs(repo)
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            for rel, content in base_files.items():
                full = os.path.join(repo, rel)
                os.makedirs(os.path.dirname(full), exist_ok=True)
                with open(full, "w", encoding="utf-8") as f:
                    f.write(content)
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=tmp, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

        # Valid default_visibility = public passes when every cc_library sets
        # explicit package-private visibility.
        explicit_private = dict(base_files)
        explicit_private["sim/rebuilt/BUILD"] = (
            'package(default_visibility = ["//visibility:public"])\n'
            + base_files["sim/rebuilt/BUILD"].replace(
                '    hdrs = ["rules.h"],\n',
                '    hdrs = ["rules.h"],\n'
                '    visibility = ["//visibility:private"],\n')
        )
        failures, plugins, out = run_standalone(explicit_private)
        self.assertEqual(failures, 0, out)
        self.assertEqual(plugins, frozenset({"sim/rebuilt"}))

        # A stepped simulator beside the gateway keeps the package verified; one
        # loaded from anywhere but talOS does not.
        for source, expected in (
                ("@talos//talOS/build:mujoco.bzl", frozenset({"sim/rebuilt"})),
                ("//tools:mujoco.bzl", frozenset())):
            stepped = dict(base_files)
            stepped["sim/rebuilt/BUILD"] = (
                f'load("{source}", "talos_mujoco_stepped_sim")\n'
                + base_files["sim/rebuilt/BUILD"]
                + 'talos_mujoco_stepped_sim(name = "stepped_sim", '
                'srcs = ["stepped_sim_main.cc"], rules = ":rules")\n')
            stepped["sim/rebuilt/stepped_sim_main.cc"] = (
                '#include "talOS/simulation/mujoco/stepped_sim.h"\n')
            with self.subTest(stepped_sim_from=source):
                failures, plugins, out = run_standalone(stepped)
                self.assertEqual(plugins, expected, out)
                self.assertEqual(failures == 0, bool(expected), out)

        # Every bypass attempt must fail closed.
        bypasses = [
            ("node_pkg_adds_gateway", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'load("@talos//talOS/build:mujoco.bzl", '
                    '"talos_mujoco_gateway")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@mujoco"])\n'
                    'talos_mujoco_gateway(name = "sim_gateway")\n'
                ),
            }),
            ("plugin_exports_cc_library_public", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '    hdrs = ["rules.h"],\n',
                    '    hdrs = ["rules.h"],\n'
                    '    visibility = ["//visibility:public"],\n'),
            }),
            ("plugin_public_default_visibility_without_private_override", {
                "sim/rebuilt/BUILD": (
                    'package(default_visibility = ["//visibility:public"])\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("plugin_exports_alias_public", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'alias(name = "pub_rules", actual = ":rules", '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
            ("plugin_exports_subpackages_visibility", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '    hdrs = ["rules.h"],\n',
                    '    hdrs = ["rules.h"],\n'
                    '    visibility = ["//sim/rebuilt:__subpackages__"],\n'),
            }),
            ("plugin_aliased_cc_library_public", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    'load("@rules_cc//cc:cc_library.bzl", "cc_library")',
                    'load("@rules_cc//cc:cc_library.bzl", lib = "cc_library")',
                ).replace(
                    'cc_library(\n',
                    'lib(\n    visibility = ["//visibility:public"],\n'),
            }),
            ("plugin_non_test_includes_plant_h", {
                "sim/rebuilt/rules.cc": (
                    '#include "talOS/simulation/mujoco/plant.h"\n'
                ),
            }),
            ("plugin_test_includes_gateway_extension_h", {
                "sim/rebuilt/rules_test.cc": (
                    '#include "talOS/simulation/mujoco/gateway_extension.h"\n'
                ),
            }),
            ("plugin_includes_arena_rules_h", {
                "sim/rebuilt/rules.cc": (
                    '#include "talOS/simulation/mujoco/arena/rules.h"\n'
                ),
            }),
            ("plugin_deps_private_plant_target", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '"@talos//talOS/simulation/mujoco:plant_testing"',
                    '"@talos//talOS/simulation/mujoco:plant"'),
            }),
            ("plugin_deps_private_arena_rules_target", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '"@talos//talOS/simulation/mujoco:game"',
                    '"@talos//talOS/simulation/mujoco/arena:rules"'),
            }),
            ("plugin_bzl_references_mujoco", {
                "sim/rebuilt/helper.bzl": 'DEP = "@mujoco"\n',
            }),
            ("plugin_loads_unverified_local_macro", {
                "sim/rebuilt/BUILD": (
                    'load("//macros:defs.bzl", "wrap")\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("node_pkg_touches_mujoco", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@mujoco"])\n'
                ),
            }),
            ("node_pkg_touches_game_target", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@talos//talOS/simulation/mujoco:game"])\n'
                ),
            }),
            ("node_pkg_includes_game_h", {
                "main_processor/arm/arm.cc": (
                    '#include "talOS/simulation/mujoco/game.h"\n'
                ),
            }),
            ("module_bazel_aliases_mujoco", {
                "MODULE.bazel": (
                    'bazel_dep(name = "mujoco", version = "3.17.0", '
                    'repo_name = "physics")\n'
                ),
            }),
            ("plugin_local_alias_cc_library_assigned_call", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'mk_lib = cc_library\n'
                    '_ = mk_lib(name = "leak", srcs = ["rules.cc"], '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
            ("plugin_local_alias_package_assigned_call", {
                "sim/rebuilt/BUILD": (
                    'pkg_cfg = package\n'
                    '_ = pkg_cfg(default_visibility = ["//visibility:public"])\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("plugin_mutated_visibility_alias_list", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'VIS = []\n'
                    'ALIAS = VIS\n'
                    'ALIAS.append("//visibility:public")\n'
                    'cc_library(name = "leak", srcs = ["rules.cc"], '
                    'visibility = VIS)\n'
                ),
            }),
            ("plugin_native_cc_library_public", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'native.cc_library(name = "leak", srcs = ["rules.cc"], '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
        ]
        for name, patch in bypasses:
            with self.subTest(bypass=name):
                mutated = dict(base_files)
                mutated.update(patch)
                failures, _, out = run_standalone(mutated)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")

        # Inside talOS itself (standalone=False -> empty plugin set), even a
        # package shaped like a plugin stays strictly refused.
        out = io.StringIO()
        non_standalone_failures = cpp_scan.run_source_checks(
            sorted(base_files.keys()), lambda p: base_files[p],
            exempt_cli_files={}, out=out)
        non_standalone_failures += mujoco.run_mujoco_checks(
            sorted(base_files.keys()), lambda p: base_files[p], out=out)
        self.assertGreaterEqual(non_standalone_failures, 1, out.getvalue())


if __name__ == "__main__":
    unittest.main()
