"""talos.cpp_node hosts an exported C++ node on the one framework in the
process: the library's node and devices calls run in the libtalos_node image
Python drives, not in a private copy of their own.

REQ-DEV-09
"""

import ast
import ctypes
import ctypes.util
import json
import os
import shutil
import subprocess
import sys
import textwrap
import unittest

from python.runfiles import runfiles
import talos
from talos import _abi

# Set in the child process test_production_load_order starts.
_CHILD = "TALOS_CPP_NODE_TEST_CHILD"

# Framework functions the probe library calls, each returning its address as
# resolved from the library. talos_probe_hardware_function names one node_api
# never calls.
_PROBE_FUNCTIONS = ("talos_probe_node_function", "talos_probe_devices_function",
                    "talos_probe_hardware_function")


class _DlInfo(ctypes.Structure):
    _fields_ = [("dli_fname", ctypes.c_char_p), ("dli_fbase", ctypes.c_void_p),
                ("dli_sname", ctypes.c_char_p), ("dli_saddr", ctypes.c_void_p)]


def _dladdr():
    for library in (None, ctypes.util.find_library("dl")):
        try:
            function = ctypes.CDLL(library).dladdr
        except (AttributeError, OSError, TypeError):
            continue
        function.argtypes = [ctypes.c_void_p, ctypes.POINTER(_DlInfo)]
        function.restype = ctypes.c_int
        return function
    raise unittest.SkipTest("no dladdr")


def _image(address):
    """The base address and path of the loaded image holding address."""
    info = _DlInfo()
    if not _dladdr()(address, ctypes.byref(info)):
        raise AssertionError(f"dladdr found no image for {address:#x}")
    return info.dli_fbase, info.dli_fname.decode()


def _address(function):
    return ctypes.cast(function, ctypes.c_void_p).value


def _foreign_images(probe_path):
    """Hosts the probe, then returns each framework function it calls that
    resolves outside the image Python's node_api calls run in, with that
    image's path; empty when the process has one framework."""
    talos.cpp_node(probe_path, "probe")
    framework = _image(_address(_abi.lib.talos_abi_version))
    library = ctypes.CDLL(probe_path)
    foreign = []
    for symbol in _PROBE_FUNCTIONS:
        function = getattr(library, symbol)
        function.restype = ctypes.c_void_p
        image = _image(function())
        if image[0] != framework[0]:
            foreign.append(f"{symbol} is in {image[1]}, not {framework[1]}")
    return framework, foreign


def _child():
    """Runs with TALOS_NODE_LIB naming a copy of libtalos_node.so: exits 0
    when the probe runs on that copy."""
    framework, foreign = _foreign_images(os.environ["TALOS_PROBE_PATH"])
    expected = os.path.realpath(os.environ["TALOS_NODE_LIB"])
    if os.path.realpath(framework[1]) != expected:
        foreign.append(f"node_api is in {framework[1]}, not {expected}")
    for line in foreign:
        print(line, file=sys.stderr)
    return 1 if foreign else 0


class CppNodeTest(unittest.TestCase):

    def test_hosted_library_runs_on_the_host_framework(self):
        # A library linking its own copy of talOS node and devices runs those
        # copies against libtalos_node's Node: two sets of statics and of
        # extension type identities in one node.
        files = runfiles.Create()
        path = files.Rlocation(os.environ["TALOS_PROBE_LIB"])
        framework, foreign = _foreign_images(path)
        self.assertEqual(foreign, [])

        # talos.run loads libtalos_node.so from the runfiles, and a library
        # its node hosts finds that file through its own search path: one
        # image.
        production = ctypes.CDLL(
            files.Rlocation(os.environ["TALOS_FRAMEWORK_LIB"]))
        self.assertEqual(_image(_address(production.talos_abi_version))[0],
                         framework[0])

    def test_production_load_order(self):
        # A deployed Python node loads libtalos_node.so first and by path, from
        # a file other than the one the hosted library's search path reaches
        # (talos_bundle copies the runfiles, so the runfiles and _solib paths
        # are two files). The loader must still bind the library's
        # libtalos_node.so to the loaded image: by soname on Linux, by install
        # name on macOS. Without that, the library loads a second framework.
        files = runfiles.Create()
        copy = os.path.join(os.environ["TEST_TMPDIR"], "lib", "libtalos_node.so")
        os.makedirs(os.path.dirname(copy), exist_ok=True)
        shutil.copyfile(files.Rlocation(os.environ["TALOS_FRAMEWORK_LIB"]),
                        copy)
        env = dict(os.environ)
        env.update({
            _CHILD: "1",
            "TALOS_NODE_LIB": copy,
            "TALOS_PROBE_PATH": files.Rlocation(os.environ["TALOS_PROBE_LIB"]),
            "PYTHONPATH": os.pathsep.join(sys.path),
        })
        # The import of talos loads the framework, so the order needs a fresh
        # process.
        child = subprocess.run([sys.executable, __file__], env=env,
                               capture_output=True, text=True, check=False)
        self.assertEqual(child.returncode, 0, child.stdout + child.stderr)

    def test_describe_reports_a_hosted_update_as_cpp(self):
        # REQ-RT-23: a hosted C++ node's update() runs no Python, so its
        # --describe says no abi_update and the launcher's Python actuator
        # period rule does not apply to it.
        script = textwrap.dedent("""
            import sys, tempfile
            import talos

            Probe = talos.cpp_node(sys.argv[1], "probe")
            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write("[robot]\\nperiod_us = 5000\\n"
                             "command_timeout_us = 100000\\n"
                             "[subsystems.probe]\\n")
                config.flush()
                sys.exit(talos.run(Probe, "probe", "//talOS/node_api:probe",
                                   ["probe", "--describe", "--config",
                                    config.name]))
        """)
        files = runfiles.Create()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
        result = subprocess.run(
            [sys.executable, "-c", script,
             files.Rlocation(os.environ["TALOS_PROBE_LIB"])],
            env=env, capture_output=True, text=True, timeout=30, check=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        described = json.loads(result.stdout[result.stdout.index("{"):])
        # The probe's update() is installed: its tick timer is declared.
        self.assertIn("TIMER", [s["kind"] for s in described["sources"]])
        self.assertFalse(described["abi_update"])

    # REQ-DEV-09: HostCppNode propagates C++ constructor diagnostics into
    # talos_last_error() so talos.cpp_node raises the real message, and a
    # duplicate instantiation on the same Node fails without leaving a dangling
    # update() pointer.
    def test_hosted_node_propagates_init_errors_and_guards_duplicate_host(self):
        from talos.testing import Sim

        files = runfiles.Create()
        path = files.Rlocation(os.environ["TALOS_PROBE_LIB"])
        FailingProbe = talos.cpp_node(path, "failing_probe")
        Probe = talos.cpp_node(path, "probe")

        sim = Sim.from_toml(
            "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
            "[subsystems.probe]\n"
        )
        with self.assertRaisesRegex(talos.TalosError, "required_gain"):
            sim.add(FailingProbe, "probe")

        errors = []

        class DuplicateHost:
            def __init__(self, node):
                self.first = Probe(node)
                try:
                    self.second = Probe(node)
                except talos.TalosError as err:
                    errors.append(str(err))

        sim.add(DuplicateHost, "probe")
        self.assertEqual(len(errors), 1)
        self.assertIn("extension added twice", errors[0])
        # Stepping exercises the first Probe's installed C++ update().
        sim.step(0.03)
        self.assertEqual(sim.node("probe").tick, 3)

    # REQ-DEV-09: a hosted class whose constructor throws after registering
    # this-capturing callbacks leaves them on the Node. A host that catches
    # the TalosError must not get a node that runs them on the destroyed
    # object: the node never starts, and the error names the class.
    def test_failed_hosted_construction_never_starts_the_node(self):
        from demo.Goal import Goal
        from talos.testing import Sim

        path = runfiles.Create().Rlocation(os.environ["TALOS_PROBE_LIB"])
        ThrowingProbe = talos.cpp_node(path, "throwing_probe")
        orphan_calls = ctypes.CDLL(path).talos_probe_orphan_calls
        orphan_calls.restype = ctypes.c_int
        caught = []

        class CatchingHost:
            def __init__(self, node):
                try:
                    ThrowingProbe(node)
                except talos.TalosError as err:
                    caught.append(str(err))

        sim = Sim.from_toml(
            "[robot]\nperiod_us = 10000\ncommand_timeout_us = 100000\n"
            "[subsystems.probe]\n")
        refused = None
        try:
            sim.add(CatchingHost, "probe")
        except talos.TalosError as err:
            refused = str(err)
        if refused is None:
            sim.publish(Goal, "/test/state", height_rot=1.0, enabled=True,
                        tick_count=1)
        sim.step(0.05)
        self.assertEqual(caught, ["ThrowingProbe refused after registering"])
        self.assertEqual(orphan_calls(), 0)
        self.assertIsNotNone(refused)
        self.assertIn("ThrowingProbe", refused)

    # REQ-DEV-09: --describe constructs the node as a run does, so a node
    # whose hosted class failed to construct (the host caught the error)
    # fails the launcher's probe: the probe exits nonzero naming the class,
    # and the launcher treats the node as one that did not answer.
    def test_describe_of_a_failed_hosted_construction_fails(self):
        script = textwrap.dedent("""
            import sys, tempfile
            import talos

            ThrowingProbe = talos.cpp_node(sys.argv[1], "throwing_probe")

            class CatchingHost:
                def __init__(self, node):
                    try:
                        ThrowingProbe(node)
                    except talos.TalosError:
                        pass

            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write("[robot]\\nperiod_us = 5000\\n"
                             "command_timeout_us = 100000\\n"
                             "[subsystems.probe]\\n")
                config.flush()
                sys.exit(talos.run(CatchingHost, "probe",
                                   "//talOS/node_api:probe",
                                   ["probe", "--describe", "--config",
                                    config.name]))
        """)
        files = runfiles.Create()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
        result = subprocess.run(
            [sys.executable, "-c", script,
             files.Rlocation(os.environ["TALOS_PROBE_LIB"])],
            env=env, capture_output=True, text=True, timeout=30, check=False)
        self.assertNotEqual(result.returncode, 0,
                            result.stdout + result.stderr)
        self.assertIn("ThrowingProbe", result.stdout + result.stderr)

    # REQ-DEV-09: every hosted class's update() runs each tick, in hosting
    # order, before the hosting class's own update(): a hosted class whose
    # update() never ran would never call Target::get, and its outputs would
    # go neutral with no error.
    def test_every_hosted_update_runs_before_the_host_update(self):
        from talos.testing import Sim

        path = runfiles.Create().Rlocation(os.environ["TALOS_PROBE_LIB"])
        First = talos.cpp_node(path, "first_counter")
        Second = talos.cpp_node(path, "second_counter")
        library = ctypes.CDLL(path)
        library.talos_probe_update_log_at.argtypes = [ctypes.c_int]

        def update_log():
            return [library.talos_probe_update_log_at(i)
                    for i in range(library.talos_probe_update_log_size())]

        seen = []

        class Pair:
            def __init__(self, node):
                self.first = First(node)
                self.second = Second(node)

        class PairWithUpdate(Pair):
            def update(self):
                seen.append(update_log())

        for host in (Pair, PairWithUpdate):
            with self.subTest(host=host.__name__):
                library.talos_probe_update_log_clear()
                seen.clear()
                sim = Sim.from_toml(
                    "[robot]\nperiod_us = 10000\n"
                    "command_timeout_us = 100000\n[subsystems.probe]\n")
                sim.add(host, "probe")
                sim.step(0.02)
                self.assertEqual(update_log(), [1, 2, 1, 2])
                if host is PairWithUpdate:
                    self.assertEqual(seen, [[1, 2], [1, 2, 1, 2]])

    # REQ-DEV-09: talos_cc_shared_node links libtalos_node.so dynamically with
    # soname matching and Linux -z defs, and libtalos_node.so claims the whole
    # //talOS framework closure in exports_filter while linking its packages
    # whole — so Bazel's cc_shared_library analysis fails closed if a hosted
    # library depends on an unexported target that libtalos_node.so already
    # links statically (no duplicate static framework copy).
    def test_shared_node_rule_contract_enforces_single_framework_exports(self):
        files = runfiles.Create()
        contract_path = files.Rlocation(os.environ["TALOS_CONTRACT_BZL"])
        build_path = files.Rlocation(os.environ["TALOS_NODE_API_BUILD"])

        with open(contract_path, encoding="utf-8") as handle:
            contract_tree = ast.parse(handle.read(), filename=contract_path)
        with open(build_path, encoding="utf-8") as handle:
            build_tree = ast.parse(handle.read(), filename=build_path)

        shared_fn = next(
            (n for n in contract_tree.body
             if isinstance(n, ast.FunctionDef)
             and n.name == "talos_cc_shared_node"),
            None)
        self.assertIsNotNone(shared_fn)
        shared_call = next(
            (n for n in ast.walk(shared_fn)
             if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name)
             and n.func.id == "cc_shared_library"),
            None)
        self.assertIsNotNone(shared_call)
        shared_kw = {kw.arg: kw.value for kw in shared_call.keywords}
        self.assertIn("dynamic_deps", shared_kw)
        dynamic_deps_src = ast.dump(shared_kw["dynamic_deps"])
        self.assertIn("//talOS/node_api:libtalos_node.so", dynamic_deps_src)
        self.assertIn("set_soname", ast.dump(shared_kw["features"]))
        self.assertIn("-Wl,-z,defs", ast.dump(shared_kw["user_link_flags"]))
        self.assertNotIn("exports_filter", shared_kw)

        lib_call = None
        for node in build_tree.body:
            if not (isinstance(node, ast.Expr)
                    and isinstance(node.value, ast.Call)
                    and isinstance(node.value.func, ast.Name)
                    and node.value.func.id == "cc_shared_library"):
                continue
            kw = {k.arg: k.value for k in node.value.keywords}
            if (isinstance(kw.get("name"), ast.Constant)
                    and kw["name"].value == "libtalos_node.so"):
                lib_call = kw
                break
        self.assertIsNotNone(lib_call)
        exports_filter = ast.literal_eval(lib_call["exports_filter"])
        self.assertIn("//talOS:__subpackages__", exports_filter)
        self.assertEqual(ast.literal_eval(lib_call["shared_lib_name"]),
                         "libtalos_node.so")
        self.assertIn("set_soname", ast.literal_eval(lib_call["features"]))
        deps = set(ast.literal_eval(lib_call["deps"]))
        for required in (":node_api", "//talOS/node", "//talOS/devices",
                         "//talOS/hardware", "//talOS/mechanisms",
                         "//talOS/driver_station"):
            self.assertIn(required, deps)


if __name__ == "__main__":
    if os.environ.get(_CHILD):
        sys.exit(_child())
    unittest.main()
