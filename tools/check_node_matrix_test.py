"""Unit tests for //tools:check_node_matrix."""

import contextlib
import io
import os
import tempfile
import unittest
from unittest import mock

from tools import check_node_matrix
from tools import new_subsystem

# Every archetype //tools:new_subsystem generates, with its matrix role.
SCAFFOLDS = (("gripper", "cpp", "velocity", False, "actuator"),
             ("scaffold_py", "py", "velocity", False, "actuator"),
             ("position_cpp", "cpp", "position", False, "actuator"),
             ("position_py", "py", "position", False, "actuator"),
             ("position_raw_cpp", "cpp", "position", True, "actuator"),
             ("position_raw_py", "py", "position", True, "actuator"),
             ("localizer", "cpp", "estimator", False, "observer"),
             ("py_localizer", "py", "estimator", False, "observer"))


# A C++ test body that asserts, so the case it names counts as present.
ASSERTS = "{ EXPECT_TRUE(Ok()); }"


def scaffold(name, lang, kind, raw):
    """(node test text, [non-test sources]) of a generated package."""
    files = new_subsystem.package_files(name, lang, kind=kind, raw=raw)
    test = files.pop("node_test.cc" if lang == "cpp" else "node_test.py")
    return test, [text for path, text in files.items()
                  if path.endswith((".h", ".cc", ".py"))]


def missing(result):
    return {case: detail for case, (status, detail) in result.items()
            if status == "missing"}


def observer_case(text, files=(), lang="cpp", case=1):
    """The status of `case` of an observer's test file `text`, checked at
    pkg/node_test.<cc|py> of a workspace holding `files` ({path relative
    to the workspace: text}), with Sources following its includes and
    imports."""
    with tempfile.TemporaryDirectory() as tmp:
        workspace = os.path.join(tmp, "ws")
        test = os.path.join("pkg", "node_test." + ("py" if lang == "py"
                                                   else "cc"))
        for path, content in (*dict(files).items(), (test, text)):
            full = os.path.normpath(os.path.join(workspace, path))
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8") as f:
                f.write(content)
        _, result = check_node_matrix.check(
            text, lang, "observer", path=os.path.join(workspace, test),
            sources=check_node_matrix.Sources(workspace))
    return result[case][0]


class CheckNodeMatrixTest(unittest.TestCase):
    def test_every_scaffold_has_its_whole_matrix(self):
        # The templates are the matrix's reference: each generated test file
        # has every case its inferred role requires, or a reasoned n/a.
        for name, lang, kind, raw, role in SCAFFOLDS:
            with self.subTest(name):
                test, sources = scaffold(name, lang, kind, raw)
                self.assertEqual(check_node_matrix.infer_role(sources), role)
                _, result = check_node_matrix.check(test, lang, role)
                self.assertEqual(missing(result), {})

    def test_a_scaffold_without_case_11_fails(self):
        # A node test that loses the earlier-generation case (REQ-SAFE-09)
        # fails the lint, naming it.
        for name, lang, kind, raw, role in SCAFFOLDS:
            if role != "actuator":
                continue
            with self.subTest(name):
                test, _ = scaffold(name, lang, kind, raw)
                case_11 = ("EarlierGenerationTargetIsIgnored" if lang == "cpp"
                           else "test_earlier_generation_target_is_ignored")
                self.assertIn(case_11, test)
                _, result = check_node_matrix.check(
                    test.replace(case_11, "Renamed"), lang, role)
                self.assertEqual(missing(result), {11: case_11})

    def test_infers_the_role_from_the_package_sources(self):
        for sources, role in (
                (["from talos.devices import (\n    DigitalInput,\n"
                  "    Motor,\n)\n"], "actuator"),
                (["from talos import Motor\n"], "actuator"),
                # examples/superstructure: the Motor is the block's.
                (["talos::mechanisms::PositionMechanism lift_;\n"],
                 "actuator"),
                # frc/drivetrain: SwerveDrivetrain owns the module motors.
                (["drivetrain::SwerveDrivetrain swerve_;\n"], "actuator"),
                # C++ that names the device without `talos::` in front.
                (["using namespace talos;\nMotor motor_;\n"], "actuator"),
                (["namespace t = talos;\nt::PwmOutput light_;\n"],
                 "actuator"),
                (["using talos::DigitalOutput;\nDigitalOutput gate_;\n"],
                 "actuator"),
                (["using namespace talos;\nMotorState state_;\n"],
                 "observer"),
                # talOS/teleop writes its lanes through the framework hooks.
                (["arming_{talos::detail::TargetAccess::open_arming(node)}"],
                 "producer"),
                (["from talos import testing\nMotorState = 1\n"],
                 "observer"),
                (['Elevator = talos.cpp_node("lib.so", "elevator")\n'],
                 "hosted")):
            with self.subTest(role=role, sources=sources):
                self.assertEqual(check_node_matrix.infer_role(sources), role)

    def test_a_role_override_needs_a_reason(self):
        with self.assertRaises(check_node_matrix.MatrixError):
            check_node_matrix.check("// matrix: role producer\n", "cpp",
                                    "observer")
        role, result = check_node_matrix.check(
            "// matrix: role producer (sends through a helper)\n", "cpp",
            "observer")
        self.assertEqual(role, "producer")
        self.assertIn(11, missing(result))

    def test_an_actuator_cannot_be_overridden_to_another_role(self):
        for override in ("observer", "producer", "hosted"):
            with self.subTest(override), self.assertRaises(
                    check_node_matrix.MatrixError):
                check_node_matrix.check(
                    f"// matrix: role {override} (fewer cases)\n", "cpp",
                    "actuator")

    def test_hosted_is_refused_in_a_file_that_defines_tests(self):
        with self.assertRaises(check_node_matrix.MatrixError):
            check_node_matrix.check(
                "# matrix: role hosted (wraps a C++ node)\n"
                "    def test_publishes(self):\n", "py", "observer")

    def test_a_directive_inside_a_string_is_not_read(self):
        _, result = check_node_matrix.check(
            'kText = "// matrix: n/a 9 (quoted)";\n', "cpp", "observer")
        self.assertIn(9, missing(result))

    def test_not_applicable_needs_a_reason(self):
        names = check_node_matrix.CASES["observer"]
        body = "".join(f"TEST(T, {names[case]}) {ASSERTS}\n"
                       for case in (1, 3))
        _, result = check_node_matrix.check(
            body + "// matrix: n/a 9, 12 (reads no parameters)\n", "cpp",
            "observer")
        self.assertEqual(result[9], ("n/a", "reads no parameters"))
        self.assertEqual(missing(result), {})
        _, result = check_node_matrix.check(
            body + "// matrix: n/a 9, 12\n", "cpp", "observer")
        self.assertEqual(sorted(missing(result)), [9, 12])

    # REQ-CONTRACT-14 (a parity claim stands for a C++ case only when the
    # Python node really runs that step)
    def test_a_parity_claim_holds_only_with_its_run_cpp_case_and_steps(self):
        # A Python twin may cover a case by its talos.parity scenario only
        # when the file runs one, the C++ test carries the case, and the
        # steps it names are in the scenario its test passes (names resolved
        # in the calling function first) and that test is not skipped;
        # otherwise the lint fails naming the case, so a case cannot be
        # dropped by a bare comment.
        cpp = "TEST_F(ArmTest, StaleLaneGoesNeutral) { EXPECT_TRUE(Ok()); }\n"
        run = ('SCENARIO = [\n    ("stale lane", wait(0.2)),\n]\n'
               "def test_parity():\n"
               "    parity.assert_same_behaviour(Cpp, Py, CONFIG, \"arm\",\n"
               "                                 SCENARIO)\n")
        claim = '# matrix: parity 3 node_test.cc "stale lane"\n'

        def sibling(files):
            return files.get

        _, result = check_node_matrix.check(
            claim + run, "py", "actuator", sibling({"node_test.cc": cpp}))
        self.assertEqual(result[3][0], "parity")
        # A test's own scenario is the one its call runs.
        local = run.replace('("stale lane"', '("other"', 1).replace(
            "    parity.assert_same",
            '    SCENARIO = [("stale lane", wait(0.2))]\n'
            "    parity.assert_same")
        _, result = check_node_matrix.check(
            claim + local, "py", "actuator", sibling({"node_test.cc": cpp}))
        self.assertEqual(result[3][0], "parity")
        # A second run on a scenario built from the first (the same steps at
        # another period) counts no steps of its own but refuses nothing.
        derived = run + (
            "def test_parity_slow():\n"
            "    slow = [(name, *a, wait(0.01)) for name, *a in SCENARIO]\n"
            "    parity.assert_same_behaviour(Cpp, Py, SLOW, \"arm\", slow)\n")
        _, result = check_node_matrix.check(
            claim + derived, "py", "actuator", sibling({"node_test.cc": cpp}))
        self.assertEqual(result[3][0], "parity")
        for why, text, files in (
                ("no parity run", claim + run.split("def test_parity")[0],
                 {"node_test.cc": cpp}),
                ("C++ file lacks the case", claim + run,
                 {"node_test.cc": "TEST_F(ArmTest, Other) {}\n"}),
                ("no C++ file", claim + run, {}),
                ("missing step",
                 claim.replace("stale lane", "stale target") + run,
                 {"node_test.cc": cpp}),
                # The step is a tuple in the file, but not in the scenario
                # the parity run is given.
                ("step outside the scenario",
                 claim.replace("stale lane", "stale target") + run
                 + 'UNUSED = [("stale target", wait(0.2))]\n'
                 + 'check(("stale target", 1))\n',
                 {"node_test.cc": cpp}),
                ("construction cannot be compared",
                 claim.replace("parity 3", "parity 9") + run,
                 {"node_test.cc": cpp}),
                # The run that names the step never runs.
                ("skipped test",
                 claim + run.replace("def test_parity",
                                     '@unittest.skip("later")\n'
                                     "def test_parity"),
                 {"node_test.cc": cpp}),
                ("skipped class",
                 claim + run.split("def test_parity")[0]
                 + '@unittest.skipIf(True, "later")\n'
                 + "class ParityTest(unittest.TestCase):\n"
                 + "  def test_parity(self):\n"
                 + "    parity.assert_same_behaviour(Cpp, Py, CONFIG, "
                 + '"arm", SCENARIO)\n',
                 {"node_test.cc": cpp}),
                ("skipTest in the test",
                 claim + run.replace("    parity.assert_same",
                                     '    self.skipTest("later")\n'
                                     "    parity.assert_same"),
                 {"node_test.cc": cpp}),
                # The test passes its own SCENARIO, which has no such step.
                ("function-local scenario shadows the module's",
                 claim + run.replace(
                     "    parity.assert_same",
                     '    SCENARIO = [("other", wait(0.2))]\n'
                     "    parity.assert_same"),
                 {"node_test.cc": cpp}),
                # A helper's scenario is its parameter, not the module's.
                ("scenario is a parameter",
                 claim + run.replace("def test_parity():",
                                     "def run(SCENARIO):"),
                 {"node_test.cc": cpp})):
            with self.subTest(why), self.assertRaisesRegex(
                    check_node_matrix.MatrixError, r"parity [39]:"):
                check_node_matrix.check(text, "py", "actuator",
                                        sibling(files))

    def test_finds_node_packages_and_the_nodes_a_manifest_launches(self):
        # bot/arm is under the scanned root; lib/teleop only in its manifest.
        with tempfile.TemporaryDirectory() as root:
            for path, text in (
                    ("bot/arm/BUILD", "talos_cc_node(\n)\n"),
                    ("bot/arm/arm.h", "talos::Motor motor_;\n"),
                    ("bot/config/robot_manifest.bzl",
                     'NODES = [\n    "//bot/arm:node",\n'
                     '    "//lib/teleop:node",\n]\n'),
                    ("lib/teleop/BUILD", "talos_cc_node(\n)\n"),
                    ("lib/teleop/node.h", "talos::TargetLane<M> lane_;\n"),
                    ("lib/teleop/node_test.cc", "")):
                os.makedirs(os.path.dirname(os.path.join(root, path)),
                            exist_ok=True)
                with open(os.path.join(root, path), "w",
                          encoding="utf-8") as f:
                    f.write(text)
            self.assertEqual(
                check_node_matrix.targets(root, ["bot"]),
                [(os.path.join(root, "bot", "arm"), "actuator"),
                 (os.path.join(root, "lib", "teleop", "node_test.cc"),
                  "producer")])
            with mock.patch.dict(os.environ,
                                 {"BUILD_WORKSPACE_DIRECTORY": root}):
                self.assertEqual(check_node_matrix.main(["bot"]), 1)

    def test_a_package_of_testonly_nodes_is_skipped_and_listed(self):
        # A fixture node no robot bundle can carry (bundle_testdata's
        # native_wheel) needs no matrix, and the run says it skipped it; a
        # package with one ordinary node rule, or testonly = False, is
        # still checked.
        packages = {
            "fixture": "talos_py_node(\n    name = \"a\",\n"
                       "    testonly = True,\n)\n",
            "mixed": "talos_cc_node(\n    name = \"node\",\n)\n"
                     "talos_cc_shared_node(\n    name = \"lib.so\",\n"
                     "    testonly = True,\n)\n",
            "explicit": "talos_cc_node(\n    name = \"node\",\n"
                        "    testonly = False,\n)\n",
            # A testonly inside another call's arguments is not the node's.
            "nested": "talos_cc_node(\n    name = \"node\",\n"
                      "    deps = select({\"x\": [f(testonly = True)]}),\n"
                      ")\n"}
        with tempfile.TemporaryDirectory() as root:
            for name, build in packages.items():
                os.makedirs(os.path.join(root, "bot", name))
                with open(os.path.join(root, "bot", name, "BUILD"), "w",
                          encoding="utf-8") as f:
                    f.write(build)
            self.assertEqual(
                check_node_matrix.targets(root, ["bot"]),
                [(os.path.join(root, "bot", name), role) for name, role in (
                    ("explicit", "observer"), ("fixture", "fixture"),
                    ("mixed", "observer"), ("nested", "observer"))])
            out = io.StringIO()
            with mock.patch.dict(os.environ,
                                 {"BUILD_WORKSPACE_DIRECTORY": root}), \
                    contextlib.redirect_stdout(out):
                self.assertEqual(check_node_matrix.main(["bot/fixture"]), 0)
            self.assertIn("bot/fixture  [fixture]  skipped", out.getvalue())

    # REQ-SAFE-38: BUILD parsing uses AST, not regex/string-tracking, so
    # escaped backslashes, triple-quoted strings, comments, or syntax errors
    # cannot spoof `testonly = True` or bypass matrix checks.
    def test_testonly_cannot_be_spoofed_by_strings_and_syntax_error_fails_closed(
            self):
        packages = {
            "escaped_backslash": (
                'talos_cc_node(\n'
                '    name = "node",\n'
                '    desc = "\\\\",\n'
                '    note = "testonly = True",\n'
                ')\n'
            ),
            "triple_quote": (
                'talos_cc_node(\n'
                '    name = "node",\n'
                '    doc = """hello "testonly = True" world""",\n'
                ')\n'
            ),
            "fake_in_string": (
                'DOC = """\n'
                'talos_cc_node(\n'
                '    name = "fake",\n'
                '    testonly = True,\n'
                ')\n'
                '"""\n'
            ),
            "aliased_load": (
                'load("//talOS/build:contract.bzl", my_node = "talos_cc_node")\n'
                'my_node(name = "node")\n'
            ),
        }
        with tempfile.TemporaryDirectory() as root:
            for name, build in packages.items():
                os.makedirs(os.path.join(root, "bot", name))
                with open(os.path.join(root, "bot", name, "BUILD"), "w",
                          encoding="utf-8") as f:
                    f.write(build)
            self.assertEqual(
                check_node_matrix.targets(root, ["bot"]),
                [(os.path.join(root, "bot", name), "observer")
                 for name in ("aliased_load", "escaped_backslash",
                              "triple_quote")])

            # A BUILD file with a syntax error fails closed.
            os.makedirs(os.path.join(root, "broken"))
            with open(os.path.join(root, "broken", "BUILD"), "w",
                      encoding="utf-8") as f:
                f.write('talos_cc_node(name = "node",\n')
            with self.assertRaises(check_node_matrix.MatrixError):
                check_node_matrix.targets(root, ["broken"])
            err = io.StringIO()
            with mock.patch.dict(os.environ,
                                 {"BUILD_WORKSPACE_DIRECTORY": root}), \
                    contextlib.redirect_stderr(err):
                self.assertEqual(check_node_matrix.main(["broken"]), 2)
            self.assertIn("broken/BUILD", err.getvalue())

    def test_baseline_fails_on_a_new_missing_case_and_a_stale_entry(self):
        # CI runs the lint over a baseline of the cases missing today,
        # which may only shrink: an unlisted missing case fails,
        # and so does a listed case that is present or a path that is gone.
        names = check_node_matrix.CASES["actuator"]
        body = "".join(f"TEST(Arm, {names[case]}) {ASSERTS}\n"
                       for case in range(1, 11))
        with tempfile.TemporaryDirectory() as root:
            for path, text in (
                    ("bot/arm/BUILD", "talos_cc_node(\n)\n"),
                    ("bot/arm/arm.h", "talos::Motor motor_;\n"),
                    ("bot/arm/node_test.cc", body)):
                os.makedirs(os.path.dirname(os.path.join(root, path)),
                            exist_ok=True)
                with open(os.path.join(root, path), "w",
                          encoding="utf-8") as f:
                    f.write(text)
            for baseline, code in (
                    ("bot/arm/node_test.cc 11 12  # known gap\n", 0),
                    ("bot/arm/node_test.cc 12\n", 1),
                    ("bot/arm/node_test.cc 10 11 12\n", 1),
                    ("bot/arm/node_test.cc 11 12\nbot/gone_test.cc 1\n", 1),
                    ("bot/arm/node_test.cc eleven\n", 2)):
                with self.subTest(baseline=baseline):
                    with open(os.path.join(root, "baseline.txt"), "w",
                              encoding="utf-8") as f:
                        f.write(baseline)
                    with mock.patch.dict(
                            os.environ, {"BUILD_WORKSPACE_DIRECTORY": root}), \
                            contextlib.redirect_stdout(io.StringIO()), \
                            contextlib.redirect_stderr(io.StringIO()):
                        self.assertEqual(check_node_matrix.main(
                            ["bot", "--baseline", "baseline.txt"]), code)

    # REQ-CONTRACT-14, REQ-SAFE-38: commented-out C++ tests, skipped or
    # docstring Python tests, and aliased Python actuator imports must not
    # bypass the matrix check.
    def test_commented_skipped_tests_and_aliased_actuator_imports_fail_closed(
            self):
        # Commented-out and raw-string C++ tests do not count as present.
        cpp_commented = (
            "/*\n"
            "TEST(Obs, PublishesFromALiveInput) { EXPECT_TRUE(Ok()); }\n"
            "*/\n"
            'const char* s = R"(\n'
            "TEST(Obs, StaleInputClearsValidity) { EXPECT_TRUE(Ok()); }\n"
            ')";\n'
        )
        _, result = check_node_matrix.check(cpp_commented, "cpp", "observer")
        self.assertIn(1, missing(result))
        self.assertIn(3, missing(result))

        # A commented-out C++ test must not satisfy a Python parity claim.
        claim = '# matrix: parity 3 node_test.cc "stale lane"\n'
        run = (
            'SCENARIO = [("stale lane", wait(0.2))]\n'
            'def test_parity():\n'
            '    parity.assert_same_behaviour(Cpp, Py, CONFIG, "arm", SCENARIO)\n'
        )
        with self.assertRaisesRegex(check_node_matrix.MatrixError, r"parity 3:"):
            check_node_matrix.check(
                claim + run, "py", "actuator",
                lambda name: (
                    f"/*\nTEST_F(ArmTest, StaleLaneGoesNeutral) {ASSERTS}\n"
                    "*/\n"
                    if name == "node_test.cc" else None
                ),
            )

        # Skipped Python tests (method decorator, class decorator, skipTest)
        # and defs inside docstrings do not count as present.
        py_skipped = (
            '"""\n'
            'def test_publishes_from_a_live_input(self):\n'
            '    pass\n'
            '"""\n'
            'import unittest\n'
            'class ObsTest(unittest.TestCase):\n'
            '    @unittest.skip("broken")\n'
            '    def test_stale_input_clears_validity(self):\n'
            '        pass\n'
            '    def test_bad_parameter_fails_construction(self):\n'
            '        self.skipTest("later")\n'
        )
        _, result = check_node_matrix.check(py_skipped, "py", "observer")
        self.assertEqual(sorted(missing(result)), [1, 3, 9])

        # A Python actuator importing talos or talos.devices under an alias
        # is still inferred as actuator (12 cases, not 4).
        for src in (
            "import talos as t\nm = t.Motor(node, 'm')\n",
            "import talos.devices as dev\nm = dev.PwmOutput(node, 'p')\n",
        ):
            with self.subTest(src=src):
                self.assertEqual(check_node_matrix.infer_role([src]), "actuator")

    # REQ-SAFE-38: a leading UTF-8 BOM in a Python node source must not
    # downgrade an actuator to observer or break file reads.
    def test_utf8_bom_does_not_bypass_actuator_role_inference(self):
        for src in (
            "\ufefffrom talos import Motor\n",
            "\ufeffimport talos as t\nm = t.Motor(node, 'm')\n",
            "\ufefffrom talos.devices import (\n    PwmOutput,\n)\n",
        ):
            with self.subTest(src=src):
                self.assertEqual(check_node_matrix.infer_role([src]), "actuator")

        # Disk read via read() / targets() strips raw UTF-8 BOM bytes.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            pkg = os.path.join(root, "bot", "arm")
            os.makedirs(pkg)
            with open(os.path.join(pkg, "BUILD"), "wb") as f:
                f.write(b'\xef\xbb\xbftalos_py_node(name = "node")\n')
            with open(os.path.join(pkg, "arm.py"), "wb") as f:
                f.write(b"\xef\xbb\xbffrom talos import Motor\n")
            self.assertEqual(
                check_node_matrix.targets(root, ["bot"]),
                [(pkg, "actuator")])

    # REQ-SAFE-36, REQ-SAFE-37, REQ-SAFE-38, REQ-CONTRACT-14
    def test_python_mechanisms_infer_actuator_role(self):
        # Comment-free Python mechanism nodes (direct, from-import, aliased,
        # submodule import, or with BOM) must be classified as actuator (12
        # cases), not observer (4 cases).
        for src in (
            "from talos.mechanisms import PositionMechanism\n",
            "from talos.mechanisms import (\n    VelocityMechanism,\n)\n",
            "import talos\nm = talos.mechanisms.VelocityMechanism(node, 'v')\n",
            "import talos.mechanisms as m\nr = m.RollerWithSensor(node, 'r')\n",
            "import talos as t\np = t.mechanisms.PositionMechanism(node, 'p')\n",
            "from talos import mechanisms as m\nr = m.RollerWithSensor(node, 'r')\n",
            "\ufefffrom talos.mechanisms import PositionMechanism\n",
        ):
            with self.subTest(src=src):
                self.assertEqual(check_node_matrix.infer_role([src]), "actuator")

    # REQ-CONTRACT-14
    def test_raise_skip_test_counts_as_skipped_in_tests_and_parity(self):
        # Raising unittest.SkipTest(...) or bare `raise unittest.SkipTest`
        # skips at runtime and must neither satisfy a matrix case nor count
        # parity scenario steps.
        py_raised = (
            "import unittest\n"
            "from unittest import SkipTest\n"
            "class ObsTest(unittest.TestCase):\n"
            "    def test_publishes_from_a_live_input(self):\n"
            '        raise unittest.SkipTest("later")\n'
            "    def test_stale_input_clears_validity(self):\n"
            "        raise unittest.SkipTest\n"
            "    def test_bad_parameter_fails_construction(self):\n"
            "        raise SkipTest\n"
        )
        _, result = check_node_matrix.check(py_raised, "py", "observer")
        self.assertEqual(sorted(missing(result)), [1, 3, 9])

        cpp = "TEST_F(ArmTest, StaleLaneGoesNeutral) { EXPECT_TRUE(Ok()); }\n"
        claim = '# matrix: parity 3 node_test.cc "stale lane"\n'
        base_run = (
            'SCENARIO = [("stale lane", wait(0.2))]\n'
            "def test_parity():\n"
            "    {skip_stmt}\n"
            '    parity.assert_same_behaviour(Cpp, Py, CONFIG, "arm", SCENARIO)\n'
        )
        for skip_stmt in (
            'raise unittest.SkipTest("later")',
            "raise unittest.SkipTest",
            'raise SkipTest("later")',
            "raise SkipTest",
        ):
            with self.subTest(skip_stmt=skip_stmt), self.assertRaisesRegex(
                    check_node_matrix.MatrixError, r"parity 3:"):
                check_node_matrix.check(
                    claim + base_run.format(skip_stmt=skip_stmt),
                    "py",
                    "actuator",
                    lambda name: cpp if name == "node_test.cc" else None,
                )

    # REQ-SAFE-07: a node whose subsystem config owns a motor, digital or
    # PWM output is an actuator (ARCHITECTURE.md "The tick"), however its
    # sources spell the device, so it needs all twelve cases, not the
    # observer's four.
    def test_a_config_that_owns_an_output_makes_the_node_an_actuator(self):
        names = check_node_matrix.CASES["observer"]
        observer_cases = "".join(f"TEST(Arm, {name}) {ASSERTS}\n"
                                 for name in names.values())
        manifest = ('[[subsystems]]\nname = "arm"\n'
                    'path = "subsystems/arm.toml"\n')
        for source, section, role in (
                # A spelling the source scan does not read as talos::Motor.
                ("using namespace talos;\nclass Arm {\n  Motor motor_;\n};\n",
                 '[motors.lift]\ntype = "TalonFX"\n', "actuator"),
                ('#include "bot/common/held.h"\nHeld held_;\n',
                 '[pwm_outputs.light]\nchannel = 0\n', "actuator"),
                ('#include "bot/common/held.h"\nHeld held_;\n',
                 '[digital_outputs.gate]\nchannel = 1\n', "actuator"),
                # A config with no output leaves the sources' role.
                ('#include "bot/common/held.h"\nHeld held_;\n',
                 '[sensors.gyro]\ntype = "Pigeon2"\n', "observer"),
                ("talos::TargetLane<M> lane_;\n", "", "producer")):
            with self.subTest(source=source, section=section), \
                    tempfile.TemporaryDirectory() as root:
                for path, text in (
                        ("bot/arm/BUILD", 'talos_cc_node(name = "node")\n'),
                        ("bot/arm/arm.h", source),
                        ("bot/arm/node_test.cc", observer_cases),
                        ("bot/config/robot.toml", manifest),
                        ("bot/config/subsystems/arm.toml",
                         '[subsystem]\nname = "arm"\n'
                         'node = "//bot/arm:node"\n' + section)):
                    os.makedirs(os.path.dirname(os.path.join(root, path)),
                                exist_ok=True)
                    with open(os.path.join(root, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                test = os.path.join(root, "bot", "arm", "node_test.cc")
                self.assertEqual(check_node_matrix.targets(root, ["bot"]),
                                 [(test, role)])
                self.assertEqual(
                    check_node_matrix.targets(root, ["bot/arm/node_test.cc"]),
                    [(test, role)])
                with mock.patch.dict(os.environ,
                                     {"BUILD_WORKSPACE_DIRECTORY": root}), \
                        contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(check_node_matrix.main(["bot"]),
                                     1 if role != "observer" else 0)

    # REQ-SAFE-07: config load takes a subsystem's node from its file's
    # [subsystem] header or top level, else from its defaults file (the
    # entry's `defaults` replacing the header's), and an entry's `node` wins;
    # a single-file config names it in [subsystems.<name>]. Whichever file
    # names the node, a subsystem whose effective config owns a motor makes
    # that node an actuator.
    def test_the_node_is_resolved_the_way_config_load_resolves_it(self):
        names = check_node_matrix.CASES["observer"]
        observer_cases = "".join(f"TEST(Arm, {name}) {ASSERTS}\n"
                                 for name in names.values())
        node = 'node = "//bot/arm:node"\n'
        motor = '[motors.lift]\ncan_id = 10\n'
        defaults = ('[subsystem]\n' + node + 'period_us = 10000\n')
        entry = ('[[subsystems]]\nname = "arm"\n'
                 'path = "subsystems/arm.toml"\n')
        for route, files in (
                ("[subsystem] defaults names the node", {
                    "robot.toml": entry,
                    "subsystems/arm_defaults.toml": defaults,
                    "subsystems/arm.toml":
                        '[subsystem]\nname = "arm"\n'
                        'defaults = "arm_defaults.toml"\n' + motor}),
                ("the entry's defaults names the node", {
                    "robot.toml": entry + 'defaults = "arm_defaults.toml"\n',
                    "arm_defaults.toml": defaults,
                    "subsystems/arm.toml":
                        '[subsystem]\nname = "arm"\n' + motor}),
                ("the defaults file's top level names the node", {
                    "robot.toml": entry,
                    "subsystems/arm_defaults.toml": node,
                    "subsystems/arm.toml":
                        '[subsystem]\nname = "arm"\n'
                        'defaults = "arm_defaults.toml"\n' + motor}),
                ("the subsystem file's top level names the node", {
                    "robot.toml": entry,
                    "subsystems/arm.toml":
                        node + '[subsystem]\nname = "arm"\n' + motor}),
                ("the entry's node overrides the file's", {
                    "robot.toml": entry + node,
                    "subsystems/arm.toml":
                        '[subsystem]\nname = "arm"\n'
                        'node = "//bot/other:node"\n' + motor}),
                ("a single-file [subsystems.arm] table", {
                    "robot.toml": '[subsystems.arm]\n' + node +
                                  '[subsystems.arm.motors.lift]\n'
                                  'can_id = 10\n'})):
            with self.subTest(route=route), \
                    tempfile.TemporaryDirectory() as root:
                for path, text in (
                        ("bot/arm/BUILD", 'talos_cc_node(name = "node")\n'),
                        # Sources the scan reads as an observer's.
                        ("bot/arm/arm.h",
                         '#include "bot/common/held.h"\nHeld held_;\n'),
                        ("bot/arm/node_test.cc", observer_cases)) + tuple(
                            ("bot/config/" + name, text)
                            for name, text in files.items()):
                    os.makedirs(os.path.dirname(os.path.join(root, path)),
                                exist_ok=True)
                    with open(os.path.join(root, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                test = os.path.join(root, "bot", "arm", "node_test.cc")
                self.assertEqual(check_node_matrix.targets(root, ["bot/arm"]),
                                 [(test, "actuator")])

    # REQ-SAFE-07: a C++ matrix test that skips before it asserts anything
    # proves nothing, as a skipped Python test does not; case 12 skipped
    # only under a condition, or a case declared n/a with its reason,
    # stands.
    def test_a_cpp_test_that_always_skips_counts_as_missing(self):
        names = check_node_matrix.CASES["observer"]
        rest = "".join(f"TEST(Obs, {names[case]}) {ASSERTS}\n"
                       for case in (3, 9))
        for first, expected in (
                ("TEST_F(Obs, PublishesFromALiveInput) {\n"
                 "  GTEST_SKIP() << \"later\";\n}\n", [1, 12]),
                ("TEST(Obs, PublishesFromALiveInput) { GTEST_SKIP(); }\n"
                 "// matrix: n/a 1 (publishes nothing of its own)\n", [12]),
                ("TEST_P(Obs, UpdateDoesNotAllocate) {\n"
                 "  if (!Supported()) GTEST_SKIP();\n"
                 "  EXPECT_TRUE(Run());\n}\n", [1])):
            with self.subTest(first=first):
                _, result = check_node_matrix.check(first + rest, "cpp",
                                                    "observer")
                self.assertEqual(sorted(missing(result)), expected)

    # REQ-SAFE-07: a C++ matrix case whose body is empty, or that skips
    # after another statement, asserts nothing and is missing.
    def test_an_empty_cpp_test_or_a_later_skip_counts_as_missing(self):
        rest = "TEST(Obs, StaleInputClearsValidity) { EXPECT_TRUE(Ok()); }\n"
        for first in (
                "TEST(Obs, PublishesFromALiveInput) {}\n",
                "TEST_F(Obs, PublishesFromALiveInput) {\n"
                "  Enable();\n  GTEST_SKIP() << \"later\";\n"
                "  EXPECT_TRUE(Ok());\n}\n"):
            with self.subTest(first=first):
                _, result = check_node_matrix.check(first + rest, "cpp",
                                                    "observer")
                self.assertEqual(sorted(missing(result)), [1, 9, 12])

    # REQ-SAFE-07: a C++ matrix case counts only when the part of it that
    # runs asserts, directly or through a function of the file, and nothing
    # disables or always skips it; an assertion in a helper of the file
    # (bench/main_processor/swerve_module's Driving()) stands, and a skip
    # under a condition leaves case 1 missing
    # (test_a_skip_decided_at_run_time).
    def test_a_cpp_case_counts_only_when_it_runs_and_asserts(self):
        rest = f"TEST(Obs, StaleInputClearsValidity) {ASSERTS}\n"
        case = "PublishesFromALiveInput"
        skipper = "void Later() { GTEST_SKIP() << \"later\"; }\n"
        checker = ("void Inner() { ASSERT_TRUE(Ok()); }\n"
                   "void Check() { Inner(); }\n")
        fixture = ("class Obs : public ::testing::Test {{\n protected:\n"
                   "  void SetUp() override {{ {} }}\n}};\n"
                   "class Derived : public Obs {{}};\n")
        for why, text, counts in (
                ("comments only",
                 f"TEST(Obs, {case}) {{\n  // later\n"
                 "  /* EXPECT_TRUE(x); */\n}",
                 False),
                ("SUCCEED only", f"TEST(Obs, {case}) {{ SUCCEED(); }}", False),
                ("only literal truths",
                 f"TEST(Obs, {case}) {{ Run(); EXPECT_TRUE(true);\n"
                 "  ASSERT_TRUE( 1 ); EXPECT_FALSE(false);\n"
                 "  ASSERT_FALSE(0); }", False),
                ("a literal truth in a helper",
                 "void Check() { EXPECT_TRUE(true); }\n"
                 f"TEST(Obs, {case}) {{ Check(); }}", False),
                ("a value that may be false",
                 f"TEST(Obs, {case}) {{ EXPECT_TRUE(true_value); }}", True),
                ("a no-op", f"TEST(Obs, {case}) {{ (void)0; }}", False),
                ("a declaration and a call that asserts nothing",
                 f"TEST(Obs, {case}) {{ int x = 0; Run(x); }}", False),
                ("a skip under a literal truth",
                 f"TEST(Obs, {case}) {{ if (true) {{ GTEST_SKIP(); }}\n"
                 "  EXPECT_TRUE(Ok()); }", False),
                ("a skip in a bare block",
                 f"TEST(Obs, {case}) {{ {{ GTEST_SKIP(); }}\n"
                 "  EXPECT_TRUE(Ok()); }",
                 False),
                ("a helper that always skips, called first",
                 skipper + f"TEST(Obs, {case}) {{ Later();\n"
                 "  EXPECT_TRUE(Ok()); }",
                 False),
                ("a disabled test",
                 f"TEST(Obs, DISABLED_{case}) {ASSERTS}", False),
                ("a disabled suite", f"TEST(DISABLED_Obs, {case}) {ASSERTS}",
                 False),
                ("inside #if 0",
                 f"#if 0\nTEST(Obs, {case}) {ASSERTS}\n#endif", False),
                ("the #else of an #if 0",
                 f"#if 0\n#else\nTEST(Obs, {case}) {ASSERTS}\n#endif", True),
                ("assertions after a return",
                 f"TEST(Obs, {case}) {{ return;\n"
                 "  EXPECT_TRUE(Ok()); }", False),
                ("a fixture whose SetUp always skips",
                 fixture.format("GTEST_SKIP();")
                 + f"TEST_F(Obs, {case}) {ASSERTS}", False),
                ("a fixture derived from one whose SetUp always skips",
                 fixture.format("GTEST_SKIP();")
                 + f"TEST_F(Derived, {case}) {ASSERTS}", False),
                ("a fixture whose SetUp skips under a condition",
                 fixture.format("if (!Supported()) GTEST_SKIP();")
                 + f"TEST_F(Obs, {case}) {ASSERTS}", False),
                ("an assertion in a helper of the file, two calls deep",
                 checker + f"TEST(Obs, {case}) {{ Enable(); Check(); }}",
                 True),
                ("an assertion in a lambda bound to a name",
                 "const auto check = [](int x) { EXPECT_EQ(x, 1); };\n"
                 f"TEST(Obs, {case}) {{ check(1); }}", True),
                ("a skip in a lambda it does not call",
                 f"TEST(Obs, {case}) {{ auto f = [] {{ GTEST_SKIP(); }};\n"
                 "  EXPECT_TRUE(Ok()); }", True),
                ("a return in a branch",
                 f"TEST(Obs, {case}) {{ if (!Ok()) {{ return; }}\n"
                 "  EXPECT_TRUE(Ok()); }", True)):
            with self.subTest(why):
                _, result = check_node_matrix.check(text + "\n" + rest,
                                                    "cpp", "observer")
                self.assertEqual(1 not in missing(result), counts)

    # REQ-SAFE-07: a Python matrix case counts only when it asserts,
    # directly or through a function of the file, and is not skipped.
    def test_a_python_case_counts_only_when_it_runs_and_asserts(self):
        head = ("import unittest\n"
                "def check(sim):\n    helper(sim)\n"
                "def helper(sim):\n    assert sim\n"
                "def later(case):\n    case.skipTest('later')\n")
        for why, body, counts in (
                ("pass", "        pass\n", False),
                ("a docstring", '        """Later."""\n', False),
                ("return", "        return\n", False),
                ("no assertion", "        self.sim.step(0.1)\n", False),
                ("assertions after a return",
                 "        return\n        self.assertTrue(True)\n", False),
                ("a helper that skips",
                 "        later(self)\n        self.assertTrue(True)\n",
                 False),
                ("only literal truths",
                 "        assert True\n        assert 1\n"
                 "        self.assertTrue(True)\n"
                 "        self.assertFalse(False)\n", False),
                ("an assert statement", "        assert self.sim\n", True),
                ("a unittest assertion",
                 "        self.assertEqual(1, 1)\n", True),
                ("an assertion in a helper of the file, two calls deep",
                 "        check(self.sim)\n", True)):
            with self.subTest(why):
                text = (head + "class ObsTest(unittest.TestCase):\n"
                        "    def test_publishes_from_a_live_input(self):\n"
                        + body)
                _, result = check_node_matrix.check(text, "py", "observer")
                self.assertEqual(1 not in missing(result), counts)
        set_up = (head + "class ObsTest(unittest.TestCase):\n"
                  "    def setUp(self):\n        later(self)\n"
                  "    def test_publishes_from_a_live_input(self):\n"
                  "        assert True\n")
        _, result = check_node_matrix.check(set_up, "py", "observer")
        self.assertIn(1, missing(result))

    # REQ-SAFE-07: a C++ case whose assertions are in a helper of another
    # file counts only when a quoted #include the test reaches resolves to
    # the file holding that helper's body and the body asserts; a helper
    # the lint cannot find, or one a name match alone would pick, is still
    # missing.
    def test_a_cpp_helper_of_an_included_file_counts_only_when_followed(
            self):
        case = "TEST(Obs, PublishesFromALiveInput) { Enable(); Check(); }\n"
        asserting = "inline void Check() { EXPECT_TRUE(Published()); }\n"
        silent = "inline void Check() { Publish(); }\n"
        for why, head, files, counts in (
                ("its header", '#include "pkg/check.h"\n',
                 {"pkg/check.h": asserting}, True),
                ("its header beside the test", '#include "check.h"\n',
                 {"pkg/check.h": asserting}, True),
                ("two hops: a header's helper calls another header's",
                 '#include "pkg/a.h"\n',
                 {"pkg/a.h": '#include "pkg/b.h"\n'
                             "inline void Check() { Inner(); }\n",
                  "pkg/b.h": "inline void Inner() { ASSERT_TRUE(Ok()); }\n"},
                 True),
                ("two hops: the helper in a header's header",
                 '#include "pkg/a.h"\n',
                 {"pkg/a.h": '#include "pkg/check.h"\n',
                  "pkg/check.h": asserting}, True),
                ("a helper that asserts nothing", '#include "pkg/check.h"\n',
                 {"pkg/check.h": silent}, False),
                ("a helper that asserts a literal truth",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h":
                  "inline void Check() { EXPECT_TRUE(true); }\n"}, False),
                ("a helper that always skips", '#include "pkg/check.h"\n',
                 {"pkg/check.h": "inline void Check() { GTEST_SKIP();\n"
                                 "  EXPECT_TRUE(Ok()); }\n"}, False),
                ("the same name in two included headers, one asserting",
                 '#include "pkg/a.h"\n#include "pkg/b.h"\n',
                 {"pkg/a.h": asserting, "pkg/b.h": silent}, False),
                ("the asserting one in a header it does not include",
                 '#include "pkg/b.h"\n',
                 {"pkg/a.h": asserting, "pkg/b.h": silent}, False),
                ("the test file's own helper of that name",
                 '#include "pkg/check.h"\nvoid Check() { Publish(); }\n',
                 {"pkg/check.h": asserting}, False),
                ("the test file's own asserting helper, a header's of that "
                 "name not", '#include "pkg/check.h"\n' + asserting,
                 {"pkg/check.h": silent}, True),
                ("a declaration, its body in a paired source file",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n",
                  "pkg/check.cc": "void Check() { EXPECT_TRUE(Ok()); }\n"},
                 True),
                ("a declaration, its paired source file asserts nothing",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n",
                  "pkg/check.cc": "void Check() { Publish(); }\n"},
                 False),
                ("a declaration, its paired source file skips",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n",
                  "pkg/check.cc": "void Check() { GTEST_SKIP();\n"
                                  "  EXPECT_TRUE(Ok()); }\n"},
                 False),
                ("a declaration, its paired source file lacks the function",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n",
                  "pkg/check.cc": "void Other() { EXPECT_TRUE(Ok()); }\n"},
                 False),
                ("a declaration with no paired source file",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n"},
                 False),
                ("two-hop through a paired source file's include and .cc",
                 '#include "pkg/a.h"\n',
                 {"pkg/a.h": "void Check();\n",
                  "pkg/a.cc": '#include "pkg/b.h"\n'
                              "void Check() { Inner(); }\n",
                  "pkg/b.h": "void Inner();\n",
                  "pkg/b.cc": "void Inner() { ASSERT_TRUE(Ok()); }\n"},
                 True),
                ("an include under a condition, even with an asserting .cc",
                 '#ifdef TALOS_CHECKS\n#include "pkg/check.h"\n#endif\n',
                 {"pkg/check.h": "void Check();\n",
                  "pkg/check.cc": "void Check() { EXPECT_TRUE(Ok()); }\n"},
                 False),
                ("an include that resolves to no file",
                 '#include "pkg/gone.h"\n', {"pkg/check.h": asserting},
                 False),
                ("a commented-out include", '// #include "pkg/check.h"\n',
                 {"pkg/check.h": asserting}, False),
                ("an include under a condition the lint cannot decide",
                 '#ifdef TALOS_CHECKS\n#include "pkg/check.h"\n#endif\n',
                 {"pkg/check.h": asserting}, False),
                ("a header outside the workspace", '#include "../../out.h"\n',
                 {"../out.h": asserting}, False),
                ("only a class member of that name in an included header",
                 '#include "pkg/b.h"\n',
                 {"pkg/b.h": "struct Helper {\n"
                             "  void Check() { EXPECT_TRUE(Published()); }\n"
                             "};\n"}, False),
                ("an out-of-line class member of that name",
                 '#include "pkg/b.h"\n',
                 {"pkg/b.h": "struct Helper { void Check(); };\n"
                             "inline void Helper::Check() {\n"
                             "  EXPECT_TRUE(Published());\n}\n"}, False),
                ("a free declaration beside another header's class member",
                 '#include "pkg/a.h"\n#include "pkg/b.h"\n',
                 {"pkg/a.h": "void Check();\n",
                  "pkg/a.cc": "void Check() { Publish(); }\n",
                  "pkg/b.h": "struct Helper {\n"
                             "  void Check() { EXPECT_TRUE(Published()); }\n"
                             "};\n"}, False),
                ("a declaration-only header beside an asserting header",
                 '#include "pkg/a.h"\n#include "pkg/b.h"\n',
                 {"pkg/a.h": "void Check();\n",
                  "pkg/b.h": asserting}, False),
                ("forward declaration and asserting definition in one header",
                 '#include "pkg/check.h"\n',
                 {"pkg/check.h": "void Check();\n" + asserting}, True)):
            with self.subTest(why):
                status = observer_case(head + case, files)
                self.assertEqual(status == "present", counts)
        # A TEST_F may still call a member of its own fixture (or a base of
        # it) defined in an included header, while an unrelated class's member
        # does not count.
        fixture_files = {
            "pkg/fix.h": (
                "class BaseObs : public ::testing::Test {\n"
                " protected:\n"
                "  void Check() { EXPECT_TRUE(Published()); }\n"
                "};\n"
                "class ObsFixture : public BaseObs {};\n"
                "struct Other {\n"
                "  void Check() { EXPECT_TRUE(Published()); }\n"
                "};\n"
            ),
        }
        self.assertEqual(
            observer_case(
                '#include "pkg/fix.h"\n'
                "TEST_F(ObsFixture, PublishesFromALiveInput) { Check(); }\n",
                fixture_files),
            "present")
        self.assertEqual(
            observer_case(
                '#include "pkg/fix.h"\n'
                "class Unrelated : public ::testing::Test {};\n"
                "TEST_F(Unrelated, PublishesFromALiveInput) { Check(); }\n",
                fixture_files),
            "missing")
        # Fixture method declared in a header and defined out-of-line in its
        # paired .cc counts for TEST_F of that fixture, not plain TEST.
        fixture_cc_files = {
            "pkg/fix.h": (
                "class ObsFixture : public ::testing::Test {\n"
                " protected:\n"
                "  void Check();\n"
                "};\n"
            ),
            "pkg/fix.cc": (
                '#include "pkg/fix.h"\n'
                "void ObsFixture::Check() { EXPECT_TRUE(Published()); }\n"
            ),
        }
        self.assertEqual(
            observer_case(
                '#include "pkg/fix.h"\n'
                "TEST_F(ObsFixture, PublishesFromALiveInput) { Check(); }\n",
                fixture_cc_files),
            "present")
        self.assertEqual(
            observer_case(
                '#include "pkg/fix.h"\n'
                "TEST(Obs, PublishesFromALiveInput) { Check(); }\n",
                fixture_cc_files),
            "missing")
        # Conditional skip inside a paired .cc helper propagates as may skip.
        self.assertEqual(
            observer_case(
                '#include "pkg/check.h"\n' + case,
                {"pkg/check.h": "void Check();\n",
                 "pkg/check.cc": "void Check() { if (cond) GTEST_SKIP();\n"
                                 "  EXPECT_TRUE(Published()); }\n"}),
            "missing")
        # Whitespace or comments between `.` / `->` and a member call must not
        # match an unrelated free function (or `this->` fixture method), while
        # `this -> Check()` on the fixture itself still counts.
        free_check = {"pkg/check.h": "inline void Check() { EXPECT_TRUE(Published()); }\n"}
        for why, call_stmt in (
                ("spaced dot member call", "S s; s . Check();"),
                ("multiline dot member call", "S s; s.\n  Check();"),
                ("spaced arrow member call", "S* s = nullptr; s -> Check();"),
                ("multiline arrow member call", "S* s = nullptr; s->\n  Check();"),
                ("commented dot member call", "S s; s . /* gap */ Check();"),
                ("identifier ending in this arrow call",
                 "S* foo_this = nullptr; foo_this -> Check();")):
            with self.subTest(member_call=why):
                self.assertEqual(
                    observer_case(
                        '#include "pkg/check.h"\n'
                        "struct S { void Check() {} };\n"
                        f"TEST(Obs, PublishesFromALiveInput) {{ {call_stmt} }}\n",
                        free_check),
                    "missing")
        for why, call_stmt, expected in (
                ("spaced this-> fixture call", "this -> Check();", "present"),
                ("multiline this-> fixture call", "this->\n  Check();", "present"),
                ("chained this->s-> member call", "this->s -> Check();", "missing")):
            with self.subTest(this_call=why):
                self.assertEqual(
                    observer_case(
                        "struct S { void Check() {} };\n"
                        "class ObsF : public ::testing::Test {\n"
                        " protected:\n"
                        "  S* s = nullptr;\n"
                        "  void Check() { EXPECT_TRUE(Published()); }\n"
                        "};\n"
                        f"TEST_F(ObsF, PublishesFromALiveInput) {{ {call_stmt} }}\n",
                        {}),
                    expected)

    # REQ-SAFE-07: a Python case whose assertions are in a function of
    # another module counts only when a module-level import resolves to
    # that module's file and the function there asserts and does not skip.
    def test_a_python_helper_of_an_imported_module_counts_only_when_followed(
            self):
        asserting = {"pkg/helpers.py": "def check(case):\n"
                                       "    case.assertTrue(case.published)\n"}
        for why, imports, call, files, counts in (
                ("from-import", "from pkg.helpers import check",
                 "check(self)", asserting, True),
                ("aliased", "from pkg.helpers import check as verify",
                 "verify(self)", asserting, True),
                ("a module from its package", "from pkg import helpers",
                 "helpers.check(self)", asserting, True),
                ("import as", "import pkg.helpers as h", "h.check(self)",
                 asserting, True),
                ("a dotted import", "import pkg.helpers",
                 "pkg.helpers.check(self)", asserting, True),
                ("a relative import", "from .helpers import check",
                 "check(self)", asserting, True),
                ("two hops", "from pkg.helpers import check", "check(self)",
                 {"pkg/helpers.py": "from pkg.inner import inner\n"
                                    "def check(case):\n    inner(case)\n",
                  "pkg/inner.py": "def inner(case):\n"
                                  "    assert case.published\n"}, True),
                ("a function that asserts nothing",
                 "from pkg.helpers import check", "check(self)",
                 {"pkg/helpers.py": "def check(case):\n    case.step()\n"},
                 False),
                ("a function that asserts a literal truth",
                 "from pkg.helpers import check", "check(self)",
                 {"pkg/helpers.py": "def check(case):\n    assert True\n"},
                 False),
                ("a function that skips", "from pkg.helpers import check",
                 "check(self)",
                 {"pkg/helpers.py": "def check(case):\n"
                                    "    case.skipTest('later')\n"
                                    "    assert case.published\n"}, False),
                ("the same name in a module it imports, asserting nothing",
                 "from pkg.other import check", "check(self)",
                 {**asserting, "pkg/other.py": "def check(case):\n"
                                               "    pass\n"}, False),
                ("an import that resolves to no file",
                 "from pkg.gone import check", "check(self)", asserting,
                 False),
                ("a method of a class of the module",
                 "from pkg import helpers", "helpers.Checker.check(self)",
                 {"pkg/helpers.py": "class Checker:\n    def check(case):\n"
                                    "        assert case.published\n"},
                 False),
                ("the file's own function of that name",
                 "from pkg.helpers import check\n"
                 "def check(case):\n    pass", "check(self)", asserting,
                 False)):
            with self.subTest(why):
                text = (f"import unittest\n{imports}\n"
                        "class ObsTest(unittest.TestCase):\n"
                        "    def test_publishes_from_a_live_input(self):\n"
                        f"        {call}\n")
                status = observer_case(text, files, lang="py")
                self.assertEqual(status == "present", counts)

        # Imported Python mixin base classes: self.check() and super().check()
        # follow the base-class MRO (respecting overrides, skips, and setUp).
        mixin_asserting = {
            "pkg/mixins.py": (
                "class CheckMixin:\n"
                "    def check(self):\n"
                "        self.assertTrue(self.published)\n"
            ),
        }
        for why, imports, bases, extra, body, files, counts in (
                ("from-import mixin self.check()",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()", mixin_asserting, True),
                ("module-qualified mixin self.check()",
                 "from pkg import mixins",
                 "mixins.CheckMixin, unittest.TestCase", "",
                 "self.check()", mixin_asserting, True),
                ("relative-import mixin self.check()",
                 "from .mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()", mixin_asserting, True),
                ("two-hop mixin inheritance and helper call",
                 "from pkg.sub import SubMixin",
                 "SubMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/sub.py": "from pkg.base import BaseMixin\n"
                                "class SubMixin(BaseMixin):\n"
                                "    def check(self):\n"
                                "        self.inner()\n",
                  "pkg/base.py": "class BaseMixin:\n"
                                 "    def inner(self):\n"
                                 "        assert self.published\n"},
                 True),
                ("mixin method calls subclass asserting hook",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase",
                 "    def verify(self):\n        assert self.published\n",
                 "self.check()",
                 {"pkg/mixins.py": "class CheckMixin:\n"
                                   "    def check(self):\n"
                                   "        self.verify()\n"},
                 True),
                ("mixin method asserts nothing",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": "class CheckMixin:\n"
                                   "    def check(self):\n"
                                   "        self.step()\n"},
                 False),
                ("mixin method asserts literal truth",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": "class CheckMixin:\n"
                                   "    def check(self):\n"
                                   "        assert True\n"},
                 False),
                ("mixin method skips",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": "class CheckMixin:\n"
                                   "    def check(self):\n"
                                   "        self.skipTest('later')\n"
                                   "        assert self.published\n"},
                 False),
                ("mixin setUp skips",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": "class CheckMixin:\n"
                                   "    def setUp(self):\n"
                                   "        self.skipTest('later')\n"
                                   "    def check(self):\n"
                                   "        assert self.published\n"},
                 False),
                ("mixin decorated with skip",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": "import unittest\n"
                                   "@unittest.skip('later')\n"
                                   "class CheckMixin:\n"
                                   "    def check(self):\n"
                                   "        assert self.published\n"},
                 False),
                ("subclass overrides mixin check with no-op",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase",
                 "    def check(self):\n        pass\n",
                 "self.check()", mixin_asserting, False),
                ("subclass override delegates via super().check()",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase",
                 "    def check(self):\n        super().check()\n",
                 "self.check()", mixin_asserting, True),
                ("mixin not in bases does not count",
                 "from pkg.mixins import CheckMixin",
                 "unittest.TestCase", "",
                 "self.check()", mixin_asserting, False),
                ("diamond MRO: Right's no-op overrides Base's assert",
                 "from pkg.diamond import Left, Right",
                 "Left, Right, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/diamond.py": (
                     "class Base:\n    def check(self):\n"
                     "        assert self.published\n"
                     "class Left(Base):\n    pass\n"
                     "class Right(Base):\n    def check(self):\n"
                     "        pass\n")},
                 False),
                ("duplicate def in mixin: last no-op overrides earlier assert",
                 "from pkg.mixins import CheckMixin",
                 "CheckMixin, unittest.TestCase", "",
                 "self.check()",
                 {"pkg/mixins.py": (
                     "class CheckMixin:\n"
                     "    def check(self):\n        assert self.published\n"
                     "    def check(self):\n        pass\n")},
                 False)):
            with self.subTest(mixin=why):
                text = (f"import unittest\n{imports}\n"
                        f"class ObsTest({bases}):\n"
                        f"{extra}"
                        "    def test_publishes_from_a_live_input(self):\n"
                        f"        {body}\n")
                status = observer_case(text, files, lang="py")
                self.assertEqual(status == "present", counts)

    # REQ-SAFE-07: a C++ case counts only when a test of its name is
    # compiled on each host a talOS build runs on (Linux and macOS): one
    # under a condition the lint cannot decide, or for one platform alone,
    # is missing.
    def test_a_cpp_case_counts_only_when_compiled_on_every_host(self):
        case = f"TEST(Obs, PublishesFromALiveInput) {ASSERTS}\n"
        for why, text, counts in (
                ("unconditional", case, True),
                ("the #else of an #if 0", f"#if 0\n#else\n{case}#endif\n",
                 True),
                ("the #else of an #if 1", f"#if 1\n#else\n{case}#endif\n",
                 False),
                ("Linux only", f"#if defined(__linux__)\n{case}#endif\n",
                 False),
                ("Linux, and a macOS twin",
                 f"#if defined(__linux__)\n{case}#endif\n"
                 f"#ifdef __APPLE__\n{case}#endif\n", True),
                ("Linux, else a twin", f"#ifdef __linux__\n{case}#else\n"
                                       f"{case}#endif\n", True),
                ("not macOS, elif macOS",
                 f"#if !defined(__APPLE__)\n{case}"
                 f"#elif defined(__APPLE__)\n{case}#endif\n", True),
                ("a build macro", f"#if TALOS_FEATURE\n{case}#endif\n",
                 False),
                ("the #else of a build macro",
                 f"#ifdef TALOS_FEATURE\n#else\n{case}#endif\n", False),
                ("a compound condition, else a twin",
                 f"#if defined(__linux__) && !defined(TALOS_X)\n{case}"
                 f"#else\n{case}#endif\n", False),
                ("a continued condition",
                 "#if defined(__linux__) || \\\n    defined(__APPLE__)\n"
                 f"{case}#endif\n", False),
                ("nested: a build macro inside Linux, else a twin",
                 f"#ifdef __linux__\n#if TALOS_X\n{case}#endif\n#else\n"
                 f"{case}#endif\n", False),
                ("nested: a literal truth inside Linux, else a twin",
                 f"#ifdef __linux__\n#if 1\n{case}#endif\n#else\n"
                 f"{case}#endif\n", True)):
            with self.subTest(why):
                _, result = check_node_matrix.check(text, "cpp", "observer")
                self.assertEqual(result[1][0] == "present", counts)

    # REQ-SAFE-07, read as tools/trace.py reads run-time skips (REQ-DEV-45):
    # a case whose test may skip on a condition decided at run time is
    # missing, but for case 12 (REQ-RT-06, P1), which a build that cannot
    # count allocations skips: it counts, marked "may skip". A skip that
    # always runs leaves no case.
    def test_a_skip_decided_at_run_time(self):
        maybe = "void Maybe() { if (Slow()) { GTEST_SKIP(); } }\n"
        later = "  auto later = [] { GTEST_SKIP(); };\n"
        for why, head, body, status in (
                ("no skip", "", "", "present"),
                ("a skip under an always-true constant",
                 "constexpr bool kAlways = true;\n",
                 "  if (kAlways) GTEST_SKIP();\n", "may skip"),
                ("a skip in a loop", "",
                 "  for (int i = 0; i < 1; ++i) {\n    GTEST_SKIP();\n  }\n",
                 "may skip"),
                # Read as compiled, as the lint read it before.
                ("a skip on a guarded line", "",
                 "#ifdef TALOS_SLOW\n  GTEST_SKIP();\n#endif\n", "missing"),
                ("a skip under a condition on a guarded line", "",
                 "#ifdef TALOS_SLOW\n  if (Slow()) GTEST_SKIP();\n#endif\n",
                 "may skip"),
                ("a helper that may skip", maybe, "  Maybe();\n", "may skip"),
                ("a named lambda that skips, called under a condition", "",
                 later + "  if (Slow()) later();\n", "may skip"),
                ("a named lambda that skips, never called", "", later,
                 "present"),
                ("a skip on macOS alone", "",
                 "#ifdef __APPLE__\n  GTEST_SKIP();\n#endif\n", "missing")):
            for case, name in ((1, "PublishesFromALiveInput"),
                               (12, "UpdateDoesNotAllocate")):
                with self.subTest(why, case=case):
                    _, result = check_node_matrix.check(
                        f"{head}TEST(Obs, {name}) {{\n{body}"
                        "  EXPECT_TRUE(Ok());\n}\n", "cpp", "observer")
                    expected = ("missing" if status == "may skip"
                                and case != 12 else status)
                    self.assertEqual(result[case][0], expected)
        # A skip after the assertions: they ran, but the case reports
        # skipped, so it counts as never run (as trace.py reads it).
        _, result = check_node_matrix.check(
            "TEST(Obs, PublishesFromALiveInput) {\n  EXPECT_TRUE(Ok());\n"
            "  GTEST_SKIP();\n}\n", "cpp", "observer")
        self.assertIn(1, missing(result))


if __name__ == "__main__":
    unittest.main()
