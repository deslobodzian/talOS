"""The talos_messages field-name lint (descriptor_gen lint) on fixtures.

bad.fbs mixes fields without a unit suffix with every exempt kind (bool,
enum, enum array, struct, struct array) and suffixed numbers; only the
unsuffixed numbers may be reported. good.fbs embeds included.fbs's
unsuffixed struct: a file answers for its own declarations only.
"""

import ast
import json
import os
import re
import shutil
import subprocess
import tempfile
import types
import unittest

from python.runfiles import runfiles

_RUNFILES = runfiles.Create()


def _path(env):
    return _RUNFILES.Rlocation(os.environ[env])


def _lint(env, file):
    return subprocess.run(
        [_path("TALOS_DESCRIPTOR_GEN"), "lint", _path(env), file],
        capture_output=True, text=True, check=False)


def _reported(stderr):
    """{Struct.field} names the lint reported."""
    return set(re.findall(r"lint_test\.(\w+\.\w+)", stderr))


class _StarlarkFail(AssertionError):
    """Raised by the mock Starlark `fail()` builtin."""


class _ElemsToList(ast.NodeTransformer):
    """Rewrites Starlark's `str.elems()` into Python's `list(str)`."""

    def visit_Call(self, node):
        self.generic_visit(node)
        if (isinstance(node.func, ast.Attribute)
                and node.func.attr == "elems"
                and not node.args
                and not node.keywords):
            return ast.copy_location(
                ast.Call(
                    func=ast.Name(id="list", ctx=ast.Load()),
                    args=[node.func.value],
                    keywords=[],
                ),
                node,
            )
        return node


def _load_contract_bzl():
    """Evaluates talOS/build/contract.bzl, its sibling .bzl modules, and real
    tools/sync_manifest.bzl with lightweight Starlark stubs so macros and rule
    implementations can be executed directly."""
    recorded = {}
    loaded_modules = {}

    def make_recorder(kind):
        def _record(**kwargs):
            recorded.setdefault(kind, []).append(kwargs)
        return _record

    class _Depset(list):
        def to_list(self):
            return list(self)

    def _make_depset(direct=(), transitive=()):
        items = _Depset(direct)
        for dep in transitive:
            items.extend(dep)
        return items

    class _FakeLabel(str):
        def __new__(cls, raw, package="test_pkg", name=None, repo_name="",
                    workspace_root=""):
            obj = super().__new__(cls, raw)
            obj.package = package
            obj.name = name if name is not None else raw.rsplit(":", 1)[-1]
            obj.repo_name = repo_name
            obj.workspace_root = workspace_root
            return obj

        def same_package_label(self, name):
            return _FakeLabel(
                f"//{self.package}:{name}",
                package=self.package,
                name=name,
                repo_name=self.repo_name,
                workspace_root=self.workspace_root,
            )

    def _parse_label(raw):
        if raw.startswith("//"):
            body = raw[2:]
            pkg, _, name = body.partition(":")
            if not name:
                name = pkg.rsplit("/", 1)[-1]
            return _FakeLabel(raw, package=pkg, name=name)
        if raw.startswith("@"):
            repo, _, rest = raw.lstrip("@").partition("//")
            pkg, _, name = rest.partition(":")
            if not name:
                name = pkg.rsplit("/", 1)[-1] or repo
            return _FakeLabel(raw, package=pkg, name=name, repo_name=repo)
        return _FakeLabel(f"//test_pkg:{raw}", package="test_pkg", name=raw)

    class _Rule:
        def __init__(self, implementation, attrs):
            self.implementation = implementation
            self.attrs = attrs

        def __call__(self, **kwargs):
            recorded.setdefault(self.implementation.__name__, []).append(kwargs)

    class _Attr:
        def __getattr__(self, kind):
            return lambda **kwargs: {"kind": kind, **kwargs}

    class _Native:
        def package_name(self):
            return "test_pkg"

        def package_relative_label(self, name):
            return _parse_label(name)

        def genrule(self, **kwargs):
            recorded.setdefault("genrule", []).append(kwargs)

    contract_path = _path("TALOS_CONTRACT_BZL")
    build_dir = os.path.dirname(contract_path)

    def _base_env():
        return {
            "DefaultInfo": lambda **kwargs: types.SimpleNamespace(**kwargs),
            "Label": _parse_label,
            "attr": _Attr(),
            "depset": _make_depset,
            "fail": lambda msg: (_ for _ in ()).throw(_StarlarkFail(msg)),
            "json": types.SimpleNamespace(encode=json.dumps),
            "native": _Native(),
            "provider": lambda **_kw: (lambda **f: types.SimpleNamespace(**f)),
            "rule": lambda implementation, attrs=None, **_kw: _Rule(
                implementation, attrs or {}),
            "select": lambda d: d,
            "struct": lambda **kwargs: types.SimpleNamespace(**kwargs),
        }

    def _exec_bzl(file_path, key):
        if key in loaded_modules:
            return loaded_modules[key]
        mod_env = _base_env()
        mod_env["load"] = _make_load(mod_env)
        with open(file_path, "r", encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=file_path)
        tree = _ElemsToList().visit(tree)
        ast.fix_missing_locations(tree)
        exec(compile(tree, file_path, "exec"), mod_env)  # noqa: S102
        loaded_modules[key] = mod_env
        return mod_env

    def _bind(target_env, source_env, symbols, aliases, check_public=False):
        pairs = [(sym, sym) for sym in symbols] + list(aliases.items())
        for local_name, orig_name in pairs:
            if check_public and orig_name.startswith("_"):
                raise AssertionError(
                    f"Starlark forbids loading private symbol {orig_name!r}"
                )
            target_env[local_name] = source_env[orig_name]

    def _make_load(target_env):
        def _load(bzl, *symbols, **aliases):
            if bzl == "//tools:sync_manifest.bzl":
                sync_env = _exec_bzl(_path("TALOS_SYNC_MANIFEST_BZL"), bzl)
                _bind(target_env, sync_env, symbols, aliases, check_public=True)
                return
            if bzl.startswith(":") and bzl.endswith(".bzl"):
                sibling_path = os.path.join(build_dir, bzl[1:])
                sibling_env = _exec_bzl(sibling_path, bzl)
                _bind(target_env, sibling_env, symbols, aliases, check_public=True)
                return
            pairs = [(sym, sym) for sym in symbols] + list(aliases.items())
            for local_name, orig_name in pairs:
                if orig_name == "STAMP_ATTRS":
                    target_env[local_name] = {}
                elif orig_name == "DEFAULT_INCLUDE_PATHS":
                    target_env[local_name] = []
                elif orig_name in ("PyInfo", "maybe_stamp"):
                    target_env[local_name] = lambda *a, **kw: None
                else:
                    target_env[local_name] = make_recorder(orig_name)

        return _load

    env = _exec_bzl(contract_path, ":contract.bzl")
    return env, recorded, loaded_modules


def _lint_fbs(fbs_text, extra_files=None):
    """Compiles an inline lint_test/case.fbs schema and runs descriptor_gen lint."""
    with tempfile.TemporaryDirectory() as tmp:
        pkg_dir = os.path.join(tmp, "lint_test")
        out_dir = os.path.join(tmp, "out")
        os.makedirs(pkg_dir)
        os.makedirs(out_dir)
        for rel, content in (extra_files or {}).items():
            extra_path = os.path.join(pkg_dir, rel)
            os.makedirs(os.path.dirname(extra_path), exist_ok=True)
            with open(extra_path, "w", encoding="utf-8") as f:
                f.write(content)
        fbs_path = os.path.join(pkg_dir, "case.fbs")
        with open(fbs_path, "w", encoding="utf-8") as f:
            f.write(fbs_text)
        flatc = subprocess.run(
            [_path("TALOS_FLATC"), "--binary", "--schema",
             "--bfbs-filenames", tmp, "-I", tmp, "-o", out_dir, fbs_path],
            capture_output=True, text=True, check=False)
        if flatc.returncode != 0:
            raise AssertionError(f"flatc failed: {flatc.stderr}")
        return subprocess.run(
            [_path("TALOS_DESCRIPTOR_GEN"), "lint",
             os.path.join(out_dir, "case.bfbs"), "//lint_test/case.fbs"],
            capture_output=True, text=True, check=False)


class FieldNameLintTest(unittest.TestCase):
    # REQ-CONTRACT-08
    def test_unsuffixed_numbers_fail_and_exempt_kinds_pass(self):
        result = _lint("TALOS_LINT_BAD", "//lint_test/bad.fbs")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(_reported(result.stderr),
                         {"Bad.speed_bad", "Bad.count", "Bad.samples_bad"})

    def test_suffixed_struct_passes(self):
        result = _lint("TALOS_LINT_GOOD", "//lint_test/good.fbs")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_included_struct_fails_in_its_own_file(self):
        result = _lint("TALOS_LINT_INCLUDED", "//lint_test/included.fbs")
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(_reported(result.stderr), {"Included.raw"})

    # REQ-CONTRACT-08
    def test_valid_field_names_pass(self):
        result = _lint_fbs("""
            namespace lint_test;
            enum Mode : ubyte { OFF, ON }
            struct Inner { width_m:float; }
            struct Valid {
              x_m:double;
              y_m:double;
              z_m:double;
              q_w:double;
              v_mps:double;
              a_mps2:double;
              x_std_m:double;
              y_err_rad:double;
              module0:Inner;
              slot0_v:double;
              pose2d:Inner;
              accel_mps2:double;
              ok:bool;
              x:bool;
              mode:Mode;
            }
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")

    # REQ-CONTRACT-08
    def test_non_lower_snake_case_fields_fail(self):
        result = _lint_fbs("""
            namespace lint_test;
            enum Mode : ubyte { OFF, ON }
            struct BadCase {
              Position_m:double;
              camelCase:bool;
              ModeField:Mode;
              bad__name_m:double;
              _leading_m:double;
              trailing_m_:double;
              flag_:bool;
              position_m:double;
              valid:bool;
            }
        """)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(
            _reported(result.stderr),
            {
                "BadCase.Position_m",
                "BadCase.camelCase",
                "BadCase.ModeField",
                "BadCase.bad__name_m",
                "BadCase._leading_m",
                "BadCase.trailing_m_",
                "BadCase.flag_",
            },
        )
        self.assertIn("must be lower snake_case", result.stderr)

    # REQ-CONTRACT-08
    def test_digit_segment_fields_fail(self):
        result = _lint_fbs("""
            namespace lint_test;
            struct Inner { width_m:float; }
            struct BadDigit {
              module_0:Inner;
              motor_1_v:double;
              sensor_2_ok:bool;
              samples_0_m:[float:2];
              module0:Inner;
              slot0_v:double;
              accel_mps2:double;
            }
        """)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(
            _reported(result.stderr),
            {
                "BadDigit.module_0",
                "BadDigit.motor_1_v",
                "BadDigit.sensor_2_ok",
                "BadDigit.samples_0_m",
            },
        )
        self.assertIn("'_<digit>'", result.stderr)
        self.assertNotIn("end every numeric field with a unit suffix",
                         result.stderr)

    # REQ-CONTRACT-08
    def test_interior_one_letter_before_unit_suffix_fails(self):
        result = _lint_fbs("""
            namespace lint_test;
            struct BadOneLetter {
              std_x_m:double;
              err_y_rad:double;
              pos_z_mps2:double;
              a_b_m:double;
              arr_x_v:[float:2];
              flag_a_id:bool;
              x_m:double;
              y_m:double;
              z_m:double;
              q_w:double;
              v_mps:double;
              x_std_m:double;
              y_err_rad:double;
            }
        """)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(
            _reported(result.stderr),
            {
                "BadOneLetter.std_x_m",
                "BadOneLetter.err_y_rad",
                "BadOneLetter.pos_z_mps2",
                "BadOneLetter.a_b_m",
                "BadOneLetter.arr_x_v",
                "BadOneLetter.flag_a_id",
            },
        )
        self.assertIn("one-letter word before its unit suffix", result.stderr)
        self.assertNotIn("end every numeric field with a unit suffix",
                         result.stderr)

    # REQ-CONTRACT-08
    def test_pascal_case_struct_and_enum_names_pass(self):
        result = _lint_fbs("""
            namespace lint_test;
            enum ControlMode : ubyte { NEUTRAL, VOLTAGE, VELOCITY }
            struct Pose2d {
              x_m:double;
              y_m:double;
            }
            struct MotorTarget {
              mode:ControlMode;
              pose:Pose2d;
              velocity_rps:double;
            }
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr, "")

    # REQ-CONTRACT-08
    def test_non_pascal_case_struct_and_enum_names_fail(self):
        result = _lint_fbs(
            """
            include "lint_test/included_enum.fbs";
            namespace lint_test;
            enum bad_enum : ubyte { OFF, ON }
            enum Bad_Enum : ubyte { A, B }
            enum ControlMode : ubyte { NEUTRAL, VOLTAGE }
            struct bad_name {
              x_m:double;
            }
            struct Bad_Struct {
              x_m:double;
            }
            struct Pose2d {
              x_m:double;
              mode:bad_enum;
              ext:IncludedBadEnum;
              ext_bad:included_bad_enum;
            }
            struct MotorTarget {
              mode:ControlMode;
              pose:Pose2d;
            }
            """,
            extra_files={
                "included_enum.fbs": """
                    namespace lint_test;
                    enum IncludedBadEnum : ubyte { X }
                    enum included_bad_enum : ubyte { Y }
                """,
            },
        )
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: lint_test.bad_name must be "
            "PascalCase (talOS/NAMING.md)\n",
            result.stderr,
        )
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: lint_test.Bad_Struct must "
            "be PascalCase (talOS/NAMING.md)\n",
            result.stderr,
        )
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: lint_test.bad_enum must be "
            "PascalCase (talOS/NAMING.md)\n",
            result.stderr,
        )
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: lint_test.Bad_Enum must be "
            "PascalCase (talOS/NAMING.md)\n",
            result.stderr,
        )
        self.assertNotIn("ControlMode", result.stderr)
        self.assertNotIn("Pose2d", result.stderr)
        self.assertNotIn("MotorTarget", result.stderr)
        self.assertNotIn("included_bad_enum", result.stderr)

    # REQ-CONTRACT-08
    def test_unqualified_struct_and_enum_names(self):
        good = _lint_fbs("""
            enum ControlMode : ubyte { OFF, ON }
            struct Pose2d { x_m:double; mode:ControlMode; }
        """)
        self.assertEqual(good.returncode, 0, good.stderr)

        bad = _lint_fbs("""
            enum bad_enum : ubyte { OFF, ON }
            struct bad_name { x_m:double; mode:bad_enum; }
        """)
        self.assertEqual(bad.returncode, 1, bad.stderr)
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: bad_name must be "
            "PascalCase (talOS/NAMING.md)\n",
            bad.stderr,
        )
        self.assertIn(
            "talos_messages: //lint_test/case.fbs: bad_enum must be "
            "PascalCase (talOS/NAMING.md)\n",
            bad.stderr,
        )


class TalosMessagesMacroContractTest(unittest.TestCase):
    # REQ-CONTRACT-08
    def test_talos_messages_enforces_check_topics_at_load(self):
        env, recorded, _ = _load_contract_bzl()
        talos_messages = env["talos_messages"]

        # Valid topics pass.
        talos_messages(
            name="good_msgs",
            srcs=["good.fbs"],
            topics={
                "state": "/intake/state",
                "teleop_target": "/intake/target/teleop",
            },
            include_prefix="lint_test",
        )
        self.assertEqual(len(recorded["cc_library"]), 1)

        # Malformed topics and keys must fail inside talos_messages itself
        # (deleting `_check_topics(topics)` from talos_messages fails here).
        bad_cases = [
            {"bad": "/drive/state"},        # owner abbreviation
            {"bad": "/intake_out/state"},   # owner direction suffix
            {"bad": "/hw/state/vel"},       # qualifier abbreviation
            {"bad": "/intake/pose"},        # invalid role
            {"BadKey": "/intake/state"},    # non-snake_case topic key
            {"foo__bar": "/intake/state"},  # doubled underscore in topic key
            {"foo_": "/intake/state"},      # trailing underscore in topic key
            {"café": "/intake/state"},      # non-ASCII topic key
            {"foo_1": "/intake/state", "foo1": "/intake/status"},  # C++ kFoo1 collision
        ]
        for topics in bad_cases:
            with self.subTest(topics=topics):
                with self.assertRaises(_StarlarkFail):
                    talos_messages(
                        name="bad_msgs",
                        srcs=["good.fbs"],
                        topics=topics,
                        include_prefix="lint_test",
                    )

    # REQ-CONTRACT-08
    def test_talos_messages_wires_and_executes_descriptor_gen_lint(self):
        env, recorded, modules = _load_contract_bzl()
        talos_messages = env["talos_messages"]
        messages_env = modules[":messages.bzl"]
        talos_bfbs_rule = messages_env["_talos_bfbs"]

        # Verify talos_messages instantiates _talos_bfbs and wires its output
        # into both the C++ library (via _talos_cc_descriptors) and the Python
        # library (via _flatc_py_tree).
        talos_messages(
            name="lint_pkg",
            srcs=["bad.fbs", "good.fbs", "included.fbs"],
            include_prefix="lint_test",
        )
        bfbs_calls = recorded.get("_talos_bfbs_impl", [])
        self.assertEqual(len(bfbs_calls), 1)
        bfbs_name = bfbs_calls[0]["name"]
        self.assertEqual(bfbs_calls[0]["srcs"],
                         ["bad.fbs", "good.fbs", "included.fbs"])
        self.assertEqual(bfbs_calls[0]["include_prefix"], "lint_test")

        cc_desc_calls = recorded.get("_talos_cc_descriptors_impl", [])
        self.assertEqual(len(cc_desc_calls), 1)
        self.assertEqual(cc_desc_calls[0]["bfbs"], ":" + bfbs_name)
        cc_lib_calls = recorded.get("cc_library", [])
        self.assertEqual(len(cc_lib_calls), 1)
        self.assertIn(":" + cc_desc_calls[0]["name"], cc_lib_calls[0]["hdrs"])

        py_tree_calls = recorded.get("_flatc_py_tree_impl", [])
        self.assertEqual(len(py_tree_calls), 1)
        self.assertEqual(py_tree_calls[0]["bfbs"], ":" + bfbs_name)
        py_lib_calls = recorded.get("py_library", [])
        self.assertEqual(len(py_lib_calls), 1)
        self.assertIn(":" + py_tree_calls[0]["name"], py_lib_calls[0]["deps"])

        # Verify _talos_bfbs binds _gen to //talOS/build:descriptor_gen.
        self.assertEqual(talos_bfbs_rule.attrs["_gen"]["default"],
                         "//talOS/build:descriptor_gen")

        # Execute _talos_bfbs_impl and actually run its emitted shell command
        # with real flatc and real descriptor_gen against bad/good/included.fbs.
        # Deleting `"$5" lint "$4" "//$3"` from _talos_bfbs_impl makes bad.fbs
        # exit 0 and fails this test.
        with tempfile.TemporaryDirectory() as raw_tmp:
            tmp = os.path.realpath(raw_tmp)
            tree_dir = os.path.join(tmp, "tree")
            os.makedirs(os.path.join(tree_dir, "lint_test"))
            out_dir = os.path.join(tmp, "out")
            os.makedirs(out_dir)

            src_files = []
            for env_key, basename in (
                ("TALOS_LINT_BAD_FBS", "bad.fbs"),
                ("TALOS_LINT_GOOD_FBS", "good.fbs"),
                ("TALOS_LINT_INCLUDED_FBS", "included.fbs"),
            ):
                dst = os.path.join(tree_dir, "lint_test", basename)
                shutil.copyfile(_path(env_key), dst)
                src_files.append(types.SimpleNamespace(
                    basename=basename, path=dst))

            actions = []

            class _FakeActions:
                def declare_file(self, rel):
                    full = os.path.join(out_dir, rel)
                    os.makedirs(os.path.dirname(full), exist_ok=True)
                    return types.SimpleNamespace(path=full)

                def run_shell(self, **kwargs):
                    actions.append(kwargs)

            schemas_provider = messages_env["_TalosMessagesInfo"]
            gen_exec = types.SimpleNamespace(path=_path("TALOS_DESCRIPTOR_GEN"))
            flatc_exec = types.SimpleNamespace(path=_path("TALOS_FLATC"))
            ctx = types.SimpleNamespace(
                label=types.SimpleNamespace(name=bfbs_name),
                attr=types.SimpleNamespace(
                    schemas={schemas_provider: types.SimpleNamespace(
                        tree=types.SimpleNamespace(path=tree_dir))},
                    include_prefix="lint_test",
                ),
                files=types.SimpleNamespace(srcs=src_files),
                executable=types.SimpleNamespace(
                    _flatc=flatc_exec, _gen=gen_exec),
                actions=_FakeActions(),
            )
            talos_bfbs_rule.implementation(ctx)
            self.assertEqual(len(actions), 3)

            by_stem = {}
            for action in actions:
                self.assertIn(gen_exec, action["tools"])
                out_path = action["outputs"][0].path
                stem = os.path.basename(out_path).removesuffix(".bfbs")
                by_stem[stem] = (action, out_path)

            bad_action, _ = by_stem["bad"]
            bad_res = subprocess.run(
                ["bash", "-c", bad_action["command"], "talos_bfbs",
                 *bad_action["arguments"]],
                capture_output=True, text=True, check=False)
            self.assertEqual(bad_res.returncode, 1, bad_res.stderr)
            self.assertEqual(_reported(bad_res.stderr),
                             {"Bad.speed_bad", "Bad.count", "Bad.samples_bad"})

            good_action, good_out = by_stem["good"]
            good_res = subprocess.run(
                ["bash", "-c", good_action["command"], "talos_bfbs",
                 *good_action["arguments"]],
                capture_output=True, text=True, check=False)
            self.assertEqual(good_res.returncode, 0, good_res.stderr)
            self.assertTrue(os.path.isfile(good_out))

            inc_action, _ = by_stem["included"]
            inc_res = subprocess.run(
                ["bash", "-c", inc_action["command"], "talos_bfbs",
                 *inc_action["arguments"]],
                capture_output=True, text=True, check=False)
            self.assertEqual(inc_res.returncode, 1, inc_res.stderr)
            self.assertEqual(_reported(inc_res.stderr), {"Included.raw"})


class TalosBundleManifestGateContractTest(unittest.TestCase):
    # REQ-CONTRACT-19
    def test_talos_bundle_wires_and_executes_manifest_freshness_check(self):
        env, recorded, modules = _load_contract_bzl()
        talos_bundle = env["talos_bundle"]
        bundle_env = modules[":bundle.bzl"]
        bundle_rule = bundle_env["_talos_bundle"]
        default_info = bundle_env["DefaultInfo"]

        # talos_bundle derives the sibling `<stem>_manifest.bzl` label and
        # binds `_manifest_sync` to //tools:sync_manifest.
        talos_bundle(
            name="bot_bundle",
            config="robot.toml",
            nodes=["//bot/intake:node"],
            config_files=["subsystems/intake.toml"],
        )
        bundle_calls = recorded.get("_talos_bundle_impl", [])
        self.assertEqual(len(bundle_calls), 1)
        self.assertEqual(bundle_calls[0]["config"], "robot.toml")
        self.assertEqual(bundle_calls[0]["manifest"],
                         "//test_pkg:robot_manifest.bzl")
        self.assertEqual(bundle_rule.attrs["_manifest_sync"]["default"],
                         "//tools:sync_manifest")
        self.assertEqual(bundle_rule.attrs["_resolve"]["default"],
                         "//talOS/configuration:resolve")

        with tempfile.TemporaryDirectory() as raw_tmp:
            tmp = os.path.realpath(raw_tmp)
            os.makedirs(os.path.join(tmp, "bot", "subsystems"))
            os.makedirs(os.path.join(tmp, "out"))
            with open(os.path.join(tmp, "bot", "BUILD"), "w",
                      encoding="utf-8") as f:
                f.write("")
            with open(os.path.join(tmp, "bot", "robot.toml"), "w",
                      encoding="utf-8") as f:
                f.write(
                    '[robot]\nname = "bot"\n\n'
                    '[[subsystems]]\nname = "intake"\n'
                    'path = "subsystems/intake.toml"\n'
                )
            with open(os.path.join(tmp, "bot", "subsystems", "intake.toml"),
                      "w", encoding="utf-8") as f:
                f.write(
                    '[subsystem]\nname = "intake"\n'
                    'node = "//bot/intake:node"\n'
                )
            with open(os.path.join(tmp, "bot", "robot_manifest.bzl"), "w",
                      encoding="utf-8") as f:
                f.write("NODES = []\nCONFIG_FILES = []\n")

            shell_actions = []
            run_actions = []

            class _FakeActions:
                def declare_file(self, rel):
                    rel_path = os.path.join("out", rel)
                    os.makedirs(
                        os.path.dirname(os.path.join(tmp, rel_path)),
                        exist_ok=True,
                    )
                    return types.SimpleNamespace(
                        path=rel_path, short_path=rel_path)

                def declare_directory(self, rel):
                    rel_path = os.path.join("out", rel)
                    os.makedirs(os.path.join(tmp, rel_path), exist_ok=True)
                    return types.SimpleNamespace(
                        path=rel_path, short_path=rel_path)

                def write(self, output, content, is_executable=False):
                    full = os.path.join(tmp, output.path)
                    with open(full, "w", encoding="utf-8") as out_f:
                        out_f.write(content)
                    if is_executable:
                        os.chmod(full, 0o755)

                def run_shell(self, **kwargs):
                    shell_actions.append(kwargs)

                def run(self, **kwargs):
                    run_actions.append(kwargs)

            class _FakeRunfiles:
                def __init__(self, files=()):
                    self.files = env["depset"](files)

                def merge(self, other):
                    return _FakeRunfiles(list(self.files) + list(other.files))

            sync_tool_abs = os.path.abspath(_path("TALOS_SYNC_MANIFEST"))
            sync_tool_rel = os.path.relpath(sync_tool_abs, tmp)
            sync_tool_ftr = types.SimpleNamespace(
                executable=types.SimpleNamespace(path=sync_tool_rel))
            resolve_exec = types.SimpleNamespace(path="bin/resolve")
            resolve_ftr = types.SimpleNamespace(executable=resolve_exec)
            builder_ftr = types.SimpleNamespace(
                executable=types.SimpleNamespace(path="bin/bundle_builder"))
            launcher_exec = types.SimpleNamespace(
                path="bin/launcher", short_path="bin/launcher")
            launcher_rf = _FakeRunfiles()
            launcher_ftr = types.SimpleNamespace(
                executable=launcher_exec, repo_mapping_manifest=None)

            config_file = types.SimpleNamespace(
                path="bot/robot.toml", short_path="bot/robot.toml",
                is_source=True)
            manifest_file = types.SimpleNamespace(
                path="bot/robot_manifest.bzl",
                short_path="bot/robot_manifest.bzl")
            sub_file = types.SimpleNamespace(
                path="bot/subsystems/intake.toml",
                short_path="bot/subsystems/intake.toml", is_source=True)

            ctx = types.SimpleNamespace(
                label=types.SimpleNamespace(name="bot_bundle"),
                file=types.SimpleNamespace(
                    config=config_file,
                    manifest=manifest_file,
                    studio_webroot=None,
                ),
                files=types.SimpleNamespace(config_files=[sub_file]),
                executable=types.SimpleNamespace(
                    launcher=launcher_exec, _resolve=resolve_exec),
                attr=types.SimpleNamespace(
                    config=types.SimpleNamespace(
                        label=types.SimpleNamespace(workspace_root="")),
                    launcher={default_info: types.SimpleNamespace(
                        default_runfiles=launcher_rf,
                        files_to_run=launcher_ftr,
                    )},
                    nodes=[],
                    studio_bridge=None,
                    studio_webroot=None,
                    assets={},
                    apparent_repos={},
                    testonly=False,
                    _manifest_sync={default_info: types.SimpleNamespace(
                        files_to_run=sync_tool_ftr)},
                    _resolve={default_info: types.SimpleNamespace(
                        files_to_run=resolve_ftr)},
                    _builder={default_info: types.SimpleNamespace(
                        files_to_run=builder_ftr)},
                ),
                actions=_FakeActions(),
                runfiles=lambda files=(): _FakeRunfiles(files),
            )

            bundle_rule.implementation(ctx)

            # Real manifest_freshness_stamp must emit TalosManifestCheck, and
            # its stamp must gate both _resolve_config and TalosBundle.
            check_actions = [
                a for a in shell_actions
                if a.get("mnemonic") == "TalosManifestCheck"
            ]
            resolve_actions = [
                a for a in shell_actions
                if a.get("mnemonic") == "TalosResolveConfig"
            ]
            bundle_actions = [
                a for a in run_actions
                if a.get("mnemonic") == "TalosBundle"
            ]
            self.assertEqual(len(check_actions), 1)
            self.assertEqual(len(resolve_actions), 1)
            self.assertEqual(len(bundle_actions), 1)

            check_action = check_actions[0]
            resolve_action = resolve_actions[0]
            bundle_action = bundle_actions[0]

            stamp = check_action["outputs"][0]
            self.assertTrue(stamp.path.endswith("bot_bundle.manifest_current"))
            self.assertIn(sync_tool_ftr, check_action["tools"])
            self.assertIn(config_file, check_action["inputs"])
            self.assertIn(manifest_file, check_action["inputs"])
            self.assertIn(sub_file, check_action["inputs"])

            resolved = resolve_action["outputs"][0]
            self.assertIn(stamp, resolve_action["inputs"])
            self.assertIn(stamp, bundle_action["inputs"])
            self.assertIn(resolved, bundle_action["inputs"])

            # Execute TalosManifestCheck's emitted shell command against the
            # stale manifest: must exit nonzero, print the regenerate command,
            # and create no stamp.
            clean_env = {
                k: v for k, v in os.environ.items()
                if k != "BUILD_WORKSPACE_DIRECTORY"
            }
            stamp_full = os.path.join(tmp, stamp.path)
            stale_res = subprocess.run(
                ["bash", "-c", check_action["command"], "TalosManifestCheck",
                 *check_action["arguments"]],
                cwd=tmp, env=clean_env, capture_output=True, text=True,
                check=False,
            )
            self.assertNotEqual(stale_res.returncode, 0, stale_res.stderr)
            self.assertIn(
                "bazel run //tools:sync_manifest -- bot/robot.toml",
                stale_res.stderr,
            )
            self.assertFalse(os.path.exists(stamp_full))

            # Regenerating the manifest makes the exact same action exit 0 and
            # produce the stamp file.
            regen = subprocess.run(
                [sync_tool_abs, "bot/robot.toml"],
                cwd=tmp, env=clean_env, capture_output=True, text=True,
                check=False,
            )
            self.assertEqual(regen.returncode, 0, regen.stderr)
            fresh_res = subprocess.run(
                ["bash", "-c", check_action["command"], "TalosManifestCheck",
                 *check_action["arguments"]],
                cwd=tmp, env=clean_env, capture_output=True, text=True,
                check=False,
            )
            self.assertEqual(fresh_res.returncode, 0, fresh_res.stderr)
            self.assertTrue(os.path.isfile(stamp_full))


class TalosRobotMacroContractTest(unittest.TestCase):
    def test_contract_facade_reexports_all_public_symbols(self):
        env, _, _ = _load_contract_bzl()
        expected = (
            "TALOS_TOPIC_ABBREVIATIONS",
            "TALOS_TOPIC_DIRECTION_SUFFIXES",
            "TALOS_TOPIC_ROLES",
            "TalosNodeInfo",
            "talos_bundle",
            "talos_cc_node",
            "talos_cc_shared_node",
            "talos_graph_test",
            "talos_messages",
            "talos_node",
            "talos_py_node",
            "talos_robot",
            "talos_sim",
            "talos_sim_test",
            "talos_topic_problem",
        )
        for sym in expected:
            self.assertIn(sym, env, f"missing re-export: {sym}")

    def test_talos_robot_wires_bundle_graph_test_and_sim(self):
        env, recorded, _ = _load_contract_bzl()
        env["talos_robot"](
            name="bot",
            config="robot.toml",
            nodes=["//bot/intake:node"],
            config_files=["subsystems/intake.toml"],
            sim_data=["//talOS/simulation:sim_gateway"],
            studio_bridge="//studio/bridge:studio_bridge",
            studio_webroot="//studio:web_dist",
            graph_test_tags=["no_asan"],
            testonly=True,
        )
        bundle_calls = recorded.get("_talos_bundle_impl", [])
        self.assertEqual(len(bundle_calls), 1)
        self.assertEqual(bundle_calls[0]["name"], "bot_bundle")
        self.assertEqual(
            [str(n) for n in bundle_calls[0]["nodes"]],
            ["//talOS/bridge:hardware_node", "//bot/intake:node"],
        )
        self.assertEqual(bundle_calls[0]["config_files"], ["subsystems/intake.toml"])
        self.assertEqual(bundle_calls[0]["studio_bridge"], "//studio/bridge:studio_bridge")
        self.assertEqual(bundle_calls[0]["studio_webroot"], "//studio:web_dist")
        self.assertTrue(bundle_calls[0]["testonly"])

        py_tests = recorded.get("py_test", [])
        self.assertEqual(len(py_tests), 1)
        self.assertEqual(py_tests[0]["name"], "bot_graph_test")
        self.assertEqual(py_tests[0]["tags"], ["no_asan"])
        self.assertTrue(py_tests[0]["testonly"])

        py_bins = recorded.get("py_binary", [])
        self.assertEqual(len(py_bins), 1)
        self.assertEqual(py_bins[0]["name"], "bot_sim")
        self.assertTrue(py_bins[0]["testonly"])
        sim_data_strs = [str(d) for d in py_bins[0]["data"]]
        self.assertIn("//talOS/simulation:sim_gateway", sim_data_strs)
        self.assertIn("//studio/bridge:studio_bridge", sim_data_strs)
        self.assertIn("//studio:web_dist", sim_data_strs)


if __name__ == "__main__":
    unittest.main()
