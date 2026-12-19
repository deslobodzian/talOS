"""Fail-closed unit tests for check_layers `--cli-allowlist` (AGENTS.md#hard-boundaries)."""

import io
import os
import tempfile
import unittest

from tools import check_layers


def _run(file_map, cli_envelope_files=frozenset(), exempt_test_files=None):
    buf = io.StringIO()
    failures = check_layers.run_source_checks(
        sorted(file_map),
        lambda p: file_map[p],
        exempt_cli_files={},
        out=buf,
        cli_envelope_files=cli_envelope_files,
        exempt_test_files=exempt_test_files,
    )
    return failures, buf.getvalue()


_MONITOR_CC = (
    '#include "talOS/devices/target.h"\n'
    '#include "talOS/node/node.h"\n'
    'using Env = talos::TargetEnvelope<int>;\n'
)

_MONITOR_BUILD = (
    'load("@rules_cc//cc:cc_binary.bzl", "cc_binary")\n'
    'cc_binary(name = "monitor", srcs = ["monitor.cc"])\n'
)


class CliAllowlistTest(unittest.TestCase):

    def test_allows_standalone_cc_binary_target_envelope(self):
        files = {
            "main_processor/drivetrain/BUILD": _MONITOR_BUILD,
            "main_processor/drivetrain/monitor.cc": _MONITOR_CC,
        }
        # Fails without allowlist.
        failures, out = _run(files)
        self.assertEqual(failures, 1, out)
        self.assertIn("TargetEnvelope", out)
        # Passes when explicitly allowlisted as standalone cc_binary.
        failures, out = _run(
            files, cli_envelope_files={"main_processor/drivetrain/monitor.cc"})
        self.assertEqual(failures, 0, out)

    def test_still_forbids_allow_untargeted_outputs_and_private_headers(self):
        files = {
            "main_processor/drivetrain/BUILD": _MONITOR_BUILD,
            "main_processor/drivetrain/monitor.cc": (
                _MONITOR_CC + "void f() { AllowUntargetedOutputs(); }\n"
            ),
        }
        failures, out = _run(
            files, cli_envelope_files={"main_processor/drivetrain/monitor.cc"})
        self.assertEqual(failures, 1, out)
        self.assertIn("AllowUntargetedOutputs", out)

        files["main_processor/drivetrain/monitor.cc"] = (
            '#include "talOS/ipc/subscriber.h"\n' + _MONITOR_CC
        )
        failures, out = _run(
            files, cli_envelope_files={"main_processor/drivetrain/monitor.cc"})
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/ipc/subscriber.h", out)

    def test_refuses_node_library_header_and_cross_package_targets(self):
        # talos_cc_node cannot be allowlisted.
        node_build = (
            'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
            'talos_cc_node(name = "node", srcs = ["monitor.cc"])\n'
        )
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": node_build,
             "main_processor/drivetrain/monitor.cc": _MONITOR_CC},
            cli_envelope_files={"main_processor/drivetrain/monitor.cc"},
        )
        self.assertGreater(failures, 0, out)
        self.assertIn("talos_cc_node", out)

        # Dual-use in both cc_binary and cc_library fails closed.
        dual_build = (
            _MONITOR_BUILD +
            'cc_library(name = "lib", srcs = ["monitor.cc"])\n'
        )
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": dual_build,
             "main_processor/drivetrain/monitor.cc": _MONITOR_CC},
            cli_envelope_files={"main_processor/drivetrain/monitor.cc"},
        )
        self.assertGreater(failures, 0, out)
        self.assertIn("cc_library", out)

        # Header files are never allowed.
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": _MONITOR_BUILD,
             "main_processor/drivetrain/monitor.h": _MONITOR_CC},
            cli_envelope_files={"main_processor/drivetrain/monitor.h"},
        )
        self.assertGreater(failures, 0, out)
        self.assertIn(".cc/.cpp", out)

    def test_refuses_stale_missing_and_non_constant_srcs(self):
        # Stale: allowlisted cc_binary without TargetEnvelope fails.
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": _MONITOR_BUILD,
             "main_processor/drivetrain/monitor.cc": '#include "talOS/node/node.h"\n'},
            cli_envelope_files={"main_processor/drivetrain/monitor.cc"},
        )
        self.assertEqual(failures, 1, out)
        self.assertIn("STALE", out)

        # Missing file fails closed.
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": _MONITOR_BUILD},
            cli_envelope_files={"main_processor/drivetrain/missing.cc"},
        )
        self.assertEqual(failures, 1, out)

        # Non-constant glob on cc_library in same package fails closed.
        glob_build = (
            _MONITOR_BUILD +
            'cc_library(name = "lib", srcs = glob(["*.cc"]))\n'
        )
        failures, out = _run(
            {"main_processor/drivetrain/BUILD": glob_build,
             "main_processor/drivetrain/monitor.cc": _MONITOR_CC},
            cli_envelope_files={"main_processor/drivetrain/monitor.cc"},
        )
        self.assertGreater(failures, 0, out)
        self.assertIn("non-constant", out)

    def test_load_cli_allowlist_parsing_and_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            ok = os.path.join(tmp, "ok.txt")
            with open(ok, "w", encoding="utf-8") as fh:
                fh.write("# header\n\nmain_processor/drivetrain/monitor.cc  # CLI\n")
            self.assertEqual(
                check_layers.load_cli_allowlist(ok),
                frozenset({"main_processor/drivetrain/monitor.cc"}),
            )
            for bad_text in (
                "../escape.cc\n",
                "/abs/path.cc\n",
                "a.cc b.cc\n",
                "a.cc\na.cc\n",
            ):
                bad = os.path.join(tmp, "bad.txt")
                with open(bad, "w", encoding="utf-8") as fh:
                    fh.write(bad_text)
                with self.assertRaises(ValueError):
                    check_layers.load_cli_allowlist(bad)

    # REQ-SAFE-27, REQ-CONTRACT-16: in-repo frc/ wiring (default monitor CLI
    # allowlist, narrow sim parity test header exemption, removed mujoco
    # field_glb exemption, and frc/ layer mapping).
    def test_frc_default_cli_parity_test_and_mapping_rules(self):
        self.assertIn("frc/drivetrain/monitor.cc",
                      check_layers.DEFAULT_CLI_ENVELOPE_FILES)
        failures, out = _run(
            {"frc/drivetrain/BUILD": _MONITOR_BUILD,
             "frc/drivetrain/monitor.cc": _MONITOR_CC},
            cli_envelope_files=check_layers.DEFAULT_CLI_ENVELOPE_FILES,
        )
        self.assertEqual(failures, 0, out)

        parity_path = "frc/simulation/swerve_dynamics_parity_test.cc"
        parity_src = (
            '#include "talOS/hardware/messages.h"\n'
            '#include "talOS/hardware/sim_physics.h"\n'
        )
        # Rejected without the in-repo parity test exemption (standalone mode).
        failures, out = _run({parity_path: parity_src})
        self.assertEqual(failures, 2, out)
        # Allowed with SIM_PARITY_TEST_INCLUDES.
        failures, out = _run(
            {parity_path: parity_src},
            exempt_test_files=check_layers.SIM_PARITY_TEST_INCLUDES,
        )
        self.assertEqual(failures, 0, out)
        # Unlisted forbidden header still fails.
        failures, out = _run(
            {parity_path: parity_src + '#include "talOS/rtms/ring.h"\n'},
            exempt_test_files=check_layers.SIM_PARITY_TEST_INCLUDES,
        )
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/rtms/ring.h", out)
        # Stale header exemption fails closed.
        failures, out = _run(
            {parity_path: '#include "talOS/hardware/messages.h"\n'},
            exempt_test_files=check_layers.SIM_PARITY_TEST_INCLUDES,
        )
        self.assertEqual(failures, 1, out)
        self.assertIn("STALE", out)
        # Non-test file or NEVER_EXEMPT_INCLUDES fails closed.
        failures, out = _run(
            {"frc/simulation/prod.cc": parity_src},
            exempt_test_files={
                "frc/simulation/prod.cc": frozenset({"talOS/hardware/sim_physics.h"})
            },
        )
        self.assertGreater(failures, 0, out)
        self.assertIn("*_test.cc", out)
        failures, out = _run(
            {parity_path: '#include "talOS/node/access.h"\n'},
            exempt_test_files={
                parity_path: frozenset({"talOS/node/access.h"})
            },
        )
        self.assertGreater(failures, 0, out)
        self.assertIn("NEVER_EXEMPT_INCLUDES", out)

        # field_glb moved to frc/simulation:field_glb, so mujoco:field_glb is
        # no longer allowlisted in Starlark.
        failures, out = _run({
            "frc/field/BUILD": (
                'py_binary(name = "gen", srcs = ["gen.py"], '
                'deps = ["//talOS/simulation/mujoco:field_glb"])\n'
            ),
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/simulation/mujoco:field_glb", out)

        # Layer mapping accepts frc/* BUILD files and rejects old talOS/trajectory.
        buf = io.StringIO()
        self.assertEqual(
            check_layers.run_layer_mapping_checks(
                ["talOS/node/BUILD", "frc/drivetrain/BUILD",
                 "frc/kinematics/BUILD", "frc/trajectory/BUILD"],
                out=buf,
            ),
            0, buf.getvalue(),
        )
        buf = io.StringIO()
        self.assertEqual(
            check_layers.run_layer_mapping_checks(
                ["talOS/node/BUILD", "talOS/trajectory/BUILD"], out=buf
            ),
            1, buf.getvalue(),
        )

    # REQ-CONTRACT-15: frc/ exposes libraries only (no non-testonly node rules).
    def test_frc_forbids_non_testonly_node_rules(self):
        # testonly = True fixture nodes remain permitted.
        failures, out = _run({
            "frc/integration/BUILD": (
                'load("//talOS/build:contract.bzl", "talos_cc_node", "talos_py_node")\n'
                'talos_cc_node(name = "drv", testonly = True, srcs = ["drv.cc"], node_name = "drivetrain")\n'
                'talos_py_node(name = "pe", testonly = True, main = "pe.py", class_name = "PE", node_name = "pe")\n'
            ),
            "frc/integration/drv.cc": "int x = 0;\n",
            "frc/integration/pe.py": "class PE: pass\n",
        })
        self.assertEqual(failures, 0, out)

        # Production talos_cc_node / talos_py_node / aliased load fail closed.
        for label, build_text in (
            ("cc_node",
             'load("//talOS/build:contract.bzl", "talos_cc_node")\n'
             'talos_cc_node(name = "node", srcs = ["d.cc"], node_name = "d")\n'),
            ("py_node_false",
             'load("//talOS/build:contract.bzl", "talos_py_node")\n'
             'talos_py_node(name = "node", testonly = False, main = "p.py", class_name = "P", node_name = "p")\n'),
            ("aliased_load",
             'load("//talOS/build:contract.bzl", my_node = "talos_cc_node")\n'
             'my_node(name = "node", srcs = ["d.cc"], node_name = "d")\n'),
        ):
            with self.subTest(label=label):
                failures, out = _run({"frc/drivetrain/BUILD": build_text})
                self.assertEqual(failures, 1, out)
                self.assertIn("non-testonly", out)


if __name__ == "__main__":
    unittest.main()
