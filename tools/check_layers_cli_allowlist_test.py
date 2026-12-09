"""Fail-closed unit tests for check_layers `--cli-allowlist` (RULES.md 8)."""

import io
import os
import tempfile
import unittest

from tools import check_layers


def _run(file_map, cli_envelope_files=frozenset()):
    buf = io.StringIO()
    failures = check_layers.run_source_checks(
        sorted(file_map),
        lambda p: file_map[p],
        exempt_cli_files={},
        out=buf,
        cli_envelope_files=cli_envelope_files,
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


if __name__ == "__main__":
    unittest.main()
