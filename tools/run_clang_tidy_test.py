"""Unit tests for tools/run_clang_tidy.py header includer selection and main()."""

import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from unittest import mock

from tools import run_clang_tidy


def _run_main_in_repo(files, db_fn, changed, *, fake_run=None, cwd_link=None):
    """Create a temp repo with `files` and `compile_commands.json` and run main()."""
    with tempfile.TemporaryDirectory() as tmp:
        root = os.path.realpath(os.path.join(tmp, "repo"))
        os.makedirs(root, exist_ok=True)
        for rel, text in files.items():
            os.makedirs(os.path.join(root, os.path.dirname(rel)), exist_ok=True)
            with open(os.path.join(root, rel), "w", encoding="utf-8") as f:
                f.write(text)
        with open(os.path.join(root, "compile_commands.json"), "w", encoding="utf-8") as f:
            json.dump(db_fn(root), f)

        def listing(*args):
            return changed if args[0] == "diff" else [
                rel for rel in files if rel.endswith((".h", ".cc"))
            ]

        if fake_run is None:
            fake_run = lambda cmd, **_: subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

        patches = [
            mock.patch.object(sys, "argv", ["run_clang_tidy.py", "HEAD~1"]),
            mock.patch.object(run_clang_tidy, "git", side_effect=listing),
            mock.patch.object(subprocess, "run", side_effect=fake_run),
        ]
        if cwd_link is not None:
            link_root = os.path.join(tmp, cwd_link)
            os.symlink(root, link_root)
            patches.append(mock.patch.object(os, "getcwd", return_value=link_root))

        saved_cwd = os.getcwd()
        os.chdir(root)
        out = io.StringIO()
        try:
            with redirect_stdout(out):
                for p in patches:
                    p.start()
                try:
                    rc = run_clang_tidy.main()
                finally:
                    for p in reversed(patches):
                        p.stop()
        finally:
            os.chdir(saved_cwd)
    return rc, out.getvalue()


class SelectIncludersTest(unittest.TestCase):
    def test_production_header_prefers_production_includers(self):
        includers = {
            "talOS/bridge/foo.h": {
                "talOS/bridge/foo_test.cc",
                "talOS/bridge/foo.cc",
                "talOS/launcher/launcher.cc",
            },
        }
        tus = set(includers["talOS/bridge/foo.h"])
        found, fallback = run_clang_tidy.select_includers("talOS/bridge/foo.h", includers, tus)
        self.assertEqual(found, ["talOS/bridge/foo.cc", "talOS/launcher/launcher.cc"])
        self.assertFalse(fallback)

    def test_production_header_with_only_test_includers_falls_back(self):
        includers = {
            "talOS/bridge/in_process_gateway.h": {
                "talOS/bridge/node_test_support.h",
                "talOS/bridge/in_process_gateway_test.cc",
            },
            "talOS/bridge/node_test_support.h": {
                "talOS/bridge/node_test.cc",
                "talOS/other/integration_test.cc",
            },
        }
        tus = {
            "talOS/bridge/in_process_gateway_test.cc",
            "talOS/bridge/node_test.cc",
            "talOS/other/integration_test.cc",
        }
        found, fallback = run_clang_tidy.select_includers(
            "talOS/bridge/in_process_gateway.h", includers, tus
        )
        self.assertEqual(
            found,
            [
                "talOS/bridge/in_process_gateway_test.cc",
                "talOS/bridge/node_test.cc",
                "talOS/other/integration_test.cc",
            ],
        )
        self.assertTrue(fallback)

    def test_production_header_with_transitive_production_includer_skips_test_fallback(self):
        includers = {
            "talOS/bridge/detail.h": {"talOS/bridge/detail_test.cc", "talOS/bridge/api.h"},
            "talOS/bridge/api.h": {"talOS/bridge/node.cc"},
        }
        found, fallback = run_clang_tidy.select_includers(
            "talOS/bridge/detail.h",
            includers,
            {"talOS/bridge/detail_test.cc", "talOS/bridge/node.cc"},
        )
        self.assertEqual(found, ["talOS/bridge/node.cc"])
        self.assertFalse(fallback)

    def test_test_header_selects_test_includers_without_fallback_flag(self):
        found, fallback = run_clang_tidy.select_includers(
            "talOS/bridge/testing.h",
            {"talOS/bridge/testing.h": {"talOS/bridge/node_test.cc"}},
            {"talOS/bridge/node_test.cc"},
        )
        self.assertEqual(found, ["talOS/bridge/node_test.cc"])
        self.assertFalse(fallback)

    def test_unincluded_header_returns_empty(self):
        self.assertEqual(
            run_clang_tidy.select_includers("talOS/bridge/orphan.h", {}, {"talOS/bridge/node.cc"}),
            ([], False),
        )

    def test_fallback_respects_tus_per_header_limit(self):
        tests = {f"talOS/bridge/t{i}_test.cc" for i in range(6)}
        found, fallback = run_clang_tidy.select_includers(
            "talOS/bridge/in_process_gateway.h",
            {"talOS/bridge/in_process_gateway.h": tests},
            tests,
            limit=4,
        )
        self.assertEqual(len(found), 4)
        self.assertTrue(fallback)


class MainSymlinkRootTest(unittest.TestCase):
    def test_symlinked_cwd_matches_realpath_compile_commands(self):
        src_rel = "talOS/bridge/foo.cc"
        seen_cmds = []

        def fake_run(cmd, **_):
            seen_cmds.append(cmd)
            return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

        rc, out = _run_main_in_repo(
            {".bazelignore": "", src_rel: "int foo() { return 0; }\n"},
            lambda root: [{"directory": root, "file": src_rel}],
            [src_rel],
            fake_run=fake_run,
            cwd_link="link_repo",
        )
        self.assertEqual(rc, 0, out)
        self.assertEqual(len(seen_cmds), 1, out)
        self.assertEqual(seen_cmds[0][-1], src_rel)


class MainHeaderFilterTest(unittest.TestCase):
    def test_changed_header_outside_header_filter_fails(self):
        files = {
            ".bazelignore": "",
            ".clang-tidy": "Checks: '-*'\nHeaderFilterRegex: '^((\\./)?(talOS|studio/bridge)/)'\n",
            "talOS/a.h": "",
            "talOS/a.cc": '#include "talOS/a.h"\n',
            "studio/other/b.h": "",
            "studio/other/b.cc": '#include "studio/other/b.h"\n',
            "third_party/c.h": "",
            "controller_processor/rio/d.h": "",
        }
        rc, out = _run_main_in_repo(
            files,
            lambda root: [{"directory": root, "file": rel} for rel in files if rel.endswith(".cc")],
            ["talOS/a.h", "studio/other/b.h", "third_party/c.h", "controller_processor/rio/d.h"],
        )
        errors = [line for line in out.splitlines() if line.startswith("::error")]
        self.assertEqual(len(errors), 1, out)
        self.assertIn("file=studio/other/b.h::", errors[0])
        self.assertIn("HeaderFilterRegex", errors[0])
        self.assertEqual(rc, 1, out)

    def test_unincluded_header_outside_header_filter_still_fails(self):
        rc, out = _run_main_in_repo(
            {
                ".bazelignore": "",
                ".clang-tidy": "Checks: '-*'\nHeaderFilterRegex: '^((\\./)?talOS/)'\n",
                "studio/other/orphan.h": "",
            },
            lambda _: [],
            ["studio/other/orphan.h"],
        )
        self.assertEqual(rc, 1, out)
        self.assertIn("::error file=studio/other/orphan.h::", out)


class MainBuiltEntriesTest(unittest.TestCase):
    BUILT = "k8-fastbuild"
    UNBUILT = "k8-fastbuild-ST-0123456789ab"

    @staticmethod
    def entry(root, rel, cfg, *extra):
        obj = f"bazel-out/{cfg}/bin/talOS/x/_objs/x/{os.path.basename(rel)}.o"
        return {"directory": root, "file": rel, "arguments": ["clang", *extra, "-c", rel, "-o", obj]}

    def run_main(self, files, db, changed):
        analysed = {}

        def tidy(cmd, **_):
            with open(os.path.join(cmd[cmd.index("-p") + 1], "compile_commands.json"),
                      encoding="utf-8") as f:
                entries = json.load(f)
            analysed[cmd[-1]] = [
                e["arguments"][-1].split("/")[1]
                for e in entries if e["file"] == cmd[-1]
            ]
            return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

        rc, out = _run_main_in_repo(files, db, changed, fake_run=tidy)
        return rc, analysed, out

    def outputs(self):
        return {
            ".bazelignore": "",
            ".clang-tidy": "Checks: '-*'\nHeaderFilterRegex: '^((\\./)?talOS/)'\n",
            f"bazel-out/{self.BUILT}/bin/talOS/x/gen.h": "",
            f"bazel-out/{self.UNBUILT}/bin/talOS/x/_objs/x/"
            "a.cc.o.hedron.compile-commands.headers": "[]",
        }

    # REQ-DEV-25: clang-tidy reads only compilation database entries Bazel
    # built; a changed file left with no such entry fails the run by name.
    def test_file_is_analysed_only_through_its_built_entry(self):
        rc, analysed, out = self.run_main(
            {**self.outputs(), "talOS/x/a.cc": ""},
            lambda root: [
                self.entry(root, "talOS/x/a.cc", self.BUILT),
                self.entry(root, "talOS/x/a.cc", self.UNBUILT),
            ],
            ["talOS/x/a.cc"],
        )
        self.assertEqual(rc, 0, out)
        self.assertEqual(analysed, {"talOS/x/a.cc": [self.BUILT]}, out)

    # REQ-DEV-25: a changed source or header with no built entry fails by name.
    def test_file_with_no_built_entry_fails_by_name(self):
        files = {
            **self.outputs(),
            "talOS/x/a.cc": "",
            "talOS/x/b.cc": "",
            "talOS/x/c.h": "",
            "talOS/x/d.cc": '#include "talOS/x/c.h"\n',
        }
        missing_dir = f"bazel-out/{self.BUILT}/bin/talOS/y/_virtual_includes/y"
        rc, analysed, out = self.run_main(
            files,
            lambda root: [
                self.entry(root, "talOS/x/a.cc", self.UNBUILT),
                self.entry(root, "talOS/x/b.cc", self.BUILT, f"-I{missing_dir}"),
                self.entry(root, "talOS/x/d.cc", self.UNBUILT),
            ],
            ["talOS/x/a.cc", "talOS/x/b.cc", "talOS/x/c.h"],
        )
        self.assertEqual(rc, 1, out)
        self.assertEqual(analysed, {}, out)
        errors = sorted(line for line in out.splitlines() if line.startswith("::error"))
        self.assertEqual(len(errors), 3, out)
        for rel, line in zip(["talOS/x/a.cc", "talOS/x/b.cc", "talOS/x/c.h"], errors):
            self.assertIn(f"file={rel}::", line)
            self.assertIn("no built compile entry", line)


if __name__ == "__main__":
    unittest.main()
