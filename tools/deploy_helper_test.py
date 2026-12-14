"""Direct unit tests for `tools/deploy_helper.py` and `deploy.sh` helper wiring.

Covers every subcommand (`select-bundle`, `path-contains`, `warm-up`,
`copy-bundle`, `boot-check`, `ensure-logs-dir`, `logs`, `fetch`), Python 3.9
syntax enforcement, isolated-mode (`-I`) safety, and `tools/deploy.sh`'s
fail-closed diagnostic when `deploy_helper.py` is absent beside it.
"""

from __future__ import annotations

import ast
import contextlib
import io
import json
import os
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

try:
    from tools import deploy_helper
except ModuleNotFoundError:
    _TOOLS_DIR = os.path.dirname(os.path.realpath(__file__))
    if _TOOLS_DIR not in sys.path:
        sys.path.insert(0, _TOOLS_DIR)
    import deploy_helper  # type: ignore[no-redef]


def _locate_tool(name: str) -> str:
    try:
        from python.runfiles import runfiles  # type: ignore[import-not-found]

        rf = runfiles.Create()
        if rf is not None:
            for repo in ("_main", "talos"):
                found = rf.Rlocation(f"{repo}/tools/{name}")
                if found and os.path.isfile(found):
                    return found
    except Exception:
        pass
    direct = os.path.join(os.path.dirname(os.path.realpath(__file__)), name)
    if os.path.isfile(direct):
        return direct
    raise FileNotFoundError(f"could not locate tools/{name}")


def _put(path: str, content: str, mode: int | None = None) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(content)
    if mode is not None:
        os.chmod(path, mode)


class DeployHelperTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.deploy_sh = _locate_tool("deploy.sh")
        cls.helper_py = _locate_tool("deploy_helper.py")

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _capture_main(self, argv: list[str]) -> tuple[int, str, str]:
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                rc = deploy_helper.main(argv)
            except SystemExit as exc:
                if isinstance(exc.code, int):
                    rc = exc.code
                else:
                    if exc.code:
                        err.write(str(exc.code) + "\n")
                    rc = 1
        return rc, out.getvalue(), err.getvalue()

    # REQ-OPS-56
    def test_strict_python_3_9_syntax_and_stdlib_only(self) -> None:
        with open(self.helper_py, encoding="utf-8") as handle:
            source = handle.read()
        tree = ast.parse(source, filename=self.helper_py, feature_version=(3, 9))
        # Ensure zero non-stdlib imports (no third-party or sibling tools imports).
        stdlib_names = set(getattr(sys, "stdlib_module_names", ()))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split(".")[0]
                    if stdlib_names:
                        self.assertIn(top, stdlib_names, f"non-stdlib import: {alias.name}")
                    self.assertNotEqual(top, "tools")
            elif isinstance(node, ast.ImportFrom):
                self.assertEqual(node.level, 0, "relative import not allowed under python3 -I")
                if node.module:
                    top = node.module.split(".")[0]
                    if stdlib_names:
                        self.assertIn(top, stdlib_names, f"non-stdlib import: {node.module}")
                    self.assertNotEqual(top, "tools")

    def test_cli_usage_and_argument_errors(self) -> None:
        for argv in (
            [],
            ["nonexistent"],
            ["select-bundle", "only-one"],
            ["path-contains", "only-one"],
            ["warm-up", "only-one"],
            ["copy-bundle", "only-one"],
            ["boot-check"],
            ["boot-check", "--bogus"],
            ["ensure-logs-dir", "only-one"],
            ["logs", "too", "few"],
            ["fetch", "too", "few"],
        ):
            with self.subTest(argv=argv):
                rc, _, err = self._capture_main(argv)
                self.assertEqual(rc, 2)
                self.assertIn("deploy: error:", err)

    # REQ-OPS-50
    def test_select_bundle_atomically_creates_and_replaces_directory_symlinks(self) -> None:
        dir_a = os.path.join(self.tmp, "bundle_a")
        dir_b = os.path.join(self.tmp, "bundle_b")
        os.makedirs(dir_a)
        os.makedirs(dir_b)
        link = os.path.join(self.tmp, "current")

        rc, _, err = self._capture_main(["select-bundle", dir_a, link])
        self.assertEqual(rc, 0, err)
        self.assertEqual(os.readlink(link), dir_a)

        rc, _, err = self._capture_main(["select-bundle", dir_b, link])
        self.assertEqual(rc, 0, err)
        self.assertEqual(os.readlink(link), dir_b)
        # No leftover temporary symlink files.
        self.assertEqual(sorted(os.listdir(self.tmp)), ["bundle_a", "bundle_b", "current"])

    # REQ-OPS-53
    def test_path_contains_handles_prefix_boundaries_and_symlinks(self) -> None:
        outer = os.path.join(self.tmp, "test_root")
        inside = os.path.join(outer, "sub", "prefix")
        sibling = os.path.join(self.tmp, "test_root_extra", "prefix")
        escape_link = os.path.join(outer, "escape")
        outside = os.path.join(self.tmp, "outside")
        for path in (inside, sibling, outside):
            os.makedirs(path)
        os.symlink(outside, escape_link)

        self.assertEqual(self._capture_main(["path-contains", outer, outer])[0], 0)
        self.assertEqual(self._capture_main(["path-contains", outer, inside])[0], 0)
        self.assertEqual(self._capture_main(["path-contains", outer, sibling])[0], 1)
        self.assertEqual(self._capture_main(["path-contains", outer, escape_link])[0], 1)

    def _make_warm_up_bundle(
        self,
        name: str,
        *,
        manifest: str | None = None,
        scripts: dict[str, str] | None = None,
    ) -> str:
        bundle = os.path.join(self.tmp, name)
        _put(os.path.join(bundle, "config", "robot.toml"), "[robot]\n")
        default_scripts = {
            "bin/alpha": "#!/bin/sh\nexit 0\n",
            "studio/studio_bridge": "#!/bin/sh\nexit 0\n",
            "launcher": "#!/bin/sh\nexit 0\n",
        }
        if scripts:
            default_scripts.update(scripts)
        for rel, body in default_scripts.items():
            _put(os.path.join(bundle, rel), body, 0o755)
        if manifest is None:
            manifest = (
                'bundle_version = 1\n'
                'config_path = "config/robot.toml"\n'
                '[studio]\n'
                'bridge = "studio/studio_bridge"\n'
                'webroot = "studio/webroot"\n'
                '[[nodes]]\n'
                'name = "alpha"\n'
                'binary = "bin/alpha"\n'
            )
        if manifest != "__OMIT__":
            _put(os.path.join(bundle, "bundle_manifest.toml"), manifest)
        return bundle

    # REQ-OPS-47
    def test_warm_up_happy_path_and_env_isolation(self) -> None:
        env_dump = os.path.join(self.tmp, "alpha_env.txt")
        bundle = self._make_warm_up_bundle(
            "ok_bundle",
            scripts={
                "bin/alpha": (
                    "#!/bin/sh\n"
                    f'printf "%s|%s|%s\\n" "$PYTHONDONTWRITEBYTECODE" "${{PYTHONPATH:-}}" "$*" > "{env_dump}"\n'
                    "exit 0\n"
                ),
            },
        )
        ticks = iter([10.0, 10.5])
        with mock.patch.dict(os.environ, {"PYTHONPATH": "/should/be/stripped"}):
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                rc = deploy_helper.run_warm_up(
                    bundle, "15", platform_name="linux", monotonic=lambda: next(ticks),
                    install_signals=False,
                )
        self.assertEqual(rc, 0, err.getvalue())
        self.assertIn("deploy: warmed 3 members in 0.5 s", out.getvalue())
        self.assertEqual(err.getvalue(), "")
        with open(env_dump, encoding="utf-8") as handle:
            recorded = handle.read().strip()
        self.assertEqual(recorded, "1||--describe --config config/robot.toml")

    # REQ-OPS-47
    def test_warm_up_refuses_bad_manifests_and_invalid_bounds(self) -> None:
        bad_cases = (
            ("missing", "__OMIT__", "is missing or not a regular file"),
            ("no_config", '[[nodes]]\nname = "a"\nbinary = "bin/a"\n', "names no config_path"),
            ("abs_config", 'config_path = "/etc/passwd"\n', "not a relative path"),
            ("esc_config", 'config_path = "../robot.toml"\n', "escapes the bundle"),
            ("esc_binary", 'config_path = "c.toml"\n[[nodes]]\nname = "a"\nbinary = "../a"\n',
             "escapes the bundle"),
            ("bad_studio", 'config_path = "c.toml"\n[studio]\nbridge = "studio/b"\n',
             "without both bridge and webroot"),
        )
        for name, manifest, needle in bad_cases:
            with self.subTest(case=name):
                bundle = self._make_warm_up_bundle(f"bad_{name}", manifest=manifest)
                out, err = io.StringIO(), io.StringIO()
                with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                    rc = deploy_helper.run_warm_up(
                        bundle, "10", platform_name="linux", install_signals=False
                    )
                self.assertEqual(rc, deploy_helper.WARM_UP_WARN_EXIT_CODE)
                self.assertIn(needle, err.getvalue())

        # Non-positive / invalid bound warns and falls back to 60 s.
        ok_bundle = self._make_warm_up_bundle("bad_bound_ok")
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = deploy_helper.run_warm_up(
                ok_bundle, "not-a-number", platform_name="linux", install_signals=False
            )
        self.assertEqual(rc, 0)
        self.assertIn("using 60", err.getvalue())

    # REQ-OPS-47
    def test_warm_up_reports_nonzero_exit_and_kills_timed_out_group(self) -> None:
        fail_bundle = self._make_warm_up_bundle(
            "fail_bundle",
            scripts={
                "bin/alpha": "#!/bin/sh\necho 'info line' >&2\necho 'fatal error: boom' >&2\nexit 7\n",
            },
        )
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = deploy_helper.run_warm_up(
                fail_bundle, "10", platform_name="linux", install_signals=False
            )
        self.assertEqual(rc, deploy_helper.WARM_UP_WARN_EXIT_CODE)
        self.assertIn("alpha: exited 7: fatal error: boom", err.getvalue())
        self.assertIn("2 of 3 members", out.getvalue())
        self.assertIn("not warmed: alpha (exited 7)", out.getvalue())

        # Timeout path via mocked Popen (hermetic, zero real sleeps).
        killed_pgs: list[tuple[int, int]] = []

        class FakeProc:
            def __init__(self, pid: int, hang: bool) -> None:
                self.pid = pid
                self._hang = hang
                self._alive = hang

            def poll(self) -> int | None:
                return None if self._alive else 0

            def wait(self, timeout: float | None = None) -> int:
                if self._hang and timeout is not None:
                    raise subprocess.TimeoutExpired(cmd="fake", timeout=timeout)
                self._alive = False
                return -signal.SIGKILL if self._hang else 0

        popen_seq = [FakeProc(401, False), FakeProc(402, True), FakeProc(403, False)]
        ticks = iter([100.0, 102.0])
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(subprocess, "Popen", side_effect=popen_seq), \
             mock.patch.object(os, "killpg", side_effect=lambda pg, sig: killed_pgs.append((pg, sig))), \
             contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = deploy_helper.run_warm_up(
                fail_bundle, "2", platform_name="linux", monotonic=lambda: next(ticks),
                install_signals=False,
            )
        self.assertEqual(rc, deploy_helper.WARM_UP_WARN_EXIT_CODE)
        self.assertEqual(killed_pgs, [(402, signal.SIGKILL)])
        self.assertIn("still running after 2 s; killed", err.getvalue())
        self.assertIn("not warmed: alpha (killed at the 2 s bound)", out.getvalue())

    # REQ-OPS-48
    def test_copy_bundle_dereferences_leaving_links_and_refuses_unsafe_links(self) -> None:
        src = os.path.join(self.tmp, "src_bundle")
        ext = os.path.join(self.tmp, "ext_tree")
        _put(os.path.join(src, "config", "robot.toml"), "[robot]\n")
        _put(os.path.join(ext, "payload.txt"), "external-data\n")
        _put(os.path.join(ext, "sub", "item.txt"), "nested\n")
        os.symlink("config/robot.toml", os.path.join(src, "internal.toml"))
        os.symlink(os.path.join(ext, "payload.txt"), os.path.join(src, "ext_file"))
        os.symlink(os.path.join(ext, "sub"), os.path.join(src, "ext_dir"))

        dest = os.path.join(self.tmp, "installed_bundle")
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = deploy_helper.run_copy_bundle(src, dest, install_signals=False)
        self.assertEqual(rc, 0, err.getvalue())
        self.assertIn("copied 2 links that leave the bundle", out.getvalue())
        self.assertTrue(os.path.islink(os.path.join(dest, "internal.toml")))
        self.assertFalse(os.path.islink(os.path.join(dest, "ext_file")))
        self.assertFalse(os.path.islink(os.path.join(dest, "ext_dir")))
        with open(os.path.join(dest, "ext_dir", "item.txt"), encoding="utf-8") as handle:
            self.assertEqual(handle.read(), "nested\n")

        # Refusals: dangling link, FIFO, ancestor loop.
        fifo = os.path.join(ext, "pipe")
        os.mkfifo(fifo)
        bad_dest = os.path.join(self.tmp, "bad_dest")
        for link_name, target, expected_err in (
            ("dangling", os.path.join(ext, "missing"), "names nothing"),
            ("fifo_link", fifo, "neither a regular file nor a directory"),
            ("ancestor", self.tmp, "holding the link, the bundle or the install"),
        ):
            link_path = os.path.join(src, link_name)
            os.symlink(target, link_path)
            try:
                out, err = io.StringIO(), io.StringIO()
                with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                    rc = deploy_helper.run_copy_bundle(src, bad_dest, install_signals=False)
                self.assertEqual(rc, 1)
                self.assertIn(expected_err, err.getvalue())
                self.assertFalse(os.path.exists(bad_dest))
            finally:
                os.unlink(link_path)

    # REQ-OPS-56
    def test_boot_check_darwin_and_non_darwin_text_and_json(self) -> None:
        # Linux text & JSON.
        rc, out, err = self._capture_main(["boot-check", "--platform=Linux"])
        self.assertEqual(rc, 0, err)
        self.assertIn("boot-check covers macOS only", out)

        rc, out, err = self._capture_main(["boot-check", "--json", "--platform=Linux"])
        self.assertEqual(rc, 0, err)
        data = json.loads(out)
        self.assertTrue(data["ok"])
        self.assertEqual(data["platform"], "Linux")
        self.assertEqual(data["checks"], [])

        # Darwin passing with parenthetical pmset sleep note.
        pmset_ok = (
            "System-wide power settings:\n"
            "Currently in use:\n"
            " autorestart          1\n"
            " sleep                0 (sleep prevented by powerd)\n"
        )
        rc, out, err = self._capture_main([
            "boot-check", "--json", "--platform=Darwin",
            "--filevault=FileVault is Off.",
            f"--pmset={pmset_ok}",
            "--su-check=0", "--su-download=0", "--su-auto-install=0", "--su-critical=0",
        ])
        self.assertEqual(rc, 0, err)
        parsed = json.loads(out)
        self.assertTrue(parsed["ok"])
        self.assertTrue(all(c["ok"] for c in parsed["checks"]))

        # Darwin failing FileVault + autorestart + auto-install WARN in text mode.
        rc, out, err = self._capture_main([
            "boot-check", "--platform=Darwin",
            "--filevault=FileVault is On.",
            "--pmset= autorestart 0\n sleep 10\n",
            "--su-check=1", "--su-download=1", "--su-auto-install=1", "--su-critical=1",
        ])
        self.assertEqual(rc, 1, err)
        self.assertIn("FAIL  FileVault is On.", out)
        self.assertIn("FAIL  pmset autorestart is 0, want 1", out)
        self.assertIn("FAIL  pmset sleep is 10, want 0", out)
        self.assertIn("WARN  macOS updates install", out)

        # Missing pmset values reported cleanly in JSON.
        rc, out, err = self._capture_main([
            "boot-check", "--json", "--platform=Darwin",
            "--filevault=", "--pmset=",
        ])
        self.assertEqual(rc, 1, err)
        parsed = json.loads(out)
        self.assertFalse(parsed["ok"])
        by_id = {c["id"]: c for c in parsed["checks"]}
        self.assertEqual(by_id["filevault"]["actual"], "unknown")
        self.assertEqual(by_id["pmset.autorestart"]["actual"], "not reported")
        self.assertEqual(by_id["pmset.sleep"]["actual"], "not reported")

    # REQ-OPS-56
    def test_ensure_logs_dir_creates_safely_and_refuses_symlinks(self) -> None:
        prefix = os.path.join(self.tmp, "ok_prefix")
        os.makedirs(prefix)
        rc, _, err = self._capture_main(["ensure-logs-dir", prefix, "robot"])
        self.assertEqual(rc, 0, err)
        logs_dir = os.path.join(prefix, "logs")
        self.assertTrue(os.path.isdir(logs_dir))
        self.assertEqual(stat.S_IMODE(os.stat(logs_dir).st_mode), 0o755)

        # Symlinked logs dir refused.
        sym_prefix = os.path.join(self.tmp, "sym_prefix")
        os.makedirs(sym_prefix)
        decoy = os.path.join(self.tmp, "decoy")
        os.makedirs(decoy, mode=0o700)
        os.symlink(decoy, os.path.join(sym_prefix, "logs"))
        rc, _, err = self._capture_main(["ensure-logs-dir", sym_prefix, "robot"])
        self.assertNotEqual(rc, 0)
        self.assertIn("refusing symlink", err)

        # Invalid prefixes refused.
        for bad in ("relative/path", "/tmp//double", "/tmp/../etc"):
            with self.subTest(bad=bad):
                rc, _, err = self._capture_main(["ensure-logs-dir", bad, "robot"])
                self.assertNotEqual(rc, 0)
                self.assertIn("invalid prefix", err)

    def _make_session(
        self,
        root: str,
        sid: str,
        start_ns: int,
        *,
        nodes: list[dict] | None = None,
        logs: dict[str, str] | None = None,
        extra_manifest: dict | None = None,
    ) -> str:
        sdir = os.path.join(root, sid)
        payload = {
            "session_id": sid,
            "start_wall_ns": start_ns,
            "config_path": "robot.toml",
            "config_sha256": "deadbeef" * 8,
            "nodes": nodes or [],
        }
        if extra_manifest:
            payload.update(extra_manifest)
        _put(os.path.join(sdir, "manifest.json"), json.dumps(payload))
        for fname, content in (logs or {}).items():
            _put(os.path.join(sdir, fname), content)
        return sdir

    # REQ-OPS-56
    def test_logs_ordering_node_tail_launchd_stderr_and_refusals(self) -> None:
        root = os.path.join(self.tmp, "logs_root")
        launchd = os.path.join(self.tmp, "launchd.stderr.log")
        sec = 1_000_000_000

        # Missing root without filters succeeds; with --node fails.
        rc, out, _ = self._capture_main(["logs", root, launchd, "", "", ""])
        self.assertEqual(rc, 0)
        self.assertIn("no session directories", out)
        rc, _, err = self._capture_main(["logs", root, launchd, "", "arm", ""])
        self.assertNotEqual(rc, 0)
        self.assertIn("no session directories", err)

        s_old = self._make_session(
            root, "z_old", 1_700_000_100 * sec,
            nodes=[{"name": "arm", "exit_code": 0, "restart_count": 0,
                    "runs": [{"reason": "stop"}], "runs_dropped": 2}],
            logs={"arm.log": "old1\nold2\n"},
        )
        s_new = self._make_session(
            root, "a_new", 1_700_000_200 * sec,
            nodes=[{"name": "arm", "exit_code": 1, "exit_signal": 11, "restart_count": 1,
                    "runs": [{"reason": "crash"}]}],
            logs={"arm.log": "".join(f"line {i}\n" for i in range(1, 10)), "empty.log": ""},
            extra_manifest={
                "git_revision": "1111222233334444", "git_dirty": True,
                "talos_git_revision": "abcdef0123456789", "talos_git_dirty": True,
            },
        )
        _put(os.path.join(s_new, "session_class"), "match 10\n")
        _put(launchd, "boot error line 1\nboot error line 2\n")
        os.utime(launchd, ns=(1_700_000_300 * sec, 1_700_000_300 * sec))

        # Full summary orders oldest first, shows talos rev, runs_dropped, and fresh launchd stderr.
        rc, out, err = self._capture_main(["logs", root, launchd, "", "", ""])
        self.assertEqual(rc, 0, err)
        self.assertLess(out.index(s_old), out.index(s_new))
        self.assertIn("2 not kept", out)
        self.assertIn("talos abcdef012345 dirty", out)
        self.assertIn("(signal 11)", out)
        self.assertIn("  | boot error line 2", out)

        # Stale launchd stderr is not dumped.
        os.utime(launchd, ns=(1_600_000_000 * sec, 1_600_000_000 * sec))
        rc, out, _ = self._capture_main(["logs", root, launchd, "", "", ""])
        self.assertEqual(rc, 0)
        self.assertNotIn("boot error line 2", out)
        self.assertIn(f"launcher stderr under launchd: {launchd}", out)

        # --node tail + empty log + traversal refusal.
        rc, out, err = self._capture_main(["logs", root, launchd, "", "arm", "2"])
        self.assertEqual(rc, 0, err)
        self.assertIn("last 2 of 9 lines", out)
        self.assertIn("line 8\nline 9\n", out)

        rc, out, _ = self._capture_main(["logs", root, launchd, "", "empty", ""])
        self.assertEqual(rc, 0)
        self.assertIn("(empty)", out)

        for bad in ("../evil", "a/b", "-bad"):
            rc, _, err = self._capture_main(["logs", root, launchd, "", bad, ""])
            self.assertNotEqual(rc, 0)
            self.assertIn("invalid --node", err)

    # REQ-OPS-56
    def test_fetch_last_n_incremental_and_refusals(self) -> None:
        root = os.path.join(self.tmp, "fetch_root")
        sec = 1_000_000_000
        self._make_session(root, "s_old", 1_700_000_100 * sec, logs={"a.log": "v1\n"})
        newest = self._make_session(root, "a_new", 1_700_000_200 * sec, logs={"a.log": "v2\n"})

        # Destination inside log root refused.
        rc, _, err = self._capture_main(["fetch", root, os.path.join(root, "sub"), "", "0"])
        self.assertNotEqual(rc, 0)
        self.assertIn("outside the log root", err)

        # --last 1 picks newest by start_wall_ns.
        dest = os.path.join(self.tmp, "dest")
        rc, out, err = self._capture_main(["fetch", root, dest, "1", "0"])
        self.assertEqual(rc, 0, err)
        self.assertEqual(os.listdir(dest), ["a_new"])
        self.assertIn("deploy: fetched", out)

        # Non-incremental collision refused.
        rc, _, err = self._capture_main(["fetch", root, dest, "", "0"])
        self.assertNotEqual(rc, 0)
        self.assertIn("already exists", err)

        # Incremental skips existing unchanged, copies missing, then updates modified.
        rc, out, err = self._capture_main(["fetch", root, dest, "", "1"])
        self.assertEqual(rc, 0, err)
        self.assertEqual(sorted(os.listdir(dest)), ["a_new", "s_old"])
        self.assertIn("skipped existing", out)
        self.assertIn("fetched", out)

        _put(os.path.join(newest, "a.log"), "v2\nappended\n")
        rc, out, err = self._capture_main(["fetch", root, dest, "1", "1"])
        self.assertEqual(rc, 0, err)
        self.assertIn("updated", out)
        with open(os.path.join(dest, "a_new", "a.log"), encoding="utf-8") as handle:
            self.assertIn("appended", handle.read())

    # REQ-OPS-56
    def test_deploy_sh_fails_closed_when_helper_missing_and_isolated_mode_resists_hijack(self) -> None:
        # Copy deploy.sh alone without deploy_helper.py -> must fail closed clearly.
        solo_dir = os.path.join(self.tmp, "solo_deploy")
        os.makedirs(solo_dir)
        solo_deploy = os.path.join(solo_dir, "deploy.sh")
        shutil.copy2(self.deploy_sh, solo_deploy)
        proc = subprocess.run(
            ["bash", solo_deploy, "boot-check", "--json"],
            capture_output=True, text=True, timeout=30,
        )
        self.assertNotEqual(proc.returncode, 0, proc.stdout)
        self.assertIn("missing helper script beside deploy.sh", proc.stderr)

        # Isolated mode (`python3 -I`) ignores rogue cwd/PYTHONPATH stdlib shadows.
        evil_dir = os.path.join(self.tmp, "evil_cwd")
        marker = os.path.join(self.tmp, "hijack.marker")
        _put(
            os.path.join(evil_dir, "json.py"),
            f"open({marker!r}, 'w').write('hijacked')\nraise SystemExit(99)\n",
        )
        env = dict(os.environ, PYTHONPATH=evil_dir)
        iso = subprocess.run(
            [sys.executable, "-I", self.helper_py, "boot-check", "--json", "--platform=Linux"],
            cwd=evil_dir, env=env, capture_output=True, text=True, timeout=30,
        )
        self.assertEqual(iso.returncode, 0, iso.stderr)
        self.assertFalse(os.path.exists(marker))
        self.assertTrue(json.loads(iso.stdout)["ok"])


if __name__ == "__main__":
    unittest.main()
