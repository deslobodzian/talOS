"""Tests bundle_builder.py's check of a bundle's nodes against its config,
its config staging (relative layout and identity), its manifest's binary
digests and stamped revision, its staging of C++ nodes' shared libraries in
lib/, its check of a bundled Studio against the config, its run.sh (including
the Studio it starts), repo mapping, launcher_runner integration, node
validation, and testonly refusal."""

import importlib.util
import json
import os
import shlex
import signal
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest import mock

from python.runfiles import runfiles
from talOS.build.bundle_builder_test_support import (
    BundleBuilderTestCase,
    HARDWARE_NODE,
    node,
    put,
)


class BundleBuilderTest(BundleBuilderTestCase):
    def test_files_keep_their_paths_relative_to_the_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, manifest = self.build(tmp, {
                "bot/config/robot.toml": "[robot]\n",
                "bot/config/subsystems/arm.toml": "arm\n",
                "bot/config/mechanisms/wrist.toml": "wrist\n",
                "bot/shared/arm_defaults.toml": "defaults\n",
            })
            for rel in ("config/config/robot.toml",
                        "config/config/subsystems/arm.toml",
                        "config/config/mechanisms/wrist.toml",
                        "config/shared/arm_defaults.toml"):
                self.assertTrue(os.path.isfile(os.path.join(out, rel)), rel)
            self.assertIn('config_path = "config/config/robot.toml"', manifest)
            with open(os.path.join(out, "run.sh"), encoding="utf-8") as f:
                self.assertIn(
                    f"--config {shlex.quote('config/config/robot.toml')}",
                    f.read())

    # run.sh must shell-quote config_rel so metacharacters cannot
    # expand or split when starting the launcher.
    def test_run_script_quotes_config_path_with_shell_metacharacters(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, _ = self.build(tmp, {
                "bot/config/robot $(echo pwned).toml": "[robot]\n",
            })
            self.echo_launcher(out)
            proc = subprocess.run([os.path.join(out, "run.sh")],
                                  capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            args = json.loads(proc.stdout)
            self.assertEqual(args[args.index("--config") + 1],
                             "config/robot $(echo pwned).toml")

    def test_config_in_its_own_directory_stays_at_the_top(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, manifest = self.build(tmp, {
                "bot/config/robot.toml": "[robot]\n",
                "bot/config/subsystems/arm.toml": "arm\n",
            })
            self.assertTrue(os.path.isfile(os.path.join(out, "config/robot.toml")))
            self.assertTrue(os.path.isfile(
                os.path.join(out, "config/subsystems/arm.toml")))
            self.assertIn('config_path = "config/robot.toml"', manifest)

    def test_identity_is_relative_paths_and_contents(self):
        def sha(files):
            with tempfile.TemporaryDirectory() as tmp:
                _, manifest = self.build(tmp, files)
            return next(line for line in manifest.splitlines()
                        if line.startswith("config_sha256"))
        base = {"c/robot.toml": "[robot]\n", "c/subsystems/a.toml": "x\n"}
        # Relocating the whole tree keeps the identity.
        self.assertEqual(sha(base), sha({
            "elsewhere/deep/robot.toml": "[robot]\n",
            "elsewhere/deep/subsystems/a.toml": "x\n"}))
        for changed in (
                {"c/robot.toml": "[robot]\n", "c/other/a.toml": "x\n"},
                # Only the root config renamed.
                {"c/practice.toml": "[robot]\n", "c/subsystems/a.toml": "x\n"},
                # Only the root config moved relative to its dependency.
                {"c/robots/robot.toml": "[robot]\n",
                 "c/subsystems/a.toml": "x\n"},
                {"c/robot.toml": "[robot]\n", "c/subsystems/a.toml": "y\n"},
                # Bytes moved across a file boundary.
                {"c/robot.toml": "[robot]\nx\n", "c/subsystems/a.toml": ""}):
            with self.subTest(changed):
                self.assertNotEqual(sha(base), sha(changed))

    def test_config_sha256_cli_matches_built_bundle_manifest(self):
        builder = runfiles.Create().Rlocation("_main/talOS/build/bundle_builder.py")
        spec = importlib.util.spec_from_file_location("bundle_builder", builder)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        for files in (
            {
                "bot/config/robot.toml": "[robot]\nname = \"a\"\n",
                "bot/config/subsystems/autonomous.toml": "[subsystem]\nname = \"autonomous\"\n",
                "bot/config/trajectories/path.path.json": "{\"version\": 1}\n",
            },
            {
                "bot/config/robot.toml": "[robot]\nname = \"b\"\n",
                "bot/config/subsystems/arm.toml": "arm\n",
                "bot/shared/defaults.toml": "defaults\n",
            },
        ):
            with tempfile.TemporaryDirectory() as tmp:
                _, manifest = self.build(tmp, files)
                expected = tomllib.loads(manifest)["config_sha256"]
                paths = [os.path.join(tmp, "src", rel) for rel in files]
                # Library helper matches byte-for-byte.
                self.assertEqual(
                    mod.compute_config_sha256(paths[0], paths[1:]), expected)
                # CLI --config-sha256 matches byte-for-byte.
                cmd = [sys.executable, builder, "--config-sha256",
                       "--config", paths[0]]
                for extra_file in paths[1:]:
                    cmd += ["--config-file", extra_file]
                proc = subprocess.run(cmd, capture_output=True, text=True)
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertEqual(proc.stdout.strip(), expected)

    # REQ-OPS-25
    def test_manifest_records_binary_digests_and_the_stamped_revision(self):
        empty_sha256 = ("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b"
                        "7852b855")
        with tempfile.TemporaryDirectory() as tmp:
            _, manifest = self.build(tmp, {"c/robot.toml": "[robot]\n"})
            self.assertIn(f'binary_sha256 = "{empty_sha256}"', manifest)
            # Unstamped: no revision rather than a stale or made-up one.
            self.assertNotIn("git_revision", manifest)
            self.assertNotIn("talos_git_revision", manifest)
        with tempfile.TemporaryDirectory() as tmp:
            status = os.path.join(tmp, "stable-status.txt")
            put(status, "BUILD_HOST h\nSTABLE_GIT_COMMIT 0123abcd\n"
                "STABLE_GIT_DIRTY 1\n")
            _, manifest = self.build(tmp, {"c/robot.toml": "[robot]\n"},
                                     extra=("--stable-status", status))
            self.assertIn('git_revision = "0123abcd"', manifest)
            self.assertIn("git_dirty = true", manifest)
            self.assertNotIn("talos_git_revision", manifest)
        # Dual-revision stamp from a separate robot repository.
        with tempfile.TemporaryDirectory() as tmp:
            status = os.path.join(tmp, "stable-status.txt")
            put(status,
                "STABLE_GIT_COMMIT 1111aaaa\nSTABLE_GIT_DIRTY 0\n"
                "STABLE_TALOS_GIT_COMMIT 2222bbbb\nSTABLE_TALOS_GIT_DIRTY 1\n")
            _, manifest = self.build(tmp, {"c/robot.toml": "[robot]\n"},
                                     extra=("--stable-status", status))
            self.assertIn('git_revision = "1111aaaa"', manifest)
            self.assertIn("git_dirty = false", manifest)
            self.assertIn('talos_git_revision = "2222bbbb"', manifest)
            self.assertIn("talos_git_dirty = true", manifest)
        # talOS checkout stamped even when the robot directory is not a git repo.
        with tempfile.TemporaryDirectory() as tmp:
            status = os.path.join(tmp, "stable-status.txt")
            put(status,
                "STABLE_TALOS_GIT_COMMIT 3333cccc\nSTABLE_TALOS_GIT_DIRTY 0\n")
            _, manifest = self.build(tmp, {"c/robot.toml": "[robot]\n"},
                                     extra=("--stable-status", status))
            self.assertNotIn("\ngit_revision =", "\n" + manifest)
            self.assertIn('talos_git_revision = "3333cccc"', manifest)
            self.assertIn("talos_git_dirty = false", manifest)

    # REQ-OPS-25: workspace_status.py stamps both the
    # robot repo and talOS when invoked from a separate robot repository,
    # omits STABLE_TALOS_GIT_* in a single repo or vendored tree, and still
    # stamps talOS when the robot directory is outside git.
    def test_workspace_status_stamps_separate_robot_and_talos_repos(self):
        status_src = os.path.abspath(
            runfiles.Create().Rlocation("_main/tools/workspace_status.py"))

        def git(repo, *args):
            env = dict(os.environ,
                       GIT_AUTHOR_NAME="Test", GIT_AUTHOR_EMAIL="t@example.com",
                       GIT_COMMITTER_NAME="Test",
                       GIT_COMMITTER_EMAIL="t@example.com")
            for k in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE"):
                env.pop(k, None)
            proc = subprocess.run(
                ["git", "-C", repo, *args],
                capture_output=True, text=True, env=env)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return proc.stdout.strip()

        def init_repo(path, files, executable=()):
            os.makedirs(path, exist_ok=True)
            git(path, "init", "-q")
            for rel, content in files.items():
                full = os.path.join(path, rel)
                put(full, content)
                if rel in executable:
                    os.chmod(full, 0o755)
            git(path, "add", ".")
            git(path, "commit", "-q", "-m", "init")
            return git(path, "rev-parse", "HEAD")

        def run_status(script, cwd):
            env = {k: v for k, v in os.environ.items()
                   if k not in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE")}
            proc = subprocess.run([sys.executable, script], cwd=cwd,
                                  capture_output=True, text=True, env=env)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            parsed = {}
            for line in proc.stdout.splitlines():
                k, _, v = line.partition(" ")
                parsed[k] = v
            return parsed

        with tempfile.TemporaryDirectory() as tmp:
            with open(status_src, encoding="utf-8") as f:
                script_body = f.read()
            talos_dir = os.path.join(tmp, "talos")
            talos_rev = init_repo(
                talos_dir, {"tools/workspace_status.py": script_body},
                executable=("tools/workspace_status.py",))
            talos_script = os.path.join(talos_dir, "tools", "workspace_status.py")

            # 1. Single repo (inside talOS): emits only STABLE_GIT_*.
            self.assertEqual(run_status(talos_script, talos_dir), {
                "STABLE_GIT_COMMIT": talos_rev,
                "STABLE_GIT_DIRTY": "0",
            })

            # 2. Separate clean robot repo: emits both revisions, both clean.
            robot_dir = os.path.join(tmp, "robot")
            robot_rev = init_repo(robot_dir, {"robot.toml": "[robot]\n"})
            self.assertEqual(run_status(talos_script, robot_dir), {
                "STABLE_GIT_COMMIT": robot_rev,
                "STABLE_GIT_DIRTY": "0",
                "STABLE_TALOS_GIT_COMMIT": talos_rev,
                "STABLE_TALOS_GIT_DIRTY": "0",
            })

            # 3. Dirty robot + dirty talOS: both dirty bits flip to 1.
            put(os.path.join(robot_dir, "untracked.txt"), "dirty\n")
            put(os.path.join(talos_dir, "untracked.txt"), "dirty\n")
            self.assertEqual(run_status(talos_script, robot_dir), {
                "STABLE_GIT_COMMIT": robot_rev,
                "STABLE_GIT_DIRTY": "1",
                "STABLE_TALOS_GIT_COMMIT": talos_rev,
                "STABLE_TALOS_GIT_DIRTY": "1",
            })

            # 4. Non-git robot directory: does not exit early; stamps talOS.
            nongit_dir = os.path.join(tmp, "nongit")
            os.makedirs(nongit_dir)
            self.assertEqual(run_status(talos_script, nongit_dir), {
                "STABLE_TALOS_GIT_COMMIT": talos_rev,
                "STABLE_TALOS_GIT_DIRTY": "1",
            })

            # 5. Vendored copy inside robot repo (no separate talOS .git):
            # toplevel != TALOS_DIR, so STABLE_TALOS_GIT_* is not emitted.
            vendored = os.path.join(
                robot_dir, "vendor", "talos", "tools", "workspace_status.py")
            put(vendored, script_body)
            os.chmod(vendored, 0o755)
            self.assertEqual(run_status(vendored, robot_dir), {
                "STABLE_GIT_COMMIT": robot_rev,
                "STABLE_GIT_DIRTY": "1",
            })

    def test_cpp_nodes_shared_libraries_land_once_in_lib(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, _ = self.build(tmp, {"c/robot.toml": "[robot]\n"}, nodes={
                "drivetrain": {"libwpimath.dylib": "math", "libwpiutil.dylib": "util"},
                "estimator": {"libwpimath.dylib": "math"},
                "shooter": {},
            })
            self.assertEqual(sorted(os.listdir(os.path.join(out, "lib"))),
                             ["libwpimath.dylib", "libwpiutil.dylib"])
            with open(os.path.join(out, "lib", "libwpimath.dylib"),
                      encoding="utf-8") as f:
                self.assertEqual(f.read(), "math")

    def test_two_different_libraries_under_one_name_fail(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.build(tmp, {"c/robot.toml": "[robot]\n"}, nodes={
                "a": {"libwpimath.so": "2026.2.1"},
                "b": {"libwpimath.so": "2027.0.0"},
            }, check=False)
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("libwpimath.so", proc.stderr)
            self.assertIn("'a'", proc.stderr)

    def test_nodes_are_exactly_what_the_config_launches(self):
        # The launcher finds a node's binary by label, else by its name: a
        # bundle short of a node stops the robot at boot, or runs the default
        # bridge in place of the config's [robot] hardware_node.
        bridge = {"hardware_node": "//bot:bridge"}
        for bundled, launches, robot, problem in (
                ((HARDWARE_NODE,), ("//arm:node",), {}, "//arm:node"),
                ((HARDWARE_NODE, "//arm:node"), (), {}, "//arm:node"),
                ((HARDWARE_NODE, "//arm:node"), ("//arm:node",), bridge,
                 "//bot:bridge"),
                (("//bot:bridge", "//arm:node"), ("//arm:node",), bridge, None)):
            with self.subTest(bundled=bundled, launches=launches, robot=robot), \
                    tempfile.TemporaryDirectory() as tmp:
                nodes = [node(tmp, label.split(":")[1], label) for label in bundled]
                proc = self.assemble(tmp, {"c/robot.toml": "[robot]\n"}, nodes,
                                     launches, robot)
                if problem is None:
                    self.assertEqual(proc.returncode, 0, proc.stderr)
                else:
                    self.assertNotEqual(proc.returncode, 0)
                    self.assertIn(problem, proc.stderr)

    # REQ-OPS-34
    def test_studio_must_be_the_configs_bridge_and_a_built_site(self):
        # A bundle whose bridge is not the one [studio] names would run
        # another viewer, found by name; a site with no index page serves
        # nothing; one with no driver dashboard leaves the drive team without
        # `/drive` (REQ-OPS-34). Either refusal names the build command.
        for configured, pages, problem in (
                (None, ("index.html", "drive.html"), None),
                ("//viewer:bridge", ("index.html", "drive.html"), None),
                ("//other:bridge", ("index.html", "drive.html"),
                 "//other:bridge"),
                (None, ("drive.html",), "index.html"),
                (None, ("index.html",), "drive.html")):
            with self.subTest(configured=configured, pages=pages), \
                    tempfile.TemporaryDirectory() as tmp:
                bridge = os.path.join(tmp, "src", "studio_bridge")
                put(bridge, "")
                webroot = os.path.join(tmp, "src", "dist")
                os.makedirs(webroot)
                for page in pages:
                    put(os.path.join(webroot, page), "<html>")
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", HARDWARE_NODE)], (),
                    studio={"bridge_path": bridge,
                            "bridge_label": "//viewer:bridge",
                            "webroot_path": webroot},
                    effective={"studio": {"bridge": configured}
                               if configured else {}})
                if problem is not None:
                    self.assertNotEqual(proc.returncode, 0)
                    self.assertIn(problem, proc.stderr)
                    if problem.endswith(".html"):
                        self.assertIn("bazel build //studio:web_dist",
                                      proc.stderr)
                    continue
                self.assertEqual(proc.returncode, 0, proc.stderr)
                out = os.path.join(tmp, "out")
                with open(os.path.join(out, "bundle_manifest.toml"), "rb") as f:
                    studio = tomllib.load(f)["studio"]
                self.assertTrue(os.access(os.path.join(out, studio["bridge"]),
                                          os.X_OK))
                self.assertTrue(os.path.isfile(
                    os.path.join(out, studio["webroot"], "index.html")))
                self.assertTrue(os.path.isfile(
                    os.path.join(out, studio["webroot"], "drive.html")))

    # REQ-OPS-39
    def test_studio_dashboard_layout_stages_under_config_with_matching_bytes(self):
        # [studio] dashboard is listed in CONFIG_FILES and staged beside the
        # config under out/config/ with matching bytes and included in
        # config_sha256.
        layout = (
            "[dashboard]\nupdate_hz = 10\n"
            "[[widgets]]\nkind = \"match\"\nat = [0, 0, 4, 2]\n"
        )
        robot_toml = "[robot]\n[studio]\ndashboard = \"layouts/drive.toml\"\n"
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.assemble(
                tmp,
                {
                    "bot/config/robot.toml": robot_toml,
                    "bot/config/layouts/drive.toml": layout,
                },
                [node(tmp, "hardware_node", HARDWARE_NODE)],
                (),
                effective={"studio": {"dashboard": "bot/config/layouts/drive.toml"}},
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            out = os.path.join(tmp, "out")
            staged = os.path.join(out, "config", "layouts", "drive.toml")
            self.assertTrue(os.path.isfile(staged), staged)
            with open(staged, encoding="utf-8") as f:
                self.assertEqual(f.read(), layout)
            with open(os.path.join(out, "bundle_manifest.toml"), "rb") as f:
                sha_before = tomllib.load(f)["config_sha256"]
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.assemble(
                tmp,
                {
                    "bot/config/robot.toml": robot_toml,
                    "bot/config/layouts/drive.toml": layout + "# changed\n",
                },
                [node(tmp, "hardware_node", HARDWARE_NODE)],
                (),
                effective={"studio": {"dashboard": "bot/config/layouts/drive.toml"}},
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            with open(os.path.join(tmp, "out", "bundle_manifest.toml"), "rb") as f:
                sha_after = tomllib.load(f)["config_sha256"]
            self.assertNotEqual(sha_before, sha_after)

    def test_run_script_through_a_link_passes_the_physical_bundle(self):
        # The boot service starts <prefix>/current/run.sh. Node binaries come
        # from --bundle, so a path through the link would restart nodes from
        # whatever bundle `current` selects later.
        with tempfile.TemporaryDirectory() as tmp:
            out, _ = self.build(tmp, {"c/robot.toml": "[robot]\n"})
            self.echo_launcher(out)
            current = os.path.join(tmp, "current")
            os.symlink(out, current)
            proc = subprocess.run([os.path.join(current, "run.sh")],
                                  capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            args = json.loads(proc.stdout)
            self.assertEqual(args[args.index("--bundle") + 1],
                             os.path.realpath(out))

    # REQ-OPS-34
    def test_run_script_starts_a_carried_studio_unless_declined(self):
        # The boot service runs run.sh --serve-refusal without --no-studio, so
        # the default is what a booted robot gets. --no-studio is run.sh's own
        # and must not reach the launcher, which would refuse it.
        for carried, given, starts in ((True, [], True),
                                       (True, ["--no-studio"], False),
                                       (False, [], False)):
            with self.subTest(carried=carried, given=given), \
                    tempfile.TemporaryDirectory() as tmp:
                studio = None
                if carried:
                    bridge = os.path.join(tmp, "src", "studio_bridge")
                    put(bridge, "")
                    webroot = os.path.join(tmp, "src", "dist")
                    put(os.path.join(webroot, "index.html"), "<html>")
                    put(os.path.join(webroot, "drive.html"), "<html>")
                    studio = {"bridge_path": bridge,
                              "bridge_label": "//viewer:bridge",
                              "webroot_path": webroot}
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", HARDWARE_NODE)], (),
                    studio=studio)
                self.assertEqual(proc.returncode, 0, proc.stderr)
                out = os.path.join(tmp, "out")
                self.echo_launcher(out)
                proc = subprocess.run(
                    [os.path.join(out, "run.sh"), *given, "--duration-s", "1"],
                    capture_output=True, text=True)
                self.assertEqual(proc.returncode, 0, proc.stderr)
                args = json.loads(proc.stdout)
                self.assertEqual("--start-studio-bridge" in args, starts, args)
                self.assertNotIn("--no-studio", args)
                self.assertEqual(args[-2:], ["--duration-s", "1"])

    def test_repo_mapping_maps_custom_apparent_names_for_nodes_and_studio(self):
        # A robot repository with `bazel_dep(name = "talos", repo_name =
        # "my_talos")` names talOS nodes as `@my_talos//...` in its config while
        # Bazel's canonical labels are `@@talos+//...` (Bazel 8) or
        # `@@talos~//...` (Bazel 7). `_repo_mapping` supplies the real apparent
        # name to check_nodes, check_studio, and bundle_manifest.toml.
        for canonical, apparent in (("talos+", "my_talos"),
                                    ("talos~", "my_talos7")):
            with self.subTest(canonical=canonical, apparent=apparent), \
                    tempfile.TemporaryDirectory() as tmp:
                repo_mapping = os.path.join(tmp, "_repo_mapping")
                put(repo_mapping,
                    f",{apparent},{canonical}\n"
                    f"{canonical},rules_cc,rules_cc+\n")
                bridge = os.path.join(tmp, "src", "studio_bridge")
                put(bridge, "")
                webroot = os.path.join(tmp, "src", "dist")
                put(os.path.join(webroot, "index.html"), "<html>")
                put(os.path.join(webroot, "drive.html"), "<html>")
                hw_canon = f"@@{canonical}//talOS/bridge:hardware_node"
                teleop_canon = f"@@{canonical}//talOS/teleop:node"
                studio_canon = f"@@{canonical}//studio/bridge:studio_bridge"
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", hw_canon),
                     node(tmp, "teleop", teleop_canon)],
                    [f"@{apparent}//talOS/teleop:node"],
                    robot={"hardware_node":
                           f"@{apparent}//talOS/bridge:hardware_node"},
                    extra=("--repo-mapping", repo_mapping),
                    studio={"bridge_path": bridge,
                            "bridge_label": studio_canon,
                            "webroot_path": webroot},
                    effective={"studio": {
                        "bridge":
                        f"@{apparent}//studio/bridge:studio_bridge"}})
                self.assertEqual(proc.returncode, 0, proc.stderr)
                with open(os.path.join(tmp, "out", "bundle_manifest.toml"),
                          "rb") as f:
                    manifest = tomllib.load(f)
                by_name = {n["name"]: n["targets"] for n in manifest["nodes"]}
                self.assertEqual(
                    by_name["teleop"],
                    [teleop_canon, f"@{apparent}//talOS/teleop:node"])
                self.assertEqual(
                    manifest["studio"]["targets"],
                    [studio_canon, f"@{apparent}//studio/bridge:studio_bridge"])

    def test_apparent_repo_maps_external_targets_without_main_repo_mapping_rows(self):
        # When 100% of a bundle's targets live in an external repo (`@my_talos`),
        # their `repo_mapping_manifest` files carry no `source == ""` main-repo
        # rows. The `talos_bundle` macro extracts `apparent=canonical` pairs in
        # the caller's repo context and passes `--apparent-repo`, so `check_nodes`,
        # `check_studio`, and `bundle_manifest.toml` still resolve `@my_talos`.
        for canonical, apparent in (("talos+", "my_talos"),
                                    ("talos~", "my_talos7")):
            with self.subTest(canonical=canonical, apparent=apparent), \
                    tempfile.TemporaryDirectory() as tmp:
                # External-repo manifest only: zero `source == ""` rows.
                repo_mapping = os.path.join(tmp, "_repo_mapping")
                put(repo_mapping,
                    f"{canonical},rules_cc,rules_cc+\n"
                    f"{canonical},rules_python,rules_python+\n")
                bridge = os.path.join(tmp, "src", "studio_bridge")
                put(bridge, "")
                webroot = os.path.join(tmp, "src", "dist")
                put(os.path.join(webroot, "index.html"), "<html>")
                put(os.path.join(webroot, "drive.html"), "<html>")
                hw_canon = f"@@{canonical}//talOS/bridge:hardware_node"
                teleop_canon = f"@@{canonical}//talOS/teleop:node"
                studio_canon = f"@@{canonical}//studio/bridge:studio_bridge"
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", hw_canon),
                     node(tmp, "teleop", teleop_canon)],
                    [f"@{apparent}//talOS/teleop:node"],
                    robot={"hardware_node":
                           f"@{apparent}//talOS/bridge:hardware_node"},
                    extra=("--repo-mapping", repo_mapping,
                           "--apparent-repo", f"{apparent}={canonical}"),
                    studio={"bridge_path": bridge,
                            "bridge_label": studio_canon,
                            "webroot_path": webroot},
                    effective={"studio": {
                        "bridge":
                        f"@{apparent}//studio/bridge:studio_bridge"}})
                self.assertEqual(proc.returncode, 0, proc.stderr)
                with open(os.path.join(tmp, "out", "bundle_manifest.toml"),
                          "rb") as f:
                    manifest = tomllib.load(f)
                by_name = {n["name"]: n["targets"] for n in manifest["nodes"]}
                self.assertEqual(
                    by_name["hardware_node"],
                    [hw_canon, f"@{apparent}//talOS/bridge:hardware_node"])
                self.assertEqual(
                    by_name["teleop"],
                    [teleop_canon, f"@{apparent}//talOS/teleop:node"])
                self.assertEqual(
                    manifest["studio"]["targets"],
                    [studio_canon, f"@{apparent}//studio/bridge:studio_bridge"])

        # Canonical main-repo `@@//pkg:node` normalizes to `//pkg:node` cleanly.
        with tempfile.TemporaryDirectory() as tmp:
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE),
                 node(tmp, "arm", "@@//arm:node")],
                ["//arm:node"])
            self.assertEqual(proc.returncode, 0, proc.stderr)
            with open(os.path.join(tmp, "out", "bundle_manifest.toml"),
                      "rb") as f:
                manifest = tomllib.load(f)
            by_name = {n["name"]: n["targets"] for n in manifest["nodes"]}
            self.assertEqual(by_name["arm"], ["@@//arm:node", "//arm:node"])

    def test_launcher_runner_derives_main_repo_without_hardcoding_main(self):
        runner_path = runfiles.Create().Rlocation(
            "_main/talOS/build/launcher_runner.py")
        spec = importlib.util.spec_from_file_location(
            "launcher_runner", runner_path)
        runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(runner)
        with tempfile.TemporaryDirectory() as tmp:
            root = os.path.join(tmp, "runfiles")
            put(os.path.join(root, "_repo_mapping"),
                ",my_robot,custom_main\n"
                ",my_talos,talos+\n"
                "+_repo_rules+toml,talos,_main\n"
                "talos+,rules_cc,rules_cc+\n"
                "talos+,transitive_plain,transitive_plain\n")
            put(os.path.join(root, "custom_main", "robot.toml"), "[robot]\n")
            launcher = os.path.join(
                root, "talos+", "talOS", "launcher", "launcher")
            put(launcher, "")
            self.assertEqual(
                runner.split_config("_main/robot.toml", root),
                ("_main", "robot.toml"))
            self.assertEqual(
                runner.split_config("custom_main/robot.toml", root),
                ("custom_main", "robot.toml"))
            for bad in ("talos+/bench/robot.toml",
                        "rules_cc+/bench/robot.toml",
                        "legacy~dep/bench/robot.toml",
                        "transitive_plain/bench/robot.toml"):
                with self.subTest(bad=bad):
                    with self.assertRaises(SystemExit) as caught:
                        runner.split_config(bad, root)
                    self.assertIn("not in the main repository",
                                  str(caught.exception))
            old_rf = os.environ.get("RUNFILES_DIR")
            os.environ["RUNFILES_DIR"] = root
            try:
                work_dir, config, env = runner.workspace(
                    os.path.join(tmp, "work"), launcher,
                    "custom_main/robot.toml")
                # Guard against runfiles.Create() returning None.
                orig_create = runner.runfiles.Create
                runner.runfiles.Create = lambda: None
                try:
                    work_dir2, config2, env2 = runner.workspace(
                        os.path.join(tmp, "work2"), launcher,
                        "custom_main/robot.toml")
                finally:
                    runner.runfiles.Create = orig_create
            finally:
                if old_rf is None:
                    os.environ.pop("RUNFILES_DIR", None)
                else:
                    os.environ["RUNFILES_DIR"] = old_rf
            self.assertEqual(config, "robot.toml")
            self.assertEqual(env["RUNFILES_DIR"], root)
            self.assertTrue(os.path.isfile(os.path.join(work_dir, "robot.toml")))
            self.assertTrue(os.path.isdir(
                os.path.join(work_dir, "bazel-bin", "external", "talos+")))
            self.assertEqual(config2, "robot.toml")
            self.assertEqual(env2["RUNFILES_DIR"], root)
            self.assertTrue(os.path.isfile(os.path.join(work_dir2, "robot.toml")))

    # workspace() must skip a top-level bazel-bin entry in main_dir
    # and never let a top-level external/ directory shadow bazel-bin/external.
    def test_launcher_runner_workspace_skips_bazel_bin_and_preserves_external(self):
        runner_path = runfiles.Create().Rlocation(
            "_main/talOS/build/launcher_runner.py")
        spec = importlib.util.spec_from_file_location(
            "launcher_runner_ws", runner_path)
        runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(runner)
        with tempfile.TemporaryDirectory() as tmp:
            root = os.path.join(tmp, "runfiles")
            put(os.path.join(root, "_main", "robot.toml"), "[robot]\n")
            put(os.path.join(root, "_main", "bazel-bin", "stale.txt"), "x\n")
            put(os.path.join(root, "_main", "external", "local.txt"), "local\n")
            launcher = os.path.join(
                root, "talos+", "talOS", "launcher", "launcher")
            put(launcher, "")
            with mock.patch.dict(os.environ, {"RUNFILES_DIR": root}):
                work_dir, config, _ = runner.workspace(
                    os.path.join(tmp, "work"), launcher, "_main/robot.toml")
            self.assertEqual(config, "robot.toml")
            self.assertTrue(os.path.isfile(
                os.path.join(work_dir, "external", "local.txt")))
            self.assertTrue(os.path.isdir(
                os.path.join(work_dir, "bazel-bin", "external", "talos+")))
            self.assertFalse(os.path.exists(
                os.path.join(work_dir, "bazel-bin", "external", "local.txt")))

    # sim() installs signal handlers before Popen,
    # forwards SIGHUP unless SIG_IGN, and returns 128 + (-rc) for signal exits.
    def test_launcher_runner_sim_signal_handling_and_exit_codes(self):
        runner_path = runfiles.Create().Rlocation(
            "_main/talOS/build/launcher_runner.py")
        spec = importlib.util.spec_from_file_location(
            "launcher_runner_sim", runner_path)
        runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(runner)
        with tempfile.TemporaryDirectory() as tmp:
            root = os.path.join(tmp, "runfiles")
            put(os.path.join(root, "_main", "robot.toml"), "[robot]\n")
            launcher = os.path.join(
                root, "talos+", "talOS", "launcher", "launcher")
            put(launcher, "")

            # 1. Handlers are installed BEFORE Popen; SIGHUP is forwarded when
            # not SIG_IGN and left untouched when SIG_IGN.
            seen_handlers = {}

            class _DummyChild:
                def wait(self):
                    return 0

            def _fake_popen(*_args, **_kwargs):
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    seen_handlers[sig] = signal.getsignal(sig)
                return _DummyChild()

            old_hup = signal.signal(signal.SIGHUP, signal.SIG_DFL)
            try:
                with mock.patch.dict(os.environ, {"RUNFILES_DIR": root}), \
                        mock.patch.object(runner.subprocess, "Popen",
                                          side_effect=_fake_popen):
                    self.assertEqual(
                        runner.sim(launcher, "_main/robot.toml", []), 0)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    self.assertTrue(callable(seen_handlers[sig]), sig)
                self.assertEqual(signal.getsignal(signal.SIGHUP), signal.SIG_DFL)

                seen_handlers.clear()
                signal.signal(signal.SIGHUP, signal.SIG_IGN)
                with mock.patch.dict(os.environ, {"RUNFILES_DIR": root}), \
                        mock.patch.object(runner.subprocess, "Popen",
                                          side_effect=_fake_popen):
                    self.assertEqual(
                        runner.sim(launcher, "_main/robot.toml", []), 0)
                self.assertEqual(seen_handlers[signal.SIGHUP], signal.SIG_IGN)
                self.assertEqual(signal.getsignal(signal.SIGHUP), signal.SIG_IGN)
            finally:
                signal.signal(signal.SIGHUP, old_hup)

            # 2. Real SIGHUP forwarding from runner to child launcher.
            marker = os.path.join(tmp, "sighup_received")
            hup_stub = (
                "import os, signal, sys\n"
                "def on_hup(*_):\n"
                f"    with open({marker!r}, 'w', encoding='utf-8') as f:\n"
                "        f.write('forwarded\\n')\n"
                "    sys.exit(0)\n"
                "signal.signal(signal.SIGHUP, on_hup)\n"
                "signal.alarm(5)\n"
                "os.kill(os.getppid(), signal.SIGHUP)\n"
                "signal.pause()\n"
            )
            put(launcher,
                "#!/bin/sh\n"
                f"exec {shlex.quote(sys.executable)} -c {shlex.quote(hup_stub)}\n")
            os.chmod(launcher, 0o755)
            old_hup = signal.signal(signal.SIGHUP, signal.SIG_DFL)
            try:
                with mock.patch.dict(os.environ, {"RUNFILES_DIR": root}):
                    rc = runner.sim(launcher, "_main/robot.toml", [])
            finally:
                signal.signal(signal.SIGHUP, old_hup)
            self.assertEqual(rc, 0)
            with open(marker, encoding="utf-8") as f:
                self.assertEqual(f.read(), "forwarded\n")

            # 3. Signal-killed child returns 128 + signum (not negative rc).
            kill_stub = "import os, signal; os.kill(os.getpid(), signal.SIGKILL)\n"
            put(launcher,
                "#!/bin/sh\n"
                f"exec {shlex.quote(sys.executable)} -c {shlex.quote(kill_stub)}\n")
            os.chmod(launcher, 0o755)
            with mock.patch.dict(os.environ, {"RUNFILES_DIR": root}):
                rc = runner.sim(launcher, "_main/robot.toml", [])
            self.assertEqual(rc, 128 + int(signal.SIGKILL))

    # REQ-OPS-25: empty, path-escaping, or duplicate node["name"]
    # and invalid lib["name"] must fail closed rather than destroying bin/lib/
    # or silently overwriting another node's binary and runfiles (a bundle
    # that kept one of two same-named nodes would not hold each node's
    # binary).
    def test_invalid_and_duplicate_node_names_fail_closed(self):
        for bad_name in ("", ".", "..", "../escape", "sub/node"):
            with self.subTest(bad_name=bad_name), tempfile.TemporaryDirectory() as tmp:
                binary = os.path.join(tmp, "src", "bin", "bad")
                put(binary, "binary")
                bad_node = {"name": bad_name, "target": "//bad:node",
                            "language": "cpp", "src_path": binary,
                            "runfiles": [], "shared_libs": []}
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", HARDWARE_NODE), bad_node],
                    ["//bad:node"])
                self.assertNotEqual(proc.returncode, 0,
                                    f"expected refusal for node name {bad_name!r}")
                self.assertIn("invalid node name", proc.stderr.lower())
                self.assertFalse(os.path.exists(os.path.join(tmp, "out", "bin")))
                self.assertFalse(os.path.exists(os.path.join(tmp, "out", "escape")))

        for bad_lib in ("", ".", "..", "../escape.so", "sub/libfoo.so",
                        "lib\\foo.so"):
            with self.subTest(bad_lib=bad_lib), tempfile.TemporaryDirectory() as tmp:
                lib_src = os.path.join(tmp, "src", "solib", "libbad.so")
                put(lib_src, "so-bytes")
                arm = node(tmp, "arm")
                arm["shared_libs"] = [{"src_path": lib_src, "name": bad_lib}]
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", HARDWARE_NODE), arm],
                    ["//arm:node"])
                self.assertNotEqual(proc.returncode, 0,
                                    f"expected refusal for lib name {bad_lib!r}")
                self.assertIn("invalid shared library name", proc.stderr.lower())
                self.assertFalse(os.path.exists(os.path.join(tmp, "out", "lib")))
                self.assertFalse(os.path.exists(os.path.join(tmp, "out", "escape.so")))

        with tempfile.TemporaryDirectory() as tmp:
            first_bin = os.path.join(tmp, "src", "bin", "arm_a")
            second_bin = os.path.join(tmp, "src", "bin", "arm_b")
            put(first_bin, "first-arm")
            put(second_bin, "second-arm")
            dup_a = {"name": "arm", "target": "//pkg_a:arm",
                     "language": "cpp", "src_path": first_bin,
                     "runfiles": [], "shared_libs": []}
            dup_b = {"name": "arm", "target": "//pkg_b:arm",
                     "language": "cpp", "src_path": second_bin,
                     "runfiles": [], "shared_libs": []}
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), dup_a, dup_b],
                ["//pkg_a:arm", "//pkg_b:arm"])
            self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("duplicate", proc.stderr.lower())

    # REQ-OPS-53: bundle_builder emits `testonly = true` in the top table of
    # bundle_manifest.toml before [studio] and [[nodes]], and tools/deploy.sh
    # install refuses that assembled bundle outside a Bazel test while allowing
    # it inside one.
    def test_assembled_testonly_bundle_emits_top_table_and_deploy_refuses_it(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            bridge = os.path.join(tmp, "src", "studio_bridge")
            put(bridge, "#!/bin/sh\n")
            os.chmod(bridge, 0o755)
            webroot = os.path.join(tmp, "src", "webroot")
            put(os.path.join(webroot, "index.html"), "<html></html>")
            put(os.path.join(webroot, "drive.html"), "<html></html>")
            studio = {
                "bridge_path": bridge,
                "bridge_label": "//studio/bridge:studio_bridge",
                "webroot_path": webroot,
            }
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), node(tmp, "arm")],
                ["//arm:node"],
                studio=studio,
                testonly=True,
                launcher_text="#!/bin/sh\nexit 0\n",
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            bundle = os.path.join(tmp, "out")
            manifest_path = os.path.join(bundle, "bundle_manifest.toml")
            with open(manifest_path, encoding="utf-8") as f:
                manifest_text = f.read()
            parsed = tomllib.loads(manifest_text)
            self.assertTrue(parsed.get("testonly"))
            # Must sit in the top table before [studio] and [[nodes]], which
            # deploy.sh reads via `awk '/^\[/ { exit }'`.
            top_table = manifest_text.split("\n[", 1)[0]
            self.assertIn("testonly = true", top_table)
            self.assertIn("[studio]", manifest_text)
            self.assertIn("[[nodes]]", manifest_text)

            deploy_sh = os.path.abspath(
                runfiles.Create().Rlocation("_main/tools/deploy.sh"))
            robot_env = {k: v for k, v in os.environ.items()
                         if k not in ("TEST_TMPDIR", "TEST_TARGET")}
            robot_prefix = os.path.join(tmp, "robot_prefix")
            refused = subprocess.run(
                ["bash", deploy_sh, "install", bundle, "--prefix", robot_prefix,
                 "--no-warm-up"],
                capture_output=True, text=True, env=robot_env)
            self.assertNotEqual(refused.returncode, 0, refused.stdout)
            self.assertIn("testonly", refused.stderr)
            self.assertFalse(os.path.lexists(robot_prefix), refused.stdout)

            test_dir = os.path.join(tmp, "bazel_test")
            test_prefix = os.path.join(test_dir, "prefix")
            test_env = dict(robot_env, TEST_TMPDIR=test_dir,
                            TEST_TARGET="//talOS/build:bundle_builder_test")
            allowed = subprocess.run(
                ["bash", deploy_sh, "install", bundle, "--prefix", test_prefix,
                 "--no-warm-up"],
                capture_output=True, text=True, env=test_env)
            self.assertEqual(allowed.returncode, 0, allowed.stderr)
            self.assertTrue(os.path.isfile(
                os.path.join(test_prefix, "current", "run.sh")))

    # REQ-DEV-33, REQ-OPS-34: optional bundle assets (e.g. companion web UIs)
    # are staged cleanly while refusing path traversal, reserved roots,
    # overlapping destinations, and `.toml` smuggling.
    def test_assets_stage_static_dirs_and_refuse_unsafe_or_toml_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            ui_dir = os.path.join(tmp, "src", "theia_webroot")
            put(os.path.join(ui_dir, "index.html"), "<html>theia</html>")
            put(os.path.join(ui_dir, "assets", "app.js"), "console.log(1);")
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), node(tmp, "arm")],
                ["//arm:node"],
                assets=[{
                    "src_path": ui_dir,
                    "dest": "theia/web/dist",
                    "label": "//:theia_webroot",
                }],
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue(os.path.isfile(
                os.path.join(tmp, "out", "theia", "web", "dist", "index.html")))
            self.assertTrue(os.path.isfile(
                os.path.join(tmp, "out", "theia", "web", "dist", "assets", "app.js")))

        # Refuses .toml inside an asset directory.
        with tempfile.TemporaryDirectory() as tmp:
            bad_dir = os.path.join(tmp, "src", "bad_ui")
            put(os.path.join(bad_dir, "index.html"), "<html></html>")
            put(os.path.join(bad_dir, "sneaky.toml"), "commissioned = true\n")
            proc = self.assemble(
                tmp, {"c/robot.toml": "[robot]\n"},
                [node(tmp, "hardware_node", HARDWARE_NODE), node(tmp, "arm")],
                ["//arm:node"],
                assets=[{
                    "src_path": bad_dir,
                    "dest": "theia/web/dist",
                    "label": "//:bad_ui",
                }],
            )
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn(".toml", proc.stderr)

        # Refuses traversal and reserved bundle roots.
        for bad_dest in ("../escape", "/abs/path", "config/extra", "bin/extra",
                         "studio/extra", "theia/../escape"):
            with self.subTest(bad_dest=bad_dest), tempfile.TemporaryDirectory() as tmp:
                ui_dir = os.path.join(tmp, "src", "ui")
                put(os.path.join(ui_dir, "index.html"), "<html></html>")
                proc = self.assemble(
                    tmp, {"c/robot.toml": "[robot]\n"},
                    [node(tmp, "hardware_node", HARDWARE_NODE), node(tmp, "arm")],
                    ["//arm:node"],
                    assets=[{
                        "src_path": ui_dir,
                        "dest": bad_dest,
                        "label": "//:ui",
                    }],
                )
                self.assertNotEqual(proc.returncode, 0, f"expected refusal for {bad_dest!r}")


if __name__ == "__main__":
    unittest.main()
