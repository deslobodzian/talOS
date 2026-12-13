"""This repository's bundle installs and runs away from the build that made it.

The bundle a repository depending on talOS builds (`//:robot_bundle`, its nodes under @talos's external
repository name and this repository's) is installed the way the robot gets
it, with talOS's `deploy.sh install` into a fresh prefix:

- install exits 0 without a warm-up warning: every member ran once from its
  installed path, and the bundle's own launcher accepted the graph
  (`run.sh --describe-only`, which install runs before selecting it);
- the installed `run.sh --describe-only` describes every node the manifest
  launches, plus the hardware bridge (and the Studio bridge, when the
  bundle carries Studio), from the install;
- nothing in the install leads back to the build: it is installed from a
  copy of the bundle that is removed before the describe, which runs with no
  Bazel runfiles variables in its environment, and no link in the install
  resolves outside it, nor does any file name Bazel's output base, this
  repository's checkout or talOS's.

About 2 s: two copies of the bundle, the install's warm-up and graph check,
and one more describe.
"""

import ast
import os
import sys
import tempfile
import unittest

from talOS.build import bundle_smoke_test as bst

# Bounds only a hang; each step takes about a second.
STEP_TIMEOUT_S = 50


def manifest_nodes():
    """NODES of robot_manifest.bzl: what robot.toml launches."""
    with open(bst.rlocation("_main/robot_manifest.bzl"), encoding="utf-8") as f:
        module = ast.parse(f.read())
    for statement in module.body:
        if (isinstance(statement, ast.Assign)
                and [t.id for t in statement.targets] == ["NODES"]):
            return ast.literal_eval(statement.value)
    raise AssertionError("robot_manifest.bzl has no NODES")


class BundleInstallTest(unittest.TestCase):
    # REQ-DEV-30, REQ-OPS-47: a dependent repository's bundle installs and
    # describes from the install, and install warns of no member that failed
    # to run from its installed path.
    def test_installed_bundle_describes_without_the_build(self):
        deploy = bst.deploy_script(env_var="")
        test_file = bst.rlocation("_main/bundle_install_test.py")
        env = bst.clean_env(strip_talos_log_dir=True)
        # Keep scratch directories inside TEST_TMPDIR and restore write bits on
        # deploy.sh's read-only install tree before teardown so nothing leaks.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR"),
                ignore_cleanup_errors=True) as tmp:
            prefix = os.path.join(tmp, "prefix")
            step_env = dict(env, TMPDIR=tmp)
            installed_out = ""
            try:
                install, where, manifest, bundle = bst.install_bundle(
                    "_main/robot_bundle",
                    prefix,
                    tmp_dir=tmp,
                    deploy_sh=deploy,
                    dereference_symlinks=False,
                    remove_staging=True,
                    env=step_env,
                    timeout_s=STEP_TIMEOUT_S,
                )
                installed_out = install.stdout + install.stderr
                bst.check_install_ok(self, install)
                self.assertNotIn("warning: warm-up", installed_out)

                avoid = bst.build_tree_paths(
                    bundle, deploy, extra_files=(test_file,)
                )
                bst.check_no_build_tree_references(self, where, avoid)

                graph = bst.check_boot_command_describes_all_nodes(
                    self,
                    prefix,
                    manifest,
                    tmp,
                    deploy_sh=deploy,
                    use_boot_command=False,
                    install_output=installed_out,
                    timeout_s=STEP_TIMEOUT_S,
                )
                # The config's nodes and the hardware bridge, as the bundle
                # holds them, and its Studio bridge once its talos_bundle names
                # one (README.md, "Studio").
                studio = ["studio_bridge"] if "studio" in manifest else []
                self.assertEqual(
                    len(graph["nodes"]),
                    len(manifest_nodes()) + 1 + len(studio),
                )
            except BaseException:
                if os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR"):
                    kept = bst.preserve_failure_artifacts(
                        None,
                        install_output=installed_out,
                        subdir="bundle_install_failure",
                    )
                    if kept:
                        print(
                            "bundle_install_test: failure artifacts preserved: "
                            f"{kept}",
                            file=sys.stderr,
                        )
                raise
            finally:
                bst.chmod_dirs_writable(tmp)


if __name__ == "__main__":
    unittest.main()
