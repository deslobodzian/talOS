"""Unit tests for talOS/build/bundle_smoke_test.py."""

import os
import subprocess
import tempfile
import unittest
from unittest import mock

from talOS.build import bundle_smoke_test as bst


class BundleSmokeTestUnitTest(unittest.TestCase):
    # REQ-OPS-48
    def test_clean_env_strips_bazel_python_and_linker_vars(self):
        fake_env = {
            "PATH": "/usr/bin",
            "PYTHONHOME": "/tmp/py",
            "PYTHONPATH": "/tmp/site",
            "RUNFILES_DIR": "/tmp/rf",
            "TEST_SRCDIR": "/tmp/src",
            "TALOS_SHM_NAMESPACE": "ns",
            "TALOS_LOG_DIR": "/tmp/logs",
            "LD_LIBRARY_PATH": "/tmp/lib",
            "DYLD_FALLBACK_LIBRARY_PATH": "/tmp/dylib",
            "HOME": "/home/robot",
        }
        with mock.patch.dict(os.environ, fake_env, clear=True):
            kept = bst.clean_env()
            self.assertEqual(
                kept,
                {
                    "PATH": "/usr/bin",
                    "TALOS_LOG_DIR": "/tmp/logs",
                    "HOME": "/home/robot",
                },
            )
            kept_no_log = bst.clean_env(strip_talos_log_dir=True)
            self.assertEqual(
                kept_no_log, {"PATH": "/usr/bin", "HOME": "/home/robot"}
            )

    # REQ-OPS-48
    def test_python_venvs_finds_venv_interpreters(self):
        with tempfile.TemporaryDirectory() as tmp:
            venv_bin = os.path.join(
                tmp, "bin/node_a.runfiles/_main/node_a.venv/bin"
            )
            os.makedirs(venv_bin)
            py = os.path.join(venv_bin, "python3")
            open(py, "w", encoding="utf-8").close()
            other = os.path.join(tmp, "bin/node_a.runfiles/other/bin")
            os.makedirs(other)
            open(os.path.join(other, "python3"), "w", encoding="utf-8").close()
            found = bst.python_venvs(tmp, {"binary": "bin/node_a"})
            self.assertEqual(found, [py])

    # REQ-OPS-50
    def test_boot_command_parses_exec_start_with_faked_linux_uname(self):
        with tempfile.TemporaryDirectory() as tmp:
            stub_deploy = os.path.join(tmp, "deploy.sh")
            with open(stub_deploy, "w", encoding="utf-8") as handle:
                handle.write(
                    "#!/bin/sh\n"
                    'if [ "$(uname)" != "Linux" ]; then exit 9; fi\n'
                    'echo "[Service]"\n'
                    'echo "ExecStart=/opt/talos/current/run.sh --flag value"\n'
                )
            os.chmod(stub_deploy, 0o755)
            argv = bst.boot_command("/opt/talos", deploy_sh=stub_deploy)
            self.assertEqual(
                argv, ["/opt/talos/current/run.sh", "--flag", "value"]
            )

    # REQ-OPS-50, REQ-OPS-47
    def test_check_install_ok_accepts_clean_and_rejects_warmup_warning(self):
        ok = subprocess.CompletedProcess(["deploy"], 0, "installed\n", "")
        bst.check_install_ok(self, ok)

        warned = subprocess.CompletedProcess(
            ["deploy"], 0, "", "warning: warm-up failed for node_a\n"
        )
        with self.assertRaises(AssertionError):
            bst.check_install_ok(self, warned)

        failed = subprocess.CompletedProcess(["deploy"], 1, "", "refused\n")
        with self.assertRaises(AssertionError):
            bst.check_install_ok(self, failed)

    # REQ-DEV-30
    def test_check_no_build_tree_references_catches_leaks_and_dangling_links(self):
        with tempfile.TemporaryDirectory() as tmp:
            installed = os.path.join(tmp, "installed")
            outside = os.path.join(tmp, "outside")
            os.makedirs(installed)
            os.makedirs(outside)
            good = os.path.join(installed, "ok.txt")
            with open(good, "w", encoding="utf-8") as handle:
                handle.write("clean content\n")
            bst.check_no_build_tree_references(
                self, installed, ["/build/execroot/"]
            )

            # Leaked build path in file contents.
            with open(good, "w", encoding="utf-8") as handle:
                handle.write("path=/build/execroot/foo\n")
            with self.assertRaises(AssertionError):
                bst.check_no_build_tree_references(
                    self, installed, ["/build/execroot/"]
                )
            with open(good, "w", encoding="utf-8") as handle:
                handle.write("clean\n")

            # Symlink escaping install tree.
            out_file = os.path.join(outside, "secret.txt")
            open(out_file, "w", encoding="utf-8").close()
            esc = os.path.join(installed, "escape")
            os.symlink(out_file, esc)
            with self.assertRaises(AssertionError):
                bst.check_no_build_tree_references(self, installed, [])
            os.unlink(esc)

            # Dangling symlink.
            dangling = os.path.join(installed, "dangling")
            os.symlink(os.path.join(installed, "missing"), dangling)
            with self.assertRaises(AssertionError):
                bst.check_no_build_tree_references(self, installed, [])

    # REQ-DEV-30
    def test_remove_readonly_tree_cleans_read_only_directories(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = os.path.join(tmp, "ro")
            sub = os.path.join(root, "sub")
            os.makedirs(sub)
            f = os.path.join(sub, "file.txt")
            open(f, "w", encoding="utf-8").close()
            os.chmod(sub, 0o555)
            os.chmod(root, 0o555)
            bst.remove_readonly_tree(root)
            self.assertFalse(os.path.exists(root))

    # REQ-DEV-30
    def test_preserve_failure_artifacts_writes_launch_log_and_sessions(self):
        with tempfile.TemporaryDirectory() as tmp:
            outputs = os.path.join(tmp, "undeclared")
            logs = os.path.join(tmp, "logs")
            os.makedirs(os.path.join(logs, "sess1"))
            with open(
                os.path.join(logs, "sess1", "graph.json"),
                "w",
                encoding="utf-8",
            ) as handle:
                handle.write("{}\n")
            with mock.patch.dict(
                os.environ, {"TEST_UNDECLARED_OUTPUTS_DIR": outputs}
            ):
                dest = bst.preserve_failure_artifacts(
                    logs,
                    install_output="install ok",
                    describe_output="describe err",
                )
            self.assertIsNotNone(dest)
            self.assertTrue(os.path.isfile(os.path.join(dest, "launch.log")))
            self.assertTrue(
                os.path.isfile(
                    os.path.join(dest, "sessions", "sess1", "graph.json")
                )
            )

    # REQ-OPS-34
    def test_make_bundle_smoke_test_case_binds_configuration(self):
        cleaned = []
        cls = bst.make_bundle_smoke_test_case(
            "_main/main_processor/robot_bundle",
            lazy_native_imports={"pose": ("mod_a", "mod_b")},
            check_drive=False,
            cleanup_shm_objects=("/autonomous/progress",),
            on_session_cleanup=cleaned.append,
            class_name="CustomBundleTest",
        )
        self.assertTrue(issubclass(cls, unittest.TestCase))
        self.assertTrue(issubclass(cls, bst.BundleSmokeTestMixin))
        self.assertEqual(cls.__name__, "CustomBundleTest")
        self.assertEqual(
            cls.BUNDLE_RLOCATION, "_main/main_processor/robot_bundle"
        )
        self.assertEqual(cls.LAZY_NATIVE_IMPORTS, {"pose": ("mod_a", "mod_b")})
        self.assertFalse(cls.CHECK_DRIVE)
        self.assertEqual(cls.CLEANUP_SHM_OBJECTS, ("/autonomous/progress",))
        cls.ON_SESSION_CLEANUP("ns-1")
        self.assertEqual(cleaned, ["ns-1"])


if __name__ == "__main__":
    unittest.main()
