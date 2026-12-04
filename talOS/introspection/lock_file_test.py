"""lock_file_path against talos::introspect::LockFilePath (lock_file.h).

A Python tool that derives a different lock path than C++ either misses the
launcher's session lock or fails to remove its own lock file.
"""

import os
import subprocess
import unittest

from python.runfiles import runfiles
from talOS.introspection.lock_file import lock_file_path


class LockFileTest(unittest.TestCase):
    # REQ-OPS-02, REQ-OPS-03
    def test_matches_cpp_lock_file_path_across_namespaces(self):
        probe = runfiles.Create().Rlocation(
            "_main/talOS/introspection/lock_file_probe"
        )
        self.assertTrue(probe and os.path.isfile(probe), probe)
        base_env = {
            k: v for k, v in os.environ.items()
            if k not in ("TALOS_SHM_NAMESPACE", "TEST_TMPDIR")
        }
        cases = (
            ("default", {}),
            ("empty_test_tmpdir", {"TEST_TMPDIR": ""}),
            ("test_tmpdir_only", {"TEST_TMPDIR": "/tmp/talos-test-tmpdir"}),
            ("shm_namespace_only", {"TALOS_SHM_NAMESPACE": "session-1"}),
            (
                "shm_namespace_overrides_test_tmpdir",
                {
                    "TEST_TMPDIR": "/tmp/talos-test-tmpdir",
                    "TALOS_SHM_NAMESPACE": "session-2",
                },
            ),
            (
                "empty_shm_namespace_overrides_test_tmpdir",
                {
                    "TEST_TMPDIR": "/tmp/talos-test-tmpdir",
                    "TALOS_SHM_NAMESPACE": "",
                },
            ),
        )
        topics = (
            "/talos_session",
            "/talos_registry.6",
            "//talos_session",
            "/~0123456789abcdef",
        )
        for label, extra in cases:
            env = dict(base_env, **extra)
            for topic in topics:
                with self.subTest(case=label, topic=topic):
                    expected = subprocess.run(
                        [probe, topic],
                        env=env,
                        capture_output=True,
                        text=True,
                        check=True,
                    ).stdout.strip()
                    self.assertEqual(
                        str(lock_file_path(topic, env=env)), expected
                    )
                    if "TALOS_SHM_NAMESPACE" in extra:
                        self.assertEqual(
                            str(
                                lock_file_path(
                                    topic,
                                    namespace=extra["TALOS_SHM_NAMESPACE"],
                                    env=env,
                                )
                            ),
                            expected,
                        )


if __name__ == "__main__":
    unittest.main()
