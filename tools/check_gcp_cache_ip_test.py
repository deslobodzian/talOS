"""Unit tests for tools/check_gcp_cache_ip.py."""

import os
import subprocess
import sys
import tempfile
import unittest

try:
    from tools import check_gcp_cache_ip as cache_ip
except ModuleNotFoundError:
    import check_gcp_cache_ip as cache_ip


BAZELRC = """# Bazel settings
build --disk_cache=~/.cache/talos-bazel-disk
# build:gcp --remote_cache=grpc://1.2.3.4:9092
build:gcp --remote_cache=grpc://10.10.0.10:9092
build:gcp --disk_cache=
"""

ENV_SH = """# GCP CI settings
: "${PROJECT_ID:=<YOUR_TALOS_PROJECT_ID>}"
# : "${CACHE_IP:=1.2.3.4}"
: "${CACHE_IP:=10.10.0.10}"
"""


class CheckGcpCacheIpTest(unittest.TestCase):
    def test_matching_ip_passes(self):
        self.assertEqual(cache_ip.check(BAZELRC, ENV_SH), [])

    def test_supported_syntax_variants_pass(self):
        bazelrc_variants = (
            "build:gcp --remote_cache grpc://10.20.30.40:9092\n",
            "build:gcp --disk_cache= --remote_cache=grpc://10.20.30.40:9092\n",
            "build:gcp \\\n  --remote_cache=grpc://10.20.30.40:9092\n",
        )
        env_variants = (
            ': "${CACHE_IP:-10.20.30.40}"\n',
            "CACHE_IP=10.20.30.40\n",
            'export CACHE_IP="10.20.30.40"\n',
        )
        for brc in bazelrc_variants:
            for env in env_variants:
                with self.subTest(brc=brc, env=env):
                    self.assertEqual(cache_ip.check(brc, env), [])

    def test_differing_ips_fail(self):
        problems = cache_ip.check(
            "build:gcp --remote_cache=grpc://10.10.0.10:9092\n",
            ': "${CACHE_IP:=10.10.0.99}"\n',
        )
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("10.10.0.10", problems[0])
        self.assertIn("10.10.0.99", problems[0])
        self.assertIn(".bazelrc", problems[0])
        self.assertIn("scripts/gcp-cicd.env.sh", problems[0])

    def test_missing_or_unparseable_inputs_fail_closed(self):
        bad_bazelrcs = (
            ("none bazelrc", None),
            ("missing remote_cache", "build:gcp --disk_cache=\n"),
            ("wrong config", "build:ci --remote_cache=grpc://10.10.0.10:9092\n"),
            ("wrong scheme", "build:gcp --remote_cache=https://10.10.0.10:9092\n"),
            ("missing port", "build:gcp --remote_cache=grpc://10.10.0.10\n"),
            ("bad port", "build:gcp --remote_cache=grpc://10.10.0.10:70000\n"),
            ("bad ip", "build:gcp --remote_cache=grpc://not_an_ip:9092\n"),
            ("out of range ip", "build:gcp --remote_cache=grpc://10.10.0.300:9092\n"),
            (
                "duplicate remote_cache",
                "build:gcp --remote_cache=grpc://10.10.0.10:9092\n"
                "build:gcp --remote_cache=grpc://10.10.0.10:9092\n",
            ),
        )
        for name, brc in bad_bazelrcs:
            with self.subTest(name=name):
                problems = cache_ip.check(brc, ENV_SH)
                self.assertGreaterEqual(len(problems), 1, problems)
                self.assertIn(".bazelrc", problems[0])

        bad_envs = (
            ("none env", None),
            ("missing CACHE_IP", ': "${PROJECT_ID:=foo}"\n'),
            ("empty CACHE_IP", ': "${CACHE_IP:=}"\n'),
            ("non-ip CACHE_IP", ': "${CACHE_IP:=cache.internal}"\n'),
            (
                "duplicate CACHE_IP",
                ': "${CACHE_IP:=10.10.0.10}"\nCACHE_IP=10.10.0.10\n',
            ),
        )
        for name, env in bad_envs:
            with self.subTest(name=name):
                problems = cache_ip.check(BAZELRC, env)
                self.assertGreaterEqual(len(problems), 1, problems)
                self.assertIn("scripts/gcp-cicd.env.sh", problems[0])

    def test_cli_checks_repo_files_and_fails_closed(self):
        script = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "check_gcp_cache_ip.py",
        )
        env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        env.update(
            GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com",
        )
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "repo")
            os.makedirs(os.path.join(repo, "scripts"), exist_ok=True)

            def run(*args, cwd=repo):
                proc = subprocess.run(
                    [sys.executable, script, *args],
                    cwd=cwd,
                    env=env,
                    capture_output=True,
                    text=True,
                )
                return proc.returncode, proc.stdout + proc.stderr

            # Bad CLI arg fails closed with exit 2.
            code, _ = run("--unknown", cwd=tmp)
            self.assertEqual(code, 2)

            # Outside git and missing files fails closed.
            code, _ = run(cwd=tmp)
            self.assertEqual(code, 2)

            subprocess.run(["git", "init", "-q", "--template="], cwd=repo, env=env, check=True)

            # Missing files fail closed.
            code, out = run()
            self.assertNotEqual(code, 0, out)

            with open(os.path.join(repo, ".bazelrc"), "w", encoding="utf-8") as f:
                f.write(BAZELRC)
            with open(os.path.join(repo, "scripts/gcp-cicd.env.sh"), "w", encoding="utf-8") as f:
                f.write(ENV_SH)
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)

            code, out = run()
            self.assertEqual(code, 0, out)
            self.assertIn("10.10.0.10", out)

            # Mismatched IP fails with exit 1.
            with open(os.path.join(repo, "scripts/gcp-cicd.env.sh"), "w", encoding="utf-8") as f:
                f.write(': "${CACHE_IP:=10.10.0.11}"\n')
            code, out = run()
            self.assertEqual(code, 1, out)
            self.assertIn("10.10.0.10", out)
            self.assertIn("10.10.0.11", out)


if __name__ == "__main__":
    unittest.main()
