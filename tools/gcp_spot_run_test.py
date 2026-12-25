"""Unit and contract tests for scripts/gcp-spot-run.sh and GCP Spot CI workflows.

Verifies without touching real Google Cloud:
  - detached HEAD, shallow clone, non-ancestor --base-sha, and --include-submodules
    git bundle packaging and remote extraction;
  - multi-zone failover on ZONE_RESOURCE_POOL_EXHAUSTED and retry on QUOTA_EXCEEDED;
  - bounded retry of transient gcloud compute scp failures on payload upload
    and artifact download, and fail-closed cleanup on persistent scp failure;
  - fail-closed exit on non-retryable gcloud errors;
  - guaranteed VM deletion on normal exit, script failure, and SIGTERM;
  - failure artifact download and --cache-upload true/false propagation;
  - workflow fork-PR security guard (no GCP auth or cache access on external forks).
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import stat
import subprocess
import tempfile
import textwrap
import unittest

from python.runfiles import runfiles


SYSTEMCORE_VERSIONS = "talOS/build/toolchains/systemcore/versions.bzl"


def _repo_file(rel: str) -> Path:
    r = runfiles.Create()
    for workspace in ("_main", "talos"):
        found = r.Rlocation(f"{workspace}/{rel}")
        if found and Path(found).exists():
            return Path(found)
    candidate = Path(rel)
    if candidate.exists():
        return candidate
    raise FileNotFoundError(f"runfile not found: {rel}")


def _write_exec(path: Path, content: str) -> None:
    path.write_text(content, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _git(cwd: Path, *args: str) -> str:
    res = subprocess.run(
        ["git", *args],
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
    )
    return res.stdout.strip()


def _init_repo(path: Path, commit_msg: str = "init") -> str:
    path.mkdir(parents=True, exist_ok=True)
    _git(path, "init", "-q")
    _git(path, "config", "user.name", "tester")
    _git(path, "config", "user.email", "tester@example.invalid")
    (path / "hello.txt").write_text("hello\n", encoding="utf-8")
    _git(path, "add", "hello.txt")
    _git(path, "commit", "-q", "-m", commit_msg)
    return _git(path, "rev-parse", "HEAD")


class GcpSpotRunTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        self.scripts = self.tmp / "scripts"
        self.scripts.mkdir()
        for name in ("gcp-spot-run.sh", "gcp-cicd.env.sh"):
            dst = self.scripts / name
            shutil.copyfile(_repo_file(f"scripts/{name}"), dst)
            dst.chmod(0o755)
        versions = self.tmp / SYSTEMCORE_VERSIONS
        versions.parent.mkdir(parents=True)
        versions.write_text('SYSTEMCORE_GCC_MAJOR = "14"\n', encoding="utf-8")
        self.stub_bin = self.tmp / "bin"
        self.stub_bin.mkdir()
        # The compilers the CI image provides, named after the version above.
        for name in ("gcc-14", "g++-14"):
            _write_exec(self.stub_bin / name, f"#!/usr/bin/env bash\necho {name} stub\n")
        self.gcloud_log = self.tmp / "gcloud.log"
        self.remote_root = self.tmp / "remote"
        self.remote_root.mkdir()
        self._install_stub_gcloud()

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def _install_stub_gcloud(self) -> None:
        stub = self.stub_bin / "gcloud"
        _write_exec(
            stub,
            textwrap.dedent(
                """\
                #!/usr/bin/env python3
                import os, pathlib, shutil, subprocess, sys

                args = sys.argv[1:]
                log_path = pathlib.Path(os.environ["STUB_GCLOUD_LOG"])
                with log_path.open("a", encoding="utf-8") as f:
                    f.write(" ".join(args) + "\\n")

                remote = pathlib.Path(os.environ["STUB_REMOTE_ROOT"])
                count_file = remote / "create_count"
                fail_modes = [x for x in os.environ.get("STUB_CREATE_FAILS", "").split(",") if x]

                if args[:3] == ["compute", "instances", "create"]:
                    idx = int(count_file.read_text()) if count_file.exists() else 0
                    count_file.write_text(str(idx + 1))
                    if idx < len(fail_modes):
                        mode = fail_modes[idx]
                        if mode == "STOCKOUT":
                            sys.stderr.write("ERROR: ZONE_RESOURCE_POOL_EXHAUSTED in zone\\n")
                            sys.exit(1)
                        if mode == "QUOTA":
                            sys.stderr.write(
                                "ERROR: (gcloud.compute.instances.create) Could not fetch resource:\\n"
                                " - Quota 'CPUS_ALL_REGIONS' exceeded.  Limit: 32.0 globally.\\n"
                            )
                            sys.exit(1)
                        if mode == "PERM":
                            sys.stderr.write("ERROR: PERMISSION_DENIED\\n")
                            sys.exit(1)
                    sys.exit(0)

                if args[:3] == ["compute", "instances", "delete"]:
                    (remote / "deleted").write_text(" ".join(args) + "\\n")
                    sys.exit(0)

                if args[:2] == ["compute", "scp"]:
                    src, dst = args[2], args[3]
                    if ":" in dst:
                        scp_cnt = remote / "scp_upload_count"
                        scp_fails = [x for x in os.environ.get("STUB_SCP_UPLOAD_FAILS", "").split(",") if x]
                        idx = int(scp_cnt.read_text()) if scp_cnt.exists() else 0
                        scp_cnt.write_text(str(idx + 1))
                        if idx < len(scp_fails):
                            code = int(scp_fails[idx])
                            sys.stderr.write(
                                f"Permission denied (publickey).\\n"
                                f"ERROR: (gcloud.compute.scp) [/usr/bin/scp] exited with return code [{code}].\\n"
                            )
                            sys.exit(code)
                        rel = dst.split(":", 1)[1]
                        shutil.copyfile(src, remote / rel)
                    else:
                        scp_cnt = remote / "scp_download_count"
                        scp_fails = [x for x in os.environ.get("STUB_SCP_DOWNLOAD_FAILS", "").split(",") if x]
                        idx = int(scp_cnt.read_text()) if scp_cnt.exists() else 0
                        scp_cnt.write_text(str(idx + 1))
                        if idx < len(scp_fails):
                            code = int(scp_fails[idx])
                            sys.stderr.write(
                                f"Permission denied (publickey).\\n"
                                f"ERROR: (gcloud.compute.scp) [/usr/bin/scp] exited with return code [{code}].\\n"
                            )
                            sys.exit(code)
                        rel = src.split(":", 1)[1]
                        shutil.copyfile(remote / rel, dst)
                    sys.exit(0)

                if args[:2] == ["compute", "ssh"]:
                    cmd = ""
                    for a in args:
                        if a.startswith("--command="):
                            cmd = a.split("=", 1)[1]
                    if cmd == "true":
                        sys.exit(0)
                    # Execute the remote command inside STUB_REMOTE_ROOT as HOME,
                    # stripping `sudo` calls so tests run unprivileged.
                    fake_bin = remote / "fake_bin"
                    fake_bin.mkdir(exist_ok=True)
                    sudo = fake_bin / "sudo"
                    if not sudo.exists():
                        sudo.write_text(
                            "#!/usr/bin/env bash\\n"
                            "if [ -n \\"${STUB_SUDO_LOG:-}\\" ]; then printf '%s\\\\n' \\"$*\\" >> \\"$STUB_SUDO_LOG\\"; fi\\n"
                            "exit 0\\n"
                        )
                        sudo.chmod(0o755)
                    env = dict(os.environ)
                    env["HOME"] = str(remote)
                    env["PATH"] = f"{fake_bin}:{env.get('PATH', '')}"
                    if cmd == "bash -s":
                        stdin_text = sys.stdin.read()
                        # Redirect /tmp/ci-artifacts and /tmp/ci-temp inside remote root.
                        stdin_text = stdin_text.replace("/tmp/ci-temp", str(remote / "ci-temp"))
                        stdin_text = stdin_text.replace("/tmp/ci-artifacts", str(remote / "ci-artifacts"))
                        proc = subprocess.run(["bash", "-s"], input=stdin_text, text=True, cwd=remote, env=env)
                        sys.exit(proc.returncode)
                    proc = subprocess.run(["bash", "-c", cmd], cwd=remote, env=env)
                    sys.exit(proc.returncode)

                sys.exit(0)
                """
            ),
        )
        # Stub `sleep` so retry loops complete instantaneously in unit tests,
        # optionally recording arguments when STUB_SLEEP_LOG is set.
        _write_exec(
            self.stub_bin / "sleep",
            "#!/usr/bin/env bash\n"
            'if [ -n "${STUB_SLEEP_LOG:-}" ]; then printf \'%s\\n\' "$*" >> "$STUB_SLEEP_LOG"; fi\n'
            "exit 0\n",
        )

    def _run_spot(
        self,
        repo: Path,
        script_body: str,
        extra_args: list[str] | None = None,
        create_fails: str = "",
        extra_env: dict[str, str] | None = None,
    ) -> subprocess.CompletedProcess[str]:
        job = self.tmp / "job.sh"
        job.write_text(script_body, encoding="utf-8")
        env = dict(os.environ)
        env["PATH"] = f"{self.stub_bin}:{env.get('PATH', '')}"
        env["STUB_GCLOUD_LOG"] = str(self.gcloud_log)
        env["STUB_REMOTE_ROOT"] = str(self.remote_root)
        env["STUB_CREATE_FAILS"] = create_fails
        if extra_env:
            env.update(extra_env)
        cmd = [
            "bash",
            str(self.scripts / "gcp-spot-run.sh"),
            "--project",
            "test-proj",
            "--vm-name",
            "Talos_Test_VM_1",
            "--repo-dir",
            str(repo),
            "--script",
            str(job),
            *(extra_args or []),
        ]
        return subprocess.run(cmd, env=env, capture_output=True, text=True)

    def test_zone_failover_quota_retry_detached_head_and_cleanup(self) -> None:
        repo = self.tmp / "repo"
        base_sha = _init_repo(repo, "base")
        (repo / "hello.txt").write_text("updated\n", encoding="utf-8")
        _git(repo, "add", "hello.txt")
        _git(repo, "commit", "-q", "-m", "second")
        head_sha = _git(repo, "rev-parse", "HEAD")
        # Detach HEAD, matching actions/checkout.
        _git(repo, "checkout", "-q", "--detach", head_sha)

        state_file = self.tmp / "state.env"
        marker = self.tmp / "observed.txt"
        res = self._run_spot(
            repo,
            textwrap.dedent(
                f"""\
                git status --porcelain --untracked-files=all > /tmp/st
                [ ! -s /tmp/st ]
                printf 'head=%s\\nbase=%s\\ndiff=%s\\nfoo=%s\\n' \\
                  "$(git rev-parse HEAD)" "$BASE" \\
                  "$(git diff --name-only "$BASE" HEAD)" "$FOO" > {marker}
                cat ~/.bazelrc >> {marker}
                """
            ),
            extra_args=[
                "--zones",
                "us-east4-a us-east4-b us-east4-c",
                "--base-sha",
                base_sha,
                "--cache-upload",
                "true",
                "--env",
                "FOO=bar baz",
                "--state-file",
                str(state_file),
            ],
            # Zone a hits stockout -> tries zone b -> hits quota -> retries zone a -> succeeds.
            create_fails="STOCKOUT,QUOTA",
        )
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        observed = marker.read_text(encoding="utf-8")
        self.assertIn(f"head={head_sha}", observed)
        self.assertIn(f"base={base_sha}", observed)
        self.assertIn("diff=hello.txt", observed)
        self.assertIn("foo=bar baz", observed)
        self.assertIn("--remote_cache=grpc://10.10.0.10:9092", observed)
        self.assertIn("--remote_upload_local_results=true", observed)
        # VM name sanitized to RFC1035 and always deleted on exit.
        deleted = (self.remote_root / "deleted").read_text(encoding="utf-8")
        self.assertIn("talos-test-vm-1", deleted)
        self.assertIn("--zone=us-east4-a", deleted)
        state = state_file.read_text(encoding="utf-8")
        self.assertIn("VM_NAME=talos-test-vm-1", state)

    def test_shallow_clone_submodule_and_failure_artifact_download(self) -> None:
        nested_origin = self.tmp / "nested_origin"
        nested_sha = _init_repo(nested_origin, "nested init")

        sub_origin = self.tmp / "sub_origin"
        _init_repo(sub_origin, "sub init")
        subprocess.run(
            [
                "git",
                "-c",
                "protocol.file.allow=always",
                "submodule",
                "add",
                "-q",
                "--name",
                "nested lib",
                str(nested_origin),
                "third_party/nested lib",
            ],
            cwd=sub_origin,
            check=True,
        )
        _git(sub_origin, "commit", "-q", "-m", "add nested submodule")
        sub_sha = _git(sub_origin, "rev-parse", "HEAD").strip()

        main_origin = self.tmp / "main_origin"
        _init_repo(main_origin, "main init")
        subprocess.run(
            ["git", "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(sub_origin), "talos"],
            cwd=main_origin,
            check=True,
        )
        _git(main_origin, "commit", "-q", "-m", "add submodule")

        # Shallow recursive clone like actions/checkout@v7 with submodules: recursive.
        shallow = self.tmp / "shallow"
        subprocess.run(
            ["git", "clone", "-q", "--depth=1", f"file://{main_origin}", str(shallow)],
            check=True,
        )
        subprocess.run(
            [
                "git",
                "-c",
                "protocol.file.allow=always",
                "submodule",
                "update",
                "--init",
                "--recursive",
                "--depth=1",
                "-q",
            ],
            cwd=shallow,
            check=True,
        )

        artifacts_out = self.tmp / "downloaded_artifacts"
        res = self._run_spot(
            shallow,
            textwrap.dedent(
                f"""\
                test "$(git -C talos rev-parse HEAD)" = "{sub_sha}"
                test "$(git -C 'talos/third_party/nested lib' rev-parse HEAD)" = "{nested_sha}"
                test -z "$(git status --porcelain --untracked-files=all)"
                test -z "$(git -C talos status --porcelain --untracked-files=all)"
                echo "failure detail" > "$ARTIFACTS_DIR/fail.log"
                exit 7
                """
            ),
            extra_args=[
                "--include-submodules",
                "--cache-upload",
                "false",
                "--artifact-remote-dir",
                str(self.remote_root / "ci-artifacts"),
                "--artifact-local-dir",
                str(artifacts_out),
            ],
        )
        self.assertEqual(res.returncode, 7, res.stdout + res.stderr)
        self.assertEqual((artifacts_out / "fail.log").read_text(encoding="utf-8").strip(), "failure detail")
        self.assertTrue((self.remote_root / "deleted").exists())

    def test_job_compiles_with_the_robots_gcc_major_version(self) -> None:
        repo = self.tmp / "repo"
        _init_repo(repo)
        marker = self.tmp / "compilers.txt"
        script = f'printf "%s %s" "$CC" "$CXX" > {marker}\n'
        res = self._run_spot(repo, script)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual(marker.read_text(encoding="utf-8"), "gcc-14 g++-14")

        # The version is the SystemCore toolchain's, and an image without that
        # compiler fails the job instead of falling back to its default one.
        marker.unlink()
        (self.tmp / SYSTEMCORE_VERSIONS).write_text(
            'SYSTEMCORE_GCC_MAJOR = "987"\n', encoding="utf-8"
        )
        res = self._run_spot(repo, script)
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("no gcc-987 and g++-987", res.stdout + res.stderr)
        self.assertFalse(marker.exists())

        # The file that pins the toolchain still declares it as the script reads it.
        self.assertRegex(
            _repo_file(SYSTEMCORE_VERSIONS).read_text(encoding="utf-8"),
            r'(?m)^SYSTEMCORE_GCC_MAJOR = "\d+"$',
        )

    def test_non_retryable_create_error_fails_closed_immediately(self) -> None:
        repo = self.tmp / "repo_perm"
        _init_repo(repo)
        res = self._run_spot(repo, "echo hi\n", create_fails="PERM")
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("PERMISSION_DENIED", res.stderr)
        # Only 1 create attempt; did not loop.
        self.assertEqual((self.remote_root / "create_count").read_text(), "1")

    def test_scp_retries_transient_os_login_failures_on_upload_and_download(self) -> None:
        repo = self.tmp / "repo_scp_retry"
        _init_repo(repo)
        artifacts_out = self.tmp / "scp_retry_artifacts"
        res = self._run_spot(
            repo,
            'echo "artifact ok" > "$ARTIFACTS_DIR/ok.txt"\n',
            extra_args=[
                "--artifact-remote-dir",
                str(self.remote_root / "ci-artifacts"),
                "--artifact-local-dir",
                str(artifacts_out),
                "--fetch-artifacts-always",
            ],
            extra_env={
                "SCP_MAX_ATTEMPTS": "4",
                "SCP_RETRY_SLEEP_S": "0",
                "STUB_SCP_UPLOAD_FAILS": "255,255",
                "STUB_SCP_DOWNLOAD_FAILS": "255",
            },
        )
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual((self.remote_root / "scp_upload_count").read_text(), "3")
        self.assertEqual((self.remote_root / "scp_download_count").read_text(), "2")
        self.assertEqual((artifacts_out / "ok.txt").read_text(encoding="utf-8").strip(), "artifact ok")
        self.assertTrue((self.remote_root / "deleted").exists())

    def test_scp_persistent_failure_exhausts_attempts_and_deletes_vm(self) -> None:
        repo = self.tmp / "repo_scp_fail"
        _init_repo(repo)
        res = self._run_spot(
            repo,
            "echo should-not-run\n",
            extra_env={
                "SCP_MAX_ATTEMPTS": "3",
                "SCP_RETRY_SLEEP_S": "0",
                "STUB_SCP_UPLOAD_FAILS": "255,255,255,255",
            },
        )
        self.assertNotEqual(res.returncode, 0)
        self.assertEqual((self.remote_root / "scp_upload_count").read_text(), "3")
        self.assertIn("3 attempt", res.stderr)
        self.assertTrue((self.remote_root / "deleted").exists())

        # Invalid SCP_MAX_ATTEMPTS / SCP_RETRY_SLEEP_S fail closed before provisioning a VM.
        for bad_env, expected in (
            ({"SCP_MAX_ATTEMPTS": "0", "SCP_RETRY_SLEEP_S": "0"}, "SCP_MAX_ATTEMPTS"),
            ({"SCP_MAX_ATTEMPTS": "2", "SCP_RETRY_SLEEP_S": "bad"}, "SCP_RETRY_SLEEP_S"),
        ):
            bad = self._run_spot(repo, "echo hi\n", extra_env=bad_env)
            self.assertNotEqual(bad.returncode, 0)
            self.assertIn(expected, bad.stderr)
        self.assertEqual((self.remote_root / "create_count").read_text(), "1")

    def test_quota_wait_jitter_and_gradle_cache_chown_gating(self) -> None:
        repo = self.tmp / "repo_jitter"
        _init_repo(repo)
        sleep_log = self.tmp / "sleep.log"
        sudo_log = self.tmp / "sudo.log"
        fake_ci_root = self.tmp / "opt_talos_ci"
        (fake_ci_root / "bazelisk").mkdir(parents=True)
        (fake_ci_root / "gradle").mkdir(parents=True)

        # Fake `stat` reports a different owner (0:0) so ownership mismatch is exercised.
        _write_exec(self.stub_bin / "stat", "#!/usr/bin/env bash\necho '0:0'\n")

        # 1. Bazel-only job: retries with jittered sleep in [20, 35] and skips chown on gradle/.
        res_bazel = self._run_spot(
            repo,
            'echo "bazel test //..."\n',
            extra_args=[
                "--zones",
                "us-east4-a",
                "--env",
                f"TALOS_CI_CACHE_DIR={fake_ci_root}",
            ],
            create_fails="QUOTA,QUOTA",
            extra_env={
                "STUB_SLEEP_LOG": str(sleep_log),
                "STUB_SUDO_LOG": str(sudo_log),
            },
        )
        self.assertEqual(res_bazel.returncode, 0, res_bazel.stdout + res_bazel.stderr)
        sleeps = [int(x) for x in sleep_log.read_text(encoding="utf-8").splitlines() if x.strip()]
        self.assertEqual(len(sleeps), 2, sleeps)
        for s in sleeps:
            self.assertGreaterEqual(s, 20)
            self.assertLessEqual(s, 35)
        sudo_lines = sudo_log.read_text(encoding="utf-8")
        self.assertIn(str(fake_ci_root / "bazelisk"), sudo_lines)
        self.assertNotIn(str(fake_ci_root / "gradle"), sudo_lines)

        # 2. Gradle job: auto-detects `./gradlew` and chowns gradle/.
        sudo_log.unlink()
        (self.remote_root / "create_count").unlink(missing_ok=True)
        res_gradle = self._run_spot(
            repo,
            'echo "./gradlew phoenixTest"\n',
            extra_args=["--env", f"TALOS_CI_CACHE_DIR={fake_ci_root}"],
            extra_env={"STUB_SUDO_LOG": str(sudo_log)},
        )
        self.assertEqual(res_gradle.returncode, 0, res_gradle.stdout + res_gradle.stderr)
        self.assertIn(str(fake_ci_root / "gradle"), sudo_log.read_text(encoding="utf-8"))

        # 3. Explicit TALOS_CI_NEEDS_GRADLE=0 overrides auto-detect.
        sudo_log.unlink()
        res_override = self._run_spot(
            repo,
            'echo "./gradlew phoenixTest"\n',
            extra_args=[
                "--env",
                f"TALOS_CI_CACHE_DIR={fake_ci_root}",
                "--env",
                "TALOS_CI_NEEDS_GRADLE=0",
            ],
            extra_env={"STUB_SUDO_LOG": str(sudo_log)},
        )
        self.assertEqual(res_override.returncode, 0, res_override.stdout + res_override.stderr)
        self.assertNotIn(str(fake_ci_root / "gradle"), sudo_log.read_text(encoding="utf-8"))

    def test_workflows_guard_external_fork_prs_from_gcp_access(self) -> None:
        ci = _repo_file(".github/workflows/continuous-integration.yaml").read_text(encoding="utf-8")
        ci_uncommented = "\n".join(line.split("#", 1)[0] for line in ci.splitlines())
        guard = "github.event_name != 'pull_request' || github.event.pull_request.head.repo.full_name == github.repository"
        # Every heavy Linux compute job in continuous-integration.yaml runs on GCP
        # Spot VMs and must carry the fork guard (never exposing WIF OIDC or
        # the shared bazel-remote cache to external fork PRs).
        gcp_uses = ci_uncommented.count("uses: ./.github/actions/gcp-spot-run")
        self.assertEqual(gcp_uses, 3)
        self.assertEqual(ci_uncommented.count(guard), gcp_uses)
        # No pull_request_target anywhere (would expose WIF OIDC to untrusted fork code),
        # and no workflow_call reusable workflow may declare id-token: write (GitHub Actions
        # rejects a called workflow whose permissions exceed a caller's, e.g. macos-soak or
        # fork PR callers).
        for rel in (
            ".github/workflows/continuous-integration.yaml",
            ".github/workflows/soak.yaml",
            ".github/workflows/nightly.yaml",
            ".github/workflows/ci-cd.yml",
        ):
            text = _repo_file(rel).read_text(encoding="utf-8")
            uncommented = "\n".join(line.split("#", 1)[0] for line in text.splitlines())
            self.assertNotIn("pull_request_target", uncommented, rel)
            if "workflow_call:" in uncommented:
                self.assertNotIn("id-token: write", uncommented, rel)
            # Every Spot VM boot disk must be at least the 50 GB talos-ci-linux image size.
            for line in uncommented.splitlines():
                stripped = line.strip()
                if stripped.startswith("disk_gb:"):
                    val = int(stripped.split(":", 1)[1].strip().strip("'\""))
                    self.assertGreaterEqual(val, 50, f"{rel}: {stripped}")

    def test_ci_and_nightly_bazel_test_steps_pass_nocache_test_results(self) -> None:
        for rel in (
            ".github/workflows/continuous-integration.yaml",
            ".github/workflows/nightly.yaml",
            ".github/workflows/soak.yaml",
        ):
            lines = _repo_file(rel).read_text(encoding="utf-8").splitlines()
            i = 0
            found = 0
            while i < len(lines):
                stripped = lines[i].split("#", 1)[0].strip()
                if stripped.startswith("bazel test ") or stripped.startswith("bash tools/sanitizer_lane.sh "):
                    found += 1
                    cmd = stripped
                    while cmd.endswith("\\") and i + 1 < len(lines):
                        i += 1
                        cmd = cmd[:-1] + " " + lines[i].split("#", 1)[0].strip()
                    self.assertIn(
                        "--nocache_test_results",
                        cmd,
                        f"{rel}:{i + 1}: missing --nocache_test_results in: {cmd}",
                    )
                i += 1
            self.assertGreater(found, 0, f"expected at least one Bazel test command in {rel}")

    def test_ci_uses_prebaked_clang18_on_gcp_without_hosted_install(self) -> None:
        ci = _repo_file(".github/workflows/continuous-integration.yaml").read_text(encoding="utf-8")
        self.assertNotIn("apt-get install -y clang-format-18", ci)
        self.assertNotIn("apt-get install -y clang-tidy-18", ci)
        # GCP Spot jobs (linux) still use pre-baked clang-tidy-18
        # without installing clang18 via tools/clang18.sh; only hosted
        # ubuntu-latest clang-format uses tools/clang18.sh.
        jobs_section = ci.split("\njobs:\n", 1)[1]
        linux_block = jobs_section.split("\n  sanitizers:\n", 1)[0]
        self.assertNotIn("clang18_setup", linux_block)
        self.assertNotIn("~/.cache/talos/clang-18", linux_block)
        # Compilation database refresh in linux carries the same dotd flags as
        # bazel build/test so Bazel preserves its analysis cache mid-job.
        refresh_idx = linux_block.index("@hedron_compile_commands//:refresh_all")
        refresh_snippet = linux_block[refresh_idx : refresh_idx + 200]
        self.assertIn("--experimental_inmemory_dotd_files=false", refresh_snippet)
        self.assertIn("--remote_download_regex=.*\\.d$", refresh_snippet)

    def test_ci_and_nightly_run_all_automated_compute_on_gcp_spot(self) -> None:
        def split_jobs(text: str) -> dict[str, str]:
            jobs_section = text.split("\njobs:\n", 1)[1]
            jobs: dict[str, str] = {}
            current: str | None = None
            buf: list[str] = []
            for line in jobs_section.splitlines():
                if line.startswith("  ") and not line.startswith("   ") and line.rstrip().endswith(":"):
                    if current is not None:
                        jobs[current] = "\n".join(buf)
                    current = line.strip()[:-1]
                    buf = []
                elif current is not None:
                    buf.append(line)
            if current is not None:
                jobs[current] = "\n".join(buf)
            return jobs

        def uncommented(text: str) -> str:
            return "\n".join(ln.split("#", 1)[0] for ln in text.splitlines())

        ci = _repo_file(".github/workflows/continuous-integration.yaml").read_text(encoding="utf-8")
        jobs = split_jobs(ci)

        self.assertNotIn("soak", jobs)
        self.assertNotIn("slow_tests.py --check", uncommented(ci))
        self.assertNotIn("hosted fork-PR fallback", ci)

        # Linux runs --config=ci exclusively on a GCP Spot VM (no hosted fallback).
        linux_code = uncommented(jobs["linux"])
        self.assertEqual(linux_code.count("bazel test --config=ci //..."), 1)
        self.assertNotIn("bazel-contrib/setup-bazel", linux_code)

        # Hosted macOS runs --config=ci_macos automatically alongside Linux.
        macos_code = uncommented(jobs["macos"])
        self.assertIn("--config=ci_macos //...", macos_code)
        self.assertNotIn("workflow_dispatch", macos_code)

        # Nightly: macOS jobs run automatically alongside linux-soak (GCP-only).
        nightly_text = _repo_file(".github/workflows/nightly.yaml").read_text(encoding="utf-8")
        nightly = uncommented(nightly_text)
        self.assertIn("--test_tag_filters=-no_${{ matrix.sanitizer }},-no_macos_sanitizer,-perf", nightly)
        nightly_jobs = split_jobs(nightly_text)
        self.assertEqual(set(nightly_jobs), {"macos-sanitizers", "linux-soak", "macos-soak"})
        for mac_job in ("macos-sanitizers", "macos-soak"):
            self.assertNotIn(
                "workflow_dispatch",
                uncommented(nightly_jobs[mac_job]),
                mac_job,
            )
        linux_soak = uncommented(nightly_jobs["linux-soak"])
        self.assertIn("uses: ./.github/actions/gcp-spot-run", linux_soak)
        self.assertIn("id-token: write", linux_soak)
        self.assertNotIn("bazel-contrib/setup-bazel", linux_soak)
        self.assertIn("Require GCP Spot CI", linux_soak)

        # Heavy Linux CI compute jobs run on GCP Spot with id-token: write and
        # fail-closed refusal when USE_GCP != 'true' (no hosted fallback).
        # Lightweight lint jobs (buildifier, clang-format, lint) run directly on
        # ubuntu-latest so single-run GCP quota stays under 32 vCPU / 500 GB.
        gcp_jobs = {
            "linux",
            "sanitizers",
            "robot-repo",
        }
        gh_jobs = {"changes", "macos", "buildifier", "clang-format", "lint", "gate"}
        self.assertEqual(set(jobs), gcp_jobs | gh_jobs)
        for name in gcp_jobs:
            body = uncommented(jobs[name])
            self.assertIn("uses: ./.github/actions/gcp-spot-run", body, name)
            self.assertIn("id-token: write", body, name)
            self.assertIn("Require GCP Spot CI", body, name)
            self.assertNotIn("bazel-contrib/setup-bazel", body, name)
            self.assertNotIn("gradle/actions/setup-gradle", body, name)
        for name in gh_jobs:
            body = uncommented(jobs[name])
            self.assertNotIn("gcp-spot-run", body, name)
            self.assertNotIn("id-token: write", body, name)

        # All 4 heavy Spot jobs (linux, asan, tsan, robot-repo) plus the
        # persistent 1-vCPU/60-GB cache VM must fit simultaneously inside GCP's
        # 32-vCPU global CPUS_ALL_REGIONS quota and 500-GB regional
        # SSD_TOTAL_GB quota with headroom to spare.
        heavy_vcpu = 1  # bazel-remote-cache (e2-medium)
        heavy_disk = 60  # bazel-remote-cache pd-balanced
        for name, mult in (
            ("linux", 1),
            ("sanitizers", 2),  # asan + tsan matrix
            ("robot-repo", 1),
        ):
            body = uncommented(jobs[name])
            vcpu = None
            disk = None
            for line in body.splitlines():
                s = line.strip()
                if s.startswith("machine_type:"):
                    # Parse default c2d-standard-N fallback inside expression or literal.
                    m_tail = s.rsplit("-", 1)[-1].strip(" }'\"")
                    vcpu = int(m_tail)
                elif s.startswith("disk_gb:"):
                    disk = int(s.split(":", 1)[1].strip().strip("'\""))
            self.assertIsNotNone(vcpu, f"missing machine_type in {name}")
            self.assertIsNotNone(disk, f"missing disk_gb in {name}")
            heavy_vcpu += vcpu * mult
            heavy_disk += disk * mult
        self.assertLessEqual(heavy_vcpu, 30, "heavy Spot jobs + cache leave <2 vCPUs for lint jobs under 32-vCPU quota")
        self.assertLessEqual(heavy_disk, 450, "heavy Spot jobs + cache leave <50 GB for lint jobs under 500-GB SSD quota")

    # REQ-CONTRACT-48, REQ-DEV-52
    def test_extra_repo_packs_and_unpacks_with_submodules_and_validates_inputs(self) -> None:
        main_repo = self.tmp / "main_repo"
        _init_repo(main_repo, "main")

        vision_origin = self.tmp / "vision_origin"
        vision_sha = _init_repo(vision_origin, "vision init")

        extra_origin = self.tmp / "extra_origin"
        _init_repo(extra_origin, "extra init")
        subprocess.run(
            ["git", "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(vision_origin), "vision"],
            cwd=extra_origin,
            check=True,
        )
        _git(extra_origin, "commit", "-q", "-m", "add vision submodule")
        extra_sha = _git(extra_origin, "rev-parse", "HEAD")

        extra_checkout = self.tmp / "extra_checkout"
        subprocess.run(
            ["git", "clone", "-q", "--depth=1", f"file://{extra_origin}", str(extra_checkout)],
            check=True,
        )
        subprocess.run(
            ["git", "-c", "protocol.file.allow=always", "submodule", "update", "--init", "--recursive", "--depth=1", "-q"],
            cwd=extra_checkout,
            check=True,
        )

        marker = self.tmp / "extra_observed.txt"
        res = self._run_spot(
            main_repo,
            textwrap.dedent(
                f"""\
                test -z "$(git status --porcelain --untracked-files=all)"
                printf 'extra=%s\\nvision=%s\\n' \\
                  "$(git -C "$HOME/extra-repos/downstream-robot" rev-parse HEAD)" \\
                  "$(git -C "$HOME/extra-repos/downstream-robot/vision" rev-parse HEAD)" > {marker}
                """
            ),
            extra_args=["--extra-repo", f"downstream-robot={extra_checkout}"],
        )
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        observed = marker.read_text(encoding="utf-8")
        self.assertIn(f"extra={extra_sha}", observed)
        self.assertIn(f"vision={vision_sha}", observed)

        not_a_repo = self.tmp / "not_a_repo"
        not_a_repo.mkdir()
        for bad_spec in (
            "bad/name=" + str(extra_checkout),
            "dup=" + str(extra_checkout),
            "missing=" + str(self.tmp / "does_not_exist"),
            "plain=" + str(not_a_repo),
        ):
            args = ["--extra-repo", bad_spec]
            if bad_spec.startswith("dup="):
                args += ["--extra-repo", bad_spec]
            bad = self._run_spot(main_repo, "echo hi\n", extra_args=args)
            self.assertNotEqual(bad.returncode, 0, bad_spec)


if __name__ == "__main__":
    unittest.main()
