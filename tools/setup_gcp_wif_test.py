"""Tests for scripts/setup-gcp-wif.sh against a stubbed gcloud.

A rerun of `setup-gcp-wif.sh --apply` sets the Workload Identity provider to
exactly the repositories given on that run. These cases check that it refuses
to drop a repository the live provider admits unless given `--narrow`, that
`--narrow` removes the dropped repository's service-account binding, that a
condition this script did not write is never overwritten silently, and that a
provider gcloud cannot read stops the run.
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import stat
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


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


# A bash stub, not a Python one: a `#!` line holding Bazel's interpreter path
# can exceed the kernel's limit. One line per call, arguments ended by \x1f
# (the condition holds spaces).
_STUB = r"""#!/usr/bin/env bash
{ printf '%s\037' "$@"; printf '\n'; } >> "$STUB_GCLOUD_LOG"
if [ "${1:-} ${2:-} ${3:-} ${4:-}" = "iam workload-identity-pools providers describe" ]; then
  if [ -n "${STUB_DESCRIBE_ERROR:-}" ]; then
    echo "ERROR: (gcloud.iam.workload-identity-pools.providers.describe) $STUB_DESCRIBE_ERROR" >&2
    exit 1
  fi
  if [ ! -f "$STUB_PROVIDER_CONDITION" ]; then
    echo "ERROR: (gcloud.iam.workload-identity-pools.providers.describe) NOT_FOUND: Requested entity was not found." >&2
    exit 1
  fi
  cat "$STUB_PROVIDER_CONDITION"
  echo
  exit 0
fi
if [ "${1:-} ${2:-} ${3:-}" = "iam roles describe" ]; then
  if [ -n "${STUB_ROLE_DESCRIBE_ERROR:-}" ]; then
    echo "ERROR: (gcloud.iam.roles.describe) $STUB_ROLE_DESCRIBE_ERROR" >&2
    exit 1
  fi
  if [ -n "${STUB_ROLE_MISSING:-}" ]; then
    echo "ERROR: (gcloud.iam.roles.describe) NOT_FOUND: The role was not found." >&2
    exit 1
  fi
  exit 0
fi
if [ "${1:-} ${2:-}" = "projects get-iam-policy" ]; then
  if [ -n "${STUB_PROJECT_POLICY:-}" ] && [ -f "$STUB_PROJECT_POLICY" ]; then
    cat "$STUB_PROJECT_POLICY"
  fi
  exit 0
fi
if [ "${1:-} ${2:-}" = "projects describe" ]; then
  echo 123456
  exit 0
fi
for arg in "$@"; do
  if [ "$arg" = remove-iam-policy-binding ] && [ -n "${STUB_FAIL_REMOVE:-}" ]; then
    exit 1
  fi
done
exit 0
"""

_CHANGING = {
    "create",
    "create-oidc",
    "update-oidc",
    "update",
    "add-iam-policy-binding",
    "remove-iam-policy-binding",
}


def _condition(*repos: str) -> str:
    inner = " || ".join(f"assertion.repository == '{r}'" for r in repos)
    return f"({inner}) && assertion.event_name != 'pull_request_target'"


class SetupGcpWifTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        scripts = self.tmp / "scripts"
        scripts.mkdir()
        for name in ("setup-gcp-wif.sh", "gcp-cicd.env.sh"):
            dst = scripts / name
            shutil.copyfile(_repo_file(f"scripts/{name}"), dst)
            dst.chmod(0o755)
        self.script = scripts / "setup-gcp-wif.sh"
        stub_bin = self.tmp / "bin"
        stub_bin.mkdir()
        _write_exec(stub_bin / "gcloud", _STUB)
        self.log = self.tmp / "gcloud.log"
        self.provider = self.tmp / "provider_condition"
        self.policy = self.tmp / "project_policy.json"
        self.env = {
            k: v
            for k, v in os.environ.items()
            if k
            not in (
                "GITHUB_EXTRA_REPOS",
                "STUB_FAIL_REMOVE",
                "STUB_DESCRIBE_ERROR",
                "STUB_ROLE_MISSING",
                "STUB_ROLE_DESCRIBE_ERROR",
                "STUB_PROJECT_POLICY",
            )
        }
        self.env.update(
            {
                "PATH": f"{stub_bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
                "PROJECT_ID": "test-project",
                "GITHUB_REPO": "owner/framework",
                "STUB_GCLOUD_LOG": str(self.log),
                "STUB_PROVIDER_CONDITION": str(self.provider),
                "STUB_PROJECT_POLICY": str(self.policy),
            }
        )

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def _run(self, *args: str, **env: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["bash", str(self.script), *args],
            env={**self.env, **env},
            capture_output=True,
            text=True,
            check=False,
        )

    def _calls(self) -> list[list[str]]:
        if not self.log.exists():
            return []
        return [line.split("\x1f")[:-1] for line in self.log.read_text().splitlines()]

    def _changing(self) -> list[list[str]]:
        return [c for c in self._calls() if _CHANGING.intersection(c)]

    def _with(self, verb: str) -> list[list[str]]:
        return [c for c in self._calls() if verb in c]

    @staticmethod
    def _flag(call: list[str], name: str) -> str:
        values = [a[len(name) + 1 :] for a in call if a.startswith(name + "=")]
        assert len(values) == 1, (name, call)
        return values[0]

    def _admit_two(self) -> None:
        self.provider.write_text(_condition("owner/framework", "owner/robot-repo"))

    def test_rerun_without_extra_repos_refuses_to_drop_admitted_repo(self) -> None:
        self._admit_two()
        res = self._run("--apply")
        self.assertEqual(self._changing(), [])
        self.assertNotEqual(res.returncode, 0, res.stdout)
        self.assertIn("owner/robot-repo", res.stderr)

    def test_narrow_drops_repo_and_its_binding(self) -> None:
        self._admit_two()
        res = self._run("--apply", "--narrow")
        self.assertEqual(res.returncode, 0, res.stderr)
        updates = self._with("update-oidc")
        self.assertEqual(len(updates), 1)
        self.assertEqual(
            self._flag(updates[0], "--attribute-condition"),
            _condition("owner/framework"),
        )
        removes = self._with("remove-iam-policy-binding")
        self.assertEqual(len(removes), 1)
        self.assertTrue(
            self._flag(removes[0], "--member").endswith(
                "/attribute.repository/owner/robot-repo"
            )
        )

    def test_rerun_with_every_admitted_repo_widens_without_flag(self) -> None:
        self._admit_two()
        res = self._run("--apply", GITHUB_EXTRA_REPOS="owner/robot-repo owner/second")
        self.assertEqual(res.returncode, 0, res.stderr)
        updates = self._with("update-oidc")
        self.assertEqual(len(updates), 1)
        self.assertEqual(
            self._flag(updates[0], "--attribute-condition"),
            _condition("owner/framework", "owner/robot-repo", "owner/second"),
        )
        self.assertEqual(self._with("remove-iam-policy-binding"), [])

    def test_condition_with_foreign_clause_is_not_overwritten(self) -> None:
        # Slug extraction alone finds only owner/framework here, which the run
        # keeps, and would overwrite the owner-wide clause.
        self.provider.write_text(
            "assertion.repository == 'owner/framework' || "
            "assertion.repository_owner == 'owner'"
        )
        res = self._run("--apply")
        self.assertNotEqual(res.returncode, 0, res.stdout)
        self.assertEqual(self._changing(), [])

    def test_narrow_replaces_foreign_condition_and_removes_no_binding(self) -> None:
        self.provider.write_text("assertion.repository_owner == 'owner'")
        res = self._run("--apply", "--narrow")
        self.assertEqual(res.returncode, 0, res.stderr)
        updates = self._with("update-oidc")
        self.assertEqual(len(updates), 1)
        self.assertEqual(
            self._flag(updates[0], "--attribute-condition"),
            _condition("owner/framework"),
        )
        self.assertEqual(self._with("remove-iam-policy-binding"), [])

    def test_legacy_single_repository_condition_is_read(self) -> None:
        # The form the script wrote before it took several repositories.
        self.provider.write_text("assertion.repository == 'owner/robot-repo'")
        res = self._run("--apply")
        self.assertNotEqual(res.returncode, 0, res.stdout)
        self.assertEqual(self._changing(), [])
        self.assertIn('GITHUB_EXTRA_REPOS="owner/robot-repo"', res.stderr)

    def test_unreadable_provider_changes_nothing(self) -> None:
        # The provider may exist: only NOT_FOUND means a first setup.
        res = self._run(
            "--apply",
            STUB_DESCRIBE_ERROR="PERMISSION_DENIED: Permission denied on resource.",
        )
        self.assertNotEqual(res.returncode, 0, res.stdout)
        self.assertEqual(self._changing(), [])
        self.assertIn("PERMISSION_DENIED", res.stderr)

    def test_first_setup_creates_provider(self) -> None:
        res = self._run("--apply")
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertEqual(len(self._with("create-oidc")), 1)

    def test_failed_binding_removal_fails_run_after_finishing(self) -> None:
        self._admit_two()
        res = self._run("--apply", "--narrow", STUB_FAIL_REMOVE="1")
        self.assertNotEqual(res.returncode, 0, res.stdout)
        self.assertIn("owner/robot-repo", res.stderr)
        project_bindings = [
            c
            for c in self._calls()
            if c[:2] == ["projects", "add-iam-policy-binding"]
        ]
        self.assertEqual(len(project_bindings), 3)

    def test_least_privilege_custom_role_and_cel_conditions_exclude_cache_vm(self) -> None:
        res = self._run("--apply", STUB_ROLE_MISSING="1")
        self.assertEqual(res.returncode, 0, res.stderr)

        role_creates = [c for c in self._calls() if c[:3] == ["iam", "roles", "create"]]
        self.assertEqual(len(role_creates), 1)
        perms = set(self._flag(role_creates[0], "--permissions").split(","))
        self.assertIn("compute.instances.create", perms)
        self.assertIn("compute.instances.delete", perms)
        self.assertIn("compute.disks.create", perms)
        self.assertIn("compute.subnetworks.use", perms)
        self.assertIn("compute.zones.get", perms)
        self.assertNotIn("compute.instances.stop", perms)

        project_bindings = [
            c
            for c in self._calls()
            if c[:2] == ["projects", "add-iam-policy-binding"]
        ]
        self.assertEqual(len(project_bindings), 3)
        roles = {self._flag(c, "--role"): c for c in project_bindings}
        self.assertNotIn("roles/compute.instanceAdmin.v1", roles)
        self.assertEqual(
            set(roles),
            {
                "projects/test-project/roles/talosCiSpotVm",
                "roles/iap.tunnelResourceAccessor",
                "roles/compute.osAdminLogin",
            },
        )
        for role_name, call in roles.items():
            cond = self._flag(call, "--condition")
            self.assertNotEqual(cond, "None", role_name)
            self.assertIn("startsWith('talos-')", cond, role_name)
            self.assertIn("!resource.name.endsWith('/instances/bazel-remote-cache')", cond, role_name)
            self.assertIn("resource.type !=", cond, role_name)

        spot_cond = self._flag(roles["projects/test-project/roles/talosCiSpotVm"], "--condition")
        self.assertIn("resource.type != 'compute.googleapis.com/Instance'", spot_cond)
        self.assertIn("!resource.name.endsWith('/disks/bazel-remote-cache')", spot_cond)

    def test_upgrade_removes_legacy_instance_admin_and_unconditional_bindings(self) -> None:
        self.policy.write_text(
            '{"bindings": ['
            '{"role": "roles/compute.instanceAdmin.v1", "members": ["serviceAccount:github-ci@test-project.iam.gserviceaccount.com"]},'
            '{"role": "roles/compute.osAdminLogin", "members": ["serviceAccount:github-ci@test-project.iam.gserviceaccount.com"]},'
            '{"role": "roles/iap.tunnelResourceAccessor", "members": ["serviceAccount:github-ci@test-project.iam.gserviceaccount.com"]},'
            '{"role": "roles/compute.osAdminLogin", "members": ["serviceAccount:github-ci@test-project.iam.gserviceaccount.com"], "condition": {"expression": "resource.type != \'compute.googleapis.com/Instance\' || resource.name.extract(\'/instances/{name}\').startsWith(\'talos-\')"}}'
            "]}",
            encoding="utf-8",
        )
        res = self._run("--apply")
        self.assertEqual(res.returncode, 0, res.stderr)
        removes = [
            c
            for c in self._calls()
            if c[:2] == ["projects", "remove-iam-policy-binding"]
        ]
        removed_roles = {self._flag(c, "--role") for c in removes}
        self.assertEqual(
            removed_roles,
            {
                "roles/compute.instanceAdmin.v1",
                "roles/compute.osAdminLogin",
                "roles/iap.tunnelResourceAccessor",
            },
        )
        self.assertEqual(len(removes), 3)
        self.assertIn("removing legacy broad binding", res.stderr)

    def test_unreadable_custom_role_changes_nothing(self) -> None:
        res = self._run(
            "--apply",
            STUB_ROLE_DESCRIBE_ERROR="PERMISSION_DENIED: Permission denied.",
        )
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("PERMISSION_DENIED", res.stderr)
        project_bindings = [
            c
            for c in self._calls()
            if c[:2] == ["projects", "add-iam-policy-binding"]
        ]
        self.assertEqual(project_bindings, [])


if __name__ == "__main__":
    unittest.main()
