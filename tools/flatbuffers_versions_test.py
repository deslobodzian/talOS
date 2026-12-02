"""The FlatBuffers compiler and every runtime its generated code runs on.

`flatc` comes from MODULE.bazel's `flatbuffers` bazel_dep; it generates the
C++ and Python bindings (whose runtime is talOS/python/requirements.txt's
`flatbuffers` pin) and Studio's TypeScript bindings (`pnpm generate`, the
`//studio:telemetry_ts` genrule), which run on studio/package.json's npm
`flatbuffers`, resolved in studio/pnpm-lock.yaml. FlatBuffers ships
generated code and runtime as one version.

The npm runtime is not yet aligned: STUDIO_RUNTIME_BASELINE records the
known pair, so the test fails when either side moves without the other.
Align them (studio/: `pnpm add flatbuffers@<flatc version>`, then `pnpm
generate`, `pnpm test`, `pnpm build`) and empty the baseline in the same
change; once they match, a non-empty baseline fails too.
"""

import json
import os
import re
import unittest

# (flatc version, npm flatbuffers version) known to differ. Empty it once
# they match.
STUDIO_RUNTIME_BASELINE = ("25.12.19", "23.5.26")


def _read(env_name):
    with open(os.environ[env_name], encoding="utf-8") as f:
        return f.read()


def flatc_version(module_text):
    """The version of MODULE.bazel's `flatbuffers` bazel_dep."""
    found = re.findall(
        r'bazel_dep\(\s*name\s*=\s*"flatbuffers"\s*,\s*version\s*=\s*"([^"]+)"',
        module_text)
    if len(found) != 1:
        raise AssertionError(
            f"MODULE.bazel: expected one flatbuffers bazel_dep, found {found}")
    return found[0]


def python_runtime_version(requirements_text):
    found = re.findall(r"^flatbuffers==([^\s\\]+)", requirements_text,
                       re.MULTILINE)
    if len(found) != 1:
        raise AssertionError(
            f"requirements.txt: expected one flatbuffers pin, found {found}")
    return found[0]


def npm_specifier(package_json_text):
    return json.loads(package_json_text)["dependencies"]["flatbuffers"]


def npm_locked_versions(lock_text):
    """Every flatbuffers version pnpm-lock.yaml resolves, as a set."""
    importer = re.findall(
        r"^      flatbuffers:\n        specifier: (\S+)\n        version: (\S+)$",
        lock_text, re.MULTILINE)
    packages = re.findall(r"^  flatbuffers@([^:]+):", lock_text, re.MULTILINE)
    return importer, set(packages)


class FlatbuffersVersionsTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.flatc = flatc_version(_read("MODULE_BAZEL"))
        cls.python = python_runtime_version(_read("PYTHON_REQUIREMENTS"))
        cls.npm = npm_specifier(_read("STUDIO_PACKAGE_JSON"))
        cls.lock_importer, cls.lock_packages = npm_locked_versions(
            _read("STUDIO_PNPM_LOCK"))

    # REQ-OPS-23: Studio decodes telemetry frames with bindings flatc made.
    def test_npm_runtime_is_an_exact_pin_the_lockfile_resolves(self):
        self.assertRegex(self.npm, r"^\d+\.\d+\.\d+$",
                         "studio/package.json: pin flatbuffers exactly")
        self.assertEqual(self.lock_importer, [(self.npm, self.npm)],
                         "studio/pnpm-lock.yaml does not resolve package.json's "
                         "flatbuffers pin: run pnpm install")
        self.assertEqual(self.lock_packages, {self.npm})

    # REQ-OPS-23: the Python runtime runs flatc's Python bindings.
    def test_python_runtime_matches_flatc(self):
        self.assertEqual(self.python, self.flatc)

    # REQ-OPS-23: Studio's runtime matches flatc, or is the recorded pair.
    def test_studio_runtime_matches_flatc_or_its_baseline(self):
        if self.npm == self.flatc:
            self.assertEqual(
                STUDIO_RUNTIME_BASELINE, (),
                "flatc and the npm runtime now match: empty "
                "STUDIO_RUNTIME_BASELINE")
        else:
            self.assertEqual(
                (self.flatc, self.npm), STUDIO_RUNTIME_BASELINE,
                "flatc or Studio's npm flatbuffers changed without the "
                "other: align them (module docstring) rather than move the "
                "baseline")


if __name__ == "__main__":
    unittest.main()
