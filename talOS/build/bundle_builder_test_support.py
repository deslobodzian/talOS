"""Shared helpers for //talOS/build:bundle_builder_* and deploy_test."""

import json
import os
import subprocess
import sys
import unittest

from python.runfiles import runfiles

HARDWARE_NODE = "//talOS/bridge:hardware_node"
# A Python runtime's repository as a node's runfiles name it.
RUNTIME = "rules_python++python+python_3_11"
# Where a bundle holds it (bundle_builder.RUNTIME_DIR).
RUNTIME_DIR = "python"


def put(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def put_bytes(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)


def node(tmp, name, target=None):
    """The spec of a C++ node `name`, whose binary is an empty file."""
    binary = os.path.join(tmp, "src", "bin", name)
    put(binary, "")
    return {"name": name, "target": target or f"//{name}:node",
            "language": "cpp", "src_path": binary,
            "runfiles": [], "shared_libs": []}


class BundleBuilderTestCase(unittest.TestCase):
    """Common bundle_builder invocation helpers shared across test suites."""

    def assemble(self, tmp, files, nodes, launches, robot=None, extra=(),
                 studio=None, effective=None, testonly=False,
                 launcher_text="", assets=None):
        """Runs the builder on `files` ({short_path: text}; the first is the
        config) and the node specs `nodes`, for a config whose subsystems
        launch the labels `launches` and whose effective [robot] table is
        `robot` (other effective tables: `effective`), with `extra`
        arguments and the Studio spec `studio`. Returns the finished
        process."""
        src = os.path.join(tmp, "src")
        entries = []
        for short_path, text in files.items():
            put(os.path.join(src, short_path), text)
            entries.append({"src_path": os.path.join(src, short_path),
                            "short_path": short_path})
        launcher = os.path.join(src, "launcher")
        put(launcher, launcher_text)
        if launcher_text:
            os.chmod(launcher, 0o755)
        spec = os.path.join(tmp, "spec.json")
        with open(spec, "w", encoding="utf-8") as f:
            json.dump({"launcher_path": launcher,
                       "config": entries[0], "config_files": entries[1:],
                       "nodes": list(nodes),
                       "default_hardware_node": HARDWARE_NODE,
                       "studio": studio,
                       "assets": list(assets or []),
                       "testonly": bool(testonly)}, f)
        resolved = os.path.join(tmp, "resolved.json")
        with open(resolved, "w", encoding="utf-8") as f:
            json.dump({"nodes": list(launches),
                       "effective": {"robot": robot or {},
                                     **(effective or {})}}, f)
        builder = runfiles.Create().Rlocation("_main/talOS/build/bundle_builder.py")
        return subprocess.run([sys.executable, builder, "--spec", spec,
                               "--resolved", resolved,
                               "--out", os.path.join(tmp, "out"), *extra],
                              capture_output=True, text=True)

    def build(self, tmp, files, nodes=(), check=True, extra=()):
        """Bundles `files` ({short_path: text}); the first is the config.
        `nodes`: {name: {library basename: bytes}} C++ nodes and the shared
        libraries each links, which the config launches beside the default
        hardware node."""
        specs = []
        for name, libs in dict(nodes).items():
            spec = node(tmp, name)
            for lib, text in libs.items():
                path = os.path.join(tmp, "src", "solib", name, lib)
                put(path, text)
                spec["shared_libs"].append({"src_path": path, "name": lib})
            specs.append(spec)
        proc = self.assemble(tmp, files,
                             [node(tmp, "hardware_node", HARDWARE_NODE)] + specs,
                             [spec["target"] for spec in specs], extra=extra)
        if not check:
            return proc
        self.assertEqual(proc.returncode, 0, proc.stderr)
        out = os.path.join(tmp, "out")
        with open(os.path.join(out, "bundle_manifest.toml"), encoding="utf-8") as f:
            manifest = f.read()
        return out, manifest

    def echo_launcher(self, out):
        """Replaces the bundle's launcher with one that prints its argv."""
        put(os.path.join(out, "launcher"), "#!/usr/bin/env python3\n"
            "import json, sys\nprint(json.dumps(sys.argv[1:]))\n")
