"""Studio's launcher graph fixtures are what the launcher writes today.

`studio/tests/launcher_graph.json` and `launcher_graph_faults.json`, which
`studio/tests/declared.test.ts` parses with Studio's reader of the launcher's
`graph.json`, are the launcher's own `--describe-only` output for
`bench/main_processor/configuration/robot.toml` and for
`studio/tests/faults/robot.toml` (the bench robot with two nodes that do not
answer `--describe`: `probe`, critical, an error; `spare`, not critical, a
warning), with `--session-id 1`. This test runs the launcher on each config
and fails, naming the file and the command, when a fixture differs from that
output by a byte. With `TALOS_UPDATE_GOLDEN=1` under `bazel run` it compares
nothing and instead writes each fixture from that output into the workspace:

    TALOS_UPDATE_GOLDEN=1 bazel run //studio:launcher_graph_test

    launcher_graph_test.py --launcher RLOCATION --runner RLOCATION
        (--fixture CONFIG_RLOCATION=WORKSPACE_PATH)...
"""

import argparse
import difflib
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

# The session id every fixture is written under, so a regenerated fixture
# differs only where the graph does.
SESSION_ID = "1"


def load_runner(path):
    """talOS/build/launcher_runner.py, which lays out the runfiles tree the
    way the launcher resolves node labels (talos_graph_test runs it too)."""
    spec = importlib.util.spec_from_file_location("launcher_runner", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def describe(runner, launcher, config_rlocation):
    """The graph.json `launcher --describe-only` writes for the config.

    A graph with errors makes the launcher exit nonzero, and is still
    written: the faults fixture is one.
    """
    with tempfile.TemporaryDirectory() as tmp:
        work_dir, config, env = runner.workspace(tmp, launcher,
                                                 config_rlocation)
        out_dir = os.path.join(tmp, "out")
        os.makedirs(out_dir)
        proc = subprocess.run(
            [launcher, "--config", config, "--describe-only", "--session-id",
             SESSION_ID, "--output-dir", out_dir],
            cwd=work_dir, env=env, capture_output=True, text=True,
            timeout=120, check=False)
        graph = os.path.join(out_dir, SESSION_ID, "graph.json")
        if not os.path.isfile(graph):
            raise AssertionError(
                f"launcher --describe-only on {config} exited "
                f"{proc.returncode} and wrote no {graph}:\n{proc.stdout}\n"
                f"{proc.stderr}")
        with open(graph, encoding="utf-8") as f:
            # The launcher names the config (and a missing binary) by its
            # absolute path, here under a fresh temporary directory: written
            # relative to the work directory, the fixture differs only where
            # the graph does.
            return f.read().replace(os.path.realpath(work_dir) + "/",
                                    "").replace(work_dir + "/", "")


class LauncherGraphFixtures(unittest.TestCase):
    """Set up by main() from the command line."""

    runner = None
    launcher = None
    fixtures = []

    # REQ-CONTRACT-29
    def test_fixtures_are_the_launchers_output(self):
        r = runfiles.Create()
        for config_rlocation, workspace_path in self.fixtures:
            with self.subTest(fixture=workspace_path):
                written = describe(self.runner, self.launcher,
                                   config_rlocation)
                fixture = r.Rlocation("_main/" + workspace_path,
                                      source_repo="")
                with open(fixture, encoding="utf-8") as f:
                    kept = f.read()
                diff = "".join(
                    difflib.unified_diff(kept.splitlines(True),
                                         written.splitlines(True),
                                         workspace_path, "launcher"))
                self.assertEqual(
                    kept, written,
                    f"{workspace_path} is not the launcher's --describe-only "
                    f"output for {config_rlocation}; regenerate it with\n\n"
                    "    TALOS_UPDATE_GOLDEN=1 bazel run "
                    "//studio:launcher_graph_test\n\n"
                    "and fix studio/src/system.ts and "
                    f"studio/tests/declared.test.ts with it:\n{diff}")


def update(runner, launcher, fixtures):
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if not workspace:
        sys.exit("TALOS_UPDATE_GOLDEN=1 writes the fixtures under bazel run")
    for config_rlocation, workspace_path in fixtures:
        written = describe(runner, launcher, config_rlocation)
        with open(os.path.join(workspace, workspace_path), "w",
                  encoding="utf-8") as f:
            f.write(written)
        print(f"wrote {workspace_path}")
    return 0


def main(argv):
    parser = argparse.ArgumentParser(prog="launcher_graph_test",
                                     allow_abbrev=False)
    parser.add_argument("--launcher", required=True)
    parser.add_argument("--runner", required=True)
    parser.add_argument("--fixture", action="append", required=True,
                        help="CONFIG_RLOCATION=WORKSPACE_PATH")
    args, rest = parser.parse_known_args(argv)
    r = runfiles.Create()
    found = {}
    for what in ("launcher", "runner"):
        path = r.Rlocation(getattr(args, what), source_repo="")
        if not path or not os.path.exists(path):
            sys.exit(f"launcher_graph_test: missing {what}: "
                     f"{getattr(args, what)}")
        found[what] = path
    fixtures = [tuple(f.split("=", 1)) for f in args.fixture]
    runner = load_runner(found["runner"])
    if os.environ.get("TALOS_UPDATE_GOLDEN") == "1":
        return update(runner, found["launcher"], fixtures)
    LauncherGraphFixtures.runner = runner
    LauncherGraphFixtures.launcher = found["launcher"]
    LauncherGraphFixtures.fixtures = fixtures
    unittest.main(argv=[sys.argv[0]] + rest)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
