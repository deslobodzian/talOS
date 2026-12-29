"""Executes the compiled MuJoCo field GLB parity test binary with resolved paths."""

import os
import subprocess
import sys

from python.runfiles import runfiles


def _resolve(rf, var: str, executable: bool = False) -> str:
    raw = os.environ.get(var)
    if not raw:
        raise SystemExit(f"run_field_glb_parity_test: {var} is unset")
    resolved = rf.Rlocation(raw)
    if (not resolved or not os.path.exists(resolved)) and executable and os.name == "nt" and not raw.endswith(".exe"):
        resolved = rf.Rlocation(raw + ".exe")
    if not resolved or not os.path.exists(resolved):
        raise SystemExit(
            f"run_field_glb_parity_test: cannot locate {var}={raw!r}")
    return os.path.abspath(resolved)


def main() -> int:
    rf = runfiles.Create()
    if rf is None:
        raise SystemExit("run_field_glb_parity_test: runfiles unavailable")
    runner = _resolve(rf, "PARITY_RUNNER", executable=True)
    os.environ["FIELD_GLB"] = _resolve(rf, "FIELD_GLB")
    os.environ["FIELD_XML"] = _resolve(rf, "FIELD_XML")
    return subprocess.run([runner, *sys.argv[1:]], check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
