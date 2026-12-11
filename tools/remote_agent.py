#!/usr/bin/env python3
"""Self-contained Python 3.9 stdlib agent that runs on a talOS main processor.

Streamed over stdin by tools/robot.py via `build_standalone_source()` (no
remote agent or JSON request/result files written to user-owned ~/.cache).
Internal detached network-rollback and privilege-dropped helpers execute under
Python isolated mode (`python3 -I`) with fixed argv only.

Implementation is organized into cohesive, acyclic modules under
`tools/remote_agent_lib/`:
- `common.py`: constants, validators, subprocess/HTTP & symlink-safe helpers.
- `parsers.py`: pure parsers for macOS/host command outputs.
- `host.py`: OS/user/service inspection, dropped-privilege user ops, status.
- `items.py`: macOS and Linux hardening probe/apply item tables.
- `network_tx.py`: transactional static Ethernet/hostname with timed rollback.
- `lifecycle.py`: 3-way safety gate, restart, verify, clean, install, build.
- `runtime.py`: verb dispatch, `_user-op` handlers, `run_stdin_framed`, `main`.

Strictly Python 3.9 stdlib syntax (no tomllib, no match, no runtime `X | Y`).
"""

import os
import sys
from typing import List, Tuple

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "remote_agent_lib")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools import remote_agent_lib as _lib_pkg
from tools.remote_agent_lib import common as _common, runtime as _runtime


# --- Standalone plain-text single-file payload assembly ----------------------

_STANDALONE_MODULES: Tuple[Tuple[str, str], ...] = (
    ("remote_agent_lib", "__init__.py"),
    ("remote_agent_lib.common", "common.py"),
    ("remote_agent_lib.parsers", "parsers.py"),
    ("remote_agent_lib.host", "host.py"),
    ("remote_agent_lib.items", "items.py"),
    ("remote_agent_lib.network_tx", "network_tx.py"),
    ("remote_agent_lib.lifecycle", "lifecycle.py"),
    ("remote_agent_lib.runtime", "runtime.py"),
)

_STANDALONE_HEADER = """#!/usr/bin/env python3
\"\"\"Standalone plain-text talOS remote agent (Python 3.9 stdlib only).\"\"\"

import importlib.abc
import importlib.machinery
import sys

"""

_STANDALONE_FOOTER = """

class _EmbeddedLoader(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    _talos_embedded_loader = True

    def find_spec(self, fullname, path=None, target=None):
        if fullname not in _EMBEDDED_SOURCES:
            return None
        is_pkg = fullname == "remote_agent_lib"
        spec = importlib.machinery.ModuleSpec(fullname, self, is_package=is_pkg)
        if is_pkg:
            spec.submodule_search_locations = []
        return spec

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        src = _EMBEDDED_SOURCES[module.__name__]
        exec(compile(src, "<embedded:" + module.__name__ + ">", "exec"), module.__dict__)


sys.meta_path[:] = [
    f for f in sys.meta_path if not getattr(f, "_talos_embedded_loader", False)
]
sys.meta_path.insert(0, _EmbeddedLoader())
for _mod_name in list(_EMBEDDED_SOURCES):
    sys.modules.pop(_mod_name, None)

from remote_agent_lib import common as _common  # noqa: E402
from remote_agent_lib import runtime as _runtime  # noqa: E402


def _self_standalone_source():
    if _common._IN_MEMORY_AGENT_SOURCE is not None:
        return _common._IN_MEMORY_AGENT_SOURCE
    if "__file__" in globals():
        with open(globals()["__file__"], encoding="utf-8") as _fh:
            return _fh.read()
    raise RuntimeError("remote_agent standalone source unavailable")


_common._STANDALONE_SOURCE_BUILDER = _self_standalone_source
run_stdin_framed = _runtime.run_stdin_framed
_handle_user_op_json = _runtime._handle_user_op_json
main = _runtime.main

if __name__ == "__main__":
    sys.exit(main())
"""


def _remote_agent_lib_dir() -> str:
    pkg_file = getattr(_lib_pkg, "__file__", "")
    if pkg_file and os.path.isfile(pkg_file):
        return os.path.dirname(os.path.realpath(pkg_file))
    for base in (
        os.path.dirname(os.path.abspath(__file__)),
        os.path.dirname(os.path.realpath(__file__)),
    ):
        cand = os.path.join(base, "remote_agent_lib")
        if os.path.isdir(cand):
            return cand
    raise FileNotFoundError("could not locate tools/remote_agent_lib directory")


def _format_plain_text_source(source: str) -> str:
    """Format module source as readable line-by-line Python literals (no base64)."""
    lines = source.splitlines(keepends=True)
    if not lines:
        return '""'
    body = "".join(f"        {line!r},\n" for line in lines)
    return '"".join([\n' + body + "    ])"


def build_standalone_source() -> str:
    """Assemble a single plain-text UTF-8 Python 3.9 stdlib-only script in memory."""
    lib_dir = _remote_agent_lib_dir()
    chunks: List[str] = [_STANDALONE_HEADER, "_EMBEDDED_SOURCES = {\n"]
    for mod_name, rel_file in _STANDALONE_MODULES:
        path = os.path.join(lib_dir, rel_file)
        with open(path, encoding="utf-8") as fh:
            src = fh.read()
        chunks.append(f"    {mod_name!r}: {_format_plain_text_source(src)},\n")
    chunks.append("}\n")
    chunks.append(_STANDALONE_FOOTER)
    return "".join(chunks)


_common._STANDALONE_SOURCE_BUILDER = build_standalone_source
main = _runtime.main


if __name__ == "__main__":
    sys.exit(main())
