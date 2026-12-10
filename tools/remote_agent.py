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
import shutil
import subprocess
import sys
import types
from typing import Any, Dict, List, Optional, Tuple

if __package__:
    from . import remote_agent_lib as _lib_pkg
    from .remote_agent_lib import (
        common as _common,
        host as _host,
        items as _items,
        lifecycle as _lifecycle,
        network_tx as _network_tx,
        parsers as _parsers,
        runtime as _runtime,
    )
else:
    try:
        from tools import remote_agent_lib as _lib_pkg
        from tools.remote_agent_lib import (
            common as _common,
            host as _host,
            items as _items,
            lifecycle as _lifecycle,
            network_tx as _network_tx,
            parsers as _parsers,
            runtime as _runtime,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.remote_agent_lib"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "remote_agent_lib")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        import remote_agent_lib as _lib_pkg
        from remote_agent_lib import (
            common as _common,
            host as _host,
            items as _items,
            lifecycle as _lifecycle,
            network_tx as _network_tx,
            parsers as _parsers,
            runtime as _runtime,
        )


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


# --- Re-exports with facade setattr propagation for unit-test patching -------

_MODULE_EXPORTS: Tuple[Tuple[types.ModuleType, Tuple[str, ...]], ...] = (
    (_common, (
        "HOSTNAME_RE",
        "IFACE_RE",
        "PMSET_EXTRA_TARGETS",
        "REPO_NAME_RE",
        "SAFE_ID_RE",
        "SAFE_PATH_RE",
        "SU_PREFS",
        "SU_RECOMMENDED_OFF",
        "SU_REQUIRED_OFF",
        "TARGET_RE",
        "TX_ID_RE",
        "USER_RE",
        "_IN_MEMORY_AGENT_SOURCE",
        "_USER_OP_STDIN_LOADER",
        "_ensure_no_symlink_components_under",
        "_force_writable",
        "_open_dir_nofollow",
        "_resolve_home_rel",
        "_stat_in_dir_nofollow",
        "_with_brew_path",
        "fetch_json",
        "get_standalone_source",
        "log",
        "parse_bundle_manifest",
        "run_cmd",
        "validate_hostname",
        "validate_interface",
        "validate_ipv4_host",
        "validate_netmask",
        "validate_node_name",
        "validate_prefix",
        "validate_repo_name",
        "validate_session_id",
        "validate_target",
        "validate_user",
    )),
    (_parsers, (
        "parse_bluetooth_profiler",
        "parse_df_free_gib",
        "parse_hardware_ports",
        "parse_launchctl_print",
        "parse_macos_version",
        "parse_network_services",
        "parse_networksetup_getinfo",
        "parse_pmset_g",
    )),
    (_host, (
        "_need_privilege_drop",
        "_run_as_dropped_user_op",
        "_service_and_live_status",
        "current_user_name",
        "detect_service_state",
        "host_arch",
        "host_os",
        "newest_disk_manifest",
        "resolve_robot_user",
        "run_as_user",
        "run_deploy_boot_check",
        "snapshot_session",
        "user_gid",
        "user_home_dir",
        "user_primary_group",
        "user_uid",
    )),
    (_items, (
        "Item",
        "LINUX_ITEMS",
        "MACOS_ITEMS",
        "_apply_authorized_key",
        "_apply_authorized_key_local",
        "_apply_storage",
        "_item_res",
        "_linux_build_ctx",
        "_linux_probe_account",
        "_linux_probe_platform",
        "_linux_probe_ssh_keys",
        "_linux_unmanaged",
        "_mac_apply_apfs_bg",
        "_mac_apply_pmset",
        "_mac_apply_radios",
        "_mac_apply_software_update",
        "_mac_apply_user_prefs",
        "_mac_probe_account",
        "_mac_probe_apfs_bg",
        "_mac_probe_cameras",
        "_mac_probe_clt",
        "_mac_probe_firewall",
        "_mac_probe_hostname",
        "_mac_probe_network",
        "_mac_probe_platform",
        "_mac_probe_pmset_extra",
        "_mac_probe_radios",
        "_mac_probe_software_update",
        "_mac_probe_ssh",
        "_mac_probe_user_prefs",
        "_probe_boot_check",
        "_probe_build_host",
        "_probe_disk",
        "_probe_storage",
        "_wifi_ssh_is_active",
        "build_macos_ctx",
        "verb_apply",
        "verb_probe",
    )),
    (_network_tx, (
        "NET_RECOVER_AGENT",
        "NET_TX_DIR",
        "_clean_net_placeholder",
        "_cleanup_tx_files",
        "_ensure_secure_net_tx_dir",
        "_net_ack_dir",
        "_net_ack_path",
        "_net_recover_agent_path",
        "_net_tx_path",
        "_open_verified_net_ack_dir",
        "_read_and_validate_tx_token",
        "_restore_network_state",
        "_run_commit_network",
        "_run_rollback_timer",
        "_setmanual_argv",
        "_stage_net_recover_agent",
        "_tx_is_confirmed",
        "_validate_prev_host",
        "_validate_prev_hostname_value",
        "_validate_prev_net",
        "_write_net_ack_local",
        "verb_apply_network",
        "verb_confirm_network",
    )),
    (_lifecycle, (
        "_check_gate_allowed",
        "_dir_size_bytes",
        "evaluate_safety_gate",
        "verb_clean",
        "verb_gate_and_restart",
        "verb_install",
        "verb_list_sessions",
        "verb_logs",
        "verb_qualify",
        "verb_remote_build",
        "verb_rollback",
        "verb_setup_build_host",
        "verb_verify_session",
    )),
    (_runtime, (
        "VERBS",
        "_handle_user_op_cli",
        "_handle_user_op_json",
        "main",
        "run_stdin_framed",
    )),
)

_SYMBOL_OWNER: Dict[str, types.ModuleType] = {}
for _mod, _names in _MODULE_EXPORTS:
    for _name in _names:
        globals()[_name] = getattr(_mod, _name)
        _SYMBOL_OWNER[_name] = _mod


class _SyncedFacadeModule(types.ModuleType):
    """Propagates attribute patches on `tools.remote_agent` to the owning submodule."""

    def __setattr__(self, name: str, value: Any) -> None:
        owner = _SYMBOL_OWNER.get(name)
        if owner is not None:
            setattr(owner, name, value)
        super().__setattr__(name, value)


if __name__ in sys.modules:
    sys.modules[__name__].__class__ = _SyncedFacadeModule


if __name__ == "__main__":
    sys.exit(main())
