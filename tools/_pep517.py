"""Zero-dependency PEP 517 / PEP 660 in-tree build backend for talos-cli.

Uses only the Python 3.9+ standard library so `pip install -e .` and
`pip install --no-build-isolation --no-deps -e .` work offline on macOS,
Linux, and Windows without setuptools or wheel installed.
"""

import base64
import hashlib
import os
from typing import Dict, Iterable, List, Optional, Tuple
import zipfile

DIST_NAME = "talos_cli"
PROJECT_NAME = "talos-cli"
VERSION = "0.1.0"
DIST_INFO = f"{DIST_NAME}-{VERSION}.dist-info"
WHEEL_NAME = f"{DIST_NAME}-{VERSION}-py3-none-any.whl"

METADATA_TEXT = (
    "Metadata-Version: 2.1\n"
    f"Name: {PROJECT_NAME}\n"
    f"Version: {VERSION}\n"
    "Summary: Universal cross-platform talOS robot CLI, workspace status, and SSH askpass tools\n"
    "Requires-Python: >=3.9\n"
)

WHEEL_TEXT = (
    "Wheel-Version: 1.0\n"
    "Generator: talos-pep517\n"
    "Root-Is-Purelib: true\n"
    "Tag: py3-none-any\n"
)

ENTRY_POINTS_TEXT = (
    "[console_scripts]\n"
    "robot = tools.robot:main\n"
    "talos-ssh-askpass = tools.robot_cli.askpass:main\n"
    "talos-workspace-status = tools.workspace_status:main\n"
)

# Non-editable wheel file selection (relative to repo root).
_WHEEL_TOOLS_SUBDIRS = (
    "tools/robot_cli",
    "tools/remote_agent_lib",
    "tools/layers",
    "tools/trace_lib",
    "tools/test_time",
    "tools/node_matrix_lib",
    "tools/scaffold",
)

_WHEEL_TOOLS_DATA_FILES = (
    "tools/deploy.sh",
    "tools/clang18.sh",
)


def _hash_bytes(data: bytes) -> str:
    digest = hashlib.sha256(data).digest()
    encoded = base64.urlsafe_b64encode(digest).rstrip(b"=").decode("ascii")
    return f"sha256={encoded}"


def _write_wheel(
    wheel_directory: str,
    entries: Iterable[Tuple[str, bytes]],
) -> str:
    os.makedirs(wheel_directory, exist_ok=True)
    wheel_path = os.path.join(wheel_directory, WHEEL_NAME)
    record_lines: List[str] = []

    with zipfile.ZipFile(wheel_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for arcname, payload in entries:
            zf.writestr(arcname, payload)
            record_lines.append(f"{arcname},{_hash_bytes(payload)},{len(payload)}")
        record_arcname = f"{DIST_INFO}/RECORD"
        record_lines.append(f"{record_arcname},,")
        zf.writestr(record_arcname, ("\n".join(record_lines) + "\n").encode("utf-8"))

    return WHEEL_NAME


def _dist_info_entries() -> List[Tuple[str, bytes]]:
    return [
        (f"{DIST_INFO}/METADATA", METADATA_TEXT.encode("utf-8")),
        (f"{DIST_INFO}/WHEEL", WHEEL_TEXT.encode("utf-8")),
        (f"{DIST_INFO}/entry_points.txt", ENTRY_POINTS_TEXT.encode("utf-8")),
    ]


def _collect_wheel_sources(repo_root: str) -> List[Tuple[str, bytes]]:
    entries: List[Tuple[str, bytes]] = []
    tools_dir = os.path.join(repo_root, "tools")
    if os.path.isdir(tools_dir):
        for name in sorted(os.listdir(tools_dir)):
            if not name.endswith(".py") or name.endswith("_test.py"):
                continue
            full = os.path.join(tools_dir, name)
            if os.path.isfile(full):
                with open(full, "rb") as fh:
                    entries.append((f"tools/{name}", fh.read()))
    for rel_file in _WHEEL_TOOLS_DATA_FILES:
        full = os.path.join(repo_root, rel_file)
        if os.path.isfile(full):
            with open(full, "rb") as fh:
                entries.append((rel_file, fh.read()))
    for rel_dir in _WHEEL_TOOLS_SUBDIRS:
        abs_dir = os.path.join(repo_root, rel_dir)
        if not os.path.isdir(abs_dir):
            continue
        for dirpath, dirnames, filenames in os.walk(abs_dir):
            dirnames[:] = sorted(d for d in dirnames if d != "__pycache__")
            for fname in sorted(filenames):
                if not fname.endswith(".py") or fname.endswith("_test.py"):
                    continue
                full = os.path.join(dirpath, fname)
                rel = os.path.relpath(full, repo_root).replace(os.sep, "/")
                with open(full, "rb") as fh:
                    entries.append((rel, fh.read()))
    return entries


def get_requires_for_build_wheel(
    config_settings: Optional[Dict[str, object]] = None,
) -> List[str]:
    del config_settings
    return []


def get_requires_for_build_editable(
    config_settings: Optional[Dict[str, object]] = None,
) -> List[str]:
    del config_settings
    return []


def _write_metadata_dir(metadata_directory: str) -> str:
    dist_info_dir = os.path.join(metadata_directory, DIST_INFO)
    os.makedirs(dist_info_dir, exist_ok=True)
    for filename, text in (
        ("METADATA", METADATA_TEXT),
        ("WHEEL", WHEEL_TEXT),
        ("entry_points.txt", ENTRY_POINTS_TEXT),
    ):
        with open(os.path.join(dist_info_dir, filename), "w", encoding="utf-8") as fh:
            fh.write(text)
    return DIST_INFO


def prepare_metadata_for_build_wheel(
    metadata_directory: str,
    config_settings: Optional[Dict[str, object]] = None,
) -> str:
    del config_settings
    return _write_metadata_dir(metadata_directory)


def prepare_metadata_for_build_editable(
    metadata_directory: str,
    config_settings: Optional[Dict[str, object]] = None,
) -> str:
    del config_settings
    return _write_metadata_dir(metadata_directory)


def build_editable(
    wheel_directory: str,
    config_settings: Optional[Dict[str, object]] = None,
    metadata_directory: Optional[str] = None,
) -> str:
    del config_settings, metadata_directory
    repo_root = os.path.abspath(os.getcwd())
    pth_payload = (repo_root + "\n").encode("utf-8")
    entries = [(f"{DIST_NAME}.pth", pth_payload)] + _dist_info_entries()
    return _write_wheel(wheel_directory, entries)


def build_wheel(
    wheel_directory: str,
    config_settings: Optional[Dict[str, object]] = None,
    metadata_directory: Optional[str] = None,
) -> str:
    del config_settings, metadata_directory
    repo_root = os.path.abspath(os.getcwd())
    entries = _collect_wheel_sources(repo_root) + _dist_info_entries()
    return _write_wheel(wheel_directory, entries)
