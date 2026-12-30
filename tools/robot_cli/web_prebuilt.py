"""Content-addressed prebuilt web UI fetcher for Studio and Theia (REQ-OPS-56).

Robot repositories avoid requiring students to install Node/pnpm or build Vite
bundles (`//studio:web_dist`, `theia/web/dist`) by downloading CI-published
`.tar.gz` bundles keyed by the deterministic SHA-256 of their web inputs:

- Studio: `<url_base>/studio-web-<sha256>.tar.gz`
  (default: public GitHub Release `studio-web` on `deslobodzian/talOS`)
- Theia:  `<url_base>/theia-web-<sha256>.tar.gz`
  (default: public GitHub Release `theia-web` on `deslobodzian/theia`)

Every downloaded archive is unpacked safely (rejecting path traversal, links,
and special files) and verified fail-closed against its expected 64-char hex
SHA-256 stamp before being atomically installed into the shared local cache
(`~/.cache/talos-web/{studio,theia}/<sha256>/`, shared across robot repos and
worktrees). When offline or when local web sources have uncommitted edits whose
stamp has not been published, callers cleanly fall back to local builds.

Strictly Python 3.9+ stdlib syntax.
"""

import hashlib
import importlib.util
import io
import os
import re
import shutil
import subprocess
import tarfile
import tempfile
import urllib.error
import urllib.request
from typing import List, Optional, Tuple

from . import config

DEFAULT_STUDIO_WEB_URL_BASE = (
    "https://github.com/deslobodzian/talOS/releases/download/studio-web"
)
DEFAULT_THEIA_WEB_URL_BASE = (
    "https://github.com/deslobodzian/theia/releases/download/theia-web"
)

ENV_PREBUILT_CACHE_DIR = "TALOS_PREBUILT_WEB_CACHE"
ENV_NO_PREBUILT_WEB = "TALOS_NO_PREBUILT_WEB"
ENV_STUDIO_URL_BASE = "TALOS_STUDIO_WEB_URL_BASE"
ENV_THEIA_URL_BASE = "TALOS_THEIA_WEB_URL_BASE"

STUDIO_STAMP_FILE = "STUDIO_STAMP.txt"
THEIA_STAMP_FILE = "THEIA_STAMP.txt"
STUDIO_REQUIRED_FILES: Tuple[str, ...] = ("index.html", "drive.html", STUDIO_STAMP_FILE)
THEIA_REQUIRED_FILES: Tuple[str, ...] = ("index.html", THEIA_STAMP_FILE)

THEIA_FIXED_INPUTS: Tuple[str, ...] = (
    "index.html",
    "package.json",
    "pnpm-lock.yaml",
    "tsconfig.json",
    "vite.config.ts",
)

FETCH_TIMEOUT_S = 30.0
MAX_ARCHIVE_BYTES = 32 * 1024 * 1024
MAX_EXTRACTED_BYTES = 128 * 1024 * 1024
MAX_EXTRACTED_FILES = 2048
STAMP_RE = re.compile(r"^[0-9a-f]{64}$")


def prebuilt_disabled() -> bool:
    """Return True when `TALOS_NO_PREBUILT_WEB` explicitly disables prebuilt downloads."""
    raw = os.environ.get(ENV_NO_PREBUILT_WEB, "").strip().lower()
    return raw in ("1", "true", "yes", "on")


def prebuilt_cache_root() -> str:
    """Return the shared local cache root (`~/.cache/talos-web` by default)."""
    override = os.environ.get(ENV_PREBUILT_CACHE_DIR, "").strip()
    if override:
        return os.path.abspath(os.path.expanduser(override))
    home = os.path.expanduser("~")
    return os.path.join(home, ".cache", "talos-web")


def _parse_stamp_file(path: str) -> str:
    try:
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                stripped = line.strip()
                if stripped:
                    return stripped if STAMP_RE.match(stripped) else ""
    except OSError:
        return ""
    return ""


def compute_studio_stamp(talos_dir: str) -> Optional[str]:
    """Compute Studio's 64-char SHA-256 stamp using `studio/bridge/webroot_stamp.py`."""
    stamp_tool = os.path.join(talos_dir, "studio", "bridge", "webroot_stamp.py")
    if not os.path.isfile(stamp_tool):
        return None
    try:
        spec = importlib.util.spec_from_file_location("_talos_webroot_stamp", stamp_tool)
        if spec is None or spec.loader is None:
            return None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        expected = mod.compute_stamp(talos_dir)
        return expected if isinstance(expected, str) and STAMP_RE.match(expected) else None
    except Exception:
        return None


def compute_theia_web_stamp(web_dir: str) -> Optional[str]:
    """Compute deterministic SHA-256 over Theia web inputs (`theia/web`)."""
    web_abs = os.path.abspath(web_dir)
    paths: List[str] = []
    for rel in THEIA_FIXED_INPUTS:
        full = os.path.join(web_abs, rel)
        if not os.path.isfile(full):
            return None
        paths.append(rel)

    src_dir = os.path.join(web_abs, "src")
    if not os.path.isdir(src_dir):
        return None
    for dirpath, dirnames, filenames in os.walk(src_dir, followlinks=False):
        dirnames.sort()
        for fname in sorted(filenames):
            full = os.path.join(dirpath, fname)
            if not os.path.isfile(full):
                continue
            rel = os.path.relpath(full, web_abs).replace(os.sep, "/")
            paths.append(rel)

    digest = hashlib.sha256()
    for rel in sorted(paths):
        full = os.path.join(web_abs, *rel.split("/"))
        try:
            with open(full, "rb") as fh:
                data = fh.read()
        except OSError:
            return None
        digest.update(rel.encode("utf-8"))
        digest.update(b"\0")
        digest.update(str(len(data)).encode("ascii"))
        digest.update(b"\0")
        digest.update(data)
        digest.update(b"\0")
    return digest.hexdigest()


def _dir_matches_stamp(
    directory: str,
    required_files: Tuple[str, ...],
    stamp_file: str,
    expected_stamp: str,
) -> bool:
    if not STAMP_RE.match(expected_stamp):
        return False
    for fname in required_files:
        if not os.path.isfile(os.path.join(directory, fname)):
            return False
    return _parse_stamp_file(os.path.join(directory, stamp_file)) == expected_stamp


def _safe_extract_tar_gz(archive_bytes: bytes, dest_dir: str) -> None:
    """Safely extract a `.tar.gz` archive into `dest_dir` (fail-closed)."""
    dest_real = os.path.realpath(dest_dir)
    extracted_files = 0
    extracted_bytes = 0
    with tarfile.open(fileobj=io.BytesIO(archive_bytes), mode="r:gz") as tf:
        for member in tf.getmembers():
            raw_name = member.name.replace("\\", "/")
            if not raw_name or raw_name in (".", "./"):
                continue
            if raw_name.startswith("/") or re.match(r"^[A-Za-z]:", raw_name):
                raise ValueError(f"unsafe absolute tar entry: {member.name!r}")
            parts = [p for p in raw_name.split("/") if p and p != "."]
            if not parts or any(p == ".." for p in parts):
                raise ValueError(f"unsafe tar traversal entry: {member.name!r}")
            if not (member.isfile() or member.isdir()):
                raise ValueError(f"disallowed tar entry type (link/special): {member.name!r}")
            target = os.path.realpath(os.path.join(dest_real, *parts))
            if target != dest_real and not target.startswith(dest_real + os.sep):
                raise ValueError(f"tar entry escapes target directory: {member.name!r}")
            if member.isdir():
                os.makedirs(target, exist_ok=True)
                continue
            extracted_files += 1
            if extracted_files > MAX_EXTRACTED_FILES:
                raise ValueError("tar archive exceeds maximum file count")
            extracted_bytes += member.size
            if extracted_bytes > MAX_EXTRACTED_BYTES:
                raise ValueError("tar archive exceeds maximum extracted size")
            os.makedirs(os.path.dirname(target), exist_ok=True)
            src = tf.extractfile(member)
            if src is None:
                raise ValueError(f"unreadable tar member: {member.name!r}")
            with src, open(target, "wb") as out_fh:
                shutil.copyfileobj(src, out_fh)


def _download_with_curl(url: str, timeout_s: float) -> Tuple[Optional[bytes], str]:
    """Fallback downloader using system `curl` (native OS TLS certs on Windows/macOS)."""
    curl_exe = shutil.which("curl")
    if not curl_exe:
        return None, "curl not found"
    try:
        proc = subprocess.run(
            [
                curl_exe,
                "-fsSL",
                "--max-time",
                str(max(1, int(timeout_s))),
                "--max-filesize",
                str(MAX_ARCHIVE_BYTES),
                "--",
                url,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout_s + 5.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return None, str(exc)
    if proc.returncode != 0:
        err = (proc.stderr or b"").decode("utf-8", errors="replace").strip()
        return None, err or f"curl exited {proc.returncode}"
    if len(proc.stdout) > MAX_ARCHIVE_BYTES:
        return None, f"archive exceeds {MAX_ARCHIVE_BYTES} bytes limit"
    return proc.stdout, ""


def _download_bytes(url: str, timeout_s: float = FETCH_TIMEOUT_S) -> Tuple[Optional[bytes], str]:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "talos-robot-cli/1.0"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            chunks: List[bytes] = []
            total = 0
            while True:
                buf = resp.read(65536)
                if not buf:
                    break
                total += len(buf)
                if total > MAX_ARCHIVE_BYTES:
                    raise ValueError(f"archive exceeds {MAX_ARCHIVE_BYTES} bytes limit")
                chunks.append(buf)
            return b"".join(chunks), ""
    except (urllib.error.URLError, urllib.error.HTTPError, OSError, ValueError) as exc:
        urllib_err = str(exc)
        # On Windows / macOS python.org installs, Python's bundled OpenSSL can
        # miss OS CA certificates or WinHTTP proxy settings; fall back to system
        # curl (Windows SChannel / macOS SecureTransport) when available.
        if not isinstance(exc, urllib.error.HTTPError):
            curl_data, curl_err = _download_with_curl(url, timeout_s)
            if curl_data is not None:
                return curl_data, ""
            if curl_err and curl_err != "curl not found":
                return None, f"urllib: {urllib_err}; curl: {curl_err}"
        return None, urllib_err


def _allow_default_network_fetch(override_env: str) -> bool:
    """Avoid hitting external GitHub during hermetic Bazel unit tests unless overridden."""
    if os.environ.get(override_env, "").strip():
        return True
    if os.environ.get("TEST_TMPDIR") or os.environ.get("TEST_SRCDIR"):
        return False
    return True


def _fetch_into_cache(
    *,
    kind: str,
    expected_stamp: str,
    url_base: str,
    archive_name: str,
    required_files: Tuple[str, ...],
    stamp_file: str,
    allow_network: bool,
) -> Optional[str]:
    cache_parent = os.path.join(prebuilt_cache_root(), kind)
    cache_dir = os.path.join(cache_parent, expected_stamp)
    if _dir_matches_stamp(cache_dir, required_files, stamp_file, expected_stamp):
        return cache_dir
    if not allow_network:
        return None

    url = url_base.rstrip("/") + "/" + archive_name
    config.say(f"fetching prebuilt {kind} web UI ({expected_stamp[:12]}...) from {url}")
    data, download_err = _download_bytes(url)
    if data is None:
        config.warn(
            f"could not fetch prebuilt {kind} web UI ({download_err}); "
            "falling back to local build"
        )
        return None

    os.makedirs(cache_parent, exist_ok=True)
    staging = tempfile.mkdtemp(prefix=f".tmp-{expected_stamp[:12]}-", dir=cache_parent)
    try:
        _safe_extract_tar_gz(data, staging)
        if not _dir_matches_stamp(staging, required_files, stamp_file, expected_stamp):
            config.warn(
                f"downloaded {archive_name} failed stamp verification; ignoring"
            )
            return None
        try:
            os.replace(staging, cache_dir)
        except OSError:
            # Another process populated cache_dir concurrently, or Windows
            # cannot replace an existing non-empty directory.
            if _dir_matches_stamp(cache_dir, required_files, stamp_file, expected_stamp):
                return cache_dir
            shutil.rmtree(cache_dir, ignore_errors=True)
            os.replace(staging, cache_dir)
        return cache_dir
    except (tarfile.TarError, OSError, ValueError) as exc:
        config.warn(f"failed to unpack {archive_name}: {exc}")
        return None
    finally:
        if os.path.isdir(staging):
            shutil.rmtree(staging, ignore_errors=True)


def studio_cache_dir(talos_dir: str) -> Optional[str]:
    """Return the cached Studio web dir if already present and matching stamp."""
    if prebuilt_disabled():
        return None
    expected = compute_studio_stamp(talos_dir)
    if not expected:
        return None
    candidate = os.path.join(prebuilt_cache_root(), "studio", expected)
    if _dir_matches_stamp(candidate, STUDIO_REQUIRED_FILES, STUDIO_STAMP_FILE, expected):
        return candidate
    return None


def fetch_studio_web(talos_dir: str) -> Optional[str]:
    """Ensure Studio's prebuilt web bundle is in the shared cache, downloading if needed.

    Returns the verified cache directory path on success, or None when prebuilt
    fetching is disabled, offline, or no bundle exists for the current stamp.
    """
    if prebuilt_disabled():
        return None
    expected = compute_studio_stamp(talos_dir)
    if not expected:
        return None
    url_base = os.environ.get(ENV_STUDIO_URL_BASE, "").strip() or DEFAULT_STUDIO_WEB_URL_BASE
    return _fetch_into_cache(
        kind="studio",
        expected_stamp=expected,
        url_base=url_base,
        archive_name=f"studio-web-{expected}.tar.gz",
        required_files=STUDIO_REQUIRED_FILES,
        stamp_file=STUDIO_STAMP_FILE,
        allow_network=_allow_default_network_fetch(ENV_STUDIO_URL_BASE),
    )


def theia_dist_is_current(web_dir: str) -> bool:
    """Return True if `web_dir/dist` exists and matches current sources (when stamped)."""
    dist_dir = os.path.join(web_dir, "dist")
    if not os.path.isfile(os.path.join(dist_dir, "index.html")):
        return False
    stamp_path = os.path.join(dist_dir, THEIA_STAMP_FILE)
    if not os.path.isfile(stamp_path):
        # Locally built via `pnpm build` without a stamp file: keep as-is.
        return True
    expected = compute_theia_web_stamp(web_dir)
    if not expected:
        return True
    return _parse_stamp_file(stamp_path) == expected


def fetch_theia_web(web_dir: str) -> bool:
    """Fetch Theia's prebuilt web UI into cache and stage it into `web_dir/dist`.

    Returns True on success, False when unavailable so the caller can fall back
    to local `pnpm install && pnpm build`.
    """
    if prebuilt_disabled():
        return False
    expected = compute_theia_web_stamp(web_dir)
    if not expected:
        return False
    url_base = os.environ.get(ENV_THEIA_URL_BASE, "").strip() or DEFAULT_THEIA_WEB_URL_BASE
    cached = _fetch_into_cache(
        kind="theia",
        expected_stamp=expected,
        url_base=url_base,
        archive_name=f"theia-web-{expected}.tar.gz",
        required_files=THEIA_REQUIRED_FILES,
        stamp_file=THEIA_STAMP_FILE,
        allow_network=_allow_default_network_fetch(ENV_THEIA_URL_BASE),
    )
    if not cached:
        return False

    dist_dir = os.path.join(web_dir, "dist")
    staging = tempfile.mkdtemp(prefix=".tmp-dist-", dir=web_dir)
    try:
        shutil.copytree(cached, staging, dirs_exist_ok=True)
        if os.path.exists(dist_dir):
            shutil.rmtree(dist_dir)
        os.replace(staging, dist_dir)
        return True
    except OSError as exc:
        config.warn(f"failed to stage cached Theia web UI into {dist_dir}: {exc}")
        return False
    finally:
        if os.path.isdir(staging):
            shutil.rmtree(staging, ignore_errors=True)
