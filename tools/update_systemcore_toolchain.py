#!/usr/bin/env python3
"""Checks or updates pinned wpilibsuite/opensdk SystemCore toolchains.

Queries the GitHub Releases API for `wpilibsuite/opensdk` (latest release or
`--tag <tag>`), verifies SHA-256 digests for Linux x86_64, Linux aarch64, and
macOS arm64 SystemCore archives, and updates
`talOS/build/toolchains/systemcore/versions.bzl` when `--write` is passed.

Usage:
  python3 tools/update_systemcore_toolchain.py [--tag v2027-6] [--write]
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys
import urllib.request

GITHUB_API_BASE = "https://api.github.com/repos/wpilibsuite/opensdk/releases"
VERSIONS_REL_PATH = Path("talOS/build/toolchains/systemcore/versions.bzl")
HOST_ASSET_PATTERNS = {
    "linux_x86_64": re.compile(
        r"^arm64-systemcore-(\d+)-x86_64-linux-gnu-Toolchain-(\d+\.\d+\.\d+)\.tgz$"
    ),
    "linux_aarch64": re.compile(
        r"^arm64-systemcore-(\d+)-aarch64-[a-z0-9]+-linux-gnu-Toolchain-(\d+\.\d+\.\d+)\.tgz$"
    ),
    "macos_arm64": re.compile(
        r"^arm64-systemcore-(\d+)-arm64-apple-darwin-Toolchain-(\d+\.\d+\.\d+)\.tgz$"
    ),
}


def fetch_json(url: str) -> dict:
    req = urllib.request.Request(
        url,
        headers={
            "Accept": "application/vnd.github+json",
            "User-Agent": "talOS-systemcore-toolchain-updater",
        },
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
        return json.loads(resp.read().decode("utf-8"))


def sha256_of_url(url: str) -> str:
    req = urllib.request.Request(
        url, headers={"User-Agent": "talOS-systemcore-toolchain-updater"}
    )
    digest = hashlib.sha256()
    with urllib.request.urlopen(req, timeout=300) as resp:
        while True:
            chunk = resp.read(1 << 20)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def extract_sha256(asset: dict) -> str:
    raw = asset.get("digest") or ""
    if raw.startswith("sha256:") and len(raw) == len("sha256:") + 64:
        return raw.split(":", 1)[1]
    return sha256_of_url(asset["browser_download_url"])


def render_versions_bzl(
    tag: str, year: str, gcc_version: str, hosts: dict[str, dict[str, str]]
) -> str:
    gcc_major = gcc_version.split(".", 1)[0]
    lines = [
        '"""Pinned wpilibsuite/opensdk SystemCore cross-compiler archives.',
        "",
        "Run `python3 tools/update_systemcore_toolchain.py --write` to update to the",
        "latest wpilibsuite/opensdk SystemCore release.",
        '"""',
        "",
        f'SYSTEMCORE_OPENSDK_TAG = "{tag}"',
        f'SYSTEMCORE_GCC_VERSION = "{gcc_version}"',
        f'SYSTEMCORE_GCC_MAJOR = "{gcc_major}"',
        f'SYSTEMCORE_TOOL_PREFIX = "aarch64-systemcore{year}-linux-gnu-"',
        "",
        "SYSTEMCORE_HOSTS = {",
    ]
    for host in ("linux_x86_64", "linux_aarch64", "macos_arm64"):
        spec = hosts[host]
        lines.extend(
            [
                f'    "{host}": {{',
                f'        "url": "{spec["url"]}",',
                f'        "sha256": "{spec["sha256"]}",',
                "    },",
            ]
        )
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--tag",
        default="",
        help="Explicit wpilibsuite/opensdk release tag (default: latest).",
    )
    parser.add_argument(
        "--write",
        action="store_true",
        help="Write updated pins to talOS/build/toolchains/systemcore/versions.bzl.",
    )
    args = parser.parse_args()

    url = (
        f"{GITHUB_API_BASE}/tags/{args.tag}"
        if args.tag
        else f"{GITHUB_API_BASE}/latest"
    )
    release = fetch_json(url)
    tag = release["tag_name"]
    assets = release.get("assets", [])

    hosts: dict[str, dict[str, str]] = {}
    years: set[str] = set()
    gcc_versions: set[str] = set()
    for host, pattern in HOST_ASSET_PATTERNS.items():
        matches = [
            (asset, m)
            for asset in assets
            if (m := pattern.match(asset["name"])) is not None
        ]
        if len(matches) != 1:
            raise RuntimeError(
                f"expected 1 asset for {host} in {tag}, found "
                f"{[a['name'] for a, _ in matches]}"
            )
        asset, match = matches[0]
        years.add(match.group(1))
        gcc_versions.add(match.group(2))
        hosts[host] = {
            "url": asset["browser_download_url"],
            "sha256": extract_sha256(asset),
        }

    if len(years) != 1 or len(gcc_versions) != 1:
        raise RuntimeError(
            f"inconsistent year/gcc across assets in {tag}: "
            f"years={sorted(years)} gcc={sorted(gcc_versions)}"
        )

    rendered = render_versions_bzl(
        tag, next(iter(years)), next(iter(gcc_versions)), hosts
    )
    repo_root = Path(__file__).resolve().parent.parent
    target_path = repo_root / VERSIONS_REL_PATH

    if args.write:
        target_path.write_text(rendered, encoding="utf-8")
        print(f"Updated {VERSIONS_REL_PATH} to {tag} (GCC {next(iter(gcc_versions))}).")
    else:
        current = target_path.read_text(encoding="utf-8") if target_path.is_file() else ""
        if current == rendered:
            print(f"{VERSIONS_REL_PATH} is already up to date ({tag}).")
        else:
            print(f"Update available: {tag} (re-run with --write to apply).")
            print(rendered)
    return 0


if __name__ == "__main__":
    sys.exit(main())
