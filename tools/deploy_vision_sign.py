#!/usr/bin/env python3
"""macOS Camera TCC codesigning helper for `tools/deploy.sh install`.

Unlocks `~/Library/Keychains/frc-vision-signing.keychain-db`, codesigns
`<bundle>/bin/theia` as `com.frc.vision.server` with the
`com.apple.security.device.camera` entitlement, and refreshes its
`binary_sha256` entry in `<bundle>/bundle_manifest.toml` before the launcher's
graph/integrity check and final read-only seal.

Runs under macOS's system `python3 -I` (Python 3.9+ stdlib only).
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import stat
import subprocess
import sys
import tempfile
import uuid
from typing import List, Optional, Sequence, Tuple

VISION_BINARY_RELPATH = os.path.join("bin", "theia")
RTMS_UDP_BINARY_RELPATH = os.path.join("bin", "rtms_udp")
LAUNCHER_BINARY_RELPATH = "launcher"
VISION_APP_NAME = "TalosVision.app"
VISION_APP_EXEC_RELPATH = os.path.join(VISION_APP_NAME, "Contents", "MacOS", "launcher")
VISION_BUNDLE_IDENTIFIER = "com.frc.vision.server"
VISION_KEYCHAIN_RELPATH = os.path.join(
    "Library", "Keychains", "frc-vision-signing.keychain-db"
)
VISION_KEYCHAIN_PASS_RELPATH = os.path.join(
    ".config", "frc-vision", "signing-keychain.pass"
)
VISION_SIGN_TIMEOUT_S = 30.0
SHA256_CHUNK_BYTES = 65536
SHA_DISPLAY_LEN = 16
IDENTITY_SHA1_RE = re.compile(r'^\s*\d+\)\s+([0-9A-Fa-f]{40})\s+"([^"]+)"')

VISION_INFO_PLIST = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" '
    '"http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n'
    '<plist version="1.0">\n'
    "<dict>\n"
    "  <key>CFBundleDevelopmentRegion</key>\n"
    "  <string>en</string>\n"
    "  <key>CFBundleExecutable</key>\n"
    "  <string>launcher</string>\n"
    "  <key>CFBundleIdentifier</key>\n"
    f"  <string>{VISION_BUNDLE_IDENTIFIER}</string>\n"
    "  <key>CFBundleInfoDictionaryVersion</key>\n"
    "  <string>6.0</string>\n"
    "  <key>CFBundleName</key>\n"
    "  <string>FRCVisionServer</string>\n"
    "  <key>CFBundlePackageType</key>\n"
    "  <string>APPL</string>\n"
    "  <key>CFBundleShortVersionString</key>\n"
    "  <string>1.0.0</string>\n"
    "  <key>CFBundleVersion</key>\n"
    "  <string>1</string>\n"
    "  <key>NSCameraUsageDescription</key>\n"
    "  <string>Vision captures camera frames for AprilTag detection and pose estimation.</string>\n"
    "  <key>NSLocalNetworkUsageDescription</key>\n"
    "  <string>Vision exchanges AprilTag poses and planner trajectories with the robot controller over the local robot network.</string>\n"
    "</dict>\n"
    "</plist>\n"
)

VISION_ENTITLEMENTS_PLIST = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" '
    '"http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n'
    '<plist version="1.0">\n'
    "<dict>\n"
    "  <key>com.apple.security.device.camera</key>\n"
    "  <true/>\n"
    "</dict>\n"
    "</plist>\n"
)


def _sha256_file(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        while True:
            chunk = handle.read(SHA256_CHUNK_BYTES)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _security_quote(value: str) -> str:
    """Quote an argument for macOS `security -i` stdin (rejects control chars)."""
    if "\n" in value or "\r" in value or "\x00" in value:
        raise ValueError("control character in security -i argument")
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def _read_keychain_password(home: str) -> Tuple[Optional[str], str]:
    """Resolve the vision signing keychain passphrase from env or ~/.config/frc-vision."""
    if "TALOS_VISION_KEYCHAIN_PASSWORD" in os.environ:
        return None, os.environ["TALOS_VISION_KEYCHAIN_PASSWORD"]
    override_pw = os.environ.get("TALOS_VISION_KEYCHAIN_PASS_FILE", "").strip()
    pass_path = override_pw or os.path.join(home, VISION_KEYCHAIN_PASS_RELPATH)
    if os.path.islink(pass_path):
        return f"refusing symlink passphrase file {pass_path}", ""
    if not os.path.lexists(pass_path):
        return None, ""
    if not os.path.isfile(pass_path):
        return f"passphrase path is not a regular file: {pass_path}", ""
    try:
        flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
        fd = os.open(pass_path, flags)
        with os.fdopen(fd, "r", encoding="utf-8") as handle:
            return None, handle.read().strip()
    except OSError as exc:
        return f"failed reading passphrase file {pass_path}: {exc}", ""


def select_signing_identity(find_output: str) -> str:
    """Select the SHA-1 hash of the vision codesigning identity from `security find-identity`."""
    matches = [
        (m.group(1), m.group(2))
        for line in find_output.splitlines()
        for m in (IDENTITY_SHA1_RE.match(line),)
        if m
    ]
    if not matches:
        return ""
    for sha1, name in matches:
        low = name.lower()
        if "frc.vision" in low or "frc-vision" in low or "frc vision" in low:
            return sha1
    return matches[0][0]


def update_manifest_binary_sha256(
    bundle: str, rel_binary: str, new_sha256: str
) -> bool:
    """Atomically update `binary_sha256` for `rel_binary` inside `bundle_manifest.toml`."""
    manifest_path = os.path.join(bundle, "bundle_manifest.toml")
    if os.path.islink(manifest_path) or not os.path.isfile(manifest_path):
        raise RuntimeError(
            f"bundle_manifest.toml is missing or not a regular file in {bundle}"
        )
    with open(manifest_path, encoding="utf-8") as handle:
        lines = handle.read().splitlines()

    want_rel = os.path.normpath(rel_binary)
    blocks: List[Tuple[int, int]] = []
    start: Optional[int] = None
    for idx, raw in enumerate(lines):
        s = raw.strip()
        if s.startswith("["):
            if start is not None:
                blocks.append((start, idx))
            start = idx if s == "[[nodes]]" else None
    if start is not None:
        blocks.append((start, len(lines)))

    changed = False
    for b_start, b_end in blocks:
        bin_match = False
        sha_idx: Optional[int] = None
        for i in range(b_start + 1, b_end):
            k, sep, v_raw = lines[i].strip().partition(" = ")
            if not sep:
                continue
            try:
                val = json.loads(v_raw)
            except ValueError:
                continue
            if (
                k == "binary"
                and isinstance(val, str)
                and os.path.normpath(val) == want_rel
            ):
                bin_match = True
            elif k == "binary_sha256" and isinstance(val, str):
                sha_idx = i
        if bin_match and sha_idx is not None:
            lines[sha_idx] = f"binary_sha256 = {json.dumps(new_sha256)}"
            changed = True

    if not changed:
        return False

    os.chmod(bundle, os.stat(bundle).st_mode | stat.S_IWUSR)
    os.chmod(manifest_path, os.stat(manifest_path).st_mode | stat.S_IWUSR)
    tmp_path = f"{manifest_path}.tmp.{uuid.uuid4().hex}"
    try:
        with open(tmp_path, "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines) + "\n")
        os.replace(tmp_path, manifest_path)
    finally:
        if os.path.lexists(tmp_path):
            os.unlink(tmp_path)
    return True


def _wrap_launcher_in_app_bundle(bundle: str) -> Optional[str]:
    """Wrap `<bundle>/launcher` in `TalosVision.app` so macOS TCC uses type=0 bundle ID.

    A bare Mach-O executable with no Info.plist is tracked by macOS TCC as
    `kTCCClientTypeAbsolutePath` (type 1), keyed on its timestamped bundle path
    so every deploy re-prompts for Camera permission. Placing `launcher` inside
    a `.app` bundle with `CFBundleIdentifier = com.frc.vision.server` makes TCC
    attribute the LaunchAgent process tree to the permanent bundle ID (type 0).
    """
    launcher_path = os.path.join(bundle, LAUNCHER_BINARY_RELPATH)
    if not os.path.lexists(launcher_path):
        return None
    if os.path.islink(launcher_path) or not os.path.isfile(launcher_path):
        raise RuntimeError(f"refusing symlink or non-file {launcher_path}")

    os.chmod(bundle, os.stat(bundle).st_mode | stat.S_IWUSR)
    app_dir = os.path.join(bundle, VISION_APP_NAME)
    contents_dir = os.path.join(app_dir, "Contents")
    macos_dir = os.path.join(contents_dir, "MacOS")
    os.makedirs(macos_dir, exist_ok=True)
    app_exec = os.path.join(macos_dir, "launcher")
    os.chmod(launcher_path, os.stat(launcher_path).st_mode | stat.S_IWUSR)
    os.replace(launcher_path, app_exec)
    os.symlink(VISION_APP_EXEC_RELPATH, launcher_path)
    with open(os.path.join(contents_dir, "Info.plist"), "w", encoding="utf-8") as handle:
        handle.write(VISION_INFO_PLIST)

    run_sh = os.path.join(bundle, "run.sh")
    if os.path.isfile(run_sh) and not os.path.islink(run_sh):
        os.chmod(run_sh, os.stat(run_sh).st_mode | stat.S_IWUSR)
        with open(run_sh, "r", encoding="utf-8") as handle:
            script = handle.read()
        updated = script.replace(
            'exec "./launcher"',
            f'exec "./{VISION_APP_EXEC_RELPATH}"',
        )
        if updated != script:
            with open(run_sh, "w", encoding="utf-8") as handle:
                handle.write(updated)
    return app_dir


def sign_vision_binary(
    bundle: str, *, platform_name: Optional[str] = None
) -> int:
    """Unlock the vision signing keychain, codesign `bin/theia`, and update manifest."""
    if (sys.platform if platform_name is None else platform_name) != "darwin":
        return 0
    theia_path = os.path.join(bundle, VISION_BINARY_RELPATH)
    if not os.path.lexists(theia_path):
        return 0
    if os.path.islink(theia_path) or not os.path.isfile(theia_path):
        print(
            f"deploy: error: refusing symlink or non-file {theia_path}",
            file=sys.stderr,
        )
        return 1

    override_kc = os.environ.get("TALOS_VISION_KEYCHAIN", "").strip()
    home = os.environ.get("TALOS_HOME_OVERRIDE") or os.path.expanduser("~")
    keychain_path = override_kc or os.path.join(home, VISION_KEYCHAIN_RELPATH)
    if not os.path.isfile(keychain_path):
        print(
            f"deploy: warning: vision signing keychain not found at {keychain_path}; "
            f"leaving {VISION_BINARY_RELPATH} unsigned",
            file=sys.stderr,
            flush=True,
        )
        return 0

    pw_err, password = _read_keychain_password(home)
    if pw_err:
        print(f"deploy: error: {pw_err}", file=sys.stderr)
        return 1
    try:
        unlock_cmd = (
            f"unlock-keychain -p {_security_quote(password)} "
            f"{_security_quote(keychain_path)}\n"
        )
    except ValueError as exc:
        print(f"deploy: error: invalid keychain unlock input: {exc}", file=sys.stderr)
        return 1
    ul = subprocess.run(
        ["security", "-i"],
        input=unlock_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=VISION_SIGN_TIMEOUT_S,
    )
    if ul.returncode != 0:
        detail = (ul.stderr or ul.stdout).strip() or f"exit {ul.returncode}"
        if password:
            detail = detail.replace(password, "<redacted>")
        print(
            f"deploy: error: failed to unlock {keychain_path}: {detail}",
            file=sys.stderr,
        )
        return 1

    identity = os.environ.get("TALOS_VISION_SIGN_IDENTITY", "").strip()
    if not identity:
        fi = subprocess.run(
            ["security", "find-identity", "-v", "-p", "codesigning", keychain_path],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=VISION_SIGN_TIMEOUT_S,
        )
        identity = select_signing_identity(fi.stdout) if fi.returncode == 0 else ""
        if not identity:
            detail = (fi.stderr or fi.stdout).strip() or "no valid codesigning identity found"
            print(
                f"deploy: error: no codesigning identity in {keychain_path}: {detail}",
                file=sys.stderr,
            )
            return 1

    # Wrap `launcher` in `TalosVision.app` (`CFBundleIdentifier = com.frc.vision.server`)
    # so macOS TCC tracks the LaunchAgent responsible process by bundle ID (type 0)
    # rather than its per-deploy timestamped absolute path (type 1), then sign both
    # `bin/theia` and `TalosVision.app` with the same identity and camera entitlement.
    try:
        app_dir = _wrap_launcher_in_app_bundle(bundle)
    except (OSError, RuntimeError) as exc:
        print(f"deploy: error: preparing {VISION_APP_NAME}: {exc}", file=sys.stderr)
        return 1

    sign_jobs: List[Tuple[str, bool, bool]] = [(theia_path, False, True)]
    rtms_udp_path = os.path.join(bundle, RTMS_UDP_BINARY_RELPATH)
    has_rtms_udp = False
    if os.path.lexists(rtms_udp_path):
        if os.path.islink(rtms_udp_path) or not os.path.isfile(rtms_udp_path):
            print(
                f"deploy: error: refusing symlink or non-file {rtms_udp_path}",
                file=sys.stderr,
            )
            return 1
        sign_jobs.append((rtms_udp_path, False, False))
        has_rtms_udp = True
    if app_dir is not None:
        sign_jobs.append((app_dir, True, True))

    fd, ent_path = tempfile.mkstemp(prefix="talos-vision-ent-", suffix=".plist")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(VISION_ENTITLEMENTS_PLIST)
        for target_path, is_app_bundle, with_camera_ent in sign_jobs:
            target_dir = os.path.dirname(target_path)
            os.chmod(target_dir, os.stat(target_dir).st_mode | stat.S_IWUSR)
            os.chmod(target_path, os.stat(target_path).st_mode | stat.S_IWUSR)
            argv = ["codesign", "--force"]
            if is_app_bundle:
                argv.append("--deep")
            argv.extend(
                [
                    "--options",
                    "runtime",
                    "--sign",
                    identity,
                    "--keychain",
                    keychain_path,
                    "--identifier",
                    VISION_BUNDLE_IDENTIFIER,
                ]
            )
            if with_camera_ent:
                argv.extend(["--entitlements", ent_path])
            argv.extend(["--timestamp=none", target_path])
            cs = subprocess.run(
                argv,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=VISION_SIGN_TIMEOUT_S,
            )
            if cs.returncode != 0:
                detail = (cs.stderr or cs.stdout).strip() or f"exit {cs.returncode}"
                print(
                    f"deploy: error: codesign failed for {target_path}: {detail}",
                    file=sys.stderr,
                )
                return 1
    finally:
        if os.path.lexists(ent_path):
            os.unlink(ent_path)

    try:
        new_sha = _sha256_file(theia_path)
        update_manifest_binary_sha256(bundle, VISION_BINARY_RELPATH, new_sha)
        if has_rtms_udp:
            rtms_sha = _sha256_file(rtms_udp_path)
            update_manifest_binary_sha256(bundle, RTMS_UDP_BINARY_RELPATH, rtms_sha)
    except (OSError, RuntimeError) as exc:
        print(
            f"deploy: error: updating bundle_manifest.toml after codesign: {exc}",
            file=sys.stderr,
        )
        return 1

    print(
        f"deploy: signed {VISION_BINARY_RELPATH} as {VISION_BUNDLE_IDENTIFIER} "
        f"(sha256 {new_sha[:SHA_DISPLAY_LEN]})",
        flush=True,
    )
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if len(args) != 1:
        sys.stderr.write("deploy: error: usage: deploy_vision_sign.py BUNDLE\n")
        return 2
    return sign_vision_binary(args[0])


if __name__ == "__main__":
    sys.exit(main())
