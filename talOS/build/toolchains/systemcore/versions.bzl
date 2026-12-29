"""Pinned wpilibsuite/opensdk SystemCore cross-compiler archives.

Run `python3 tools/update_systemcore_toolchain.py --write` to update to the
latest wpilibsuite/opensdk SystemCore release.
"""

SYSTEMCORE_OPENSDK_TAG = "v2027-6"
SYSTEMCORE_GCC_VERSION = "14.3.0"
SYSTEMCORE_GCC_MAJOR = "14"
SYSTEMCORE_TOOL_PREFIX = "aarch64-systemcore2027-linux-gnu-"

SYSTEMCORE_HOSTS = {
    "linux_x86_64": {
        "url": "https://github.com/wpilibsuite/opensdk/releases/download/v2027-6/arm64-systemcore-2027-x86_64-linux-gnu-Toolchain-14.3.0.tgz",
        "sha256": "75779e7c566a8244286022012a7e327aea1137f6f39e09ba91a33e52fe6b0f6b",
    },
    "linux_aarch64": {
        "url": "https://github.com/wpilibsuite/opensdk/releases/download/v2027-6/arm64-systemcore-2027-aarch64-trixie-linux-gnu-Toolchain-14.3.0.tgz",
        "sha256": "4053d5e3f8fcbbad9b832fcfa22551d125969b0e398ad1d5f8fa19853722af4b",
    },
    "macos_arm64": {
        "url": "https://github.com/wpilibsuite/opensdk/releases/download/v2027-6/arm64-systemcore-2027-arm64-apple-darwin-Toolchain-14.3.0.tgz",
        "sha256": "ab97924c35d9df4be1d6a88e735b2d9ec63469d5b2d06122702d67684577edcf",
    },
    "windows_x86_64": {
        "url": "https://github.com/wpilibsuite/opensdk/releases/download/v2027-6/arm64-systemcore-2027-x86_64-w64-mingw32-Toolchain-14.3.0.tgz",
        "sha256": "7b81ea5103a5c06619c0303fd8bd2947f8fa0f5b42274c58eb6d3b862db0a9da",
    },
}
