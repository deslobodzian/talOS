"""Portable module extension providing patched MuJoCo 3.17.0 (REQ-DEV-34).

Bzlmod ignores `single_version_override` in non-root modules, so downstream
robot repositories depending on `talos` would otherwise build unpatched
upstream MuJoCo 3.17.0 and trip UBSan/TSan (`SIM-12`). Fetching MuJoCo via
`http_archive` inside this extension ensures every consumer of `talos` receives
the exact sanitizer patches regardless of which repository is the Bazel root.
"""

load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")

_MUJOCO_URL = (
    "https://github.com/google-deepmind/mujoco/archive/refs/tags/3.17.0.tar.gz"
)
_MUJOCO_INTEGRITY = "sha256-zJa1ctm4zCV+qWNUbzm5GpMWbxCj0lg56EHpIrhLOQU="
_MUJOCO_STRIP_PREFIX = "mujoco-3.17.0"
_MUJOCO_PATCHES = [
    "//third_party:mujoco_mesh_transformed_init.patch",
    "//third_party:mujoco_flex_interpolated_init.patch",
    "//third_party:mujoco_vector_copy_empty.patch",
    "//third_party:mujoco_stack_bytes_available_atomic.patch",
    "//third_party:mujoco_compile_error_stack.patch",
    "//third_party:mujoco_win_mul_overflow.patch",
]

def _mujoco_ext_impl(_module_ctx):
    http_archive(
        name = "mujoco",
        integrity = _MUJOCO_INTEGRITY,
        patch_args = ["-p1"],
        patches = _MUJOCO_PATCHES,
        strip_prefix = _MUJOCO_STRIP_PREFIX,
        urls = [_MUJOCO_URL],
    )

mujoco_ext = module_extension(
    implementation = _mujoco_ext_impl,
)
