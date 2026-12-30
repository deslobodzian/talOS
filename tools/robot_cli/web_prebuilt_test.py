"""Unit tests for prebuilt Studio and Theia web UI fetching (REQ-OPS-56)."""

import functools
import http.server
import io
import os
import tarfile
import tempfile
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools.robot_cli import ops as robot_ops
from tools.robot_cli import web_prebuilt
from tools.robot_cli import workspace as robot_workspace


def _write_tree(root, files):
    for rel, content in files.items():
        full = os.path.join(root, *rel.split("/"))
        os.makedirs(os.path.dirname(full), exist_ok=True)
        mode = "wb" if isinstance(content, bytes) else "w"
        with open(full, mode, encoding=None if isinstance(content, bytes) else "utf-8") as fh:
            fh.write(content)


def _make_tar_gz(entries, *, symlink=None):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz") as tf:
        for name, data in entries.items():
            raw = data.encode("utf-8") if isinstance(data, str) else data
            info = tarfile.TarInfo(name=name)
            info.size = len(raw)
            tf.addfile(info, io.BytesIO(raw))
        if symlink is not None:
            link_name, target = symlink
            info = tarfile.TarInfo(name=link_name)
            info.type = tarfile.SYMTYPE
            info.linkname = target
            tf.addfile(info)
    return buf.getvalue()


class _QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format, *args):  # noqa: A002
        pass


class _LocalHttpDir:
    def __init__(self, directory):
        self._dir = directory
        self._server = None
        self._thread = None
        self.base_url = ""

    def __enter__(self):
        handler = functools.partial(_QuietHandler, directory=self._dir)
        self._server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
        port = self._server.server_address[1]
        self.base_url = f"http://127.0.0.1:{port}"
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *_exc):
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()


def _seed_studio_talos(talos_dir):
    rf = runfiles.Create()
    stamp_src = rf.Rlocation("_main/studio/bridge/webroot_stamp.py") if rf else None
    if not stamp_src or not os.path.isfile(stamp_src):
        stamp_src = os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
            "studio",
            "bridge",
            "webroot_stamp.py",
        )
    with open(stamp_src, encoding="utf-8") as fh:
        stamp_py = fh.read()
    _write_tree(
        talos_dir,
        {
            "studio/BUILD.bazel": "# fake talos studio package\n",
            "studio/bridge/webroot_stamp.py": stamp_py,
            "studio/agent/rpc.ts": "export const v = 1;\n",
            "studio/drive.html": "<html>drive</html>\n",
            "studio/index.html": "<html>studio</html>\n",
            "studio/package.json": "{}\n",
            "studio/pnpm-lock.yaml": "lockfileVersion: '9.0'\n",
            "studio/tsconfig.json": "{}\n",
            "studio/vite.config.mjs": "export default {};\n",
            "studio/src/app.ts": "export const app = 1;\n",
            "talOS/telemetry/telemetry.fbs": "table Frame {}\n",
        },
    )


def _seed_theia_web(web_dir):
    _write_tree(
        web_dir,
        {
            "index.html": "<html>theia</html>\n",
            "package.json": '{"name":"theia-web"}\n',
            "pnpm-lock.yaml": "lockfileVersion: '9.0'\n",
            "tsconfig.json": "{}\n",
            "vite.config.ts": "export default {};\n",
            "src/main.ts": "console.log('theia');\n",
        },
    )


class WebPrebuiltTest(unittest.TestCase):
    # REQ-OPS-56: Studio prebuilt web download verifies STUDIO_STAMP.txt,
    # populates the shared cache, serves subsequent calls offline, and skips
    # `bazel build //studio:web_dist`.
    def test_studio_prebuilt_fetch_cache_and_short_circuit(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos_dir = os.path.join(tmp, "talos")
            repo_dir = os.path.join(tmp, "robot")
            cache_dir = os.path.join(tmp, "cache")
            serve_dir = os.path.join(tmp, "serve")
            os.makedirs(serve_dir)
            _seed_studio_talos(talos_dir)
            _write_tree(
                repo_dir,
                {
                    "MODULE.bazel": (
                        'local_path_override(module_name="talos", path="../talos")\n'
                        'studio_web(name="studio_web", path="../talos/bazel-bin/studio/dist")\n'
                    ),
                },
            )
            stamp = web_prebuilt.compute_studio_stamp(talos_dir)
            self.assertIsNotNone(stamp)
            tarball = _make_tar_gz(
                {
                    "index.html": "<html>prebuilt studio</html>\n",
                    "drive.html": "<html>prebuilt drive</html>\n",
                    "assets/app.js": "console.log(1);\n",
                    "STUDIO_STAMP.txt": stamp + "\n",
                }
            )
            _write_tree(serve_dir, {f"studio-web-{stamp}.tar.gz": tarball})

            with _LocalHttpDir(serve_dir) as srv:
                env = {
                    web_prebuilt.ENV_PREBUILT_CACHE_DIR: cache_dir,
                    web_prebuilt.ENV_STUDIO_URL_BASE: srv.base_url,
                }
                with mock.patch.dict(os.environ, env, clear=False):
                    calls = []

                    def fake_run(cmd, **_kwargs):
                        calls.append(cmd)
                        raise AssertionError("should not invoke bazel build")

                    with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run):
                        robot_workspace._ensure_studio_web_built(
                            repo_dir, [talos_dir], no_studio=False
                        )
                    self.assertEqual(calls, [])
                    cached = web_prebuilt.studio_cache_dir(talos_dir)
                    self.assertIsNotNone(cached)
                    self.assertTrue(os.path.isfile(os.path.join(cached, "index.html")))
                    self.assertTrue(os.path.isfile(os.path.join(cached, "drive.html")))

            # Server is now stopped: second call succeeds 100% offline from cache.
            env_offline = {
                web_prebuilt.ENV_PREBUILT_CACHE_DIR: cache_dir,
                web_prebuilt.ENV_STUDIO_URL_BASE: "http://127.0.0.1:1",
            }
            with mock.patch.dict(os.environ, env_offline, clear=False):
                cached2 = web_prebuilt.fetch_studio_web(talos_dir)
                self.assertEqual(cached2, cached)

    # REQ-OPS-56: Fail closed on mismatched stamp, path traversal, or symlink
    # inside a downloaded tarball, and honor TALOS_NO_PREBUILT_WEB=1.
    def test_rejects_mismatched_stamp_and_unsafe_tar_members(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos_dir = os.path.join(tmp, "talos")
            cache_dir = os.path.join(tmp, "cache")
            serve_dir = os.path.join(tmp, "serve")
            os.makedirs(serve_dir)
            _seed_studio_talos(talos_dir)
            stamp = web_prebuilt.compute_studio_stamp(talos_dir)
            wrong_stamp = "0" * 64

            bad_cases = [
                (
                    "wrong stamp",
                    _make_tar_gz(
                        {
                            "index.html": "<html/>",
                            "drive.html": "<html/>",
                            "STUDIO_STAMP.txt": wrong_stamp + "\n",
                        }
                    ),
                ),
                (
                    "path traversal",
                    _make_tar_gz(
                        {
                            "../escape.txt": "nope",
                            "index.html": "<html/>",
                            "drive.html": "<html/>",
                            "STUDIO_STAMP.txt": stamp + "\n",
                        }
                    ),
                ),
                (
                    "symlink member",
                    _make_tar_gz(
                        {
                            "index.html": "<html/>",
                            "drive.html": "<html/>",
                            "STUDIO_STAMP.txt": stamp + "\n",
                        },
                        symlink=("evil", "/etc/passwd"),
                    ),
                ),
            ]
            with _LocalHttpDir(serve_dir) as srv:
                for label, payload in bad_cases:
                    with self.subTest(case=label):
                        _write_tree(serve_dir, {f"studio-web-{stamp}.tar.gz": payload})
                        env = {
                            web_prebuilt.ENV_PREBUILT_CACHE_DIR: cache_dir,
                            web_prebuilt.ENV_STUDIO_URL_BASE: srv.base_url,
                        }
                        with mock.patch.dict(os.environ, env, clear=False):
                            self.assertIsNone(web_prebuilt.fetch_studio_web(talos_dir))
                        self.assertIsNone(web_prebuilt.studio_cache_dir(talos_dir))

                # Valid archive ignored when TALOS_NO_PREBUILT_WEB=1.
                good = _make_tar_gz(
                    {
                        "index.html": "<html/>",
                        "drive.html": "<html/>",
                        "STUDIO_STAMP.txt": stamp + "\n",
                    }
                )
                _write_tree(serve_dir, {f"studio-web-{stamp}.tar.gz": good})
                env_off = {
                    web_prebuilt.ENV_PREBUILT_CACHE_DIR: cache_dir,
                    web_prebuilt.ENV_STUDIO_URL_BASE: srv.base_url,
                    web_prebuilt.ENV_NO_PREBUILT_WEB: "1",
                }
                with mock.patch.dict(os.environ, env_off, clear=False):
                    self.assertIsNone(web_prebuilt.fetch_studio_web(talos_dir))

    # REQ-OPS-56: Theia prebuilt web UI downloads, caches, stages into
    # `theia/web/dist`, and skips `pnpm` completely.
    def test_theia_prebuilt_fetch_stages_dist_without_pnpm(self):
        with tempfile.TemporaryDirectory() as tmp:
            web_dir = os.path.join(tmp, "theia", "web")
            cache_dir = os.path.join(tmp, "cache")
            serve_dir = os.path.join(tmp, "serve")
            os.makedirs(serve_dir)
            _seed_theia_web(web_dir)
            stamp = web_prebuilt.compute_theia_web_stamp(web_dir)
            self.assertIsNotNone(stamp)

            tarball = _make_tar_gz(
                {
                    "index.html": "<html>theia prebuilt</html>\n",
                    "assets/index.js": "console.log('ok');\n",
                    "THEIA_STAMP.txt": stamp + "\n",
                }
            )
            _write_tree(serve_dir, {f"theia-web-{stamp}.tar.gz": tarball})

            with _LocalHttpDir(serve_dir) as srv:
                env = {
                    web_prebuilt.ENV_PREBUILT_CACHE_DIR: cache_dir,
                    web_prebuilt.ENV_THEIA_URL_BASE: srv.base_url,
                }
                with mock.patch.dict(os.environ, env, clear=False):
                    with mock.patch.object(robot_ops.shutil, "which", return_value=None):
                        robot_ops._ensure_theia_web_built(web_dir)
                    self.assertTrue(
                        os.path.isfile(os.path.join(web_dir, "dist", "index.html"))
                    )
                    self.assertTrue(web_prebuilt.theia_dist_is_current(web_dir))

            # Editing a source file invalidates the stamped dist.
            _write_tree(web_dir, {"src/main.ts": "console.log('changed');\n"})
            self.assertFalse(web_prebuilt.theia_dist_is_current(web_dir))

    # REQ-OPS-56: Windows/macOS urllib SSL failures fall back cleanly to system curl.
    def test_download_falls_back_to_curl_on_urllib_error(self):
        payload = b"fake-tar-gz-bytes"
        fake_proc = mock.Mock(returncode=0, stdout=payload, stderr=b"")
        with (
            mock.patch.object(
                web_prebuilt.urllib.request,
                "urlopen",
                side_effect=web_prebuilt.urllib.error.URLError("SSL cert verify failed"),
            ),
            mock.patch.object(web_prebuilt.shutil, "which", return_value="/usr/bin/curl"),
            mock.patch.object(web_prebuilt.subprocess, "run", return_value=fake_proc) as run_mock,
        ):
            data, err = web_prebuilt._download_bytes("https://example.invalid/studio.tar.gz")
        self.assertEqual(data, payload)
        self.assertEqual(err, "")
        self.assertEqual(run_mock.call_args[0][0][0], "/usr/bin/curl")

    # REQ-DEV-12: Windows bazel resolution checks PATH, bazelisk, and C:\tools\bazel.exe.
    def test_resolve_bazel_exe_windows_fallbacks(self):
        with (
            mock.patch.object(robot_workspace.os, "name", "nt"),
            mock.patch.object(robot_workspace.shutil, "which", side_effect=[None, None]),
            mock.patch.object(robot_workspace.os.path, "isfile", return_value=True),
        ):
            self.assertEqual(
                robot_workspace.resolve_bazel_exe(),
                robot_workspace.WINDOWS_BAZEL_DEFAULT_EXE,
            )

        with (
            mock.patch.object(robot_workspace.os, "name", "nt"),
            mock.patch.object(robot_workspace.shutil, "which", side_effect=[None, None]),
            mock.patch.object(robot_workspace.os.path, "isfile", return_value=False),
        ):
            with self.assertRaisesRegex(RuntimeError, "bazel not found on PATH"):
                robot_workspace.resolve_bazel_exe()


if __name__ == "__main__":
    unittest.main()
