"""Unit tests for tools/deploy_vision_sign.py and deploy.sh macOS vision signing (REQ-OPS-56)."""

import ast
import hashlib
import os
import plistlib
import shlex
import shutil
import stat
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import deploy_vision_sign
from tools.test_support import FakeBinDir, run_cli


def _locate_tool(name: str) -> str:
    rf = runfiles.Create()
    for candidate in (f"_main/tools/{name}", f"talos/tools/{name}"):
        resolved = rf.Rlocation(candidate)
        if resolved and os.path.isfile(resolved):
            return resolved
    raise FileNotFoundError(name)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


class DeployVisionSignTest(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="deploy_vision_sign_test_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.deploy_sh = _locate_tool("deploy.sh")
        self.sign_py = _locate_tool("deploy_vision_sign.py")

    def _make_bundle(
        self,
        *,
        with_theia: bool = True,
        with_rtms_udp: bool = False,
        theia_bytes: bytes = b"#!/bin/sh\nexit 0\n",
    ):
        bundle = tempfile.mkdtemp(prefix="bundle_src_", dir=self.tmp)
        os.makedirs(os.path.join(bundle, "bin"), exist_ok=True)
        run_sh = os.path.join(bundle, "run.sh")
        with open(run_sh, "w", encoding="utf-8") as fh:
            fh.write('#!/bin/sh\nexec "./launcher" "$@"\n')
        os.chmod(run_sh, 0o755)

        launcher_bin = os.path.join(bundle, "launcher")
        with open(launcher_bin, "wb") as fh:
            fh.write(b"#!/bin/sh\nexit 0\n")
        os.chmod(launcher_bin, 0o555)

        other_bin = os.path.join(bundle, "bin", "other")
        other_bytes = b"#!/bin/sh\nexit 0\n"
        with open(other_bin, "wb") as fh:
            fh.write(other_bytes)
        os.chmod(other_bin, 0o555)

        manifest_lines = [
            "bundle_version = 1",
            'config_path = "config/robot.toml"',
            f'config_sha256 = "{"a" * 64}"',
            "",
            "[[nodes]]",
            'name = "other"',
            'binary = "bin/other"',
            f'binary_sha256 = "{_sha256_bytes(other_bytes)}"',
            'language = "cpp"',
        ]
        if with_theia:
            theia_path = os.path.join(bundle, "bin", "theia")
            with open(theia_path, "wb") as fh:
                fh.write(theia_bytes)
            os.chmod(theia_path, 0o555)
            manifest_lines += [
                "",
                "[[nodes]]",
                'name = "theia"',
                'binary = "bin/theia"',
                f'binary_sha256 = "{_sha256_bytes(theia_bytes)}"',
                'language = "cpp"',
            ]
        if with_rtms_udp:
            rtms_path = os.path.join(bundle, "bin", "rtms_udp")
            rtms_bytes = b"#!/bin/sh\n# rtms_udp\nexit 0\n"
            with open(rtms_path, "wb") as fh:
                fh.write(rtms_bytes)
            os.chmod(rtms_path, 0o555)
            manifest_lines += [
                "",
                "[[nodes]]",
                'name = "rtms_udp"',
                'binary = "bin/rtms_udp"',
                f'binary_sha256 = "{_sha256_bytes(rtms_bytes)}"',
                'language = "cpp"',
            ]
        with open(os.path.join(bundle, "bundle_manifest.toml"), "w", encoding="utf-8") as fh:
            fh.write("\n".join(manifest_lines) + "\n")
        return bundle, _sha256_bytes(other_bytes)

    def _make_keychain(self, home: str, *, password: str = "") -> str:
        kc_dir = os.path.join(home, "Library", "Keychains")
        os.makedirs(kc_dir, exist_ok=True)
        kc_path = os.path.join(kc_dir, "frc-vision-signing.keychain-db")
        with open(kc_path, "wb") as fh:
            fh.write(b"fake-keychain")
        if password:
            pw_dir = os.path.join(home, ".config", "frc-vision")
            os.makedirs(pw_dir, exist_ok=True)
            pw_path = os.path.join(pw_dir, "signing-keychain.pass")
            with open(pw_path, "w", encoding="utf-8") as fh:
                fh.write(password + "\n")
        return kc_path

    # REQ-OPS-56
    def test_strict_python_3_9_syntax(self):
        with open(self.sign_py, encoding="utf-8") as fh:
            ast.parse(fh.read(), filename=self.sign_py, feature_version=(3, 9))

    # REQ-OPS-56
    def test_non_darwin_and_no_theia_and_missing_keychain_are_safe_noops(self):
        bundle, _ = self._make_bundle(with_theia=True)
        self.assertEqual(deploy_vision_sign.sign_vision_binary(bundle, platform_name="linux"), 0)

        bundle_no_theia, _ = self._make_bundle(with_theia=False)
        self.assertEqual(
            deploy_vision_sign.sign_vision_binary(bundle_no_theia, platform_name="darwin"), 0
        )

        empty_home = os.path.join(self.tmp, "empty_home")
        os.makedirs(empty_home)
        with mock.patch.dict(os.environ, {"TALOS_HOME_OVERRIDE": empty_home}, clear=False):
            os.environ.pop("TALOS_VISION_KEYCHAIN", None)
            self.assertEqual(
                deploy_vision_sign.sign_vision_binary(bundle, platform_name="darwin"), 0
            )

    # REQ-OPS-56
    def test_signs_theia_with_camera_entitlement_and_updates_manifest_sha256(self):
        bundle, other_sha = self._make_bundle(with_theia=True, with_rtms_udp=True)
        # Bazel stages bin/ read-only (0555); codesign writes sibling .cstemp files there.
        os.chmod(os.path.join(bundle, "bin"), 0o555)
        home = os.path.join(self.tmp, "mac_home")
        secret_pw = "deadbeef01234567"
        kc_path = self._make_keychain(home, password=secret_pw)
        log_path = os.path.join(self.tmp, "cmds.log")
        stdin_capture = os.path.join(self.tmp, "security_stdin.log")
        ent_capture = os.path.join(self.tmp, "captured_entitlements.plist")
        sha1 = "A" * 40

        with FakeBinDir() as fb:
            fb.add(
                "security",
                f"""printf 'security %s\\n' "$*" >> {shlex.quote(log_path)}
if [ "$1" = "-i" ]; then
  cat > {shlex.quote(stdin_capture)}
  exit 0
fi
if [ "$1" = "find-identity" ]; then
  printf '  1) {sha1} "FRC Vision Local Signer"\\n     1 valid identities found\\n'
  exit 0
fi
exit 1
""",
            )
            fb.add(
                "codesign",
                f"""printf 'codesign %s\\n' "$*" >> {shlex.quote(log_path)}
ent=""
target=""
while [ $# -gt 0 ]; do
  case "$1" in
    --entitlements) ent="$2"; shift 2 ;;
    *) target="$1"; shift ;;
  esac
done
if [ -n "$ent" ]; then
  cp "$ent" {shlex.quote(ent_capture)}
fi
if [ -d "$target" ]; then
  exec_bin="$target/Contents/MacOS/launcher"
  cp "$exec_bin" "$exec_bin.cstemp"
  printf '# signed-by-test\\n' >> "$exec_bin.cstemp"
  mv -f "$exec_bin.cstemp" "$exec_bin"
else
  cp "$target" "$target.cstemp"
  printf '# signed-by-test\\n' >> "$target.cstemp"
  mv -f "$target.cstemp" "$target"
fi
exit 0
""",
            )
            env = fb.env()
            env["TALOS_HOME_OVERRIDE"] = home
            env.pop("TALOS_VISION_KEYCHAIN", None)
            env.pop("TALOS_VISION_KEYCHAIN_PASSWORD", None)
            env.pop("TALOS_VISION_KEYCHAIN_PASS_FILE", None)
            env.pop("TALOS_VISION_SIGN_IDENTITY", None)
            with mock.patch.dict(os.environ, env, clear=True):
                rc = deploy_vision_sign.sign_vision_binary(bundle, platform_name="darwin")

        self.assertEqual(rc, 0)
        with open(log_path, encoding="utf-8") as fh:
            cmds = fh.read()
        with open(stdin_capture, encoding="utf-8") as fh:
            sec_stdin = fh.read()
        self.assertIn("security -i", cmds)
        self.assertNotIn(secret_pw, cmds)
        self.assertEqual(sec_stdin, f'unlock-keychain -p "{secret_pw}" "{kc_path}"\n')
        self.assertIn(f"security find-identity -v -p codesigning {kc_path}", cmds)
        self.assertIn("--options runtime", cmds)
        self.assertIn("--identifier com.frc.vision.server", cmds)
        self.assertIn(f"--sign {sha1}", cmds)
        self.assertIn(f"--keychain {kc_path}", cmds)
        self.assertIn("--timestamp=none", cmds)

        with open(ent_capture, "rb") as fh:
            ent = plistlib.load(fh)
        self.assertEqual(ent, {"com.apple.security.device.camera": True})

        with open(os.path.join(bundle, "bin", "theia"), "rb") as fh:
            signed_sha = _sha256_bytes(fh.read())
        with open(os.path.join(bundle, "bin", "rtms_udp"), "rb") as fh:
            rtms_data = fh.read()
            self.assertIn(b"# signed-by-test", rtms_data)
            rtms_signed_sha = _sha256_bytes(rtms_data)
        with open(os.path.join(bundle, "bundle_manifest.toml"), encoding="utf-8") as fh:
            manifest_text = fh.read()
        self.assertIn(f'binary_sha256 = "{signed_sha}"', manifest_text)
        self.assertIn(f'binary_sha256 = "{rtms_signed_sha}"', manifest_text)
        self.assertIn(f'binary_sha256 = "{other_sha}"', manifest_text)
        # macOS TCC requires a `.app` Info.plist to track the responsible
        # process by bundle ID (type 0) instead of per-deploy absolute path.
        app_exec = os.path.join(bundle, "TalosVision.app", "Contents", "MacOS", "launcher")
        with open(app_exec, "rb") as fh:
            self.assertIn(b"# signed-by-test", fh.read())
        with open(os.path.join(bundle, "TalosVision.app", "Contents", "Info.plist"), "rb") as fh:
            info_pl = plistlib.load(fh)
        self.assertEqual(info_pl["CFBundleIdentifier"], "com.frc.vision.server")
        self.assertIn("NSCameraUsageDescription", info_pl)
        self.assertIn("NSLocalNetworkUsageDescription", info_pl)
        with open(os.path.join(bundle, "run.sh"), encoding="utf-8") as fh:
            self.assertIn('exec "./TalosVision.app/Contents/MacOS/launcher"', fh.read())
        self.assertTrue(os.path.islink(os.path.join(bundle, "launcher")))

    # REQ-OPS-56
    def test_deploy_sh_install_signs_theia_before_graph_check_and_seal(self):
        bundle, _ = self._make_bundle(with_theia=True)
        # Stub run.sh verifies manifest's binary_sha256 matches bin/theia at check_graph time.
        with open(os.path.join(bundle, "run.sh"), "w", encoding="utf-8") as fh:
            fh.write(
                "#!/usr/bin/env bash\n"
                "set -euo pipefail\n"
                'DIR="$(cd "$(dirname "$0")" && pwd -P)"\n'
                'python3 -c \'import hashlib, json, sys\n'
                'd = sys.argv[1]\n'
                'h = hashlib.sha256(open(d + "/bin/theia", "rb").read()).hexdigest()\n'
                'm = open(d + "/bundle_manifest.toml").read()\n'
                'assert f"binary_sha256 = {json.dumps(h)}" in m, (h, m)\n'
                '\' "$DIR"\n'
            )
        os.chmod(os.path.join(bundle, "run.sh"), 0o755)

        prefix = os.path.join(self.tmp, "prefix")
        home = os.path.join(self.tmp, "install_home")
        self._make_keychain(home)
        sha1 = "B" * 40

        with FakeBinDir() as fb:
            fb.add("uname", "echo Darwin\n")
            fb.add(
                "security",
                f"""if [ "$1" = "-i" ]; then cat >/dev/null; exit 0; fi
if [ "$1" = "find-identity" ]; then
  printf '  1) {sha1} "com.frc.vision.server"\\n'
  exit 0
fi
exit 1
""",
            )
            fb.add(
                "codesign",
                """target=""
for a in "$@"; do target="$a"; done
if [ -d "$target" ]; then
  printf '# signed-during-install\\n' >> "$target/Contents/MacOS/launcher"
else
  printf '# signed-during-install\\n' >> "$target"
fi
exit 0
""",
            )
            env = fb.env()
            env["HOME"] = home
            env["TALOS_HOME_OVERRIDE"] = home
            p = run_cli(
                ["bash", self.deploy_sh, "install", bundle, "--prefix", prefix, "--no-warm-up"],
                env=env,
            )
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("signed bin/theia as com.frc.vision.server", p.stdout)
        cur = os.path.realpath(os.path.join(prefix, "current"))
        with open(os.path.join(cur, "bin", "theia"), "rb") as fh:
            self.assertIn(b"signed-during-install", fh.read())
        # Bundle is sealed read-only after signing + check_graph.
        self.assertEqual(os.stat(os.path.join(cur, "bin", "theia")).st_mode & stat.S_IWUSR, 0)

    # REQ-OPS-56
    def test_fails_closed_on_symlink_or_unlock_error(self):
        bundle, _ = self._make_bundle(with_theia=False)
        os.symlink("/bin/sh", os.path.join(bundle, "bin", "theia"))
        self.assertEqual(
            deploy_vision_sign.sign_vision_binary(bundle, platform_name="darwin"), 1
        )

        bundle2, _ = self._make_bundle(with_theia=True)
        home = os.path.join(self.tmp, "fail_home")
        self._make_keychain(home)
        with FakeBinDir() as fb:
            fb.add("security", "echo 'wrong password' >&2; exit 51\n")
            env = fb.env()
            env["TALOS_HOME_OVERRIDE"] = home
            with mock.patch.dict(os.environ, env, clear=True):
                self.assertEqual(
                    deploy_vision_sign.sign_vision_binary(bundle2, platform_name="darwin"), 1
                )

        # Symlink passphrase file must fail closed.
        home_sym = os.path.join(self.tmp, "sym_pw_home")
        self._make_keychain(home_sym)
        pw_dir = os.path.join(home_sym, ".config", "frc-vision")
        os.makedirs(pw_dir, exist_ok=True)
        os.symlink("/etc/hosts", os.path.join(pw_dir, "signing-keychain.pass"))
        with mock.patch.dict(os.environ, {"TALOS_HOME_OVERRIDE": home_sym}, clear=False):
            os.environ.pop("TALOS_VISION_KEYCHAIN", None)
            os.environ.pop("TALOS_VISION_KEYCHAIN_PASSWORD", None)
            os.environ.pop("TALOS_VISION_KEYCHAIN_PASS_FILE", None)
            self.assertEqual(
                deploy_vision_sign.sign_vision_binary(bundle2, platform_name="darwin"), 1
            )


if __name__ == "__main__":
    unittest.main()
