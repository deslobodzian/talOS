"""Unit tests for tools/check_links.py on in-memory files."""

import io
import os
import subprocess
import sys
import tempfile
import unittest

from tools import check_links

GUIDE = """# Guide

## 1. What a test is for
## Commit log (the project's reasoning record)
## `Target::get()` and `kAtDrain`
## Notes
## Notes
<a id="custom-anchor"></a>

```sh
[not a link](missing.md)
```
"""


def check(files):
    out = io.StringIO()
    broken = check_links.check(sorted(files), files.get, out)
    return broken, out.getvalue()


class CheckLinksTest(unittest.TestCase):
    def test_resolving_links_pass(self):
        # GitHub's anchor rules: punctuation dropped, spaces to hyphens,
        # code spans unwrapped, a repeated heading numbered.
        doc = ("[a](GUIDE.md#1-what-a-test-is-for) "
               "[b](GUIDE.md#commit-log-the-projects-reasoning-record) "
               "[c](GUIDE.md#targetget-and-katdrain) [d](GUIDE.md#notes-1) "
               "[e](GUIDE.md#custom-anchor) [f](talOS/) [g](#readme) "
               "[h](https://example.com/x.md#nowhere) `[i](missing.md)`\n"
               "[ref]: talOS/node/node.h\n# Readme\n")
        broken, out = check({"README.md": doc, "GUIDE.md": GUIDE,
                             "talOS/node/node.h": ""})
        self.assertEqual(broken, 0, out)

    def test_broken_link_or_anchor_fails_naming_it(self):
        for target in ("missing.md", "GUIDE.md#no-such-heading",
                       "GUIDE.md#notes-2", "#nowhere", "../outside.md",
                       "docs/"):
            with self.subTest(target):
                broken, out = check({"README.md": f"x\n[link]({target})\n",
                                     "GUIDE.md": GUIDE})
                self.assertEqual(broken, 1, out)
                self.assertIn(f"README.md:2: {target}:", out)

    # REQ-DEV-44: docs wrap at 79 columns, so a link's text often spans
    # two lines; the link is checked all the same, and named by the line
    # it starts on. Lines in another paragraph or a fence never join.
    def test_link_wrapped_across_lines_is_checked(self):
        for target in ("missing.md", "GUIDE.md#no-such-heading"):
            with self.subTest(target):
                broken, out = check({
                    "README.md": f"x\nsee [the\nguide]({target}) here\n",
                    "GUIDE.md": GUIDE})
                self.assertEqual(broken, 1, out)
                self.assertIn(f"README.md:2: {target}:", out)

        broken, out = check({
            "README.md": "[the\nguide](GUIDE.md#notes)\n",
            "GUIDE.md": GUIDE})
        self.assertEqual(broken, 0, out)

        for doc in ("[one\n\nparagraph](missing.md)\n",
                    "[fenced\n```\nx\n```\nlink](missing.md)\n"):
            with self.subTest(doc=doc):
                broken, out = check({"README.md": doc})
                self.assertEqual(broken, 0, out)

    def test_inline_triple_backticks_fenced_anchors_and_title_parens(self):
        # An inline triple-backtick code span at line start must not open an
        # unclosed fenced code block that hides every later link.
        doc = "```code```\n[broken](missing.md)\n"
        broken, out = check({"README.md": doc})
        self.assertEqual(broken, 1, out)
        self.assertIn("README.md:2: missing.md:", out)

        # A 3-backtick line inside a 4-backtick fence must not close it, and a
        # closing fence with trailing text must not close a 3-backtick fence.
        nested = (
            "````markdown\n"
            "```\n"
            "[inside-fence](missing1.md)\n"
            "````\n"
            "[after-fence](missing2.md)\n"
        )
        broken, out = check({"README.md": nested})
        self.assertEqual(broken, 1, out)
        self.assertIn("missing2.md", out)
        self.assertNotIn("missing1.md", out)

        # An HTML <a id="..."> inside a fenced code block is not a real anchor,
        # while a mixed-case real <a id="MixedCase"> outside code resolves.
        guide = (
            '```html\n<a id="fenced-only"></a>\n```\n'
            '<a id="MixedCase"></a>\n'
        )
        broken, out = check({
            "README.md": "[bad](GUIDE.md#fenced-only) [ok](GUIDE.md#MixedCase)\n",
            "GUIDE.md": guide,
        })
        self.assertEqual(broken, 1, out)
        self.assertIn("GUIDE.md#fenced-only", out)
        self.assertNotIn("MixedCase", out)

        # A broken link whose quoted title contains parentheses is still caught.
        broken, out = check({
            "README.md": '[x](missing.md "see (details)")\n',
        })
        self.assertEqual(broken, 1, out)
        self.assertIn("missing.md", out)

    def test_targets_and_root_flag_check_repo_outside_cwd(self):
        # Links into a wider target set (such as a tracked submodule) resolve
        # while only the outer repository's own markdown files are checked.
        files = {"README.md": "[guide](sub/GUIDE.md#notes)\n"}
        all_files = {**files, "sub/GUIDE.md": GUIDE,
                     "sub/BROKEN.md": "[bad](nowhere.md)\n"}
        out = io.StringIO()
        broken = check_links.check(
            sorted(files), all_files.__getitem__, out=out,
            targets=sorted(all_files))
        self.assertEqual(broken, 0, out.getvalue())

        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_links.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "repo")
            os.makedirs(repo)
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            with open(os.path.join(repo, "README.md"), "w") as f:
                f.write("# Root\n[ok](#root)\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run([sys.executable, script, "--root", repo],
                                  cwd=tmp, env=env, capture_output=True,
                                  text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            # Without --root, `bazel run @talos//tools:check_links` defaults
            # to BUILD_WORKSPACE_DIRECTORY; relative --root (`.` or a relative
            # subdir) resolves against BUILD_WORKING_DIRECTORY instead of cwd.
            other = os.path.join(tmp, "other")
            os.makedirs(other)
            proc = subprocess.run(
                [sys.executable, script], cwd=other,
                env={**env, "BUILD_WORKSPACE_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            for rel_root, work_dir in ((".", repo), ("repo", tmp)):
                with self.subTest(rel_root=rel_root):
                    proc = subprocess.run(
                        [sys.executable, script, "--root", rel_root],
                        cwd=other,
                        env={**env, "BUILD_WORKING_DIRECTORY": work_dir},
                        capture_output=True, text=True)
                    self.assertEqual(proc.returncode, 0,
                                     proc.stdout + proc.stderr)
            with open(os.path.join(repo, "README.md"), "w") as f:
                f.write("[bad](missing.md)\n")
            proc = subprocess.run([sys.executable, script, "--root", repo],
                                  cwd=tmp, env=env, capture_output=True,
                                  text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            proc = subprocess.run([sys.executable, script, "--root",
                                   os.path.join(tmp, "nope")],
                                  cwd=tmp, env=env, capture_output=True,
                                  text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)

    # REQ-DEV-44: plain-text and backtick doc citations across .cc/.py/.sh/BUILD
    # are checked against tracked files, resolving bare README.md locally.
    def test_plain_text_and_backtick_citations_in_source_and_build_files(self):
        broken_cases = (
            ("talOS/foo.cc", "// See docs/MISSING.md and `RULES.md`.\n",
             ("docs/MISSING.md", "RULES.md")),
            ("tools/bar.py", '# Check `scripts/README.md` or docs/GONE.md\n',
             ("scripts/README.md", "docs/GONE.md")),
            ("tools/run.sh", "# Reference: docs/INSTALL.md and `TODO.md`\n",
             ("docs/INSTALL.md", "TODO.md")),
            ("talOS/BUILD", "# Enforces docs/TESTING.md §7 and `AGENTS.md`\n",
             ("docs/TESTING.md", "AGENTS.md")),
        )
        for path, body, expected_refs in broken_cases:
            with self.subTest(path=path):
                broken, out = check({path: body})
                self.assertEqual(broken, len(expected_refs), out)
                for ref in expected_refs:
                    self.assertIn(f"{path}:1: {ref}:", out)

        # Valid plain-text/backtick citations pass when target files exist.
        valid_files = {
            "AGENTS.md": "# Agents\n",
            "TODO.md": "# Todo\n",
            "docs/BENCH.md": "# Bench\n",
            "talOS/foo.cc": "// See `AGENTS.md` and docs/BENCH.md.\n",
            "tools/bar.py": "# Tracked in TODO.md and `docs/BENCH.md`.\n",
            "tools/run.sh": "# Config rules in AGENTS.md\n",
            "talOS/BUILD": "# Per `AGENTS.md`\n",
        }
        broken, out = check(valid_files)
        self.assertEqual(broken, 0, out)

    def test_package_local_readme_and_markdown_code_handling(self):
        # Package-local and ancestor README.md resolve without root README.md.
        broken, out = check({
            "talOS/rtms/README.md": "# RTMS\n",
            "talOS/rtms/wake.h": "// See README.md.\n",
            "talOS/rtms/sub/detail.cc": "// See `README.md`.\n",
            "talOS/other/foo.py": "# See examples/robot_repo/README.md\n",
        })
        self.assertEqual(broken, 0, out)

        # Bare README.md without local, ancestor, or root README.md fails.
        broken, out = check({"talOS/rtms/wake.h": "// See README.md.\n"})
        self.assertEqual(broken, 1, out)
        self.assertIn("talOS/rtms/wake.h:1: README.md:", out)

        # Fenced code in markdown is ignored, inline backticks outside fences
        # are checked, and broken markdown link targets are reported once.
        broken, out = check({
            "README.md": (
                "# Root\n"
                "```\ndocs/FENCED_ONLY.md\n```\n"
                "See `docs/INLINE_BACKTICK.md`.\n"
                "[broken](docs/LINK_BROKEN.md)\n"
            ),
            "binary.dat": None,
        })
        self.assertEqual(broken, 2, out)
        self.assertNotIn("FENCED_ONLY.md", out)
        self.assertIn("README.md:5: docs/INLINE_BACKTICK.md:", out)
        self.assertIn("README.md:6: docs/LINK_BROKEN.md:", out)


if __name__ == "__main__":
    unittest.main()
