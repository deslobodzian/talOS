"""Unit tests for tools/check_todo_citations.py.

The IDs are built from parts so that this file cites nothing itself.
"""

import io
import os
import subprocess
import sys
import tempfile
import unittest

from tools import check_todo_citations as citations

# Held by the fixture's TODO.md, dead, and of a family no entry uses now.
HELD = "RT" + "-1"
DEAD = "RT" + "-7"
RETIRED = "LANE" + "-3"
TODO = (f"# Backlog\n\n- [ ] **{HELD} — Loops are slow.** Unlike "
        f"{DEAD}, which closed.\n")


def check(files):
    out = io.StringIO()
    found = citations.check(sorted(files), files.get, out)
    return found, out.getvalue()


class CheckTodoCitationsTest(unittest.TestCase):

    # REQ-DEV-50: a citation of an entry TODO.md does not hold fails, named
    # by file and line, wherever it stands: a comment, prose, a string.
    def test_a_dead_citation_fails_naming_file_and_line(self):
        for name, path, text in (
                ("comment", "talOS/rtms/rtms.h",
                 f"int x;\n// sums it; {DEAD}.\n"),
                ("doc", "docs/GUIDE.md", f"# Guide\nSee TODO.md {DEAD}.\n"),
                ("string", "tools/x.py", f'x = 1\nWHY = "{DEAD}"\n'),
                ("retired family", "docs/GUIDE.md", f"x\n({RETIRED})\n"),
                ("held only in another entry's text", "docs/GUIDE.md",
                 f"x\n{DEAD}\n"),
                ("ticked entry", "docs/GUIDE.md", f"x\n{DEAD}\n")):
            with self.subTest(name):
                todo = TODO
                if name == "ticked entry":
                    todo += f"- [x] **{DEAD} — Done.**\n"
                found, out = check({"TODO.md": todo, path: text})
                self.assertEqual(found, 1, out)
                cited = RETIRED if name == "retired family" else DEAD
                self.assertIn(f"{path}:2: cites {cited}, which TODO.md does "
                              f"not hold", out)

    # REQ-DEV-50: what is not a citation of a missing entry passes.
    def test_held_ids_and_non_citations_pass(self):
        for name, path, text in (
                ("held", "docs/GUIDE.md", f"See {HELD}.\n"),
                ("requirement ID", "docs/GUIDE.md", f"REQ-{DEAD} holds.\n"),
                ("lowercase", "docs/GUIDE.md", f"{DEAD.lower()}\n"),
                ("split by a line break", "docs/GUIDE.md", "RT-\n7\n"),
                ("longer word", "docs/GUIDE.md", f"{DEAD}a {DEAD}_x\n"),
                ("not a family", "docs/GUIDE.md", "UTF-8, SHA-256\n"),
                ("skipped file", "docs/BENCH_RESULTS.md", f"{DEAD}\n"),
                ("trace fixtures", "tools/trace_test.py", f"{DEAD}\n"),
                ("vendored", "third_party/x/README.md", f"{DEAD}\n"),
                ("binary or a link", "docs/x.bin", None)):
            with self.subTest(name):
                found, out = check({"TODO.md": TODO, path: text})
                self.assertEqual(found, 0, out)

    # REQ-DEV-50: an entry of a family FAMILIES lacks fails until it is
    # listed, so the family stays checked after its last entry closes.
    def test_an_unlisted_family_fails(self):
        entry = "ZZNEW" + "-1"
        found, out = check({"TODO.md": f"- [ ] **{entry} — New.**\n",
                            "docs/GUIDE.md": f"{entry}\n"})
        self.assertEqual(found, 1, out)
        self.assertIn(f"TODO.md:1: entry {entry}'s family is not in", out)

    # REQ-DEV-50: the baseline excuses exactly the ID and file it lists; a
    # line no citation matches fails, so it cannot go stale.
    def test_the_baseline_excuses_listed_citations_and_never_goes_stale(self):
        path = "talOS/rtms/rtms.h"
        line = f"{DEAD} {path}\n"
        for name, files, expected, needle in (
                ("listed", {path: f"{DEAD}\n"}, 0, "1 baseline line"),
                ("other file", {path: f"{DEAD}\n", "a.md": f"{DEAD}\n"}, 1,
                 "a.md:1: cites"),
                ("fixed", {path: "fixed\n"}, 1,
                 f"{citations.BASELINE}:2: {DEAD} {path}: no such citation"),
                ("path with spaces", {"docs/a b.md": f"{DEAD}\n",
                                      citations.BASELINE:
                                      f"# header\n{DEAD} docs/a b.md\n"},
                 0, "every cited")):
            with self.subTest(name):
                found, out = check({"TODO.md": TODO,
                                    citations.BASELINE: "# header\n" + line,
                                    **files})
                self.assertEqual(found, expected, out)
                self.assertIn(needle, out)
        for text in (f"{DEAD}\n", f"{line}{line}"):
            with self.subTest(baseline=text):
                with self.assertRaises(citations.CannotCheck):
                    check({"TODO.md": TODO, citations.BASELINE: text})

    # REQ-DEV-50: run from any directory of a work tree (a linked worktree
    # included), it reads git's tracked files: a staged rename, a path with
    # spaces; a link is not followed; outside git or without TODO.md it
    # cannot check and says so with exit 2.
    def test_the_script_checks_a_worktree_and_fails_closed(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_todo_citations.py")
        env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "repo")

            def git(*args, cwd=repo):
                subprocess.run(["git", *args], cwd=cwd, env=env, check=True,
                               capture_output=True)

            def put(path, text):
                path = os.path.join(repo, path)
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)

            def run(cwd):
                proc = subprocess.run([sys.executable, script], cwd=cwd,
                                      env=env, capture_output=True, text=True)
                return proc.returncode, proc.stdout + proc.stderr

            os.makedirs(repo)
            git("init", "-q", "--template=")
            put("TODO.md", TODO)
            put("docs/old name.md", f"x\n{DEAD}\n")
            with open(os.path.join(tmp, "outside.md"), "w") as f:
                f.write(f"{DEAD}\n")
            os.symlink("../../outside.md", os.path.join(repo, "docs/link.md"))
            with open(os.path.join(repo, "docs/blob.bin"), "wb") as f:
                f.write(b"\0" + DEAD.encode())
            git("add", ".")
            git("commit", "-qm", "base")
            git("mv", "docs/old name.md", "docs/new name.md")
            code, out = run(os.path.join(repo, "docs"))
            self.assertEqual(code, 1, out)
            self.assertIn(f"docs/new name.md:2: cites {DEAD}", out)
            self.assertIn("1 finding(s)", out)

            # A linked worktree is checked on its own files, not the main
            # work tree's.
            git("commit", "-qm", "rename")
            worktree = os.path.join(tmp, "linked")
            git("worktree", "add", "-q", worktree)
            put("docs/new name.md", "fixed\n")
            code, out = run(repo)
            self.assertEqual(code, 0, out)
            code, out = run(worktree)
            self.assertEqual(code, 1, out)
            self.assertIn(f"docs/new name.md:2: cites {DEAD}", out)

            git("rm", "-qf", "TODO.md")
            code, out = run(repo)
            self.assertEqual(code, 2, out)
            self.assertIn("no TODO.md", out)
            code, out = run(tmp)
            self.assertEqual(code, 2, out)
            self.assertIn("cannot check", out)


if __name__ == "__main__":
    unittest.main()
