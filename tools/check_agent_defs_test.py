"""Unit tests for tools/check_agent_defs.py."""

import os
import subprocess
import sys
import tempfile
import unittest

try:
    from tools import check_agent_defs as agent_defs
except ModuleNotFoundError:
    import check_agent_defs as agent_defs


def make_agent(name, description, extra_fm, body):
    fm_lines = ["---", f"name: {name}", f"description: {description}"]
    fm_lines.extend(extra_fm)
    fm_lines.append("---")
    return "\n".join(fm_lines) + "\n\n" + body


class CheckAgentDefsTest(unittest.TestCase):
    def test_matching_pair_with_tool_specific_frontmatter_passes(self):
        body = "You implement one slice.\n\nStay inside the file set.\n"
        files = {
            ".agents/agents/task.md": make_agent(
                "task",
                "One implementation slice.",
                ["model: pro", "subagent: true"],
                body,
            ),
            ".claude/agents/task.md": make_agent(
                "task",
                '"One implementation slice."',
                ["model: opus", "effort: medium", "disallowedTools: Agent", "color: blue"],
                "\n" + body + "\n\n",
            ),
            ".agents/rules/rules.md": "# Unrelated rule\n",
            "README.md": "# Readme\n",
        }
        problems = agent_defs.check(sorted(files), files.get)
        self.assertEqual(problems, [], problems)

    def test_empty_directories_pass(self):
        self.assertEqual(agent_defs.check([], {}.get), [])
        files = {
            "README.md": "# Repo\n",
            ".agents/rules/development.md": "# Dev\n",
        }
        self.assertEqual(agent_defs.check(sorted(files), files.get), [])

    def test_missing_sibling_fails(self):
        doc = make_agent("solo", "Solo role.", ["model: pro"], "Body.\n")
        for present, missing in (
            (".agents/agents/solo.md", ".claude/agents/solo.md"),
            (".claude/agents/solo.md", ".agents/agents/solo.md"),
        ):
            with self.subTest(present=present):
                files = {present: doc}
                problems = agent_defs.check(sorted(files), files.get)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn(present, problems[0])
                self.assertIn(missing, problems[0])

    def test_body_drift_fails(self):
        files = {
            ".agents/agents/reviewer.md": make_agent(
                "reviewer", "Review changes.", ["model: pro"], "Check rules.\n"
            ),
            ".claude/agents/reviewer.md": make_agent(
                "reviewer", "Review changes.", ["model: opus"], "Check rules and lints.\n"
            ),
        }
        problems = agent_defs.check(sorted(files), files.get)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("reviewer.md", problems[0])
        self.assertIn("body", problems[0].lower())

    def test_name_and_description_drift_fail(self):
        base_a = make_agent("scout", "Map code.", ["model: flash"], "Body.\n")
        cases = (
            (
                "description drift",
                make_agent("scout", "Map code quickly.", ["model: sonnet"], "Body.\n"),
                "description",
            ),
            (
                "name drift",
                make_agent("mapper", "Map code.", ["model: sonnet"], "Body.\n"),
                "name",
            ),
        )
        for label, claude_doc, needle in cases:
            with self.subTest(label=label):
                files = {
                    ".agents/agents/scout.md": base_a,
                    ".claude/agents/scout.md": claude_doc,
                }
                problems = agent_defs.check(sorted(files), files.get)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("scout.md", problems[0])
                self.assertIn(needle, problems[0])

    def test_missing_or_malformed_frontmatter_or_fields_fail_closed(self):
        valid = make_agent("task", "Do work.", ["model: pro"], "Body.\n")
        bad_cases = (
            ("missing frontmatter", "Just markdown without frontmatter.\n", "frontmatter"),
            ("unterminated frontmatter", "---\nname: task\ndescription: Do work.\nBody.\n", "frontmatter"),
            ("malformed line", "---\nname: task\nnot_key_value\ndescription: Do work.\n---\nBody.\n", "frontmatter"),
            ("duplicate key", "---\nname: task\nname: task2\ndescription: Do work.\n---\nBody.\n", "frontmatter"),
            ("missing name", "---\ndescription: Do work.\n---\nBody.\n", "name"),
            ("empty name", "---\nname:\ndescription: Do work.\n---\nBody.\n", "name"),
            ("missing description", "---\nname: task\n---\nBody.\n", "description"),
            ("empty description", "---\nname: task\ndescription:   \n---\nBody.\n", "description"),
            ("unreadable", None, "read"),
        )
        for label, bad_text, needle in bad_cases:
            with self.subTest(label=label):
                files = {
                    ".agents/agents/task.md": bad_text,
                    ".claude/agents/task.md": valid,
                }
                problems = agent_defs.check(sorted(files), files.get)
                self.assertGreaterEqual(len(problems), 1, problems)
                self.assertIn(".agents/agents/task.md", problems[0])
                self.assertIn(needle, problems[0].lower())

    def test_cli_git_ls_files_empty_matching_drifted_and_outside_git(self):
        script = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "check_agent_defs.py",
        )
        env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        env.update(
            GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com",
        )
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "repo")
            os.makedirs(repo)

            def run(cwd=repo):
                proc = subprocess.run(
                    [sys.executable, script],
                    cwd=cwd,
                    env=env,
                    capture_output=True,
                    text=True,
                )
                return proc.returncode, proc.stdout + proc.stderr

            # Outside git fails closed with exit 2.
            code, out = run(cwd=tmp)
            self.assertEqual(code, 2, out)

            subprocess.run(["git", "init", "-q", "--template="], cwd=repo, env=env, check=True)
            with open(os.path.join(repo, "README.md"), "w", encoding="utf-8") as f:
                f.write("# Minimal repo\n")
            subprocess.run(["git", "add", "README.md"], cwd=repo, env=env, check=True)
            subprocess.run(["git", "commit", "-qm", "empty"], cwd=repo, env=env, check=True)

            # Empty directories pass cleanly (Condition C).
            code, out = run()
            self.assertEqual(code, 0, out)
            self.assertIn("agent-defs: 0 role(s) checked", out)

            # Matching pair passes.
            os.makedirs(os.path.join(repo, ".agents/agents"), exist_ok=True)
            os.makedirs(os.path.join(repo, ".claude/agents"), exist_ok=True)
            with open(os.path.join(repo, ".agents/agents/scout.md"), "w", encoding="utf-8") as f:
                f.write(make_agent("scout", "Map code.", ["model: flash"], "Instructions.\n"))
            with open(os.path.join(repo, ".claude/agents/scout.md"), "w", encoding="utf-8") as f:
                f.write(make_agent("scout", "Map code.", ["model: sonnet"], "Instructions.\n"))
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)

            code, out = run()
            self.assertEqual(code, 0, out)
            self.assertIn("agent-defs: 1 role(s) checked", out)

            # Drifted body fails with exit 1.
            with open(os.path.join(repo, ".claude/agents/scout.md"), "w", encoding="utf-8") as f:
                f.write(make_agent("scout", "Map code.", ["model: sonnet"], "Drifted.\n"))
            code, out = run()
            self.assertEqual(code, 1, out)
            self.assertIn("scout.md", out)


if __name__ == "__main__":
    unittest.main()
