"""Checks that shell scripts install terminating-signal traps before EXIT.

When a bash script installs its first EXIT trap, bash records the current
disposition of every terminating signal not yet trapped as that signal's
original disposition (sim.sh). On bash 5.2 to 5.3.11, if TERM or HUP is
trapped after EXIT, a just-forked child reached by a group signal before it
resets its traps runs the EXIT cleanup concurrently with the parent.
"""

import glob
import os
import re
import shlex
import unittest

from python.runfiles import runfiles

EXIT_SPECS = frozenset({"EXIT", "0"})
SIGNAL_SPECS = frozenset({
    "INT", "SIGINT", "2", "TERM", "SIGTERM", "15",
    "HUP", "SIGHUP", "1", "QUIT", "SIGQUIT", "3",
})
_HEREDOC_RE = re.compile(r"<<(-?)\s*(?:'([^']+)'|\"([^\"]+)\"|\\?([A-Za-z_]\w*))")
_CMD_SEPS = frozenset({"\n", ";", "&&", "||", "|", "&", ";;", ";&", ";;&"})


def _strip_heredocs(text):
    """Blanks heredoc bodies while preserving exact 1-based line numbers."""
    out, lines, i = [], text.splitlines(), 0
    while i < len(lines):
        line = lines[i]
        out.append(line)
        i += 1
        code = line.split("#", 1)[0]
        if "<<" in code and "<<<" not in code:
            for m in _HEREDOC_RE.finditer(code):
                strip_tabs, delim = bool(m.group(1)), m.group(2) or m.group(3) or m.group(4)
                while i < len(lines):
                    cand = lines[i].lstrip("\t") if strip_tabs else lines[i]
                    out.append("")
                    i += 1
                    if cand == delim:
                        break
    return "\n".join(out) + ("\n" if text.endswith("\n") else "")


def find_exit_before_signal_traps(text, filename="<string>"):
    """Return findings where a shell script installs an EXIT trap before a
    terminating-signal trap (INT/TERM/HUP/QUIT) in the same scope, puts EXIT
    before a signal in one `trap` call, or has unclosed quotes."""
    lexer = shlex.shlex(_strip_heredocs(text), posix=True, punctuation_chars=";&|()")
    lexer.whitespace, lexer.whitespace_split = " \t\r", False
    commands, cur = [], []
    try:
        while (tok := lexer.get_token()):
            if tok in _CMD_SEPS:
                if cur or tok in (";;", ";&", ";;&"):
                    commands.append((cur, tok))
                    cur = []
            else:
                cur.append((tok, lexer.lineno))
    except ValueError as exc:
        return [f"{filename}:{lexer.lineno}: {exc}"]
    if cur:
        commands.append((cur, None))

    findings, scopes = [], [["root", 0, None, [], []]]
    for cmd, term in commands:
        words, i = [w for w, _ in cmd], 0
        while i < len(cmd):
            val, ln = cmd[i]
            sc = scopes[-1]
            if val == "}":
                if sc[1] > 0:
                    sc[1] -= 1
                    if sc[0] == "func" and sc[1] == 0 and len(scopes) > 1:
                        scopes.pop()
            elif (((val == "function" and i + 1 < len(cmd)) or
                   words[i + 1:i + 3] == ["(", ")"]) and "{" in words[i:]):
                scopes.append(["func", 1, None, [], []])
                i = words.index("{", i)
            elif val == "{":
                sc[1] += 1
            elif val == "if":
                sc[3].append([sc[2], None])
            elif val in ("elif", "else") and sc[3]:
                sc[3][-1][1], sc[2] = sc[3][-1][1] or sc[2], sc[3][-1][0]
            elif val == "fi" and sc[3]:
                pre, union = sc[3].pop()
                sc[2] = pre or union or sc[2]
            elif val == "case":
                sc[4].append([sc[2], None])
                i = words.index("in", i) if "in" in words[i:] else len(cmd)
            elif val == "esac" and sc[4]:
                pre, union = sc[4].pop()
                sc[2] = pre or union or sc[2]
            elif sc[4] and ")" in words[i:] and not (
                    {"trap", "builtin", "command"} & set(words[i:words.index(")", i)])):
                i = words.index(")", i)
            elif val in ("(", ")", "then", "do", "in", "!", "while", "until", "builtin"):
                pass
            elif val == "command":
                j = i + 1
                while j < len(words) and words[j].startswith("-"):
                    if words[j] != "--" and any(c in words[j][1:] for c in "vV"):
                        j = len(cmd)
                        break
                    j += 1
                    if words[j - 1] == "--":
                        break
                i = j - 1
            elif val == "trap":
                j = i + 1
                while j < len(cmd) and cmd[j][0] not in ("}", "(", ")"):
                    j += 1
                args, idx, listing = words[i + 1:j], 0, False
                while idx < len(args) and args[idx].startswith("-") and args[idx] != "-":
                    if args[idx] == "--":
                        idx += 1
                        break
                    listing |= any(c in args[idx][1:] for c in "pl")
                    idx += 1
                if not listing and idx < len(args):
                    if args[idx] == "-" or len(args) - idx == 1:
                        if {s.upper() for s in args[idx:]} & EXIT_SPECS:
                            sc[2] = None
                    else:
                        for sig in (s.upper() for s in args[idx + 1:]):
                            if sig in EXIT_SPECS:
                                sc[2] = ln
                            elif sig in SIGNAL_SPECS and sc[2] is not None:
                                findings.append(
                                    f"{filename}:{ln}: traps {sig} after EXIT "
                                    f"was trapped at line {sc[2]}")
                i = j - 1
            else:
                i = words.index("}", i) - 1 if "}" in words[i:] else len(cmd)
            i += 1
        if term in (";;", ";&", ";;&") and scopes[-1][4]:
            scopes[-1][4][-1][1] = scopes[-1][4][-1][1] or scopes[-1][2]
            scopes[-1][2] = scopes[-1][4][-1][0]
    return findings


class ShellTrapOrderTest(unittest.TestCase):
    def test_analyzer_catches_exit_before_signal_and_accepts_signal_first(self):
        good_cases = (
            ("good.sh", "trap 'exit 130' INT\ntrap 'exit 143' TERM\n"
                        "trap 'exit 129' HUP\ntrap cleanup EXIT\n"),
            ("teardown.sh", "teardown() {\n  trap - EXIT\n  trap '' INT TERM\n}\n"
                            "trap 'exit 130' INT\ntrap teardown EXIT\n"),
            ("branches.sh", "if cond; then\n  trap 'exit 143' TERM\n"
                            "  trap cleanup EXIT\nelse\n  trap 'exit 143' TERM\n"
                            "  trap cleanup EXIT\nfi\n"),
        )
        for name, script in good_cases:
            self.assertEqual(find_exit_before_signal_traps(script, name), [], name)
        bad_cases = (
            ("across_lines", "trap cleanup EXIT\ntrap 'exit 143' TERM\n", "TERM"),
            ("semicolon", "trap cleanup EXIT; trap 'exit 143' TERM\n", "TERM"),
            ("single_call", "trap cleanup 0 SIGTERM\n", "SIGTERM"),
            ("after_if_fi", "trap cleanup EXIT\nif true; then :; fi\ntrap 'exit 143' TERM\n", "TERM"),
            ("inside_else_after_outer_exit",
             "trap cleanup EXIT\nif true; then :; else trap 'exit 143' TERM; fi\n", "TERM"),
            ("after_helper_func",
             "trap cleanup EXIT\nhelper() {\n  echo hi\n}\ntrap 'exit 143' TERM\n", "TERM"),
            ("after_nested_brace_block_in_func",
             "setup() {\n  trap cleanup EXIT\n  {\n    echo hi\n  }\n  trap 'exit 143' TERM\n}\n",
             "TERM"),
            ("multiline_trap", "trap '\n  cleanup\n' EXIT\ntrap 'exit 143' TERM\n", "TERM"),
            ("builtin_trap", "trap cleanup EXIT\nbuiltin trap 'exit 143' TERM\n", "TERM"),
            ("command_trap", "trap cleanup EXIT\ncommand trap 'exit 143' TERM\n", "TERM"),
            ("inside_case_arm",
             "trap cleanup EXIT\ncase x in\n  a|x) trap 'exit 143' TERM ;;\nesac\n", "TERM"),
            ("inside_subshell", "(trap cleanup EXIT; trap 'exit 143' TERM)\n", "TERM"),
            ("unclosed_quote_fails_closed",
             "trap 'cleanup EXIT\ntrap 'exit 143' TERM\n", "No closing quotation"),
        )
        for label, script, needle in bad_cases:
            with self.subTest(case=label):
                found = find_exit_before_signal_traps(script, f"{label}.sh")
                self.assertTrue(found, f"{label} was not caught")
                self.assertIn(needle, "\n".join(found))

    def test_all_tool_scripts_and_sim_sh_trap_signals_before_exit(self):
        r = runfiles.Create()
        sim_sh = r.Rlocation("_main/sim.sh")
        self.assertTrue(sim_sh and os.path.isfile(sim_sh), sim_sh)
        tools_dir = os.path.dirname(r.Rlocation("_main/tools/prepush.sh"))
        scripts = [sim_sh] + sorted(glob.glob(os.path.join(tools_dir, "*.sh")))
        self.assertGreaterEqual(len(scripts), 10, scripts)
        findings = []
        for path in scripts:
            rel = "sim.sh" if path == sim_sh else f"tools/{os.path.basename(path)}"
            with open(path, encoding="utf-8") as f:
                findings.extend(find_exit_before_signal_traps(f.read(), rel))
        self.assertEqual(findings, [], "\n".join(findings))


if __name__ == "__main__":
    unittest.main()
