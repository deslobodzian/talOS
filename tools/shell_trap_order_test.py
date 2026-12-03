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
    "INT", "SIGINT", "2",
    "TERM", "SIGTERM", "15",
    "HUP", "SIGHUP", "1",
    "QUIT", "SIGQUIT", "3",
})
FUNC_START_RE = re.compile(
    r"^\s*(?:function\s+)?[A-Za-z_][A-Za-z0-9_]*\s*\(\s*\)\s*\{\s*$"
)


def _normalize_sig(token):
    return token.upper()


def _split_line_commands(line):
    """Split a shell line into command token lists on unquoted `;`, `&&`, `||`."""
    stripped = line.lstrip()
    if not stripped or stripped.startswith("#"):
        return []
    lexer = shlex.shlex(stripped, posix=True, punctuation_chars=";&|")
    lexer.whitespace_split = True
    try:
        tokens = list(lexer)
    except ValueError:
        return []
    commands = []
    current = []
    for tok in tokens:
        if tok in (";", "&&", "||"):
            if current:
                commands.append(current)
                current = []
        else:
            current.append(tok)
    if current:
        commands.append(current)
    return commands


def find_exit_before_signal_traps(text, filename="<string>"):
    """Return findings where a shell script installs an EXIT trap before a
    terminating-signal trap (INT/TERM/HUP/QUIT) in the same scope, or puts
    EXIT before a terminating signal in one `trap` call."""
    findings = []
    exit_line = None
    in_function = False
    for lineno, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if FUNC_START_RE.match(line):
            in_function = True
            exit_line = None
            continue
        if in_function and stripped == "}":
            in_function = False
            exit_line = None
            continue

        for cmd in _split_line_commands(line):
            # Strip leading shell keywords (`then`, `else`, `do`, `{`).
            while cmd and cmd[0] in ("then", "do", "{"):
                cmd = cmd[1:]
            if not cmd:
                continue
            if cmd[0] in ("else", "elif", "fi"):
                exit_line = None
                cmd = cmd[1:]
                if not cmd:
                    continue
            if cmd[0] != "trap":
                continue

            args = cmd[1:]
            if not args:
                continue
            # Skip option flags (`-p`, `-l`, `--`).
            idx = 0
            listing = False
            while idx < len(args) and args[idx].startswith("-") and args[idx] != "-":
                if args[idx] == "--":
                    idx += 1
                    break
                if any(flag in args[idx][1:] for flag in ("p", "l")):
                    listing = True
                idx += 1
            if listing or idx >= len(args):
                continue

            # `trap - SIG...` or `trap SIG...` resets traps rather than installing.
            if args[idx] == "-":
                cleared = {_normalize_sig(s) for s in args[idx + 1:]}
                if cleared & EXIT_SPECS:
                    exit_line = None
                continue
            if len(args) - idx == 1:
                if _normalize_sig(args[idx]) in EXIT_SPECS:
                    exit_line = None
                continue

            sigs = [_normalize_sig(s) for s in args[idx + 1:]]
            # Evaluate signal list left-to-right, matching bash's trap builtin.
            for sig in sigs:
                if sig in EXIT_SPECS:
                    exit_line = lineno
                elif sig in SIGNAL_SPECS and exit_line is not None:
                    findings.append(
                        f"{filename}:{lineno}: traps {sig} after EXIT was trapped "
                        f"at line {exit_line}"
                    )
    return findings


class ShellTrapOrderTest(unittest.TestCase):
    def test_analyzer_catches_exit_before_signal_and_accepts_signal_first(self):
        self.assertEqual(
            find_exit_before_signal_traps(
                "trap 'exit 130' INT\n"
                "trap 'exit 143' TERM\n"
                "trap 'exit 129' HUP\n"
                "trap cleanup EXIT\n",
                "good.sh",
            ),
            [],
        )
        # Clearing EXIT before ignoring signals (as sim.sh teardown does) is ok.
        self.assertEqual(
            find_exit_before_signal_traps(
                "teardown() {\n"
                "  trap - EXIT\n"
                "  trap '' INT TERM\n"
                "}\n"
                "trap 'exit 130' INT\n"
                "trap teardown EXIT\n",
                "teardown.sh",
            ),
            [],
        )
        # EXIT before TERM across lines fails.
        bad = find_exit_before_signal_traps(
            "trap cleanup EXIT\n"
            "trap 'exit 143' TERM\n",
            "bad.sh",
        )
        self.assertEqual(len(bad), 1, bad)
        self.assertIn("bad.sh:2: traps TERM after EXIT was trapped at line 1",
                      bad[0])
        # Single-line semicolon-separated traps also fail.
        bad_semi = find_exit_before_signal_traps(
            "trap cleanup EXIT; trap 'exit 143' TERM\n", "semi.sh"
        )
        self.assertEqual(len(bad_semi), 1, bad_semi)
        self.assertIn("semi.sh:1: traps TERM after EXIT was trapped at line 1",
                      bad_semi[0])
        # Single-line `trap cleanup EXIT TERM` also sets EXIT first and fails.
        bad_single = find_exit_before_signal_traps(
            "trap cleanup 0 SIGTERM\n", "single.sh"
        )
        self.assertEqual(len(bad_single), 1, bad_single)
        self.assertIn("traps SIGTERM after EXIT", bad_single[0])

    def test_all_tool_scripts_and_sim_sh_trap_signals_before_exit(self):
        r = runfiles.Create()
        sim_sh = r.Rlocation("_main/sim.sh")
        self.assertTrue(sim_sh and os.path.isfile(sim_sh), sim_sh)
        tools_dir = os.path.dirname(
            r.Rlocation("_main/tools/prepush.sh")
        )
        scripts = [sim_sh] + sorted(glob.glob(os.path.join(tools_dir, "*.sh")))
        self.assertGreaterEqual(len(scripts), 10, scripts)
        findings = []
        for path in scripts:
            rel = ("sim.sh" if path == sim_sh
                   else f"tools/{os.path.basename(path)}")
            with open(path, encoding="utf-8") as f:
                findings.extend(find_exit_before_signal_traps(f.read(), rel))
        self.assertEqual(findings, [], "\n".join(findings))


if __name__ == "__main__":
    unittest.main()
