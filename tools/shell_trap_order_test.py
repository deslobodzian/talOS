"""Checks that shell scripts install terminating-signal traps before EXIT.

When a bash script installs its first EXIT trap, bash records the current
disposition of every terminating signal not yet trapped as that signal's
original disposition (sim.sh). On bash 5.2 to 5.3.11, if TERM or HUP is
trapped after EXIT, a just-forked child reached by a group signal before it
resets its traps runs the EXIT cleanup concurrently with the parent.
"""

import glob
import os
import unittest

from python.runfiles import runfiles

EXIT_SPECS = frozenset({"EXIT", "0"})
SIGNAL_SPECS = frozenset({
    "INT", "SIGINT", "2",
    "TERM", "SIGTERM", "15",
    "HUP", "SIGHUP", "1",
    "QUIT", "SIGQUIT", "3",
})
CMD_SEPARATORS = frozenset({"\n", ";", "&&", "||", "|", "&", ";;", ";&", ";;&"})


def _tokenize_shell(text):
    """Tokenize a bash script into `(kind, value, lineno)` items across lines.

    Handles single/double quotes (including multi-line quoted strings),
    backslash escapes and line continuations, `#` comments, heredocs
    (`<<EOF`, `<<-EOF`, `<<'EOF'`), and shell control operators. Emits
    `("ERROR", message, lineno)` on unclosed quotes so callers fail closed.
    """
    tokens = []
    n = len(text)
    i = 0
    lineno = 1
    pending_heredocs = []  # list of (strip_tabs, delimiter)

    def consume_heredocs():
        nonlocal i, lineno
        while pending_heredocs and i < n:
            strip_tabs, delim = pending_heredocs.pop(0)
            while i < n:
                nl = text.find("\n", i)
                if nl == -1:
                    line = text[i:]
                    i = n
                else:
                    line = text[i:nl]
                    i = nl + 1
                    lineno += 1
                if line.endswith("\r"):
                    line = line[:-1]
                candidate = line.lstrip("\t") if strip_tabs else line
                if candidate == delim:
                    break

    while i < n:
        ch = text[i]
        if ch in (" ", "\t", "\r"):
            i += 1
            continue
        if ch == "\n":
            tokens.append(("OP", "\n", lineno))
            i += 1
            lineno += 1
            if pending_heredocs:
                consume_heredocs()
            continue
        if ch == "#" and (not tokens or tokens[-1][0] == "OP"
                          or text[i - 1] in (" ", "\t", "\n", "\r")):
            nl = text.find("\n", i)
            i = n if nl == -1 else nl
            continue
        # Backslash-newline outside quotes is line continuation.
        if ch == "\\" and i + 1 < n and text[i + 1] == "\n":
            i += 2
            lineno += 1
            continue
        # Heredoc (`<<` / `<<-`, but not `<<<` here-string).
        if text[i:i + 2] == "<<" and text[i:i + 3] != "<<<":
            i += 2
            strip_tabs = False
            if i < n and text[i] == "-":
                strip_tabs = True
                i += 1
            while i < n and text[i] in (" ", "\t"):
                i += 1
            delim_chars = []
            while i < n and text[i] not in (" ", "\t", "\n", "\r", ";", "&",
                                            "|", "(", ")", "<", ">"):
                c = text[i]
                if c in ("'", '"'):
                    quote = c
                    i += 1
                    while i < n and text[i] != quote:
                        if text[i] == "\n":
                            lineno += 1
                        delim_chars.append(text[i])
                        i += 1
                    if i < n:
                        i += 1
                elif c == "\\" and i + 1 < n:
                    i += 1
                    delim_chars.append(text[i])
                    i += 1
                else:
                    delim_chars.append(c)
                    i += 1
            if delim_chars:
                pending_heredocs.append((strip_tabs, "".join(delim_chars)))
            continue
        # Multi-char operators.
        if text[i:i + 3] == ";;&":
            tokens.append(("OP", ";;&", lineno))
            i += 3
            continue
        if text[i:i + 2] in (";;", ";&", "&&", "||"):
            tokens.append(("OP", text[i:i + 2], lineno))
            i += 2
            continue
        if ch in (";", "&", "|", "(", ")"):
            tokens.append(("OP", ch, lineno))
            i += 1
            continue

        # Read a shell word (may include quoted segments spanning lines).
        start_line = lineno
        word = []
        while i < n:
            c = text[i]
            if c in (" ", "\t", "\r", "\n", ";", "&", "|", "(", ")"):
                break
            if c == "'":
                quote_line = lineno
                ansi_c = bool(word and word[-1] == "$")
                i += 1
                while i < n and text[i] != "'":
                    if ansi_c and text[i] == "\\" and i + 1 < n:
                        if text[i + 1] == "\n":
                            lineno += 1
                        word.append(text[i + 1])
                        i += 2
                        continue
                    if text[i] == "\n":
                        lineno += 1
                    word.append(text[i])
                    i += 1
                if i >= n:
                    tokens.append(
                        ("ERROR", "unclosed single quote", quote_line)
                    )
                    return tokens
                i += 1
            elif c == '"':
                quote_line = lineno
                i += 1
                while i < n and text[i] != '"':
                    if text[i] == "\\" and i + 1 < n:
                        nxt = text[i + 1]
                        if nxt == "\n":
                            i += 2
                            lineno += 1
                            continue
                        if nxt in ('"', "\\", "$", "`"):
                            word.append(nxt)
                            i += 2
                            continue
                    if text[i] == "\n":
                        lineno += 1
                    word.append(text[i])
                    i += 1
                if i >= n:
                    tokens.append(
                        ("ERROR", "unclosed double quote", quote_line)
                    )
                    return tokens
                i += 1
            elif c == "\\":
                if i + 1 < n and text[i + 1] == "\n":
                    i += 2
                    lineno += 1
                elif i + 1 < n:
                    word.append(text[i + 1])
                    i += 2
                else:
                    i += 1
            else:
                word.append(c)
                i += 1
        tokens.append(("WORD", "".join(word), start_line))
    return tokens


def _split_commands(tokens):
    """Split a token list into `(cmd_tokens, terminator)` pairs."""
    commands = []
    current = []
    for tok in tokens:
        if tok[0] == "ERROR":
            if current:
                commands.append((current, None))
                current = []
            commands.append(([tok], None))
            continue
        if tok[0] == "OP" and tok[1] in CMD_SEPARATORS:
            if current or tok[1] in (";;", ";&", ";;&"):
                commands.append((current, tok[1]))
                current = []
        else:
            current.append(tok)
    if current:
        commands.append((current, None))
    return commands


class _Scope:
    def __init__(self, kind, brace_depth=0):
        self.kind = kind
        self.brace_depth = brace_depth
        self.exit_line = None
        self.if_stack = []
        self.case_stack = []


def find_exit_before_signal_traps(text, filename="<string>"):
    """Return findings where a shell script installs an EXIT trap before a
    terminating-signal trap (INT/TERM/HUP/QUIT) in the same scope, puts EXIT
    before a terminating signal in one `trap` call, or fails to lex."""
    findings = []
    tokens = _tokenize_shell(text)
    scopes = [_Scope("root")]
    pending_func = False

    def cur():
        return scopes[-1]

    def process_trap(args, lineno):
        if not args:
            return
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
            return
        if args[idx] == "-":
            cleared = {s.upper() for s in args[idx + 1:]}
            if cleared & EXIT_SPECS:
                cur().exit_line = None
            return
        if len(args) - idx == 1:
            if args[idx].upper() in EXIT_SPECS:
                cur().exit_line = None
            return
        for sig in (s.upper() for s in args[idx + 1:]):
            if sig in EXIT_SPECS:
                cur().exit_line = lineno
            elif sig in SIGNAL_SPECS and cur().exit_line is not None:
                findings.append(
                    f"{filename}:{lineno}: traps {sig} after EXIT was trapped "
                    f"at line {cur().exit_line}"
                )

    for cmd, term in _split_commands(tokens):
        if cmd and cmd[0][0] == "ERROR":
            findings.append(f"{filename}:{cmd[0][2]}: {cmd[0][1]}")
            continue

        # Advance through structural prefixes/blocks within this command.
        i = 0
        while i < len(cmd):
            kind, val, lineno = cmd[i]

            # Standalone `}` closes a brace group or function scope.
            if kind == "WORD" and val == "}":
                if cur().brace_depth > 0:
                    cur().brace_depth -= 1
                    if cur().kind == "func" and cur().brace_depth == 0 and len(scopes) > 1:
                        scopes.pop()
                i += 1
                continue

            # Pending function header followed by `{` opens a function scope.
            if pending_func and kind == "WORD" and val == "{":
                pending_func = False
                scopes.append(_Scope("func", brace_depth=1))
                i += 1
                continue
            if kind == "WORD" and val != "{":
                pending_func = False

            # Function definitions: `name() {`, `function name {`,
            # `function name() {`, or header ending before a newline `{`.
            if (kind == "WORD" and val == "function" and i + 1 < len(cmd)
                    and cmd[i + 1][0] == "WORD"):
                j = i + 2
                if (j + 1 < len(cmd) and cmd[j][:2] == ("OP", "(")
                        and cmd[j + 1][:2] == ("OP", ")")):
                    j += 2
                if j < len(cmd) and cmd[j][:2] == ("WORD", "{"):
                    scopes.append(_Scope("func", brace_depth=1))
                    i = j + 1
                    continue
                if j == len(cmd):
                    pending_func = True
                    i = j
                    continue
            if (kind == "WORD" and i + 2 < len(cmd)
                    and cmd[i + 1][:2] == ("OP", "(")
                    and cmd[i + 2][:2] == ("OP", ")")):
                j = i + 3
                if j < len(cmd) and cmd[j][:2] == ("WORD", "{"):
                    scopes.append(_Scope("func", brace_depth=1))
                    i = j + 1
                    continue
                if j == len(cmd):
                    pending_func = True
                    i = j
                    continue

            # Regular compound group `{ ... }`.
            if kind == "WORD" and val == "{":
                cur().brace_depth += 1
                i += 1
                continue

            # Control-flow keywords that alter branch reachability.
            if kind == "WORD" and val == "if":
                cur().if_stack.append({"pre": cur().exit_line, "union": None})
                i += 1
                continue
            if kind == "WORD" and val in ("elif", "else"):
                if cur().if_stack:
                    frame = cur().if_stack[-1]
                    frame["union"] = frame["union"] or cur().exit_line
                    cur().exit_line = frame["pre"]
                i += 1
                continue
            if kind == "WORD" and val == "fi":
                if cur().if_stack:
                    frame = cur().if_stack.pop()
                    union = frame["union"] or cur().exit_line
                    cur().exit_line = frame["pre"] or union
                i += 1
                continue
            if kind == "WORD" and val == "case":
                cur().case_stack.append(
                    {"pre": cur().exit_line, "union": None}
                )
                # Consume through `in` if on the same command.
                j = i + 1
                while j < len(cmd) and cmd[j][:2] != ("WORD", "in"):
                    j += 1
                i = j + 1 if j < len(cmd) else len(cmd)
                continue
            if kind == "WORD" and val == "esac":
                if cur().case_stack:
                    frame = cur().case_stack.pop()
                    union = frame["union"] or cur().exit_line
                    cur().exit_line = frame["pre"] or union
                i += 1
                continue

            # Case arm pattern prefix `(pat)` or `pat)`: skip through `)`.
            if cur().case_stack:
                rparen = next(
                    (idx for idx in range(i, len(cmd))
                     if cmd[idx][:2] == ("OP", ")")),
                    None,
                )
                if rparen is not None and not any(
                        cmd[k][0] == "WORD" and cmd[k][1] in ("trap", "builtin", "command")
                        for k in range(i, rparen)):
                    i = rparen + 1
                    continue

            # Strip leading command-introducing keywords (`then`, `do`, `!`, `in`)
            # and subshell parens `(` / `)`.
            if kind == "OP" and val in ("(", ")"):
                i += 1
                continue
            if kind == "WORD" and val in ("then", "do", "in", "!", "while", "until"):
                i += 1
                continue

            # Strip `builtin` / `command` wrappers (ignoring `command -v/-V`).
            if kind == "WORD" and val == "builtin":
                i += 1
                continue
            if kind == "WORD" and val == "command":
                j = i + 1
                query = False
                while j < len(cmd) and cmd[j][0] == "WORD" and cmd[j][1].startswith("-"):
                    flag = cmd[j][1]
                    j += 1
                    if flag == "--":
                        break
                    if any(c in flag[1:] for c in ("v", "V")):
                        query = True
                if query:
                    break
                i = j
                continue

            # Check for `trap ...` command.
            if kind == "WORD" and val == "trap":
                trap_args = []
                j = i + 1
                while j < len(cmd) and cmd[j][0] == "WORD":
                    if cmd[j][1] == "}":
                        break
                    trap_args.append(cmd[j][1])
                    j += 1
                process_trap(trap_args, lineno)
                i = j
                continue

            # Ordinary command: skip to any trailing `}` in the same command.
            while i < len(cmd) and cmd[i][:2] != ("WORD", "}"):
                i += 1

        # Case arm terminators reset the arm's exit state to pre-case.
        if term in (";;", ";&", ";;&") and cur().case_stack:
            frame = cur().case_stack[-1]
            frame["union"] = frame["union"] or cur().exit_line
            cur().exit_line = frame["pre"]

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
        # Separate if/else branches installing their own ordered traps pass.
        self.assertEqual(
            find_exit_before_signal_traps(
                "if cond; then\n"
                "  trap 'exit 143' TERM\n"
                "  trap cleanup EXIT\n"
                "else\n"
                "  trap 'exit 143' TERM\n"
                "  trap cleanup EXIT\n"
                "fi\n",
                "branches.sh",
            ),
            [],
        )
        # EXIT before TERM across lines, after `;`, in one call, across
        # `if/else/fi`, across a helper function or `{ ... }` block, after a
        # multi-line quoted EXIT trap, via `builtin trap` / `command trap`,
        # inside `case`, and on an unclosed quote all fail closed.
        bad_cases = (
            ("across_lines", "trap cleanup EXIT\ntrap 'exit 143' TERM\n", "TERM"),
            ("semicolon", "trap cleanup EXIT; trap 'exit 143' TERM\n", "TERM"),
            ("single_call", "trap cleanup 0 SIGTERM\n", "SIGTERM"),
            (
                "after_if_fi",
                "trap cleanup EXIT\nif true; then :; fi\ntrap 'exit 143' TERM\n",
                "TERM",
            ),
            (
                "inside_else_after_outer_exit",
                "trap cleanup EXIT\nif true; then :; else trap 'exit 143' TERM; fi\n",
                "TERM",
            ),
            (
                "after_helper_func",
                "trap cleanup EXIT\nhelper() {\n  echo hi\n}\ntrap 'exit 143' TERM\n",
                "TERM",
            ),
            (
                "after_nested_brace_block_in_func",
                "setup() {\n  trap cleanup EXIT\n  {\n    echo hi\n  }\n  trap 'exit 143' TERM\n}\n",
                "TERM",
            ),
            (
                "multiline_trap",
                "trap '\n  cleanup\n' EXIT\ntrap 'exit 143' TERM\n",
                "TERM",
            ),
            (
                "builtin_trap",
                "trap cleanup EXIT\nbuiltin trap 'exit 143' TERM\n",
                "TERM",
            ),
            (
                "command_trap",
                "trap cleanup EXIT\ncommand trap 'exit 143' TERM\n",
                "TERM",
            ),
            (
                "inside_case_arm",
                "trap cleanup EXIT\ncase x in\n  a|x) trap 'exit 143' TERM ;;\nesac\n",
                "TERM",
            ),
            (
                "inside_subshell",
                "(trap cleanup EXIT; trap 'exit 143' TERM)\n",
                "TERM",
            ),
            (
                "unclosed_quote_fails_closed",
                "trap 'cleanup EXIT\ntrap 'exit 143' TERM\n",
                "unclosed single quote",
            ),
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
