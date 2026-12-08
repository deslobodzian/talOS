"""Checks that .agents/agents/*.md and .claude/agents/*.md stay in parity.

    python3 tools/check_agent_defs.py   # anywhere in the git work tree

Replaces manual sync of the dual agent role definitions:
- If neither directory holds any tracked .md files, passes cleanly
  (`agent-defs: 0 role(s) checked`).
- Otherwise requires the exact same role filenames in `.agents/agents/` and
  `.claude/agents/`, valid YAML frontmatter (`--- ... ---`) with non-empty
  `name` and `description` on both sides, matching `name` and `description`,
  and identical markdown body (stripped of leading/trailing whitespace).

Exit: 0 in sync, 1 drift or malformed/unreadable definition, 2 usage/git error.
"""

import os
import posixpath
import re
import subprocess
import sys

AGENTS_DIR = ".agents/agents"
CLAUDE_DIR = ".claude/agents"

_KEY_LINE = re.compile(r"^([A-Za-z_][A-Za-z0-9_-]*):(?:\s*(.*))?$")


class CannotCheck(Exception):
    pass


def _unquote_scalar(raw):
    """Unquotes a single-line YAML scalar, or returns None if malformed."""
    if not raw:
        return ""
    if raw[0] == '"':
        if len(raw) < 2 or not raw.endswith('"'):
            return None
        inner = raw[1:-1]
        out = []
        i = 0
        while i < len(inner):
            ch = inner[i]
            if ch == "\\":
                if i + 1 >= len(inner):
                    return None
                nxt = inner[i + 1]
                escapes = {"n": "\n", "t": "\t", "r": "\r", '"': '"', "\\": "\\"}
                out.append(escapes.get(nxt, "\\" + nxt))
                i += 2
            else:
                out.append(ch)
                i += 1
        return "".join(out)
    if raw[0] == "'":
        if len(raw) < 2 or not raw.endswith("'"):
            return None
        return raw[1:-1].replace("''", "'")
    return raw


def _parse_frontmatter(path, text):
    """Returns (metadata_dict, body_str, error_str_or_None)."""
    normalized = text.removeprefix("\ufeff").replace("\r\n", "\n")
    lines = normalized.split("\n")
    if not lines or lines[0].rstrip() != "---":
        return None, None, f"{path}: missing YAML frontmatter opening '---'"
    end_idx = None
    for idx in range(1, len(lines)):
        if lines[idx].rstrip() == "---":
            end_idx = idx
            break
    if end_idx is None:
        return None, None, f"{path}: unterminated YAML frontmatter (missing closing '---')"

    meta = {}
    idx = 1
    while idx < end_idx:
        line = lines[idx]
        if not line.strip() or line.lstrip().startswith("#"):
            idx += 1
            continue
        match = _KEY_LINE.match(line)
        if not match:
            return None, None, f"{path}:{idx + 1}: malformed YAML frontmatter line"
        key = match.group(1)
        if key in meta:
            return None, None, f"{path}:{idx + 1}: duplicate YAML frontmatter key '{key}'"
        raw = (match.group(2) or "").strip()
        if raw in ("|", ">", "|-", ">-"):
            block = []
            idx += 1
            while idx < end_idx and (
                not lines[idx].strip() or lines[idx].startswith((" ", "\t"))
            ):
                block.append(lines[idx])
                idx += 1
            non_empty = [b for b in block if b.strip()]
            indent = min(len(b) - len(b.lstrip(" \t")) for b in non_empty) if non_empty else 0
            dedented = [b[indent:] if b.strip() else "" for b in block]
            joiner = "\n" if raw.startswith("|") else " "
            val = joiner.join(dedented).strip()
            meta[key] = val
            continue
        if raw == "":
            block = []
            nxt = idx + 1
            while nxt < end_idx and (
                not lines[nxt].strip() or lines[nxt].startswith((" ", "\t"))
            ):
                block.append(lines[nxt])
                nxt += 1
            if any(b.strip() for b in block):
                meta[key] = "\n".join(b.strip() for b in block if b.strip())
                idx = nxt
                continue
            meta[key] = ""
            idx += 1
            continue
        val = _unquote_scalar(raw)
        if val is None:
            return None, None, f"{path}:{idx + 1}: unterminated quoted value in frontmatter"
        meta[key] = val
        idx += 1

    for required in ("name", "description"):
        if not meta.get(required) or not meta[required].strip():
            return None, None, f"{path}: frontmatter missing required '{required}' field"

    body = "\n".join(lines[end_idx + 1:]).strip()
    return meta, body, None


def _role_maps(files):
    agent_roles = {
        posixpath.basename(p): p
        for p in files
        if posixpath.dirname(p) == AGENTS_DIR and p.endswith(".md")
    }
    claude_roles = {
        posixpath.basename(p): p
        for p in files
        if posixpath.dirname(p) == CLAUDE_DIR and p.endswith(".md")
    }
    return agent_roles, claude_roles


def check(files, read):
    """Returns a list of problem strings across `.agents/agents/*.md` and
    `.claude/agents/*.md`."""
    agent_roles, claude_roles = _role_maps(files)
    if not agent_roles and not claude_roles:
        return []

    problems = []
    for role in sorted(set(agent_roles) | set(claude_roles)):
        if role not in claude_roles:
            problems.append(
                f"{agent_roles[role]}: missing matching role definition "
                f"{CLAUDE_DIR}/{role}"
            )
            continue
        if role not in agent_roles:
            problems.append(
                f"{claude_roles[role]}: missing matching role definition "
                f"{AGENTS_DIR}/{role}"
            )
            continue

        agent_path = agent_roles[role]
        claude_path = claude_roles[role]
        parsed = {}
        ok = True
        for path in (agent_path, claude_path):
            try:
                text = read(path)
            except (OSError, UnicodeDecodeError) as exc:
                problems.append(f"{path}: cannot read agent definition: {exc}")
                ok = False
                continue
            if text is None:
                problems.append(f"{path}: cannot read agent definition")
                ok = False
                continue
            meta, body, err = _parse_frontmatter(path, text)
            if err:
                problems.append(err)
                ok = False
                continue
            parsed[path] = (meta, body)

        if not ok:
            continue

        agent_meta, agent_body = parsed[agent_path]
        claude_meta, claude_body = parsed[claude_path]
        if agent_meta["name"] != claude_meta["name"]:
            problems.append(
                f"{agent_path} vs {claude_path}: frontmatter 'name' differs "
                f"({agent_meta['name']!r} != {claude_meta['name']!r})"
            )
        if agent_meta["description"] != claude_meta["description"]:
            problems.append(
                f"{agent_path} vs {claude_path}: frontmatter 'description' differs"
            )
        if agent_body != claude_body:
            problems.append(
                f"{agent_path} vs {claude_path}: markdown body differs"
            )
    return problems


def _git(root, *args):
    proc = subprocess.run(["git", *args], cwd=root, capture_output=True)
    if proc.returncode:
        raise CannotCheck(
            f"git {' '.join(args)}: "
            f"{proc.stderr.decode(errors='replace').strip()}"
        )
    return proc.stdout.decode("utf-8")


def _reader(root):
    def read(path):
        full = os.path.join(root, path)
        if os.path.islink(full) or not os.path.isfile(full):
            return None
        with open(full, encoding="utf-8") as f:
            return f.read()

    return read


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if args:
        print("usage: check_agent_defs.py", file=sys.stderr)
        return 2
    try:
        root = _git(os.getcwd(), "rev-parse", "--show-toplevel").strip()
        files = [p for p in _git(root, "ls-files", "-z").split("\0") if p]
    except CannotCheck as error:
        print(f"check_agent_defs: cannot check: {error}", file=sys.stderr)
        return 2

    problems = check(files, _reader(root))
    for problem in problems:
        print(problem)
    if problems:
        return 1

    agent_roles, claude_roles = _role_maps(files)
    count = len(set(agent_roles) | set(claude_roles))
    print(f"agent-defs: {count} role(s) checked")
    return 0


if __name__ == "__main__":
    sys.exit(main())
