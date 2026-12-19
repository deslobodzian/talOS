"""Checks that relative markdown links and plain-text doc refs resolve.

    python3 tools/check_links.py [--root DIR]   # from the workspace root

For each `[text](target)` and `[label]: target` outside code in markdown
files, a relative target must name a tracked file or directory (including
files inside initialized git submodules), and a `#anchor` (on its own, or
after a markdown file) must name a heading of that file, by GitHub's rules:
the heading's text, lowercased, with every character but letters, digits,
spaces, `-` and `_` dropped and each space made a `-`; a repeated heading
gets `-1`, `-2`, ... in order. `<a id>`/`<a name>` anchors count too. Links
with a scheme (`https:`, `mailto:`) are not checked.

Also scans plain-text and backtick doc path citations across tracked text
files (`(?:docs|scripts)/[A-Za-z0-9_./-]+\\.md` and standalone
`RULES.md`/`AGENTS.md`/`README.md`/`TODO.md`, resolving bare `README.md`
against the citing file's package/ancestor directories or repo root).
Prints each broken link as `file:line: target: why`; exits 1 when there is
one.
"""

import os
import re
import sys
import urllib.parse

if __package__:
    from . import git_workspace as _git_workspace
else:
    try:
        from tools import git_workspace as _git_workspace
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.git_workspace"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isfile(os.path.join(_candidate, "git_workspace.py")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        import git_workspace as _git_workspace

OPEN_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})(.*)$")
CLOSE_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})[ \t]*$")
INLINE_CODE = re.compile(r"(`+)(?:(?!\1).)+?\1")
INLINE_LINK = re.compile(
    r"!?\[(?:[^\[\]]|\[[^\[\]]*\])*\]\(\s*(<[^>]*>|[^\s()]*(?:\([^\s()]*\)"
    r"[^\s()]*)*)(?:\s+(?:\"[^\"]*\"|'[^']*'|\([^)]*\)))?\s*\)")
REFERENCE = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*(<[^>]*>|\S+)")
HEADING = re.compile(r"^\s{0,3}(#{1,6})\s+(.*?)\s*#*\s*$")
HTML_ANCHOR = re.compile(r"<a\s+(?:[^>]*\s)?(?:id|name)\s*=\s*[\"']([^\"']+)")
SCHEME = re.compile(r"^[a-zA-Z][a-zA-Z0-9+.-]*:")
PLAIN_DOC_PATH = re.compile(
    r"(?:docs|scripts)/[A-Za-z0-9_./-]+\.md"
    r"|(?<![A-Za-z0-9_./-])(?:RULES|AGENTS|README|TODO)\.md\b"
)
SKIPPED_DIRS = ("third_party/",)
# Synthetic test-repo fixtures (not real repository doc citations).
PLAIN_TEXT_SKIPPED = frozenset({
    "tools/check_links.py",
    "tools/check_links_test.py",
    "tools/check_todo_citations_test.py",
    "tools/check_year_agnostic_test.py",
    "tools/ci_changes_test.py",
    "tools/lint_test_time_test.py",
    "tools/prepush_test.py",
    "tools/scaffold/roller_wire_sim_test.py",
    "tools/source_lints_test.py",
})


def lines_outside_code(text):
    """(line number, line) for each line outside fenced code."""
    fence_char, fence_len = None, 0
    for number, line in enumerate(text.splitlines(), 1):
        if fence_char is not None:
            close = CLOSE_FENCE.match(line)
            if (close and close.group(1)[0] == fence_char and
                    len(close.group(1)) >= fence_len):
                fence_char, fence_len = None, 0
            continue
        open_m = OPEN_FENCE.match(line)
        if open_m:
            marker, info = open_m.group(1), open_m.group(2)
            # In CommonMark, a backtick fence's info string cannot contain
            # backticks (so ```code``` at line start is inline code, not a fence).
            if not (marker[0] == "`" and "`" in info):
                fence_char, fence_len = marker[0], len(marker)
                continue
        yield number, line


def slug(heading):
    """GitHub's anchor for a heading's markdown text."""
    text = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", heading)  # links
    text = re.sub(r"<[^>]+>", "", text)  # inline HTML
    text = text.replace("`", "").replace("*", "")
    text = re.sub(r"(?<!\w)_+|_+(?!\w)", "", text)  # _emphasis_, not snake_case
    text = text.strip().lower()
    text = "".join(c for c in text if c.isalnum() or c in " -_")
    return text.replace(" ", "-")


def anchors(text):
    """Every anchor a markdown file defines outside fenced code."""
    found, seen = set(), {}
    for _, line in lines_outside_code(text):
        found.update(a.lower() for a in HTML_ANCHOR.findall(line))
        match = HEADING.match(line)
        if not match:
            continue
        base = slug(match.group(2))
        count = seen.get(base, 0)
        seen[base] = count + 1
        found.add(base if count == 0 else f"{base}-{count}")
    return found


def paragraphs(text):
    """(first line number, [lines]) for each run of consecutive non-blank
    lines outside fenced code: a blank line or a fence ends one."""
    first, run, previous = None, [], None
    for number, line in lines_outside_code(text):
        if not line.strip() or (previous is not None and
                                number != previous + 1):
            if run:
                yield first, run
            first, run = None, []
        if line.strip():
            if not run:
                first = number
            run.append(line)
        previous = number
    if run:
        yield first, run


def links(text):
    """(line number, target) for each link in a markdown file: an inline
    link's text may wrap across the lines of its paragraph, and is named by
    the line it starts on."""
    for first, run in paragraphs(text):
        joined = "\n".join(INLINE_CODE.sub("", line) for line in run)
        for match in INLINE_LINK.finditer(joined):
            yield first + joined.count("\n", 0, match.start()), match.group(1)
        for offset, line in enumerate(run):
            match = REFERENCE.match(INLINE_CODE.sub("", line))
            if match:
                yield first + offset, match.group(1)


def _readme_resolves(source, tracked):
    """True if `README.md` exists in `source`'s directory, an ancestor, or root."""
    directory = os.path.dirname(source)
    while True:
        candidate = f"{directory}/README.md" if directory else "README.md"
        if candidate in tracked:
            return True
        if not directory:
            return False
        directory = os.path.dirname(directory)


def _markdown_link_spans(text):
    """Set of `(line_number, target)` covered by markdown link targets."""
    covered = set()
    for first, run in paragraphs(text):
        joined = "\n".join(INLINE_CODE.sub("", line) for line in run)
        for match in INLINE_LINK.finditer(joined):
            target = match.group(1).strip("<>")
            start = first + joined.count("\n", 0, match.start())
            end = first + joined.count("\n", 0, match.end())
            for line_no in range(start, end + 1):
                covered.add((line_no, target))
        for offset, line in enumerate(run):
            match = REFERENCE.match(INLINE_CODE.sub("", line))
            if match:
                covered.add((first + offset, match.group(1).strip("<>")))
    return covered


def plain_doc_refs(source, text):
    """`(line_number, target)` for plain-text and backtick doc citations."""
    is_md = source.endswith(".md")
    lines_iter = (lines_outside_code(text) if is_md
                  else enumerate(text.splitlines(), 1))
    covered = _markdown_link_spans(text) if is_md else set()
    for number, line in lines_iter:
        for match in PLAIN_DOC_PATH.finditer(line):
            target = match.group(0)
            if (number, target) in covered:
                continue
            yield number, target


def check(files, read, out=sys.stdout, targets=None):
    """Prints each broken markdown link and dangling plain-text doc ref among
    `files`; returns the number of them. `files` is every tracked path in the
    checked repository; `targets`, when given, is the wider set of valid link
    targets (for example including files inside initialized git submodules);
    `read` returns a file's text, or None to skip (binary, symlink, missing)."""
    tracked = set(files if targets is None else targets) | set(files)
    directories = {os.path.dirname(p) for p in tracked}
    for path in list(directories):
        while path:
            path = os.path.dirname(path)
            directories.add(path)
    cache = {}

    def anchors_of(path):
        if path not in cache:
            cache[path] = anchors(read(path) or "")
        return cache[path]

    broken = 0
    for source in sorted(files):
        if source.startswith(SKIPPED_DIRS):
            continue
        text = read(source)
        if text is None:
            continue
        if source.endswith(".md"):
            for number, target in links(text):
                target = target.strip("<>")
                if not target or SCHEME.match(target):
                    continue
                path, _, fragment = target.partition("#")
                path = urllib.parse.unquote(path.split("?")[0])
                fragment = urllib.parse.unquote(fragment)
                if path:
                    resolved = os.path.normpath(
                        os.path.join(os.path.dirname(source), path))
                    if path.startswith("/"):
                        resolved = os.path.normpath(path.lstrip("/"))
                else:
                    resolved = source
                why = None
                if resolved == ".." or resolved.startswith("../"):
                    why = "leaves the repository"
                elif resolved not in tracked and resolved not in directories:
                    why = "no such tracked file or directory"
                elif (fragment and resolved.endswith(".md") and
                      resolved in tracked and
                      fragment.lower() not in anchors_of(resolved)):
                    why = f"no heading or anchor #{fragment} in {resolved}"
                if why:
                    broken += 1
                    print(f"{source}:{number}: {target}: {why}", file=out)
        if source in PLAIN_TEXT_SKIPPED:
            continue
        for number, target in plain_doc_refs(source, text):
            why = None
            if target == "README.md":
                if not _readme_resolves(source, tracked):
                    why = "no such tracked file or directory"
            else:
                resolved = os.path.normpath(target).replace(os.sep, "/")
                if resolved == ".." or resolved.startswith("../"):
                    why = "leaves the repository"
                elif resolved not in tracked:
                    why = "no such tracked file or directory"
            if why:
                broken += 1
                print(f"{source}:{number}: {target}: {why}", file=out)
    print(f"{broken} broken link(s)" if broken else "every relative link "
          "resolves", file=out)
    return broken


def tracked_files(root=None, recurse_submodules=False):
    return _git_workspace.tracked_files(
        root, exclude_submodules=not recurse_submodules,
        recurse_submodules=recurse_submodules)


def read_file(path, root=None):
    full = os.path.join(root, path) if root is not None else path
    if os.path.islink(full) or os.path.isdir(full):
        return None
    try:
        with open(full, "rb") as f:
            data = f.read()
    except FileNotFoundError:
        return None
    if b"\0" in data:
        return None
    return data.decode("utf-8", errors="replace")


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    root_arg = None
    if args:
        if len(args) != 2 or args[0] != "--root" or not args[1]:
            print("usage: check_links.py [--root DIR]", file=sys.stderr)
            return 2
        root_arg = args[1]
    try:
        root = _git_workspace.resolve_cli_root(root_arg)
    except _git_workspace.GitError as error:
        print(f"check_links: {error}", file=sys.stderr)
        return 2
    files = tracked_files(root)
    targets = tracked_files(root, recurse_submodules=True)
    reader = (lambda p: read_file(p, root=root))
    return 1 if check(files, reader, targets=targets) else 0


if __name__ == "__main__":
    sys.exit(main())
