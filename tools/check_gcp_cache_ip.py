"""Checks that .bazelrc's build:gcp --remote_cache IP matches CACHE_IP in
scripts/gcp-cicd.env.sh.

    python3 tools/check_gcp_cache_ip.py   # anywhere in the git work tree

Fails closed if either file is missing, unreadable, unparseable, or defines a
different IP address.

Exit: 0 match, 1 mismatch or parse/missing error, 2 usage or git error.
"""

import ipaddress
import os
import re
import shlex
import subprocess
import sys

BAZELRC = ".bazelrc"
ENV_SH = "scripts/gcp-cicd.env.sh"

_GRPC_URL_RE = re.compile(r"^grpc://(?:\[([^\]]+)\]|([^:/]+)):([0-9]+)$")
_ENV_DEFAULT_RE = re.compile(
    r'^\s*:\s*["\']?\$\{CACHE_IP(?::=|:?-)([^}"\']*)\}["\']?\s*(?:#.*)?$'
)
_ENV_ASSIGN_RE = re.compile(
    r'^\s*(?:export\s+)?CACHE_IP=(["\']?)([^"\'\s#]*)\1\s*(?:#.*)?$'
)
_ENV_CACHE_IP_DEF_HINT = re.compile(r"(?:\bCACHE_IP=|\$\{CACHE_IP\b)")


class CannotCheck(Exception):
    pass


def _logical_bazelrc_lines(text):
    """Yields (starting_lineno, logical_line) collapsing `\\` continuations
    and skipping blank/comment lines."""
    lines = text.splitlines()
    idx = 0
    while idx < len(lines):
        start_lineno = idx + 1
        line = lines[idx]
        idx += 1
        stripped = line.lstrip()
        if not stripped or stripped.startswith("#"):
            continue
        while line.rstrip().endswith("\\") and idx < len(lines):
            line = line.rstrip()[:-1] + " " + lines[idx].lstrip()
            idx += 1
        yield start_lineno, line


def _parse_bazelrc_ip(bazelrc_text):
    """Returns (ip_str_or_None, [problems])."""
    if bazelrc_text is None:
        return None, [f"{BAZELRC}: unreadable or missing"]

    matches = []
    for lineno, line in _logical_bazelrc_lines(bazelrc_text):
        try:
            tokens = shlex.split(line, comments=True)
        except ValueError as exc:
            return None, [f"{BAZELRC}:{lineno}: cannot parse bazelrc line: {exc}"]
        if not tokens or tokens[0] != "build:gcp":
            continue
        i = 1
        while i < len(tokens):
            tok = tokens[i]
            if tok.startswith("--remote_cache="):
                matches.append((lineno, tok.split("=", 1)[1]))
            elif tok == "--remote_cache":
                if i + 1 >= len(tokens):
                    return None, [
                        f"{BAZELRC}:{lineno}: build:gcp --remote_cache missing value"
                    ]
                matches.append((lineno, tokens[i + 1]))
                i += 1
            i += 1

    if not matches:
        return None, [
            f"{BAZELRC}: missing 'build:gcp --remote_cache=grpc://<ip>:<port>'"
        ]
    if len(matches) > 1:
        lines = ", ".join(str(ln) for ln, _ in matches)
        return None, [
            f"{BAZELRC}: multiple build:gcp --remote_cache entries (lines {lines})"
        ]

    lineno, url = matches[0]
    m = _GRPC_URL_RE.match(url)
    if not m:
        return None, [
            f"{BAZELRC}:{lineno}: invalid build:gcp --remote_cache URL {url!r}; "
            "expected grpc://<ip>:<port>"
        ]
    host = m.group(1) if m.group(1) is not None else m.group(2)
    port = int(m.group(3))
    if not (1 <= port <= 65535):
        return None, [
            f"{BAZELRC}:{lineno}: invalid port in build:gcp --remote_cache {url!r}"
        ]
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return None, [
            f"{BAZELRC}:{lineno}: invalid IP address in build:gcp --remote_cache {url!r}"
        ]
    return str(ip), []


def _parse_env_sh_ip(env_sh_text):
    """Returns (ip_str_or_None, [problems])."""
    if env_sh_text is None:
        return None, [f"{ENV_SH}: unreadable or missing"]

    matches = []
    for lineno, line in enumerate(env_sh_text.splitlines(), 1):
        stripped = line.lstrip()
        if not stripped or stripped.startswith("#"):
            continue
        m = _ENV_DEFAULT_RE.match(line) or _ENV_ASSIGN_RE.match(line)
        if m:
            raw_ip = m.group(1) if m.re is _ENV_DEFAULT_RE else m.group(2)
            matches.append((lineno, raw_ip))
            continue
        if _ENV_CACHE_IP_DEF_HINT.search(line):
            return None, [f"{ENV_SH}:{lineno}: unparseable CACHE_IP definition"]

    if not matches:
        return None, [f"{ENV_SH}: missing CACHE_IP definition"]
    if len(matches) > 1:
        lines = ", ".join(str(ln) for ln, _ in matches)
        return None, [f"{ENV_SH}: multiple CACHE_IP definitions (lines {lines})"]

    lineno, raw_ip = matches[0]
    try:
        ip = ipaddress.ip_address(raw_ip)
    except ValueError:
        return None, [f"{ENV_SH}:{lineno}: invalid CACHE_IP value {raw_ip!r}"]
    return str(ip), []


def check(bazelrc_text, env_sh_text):
    """Returns a list of problem strings comparing `.bazelrc` and
    `scripts/gcp-cicd.env.sh` cache IPs."""
    bazelrc_ip, bazelrc_problems = _parse_bazelrc_ip(bazelrc_text)
    env_ip, env_problems = _parse_env_sh_ip(env_sh_text)
    problems = bazelrc_problems + env_problems
    if problems:
        return problems
    if bazelrc_ip != env_ip:
        return [
            f"{BAZELRC} build:gcp --remote_cache IP ({bazelrc_ip}) differs from "
            f"{ENV_SH} CACHE_IP ({env_ip})"
        ]
    return []


def _git_root():
    proc = subprocess.run(
        ["git", "rev-parse", "--show-toplevel"],
        cwd=os.getcwd(),
        capture_output=True,
    )
    if proc.returncode:
        raise CannotCheck(
            f"git rev-parse --show-toplevel: "
            f"{proc.stderr.decode(errors='replace').strip()}"
        )
    return proc.stdout.decode("utf-8").strip()


def _read_text(root, rel_path):
    full = os.path.join(root, rel_path)
    if os.path.islink(full) or not os.path.isfile(full):
        return None
    try:
        with open(full, encoding="utf-8") as f:
            return f.read()
    except (OSError, UnicodeDecodeError):
        return None


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if args:
        print("usage: check_gcp_cache_ip.py", file=sys.stderr)
        return 2
    try:
        root = _git_root()
    except CannotCheck as error:
        print(f"check_gcp_cache_ip: cannot check: {error}", file=sys.stderr)
        return 2

    bazelrc_text = _read_text(root, BAZELRC)
    env_sh_text = _read_text(root, ENV_SH)
    problems = check(bazelrc_text, env_sh_text)
    for problem in problems:
        print(problem)
    if problems:
        return 1

    ip, _ = _parse_bazelrc_ip(bazelrc_text)
    print(f"gcp-cache-ip: {ip} matches in {BAZELRC} and {ENV_SH}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
