"""Checks that the link's codecs never put a host's object representation on
the wire (REQ-CONTRACT-03).

    python3 tools/check_wire_byte_order.py   # from the workspace root

Every multi-byte field on the link is written little-endian byte by byte,
by shifts (`protocol::WriteUInt`, `driver_station::LittleEndianWriter`,
`hardware::detail::PutLittleEndian`) and read back the same way. Every host
CI runs is little-endian, so a codec that copied an integer, a double or a
packed struct (`ConfigChunkHeader`, `ConfigAckPayload`) as the host holds it
would pass every golden vector and still put different bytes on the wire
from a big-endian controller. No test on a little-endian host can see that,
so this reads the codec sources instead:

- In each codec file tools/wire_codecs.txt lists, outside comments and
  string literals, no construct that exposes or reorders an object's bytes:
  `memcpy`, `memmove`, `bcopy` (including compiler builtins and
  bounds-checked forms such as `__builtin_memcpy`, `memcpy_s`,
  `__builtin_memmove`, `memmove_s`), `reinterpret_cast`, a pointer
  `static_cast` or a C-style cast to a byte, char, void, or wider integer
  or floating-point pointer (`(const uint8_t*)&h`,
  `(const ::std::uint8_t* const)&h`, `(char8_t*)&h`, `*(uint32_t*)p = v`,
  `*static_cast<uint32_t*>(vp) = v`, the cast broken across lines, or
  through an alias the same file declares with `using` or `typedef`:
  `using Bytes = const uint8_t*;` then `(Bytes)&h`, or
  `using WordPtr = uint32_t*;` then `*(WordPtr)p = v`), `std::as_bytes`,
  `std::as_writable_bytes`,
  `start_lifetime_as`, `union`, byte swaps (`byteswap`,
  `__builtin_bswap*`, `hton*`/`ntoh*`, `htole*`, `be*toh`, ...),
  `std::endian`; and `std::bit_cast` only to a 16-, 32- or 64-bit
  integer, `float` or `double` (`bit_cast<uint64_t>` of a double and back
  give the IEEE-754 bits as an integer value, which the shifts then
  write: no byte order enters). The lint reads text, not types, so it
  does not see: a `bit_cast` to an integer from a struct of that size; a
  cast through an alias declared in another file (a header the codec
  includes); a cast written through a macro or a template parameter; and
  a copy made through a helper defined outside the listed files
  (`CopyObject(out, h)` wrapping `memcpy`). Only the list's review sees
  those.
  A line the list exempts copies bytes that are already wire bytes (a
  string, a chunk of the serialized config, the persisted file's magic, the
  ACK's reason text), each with its reason and its exact number of hits; an
  exemption that no longer matches that number is reported too.
- Every source that uses those helpers outside a test is listed, so
  a new codec is checked from its first line; a listed file that is gone is
  reported. A test is a test source or helper by name (`*_test.cc`,
  `test.cc`, `testing.h`, `*_test_support.h`, ...: lint_test_time's rules)
  or a file under a `test`, `tests` or `testdata` directory, not any name
  holding "test".

Prints one line per finding and exits 1 when there is any. CI's lint job and
tools/prepush.sh run it through tools/source_lints.sh.
"""

import os
import re
import sys

try:  # under Bazel the workspace root is on sys.path
    from tools import lint_test_time
except ModuleNotFoundError:  # python3 tools/<script>.py: tools/ is sys.path[0]
    import lint_test_time

LIST = "tools/wire_codecs.txt"

# Where a codec could be; a non-test source there that uses a byte helper
# must be listed.
SEARCH_ROOTS = ("talOS", "controller_processor")
SOURCE_SUFFIXES = (".h", ".hh", ".hpp", ".cc", ".cpp", ".cxx")
HELPERS = re.compile(
    r"\b(?:LittleEndianWriter|LittleEndianReader|PutLittleEndian|"
    r"GetLittleEndian|WriteUInt|ReadUInt)\b")

HOST_REPRESENTATION = re.compile(
    r"\b(?:(?:__builtin_)?_*w?mem(?:p?cpy|move)(?:_[A-Za-z0-9_]+)?|bcopy|"
    r"reinterpret_cast|as_bytes|as_writable_bytes|"
    r"start_lifetime_as(?:_array)?|union|byteswap|__builtin_bswap\d*|"
    r"bswap_\d+|_byteswap_\w+|OSSwap\w+|"
    r"hton[ls]|ntoh[ls]|htobe\d+|htole\d+|be\d+toh|le\d+toh)\b"
    r"|\bstd::endian\b")
# A byte, char, void, or wider integer/floating-point scalar type, with or
# without `std::` or a leading `::`. Casting a pointer to any of these lets
# a codec read or store host-order bytes directly.
SCALAR_POINTER_TYPE = (
    r"(?:void|char8_t|char16_t|char32_t|wchar_t|"
    r"long\s+double|double\s+long|double|float|"
    r"(?:(?:signed|unsigned)\s+char|char\s+(?:signed|unsigned)|char)|"
    r"(?:(?:signed|unsigned|short|long|int)\b"
    r"(?:\s+(?:signed|unsigned|short|long|int)\b)*)|"
    r"(?:unsigned\s+)?__int128(?:_t)?|__uint128_t|"
    r"(?:(?:::\s*)?std\s*::\s*)?byte|"
    r"(?:(?:::\s*)?(?:std\s*::\s*)?)?(?:u?int(?:_(?:fast|least))?"
    r"(?:8|16|32|64)_t|u?intptr_t|u?intmax_t|size_t|ptrdiff_t)|"
    r"decltype\s*\((?:[^()]|\([^()]*\))*\))")
QUALIFIERS = r"(?:(?:const|volatile|restrict|__restrict__?)\b\s*)*"
# A C-style cast is followed by an operand expression, not a prototype's
# `;`, `,`, `)` or member-function cv/ref/noexcept qualifier.
CAST_OPERAND = (
    r"(?=\s*(?!const\b|volatile\b|noexcept\b|override\b|final\b)"
    r"[\w&(*:+\-!~\"'])")
TYPE_OPERATOR_BEFORE = re.compile(r"\b(?:sizeof|alignof)$")
# `using Name = type;` and `typedef type Name;`.
ALIAS = re.compile(
    r"\busing\s+(?P<using>[A-Za-z_]\w*)\s*=\s*(?P<used>[^;{}()=]*?)\s*;"
    r"|\btypedef\s+(?P<defined>[^;{}()]*?)\b(?P<typedef>[A-Za-z_]\w*)\s*;")
BIT_CAST = re.compile(r"\bbit_cast\b")
SCALARS = frozenset({
    "float", "double", "int16_t", "uint16_t", "int32_t", "uint32_t",
    "int64_t", "uint64_t", "std::int16_t", "std::uint16_t", "std::int32_t",
    "std::uint32_t", "std::int64_t", "std::uint64_t"})


def parse_list(text):
    """(codec files, {(path, code): hits}, problems) from the list's text:
    `codec <path>` lines, and `exempt <path> <hits> <code>` lines, each
    directly below a comment giving its reason."""
    codecs, exempt, problems = [], {}, []
    previous = ""
    for number, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        words = stripped.split(maxsplit=3)
        where = f"{LIST}:{number}"
        if not stripped or stripped.startswith("#"):
            pass
        elif words[0] == "codec" and len(words) == 2:
            codecs.append(words[1])
        elif (words[0] == "exempt" and len(words) == 4
              and words[2].isdigit() and int(words[2]) > 0):
            if not previous.startswith("#"):
                problems.append(f"{where}: exemption without a reason "
                                "comment on the line above")
            exempt[(words[1], " ".join(words[3].split()))] = int(words[2])
        else:
            problems.append(f"{where}: not `codec <path>` or "
                            "`exempt <path> <hits> <code>`")
        previous = stripped
    return codecs, exempt, problems


def code_lines(text):
    """The text's lines with comments removed and string and character
    literals emptied, line breaks kept."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            while i < n and text[i] != "\n":
                i += 1
        elif text.startswith("/*", i):
            end = text.find("*/", i + 2)
            end = n if end < 0 else end + 2
            out.append("\n" * text.count("\n", i, end))
            i = end
        elif c in "\"'":
            if c == "'" and i > 0 and (text[i - 1].isalnum()):
                # A digit separator (1'000), not a literal.
                out.append(c)
                i += 1
                continue
            out.append(c)
            i += 1
            while i < n and text[i] != c and text[i] != "\n":
                i += 2 if text[i] == "\\" else 1
            out.append(c)
            i += 1
        else:
            out.append(c)
            i += 1
    return "".join(out).split("\n")


def bit_cast_target(line, pos):
    """The type in `bit_cast<...>` from `pos`, with whitespace collapsed, or
    "?" when the line does not hold the whole of it."""
    rest = line[pos:].lstrip()
    if not rest.startswith("<"):
        return "?"
    depth = 0
    for i, c in enumerate(rest):
        depth += (c == "<") - (c == ">")
        if depth == 0:
            return " ".join(rest[1:i].split())
    return "?"


def _names(names):
    return "|".join(re.escape(name) + r"\b"
                    for name in sorted(names, key=len, reverse=True))


def scalar_aliases(code):
    """({alias of a scalar/byte/void type}, {alias of a pointer to one}) that
    `code` declares, an alias of an alias included."""
    declared = []
    for m in ALIAS.finditer(code):
        name = m.group("using") or m.group("typedef")
        declared.append((name, " ".join(
            (m.group("used") or m.group("defined") or "").split())))
    scalars, pointers = set(), set()
    while True:
        types = SCALAR_POINTER_TYPE + (f"|{_names(scalars)}" if scalars else "")
        shape = re.compile(
            rf"{QUALIFIERS}(?:{types})\s*{QUALIFIERS}"
            rf"(?P<pointer>(?:\*\s*{QUALIFIERS})+)?")
        grown = False
        for name, type_ in declared:
            m = shape.fullmatch(type_)
            if m and name not in scalars | pointers:
                (pointers if m.group("pointer") else scalars).add(name)
                grown = True
        if not grown:
            return scalars, pointers


def pointer_casts(code):
    """A regex for a C-style or static_cast to a pointer to a byte, char,
    void, or wider integer/floating-point type, or to such a type's alias
    that `code` declares; whitespace, line breaks included, may fall
    anywhere a C++ token boundary allows."""
    scalars, pointers = scalar_aliases(code)
    types = SCALAR_POINTER_TYPE + (f"|{_names(scalars)}" if scalars else "")
    pointer = rf"{QUALIFIERS}(?:{types})\s*{QUALIFIERS}(?:\*\s*{QUALIFIERS})+"
    array_pointer = (
        rf"{QUALIFIERS}(?:{types})\s*{QUALIFIERS}"
        rf"\(\s*(?:\*\s*{QUALIFIERS})+\)\s*(?:\[[^\]]*\]\s*)+")
    patterns = [rf"\(\s*{pointer}\){CAST_OPERAND}",
                rf"\bstatic_cast\s*<\s*{pointer}>",
                rf"\(\s*{array_pointer}\){CAST_OPERAND}",
                rf"\bstatic_cast\s*<\s*{array_pointer}>"]
    if pointers:
        alias = rf"{QUALIFIERS}(?:{_names(pointers)})\s*{QUALIFIERS}"
        # A cast has an operand after it; `void Put(Bytes);` does not.
        patterns += [rf"\(\s*{alias}\){CAST_OPERAND}",
                     rf"\bstatic_cast\s*<\s*{alias}>"]
    return re.compile("|".join(patterns))


def check_codec(path, text):
    """[(line number, collapsed code, finding)] for one codec file."""
    lines = code_lines(text)
    code = "\n".join(lines)
    found = {}
    for m in pointer_casts(code).finditer(code):
        if m.group(0).startswith("(") and TYPE_OPERATOR_BEFORE.search(
                code[:m.start()].rstrip()):
            continue
        number = code.count("\n", 0, m.start()) + 1
        found.setdefault(number, []).append(" ".join(m.group(0).split()))
    hits = []
    for number, line in enumerate(lines, 1):
        collapsed = " ".join(line.split())
        line_found = [m.group(0) for m in HOST_REPRESENTATION.finditer(line)]
        line_found += found.get(number, [])
        for m in BIT_CAST.finditer(line):
            target = bit_cast_target(line, m.end())
            if target not in SCALARS:
                line_found.append(f"bit_cast<{target}>")
        if line_found:
            hits.append((number, collapsed, ", ".join(line_found)))
    return hits


def check(read, sources):
    """Findings for the list's codec files (`read(path)` gives a file's
    text, None when it is missing) and the other non-test `sources`."""
    codec_files, exempt, problems = parse_list(read(LIST) or "")
    used = {}
    for path in codec_files:
        text = read(path)
        if text is None:
            problems.append(f"{path}: listed codec file is missing; update "
                            "tools/wire_codecs.txt")
            continue
        for number, code, found in check_codec(path, text):
            key = (path, code)
            if key in exempt:
                used[key] = used.get(key, 0) + 1
                continue
            problems.append(
                f"{path}:{number}: {found} in a wire codec; write each "
                "multi-byte field little-endian by shifts, never the "
                "host's object representation (REQ-CONTRACT-03)")
    for key, hits in exempt.items():
        if used.get(key, 0) != hits:
            problems.append(
                f"{key[0]}: exemption `{key[1]}` matched "
                f"{used.get(key, 0)} times, expected {hits}; update "
                "tools/wire_codecs.txt")
    listed = set(codec_files)
    for path in sorted(sources):
        if path in listed:
            continue
        text = read(path)
        if text is not None and any(
                HELPERS.search(line) for line in code_lines(text)):
            problems.append(
                f"{path}: uses a wire byte helper but is not in "
                "tools/wire_codecs.txt")
    return problems


# Directories that hold only tests and their data.
TEST_DIRECTORIES = frozenset({"test", "tests", "testdata"})


def is_test_source(path):
    """A test or test helper by the repository's naming
    (lint_test_time: `*_test.cc`, `test.cc`, `testing.h`,
    `*_test_support.h`, ...) or in a test directory; a name that merely
    holds "test" (`latest_state_wire.cc`) is not one."""
    return (lint_test_time.is_test_source(path)
            or lint_test_time.is_test_helper(path)
            or bool(TEST_DIRECTORIES & set(path.split("/")[:-1])))


def non_test_sources(roots=SEARCH_ROOTS):
    for root in roots:
        for directory, _dirs, files in os.walk(root):
            for name in files:
                path = os.path.join(directory, name).replace(os.sep, "/")
                if (name.endswith(SOURCE_SUFFIXES)
                        and not is_test_source(path)):
                    yield path


def read_file(path):
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except FileNotFoundError:
        return None


def main():
    problems = check(read_file, non_test_sources())
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
