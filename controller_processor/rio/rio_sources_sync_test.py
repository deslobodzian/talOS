"""Verifies controller_processor/rio/build.gradle and :rio_stage_manifest agree
on every staged talOS C++ translation unit (REQ-DEV-33).
"""

import json
import os
import re
import unittest

from python.runfiles import runfiles

_CPP_SOURCE_SUFFIXES = (".cc", ".cpp", ".cxx", ".c")


def _extract_braced_block(text, anchor):
    match = re.search(anchor, text)
    if not match:
        raise AssertionError(f"cannot find block matching {anchor!r}")
    start = text.index("{", match.start())
    depth = 0
    in_single = False
    in_double = False
    in_line_comment = False
    in_block_comment = False
    i = start
    while i < len(text):
        ch = text[i]
        nxt = text[i + 1] if i + 1 < len(text) else ""
        if in_line_comment:
            if ch == "\n":
                in_line_comment = False
        elif in_block_comment:
            if ch == "*" and nxt == "/":
                in_block_comment = False
                i += 1
        elif in_single:
            if ch == "\\":
                i += 1
            elif ch == "'":
                in_single = False
        elif in_double:
            if ch == "\\":
                i += 1
            elif ch == '"':
                in_double = False
        else:
            if ch == "/" and nxt == "/":
                in_line_comment = True
                i += 1
            elif ch == "/" and nxt == "*":
                in_block_comment = True
                i += 1
            elif ch == "'":
                in_single = True
            elif ch == '"':
                in_double = True
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    return text[start + 1 : i]
        i += 1
    raise AssertionError(f"unterminated block for {anchor!r}")


def _strip_groovy_comments(text):
    out = []
    i = 0
    in_single = False
    in_double = False
    while i < len(text):
        ch = text[i]
        nxt = text[i + 1] if i + 1 < len(text) else ""
        if not in_single and not in_double and ch == "/" and nxt == "/":
            while i < len(text) and text[i] != "\n":
                i += 1
            continue
        if not in_single and not in_double and ch == "/" and nxt == "*":
            i += 2
            while i + 1 < len(text) and not (text[i] == "*" and text[i + 1] == "/"):
                if text[i] == "\n":
                    out.append("\n")
                i += 1
            i += 2
            continue
        if not in_double and ch == "'":
            in_single = not in_single
        elif not in_single and ch == '"':
            in_double = not in_double
        elif ch == "\\" and (in_single or in_double) and i + 1 < len(text):
            out.append(ch)
            out.append(text[i + 1])
            i += 2
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def parse_gradle_talos_cpp_sources(gradle_text):
    """Returns (talos_src_dirs, included_cc_files, all_includes) from
    frcUserProgram.sources.cpp.source in build.gradle."""
    frc_block = _extract_braced_block(gradle_text, r"\bfrcUserProgram\s*\(")
    sources_cpp = _extract_braced_block(frc_block, r"\bsources\.cpp\s*\{")
    source_block = _strip_groovy_comments(
        _extract_braced_block(sources_cpp, r"\bsource\s*\{")
    )

    src_dirs = re.findall(r"""\bsrcDir\s+['"]([^'"]+)['"]""", source_block)
    talos_dirs = []
    for src_dir in src_dirs:
        if src_dir.startswith("../../talOS/"):
            talos_dirs.append(src_dir.removeprefix("../../"))

    include_match = re.search(
        r"\binclude\s+(.+?)(?=\n\s*(?:exclude|srcDir|\}|\Z))",
        source_block,
        re.DOTALL,
    )
    if not include_match:
        raise AssertionError("build.gradle: missing include list in frcUserProgram.sources.cpp.source")
    all_includes = re.findall(r"""['"]([^'"]+)['"]""", include_match.group(1))
    cc_includes = [
        item for item in all_includes
        if item != "**/*.cpp" and item.endswith(_CPP_SOURCE_SUFFIXES)
    ]
    return talos_dirs, cc_includes, all_includes


def check_sync(manifest_entries, gradle_text):
    """Returns a list of error strings describing any sync mismatch."""
    errors = []
    talos_dirs, cc_includes, all_includes = parse_gradle_talos_cpp_sources(gradle_text)
    if "**/*.cpp" not in all_includes:
        errors.append("build.gradle: frcUserProgram.sources.cpp.source missing '**/*.cpp'")

    staged_paths = [relpath for relpath, _ in manifest_entries]
    for talos_dir in talos_dirs:
        prefix = talos_dir.rstrip("/") + "/"
        if not any(p.startswith(prefix) for p in staged_paths):
            errors.append(
                f"build.gradle srcDir '../../{talos_dir}' has no staged files in rio_stage_manifest"
            )

    staged_cc = [
        p for p in staged_paths
        if p.startswith("talOS/") and p.endswith(_CPP_SOURCE_SUFFIXES)
    ]
    allowed_prefixes = tuple(d.rstrip("/") + "/" for d in talos_dirs)
    staged_by_base = {}
    for path in staged_cc:
        if not path.startswith(allowed_prefixes):
            errors.append(
                f"rio_stage_manifest stages {path}, whose directory is not listed "
                f"as a build.gradle srcDir ({talos_dirs})"
            )
            continue
        base = os.path.basename(path)
        if base in staged_by_base:
            errors.append(
                f"duplicate staged basename {base!r}: {staged_by_base[base]} and {path}"
            )
        staged_by_base[base] = path

    seen_includes = set()
    dup_includes = set()
    for item in cc_includes:
        if "/" in item:
            errors.append(f"build.gradle include entry {item!r} must be a basename")
        if item in seen_includes:
            dup_includes.add(item)
        seen_includes.add(item)
    for dup in sorted(dup_includes):
        errors.append(f"duplicate build.gradle include entry {dup!r}")

    missing_in_gradle = sorted(set(staged_by_base) - seen_includes)
    extra_in_gradle = sorted(seen_includes - set(staged_by_base))
    if missing_in_gradle:
        errors.append(
            "staged in rio_stage_manifest but missing from build.gradle include: "
            + ", ".join(missing_in_gradle)
        )
    if extra_in_gradle:
        errors.append(
            "listed in build.gradle include but missing from rio_stage_manifest: "
            + ", ".join(extra_in_gradle)
        )
    return errors


class RioSourcesSyncTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        manifest_path = rf.Rlocation(os.environ["RIO_STAGE_MANIFEST"])
        gradle_path = rf.Rlocation(os.environ["RIO_BUILD_GRADLE"])
        assert manifest_path and os.path.isfile(manifest_path), manifest_path
        assert gradle_path and os.path.isfile(gradle_path), gradle_path
        with open(manifest_path, encoding="utf-8") as f:
            cls.manifest_entries = json.load(f)["manifest"]
        with open(gradle_path, encoding="utf-8") as f:
            cls.gradle_text = f.read()

    # REQ-DEV-33: staged talOS C++ sources in rio_stage_manifest match
    # controller_processor/rio/build.gradle's include allowlist exactly.
    def test_manifest_and_build_gradle_are_in_sync(self):
        errors = check_sync(self.manifest_entries, self.gradle_text)
        self.assertEqual(errors, [])

    def test_detects_missing_and_extra_gradle_entries(self):
        modified = self.gradle_text.replace("'tuning.cc', ", "")
        errors = check_sync(self.manifest_entries, modified)
        self.assertTrue(
            any("missing from build.gradle include: tuning.cc" in e for e in errors),
            errors,
        )

        extra_entries = list(self.manifest_entries) + [
            ["talOS/hardware/extra_unlisted.cc", "_main/talOS/hardware/extra_unlisted.cc"],
            ["talOS/process/other_pkg.cc", "_main/talOS/process/other_pkg.cc"],
        ]
        drift_errors = check_sync(extra_entries, self.gradle_text)
        self.assertTrue(
            any("extra_unlisted.cc" in e for e in drift_errors),
            drift_errors,
        )
        self.assertTrue(
            any("talOS/process/other_pkg.cc" in e for e in drift_errors),
            drift_errors,
        )


if __name__ == "__main__":
    unittest.main()
