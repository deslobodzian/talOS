"""The first-party headers clang-tidy reports nothing in, against a baseline.

REQ-DEV-25: clang-tidy shows a finding in a header only when .clang-tidy's
HeaderFilterRegex matches its path, so a first-party C++ root it does not
name is analyzed by CI and the local tidy with every finding in its headers
hidden. The baseline holds the roots known to be outside the filter: a new
root outside it fails here, and widening the filter fails here until the
baseline is lowered to match.

Reads .clang-tidy and the tracked headers from the source tree beside this
file, which are not Bazel inputs (the target is `external`).
"""

import os
import subprocess
import unittest

from tools import run_clang_tidy

# Directories (first two path components) holding tracked first-party
# headers that HeaderFilterRegex does not match. Lower it when the filter
# covers one; never add to it to admit a new root: name the root in
# .clang-tidy instead.
BASELINE = {"studio/review", "tools/scaffold_testdata"}


class HeaderFilterBaselineTest(unittest.TestCase):
    # REQ-DEV-25
    def test_headers_outside_the_filter_are_the_baseline(self):
        # A Bazel test's sources are links into the source tree.
        root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        with open(os.path.join(root, ".clang-tidy"), encoding="utf-8") as f:
            regex = run_clang_tidy.header_filter(f.read())
        self.assertIsNotNone(regex, ".clang-tidy sets no HeaderFilterRegex")
        with open(os.path.join(root, ".bazelignore"), encoding="utf-8") as f:
            ignored = tuple(line.strip().rstrip("/") + "/" for line in f
                            if line.strip() and not line.startswith("#"))
        tracked = subprocess.run(
            ["git", "-C", root, "ls-files", "-z", "--",
             *("*" + ext for ext in run_clang_tidy.HEADERS)],
            check=True, capture_output=True).stdout.decode().split("\0")
        headers = [h for h in tracked if h and not h.startswith(ignored)]
        self.assertIn("talOS/node/node.h", headers)
        outside = {"/".join(h.split("/")[:2])
                   for h in run_clang_tidy.unfiltered(headers, regex)}
        self.assertEqual(outside, BASELINE)


if __name__ == "__main__":
    unittest.main()
