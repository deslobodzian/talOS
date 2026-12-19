"""Node wall-clock, random, I/O, lock, and lexer-bypass tests for tools/lint_test_time.py."""

import os
import tempfile
import unittest

from tools import lint_test_time
from tools.lint_test_time_test_support import (
    BARE_FOPEN,
    BARE_PRINTF,
    BARE_PUTS,
    BARE_RAND,
    CLOCK_GETTIME,
    GETTIMEOFDAY,
    GLOBAL_PRINTF,
    NODE_BUILD,
    POLLER_ALIAS,
    POLLER_NOW,
    POSIX_ACCEPT,
    POSIX_BIND,
    POSIX_CONNECT,
    POSIX_GLOBAL_SOCKET,
    POSIX_LISTEN,
    POSIX_RECVFROM,
    POSIX_SENDTO,
    POSIX_SOCKET,
    PTHREAD_LOCK,
    PY_DATETIME_NOW,
    PY_DATETIME_UTCNOW,
    PY_FROM_LOGGING,
    PY_FROM_RANDOM,
    PY_FROM_REQUESTS,
    PY_FROM_SOCKET,
    PY_FROM_SUBPROCESS,
    PY_FROM_THREADING_LOCK,
    PY_FROM_THREADING_MULTI,
    PY_FROM_TIME,
    PY_FROM_URLLIB,
    PY_FSTRING_OPEN,
    PY_IMPORT_LOGGING,
    PY_IMPORT_MULTI_LOGGING,
    PY_IMPORT_RANDOM,
    PY_IMPORT_REQUESTS,
    PY_IMPORT_SOCKET,
    PY_IMPORT_SUBPROCESS,
    PY_IMPORT_TIME,
    PY_IMPORT_URLLIB,
    PY_MONOTONIC_NS,
    PY_NODE_BUILD,
    PY_NP_RANDOM,
    PY_OPEN,
    PY_PERF_COUNTER,
    PY_PERF_COUNTER_NS,
    PY_PRINT,
    PY_PROCESS_TIME,
    PY_RANDOM_CALL,
    PY_SECRETS,
    PY_THREADING_CONDITION,
    PY_THREADING_LOCK,
    PY_THREADING_RLOCK,
    PY_THREADING_SEMAPHORE,
    PY_TIME_NS,
    PY_URANDOM,
    SLEEP,
    STD_CERR,
    STD_CIN,
    STD_CLOG,
    STD_CONDVAR,
    STD_COUT,
    STD_DEFAULT_RNG,
    STD_FPRINTF,
    STD_FSTREAM,
    STD_IFSTREAM,
    STD_LOCK_GUARD,
    STD_MINSTD_RAND,
    STD_MT19937,
    STD_MT19937_64,
    STD_MUTEX,
    STD_OFSTREAM,
    STD_PRINTF,
    STD_RAND,
    STD_RECURSIVE_MUTEX,
    STD_SCOPED_LOCK,
    STD_SHARED_MUTEX,
    STD_TIME,
    STD_UNIQUE_LOCK,
    lint,
)
from tools.test_time import scanner


class LintTestTimeNodeTest(unittest.TestCase):
    # REQ-RT-17: node code may not read any wall clock (POSIX, Poller, Python
    # high-res/datetime clocks) or make random decisions.
    def test_node_code_catches_wall_clock_and_random_apis(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        cases = (
            ("clock_gettime", *cc_node, CLOCK_GETTIME, "clock"),
            ("gettimeofday", *cc_node, GETTIMEOFDAY, "clock"),
            ("poller_now", *cc_node, POLLER_NOW, "clock"),
            ("poller_alias", *cc_node, POLLER_ALIAS, "clock"),
            ("std_time", *cc_node, STD_TIME, "clock"),
            ("framework_clock_gettime", *framework_node, CLOCK_GETTIME,
             "clock"),
            ("py_monotonic_ns", *py_node, PY_MONOTONIC_NS, "clock"),
            ("py_time_ns", *py_node, PY_TIME_NS, "clock"),
            ("py_perf_counter", *py_node, PY_PERF_COUNTER, "clock"),
            ("py_perf_counter_ns", *py_node, PY_PERF_COUNTER_NS, "clock"),
            ("py_process_time", *py_node, PY_PROCESS_TIME, "clock"),
            ("py_datetime_now", *py_node, PY_DATETIME_NOW, "clock"),
            ("py_datetime_utcnow", *py_node, PY_DATETIME_UTCNOW, "clock"),
            ("py_from_time", *py_node, PY_FROM_TIME, "clock"),
            ("py_import_time", *py_node, PY_IMPORT_TIME, "clock"),
            ("std_rand", *cc_node, STD_RAND, "random"),
            ("bare_rand", *cc_node, BARE_RAND, "random"),
            ("std_mt19937", *cc_node, STD_MT19937, "random"),
            ("std_mt19937_64", *cc_node, STD_MT19937_64, "random"),
            ("std_default_random_engine", *cc_node, STD_DEFAULT_RNG, "random"),
            ("std_minstd_rand", *cc_node, STD_MINSTD_RAND, "random"),
            ("framework_mt19937", *framework_node, STD_MT19937, "random"),
            ("py_random_call", *py_node, PY_RANDOM_CALL, "random"),
            ("py_np_random", *py_node, PY_NP_RANDOM, "random"),
            ("py_import_random", *py_node, PY_IMPORT_RANDOM, "random"),
            ("py_from_random", *py_node, PY_FROM_RANDOM, "random"),
            ("py_os_urandom", *py_node, PY_URANDOM, "random"),
            ("py_secrets", *py_node, PY_SECRETS, "random"),
        )
        for name, path, extra, text, kind in cases:
            with self.subTest(name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

    # REQ-RT-17: a clock alias in node code must not drop the node-only wall
    # clock patterns on the same file.
    def test_clock_alias_preserves_node_clock_patterns(self):
        path = "bench/main_processor/motor/motor.cc"
        text = ("using Clock = std::chrono::steady_clock;\n" +
                CLOCK_GETTIME)
        failures, out = lint({
            path: text,
            "bench/main_processor/motor/BUILD": NODE_BUILD,
        })
        self.assertEqual(failures, 1, out)
        self.assertIn(f"{path}:2: clock", out)

    # REQ-RT-17: node-only wall-clock and randomness patterns apply to node
    # code, not test sources (even inside a node package), comments, or
    # unrelated C++ member names.
    def test_node_only_patterns_exclude_tests_comments_and_non_node_code(self):
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            # A test inside a node package is a test source, not node code:
            # seeded RNG belongs to tests, not node code.
            "bench/main_processor/motor/node_test.cc": (
                STD_MT19937 + STD_DEFAULT_RNG
            ),
            "talOS/python/messages_test.py": (
                PY_IMPORT_RANDOM + PY_RANDOM_CALL
            ),
            # Non-node library code is unscanned.
            "examples/lib/BUILD": "cc_library(name = 'helper')\n",
            "examples/lib/helper.cc": CLOCK_GETTIME + STD_MT19937 + STD_RAND,
            # Comments and unrelated C++ member accesses do not hit.
            "bench/main_processor/motor/motor.cc": (
                "// " + CLOCK_GETTIME +
                "/* " + STD_MT19937.rstrip("\n") + " */\n" +
                "int a = helper.rand();\n" +
                "int b = ptr->rand();\n" +
                "int c = random.value;\n"
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm.py": (
                "# " + PY_DATETIME_NOW +
                "# " + PY_RANDOM_CALL +
                "from mypkg import time\n" +
                "from mypkg import random\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: random hits follow the same allowlist format and shrink-only
    # count enforcement as sleep and clock.
    def test_random_allowlist_entry_is_supported(self):
        path = "bench/main_processor/motor/motor.cc"
        files = {
            path: STD_MT19937,
            "bench/main_processor/motor/BUILD": NODE_BUILD,
        }
        failures, out = lint(files, f"{path} random 1 documented exception")
        self.assertEqual(failures, 0, out)

    # REQ-RT-06, REQ-RT-17: node code may not do blocking I/O, logging, print,
    # or take locks (REQ-RT-17; deterministic update loop).
    def test_node_code_catches_io_and_lock_apis(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        cases = (
            ("std_cout", *cc_node, STD_COUT, "io"),
            ("std_cerr", *cc_node, STD_CERR, "io"),
            ("std_clog", *cc_node, STD_CLOG, "io"),
            ("std_cin", *cc_node, STD_CIN, "io"),
            ("bare_printf", *cc_node, BARE_PRINTF, "io"),
            ("std_printf", *cc_node, STD_PRINTF, "io"),
            ("global_printf", *cc_node, GLOBAL_PRINTF, "io"),
            ("std_fprintf", *cc_node, STD_FPRINTF, "io"),
            ("bare_puts", *cc_node, BARE_PUTS, "io"),
            ("bare_fopen", *cc_node, BARE_FOPEN, "io"),
            ("std_ifstream", *cc_node, STD_IFSTREAM, "io"),
            ("std_ofstream", *cc_node, STD_OFSTREAM, "io"),
            ("std_fstream", *cc_node, STD_FSTREAM, "io"),
            ("posix_socket", *cc_node, POSIX_SOCKET, "io"),
            ("posix_global_socket", *cc_node, POSIX_GLOBAL_SOCKET, "io"),
            ("posix_bind", *cc_node, POSIX_BIND, "io"),
            ("posix_listen", *cc_node, POSIX_LISTEN, "io"),
            ("posix_accept", *cc_node, POSIX_ACCEPT, "io"),
            ("posix_connect", *cc_node, POSIX_CONNECT, "io"),
            ("posix_sendto", *cc_node, POSIX_SENDTO, "io"),
            ("posix_recvfrom", *cc_node, POSIX_RECVFROM, "io"),
            ("framework_std_cerr", *framework_node, STD_CERR, "io"),
            ("py_print", *py_node, PY_PRINT, "io"),
            ("py_open", *py_node, PY_OPEN, "io"),
            ("py_fstring_open", *py_node, PY_FSTRING_OPEN, "io"),
            ("py_import_socket", *py_node, PY_IMPORT_SOCKET, "io"),
            ("py_import_urllib", *py_node, PY_IMPORT_URLLIB, "io"),
            ("py_import_requests", *py_node, PY_IMPORT_REQUESTS, "io"),
            ("py_import_subprocess", *py_node, PY_IMPORT_SUBPROCESS, "io"),
            ("py_import_logging", *py_node, PY_IMPORT_LOGGING, "io"),
            ("py_import_multi_logging", *py_node, PY_IMPORT_MULTI_LOGGING,
             "io"),
            ("py_from_socket", *py_node, PY_FROM_SOCKET, "io"),
            ("py_from_urllib", *py_node, PY_FROM_URLLIB, "io"),
            ("py_from_requests", *py_node, PY_FROM_REQUESTS, "io"),
            ("py_from_subprocess", *py_node, PY_FROM_SUBPROCESS, "io"),
            ("py_from_logging", *py_node, PY_FROM_LOGGING, "io"),
            ("std_mutex", *cc_node, STD_MUTEX, "lock"),
            ("std_shared_mutex", *cc_node, STD_SHARED_MUTEX, "lock"),
            ("std_recursive_mutex", *cc_node, STD_RECURSIVE_MUTEX, "lock"),
            ("std_lock_guard", *cc_node, STD_LOCK_GUARD, "lock"),
            ("std_unique_lock", *cc_node, STD_UNIQUE_LOCK, "lock"),
            ("std_scoped_lock", *cc_node, STD_SCOPED_LOCK, "lock"),
            ("std_condvar", *cc_node, STD_CONDVAR, "lock"),
            ("pthread_mutex_lock", *cc_node, PTHREAD_LOCK, "lock"),
            ("framework_std_mutex", *framework_node, STD_MUTEX, "lock"),
            ("inline_comment_before_mutex", *cc_node, "/* ok */ " + STD_MUTEX,
             "lock"),
            ("py_threading_lock", *py_node, PY_THREADING_LOCK, "lock"),
            ("py_threading_rlock", *py_node, PY_THREADING_RLOCK, "lock"),
            ("py_threading_semaphore", *py_node, PY_THREADING_SEMAPHORE,
             "lock"),
            ("py_threading_condition", *py_node, PY_THREADING_CONDITION,
             "lock"),
            ("py_from_threading_lock", *py_node, PY_FROM_THREADING_LOCK,
             "lock"),
            ("py_from_threading_multi", *py_node, PY_FROM_THREADING_MULTI,
             "lock"),
        )
        for name, path, extra, text, kind in cases:
            with self.subTest(name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

    # REQ-RT-06, REQ-RT-17: io and lock patterns exclude test sources,
    # non-node libraries, comments, non-executing strings, member calls,
    # qualified non-POSIX calls, and unrelated identifiers.
    def test_node_io_and_lock_exclude_tests_comments_strings_and_members(self):
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            # Test sources in a node package are not held to node io/lock rules.
            "bench/main_processor/motor/node_test.cc": (
                STD_COUT + STD_MUTEX + POSIX_SOCKET + PTHREAD_LOCK
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm_test.py": (
                PY_PRINT + PY_OPEN + PY_IMPORT_LOGGING + PY_THREADING_LOCK
            ),
            # Non-node library code is unscanned.
            "examples/lib/BUILD": "cc_library(name = 'helper')\n",
            "examples/lib/helper.cc": STD_COUT + STD_MUTEX + BARE_PRINTF,
            # C++ comments, strings, raw strings, headers, member calls, and
            # non-POSIX qualified calls do not hit.
            "bench/main_processor/motor/motor.cc": (
                "#include <fstream>\n"
                "#include <mutex>\n"
                "#include <sys/socket.h>\n"
                "// " + STD_COUT +
                "// " + STD_MUTEX +
                "/* " + POSIX_CONNECT.rstrip("\n") + " */\n"
                "/*\n * " + STD_LOCK_GUARD + " */\n"
                'const char* a = "' + STD_COUT.rstrip("\n") + '";\n'
                'const char* b = "' + STD_MUTEX.rstrip("\n") + '";\n'
                'const char* c = R"(std::ifstream x; connect(fd, a, l);)";\n'
                "obj.connect(1);\n"
                "ptr->bind(1);\n"
                "obj.listen(1);\n"
                "ptr->accept(1);\n"
                "obj.printf(\"ok\");\n"
                "ptr->fopen(\"x\", \"r\");\n"
                "auto fn = std::bind(&Foo::bar, this);\n"
                "my_ns::connect(1);\n"
                "std::ostringstream ss;\n"
                "std::snprintf(buf, sizeof(buf), \"%d\", 1);\n"
                "int mutex = 0;\n"
            ),
            # Python comments, plain/triple/raw strings, method calls, method
            # definitions, and unrelated imports do not hit.
            "examples/arm/arm.py": (
                "# " + PY_PRINT +
                "# " + PY_OPEN +
                "# " + PY_THREADING_LOCK +
                'msg = "' + PY_PRINT.rstrip("\n") + '"\n'
                "path = '" + PY_OPEN.rstrip("\n") + "'\n"
                'doc = """\n' + PY_IMPORT_SOCKET + PY_THREADING_LOCK + '"""\n'
                'raw = r"open(x) print(y)"\n'
                "class Gripper:\n"
                "    def open(self):\n"
                "        pass\n"
                "obj.open('x')\n"
                "self.print('x')\n"
                "reopen('x')\n"
                "from mypkg import socket\n"
                "from mypkg import logging\n"
                "from mypkg import Lock\n"
                "import my_logging\n"
                "x = obj.Lock()\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-06, REQ-RT-17: io and lock allowlist entries enforce exact
    # shrink-only counts just like sleep, clock, and random.
    def test_io_and_lock_allowlist_counts_only_shrink(self):
        path = "bench/main_processor/motor/motor.cc"
        extra = {"bench/main_processor/motor/BUILD": NODE_BUILD}
        for kind, snippet in (("io", STD_CERR), ("lock", STD_MUTEX)):
            files = {path: snippet + "int x;\n" + snippet, **extra}
            for count, expected, said in (
                    ("2", 0, "no new"),
                    ("1", 1, f"{path}:1, 3: 2 {kind} hits, 1 allowed"),
                    ("3", 1, "lower it to 2")):
                with self.subTest(kind=kind, count=count):
                    failures, out = lint(
                        files, f"{path} {kind} {count} construction-only")
                    self.assertEqual(failures, expected, out)
                    self.assertIn(said, out)
            with self.subTest(kind=kind, case="stale"):
                failures, out = lint(
                    {path: "int x;\n", **extra},
                    f"{path} {kind} 1 construction-only")
                self.assertEqual(failures, 1, out)
                self.assertIn(f"stale entry `{path} {kind}`", out)

    # REQ-RT-17: files in subdirectories of a node package belong to that node
    # package up to any nested BUILD / BUILD.bazel boundary.
    def test_node_package_subdirectories_scanned_up_to_nested_build_boundary(
            self):
        for path, text, kind, extra in (
                ("bench/arm/detail/helper.cc", CLOCK_GETTIME, "clock",
                 {"bench/arm/BUILD": NODE_BUILD}),
                ("bench/arm/sub/deep/helper.h", STD_MUTEX, "lock",
                 {"bench/arm/BUILD": NODE_BUILD}),
                ("examples/arm/internal/util.py", PY_IMPORT_RANDOM, "random",
                 {"examples/arm/BUILD.bazel": PY_NODE_BUILD}),
                ("talOS/teleop/detail/helper.cc", STD_CERR, "io", {})):
            with self.subTest(caught=path):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:1: {kind}", out)

        # A nested BUILD or BUILD.bazel starts a separate non-node package.
        failures, out = lint({
            "bench/arm/BUILD": NODE_BUILD,
            "bench/arm/subpkg/BUILD": 'cc_library(name = "sub")\n',
            "bench/arm/subpkg/tool.cc": CLOCK_GETTIME + STD_MUTEX + STD_COUT,
            "bench/arm/subpkg/inner/tool.cc": STD_RAND + SLEEP,
            "talOS/teleop/subpkg/BUILD.bazel": 'cc_library(name = "sub")\n',
            "talOS/teleop/subpkg/helper.cc": STD_CERR + STD_MUTEX,
        })
        self.assertEqual(failures, 0, out)

    # REQ-RT-17: multiline invocations split across lines (or comments) are
    # still caught for clock, sleep, random, io, and lock.
    def test_multiline_invocations_are_caught(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        cases = (
            ("cc_multiline_clock", *cc_node,
             "auto t = std::chrono::steady_clock::\n    " + "now();\n",
             "clock", 1),
            ("cc_multiline_sleep", *cc_node,
             "std::this_thread::sleep" + "_for\n    (1ms);\n",
             "sleep", 1),
            ("cc_multiline_random", *cc_node,
             "int x = std::" + "rand\n    ();\n",
             "random", 1),
            ("cc_multiline_io_stream", *cc_node,
             "std::\n    " + "cout << 1;\n",
             "io", 1),
            ("cc_multiline_io_printf", *cc_node,
             "prin" + 'tf\n    ("%d", x);\n',
             "io", 1),
            ("cc_multiline_lock", *cc_node,
             "std::\n    " + "mutex mu_;\n",
             "lock", 1),
            ("py_multiline_clock", *py_node,
             "t = (\n    time\n    ." + "monotonic()\n)\n",
             "clock", 2),
            ("py_multiline_sleep", *py_node,
             "time.sleep \\\n    " + "(0.1)\n",
             "sleep", 1),
            ("py_multiline_from_os_urandom", *py_node,
             "from os import (\n    path,\n    " + "urandom,\n)\n",
             "random", 1),
            ("py_multiline_io_print", *py_node,
             "pri" + 'nt \\\n    ("hi")\n',
             "io", 1),
            ("py_multiline_from_threading_lock", *py_node,
             "from threading import (\n    Event,\n    " + "Lock,\n)\n",
             "lock", 1),
            ("py_multiline_threading_lock_attr", *py_node,
             "mu = (\n    threading\n    ." + "Lock()\n)\n",
             "lock", 2),
        )
        for name, path, extra, text, kind, expected_line in cases:
            with self.subTest(name=name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{expected_line}: {kind}", out)

    # REQ-RT-17: C++ line splices, prefixed raw strings, aliased node loads,
    # numeric flaky=1, and duplicate allowlist lines must not slip past.
    def test_lexer_bypasses_aliased_node_load_and_duplicate_allowlist_fail(self):
        # 1. C++ phase-2 backslash-newline splice inside an identifier.
        spliced_sleep = "std::this_thread::sleep_\\\n" + "for(1ms);\n"
        failures, out = lint({"talOS/rtms/rtms_test.cc": spliced_sleep})
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/rtms/rtms_test.cc:1: sleep", out)

        # 2. Prefixed C++ raw strings (`u8R`, `LR`, `uR`, `UR`) containing
        #    quotes and `/*` must not open a block comment that swallows EOF.
        for prefix in ("LR", "u8R", "uR", "UR"):
            with self.subTest(prefix=prefix):
                src = (
                    f'const auto* s = {prefix}"(quote " /* not a comment)";\n'
                    + SLEEP
                )
                failures, out = lint({"talOS/rtms/rtms_test.cc": src})
                self.assertEqual(failures, 1, out)
                self.assertIn("talOS/rtms/rtms_test.cc:2: sleep", out)

        # 3. Aliased `load()` of `talos_cc_node` still marks the node package.
        aliased_build = (
            'load("//talOS/build:contract.bzl", my_node = "talos_cc_node")\n'
            'my_node(name = "node", srcs = ["motor.cc"])\n'
        )
        failures, out = lint({
            "bench/main_processor/motor/BUILD": aliased_build,
            "bench/main_processor/motor/motor.cc": CLOCK_GETTIME,
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("bench/main_processor/motor/motor.cc:1: clock", out)

        # 4. Bazel accepts integer `flaky = 1` as truthy on test rules.
        failures, out = lint({"talOS/node/BUILD": "    fla" + "ky = 1,\n"})
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/node/BUILD:1: retry", out)

        # 5. Duplicate allowlist entries for the same (path, kind) fail closed.
        path = "talOS/launcher/launcher_test.cc"
        dup_allowlist = (
            f"{path} sleep 1 first reason\n"
            f"{path} sleep 2 widened reason\n"
        )
        failures, out = lint({path: SLEEP + SLEEP}, dup_allowlist)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("duplicate", out.lower())

    # REQ-RT-06, REQ-RT-17: leading UTF-8 BOM must not bypass line-1 Python
    # node imports or BUILD parsing, and any `*.bazelrc` must be scanned for
    # retry flags (REQ-DEV-25, deterministic tests).
    def test_utf8_bom_and_named_bazelrc_files_are_caught(self):
        py_extra = {"examples/arm/BUILD.bazel": "\ufeff" + PY_NODE_BUILD}
        for name, text, kind in (
            ("bom_import_subprocess", "\ufeff" + PY_IMPORT_SUBPROCESS, "io"),
            ("bom_from_time_import",
             "\ufefffrom " + "time import sleep as s\n", "clock"),
            ("bom_import_random", "\ufeff" + PY_IMPORT_RANDOM, "random"),
            ("bom_from_threading_lock",
             "\ufeff" + PY_FROM_THREADING_LOCK, "lock"),
        ):
            with self.subTest(name=name):
                failures, out = lint({"examples/arm/arm.py": text, **py_extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"examples/arm/arm.py:1: {kind}", out)

        # Disk read via read_file strips raw UTF-8 BOM bytes.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            py_path = os.path.join(root, "arm.py")
            with open(py_path, "wb") as f:
                f.write(b"\xef\xbb\xbf" + PY_IMPORT_SUBPROCESS.encode("utf-8"))
            text = lint_test_time.read_file(py_path)
            self.assertFalse(text.startswith("\ufeff"))
            failures, out = lint({"examples/arm/arm.py": text, **py_extra})
            self.assertEqual(failures, 1, out)
            self.assertIn("examples/arm/arm.py:1: io", out)

        # Named `*.bazelrc` files (such as `talos.bazelrc`) are retry configs.
        retry_line = "test --flaky" + "_test_attempts=3\n"
        for rc_path in ("talos.bazelrc", "ci.bazelrc",
                        "examples/robot_repo/.bazelrc"):
            with self.subTest(rc=rc_path):
                self.assertTrue(scanner.is_retry_config(rc_path))
                failures, out = lint({rc_path: retry_line})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{rc_path}:1: retry", out)

    # REQ-RT-17: steady_now, random_device, getrandom/getentropy,
    # clock_nanosleep, timespec_get, bare/::time(, and Python clock/random
    # import & alias bypasses must all be caught without false positives.
    def test_req_rt_17_wall_clock_sleep_and_random_bypasses_are_caught(self):
        cc_node = ("bench/main_processor/motor/motor.cc",
                   {"bench/main_processor/motor/BUILD": NODE_BUILD})
        py_node = ("examples/arm/arm.py",
                   {"examples/arm/BUILD.bazel": PY_NODE_BUILD})
        framework_node = ("talOS/teleop/node.cc", {})
        test_cc = ("talOS/rtms/rtms_test.cc", {})

        cases = (
            # C++ steady_now()
            ("cc_qualified_steady_now", *cc_node,
             "auto t = talos::event::steady_" + "now();\n", "clock", 1),
            ("cc_short_steady_now", *cc_node,
             "auto t = event::steady_" + "now();\n", "clock", 1),
            ("cc_bare_steady_now", *cc_node,
             "auto t = steady_" + "now();\n", "clock", 1),
            ("framework_steady_now", *framework_node,
             "auto t = talos::event::steady_" + "now();\n", "clock", 1),
            # C++ random_device, getrandom, getentropy
            ("cc_std_random_device_decl", *cc_node,
             "std::random_" + "device rd;\n", "random", 1),
            ("cc_std_random_device_temp", *cc_node,
             "auto x = std::random_" + "device{}();\n", "random", 1),
            ("cc_bare_random_device", *cc_node,
             "random_" + "device rd;\n", "random", 1),
            ("cc_getrandom", *cc_node,
             "auto n = get" + "random(buf, sizeof(buf), 0);\n", "random", 1),
            ("cc_global_getrandom", *cc_node,
             "auto n = ::get" + "random(buf, sizeof(buf), 0);\n", "random", 1),
            ("cc_getentropy", *cc_node,
             "int rc = get" + "entropy(buf, sizeof(buf));\n", "random", 1),
            ("cc_global_getentropy", *cc_node,
             "int rc = ::get" + "entropy(buf, sizeof(buf));\n", "random", 1),
            # C++ clock_nanosleep (both tests and node code)
            ("cc_node_clock_nanosleep", *cc_node,
             "clock_" + "nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);\n",
             "sleep", 1),
            ("cc_test_clock_nanosleep", *test_cc,
             "::clock_" + "nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);\n",
             "sleep", 1),
            # C++ timespec_get
            ("cc_timespec_get", *cc_node,
             "timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            ("cc_std_timespec_get", *cc_node,
             "std::timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            ("cc_global_timespec_get", *cc_node,
             "::timespec_" + "get(&ts, TIME_UTC);\n", "clock", 1),
            # C++ bare time( and ::time(
            ("cc_bare_time_assign", *cc_node,
             "auto t = ti" + "me(nullptr);\n", "clock", 1),
            ("cc_bare_time_stmt", *cc_node,
             "ti" + "me(&now);\n", "clock", 1),
            ("cc_bare_time_return", *cc_node,
             "return ti" + "me(0);\n", "clock", 1),
            ("cc_bare_time_cast", *cc_node,
             "auto t = (long)ti" + "me(nullptr);\n", "clock", 1),
            ("cc_bare_time_if", *cc_node,
             "if (ok) ti" + "me(&now);\n", "clock", 1),
            ("cc_bare_time_multiline", *cc_node,
             "auto t = ti" + "me(\n    nullptr);\n", "clock", 1),
            ("cc_global_time", *cc_node,
             "auto t = ::ti" + "me(nullptr);\n", "clock", 1),
            # Python aliased time/datetime/random/os.getrandom/uuid imports
            ("py_from_time_as", *py_node,
             "from ti" + "me import monotonic as mono\n", "clock", 1),
            ("py_inline_suite_import_time_as", *py_node,
             "if True: import ti" + "me as wall\n", "clock", 1),
            ("py_inline_suite_from_time_as", *py_node,
             "if True: from ti" + "me import sleep as nap\n", "clock", 1),
            ("py_from_datetime_as", *py_node,
             "from date" + "time import datetime as dt\n", "clock", 1),
            ("py_from_datetime_date_as", *py_node,
             "from date" + "time import date as d\n", "clock", 1),
            ("py_from_datetime_star", *py_node,
             "from date" + "time import *\n", "clock", 1),
            ("py_from_datetime_multiline", *py_node,
             "from date" + "time import (\n    timedelta,\n    datetime as dt,\n)\n",
             "clock", 1),
            ("py_import_datetime_as", *py_node,
             "import date" + "time as dt\n", "clock", 1),
            ("py_import_multi_datetime", *py_node,
             "import math, date" + "time as dt\n", "clock", 1),
            ("py_date_today", *py_node,
             "d = da" + "te.today()\n", "clock", 1),
            ("py_import_random_as", *py_node,
             "import ran" + "dom as rng\n", "random", 1),
            ("py_from_random_as", *py_node,
             "from ran" + "dom import randint as ri\n", "random", 1),
            ("py_inline_suite_import_random_as", *py_node,
             "if True: import ran" + "dom as rng\n", "random", 1),
            ("py_import_numpy_random_as", *py_node,
             "import numpy.ran" + "dom as nr\n", "random", 1),
            ("py_from_numpy_random", *py_node,
             "from numpy.ran" + "dom import default_rng as dr\n", "random", 1),
            ("py_from_numpy_import_random_as", *py_node,
             "from numpy import ran" + "dom as nr\n", "random", 1),
            ("py_os_getrandom", *py_node,
             "b = os.get" + "random(4)\n", "random", 1),
            ("py_aliased_os_getrandom", *py_node,
             "import os as o\nb = o.get" + "random(4)\n", "random", 2),
            ("py_from_os_getrandom_as", *py_node,
             "from os import get" + "random as gr\n", "random", 1),
            ("py_from_os_getrandom_multiline", *py_node,
             "from os import (\n    path,\n    get" + "random,\n)\n",
             "random", 1),
            ("py_uuid4", *py_node,
             "u = uuid.uu" + "id4()\n", "random", 1),
            ("py_aliased_uuid4", *py_node,
             "import uuid as u\nx = u.uu" + "id4()\n", "random", 2),
            ("py_uuid1", *py_node,
             "u = uuid.uu" + "id1()\n", "random", 1),
            ("py_from_uuid4_as", *py_node,
             "from uuid import uu" + "id4 as u4\n", "random", 1),
            ("py_from_uuid_star", *py_node,
             "from uuid import *\n", "random", 1),
            ("py_from_datetime_backslash_cont", *py_node,
             "from datetime import \\\n    datetime as dt\n", "clock", 1),
            ("py_from_os_backslash_cont", *py_node,
             "from os import \\\n    get" + "random as gr\n", "random", 1),
            ("py_from_uuid_backslash_cont", *py_node,
             "from uuid import \\\n    uu" + "id4 as u4\n", "random", 1),
            ("py_from_numpy_backslash_cont", *py_node,
             "from numpy import \\\n    random as nr\n", "random", 1),
            ("py_from_threading_backslash_cont", *py_node,
             "from threading import \\\n    Lock as L\n", "lock", 1),
        )
        for name, path, extra, text, kind, expected_line in cases:
            with self.subTest(name=name):
                failures, out = lint({path: text, **extra})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{path}:{expected_line}: {kind}", out)

        # Negative cases: member calls, qualified non-std calls, C++/Python
        # function definitions, comments, strings, non-clock datetime/uuid
        # imports, and test-only uses must not false-positive.
        failures, out = lint({
            "bench/main_processor/motor/BUILD": NODE_BUILD,
            "bench/main_processor/motor/motor.cc": (
                "// steady_" + "now(); std::random_" + "device rd;\n"
                "/* ti" + "me(nullptr); timespec_" + "get(&ts, 0); */\n"
                'const char* s = "ti' + 'me(nullptr) get' + 'random(b, 4, 0)";\n'
                "auto a = obj.time();\n"
                "auto b = obj.time(1);\n"
                "auto c = ptr->time();\n"
                "auto d = ptr->time(1);\n"
                "auto e = my_ns::time(nullptr);\n"
                "auto f = Clock::time(0);\n"
                "double time() const { return 0.0; }\n"
                "double time(int x) const { return x; }\n"
                "void time(std::int64_t t);\n"
                "auto g = my_time(0);\n"
                "auto h = obj.steady_now();\n"
                "auto i = ptr->steady_now();\n"
                "auto j = obj.getrandom(buf, 4, 0);\n"
                "auto k = ptr->getentropy(buf, 4);\n"
                "auto l = my_ns::getrandom(buf, 4, 0);\n"
                "auto m = obj.timespec_get(&ts, 0);\n"
                "auto n = my_ns::timespec_get(&ts, 0);\n"
            ),
            # Tests may use node-only APIs (steady_now, random_device, etc.).
            "bench/main_processor/motor/node_test.cc": (
                "auto t = event::steady_" + "now();\n"
                "std::random_" + "device rd;\n"
                "auto n = get" + "random(buf, 4, 0);\n"
                "auto s = ti" + "me(nullptr);\n"
            ),
            "examples/arm/BUILD.bazel": PY_NODE_BUILD,
            "examples/arm/arm.py": (
                "class Timer:\n"
                "    def time(self):\n"
                "        return 0\n"
                "    def time_at(self, x):\n"
                "        return self.time()\n"
                "def time(x):\n"
                "    return x\n"
                "y = obj.time(1)\n"
                "from datetime import timedelta, timezone\n"
                "from uuid import UUID, uuid5\n"
                "from mypkg import datetime\n"
                "from mypkg import uuid\n"
                "import my_datetime\n"
            ),
        })
        self.assertEqual(failures, 0, out)

    # Standalone robot repositories hold main_processor/configuration/robot.toml
    # at repo root; node packages under main_processor/ are still scanned.
    def test_standalone_root_robot_config_scans_main_processor_nodes(self):
        failures, out = lint({
            "main_processor/configuration/robot.toml": "[robot]\n",
            "main_processor/arm/BUILD": NODE_BUILD,
            "main_processor/arm/arm.cc": "std::cout << 1;\n",
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("main_processor/arm/arm.cc:1: io", out)


if __name__ == "__main__":
    unittest.main()
