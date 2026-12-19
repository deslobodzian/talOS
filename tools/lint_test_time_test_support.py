"""Shared in-memory fixtures and snippets for tools/lint_test_time.py tests."""

import io

from tools.test_time import engine

# Built by concatenation so this file holds no hit of its own.
SLEEP = "std::this_thread::sleep" + "_for(1ms);\n"
PY_SLEEP = "time.sleep" + "(0.1)\n"
CLOCK = "auto t = std::chrono::steady_clock::" + "now();\n"
ALIAS_CLOCK = ("using Clock = std::chrono::steady_clock; auto t = Clock::" +
               "now();\n")
PY_CLOCK = "t = time." + "time()\n"
TS_SLEEP = "await new Promise(r => set" + "Timeout(r, 150));\n"
TS_CLOCK = "const t = performance." + "now();\n"
FLAKY = "    flaky = " + "True,\n"
ATTEMPTS = "bazel test --flaky" + "_test_attempts=3 //...\n"

NODE_BUILD = 'talos_cc_node(\n    name = "node",\n)\n'
# The integration test rule a reviewed `talOS/launcher/launcher_test.cc`
# line's lane is checked against.
LAUNCHER_BUILD = {"talOS/launcher/BUILD": (
    'cc_test(\n    name = "launcher_test",\n'
    '    srcs = ["launcher_test.cc"],\n'
    '    tags = ["integration"],\n)\n')}
PY_NODE_BUILD = 'talos_py_node(\n    name = "node",\n)\n'

# Node-only wall-clock and randomness snippets (built by concatenation so this
# file holds no hit of its own).
CLOCK_GETTIME = "clock_" + "gettime(CLOCK_MONOTONIC, &ts);\n"
GETTIMEOFDAY = "get" + "timeofday(&tv, nullptr);\n"
POLLER_NOW = "auto t = talos::event::Poller::" + "now();\n"
POLLER_ALIAS = ("using P = talos::event::Poller; auto t = P::" + "now();\n")
STD_TIME = "auto t = std::" + "time(nullptr);\n"
PY_MONOTONIC_NS = "t = time." + "monotonic_ns()\n"
PY_TIME_NS = "t = time." + "time_ns()\n"
PY_PERF_COUNTER = "t = time." + "perf_counter()\n"
PY_PERF_COUNTER_NS = "t = time." + "perf_counter_ns()\n"
PY_PROCESS_TIME = "t = time." + "process_time()\n"
PY_DATETIME_NOW = "t = datetime." + "now()\n"
PY_DATETIME_UTCNOW = "t = datetime." + "utcnow()\n"
PY_FROM_TIME = "from " + "time import monotonic_ns\n"
PY_IMPORT_TIME = "import " + "time as wall_clock\n"

STD_RAND = "int x = std::" + "rand();\n"
BARE_RAND = "int x = " + "rand();\n"
STD_MT19937 = "std::" + "mt19937 rng{42};\n"
STD_MT19937_64 = "std::" + "mt19937_64 rng{42};\n"
STD_DEFAULT_RNG = "std::" + "default_random_engine rng{42};\n"
STD_MINSTD_RAND = "std::" + "minstd_rand rng{42};\n"
PY_RANDOM_CALL = "x = random." + "random()\n"
PY_NP_RANDOM = "x = np.random." + "rand()\n"
PY_IMPORT_RANDOM = "import " + "random\n"
PY_FROM_RANDOM = "from " + "random import randint\n"
PY_URANDOM = "b = os." + "urandom(8)\n"
PY_SECRETS = "b = secrets." + "token_bytes(8)\n"

# Node-only blocking I/O and lock snippets (REQ-RT-17; deterministic update loop).
STD_COUT = "std::" + "cout << 1;\n"
STD_CERR = "std::" + "cerr << 1;\n"
STD_CLOG = "std::" + "clog << 1;\n"
STD_CIN = "std::" + "cin >> x;\n"
BARE_PRINTF = "prin" + 'tf("%d\\n", x);\n'
STD_PRINTF = "std::prin" + 'tf("%d\\n", x);\n'
GLOBAL_PRINTF = "::prin" + 'tf("%d\\n", x);\n'
STD_FPRINTF = "std::fprin" + 'tf(stderr, "%s\\n", msg);\n'
BARE_PUTS = "pu" + 'ts("hi");\n'
BARE_FOPEN = "FILE* f = fo" + 'pen("a.txt", "r");\n'
STD_IFSTREAM = "std::if" + 'stream in("a.txt");\n'
STD_OFSTREAM = "std::of" + 'stream out("a.txt");\n'
STD_FSTREAM = "std::f" + 'stream io("a.txt");\n'
POSIX_SOCKET = "int fd = sock" + "et(AF_INET, SOCK_DGRAM, 0);\n"
POSIX_GLOBAL_SOCKET = "int fd = ::sock" + "et(AF_INET, SOCK_DGRAM, 0);\n"
POSIX_BIND = "bi" + "nd(fd, addr, len);\n"
POSIX_LISTEN = "list" + "en(fd, 5);\n"
POSIX_ACCEPT = "acc" + "ept(fd, nullptr, nullptr);\n"
POSIX_CONNECT = "conn" + "ect(fd, addr, len);\n"
POSIX_SENDTO = "send" + "to(fd, buf, n, 0, addr, len);\n"
POSIX_RECVFROM = "recv" + "from(fd, buf, n, 0, addr, &len);\n"

PY_PRINT = "pri" + 'nt("hi")\n'
PY_OPEN = "f = op" + 'en("a.txt")\n'
PY_FSTRING_OPEN = 's = f"{op' + "en('a.txt')}\"\n"
PY_IMPORT_SOCKET = "import " + "socket\n"
PY_IMPORT_URLLIB = "import " + "urllib.request\n"
PY_IMPORT_REQUESTS = "import " + "requests\n"
PY_IMPORT_SUBPROCESS = "import " + "subprocess\n"
PY_IMPORT_LOGGING = "import " + "logging\n"
PY_IMPORT_MULTI_LOGGING = "import os, " + "logging as log\n"
PY_FROM_SOCKET = "from " + "socket import AF_INET\n"
PY_FROM_URLLIB = "from " + "urllib.request import urlopen\n"
PY_FROM_REQUESTS = "from " + "requests import get\n"
PY_FROM_SUBPROCESS = "from " + "subprocess import run\n"
PY_FROM_LOGGING = "from " + "logging import getLogger\n"

STD_MUTEX = "std::" + "mutex mu_;\n"
STD_SHARED_MUTEX = "std::" + "shared_mutex mu_;\n"
STD_RECURSIVE_MUTEX = "std::" + "recursive_mutex mu_;\n"
STD_LOCK_GUARD = "std::" + "lock_guard<int> lk(mu_);\n"
STD_UNIQUE_LOCK = "std::" + "unique_lock<int> lk(mu_);\n"
STD_SCOPED_LOCK = "std::" + "scoped_lock lk(mu_);\n"
STD_CONDVAR = "std::" + "condition_variable cv_;\n"
PTHREAD_LOCK = "pthread_" + "mutex_lock(&mu_);\n"

PY_THREADING_LOCK = "mu = threading." + "Lock()\n"
PY_THREADING_RLOCK = "mu = threading." + "RLock()\n"
PY_THREADING_SEMAPHORE = "sem = threading." + "Semaphore(1)\n"
PY_THREADING_CONDITION = "cv = threading." + "Condition()\n"
PY_FROM_THREADING_LOCK = "from threading import " + "Lock\n"
PY_FROM_THREADING_MULTI = "from threading import Event, " + "RLock\n"


def lint(files, allowlist="", frozen=None):
    """Lints in-memory `files`; `frozen`, {(path, kind): count}, becomes the
    tree's frozen baseline file (none by default)."""
    out = io.StringIO()
    if frozen is not None:
        files = {**files, engine.FROZEN: "".join(
            f"{path} {kind} {count}\n"
            for (path, kind), count in frozen.items())}
    failures = engine.lint(sorted(files), files.get, allowlist, out)
    return failures, out.getvalue()
