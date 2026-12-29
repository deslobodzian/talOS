"""talos::introspect::LockDirectory and LockFilePath
(talOS/introspection/lock_file.h), for Python tools and tests that take or
remove a session's lock files.

Held to the C++ header by //talOS/introspection:lock_file_test.
"""

import os
from pathlib import Path
import sys
import tempfile

from talOS.memory.shm_name import shm_name


def lock_directory(env=None, *, namespace=None):
    """The directory lock files live in (introspect::LockDirectory).

    When `namespace` is None, reads `TALOS_SHM_NAMESPACE` and `TEST_TMPDIR`
    from `env` (default `os.environ`) with C++'s exact precedence: a non-empty
    `TEST_TMPDIR` is used only when `TALOS_SHM_NAMESPACE` is unset. Passing an
    explicit `namespace` string represents a process whose
    `TALOS_SHM_NAMESPACE` is set to that value (so `TEST_TMPDIR` is bypassed).
    """
    if namespace is None:
        source = os.environ if env is None else env
        if source.get("TALOS_SHM_NAMESPACE") is None:
            test_tmpdir = source.get("TEST_TMPDIR")
            if test_tmpdir:
                return Path(test_tmpdir)
    if sys.platform == "win32":
        return Path(tempfile.gettempdir())
    if sys.platform.startswith("linux") and os.path.isdir("/dev/shm"):
        return Path("/dev/shm")
    return Path("/tmp")


def lock_file_path(topic, namespace=None, *, env=None):
    """introspect::LockFilePath(ShmObjectName(topic)) as a Path.

    When `namespace` is None, derives both directory and namespace from `env`
    (default `os.environ`) via `TALOS_SHM_NAMESPACE` / `TEST_TMPDIR`. When
    `namespace` is a string, derives the path for a process run with
    `TALOS_SHM_NAMESPACE=<namespace>`.
    """
    if namespace is None:
        source = os.environ if env is None else env
        ns = source.get("TALOS_SHM_NAMESPACE")
        if ns is None:
            ns = source.get("TEST_TMPDIR") or ""
    else:
        ns = namespace
    directory = lock_directory(env=env, namespace=namespace)
    mapped = shm_name(topic, ns).lstrip("/")
    return directory / f"talos-{mapped}.lock"
