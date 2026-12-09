"""Launcher POSIX session-lock coordination and UDP port availability checks.

Leaf module of `tools/rio_loop`: depends only on `talOS.introspection.lock_file`
and the Python standard library. Holds the launcher's session lock across
scenarios so topics are never shared with an ending or concurrent session, and
refuses to start if UDP ports 5802/5803 are already bound.
"""

import fcntl
import os
import signal
import socket
import struct
import sys
from pathlib import Path

try:
    from talOS.introspection.lock_file import lock_file_path
except ImportError:  # run as python3 tools/test_rio_in_the_loop.py
    _repo_root = str(Path(__file__).resolve().parents[2])
    if _repo_root not in sys.path:
        sys.path.append(_repo_root)
    from talOS.introspection.lock_file import lock_file_path

# The launcher's session lock (talOS/launcher/session_lock.h
# kSessionLockName) and its lock files' mode (talOS/introspection/
# lock_file.h kLockFileMode). An ending session holds the lock for a
# fraction of a second past its members' exit; past this bound a running
# session holds it.
SESSION_LOCK_NAME = "/talos_session"
LOCK_FILE_MODE = 0o666
SESSION_LOCK_SECONDS = 30
_OPEN_LOCK_RETRIES = 100


def check_ports(ports=(5802, 5803)):
    """Refuse to run if another gateway or bridge holds the demo's ports."""
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(("0.0.0.0", port))
            except OSError as error:
                raise RuntimeError(
                    f"UDP port {port} is taken ({error.strerror}): another "
                    "gateway, bridge or sim.sh is running") from None


class _SessionLockWaitExpired(Exception):
    pass


def _session_lock_wait_expired(_signum, _frame):
    raise _SessionLockWaitExpired


def session_lock_path():
    """The launcher's session lock file in this process's namespace.

    Delegates to talOS/introspection/lock_file.py (`lock_file_path`), matching
    talOS/introspection/lock_file.h LockDirectory and LockFilePath and
    talOS/launcher/session_lock.h kSessionLockName. Held to C++ by
    //talOS/introspection:lock_file_test and to the launcher by
    test_rio_in_the_loop_test.
    """
    return lock_file_path(SESSION_LOCK_NAME)


def _open_lock_file(path):
    """introspect::OpenLockFile(path, O_RDWR): an existing file opened
    without O_CREAT (fs.protected_regular), else created exclusively.
    Returns (fd, created)."""
    flags = os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW
    for _ in range(_OPEN_LOCK_RETRIES):
        created = False
        try:
            fd = os.open(path, flags)
        except FileNotFoundError:
            try:
                fd = os.open(path, flags | os.O_CREAT | os.O_EXCL,
                             LOCK_FILE_MODE)
                created = True
            except FileExistsError:
                continue
        status = os.fstat(fd)
        if status.st_uid == os.geteuid() and (
                status.st_mode & 0o7777) != LOCK_FILE_MODE:
            os.fchmod(fd, LOCK_FILE_MODE)
        return fd, created
    raise RuntimeError(f"cannot open the session lock {path}")


def _lock_file_is_current(fd, path):
    """introspect::LockFileIsCurrent: True while `path` names `fd`'s inode."""
    held = os.fstat(fd)
    try:
        named = os.lstat(path)
    except FileNotFoundError:
        return False
    return (held.st_dev, held.st_ino) == (named.st_dev, named.st_ino)


class SessionLock:
    """Held launcher session lock.

    Closing releases the POSIX record lock; when this process created the lock
    file under TALOS_SHM_NAMESPACE and the path still names the locked inode,
    the file is unlinked before closing so namespaced runs do not accumulate
    lock files in /dev/shm or /tmp.
    """

    def __init__(self, fd, path, *, created, unlink_on_close):
        self.fd = fd
        self.path = path
        self.created = created
        self._unlink_on_close = unlink_on_close

    def close(self):
        if self.fd < 0:
            return
        fd, self.fd = self.fd, -1
        try:
            if self._unlink_on_close and _lock_file_is_current(fd, self.path):
                self.path.unlink(missing_ok=True)
        finally:
            os.close(fd)

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()


def _lock_holder(fd):
    """The pid holding a write-conflicting record lock on fd's file, or
    None (F_GETLK)."""
    if sys.platform == "darwin":
        layout = struct.Struct("@qqihh")  # start, len, pid, type, whence
        query = layout.pack(0, 0, 0, fcntl.F_WRLCK, os.SEEK_SET)
        _, _, pid, kind, _ = layout.unpack(
            fcntl.fcntl(fd, fcntl.F_GETLK, query))
    else:
        layout = struct.Struct("@hhqqi")  # type, whence, start, len, pid
        query = layout.pack(fcntl.F_WRLCK, os.SEEK_SET, 0, 0, 0)
        kind, _, _, _, pid = layout.unpack(
            fcntl.fcntl(fd, fcntl.F_GETLK, query))
    return None if kind == fcntl.F_UNLCK else pid


def hold_session_lock(bound_s=SESSION_LOCK_SECONDS):
    """Wait for this namespace's launcher session to end, then hold its lock.

    Free UDP ports do not mean the session is over: its members have exited,
    but its launcher unlinks the session's topic segments after its final
    manifest and only then releases this lock. A run started in between
    attaches its node and bridge to those segments, and the target lane that
    send_target opens after the unlink is a new segment the node never sees.
    Held for the run, the lock also makes a launcher started meanwhile
    refuse rather than replace the run's topics.

    The launcher's lock: a POSIX record lock (fcntl, which fcntl.lockf is)
    on the whole file, released when this process exits. Taken on the file
    the path still names, since a namespaced launcher unlinks the file
    before it releases it. Returns a SessionLock context manager (removing a
    lock file it created under TALOS_SHM_NAMESPACE on close); fails after
    bound_s naming the holder's pid.
    """
    path = session_lock_path()
    unlink_on_close = bool(os.environ.get("TALOS_SHM_NAMESPACE"))
    previous = signal.signal(signal.SIGALRM, _session_lock_wait_expired)
    signal.setitimer(signal.ITIMER_REAL, bound_s)
    fd = -1
    try:
        while True:
            fd, created = _open_lock_file(path)
            fcntl.lockf(fd, fcntl.LOCK_EX)
            # introspect::LockFileIsCurrent; when it is not, lock anew.
            if _lock_file_is_current(fd, path):
                signal.setitimer(signal.ITIMER_REAL, 0)
                fd, locked = -1, fd
                return SessionLock(
                    locked,
                    path,
                    created=created,
                    unlink_on_close=unlink_on_close and created,
                )
            os.close(fd)
            fd = -1
    except _SessionLockWaitExpired:
        holder = _lock_holder(fd) if fd >= 0 else None
        raise RuntimeError(
            f"a launcher session (pid {holder if holder else 'unknown'}) "
            f"has held this shared-memory namespace's session lock ({path}) "
            f"for {bound_s} s: stop it first; this run's topics would be "
            f"replaced or unlinked under it") from None
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)
        if fd >= 0:
            os.close(fd)
