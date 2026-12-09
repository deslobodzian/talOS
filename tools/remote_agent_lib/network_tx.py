"""Transactional static Ethernet and hostname changes with timed rollback.

Pending 0600 transaction tokens live in an unbrowsable root-owned 0711
directory (`NET_TX_DIR`), the rollback script lives in a 0700 root-only
subdirectory and is launched under `python3 -I`, and non-root `confirm-network`
writes its ack inside the robot user's `~/.cache/talos/net_ack`.

Strictly Python 3.9 stdlib syntax.
"""

import json
import os
import secrets
import stat
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional

from . import common, host, parsers

NET_TX_DIR = os.environ.get("TALOS_NET_TX_DIR", "/var/db/talos")
NET_RECOVER_AGENT = os.environ.get("TALOS_NET_RECOVER_AGENT", "")

MAX_FQDN_LEN = 253
MAX_COMPUTER_NAME_LEN = 255
MAX_ACK_BYTES = 256
ROLLBACK_POLL_INTERVAL_S = 0.25
DEFAULT_ROLLBACK_TIMEOUT_S = 45
MAX_ROLLBACK_TIMEOUT_S = 300
DEFAULT_APPLY_DELAY_S = 2
MAX_APPLY_DELAY_S = 15


def _ensure_secure_net_tx_dir(tx_dir: Optional[str] = None, mode: int = 0o711) -> str:
    """Ensure a root-owned network tx directory exists without symlinks.

    Default `NET_TX_DIR` uses mode 0711 (unbrowsable by non-root while allowing
    `os.lstat` on an exact unguessable CSPRNG pending token); the rollback agent
    subdirectory uses mode 0700 (root-only).
    """
    root = tx_dir or NET_TX_DIR
    if os.path.lexists(root):
        st = os.lstat(root)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
            raise RuntimeError(f"refusing non-directory network tx dir {root}")
        if os.geteuid() == 0 and st.st_uid != 0:
            raise RuntimeError(f"refusing non-root network tx dir {root} (uid={st.st_uid})")
        os.chmod(root, mode)
    else:
        os.makedirs(root, mode=mode, exist_ok=True)
        os.chmod(root, mode)
        st = os.lstat(root)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
            raise RuntimeError(f"refusing non-directory network tx dir {root}")
        if os.geteuid() == 0 and st.st_uid != 0:
            raise RuntimeError(f"refusing non-root network tx dir {root} (uid={st.st_uid})")
    return root


def _net_tx_path(tx_id: str, tx_dir: Optional[str] = None) -> str:
    if not common.TX_ID_RE.match(tx_id):
        raise ValueError(f"invalid tx_id {tx_id!r}")
    return os.path.join(tx_dir or NET_TX_DIR, f"talos_net_tx_{tx_id}.pending")


def _net_ack_dir(user: str) -> str:
    return os.path.join(host.user_home_dir(user), ".cache", "talos", "net_ack")


def _net_ack_path(tx_id: str, user: str) -> str:
    if not common.TX_ID_RE.match(tx_id):
        raise ValueError(f"invalid tx_id {tx_id!r}")
    return os.path.join(_net_ack_dir(user), f"talos_net_tx_{tx_id}.ack")


def _net_recover_agent_path(tx_dir: Optional[str] = None) -> str:
    if NET_RECOVER_AGENT:
        return NET_RECOVER_AGENT
    return os.path.join(tx_dir or NET_TX_DIR, "agent", "net_recover_agent.py")


def _stage_net_recover_agent(tx_dir: Optional[str] = None) -> str:
    """Stage the standalone rollback helper inside a root-owned 0700 subdirectory."""
    dest = _net_recover_agent_path(tx_dir)
    dest_dir = os.path.dirname(dest)
    _ensure_secure_net_tx_dir(dest_dir, mode=0o700)
    if os.path.lexists(dest):
        st = os.lstat(dest)
        if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
            raise RuntimeError(f"refusing non-regular rollback agent path {dest}")
    src_text = common.get_standalone_source()
    tmp_path = f"{dest}.tmp.{secrets.token_hex(4)}"
    flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_NOFOLLOW", 0)
    fd = os.open(tmp_path, flags, 0o700)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            fd = -1
            f.write(src_text)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp_path, 0o700)
        os.replace(tmp_path, dest)
    except Exception:
        if fd >= 0:
            os.close(fd)
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise
    return dest


def _setmanual_argv(iface: str, ip: str, mask: str, router: str) -> List[str]:
    argv = ["networksetup", "-setmanual", iface, ip, mask]
    if router:
        argv.append(router)
    return argv


def _restore_network_state(iface: str, prev_net: Dict[str, Any], prev_host: Dict[str, Any],
                           restore_net: bool = True, restore_host: bool = True) -> None:
    if restore_net:
        if prev_net.get("mode") == "manual" and prev_net.get("ip"):
            common.run_cmd(_setmanual_argv(iface, prev_net["ip"], prev_net.get("mask") or "255.255.255.0",
                                           prev_net.get("router") or ""))
        elif prev_net.get("mode") == "dhcp":
            common.run_cmd(["networksetup", "-setdhcp", iface])
    if restore_host:
        for k in ("ComputerName", "LocalHostName", "HostName"):
            if prev_host.get(k):
                common.run_cmd(["scutil", "--set", k, prev_host[k]])


def _validate_prev_hostname_value(val: str, field: str) -> str:
    """Allow single-label or dotted RFC-1123 FQDNs (e.g. Mac-mini.local) for prior HostName."""
    if not val or len(val) > MAX_FQDN_LEN or val.startswith("-") or val.startswith(".") or val.endswith("."):
        raise ValueError(f"invalid {field} {val!r}")
    for label in val.split("."):
        if not common.HOSTNAME_RE.match(label):
            raise ValueError(f"invalid {field} {val!r}")
    return val


def _validate_prev_host(prev_host: Any) -> Dict[str, str]:
    if not isinstance(prev_host, dict):
        raise ValueError("prev_host must be an object")
    out: Dict[str, str] = {}
    for k in ("LocalHostName", "HostName"):
        v = str(prev_host.get(k) or "")
        if v:
            out[k] = _validate_prev_hostname_value(v, f"prev_host.{k}")
    cn = str(prev_host.get("ComputerName") or "")
    if cn:
        if len(cn) > MAX_COMPUTER_NAME_LEN or cn.startswith("-") or any(c in cn for c in ("\n", "\r", "\0")):
            raise ValueError(f"invalid prev_host.ComputerName {cn!r}")
        out["ComputerName"] = cn
    return out


def _clean_net_placeholder(val: Any) -> str:
    s = str(val or "").strip()
    if s.lower() in ("", "none", "(null)"):
        return ""
    return s


def _validate_prev_net(prev_net: Any) -> Dict[str, Any]:
    if not isinstance(prev_net, dict):
        raise ValueError("prev_net must be an object")
    mode = str(prev_net.get("mode") or "unknown")
    if mode not in ("manual", "dhcp", "unknown"):
        raise ValueError(f"invalid prev_net.mode {mode!r}")
    out: Dict[str, Any] = {"mode": mode, "ip": "", "mask": "", "router": ""}
    ip_s = _clean_net_placeholder(prev_net.get("ip"))
    mask_s = _clean_net_placeholder(prev_net.get("mask"))
    router_s = _clean_net_placeholder(prev_net.get("router"))
    if mode == "manual":
        if ip_s:
            out["ip"] = common.validate_ipv4_host(ip_s, "prev_net.ip")
        if mask_s:
            out["mask"] = common.validate_netmask(mask_s)
        if router_s:
            out["router"] = common.validate_ipv4_host(router_s, "prev_net.router")
    else:
        # Under DHCP/unknown, rollback calls `-setdhcp`; retain valid IPv4 fields if present
        # and ignore non-IPv4 placeholders (e.g. link-local or '(null)').
        if ip_s:
            try:
                out["ip"] = common.validate_ipv4_host(ip_s, "prev_net.ip")
            except ValueError:
                pass
        if mask_s:
            try:
                out["mask"] = common.validate_netmask(mask_s)
            except ValueError:
                pass
        if router_s:
            try:
                out["router"] = common.validate_ipv4_host(router_s, "prev_net.router")
            except ValueError:
                pass
    return out


def _read_and_validate_tx_token(token_path: str) -> Optional[Dict[str, Any]]:
    try:
        st_stat = os.lstat(token_path)
    except OSError:
        return None
    if stat.S_ISLNK(st_stat.st_mode) or not stat.S_ISREG(st_stat.st_mode):
        common.log(f"refusing non-regular network tx token {token_path}")
        return None
    if os.geteuid() == 0:
        if st_stat.st_uid != 0:
            common.log(f"refusing non-root network tx token {token_path} (uid={st_stat.st_uid})")
            return None
        if (st_stat.st_mode & 0o077) != 0:
            common.log(f"refusing group/world-accessible network tx token {token_path}")
            return None
    try:
        fd = os.open(token_path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
        with os.fdopen(fd, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError) as exc:
        common.log(f"unreadable network tx token {token_path}: {exc}")
        return None
    if not isinstance(data, dict):
        common.log(f"invalid non-object network tx token {token_path}")
        return None

    tx_id = str(data.get("tx_id") or "")
    if not common.TX_ID_RE.match(tx_id):
        common.log(f"refusing network tx token {token_path} with invalid tx_id {tx_id!r}")
        return None
    base = os.path.basename(token_path)
    if base.startswith("talos_net_tx_") and base.endswith(".pending"):
        stem = base[len("talos_net_tx_"):-len(".pending")]
        if stem != tx_id:
            common.log(f"refusing network tx token {token_path}: filename tx_id {stem!r} != {tx_id!r}")
            return None

    try:
        user = common.validate_user(str(data.get("user") or ""))
        iface = common.validate_interface(str(data.get("iface") or ""))
        prev_net = _validate_prev_net(data.get("prev_net") or {})
        prev_host = _validate_prev_host(data.get("prev_host") or {})
        ack_path = _net_ack_path(tx_id, user)
    except ValueError as exc:
        common.log(f"refusing invalid network tx token {token_path}: {exc}")
        return None

    return {
        "tx_id": tx_id,
        "user": user,
        "ack_path": ack_path,  # Derived deterministically from (user, tx_id); never read from JSON.
        "iface": iface,
        "prev_net": prev_net,
        "prev_host": prev_host,
        "want_net": data.get("want_net") if isinstance(data.get("want_net"), dict) else {},
        "want_host": str(data.get("want_host") or ""),
    }


def _open_verified_net_ack_dir(user: str) -> Optional[int]:
    """Traverse `~user/.cache/talos/net_ack` with O_NOFOLLOW + uid checks; return dir_fd or None."""
    if not user:
        return None
    expected_uid: Optional[int] = None
    if os.geteuid() == 0:
        try:
            expected_uid = host.user_uid(user)
        except KeyError:
            return None
    home = os.path.abspath(host.user_home_dir(user))
    dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
    cur_fd = -1
    try:
        cur_fd = common._open_dir_nofollow(home)
        for seg in (".cache", "talos", "net_ack"):
            nxt_fd = os.open(seg, dir_flags, dir_fd=cur_fd)
            os.close(cur_fd)
            cur_fd = nxt_fd
            fst = os.fstat(cur_fd)
            if not stat.S_ISDIR(fst.st_mode):
                return None
            if expected_uid is not None and fst.st_uid != expected_uid:
                return None
        fd_out = cur_fd
        cur_fd = -1
        return fd_out
    except OSError:
        return None
    finally:
        if cur_fd >= 0:
            os.close(cur_fd)


def _tx_is_confirmed(token_path: str, ack_path: str, tx_id: str, user: str = "") -> bool:
    if not os.path.lexists(token_path):
        return True
    if not ack_path or not tx_id or not user:
        return False
    expected_uid: Optional[int] = None
    if os.geteuid() == 0:
        try:
            expected_uid = host.user_uid(user)
        except KeyError:
            return False
    ack_dir_fd = _open_verified_net_ack_dir(user)
    if ack_dir_fd is None:
        return False
    fd = -1
    try:
        name = os.path.basename(ack_path)
        flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0)
        fd = os.open(name, flags, dir_fd=ack_dir_fd)
        fst = os.fstat(fd)
        if not stat.S_ISREG(fst.st_mode):
            return False
        if (fst.st_mode & 0o022) != 0:
            return False
        if fst.st_size > MAX_ACK_BYTES:
            return False
        if expected_uid is not None and fst.st_uid != expected_uid:
            return False
        raw = os.read(fd, MAX_ACK_BYTES)
        return raw.decode("utf-8", "replace").strip() == tx_id
    except OSError:
        return False
    finally:
        if fd >= 0:
            os.close(fd)
        os.close(ack_dir_fd)


def _cleanup_tx_files(token_path: str, ack_path: str = "", user: str = "") -> None:
    if token_path:
        try:
            os.unlink(token_path)
        except OSError:
            pass
    if ack_path and user:
        ack_dir_fd = _open_verified_net_ack_dir(user)
        if ack_dir_fd is not None:
            try:
                name = os.path.basename(ack_path)
                st = common._stat_in_dir_nofollow(ack_dir_fd, name)
                if st is not None and stat.S_ISREG(st.st_mode):
                    os.unlink(name, dir_fd=ack_dir_fd)
            except OSError:
                pass
            finally:
                os.close(ack_dir_fd)


def _run_rollback_timer(token_path: str, delay_s: int) -> int:
    if not os.path.lexists(token_path):
        return 0
    st = _read_and_validate_tx_token(token_path)
    if st is None:
        return 1
    ack_path = st["ack_path"]
    tx_id = st["tx_id"]
    user = st["user"]
    deadline = time.monotonic() + max(0, delay_s)
    while True:
        if _tx_is_confirmed(token_path, ack_path, tx_id, user=user):
            _cleanup_tx_files(token_path, ack_path, user=user)
            return 0
        rem = deadline - time.monotonic()
        if rem <= 0:
            break
        time.sleep(min(ROLLBACK_POLL_INTERVAL_S, rem))
    if _tx_is_confirmed(token_path, ack_path, tx_id, user=user):
        _cleanup_tx_files(token_path, ack_path, user=user)
        return 0
    _restore_network_state(st["iface"], st.get("prev_net") or {}, st.get("prev_host") or {})
    _cleanup_tx_files(token_path, ack_path, user=user)
    return 0


def _run_commit_network(token_path: str, apply_delay_s: int, rollback_timeout_s: int) -> int:
    """Apply static Ethernet/hostname after apply-network returns its JSON result, then auto-rollback unless confirmed."""
    if apply_delay_s > 0:
        time.sleep(apply_delay_s)
    if not os.path.lexists(token_path):
        return 0
    st = _read_and_validate_tx_token(token_path)
    if st is None:
        return 1
    iface = st["iface"]
    prev_net = st.get("prev_net") or {}
    prev_host = st.get("prev_host") or {}
    want_net = st.get("want_net") or {}
    want_host = str(st.get("want_host") or "")
    ack_path = st["ack_path"]
    user = st["user"]

    host_dirty = False
    if want_host:
        want_host = common.validate_hostname(want_host)
        for k in ("ComputerName", "LocalHostName", "HostName"):
            p = common.run_cmd(["scutil", "--set", k, want_host])
            if p.returncode != 0:
                if host_dirty:
                    _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
                _cleanup_tx_files(token_path, ack_path, user=user)
                return 1
            host_dirty = True
    if want_net.get("ip"):
        w_ip = common.validate_ipv4_host(str(want_net["ip"]), "want_net.ip")
        w_mask = common.validate_netmask(str(want_net.get("mask") or "255.255.255.0"))
        w_router = common.validate_ipv4_host(str(want_net["router"]), "want_net.router") if want_net.get("router") else ""
        p = common.run_cmd(_setmanual_argv(iface, w_ip, w_mask, w_router))
        if p.returncode != 0:
            if host_dirty:
                _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
            _cleanup_tx_files(token_path, ack_path, user=user)
            return 1
    return _run_rollback_timer(token_path, rollback_timeout_s)


def _write_net_ack_local(home: str, ack_dir: str, ack_path: str, tx_id: str) -> None:
    home_abs = os.path.abspath(home)
    ack_dir_abs = os.path.abspath(ack_dir)
    common._ensure_no_symlink_components_under(home_abs, ack_dir_abs, leaf_mode=0o700, ancestor_mode=0o755)
    dir_fd = common._open_dir_nofollow(ack_dir_abs)
    try:
        name = os.path.basename(ack_path)
        st0 = common._stat_in_dir_nofollow(dir_fd, name)
        if st0 is not None and (stat.S_ISLNK(st0.st_mode) or not stat.S_ISREG(st0.st_mode)):
            raise RuntimeError(f"refusing symlink or non-regular ack file {ack_path}")
        flags = os.O_CREAT | os.O_WRONLY | os.O_TRUNC | getattr(os, "O_NOFOLLOW", 0)
        fd = os.open(name, flags, 0o600, dir_fd=dir_fd)
        try:
            fst = os.fstat(fd)
            if not stat.S_ISREG(fst.st_mode):
                raise RuntimeError(f"refusing non-regular ack file {ack_path}")
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                fd = -1
                f.write(tx_id + "\n")
                f.flush()
                os.fsync(f.fileno())
        finally:
            if fd >= 0:
                os.close(fd)
    finally:
        os.close(dir_fd)


def verb_apply_network(req: Dict[str, Any]) -> Dict[str, Any]:
    """Transactional static Ethernet + hostname with detached timed rollback and non-root confirmation."""
    sysname = host.host_os()
    if sysname != "Darwin":
        return {"ok": True, "unmanaged": True, "detail": "static network configuration is not managed on Linux yet"}

    user = host.resolve_robot_user(req)
    iface = common.validate_interface(req.get("interface") or "Ethernet")
    want_ip = common.validate_ipv4_host(req["ip"], "ip") if req.get("ip") else ""
    want_mask = common.validate_netmask(req.get("mask") or "255.255.255.0") if want_ip else ""
    want_router = common.validate_ipv4_host(req["router"], "router") if (want_ip and req.get("router")) else ""
    want_host = common.validate_hostname(req["hostname"]) if req.get("hostname") else ""
    tx_id = str(req.get("tx_id") or "")
    timeout_s = int(req.get("rollback_timeout_s") or DEFAULT_ROLLBACK_TIMEOUT_S)
    if timeout_s < 1 or timeout_s > MAX_ROLLBACK_TIMEOUT_S:
        raise ValueError(f"invalid rollback_timeout_s {timeout_s}")
    raw_delay = req.get("apply_delay_s")
    apply_delay_s = DEFAULT_APPLY_DELAY_S if raw_delay is None else int(raw_delay)
    if apply_delay_s < 0 or apply_delay_s > MAX_APPLY_DELAY_S:
        raise ValueError(f"invalid apply_delay_s {apply_delay_s}")

    _ensure_secure_net_tx_dir(mode=0o711)
    token_path = _net_tx_path(tx_id)
    ack_path = _net_ack_path(tx_id, user)

    # Check service exists and is enabled.
    svcs = parsers.parse_network_services(common.run_cmd(["networksetup", "-listallnetworkservices"]).stdout)
    if want_ip and svcs.get(iface) != "enabled":
        return {"ok": False, "error": f"network service {iface!r} is {svcs.get(iface, 'missing')}"}

    raw_prev_net = parsers.parse_networksetup_getinfo(common.run_cmd(["networksetup", "-getinfo", iface]).stdout)
    raw_prev_host = {
        "ComputerName": common.run_cmd(["scutil", "--get", "ComputerName"]).stdout.strip(),
        "LocalHostName": common.run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip(),
        "HostName": common.run_cmd(["scutil", "--get", "HostName"]).stdout.strip(),
    }
    # Validate prior state up front so detached _commit-network / _rollback-network
    # can never fail token validation after apply-network returns ok=True.
    prev_net = _validate_prev_net(raw_prev_net)
    prev_host = _validate_prev_host(raw_prev_host)

    already_ok = True
    router_ok = (not want_router) or (prev_net["router"] == want_router)
    if want_ip and not (
        prev_net["mode"] == "manual"
        and prev_net["ip"] == want_ip
        and prev_net["mask"] == want_mask
        and router_ok
    ):
        already_ok = False
    if want_host and not (prev_host.get("LocalHostName") == want_host and prev_host.get("HostName") == want_host):
        already_ok = False
    if already_ok:
        return {"ok": True, "changed": False, "tx_id": tx_id, "previous": prev_net}

    # Stage root-owned rollback helper BEFORE creating the pending tx or mutating network.
    script_path = ""
    if not req.get("no_rollback_timer"):
        try:
            script_path = _stage_net_recover_agent()
        except (OSError, RuntimeError) as exc:
            return {
                "ok": False,
                "error": f"refusing to apply network changes: failed to stage rollback recovery script: {exc}",
            }

    # Create exclusive root-owned pending token (mode 0600, O_NOFOLLOW).
    flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        fd = os.open(token_path, flags, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({
                "tx_id": tx_id,
                "user": user,
                "iface": iface,
                "prev_net": prev_net,
                "prev_host": prev_host,
                "want_net": {"ip": want_ip, "mask": want_mask, "router": want_router},
                "want_host": want_host,
            }, f)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(token_path, 0o600)
    except Exception:
        _cleanup_tx_files(token_path)
        raise

    if apply_delay_s > 0:
        if not req.get("no_rollback_timer"):
            subprocess.Popen(
                [
                    sys.executable,
                    "-I",
                    script_path,
                    "_commit-network",
                    token_path,
                    str(apply_delay_s),
                    str(timeout_s),
                ],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        return {
            "ok": True,
            "changed": True,
            "deferred": True,
            "apply_delay_s": apply_delay_s,
            "tx_id": tx_id,
            "rollback_timeout_s": timeout_s,
            "previous": prev_net,
            "requested": {"iface": iface, "ip": want_ip, "mask": want_mask, "router": want_router, "hostname": want_host},
        }

    timer_proc = None
    if not req.get("no_rollback_timer"):
        timer_proc = subprocess.Popen(
            [sys.executable, "-I", script_path, "_rollback-network", token_path, str(timeout_s)],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )

    def _abort_tx(err_msg: str, host_dirty: bool) -> Dict[str, Any]:
        _cleanup_tx_files(token_path, ack_path, user=user)
        if timer_proc is not None:
            try:
                timer_proc.terminate()
            except OSError:
                pass
        if host_dirty:
            _restore_network_state(iface, prev_net, prev_host, restore_net=False, restore_host=True)
        return {"ok": False, "error": err_msg}

    host_dirty = False
    if want_host:
        for k in ("ComputerName", "LocalHostName", "HostName"):
            p = common.run_cmd(["scutil", "--set", k, want_host])
            if p.returncode != 0:
                return _abort_tx(f"scutil --set {k} failed: {p.stderr.strip()}", host_dirty)
            host_dirty = True
    if want_ip:
        p = common.run_cmd(_setmanual_argv(iface, want_ip, want_mask, want_router))
        if p.returncode != 0:
            return _abort_tx(f"networksetup -setmanual failed: {p.stderr.strip()}", host_dirty)

    return {
        "ok": True,
        "changed": True,
        "deferred": False,
        "apply_delay_s": 0,
        "tx_id": tx_id,
        "rollback_timeout_s": timeout_s,
        "previous": prev_net,
        "requested": {"iface": iface, "ip": want_ip, "mask": want_mask, "router": want_router, "hostname": want_host},
    }


def verb_confirm_network(req: Dict[str, Any]) -> Dict[str, Any]:
    """Confirm a pending network transaction WITHOUT requiring root/sudo."""
    tx_id = str(req.get("tx_id") or "")
    user = host.resolve_robot_user(req)
    token_path = _net_tx_path(tx_id)
    ack_dir = _net_ack_dir(user)
    ack_path = _net_ack_path(tx_id, user)
    iface = common.validate_interface(req.get("interface") or "Ethernet")
    actual = parsers.parse_networksetup_getinfo(common.run_cmd(["networksetup", "-getinfo", iface]).stdout)
    # NET_TX_DIR is root-owned 0o711 (unbrowsable) so non-root confirm can
    # stat an exact CSPRNG token_path without reading its 0600 contents;
    # both FileNotFoundError and PermissionError fail closed.
    try:
        st_tok = os.lstat(token_path)
        if stat.S_ISLNK(st_tok.st_mode) or not stat.S_ISREG(st_tok.st_mode):
            return {
                "ok": False,
                "confirmed": False,
                "error": f"transaction {tx_id} token is not a regular file",
                "actual": actual,
            }
    except FileNotFoundError:
        return {
            "ok": False,
            "confirmed": False,
            "error": f"transaction {tx_id} is not pending (unknown or already rolled back)",
            "actual": actual,
        }
    except PermissionError as exc:
        return {
            "ok": False,
            "confirmed": False,
            "error": f"cannot verify pending transaction {tx_id}: {exc}",
            "actual": actual,
        }
    want_ip = req.get("ip") or ""
    want_host = req.get("hostname") or ""
    matched = True
    if want_ip:
        matched = matched and (actual.get("mode") == "manual" and actual.get("ip") == want_ip)
    if want_host:
        lh = common.run_cmd(["scutil", "--get", "LocalHostName"]).stdout.strip()
        hn = common.run_cmd(["scutil", "--get", "HostName"]).stdout.strip()
        actual["LocalHostName"] = lh
        actual["HostName"] = hn
        matched = matched and (lh == want_host and hn == want_host)
    if not matched:
        return {
            "ok": False,
            "confirmed": False,
            "error": "actual network state does not match requested config; rollback remains armed",
            "actual": actual,
        }
    try:
        home = host.user_home_dir(user)
        if host._need_privilege_drop(user):
            host._run_as_dropped_user_op(
                user,
                "write-net-ack",
                {"user": user, "home": home, "ack_dir": ack_dir, "ack_path": ack_path, "tx_id": tx_id},
            )
        else:
            _write_net_ack_local(home, ack_dir, ack_path, tx_id)
    except (OSError, RuntimeError, ValueError) as exc:
        return {"ok": False, "confirmed": False, "error": f"failed to write confirmation ack: {exc}", "actual": actual}
    return {"ok": True, "confirmed": True, "actual": actual}
