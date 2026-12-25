"""Preloads ASan/TSan runtimes before Python loads instrumented C++ ctypes libs.

Bazel's `--incompatible_strict_action_env` strips external `LD_PRELOAD` and
`DYLD_INSERT_LIBRARIES`, and Python's uninstrumented `python3` binary cannot
initialize sanitizer runtimes inside `ctypes.CDLL` after process startup. This
helper inspects runfiles shared libraries for sanitizer `DT_NEEDED` /
`LC_LOAD_DYLIB` entries and, when needed, re-execs `sys.executable` once with
the matching runtime preloaded (`REQ-DEV-46`).
"""

import ctypes
import os
import re
import runpy
import struct
import subprocess
import sys

_ELF_MAGIC = b"\x7fELF"
_ELF_IDENT_BYTES = 16
_ELF_CLASS_32 = 1
_ELF_CLASS_64 = 2
_ELF_DATA_LSB = 1
_ELF_DATA_MSB = 2
_ELF64_EHDR_BYTES = 64
_ELF64_HDR_REST_BYTES = 48
_ELF64_HDR_UNPACK_BYTES = 42
_ELF64_PHENT_MIN_BYTES = 56
_ELF64_DYN_ENTRY_BYTES = 16
_ELF32_EHDR_BYTES = 52
_ELF32_HDR_REST_BYTES = 36
_ELF32_HDR_UNPACK_BYTES = 30
_ELF32_PHENT_MIN_BYTES = 32
_ELF32_DYN_ENTRY_BYTES = 8
_ELF_ET_EXEC = 2
_ELF_ET_DYN = 3
_ELF_PT_LOAD = 1
_ELF_PT_DYNAMIC = 2
_ELF_DT_NULL = 0
_ELF_DT_NEEDED = 1
_ELF_DT_STRTAB = 5
_ELF_DT_STRSZ = 10
_ELF_DT_AUXILIARY = 0x7FFFFFFD
_ELF_DT_FILTER = 0x7FFFFFFF
_ELF_PN_XNUM = 0xFFFF

_ASAN_LIB_RE = re.compile(r"^(?:libasan\.so(?:\.\d+)*|libclang_rt\.asan[^/]*\.(?:so|dylib))$")
_TSAN_LIB_RE = re.compile(r"^(?:libtsan\.so(?:\.\d+)*|libclang_rt\.tsan[^/]*\.(?:so|dylib))$")
_PRELOAD_GUARD_ENV = "TALOS_SANITIZER_PRELOADED"
# libasan looks up __cxa_throw once, as it starts, and aborts the first C++
# throw if no loaded library had it. python3 itself does not load libstdc++.
_LINUX_CXX_RUNTIME = "libstdc++.so.6"


def _elf_needed_libraries(path):
    """Returns DT_NEEDED names for an ELF shared library, or [] on non-ELF/error."""
    try:
        with open(path, "rb") as f:
            ident = f.read(_ELF_IDENT_BYTES)
            if len(ident) < _ELF_IDENT_BYTES or ident[:4] != _ELF_MAGIC:
                return []
            ei_class, ei_data, ei_version = ident[4], ident[5], ident[6]
            if (
                ei_class not in (_ELF_CLASS_32, _ELF_CLASS_64)
                or ei_data not in (_ELF_DATA_LSB, _ELF_DATA_MSB)
                or ei_version != 1
            ):
                return []
            endian = "<" if ei_data == _ELF_DATA_LSB else ">"
            is64 = ei_class == _ELF_CLASS_64
            f.seek(0, os.SEEK_END)
            file_size = f.tell()
            f.seek(_ELF_IDENT_BYTES)
            if is64:
                ehdr_size = _ELF64_EHDR_BYTES
                hdr = f.read(_ELF64_HDR_REST_BYTES)
                if len(hdr) < _ELF64_HDR_REST_BYTES:
                    return []
                (e_type, _, _, _, e_phoff, _, _, _, e_phentsize, e_phnum) = (
                    struct.unpack(endian + "HHIQQQIHHH", hdr[:_ELF64_HDR_UNPACK_BYTES])
                )
                min_phent = _ELF64_PHENT_MIN_BYTES
            else:
                ehdr_size = _ELF32_EHDR_BYTES
                hdr = f.read(_ELF32_HDR_REST_BYTES)
                if len(hdr) < _ELF32_HDR_REST_BYTES:
                    return []
                (e_type, _, _, _, e_phoff, _, _, _, e_phentsize, e_phnum) = (
                    struct.unpack(endian + "HHIIIIIHHH", hdr[:_ELF32_HDR_UNPACK_BYTES])
                )
                min_phent = _ELF32_PHENT_MIN_BYTES
            if e_type not in (_ELF_ET_EXEC, _ELF_ET_DYN) or e_phnum in (0, _ELF_PN_XNUM):
                return []
            if e_phoff < ehdr_size or e_phentsize < min_phent:
                return []
            if e_phoff + e_phnum * e_phentsize > file_size:
                return []
            f.seek(e_phoff)
            ph_data = f.read(e_phnum * e_phentsize)
            if len(ph_data) != e_phnum * e_phentsize:
                return []
            loads = []
            dynamic = None
            for i in range(e_phnum):
                ent = ph_data[i * e_phentsize : i * e_phentsize + min_phent]
                if is64:
                    p_type, _, p_offset, p_vaddr, _, p_filesz, _, _ = struct.unpack(
                        endian + "IIQQQQQQ", ent
                    )
                else:
                    p_type, p_offset, p_vaddr, _, p_filesz, _, _, _ = struct.unpack(
                        endian + "IIIIIIII", ent
                    )
                if p_type == _ELF_PT_LOAD:
                    loads.append((p_vaddr, p_offset, p_filesz))
                elif p_type == _ELF_PT_DYNAMIC:
                    dynamic = (p_offset, p_filesz)
            if dynamic is None:
                return []
            dyn_offset, dyn_filesz = dynamic
            entry_size = _ELF64_DYN_ENTRY_BYTES if is64 else _ELF32_DYN_ENTRY_BYTES
            if dyn_offset < ehdr_size or dyn_filesz < entry_size:
                return []
            if dyn_offset + dyn_filesz > file_size:
                return []
            f.seek(dyn_offset)
            dyn_data = f.read(dyn_filesz)
            if len(dyn_data) != dyn_filesz:
                return []
            entry_fmt = endian + ("qQ" if is64 else "iI")
            needed_offsets = []
            strtab_vaddr = None
            strsz = None
            for off in range(0, len(dyn_data) - entry_size + 1, entry_size):
                d_tag, d_val = struct.unpack_from(entry_fmt, dyn_data, off)
                if d_tag == _ELF_DT_NULL:
                    break
                if d_tag in (_ELF_DT_NEEDED, _ELF_DT_AUXILIARY, _ELF_DT_FILTER):
                    needed_offsets.append(d_val)
                elif d_tag == _ELF_DT_STRTAB:
                    strtab_vaddr = d_val
                elif d_tag == _ELF_DT_STRSZ:
                    strsz = d_val
            if not needed_offsets or strtab_vaddr is None or strsz is None:
                return []
            strtab_offset = None
            for p_vaddr, p_offset, p_filesz in loads:
                if p_vaddr <= strtab_vaddr and strtab_vaddr + strsz <= p_vaddr + p_filesz:
                    strtab_offset = p_offset + (strtab_vaddr - p_vaddr)
                    break
            if strtab_offset is None or strtab_offset + strsz > file_size:
                return []
            f.seek(strtab_offset)
            strtab = f.read(strsz)
            result = []
            for off in needed_offsets:
                if off < len(strtab):
                    end = strtab.find(0, off)
                    if end != -1:
                        result.append(strtab[off:end].decode("utf-8", errors="replace"))
            return result
    except OSError:
        return []


def _sanitizer_already_loaded():
    """Returns True if ASan or TSan runtime symbols are already in the process."""
    try:
        proc = ctypes.CDLL(None)
    except OSError:
        return False
    return hasattr(proc, "__asan_init") or hasattr(proc, "__tsan_init")


def _candidate_shared_libraries():
    """Collects shared libraries under runfiles _main / bundle lib/."""
    found = []
    seen = set()

    def _add(path):
        if path and path not in seen and os.path.isfile(path):
            seen.add(path)
            found.append(path)

    override = os.environ.get("TALOS_NODE_LIB")
    if override:
        _add(override)

    roots = []
    for env_key in ("RUNFILES_DIR", "TEST_SRCDIR"):
        val = os.environ.get(env_key)
        if val and os.path.isdir(val):
            roots.append(val)

    # Walk up from __file__ and sys.argv[0] to locate a .runfiles tree or bundle.
    for anchor in (os.path.abspath(__file__), os.path.abspath(sys.argv[0])):
        cur = os.path.dirname(anchor)
        for _ in range(8):
            base = os.path.basename(cur)
            if base == "_main" or base.endswith(".runfiles"):
                roots.append(os.path.dirname(cur) if base == "_main" else cur)
                break
            lib_dir = os.path.join(cur, "lib")
            if os.path.isdir(lib_dir) and os.path.isfile(
                os.path.join(cur, "bundle_manifest.toml")
            ):
                for name in sorted(os.listdir(lib_dir)):
                    if name.endswith((".so", ".dylib")):
                        _add(os.path.join(lib_dir, name))
                break
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent

    for root in roots:
        if not os.path.isdir(root):
            continue
        for top in sorted(os.listdir(root)):
            if top != "_main" and not top.startswith("_solib") and not (
                top == "talos" or top.startswith("talos+") or top.startswith("talos~")
            ):
                continue
            top_dir = os.path.join(root, top)
            if not os.path.isdir(top_dir):
                continue
            for dirpath, dirnames, filenames in os.walk(top_dir, followlinks=True):
                dirnames[:] = sorted(
                    d for d in dirnames
                    if not d.endswith(".venv") and d not in ("__pycache__", "node_modules")
                )
                for fname in sorted(filenames):
                    if fname.endswith((".so", ".dylib")) or ".so." in fname:
                        _add(os.path.join(dirpath, fname))

    manifest = os.environ.get("RUNFILES_MANIFEST_FILE")
    if manifest and os.path.isfile(manifest):
        try:
            with open(manifest, encoding="utf-8") as f:
                for line in f:
                    parts = line.rstrip("\r\n").split(" ", 1)
                    if len(parts) != 2:
                        continue
                    logical, physical = parts
                    if not (logical.startswith("_main/") or "/_solib" in logical):
                        continue
                    if logical.endswith((".so", ".dylib")) or ".so." in logical:
                        _add(physical)
        except OSError:
            pass
    return found


def _resolve_linux_runtime(so_path, soname):
    """Resolves a sanitizer soname using ldd on `so_path`, falling back to soname."""
    try:
        proc = subprocess.run(
            ["ldd", so_path],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode == 0:
            for line in proc.stdout.splitlines():
                m = re.match(r"^\s*(\S+)\s*=>\s*(\S+)", line)
                if m and m.group(1) == soname and os.path.isfile(m.group(2)):
                    return m.group(2)
    except OSError:
        pass
    return soname


def _resolve_macos_runtime(so_path, install_name):
    """Resolves a macOS sanitizer dylib install name (`@rpath/...` or absolute)."""
    if os.path.isabs(install_name) and os.path.isfile(install_name):
        return install_name
    base = os.path.basename(install_name)
    if install_name.startswith("@rpath/"):
        try:
            proc = subprocess.run(
                ["otool", "-l", so_path],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc.returncode == 0:
                lines = proc.stdout.splitlines()
                for idx, line in enumerate(lines):
                    if "cmd LC_RPATH" in line:
                        for j in range(idx + 1, min(idx + 6, len(lines))):
                            m = re.search(r"\bpath\s+(\S+)", lines[j])
                            if m:
                                candidate = os.path.join(
                                    m.group(1).replace("@loader_path", os.path.dirname(so_path)),
                                    install_name.removeprefix("@rpath/"),
                                )
                                if os.path.isfile(candidate):
                                    return candidate
        except OSError:
            pass
    try:
        proc = subprocess.run(
            ["xcrun", "clang", f"--print-file-name={base}"],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode == 0:
            candidate = proc.stdout.strip()
            if candidate and os.path.isfile(candidate):
                return candidate
    except OSError:
        pass
    return install_name


def detect_required_sanitizer(shared_libs=None):
    """Returns `(kind, runtime_path)` (`'asan'` or `'tsan'`) or `(None, None)`."""
    libs = _candidate_shared_libraries() if shared_libs is None else shared_libs
    if sys.platform.startswith("linux"):
        for so_path in libs:
            needed = _elf_needed_libraries(so_path)
            for dep in needed:
                base = os.path.basename(dep)
                if _ASAN_LIB_RE.match(base):
                    return "asan", _resolve_linux_runtime(so_path, dep)
                if _TSAN_LIB_RE.match(base):
                    return "tsan", _resolve_linux_runtime(so_path, dep)
    elif sys.platform == "darwin":
        for so_path in libs:
            try:
                proc = subprocess.run(
                    ["otool", "-L", so_path],
                    capture_output=True,
                    text=True,
                    check=False,
                )
            except OSError:
                continue
            if proc.returncode != 0:
                continue
            for line in proc.stdout.splitlines()[1:]:
                dep = line.strip().split(" ", 1)[0]
                base = os.path.basename(dep)
                if _ASAN_LIB_RE.match(base):
                    return "asan", _resolve_macos_runtime(so_path, dep)
                if _TSAN_LIB_RE.match(base):
                    return "tsan", _resolve_macos_runtime(so_path, dep)
    return None, None


def _with_asan_detect_leaks_disabled(existing):
    if "detect_leaks=" in existing:
        return existing
    return f"{existing}:detect_leaks=0" if existing else "detect_leaks=0"


def reexec_if_needed(shared_libs=None):
    """Re-execs the current Python process with sanitizer preload when required."""
    if os.environ.get(_PRELOAD_GUARD_ENV) == "1" or _sanitizer_already_loaded():
        return
    kind, runtime_path = detect_required_sanitizer(shared_libs)
    if not kind or not runtime_path:
        return

    env = dict(os.environ)
    env[_PRELOAD_GUARD_ENV] = "1"
    preload_var = "DYLD_INSERT_LIBRARIES" if sys.platform == "darwin" else "LD_PRELOAD"
    sep = ":"
    preload = [runtime_path]
    if kind == "asan" and sys.platform.startswith("linux"):
        preload.append(_LINUX_CXX_RUNTIME)
    existing_preload = [p for p in env.get(preload_var, "").split(sep) if p]
    env[preload_var] = sep.join(
        [p for p in preload if p not in existing_preload] + existing_preload
    )
    if kind == "asan":
        env["ASAN_OPTIONS"] = _with_asan_detect_leaks_disabled(env.get("ASAN_OPTIONS", ""))
    # Preserve stage-2 bootstrap sys.path entries across re-exec when the
    # interpreter binary sits outside a pyvenv (e.g., bundled python/ runtime).
    path_entries = [p for p in sys.path if p]
    existing_pypath = env.get("PYTHONPATH", "")
    if existing_pypath:
        for entry in existing_pypath.split(os.pathsep):
            if entry and entry not in path_entries:
                path_entries.append(entry)
    if path_entries:
        env["PYTHONPATH"] = os.pathsep.join(path_entries)
    os.execve(sys.executable, [sys.executable, *sys.argv], env)


def _resolve_runfile(rlocation):
    try:
        from python.runfiles import runfiles

        rf = runfiles.Create()
        if rf is not None:
            found = rf.Rlocation(rlocation)
            if found and os.path.isfile(found):
                return found
    except ImportError:
        pass

    for env_key in ("RUNFILES_DIR", "TEST_SRCDIR"):
        root = os.environ.get(env_key)
        if root:
            candidate = os.path.join(root, rlocation)
            if os.path.isfile(candidate):
                return candidate
            if not rlocation.startswith("_main/"):
                candidate = os.path.join(root, "_main", rlocation)
                if os.path.isfile(candidate):
                    return candidate

    manifest = os.environ.get("RUNFILES_MANIFEST_FILE")
    if manifest and os.path.isfile(manifest):
        with open(manifest, encoding="utf-8") as f:
            for line in f:
                parts = line.rstrip("\r\n").split(" ", 1)
                if len(parts) == 2 and parts[0] == rlocation and os.path.isfile(parts[1]):
                    return parts[1]

    raise FileNotFoundError(f"py_sanitizer_wrapper: cannot resolve runfile {rlocation!r}")


def main():
    reexec_if_needed()
    target = os.environ.get("TALOS_PY_TEST_MAIN")
    if not target:
        print("py_sanitizer_wrapper: TALOS_PY_TEST_MAIN is not set", file=sys.stderr)
        return 2
    target_path = _resolve_runfile(target)
    sys.argv[0] = target_path
    runpy.run_path(target_path, run_name="__main__")
    return 0


if __name__ == "__main__":
    sys.exit(main())
