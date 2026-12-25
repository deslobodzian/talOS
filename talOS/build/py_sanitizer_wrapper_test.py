"""Unit tests for talOS/build/py_sanitizer_wrapper.py (REQ-DEV-46)."""

import os
import struct
import sys
import tempfile
import unittest
from unittest import mock

import py_sanitizer_wrapper


def _build_elf64_et_dyn(needed_names):
    """Constructs a minimal valid 64-bit little-endian ELF shared object with DT_NEEDED."""
    strtab = bytearray(b"\x00")
    offsets = []
    for name in needed_names:
        offsets.append(len(strtab))
        strtab.extend(name.encode("ascii") + b"\x00")

    ehdr_size = 64
    phent_size = 56
    phnum = 2
    phoff = ehdr_size
    dyn_entries = [
        (5, 0),  # DT_STRTAB -> patched below to strtab vaddr/offset
        (10, len(strtab)),  # DT_STRSZ
        *[(1, off) for off in offsets],  # DT_NEEDED
        (0, 0),  # DT_NULL
    ]
    dyn_offset = phoff + phnum * phent_size
    dyn_size = len(dyn_entries) * 16
    strtab_offset = dyn_offset + dyn_size
    total_size = strtab_offset + len(strtab)

    # Patch DT_STRTAB virtual address (= file offset since p_vaddr == p_offset == 0).
    dyn_entries[0] = (5, strtab_offset)

    e_ident = (
        b"\x7fELF"
        + bytes([2, 1, 1, 0])  # ELFCLASS64, ELFDATA2LSB, EV_CURRENT, ELFOSABI_NONE
        + bytes(8)
    )
    ehdr = e_ident + struct.pack(
        "<HHIQQQIHHHHHH",
        3,  # e_type = ET_DYN
        62,  # e_machine = EM_X86_64
        1,  # e_version = EV_CURRENT
        0,  # e_entry
        phoff,
        0,  # e_shoff
        0,  # e_flags
        ehdr_size,
        phent_size,
        phnum,
        64,  # e_shentsize
        0,  # e_shnum
        0,  # e_shstrndx
    )
    ph_load = struct.pack(
        "<IIQQQQQQ",
        1,  # PT_LOAD
        5,  # PF_R | PF_X
        0,  # p_offset
        0,  # p_vaddr
        0,  # p_paddr
        total_size,  # p_filesz
        total_size,  # p_memsz
        0x1000,  # p_align
    )
    ph_dyn = struct.pack(
        "<IIQQQQQQ",
        2,  # PT_DYNAMIC
        6,  # PF_R | PF_W
        dyn_offset,
        dyn_offset,
        dyn_offset,
        dyn_size,
        dyn_size,
        8,
    )
    dyn_bytes = b"".join(struct.pack("<Qq", tag, val) for tag, val in dyn_entries)
    return ehdr + ph_load + ph_dyn + dyn_bytes + bytes(strtab)


class PySanitizerWrapperTest(unittest.TestCase):
    # REQ-DEV-46
    def test_elf_needed_libraries_extracts_dt_needed_and_rejects_malformed(self):
        with tempfile.TemporaryDirectory() as tmp:
            so_path = os.path.join(tmp, "libfixture.so")
            with open(so_path, "wb") as f:
                f.write(_build_elf64_et_dyn(["libasan.so.8", "libstdc++.so.6"]))
            self.assertEqual(
                py_sanitizer_wrapper._elf_needed_libraries(so_path),
                ["libasan.so.8", "libstdc++.so.6"],
            )

            bad_path = os.path.join(tmp, "bad.so")
            with open(bad_path, "wb") as f:
                f.write(b"\x7fELF" + b"\x00" * 12)
            self.assertEqual(py_sanitizer_wrapper._elf_needed_libraries(bad_path), [])
            self.assertEqual(
                py_sanitizer_wrapper._elf_needed_libraries(os.path.join(tmp, "missing.so")),
                [],
            )

    # REQ-DEV-46
    def test_detect_required_sanitizer_identifies_asan_and_tsan_on_linux(self):
        with tempfile.TemporaryDirectory() as tmp:
            asan_so = os.path.join(tmp, "liba.so")
            tsan_so = os.path.join(tmp, "libt.so")
            plain_so = os.path.join(tmp, "libp.so")
            with open(asan_so, "wb") as f:
                f.write(_build_elf64_et_dyn(["libstdc++.so.6", "libasan.so.8"]))
            with open(tsan_so, "wb") as f:
                f.write(_build_elf64_et_dyn(["libclang_rt.tsan-x86_64.so"]))
            with open(plain_so, "wb") as f:
                f.write(_build_elf64_et_dyn(["libc.so.6"]))

            with (
                mock.patch.object(sys, "platform", "linux"),
                mock.patch.object(
                    py_sanitizer_wrapper,
                    "_resolve_linux_runtime",
                    side_effect=lambda _so, soname: f"/usr/lib/{soname}",
                ),
            ):
                self.assertEqual(
                    py_sanitizer_wrapper.detect_required_sanitizer([plain_so, asan_so]),
                    ("asan", "/usr/lib/libasan.so.8"),
                )
                self.assertEqual(
                    py_sanitizer_wrapper.detect_required_sanitizer([plain_so, tsan_so]),
                    ("tsan", "/usr/lib/libclang_rt.tsan-x86_64.so"),
                )
                self.assertEqual(
                    py_sanitizer_wrapper.detect_required_sanitizer([plain_so]),
                    (None, None),
                )

    # REQ-DEV-46
    def test_asan_detect_leaks_merging(self):
        self.assertEqual(
            py_sanitizer_wrapper._with_asan_detect_leaks_disabled(""),
            "detect_leaks=0",
        )
        self.assertEqual(
            py_sanitizer_wrapper._with_asan_detect_leaks_disabled("halt_on_error=1"),
            "halt_on_error=1:detect_leaks=0",
        )
        self.assertEqual(
            py_sanitizer_wrapper._with_asan_detect_leaks_disabled("detect_leaks=1"),
            "detect_leaks=1",
        )

    # REQ-DEV-46
    def test_reexec_if_needed_sets_preload_guard_and_asan_options(self):
        preload_var = "DYLD_INSERT_LIBRARIES" if sys.platform == "darwin" else "LD_PRELOAD"
        with (
            mock.patch.dict(os.environ, {"ASAN_OPTIONS": "symbolize=1"}, clear=True),
            mock.patch.object(py_sanitizer_wrapper, "_sanitizer_already_loaded", return_value=False),
            mock.patch.object(
                py_sanitizer_wrapper,
                "detect_required_sanitizer",
                return_value=("asan", "/opt/libasan.so.8"),
            ),
            mock.patch.object(os, "execve") as execve_mock,
        ):
            py_sanitizer_wrapper.reexec_if_needed(["/tmp/dummy.so"])
            execve_mock.assert_called_once()
            exe, argv, env = execve_mock.call_args[0]
            self.assertEqual(exe, sys.executable)
            self.assertEqual(argv, [sys.executable, *sys.argv])
            self.assertEqual(env[py_sanitizer_wrapper._PRELOAD_GUARD_ENV], "1")
            self.assertIn("/opt/libasan.so.8", env[preload_var].split(":"))
            self.assertEqual(env["ASAN_OPTIONS"], "symbolize=1:detect_leaks=0")

        # On Linux libasan must find __cxa_throw as it starts, so libstdc++ is
        # preloaded too, after it. Libraries already preloaded stay.
        for platform, kind, expected in (
            ("linux", "asan", ["/opt/lib.so", "libstdc++.so.6", "/opt/user.so"]),
            ("linux", "tsan", ["/opt/lib.so", "/opt/user.so"]),
            ("darwin", "asan", ["/opt/lib.so", "/opt/user.so"]),
        ):
            variable = "DYLD_INSERT_LIBRARIES" if platform == "darwin" else "LD_PRELOAD"
            with (
                self.subTest(platform=platform, kind=kind),
                mock.patch.dict(os.environ, {variable: "/opt/user.so"}, clear=True),
                mock.patch.object(sys, "platform", platform),
                mock.patch.object(
                    py_sanitizer_wrapper, "_sanitizer_already_loaded", return_value=False
                ),
                mock.patch.object(
                    py_sanitizer_wrapper,
                    "detect_required_sanitizer",
                    return_value=(kind, "/opt/lib.so"),
                ),
                mock.patch.object(os, "execve") as execve_mock,
            ):
                py_sanitizer_wrapper.reexec_if_needed(["/tmp/dummy.so"])
                env = execve_mock.call_args[0][2]
                self.assertEqual(env[variable].split(":"), expected)

        with (
            mock.patch.dict(
                os.environ,
                {py_sanitizer_wrapper._PRELOAD_GUARD_ENV: "1"},
                clear=True,
            ),
            mock.patch.object(os, "execve") as execve_mock,
        ):
            py_sanitizer_wrapper.reexec_if_needed(["/tmp/dummy.so"])
            execve_mock.assert_not_called()


if __name__ == "__main__":
    unittest.main()
