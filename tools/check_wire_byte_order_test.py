"""Unit tests for tools/check_wire_byte_order.py on in-memory files.

Every host CI runs is little-endian, so the golden vectors cannot tell a
codec that writes by shifts from one that copies the host's bytes; this
lint is what makes REQ-CONTRACT-03's byte-order clause able to fail.
"""

import unittest

from tools import check_wire_byte_order as lint

CODEC = "talOS/x/codec.cc"

# Shaped like the real codecs: shifts, scalar bit_casts, and byte copies.
GOOD = """\
// Never memcpy(&value, ...): the wire is little-endian on every host.
#include <bit>
void WriteUInt(uint8_t* out, uint64_t value) {
  for (int i = 0; i < 8; ++i) out[i] = static_cast<uint8_t>(value >> (8 * i));
}
void Real(double x) { Int(std::bit_cast<uint64_t>(x), 8); }
double Back() { return std::bit_cast<double>(Int(8)); }
const char* kWhy = "reinterpret_cast is not in code here";
constexpr int kBig = 1'000'000;
/* union { uint32_t u; float f; } is not code either */
void Text() { std::memcpy(out, name.data(), name.size()); }
"""
LIST = (f"codec {CODEC}\n# A name's characters.\nexempt {CODEC} 1 "
        "void Text() {  std::memcpy(out, name.data(), name.size()); }\n")


def run(files, wire_codecs=LIST, sources=()):
    return lint.check({lint.LIST: wire_codecs, **files}.get, sources)


class CheckWireByteOrderTest(unittest.TestCase):
    # REQ-CONTRACT-03
    def test_codec_written_by_shifts_passes(self):
        self.assertEqual(run({CODEC: GOOD}), [])

    # REQ-CONTRACT-03
    def test_every_host_representation_copy_fails(self):
        # Each line would put the same bytes on the wire as the shifts on a
        # little-endian host, and different ones on a big-endian host.
        cases = [
            "std::memcpy(out + 8, &header.total_crc32, 4);",
            "memmove(out, &value, sizeof(value));",
            "const auto* h = reinterpret_cast<const ConfigChunkHeader*>(in);",
            "auto b = std::bit_cast<std::array<uint8_t, 24>>(header);",
            "auto h = std::bit_cast<ConfigChunkHeader>(bytes);",
            "auto view = std::as_bytes(std::span{&header, 1});",
            "auto* p = static_cast<const std::byte*>(pointer);",
            "auto* p = static_cast<const void*>(&h);",
            "auto* p = static_cast<unsigned char *>(raw);",
            "Put(out, htole32(value));",
            "Put(out, __builtin_bswap64(value));",
            "Put(out, std::byteswap(value));",
            "if constexpr (std::endian::native == std::endian::big) {}",
            "union Overlay { uint64_t u; uint8_t b[8]; };",
        ]
        for line in cases:
            with self.subTest(line=line):
                problems = run({CODEC: GOOD + line + "\n"})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{CODEC}:12: "),
                                problems[0])

    # REQ-CONTRACT-03
    def test_exemption_holds_its_exact_hit_count(self):
        twice = GOOD + GOOD.splitlines()[-1] + "\n"
        self.assertEqual(
            run({CODEC: twice}),
            [f"{CODEC}: exemption `void Text() {{ std::memcpy(out, "
             "name.data(), name.size()); }` matched 2 times, expected 1; "
             "update tools/wire_codecs.txt"])
        without = GOOD.replace("std::memcpy", "Copy")
        self.assertEqual(len(run({CODEC: without})), 1)

    # REQ-CONTRACT-03
    def test_missing_codec_unlisted_helper_user_and_bad_list_fail(self):
        self.assertEqual(
            run({}, wire_codecs=f"codec {CODEC}\n"),
            [f"{CODEC}: listed codec file is missing; update "
             "tools/wire_codecs.txt"])
        self.assertEqual(
            run({CODEC: GOOD}, wire_codecs=LIST.replace("# A name's", "")),
            ["tools/wire_codecs.txt:2: not `codec <path>` or "
             "`exempt <path> <hits> <code>`",
             "tools/wire_codecs.txt:3: exemption without a reason comment "
             "on the line above"])
        files = {CODEC: GOOD,
                 "talOS/y/new_codec.cc": "LittleEndianWriter w{out};\n",
                 "talOS/y/mention.cc": "// LittleEndianWriter, in prose\n"}
        self.assertEqual(
            run(files, sources=list(files)),
            ["talOS/y/new_codec.cc: uses a wire byte helper but is not in "
             "tools/wire_codecs.txt"])
        self.assertTrue(lint.is_test_source("talOS/y/codec_fuzz_test.cc"))
        self.assertFalse(lint.is_test_source("talOS/y/new_codec.cc"))


if __name__ == "__main__":
    unittest.main()
