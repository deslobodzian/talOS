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
            # C-style casts of an object's address to a byte pointer.
            "const auto* p = (const uint8_t*)&hdr;",
            "std::copy_n((const char*)&d, 8, o);",
            "auto* p = (unsigned char *) &value;",
            "Put((const void*)(&h), sizeof h);",
            "auto* p = (std::byte*)&h;",
            "auto bytes = std::as_writable_bytes(std::span{&h, 1});",
            # Qualified, global-namespace and C++20 byte spellings.
            "const auto* p = (const uint8_t* const)&h;",
            "const auto* p = (const ::uint8_t*)&h;",
            "const auto* p = (const ::std::uint8_t*)&h;",
            "const auto* p = (volatile char8_t*)&h;",
            "const auto* p = (uint8_t const* volatile)&h;",
            "auto* p = static_cast<const ::uint8_t* const>(pointer);",
            "auto* p = static_cast<char8_t*>(pointer);",
            # Compiler-builtin and bounds-checked memory copies.
            "__builtin_memcpy(out, &value, 4);",
            "memcpy_s(out, 8, &value, 4);",
            "__builtin_memmove(out, &value, 4);",
            "memmove_s(out, 8, &value, 4);",
            # C-style and static_cast to wider scalar pointers (stores & loads).
            "*(uint32_t*)p = v;",
            "*(const uint16_t*)p;",
            "*static_cast<uint32_t*>(vp) = v;",
            "auto x = *static_cast<const std::uint64_t*>(vp);",
            "*(::std::int32_t*)out = v;",
            "*(unsigned int*)out = v;",
            "*(long double*)out = x;",
            "((uint16_t*)out)[0] = v;",
            "*(uint32_t* __restrict__)out = v;",
            "*(uint32_t* restrict)out = v;",
            "*(long unsigned*)out = v;",
            "*(decltype(v)*)out = v;",
            "(*static_cast<decltype(v)*>(vp)) = v;",
            "(*(uint32_t(*)[1])out)[0] = v;",
            "(*static_cast<uint32_t(*)[1]>(vp))[0] = v;",
        ]
        for line in cases:
            with self.subTest(line=line):
                problems = run({CODEC: GOOD + line + "\n"})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{CODEC}:12: "),
                                problems[0])

    # REQ-CONTRACT-03: the lint reads text, so a cast must not escape it by
    # breaking across lines or by naming its byte type through an alias the
    # file declares; each is reported on the line the cast starts.
    def test_split_and_aliased_byte_casts_fail(self):
        cases = [
            "const auto* p = (const uint8_t\n*)&h;",
            "const auto* p = (const\nchar*)\n&h;",
            "auto* p = static_cast<\nconst std::byte*>(pointer);",
            "using Bytes = const uint8_t*;\nPut((Bytes)&h, 8);",
            "typedef unsigned char *Raw;\nPut((const Raw) &h, 8);",
            "using B = ::std::uint8_t;\nPut((const B*)&h, 8);",
            "typedef char8_t U8;\nusing P = const U8*;\nPut((P)(&h), 8);",
            "using Bytes = const uint8_t*;\nPut(static_cast<Bytes>(v), 8);",
            "using Word = uint32_t;\n*(Word*)out = v;",
            "using WordPtr = uint32_t*;\n*(WordPtr)out = v;",
            "using WordPtr = uint32_t*;\n*static_cast<WordPtr>(vp) = v;",
        ]
        for code in cases:
            with self.subTest(code=code):
                lines = code.splitlines()
                cast_line = 12 + next(
                    i for i, line in enumerate(lines)
                    if not line.startswith(("using", "typedef")))
                problems = run({CODEC: GOOD + code + "\n"})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(
                    problems[0].startswith(f"{CODEC}:{cast_line}: "),
                    problems[0])

    # REQ-CONTRACT-03: an alias of a byte pointer used as a parameter or a
    # declaration's type exposes nothing; only a cast through it does.
    def test_byte_alias_outside_a_cast_passes(self):
        code = ("using Bytes = const uint8_t*;\n"
                "void Put(Bytes);\n"
                "Bytes Begin(Bytes data) { return data; }\n"
                "using Word = uint32_t;\n"
                "auto w = (Word)value;\n"
                "void PutU32(uint32_t*);\n"
                "void PutConst(const uint32_t*) const;\n"
                "constexpr auto kPtrSize = sizeof(uint32_t*) + 1;\n")
        self.assertEqual(run({CODEC: GOOD + code}), [])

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

    # REQ-CONTRACT-03: a source is a test by its name's suffix or a test
    # directory, not by holding "test" or "fuzz" anywhere in its name, so a
    # codec named latest_state_wire.cc must be listed like any other.
    def test_only_a_test_source_escapes_the_list(self):
        for path, test in (
                ("talOS/y/codec_fuzz_test.cc", True),
                ("talOS/y/codec_test.cc", True),
                ("talOS/rtms/test.cc", True),
                ("talOS/y/gateway_test_support.h", True),
                ("talOS/y/udp_test_helpers.h", True),
                ("talOS/y/testing.h", True),
                ("talOS/telemetry/tests/frame.cc", True),
                ("talOS/y/testdata/node.cc", True),
                ("talOS/y/new_codec.cc", False),
                ("talOS/y/latest_state_wire.cc", False),
                ("talOS/y/attestation.cc", False),
                ("talOS/y/fuzzy_match.h", False),
                ("talOS/contest/codec.cc", False)):
            with self.subTest(path=path):
                self.assertEqual(lint.is_test_source(path), test)


    # REQ-CONTRACT-03: `case'"':` / `return'"';` char literals after keywords
    # must not be misparsed as C++14 digit separators, and C++11 raw strings
    # containing quotes or memcpy text must neither produce false positives
    # nor desync subsequent code.
    def test_case_quote_char_literal_and_raw_strings(self):
        # Raw string containing memcpy and unmatched quotes is not code.
        raw_ok = (
            'const char* kDoc = R"delim(std::memcpy(out, &v, 4); ")delim";\n'
            "constexpr double kFrac = .5'0;\n"
        )
        self.assertEqual(run({CODEC: GOOD + raw_ok}), [])

        # `case'"':`, `return'"';`, leading-dot `.5'0`, and a quote inside a
        # raw string must never hide a real memcpy on the same line.
        for label, line in (
            ("case_double_quote_char",
             'switch (c) { case\'"\': std::memcpy(out, &v, 4); }\n'),
            ("return_double_quote_char",
             'char f() { return\'"\'; } void g() { std::memcpy(out, &v, 4); }\n'),
            ("raw_string_with_inner_quote",
             'const char* r = R"d(")d"; std::memcpy(out, &v, 4);\n'),
            ("leading_dot_digit_separator",
             "double x = .5'0; std::memcpy(out, &v, 4);\n"),
        ):
            with self.subTest(case=label):
                problems = run({CODEC: GOOD + line})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{CODEC}:12: "),
                                problems[0])


if __name__ == "__main__":
    unittest.main()
