#include "talOS/introspection/describe.h"

#include <cctype>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"

namespace talos::introspect {

namespace {

constexpr std::size_t kBase64InputChunkBytes = 3;
constexpr std::size_t kBase64OutputChunkChars = 4;
constexpr std::uint32_t kBase64BitsPerChar = 6;
constexpr std::uint32_t kBase64IndexMask = 0x3Fu;
constexpr std::uint32_t kByteBits = 8;
constexpr std::uint32_t kTwoBytesBits = 16;
constexpr std::uint32_t kBase64Shift0 = 18;
constexpr std::uint32_t kBase64Shift1 = 12;
constexpr std::uint32_t kBase64Shift2 = 6;
constexpr std::uint32_t kByteMask = 0xFFu;

constexpr unsigned char kAsciiLimit = 0x80;
constexpr unsigned char kControlCharLimit = 0x20;
constexpr unsigned char kUtf8ContMin = 0x80;
constexpr unsigned char kUtf8ContMax = 0xBF;
constexpr unsigned char kUtf8Lead2Min = 0xC2;
constexpr unsigned char kUtf8Lead2Max = 0xDF;
constexpr unsigned char kUtf8Lead3Min = 0xE0;
constexpr unsigned char kUtf8Lead3Max = 0xEF;
constexpr unsigned char kUtf8Lead3E0ContMin = 0xA0;
constexpr unsigned char kUtf8Lead3Ed = 0xED;
constexpr unsigned char kUtf8Lead3EdContMax = 0x9F;
constexpr unsigned char kUtf8Lead4Min = 0xF0;
constexpr unsigned char kUtf8Lead4Max = 0xF4;
constexpr unsigned char kUtf8Lead4F0ContMin = 0x90;
constexpr unsigned char kUtf8Lead4F4ContMax = 0x8F;
constexpr std::size_t kUtf8SequenceLen3 = 3;
constexpr std::size_t kUtf8SequenceLen4 = 4;

constexpr char kHexDigits[] = "0123456789abcdef";
constexpr int kHexNibbleBits = 4;
constexpr std::uint32_t kHexNibbleMask = 0xFu;
constexpr int kHexHashTopShiftBits = 60;
constexpr std::size_t kHexHashTotalChars = 18;
constexpr int kHexAlphaBase = 10;
constexpr std::size_t kUnicodeEscapeHexDigits = 4;
constexpr std::size_t kUnicodeEscapeAdvanceChars = 5;
constexpr std::size_t kUnicodeEscapeDigit0Offset = 1;
constexpr std::size_t kUnicodeEscapeDigit1Offset = 2;
constexpr std::size_t kUnicodeEscapeDigit2Offset = 3;
constexpr std::size_t kUnicodeEscapeDigit3Offset = 4;
constexpr std::string_view kTrueLiteral = "true";

// Length of a well-formed RFC 3629 UTF-8 sequence starting at `text[0]` (a
// non-ASCII byte), or 0 if invalid.
std::size_t Utf8Length(std::string_view text) {
  if (text.empty()) return 0;
  const auto at = [&](std::size_t i) {
    return static_cast<unsigned char>(text[i]);
  };
  const unsigned char lead = at(0);
  std::size_t length = 0;
  unsigned char low = kUtf8ContMin;
  unsigned char high = kUtf8ContMax;
  if (lead >= kUtf8Lead2Min && lead <= kUtf8Lead2Max) {
    length = 2;
  } else if (lead >= kUtf8Lead3Min && lead <= kUtf8Lead3Max) {
    length = kUtf8SequenceLen3;
    if (lead == kUtf8Lead3Min) low = kUtf8Lead3E0ContMin;
    if (lead == kUtf8Lead3Ed) high = kUtf8Lead3EdContMax;
  } else if (lead >= kUtf8Lead4Min && lead <= kUtf8Lead4Max) {
    length = kUtf8SequenceLen4;
    if (lead == kUtf8Lead4Min) low = kUtf8Lead4F0ContMin;
    if (lead == kUtf8Lead4Max) high = kUtf8Lead4F4ContMax;
  } else {
    return 0;
  }
  if (text.size() < length) return 0;
  if (at(1) < low || at(1) > high) return 0;
  for (std::size_t i = 2; i < length; ++i) {
    if (at(i) < kUtf8ContMin || at(i) > kUtf8ContMax) return 0;
  }
  return length;
}

void SkipSpace(std::string_view text, std::size_t& at) {
  while (at < text.size() &&
         (std::isspace(static_cast<unsigned char>(text[at])) != 0)) {
    ++at;
  }
}

// Consumes `c` (after any whitespace); false when the next character is
// anything else.
bool Expect(std::string_view text, std::size_t& at, char c) {
  SkipSpace(text, at);
  if (at >= text.size() || text[at] != c) return false;
  ++at;
  return true;
}

int HexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + kHexAlphaBase;
  if (c >= 'A' && c <= 'F') return c - 'A' + kHexAlphaBase;
  return -1;
}

// Advances `at` past `"key":` and any following whitespace. An occurrence not
// followed by ':' is a string value (a parameter named "sources"), not the
// key, so the search goes on past it.
bool Field(std::string_view text, std::string_view key, std::size_t& at) {
  const std::string needle = "\"" + std::string{key} + "\"";
  for (std::size_t found = text.find(needle, at);
       found != std::string_view::npos;
       found = text.find(needle, found + needle.size())) {
    std::size_t cursor = found + needle.size();
    if (!Expect(text, cursor, ':')) continue;
    SkipSpace(text, cursor);
    at = cursor;
    return true;
  }
  return false;
}

// Finds the next occurrence of `target` in `text` at or after `from` outside
// any double-quoted JSON string literal (respecting `\` escapes). Returns npos
// on an unterminated string or if `target` is absent.
std::size_t FindOutsideString(std::string_view text, std::size_t from,
                              char target) {
  bool in_string = false;
  for (std::size_t i = from; i < text.size(); ++i) {
    const char c = text[i];
    if (in_string) {
      if (c == '\\') {
        if (i + 1 >= text.size()) return std::string_view::npos;
        ++i;
      } else if (c == '"') {
        in_string = false;
      }
      continue;
    }
    if (c == '"') {
      in_string = true;
    } else if (c == target) {
      return i;
    }
  }
  return std::string_view::npos;
}

bool ParseString(std::string_view text, std::size_t& at, std::string& out) {
  if (at >= text.size() || text[at] != '"') return false;
  out.clear();
  std::size_t cursor = at + 1;
  while (cursor < text.size() && text[cursor] != '"') {
    if (text[cursor] != '\\') {
      out += text[cursor++];
      continue;
    }
    ++cursor;
    if (cursor >= text.size()) return false;
    const char esc = text[cursor];
    switch (esc) {
      case '"':
      case '\\':
      case '/':
        out += esc;
        ++cursor;
        break;
      case 'b':
        out += '\b';
        ++cursor;
        break;
      case 'f':
        out += '\f';
        ++cursor;
        break;
      case 'n':
        out += '\n';
        ++cursor;
        break;
      case 'r':
        out += '\r';
        ++cursor;
        break;
      case 't':
        out += '\t';
        ++cursor;
        break;
      case 'u': {
        if (cursor + kUnicodeEscapeHexDigits >= text.size()) return false;
        const int h0 = HexDigit(text[cursor + kUnicodeEscapeDigit0Offset]);
        const int h1 = HexDigit(text[cursor + kUnicodeEscapeDigit1Offset]);
        const int h2 = HexDigit(text[cursor + kUnicodeEscapeDigit2Offset]);
        const int h3 = HexDigit(text[cursor + kUnicodeEscapeDigit3Offset]);
        if (h0 != 0 || h1 != 0 || h2 < 0 || h3 < 0) return false;
        out += static_cast<char>((h2 << kHexNibbleBits) | h3);
        cursor += kUnicodeEscapeAdvanceChars;
        break;
      }
      default:
        return false;
    }
  }
  if (cursor >= text.size()) return false;
  at = cursor + 1;
  return true;
}

bool ParseNumber(std::string_view text, std::size_t& at, std::int64_t& out) {
  std::size_t cursor = at;
  if (cursor < text.size() && text[cursor] == '-') ++cursor;
  const std::size_t digits_start = cursor;
  while (cursor < text.size() &&
         (std::isdigit(static_cast<unsigned char>(text[cursor])) != 0)) {
    ++cursor;
  }
  if (cursor == digits_start) return false;
  if (cursor < text.size()) {
    const auto next = static_cast<unsigned char>(text[cursor]);
    if (std::isspace(next) == 0 && next != ',' && next != '}' && next != ']') {
      return false;
    }
  }
  std::int64_t value = 0;
  const auto [end, ec] =
      std::from_chars(text.data() + at, text.data() + cursor, value);
  if (ec != std::errc{} || end != text.data() + cursor) return false;
  out = value;
  at = cursor;
  return true;
}

bool ParseUint32(std::string_view text, std::size_t& at, std::uint32_t& out) {
  std::int64_t value = 0;
  if (!ParseNumber(text, at, value) || value < 0 ||
      value > std::numeric_limits<std::uint32_t>::max()) {
    return false;
  }
  out = static_cast<std::uint32_t>(value);
  return true;
}

// By value: nothing reads the cursor afterwards, and a reference here would
// advertise an advance that callers do not use.
bool ParseBoolean(std::string_view text, std::size_t at) {
  return text.compare(at, kTrueLiteral.size(), kTrueLiteral) == 0;
}

bool KindFromString(std::string_view text, event::SourceKind& out) {
  if (text == "TIMER") {
    out = event::SourceKind::TIMER;
  } else if (text == "WATCHER") {
    out = event::SourceKind::WATCHER;
  } else if (text == "FETCHER") {
    out = event::SourceKind::FETCHER;
  } else if (text == "SENDER") {
    out = event::SourceKind::SENDER;
  } else {
    return false;
  }
  return true;
}

// The params array at `at`, read token by token in the order DescribeToJson
// writes: a key may hold any character, brackets and braces included, so
// finding the next ']' would cut one short.
bool ParseParams(std::string_view text, std::size_t at,
                 std::vector<ParamRead>& out, std::string& error) {
  error = "malformed params";
  if (!Expect(text, at, '[')) return false;
  if (Expect(text, at, ']')) {
    error.clear();
    return true;
  }
  for (;;) {
    ParamRead read;
    std::string label;
    if (!Expect(text, at, '{')) return false;
    SkipSpace(text, at);
    if (!ParseString(text, at, label) || label != "subsystem" ||
        !Expect(text, at, ':')) {
      return false;
    }
    SkipSpace(text, at);
    if (!ParseString(text, at, read.subsystem) || !Expect(text, at, ',')) {
      return false;
    }
    SkipSpace(text, at);
    if (!ParseString(text, at, label) || label != "key" ||
        !Expect(text, at, ':')) {
      return false;
    }
    SkipSpace(text, at);
    if (!ParseString(text, at, read.key) || !Expect(text, at, '}')) {
      return false;
    }
    out.push_back(std::move(read));
    if (Expect(text, at, ']')) break;
    if (!Expect(text, at, ',')) return false;
  }
  error.clear();
  return true;
}

bool ParseSourceEntry(std::string_view entry, naming::SourceShape& source,
                      std::string& error) {
  std::size_t field = 0;
  std::string kind;
  if (!Field(entry, "kind", field) || !ParseString(entry, field, kind)) {
    error = "source has no kind";
    return false;
  }
  if (!KindFromString(kind, source.kind)) {
    error = "unknown source kind '" + kind + "'";
    return false;
  }
  if (!Field(entry, "name", field) || !ParseString(entry, field, source.name)) {
    error = "source of kind " + kind + " has no name";
    return false;
  }
  if (!Field(entry, "message_bytes", field)) {
    error = "source '" + source.name + "' has no message_bytes";
    return false;
  }
  if (!ParseUint32(entry, field, source.message_bytes)) {
    error = "source '" + source.name + "' has invalid message_bytes";
    return false;
  }

  // Absent attributes mean false.
  struct FlagField {
    std::string_view key;
    std::uint32_t bit;
  };
  static constexpr FlagField kFlagFields[] = {
      {"external", naming::kSourceFlagExternal},
      {"optional", naming::kSourceFlagOptional},
      {"observer", naming::kSourceFlagObserver},
      {"hardware_request", naming::kSourceFlagHardwareRequest},
      {"untargeted_outputs", naming::kSourceFlagUntargetedOutputs},
      {"operator_arming", naming::kSourceFlagOperatorArming},
      {"internal_driver_station", naming::kSourceFlagInternalDriverStation},
      {"latest_only", naming::kSourceFlagLatestOnly},
  };
  for (const auto& [key, bit] : kFlagFields) {
    std::size_t attribute = 0;
    if (Field(entry, key, attribute) && ParseBoolean(entry, attribute)) {
      source.flags |= bit;
    }
  }

  // Every topic end names its schema and ring layout: the launcher creates the
  // segment from them.
  if (source.kind != event::SourceKind::TIMER) {
    std::size_t at_schema = 0;
    if (!Field(entry, "schema", at_schema) ||
        !ParseString(entry, at_schema, source.schema) ||
        source.schema.empty()) {
      error = "source '" + source.name + "' has no schema";
      return false;
    }
    std::string hash;
    std::size_t at_hash = 0;
    if (!Field(entry, "schema_hash", at_hash) ||
        !ParseString(entry, at_hash, hash) ||
        !DescribeReader::ParseHex(hash, source.schema_hash)) {
      error = "source '" + source.name + "' has no schema_hash";
      return false;
    }
    std::size_t at_alignment = 0;
    std::size_t at_slots = 0;
    if (!Field(entry, "alignment", at_alignment) ||
        !Field(entry, "slots", at_slots)) {
      error = "source '" + source.name + "' has no ring layout";
      return false;
    }
    if (!ParseUint32(entry, at_alignment, source.alignment) ||
        !ParseUint32(entry, at_slots, source.slots)) {
      error = "source '" + source.name + "' has invalid ring layout";
      return false;
    }
    // Absent means a layout without reflection bytes.
    std::size_t at_bfbs = 0;
    if (Field(entry, "bfbs", at_bfbs)) {
      std::string encoded;
      if (!ParseString(entry, at_bfbs, encoded) ||
          !FromBase64(encoded, source.bfbs)) {
        error = "source '" + source.name + "' has malformed bfbs";
        return false;
      }
    }
  }
  return true;
}

}  // namespace

std::string Base64(std::string_view bytes) {
  std::string out;
  out.reserve((bytes.size() + 2) / kBase64InputChunkBytes *
              kBase64OutputChunkChars);
  std::size_t i = 0;
  for (; i + 2 < bytes.size(); i += kBase64InputChunkBytes) {
    const std::uint32_t n =
        (static_cast<std::uint8_t>(bytes[i]) << kTwoBytesBits) |
        (static_cast<std::uint8_t>(bytes[i + 1]) << kByteBits) |
        static_cast<std::uint8_t>(bytes[i + 2]);
    out += kBase64Alphabet[(n >> kBase64Shift0) & kBase64IndexMask];
    out += kBase64Alphabet[(n >> kBase64Shift1) & kBase64IndexMask];
    out += kBase64Alphabet[(n >> kBase64Shift2) & kBase64IndexMask];
    out += kBase64Alphabet[n & kBase64IndexMask];
  }
  if (i < bytes.size()) {
    std::uint32_t n = static_cast<std::uint8_t>(bytes[i]) << kTwoBytesBits;
    if (i + 1 < bytes.size()) {
      n |= static_cast<std::uint8_t>(bytes[i + 1]) << kByteBits;
    }
    out += kBase64Alphabet[(n >> kBase64Shift0) & kBase64IndexMask];
    out += kBase64Alphabet[(n >> kBase64Shift1) & kBase64IndexMask];
    out += i + 1 < bytes.size()
               ? kBase64Alphabet[(n >> kBase64Shift2) & kBase64IndexMask]
               : '=';
    out += '=';
  }
  return out;
}

bool FromBase64(std::string_view text, std::string& out) {
  out.clear();
  if (text.size() % kBase64OutputChunkChars != 0) return false;
  out.reserve(text.size() / kBase64OutputChunkChars * kBase64InputChunkBytes);
  for (std::size_t i = 0; i < text.size(); i += kBase64OutputChunkChars) {
    std::uint32_t n = 0;
    int padding = 0;
    for (std::size_t j = 0; j < kBase64OutputChunkChars; ++j) {
      const char c = text[i + j];
      std::uint32_t value = 0;
      if (c == '=' && i + kBase64OutputChunkChars == text.size() && j >= 2) {
        ++padding;
      } else {
        if (padding != 0) return false;
        const std::size_t at = kBase64Alphabet.find(c);
        if (at == std::string_view::npos) return false;
        value = static_cast<std::uint32_t>(at);
      }
      n = (n << kBase64BitsPerChar) | value;
    }
    out += static_cast<char>((n >> kTwoBytesBits) & kByteMask);
    if (padding < 2) out += static_cast<char>((n >> kByteBits) & kByteMask);
    if (padding < 1) out += static_cast<char>(n & kByteMask);
  }
  return true;
}

void AppendJsonString(std::string& out, std::string_view value) {
  const auto escape = [&](unsigned char c) {
    out += "\\u00";
    out += kHexDigits[(c >> kHexNibbleBits) & kHexNibbleMask];
    out += kHexDigits[c & kHexNibbleMask];
  };
  out += '"';
  for (std::size_t i = 0; i < value.size();) {
    const auto c = static_cast<unsigned char>(value[i]);
    if (c < kAsciiLimit) {
      if (c == '"' || c == '\\') {
        out += '\\';
        out += static_cast<char>(c);
      } else if (c < kControlCharLimit) {
        escape(c);
      } else {
        out += static_cast<char>(c);
      }
      ++i;
      continue;
    }
    const std::size_t length = Utf8Length(value.substr(i));
    if (length == 0) {
      escape(c);
      ++i;
    } else {
      out += value.substr(i, length);
      i += length;
    }
  }
  out += '"';
}

std::string QuoteJsonString(std::string_view value) {
  std::string out;
  out.reserve(value.size() + 2);
  AppendJsonString(out, value);
  return out;
}

std::string HexHash(std::uint64_t hash) {
  std::string out = "0x";
  for (int shift = kHexHashTopShiftBits; shift >= 0; shift -= kHexNibbleBits) {
    out += kHexDigits[(hash >> shift) & kHexNibbleMask];
  }
  return out;
}

std::string DescribeToJson(const Description& description) {
  std::string out;
  out += "{\n  \"describe_version\": " + std::to_string(kDescribeVersion) +
         ",\n  \"name\": ";
  AppendJsonString(out, description.name);
  out += ",\n  \"target\": ";
  AppendJsonString(out, description.target);
  out += ",\n  \"reads_graph\": ";
  out += description.reads_graph ? "true" : "false";
  out += ",\n  \"holds_stop\": ";
  out += description.holds_stop ? "true" : "false";
  out += ",\n  \"abi_update\": ";
  out += description.abi_update ? "true" : "false";
  // Before the sources, whose reader looks only past them.
  if (description.params) {
    out += ",\n  \"params\": [";
    for (std::size_t i = 0; i < description.params->size(); ++i) {
      const ParamRead& read = (*description.params)[i];
      out += i ? ",\n    {" : "\n    {";
      out += "\"subsystem\": ";
      AppendJsonString(out, read.subsystem);
      out += ", \"key\": ";
      AppendJsonString(out, read.key);
      out += "}";
    }
    out += description.params->empty() ? "]" : "\n  ]";
  }
  out += ",\n  \"sources\": [";
  for (std::size_t i = 0; i < description.sources.size(); ++i) {
    const auto& source = description.sources[i];
    out += i ? ",\n    {" : "\n    {";
    out += "\"kind\": ";
    AppendJsonString(out, event::to_string(source.kind));
    out += ", \"name\": ";
    AppendJsonString(out, source.name);
    out += ", \"message_bytes\": " + std::to_string(source.message_bytes);
    out += ", \"external\": ";
    out += source.external() ? "true" : "false";
    out += ", \"optional\": ";
    out += source.optional() ? "true" : "false";
    out += ", \"observer\": ";
    out += source.observer() ? "true" : "false";
    if ((source.flags & naming::kSourceFlagHardwareRequest) != 0) {
      out += ", \"hardware_request\": true";
    }
    if ((source.flags & naming::kSourceFlagUntargetedOutputs) != 0) {
      out += ", \"untargeted_outputs\": true";
    }
    if ((source.flags & naming::kSourceFlagOperatorArming) != 0) {
      out += ", \"operator_arming\": true";
    }
    if ((source.flags & naming::kSourceFlagInternalDriverStation) != 0) {
      out += ", \"internal_driver_station\": true";
    }
    if ((source.flags & naming::kSourceFlagLatestOnly) != 0) {
      out += ", \"latest_only\": true";
    }
    if (source.kind != event::SourceKind::TIMER) {
      // The hash as a hex string: a JSON number is a double.
      out += ", \"schema\": ";
      AppendJsonString(out, source.schema);
      out += ", \"schema_hash\": \"" + HexHash(source.schema_hash) + "\"";
      out += ", \"alignment\": " + std::to_string(source.alignment);
      out += ", \"slots\": " + std::to_string(source.slots);
      // Last, so the short fields stay readable at the start of the line.
      out += ", \"bfbs\": \"" + Base64(source.bfbs) + "\"";
    }
    out += "}";
  }
  out += description.sources.empty() ? "]\n}\n" : "\n  ]\n}\n";
  return out;
}

std::string DeclaredGraphToJson(const DeclaredGraph& graph) {
  std::string out = "[\n";
  for (std::size_t i = 0; i < graph.size(); ++i) {
    if (i != 0) out += ",\n";
    out += DescribeToJson(graph[i]);
  }
  out += "]\n";
  return out;
}

Description DescribeManifest(std::string name, std::string target,
                             const event::Manifest& manifest,
                             std::uint32_t slots,
                             const std::vector<EndpointAttribute>& attributes,
                             const std::vector<std::uint32_t>& source_flags) {
  Description description{std::move(name), std::move(target), {}};
  for (const auto& registration : manifest) {
    std::uint32_t flags = 0;
    for (const auto& attribute : attributes) {
      if (attribute.source_id.has_value()) {
        if (*attribute.source_id == registration.id) flags |= attribute.flags;
      } else if (attribute.topic == registration.name) {
        flags |= attribute.flags;
      }
    }
    if (registration.id < source_flags.size()) {
      flags |= source_flags[registration.id];
    }
    naming::SourceShape source{registration.kind, registration.name,
                               registration.message_bytes, flags};
    if (registration.kind != event::SourceKind::TIMER) {
      source.schema = registration.schema.name;
      source.schema_hash = registration.schema.hash;
      source.bfbs = registration.schema.bfbs;
      source.alignment = registration.alignment;
      source.slots = slots;
    }
    description.sources.push_back(std::move(source));
  }
  return description;
}

bool DescribeReader::Parse(std::string_view text, Description& out,
                           std::string& error) {
  out = Description{};
  std::size_t at = 0;

  if (!Field(text, "describe_version", at)) {
    error = "no describe_version field; the binary did not answer --describe";
    return false;
  }
  std::int64_t version = 0;
  if (!ParseNumber(text, at, version)) {
    error = "invalid describe_version";
    return false;
  }
  if (version != kDescribeVersion) {
    error = "describe_version " + std::to_string(version) + ", expected " +
            std::to_string(kDescribeVersion);
    return false;
  }
  if (!Field(text, "name", at) || !ParseString(text, at, out.name)) {
    error = "no name field";
    return false;
  }
  if (!Field(text, "target", at) || !ParseString(text, at, out.target)) {
    error = "no target field";
    return false;
  }
  const std::size_t header_end = at;
  if (!Field(text, "sources", at)) {
    error = "no sources field";
    return false;
  }
  // Optional, so a hand-written describe (the Studio bridge's) need not say it;
  // looked up only between the target and the sources.
  {
    const std::string_view header = text.substr(header_end, at - header_end);
    std::size_t flag = 0;
    out.reads_graph =
        Field(header, "reads_graph", flag) && ParseBoolean(header, flag);
    flag = 0;
    out.holds_stop =
        Field(header, "holds_stop", flag) && ParseBoolean(header, flag);
    flag = 0;
    out.abi_update =
        Field(header, "abi_update", flag) && ParseBoolean(header, flag);
    std::size_t params = 0;
    if (Field(header, "params", params) &&
        !ParseParams(header, params, out.params.emplace(), error)) {
      return false;
    }
  }

  // Each source is bounded to its own object's braces so a missing field
  // cannot silently match the next source's field.
  const std::size_t array_begin = FindOutsideString(text, at, '[');
  if (array_begin == std::string_view::npos) {
    error = "sources is not an array";
    return false;
  }
  const std::size_t array_end = FindOutsideString(text, array_begin + 1, ']');
  if (array_end == std::string_view::npos) {
    error = "sources array is not terminated";
    return false;
  }

  std::size_t cursor = array_begin + 1;
  for (;;) {
    const std::size_t open = FindOutsideString(text, cursor, '{');
    if (open == std::string_view::npos || open >= array_end) break;
    const std::size_t close = FindOutsideString(text, open + 1, '}');
    if (close == std::string_view::npos || close >= array_end) {
      error = "source object is not terminated";
      return false;
    }
    const std::string_view entry = text.substr(open, close - open + 1);
    cursor = close + 1;

    naming::SourceShape source;
    if (!ParseSourceEntry(entry, source, error)) return false;
    out.sources.push_back(std::move(source));
  }
  return true;
}

bool DescribeReader::ParseGraph(std::string_view text, DeclaredGraph& out,
                                std::string& error) {
  out.clear();
  static constexpr std::string_view kStart = "\"describe_version\"";
  // The key, not a string value that happens to spell it.
  const auto start = [text](std::size_t from) {
    for (std::size_t found = text.find(kStart, from);
         found != std::string_view::npos;
         found = text.find(kStart, found + kStart.size())) {
      std::size_t cursor = found + kStart.size();
      if (Expect(text, cursor, ':')) return found;
    }
    return std::string_view::npos;
  };
  std::size_t begin = start(0);
  while (begin != std::string_view::npos) {
    const std::size_t next = start(begin + kStart.size());
    const std::string_view document = text.substr(
        begin, next == std::string_view::npos ? next : next - begin);
    Description description;
    if (!Parse(document, description, error)) {
      error = "node " + std::to_string(out.size()) + ": " + error;
      return false;
    }
    out.push_back(std::move(description));
    begin = next;
  }
  if (out.empty()) {
    std::size_t at = 0;
    if (!Expect(text, at, '[') || !Expect(text, at, ']')) {
      error = "not a declared graph (expected a JSON array of descriptions)";
      return false;
    }
    SkipSpace(text, at);
    if (at != text.size()) {
      error =
          "not a declared graph (unexpected content after empty JSON array)";
      return false;
    }
  }
  return true;
}

bool DescribeReader::ParseHex(std::string_view text, std::uint64_t& out) {
  if (text.size() != kHexHashTotalChars || !text.starts_with("0x")) {
    return false;
  }
  out = 0;
  for (const char c : text.substr(2)) {
    out <<= kHexNibbleBits;
    if (c >= '0' && c <= '9') {
      out |= static_cast<std::uint64_t>(c - '0');
    } else if (c >= 'a' && c <= 'f') {
      out |= static_cast<std::uint64_t>(c - 'a' + kHexAlphaBase);
    } else {
      return false;
    }
  }
  return true;
}

}  // namespace talos::introspect
