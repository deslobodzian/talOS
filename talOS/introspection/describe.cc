#include "talOS/introspection/describe.h"

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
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
constexpr std::size_t kUnicodeEscapeTotalChars = 6;

// UTF-8 encoding of Private Use Area sentinel U+E000 used while round-tripping
// raw non-UTF-8 byte escapes (\u0080..\u00ff) through nlohmann::json.
constexpr std::string_view kPuaSentinelUtf8 = "\xEE\x80\x80";
constexpr unsigned char kPuaUtf8Lead = 0xEE;
constexpr unsigned char kUtf8ContMask = 0x3F;
constexpr unsigned kUtf8ContShiftBits = 6;

struct FlagField {
  std::string_view key;
  std::uint32_t bit;
  bool always_emit;
};

constexpr FlagField kFlagFields[] = {
    {"external", naming::kSourceFlagExternal, true},
    {"optional", naming::kSourceFlagOptional, true},
    {"observer", naming::kSourceFlagObserver, true},
    {"hardware_request", naming::kSourceFlagHardwareRequest, false},
    {"untargeted_outputs", naming::kSourceFlagUntargetedOutputs, false},
    {"operator_arming", naming::kSourceFlagOperatorArming, false},
    {"internal_driver_station", naming::kSourceFlagInternalDriverStation,
     false},
    {"relay", naming::kSourceFlagRelay, false},
    {"latest_only", naming::kSourceFlagLatestOnly, false},
};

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

int HexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + kHexAlphaBase;
  if (c >= 'A' && c <= 'F') return c - 'A' + kHexAlphaBase;
  return -1;
}

// Validates that every `\u` escape inside a JSON string is `\u00XX` (rejecting
// malformed or >0xFF escapes) and tags `\u0080..\u00ff` with a PUA sentinel so
// nlohmann::json preserves the exact raw byte that AppendJsonString escaped.
bool PreprocessRawByteEscapes(std::string_view text, std::string& out,
                              bool& has_raw_bytes) {
  has_raw_bytes = false;
  if (text.find("\\u") == std::string_view::npos) return true;
  out.clear();
  out.reserve(text.size());
  bool in_string = false;
  for (std::size_t i = 0; i < text.size();) {
    const char c = text[i];
    if (!in_string || c == '"') {
      if (c == '"') in_string = !in_string;
      out += c;
      ++i;
      continue;
    }
    if (text.substr(i).starts_with(kPuaSentinelUtf8)) {
      out += "\\uE000\\uE000";
      has_raw_bytes = true;
      i += kPuaSentinelUtf8.size();
      continue;
    }
    if (c != '\\') {
      out += c;
      ++i;
      continue;
    }
    if (i + 1 >= text.size()) return false;
    if (text[i + 1] != 'u') {
      out.append(text.substr(i, 2));
      i += 2;
      continue;
    }
    if (i + kUnicodeEscapeTotalChars > text.size()) return false;
    int code = 0;
    for (std::size_t k = 2; k < kUnicodeEscapeTotalChars; ++k) {
      const int digit = HexDigit(text[i + k]);
      if (digit < 0) return false;
      code = (code << kHexNibbleBits) | digit;
    }
    if (code > static_cast<int>(kByteMask)) return false;
    if (code >= kAsciiLimit) {
      out += "\\uE000\\uE0";
      out.append(text.substr(i + kUnicodeEscapeTotalChars - 2, 2));
      has_raw_bytes = true;
    } else {
      out.append(text.substr(i, kUnicodeEscapeTotalChars));
    }
    i += kUnicodeEscapeTotalChars;
  }
  return true;
}

std::string RestoreRawBytes(std::string value, bool has_raw_bytes) {
  if (!has_raw_bytes) return value;
  std::string out;
  out.reserve(value.size());
  for (std::size_t i = 0; i < value.size();) {
    if (std::string_view{value}.substr(i).starts_with(kPuaSentinelUtf8) &&
        i + 2 * kUtf8SequenceLen3 <= value.size() &&
        static_cast<unsigned char>(value[i + kUtf8SequenceLen3]) ==
            kPuaUtf8Lead) {
      const auto b1 =
          static_cast<unsigned char>(value[i + kUtf8SequenceLen3 + 1]);
      const auto b2 =
          static_cast<unsigned char>(value[i + kUtf8SequenceLen3 + 2]);
      const unsigned code =
          ((b1 & kUtf8ContMask) << kUtf8ContShiftBits) | (b2 & kUtf8ContMask);
      if (code == 0) {
        out += kPuaSentinelUtf8;
      } else {
        out += static_cast<char>(code & kByteMask);
      }
      i += 2 * kUtf8SequenceLen3;
    } else {
      out += value[i++];
    }
  }
  return out;
}

bool ParseJsonChecked(std::string_view text, nlohmann::json& out,
                      bool& has_raw_bytes) {
  std::string prepared;
  if (!PreprocessRawByteEscapes(text, prepared, has_raw_bytes)) return false;
  const std::string_view slice = prepared.empty() ? text : prepared;
  out = nlohmann::json::parse(slice.begin(), slice.end(), nullptr,
                              /*allow_exceptions=*/false);
  return !out.is_discarded();
}

bool ReadInt64(const nlohmann::json& value, std::int64_t& out) {
  if (value.is_number_unsigned()) {
    const auto u = value.get<std::uint64_t>();
    if (u >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      return false;
    }
    out = static_cast<std::int64_t>(u);
    return true;
  }
  if (value.is_number_integer()) {
    out = value.get<std::int64_t>();
    return true;
  }
  return false;
}

bool ReadUint32(const nlohmann::json& value, std::uint32_t& out) {
  if (!value.is_number_unsigned()) return false;
  const auto u = value.get<std::uint64_t>();
  if (u > std::numeric_limits<std::uint32_t>::max()) return false;
  out = static_cast<std::uint32_t>(u);
  return true;
}

bool ReadStringField(const nlohmann::json& obj, std::string_view key,
                     bool has_raw_bytes, std::string& out) {
  const auto it = obj.find(key);
  if (it == obj.end() || !it->is_string()) return false;
  out = RestoreRawBytes(it->get<std::string>(), has_raw_bytes);
  return true;
}

bool ReadBoolFlag(const nlohmann::json& obj, std::string_view key) {
  const auto it = obj.find(key);
  return it != obj.end() && it->is_boolean() && it->get<bool>();
}

bool KindFromString(std::string_view text, event::SourceKind& out) {
  constexpr std::pair<std::string_view, event::SourceKind> kKinds[] = {
      {"TIMER", event::SourceKind::TIMER},
      {"WATCHER", event::SourceKind::WATCHER},
      {"FETCHER", event::SourceKind::FETCHER},
      {"SENDER", event::SourceKind::SENDER},
  };
  for (const auto& [name, kind] : kKinds) {
    if (text == name) {
      out = kind;
      return true;
    }
  }
  return false;
}

bool ParseSourceEntry(const nlohmann::json& entry, bool has_raw_bytes,
                      naming::SourceShape& source, std::string& error) {
  const auto fail = [&](std::string msg) {
    error = std::move(msg);
    return false;
  };
  if (!entry.is_object()) return fail("source entry is not an object");
  std::string kind;
  if (!ReadStringField(entry, "kind", has_raw_bytes, kind)) {
    return fail("source has no kind");
  }
  if (!KindFromString(kind, source.kind)) {
    return fail("unknown source kind '" + kind + "'");
  }
  if (!ReadStringField(entry, "name", has_raw_bytes, source.name)) {
    return fail("source of kind " + kind + " has no name");
  }
  const auto bytes_it = entry.find("message_bytes");
  if (bytes_it == entry.end()) {
    return fail("source '" + source.name + "' has no message_bytes");
  }
  if (!ReadUint32(*bytes_it, source.message_bytes)) {
    return fail("source '" + source.name + "' has invalid message_bytes");
  }
  for (const auto& flag : kFlagFields) {
    if (ReadBoolFlag(entry, flag.key)) source.flags |= flag.bit;
  }
  if (source.kind != event::SourceKind::TIMER) {
    if (!ReadStringField(entry, "schema", has_raw_bytes, source.schema) ||
        source.schema.empty()) {
      return fail("source '" + source.name + "' has no schema");
    }
    std::string hash;
    if (!ReadStringField(entry, "schema_hash", has_raw_bytes, hash) ||
        !DescribeReader::ParseHex(hash, source.schema_hash)) {
      return fail("source '" + source.name + "' has no schema_hash");
    }
    const auto align_it = entry.find("alignment");
    const auto slots_it = entry.find("slots");
    if (align_it == entry.end() || slots_it == entry.end()) {
      return fail("source '" + source.name + "' has no ring layout");
    }
    if (!ReadUint32(*align_it, source.alignment) ||
        !ReadUint32(*slots_it, source.slots)) {
      return fail("source '" + source.name + "' has invalid ring layout");
    }
    if (const auto bfbs_it = entry.find("bfbs"); bfbs_it != entry.end()) {
      if (!bfbs_it->is_string() ||
          !FromBase64(bfbs_it->get_ref<const std::string&>(), source.bfbs)) {
        return fail("source '" + source.name + "' has malformed bfbs");
      }
    }
  }
  return true;
}

bool ParseDescriptionObject(const nlohmann::json& obj, bool has_raw_bytes,
                            Description& out, std::string& error) {
  const auto fail = [&](std::string msg) {
    error = std::move(msg);
    return false;
  };
  out = Description{};
  if (!obj.is_object()) {
    return fail(
        "no describe_version field; the binary did not answer --describe");
  }
  const auto ver_it = obj.find("describe_version");
  if (ver_it == obj.end()) {
    return fail(
        "no describe_version field; the binary did not answer --describe");
  }
  std::int64_t version = 0;
  if (!ReadInt64(*ver_it, version)) return fail("invalid describe_version");
  if (version != kDescribeVersion) {
    return fail("describe_version " + std::to_string(version) + ", expected " +
                std::to_string(kDescribeVersion));
  }
  if (!ReadStringField(obj, "name", has_raw_bytes, out.name)) {
    return fail("no name field");
  }
  if (!ReadStringField(obj, "target", has_raw_bytes, out.target)) {
    return fail("no target field");
  }
  out.reads_graph = ReadBoolFlag(obj, "reads_graph");
  out.holds_stop = ReadBoolFlag(obj, "holds_stop");
  out.abi_update = ReadBoolFlag(obj, "abi_update");

  if (const auto params_it = obj.find("params"); params_it != obj.end()) {
    if (!params_it->is_array()) return fail("malformed params");
    auto& params = out.params.emplace();
    params.reserve(params_it->size());
    for (const auto& entry : *params_it) {
      ParamRead read;
      if (!entry.is_object() || entry.size() != 2 ||
          !ReadStringField(entry, "subsystem", has_raw_bytes, read.subsystem) ||
          !ReadStringField(entry, "key", has_raw_bytes, read.key)) {
        return fail("malformed params");
      }
      params.push_back(std::move(read));
    }
  }

  const auto sources_it = obj.find("sources");
  if (sources_it == obj.end()) return fail("no sources field");
  if (!sources_it->is_array()) return fail("sources is not an array");
  out.sources.reserve(sources_it->size());
  for (const auto& entry : *sources_it) {
    naming::SourceShape source;
    if (!ParseSourceEntry(entry, has_raw_bytes, source, error)) return false;
    out.sources.push_back(std::move(source));
  }
  return true;
}

// Finds the position of a `"describe_version"` key followed by `:` in `text`,
// skipping occurrences inside string values.
std::size_t FindDescribeVersionKey(std::string_view text) {
  static constexpr std::string_view kKey = "\"describe_version\"";
  for (std::size_t pos = text.find(kKey); pos != std::string_view::npos;
       pos = text.find(kKey, pos + kKey.size())) {
    std::size_t cur = pos + kKey.size();
    while (cur < text.size() &&
           std::isspace(static_cast<unsigned char>(text[cur])) != 0) {
      ++cur;
    }
    if (cur < text.size() && text[cur] == ':') return pos;
  }
  return std::string_view::npos;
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

void AppendSourceShapeJson(std::string& out, const naming::SourceShape& source,
                           bool include_bfbs) {
  out += "{\"kind\": ";
  AppendJsonString(out, event::to_string(source.kind));
  out += ", \"name\": ";
  AppendJsonString(out, source.name);
  out += ", \"message_bytes\": " + std::to_string(source.message_bytes);
  for (const auto& flag : kFlagFields) {
    const bool set = (source.flags & flag.bit) != 0;
    if (!flag.always_emit && !set) continue;
    out += ", \"";
    out += flag.key;
    out += "\": ";
    out += set ? "true" : "false";
  }
  if (source.kind != event::SourceKind::TIMER) {
    // The hash as a hex string: a JSON number is a double.
    out += ", \"schema\": ";
    AppendJsonString(out, source.schema);
    out += ", \"schema_hash\": \"" + HexHash(source.schema_hash) + "\"";
    out += ", \"alignment\": " + std::to_string(source.alignment);
    out += ", \"slots\": " + std::to_string(source.slots);
    if (include_bfbs) {
      // Last, so the short fields stay readable at the start of the line.
      out += ", \"bfbs\": \"" + Base64(source.bfbs) + "\"";
    }
  }
  out += "}";
}

std::string SourceShapeToJson(const naming::SourceShape& source,
                              bool include_bfbs) {
  std::string out;
  AppendSourceShapeJson(out, source, include_bfbs);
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
    out += i ? ",\n    " : "\n    ";
    AppendSourceShapeJson(out, description.sources[i], /*include_bfbs=*/true);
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
  const std::size_t key_pos = FindDescribeVersionKey(text);
  if (key_pos == std::string_view::npos) {
    error = "no describe_version field; the binary did not answer --describe";
    return false;
  }
  // Tolerate any banner output printed ahead of the JSON object by scanning
  // backwards from `"describe_version":` for its enclosing `{`.
  for (std::size_t brace = text.rfind('{', key_pos);
       brace != std::string_view::npos;
       brace = brace == 0 ? std::string_view::npos
                          : text.rfind('{', brace - 1)) {
    nlohmann::json obj;
    bool has_raw_bytes = false;
    if (ParseJsonChecked(text.substr(brace), obj, has_raw_bytes) &&
        obj.is_object()) {
      return ParseDescriptionObject(obj, has_raw_bytes, out, error);
    }
  }
  error = "malformed describe JSON";
  return false;
}

bool DescribeReader::ParseGraph(std::string_view text, DeclaredGraph& out,
                                std::string& error) {
  out.clear();
  nlohmann::json root;
  bool has_raw_bytes = false;
  if (!ParseJsonChecked(text, root, has_raw_bytes) || !root.is_array()) {
    error = "not a declared graph (expected a JSON array of descriptions)";
    return false;
  }
  out.reserve(root.size());
  for (const auto& entry : root) {
    Description description;
    if (!ParseDescriptionObject(entry, has_raw_bytes, description, error)) {
      error = "node " + std::to_string(out.size()) + ": " + error;
      return false;
    }
    out.push_back(std::move(description));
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
