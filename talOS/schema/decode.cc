#include "talOS/schema/decode.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/verify.h"

namespace talos::schema {
namespace {

constexpr std::size_t kNumberBufferBytes = 32;
constexpr int kMaxDepth = 32;
constexpr std::size_t kMaxStructVisits = 4096;
constexpr std::size_t kMaxElements = 16384;
constexpr int kHexNibbleBits = 4;
constexpr std::uint8_t kHexNibbleMask = 0xFu;

struct FieldEntry {
  std::string path;
  FieldKind kind;
  std::string text;
};

// Shared sink for DecodeToText (text != nullptr) and WalkFields
// (entries != nullptr), reusing one reflection traversal.
struct DecodeSink {
  std::string* text{nullptr};
  std::vector<FieldEntry>* entries{nullptr};
  std::string path;

  void Put(std::string_view s) const {
    if (text != nullptr) *text += s;
  }
  void Put(char c) const {
    if (text != nullptr) *text += c;
  }
  void Emit(FieldKind kind, std::string_view token) {
    Put(token);
    if (entries != nullptr) {
      entries->push_back({path, kind, std::string{token}});
    }
  }
};

template <typename Float>
void EmitFloatAt(const std::byte* data, DecodeSink& sink) {
  Float value = 0;
  std::memcpy(&value, data, sizeof value);
  char buffer[kNumberBufferBytes];
  const auto result = std::to_chars(buffer, buffer + sizeof buffer, value);
  sink.Emit(FieldKind::kNumber,
            {buffer, static_cast<std::size_t>(result.ptr - buffer)});
}

std::optional<std::string_view> LookupEnumName(const reflection::Schema& schema,
                                               std::int32_t index,
                                               std::int64_t raw_value) {
  if (index < 0 || schema.enums() == nullptr) return std::nullopt;
  const reflection::Enum* enum_def = schema.enums()->Get(index);
  if (enum_def == nullptr || enum_def->values() == nullptr) return std::nullopt;
  for (const reflection::EnumVal* named : *enum_def->values()) {
    if (named != nullptr && named->name() != nullptr &&
        named->value() == raw_value) {
      return named->name()->string_view();
    }
  }
  return std::nullopt;
}

bool VisitStruct(const reflection::Schema& schema,
                 const reflection::Object& object, const std::byte* data,
                 DecodeSink& sink, int depth, std::vector<bool>& open,
                 std::size_t& visits, std::size_t& elements);

// A scalar, enum or nested struct of `base`/`index` at `data`.
bool VisitValue(const reflection::Schema& schema, reflection::BaseType base,
                std::int32_t index, const std::byte* data, DecodeSink& sink,
                int depth, std::vector<bool>& open, std::size_t& visits,
                std::size_t& elements) {
  using reflection::BaseType;
  std::size_t size = 0;
  if (!ValueSize(schema, base, index, size)) return false;
  if (base == BaseType::Obj) {
    const auto uidx = static_cast<std::size_t>(index);
    if (uidx >= open.size() || open[uidx]) return false;
    open[uidx] = true;
    const bool ok = VisitStruct(schema, *schema.objects()->Get(index), data,
                                sink, depth, open, visits, elements);
    open[uidx] = false;
    return ok;
  }
  if (elements >= kMaxElements) return false;
  ++elements;
  if (base == BaseType::Float) {
    EmitFloatAt<float>(data, sink);
    return true;
  }
  if (base == BaseType::Double) {
    EmitFloatAt<double>(data, sink);
    return true;
  }
  if (base == BaseType::ULong) {
    std::uint64_t value = 0;
    std::memcpy(&value, data, sizeof value);
    if (const auto name =
            LookupEnumName(schema, index, static_cast<std::int64_t>(value))) {
      sink.Emit(FieldKind::kEnum, *name);
    } else {
      sink.Emit(FieldKind::kNumber, std::to_string(value));
    }
    return true;
  }
  const std::int64_t value = ReadInt64(base, data);
  if (base == BaseType::Bool) {
    sink.Emit(FieldKind::kBool, value != 0 ? "true" : "false");
  } else if (const auto name = LookupEnumName(schema, index, value)) {
    sink.Emit(FieldKind::kEnum, *name);
  } else {
    sink.Emit(FieldKind::kNumber, std::to_string(value));
  }
  return true;
}

bool VisitStruct(const reflection::Schema& schema,
                 const reflection::Object& object, const std::byte* data,
                 DecodeSink& sink, int depth, std::vector<bool>& open,
                 std::size_t& visits, std::size_t& elements) {
  if (depth >= kMaxDepth || visits >= kMaxStructVisits || !object.is_struct() ||
      object.bytesize() <= 0 || object.fields() == nullptr) {
    return false;
  }
  ++visits;
  // reflection lists fields by name; print them as declared.
  std::vector<const reflection::Field*> fields(object.fields()->begin(),
                                               object.fields()->end());
  for (const reflection::Field* field : fields) {
    if (field == nullptr || field->type() == nullptr ||
        field->name() == nullptr) {
      return false;
    }
  }
  std::sort(fields.begin(), fields.end(),
            [](const reflection::Field* a, const reflection::Field* b) {
              return a->id() < b->id();
            });
  sink.Put('{');
  const std::size_t base_path_len = sink.path.size();
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const reflection::Field& field = *fields[i];
    const reflection::Type& type = *field.type();
    const bool array = type.base_type() == reflection::BaseType::Array;
    std::size_t element_bytes = 0;
    if (!ValueSize(schema, array ? type.element() : type.base_type(),
                   type.index(), element_bytes)) {
      return false;
    }
    const std::size_t count = array ? type.fixed_length() : 1;
    const auto bytes = static_cast<std::size_t>(object.bytesize());
    if (count == 0 || field.offset() > bytes ||
        element_bytes > (bytes - field.offset()) / count ||
        count > kMaxElements - elements) {
      return false;
    }
    if (i != 0) sink.Put(", ");
    sink.Put(field.name()->string_view());
    sink.Put(": ");
    if (sink.entries != nullptr) {
      if (base_path_len != 0) sink.path += '.';
      sink.path.append(field.name()->string_view());
    }
    const std::byte* at = data + field.offset();
    if (!array) {
      if (!VisitValue(schema, type.base_type(), type.index(), at, sink,
                      depth + 1, open, visits, elements)) {
        return false;
      }
      sink.path.resize(base_path_len);
      continue;
    }
    sink.Put('[');
    const std::size_t field_path_len = sink.path.size();
    for (std::uint16_t k = 0; k < type.fixed_length(); ++k) {
      if (k != 0) sink.Put(", ");
      if (sink.entries != nullptr) {
        sink.path.append("[").append(std::to_string(k)).append("]");
      }
      if (!VisitValue(schema, type.element(), type.index(),
                      at + k * element_bytes, sink, depth + 1, open, visits,
                      elements)) {
        return false;
      }
      sink.path.resize(field_path_len);
    }
    sink.Put(']');
    sink.path.resize(base_path_len);
  }
  sink.Put('}');
  return true;
}

void AppendHex(std::span<const std::byte> payload, std::string& out) {
  std::size_t stored = payload.size();
  while (stored > 0 && payload[stored - 1] == std::byte{0}) --stored;
  out += "bytes=" + std::to_string(payload.size()) + " hex=";
  static constexpr char kHex[] = "0123456789abcdef";
  const std::size_t shown = std::min(stored, kMaxHexBytes);
  for (std::size_t i = 0; i < shown; ++i) {
    const auto byte = static_cast<std::uint8_t>(payload[i]);
    out += kHex[byte >> kHexNibbleBits];
    out += kHex[byte & kHexNibbleMask];
  }
  if (shown < stored) {
    out += "...(+" + std::to_string(stored - shown) + ")";
  }
}

// `name` from `bfbs`, or why it cannot be (when sink.text is non-null).
void VisitMessage(const std::string& bfbs, std::string_view name,
                  std::span<const std::byte> payload, DecodeSink& sink) {
  const reflection::Schema* verified = VerifySchema(bfbs);
  if (verified == nullptr) {
    sink.Put("<schema bytes are not a reflection schema>");
    return;
  }
  const reflection::Schema& schema = *verified;
  const reflection::Object* object =
      schema.objects() != nullptr
          ? schema.objects()->LookupByKey(std::string{name}.c_str())
          : nullptr;
  if (object == nullptr || !object->is_struct()) {
    sink.Put("<schema has no struct ");
    sink.Put(name);
    sink.Put('>');
    return;
  }
  if (payload.size() != static_cast<std::size_t>(object->bytesize())) {
    sink.Put("<" + std::to_string(payload.size()) + " bytes, " +
             std::string{name} + " is " + std::to_string(object->bytesize()) +
             ">");
    return;
  }
  const std::size_t text_start = sink.text != nullptr ? sink.text->size() : 0;
  const std::size_t entries_start =
      sink.entries != nullptr ? sink.entries->size() : 0;
  std::vector<bool> open = InitOpenObjects(schema, *object);
  std::size_t visits = 0;
  std::size_t elements = 0;
  if (!VisitStruct(schema, *object, payload.data(), sink, 0, open, visits,
                   elements)) {
    if (sink.text != nullptr) sink.text->resize(text_start);
    sink.Put("<invalid struct schema>");
    if (sink.entries != nullptr) sink.entries->resize(entries_start);
  }
}

void DecodePayload(const Identity& identity, std::span<const std::byte> payload,
                   DecodeSink& sink) {
  if (identity.bfbs.empty()) {
    if (sink.text != nullptr) AppendHex(payload, *sink.text);
    return;
  }
  const std::string_view inner = EnvelopeInner(identity.name);
  if (inner.empty()) {
    VisitMessage(identity.bfbs, identity.name, payload, sink);
    return;
  }
  if (payload.size() < kEnvelopeHeaderBytes) {
    sink.Put("<" + std::to_string(payload.size()) +
             " bytes, shorter than a target envelope header>");
    return;
  }
  std::uint64_t mode_since_us = 0;
  std::memcpy(&mode_since_us, payload.data(), sizeof mode_since_us);
  const std::string mode_text = std::to_string(mode_since_us);
  const std::string_view active_text =
      payload[kEnvelopeActiveOffset] != std::byte{0} ? "true" : "false";
  sink.Put("{mode_since_us: ");
  sink.Put(mode_text);
  sink.Put(", active: ");
  sink.Put(active_text);
  sink.Put(", message: ");
  if (sink.entries != nullptr) {
    sink.entries->push_back({"mode_since_us", FieldKind::kNumber, mode_text});
    sink.entries->push_back(
        {"active", FieldKind::kBool, std::string{active_text}});
    sink.path = "message";
  }
  VisitMessage(identity.bfbs, inner, payload.subspan(kEnvelopeHeaderBytes),
               sink);
  sink.Put('}');
}

nlohmann::ordered_json FloatToJson(float value) {
  if (std::isnan(value)) return "nan";
  if (std::isinf(value)) return std::signbit(value) ? "-inf" : "inf";
  char buffer[kNumberBufferBytes];
  const auto result = std::to_chars(buffer, buffer + sizeof buffer - 1, value);
  *result.ptr = '\0';
  return std::strtod(buffer, nullptr);
}

nlohmann::ordered_json DoubleToJson(double value) {
  if (std::isnan(value)) return "nan";
  if (std::isinf(value)) return std::signbit(value) ? "-inf" : "inf";
  return value;
}

bool DecodeStructJson(const reflection::Schema& schema,
                      const reflection::Object& object, const std::byte* data,
                      int depth, std::vector<bool>& open, std::size_t& visits,
                      std::size_t& elements, nlohmann::ordered_json& out);

bool DecodeValueJson(const reflection::Schema& schema,
                     reflection::BaseType base, std::int32_t index,
                     const std::byte* data, int depth, std::vector<bool>& open,
                     std::size_t& visits, std::size_t& elements,
                     nlohmann::ordered_json& out) {
  using reflection::BaseType;
  std::size_t size = 0;
  if (!ValueSize(schema, base, index, size)) return false;
  if (base == BaseType::Obj) {
    const auto uidx = static_cast<std::size_t>(index);
    if (uidx >= open.size() || open[uidx]) return false;
    open[uidx] = true;
    const bool ok = DecodeStructJson(schema, *schema.objects()->Get(index),
                                     data, depth, open, visits, elements, out);
    open[uidx] = false;
    return ok;
  }
  if (elements >= kMaxElements) return false;
  ++elements;
  if (base == BaseType::Float) {
    float value = 0;
    std::memcpy(&value, data, sizeof value);
    out = FloatToJson(value);
    return true;
  }
  if (base == BaseType::Double) {
    double value = 0;
    std::memcpy(&value, data, sizeof value);
    out = DoubleToJson(value);
    return true;
  }
  if (base == BaseType::ULong) {
    std::uint64_t value = 0;
    std::memcpy(&value, data, sizeof value);
    if (const auto name =
            LookupEnumName(schema, index, static_cast<std::int64_t>(value))) {
      out = std::string{*name};
    } else {
      out = value;
    }
    return true;
  }
  const std::int64_t value = ReadInt64(base, data);
  if (base == BaseType::Bool) {
    out = (value != 0);
  } else if (const auto name = LookupEnumName(schema, index, value)) {
    out = std::string{*name};
  } else {
    out = value;
  }
  return true;
}

bool DecodeStructJson(const reflection::Schema& schema,
                      const reflection::Object& object, const std::byte* data,
                      int depth, std::vector<bool>& open, std::size_t& visits,
                      std::size_t& elements, nlohmann::ordered_json& out) {
  if (depth >= kMaxDepth || visits >= kMaxStructVisits || !object.is_struct() ||
      object.bytesize() <= 0 || object.fields() == nullptr) {
    return false;
  }
  ++visits;
  std::vector<const reflection::Field*> fields(object.fields()->begin(),
                                               object.fields()->end());
  for (const reflection::Field* field : fields) {
    if (field == nullptr || field->type() == nullptr ||
        field->name() == nullptr) {
      return false;
    }
  }
  std::sort(fields.begin(), fields.end(),
            [](const reflection::Field* a, const reflection::Field* b) {
              return a->id() < b->id();
            });
  nlohmann::ordered_json obj = nlohmann::ordered_json::object();
  const auto bytes = static_cast<std::size_t>(object.bytesize());
  for (const reflection::Field* field_ptr : fields) {
    const reflection::Field& field = *field_ptr;
    const reflection::Type& type = *field.type();
    const bool array = type.base_type() == reflection::BaseType::Array;
    std::size_t element_bytes = 0;
    if (!ValueSize(schema, array ? type.element() : type.base_type(),
                   type.index(), element_bytes)) {
      return false;
    }
    const std::size_t count = array ? type.fixed_length() : 1;
    if (count == 0 || field.offset() > bytes ||
        element_bytes > (bytes - field.offset()) / count ||
        count > kMaxElements - elements) {
      return false;
    }
    const std::byte* at = data + field.offset();
    const std::string field_name{field.name()->string_view()};
    if (!array) {
      nlohmann::ordered_json value;
      if (!DecodeValueJson(schema, type.base_type(), type.index(), at,
                           depth + 1, open, visits, elements, value)) {
        return false;
      }
      obj[field_name] = std::move(value);
      continue;
    }
    nlohmann::ordered_json items = nlohmann::ordered_json::array();
    for (std::uint16_t k = 0; k < type.fixed_length(); ++k) {
      nlohmann::ordered_json item;
      if (!DecodeValueJson(schema, type.element(), type.index(),
                           at + k * element_bytes, depth + 1, open, visits,
                           elements, item)) {
        return false;
      }
      items.push_back(std::move(item));
    }
    obj[field_name] = std::move(items);
  }
  out = std::move(obj);
  return true;
}

nlohmann::ordered_json HexJson(std::span<const std::byte> payload) {
  std::size_t stored = payload.size();
  while (stored > 0 && payload[stored - 1] == std::byte{0}) --stored;
  static constexpr char kHex[] = "0123456789abcdef";
  const std::size_t shown = std::min(stored, kMaxHexBytes);
  std::string hex;
  hex.reserve(shown * 2);
  for (std::size_t i = 0; i < shown; ++i) {
    const auto byte = static_cast<std::uint8_t>(payload[i]);
    hex += kHex[byte >> kHexNibbleBits];
    hex += kHex[byte & kHexNibbleMask];
  }
  nlohmann::ordered_json doc = {{"bytes", payload.size()},
                                {"hex", std::move(hex)}};
  if (shown < stored) {
    doc["truncated_bytes"] = stored - shown;
  }
  return doc;
}

nlohmann::ordered_json DecodeMessageJson(const std::string& bfbs,
                                         std::string_view name,
                                         std::span<const std::byte> payload) {
  const reflection::Schema* verified = VerifySchema(bfbs);
  if (verified == nullptr) {
    return {{"error", "schema bytes are not a reflection schema"}};
  }
  const reflection::Schema& schema = *verified;
  const reflection::Object* object =
      schema.objects() != nullptr
          ? schema.objects()->LookupByKey(std::string{name}.c_str())
          : nullptr;
  if (object == nullptr || !object->is_struct()) {
    return {{"error", "schema has no struct " + std::string{name}}};
  }
  if (payload.size() != static_cast<std::size_t>(object->bytesize())) {
    return {{"error", std::to_string(payload.size()) + " bytes, " +
                          std::string{name} + " is " +
                          std::to_string(object->bytesize())}};
  }
  std::vector<bool> open = InitOpenObjects(schema, *object);
  std::size_t visits = 0;
  std::size_t elements = 0;
  nlohmann::ordered_json out;
  if (!DecodeStructJson(schema, *object, payload.data(), 0, open, visits,
                        elements, out)) {
    return {{"error", "invalid struct schema"}};
  }
  return out;
}

}  // namespace

std::string DecodeToText(const Identity& identity,
                         std::span<const std::byte> payload) {
  std::string out;
  DecodeSink sink{.text = &out};
  DecodePayload(identity, payload, sink);
  return out;
}

nlohmann::ordered_json DecodeToJson(const Identity& identity,
                                    std::span<const std::byte> payload) {
  if (identity.bfbs.empty()) {
    return HexJson(payload);
  }
  const std::string_view inner = EnvelopeInner(identity.name);
  if (inner.empty()) {
    return DecodeMessageJson(identity.bfbs, identity.name, payload);
  }
  if (payload.size() < kEnvelopeHeaderBytes) {
    return {{"error", std::to_string(payload.size()) +
                          " bytes, shorter than a target envelope header"}};
  }
  std::uint64_t mode_since_us = 0;
  std::memcpy(&mode_since_us, payload.data(), sizeof mode_since_us);
  const bool active = payload[kEnvelopeActiveOffset] != std::byte{0};
  return {
      {"mode_since_us", mode_since_us},
      {"active", active},
      {"message", DecodeMessageJson(identity.bfbs, inner,
                                    payload.subspan(kEnvelopeHeaderBytes))}};
}

void WalkFields(const Identity& identity, std::span<const std::byte> payload,
                const FieldVisitor& visit) {
  std::vector<FieldEntry> entries;
  DecodeSink sink{.entries = &entries};
  DecodePayload(identity, payload, sink);
  for (const FieldEntry& entry : entries) {
    visit(entry.path, entry.kind, entry.text);
  }
}

}  // namespace talos::schema
