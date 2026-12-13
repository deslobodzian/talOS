#pragma once

// One message's bytes as text, from the topic's schema identity
// (talOS/schema/identity.h) alone: what log_dump prints for every record.
//
//   a talos_messages struct    {position_m: 1.5, mode: TRACKING, gains: [1, 2]}
//                              field names in declaration order, read with
//                              flatbuffers/reflection.h from the identity's
//                              bfbs; enums print their value's name
//   talos.TargetEnvelope<M>    {mode_since_us: 1200, active: true,
//                               message: {...M...}}
//   a layout with no bfbs      bytes=1436 hex=0a01ff... (talos.Bytes,
//   (byte topics, the          talos.hardware.Packet): the payload without
//   hardware packet)           its trailing zeros, the first kMaxHexBytes
//                              of it in hex
//
// Never throws: a payload of the wrong size, or a bfbs that does not name
// the struct, prints why in place of the fields.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <string_view>

#include "talOS/schema/identity.h"

namespace talos::schema {

inline constexpr std::size_t kMaxHexBytes = 64;

enum class FieldKind : std::uint8_t { kBool, kNumber, kEnum };

using FieldVisitor = std::function<void(const std::string& path, FieldKind kind,
                                        std::string_view text)>;

std::string DecodeToText(const Identity& schema,
                         std::span<const std::byte> payload);

// Decodes one message payload into structured JSON preserving declaration field
// order, exact 64-bit integer values, enum labels (or integer value when
// unnamed), and non-finite floats as "nan"/"inf"/"-inf". Byte-only schemas
// produce {"bytes": N, "hex": "..."}. Undecodable payloads or invalid schemas
// produce {"error": "..."}. Never throws.
nlohmann::ordered_json DecodeToJson(const Identity& schema,
                                    std::span<const std::byte> payload);

// Walks every scalar and enum leaf of a verified struct (or TargetEnvelope)
// payload in declaration order, invoking `visit(path, kind, text)` with dotted
// / indexed paths (`a.b[0]`) and the same scalar formatting as DecodeToText.
// Visits nothing for byte-only schemas or undecodable payloads. Never throws.
void WalkFields(const Identity& schema, std::span<const std::byte> payload,
                const FieldVisitor& visit);

}  // namespace talos::schema
