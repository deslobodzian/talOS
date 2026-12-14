#include "talOS/telemetry/node_test_support.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/wire.h"

namespace talos::telemetry::test_support {

using Talos::Telemetry::Frame;

std::string TelemetryToml(const TelemetryTomlOptions& opts) {
  std::string out = "[robot]\nperiod_us = 10000\n";
  if (opts.include_studio || !opts.pose_topic.empty() ||
      !opts.dashboard.empty()) {
    out += "[studio]\ntopic = \"/talos/telemetry\"\n";
    if (!opts.pose_topic.empty()) {
      out += "pose_topic = \"" + std::string{opts.pose_topic} + "\"\n";
    }
    if (!opts.dashboard.empty()) {
      out += "dashboard = \"" + std::string{opts.dashboard} + "\"\n";
    }
  }
  int can_id = 1;
  for (const auto& sub : opts.subsystems) {
    if (!sub.node.empty() || !sub.extra.empty()) {
      out += "[subsystems." + std::string{sub.name} + "]\n";
      if (!sub.node.empty()) {
        out += "node = \"" + std::string{sub.node} + "\"\n";
      }
      out += sub.extra;
    }
    if (!sub.motor.empty()) {
      out += "[subsystems." + std::string{sub.name} + ".motors." +
             std::string{sub.motor} +
             "]\ncan_id = " + std::to_string(can_id++) + "\n";
    }
  }
  out += "[subsystems.telemetry]\nnode = \"//talOS/telemetry:node\"\n";
  out += opts.telemetry_keys;
  out += opts.trailing;
  return out;
}

SubsystemToml Sub(std::string_view name, std::string_view node,
                  std::string_view motor, std::string extra) {
  return SubsystemToml{name, node.empty() ? std::string_view{} : node,
                       std::move(extra), motor};
}

std::string MakeDoubleStructSchema(std::string_view object_name,
                                   std::size_t count, std::size_t name_bytes) {
  flatbuffers::FlatBufferBuilder builder;
  std::vector<flatbuffers::Offset<reflection::Field>> fields;
  fields.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    std::string name = std::to_string(i);
    if (name.size() < name_bytes) name.resize(name_bytes, 'x');
    const auto field_name = builder.CreateString(name);
    reflection::TypeBuilder type_builder{builder};
    type_builder.add_base_type(reflection::BaseType::Double);
    type_builder.add_index(-1);
    const auto type = type_builder.Finish();
    reflection::FieldBuilder field_builder{builder};
    field_builder.add_name(field_name);
    field_builder.add_type(type);
    field_builder.add_id(static_cast<std::uint16_t>(i));
    field_builder.add_offset(static_cast<std::uint16_t>(i * sizeof(double)));
    fields.push_back(field_builder.Finish());
  }
  const auto obj_name = builder.CreateString(object_name);
  const auto field_vector = builder.CreateVector(fields);
  reflection::ObjectBuilder object_builder{builder};
  object_builder.add_name(obj_name);
  object_builder.add_fields(field_vector);
  object_builder.add_is_struct(true);
  object_builder.add_minalign(8);
  object_builder.add_bytesize(
      static_cast<std::int32_t>(count * sizeof(double)));
  const auto object = object_builder.Finish();
  const auto objects = builder.CreateVector(
      std::vector<flatbuffers::Offset<reflection::Object>>{object});
  const auto enums = builder.CreateVector(
      std::vector<flatbuffers::Offset<reflection::Enum>>{});
  reflection::SchemaBuilder schema_builder{builder};
  schema_builder.add_objects(objects);
  schema_builder.add_enums(enums);
  reflection::FinishSchemaBuffer(builder, schema_builder.Finish());
  return {reinterpret_cast<const char*>(builder.GetBufferPointer()),
          builder.GetSize()};
}

void ExpectZeroChassis(const Frame* frame) {
  ASSERT_NE(frame, nullptr);
  ASSERT_NE(frame->chassis(), nullptr);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->y(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->z(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->roll(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->pitch(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->yaw(), 0.0);
}

const Frame* FrameHolder::get() const {
  if (bytes.empty()) return nullptr;
  const auto payload = telemetry_wire::payload(bytes);
  if (payload.size() != bytes.size()) return nullptr;
  flatbuffers::Verifier verifier{
      reinterpret_cast<const std::uint8_t*>(payload.data()), payload.size()};
  if (!Talos::Telemetry::VerifySizePrefixedFrameBuffer(verifier)) {
    return nullptr;
  }
  return Talos::Telemetry::GetSizePrefixedFrame(bytes.data());
}

FrameHolder LatestFrame(const testing::Sim& sim, std::string_view topic) {
  auto bytes = sim.latest_bytes(topic);
  if (!bytes) return FrameHolder{};
  return FrameHolder{std::move(*bytes)};
}

std::map<std::string, const ChannelDef*> DictionaryMap(
    const Telemetry& telemetry) {
  std::map<std::string, const ChannelDef*> out;
  for (const auto& def : telemetry.dictionary()) {
    out[def.name] = &def;
  }
  return out;
}

std::map<std::string, std::uint64_t> DecodeRaw(const Telemetry& telemetry,
                                               const Frame* frame) {
  std::map<std::string, std::uint64_t> out;
  if (!frame || !frame->channels() || !frame->values()) return out;
  const auto& dict = telemetry.dictionary();
  for (std::size_t i = 0; i < frame->channels()->size(); ++i) {
    out[dict.at(frame->channels()->Get(i)).name] = frame->values()->Get(i);
  }
  return out;
}

std::map<std::string, double> DecodeChannels(const Telemetry& telemetry,
                                             const Frame* frame) {
  std::map<std::string, double> out;
  const auto by_name = DictionaryMap(telemetry);
  for (const auto& [name, raw] : DecodeRaw(telemetry, frame)) {
    switch (by_name.at(name)->kind) {
      case Talos::Telemetry::ChannelKind_Int:
        out[name] = static_cast<double>(static_cast<std::int64_t>(raw));
        break;
      case Talos::Telemetry::ChannelKind_UInt:
      case Talos::Telemetry::ChannelKind_Bool:
        out[name] = static_cast<double>(raw);
        break;
      default:
        out[name] = DoubleFromRaw(raw);
    }
  }
  return out;
}

std::map<std::string, double> DecodeChannels(const Telemetry& telemetry,
                                             const FrameHolder& holder) {
  return DecodeChannels(telemetry, holder.get());
}

}  // namespace talos::telemetry::test_support
