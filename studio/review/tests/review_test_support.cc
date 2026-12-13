#include "studio/review/tests/review_test_support.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <utility>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "talOS/driver_station/driver_station.h"

namespace studio::review::test_support {
namespace {

namespace ds = talos::driver_station;
namespace fs = std::filesystem;
namespace hw = talos::hardware;
namespace tlog = talos::event::log;
using talos::event::Context;
using talos::event::EventKind;
using talos::event::MonotonicTime;
using talos::event::Registration;
using talos::event::SourceKind;
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;

}  // namespace

Registration MakeCustomReg(std::uint16_t id, std::string name,
                           std::size_t message_bytes,
                           talos::schema::Identity schema, SourceKind kind) {
  Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::move(name);
  reg.message_bytes = message_bytes;
  reg.schema = std::move(schema);
  return reg;
}

hw::Packet EncodeDs(std::uint32_t flags, float match_time_s) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  data.fms.match_time_s = match_time_s;
  hw::Packet pkt{};
  pkt.size = static_cast<std::uint32_t>(ds::Encode(data, pkt.data));
  EXPECT_GT(pkt.size, 0u);
  return pkt;
}

hw::Packet EncodeHwState(const hw::State& s) {
  hw::Packet pkt{};
  pkt.size = static_cast<std::uint32_t>(hw::Encode(s, pkt.data));
  EXPECT_GT(pkt.size, 0u);
  return pkt;
}

LogFixtureBuilder::LogFixtureBuilder(
    const std::string& path, const std::string& process,
    const std::vector<Registration>& regs, std::int64_t start_ns,
    std::size_t buf_bytes, std::size_t max_files, std::uint64_t session_id)
    : writer_{path, process,
              tlog::LogWriterOptions{buf_bytes, max_files, false}, session_id} {
  writer_.start(regs, MonotonicTime::from_nanos(start_ns));
}

void LogFixtureBuilder::SendBytes(std::uint16_t id, std::int64_t time_ns,
                                  std::span<const std::byte> bytes,
                                  std::optional<std::int64_t> publish_ns) {
  Context ctx{};
  ctx.dispatch_index = ++seq_;
  ctx.event_time = MonotonicTime::from_nanos(time_ns);
  ctx.now = MonotonicTime::from_nanos(publish_ns.value_or(time_ns));
  writer_.send(ctx, id, bytes, 0, seq_);
}

void LogFixtureBuilder::DispatchBytes(std::uint16_t id, std::int64_t event_ns,
                                      std::int64_t publish_ns,
                                      std::span<const std::byte> bytes,
                                      EventKind kind) {
  Context ctx{};
  ctx.kind = kind;
  ctx.source_id = id;
  ctx.dispatch_index = ++seq_;
  ctx.sequence = seq_;
  ctx.event_time = ctx.now = MonotonicTime::from_nanos(event_ns);
  ctx.publish_time = MonotonicTime::from_nanos(publish_ns);
  writer_.dispatch(ctx, bytes);
}

void LogFixtureBuilder::Finish() {
  writer_.flush();
  ASSERT_FALSE(writer_.failed()) << writer_.error();
}

void PatchManifest(const std::string& dir, std::string_view insertion) {
  std::string text = ReadTextFile(dir + "/manifest.json");
  text.insert(1, insertion);
  WriteTextFile(dir + "/manifest.json", text);
}

const Sample* FindSample(const std::vector<Sample>& snap, ChannelRef ref) {
  const auto it = std::find_if(snap.begin(), snap.end(), [&](const Sample& s) {
    return s.channel.topic == ref.topic && s.channel.channel == ref.channel;
  });
  return it == snap.end() ? nullptr : &*it;
}

bool HasChannel(const nlohmann::json& doc, std::string_view name) {
  for (const auto& ch : doc["channels"]) {
    if (ch["name"] == name) return true;
  }
  return false;
}

std::string SelfContainingSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto type = reflection::CreateType(fbb, reflection::BaseType::Obj,
                                           reflection::BaseType::None, 0, 0, 1);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "inner", type, 0, 0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "t.Loop", &fields, true, 1, 1)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

std::string MultiAlertSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto bool_type = reflection::CreateType(
      fbb, reflection::BaseType::Bool, reflection::BaseType::None, -1, 0, 1);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "alert_error_held", bool_type, 0, 0),
      reflection::CreateFieldDirect(fbb, "alert_error_late", bool_type, 1, 1),
      reflection::CreateFieldDirect(fbb, "alert_warning_flap", bool_type, 2, 2),
  };
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "review_test.MultiAlert", &fields,
                                     /*is_struct=*/true, /*minalign=*/1,
                                     /*bytesize=*/3),
  };
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

void SendMultiAlert(LogFixtureBuilder& log, std::int64_t offset_ms, bool held,
                    bool late, bool flap) {
  const std::array<std::byte, 3> payload{
      static_cast<std::byte>(held ? 1 : 0),
      static_cast<std::byte>(late ? 1 : 0),
      static_cast<std::byte>(flap ? 1 : 0),
  };
  log.SendBytes(2, testing::kStartNs + offset_ms * kMs, payload);
}

std::string ManyBoolsSchema(const std::string& struct_name,
                            const std::string& prefix, std::uint16_t count) {
  flatbuffers::FlatBufferBuilder fbb;
  const auto bool_type = reflection::CreateType(
      fbb, reflection::BaseType::Bool, reflection::BaseType::None, -1, 0, 1);
  std::vector<std::pair<std::string, std::uint16_t>> names;
  names.reserve(count);
  for (std::uint16_t i = 0; i < count; ++i) {
    names.emplace_back(prefix + std::to_string(i), i);
  }
  std::sort(names.begin(), names.end());
  std::vector<flatbuffers::Offset<reflection::Field>> fields;
  fields.reserve(count);
  for (const auto& [name, id] : names) {
    fields.push_back(
        reflection::CreateFieldDirect(fbb, name.c_str(), bool_type, id, id));
  }
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, struct_name.c_str(), &fields,
                                     /*is_struct=*/true, /*minalign=*/1,
                                     /*bytesize=*/count),
  };
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

void WriteManyBoolTopicsLog(
    const std::string& tlog_path, const std::string& proc,
    const std::string& schema_suffix, const std::string& topic_prefix,
    const std::string& field_prefix, std::size_t topic_count,
    std::uint16_t fields_per_topic, std::uint64_t hash_base) {
  const std::string schema_name = "review_test." + schema_suffix;
  const std::string bfbs =
      ManyBoolsSchema(schema_name, field_prefix, fields_per_topic);
  std::vector<Registration> regs;
  regs.reserve(topic_count);
  for (std::size_t t = 0; t < topic_count; ++t) {
    regs.push_back(
        MakeCustomReg(static_cast<std::uint16_t>(t + 1),
                      "/" + topic_prefix + std::to_string(t) + "/state",
                      fields_per_topic, {schema_name, hash_base + t, bfbs}));
  }
  LogFixtureBuilder log(tlog_path, proc, regs, testing::kStartNs, 65536);
  const std::vector<std::byte> payload(fields_per_topic, std::byte{1});
  for (std::size_t t = 0; t < topic_count; ++t) {
    log.SendBytes(static_cast<std::uint16_t>(t + 1), testing::kStartNs,
                  payload);
  }
  log.Finish();
}

std::string NestedStructSchema(std::size_t depth) {
  flatbuffers::FlatBufferBuilder fbb;
  std::vector<flatbuffers::Offset<reflection::Object>> objects;
  objects.reserve(depth + 1);
  const auto obj_name = [](std::size_t i) {
    return std::string{"t.D"} + (i < 10 ? "0" : "") + std::to_string(i);
  };
  for (std::size_t i = 0; i <= depth; ++i) {
    std::vector<flatbuffers::Offset<reflection::Field>> fields;
    if (i < depth) {
      const auto child_type = reflection::CreateType(
          fbb, reflection::BaseType::Obj, reflection::BaseType::None,
          static_cast<std::int32_t>(i + 1), 0, 1);
      fields.push_back(
          reflection::CreateFieldDirect(fbb, "inner", child_type, 0, 0));
    } else {
      const auto bool_type =
          reflection::CreateType(fbb, reflection::BaseType::Bool,
                                 reflection::BaseType::None, -1, 0, 1);
      fields.push_back(
          reflection::CreateFieldDirect(fbb, "leaf", bool_type, 0, 0));
    }
    objects.push_back(reflection::CreateObjectDirect(
        fbb, obj_name(i).c_str(), &fields, /*is_struct=*/true, /*minalign=*/1,
        /*bytesize=*/1));
  }
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

std::string WideStructSchema(const std::string& struct_name) {
  flatbuffers::FlatBufferBuilder fbb;
  const auto double_type = reflection::CreateType(
      fbb, reflection::BaseType::Double, reflection::BaseType::None, -1, 0, 8);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "position_m", double_type, 0, 0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, struct_name.c_str(), &fields,
                                     /*is_struct=*/true, /*minalign=*/8,
                                     /*bytesize=*/1024)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

std::string BridgeStatusProtocolSchema() {
  flatbuffers::FlatBufferBuilder fbb;
  const auto ushort_type = reflection::CreateType(
      fbb, reflection::BaseType::UShort, reflection::BaseType::None, -1, 0, 2);
  std::vector<flatbuffers::Offset<reflection::Field>> fields{
      reflection::CreateFieldDirect(fbb, "protocol_version_id", ushort_type, 0,
                                    0)};
  std::vector<flatbuffers::Offset<reflection::Object>> objects{
      reflection::CreateObjectDirect(fbb, "bridge.BridgeStatus", &fields,
                                     /*is_struct=*/true, /*minalign=*/2,
                                     /*bytesize=*/2)};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

ScopedTempDir* ReviewFixture::root_ = nullptr;

ReviewFixture::ScopedSession::ScopedSession(std::string id, bool with_fixture)
    : id_{std::move(id)}, dir_{Library() + "/" + id_} {
  if (with_fixture) {
    testing::WriteFixtureSession(dir_);
  } else {
    fs::create_directories(dir_);
  }
}

ReviewFixture::ScopedSession::~ScopedSession() {
  if (dir_.empty()) return;
  std::error_code ec;
  fs::remove_all(dir_, ec);
}

ReviewFixture::ScopedSession::ScopedSession(ScopedSession&& other) noexcept
    : id_{std::move(other.id_)}, dir_{std::exchange(other.dir_, {})} {}

std::string ReviewFixture::ScopedSession::file(std::string_view rel) const {
  return dir_ + "/" + std::string{rel};
}

void ReviewFixture::SetUpTestSuite() {
  root_ = new ScopedTempDir();
  testing::WriteFixtureSession(Library() + "/s1");
}

void ReviewFixture::TearDownTestSuite() {
  delete root_;
  root_ = nullptr;
}

std::string ReviewFixture::Directory() { return root_->path().string(); }

std::string ReviewFixture::Library() {
  return (root_->path() / "library").string();
}

}  // namespace studio::review::test_support
