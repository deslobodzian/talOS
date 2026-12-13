#pragma once

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/review/session.h"
#include "studio/review/testdata/fixture.h"
#include "talOS/events/context.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"

namespace studio::review::test_support {

inline constexpr std::int64_t kMs = 1'000'000;
inline constexpr std::int64_t kSecond = 1'000 * kMs;
inline constexpr std::size_t kDefaultCacheBytes = 1u << 20;

// Builds a Registration for any FlatBuffers struct T (carrying its reflection
// schema) or talos::hardware::Packet (schema name + hash only).
template <typename T>
talos::event::Registration MakeReg(
    std::uint16_t id, std::string name,
    talos::event::SourceKind kind = talos::event::SourceKind::SENDER) {
  using D = talos::Descriptor<T>;
  talos::event::Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::move(name);
  reg.message_bytes = sizeof(T);
  if constexpr (std::is_same_v<T, talos::hardware::Packet>) {
    reg.schema = {std::string{D::kName}, D::kHash, {}};
  } else {
    reg.schema = {std::string{D::kName}, D::kHash,
                  std::string{reinterpret_cast<const char*>(D::kBfbs.data()),
                              D::kBfbs.size()}};
  }
  return reg;
}

talos::event::Registration MakeCustomReg(
    std::uint16_t id, std::string name, std::size_t message_bytes,
    talos::schema::Identity schema,
    talos::event::SourceKind kind = talos::event::SourceKind::SENDER);

talos::hardware::Packet EncodeDs(std::uint32_t flags,
                                 float match_time_s = 0.0f);

talos::hardware::Packet EncodeHwState(const talos::hardware::State& s);

// Concise builder around talos::event::log::LogWriter for synthetic `.tlog`
// files in tests.
class LogFixtureBuilder {
 public:
  LogFixtureBuilder(const std::string& path, const std::string& process,
                    const std::vector<talos::event::Registration>& regs,
                    std::int64_t start_ns = testing::kStartNs,
                    std::size_t buf_bytes = 16384, std::size_t max_files = 1,
                    std::uint64_t session_id = 1);

  void SendBytes(std::uint16_t id, std::int64_t time_ns,
                 std::span<const std::byte> bytes,
                 std::optional<std::int64_t> publish_ns = std::nullopt);

  template <typename T>
  void Send(std::uint16_t id, std::int64_t time_ns, const T& msg) {
    SendBytes(id, time_ns, std::as_bytes(std::span{&msg, 1}));
  }

  template <typename T>
  void SendAt(std::uint16_t id, std::int64_t event_ns, std::int64_t publish_ns,
              const T& msg) {
    SendBytes(id, event_ns, std::as_bytes(std::span{&msg, 1}), publish_ns);
  }

  void DispatchBytes(
      std::uint16_t id, std::int64_t event_ns, std::int64_t publish_ns,
      std::span<const std::byte> bytes,
      talos::event::EventKind kind = talos::event::EventKind::MESSAGE);

  template <typename T>
  void Dispatch(std::uint16_t id, std::int64_t event_ns,
                std::int64_t publish_ns, const T& msg) {
    DispatchBytes(id, event_ns, publish_ns, std::as_bytes(std::span{&msg, 1}));
  }

  talos::event::log::LogWriter& raw() { return writer_; }

  void Finish();

 private:
  talos::event::log::LogWriter writer_;
  std::uint64_t seq_{0};
};

void PatchManifest(const std::string& dir, std::string_view insertion);

const Sample* FindSample(const std::vector<Sample>& snap, ChannelRef ref);

bool HasChannel(const nlohmann::json& doc, std::string_view name);

// Reflection schema whose single struct, "t.Loop", holds a field of its own
// type: one a crafted log can carry, never flatc.
std::string SelfContainingSchema();

// Reflection schema for one status struct with three alert bools (offsets
// 0, 1, 2): alert_error_held, alert_error_late, alert_warning_flap.
std::string MultiAlertSchema();

void SendMultiAlert(LogFixtureBuilder& log, std::int64_t offset_ms, bool held,
                    bool late, bool flap);

// Reflection schema for one struct of `count` bool fields, each named
// `<prefix><0..count-1>`.
std::string ManyBoolsSchema(const std::string& struct_name,
                            const std::string& prefix, std::uint16_t count);

void WriteManyBoolTopicsLog(
    const std::string& tlog_path, const std::string& proc,
    const std::string& schema_suffix, const std::string& topic_prefix,
    const std::string& field_prefix, std::size_t topic_count,
    std::uint16_t fields_per_topic, std::uint64_t hash_base);

// Reflection schema with `depth` levels of nested structs: t.D00 -> ... ->
// t.D<depth> (holding one bool field `leaf`).
std::string NestedStructSchema(std::size_t depth);

// Reflection schema for a 1024-byte struct with one double field at offset 0.
std::string WideStructSchema(const std::string& struct_name);

// Reflection schema for `/hw/status` carrying a `protocol_version_id` ushort.
std::string BridgeStatusProtocolSchema();

// Shared test fixture providing a temporary review library pre-populated with
// the fixture session `s1` and an RAII ScopedSession helper.
class ReviewFixture : public ::testing::Test {
 protected:
  class ScopedSession {
   public:
    explicit ScopedSession(std::string id, bool with_fixture = false);
    ~ScopedSession();
    ScopedSession(const ScopedSession&) = delete;
    ScopedSession& operator=(const ScopedSession&) = delete;
    ScopedSession(ScopedSession&& other) noexcept;

    const std::string& id() const { return id_; }
    const std::string& dir() const { return dir_; }
    std::string file(std::string_view rel) const;

   private:
    std::string id_;
    std::string dir_;
  };

  static void SetUpTestSuite();
  static void TearDownTestSuite();
  static std::string Directory();
  static std::string Library();

  static talos::testing::ScopedTempDir* root_;
};

}  // namespace studio::review::test_support
