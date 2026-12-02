// The telemetry stream, C++ side, against a golden file Studio decodes.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/config_validation.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"
#include "telemetry_golden/golden_message_generated.h"

namespace talos::telemetry {
namespace {

using telemetry_golden::Gear;
using telemetry_golden::GoldenStatus;
using telemetry_golden::Wheel;

constexpr std::string_view kTopic = "/golden/status";

// Every value distinct per channel, at each kind's edges: integers of every
// width at a negative or past-2^53 value, a double with all 52 mantissa bits
// set, -0, NaN and both infinities.
GoldenStatus Message(double slip_ratio) {
  return GoldenStatus{true,
                      false,
                      true,
                      -100,
                      -30000,
                      -2000000000,
                      -4611686018427387907,  // -(2^62 + 3)
                      250,
                      65000,
                      4000000000u,
                      18446744073709551557ull,  // the largest prime below 2^64
                      9007199254740993,         // 2^53 + 1
                      12.375f,
                      1.9999999999999998,  // 2 - 2^-52: every mantissa bit set
                      -0.0,
                      std::numeric_limits<double>::quiet_NaN(),
                      std::numeric_limits<double>::infinity(),
                      -std::numeric_limits<double>::infinity(),
                      Gear::HIGH,
                      Wheel{Gear::MID, slip_ratio}};
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream stream{path, std::ios::binary};
  return {std::istreambuf_iterator<char>{stream}, {}};
}

// Guards the telemetry stream Studio decodes against the checked-in golden
// testdata/golden/stream.bin, which //studio:telemetry_golden_test decodes
// with Studio's TelemetryDecoder (the worker's live path) and holds to the
// values below: a page or sample encoding changed on this side changes these
// bytes, and the same change on the browser side fails that test. The
// stream is what the producer and the Studio bridge write, through the
// channel model (FlattenTopic, ReadChannel), the node's dictionary rules
// (AppendValidatedChannel) and the page encoder (frames.h): the dictionary
// pages, a keyframe, then a change-only update that changes
// golden/status/wheel/slip_ratio and makes golden/status/cold_degc absent.
// An intended change regenerates it (talOS/telemetry/README.md, "Pages"):
//   TALOS_UPDATE_GOLDEN=1 bazel run //talOS/telemetry:golden_test
// REQ-CONTRACT-28
TEST(TelemetryGolden, StreamEqualsTheGoldenFile) {
  const schema::Identity identity = schema::Of<GoldenStatus>();
  const std::vector<Channel> fields =
      FlattenTopic(kTopic, identity.name, identity.bfbs);
  // As the node builds its dictionary: pose/valid first, then each topic's
  // channels.
  std::vector<ChannelDef> dictionary;
  AppendValidatedChannel(dictionary, {}, "pose/valid",
                         Talos::Telemetry::ChannelKind_Bool);
  for (const Channel& field : fields) {
    AppendValidatedChannel(dictionary, {}, field.name, field.kind, field.unit,
                           field.labels, field.alert);
  }
  ASSERT_EQ(dictionary.size(), 22u);

  // Each channel's raw sample of `message`, as the node's tick reads it.
  const auto read = [&fields](const GoldenStatus& message) {
    std::vector<std::uint64_t> values{1};  // pose/valid
    const std::span<const std::byte> bytes =
        std::as_bytes(std::span{&message, 1});
    for (const Channel& field : fields) {
      std::uint64_t raw = 0;
      EXPECT_TRUE(ReadChannel(field, bytes, raw)) << field.name;
      values.push_back(raw);
    }
    return values;
  };
  std::vector<std::uint32_t> every(dictionary.size());
  for (std::uint32_t i = 0; i < every.size(); ++i) every[i] = i;

  PageHeader header{
      .stream_id = 0xF00DFACE12345678ull,
      .sequence_id = 700,
      .timestamp_ns = 1767225600123456789ull,
      .dictionary_id = DictionaryId(dictionary),
      .channel_count = static_cast<std::uint32_t>(dictionary.size())};
  const Talos::Telemetry::Pose chassis{1.5,    -2.25,    0.125,
                                       0.0625, -0.03125, 3.0};
  std::string stream;
  const auto append = [&stream](std::span<const std::uint8_t> page) {
    stream.append(reinterpret_cast<const char*>(page.data()), page.size());
  };
  flatbuffers::FlatBufferBuilder builder{1024};
  EncodeDictionaryPages(builder, header, dictionary, append);
  ASSERT_TRUE(EncodeValuePages(builder, header, chassis, true, every,
                               read(Message(-1234.5678)), {},
                               [&append](std::span<const std::uint8_t> page,
                                         const PageSpan&) { append(page); }));

  // The bridge's change-only update: one changed value, one channel absent.
  const std::vector<std::uint64_t> next = read(Message(0.25));
  std::uint32_t slip = 0;
  std::uint32_t cold = 0;
  for (std::uint32_t i = 0; i < dictionary.size(); ++i) {
    if (dictionary[i].name == "golden/status/wheel/slip_ratio") slip = i;
    if (dictionary[i].name == "golden/status/cold_degc") cold = i;
  }
  ASSERT_NE(slip, 0u);
  ASSERT_NE(cold, 0u);
  header.sequence_id = 701;
  header.timestamp_ns += 10'000'000;
  const std::uint32_t changed[] = {slip};
  const std::uint64_t changed_values[] = {next[slip]};
  const std::uint32_t absent[] = {cold};
  ASSERT_TRUE(EncodeValuePages(builder, header, chassis, false, changed,
                               changed_values, absent,
                               [&append](std::span<const std::uint8_t> page,
                                         const PageSpan&) { append(page); }));

  const char* update = std::getenv("TALOS_UPDATE_GOLDEN");
  if (update != nullptr && std::string_view{update} == "1") {
    const char* workspace = std::getenv("BUILD_WORKSPACE_DIRECTORY");
    ASSERT_NE(workspace, nullptr) << "update the golden file with bazel run";
    std::ofstream{std::filesystem::path{workspace} /
                      "talOS/telemetry/testdata/golden/stream.bin",
                  std::ios::binary}
        << stream;
    return;
  }
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  ASSERT_NE(runfiles, nullptr) << error;
  const char* golden = std::getenv("TALOS_GOLDEN_STREAM");
  ASSERT_NE(golden, nullptr) << "TALOS_GOLDEN_STREAM is not set";
  const std::filesystem::path path{runfiles->Rlocation(golden)};
  const std::string expected = ReadFile(path);
  // The first differing byte, not two dumps of binary.
  const auto [ours, theirs] = std::mismatch(stream.begin(), stream.end(),
                                            expected.begin(), expected.end());
  EXPECT_TRUE(ours == stream.end() && theirs == expected.end())
      << path.string() << " (" << expected.size()
      << " B) differs from the encoder's output (" << stream.size()
      << " B) from byte " << (ours - stream.begin())
      << "; regenerate it as this test's comment says";
}

}  // namespace
}  // namespace talos::telemetry
