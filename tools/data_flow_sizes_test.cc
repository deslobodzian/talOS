// Direct compile-time and unit-test checks of talOS wire, frame, cap,
// shared-memory slot, live-registry, dispatch-log, and telemetry-page budgets
// (REQ-DEV-35). Replaces markdown-mirror parsing with direct header
// invariants.

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "bridge/bridge_status_generated.h"
#include "geometry/geometry_generated.h"
#include "gtest/gtest.h"
#include "sim/sim_generated.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/log/format.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/hardware/tuning.h"
#include "talOS/introspection/registry.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/types.h"
#include "talOS/rtms/rtms.h"
#include "talOS/telemetry/wire.h"

namespace {

namespace hw = talos::hardware;
namespace ds = talos::driver_station;
namespace tlog = talos::event::log;
namespace reg = talos::introspect;
namespace tw = talos::telemetry_wire;
using talos::protocol::kFrameHeaderSize;
using talos::protocol::kMaxFrameSize;
using talos::protocol::kMaxPayloadSize;
using talos::protocol::kProtocolVersion;

// Standard 1500-byte Ethernet MTU minus 20-byte IPv4 and 8-byte UDP headers.
constexpr std::size_t kUdpEthernetMtuPayloadBytes = 1472;

// Every user and byte topic slot is at least 8-byte aligned.
constexpr std::size_t kByteTopicAlignment = 8;

template <typename M, std::size_t ExpectedBytes, std::size_t ExpectedSlotBytes>
void ExpectRtmsSlot() {
  static_assert(sizeof(M) == ExpectedBytes);
  static_assert(rtms_slot_alignment(alignof(M)) >= alignof(std::int64_t));
  static_assert(rtms_slot_stride(sizeof(M), alignof(M)) == ExpectedSlotBytes);
  static_assert(ExpectedSlotBytes >= ExpectedBytes + sizeof(std::int64_t));
  static_assert(ExpectedSlotBytes % rtms_slot_alignment(alignof(M)) == 0);
  EXPECT_EQ(sizeof(M), ExpectedBytes);
  EXPECT_EQ(rtms_slot_stride(sizeof(M), alignof(M)), ExpectedSlotBytes);
}

// REQ-DEV-35
TEST(DataFlowSizesTest, UdpFrameAndHardwareWireBudgets) {
  static_assert(kProtocolVersion == 16);
  static_assert(kFrameHeaderSize == 40);
  static_assert(kMaxPayloadSize == 1432);
  static_assert(kMaxFrameSize == kFrameHeaderSize + kMaxPayloadSize);
  static_assert(kMaxFrameSize == 1472);
  static_assert(kMaxFrameSize <= kUdpEthernetMtuPayloadBytes);
  static_assert(hw::kMotorTuningRequestSize == 120);
  static_assert(hw::kMotorTuningAckSize == 121);
  static_assert(hw::kGatewayHealthSize == 60);
  static_assert(kFrameHeaderSize + hw::kGatewayHealthSize == 100);
  static_assert(hw::kGatewayHealthSize < kMaxPayloadSize);

  EXPECT_EQ(kProtocolVersion, std::uint16_t{16});
  EXPECT_EQ(kFrameHeaderSize, std::size_t{40});
  EXPECT_EQ(kMaxPayloadSize, std::size_t{1432});
  EXPECT_EQ(kMaxFrameSize, std::size_t{1472});
  EXPECT_LE(kMaxFrameSize, kUdpEthernetMtuPayloadBytes);
  EXPECT_EQ(hw::kGatewayHealthSize, std::size_t{60});

  // Device caps.
  static_assert(hw::kMaxMotors == 20);
  static_assert(hw::kMaxSensors == 12);
  static_assert(hw::kMaxDigitalInputs == 8);
  static_assert(hw::kMaxDigitalOutputs == 4);
  static_assert(hw::kMaxAnalogInputs == 4);
  static_assert(hw::kMaxEncoders == 4);
  static_assert(hw::kMaxPwmOutputs == 4);
  static_assert(hw::kMaxLeds == 2);
  static_assert(hw::kMaxCanBuses == 4);

  EXPECT_EQ(hw::kMaxMotors, std::size_t{20});
  EXPECT_EQ(hw::kMaxSensors, std::size_t{12});
  EXPECT_EQ(hw::kMaxDigitalInputs, std::size_t{8});
  EXPECT_EQ(hw::kMaxDigitalOutputs, std::size_t{4});
  EXPECT_EQ(hw::kMaxAnalogInputs, std::size_t{4});
  EXPECT_EQ(hw::kMaxEncoders, std::size_t{4});
  EXPECT_EQ(hw::kMaxPwmOutputs, std::size_t{4});
  EXPECT_EQ(hw::kMaxLeds, std::size_t{2});
  EXPECT_EQ(hw::kMaxCanBuses, std::size_t{4});

  // State, frame type 20.
  constexpr std::size_t kStateSuffix =
      hw::kHealthSampleSize + hw::kGatewayCountersSize;
  static_assert(hw::kMaxStateSize == 1427);
  static_assert(kFrameHeaderSize + hw::kMaxStateSize == 1467);
  static_assert(hw::kMaxStateSize < kMaxPayloadSize);
  static_assert(kMaxPayloadSize - hw::kMaxStateSize == 5);
  static_assert(hw::kStateBaseSize - kStateSuffix == 78);
  static_assert(kStateSuffix == 47);
  static_assert(hw::kHealthSampleSize == 31);
  static_assert(hw::kGatewayCountersSize == 16);
  static_assert(hw::kCanBusSampleSize == 19);
  static_assert(hw::kGatewayBuildSize == 10);
  static_assert(hw::kMotorSampleSize == 37);
  static_assert(hw::kSensorSampleSize == 29);
  static_assert(hw::kDigitalInputSampleSize == 3);
  static_assert(hw::kDigitalOutputSampleSize == 3);
  static_assert(hw::kAnalogInputSampleSize == 14);
  static_assert(hw::kEncoderSampleSize == 22);
  static_assert(hw::kPwmSampleSize == 7);
  static_assert(hw::kLedSampleSize == 3);

  EXPECT_EQ(hw::kMaxStateSize, std::size_t{1427});
  EXPECT_EQ(kFrameHeaderSize + hw::kMaxStateSize, std::size_t{1467});
  EXPECT_LT(hw::kMaxStateSize, kMaxPayloadSize);
  EXPECT_EQ(kMaxPayloadSize - hw::kMaxStateSize, std::size_t{5});
  EXPECT_EQ(hw::kStateBaseSize - kStateSuffix, std::size_t{78});
  EXPECT_EQ(kStateSuffix, std::size_t{47});
  EXPECT_EQ(hw::kHealthSampleSize, std::size_t{31});
  EXPECT_EQ(hw::kGatewayCountersSize, std::size_t{16});
  EXPECT_EQ(hw::kCanBusSampleSize, std::size_t{19});
  EXPECT_EQ(hw::kGatewayBuildSize, std::size_t{10});
  EXPECT_EQ(hw::kMotorSampleSize, std::size_t{37});
  EXPECT_EQ(hw::kSensorSampleSize, std::size_t{29});
  EXPECT_EQ(hw::kDigitalInputSampleSize, std::size_t{3});
  EXPECT_EQ(hw::kDigitalOutputSampleSize, std::size_t{3});
  EXPECT_EQ(hw::kAnalogInputSampleSize, std::size_t{14});
  EXPECT_EQ(hw::kEncoderSampleSize, std::size_t{22});
  EXPECT_EQ(hw::kPwmSampleSize, std::size_t{7});
  EXPECT_EQ(hw::kLedSampleSize, std::size_t{3});

  // Command, frame type 21.
  static_assert(hw::kMaxCommandSize == 528);
  static_assert(kFrameHeaderSize + hw::kMaxCommandSize == 568);
  static_assert(hw::kMaxCommandSize < kMaxPayloadSize);
  static_assert(kMaxPayloadSize - hw::kMaxCommandSize == 904);
  static_assert(hw::kCommandBaseSize == 40);
  static_assert(hw::kMotorRequestSize == 20);
  static_assert(hw::kDigitalOutputRequestSize == 3);
  static_assert(hw::kPwmRequestSize == 11);
  static_assert(hw::kLedRequestSize == 16);

  EXPECT_EQ(hw::kMaxCommandSize, std::size_t{528});
  EXPECT_EQ(kFrameHeaderSize + hw::kMaxCommandSize, std::size_t{568});
  EXPECT_LT(hw::kMaxCommandSize, kMaxPayloadSize);
  EXPECT_EQ(kMaxPayloadSize - hw::kMaxCommandSize, std::size_t{904});
  EXPECT_EQ(hw::kCommandBaseSize, std::size_t{40});
  EXPECT_EQ(hw::kMotorRequestSize, std::size_t{20});
  EXPECT_EQ(hw::kDigitalOutputRequestSize, std::size_t{3});
  EXPECT_EQ(hw::kPwmRequestSize, std::size_t{11});
  EXPECT_EQ(hw::kLedRequestSize, std::size_t{16});
}

// REQ-DEV-35
TEST(DataFlowSizesTest, ConfigAndDriverStationWireBudgets) {
  // Config chunk (22) and ConfigAck (23).
  static_assert(sizeof(hw::ConfigChunkHeader) == 24);
  static_assert(hw::kMaxConfigChunkData == 1408);
  static_assert(sizeof(hw::ConfigChunkHeader) + hw::kMaxConfigChunkData ==
                kMaxPayloadSize);
  static_assert(hw::kMaxSerializedConfigSize == 13411);
  static_assert(hw::kMaxConfigChunkCount == 13411);
  static_assert(hw::kMaxConfigChunkCount <=
                std::numeric_limits<std::uint16_t>::max());
  static_assert(sizeof(hw::ConfigAckPayload) == 73);
  static_assert(kFrameHeaderSize + sizeof(hw::ConfigAckPayload) == 113);
  static_assert(sizeof(hw::ConfigAckPayload) < kMaxPayloadSize);
  static_assert(kMaxPayloadSize - sizeof(hw::ConfigAckPayload) == 1359);

  EXPECT_EQ(sizeof(hw::ConfigChunkHeader), std::size_t{24});
  EXPECT_EQ(hw::kMaxConfigChunkData, std::size_t{1408});
  EXPECT_EQ(hw::kMaxSerializedConfigSize, std::size_t{13411});
  EXPECT_EQ(hw::kMaxConfigChunkCount, std::size_t{13411});
  EXPECT_EQ(sizeof(hw::ConfigAckPayload), std::size_t{73});
  EXPECT_EQ(kFrameHeaderSize + sizeof(hw::ConfigAckPayload), std::size_t{113});
  EXPECT_LT(sizeof(hw::ConfigAckPayload), kMaxPayloadSize);
  EXPECT_EQ(kMaxPayloadSize - sizeof(hw::ConfigAckPayload), std::size_t{1359});

  // DriverStation, frame type 24.
  static_assert(ds::kMaxEncodedSize == 678);
  static_assert(kFrameHeaderSize + ds::kMaxEncodedSize == 718);
  static_assert(ds::kMaxEncodedSize < kMaxPayloadSize);
  static_assert(kMaxPayloadSize - ds::kMaxEncodedSize == 754);
  static_assert(ds::kFixedEncodedSize == 40);
  static_assert(ds::kMaxJoystickEncodedSize == 96);
  static_assert(ds::kMaxGameMessageLength - 1 == 31);
  static_assert(ds::kMaxEventNameLength - 1 == 31);
  static_assert(ds::kMaxAxes == 12);
  static_assert(ds::kMaxPovs == 4);
  static_assert(ds::kMaxNameLength - 1 == 31);
  static_assert(ds::kMaxJoysticks == 6);

  EXPECT_EQ(ds::kMaxEncodedSize, std::size_t{678});
  EXPECT_EQ(kFrameHeaderSize + ds::kMaxEncodedSize, std::size_t{718});
  EXPECT_LT(ds::kMaxEncodedSize, kMaxPayloadSize);
  EXPECT_EQ(kMaxPayloadSize - ds::kMaxEncodedSize, std::size_t{754});
  EXPECT_EQ(ds::kFixedEncodedSize, std::size_t{40});
  EXPECT_EQ(ds::kMaxJoystickEncodedSize, std::size_t{96});
  EXPECT_EQ(ds::kMaxGameMessageLength - 1, std::size_t{31});
  EXPECT_EQ(ds::kMaxAxes, std::size_t{12});
  EXPECT_EQ(ds::kMaxPovs, std::size_t{4});
  EXPECT_EQ(ds::kMaxNameLength - 1, std::size_t{31});

  std::array<std::uint8_t, ds::kMaxEncodedSize> buffer{};
  const std::size_t empty_bytes =
      ds::Encode(ds::DriverStationData{}, std::span<std::uint8_t>{buffer});
  EXPECT_EQ(empty_bytes, std::size_t{46});
  EXPECT_LT(empty_bytes, ds::kMaxEncodedSize);
}

// REQ-DEV-35
TEST(DataFlowSizesTest, SharedMemorySlotsAndRegistryLayout) {
  static_assert(kRtmsVersion == 10);
  static_assert(sizeof(RTMSHeader) == 4608);
  static_assert(MAX_READERS == 32);
  static_assert(MAX_READERS <= 64);
  static_assert(sizeof(Reader) == 128);
  static_assert(sizeof(Writer) == 128);
  static_assert(sizeof(Waiters) == 128);
  static_assert(offsetof(RTMSHeader, writer) == 256);
  static_assert(offsetof(RTMSHeader, waiters) == 384);
  static_assert(offsetof(RTMSHeader, readers) == 512);

  EXPECT_EQ(kRtmsVersion, std::uint64_t{10});
  EXPECT_EQ(sizeof(RTMSHeader), std::size_t{4608});
  EXPECT_EQ(MAX_READERS, std::size_t{32});
  EXPECT_EQ(sizeof(Reader), std::size_t{128});
  EXPECT_EQ(sizeof(Writer), std::size_t{128});
  EXPECT_EQ(sizeof(Waiters), std::size_t{128});

  ExpectRtmsSlot<hw::Packet, 1436, 1448>();
  static_assert(hw::kMaxStateSize <= sizeof(hw::Packet::data));
  static_assert(hw::kMaxCommandSize <= sizeof(hw::Packet::data));
  static_assert(ds::kMaxEncodedSize <= sizeof(hw::Packet::data));

  ExpectRtmsSlot<bridge::BridgeStatus, 344, 352>();
  static_assert(sizeof(bridge::CanBusStatus) == 20);
  EXPECT_EQ(sizeof(bridge::CanBusStatus), std::size_t{20});

  ExpectRtmsSlot<geometry::PoseObservation, 64, 72>();
  ExpectRtmsSlot<geometry::PoseEstimate, 72, 80>();
  ExpectRtmsSlot<geometry::OdometrySample, 56, 64>();
  ExpectRtmsSlot<sim::MatchState, 40, 48>();
  ExpectRtmsSlot<sim::GamePieces, 14232, 14240>();
  ExpectRtmsSlot<sim::ChassisPose, 104, 112>();
  ExpectRtmsSlot<sim::VisionVisibility, 112, 120>();
  ExpectRtmsSlot<sim::WheelContacts, 144, 152>();

  constexpr std::size_t kPiecesRingBytes =
      rtms_slot_stride(sizeof(sim::GamePieces), alignof(sim::GamePieces)) *
      hw::sim::kPiecesSlots;
  static_assert(hw::sim::kPiecesSlots == 8);
  static_assert(kPiecesRingBytes == 113920);
  EXPECT_TRUE(is_pow_2(hw::sim::kPiecesSlots));
  EXPECT_EQ(hw::sim::kPiecesSlots, std::size_t{8});
  EXPECT_EQ(kPiecesRingBytes, std::size_t{113920});

  constexpr std::size_t kTelemetrySlot =
      rtms_slot_stride(tw::slot_bytes, kByteTopicAlignment);
  constexpr std::size_t kTelemetryRingBytes = kTelemetrySlot * tw::slot_count;
  static_assert(kTelemetrySlot == 16392);
  static_assert(tw::slot_count == 64);
  static_assert(kTelemetryRingBytes == 1049088);
  EXPECT_TRUE(is_pow_2(tw::slot_count));
  EXPECT_EQ(kTelemetrySlot, std::size_t{16392});
  EXPECT_EQ(tw::slot_count, std::size_t{64});
  EXPECT_EQ(kTelemetryRingBytes, std::size_t{1049088});

  // Live node registry.
  static_assert(offsetof(reg::RegistryHeader, nodes) == 64);
  static_assert(reg::kMaxNodes == 32);
  static_assert(sizeof(reg::NodeRecord) == 12672);
  static_assert(alignof(reg::NodeRecord) == 64);
  static_assert(sizeof(reg::NodeRecord) % alignof(reg::NodeRecord) == 0);
  static_assert(sizeof(reg::RegistryHeader) == 405568);
  static_assert(sizeof(reg::RegistryHeader) ==
                offsetof(reg::RegistryHeader, nodes) +
                    reg::kMaxNodes * sizeof(reg::NodeRecord));
  static_assert(reg::kMaxSourcesPerNode == 64);
  static_assert(sizeof(reg::SourceRecord) == 160);
  static_assert(reg::kMaxSelectionsPerNode == 4);
  static_assert(sizeof(reg::SelectionRecord) == 524);

  EXPECT_EQ(offsetof(reg::RegistryHeader, nodes), std::size_t{64});
  EXPECT_EQ(reg::kMaxNodes, std::size_t{32});
  EXPECT_EQ(sizeof(reg::NodeRecord), std::size_t{12672});
  EXPECT_EQ(alignof(reg::NodeRecord), std::size_t{64});
  EXPECT_EQ(sizeof(reg::RegistryHeader), std::size_t{405568});
  EXPECT_EQ(reg::kMaxSourcesPerNode, std::size_t{64});
  EXPECT_EQ(sizeof(reg::SourceRecord), std::size_t{160});
  EXPECT_EQ(reg::kMaxSelectionsPerNode, std::size_t{4});
  EXPECT_EQ(sizeof(reg::SelectionRecord), std::size_t{524});
}

// REQ-DEV-35
TEST(DataFlowSizesTest, DispatchLogAndTelemetryBudgets) {
  // Dispatch logs.
  static_assert(tlog::FORMAT_VERSION == 9);
  static_assert(tlog::UNCOMPRESSED_FORMAT_VERSION == 8);
  static_assert(tlog::OLDEST_READABLE_VERSION == 7);
  static_assert(tlog::OLDEST_READABLE_VERSION <= tlog::FORMAT_VERSION);
  static_assert(sizeof(tlog::FileHeader) == 120);
  static_assert(sizeof(tlog::ManifestEntry) == 112);
  static_assert(sizeof(tlog::RecordHeader) == 64);
  static_assert(sizeof(tlog::GapRecord) == 64);
  static_assert(sizeof(tlog::BlockHeader) == 32);
  static_assert(tlog::GAP_RECORD_BYTES ==
                sizeof(tlog::RecordHeader) + sizeof(tlog::GapRecord));
  static_assert(tlog::GAP_RECORD_BYTES == 128);
  static_assert(tlog::GAP_BLOCK_BYTES ==
                sizeof(tlog::BlockHeader) + tlog::GAP_RECORD_BYTES);
  static_assert(tlog::GAP_BLOCK_BYTES == 160);

  EXPECT_EQ(tlog::FORMAT_VERSION, std::uint32_t{9});
  EXPECT_EQ(tlog::OLDEST_READABLE_VERSION, std::uint32_t{7});
  EXPECT_EQ(sizeof(tlog::FileHeader), std::size_t{120});
  EXPECT_EQ(sizeof(tlog::ManifestEntry), std::size_t{112});
  EXPECT_EQ(sizeof(tlog::RecordHeader), std::size_t{64});
  EXPECT_EQ(sizeof(tlog::GapRecord), std::size_t{64});
  EXPECT_EQ(sizeof(tlog::BlockHeader), std::size_t{32});
  EXPECT_EQ(tlog::GAP_RECORD_BYTES, std::size_t{128});
  EXPECT_EQ(tlog::GAP_BLOCK_BYTES, std::size_t{160});

  // Telemetry pages and Studio bridge egress burst.
  constexpr std::size_t kKeyframePages =
      (tw::kMaxChannels + tw::kMinSamplesPerPage - 1) / tw::kMinSamplesPerPage;
  static_assert(tw::kMaxValueFrameBytes == 1200);
  static_assert(tw::kMaxValueFrameBytes <= kUdpEthernetMtuPayloadBytes);
  static_assert(tw::kSampleBytes == 12);
  static_assert(tw::kMaxDictionaryPageBytes == 16384);
  static_assert(tw::kMaxDictionaryPageBytes <= tw::slot_bytes);
  static_assert(tw::kMaxValueFrameBytes <= tw::slot_bytes);
  static_assert(tw::kMaxChannels == 2048);
  static_assert(kKeyframePages == 25);
  static_assert(tw::kMaxUpdateBytes == 30250);
  static_assert(tw::kClientBurstBytes == 64000);
  static_assert(tw::kMaxUpdateBytes <= tw::kClientBurstBytes);
  static_assert(tw::kMaxDictionaryStringBytes == 256);
  static_assert(tw::kMaxEnumLabels == 1024);
  static_assert(tw::kDriveSummaryMaxBytes == 4096);

  EXPECT_EQ(tw::kMaxValueFrameBytes, std::size_t{1200});
  EXPECT_EQ(tw::kSampleBytes, std::size_t{12});
  EXPECT_EQ(tw::kMaxDictionaryPageBytes, std::size_t{16384});
  EXPECT_EQ(tw::kMaxChannels, std::size_t{2048});
  EXPECT_EQ(kKeyframePages, std::size_t{25});
  EXPECT_EQ(tw::kMaxUpdateBytes, std::size_t{30250});
  EXPECT_EQ(tw::kClientBurstBytes, std::size_t{64000});
  EXPECT_LE(tw::kMaxUpdateBytes, tw::kClientBurstBytes);
  EXPECT_EQ(tw::kMaxDictionaryStringBytes, std::size_t{256});
  EXPECT_EQ(tw::kMaxEnumLabels, std::size_t{1024});
  EXPECT_EQ(tw::kDriveSummaryMaxBytes, std::size_t{4096});
}

}  // namespace
