#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

constexpr const char* kRobotToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.observer]
)";

struct Observer {
  explicit Observer(Node& node) : ds{node} {}
  DriverStation ds;
};

// Default-constructed (unbound) DriverStation returns safe empty/zero defaults
// without throwing.
TEST(DriverStationFms, UnboundHandleReturnsZeroDefaults) {
  const DriverStation unbound;
  EXPECT_EQ(unbound.game_specific_message(), "");
  EXPECT_EQ(unbound.match_number(), 0u);
  EXPECT_EQ(unbound.match_type(), ds::MatchType::kNone);
  EXPECT_EQ(unbound.event_name(), "");
  EXPECT_EQ(unbound.replay_number(), 0u);
  EXPECT_FLOAT_EQ(unbound.match_time_s(), 0.0f);
}

// REQ-CONTRACT-44: FMS convenience getters read bounded strings, match
// metadata, and sanitize unknown MatchType bytes to kNone.
TEST(DriverStationFms, ReadsFmsMetadataAndSanitizesUnknownMatchType) {
  Sim sim = Sim::FromToml(kRobotToml);
  auto& obs = sim.add<Observer>("observer");
  SimHardware hw{sim};

  // Before any packet arrives.
  sim.step(20ms);
  EXPECT_EQ(obs.ds.game_specific_message(), "");
  EXPECT_EQ(obs.ds.match_number(), 0u);
  EXPECT_EQ(obs.ds.match_type(), ds::MatchType::kNone);
  EXPECT_EQ(obs.ds.event_name(), "");
  EXPECT_EQ(obs.ds.replay_number(), 0u);
  EXPECT_FLOAT_EQ(obs.ds.match_time_s(), 0.0f);

  // Valid FMS packet.
  ds::DriverStationData pkt{};
  pkt.fms.flags =
      ds::kDsAttached | ds::kFmsAttached | ds::kEnabled | ds::kAutonomous;
  pkt.fms.alliance = ds::Alliance::kBlue;
  pkt.fms.station = 1;
  pkt.fms.match_type = ds::MatchType::kQualification;
  pkt.fms.match_number = 42;
  pkt.fms.replay_number = 2;
  pkt.fms.match_time_s = 14.5f;
  std::strncpy(pkt.fms.game_specific_message, "LRL",
               sizeof pkt.fms.game_specific_message - 1);
  std::strncpy(pkt.fms.event_name, "2026week1", sizeof pkt.fms.event_name - 1);
  hw.set_driver_station(pkt);
  sim.step(20ms);

  EXPECT_EQ(obs.ds.game_specific_message(), "LRL");
  EXPECT_EQ(obs.ds.match_number(), 42u);
  EXPECT_EQ(obs.ds.match_type(), ds::MatchType::kQualification);
  EXPECT_EQ(obs.ds.event_name(), "2026week1");
  EXPECT_EQ(obs.ds.replay_number(), 2u);
  EXPECT_FLOAT_EQ(obs.ds.match_time_s(), 14.5f);

  // Full-capacity strings (kMaxGameMessageLength - 1 = 31 bytes) without
  // overflow, plus out-of-range MatchType byte sanitized to kNone.
  const std::string max_msg(ds::kMaxGameMessageLength - 1, 'G');
  const std::string max_evt(ds::kMaxEventNameLength - 1, 'E');
  std::memcpy(pkt.fms.game_specific_message, max_msg.data(), max_msg.size());
  pkt.fms.game_specific_message[ds::kMaxGameMessageLength - 1] = '\0';
  std::memcpy(pkt.fms.event_name, max_evt.data(), max_evt.size());
  pkt.fms.event_name[ds::kMaxEventNameLength - 1] = '\0';
  pkt.fms.match_type = static_cast<ds::MatchType>(99);
  hw.set_driver_station(pkt);
  sim.step(20ms);

  EXPECT_EQ(obs.ds.game_specific_message(), max_msg);
  EXPECT_EQ(obs.ds.event_name(), max_evt);
  EXPECT_EQ(obs.ds.match_type(), ds::MatchType::kNone);
}

}  // namespace
}  // namespace talos
