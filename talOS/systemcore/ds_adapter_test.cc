#include "talOS/systemcore/ds_adapter.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <set>

#include "talOS/driver_station/driver_station.h"

namespace talos::systemcore {
namespace {

// REQ-CONTRACT-03
TEST(DsAdapterTest, PovBitmaskToDegreesCoversAllDirectionsAndFailsClosed) {
  EXPECT_EQ(PovBitmaskToDegrees(0), kPovCenteredDeg);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitUp), 0);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitUp | kPovBitRight), 45);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitRight), 90);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitDown | kPovBitRight), 135);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitDown), 180);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitDown | kPovBitLeft), 225);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitLeft), 270);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitUp | kPovBitLeft), 315);

  // Contradictory opposite bits and unknown upper bits fail closed to centered.
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitUp | kPovBitDown), kPovCenteredDeg);
  EXPECT_EQ(PovBitmaskToDegrees(kPovBitLeft | kPovBitRight), kPovCenteredDeg);
  EXPECT_EQ(PovBitmaskToDegrees(0x10u), kPovCenteredDeg);
  EXPECT_EQ(PovBitmaskToDegrees(0xFFu), kPovCenteredDeg);
}

// REQ-CONTRACT-03
TEST(DsAdapterTest, DefaultOpModesProduceDistinctNonZeroIdsWithModeBits) {
  const auto modes = DefaultOpModes();
  ASSERT_EQ(modes.size(), 3u);
  std::set<int64_t> ids;
  for (const auto& spec : modes) {
    const int64_t id = MakeOpModeId(spec.mode, spec.name);
    const uint64_t hash = static_cast<uint64_t>(id) & kOpModeHashMask;
    const uint64_t encoded_mode =
        static_cast<uint64_t>(id) >> kOpModeModeShiftBits;
    EXPECT_NE(hash, 0u) << spec.name;
    EXPECT_EQ(encoded_mode, static_cast<uint64_t>(spec.mode)) << spec.name;
    EXPECT_TRUE(ids.insert(id).second)
        << "duplicate OpMode id for " << spec.name;
  }
}

// REQ-DEV-34
TEST(DsAdapterTest, ResolveSystemCoreCanBusMapsRioAndEmptyToDefaultCanS2) {
  EXPECT_EQ(ResolveSystemCoreCanBusName(""), "can_s2");
  EXPECT_EQ(ResolveSystemCoreCanBusName("can_s2"), "can_s2");
  EXPECT_EQ(ResolveSystemCoreCanBusName("can_s0"), "can_s0");
  EXPECT_EQ(ResolveSystemCoreCanBusName("can_s4"), "can_s4");
  EXPECT_EQ(ResolveSystemCoreCanBusName("DriveTrain"), "DriveTrain");
}

// REQ-SAFE-10
TEST(DsAdapterTest,
     ConvertDriverStationMapsModesJoysticksAndStampsGenerations) {
  driver_station::ModeTracker tracker;

  RawDsSnapshot raw{};
  raw.ds_attached = true;
  raw.fms_attached = true;
  raw.enabled = true;
  raw.robot_mode = RobotMode2027::kTeleoperated;
  raw.alliance_station_id = 5;  // Blue 2
  raw.match_type = 2;           // Qualification
  raw.match_number = 17;
  raw.replay_number = 1;
  raw.match_time_s = 123.5f;
  raw.game_data = "R";
  raw.event_name = "2027test";

  raw.joysticks[0].connected = true;
  raw.joysticks[0].name = "Xbox Controller";
  raw.joysticks[0].available_axes_mask = 0b1111u;
  raw.joysticks[0].axes[0] = 0.5f;
  raw.joysticks[0].axes[1] = -2.5f;  // clamped to -1.0
  raw.joysticks[0].axes[2] = std::numeric_limits<float>::quiet_NaN();
  raw.joysticks[0].axes[3] = std::numeric_limits<float>::infinity();
  raw.joysticks[0].available_buttons_mask = 0x0Fu;
  raw.joysticks[0].buttons = 0xFFu;  // masked by available_buttons_mask
  raw.joysticks[0].available_povs_mask = 0b01u;
  raw.joysticks[0].pov_bitmasks[0] = kPovBitUp | kPovBitRight;

  const auto ds1 = ConvertDriverStation(raw, /*boot_id=*/42, 100'000, tracker);
  EXPECT_EQ(ds1.boot_id, 42u);
  EXPECT_EQ(ds1.sample_time_us, 100'000u);
  EXPECT_EQ(ds1.mode_since_us, 100'000u);
  EXPECT_EQ(ds1.fms.flags,
            driver_station::kDsAttached | driver_station::kFmsAttached |
                driver_station::kEnabled | driver_station::kTeleop);
  EXPECT_EQ(ds1.fms.alliance, driver_station::Alliance::kBlue);
  EXPECT_EQ(ds1.fms.station, 2u);
  EXPECT_EQ(ds1.fms.match_type, driver_station::MatchType::kQualification);
  EXPECT_EQ(ds1.fms.match_number, 17u);
  EXPECT_EQ(ds1.fms.replay_number, 1u);
  EXPECT_FLOAT_EQ(ds1.fms.match_time_s, 123.5f);
  EXPECT_STREQ(ds1.fms.game_specific_message, "R");
  EXPECT_STREQ(ds1.fms.event_name, "2027test");

  ASSERT_TRUE(ds1.joysticks[0].connected);
  EXPECT_EQ(ds1.joysticks[0].axis_count, 4u);
  EXPECT_FLOAT_EQ(ds1.joysticks[0].axes[0], 0.5f);
  EXPECT_FLOAT_EQ(ds1.joysticks[0].axes[1], -1.0f);
  EXPECT_FLOAT_EQ(ds1.joysticks[0].axes[2], 0.0f);
  EXPECT_FLOAT_EQ(ds1.joysticks[0].axes[3], 0.0f);
  EXPECT_EQ(ds1.joysticks[0].button_count, 4u);
  EXPECT_EQ(ds1.joysticks[0].buttons, 0x0Fu);
  EXPECT_EQ(ds1.joysticks[0].pov_count, 1u);
  EXPECT_EQ(ds1.joysticks[0].povs[0], 45);
  EXPECT_EQ(ds1.joysticks[0].povs[1], kPovCenteredDeg);
  EXPECT_STREQ(ds1.joysticks[0].name, "Xbox Controller");
  EXPECT_FALSE(ds1.joysticks[1].connected);
  EXPECT_EQ(ds1.joysticks[1].povs[0], kPovCenteredDeg);

  // Switching to Utility maps to kTest and advances mode_since_us.
  raw.robot_mode = RobotMode2027::kUtility;
  const auto ds2 = ConvertDriverStation(raw, 42, 120'000, tracker);
  EXPECT_NE(ds2.fms.flags & driver_station::kTest, 0u);
  EXPECT_EQ(ds2.mode_since_us, 120'000u);

  // Detached DS clears mode bits (ShownFlags).
  raw.ds_attached = false;
  const auto ds3 = ConvertDriverStation(raw, 42, 140'000, tracker);
  EXPECT_EQ(ds3.fms.flags & (driver_station::kAutonomous |
                             driver_station::kTeleop | driver_station::kTest),
            0u);
}

// REQ-CONTRACT-45
TEST(DsAdapterTest, ConvertDriverStationMapsEveryAllianceStationId) {
  driver_station::ModeTracker tracker;
  struct Case {
    uint8_t hal_id;
    driver_station::Alliance alliance;
    uint8_t station;
  };
  const Case cases[] = {
      {0, driver_station::Alliance::kUnknown, 0},
      {1, driver_station::Alliance::kRed, 1},
      {2, driver_station::Alliance::kRed, 2},
      {3, driver_station::Alliance::kRed, 3},
      {4, driver_station::Alliance::kBlue, 1},
      {5, driver_station::Alliance::kBlue, 2},
      {6, driver_station::Alliance::kBlue, 3},
      {7, driver_station::Alliance::kUnknown, 0},
  };
  for (const auto& c : cases) {
    RawDsSnapshot raw{};
    raw.alliance_station_id = c.hal_id;
    const auto ds = ConvertDriverStation(raw, /*boot_id=*/1, 1000, tracker);
    EXPECT_EQ(ds.fms.alliance, c.alliance) << "hal_id=" << int{c.hal_id};
    EXPECT_EQ(ds.fms.station, c.station) << "hal_id=" << int{c.hal_id};
  }
}

}  // namespace
}  // namespace talos::systemcore
