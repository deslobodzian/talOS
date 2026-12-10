#include "frc/driver/teleop_drive.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace driver {
namespace {

// Minimal robot-node composition around TeleopDrive for unit tests.
class Driver {
 public:
  explicit Driver(talos::Node& node)
      : drive_{node},
        rezero_button_id_{
            ValidateJoystickButtonParam(node, "rezero_button_id", 1)},
        chassis_{node, "drivetrain", "teleop", drive_.arming()},
        ds_{node, [this] { OnDriver(); }} {}

  void update() { drive_.OnTick(ds_.connected()).Apply(chassis_); }

 private:
  void OnDriver() {
    const talos::Joystick stick = ds_.joystick(0);
    drive_
        .Step({
            .ds_enabled = ds_.enabled(),
            .ds_teleop = ds_.teleop(),
            .stick_connected = stick.connected(),
            .stick = {-stick.axis(1), -stick.axis(0), -stick.axis(2)},
            .rezero_pressed =
                rezero_button_id_ > 0 && stick.button(rezero_button_id_),
        })
        .Apply(chassis_);
  }

  TeleopDrive drive_;
  int rezero_button_id_;
  talos::TargetLane<drivetrain::ChassisTarget> chassis_;
  talos::DriverStation ds_;
};

using namespace std::chrono_literals;
using talos::testing::LatestTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kMaxLinear = 4.0;  // the compiled defaults
constexpr double kMaxAngular = 6.0;
constexpr double kQuarterTurnRad = std::numbers::pi / 2;

ds::JoystickData Stick(float axis0, float axis1, float axis2,
                       std::uint32_t buttons = 0, bool connected = true) {
  ds::JoystickData stick{};
  stick.connected = connected;
  stick.axis_count = 4;
  stick.button_count = 12;
  stick.pov_count = 1;
  stick.buttons = buttons;
  stick.axes[0] = axis0;
  stick.axes[1] = axis1;
  stick.axes[2] = axis2;
  return stick;
}

// The packet the bridge forwards on /hw/state/driver_station.
ds::DriverStationData DsState(std::uint32_t flags,
                              const ds::JoystickData& stick) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  data.joysticks[0] = stick;
  return data;
}

constexpr std::uint32_t kTeleopEnabled =
    ds::kEnabled | ds::kTeleop | ds::kDsAttached;

// One driver node whose [subsystems.driver] table holds `keys` and nothing
// else, so every other setting is the compiled default.
class Harness {
 public:
  explicit Harness(std::string_view keys = "", bool prime = true,
                   int period_us = 20000)
      : sim_{Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
)"} + "period_us = " + std::to_string(period_us) +
                           "\n" + std::string{keys})} {
    if (prime) Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  }

  // SimHardware forwards this packet every robot period from now on.
  void Push(const ds::DriverStationData& state) {
    hw_->set_driver_station(state);
    sim_.step(10ms);
  }
  // The bridge goes silent: no more Driver Station packets.
  void Silence() { hw_.reset(); }
  void Reconnect() { hw_ = std::make_unique<SimHardware>(sim_); }
  // The next `count` gateway ticks reach nobody (5 ms each).
  void LoseStates(int count) { hw_->lose_states(count); }
  void Reboot() { hw_->reboot(); }
  // `omega_radps` is the rotation the drivetrain's modules measure.
  void PublishHeading(double yaw_rad, bool yaw_valid = true,
                      double omega_radps = 0) {
    PublishState(yaw_rad, yaw_valid, omega_radps);
    sim_.step(10ms);
  }
  // The same state, published now, without stepping.
  void PublishState(double yaw_rad, bool yaw_valid, double omega_radps = 0) {
    const drivetrain::DrivetrainState state{
        0, true, true, yaw_valid, 0, 0, omega_radps, yaw_rad, {}, {}, {}, {}};
    sim_.publish(drivetrain::topics::kState, state);
  }
  void Advance(talos::Duration d) { sim_.step(d); }
  // Envelopes written on /drivetrain/target/teleop so far.
  std::uint64_t chassis_count() const {
    return talos::detail::SimAccess::message_count(
        sim_, "/drivetrain/target/teleop",
        sizeof(talos::TargetEnvelope<drivetrain::ChassisTarget>));
  }
  // The newest envelope on drivetrain teleop lane (nullopt: never written).
  std::optional<talos::TargetEnvelope<drivetrain::ChassisTarget>> chassis_lane()
      const {
    return LatestTarget<drivetrain::ChassisTarget>(sim_, "drivetrain",
                                                   "teleop");
  }
  // The message of an active lane; fails the test when it is released.
  drivetrain::ChassisTarget chassis() const { return Active(chassis_lane()); }
  bool chassis_active() const { return IsActive(chassis_lane()); }

 private:
  template <class M>
  static bool IsActive(const std::optional<talos::TargetEnvelope<M>>& e) {
    EXPECT_TRUE(e.has_value());
    return e.has_value() && e->active != 0;
  }
  template <class M>
  static M Active(const std::optional<talos::TargetEnvelope<M>>& e) {
    EXPECT_TRUE(IsActive(e));
    return e.has_value() ? e->message : M{};
  }

  Sim sim_;
  Driver& node_ = sim_.add<Driver>("driver");
  std::unique_ptr<SimHardware> hw_ = std::make_unique<SimHardware>(sim_);
};

// The narrowest deadband construction accepts
// (talos::config::kTeleopMinDeadbandFrac), named so the expected outputs
// below follow its scaling: zero up to it, then (|x| - d) / (1 - d) of full
// scale, so a full stick is still full scale.
constexpr double kDeadband = 0.05;
constexpr const char* kRobotRelative =
    "deadband_frac = 0.05\nfield_oriented = false\n";
constexpr const char* kFieldOriented =
    "deadband_frac = 0.05\nfield_oriented = true\n";
// The rotation a half-deflected rotation axis asks for.
constexpr double kHalfStickOmega =
    (0.5 - kDeadband) / (1.0 - kDeadband) * kMaxAngular;

// Node test matrix (docs/TESTING.md §7), producer: cases 1, 2, 6, 11 and 12
// below under the names //tools:check_node_matrix looks for.
TEST(Driver, SendsAtALiveInput) {
  Harness harness{kRobotRelative};
  // Forward is negative axis 1, left is negative axis 0, CCW is negative 2.
  harness.Push(DsState(kTeleopEnabled, Stick(-0.5f, -0.75f, -0.25f, 1)));
  const auto target = harness.chassis();
  // The deadband scales the translation's magnitude, keeping its direction.
  const double magnitude = std::hypot(0.75, 0.5);
  const double linear =
      (magnitude - kDeadband) / (1.0 - kDeadband) * kMaxLinear / magnitude;
  EXPECT_NEAR(target.vx_mps(), 0.75 * linear, 1e-9);
  EXPECT_NEAR(target.vy_mps(), 0.5 * linear, 1e-9);
  EXPECT_NEAR(target.omega_radps(),
              (0.25 - kDeadband) / (1.0 - kDeadband) * kMaxAngular, 1e-9);
}

TEST(Driver, DeadbandIsZeroInsideAndContinuousAtTheThreshold) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -0.04f, 0)));
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.0, 1e-12);
  // Just outside: the output ramps from zero rather than stepping to full.
  harness.Push(DsState(kTeleopEnabled, Stick(0, -0.10f, 0)));
  EXPECT_NEAR(harness.chassis().vx_mps(), (0.10 - 0.05) / 0.95 * kMaxLinear,
              1e-6);
}

TEST(Driver, CircularDeadbandCapsDiagonalAndPreservesDirection) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(-1, -1, 0)));
  EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinear / std::sqrt(2), 1e-9);
  EXPECT_NEAR(harness.chassis().vy_mps(), kMaxLinear / std::sqrt(2), 1e-9);
  // Each axis inside the deadband, their magnitude outside it.
  harness.Push(DsState(kTeleopEnabled, Stick(-0.04f, -0.04f, 0)));
  EXPECT_GT(harness.chassis().vx_mps(), 0);
  EXPECT_NEAR(harness.chassis().vx_mps(), harness.chassis().vy_mps(), 1e-9);
}

TEST(Driver, BootForwardIsAwayFromEitherAllianceDriver) {
  for (const auto alliance : {ds::Alliance::kBlue, ds::Alliance::kRed}) {
    Harness harness{kFieldOriented};
    harness.PublishHeading(0);  // boot facing away from this driver
    auto packet = DsState(kTeleopEnabled, Stick(0, -1, -0.5f));
    packet.fms.alliance = alliance;
    harness.Push(packet);
    EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinear, 1e-9);
    EXPECT_NEAR(harness.chassis().vy_mps(), 0, 1e-9);
    EXPECT_NEAR(harness.chassis().omega_radps(), kHalfStickOmega, 1e-9);
  }
}

TEST(Driver, RezeroForwardKeepsLatchedDirectionOnBothAlliances) {
  for (const auto alliance : {ds::Alliance::kBlue, ds::Alliance::kRed}) {
    for (const double yaw : {-2.3, 0.7, std::numbers::pi}) {
      Harness harness{kFieldOriented};
      harness.PublishHeading(yaw);
      auto packet = DsState(kTeleopEnabled, Stick(0, -1, 0, 1));
      packet.fms.alliance = alliance;
      harness.Push(packet);
      EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinear, 1e-9);
      EXPECT_NEAR(harness.chassis().vy_mps(), 0, 1e-9);
      harness.PublishHeading(yaw + kQuarterTurnRad);
      packet.joysticks[0] = Stick(0, -1, 0);
      harness.Push(packet);
      EXPECT_NEAR(harness.chassis().vx_mps(), 0, 1e-9);
      EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
    }
  }
}

TEST(Driver, RezeroLatchesOnlyOnRisingEdge) {
  Harness harness{kFieldOriented};
  harness.PublishHeading(kQuarterTurnRad);
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0, 1)));
  EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinear, 1e-9);
  harness.PublishHeading(std::numbers::pi);
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0, 1)));
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0, 1)));
  EXPECT_NEAR(harness.chassis().vx_mps(), kMaxLinear, 1e-9);
}

TEST(Driver, HeadingHoldCorrectsWrappedErrorAndResetsAfterManualTurn) {
  Harness harness{"deadband_frac = 0.05\nheading_hold_radps = 4.0\n"};
  harness.PublishHeading(std::numbers::pi - 0.1);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.PublishHeading(-std::numbers::pi + 0.1);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  EXPECT_NEAR(harness.chassis().omega_radps(), -0.8, 1e-9);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, -0.5f)));
  EXPECT_NEAR(harness.chassis().omega_radps(), kHalfStickOmega, 1e-9);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  EXPECT_NEAR(harness.chassis().omega_radps(), 0, 1e-9);
}

TEST(Driver, HeadingHoldLatchesWhereAReleasedTurnStops) {
  Harness harness{"deadband_frac = 0.05\nheading_hold_radps = 4.0\n"};
  harness.PublishHeading(0);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, -1)));
  harness.PublishHeading(0.5, true, kMaxAngular);
  // Released at 0.5 rad while the drivetrain's slew limit still turns the
  // robot: the coast is not an error to drive back.
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.PublishHeading(1.2, true, 3);
  EXPECT_NEAR(harness.chassis().omega_radps(), 0, 1e-9);
  // Latched where the turn stopped; the hold's own correction, measured as
  // rotation, does not move it.
  harness.PublishHeading(1.5, true, 0.05);
  harness.PublishHeading(1.4, true, 0.4);
  EXPECT_NEAR(harness.chassis().omega_radps(), 4 * 0.1, 1e-9);
  // A stale drivetrain state commands no correction, and one fresh again
  // mid-turn restarts the hold where that turn stops.
  harness.Advance(150ms);
  EXPECT_NEAR(harness.chassis().omega_radps(), 0, 1e-9);
  harness.PublishHeading(2.0, true, 2);
  EXPECT_NEAR(harness.chassis().omega_radps(), 0, 1e-9);
  harness.PublishHeading(2.3, true, 0);
  harness.PublishHeading(2.2, true, 0);
  EXPECT_NEAR(harness.chassis().omega_radps(), 4 * 0.1, 1e-9);
}

TEST(Driver, HeadingWithinTimeoutStillRotatesTheFieldRelativeRequest) {
  Harness harness{kFieldOriented};
  harness.PublishHeading(kQuarterTurnRad);
  harness.Advance(20ms);  // one dropped packet is not a stale publisher
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
}

// The drivetrain marks its yaw invalid on alternate 5 ms ticks: valid at
// 5k+1 ms, invalid at 5k+3 ms, for 200 ms with the stick held forward.
// Every driver drain (the 5 ms Driver Station packets and its ticks) lands
// after an invalid state, so a read of only the newest state per drain never
// refreshes the heading, which ages past heading_timeout_s (0.1 s) and drops
// the driver out of the field frame mid-motion (translation held at zero).
// Every valid state must refresh it: the request stays field-oriented.
// REQ-RT-02
TEST(Driver, EveryValidStateRefreshesTheHeadingBetweenInvalidOnes) {
  Harness harness{kFieldOriented};
  harness.PublishHeading(kQuarterTurnRad);
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
  for (int tick = 0; tick < 40; ++tick) {
    harness.Advance(1ms);
    harness.PublishState(kQuarterTurnRad, true);
    harness.Advance(2ms);
    harness.PublishState(0.0, false);
    harness.Advance(2ms);
  }
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9)
      << "the driver left the field frame";
}

TEST(Driver, WithoutFreshFiniteHeadingRearmsRobotRelativeAtNeutral) {
  for (const double yaw :
       {kQuarterTurnRad, std::numeric_limits<double>::quiet_NaN()}) {
    Harness harness{kFieldOriented};
    harness.PublishHeading(kQuarterTurnRad);
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    // Invalid observations cannot refresh the last heading.
    harness.PublishHeading(yaw, std::isnan(yaw));
    for (int i = 0; i < 20; ++i) harness.PublishHeading(yaw, std::isnan(yaw));
    harness.Advance(150ms);
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), 0);
    EXPECT_DOUBLE_EQ(harness.chassis().vy_mps(), 0);
    EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
    // Translation neutral is sufficient; rotation need not be centred.
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, -0.5f)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
    EXPECT_DOUBLE_EQ(harness.chassis().vy_mps(), 0);
    EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
    harness.PublishHeading(kQuarterTurnRad);
    // A fresh heading must not change the frame under a held stick.
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
    EXPECT_DOUBLE_EQ(harness.chassis().vy_mps(), 0);
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, -0.5f)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_NEAR(harness.chassis().vx_mps(), 0, 1e-9);
    EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
  }
}

TEST(Driver, MissingHeadingAtStartupAllowsRobotRelativeAfterNeutral) {
  for (const bool valid : {false, true}) {
    Harness harness{kFieldOriented, false};
    harness.PublishHeading(std::numeric_limits<double>::quiet_NaN(), valid);
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
    EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
  }
}

TEST(Driver, FreshHeadingRequiresNeutralTranslationBeforeResuming) {
  Harness harness{kFieldOriented};
  harness.PublishHeading(kQuarterTurnRad);
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, -0.5f)));
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
  harness.Advance(150ms);
  EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), 0.0);
  EXPECT_DOUBLE_EQ(harness.chassis().vy_mps(), 0.0);
  EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
  harness.PublishHeading(kQuarterTurnRad);
  EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), 0.0);
  EXPECT_DOUBLE_EQ(harness.chassis().vy_mps(), 0.0);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, -0.5f)));
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, -0.5f)));
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
}

TEST(Driver, FallbackStillReleasesAndRequiresNeutralAfterDisableOrDsLoss) {
  for (const bool stale : {false, true}) {
    Harness harness{kFieldOriented};
    // No heading: neutral startup arms robot-relative fallback.
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    ASSERT_TRUE(harness.chassis_active());
    if (stale) {
      harness.Silence();
      harness.Advance(150ms);
      harness.Reconnect();
    } else {
      harness.Push(DsState(ds::kDsAttached, Stick(0, -1, -0.5f)));
    }
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, -0.5f)));
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
    EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
  }
}

TEST(Driver, RequestsNothingWhenDisabledAutonomousOrDisconnected) {
  const ds::JoystickData deflected = Stick(0, -0.9f, 0);
  const std::pair<std::uint32_t, ds::JoystickData> cases[]{
      {ds::kDsAttached, deflected},
      {ds::kEnabled | ds::kTeleop, deflected},
      {ds::kEnabled | ds::kAutonomous | ds::kDsAttached, deflected},
      {kTeleopEnabled, Stick(0, -0.9f, 0, 0, /*connected=*/false)},
  };
  for (const auto& [flags, stick] : cases) {
    Harness harness{kRobotRelative, false};
    harness.Push(DsState(flags, stick));
    EXPECT_FALSE(harness.chassis_active());
  }
}

// REQ-SAFE-13
TEST(Driver, DisabledRobotReleasesItsLanes) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());

  // Disabled with the stick still deflected: lane is released rather
  // than left to time the last request out.
  harness.Push(DsState(ds::kDsAttached, Stick(0, -1.0f, 0)));
  EXPECT_FALSE(harness.chassis_active());
  const std::uint64_t after_release = harness.chassis_count();

  // Staying disabled is not another edge.
  harness.Push(DsState(ds::kDsAttached, Stick(0, -1.0f, 0)));
  EXPECT_EQ(harness.chassis_count(), after_release);
}

// REQ-SAFE-13
TEST(Driver, DriverStationLossReleasesItsLanes) {
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());

  // No packet arrives to say "disabled"; the last one ages past the command
  // timeout and update() releases the lane once.
  harness.Silence();
  harness.Advance(300ms);
  EXPECT_FALSE(harness.chassis_active());
  const std::uint64_t after_release = harness.chassis_count();
  harness.Advance(100ms);
  EXPECT_EQ(harness.chassis_count(), after_release);
}

// REQ-CONTRACT-18. The deadband rows hold its bounds,
// [talos::config::kTeleopMinDeadbandFrac, 1): the floor is accepted, the
// double just below it refused.
TEST(Driver, BadParameterFailsConstruction) {
  const struct {
    const char* key;
    const char* setting;  // [subsystems.driver]
    bool refused = true;
  } rows[] = {
      {"max_linear_mps", "max_linear_mps = -4.0"},
      {"max_linear_mps", "max_linear_mps = nan"},
      {"max_angular_radps", "max_angular_radps = 0.0"},
      {"max_angular_radps", "max_angular_radps = inf"},
      {"deadband_frac", "deadband_frac = 1.0"},
      {"deadband_frac", "deadband_frac = 0.049999999999999996"},
      {"deadband_frac", "deadband_frac = 0.05", false},
      {"deadband_frac", "deadband_frac = nan"},
      {"heading_hold_radps", "heading_hold_radps = -1.0"},
      {"heading_hold_radps", "heading_hold_radps = nan"},
      {"rezero_button_id", "rezero_button_id = 33"},
      {"heading_timeout_s", "heading_timeout_s = 0.0"},
      {"heading_timeout_s", "heading_timeout_s = nan"},
      // Longer than command_timeout_us (100 ms here), and far past what a
      // nanosecond count holds (it used to overflow the conversion).
      {"heading_timeout_s", "heading_timeout_s = 0.2"},
      {"heading_timeout_s", "heading_timeout_s = 1e300"},
      {"translation_exponent", "translation_exponent = 0.5"},
      {"translation_exponent", "translation_exponent = nan"},
      {"translation_exponent", "translation_exponent = 1.0", false},
      {"rotation_exponent", "rotation_exponent = 0.99"},
      {"rotation_exponent", "rotation_exponent = inf"},
      {"rotation_exponent", "rotation_exponent = 2.0", false},
      {"turn_stopped_radps", "turn_stopped_radps = 0.0"},
      {"turn_stopped_radps", "turn_stopped_radps = -0.1"},
      {"turn_stopped_radps", "turn_stopped_radps = nan"},
      {"turn_stopped_radps", "turn_stopped_radps = 0.2", false},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.setting);
    Sim sim = Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
)"} + row.setting + "\n");
    if (!row.refused) {
      EXPECT_NO_THROW(sim.add<Driver>("driver"));
      continue;
    }
    try {
      sim.add<Driver>("driver");
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find(row.key), std::string::npos)
          << error.what();
    }
  }
}

// REQ-CONTRACT-18: under a command timeout shorter than the 0.1 s default
// (config load accepts 80 ms at a 5 ms period), an absent heading_timeout_s
// defaults to the timeout, so the driver still constructs; the same value
// written explicitly is refused, naming the key.
TEST(Driver, HeadingTimeoutDefaultFollowsAShortCommandTimeout) {
  for (const char* setting : {"", "heading_timeout_s = 0.1"}) {
    SCOPED_TRACE(setting);
    Sim sim = Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 80000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
)"} + setting + "\n");
    if (*setting == '\0') {
      EXPECT_NO_THROW(sim.add<Driver>("driver"));
    } else {
      try {
        sim.add<Driver>("driver");
        ADD_FAILURE() << "constructed";
      } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string{error.what()}.find("heading_timeout_s"),
                  std::string::npos)
            << error.what();
      }
    }
  }
}

TEST(Driver, StartupHeldAxesOrRezeroCannotArmProducer) {
  for (const auto& held :
       {Stick(0, -1, 0), Stick(0, 0, -1), Stick(0, 0, 0, 1)}) {
    Harness harness{kRobotRelative, false};
    harness.Push(DsState(kTeleopEnabled, held));
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
  }
}

TEST(Driver, FreshHeadingCannotArmAStartupHeldFieldRelativeStick) {
  Harness harness{kFieldOriented, false};
  const auto held = DsState(kTeleopEnabled, Stick(0, -1, -0.5f));
  harness.Push(held);
  EXPECT_FALSE(harness.chassis_active());
  const std::uint64_t after_release = harness.chassis_count();
  harness.PublishHeading(kQuarterTurnRad);
  EXPECT_FALSE(harness.chassis_active());
  EXPECT_EQ(harness.chassis_count(), after_release);
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.Push(held);
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(harness.chassis().vy_mps(), -kMaxLinear, 1e-9);
  EXPECT_DOUBLE_EQ(harness.chassis().omega_radps(), kHalfStickOmega);
}

// REQ-SAFE-31
// REQ-SAFE-14
TEST(Driver, RestartWithHeldStickImmediatelyReleasesPreexistingLane) {
  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 20000
deadband_frac = 0.05
field_oriented = false
)");
  sim.add<Driver>("driver");
  SimHardware hw{sim};
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);
  const auto held = DsState(kTeleopEnabled, Stick(0, -1, 0));
  hw.set_driver_station(held);
  sim.step(10ms);
  auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  ASSERT_NE(lane->active, 0);

  // Restart the driver while the stick is still held: the restarted node
  // releases the pre-existing active lane on its first disarmed tick, without
  // spamming subsequent ticks, and arms once the stick returns to neutral.
  sim.remove("driver");
  sim.add<Driver>("driver");
  sim.step(20ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);
  const std::uint64_t after_release = talos::detail::SimAccess::message_count(
      sim, "/drivetrain/target/teleop",
      sizeof(talos::TargetEnvelope<drivetrain::ChassisTarget>));
  sim.step(80ms);
  EXPECT_EQ(talos::detail::SimAccess::message_count(
                sim, "/drivetrain/target/teleop",
                sizeof(talos::TargetEnvelope<drivetrain::ChassisTarget>)),
            after_release);

  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);
  hw.set_driver_station(held);
  sim.step(10ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_DOUBLE_EQ(lane->message.vx_mps(), kMaxLinear);
}

TEST(Driver,
     StaleDrivetrainStateAtDrainDoesNotBounceRobotFallbackToWaitingForNeutral) {
  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 200000
deadband_frac = 0.05
field_oriented = true
heading_timeout_s = 0.05
)");
  sim.add<Driver>("driver");
  SimHardware hw{sim};
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);  // armed at neutral, robot-relative (no heading yet)
  hw.stop_driver_station();
  // Queued with Wake::kAtDrain; by the next DS packet its age (65 ms) exceeds
  // heading_timeout_s (50 ms) while arming remains within command_timeout_us.
  sim.publish(
      drivetrain::topics::kState,
      drivetrain::DrivetrainState{
          0, true, true, true, 0, 0, 0, kQuarterTurnRad, {}, {}, {}, {}});
  sim.step(60ms);
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  sim.step(5ms);
  const auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_DOUBLE_EQ(lane->message.vx_mps(), kMaxLinear);
  EXPECT_DOUBLE_EQ(lane->message.vy_mps(), 0.0);
}

// REQ-SAFE-14
TEST(Driver, HeldStickDoesNotResumeAfterDsLossOrDisable) {
  Harness harness{kRobotRelative};
  for (const bool stale : {false, true}) {
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
    ASSERT_TRUE(harness.chassis_active());
    if (stale) {
      harness.Silence();
      harness.Advance(150ms);
      harness.Reconnect();
    } else {
      harness.Push(DsState(ds::kDsAttached, Stick(0, -1, 0)));
    }
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
  }
}

// REQ-SAFE-14
TEST(Driver, OwnEvaluationGapRequiresNeutralWithoutObservingStaleDs) {
  // No periodic update runs in this gap. The next evaluation receives a
  // fresh DS packet, just as a suspended process would on resumption.
  Harness harness{kRobotRelative, true, 200000};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  ASSERT_TRUE(harness.chassis_active());
  harness.Silence();
  harness.Advance(150ms);
  harness.Reconnect();
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  EXPECT_FALSE(harness.chassis_active());
  harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
}

// The only disabled datagram of a brief disable can be lost, so the next
// packet is enabled teleop again, but under a new mode generation; a gateway
// reboot likewise starts a new generation, whatever its mode_since_us. Either
// way a held stick must return to neutral before it drives.
// REQ-SAFE-14
TEST(Driver, NewGenerationDisarms) {
  Harness harness{kRobotRelative};
  const ds::DriverStationData held = DsState(kTeleopEnabled, Stick(0, -1, 0));
  harness.Push(held);
  ASSERT_TRUE(harness.chassis_active());
  for (const bool reboot : {false, true}) {
    if (reboot) {
      harness.Reboot();
    } else {  // a disable lost in transit: both ticks of the next 10 ms
      harness.LoseStates(2);
      harness.Push(DsState(ds::kTeleop | ds::kDsAttached, Stick(0, -1, 0)));
    }
    harness.Push(held);
    EXPECT_FALSE(harness.chassis_active());
    harness.Push(DsState(kTeleopEnabled, Stick(0, 0, 0)));
    harness.Push(held);
    EXPECT_DOUBLE_EQ(harness.chassis().vx_mps(), kMaxLinear);
  }
}

// The driver beside a plain subscription of its own node's: each drain of the
// node delivers the probe, so the probe having a value means the node drained.
struct ProbedDriver {
  explicit ProbedDriver(talos::Node& node)
      : driver{node},
        probe{node.subscribe<drivetrain::ChassisTarget>("/test/probe")} {}
  void update() { driver.update(); }
  Driver driver;
  talos::Subscription<drivetrain::ChassisTarget> probe;
};

// The drivetrain publishes every one of its ticks; the heading is needed only
// when a Driver Station packet is mapped, so its publications must not wake
// the driver, and the next packet must still use the newest heading. A 200 ms
// driver period keeps the driver's own timer out of the window.
// REQ-RT-19
TEST(Driver, DrivetrainStateWakesNothingAndPacketsUseTheNewestHeading) {
  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 200000
deadband_frac = 0.05
field_oriented = true
)");
  auto& probed = sim.add<ProbedDriver>("driver");
  SimHardware hw{sim};
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(10ms);  // armed at neutral, robot-relative: no heading yet
  hw.stop_driver_station();
  sim.step(1ms);
  sim.publish("/test/probe", drivetrain::ChassisTarget{});
  for (const double yaw : {0.0, kQuarterTurnRad}) {
    sim.publish(drivetrain::topics::kState,
                drivetrain::DrivetrainState{
                    0, true, true, true, 0, 0, 0, yaw, {}, {}, {}, {}});
    sim.step(2ms);
  }
  EXPECT_FALSE(probed.probe.has_value())
      << "a /drivetrain/state publication woke the driver";
  // Full forward: in the driver frame latched at yaw 0, a quarter turn later.
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, -1, 0)));
  sim.step(5ms);  // the next gateway tick forwards it
  EXPECT_TRUE(probed.probe.has_value());
  const auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), -kMaxLinear, 1e-9);
}

// RULES.md 3: with the stick held, each Driver Station packet's evaluation
// and lane write, and the driver's update(), allocate nothing. SimHardware
// forwards the held packet every robot period through the window.
// REQ-RT-06
TEST(Driver, UpdateDoesNotAllocate) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  Harness harness{kRobotRelative};
  harness.Push(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  ASSERT_TRUE(harness.chassis_active());
  const std::uint64_t before = harness.chassis_count();
  talos::testing::AllocationProbe probe;
  probe.start();
  harness.Advance(100ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  // The window held lane writes, and the lane still drives.
  EXPECT_GT(harness.chassis_count(), before);
  EXPECT_TRUE(harness.chassis_active());
}

// Verifies per-packet slow-mode scaling, omega override, robot-relative
// override, and fail-closed release on non-finite override.
// REQ-SAFE-13
TEST(Driver, TeleopDriveSupportsSlowModeAndOverrides) {
  struct CustomDriver {
    explicit CustomDriver(talos::Node& node)
        : drive_{node, {.translation_exponent = 2.0}},
          chassis_{node, "drivetrain", "teleop", drive_.arming()},
          ds_{node, [this] { OnDriver(); }} {}
    void update() { drive_.OnTick(ds_.connected()).Apply(chassis_); }
    void OnDriver() {
      const talos::Joystick stick = ds_.joystick(0);
      drive_
          .Step({
              .ds_enabled = ds_.enabled(),
              .ds_teleop = ds_.teleop(),
              .stick_connected = stick.connected(),
              .stick = {-stick.axis(1), -stick.axis(0), -stick.axis(2)},
              .linear_scale = linear_scale,
              .field_oriented_override = field_override,
              .omega_override_radps = omega_override,
          })
          .Apply(chassis_);
    }
    double linear_scale{1.0};
    std::optional<bool> field_override;
    std::optional<double> omega_override;
    TeleopDrive drive_;
    talos::TargetLane<drivetrain::ChassisTarget> chassis_;
    talos::DriverStation ds_;
  };

  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 20000
deadband_frac = 0.05
field_oriented = true
heading_hold_radps = 4.0
)");
  auto& custom = sim.add<CustomDriver>("driver");
  SimHardware hw{sim};
  sim.publish(
      drivetrain::topics::kState,
      drivetrain::DrivetrainState{
          0, true, true, true, 0, 0, 0, kQuarterTurnRad, {}, {}, {}, {}});
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, 0, 0)));
  sim.step(20ms);

  // Robot-relative override + 50% slow mode + clamped omega override.
  custom.linear_scale = 0.5;
  custom.field_override = false;
  custom.omega_override = 2.5;
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  sim.step(20ms);
  const auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_NE(lane->active, 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.5 * kMaxLinear, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);
  EXPECT_NEAR(lane->message.omega_radps(), 2.5, 1e-9);

  // Non-finite omega override fails closed and releases the lane.
  custom.omega_override = std::numeric_limits<double>::quiet_NaN();
  hw.set_driver_station(DsState(kTeleopEnabled, Stick(0, -1.0f, 0)));
  sim.step(20ms);
  const auto released =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(released.has_value());
  EXPECT_EQ(released->active, 0);
}

// REQ-CONTRACT-18: TOML parameters override TeleopDriveOptions defaults for
// stick exponents and heading-hold turn_stopped_radps.
TEST(Driver, TomlConfiguresStickExponentsAndTurnStoppedThreshold) {
  Harness harness{R"(
deadband_frac = 0.1
field_oriented = false
translation_exponent = 2.0
rotation_exponent = 3.0
heading_hold_radps = 4.0
turn_stopped_radps = 0.5
)"};
  // Halfway past deadband: raw = 0.55 -> deadbanded = 0.5 ->
  // translation^2 = 0.25, rotation^3 = 0.125.
  harness.Push(DsState(kTeleopEnabled, Stick(0.0f, -0.55f, -0.55f)));
  EXPECT_NEAR(harness.chassis().vx_mps(), 0.25 * kMaxLinear, 1e-6);
  EXPECT_NEAR(harness.chassis().omega_radps(), 0.125 * kMaxAngular, 1e-6);

  // Heading hold settles once measured omega drops below 0.5 rad/s (higher
  // than compiled default 0.1 rad/s).
  harness.PublishHeading(1.0, true, 0.4);
  harness.Push(DsState(kTeleopEnabled, Stick(0.0f, 0.0f, 0.0f)));
  harness.PublishHeading(0.9, true, 0.0);
  harness.Push(DsState(kTeleopEnabled, Stick(0.0f, 0.0f, 0.0f)));
  EXPECT_NEAR(harness.chassis().omega_radps(), 4.0 * 0.1, 1e-6);
}

// Verifies alliance-aware field-oriented driving with Blue-origin
// heading_override_rad (e.g. from /pose_estimator/state), explicit
// SyncFieldFrame(), manual rezero override, SnapToAngle integration, and
// fail-closed release on non-finite heading_override_rad.
// REQ-SAFE-13, REQ-RT-06
TEST(Driver, AllianceAwareHeadingOverrideSyncFieldFrameAndSnapToAngle) {
  struct FieldDriver {
    explicit FieldDriver(talos::Node& node)
        : drive_{node},
          chassis_{node, "drivetrain", "teleop", drive_.arming()},
          ds_{node, [this] { OnDriver(); }} {}
    void update() { drive_.OnTick(ds_.connected()).Apply(chassis_); }
    void OnDriver() {
      const talos::Joystick stick = ds_.joystick(0);
      std::optional<double> omega_override;
      if (snap_target_rad) {
        omega_override =
            ComputeSnapOmegaRadps(*snap_target_rad, drive_.yaw_rad(), 4.0,
                                  drive_.max_angular_radps(), 0.02);
      }
      drive_
          .Step({
              .ds_enabled = ds_.enabled(),
              .ds_teleop = ds_.teleop(),
              .stick_connected = stick.connected(),
              .stick = {-stick.axis(1), -stick.axis(0), -stick.axis(2)},
              .rezero_pressed = stick.button(1),
              .omega_override_radps = omega_override,
              .alliance_red = ds_.alliance() == ds::Alliance::kRed,
              .heading_override_rad = heading_override_rad,
          })
          .Apply(chassis_);
    }
    std::optional<double> heading_override_rad;
    std::optional<double> snap_target_rad;
    TeleopDrive drive_;
    talos::TargetLane<drivetrain::ChassisTarget> chassis_;
    talos::DriverStation ds_;
  };

  Sim sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.driver]
period_us = 20000
deadband_frac = 0.05
field_oriented = true
)");
  auto& drv = sim.add<FieldDriver>("driver");
  SimHardware hw{sim};

  auto push = [&](ds::Alliance alliance, const ds::JoystickData& stick) {
    auto pkt = DsState(kTeleopEnabled, stick);
    pkt.fms.alliance = alliance;
    hw.set_driver_station(pkt);
    sim.step(20ms);
  };

  // Arm with Red alliance and Blue-origin heading_override_rad = pi (robot
  // facing away from Red wall, toward field -X). No /drivetrain/state needed.
  drv.heading_override_rad = std::numbers::pi;
  push(ds::Alliance::kRed, Stick(0, 0, 0));

  // Push stick forward (away from Red wall) -> robot drives forward (+X).
  push(ds::Alliance::kRed, Stick(0, -1.0f, 0));
  auto lane =
      LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), kMaxLinear, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);

  // Blue alliance with same robot yaw = pi: pushing forward (away from Blue
  // wall = field +X) drives robot backward (-X).
  push(ds::Alliance::kBlue, Stick(0, -1.0f, 0));
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), -kMaxLinear, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);

  // SnapToAngle toward -pi/2 from yaw = pi -> shortest wrapped error = +pi/2
  // -> clamped to +max_angular_radps (4.0 * pi/2 = 6.28 > 6.0 -> 6.0).
  drv.snap_target_rad = -kQuarterTurnRad;
  push(ds::Alliance::kRed, Stick(0, 0, 0));
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.omega_radps(), kMaxAngular, 1e-9);
  drv.snap_target_rad.reset();

  // Manual rezero at yaw = pi/2 on Red alliance makes robot's current heading
  // driver-forward (+X in robot frame).
  drv.heading_override_rad = kQuarterTurnRad;
  push(ds::Alliance::kRed, Stick(0, -1.0f, 0, 1));
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), kMaxLinear, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);

  // Explicit SyncFieldFrame() re-enables Blue-origin alliance flip on gyro
  // heading even without heading_override_rad.
  push(ds::Alliance::kRed, Stick(0, 0, 0));
  drv.heading_override_rad.reset();
  drv.drive_.SyncFieldFrame();
  sim.publish(
      drivetrain::topics::kState,
      drivetrain::DrivetrainState{
          0, true, true, true, 0, 0, 0, std::numbers::pi, {}, {}, {}, {}});
  push(ds::Alliance::kRed, Stick(0, 0, 0));
  push(ds::Alliance::kRed, Stick(0, -1.0f, 0));
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), kMaxLinear, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);

  // Non-finite heading_override_rad fails closed and releases the lane.
  drv.heading_override_rad = std::numeric_limits<double>::quiet_NaN();
  push(ds::Alliance::kRed, Stick(0, -1.0f, 0));
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);
}

}  // namespace
}  // namespace driver
