// Tests for talos::TunableDouble disabled-only live tuning (REQ-SAFE-49) and
// zero-allocation reads (REQ-RT-06).

#include "talOS/devices/tuning.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos::testing {
namespace {

using namespace std::chrono_literals;

constexpr const char* kTuningToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.shooter]
shoot_rps = 55.0

[subsystems.shooter.motors.flywheel]
can_id = 1
)";

class ShooterNode {
 public:
  explicit ShooterNode(Node& node)
      : shoot_rps_{node, "shoot_rps", 0.0, 120.0},
        idle_rps_{node, "idle_rps", 10.0, 0.0, 50.0} {}

  void update() { last_shoot_rps_ = shoot_rps_.value(); }

  const TunableDouble& shoot_rps() const { return shoot_rps_; }
  const TunableDouble& idle_rps() const { return idle_rps_; }
  double last_shoot_rps() const { return last_shoot_rps_; }

 private:
  TunableDouble shoot_rps_;
  TunableDouble idle_rps_;
  double last_shoot_rps_{0.0};
};

// REQ-SAFE-49: TunableDouble reads TOML initial/fallback values, accepts finite
// in-range updates strictly while fresh & disabled, refuses enabled/stale/NaN/
// out-of-range updates, and supports reset_to_saved.
TEST(TunableDoubleTest, DisabledOnlyUpdatesValidationAndReset) {
  auto sim = Sim::FromToml(kTuningToml);
  auto& shooter = sim.add<ShooterNode>("shooter");

  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().saved_value(), 55.0);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().min_value(), 0.0);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().max_value(), 120.0);
  EXPECT_FALSE(shooter.shoot_rps().modified());
  EXPECT_DOUBLE_EQ(shooter.idle_rps().value(), 10.0);
  EXPECT_DOUBLE_EQ(shooter.idle_rps().saved_value(), 10.0);
  EXPECT_EQ(shooter.shoot_rps().key_hash(),
            TuningParamHash("shooter", "shoot_rps"));

  // Before any hardware state arrives (stale), param updates are refused.
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{1u, shooter.shoot_rps().key_hash(),
                                           65.0, false});
  sim.step(20ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
  EXPECT_FALSE(shooter.shoot_rps().modified());

  // Attach SimHardware (disabled) so HardwareLink receives fresh disabled
  // state.
  SimHardware hw{sim};
  hw.enable(false);
  sim.step(20ms);
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{2u, shooter.shoot_rps().key_hash(),
                                           72.5, false});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 72.5);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().saved_value(), 55.0);
  EXPECT_DOUBLE_EQ(shooter.last_shoot_rps(), 72.5);
  EXPECT_TRUE(shooter.shoot_rps().modified());

  // Out-of-range and non-finite values are refused without modifying value.
  for (double bad : {-0.01, 120.01, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    sim.publish(::tuning::topics::kParamCommand,
                ::tuning::ParamTuningCommand{3u, shooter.shoot_rps().key_hash(),
                                             bad, false});
    sim.step(10ms);
    EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 72.5);
  }

  // Unmatched hash does not touch either parameter.
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{
                  4u, TuningParamHash("shooter", "other"), 99.0, false});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 72.5);
  EXPECT_DOUBLE_EQ(shooter.idle_rps().value(), 10.0);

  // While enabled, updates AND resets are refused (REQ-SAFE-49).
  hw.enable(true);
  sim.step(20ms);
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{5u, shooter.shoot_rps().key_hash(),
                                           80.0, false});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 72.5);
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{6u, shooter.shoot_rps().key_hash(),
                                           0.0, true});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 72.5);

  // Disable again -> reset_to_saved restores saved TOML value.
  hw.enable(false);
  sim.step(20ms);
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{7u, shooter.shoot_rps().key_hash(),
                                           0.0, true});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
  EXPECT_FALSE(shooter.shoot_rps().modified());

  // When hardware states stop arriving (stale), updates are refused again.
  hw.lose_states(20);
  sim.step(150ms);
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{8u, shooter.shoot_rps().key_hash(),
                                           88.0, false});
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
}

// REQ-SAFE-49: Invalid bounds, out-of-range initial values, missing required
// keys, and duplicate keys fail closed at construction.
TEST(TunableDoubleTest, ConstructionRejectsInvalidBoundsAndDuplicates) {
  struct BadBoundsNode {
    explicit BadBoundsNode(Node& node) : p{node, "shoot_rps", 100.0, 10.0} {}
    TunableDouble p;
  };
  struct InitialOutOfRangeNode {
    explicit InitialOutOfRangeNode(Node& node)
        : p{node, "shoot_rps", 0.0, 20.0} {}
    TunableDouble p;
  };
  struct DuplicateKeyNode {
    explicit DuplicateKeyNode(Node& node)
        : a{node, "shoot_rps", 0.0, 120.0}, b{node, "shoot_rps", 0.0, 120.0} {}
    TunableDouble a;
    TunableDouble b;
  };
  struct MissingRequiredNode {
    explicit MissingRequiredNode(Node& node) : p{node, "missing", 0.0, 10.0} {}
    TunableDouble p;
  };

  {
    auto sim = Sim::FromToml(kTuningToml);
    EXPECT_THROW(sim.add<BadBoundsNode>("shooter"), std::invalid_argument);
  }
  {
    auto sim = Sim::FromToml(kTuningToml);
    EXPECT_THROW(sim.add<InitialOutOfRangeNode>("shooter"),
                 std::invalid_argument);
  }
  {
    auto sim = Sim::FromToml(kTuningToml);
    EXPECT_THROW(sim.add<DuplicateKeyNode>("shooter"), std::invalid_argument);
  }
  {
    auto sim = Sim::FromToml(kTuningToml);
    EXPECT_THROW(sim.add<MissingRequiredNode>("shooter"), std::exception);
  }
}

// REQ-RT-06: Steady-state update() reading TunableDouble allocates nothing.
TEST(TunableDoubleTest, SteadyStateReadsAllocateNothing) {
  auto sim = Sim::FromToml(kTuningToml);
  auto& shooter = sim.add<ShooterNode>("shooter");
  SimHardware hw{sim};
  hw.enable(false);
  sim.step(30ms);

  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  AllocationProbe probe;
  probe.start();
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{10u, shooter.shoot_rps().key_hash(),
                                           64.0, false});
  sim.step(20ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 64.0);
}

// REQ-SAFE-49: TunableDouble::OnCommand gates on raw kEnabled rather than
// GatewayReady (so an enabled-but-unconfigured or enabled-and-faulted state
// still refuses live tuning mutations).
TEST(TunableDoubleTest, RefusesTuningWhenRawEnabledWithoutConfiguredOrFaulted) {
  auto publish_state = [](Sim& sim, std::uint64_t config_id,
                          std::uint64_t sample_time_us, std::uint32_t flags) {
    hardware::State state{};
    state.config_id = config_id;
    state.boot_id = 77;
    state.sequence = static_cast<std::uint32_t>(sample_time_us / 10000);
    state.sample_time_us = sample_time_us;
    state.flags = flags;
    hardware::Packet packet{};
    packet.size =
        static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
    sim.publish(hardware::kStateTopic, packet);
  };

  {
    std::uint64_t config_id = 0;
    {
      auto probe_sim = Sim::FromToml(kTuningToml);
      SimHardware probe_hw{probe_sim};
      probe_sim.step(10ms);
      const auto pkt =
          probe_sim.latest<hardware::Packet>(hardware::kStateTopic);
      hardware::State decoded{};
      ASSERT_TRUE(pkt && hardware::Decode(pkt->bytes(), decoded));
      config_id = decoded.config_id;
    }

    auto sim = Sim::FromToml(kTuningToml);
    auto& shooter = sim.add<ShooterNode>("shooter");

    // State carries kEnabled WITHOUT kConfigured: must refuse tuning.
    publish_state(sim, config_id, 10000, hardware::kEnabled);
    sim.step(10ms);
    sim.publish(::tuning::topics::kParamCommand,
                ::tuning::ParamTuningCommand{1u, shooter.shoot_rps().key_hash(),
                                             80.0, false});
    sim.step(10ms);
    EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
    EXPECT_FALSE(shooter.shoot_rps().modified());

    // State carries kConfigured | kEnabled | kHardwareFault: must refuse
    // tuning.
    publish_state(
        sim, config_id, 20000,
        hardware::kConfigured | hardware::kEnabled | hardware::kHardwareFault);
    sim.step(10ms);
    sim.publish(::tuning::topics::kParamCommand,
                ::tuning::ParamTuningCommand{2u, shooter.shoot_rps().key_hash(),
                                             85.0, false});
    sim.step(10ms);
    EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
    EXPECT_FALSE(shooter.shoot_rps().modified());

    // Disabled (kConfigured | kHardwareFault, no kEnabled): allowed.
    publish_state(sim, config_id, 30000,
                  hardware::kConfigured | hardware::kHardwareFault);
    sim.step(10ms);
    sim.publish(::tuning::topics::kParamCommand,
                ::tuning::ParamTuningCommand{3u, shooter.shoot_rps().key_hash(),
                                             70.0, false});
    sim.step(10ms);
    EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 70.0);
  }

  // End-to-end with SimHardware total-loss fault while enabled.
  {
    auto sim = Sim::FromToml(kTuningToml);
    auto& shooter = sim.add<ShooterNode>("shooter");
    SimHardware hw{sim};
    hw.enable(true);
    hw.set_connected("shooter", "flywheel", false);
    sim.step(20ms);
    sim.publish(::tuning::topics::kParamCommand,
                ::tuning::ParamTuningCommand{4u, shooter.shoot_rps().key_hash(),
                                             95.0, false});
    sim.step(10ms);
    EXPECT_DOUBLE_EQ(shooter.shoot_rps().value(), 55.0);
    EXPECT_FALSE(shooter.shoot_rps().modified());
  }
}

}  // namespace
}  // namespace talos::testing
