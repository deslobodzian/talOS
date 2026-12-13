#pragma once

// Shared node-contract verification helpers for C++ node tests (docs/TESTING.md
// §7 node test matrix).
//
// Header-only and intentionally below //talOS/devices (RULES.md 2 /
// ARCHITECTURE.md): this header includes no talOS/devices or talOS/hardware
// headers. Tests that already depend on //talOS/node:testing,
// //talOS/node:allocation_probe, //talOS/devices:testing, and
// @googletest//:gtest_main can include it directly via
// `#include "talOS/node/contract_test_suite.h"`.

#include <gtest/gtest.h>

#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace talos::testing {

// Defined in talOS/devices/testing.h; forward-declared here so talOS/node never
// depends on talOS/devices while ActuatorNodeFixture<NodeT> defaults cleanly.
class SimHardware;

inline constexpr std::chrono::milliseconds kContractDefaultDsSettleMs{10};
inline constexpr std::chrono::milliseconds kContractDefaultDisableStepMs{40};
inline constexpr std::chrono::milliseconds kContractDefaultReenableStepMs{20};
inline constexpr std::chrono::milliseconds kContractDefaultStaleGenStepMs{20};
inline constexpr std::chrono::milliseconds kContractDefaultAllocWindowMs{60};

// Matrix case 2: drives live, disables hardware, holds the lane, checks
// neutral outputs and state publication.
template <class HardwareT, std::invocable DriveLiveFn,
          std::invocable HoldDisabledFn, std::invocable ExpectNeutralFn>
void VerifyActuatorDisabledNeutrality(HardwareT& hw, DriveLiveFn&& drive_live,
                                      HoldDisabledFn&& hold_disabled,
                                      ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveLiveFn>(drive_live)();
  hw.enable(false);
  std::forward<HoldDisabledFn>(hold_disabled)();
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Drives live, engages hardware disable + Driver Station E-stop, holds the
// lane, and verifies neutral outputs.
template <class HardwareT, class DsPacketT, std::invocable DriveLiveFn,
          std::invocable HoldEstoppedFn, std::invocable ExpectNeutralFn>
void VerifyActuatorEstopNeutrality(HardwareT& hw,
                                   const DsPacketT& estop_ds_packet,
                                   DriveLiveFn&& drive_live,
                                   HoldEstoppedFn&& hold_estopped,
                                   ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveLiveFn>(drive_live)();
  hw.enable(false);
  hw.set_driver_station(estop_ds_packet);
  std::forward<HoldEstoppedFn>(hold_estopped)();
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Matrix case 3: drives live, lets time pass past command_timeout_us, checks
// neutral outputs.
template <std::invocable DriveLiveFn, std::invocable ExpectNeutralFn>
void VerifyActuatorStaleTargetNeutrality(Sim& sim, DriveLiveFn&& drive_live,
                                         Duration stale_wait,
                                         ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveLiveFn>(drive_live)();
  sim.step(stale_wait);
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Matrix case 4: drives live, releases the active lane, settles, checks
// neutral outputs.
template <std::invocable DriveLiveFn, std::invocable ReleaseLaneFn,
          std::invocable ExpectNeutralFn>
void VerifyActuatorReleasedLaneNeutrality(Sim& sim, DriveLiveFn&& drive_live,
                                          ReleaseLaneFn&& release_lane,
                                          Duration settle,
                                          ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveLiveFn>(drive_live)();
  std::forward<ReleaseLaneFn>(release_lane)();
  sim.step(settle);
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Matrix case 5: prepares the enabled node with no target sent, steps, checks
// neutral outputs.
template <std::invocable PrepareFn, std::invocable ExpectNeutralFn>
void VerifyActuatorNeverSentNeutrality(Sim& sim, PrepareFn&& prepare,
                                       Duration wait,
                                       ExpectNeutralFn&& expect_neutral) {
  std::forward<PrepareFn>(prepare)();
  sim.step(wait);
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Matrix case 6: drives live, stops Driver Station forwarding, holds past
// command_timeout_us, checks neutral outputs.
template <class HardwareT, std::invocable DriveLiveFn,
          std::invocable HoldWithoutDsFn, std::invocable ExpectNeutralFn>
void VerifyActuatorDriverStationLossNeutrality(
    HardwareT& hw, DriveLiveFn&& drive_live, HoldWithoutDsFn&& hold_without_ds,
    ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveLiveFn>(drive_live)();
  hw.stop_driver_station();
  std::forward<HoldWithoutDsFn>(hold_without_ds)();
  std::forward<ExpectNeutralFn>(expect_neutral)();
}

// Matrix case 7: drives live, disconnects feedback on `device_name`, holds,
// checks neutral outputs, and optionally reconnects `device_name`.
template <class HardwareT, std::invocable DriveLiveFn,
          std::invocable HoldDisconnectedFn, std::invocable ExpectNeutralFn>
void VerifyActuatorFaultNeutrality(HardwareT& hw, std::string_view node_name,
                                   std::string_view device_name,
                                   DriveLiveFn&& drive_live,
                                   HoldDisconnectedFn&& hold_disconnected,
                                   ExpectNeutralFn&& expect_neutral,
                                   bool reconnect_after = false) {
  std::forward<DriveLiveFn>(drive_live)();
  hw.set_connected(node_name, device_name, false);
  std::forward<HoldDisconnectedFn>(hold_disconnected)();
  std::forward<ExpectNeutralFn>(expect_neutral)();
  if (reconnect_after) {
    hw.set_connected(node_name, device_name, true);
  }
}

// Matrix case 8: drives live before each bad target so neutrality proves
// rejection, then sends each non-finite target and checks neutral outputs.
template <class TargetT, std::invocable DriveLiveFn,
          std::invocable<const TargetT&> SendBadFn, class ExpectNeutralFn>
void VerifyActuatorNonFiniteNeutrality(
    std::initializer_list<TargetT> bad_targets, DriveLiveFn&& drive_live,
    SendBadFn&& send_bad, ExpectNeutralFn&& expect_neutral) {
  std::size_t index = 0;
  for (const TargetT& bad : bad_targets) {
    SCOPED_TRACE(::testing::Message() << "bad target #" << index++);
    drive_live();
    send_bad(bad);
    if constexpr (std::invocable<ExpectNeutralFn&, const TargetT&>) {
      expect_neutral(bad);
    } else {
      expect_neutral();
    }
  }
}

// Matrix case 9: builds a Sim from inline `robot_toml`, invokes
// `add_node(sim)`, and asserts that construction throws `std::invalid_argument`
// naming every non-empty substring in `expected_substrings`.
template <std::invocable<Sim&> AddNodeFn>
void VerifyBadParameterFailsConstruction(
    std::string_view robot_toml, AddNodeFn&& add_node,
    std::initializer_list<std::string_view> expected_substrings) {
  Sim sim = Sim::FromToml(robot_toml);
  try {
    std::forward<AddNodeFn>(add_node)(sim);
    ADD_FAILURE() << "expected construction to throw std::invalid_argument";
  } catch (const std::invalid_argument& error) {
    const std::string_view what{error.what()};
    for (const std::string_view expected : expected_substrings) {
      if (expected.empty()) continue;
      EXPECT_NE(what.find(expected), std::string_view::npos)
          << "expected '" << expected << "' in: " << what;
    }
  }
}

template <std::invocable<Sim&> AddNodeFn>
void VerifyBadParameterFailsConstruction(std::string_view robot_toml,
                                         AddNodeFn&& add_node,
                                         std::string_view expected_substring) {
  VerifyBadParameterFailsConstruction(
      robot_toml, std::forward<AddNodeFn>(add_node), {expected_substring});
}

// Matrix case 10 (standard teleop/autonomous policy): verifies an autonomous
// lane is ignored in teleop, a teleop lane drives in teleop, and teleop is
// ignored once the Driver Station switches to autonomous.
template <class HardwareT, class DsPacketT, std::invocable DriveOtherInTeleopFn,
          std::invocable ReleaseOtherFn, std::invocable DriveTeleopLiveFn,
          std::invocable DriveTeleopInAutoFn, std::invocable ExpectNeutralFn>
void VerifyOtherModesLaneIgnored(Sim& sim, HardwareT& hw,
                                 const DsPacketT& autonomous_ds_packet,
                                 Duration mode_settle,
                                 DriveOtherInTeleopFn&& drive_other_in_teleop,
                                 ReleaseOtherFn&& release_other,
                                 DriveTeleopLiveFn&& drive_teleop_live,
                                 DriveTeleopInAutoFn&& drive_teleop_in_auto,
                                 ExpectNeutralFn&& expect_neutral) {
  std::forward<DriveOtherInTeleopFn>(drive_other_in_teleop)();
  expect_neutral();
  std::forward<ReleaseOtherFn>(release_other)();
  std::forward<DriveTeleopLiveFn>(drive_teleop_live)();
  hw.set_driver_station(autonomous_ds_packet);
  sim.step(mode_settle);
  std::forward<DriveTeleopInAutoFn>(drive_teleop_in_auto)();
  expect_neutral();
}

// Matrix case 11: drives live, cycles DS disable/re-enable to bump generation,
// publishes a target stamped with the earlier generation (checking neutral),
// then drives with the current generation.
template <class HardwareT, class DsPacketT, std::invocable DriveLiveFn,
          std::invocable GenerationFn,
          std::invocable<std::uint64_t> PublishStaleGenFn,
          std::invocable ExpectNeutralFn, std::invocable DriveCurrentGenFn>
void VerifyEarlierGenerationTargetIgnored(
    Sim& sim, HardwareT& hw, DriveLiveFn&& drive_live,
    GenerationFn&& generation_fn, const DsPacketT& disabled_ds_packet,
    const DsPacketT& enabled_ds_packet, PublishStaleGenFn&& publish_stale_gen,
    ExpectNeutralFn&& expect_neutral, DriveCurrentGenFn&& drive_current_gen,
    Duration disable_step = kContractDefaultDisableStepMs,
    Duration reenable_step = kContractDefaultReenableStepMs,
    Duration stale_step = kContractDefaultStaleGenStepMs) {
  std::forward<DriveLiveFn>(drive_live)();
  const std::uint64_t before = generation_fn();
  hw.set_driver_station(disabled_ds_packet);
  sim.step(disable_step);
  hw.set_driver_station(enabled_ds_packet);
  sim.step(reenable_step);
  ASSERT_NE(generation_fn(), before);
  std::forward<PublishStaleGenFn>(publish_stale_gen)(before);
  sim.step(stale_step);
  std::forward<ExpectNeutralFn>(expect_neutral)();
  std::forward<DriveCurrentGenFn>(drive_current_gen)();
}

// Matrix case 12: warms up steady-state ticks, then verifies zero heap
// allocations across `window` and checks `check_postcondition`. Skips cleanly
// on sanitizer builds where AllocationProbe cannot intercept malloc.
template <std::invocable WarmUpFn, std::invocable PostCheckFn>
void VerifyUpdateDoesNotAllocate(
    Sim& sim, WarmUpFn&& warm_up, PostCheckFn&& check_postcondition,
    Duration window = kContractDefaultAllocWindowMs) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  std::forward<WarmUpFn>(warm_up)();
  AllocationProbe probe;
  probe.start();
  sim.step(window);
  EXPECT_EQ(probe.stop(), 0U) << probe.sites();
  std::forward<PostCheckFn>(check_postcondition)();
}

// Verifies basic node description metadata hosted inside a Sim.
inline void VerifyDescribeContract(Sim& sim, std::string_view node_name,
                                   Duration expected_period,
                                   Duration expected_command_timeout) {
  const Node& node = sim.node(node_name);
  EXPECT_EQ(node.name(), node_name);
  EXPECT_FALSE(node.describing());
  EXPECT_EQ(node.period(), expected_period);
  EXPECT_EQ(node.command_timeout(), expected_command_timeout);
}

// Verifies reported `hardware_age_us` starts at one period, climbs per lost
// gateway state, and hits UINT64_MAX once stale.
template <class HardwareT, std::invocable ReadAgeUsFn>
void VerifyHardwareAgeUntilStale(Sim& sim, HardwareT& hw,
                                 ReadAgeUsFn&& read_age_us,
                                 std::chrono::milliseconds period,
                                 int lost_states) {
  const auto period_us = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(period).count());
  EXPECT_EQ(read_age_us(), period_us);
  hw.lose_states(lost_states);
  sim.step(period * lost_states);
  EXPECT_EQ(read_age_us(), period_us * static_cast<std::uint64_t>(lost_states));
  sim.step(period);
  EXPECT_EQ(read_age_us(), std::numeric_limits<std::uint64_t>::max());
}

// Base fixture hosting one actuator node and its simulated hardware bridge on a
// shared virtual clock, exposing concise contract-check methods that delegate
// to the free `Verify*` helpers above.
template <class NodeT, class HardwareT = SimHardware>
class ActuatorNodeFixture : public ::testing::Test {
 protected:
  ActuatorNodeFixture(std::string config_path, std::string_view node_name_in)
      : node_name{node_name_in},
        sim{std::move(config_path)},
        node{sim.template add<NodeT>(node_name)},
        hw{sim} {}

  template <class DsPacketT>
  void EnableWithDs(const DsPacketT& ds_packet,
                    Duration settle = kContractDefaultDsSettleMs) {
    hw.enable();
    hw.set_driver_station(ds_packet);
    sim.step(settle);
  }

  template <std::invocable PublishOnceFn>
  void HoldLane(Duration duration, Duration period,
                PublishOnceFn&& publish_once) {
    for (Duration elapsed{0}; elapsed < duration; elapsed += period) {
      publish_once();
      sim.step(period);
    }
  }

  template <Message M>
  M LatestOrFail(std::string_view topic) const {
    const auto message = sim.template latest<M>(topic);
    EXPECT_TRUE(message.has_value()) << topic;
    return message.value_or(M{});
  }

  void ExpectMotorsNeutral(
      std::initializer_list<std::string_view> motors) const {
    for (const std::string_view motor : motors) {
      SCOPED_TRACE(motor);
      const auto requested = hw.motor_request(node_name, motor);
      const auto applied = hw.applied_motor(node_name, motor);
      EXPECT_EQ(requested.mode, decltype(requested.mode)::kNeutral);
      EXPECT_EQ(applied.mode, decltype(applied.mode)::kNeutral);
    }
  }

  template <class DriveFn, class HoldFn, class NeutralFn>
  void CheckDisabledNeutrality(DriveFn&& drive, HoldFn&& hold,
                               NeutralFn&& neutral) {
    VerifyActuatorDisabledNeutrality(hw, std::forward<DriveFn>(drive),
                                     std::forward<HoldFn>(hold),
                                     std::forward<NeutralFn>(neutral));
  }
  template <class DriveFn, class NeutralFn>
  void CheckStaleTargetNeutrality(DriveFn&& drive, Duration wait,
                                  NeutralFn&& neutral) {
    VerifyActuatorStaleTargetNeutrality(sim, std::forward<DriveFn>(drive), wait,
                                        std::forward<NeutralFn>(neutral));
  }
  template <class DriveFn, class ReleaseFn, class NeutralFn>
  void CheckReleasedLaneNeutrality(DriveFn&& drive, ReleaseFn&& release,
                                   Duration settle, NeutralFn&& neutral) {
    VerifyActuatorReleasedLaneNeutrality(
        sim, std::forward<DriveFn>(drive), std::forward<ReleaseFn>(release),
        settle, std::forward<NeutralFn>(neutral));
  }
  template <class PrepareFn, class NeutralFn>
  void CheckNeverSentNeutrality(PrepareFn&& prepare, Duration wait,
                                NeutralFn&& neutral) {
    VerifyActuatorNeverSentNeutrality(sim, std::forward<PrepareFn>(prepare),
                                      wait, std::forward<NeutralFn>(neutral));
  }
  template <class DriveFn, class HoldFn, class NeutralFn>
  void CheckDriverStationLossNeutrality(DriveFn&& drive, HoldFn&& hold,
                                        NeutralFn&& neutral) {
    VerifyActuatorDriverStationLossNeutrality(hw, std::forward<DriveFn>(drive),
                                              std::forward<HoldFn>(hold),
                                              std::forward<NeutralFn>(neutral));
  }
  template <class DriveFn, class HoldFn, class NeutralFn>
  void CheckFaultNeutrality(std::string_view device, DriveFn&& drive,
                            HoldFn&& hold, NeutralFn&& neutral,
                            bool reconnect = false) {
    VerifyActuatorFaultNeutrality(hw, node_name, device,
                                  std::forward<DriveFn>(drive),
                                  std::forward<HoldFn>(hold),
                                  std::forward<NeutralFn>(neutral), reconnect);
  }
  template <class WarmUpFn, class PostCheckFn>
  void CheckUpdateDoesNotAllocate(
      WarmUpFn&& warm_up, PostCheckFn&& post_check,
      Duration window = kContractDefaultAllocWindowMs) {
    VerifyUpdateDoesNotAllocate(sim, std::forward<WarmUpFn>(warm_up),
                                std::forward<PostCheckFn>(post_check), window);
  }

  std::string node_name;
  Sim sim;
  NodeT& node;
  HardwareT hw;
};

}  // namespace talos::testing
