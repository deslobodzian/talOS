// A controller processor's Driver Station generations and packet cadence
// (sampler.h, as sim_gateway ticks it): a new mode generation on each
// transition ARCHITECTURE.md "Targets" lists; none when the companion link
// drops and returns in the same mode; a packet on the tick of a mode change
// and otherwise every kSamplePeriodUs, never two in one tick.
#include "talOS/driver_station/sampler.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "talOS/driver_station/driver_station.h"

namespace talos::driver_station {
namespace {

constexpr uint64_t kPeriodUs = 5'000;
constexpr uint64_t kStartUs = 1'000'000;
constexpr uint64_t kBootId = 0x1234'5678'9abc'def1;
constexpr uint32_t kTeleopDisabled = kDsAttached | kTeleop;
constexpr uint32_t kTeleopEnabled = kTeleopDisabled | kEnabled;
constexpr uint32_t kAutoEnabled = kDsAttached | kEnabled | kAutonomous;

// One loop tick as a gateway runs it: observe the view's flags, then sample
// it on the socket's state. The packet sent, if any.
struct Tick {
  bool sent{false};
  DriverStationData packet;
};
Tick RunTick(Sampler& sampler, uint32_t flags, uint64_t now_us,
             bool socket_open = true) {
  DriverStationData view;
  view.fms.flags = flags;
  sampler.Observe(view.fms.flags, now_us);
  Tick tick;
  tick.sent = sampler.Sample(view, now_us, kBootId, socket_open, tick.packet);
  return tick;
}

// In one mode a packet goes out every kSamplePeriodUs (every fourth 5 ms
// tick), never between and never twice in one tick; a mode change goes out on
// its own tick, and the cadence restarts from it. A sampler that sent every
// tick, or held a mode change to the next 20 ms, fails here.
// REQ-RT-13, REQ-SAFE-10
TEST(DriverStationSampler, SendsOnAModeChangeAndEverySamplePeriodOnly) {
  static_assert(kSamplePeriodUs == 4 * kPeriodUs);
  Sampler sampler;
  std::vector<uint64_t> sent;
  const uint64_t change_us = kStartUs + 9 * kPeriodUs;
  for (uint64_t now_us = kStartUs; now_us < kStartUs + 20 * kPeriodUs;
       now_us += kPeriodUs) {
    const uint32_t flags =
        now_us < change_us ? kTeleopDisabled : kTeleopEnabled;
    if (RunTick(sampler, flags, now_us).sent) sent.push_back(now_us);
    DriverStationData view;
    view.fms.flags = flags;
    DriverStationData again;
    EXPECT_FALSE(sampler.Sample(view, now_us, kBootId, true, again))
        << "a second packet in the tick at " << now_us;
  }
  const std::vector<uint64_t> expected{
      kStartUs,  kStartUs + 4 * kPeriodUs,  kStartUs + 8 * kPeriodUs,
      change_us, change_us + 4 * kPeriodUs, change_us + 8 * kPeriodUs,
  };
  EXPECT_EQ(sent, expected);
}

// Each transition ARCHITECTURE.md "Targets" names starts a new generation on
// the tick that observes it, and that tick sends it, stamped with the tick's
// time and the gateway's boot id.
// REQ-SAFE-10
TEST(DriverStationSampler, EachListedTransitionStartsANewGeneration) {
  const std::vector<uint32_t> steps{
      kTeleopEnabled,                      // enable in teleop
      kTeleopDisabled,                     // disable
      kTeleopEnabled,                      // re-enable
      kAutoEnabled,                        // switch mode, enabled
      kDsAttached | kEStop | kAutonomous,  // e-stop
      0,                                   // lose the Driver Station
      kTeleopDisabled,                     // re-attach
  };
  Sampler sampler;
  uint64_t now_us = kStartUs;
  const Tick first = RunTick(sampler, kTeleopDisabled, now_us);
  ASSERT_TRUE(first.sent);
  uint64_t generation = first.packet.mode_since_us;
  ASSERT_NE(generation, 0u);
  for (const uint32_t flags : steps) {
    SCOPED_TRACE(testing::Message() << "flags " << flags);
    now_us += kPeriodUs;  // well inside kSamplePeriodUs of the last packet
    const Tick tick = RunTick(sampler, flags, now_us);
    ASSERT_TRUE(tick.sent) << "no packet on the tick of the mode change";
    EXPECT_GT(tick.packet.mode_since_us, generation);
    EXPECT_EQ(tick.packet.mode_since_us, now_us);
    EXPECT_EQ(tick.packet.sample_time_us, now_us);
    EXPECT_EQ(tick.packet.boot_id, kBootId);
    generation = tick.packet.mode_since_us;
  }
}

// A companion link that drops and returns in one mode: nothing goes out on
// the closed socket, and the first packet after it carries the generation the
// last one did.
// REQ-SAFE-10
TEST(DriverStationSampler, ASameModeLinkDropKeepsTheGeneration) {
  Sampler sampler;
  uint64_t now_us = kStartUs;
  const Tick before = RunTick(sampler, kTeleopEnabled, now_us);
  ASSERT_TRUE(before.sent);
  for (int i = 0; i < 20; ++i) {
    now_us += kPeriodUs;
    EXPECT_FALSE(RunTick(sampler, kTeleopEnabled, now_us, false).sent);
  }
  now_us += kPeriodUs;
  const Tick after = RunTick(sampler, kTeleopEnabled, now_us);
  ASSERT_TRUE(after.sent);
  EXPECT_EQ(after.packet.mode_since_us, before.packet.mode_since_us);
}

// A first tick near clock zero still sends; a backward clock step does not
// underflow into a send.
// REQ-RT-13
TEST(DriverStationSampler, FirstTickSendsAndABackwardClockDoesNot) {
  Sampler sampler;
  EXPECT_TRUE(RunTick(sampler, 0, 5'000).sent);
  EXPECT_FALSE(RunTick(sampler, 0, 1'000).sent);
}

// A mode change whose send failed (RevertSample) is retried on the next tick,
// not kSamplePeriodUs later, with the generation of the tick that saw it; the
// cadence then counts from the send that succeeded. A second RevertSample()
// with no Sample() between undoes nothing more.
// REQ-RT-13, REQ-SAFE-10
TEST(DriverStationSampler, AFailedModeChangeSendRetriesAtOnce) {
  Sampler sampler;
  ASSERT_TRUE(RunTick(sampler, kTeleopEnabled, kStartUs).sent);
  const uint64_t switch_us = kStartUs + kPeriodUs;
  const Tick failed = RunTick(sampler, kAutoEnabled, switch_us);
  ASSERT_TRUE(failed.sent);
  sampler.RevertSample();
  sampler.RevertSample();
  const uint64_t retry_us = switch_us + kPeriodUs;
  const Tick retried = RunTick(sampler, kAutoEnabled, retry_us);
  ASSERT_TRUE(retried.sent) << "the mode change waited for the next period";
  EXPECT_EQ(retried.packet.mode_since_us, switch_us);
  EXPECT_EQ(retried.packet.sample_time_us, retry_us);
  EXPECT_FALSE(RunTick(sampler, kAutoEnabled, retry_us + kPeriodUs).sent);
  EXPECT_TRUE(RunTick(sampler, kAutoEnabled, retry_us + kSamplePeriodUs).sent);
}

// A -> B -> A within kSamplePeriodUs with B never delivered (its send
// reverted, or the socket closed during it) is a new generation of A, sent at
// once though its mode matches the last packet's.
// REQ-SAFE-10, REQ-SAFE-14, REQ-RT-13
TEST(DriverStationSampler, AnUndeliveredBounceSendsTheNewGenerationAtOnce) {
  for (const bool reverted : {true, false}) {
    SCOPED_TRACE(reverted ? "B reverted" : "B on a closed socket");
    Sampler sampler;
    const Tick a = RunTick(sampler, kTeleopEnabled, kStartUs);
    ASSERT_TRUE(a.sent);
    const Tick b = RunTick(sampler, kTeleopDisabled, kStartUs + kPeriodUs,
                           /*socket_open=*/reverted);
    if (reverted) {
      ASSERT_TRUE(b.sent);
      sampler.RevertSample();
    } else {
      ASSERT_FALSE(b.sent);
    }
    const uint64_t again_us = kStartUs + 2 * kPeriodUs;
    const Tick again = RunTick(sampler, kTeleopEnabled, again_us);
    ASSERT_TRUE(again.sent) << "the new generation waited";
    EXPECT_EQ(again.packet.mode_since_us, again_us);
    EXPECT_GT(again.packet.mode_since_us, a.packet.mode_since_us);
  }
}

}  // namespace
}  // namespace talos::driver_station
