#include "talOS/systemcore/can_bus_status.h"

#include <gtest/gtest.h>

#include <limits>

namespace talos::systemcore {
namespace {

// REQ-SAFE-11, REQ-DEV-34
TEST(CanBusStatusTrackerTest, ConvertsOkReadingAndClampsUtilization) {
  CanBusStatusTracker tracker;
  const auto sample = tracker.Update(0, RawCanBusReading{
                                            .ok = true,
                                            .utilization_frac = 0.42f,
                                            .bus_off_count = 1,
                                            .transmit_buffer_full_count = 2,
                                            .receive_error_count = 3,
                                            .transmit_error_count = 4,
                                        });
  EXPECT_EQ(sample.read_state, hardware::CanBusReadState::kOk);
  EXPECT_FLOAT_EQ(sample.utilization_frac, 0.42f);
  EXPECT_EQ(sample.bus_off_count, 1u);
  EXPECT_EQ(sample.transmit_buffer_full_count, 2u);
  EXPECT_EQ(sample.read_failure_count, 0u);
  EXPECT_EQ(sample.receive_error_count, 3u);
  EXPECT_EQ(sample.transmit_error_count, 4u);

  const auto clamped = tracker.Update(0, RawCanBusReading{
                                             .ok = true,
                                             .utilization_frac = 1.25f,
                                         });
  EXPECT_EQ(clamped.read_state, hardware::CanBusReadState::kOk);
  EXPECT_FLOAT_EQ(clamped.utilization_frac, 1.0f);
}

// REQ-SAFE-11, REQ-DEV-34
TEST(CanBusStatusTrackerTest,
     TransitionsFailedToOkToStaleAndTracksReadFailureCounts) {
  CanBusStatusTracker tracker;

  // First read fails -> kFailed with read_failure_count = 1.
  const auto first_fail = tracker.Update(0, RawCanBusReading{.ok = false});
  EXPECT_EQ(first_fail.read_state, hardware::CanBusReadState::kFailed);
  EXPECT_FLOAT_EQ(first_fail.utilization_frac, 0.0f);
  EXPECT_EQ(first_fail.read_failure_count, 1u);

  // Subsequent OK read preserves cumulative read_failure_count.
  const auto ok = tracker.Update(0, RawCanBusReading{
                                        .ok = true,
                                        .utilization_frac = 0.31f,
                                        .bus_off_count = 2,
                                        .receive_error_count = 7,
                                    });
  EXPECT_EQ(ok.read_state, hardware::CanBusReadState::kOk);
  EXPECT_FLOAT_EQ(ok.utilization_frac, 0.31f);
  EXPECT_EQ(ok.bus_off_count, 2u);
  EXPECT_EQ(ok.receive_error_count, 7u);
  EXPECT_EQ(ok.read_failure_count, 1u);

  // Non-finite utilization after a good read transitions to kStale while
  // preserving last known counters and incrementing read_failure_count.
  const auto stale = tracker.Update(
      0, RawCanBusReading{
             .ok = true,
             .utilization_frac = std::numeric_limits<float>::quiet_NaN(),
         });
  EXPECT_EQ(stale.read_state, hardware::CanBusReadState::kStale);
  EXPECT_FLOAT_EQ(stale.utilization_frac, 0.31f);
  EXPECT_EQ(stale.bus_off_count, 2u);
  EXPECT_EQ(stale.receive_error_count, 7u);
  EXPECT_EQ(stale.read_failure_count, 2u);

  // Negative utilization fails closed rather than clamping silently.
  const auto neg = tracker.Update(0, RawCanBusReading{
                                         .ok = true,
                                         .utilization_frac = -0.1f,
                                     });
  EXPECT_EQ(neg.read_state, hardware::CanBusReadState::kStale);
  EXPECT_EQ(neg.read_failure_count, 3u);

  // Out-of-range slot returns empty kNone safely.
  const auto oob = tracker.Update(hardware::kMaxCanBuses,
                                  RawCanBusReading{.ok = true, .utilization_frac = 0.5f});
  EXPECT_EQ(oob.read_state, hardware::CanBusReadState::kNone);

  // Reset clears failure counters and prior samples.
  tracker.Reset();
  const auto post_reset = tracker.Update(0, RawCanBusReading{.ok = false});
  EXPECT_EQ(post_reset.read_state, hardware::CanBusReadState::kFailed);
  EXPECT_EQ(post_reset.read_failure_count, 1u);
}

}  // namespace
}  // namespace talos::systemcore
