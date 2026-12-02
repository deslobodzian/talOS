#include "talOS/process/host_qualification.h"

#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <stdexcept>
#include <stop_token>
#include <vector>

namespace talos::process {
namespace {

TEST(HostQualificationTest, ComputePercentilesRejectsEmptyInput) {
  EXPECT_THROW(static_cast<void>(ComputePercentiles({})),
               std::invalid_argument);
}

TEST(HostQualificationTest, ComputePercentilesHandlesSingleElement) {
  const DurationPercentiles p = ComputePercentiles({42'500});
  EXPECT_DOUBLE_EQ(p.p50_us, 42.5);
  EXPECT_DOUBLE_EQ(p.p95_us, 42.5);
  EXPECT_DOUBLE_EQ(p.p99_us, 42.5);
  EXPECT_DOUBLE_EQ(p.max_us, 42.5);
}

TEST(HostQualificationTest, ComputePercentilesSortsAndComputesNearestRank) {
  std::vector<std::int64_t> samples;
  samples.reserve(100);
  // Reverse order to prove ComputePercentiles sorts before indexing.
  for (std::int64_t i = 100; i >= 1; --i) {
    samples.push_back(i * 1'000);
  }
  const DurationPercentiles p = ComputePercentiles(std::move(samples));
  EXPECT_DOUBLE_EQ(p.p50_us, 50.0);
  EXPECT_DOUBLE_EQ(p.p95_us, 95.0);
  EXPECT_DOUBLE_EQ(p.p99_us, 99.0);
  EXPECT_DOUBLE_EQ(p.max_us, 100.0);
}

// REQ-RT-07, REQ-OPS-31: a timed test calls its host qualified on
// StallMeter's word, so the meter must have measured before Stop() returns.
// The loop is handed a stop already requested, as when Stop() wins the race
// with the meter thread's start, which a test of the threaded class could
// only hit by chance.
TEST(HostQualificationTest, StallMeterTakesOneSampleWhenStoppedBeforeTheFirst) {
  std::stop_source stopped;
  stopped.request_stop();
  std::atomic<std::int64_t> worst_us{0};
  std::atomic<std::uint64_t> samples{0};
  detail::MeasureSleepOverruns(stopped.get_token(), worst_us, samples);
  EXPECT_EQ(samples.load(), 1u);
}

}  // namespace
}  // namespace talos::process
