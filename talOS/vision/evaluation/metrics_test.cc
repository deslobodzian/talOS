// The tracking statistics recording_eval reports: an id switch is counted
// only between detections of one physical tag, a dropout only while the tag
// was in view on both sides, and jitter excludes constant-velocity motion.

#include "talOS/vision/evaluation/metrics.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace talos::vision::evaluation {
namespace {

TEST(MetricsTest, IdSwitchNeedsTheSameTagNotAnotherTagNearby) {
  const std::vector<TagSighting> before{{3, {100, 100}, 40},
                                        {4, {300, 100}, 40}};
  // Tag 3 moved 15 px (under half its side) and decoded as 5: one switch.
  // Tag 4 moved 30 px, beyond half its side: not associated, not a switch.
  const std::vector<TagSighting> after{{5, {115, 100}, 40},
                                       {9, {330, 100}, 40}};
  EXPECT_EQ(CountIdSwitches(before, after), 1);
  // Two tags crossing in one frame: each associates with its nearer self.
  const std::vector<TagSighting> crossing{{4, {290, 100}, 40},
                                          {3, {105, 100}, 40}};
  EXPECT_EQ(CountIdSwitches(before, crossing), 0);
}

// The association radius is half the smaller of the two sides, and a centre
// exactly on it is inside (`distance <= radius`). Each row moves tag 3 by a
// distance an ulp either side of, or exactly on, the 20 px radius that sides
// 40 and 60 give, and decodes it as 5: associated rows are one switch.
TEST(MetricsTest, IdSwitchRadiusIsHalfTheSmallerSideInclusive) {
  const double on = 20.0;
  const double above = std::nextafter(on, 1e9);
  const double below = std::nextafter(on, 0.0);
  struct Row {
    const char* name;
    double distance_px;
    double previous_side_px;
    double current_side_px;
    int switches;
  };
  for (const Row& row : {
           Row{"just inside", below, 40, 60, 1},
           Row{"on the radius", on, 40, 60, 1},
           Row{"just outside", above, 40, 60, 0},
           // The smaller side is the current one: still 20 px.
           Row{"just outside, smaller side now", above, 60, 40, 0},
           // Squared distance against the radius would put 4.5 outside 5.
           Row{"well inside a small tag", 4.5, 10, 10, 1},
       }) {
    SCOPED_TRACE(row.name);
    const std::vector<TagSighting> before{{3, {0, 0}, row.previous_side_px}};
    const std::vector<TagSighting> after{
        {5, {row.distance_px, 0}, row.current_side_px}};
    EXPECT_EQ(CountIdSwitches(before, after), row.switches)
        << "distance " << row.distance_px;
  }
}

TEST(MetricsTest, DropoutIsAGapBetweenSightingsNotEntryOrExit) {
  EXPECT_EQ(LongestDropout({false, false, true, false, false, false, true, true,
                            false, true, false, false, false, false}),
            3u);
  EXPECT_EQ(LongestDropout({false, true, true, false}), 0u);
}

TEST(MetricsTest, JitterIgnoresConstantVelocityAndSkipsGaps) {
  using V = Eigen::Matrix<double, 1, 1>;
  std::vector<std::optional<V>> track;
  track.reserve(9);
  // Constant velocity with +-1 alternating noise: residual 1, 2, 2, ...
  for (int i = 0; i < 6; ++i) track.push_back(V(10.0 * i + (i % 2 ? 1 : -1)));
  track.push_back(std::nullopt);  // a dropout ends the run
  track.push_back(V(1000.0));
  track.push_back(V(-1000.0));
  const auto jitter = SecondDifferenceJitter<1>(track);
  EXPECT_EQ(jitter.samples, 4u);
  EXPECT_DOUBLE_EQ(jitter.rms_per_axis, 2.0);
}

// The per-axis RMS divides the summed squared residual by every scalar in it,
// axes times samples (no N - 1 correction), and sigma_estimate removes the
// 1.5 sigma^2 variance of a midpoint residual. A 3-axis track of four samples
// has two residuals: (2, 4, 4) - (0, 0, 0) at sample 1 and
// (0, 0, 0) - (1, 2, 2) at sample 2, squared norms 36 and 9, sum 45. So
// rms = sqrt(45 / 6) = sqrt(7.5) and sigma = sqrt(7.5 / 1.5) = sqrt(5).
// Dividing by samples alone gives sqrt(22.5), by axes times (samples - 1)
// sqrt(15), and an rms left unscaled sigma = sqrt(7.5).
TEST(MetricsTest, JitterRmsAveragesOverAxesAndSamplesAndSigmaRemovesMidpoint) {
  using V = Eigen::Matrix<double, 3, 1>;
  const std::vector<std::optional<V>> track{V(0, 0, 0), V(2, 4, 4), V(0, 0, 0),
                                            V(0, 0, 0)};
  const auto jitter = SecondDifferenceJitter<3>(track);
  EXPECT_EQ(jitter.samples, 2u);
  EXPECT_DOUBLE_EQ(jitter.rms_per_axis, std::sqrt(7.5));
  EXPECT_DOUBLE_EQ(jitter.sigma_estimate, std::sqrt(5.0));
}

TEST(MetricsTest, QuantileFiltersNaNElementsAndRejectsNonFiniteQ) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(Quantile({nan, 3.0, nan, 1.0, 2.0}, 0.5), 2.0);
  EXPECT_DOUBLE_EQ(Quantile({nan, 10.0, nan}, 0.5), 10.0);
  EXPECT_TRUE(std::isnan(Quantile({nan, nan}, 0.5)));
  EXPECT_TRUE(std::isnan(Quantile({1.0, 2.0, 3.0}, nan)));
  EXPECT_TRUE(std::isnan(Quantile({1.0, 2.0, 3.0}, inf)));
  EXPECT_TRUE(std::isnan(Quantile({1.0, 2.0, 3.0}, -inf)));
}

TEST(MetricsTest, SeededNonFiniteAndHostileInputsStaySafe) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<TagSighting> prev{{1, {nan, 100.0}, 40.0},
                                      {2, {100.0, 100.0}, -5.0},
                                      {3, {inf, -inf}, 20.0}};
  const std::vector<TagSighting> curr{{4, {100.0, 100.0}, nan},
                                      {5, {100.0, 100.0}, 10.0}};
  EXPECT_GE(CountIdSwitches(prev, curr), 0);
  EXPECT_EQ(LongestDropout({}), 0u);
  EXPECT_EQ(LongestDropout({false, false}), 0u);

  using V = Eigen::Matrix<double, 2, 1>;
  const std::vector<std::optional<V>> track{
      V(0.0, 0.0), V(nan, 1.0), V(inf, 2.0), std::nullopt, V(1.0, 1.0)};
  const auto jitter = SecondDifferenceJitter<2>(track);
  EXPECT_EQ(jitter.samples, 1u);
  EXPECT_TRUE(std::isnan(jitter.rms_per_axis));
}

}  // namespace
}  // namespace talos::vision::evaluation
