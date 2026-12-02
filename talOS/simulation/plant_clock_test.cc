#include "talOS/simulation/plant_clock.h"

#include <gtest/gtest.h>

#include <array>
#include <string>

#include "talOS/hardware/sim_physics.h"

namespace talos::simulation {
namespace {

// REQ-DEV-37: both simulators print the plant's clock as one line of
// key=value fields, so one reader of a session's output parses either: the
// microsecond counts as seconds to the millisecond and a tick count past
// 32 bits printed whole.
TEST(PlantClock, FormatsTheFieldsBothGatewaysPrint) {
  hardware::sim::PhysicsSimBackend::PlantTime time;
  time.stepped_us = 9'920'000;
  time.dropped_us = 15'400;
  time.dropped_ticks = 5'000'000'000;
  std::array<char, 96> line{};
  const int length = FormatPlantClock(line, time);
  const std::string expected =
      "stepped_s=9.920 dropped_s=0.015 dropped_ticks=5000000000";
  EXPECT_EQ(std::string(line.data()), expected);
  EXPECT_EQ(length, static_cast<int>(expected.size()));
}

}  // namespace
}  // namespace talos::simulation
