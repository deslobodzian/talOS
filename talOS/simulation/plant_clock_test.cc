#include "talOS/simulation/plant_clock.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>

#include "talOS/hardware/sim_physics.h"

namespace talos::simulation {
namespace {

// The line's space-separated key=value fields, as a reader of a session's
// output splits them.
std::map<std::string, std::string> Fields(const std::string& line) {
  std::map<std::string, std::string> fields;
  std::istringstream words{line};
  std::string word;
  while (words >> word) {
    const auto eq = word.find('=');
    EXPECT_NE(eq, std::string::npos) << line;
    EXPECT_TRUE(fields.emplace(word.substr(0, eq), word.substr(eq + 1)).second)
        << line;
  }
  return fields;
}

// The buffer both gateways format the clock into.
constexpr std::size_t kCallerBuffer = 96;

// REQ-DEV-37: both simulators print the plant's clock as one line of
// key=value fields, so one reader of a session's output parses either: the
// microsecond counts as seconds to the millisecond and a tick count past
// 32 bits printed whole, the whole line fitting the gateways' buffer even
// at every count's maximum.
TEST(PlantClock, FormatsTheFieldsBothGatewaysPrint) {
  hardware::sim::PhysicsSimBackend::PlantTime time;
  time.stepped_us = 9'920'000;
  time.dropped_us = 15'400;
  time.dropped_ticks = 5'000'000'000;
  std::array<char, kCallerBuffer> line{};
  const int length = FormatPlantClock(line, time);
  ASSERT_GT(length, 0);
  EXPECT_EQ(static_cast<std::size_t>(length), std::string(line.data()).size());
  EXPECT_EQ(Fields(line.data()), (std::map<std::string, std::string>{
                                     {"stepped_s", "9.920"},
                                     {"dropped_s", "0.015"},
                                     {"dropped_ticks", "5000000000"}}));

  constexpr auto kMax = std::numeric_limits<std::uint64_t>::max();
  time.stepped_us = kMax;
  time.dropped_us = kMax;
  time.dropped_ticks = kMax;
  const int widest = FormatPlantClock(line, time);
  EXPECT_LT(widest, static_cast<int>(kCallerBuffer)) << line.data();
  EXPECT_EQ(Fields(line.data()).at("dropped_ticks"), std::to_string(kMax));
}

}  // namespace
}  // namespace talos::simulation
