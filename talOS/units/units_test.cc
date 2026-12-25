#include "talOS/units/units.h"

#include <gtest/gtest.h>

#include <type_traits>

namespace talos {
namespace {

using namespace talos::units::literals;

// Zero cost: a quantity is passed and stored exactly like the double it holds.
static_assert(sizeof(units::turn_t) == sizeof(double));
static_assert(std::is_trivially_copyable_v<units::turn_t>);

// The mistakes units exist to stop. REQ-DEV-61
static_assert(std::is_convertible_v<units::degree_t, units::turn_t>);
static_assert(!std::is_convertible_v<double, units::turn_t>);
static_assert(!std::is_convertible_v<units::volt_t, units::turn_t>);
static_assert(!std::is_convertible_v<units::turns_per_second_t, units::turn_t>);
static_assert(!std::is_convertible_v<units::meter_t, units::turn_t>);

TEST(Units, ConvertToWhatTheMotorTakes) {
  constexpr double kTolerance = 1e-12;
  EXPECT_NEAR(units::turn_t{45_deg}.value(), 0.125, kTolerance);
  EXPECT_NEAR(units::turns_per_second_t{3000_rpm}.value(), 50.0, kTolerance);
  EXPECT_NEAR(units::meter_t{10_in}.value(), 0.254, kTolerance);
}

}  // namespace
}  // namespace talos
