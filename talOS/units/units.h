#pragma once

// WPILib's units library (wpi::units), the one Phoenix 6 uses, as talos::units.
//
//   using namespace talos::units::literals;
//   arm_.set_goal(45_deg);           // converted to mechanism rotations
//   flywheel_.set_goal(3000_rpm);    // converted to rotations/s
//   elevator_.set_goal(0.6_m);       // through travel_per_rot_m
//   arm_.set_goal(3_V);              // does not compile
//
// Each quantity is one double, converted at compile time. `x.value()` is the
// number in x's own unit; name the unit to read another:
// `talos::units::degree_t{arm_.position()}.value()`.

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

namespace talos {
namespace units = ::wpi::units;
}  // namespace talos
