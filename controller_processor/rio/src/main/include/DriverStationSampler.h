#pragma once

#include "driver_station/sampler.h"

namespace talos::rio {

// The RoboRIO loop's Driver Station generations and packet cadence
// (Robot.cpp) are driver_station::Sampler (talOS/driver_station/sampler.h),
// the one sim_gateway runs.
using DriverStationSampler = driver_station::Sampler;

}  // namespace talos::rio
