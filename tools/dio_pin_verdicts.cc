// Prints the RoboRIO pin rule Validate holds every configuration to, from
// talOS/hardware/config.h itself: `max_dio N` (kMaxDioChannel), then one
// `pwm dio` line per PWM channel 0..19, the channels Validate accepts
// (MxpPwmSharedDio; -1 for a header channel, which holds no DIO pin).
// //tools:new_subsystem_pins_test compares it with new_subsystem's copy, so
// the copy cannot drift from config.h.

#include <iostream>

#include "talOS/hardware/config.h"

int main() {
  std::cout << "max_dio " << talos::hardware::kMaxDioChannel << '\n';
  for (int pwm = 0; pwm <= 19; ++pwm) {
    std::cout << pwm << ' ' << talos::hardware::MxpPwmSharedDio(pwm) << '\n';
  }
  return 0;
}
