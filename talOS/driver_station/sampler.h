#pragma once

// A controller processor's Driver Station generations and packet cadence,
// apart from its socket and the encoding so tests can drive it tick by tick.
// The RoboRIO program's loop (SocketLinkTick.h) and sim_gateway run it;
// header only and free of other talOS dependencies, so the RoboRIO program's
// GradleRIO build compiles it.
//
// Every tick observes the flags the gateway is enabled from, socket open or
// not, so a mode generation (ModeTracker) starts on the tick that first sees
// a new mode, and a companion link that drops and returns in the same mode
// keeps its generation. A packet goes out on a tick whose socket is open when
// the mode or its generation differs from the last packet's, or
// kSamplePeriodUs after the last packet: the Driver Station produces new data
// at 50 Hz, so a packet every hardware tick would only repeat it.

#include <cstdint>

#include "driver_station.h"

namespace talos::driver_station {

class Sampler {
 public:
  // Every tick, before anything else reads the mode: the flags of the tick's
  // Driver Station view.
  void Observe(uint32_t flags, uint64_t now_us) {
    mode_.Observe(flags, now_us);
  }

  // After the tick's own sends: true when a packet goes out this tick, with
  // `packet` set to `view` sampled at `now_us`, stamped with the mode
  // generation and carrying `boot_id` (the gateway's, as its State). False,
  // and nothing recorded, when the socket is closed or no packet is due.
  bool Sample(const DriverStationData& view, uint64_t now_us, uint64_t boot_id,
              bool socket_open, DriverStationData& packet) {
    if (!socket_open) return false;
    // Stamp a candidate copy first so a new generation (an A -> B -> A bounce
    // within kSamplePeriodUs whose B was reverted or came while the socket
    // was closed) goes out at once even though its ModeKey matches the last
    // packet's.
    DriverStationData candidate = view;
    candidate.sample_time_us = now_us;
    mode_.Stamp(candidate);
    const uint32_t mode = ModeKey(candidate.fms.flags);
    const uint64_t generation = candidate.mode_since_us;
    const bool sample_due =
        !has_sent_ || (now_us >= last_sample_us_ &&
                       now_us - last_sample_us_ >= kSamplePeriodUs);
    if (mode == last_mode_ && generation == last_generation_ && !sample_due) {
      return false;
    }
    prev_has_sent_ = has_sent_;
    prev_sample_us_ = last_sample_us_;
    prev_mode_ = last_mode_;
    prev_generation_ = last_generation_;
    has_sent_ = true;
    last_sample_us_ = now_us;
    last_mode_ = mode;
    last_generation_ = generation;
    // The same boot id as the program's State: a consumer orders packets
    // within one boot and starts over on a new one.
    candidate.boot_id = boot_id;
    packet = candidate;
    return true;
  }

  // Undoes the cadence bookkeeping of the immediately preceding Sample() when
  // encoding or sending its packet failed, so the next tick with an open
  // socket retries at once (with the generation it observed).
  void RevertSample() {
    has_sent_ = prev_has_sent_;
    last_sample_us_ = prev_sample_us_;
    last_mode_ = prev_mode_;
    last_generation_ = prev_generation_;
  }

 private:
  ModeTracker mode_;
  bool has_sent_{false};
  uint64_t last_sample_us_{0};
  // The mode (ModeKey) and generation (mode_since_us) of the last packet sent.
  uint32_t last_mode_{0};
  uint64_t last_generation_{0};
  bool prev_has_sent_{false};
  uint64_t prev_sample_us_{0};
  uint32_t prev_mode_{0};
  uint64_t prev_generation_{0};
};

}  // namespace talos::driver_station
