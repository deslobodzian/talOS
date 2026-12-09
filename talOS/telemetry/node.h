#pragma once

#include <cstdint>
#include <iostream>
#include <memory>
#include <random>
#include <string_view>
#include <vector>

#include "talOS/node/node.h"
#include "talOS/telemetry/channels.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/wire.h"

namespace talos::telemetry {

// How the telemetry node opens its byte topic. The stream is for viewers,
// not a record (each node's event log is), so it overwrites: a stalled or
// stopped reader is lapped and counts the frames it missed, and never makes
// the writer refuse frames for every other reader.
inline constexpr BytePublishOptions kTopicOptions{
    .slots = telemetry_wire::slot_count,
    .drop_newest = false,
    .external = true};

// The largest `stale_timeout_us`: config load's longest command_timeout_us.
inline constexpr std::int64_t kMaxStaleTimeoutUs = 500'000;

namespace telemetry_test {
class FixedStreamId;  // tests/golden_test.cc
}  // namespace telemetry_test

class Telemetry {
 public:
  explicit Telemetry(Node& node);
  ~Telemetry();

  Telemetry(const Telemetry&) = delete;
  Telemetry& operator=(const Telemetry&) = delete;
  Telemetry(Telemetry&&) noexcept;
  Telemetry& operator=(Telemetry&&) noexcept;

  std::uint64_t stream_id() const { return stream_id_; }
  std::uint32_t dictionary_id() const;
  const std::vector<ChannelDef>& dictionary() const;

  void update();

 private:
  // The golden test's seam: it replaces stream_id_, drawn at random during
  // construction, before the first update(), so the stream the node publishes
  // is the same bytes on every run (testdata/golden/node_stream.bin). Nothing
  // else changes it.
  friend class telemetry_test::FixedStreamId;

  // Construction-only: per-process stream_id drawn once in Telemetry's
  // constructor, never in update().
  static std::uint64_t RandomStreamId() {
    constexpr unsigned kHighWordShiftBits = 32;
    std::random_device device;
    const std::uint64_t id =
        (static_cast<std::uint64_t>(device()) << kHighWordShiftBits) | device();
    return id != 0 ? id : 1;
  }

  // Construction-only: prints the formatted channel/page budget once in
  // Telemetry's constructor (and --describe-only), never in update().
  static void ReportPages(std::string_view summary) {
    if (!summary.empty()) std::cerr << summary;
  }

  struct Impl;

  std::uint64_t stream_id_{0};
  std::unique_ptr<Impl> impl_;
};

}  // namespace talos::telemetry
