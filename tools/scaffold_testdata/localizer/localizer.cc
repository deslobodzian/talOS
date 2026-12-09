#include "localizer/localizer.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "localizer/topics.h"

namespace localizer {
namespace {

constexpr std::int64_t kDefaultObservationTimeoutUs = 500'000;

bool Usable(const geometry::PoseObservation& o) {
  for (const double v : {o.pose().x_m(), o.pose().y_m(), o.pose().yaw_rad(),
                         o.x_std_m(), o.y_std_m(), o.yaw_std_rad()}) {
    if (!std::isfinite(v)) return false;
  }
  return o.valid() && o.sample_time_ns() > 0 && o.x_std_m() > 0 &&
         o.y_std_m() > 0 && o.yaw_std_rad() > 0;
}

}  // namespace

Localizer::Localizer(talos::Node& node)
    : node_{node},
      timeout_{std::chrono::microseconds{node.param<std::int64_t>(
          "observation_timeout_us", kDefaultObservationTimeoutUs)}},
      state_{node.publish<State>(topics::kState)} {
  if (timeout_ <= talos::Duration::zero()) {
    throw std::invalid_argument(
        "localizer: observation_timeout_us must be positive");
  }
  const auto names = node.param<std::vector<std::string>>("cameras");
  pending_.resize(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    // The callback sees every observation in sequence. Only update() reads
    // the queue, so kAtDrain delivers them at the drain before update()
    // instead of waking the node for each camera frame.
    cameras_.push_back(node.subscribe<Observation>(
        "/" + names[i] + "/state",
        [this, i](const Observation& o) { Queue(i, o); }, talos::Wake::kAtDrain,
        {.optional = true}));
  }
}

void Localizer::Queue(std::size_t camera, const Observation& o) {
  Pending& queue = pending_[camera];
  if (queue.count == kMaxPendingObservations) {  // drop the oldest
    queue.head = (queue.head + 1) % kMaxPendingObservations;
    --queue.count;
    ++rejected_;
  }
  queue.slots[(queue.head + queue.count) % kMaxPendingObservations] = o;
  ++queue.count;
}

void Localizer::update() {
  std::optional<Observation> best;
  for (Pending& queue : pending_) {
    for (std::size_t k = 0; k < queue.count; ++k) {  // each counts once
      const Observation& o =
          queue.slots[(queue.head + k) % kMaxPendingObservations];
      if (!Usable(o)) {
        ++rejected_;
        continue;
      }
      ++accepted_;
      if (!best.has_value() ||
          o.x_std_m() + o.y_std_m() < best->x_std_m() + best->y_std_m()) {
        best = o;
      }
    }
    queue.count = 0;
  }
  if (best.has_value()) {
    pose_ = best->pose();
    sample_time_ns_ = best->sample_time_ns();
    last_accepted_ = node_.now();
  }
  const bool valid =
      last_accepted_.has_value() && node_.now() - *last_accepted_ <= timeout_;
  state_.send(State{sample_time_ns_, pose_, geometry::Twist2d{}, valid, false,
                    accepted_, rejected_});
}

}  // namespace localizer
