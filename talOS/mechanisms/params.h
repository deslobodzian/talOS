#pragma once

// Shared pieces of the mechanism building blocks: a parameter reader scoped to
// one mechanism's table, the motor's own config, and a time debounce.
// Construction-time helpers allocate; nothing here allocates once
// constructed.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/hardware/config.h"
#include "talOS/node/node.h"

namespace talos::mechanisms {

// Reads `<name>.<key>` from the owning subsystem's table: a `[<name>]` table
// in a subsystem file, `[subsystems.<sub>.<name>]` in a single-file config.
// Errors name the node and the full key.
class Params {
 public:
  Params(const Node& node, std::string_view name) : node_{&node}, name_{name} {}

  std::string key(std::string_view key) const {
    std::string full{name_};
    full += '.';
    full += key;
    return full;
  }

  template <class T>
  T get(std::string_view k) const {
    return node_->param<T>(key(k));
  }
  template <class T>
  T get(std::string_view k, T fallback) const {
    return node_->param<T>(key(k), std::move(fallback));
  }

  // A finite number, required or with a fallback.
  double number(std::string_view k) const {
    return finite(k, node_->param<double>(key(k)));
  }
  double number(std::string_view k, double fallback) const {
    return finite(k, node_->param<double>(key(k), fallback));
  }
  // A finite number > 0.
  double positive(std::string_view k) const {
    const double value = number(k);
    if (!(value > 0)) fail(k, "must be > 0");
    return value;
  }
  double positive(std::string_view k, double fallback) const {
    const double value = number(k, fallback);
    if (!(value > 0)) fail(k, "must be > 0");
    return value;
  }
  // An optional finite number: nullopt when the key is absent.
  std::optional<double> optional_number(std::string_view k) const {
    const std::optional<double> value =
        detail::NodeDetail::find_double(*node_, key(k));
    if (!value) return std::nullopt;
    return finite(k, *value);
  }
  // A limit: any number but NaN, so +-inf (the fallback for "none") passes.
  double limit(std::string_view k, double fallback) const {
    const double value = node_->param<double>(key(k), fallback);
    if (std::isnan(value)) fail(k, "must be a number");
    return value;
  }
  // Integer microseconds >= 0, as a Duration.
  Duration micros(std::string_view k, std::int64_t fallback_us) const {
    return to_duration(k, node_->param<std::int64_t>(key(k), fallback_us));
  }
  Duration micros(std::string_view k) const {
    return to_duration(k, node_->param<std::int64_t>(key(k)));
  }

  [[noreturn]] void fail(std::string_view k, std::string_view why) const {
    throw std::invalid_argument(std::string{node_->name()} + ": " + key(k) +
                                " " + std::string{why});
  }

 private:
  double finite(std::string_view k, double value) const {
    if (!std::isfinite(value)) fail(k, "must be finite");
    return value;
  }
  Duration to_duration(std::string_view k, std::int64_t us) const {
    constexpr std::int64_t kMaxUs =
        std::chrono::duration_cast<std::chrono::microseconds>(Duration::max())
            .count();
    if (us < 0) fail(k, "must be >= 0");
    if (us > kMaxUs) fail(k, "is out of range");
    return std::chrono::microseconds{us};
  }

  const Node* node_;
  std::string name_;
};

// The [motors.<name>] config of this node's motor (what the devices layer
// clamps to and how its position frame behaves). Throws
// std::invalid_argument when the node owns no motor of that name.
inline const hardware::MotorConfig& MotorConfigOf(Node& node,
                                                  std::string_view name) {
  const config::RobotConfig& config = node.extension<HardwareLink>().config();
  const hardware::Devices* owned = config.GetDevices(std::string{node.name()});
  if (owned != nullptr) {
    for (const hardware::MotorConfig& motor : config.hardware.motors) {
      if (motor.name != name) continue;
      for (const auto id : owned->motors) {
        if (id == motor.id) return motor;
      }
    }
  }
  throw std::invalid_argument(std::string{node.name()} + ": no motor named '" +
                              std::string{name} + "' in [motors]");
}

// The longest time between two update() ticks of a mechanism that it counts
// as observed: two of the node's periods (one missed tick). A longer gap is a
// stalled node (a stopped process, an overrunning tick), during which the
// bridge's owner timeout, at least two periods in any config the loader
// accepts, may have sent the motor neutral while nothing here watched. A
// duration that permits an action (a homing push long enough, at goal, at
// speed, a piece present) counts no more than this of such a gap; one that
// stops or faults (a timeout, the stall fault) counts all of it, since a
// stall then only stops something early.
inline Duration ObservationGap(const Node& node) { return 2 * node.period(); }

// The bridge's owner timeout for this node (hardware::OwnerTimeoutUs, the
// bridge's own rule): through a gap between update() ticks no longer than
// this the bridge keeps the node's last demand; after a longer one it sends
// the motors neutral (and a held mechanism may sag) while nothing here
// watches. The gateway can still neutralize every output during a shorter
// gap, or with none (a merged command whose oldest observation reaches
// command_timeout_us: ARCHITECTURE.md "The tick"), which nothing here sees.
inline Duration OwnerTimeout(Node& node) {
  const auto period_us =
      std::chrono::duration_cast<std::chrono::microseconds>(node.period());
  return std::chrono::microseconds{hardware::OwnerTimeoutUs(
      static_cast<std::uint64_t>(period_us.count()),
      node.extension<HardwareLink>().config().hardware.command_timeout_us)};
}

// True once a condition has held continuously for `delay` (at once for a
// zero delay); false, and restarted, the moment it does not hold. Each
// update() adds the time since the previous one, at most `max_step`: a
// debounce that permits an action takes ObservationGap, so a stalled node's
// gap adds two periods however long it was, and ticks persistently that far
// apart still progress; one that faults takes Duration::max() and counts
// wall time.
class Debounce {
 public:
  Debounce() = default;
  Debounce(Duration delay, Duration max_step)
      : delay_{delay}, max_step_{max_step} {}

  bool update(bool condition, Time now) {
    if (!condition) {
      reset();
      return false;
    }
    if (last_ && now > *last_ && held_ < delay_) {
      held_ += std::min<Duration>(now - *last_, max_step_);
    }
    last_ = now;
    return held_ >= delay_;
  }
  void reset() {
    last_.reset();
    held_ = Duration::zero();
  }

 private:
  Duration delay_{};
  Duration max_step_{Duration::max()};
  std::optional<Time> last_;  // the previous update() while it held
  Duration held_{};           // counted since it began to hold
};

}  // namespace talos::mechanisms
