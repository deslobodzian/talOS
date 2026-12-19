#include "talOS/devices/tuning.h"

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeinfo>
#include <vector>

#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/node/access.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos {
namespace {

constexpr std::uint64_t kFnv1aOffsetBasis = 0xcbf29ce484222325ull;
constexpr std::uint64_t kFnv1aPrime = 0x100000001b3ull;

void FeedFnv(std::uint64_t& hash, std::string_view text) noexcept {
  for (const unsigned char ch : text) {
    hash ^= ch;
    hash *= kFnv1aPrime;
  }
}

void ValidateBounds(const Node& node, std::string_view key, double value,
                    double min_value, double max_value) {
  if (!std::isfinite(min_value) || !std::isfinite(max_value) ||
      min_value > max_value) {
    throw std::invalid_argument(std::string{node.name()} + ": TunableDouble '" +
                                std::string{key} +
                                "' requires finite min_value <= max_value");
  }
  if (!std::isfinite(value) || value < min_value || value > max_value) {
    throw std::invalid_argument(std::string{node.name()} + ": TunableDouble '" +
                                std::string{key} +
                                "' initial value must be finite and within "
                                "[min_value, max_value]");
  }
}

}  // namespace

std::uint64_t TuningParamHash(std::string_view subsystem,
                              std::string_view key) noexcept {
  std::uint64_t hash = kFnv1aOffsetBasis;
  FeedFnv(hash, subsystem);
  FeedFnv(hash, ".");
  FeedFnv(hash, key);
  return hash;
}

namespace detail {

class TuningLink {
 public:
  struct Entry {
    std::uint64_t hash{0};
    double saved{0.0};
    double current{0.0};
    double min_value{0.0};
    double max_value{0.0};
  };

  explicit TuningLink(Node& node)
      : node_{node}, hw_{node.extension<HardwareLink>()} {
    sub_ = node.subscribe<::tuning::ParamTuningCommand>(
        ::tuning::topics::kParamCommand,
        [this](const ::tuning::ParamTuningCommand& cmd) { OnCommand(cmd); },
        Wake::kAtDrain, SubscribeOptions{.optional = true});
  }

  std::size_t Add(std::string_view key, double initial, double min_value,
                  double max_value) {
    NodeAccess::require_loop_thread(node_, "TunableDouble");
    NodeAccess::check_open(node_, "TunableDouble");
    ValidateBounds(node_, key, initial, min_value, max_value);
    const std::uint64_t hash = TuningParamHash(node_.name(), key);
    for (const auto& existing : entries_) {
      if (existing.hash == hash) {
        throw std::invalid_argument(std::string{node_.name()} +
                                    ": duplicate TunableDouble key '" +
                                    std::string{key} + "'");
      }
    }
    entries_.push_back(Entry{.hash = hash,
                             .saved = initial,
                             .current = initial,
                             .min_value = min_value,
                             .max_value = max_value});
    return entries_.size() - 1;
  }

  const Entry& At(std::size_t index) const { return entries_.at(index); }

 private:
  void OnCommand(const ::tuning::ParamTuningCommand& cmd) noexcept {
    // Fail closed unless hardware state is fresh and raw kEnabled is clear
    // (REQ-SAFE-49).
    if (!hw_.fresh() || detail::HardwareAccess::raw_enabled(hw_)) return;
    for (auto& entry : entries_) {
      if (entry.hash != cmd.key_id()) continue;
      if (cmd.reset_to_saved()) {
        entry.current = entry.saved;
      } else if (std::isfinite(cmd.value_ratio()) &&
                 cmd.value_ratio() >= entry.min_value &&
                 cmd.value_ratio() <= entry.max_value) {
        entry.current = cmd.value_ratio();
      }
      return;
    }
  }

  Node& node_;
  HardwareLink& hw_;
  Subscription<::tuning::ParamTuningCommand> sub_;
  std::vector<Entry> entries_;
};

}  // namespace detail

namespace {

detail::TuningLink* LinkFor(Node& node) {
  detail::NodeAccess::require_loop_thread(node, "TunableDouble");
  detail::NodeAccess::check_open(node, "TunableDouble");
  return &node.extension<detail::TuningLink>();
}

const detail::TuningLink& RequireTuningLink(const detail::TuningLink* link) {
  if (link == nullptr) {
    throw std::logic_error("TunableDouble handle is not bound to a Node");
  }
  return *link;
}

}  // namespace

TunableDouble::TunableDouble(Node& node, std::string_view key, double min_value,
                             double max_value)
    : link_{LinkFor(node)},
      index_{link_->Add(key, node.param<double>(key), min_value, max_value)} {}

TunableDouble::TunableDouble(Node& node, std::string_view key, double fallback,
                             double min_value, double max_value)
    : link_{LinkFor(node)},
      index_{link_->Add(key, node.param<double>(key, fallback), min_value,
                        max_value)} {}

double TunableDouble::value() const {
  return RequireTuningLink(link_).At(index_).current;
}

double TunableDouble::saved_value() const {
  return RequireTuningLink(link_).At(index_).saved;
}

double TunableDouble::min_value() const {
  return RequireTuningLink(link_).At(index_).min_value;
}

double TunableDouble::max_value() const {
  return RequireTuningLink(link_).At(index_).max_value;
}

bool TunableDouble::modified() const {
  const auto& e = RequireTuningLink(link_).At(index_);
  return e.current != e.saved;
}

std::uint64_t TunableDouble::key_hash() const {
  return RequireTuningLink(link_).At(index_).hash;
}

}  // namespace talos
