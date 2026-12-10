#include "frc/autonomous/action.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "nlohmann/json.hpp"

namespace frc::autonomous {
namespace {

constexpr bool IsAsciiAlphaNum(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9');
}

constexpr bool IsActionNameStart(char c) noexcept {
  return IsAsciiAlphaNum(c) || c == '_';
}

constexpr bool IsActionNameRest(char c) noexcept {
  return IsAsciiAlphaNum(c) || c == '_' || c == '.' || c == '-';
}

double ValidateTimeout(double default_timeout_s) {
  if (!std::isfinite(default_timeout_s) || default_timeout_s < 0.0) {
    throw std::invalid_argument(
        "autonomous: default_timeout_s must be finite and >= 0");
  }
  // Normalize -0.0 to +0.0 so manifest output stays canonical.
  return default_timeout_s == 0.0 ? 0.0 : default_timeout_s;
}

// Zero-allocation adapter bridging a single talos::DynamicActions entry onto
// AutoAction (REQ-RT-06).
class DynamicActionAdapter final : public AutoAction {
 public:
  DynamicActionAdapter(talos::DynamicActions* dynamic_actions,
                       std::size_t dynamic_index) noexcept
      : dynamic_actions_(dynamic_actions), dynamic_index_(dynamic_index) {}

  void Start(const ActionContext& /*ctx*/) override {
    (void)dynamic_actions_->send(dynamic_index_);
  }

  ActionStatus Step(const ActionContext& /*ctx*/) override {
    if (!dynamic_actions_->send(dynamic_index_)) {
      return ActionStatus::kFailed;
    }
    if (!dynamic_actions_->has_until(dynamic_index_)) {
      return ActionStatus::kSucceeded;
    }
    return dynamic_actions_->until_satisfied(dynamic_index_)
               ? ActionStatus::kSucceeded
               : ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& /*ctx*/) override {
    (void)dynamic_actions_->release_action(dynamic_index_);
  }

 private:
  talos::DynamicActions* dynamic_actions_;
  std::size_t dynamic_index_;
};

}  // namespace

bool IsValidActionName(std::string_view name) noexcept {
  if (name.empty() || name.size() > kMaxActionNameBytes) {
    return false;
  }
  if (!IsActionNameStart(name.front())) {
    return false;
  }
  for (std::size_t i = 1; i < name.size(); ++i) {
    if (!IsActionNameRest(name[i])) {
      return false;
    }
  }
  return true;
}

LambdaAction::LambdaAction(ActionStepFn on_step)
    : LambdaAction(ActionHook{}, std::move(on_step), ActionHook{}) {}

LambdaAction::LambdaAction(ActionHook on_start, ActionStepFn on_step,
                           ActionHook on_cancel)
    : on_start_(std::move(on_start)),
      on_step_(std::move(on_step)),
      on_cancel_(std::move(on_cancel)) {
  if (!on_step_) {
    throw std::invalid_argument(
        "autonomous: LambdaAction requires a non-null step callback");
  }
}

void LambdaAction::Start(const ActionContext& ctx) {
  if (on_start_) {
    on_start_(ctx);
  }
}

ActionStatus LambdaAction::Step(const ActionContext& ctx) {
  return on_step_(ctx);
}

void LambdaAction::Cancel(const ActionContext& ctx) {
  if (on_cancel_) {
    on_cancel_(ctx);
  }
}

ActionId ActionRegistry::Register(std::string_view name,
                                  std::string_view summary,
                                  std::unique_ptr<AutoAction> action,
                                  std::string_view subsystem,
                                  double default_timeout_s) {
  return RegisterInternal(name, summary, kActionSourceCpp, subsystem,
                          default_timeout_s, std::move(action));
}

ActionId ActionRegistry::RegisterDynamic(std::string_view name,
                                         std::string_view summary,
                                         talos::DynamicActions* dynamic_actions,
                                         std::size_t dynamic_index,
                                         std::string_view subsystem,
                                         double default_timeout_s) {
  if (dynamic_actions == nullptr) {
    throw std::invalid_argument(
        "autonomous: dynamic_actions pointer must not be null");
  }
  if (dynamic_index >= dynamic_actions->action_count()) {
    throw std::invalid_argument(
        "autonomous: dynamic_index " + std::to_string(dynamic_index) +
        " out of range for DynamicActions with " +
        std::to_string(dynamic_actions->action_count()) + " action(s)");
  }
  return RegisterInternal(
      name, summary, kActionSourceToml, subsystem, default_timeout_s,
      std::make_unique<DynamicActionAdapter>(dynamic_actions, dynamic_index));
}

void ActionRegistry::RegisterAllDynamic(
    talos::DynamicActions* dynamic_actions,
    std::span<const talos::DynamicActionSpec> specs, double default_timeout_s) {
  if (dynamic_actions == nullptr) {
    throw std::invalid_argument(
        "autonomous: dynamic_actions pointer must not be null");
  }
  const double normalized_timeout_s = ValidateTimeout(default_timeout_s);
  const std::size_t count = dynamic_actions->action_count();
  if (specs.size() != count) {
    throw std::invalid_argument(
        "autonomous: DynamicActionSpec count (" + std::to_string(specs.size()) +
        ") does not match DynamicActions::action_count() (" +
        std::to_string(count) + ")");
  }

  // Validate the full batch before mutating the registry so any failure leaves
  // the registry unchanged.
  std::set<std::string_view> batch_names;
  for (std::size_t i = 0; i < count; ++i) {
    const talos::DynamicActionSpec& spec = specs[i];
    if (!IsValidActionName(spec.name)) {
      throw std::invalid_argument("autonomous: invalid dynamic action name '" +
                                  spec.name + "'");
    }
    if (Contains(spec.name) || !batch_names.insert(spec.name).second) {
      throw std::invalid_argument(
          "autonomous: duplicate dynamic action name '" + spec.name + "'");
    }
    const auto found = dynamic_actions->find_action(spec.name);
    if (!found.has_value() || *found != i) {
      throw std::invalid_argument("autonomous: DynamicActionSpec[" +
                                  std::to_string(i) + "] ('" + spec.name +
                                  "') does not match DynamicActions index");
    }
  }

  metadata_.reserve(metadata_.size() + count);
  actions_.reserve(actions_.size() + count);
  for (std::size_t i = 0; i < count; ++i) {
    const talos::DynamicActionSpec& spec = specs[i];
    std::string summary =
        "Dynamic action on " + spec.subsystem + "/" + spec.source;
    if (spec.until.has_value()) {
      summary += " (until " + spec.until->field + ")";
    }
    (void)RegisterInternal(
        spec.name, summary, kActionSourceToml, spec.subsystem,
        normalized_timeout_s,
        std::make_unique<DynamicActionAdapter>(dynamic_actions, i));
  }
}

std::optional<ActionId> ActionRegistry::Find(
    std::string_view name) const noexcept {
  const auto it = by_name_.find(name);
  if (it == by_name_.end()) {
    return std::nullopt;
  }
  return it->second;
}

bool ActionRegistry::Contains(std::string_view name) const noexcept {
  return by_name_.find(name) != by_name_.end();
}

const ActionMetadata& ActionRegistry::Metadata(ActionId id) const {
  if (id >= metadata_.size()) {
    throw std::out_of_range("autonomous: ActionId " + std::to_string(id) +
                            " out of range");
  }
  return metadata_[id];
}

void ActionRegistry::SetPhaseTag(ActionId id, std::uint8_t tag) {
  if (id >= actions_.size()) {
    throw std::out_of_range("autonomous: ActionId " + std::to_string(id) +
                            " out of range");
  }
  metadata_[id].phase_tag = tag;
}

void ActionRegistry::SetRequirements(ActionId id,
                                     std::vector<std::string> subsystems) {
  if (id >= metadata_.size()) {
    throw std::out_of_range("autonomous: ActionId " + std::to_string(id) +
                            " out of range");
  }
  std::vector<std::string> deduped;
  deduped.reserve(subsystems.size());
  for (std::string& sub : subsystems) {
    if (sub.empty()) {
      throw std::invalid_argument(
          "autonomous: requirement subsystem name must not be empty");
    }
    if (std::ranges::find(deduped, sub) == deduped.end()) {
      deduped.push_back(std::move(sub));
    }
  }
  metadata_[id].requirements = std::move(deduped);
}

std::string ActionRegistry::ExportManifestJson() const {
  nlohmann::json actions_json = nlohmann::json::array();
  // Iterate by_name_ (lexicographically ordered) for deterministic output
  // independent of registration order.
  for (const auto& [name, id] : by_name_) {
    (void)name;
    const ActionMetadata& meta = metadata_[id];
    actions_json.push_back(nlohmann::json{
        {"name", meta.name},
        {"summary", meta.summary},
        {"kind", meta.source_kind},
        {"subsystem", meta.subsystem},
        {"requirements", meta.requirements},
        {"default_timeout_s", meta.default_timeout_s},
    });
  }
  const nlohmann::json manifest{
      {"schema_version", kActionManifestSchemaVersion},
      {"actions", std::move(actions_json)},
  };
  return manifest.dump();
}

ActionId ActionRegistry::RegisterInternal(std::string_view name,
                                          std::string_view summary,
                                          std::string_view source_kind,
                                          std::string_view subsystem,
                                          double default_timeout_s,
                                          std::unique_ptr<AutoAction> action) {
  if (!IsValidActionName(name)) {
    throw std::invalid_argument("autonomous: invalid action name '" +
                                std::string{name} + "'");
  }
  if (action == nullptr) {
    throw std::invalid_argument("autonomous: action '" + std::string{name} +
                                "' must not be null");
  }
  const double normalized_timeout_s = ValidateTimeout(default_timeout_s);
  if (Contains(name)) {
    throw std::invalid_argument("autonomous: duplicate action name '" +
                                std::string{name} + "'");
  }

  ActionMetadata meta{
      .name = std::string{name},
      .summary = std::string{summary},
      .source_kind = std::string{source_kind},
      .subsystem = std::string{subsystem},
      .default_timeout_s = normalized_timeout_s,
  };
  if (!meta.subsystem.empty()) {
    meta.requirements.push_back(meta.subsystem);
  }

  const ActionId id = actions_.size();
  metadata_.reserve(id + 1);
  actions_.reserve(id + 1);
  auto [it, inserted] = by_name_.emplace(meta.name, id);
  if (!inserted) {
    throw std::invalid_argument("autonomous: duplicate action name '" +
                                meta.name + "'");
  }
  try {
    metadata_.push_back(std::move(meta));
    actions_.push_back(std::move(action));
  } catch (...) {
    by_name_.erase(it);
    if (metadata_.size() > id) {
      metadata_.pop_back();
    }
    throw;
  }
  return id;
}

}  // namespace frc::autonomous
