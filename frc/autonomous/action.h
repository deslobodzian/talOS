#pragma once

// Student-friendly, zero-allocation (REQ-RT-06) autonomous action interface,
// named action registry, TOML DynamicActions bridge, and Studio Auto manifest
// exporter.
//
// All registration, validation, std::function wrapping, and JSON manifest
// serialization occur at startup. Per-tick dispatch (Action(), Start(),
// Step(), Cancel(), Find(), Contains(), Descriptors()) performs zero heap
// allocations.

#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/devices/dynamic_action.h"
#include "talOS/node/handles.h"

namespace frc::autonomous {

inline constexpr std::size_t kMaxActionNameBytes = 64;
inline constexpr int kActionManifestSchemaVersion = 1;
inline constexpr std::string_view kActionSourceCpp = "cpp";
inline constexpr std::string_view kActionSourceToml = "toml";

using ActionId = std::size_t;
inline constexpr ActionId kInvalidActionId = static_cast<ActionId>(-1);

enum class ActionStatus : std::uint8_t {
  kRunning,
  kSucceeded,
  kFailed,
};

// Per-tick execution context passed to AutoAction::Start, Step, and Cancel.
struct ActionContext {
  talos::Time now{};
  // Time elapsed since Start() of the current action invocation.
  talos::Duration elapsed{0};
  // Non-negative clamped tick step since the previous Step() (0 on first tick).
  talos::Duration dt{0};
  bool alliance_red = false;
  // True when a sibling motion branch in the same compound step is paused
  // (e.g., pose invalid or unplannable so `drive.active == false`).
  bool motion_paused = false;
  // Non-owning pointer to the active step's phase tag; set by RoutineRunner
  // for foreground `do` branches so an action can override it per tick.
  std::optional<std::uint8_t>* phase_tag_out = nullptr;

  constexpr double elapsed_s() const noexcept {
    return std::chrono::duration<double>(elapsed).count();
  }

  constexpr double dt_s() const noexcept {
    return std::chrono::duration<double>(dt).count();
  }

  void SetPhaseTag(std::uint8_t tag) const noexcept {
    if (phase_tag_out != nullptr) *phase_tag_out = tag;
  }
};

// Returns true iff `name` is non-empty, at most kMaxActionNameBytes bytes,
// starts with `[A-Za-z0-9_]`, and contains only `[A-Za-z0-9_.-]`.
bool IsValidActionName(std::string_view name) noexcept;

// Abstract base class for stateful multi-phase autonomous actions.
// Subclass AutoAction when an action carries internal state across ticks;
// use MakeInstantAction / MakeAction for concise single-block actions.
class AutoAction {
 public:
  AutoAction() = default;
  virtual ~AutoAction() = default;

  AutoAction(const AutoAction&) = delete;
  AutoAction& operator=(const AutoAction&) = delete;
  AutoAction(AutoAction&&) = delete;
  AutoAction& operator=(AutoAction&&) = delete;

  virtual void Start(const ActionContext& ctx) { (void)ctx; }
  virtual ActionStatus Step(const ActionContext& ctx) = 0;
  virtual void Cancel(const ActionContext& ctx) { (void)ctx; }
};

using ActionHook = std::function<void(const ActionContext&)>;
using ActionStepFn = std::function<ActionStatus(const ActionContext&)>;

// AutoAction backed by startup-constructed std::function callbacks.
// Heap allocation (if any) occurs only at construction, never during Start(),
// Step(), or Cancel() (REQ-RT-06).
class LambdaAction final : public AutoAction {
 public:
  explicit LambdaAction(ActionStepFn on_step);
  LambdaAction(ActionHook on_start, ActionStepFn on_step, ActionHook on_cancel);

  void Start(const ActionContext& ctx) override;
  ActionStatus Step(const ActionContext& ctx) override;
  void Cancel(const ActionContext& ctx) override;

 private:
  ActionHook on_start_;
  ActionStepFn on_step_;
  ActionHook on_cancel_;
};

namespace detail {

template <typename T>
struct IsStdFunction : std::false_type {};

template <typename R, typename... Args>
struct IsStdFunction<std::function<R(Args...)>> : std::true_type {};

template <typename Fn>
concept NonNullActionHookCallable =
    std::invocable<std::decay_t<Fn>&, const ActionContext&> ||
    std::invocable<std::decay_t<Fn>&>;

template <typename Fn>
concept ActionHookCallable =
    std::same_as<std::remove_cvref_t<Fn>, std::nullptr_t> ||
    NonNullActionHookCallable<Fn>;

template <typename Fn>
concept ActionStepCallable =
    std::is_invocable_r_v<ActionStatus, std::decay_t<Fn>&,
                          const ActionContext&> ||
    std::is_invocable_r_v<ActionStatus, std::decay_t<Fn>&>;

template <typename Fn>
constexpr bool IsEmptyNullableCallable(const Fn& fn) noexcept {
  using D = std::decay_t<Fn>;
  if constexpr (std::same_as<D, std::nullptr_t>) {
    return true;
  } else if constexpr (std::is_pointer_v<D> || IsStdFunction<D>::value) {
    return !static_cast<bool>(fn);
  } else {
    return false;
  }
}

template <ActionHookCallable Fn>
ActionHook WrapOptionalHook(Fn&& fn) {
  using D = std::decay_t<Fn>;
  if constexpr (std::same_as<D, std::nullptr_t>) {
    return {};
  } else {
    if (IsEmptyNullableCallable(fn)) {
      return {};
    }
    if constexpr (std::invocable<D&, const ActionContext&>) {
      return ActionHook(std::forward<Fn>(fn));
    } else {
      return ActionHook([cb = std::forward<Fn>(fn)](
                            const ActionContext&) mutable { std::invoke(cb); });
    }
  }
}

template <NonNullActionHookCallable Fn>
ActionHook WrapRequiredHook(Fn&& fn) {
  if (IsEmptyNullableCallable(fn)) {
    throw std::invalid_argument("autonomous: action callback must not be null");
  }
  return WrapOptionalHook(std::forward<Fn>(fn));
}

template <ActionStepCallable StepFn>
ActionStepFn WrapStepFn(StepFn&& on_step) {
  if (IsEmptyNullableCallable(on_step)) {
    throw std::invalid_argument(
        "autonomous: action step callback must not be null");
  }
  using D = std::decay_t<StepFn>;
  if constexpr (std::is_invocable_r_v<ActionStatus, D&, const ActionContext&>) {
    return ActionStepFn(std::forward<StepFn>(on_step));
  } else {
    return ActionStepFn([cb = std::forward<StepFn>(on_step)](
                            const ActionContext&) mutable -> ActionStatus {
      return std::invoke(cb);
    });
  }
}

}  // namespace detail

// Creates an instant action that invokes `on_start` once in Start() and
// immediately returns ActionStatus::kSucceeded on the first Step().
// Accepts either `void(const ActionContext&)` or `void()`.
template <detail::NonNullActionHookCallable Fn>
std::unique_ptr<AutoAction> MakeInstantAction(Fn&& on_start) {
  return std::make_unique<LambdaAction>(
      detail::WrapRequiredHook(std::forward<Fn>(on_start)),
      [](const ActionContext&) noexcept { return ActionStatus::kSucceeded; },
      ActionHook{});
}

// Creates a polling action from a step callback.
// Accepts either `ActionStatus(const ActionContext&)` or `ActionStatus()`.
template <detail::ActionStepCallable StepFn>
std::unique_ptr<AutoAction> MakeAction(StepFn&& on_step) {
  return std::make_unique<LambdaAction>(
      detail::WrapStepFn(std::forward<StepFn>(on_step)));
}

// Creates a lifecycle action with optional start/cancel hooks and a required
// step callback. Passing `nullptr` or an empty std::function disables a hook.
template <detail::ActionHookCallable StartFn, detail::ActionStepCallable StepFn,
          detail::ActionHookCallable CancelFn>
std::unique_ptr<AutoAction> MakeAction(StartFn&& on_start, StepFn&& on_step,
                                       CancelFn&& on_cancel) {
  return std::make_unique<LambdaAction>(
      detail::WrapOptionalHook(std::forward<StartFn>(on_start)),
      detail::WrapStepFn(std::forward<StepFn>(on_step)),
      detail::WrapOptionalHook(std::forward<CancelFn>(on_cancel)));
}

// Metadata exported to Studio Auto and inspected at startup/diagnostics.
struct ActionMetadata {
  std::string name;
  std::string summary;
  std::string source_kind{kActionSourceCpp};
  std::string subsystem;
  std::vector<std::string> requirements;
  double default_timeout_s = 0.0;
  std::optional<std::uint8_t> phase_tag;
};

// Startup-populated registry mapping action names to O(1)-indexed AutoActions.
// Registration allocates once at startup and fails closed with
// std::invalid_argument on invalid/duplicate names, null actions, out-of-range
// dynamic indices, or invalid timeouts. Per-tick lookup and dispatch perform
// zero heap allocations (REQ-RT-06).
class ActionRegistry {
 public:
  ActionRegistry() = default;
  ~ActionRegistry() = default;

  ActionRegistry(const ActionRegistry&) = delete;
  ActionRegistry& operator=(const ActionRegistry&) = delete;
  ActionRegistry(ActionRegistry&&) noexcept = default;
  ActionRegistry& operator=(ActionRegistry&&) noexcept = default;

  ActionId Register(std::string_view name, std::string_view summary,
                    std::unique_ptr<AutoAction> action,
                    std::string_view subsystem = "",
                    double default_timeout_s = 0.0);

  template <detail::NonNullActionHookCallable Fn>
  ActionId RegisterInstant(std::string_view name, std::string_view summary,
                           Fn&& on_start, std::string_view subsystem = "",
                           double default_timeout_s = 0.0) {
    return Register(name, summary,
                    MakeInstantAction(std::forward<Fn>(on_start)), subsystem,
                    default_timeout_s);
  }

  template <detail::ActionStepCallable StepFn>
  ActionId RegisterFn(std::string_view name, std::string_view summary,
                      StepFn&& on_step, std::string_view subsystem = "",
                      double default_timeout_s = 0.0) {
    return Register(name, summary, MakeAction(std::forward<StepFn>(on_step)),
                    subsystem, default_timeout_s);
  }

  template <detail::ActionHookCallable StartFn,
            detail::ActionStepCallable StepFn,
            detail::ActionHookCallable CancelFn>
  ActionId RegisterFn(std::string_view name, std::string_view summary,
                      StartFn&& on_start, StepFn&& on_step,
                      CancelFn&& on_cancel, std::string_view subsystem = "",
                      double default_timeout_s = 0.0) {
    return Register(name, summary,
                    MakeAction(std::forward<StartFn>(on_start),
                               std::forward<StepFn>(on_step),
                               std::forward<CancelFn>(on_cancel)),
                    subsystem, default_timeout_s);
  }

  // Wraps one entry of a non-owning `dynamic_actions` container (must outlive
  // this registry) as a zero-allocation AutoAction with source_kind = "toml".
  ActionId RegisterDynamic(std::string_view name, std::string_view summary,
                           talos::DynamicActions* dynamic_actions,
                           std::size_t dynamic_index,
                           std::string_view subsystem = "",
                           double default_timeout_s = 0.0);

  // Atomically validates and registers every entry in `dynamic_actions` using
  // the `specs` span it was constructed from. Fails closed without mutating
  // the registry if any spec mismatches `dynamic_actions`, has an invalid or
  // duplicate name, or if `default_timeout_s` is invalid.
  void RegisterAllDynamic(talos::DynamicActions* dynamic_actions,
                          std::span<const talos::DynamicActionSpec> specs,
                          double default_timeout_s = 0.0);

  std::optional<ActionId> Find(std::string_view name) const noexcept;
  bool Contains(std::string_view name) const noexcept;
  std::size_t size() const noexcept { return actions_.size(); }
  bool empty() const noexcept { return actions_.empty(); }

  // Throws std::out_of_range when `id >= size()`.
  const ActionMetadata& Metadata(ActionId id) const;

  // Attaches a caller-defined phase tag to `id`'s metadata.
  // Throws std::out_of_range when `id >= size()`.
  void SetPhaseTag(ActionId id, std::uint8_t tag);

  // Replaces `id`'s required subsystems (used for compound conflict checks and
  // background preemption). Deduplicates preserving first-seen order. Throws
  // std::out_of_range when `id >= size()`, or std::invalid_argument on any
  // empty subsystem name.
  void SetRequirements(ActionId id, std::vector<std::string> subsystems);

  // O(1), noexcept, zero-allocation dispatch. Precondition: `id < size()`.
  AutoAction& Action(ActionId id) noexcept { return *actions_[id]; }
  const AutoAction& Action(ActionId id) const noexcept { return *actions_[id]; }

  // Returns metadata in ActionId order (`0 .. size() - 1`).
  std::span<const ActionMetadata> Descriptors() const noexcept {
    return metadata_;
  }

  // Exports a deterministic JSON manifest sorted by action name:
  // {"schema_version":1,"actions":[{"name":...,"summary":...,"kind":...,
  //   "subsystem":...,"requirements":[...],"default_timeout_s":...}]}
  std::string ExportManifestJson() const;

 private:
  ActionId RegisterInternal(std::string_view name, std::string_view summary,
                            std::string_view source_kind,
                            std::string_view subsystem,
                            double default_timeout_s,
                            std::unique_ptr<AutoAction> action);

  std::vector<ActionMetadata> metadata_;
  std::vector<std::unique_ptr<AutoAction>> actions_;
  std::map<std::string, ActionId, std::less<>> by_name_;
};

}  // namespace frc::autonomous
