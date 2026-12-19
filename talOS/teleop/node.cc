#include "talOS/teleop/node.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/schema_hash.h"
#include "talOS/teleop/deadband.h"
#include "teleop/status_generated.h"
#include "teleop/topics.h"

namespace talos::teleop {
namespace {

static_assert(
    static_cast<std::uint8_t>(talos::ArmingInputKind::kNone) ==
        static_cast<std::uint8_t>(::teleop::BlockingInputKind::NONE) &&
    static_cast<std::uint8_t>(talos::ArmingInputKind::kAxis) ==
        static_cast<std::uint8_t>(::teleop::BlockingInputKind::AXIS) &&
    static_cast<std::uint8_t>(talos::ArmingInputKind::kButton) ==
        static_cast<std::uint8_t>(::teleop::BlockingInputKind::BUTTON) &&
    static_cast<std::uint8_t>(talos::ArmingInputKind::kPov) ==
        static_cast<std::uint8_t>(::teleop::BlockingInputKind::POV) &&
    static_cast<std::uint8_t>(talos::ArmingInputKind::kOther) ==
        static_cast<std::uint8_t>(::teleop::BlockingInputKind::OTHER));

constexpr std::size_t kMaxEncodedScalarBytes = 8;

struct ButtonFieldAction {
  uint32_t field_id{0};
  std::size_t offset{0};
  std::size_t size{0};
  std::array<std::byte, kMaxEncodedScalarBytes> bytes{};
};

struct AxisFieldAction {
  uint32_t field_id{0};
  std::size_t offset{0};
  reflection::BaseType base_type{reflection::BaseType::None};
};

enum class InputKind : std::uint8_t {
  kButton,
  kPov,
  kAxisThreshold,
  kAxisProportional,
};

enum class ActionKind : std::uint8_t {
  kWhileHeld,
  kOnToggle,
  kOnPress,
  kAxis,
};

struct PrecomputedBinding {
  InputKind input_kind{InputKind::kButton};
  ActionKind action_kind{ActionKind::kWhileHeld};
  int port{0};
  int button{0};
  int modifier_button{0};
  std::optional<int> pov;
  int pov_index{0};
  uint32_t radio_group_id{0};
  bool toggled{false};
  bool was_pressed{false};
  bool active_this_tick{false};
  bool connected{false};
  std::vector<ButtonFieldAction> button_fields;
  int axis{0};
  double threshold{0.0};
  double scale{1.0};
  double deadband_frac{0.0};
  AxisFieldAction axis_field;
};

struct SubsystemState {
  std::string name;
  std::size_t lane_index{0};
  std::size_t message_bytes{0};
  std::vector<PrecomputedBinding> bindings;
  std::vector<std::byte> buffer;
  std::vector<std::byte> defaults;
  std::vector<uint8_t> field_set;
  // Start true so a newly started or restarted Teleop releases its lane once
  // on its first disarmed tick, immediately clearing any pre-restart active
  // envelope still within command_timeout_us (REQ-SAFE-31).
  bool commanding{true};
};

bool TriggerActive(const PrecomputedBinding& binding,
                   const talos::Joystick& stick) noexcept {
  switch (binding.input_kind) {
    case InputKind::kButton:
      return stick.button(binding.button);
    case InputKind::kPov:
      return binding.pov.has_value() &&
             stick.pov(binding.pov_index) == *binding.pov;
    case InputKind::kAxisThreshold: {
      const double raw = stick.axis(binding.axis);
      if (!std::isfinite(raw)) return false;
      return binding.threshold > 0.0 ? raw >= binding.threshold
                                     : raw <= binding.threshold;
    }
    case InputKind::kAxisProportional:
      return false;
  }
  return false;
}

bool Pressed(const PrecomputedBinding& binding,
             const talos::Joystick& stick) noexcept {
  if (binding.input_kind == InputKind::kAxisProportional) return false;
  if (binding.modifier_button > 0 && !stick.button(binding.modifier_button)) {
    return false;
  }
  return TriggerActive(binding, stick);
}

const std::vector<std::pair<std::string, config::TeleopValue>>&
DigitalAssignments(const config::TeleopBinding& binding) {
  if (!binding.on_toggle.empty()) return binding.on_toggle;
  if (!binding.on_press.empty()) return binding.on_press;
  return binding.while_held;
}

}  // namespace

struct Teleop::Impl {
  explicit Impl(talos::Node& node_ref)
      : node{node_ref},
        ds{node_ref},
        arming{talos::detail::TargetAccess::open_arming(node_ref)},
        status{node_ref.publish<::teleop::TeleopStatus>(
            ::teleop::topics::kStatus)} {
    using talos::detail::NodeAccess;

    const introspect::DeclaredGraph* graph = NodeAccess::declared_graph(node);
    if (graph == nullptr) {
      return;
    }

    const config::RobotConfig& config = NodeAccess::robot_config(node);
    for (const auto& [sub_name, bindings] : config.teleop) {
      if (bindings.empty()) continue;
      BuildSubsystem(sub_name, bindings, config, *graph);
    }
  }

  // First non-neutral connected bound input in config order, or kNone when
  // every connected bound input is at rest: proportional axes finite and
  // inside their deadband (ArmingNeutral), thresholded axis triggers finite
  // and below threshold, buttons and chord modifiers released, POVs centred
  // (a bound POV held in another direction is not at rest). Zero allocations.
  talos::ArmingBlocker FirstBlockingInput() const noexcept {
    for (const auto& sub : subsystems) {
      for (const auto& binding : sub.bindings) {
        const talos::Joystick stick = ds.joystick(binding.port);
        if (!stick.connected()) continue;
        const auto port = static_cast<std::int8_t>(binding.port);
        switch (binding.input_kind) {
          case InputKind::kButton:
            if (stick.button(binding.button)) {
              return {talos::ArmingInputKind::kButton, port,
                      static_cast<std::int16_t>(binding.button)};
            }
            break;
          case InputKind::kPov:
            if (stick.pov(binding.pov_index) >= 0) {
              return {talos::ArmingInputKind::kPov, port,
                      static_cast<std::int16_t>(binding.pov_index)};
            }
            break;
          case InputKind::kAxisThreshold: {
            const double axis = stick.axis(binding.axis);
            if (!std::isfinite(axis) || TriggerActive(binding, stick)) {
              return {talos::ArmingInputKind::kAxis, port,
                      static_cast<std::int16_t>(binding.axis)};
            }
            break;
          }
          case InputKind::kAxisProportional: {
            const double axis = stick.axis(binding.axis);
            if (!ArmingNeutral(axis, binding.deadband_frac)) {
              return {talos::ArmingInputKind::kAxis, port,
                      static_cast<std::int16_t>(binding.axis)};
            }
            break;
          }
        }
        if (binding.modifier_button > 0 &&
            stick.button(binding.modifier_button)) {
          return {talos::ArmingInputKind::kButton, port,
                  static_cast<std::int16_t>(binding.modifier_button)};
        }
      }
    }
    return {};
  }

  void BuildSubsystem(const std::string& sub_name,
                      const std::vector<config::TeleopBinding>& bindings,
                      const config::RobotConfig& config,
                      const introspect::DeclaredGraph& graph) {
    using talos::detail::TargetAccess;

    const auto& policy = config.TargetsFor(sub_name);
    if (std::find(policy.teleop.begin(), policy.teleop.end(), "teleop") ==
        policy.teleop.end()) {
      throw std::invalid_argument(
          "[subsystems." + sub_name +
          "] teleop: 'teleop' missing from the subsystem's teleop-mode "
          "target policy");
    }

    const std::string lane_topic =
        introspect::naming::TargetLaneTopic(sub_name, "teleop");
    const introspect::naming::SourceShape* reader = nullptr;
    for (const auto& node_desc : graph) {
      for (const auto& src : node_desc.sources) {
        if (src.name == lane_topic && introspect::naming::IsReader(src.kind)) {
          reader = &src;
          break;
        }
      }
      if (reader != nullptr) break;
    }
    if (reader == nullptr) {
      throw std::invalid_argument("[subsystems." + sub_name +
                                  "] teleop: no reader of '" + lane_topic +
                                  "' in the graph");
    }

    const reflection::Schema* schema = schema::VerifySchema(reader->bfbs);
    if (schema == nullptr) {
      throw std::invalid_argument("[subsystems." + sub_name +
                                  "] teleop: invalid reflection schema");
    }
    const std::string_view inner_name = schema::EnvelopeInner(reader->schema);
    if (inner_name.empty()) {
      throw std::invalid_argument(
          "[subsystems." + sub_name +
          "] teleop: reader schema is not a target envelope: " +
          reader->schema);
    }
    const reflection::Object* object =
        schema->objects()->LookupByKey(std::string{inner_name}.c_str());
    if (object == nullptr || !object->is_struct()) {
      throw std::invalid_argument(
          "[subsystems." + sub_name +
          "] teleop: target message is not a struct in schema: " +
          std::string(inner_name));
    }
    const std::size_t inner_bytes = object->bytesize();
    const std::size_t inner_alignment = object->minalign();
    const std::uint64_t inner_hash = schema::struct_hash(*schema, *object);
    const schema::Identity inner_identity{std::string(inner_name), inner_hash,
                                          reader->bfbs};

    const std::size_t lane_index =
        TargetAccess::open_lane(node, sub_name, "teleop", inner_bytes,
                                inner_alignment, inner_identity, arming);

    SubsystemState state;
    state.name = sub_name;
    state.lane_index = lane_index;
    state.message_bytes = inner_bytes;
    state.buffer.resize(inner_bytes, std::byte{0});

    // Each button assignment is encoded here, then its bytes kept for the
    // tick's copy.
    std::vector<std::byte> scratch(inner_bytes, std::byte{0});
    std::map<std::string, uint32_t> field_ids;
    auto get_field_id = [&](const std::string& path) {
      auto it = field_ids.find(path);
      if (it != field_ids.end()) return it->second;
      uint32_t id = static_cast<uint32_t>(field_ids.size());
      field_ids[path] = id;
      return id;
    };

    std::map<std::string, uint32_t> radio_groups;
    auto get_radio_group_id = [&](const std::string& name) -> uint32_t {
      auto it = radio_groups.find(name);
      if (it != radio_groups.end()) return it->second;
      const uint32_t id = static_cast<uint32_t>(radio_groups.size()) + 1u;
      radio_groups[name] = id;
      return id;
    };

    for (std::size_t i = 0; i < bindings.size(); ++i) {
      const auto& parsed_binding = bindings[i];
      const std::string entry_where = "[subsystems." + sub_name +
                                      "] teleop.bindings[" + std::to_string(i) +
                                      "]";
      PrecomputedBinding binding;
      binding.port = parsed_binding.port;

      const bool is_threshold_axis = parsed_binding.axis.has_value() &&
                                     parsed_binding.threshold.has_value();
      if (parsed_binding.button.has_value() || parsed_binding.pov.has_value() ||
          is_threshold_axis) {
        if (parsed_binding.button.has_value()) {
          binding.input_kind = InputKind::kButton;
          binding.button = *parsed_binding.button;
        } else if (parsed_binding.pov.has_value()) {
          binding.input_kind = InputKind::kPov;
          binding.pov = parsed_binding.pov;
          binding.pov_index = parsed_binding.pov_index;
        } else {
          binding.input_kind = InputKind::kAxisThreshold;
          binding.axis = *parsed_binding.axis;
          binding.threshold = *parsed_binding.threshold;
          if (!std::isfinite(binding.threshold) || binding.threshold == 0.0 ||
              binding.threshold < -1.0 || binding.threshold > 1.0) {
            throw std::invalid_argument(
                entry_where +
                ": threshold must be finite, non-zero, and in [-1.0, 1.0]");
          }
        }
        binding.modifier_button = parsed_binding.modifier_button;
        if (!parsed_binding.on_toggle.empty()) {
          binding.action_kind = ActionKind::kOnToggle;
          if (!parsed_binding.radio_group.empty()) {
            binding.radio_group_id =
                get_radio_group_id(parsed_binding.radio_group);
          }
        } else if (!parsed_binding.on_press.empty()) {
          binding.action_kind = ActionKind::kOnPress;
        } else {
          binding.action_kind = ActionKind::kWhileHeld;
        }
        const auto& assignments = DigitalAssignments(parsed_binding);
        const std::string action_name =
            binding.action_kind == ActionKind::kOnToggle  ? ".on_toggle."
            : binding.action_kind == ActionKind::kOnPress ? ".on_press."
                                                          : ".while_held.";
        for (const auto& [fk, fv] : assignments) {
          const std::string field_where = entry_where + action_name + fk;
          const schema::ResolvedField rf =
              schema::ResolveField(*schema, *object, fk, field_where);

          ButtonFieldAction action;
          action.field_id = get_field_id(fk);
          action.offset = rf.offset;
          action.size = rf.size;

          schema::EncodeField(scratch.data(), rf, fv, field_where);
          std::memcpy(action.bytes.data(), scratch.data() + rf.offset, rf.size);

          binding.button_fields.push_back(action);
        }
      } else {
        if (!parsed_binding.axis.has_value()) {
          throw std::invalid_argument(
              entry_where +
              ": binding must specify exactly one of button/axis/pov");
        }
        binding.input_kind = InputKind::kAxisProportional;
        binding.action_kind = ActionKind::kAxis;
        binding.axis = *parsed_binding.axis;
        binding.scale = parsed_binding.scale;
        // ParseTeleop, the only source of a binding, already refused a
        // deadband_frac outside [kTeleopMinDeadbandFrac, 1).
        binding.deadband_frac = parsed_binding.deadband_frac;
        if (!std::isfinite(binding.scale)) {
          throw std::invalid_argument(entry_where + ": scale must be finite");
        }

        const std::string field_where = entry_where + ".field";
        const schema::ResolvedField rf = schema::ResolveField(
            *schema, *object, parsed_binding.field, field_where);
        if (rf.base_type == reflection::BaseType::Bool ||
            rf.enum_def != nullptr) {
          throw std::invalid_argument(field_where + ": field '" + rf.leaf_name +
                                      "' must be a numeric scalar");
        }
        if (rf.base_type != reflection::BaseType::Float &&
            rf.base_type != reflection::BaseType::Double) {
          throw std::invalid_argument(field_where + ": axis field '" +
                                      rf.leaf_name +
                                      "' must be floating-point");
        }

        binding.axis_field.field_id = get_field_id(parsed_binding.field);
        binding.axis_field.offset = rf.offset;
        binding.axis_field.base_type = rf.base_type;
      }

      state.bindings.push_back(std::move(binding));
    }
    state.defaults.resize(inner_bytes, std::byte{0});
    const auto defaults_it = config.teleop_defaults.find(sub_name);
    std::map<std::string, bool> default_fields;
    if (defaults_it != config.teleop_defaults.end()) {
      for (const auto& [path, value] : defaults_it->second) {
        const std::string where =
            "[subsystems." + sub_name + "] teleop.defaults." + path;
        const auto rf = schema::ResolveField(*schema, *object, path, where);
        schema::EncodeField(state.defaults.data(), rf, value, where);
        default_fields[path] = true;
      }
    }
    for (const auto& path : schema::ScalarPaths(*schema, *object)) {
      // A lane publishes only while some binding is live, so a field is
      // always written when every binding writes it.
      const bool always_assigned = std::all_of(
          bindings.begin(), bindings.end(), [&](const auto& binding) {
            if (binding.axis && !binding.threshold.has_value()) {
              return binding.field == path;
            }
            const auto& assignments = DigitalAssignments(binding);
            return std::any_of(
                assignments.begin(), assignments.end(),
                [&](const auto& entry) { return entry.first == path; });
          });
      if (!always_assigned && !default_fields.contains(path)) {
        throw std::invalid_argument(lane_topic + ": field '" + path +
                                    "' requires an explicit teleop default");
      }
    }
    state.field_set.resize(field_ids.size(), 0);
    subsystems.push_back(std::move(state));
  }

  talos::Node& node;
  talos::DriverStation ds;
  // A talos::OperatorArming by index: the lanes are opened by index too.
  std::size_t arming;
  talos::Publisher<::teleop::TeleopStatus> status;
  std::vector<SubsystemState> subsystems;
};

Teleop::Teleop(talos::Node& node) : impl_{std::make_unique<Impl>(node)} {}

Teleop::~Teleop() = default;
Teleop::Teleop(Teleop&&) noexcept = default;
Teleop& Teleop::operator=(Teleop&&) noexcept = default;

void Teleop::update() {
  using talos::detail::TargetAccess;

  Impl& s = *impl_;
  const bool ds_ok = s.ds.enabled() && s.ds.teleop() && !s.ds.estop();
  if (!ds_ok) TargetAccess::arming_disarm(s.node, s.arming);
  // A stick that (re)appears may already be deflected; an absent spare
  // controller is no input and does not block the others.
  for (auto& sub : s.subsystems) {
    for (auto& binding : sub.bindings) {
      const bool connected = s.ds.joystick(binding.port).connected();
      if (connected && !binding.connected) {
        TargetAccess::arming_disarm(s.node, s.arming);
      }
      binding.connected = connected;
    }
  }
  // The arming (talos::OperatorArming) also disarms on its own in every
  // new mode generation or gateway boot, after a stale Driver Station
  // link, and after this node's evaluations stall for command_timeout_us.
  const talos::ArmingBlocker input_blocker = s.FirstBlockingInput();
  const bool neutral =
      ds_ok && input_blocker.kind == talos::ArmingInputKind::kNone;
  const bool may_publish =
      TargetAccess::arming_evaluate(s.node, s.arming, neutral, input_blocker);
  const bool armed = TargetAccess::arming_armed(s.node, s.arming);
  const talos::ArmingBlocker blocker =
      TargetAccess::arming_blocker(s.node, s.arming);
  // Alert is active only while enabled in teleop and disarmed (never while
  // disabled, e-stopped, or outside teleop; REQ-OPS-55).
  s.status.send(::teleop::TeleopStatus{
      armed, ds_ok && !armed,
      static_cast<::teleop::BlockingInputKind>(blocker.kind), blocker.port,
      blocker.index});
  if (!may_publish) {
    for (auto& sub : s.subsystems) {
      for (auto& binding : sub.bindings) {
        binding.toggled = false;
        binding.active_this_tick = false;
        // Seed edge history; a button/trigger held through rearm is not a
        // press.
        binding.was_pressed = Pressed(binding, s.ds.joystick(binding.port));
      }
      if (sub.commanding) {
        TargetAccess::lane_release(s.node, sub.lane_index);
        sub.commanding = false;
      }
    }
    return;
  }
  for (auto& sub : s.subsystems) {
    bool any_stick_connected = false;
    for (const auto& b : sub.bindings) {
      if (s.ds.joystick(b.port).connected()) {
        any_stick_connected = true;
        break;
      }
    }
    const bool condition_ok = ds_ok && any_stick_connected;
    if (!condition_ok) {
      for (auto& binding : sub.bindings) {
        binding.toggled = false;
        binding.active_this_tick = false;
        binding.was_pressed = false;
      }
      if (sub.commanding) {
        TargetAccess::lane_release(s.node, sub.lane_index);
        sub.commanding = false;
      }
      continue;
    }

    std::copy(sub.defaults.begin(), sub.defaults.end(), sub.buffer.begin());
    std::fill(sub.field_set.begin(), sub.field_set.end(), 0);

    // Pass 1: update digital edges, toggles, and radio-group exclusions before
    // applying field assignments, so toggling a later binding ON clears an
    // earlier binding in the same radio_group before any field is written.
    for (std::size_t idx = 0; idx < sub.bindings.size(); ++idx) {
      auto& b = sub.bindings[idx];
      if (b.action_kind == ActionKind::kAxis) continue;
      const auto stick = s.ds.joystick(b.port);
      if (!stick.connected()) {
        b.toggled = false;
        b.was_pressed = false;
        b.active_this_tick = false;
        continue;
      }
      const bool pressed = Pressed(b, stick);
      const bool rising = !b.was_pressed && pressed;
      b.was_pressed = pressed;
      switch (b.action_kind) {
        case ActionKind::kWhileHeld:
          b.active_this_tick = pressed;
          break;
        case ActionKind::kOnPress:
          b.active_this_tick = rising;
          break;
        case ActionKind::kOnToggle:
          if (rising) {
            b.toggled = !b.toggled;
            if (b.toggled && b.radio_group_id != 0) {
              for (std::size_t j = 0; j < sub.bindings.size(); ++j) {
                if (j != idx &&
                    sub.bindings[j].radio_group_id == b.radio_group_id) {
                  sub.bindings[j].toggled = false;
                }
              }
            }
          }
          break;
        case ActionKind::kAxis:
          break;
      }
    }

    // Pass 2: write live bindings in declaration order (first binding wins per
    // field).
    bool any_live = false;
    bool invalid_axis = false;
    for (auto& b : sub.bindings) {
      const auto stick = s.ds.joystick(b.port);
      if (!stick.connected()) continue;
      if (b.action_kind != ActionKind::kAxis) {
        const bool live = b.action_kind == ActionKind::kOnToggle
                              ? b.toggled
                              : b.active_this_tick;
        if (live) {
          any_live = true;
          for (const auto& f : b.button_fields) {
            if (!sub.field_set[f.field_id]) {
              sub.field_set[f.field_id] = 1;
              std::memcpy(sub.buffer.data() + f.offset, f.bytes.data(), f.size);
            }
          }
        }
      } else {
        const double raw = stick.axis(b.axis);  // finite, in [-1, 1]
        if (std::abs(raw) > b.deadband_frac) {
          any_live = true;
          if (!sub.field_set[b.axis_field.field_id]) {
            sub.field_set[b.axis_field.field_id] = 1;
            const double rescaled = Deadband(raw, b.deadband_frac);
            const double val = rescaled * b.scale;
            if (!schema::FitsFloatingPoint(b.axis_field.base_type, val)) {
              invalid_axis = true;
              continue;
            }
            schema::EncodeNumber(sub.buffer.data() + b.axis_field.offset,
                                 b.axis_field.base_type, val);
          }
        }
      }
    }

    if (any_live && !invalid_axis) {
      sub.commanding = true;
      TargetAccess::lane_send(s.node, sub.lane_index, sub.buffer.data(),
                              sub.buffer.size());
    } else {
      if (invalid_axis) {
        for (auto& b : sub.bindings) {
          b.toggled = false;
        }
      }
      if (sub.commanding) {
        TargetAccess::lane_release(s.node, sub.lane_index);
        sub.commanding = false;
      }
    }
  }
}

}  // namespace talos::teleop
