#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/origin.h"
#include "studio/http/loopback.h"
#include "talOS/hardware/tuning.h"

namespace studio {
namespace {

using json = nlohmann::json;

constexpr std::int64_t kNsPerUs = 1'000;
constexpr std::int64_t kMinAutoStateFreshNs = 1'000'000'000;
constexpr int kAutoFreshTimeoutMultiplier = 5;
constexpr std::size_t kMaxMotorSlotIndex = 2;
constexpr std::size_t kMaxRoutineIndex = 255;

constexpr int kHttpOk = 200;
constexpr int kHttpBadRequest = 400;
constexpr int kHttpForbidden = 403;
constexpr int kHttpMethodNotAllowed = 405;
constexpr int kHttpConflict = 409;
constexpr int kHttpUnsupportedMediaType = 415;
constexpr int kHttpNotImplemented = 501;
constexpr int kHttpServiceUnavailable = 503;

std::optional<std::uint16_t> ExtractAuthorityPort(std::string_view authority) {
  std::string_view port_str;
  if (authority.empty()) return std::nullopt;
  if (authority.front() == '[') {
    const std::size_t close = authority.find(']');
    if (close == std::string_view::npos || close + 1 >= authority.size()) {
      return std::nullopt;
    }
    if (authority[close + 1] != ':') return std::nullopt;
    port_str = authority.substr(close + 2);
  } else {
    const std::size_t colon = authority.find(':');
    if (colon == std::string_view::npos) return std::nullopt;
    port_str = authority.substr(colon + 1);
  }
  unsigned parsed = 0;
  const auto [end, ec] = std::from_chars(
      port_str.data(), port_str.data() + port_str.size(), parsed);
  if (ec != std::errc{} || end != port_str.data() + port_str.size() ||
      parsed == 0 || parsed > 65535u) {
    return std::nullopt;
  }
  return static_cast<std::uint16_t>(parsed);
}

json GateToJson(const DisabledGate& gate) {
  return json{
      {"allowed", gate.allowed},           {"reason", gate.reason},
      {"ds_connected", gate.ds_connected}, {"ds_enabled", gate.ds_enabled},
      {"hw_enabled", gate.hw_enabled},     {"hw_fresh", gate.hw_fresh},
      {"ds_fresh", gate.ds_fresh},
  };
}

ApiResponse JsonError(int status, std::string_view message,
                      const DisabledGate* gate = nullptr) {
  json doc{{"ok", false}, {"error", message}};
  if (gate != nullptr) doc["disabled_gate"] = GateToJson(*gate);
  return {status, doc.dump()};
}

std::string_view GravityToJsonName(talos::hardware::GravityType g) {
  return g == talos::hardware::GravityType::kArmCosine ? "arm_cosine"
                                                       : "elevator_static";
}

std::optional<talos::hardware::GravityType> ParseGravityJsonName(
    std::string_view s) {
  if (s == "elevator_static") {
    return talos::hardware::GravityType::kElevatorStatic;
  }
  if (s == "arm_cosine") return talos::hardware::GravityType::kArmCosine;
  return std::nullopt;
}

json GainsToJson(const talos::hardware::Gains& g) {
  return json{
      {"p", g.p}, {"i", g.i},
      {"d", g.d}, {"s", g.s},
      {"v", g.v}, {"a", g.a},
      {"g", g.g}, {"gravity_type", GravityToJsonName(g.gravity_type)},
  };
}

json SnapshotToJson(const MotorTuningSnapshot& snap) {
  json slots = json::array();
  for (const auto& g : snap.slots) slots.push_back(GainsToJson(g));
  return json{
      {"slots", std::move(slots)},
      {"cruise_velocity_rps", snap.cruise_velocity_rps},
      {"acceleration_rps2", snap.acceleration_rps2},
      {"jerk_rps3", snap.jerk_rps3},
      {"motion_magic_expo_kv", snap.motion_magic_expo_kv},
      {"motion_magic_expo_ka", snap.motion_magic_expo_ka},
  };
}

bool ReadFiniteDoubleField(const json& obj, const char* field, double& out) {
  if (!obj.contains(field) || !obj[field].is_number()) return false;
  const double v = obj[field].get<double>();
  if (!std::isfinite(v)) return false;
  out = v;
  return true;
}

bool ReadStrictIntField(const json& obj, const char* field, int& out) {
  if (!obj.contains(field) || !obj[field].is_number_integer()) return false;
  const std::int64_t v = obj[field].get<std::int64_t>();
  if (v < 0 || v > std::numeric_limits<int>::max()) return false;
  out = static_cast<int>(v);
  return true;
}

bool ParseGainsObject(const json& obj, talos::hardware::Gains& out,
                      std::string& error) {
  if (!obj.is_object()) {
    error = "gains must be an object";
    return false;
  }
  if (!ReadFiniteDoubleField(obj, "p", out.p) ||
      !ReadFiniteDoubleField(obj, "i", out.i) ||
      !ReadFiniteDoubleField(obj, "d", out.d) ||
      !ReadFiniteDoubleField(obj, "s", out.s) ||
      !ReadFiniteDoubleField(obj, "v", out.v) ||
      !ReadFiniteDoubleField(obj, "a", out.a) ||
      !ReadFiniteDoubleField(obj, "g", out.g)) {
    error = "gains fields p, i, d, s, v, a, g must be finite numbers";
    return false;
  }
  if (!obj.contains("gravity_type") || !obj["gravity_type"].is_string()) {
    error = "gains.gravity_type must be 'elevator_static' or 'arm_cosine'";
    return false;
  }
  const auto grav =
      ParseGravityJsonName(obj["gravity_type"].get<std::string>());
  if (!grav) {
    error =
        "unknown gains.gravity_type (expected 'elevator_static' or "
        "'arm_cosine')";
    return false;
  }
  out.gravity_type = *grav;
  return true;
}

std::string_view AutoPhaseName(::autonomous::Phase phase) {
  switch (phase) {
    case ::autonomous::Phase::IDLE:
      return "IDLE";
    case ::autonomous::Phase::SPINUP:
      return "SPINUP";
    case ::autonomous::Phase::FEED:
      return "FEED";
    case ::autonomous::Phase::DRIVE:
      return "DRIVE";
    case ::autonomous::Phase::HOLD:
      return "HOLD";
    case ::autonomous::Phase::ABORTED:
      return "ABORTED";
    case ::autonomous::Phase::INHIBITED:
      return "INHIBITED";
    case ::autonomous::Phase::RUNNING:
      return "RUNNING";
    case ::autonomous::Phase::WAIT:
      return "WAIT";
  }
  return "UNKNOWN";
}

}  // namespace

WriteSecurityResult CheckWriteRequestHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    std::uint16_t bound_port, bool loopback_only,
    bool require_json_content_type) {
  WriteSecurityResult out;
  std::string_view host;
  int host_count = 0;
  std::string_view origin;
  int origin_count = 0;
  std::string_view content_type;
  int content_type_count = 0;
  for (const auto& [key, value] : headers) {
    if (key == "host") {
      ++host_count;
      host = value;
    } else if (key == "origin") {
      ++origin_count;
      origin = value;
    } else if (key == "content-type") {
      ++content_type_count;
      content_type = value;
    }
  }
  if (host_count != 1) {
    out.status = kHttpForbidden;
    out.error = "missing or duplicate Host header";
    return out;
  }
  const auto host_name = detail::ExtractAuthorityHost(host);
  if (!host_name) {
    out.status = kHttpForbidden;
    out.error = "invalid Host header";
    return out;
  }
  if (loopback_only && !detail::IsLoopbackHost(*host_name)) {
    out.status = kHttpForbidden;
    out.error = "non-loopback Host header refused";
    return out;
  }
  if (bound_port != 0) {
    if (const auto host_port = ExtractAuthorityPort(host);
        host_port && *host_port != bound_port) {
      out.status = kHttpForbidden;
      out.error = "Host header port does not match listener";
      return out;
    }
  }
  if (origin_count > 1) {
    out.status = kHttpForbidden;
    out.error = "duplicate Origin header refused";
    return out;
  }
  if (origin_count == 1) {
    if (!AllowedWebSocketOrigin(origin, host)) {
      out.status = kHttpForbidden;
      out.error = "cross-origin write request refused";
      return out;
    }
    out.allowed_origin = std::string{origin};
  }
  if (require_json_content_type &&
      (content_type_count != 1 ||
       !studio::http::IsJsonContentType(content_type))) {
    out.status = kHttpUnsupportedMediaType;
    out.error = "Content-Type must be application/json";
    return out;
  }
  out.ok = true;
  out.status = kHttpOk;
  return out;
}

std::string AllowedCorsOriginForHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers) {
  std::string_view host;
  int host_count = 0;
  std::string_view origin;
  int origin_count = 0;
  for (const auto& [key, value] : headers) {
    if (key == "host") {
      ++host_count;
      host = value;
    } else if (key == "origin") {
      ++origin_count;
      origin = value;
    }
  }
  if (origin_count == 1 && host_count == 1 &&
      AllowedWebSocketOrigin(origin, host)) {
    return std::string{origin};
  }
  return {};
}

void DisabledWritesManager::ObserveAutonomousState(
    const ::autonomous::AutonomousState& state, std::int64_t now_ns) {
  has_auto_state_ = true;
  last_auto_state_ns_ = now_ns;
  active_routine_index_ = static_cast<int>(state.routine_index());
  auto_phase_ = std::string{AutoPhaseName(state.phase())};
}

MotorTuningEntry* DisabledWritesManager::FindMotor(std::uint16_t motor_id) {
  for (auto& m : motors_) {
    if (m.id == motor_id) return &m;
  }
  return nullptr;
}

const MotorTuningEntry* DisabledWritesManager::FindMotor(
    std::uint16_t motor_id) const {
  for (const auto& m : motors_) {
    if (m.id == motor_id) return &m;
  }
  return nullptr;
}

ParamTuningEntry* DisabledWritesManager::FindParam(std::string_view subsystem,
                                                   std::string_view key) {
  for (auto& p : params_) {
    if (p.subsystem == subsystem && p.key == key) return &p;
  }
  return nullptr;
}

const ParamTuningEntry* DisabledWritesManager::FindParam(
    std::string_view subsystem, std::string_view key) const {
  for (const auto& p : params_) {
    if (p.subsystem == subsystem && p.key == key) return &p;
  }
  return nullptr;
}

void DisabledWritesManager::ObserveRegistryNodes(
    std::span<const talos::introspect::NodeSnapshot> nodes) {
  has_registry_observation_ = true;
  live_param_subsystems_.clear();
  for (const auto& node : nodes) {
    if (!node.alive) continue;
    for (const auto& src : node.sources) {
      if ((src.kind == talos::event::SourceKind::WATCHER ||
           src.kind == talos::event::SourceKind::FETCHER) &&
          src.name == ::tuning::topics::kParamCommand) {
        live_param_subsystems_.insert(node.name);
        break;
      }
    }
  }
  RecomputeParamLiveTunability();
}

void DisabledWritesManager::RecomputeParamLiveTunability() {
  for (auto& p : params_) {
    if (p.mechanism_static) {
      p.live_tunable = false;
    } else if (has_registry_observation_) {
      p.live_tunable = live_param_subsystems_.contains(p.subsystem);
    } else {
      p.live_tunable = param_topic_has_reader_;
    }
  }
}

ApiResponse DisabledWritesManager::HandleGetCapabilities(
    std::int64_t now_ns) const {
  const DisabledGate gate = gate_.Evaluate(now_ns);
  json doc{
      {"writes_enabled", writes_enabled_},
      {"auto_selector_available", writes_enabled_ && !routines_.empty()},
      {"tuning_available",
       writes_enabled_ && (!motors_.empty() || !params_.empty())},
      {"save_toml_supported", save_toml_supported_},
      {"disabled_gate", GateToJson(gate)},
  };
  return {kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandleGetAuto(std::int64_t now_ns) const {
  const DisabledGate gate = gate_.Evaluate(now_ns);
  const std::int64_t auto_fresh_window_ns = std::max<std::int64_t>(
      kMinAutoStateFreshNs, static_cast<std::int64_t>(command_timeout_us_) *
                                kNsPerUs * kAutoFreshTimeoutMultiplier);
  const bool active_fresh =
      has_auto_state_ && now_ns >= last_auto_state_ns_ &&
      (now_ns - last_auto_state_ns_) < auto_fresh_window_ns;

  json routines_json = json::array();
  for (const auto& r : routines_) {
    json entry{
        {"index", r.index},
        {"name", r.name},
        {"start_pose", nullptr},
    };
    if (r.start_pose) {
      entry["start_pose"] = json{
          {"x_m", r.start_pose->x_m},
          {"y_m", r.start_pose->y_m},
          {"yaw_rad", r.start_pose->yaw_rad},
      };
    }
    routines_json.push_back(std::move(entry));
  }
  json doc{
      {"writes_enabled", writes_enabled_},
      {"disabled_gate", GateToJson(gate)},
      {"routines", std::move(routines_json)},
      {"default_index", default_routine_index_},
      {"active_index", active_routine_index_},
      {"active_fresh", active_fresh},
      {"requested_index", requested_routine_index_.has_value()
                              ? json(*requested_routine_index_)
                              : json(nullptr)},
      {"last_request_id", last_auto_request_id_},
      {"phase", auto_phase_},
  };
  return {kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandlePostAutoSelect(std::string_view body,
                                                        std::int64_t now_ns) {
  if (!writes_enabled_) {
    return JsonError(kHttpMethodNotAllowed, "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return JsonError(kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object()) {
    return JsonError(kHttpBadRequest, "request body must be a JSON object");
  }
  int routine_index = -1;
  if (!ReadStrictIntField(req, "routine_index", routine_index)) {
    return JsonError(kHttpBadRequest,
                     "routine_index must be a non-negative integer");
  }
  if (routine_index < 0 ||
      static_cast<std::size_t>(routine_index) >= routines_.size() ||
      static_cast<std::size_t>(routine_index) > kMaxRoutineIndex) {
    return JsonError(kHttpBadRequest, "routine_index out of range");
  }
  bool seed_pose = false;
  if (req.contains("seed_pose")) {
    if (!req["seed_pose"].is_boolean()) {
      return JsonError(kHttpBadRequest, "seed_pose must be a boolean");
    }
    seed_pose = req["seed_pose"].get<bool>();
  }

  const std::uint32_t request_id = ++next_request_id_;
  const ::autonomous::AutonomousSelect cmd{
      static_cast<std::uint8_t>(routine_index), request_id, seed_pose};
  if (!PublishAutoSelect(cmd)) {
    return JsonError(kHttpServiceUnavailable,
                     "failed to publish /autonomous/command/select");
  }
  requested_routine_index_ = routine_index;
  last_auto_request_id_ = request_id;
  json doc{
      {"ok", true},
      {"requested_index", routine_index},
      {"request_id", request_id},
      {"seed_pose", seed_pose},
      {"disabled_gate", GateToJson(gate)},
  };
  return {kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandleGetTuning(std::int64_t now_ns) const {
  const DisabledGate gate = gate_.Evaluate(now_ns);
  json motors_json = json::array();
  for (const auto& m : motors_) {
    motors_json.push_back(json{
        {"id", m.id},
        {"name", m.name},
        {"motor_name", m.motor_name},
        {"subsystem", m.subsystem},
        {"controller",
         m.config.controller == talos::hardware::ControllerKind::kTalonFXS
             ? "TalonFXS"
             : "TalonFX"},
        {"is_follower", m.config.master_id != 0},
        {"max_velocity_rps", m.config.max_velocity_rps},
        {"saved", SnapshotToJson(m.saved)},
        {"requested",
         m.requested ? SnapshotToJson(*m.requested) : json(nullptr)},
        {"actual", m.actual ? SnapshotToJson(*m.actual) : json(nullptr)},
        {"last_status", m.last_status},
        {"last_request_id", m.last_request_id},
        {"dirty", m.dirty()},
    });
  }
  json params_json = json::array();
  for (const auto& p : params_) {
    params_json.push_back(json{
        {"subsystem", p.subsystem},
        {"key", p.key},
        {"key_id", std::to_string(p.key_id)},
        {"saved_value", p.saved_value},
        {"requested_value",
         p.requested_value ? json(*p.requested_value) : json(nullptr)},
        {"dirty", p.dirty()},
        {"live_tunable", p.live_tunable},
    });
  }
  json doc{
      {"writes_enabled", writes_enabled_},
      {"save_toml_supported", save_toml_supported_},
      {"config_path", config_path_},
      {"config_sha256", config_sha256_},
      {"disabled_gate", GateToJson(gate)},
      {"motors", std::move(motors_json)},
      {"params", std::move(params_json)},
  };
  return {kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandlePostTuningApply(std::string_view body,
                                                         std::int64_t now_ns) {
  if (!writes_enabled_) {
    return JsonError(kHttpMethodNotAllowed, "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return JsonError(kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return JsonError(kHttpBadRequest,
                     "request must be a JSON object with 'kind'");
  }
  const std::string kind = req["kind"].get<std::string>();

  if (kind == "motor") {
    int motor_id_int = -1;
    int slot_int = -1;
    if (!ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return JsonError(kHttpBadRequest, "motor_id must be a valid uint16");
    }
    if (!ReadStrictIntField(req, "slot", slot_int) ||
        static_cast<std::size_t>(slot_int) > kMaxMotorSlotIndex) {
      return JsonError(kHttpBadRequest, "slot must be 0, 1, or 2");
    }
    MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return JsonError(kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return JsonError(kHttpBadRequest,
                       "cannot tune follower motor directly; tune its leader");
    }
    if (!req.contains("gains")) {
      return JsonError(kHttpBadRequest, "missing gains object");
    }
    talos::hardware::MotorTuningRequest hw_req{};
    hw_req.motor_id = motor->id;
    hw_req.slot = static_cast<std::uint8_t>(slot_int);
    std::string parse_err;
    if (!ParseGainsObject(req["gains"], hw_req.gains, parse_err)) {
      return JsonError(kHttpBadRequest, parse_err);
    }
    if (!ReadFiniteDoubleField(req, "cruise_velocity_rps",
                               hw_req.cruise_velocity_rps) ||
        !ReadFiniteDoubleField(req, "acceleration_rps2",
                               hw_req.acceleration_rps2) ||
        !ReadFiniteDoubleField(req, "jerk_rps3", hw_req.jerk_rps3) ||
        !ReadFiniteDoubleField(req, "motion_magic_expo_kv",
                               hw_req.motion_magic_expo_kv) ||
        !ReadFiniteDoubleField(req, "motion_magic_expo_ka",
                               hw_req.motion_magic_expo_ka)) {
      return JsonError(kHttpBadRequest,
                       "MotionMagic fields must be finite numbers");
    }
    if (!talos::hardware::ValidateMotorTuning(motor->config, hw_req)) {
      return JsonError(
          kHttpBadRequest,
          "motor tuning values failed safety bounds (non-negative gains, "
          "cruise_velocity_rps <= max_velocity_rps)");
    }

    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::MotorTuningCommand cmd{
        request_id,
        motor->id,
        hw_req.slot,
        hw_req.gains.gravity_type == talos::hardware::GravityType::kArmCosine
            ? ::tuning::GravityKind::ARM_COSINE
            : ::tuning::GravityKind::ELEVATOR_STATIC,
        hw_req.gains.p,
        hw_req.gains.i,
        hw_req.gains.d,
        hw_req.gains.s,
        hw_req.gains.v,
        hw_req.gains.a,
        hw_req.gains.g,
        hw_req.cruise_velocity_rps,
        hw_req.acceleration_rps2,
        hw_req.jerk_rps3,
        hw_req.motion_magic_expo_kv,
        hw_req.motion_magic_expo_ka};
    if (!PublishMotorTuning(cmd)) {
      return JsonError(kHttpServiceUnavailable,
                       "failed to publish /talos/command/tuning");
    }
    if (!motor->requested) motor->requested = motor->saved;
    motor->requested->slots[hw_req.slot] = hw_req.gains;
    motor->requested->cruise_velocity_rps = hw_req.cruise_velocity_rps;
    motor->requested->acceleration_rps2 = hw_req.acceleration_rps2;
    motor->requested->jerk_rps3 = hw_req.jerk_rps3;
    motor->requested->motion_magic_expo_kv = hw_req.motion_magic_expo_kv;
    motor->requested->motion_magic_expo_ka = hw_req.motion_magic_expo_ka;
    motor->last_status = "PENDING";
    motor->last_request_id = request_id;
    return {kHttpOk, json{{"ok", true},
                          {"request_id", request_id},
                          {"disabled_gate", GateToJson(gate)}}
                         .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return JsonError(kHttpBadRequest, "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    if (IsForbiddenTuningParamKey(key)) {
      return JsonError(kHttpForbidden,
                       "refused to tune protected key '" + key + "'");
    }
    double value = 0.0;
    if (!ReadFiniteDoubleField(req, "value", value)) {
      return JsonError(kHttpBadRequest, "value must be a finite number");
    }
    ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return JsonError(kHttpBadRequest,
                       "unknown parameter '" + subsystem + "." + key + "'");
    }
    if (!param->live_tunable) {
      return JsonError(
          kHttpBadRequest,
          "parameter '" + subsystem + "." + key +
              "' is not live-tunable; save to TOML and restart instead");
    }
    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::ParamTuningCommand cmd{request_id, param->key_id, value,
                                           false};
    if (!PublishParamTuning(cmd)) {
      return JsonError(kHttpServiceUnavailable,
                       "failed to publish /talos/command/param");
    }
    param->requested_value = value;
    return {kHttpOk, json{{"ok", true},
                          {"request_id", request_id},
                          {"disabled_gate", GateToJson(gate)}}
                         .dump()};
  }

  return JsonError(kHttpBadRequest, "kind must be 'motor' or 'param'");
}

ApiResponse DisabledWritesManager::HandlePostTuningReset(std::string_view body,
                                                         std::int64_t now_ns) {
  if (!writes_enabled_) {
    return JsonError(kHttpMethodNotAllowed, "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return JsonError(kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return JsonError(kHttpBadRequest,
                     "request must be a JSON object with 'kind'");
  }
  const std::string kind = req["kind"].get<std::string>();

  if (kind == "motor") {
    int motor_id_int = -1;
    int slot_int = -1;
    if (!ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return JsonError(kHttpBadRequest, "motor_id must be a valid uint16");
    }
    if (!ReadStrictIntField(req, "slot", slot_int) ||
        static_cast<std::size_t>(slot_int) > kMaxMotorSlotIndex) {
      return JsonError(kHttpBadRequest, "slot must be 0, 1, or 2");
    }
    MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return JsonError(kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return JsonError(kHttpBadRequest, "cannot reset follower motor directly");
    }
    const auto slot = static_cast<std::uint8_t>(slot_int);
    const talos::hardware::Gains& g = motor->saved.slots[slot];
    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::MotorTuningCommand cmd{
        request_id,
        motor->id,
        slot,
        g.gravity_type == talos::hardware::GravityType::kArmCosine
            ? ::tuning::GravityKind::ARM_COSINE
            : ::tuning::GravityKind::ELEVATOR_STATIC,
        g.p,
        g.i,
        g.d,
        g.s,
        g.v,
        g.a,
        g.g,
        motor->saved.cruise_velocity_rps,
        motor->saved.acceleration_rps2,
        motor->saved.jerk_rps3,
        motor->saved.motion_magic_expo_kv,
        motor->saved.motion_magic_expo_ka};
    if (!PublishMotorTuning(cmd)) {
      return JsonError(kHttpServiceUnavailable,
                       "failed to publish /talos/command/tuning");
    }
    if (motor->requested) {
      motor->requested->slots[slot] = motor->saved.slots[slot];
      motor->requested->cruise_velocity_rps = motor->saved.cruise_velocity_rps;
      motor->requested->acceleration_rps2 = motor->saved.acceleration_rps2;
      motor->requested->jerk_rps3 = motor->saved.jerk_rps3;
      motor->requested->motion_magic_expo_kv =
          motor->saved.motion_magic_expo_kv;
      motor->requested->motion_magic_expo_ka =
          motor->saved.motion_magic_expo_ka;
      if (*motor->requested == motor->saved) motor->requested.reset();
    }
    motor->last_status = "PENDING";
    motor->last_request_id = request_id;
    return {kHttpOk, json{{"ok", true},
                          {"request_id", request_id},
                          {"disabled_gate", GateToJson(gate)}}
                         .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return JsonError(kHttpBadRequest, "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return JsonError(kHttpBadRequest,
                       "unknown parameter '" + subsystem + "." + key + "'");
    }
    if (!param->live_tunable) {
      return JsonError(
          kHttpBadRequest,
          "parameter '" + subsystem + "." + key +
              "' is not live-tunable; save to TOML and restart instead");
    }
    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::ParamTuningCommand cmd{request_id, param->key_id,
                                           param->saved_value, true};
    if (!PublishParamTuning(cmd)) {
      return JsonError(kHttpServiceUnavailable,
                       "failed to publish /talos/command/param");
    }
    param->requested_value.reset();
    return {kHttpOk, json{{"ok", true},
                          {"request_id", request_id},
                          {"disabled_gate", GateToJson(gate)}}
                         .dump()};
  }

  return JsonError(kHttpBadRequest, "kind must be 'motor' or 'param'");
}

ApiResponse DisabledWritesManager::HandlePostTuningPatch(
    std::string_view body) {
  if (!writes_enabled_) {
    return JsonError(kHttpMethodNotAllowed, "disabled writes are not enabled");
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return JsonError(kHttpBadRequest,
                     "request must be a JSON object with 'kind'");
  }
  const std::string kind = req["kind"].get<std::string>();

  if (kind == "motor") {
    int motor_id_int = -1;
    if (!ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return JsonError(kHttpBadRequest, "motor_id must be a valid uint16");
    }
    std::optional<std::uint8_t> slot;
    if (req.contains("slot") && !req["slot"].is_null()) {
      int slot_int = -1;
      if (!ReadStrictIntField(req, "slot", slot_int) ||
          static_cast<std::size_t>(slot_int) > kMaxMotorSlotIndex) {
        return JsonError(kHttpBadRequest, "slot must be 0, 1, or 2");
      }
      slot = static_cast<std::uint8_t>(slot_int);
    }
    const MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return JsonError(kHttpBadRequest, "unknown motor_id");
    }
    const MotorTuningSnapshot& desired =
        motor->requested ? *motor->requested : motor->saved;
    const TomlPatchResult preview =
        BuildMotorPatchPreview(config_path_, motor->subsystem,
                               motor->motor_name, slot, desired, motor->saved);
    if (!preview.ok) return JsonError(preview.status, preview.error);
    return {kHttpOk, json{{"ok", true},
                          {"target_file", preview.target_file},
                          {"toml_patch", preview.toml_patch}}
                         .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return JsonError(kHttpBadRequest, "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    if (IsForbiddenTuningParamKey(key)) {
      return JsonError(kHttpForbidden,
                       "refused to patch protected key '" + key + "'");
    }
    const ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return JsonError(kHttpBadRequest,
                       "unknown parameter '" + subsystem + "." + key + "'");
    }
    double value =
        param->requested_value ? *param->requested_value : param->saved_value;
    if (req.contains("value") && !req["value"].is_null()) {
      if (!ReadFiniteDoubleField(req, "value", value)) {
        return JsonError(kHttpBadRequest, "value must be a finite number");
      }
    }
    const TomlPatchResult preview =
        BuildParamPatchPreview(config_path_, subsystem, key, value);
    if (!preview.ok) return JsonError(preview.status, preview.error);
    return {kHttpOk, json{{"ok", true},
                          {"target_file", preview.target_file},
                          {"toml_patch", preview.toml_patch}}
                         .dump()};
  }

  return JsonError(kHttpBadRequest, "kind must be 'motor' or 'param'");
}

ApiResponse DisabledWritesManager::HandlePostTuningSave(std::string_view body,
                                                        std::int64_t now_ns) {
  if (!writes_enabled_) {
    return JsonError(kHttpMethodNotAllowed, "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return JsonError(kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return JsonError(kHttpBadRequest,
                     "request must be a JSON object with 'kind'");
  }
  std::string expected_sha256;
  if (req.contains("expected_sha256") && !req["expected_sha256"].is_null()) {
    if (!req["expected_sha256"].is_string()) {
      return JsonError(kHttpBadRequest, "expected_sha256 must be a string");
    }
    expected_sha256 = req["expected_sha256"].get<std::string>();
  }

  const std::string kind = req["kind"].get<std::string>();
  const auto format_save_error = [](const TomlPatchResult& res) -> ApiResponse {
    json doc{{"ok", false}, {"error", res.error}};
    if (!res.error_code.empty()) doc["code"] = res.error_code;
    if (!res.expected_sha256.empty()) {
      doc["expected_sha256"] = res.expected_sha256;
    }
    if (!res.sha256.empty()) doc["actual_sha256"] = res.sha256;
    return {res.status, doc.dump()};
  };

  if (kind == "motor") {
    if (!save_toml_supported_) {
      return JsonError(
          kHttpNotImplemented,
          "TOML save is not enabled (no writable --config-write-root)");
    }
    int motor_id_int = -1;
    int slot_int = -1;
    if (!ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return JsonError(kHttpBadRequest, "motor_id must be a valid uint16");
    }
    if (!ReadStrictIntField(req, "slot", slot_int) ||
        static_cast<std::size_t>(slot_int) > kMaxMotorSlotIndex) {
      return JsonError(kHttpBadRequest, "slot must be 0, 1, or 2");
    }
    MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return JsonError(kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return JsonError(kHttpBadRequest, "cannot save follower motor directly");
    }
    const auto slot = static_cast<std::uint8_t>(slot_int);
    const MotorTuningSnapshot desired =
        motor->requested ? *motor->requested : motor->saved;
    const TomlPatchResult saved = SaveMotorTomlPatch(
        config_path_, write_root_, motor->subsystem, motor->motor_name, slot,
        desired, motor->saved, expected_sha256);
    if (!saved.ok) return format_save_error(saved);

    motor->saved.slots[slot] = desired.slots[slot];
    motor->saved.cruise_velocity_rps = desired.cruise_velocity_rps;
    motor->saved.acceleration_rps2 = desired.acceleration_rps2;
    motor->saved.jerk_rps3 = desired.jerk_rps3;
    motor->saved.motion_magic_expo_kv = desired.motion_magic_expo_kv;
    motor->saved.motion_magic_expo_ka = desired.motion_magic_expo_ka;
    if (motor->requested && *motor->requested == motor->saved) {
      motor->requested.reset();
    }
    config_sha256_ = saved.sha256;
    return {kHttpOk, json{{"ok", true},
                          {"path", saved.target_file},
                          {"sha256", saved.sha256},
                          {"toml_patch", saved.toml_patch}}
                         .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return JsonError(kHttpBadRequest, "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    if (IsForbiddenTuningParamKey(key)) {
      return JsonError(kHttpForbidden,
                       "refused to save protected key '" + key + "'");
    }
    if (!save_toml_supported_) {
      return JsonError(
          kHttpNotImplemented,
          "TOML save is not enabled (no writable --config-write-root)");
    }
    ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return JsonError(kHttpBadRequest,
                       "unknown parameter '" + subsystem + "." + key + "'");
    }
    double value =
        param->requested_value ? *param->requested_value : param->saved_value;
    if (req.contains("value") && !req["value"].is_null()) {
      if (!ReadFiniteDoubleField(req, "value", value)) {
        return JsonError(kHttpBadRequest, "value must be a finite number");
      }
    }
    const TomlPatchResult saved = SaveParamTomlPatch(
        config_path_, write_root_, subsystem, key, value, expected_sha256);
    if (!saved.ok) return format_save_error(saved);

    param->saved_value = value;
    param->requested_value.reset();
    config_sha256_ = saved.sha256;
    return {kHttpOk, json{{"ok", true},
                          {"path", saved.target_file},
                          {"sha256", saved.sha256},
                          {"toml_patch", saved.toml_patch}}
                         .dump()};
  }

  return JsonError(kHttpBadRequest, "kind must be 'motor' or 'param'");
}

}  // namespace studio
