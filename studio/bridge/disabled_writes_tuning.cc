// Live motor and parameter tuning REST API handlers for DisabledWritesManager.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/disabled_writes_internal.h"
#include "talOS/hardware/tuning.h"

namespace studio {
namespace {

using json = nlohmann::json;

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

bool ParseGainsObject(const json& obj, talos::hardware::Gains& out,
                      std::string& error) {
  namespace dwi = disabled_writes_internal;
  if (!obj.is_object()) {
    error = "gains must be an object";
    return false;
  }
  if (!dwi::ReadFiniteDoubleField(obj, "p", out.p) ||
      !dwi::ReadFiniteDoubleField(obj, "i", out.i) ||
      !dwi::ReadFiniteDoubleField(obj, "d", out.d) ||
      !dwi::ReadFiniteDoubleField(obj, "s", out.s) ||
      !dwi::ReadFiniteDoubleField(obj, "v", out.v) ||
      !dwi::ReadFiniteDoubleField(obj, "a", out.a) ||
      !dwi::ReadFiniteDoubleField(obj, "g", out.g)) {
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

}  // namespace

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
      {"disabled_gate", disabled_writes_internal::GateToJson(gate)},
      {"motors", std::move(motors_json)},
      {"params", std::move(params_json)},
  };
  return {disabled_writes_internal::kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandlePostTuningApply(std::string_view body,
                                                         std::int64_t now_ns) {
  namespace dwi = disabled_writes_internal;
  if (!writes_enabled_) {
    return dwi::JsonError(dwi::kHttpMethodNotAllowed,
                          "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return dwi::JsonError(dwi::kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return dwi::JsonError(dwi::kHttpBadRequest,
                          "request must be a JSON object with 'kind'");
  }
  const std::string kind = req["kind"].get<std::string>();

  if (kind == "motor") {
    int motor_id_int = -1;
    int slot_int = -1;
    if (!dwi::ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "motor_id must be a valid uint16");
    }
    if (!dwi::ReadStrictIntField(req, "slot", slot_int) ||
        static_cast<std::size_t>(slot_int) > dwi::kMaxMotorSlotIndex) {
      return dwi::JsonError(dwi::kHttpBadRequest, "slot must be 0, 1, or 2");
    }
    MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return dwi::JsonError(dwi::kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "cannot tune follower motor directly; tune its leader");
    }
    if (!req.contains("gains")) {
      return dwi::JsonError(dwi::kHttpBadRequest, "missing gains object");
    }
    talos::hardware::MotorTuningRequest hw_req{};
    hw_req.motor_id = motor->id;
    hw_req.slot = static_cast<std::uint8_t>(slot_int);
    std::string parse_err;
    if (!ParseGainsObject(req["gains"], hw_req.gains, parse_err)) {
      return dwi::JsonError(dwi::kHttpBadRequest, parse_err);
    }
    if (!dwi::ReadFiniteDoubleField(req, "cruise_velocity_rps",
                                    hw_req.cruise_velocity_rps) ||
        !dwi::ReadFiniteDoubleField(req, "acceleration_rps2",
                                    hw_req.acceleration_rps2) ||
        !dwi::ReadFiniteDoubleField(req, "jerk_rps3", hw_req.jerk_rps3) ||
        !dwi::ReadFiniteDoubleField(req, "motion_magic_expo_kv",
                                    hw_req.motion_magic_expo_kv) ||
        !dwi::ReadFiniteDoubleField(req, "motion_magic_expo_ka",
                                    hw_req.motion_magic_expo_ka)) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "MotionMagic fields must be finite numbers");
    }
    if (!talos::hardware::ValidateMotorTuning(motor->config, hw_req)) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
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
      return dwi::JsonError(dwi::kHttpServiceUnavailable,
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
    return {dwi::kHttpOk, json{{"ok", true},
                               {"request_id", request_id},
                               {"disabled_gate", dwi::GateToJson(gate)}}
                              .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    if (IsForbiddenTuningParamKey(key)) {
      return dwi::JsonError(dwi::kHttpForbidden,
                            "refused to tune protected key '" + key + "'");
    }
    double value = 0.0;
    if (!dwi::ReadFiniteDoubleField(req, "value", value)) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "value must be a finite number");
    }
    ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "unknown parameter '" + subsystem + "." + key + "'");
    }
    if (!param->live_tunable) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "parameter '" + subsystem + "." + key +
              "' is not live-tunable; save to TOML and restart instead");
    }
    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::ParamTuningCommand cmd{request_id, param->key_id, value,
                                           false};
    if (!PublishParamTuning(cmd)) {
      return dwi::JsonError(dwi::kHttpServiceUnavailable,
                            "failed to publish /talos/command/param");
    }
    param->requested_value = value;
    return {dwi::kHttpOk, json{{"ok", true},
                               {"request_id", request_id},
                               {"disabled_gate", dwi::GateToJson(gate)}}
                              .dump()};
  }

  return dwi::JsonError(dwi::kHttpBadRequest,
                        "kind must be 'motor' or 'param'");
}

ApiResponse DisabledWritesManager::HandlePostTuningReset(std::string_view body,
                                                         std::int64_t now_ns) {
  namespace dwi = disabled_writes_internal;
  if (!writes_enabled_) {
    return dwi::JsonError(dwi::kHttpMethodNotAllowed,
                          "disabled writes are not enabled");
  }
  const DisabledGate gate = gate_.Evaluate(now_ns);
  if (!gate.allowed) {
    return dwi::JsonError(dwi::kHttpConflict, gate.reason, &gate);
  }
  const json req = json::parse(body, nullptr, false);
  if (req.is_discarded() || !req.is_object() || !req.contains("kind") ||
      !req["kind"].is_string()) {
    return dwi::JsonError(dwi::kHttpBadRequest,
                          "request must be a JSON object with 'kind'");
  }
  const std::string kind = req["kind"].get<std::string>();

  if (kind == "motor") {
    int motor_id_int = -1;
    int slot_int = -1;
    if (!dwi::ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "motor_id must be a valid uint16");
    }
    if (!dwi::ReadStrictIntField(req, "slot", slot_int) ||
        static_cast<std::size_t>(slot_int) > dwi::kMaxMotorSlotIndex) {
      return dwi::JsonError(dwi::kHttpBadRequest, "slot must be 0, 1, or 2");
    }
    MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return dwi::JsonError(dwi::kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "cannot reset follower motor directly");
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
      return dwi::JsonError(dwi::kHttpServiceUnavailable,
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
    return {dwi::kHttpOk, json{{"ok", true},
                               {"request_id", request_id},
                               {"disabled_gate", dwi::GateToJson(gate)}}
                              .dump()};
  }

  if (kind == "param") {
    if (!req.contains("subsystem") || !req["subsystem"].is_string() ||
        !req.contains("key") || !req["key"].is_string()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "subsystem and key must be strings");
    }
    const std::string subsystem = req["subsystem"].get<std::string>();
    const std::string key = req["key"].get<std::string>();
    ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "unknown parameter '" + subsystem + "." + key + "'");
    }
    if (!param->live_tunable) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "parameter '" + subsystem + "." + key +
              "' is not live-tunable; save to TOML and restart instead");
    }
    const std::uint32_t request_id = ++next_request_id_;
    const ::tuning::ParamTuningCommand cmd{request_id, param->key_id,
                                           param->saved_value, true};
    if (!PublishParamTuning(cmd)) {
      return dwi::JsonError(dwi::kHttpServiceUnavailable,
                            "failed to publish /talos/command/param");
    }
    param->requested_value.reset();
    return {dwi::kHttpOk, json{{"ok", true},
                               {"request_id", request_id},
                               {"disabled_gate", dwi::GateToJson(gate)}}
                              .dump()};
  }

  return dwi::JsonError(dwi::kHttpBadRequest,
                        "kind must be 'motor' or 'param'");
}

}  // namespace studio
