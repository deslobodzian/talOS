#include <algorithm>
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
#include "studio/bridge/disabled_writes_internal.h"
#include "studio/http/loopback.h"

namespace studio {
namespace {

using json = nlohmann::json;

constexpr std::int64_t kNsPerUs = 1'000;
constexpr std::int64_t kMinAutoStateFreshNs = 1'000'000'000;
constexpr int kAutoFreshTimeoutMultiplier = 5;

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

namespace disabled_writes_internal {

json GateToJson(const DisabledGate& gate) {
  return json{
      {"allowed", gate.allowed},           {"reason", gate.reason},
      {"ds_connected", gate.ds_connected}, {"ds_enabled", gate.ds_enabled},
      {"hw_enabled", gate.hw_enabled},     {"hw_fresh", gate.hw_fresh},
      {"ds_fresh", gate.ds_fresh},
  };
}

ApiResponse JsonError(int status, std::string_view message,
                      const DisabledGate* gate) {
  json doc{{"ok", false}, {"error", message}};
  if (gate != nullptr) doc["disabled_gate"] = GateToJson(*gate);
  return {status, doc.dump()};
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

}  // namespace disabled_writes_internal

WriteSecurityResult CheckWriteRequestHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    std::uint16_t bound_port, bool loopback_only,
    bool require_json_content_type) {
  const studio::http::WriteOriginCheck checked =
      studio::http::CheckWriteOriginHeaders(
          headers, studio::http::WriteOriginPolicy{
                       .bound_port = bound_port,
                       .loopback_only = loopback_only,
                       .require_json_content_type = require_json_content_type,
                       .allow_https_origin = true,
                       .allow_default_origin_port = true,
                       .allow_matching_host_origin = true,
                   });
  return WriteSecurityResult{
      .ok = checked.ok,
      .status = checked.status,
      .error = checked.error,
      .allowed_origin = checked.allowed_origin,
  };
}

std::string AllowedCorsOriginForHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers) {
  return studio::http::AllowedCorsOriginForHeaders(
      headers, /*allow_https=*/true, /*allow_default_port=*/true,
      /*allow_matching_host=*/true);
}

void DisabledWritesManager::ObserveAutonomousState(
    const ::autonomous::AutonomousState& state, std::int64_t now_ns) {
  has_auto_state_ = true;
  last_auto_state_ns_ = now_ns;
  active_routine_index_ = static_cast<int>(state.routine_index());
  auto_phase_ = std::string{AutoPhaseName(state.phase())};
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
      {"disabled_gate", disabled_writes_internal::GateToJson(gate)},
  };
  return {disabled_writes_internal::kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandleGetAuto(std::int64_t now_ns) const {
  const DisabledGate gate = gate_.Evaluate(now_ns);
  const std::int64_t auto_fresh_window_ns = std::max<std::int64_t>(
      kMinAutoStateFreshNs, static_cast<std::int64_t>(command_timeout_us_) *
                                kNsPerUs * kAutoFreshTimeoutMultiplier);
  const bool active_fresh =
      has_auto_state_ && now_ns >= last_auto_state_ns_ &&
      (now_ns - last_auto_state_ns_) < auto_fresh_window_ns;

  const auto pose_to_json = [](const AutoStartPose& p) {
    return json{
        {"x_m", p.x_m},
        {"y_m", p.y_m},
        {"yaw_rad", p.yaw_rad},
    };
  };

  json routines_json = json::array();
  for (const auto& r : routines_) {
    json steps_json = json::array();
    for (const auto& step : r.steps) {
      steps_json.push_back(json{
          {"index", step.index},
          {"raw", step.raw},
          {"kind", step.kind},
          {"label", step.label},
          {"target_name",
           step.target_name ? json(*step.target_name) : json(nullptr)},
          {"target_pose",
           step.target_pose ? pose_to_json(*step.target_pose) : json(nullptr)},
          {"estimated_duration_s", step.estimated_duration_s
                                       ? json(*step.estimated_duration_s)
                                       : json(nullptr)},
      });
    }

    json waypoints_json = json::array();
    for (const auto& wp : r.waypoints) {
      waypoints_json.push_back(json{
          {"x_m", wp.x_m},
          {"y_m", wp.y_m},
          {"yaw_rad", wp.yaw_rad},
          {"label", wp.label},
          {"kind", wp.kind},
          {"step_index", wp.step_index},
      });
    }

    json trajectory_json = json::array();
    for (const auto& pt : r.trajectory) {
      trajectory_json.push_back(json{
          {"x_m", pt.x_m},
          {"y_m", pt.y_m},
          {"yaw_rad", pt.yaw_rad},
          {"t_s", pt.t_s},
      });
    }

    json entry{
        {"index", r.index},
        {"name", r.name},
        {"start_pose",
         r.start_pose ? pose_to_json(*r.start_pose) : json(nullptr)},
        {"start_pose_tolerance_m", r.start_pose_tolerance_m},
        {"start_heading_tolerance_rad", r.start_heading_tolerance_rad},
        {"estimated_duration_s", r.estimated_duration_s},
        {"steps", std::move(steps_json)},
        {"waypoints", std::move(waypoints_json)},
        {"trajectory", std::move(trajectory_json)},
    };
    routines_json.push_back(std::move(entry));
  }
  json doc{
      {"writes_enabled", writes_enabled_},
      {"disabled_gate", disabled_writes_internal::GateToJson(gate)},
      {"field",
       json{
           {"length_m", auto_field_.length_m},
           {"width_m", auto_field_.width_m},
           {"alliance_flip", auto_field_.alliance_flip},
       }},
      {"start_pose_tolerance_m", start_pose_tolerance_m_},
      {"start_heading_tolerance_rad", start_heading_tolerance_rad_},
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
  if (robot_footprint_) {
    doc["robot_footprint"] = json{
        {"length_m", robot_footprint_->length_m},
        {"width_m", robot_footprint_->width_m},
    };
  }
  return {disabled_writes_internal::kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandlePostAutoSelect(std::string_view body,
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
  if (req.is_discarded() || !req.is_object()) {
    return dwi::JsonError(dwi::kHttpBadRequest,
                          "request body must be a JSON object");
  }
  int routine_index = -1;
  if (!dwi::ReadStrictIntField(req, "routine_index", routine_index)) {
    return dwi::JsonError(dwi::kHttpBadRequest,
                          "routine_index must be a non-negative integer");
  }
  if (routine_index < 0 ||
      static_cast<std::size_t>(routine_index) >= routines_.size() ||
      static_cast<std::size_t>(routine_index) > dwi::kMaxRoutineIndex) {
    return dwi::JsonError(dwi::kHttpBadRequest, "routine_index out of range");
  }
  bool seed_pose = false;
  if (req.contains("seed_pose")) {
    if (!req["seed_pose"].is_boolean()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "seed_pose must be a boolean");
    }
    seed_pose = req["seed_pose"].get<bool>();
  }

  const std::uint32_t request_id = ++next_request_id_;
  const ::autonomous::AutonomousSelect cmd{
      static_cast<std::uint8_t>(routine_index), request_id, seed_pose};
  if (!PublishAutoSelect(cmd)) {
    return dwi::JsonError(dwi::kHttpServiceUnavailable,
                          "failed to publish /autonomous/command/select");
  }
  requested_routine_index_ = routine_index;
  last_auto_request_id_ = request_id;
  json doc{
      {"ok", true},
      {"requested_index", routine_index},
      {"request_id", request_id},
      {"seed_pose", seed_pose},
      {"disabled_gate", dwi::GateToJson(gate)},
  };
  return {dwi::kHttpOk, doc.dump()};
}

ApiResponse DisabledWritesManager::HandlePostTuningPatch(
    std::string_view body) {
  namespace dwi = disabled_writes_internal;
  if (!writes_enabled_) {
    return dwi::JsonError(dwi::kHttpMethodNotAllowed,
                          "disabled writes are not enabled");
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
    if (!dwi::ReadStrictIntField(req, "motor_id", motor_id_int) ||
        motor_id_int > std::numeric_limits<std::uint16_t>::max()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "motor_id must be a valid uint16");
    }
    std::optional<std::uint8_t> slot;
    if (req.contains("slot") && !req["slot"].is_null()) {
      int slot_int = -1;
      if (!dwi::ReadStrictIntField(req, "slot", slot_int) ||
          static_cast<std::size_t>(slot_int) > dwi::kMaxMotorSlotIndex) {
        return dwi::JsonError(dwi::kHttpBadRequest, "slot must be 0, 1, or 2");
      }
      slot = static_cast<std::uint8_t>(slot_int);
    }
    const MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return dwi::JsonError(dwi::kHttpBadRequest, "unknown motor_id");
    }
    const MotorTuningSnapshot& desired =
        motor->requested ? *motor->requested : motor->saved;
    const TomlPatchResult preview =
        BuildMotorPatchPreview(config_path_, motor->subsystem,
                               motor->motor_name, slot, desired, motor->saved);
    if (!preview.ok) return dwi::JsonError(preview.status, preview.error);
    return {dwi::kHttpOk, json{{"ok", true},
                               {"target_file", preview.target_file},
                               {"toml_patch", preview.toml_patch}}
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
                            "refused to patch protected key '" + key + "'");
    }
    const ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "unknown parameter '" + subsystem + "." + key + "'");
    }
    double value =
        param->requested_value ? *param->requested_value : param->saved_value;
    if (req.contains("value") && !req["value"].is_null()) {
      if (!dwi::ReadFiniteDoubleField(req, "value", value)) {
        return dwi::JsonError(dwi::kHttpBadRequest,
                              "value must be a finite number");
      }
    }
    const TomlPatchResult preview =
        BuildParamPatchPreview(config_path_, subsystem, key, value);
    if (!preview.ok) return dwi::JsonError(preview.status, preview.error);
    return {dwi::kHttpOk, json{{"ok", true},
                               {"target_file", preview.target_file},
                               {"toml_patch", preview.toml_patch}}
                              .dump()};
  }

  return dwi::JsonError(dwi::kHttpBadRequest,
                        "kind must be 'motor' or 'param'");
}

std::optional<ApiResponse> DisabledWritesManager::PrepareTuningSave(
    std::string_view body, std::int64_t now_ns,
    TuningSavePlan& out_plan) const {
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
  std::string expected_sha256;
  if (req.contains("expected_sha256") && !req["expected_sha256"].is_null()) {
    if (!req["expected_sha256"].is_string()) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "expected_sha256 must be a string");
    }
    expected_sha256 = req["expected_sha256"].get<std::string>();
  }

  const std::string kind = req["kind"].get<std::string>();
  if (kind == "motor") {
    if (!save_toml_supported_) {
      return dwi::JsonError(
          dwi::kHttpNotImplemented,
          "TOML save is not enabled (no writable --config-write-root)");
    }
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
    const MotorTuningEntry* motor =
        FindMotor(static_cast<std::uint16_t>(motor_id_int));
    if (motor == nullptr) {
      return dwi::JsonError(dwi::kHttpBadRequest, "unknown motor_id");
    }
    if (motor->config.master_id != 0) {
      return dwi::JsonError(dwi::kHttpBadRequest,
                            "cannot save follower motor directly");
    }
    out_plan.kind = TuningSavePlan::Kind::kMotor;
    out_plan.config_path = config_path_;
    out_plan.write_root = write_root_;
    out_plan.expected_sha256 = std::move(expected_sha256);
    out_plan.motor_id = motor->id;
    out_plan.slot = static_cast<std::uint8_t>(slot_int);
    out_plan.subsystem = motor->subsystem;
    out_plan.motor_name = motor->motor_name;
    out_plan.desired_motor =
        motor->requested ? *motor->requested : motor->saved;
    out_plan.saved_motor = motor->saved;
    return std::nullopt;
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
                            "refused to save protected key '" + key + "'");
    }
    if (!save_toml_supported_) {
      return dwi::JsonError(
          dwi::kHttpNotImplemented,
          "TOML save is not enabled (no writable --config-write-root)");
    }
    const ParamTuningEntry* param = FindParam(subsystem, key);
    if (param == nullptr) {
      return dwi::JsonError(
          dwi::kHttpBadRequest,
          "unknown parameter '" + subsystem + "." + key + "'");
    }
    double value =
        param->requested_value ? *param->requested_value : param->saved_value;
    if (req.contains("value") && !req["value"].is_null()) {
      if (!dwi::ReadFiniteDoubleField(req, "value", value)) {
        return dwi::JsonError(dwi::kHttpBadRequest,
                              "value must be a finite number");
      }
    }
    out_plan.kind = TuningSavePlan::Kind::kParam;
    out_plan.config_path = config_path_;
    out_plan.write_root = write_root_;
    out_plan.expected_sha256 = std::move(expected_sha256);
    out_plan.subsystem = subsystem;
    out_plan.param_key = key;
    out_plan.param_value = value;
    return std::nullopt;
  }

  return dwi::JsonError(dwi::kHttpBadRequest,
                        "kind must be 'motor' or 'param'");
}

DisabledWritesManager::TuningSaveOutcome
DisabledWritesManager::ExecuteTuningSave(TuningSavePlan plan) {
  TuningSaveOutcome outcome;
  outcome.plan = std::move(plan);
  if (outcome.plan.kind == TuningSavePlan::Kind::kMotor) {
    outcome.result = SaveMotorTomlPatch(
        outcome.plan.config_path, outcome.plan.write_root,
        outcome.plan.subsystem, outcome.plan.motor_name, outcome.plan.slot,
        outcome.plan.desired_motor, outcome.plan.saved_motor,
        outcome.plan.expected_sha256);
  } else {
    outcome.result = SaveParamTomlPatch(
        outcome.plan.config_path, outcome.plan.write_root,
        outcome.plan.subsystem, outcome.plan.param_key,
        outcome.plan.param_value, outcome.plan.expected_sha256);
  }
  return outcome;
}

ApiResponse DisabledWritesManager::ApplyTuningSaveOutcome(
    const TuningSaveOutcome& outcome, std::uint64_t generation) {
  namespace dwi = disabled_writes_internal;
  const TomlPatchResult& saved = outcome.result;
  if (!saved.ok) {
    json doc{{"ok", false}, {"error", saved.error}};
    if (!saved.error_code.empty()) doc["code"] = saved.error_code;
    if (!saved.expected_sha256.empty()) {
      doc["expected_sha256"] = saved.expected_sha256;
    }
    if (!saved.sha256.empty()) doc["actual_sha256"] = saved.sha256;
    return {saved.status, doc.dump()};
  }

  if (generation == config_generation_) {
    if (outcome.plan.kind == TuningSavePlan::Kind::kMotor) {
      if (MotorTuningEntry* motor = FindMotor(outcome.plan.motor_id)) {
        motor->saved.slots[outcome.plan.slot] =
            outcome.plan.desired_motor.slots[outcome.plan.slot];
        motor->saved.cruise_velocity_rps =
            outcome.plan.desired_motor.cruise_velocity_rps;
        motor->saved.acceleration_rps2 =
            outcome.plan.desired_motor.acceleration_rps2;
        motor->saved.jerk_rps3 = outcome.plan.desired_motor.jerk_rps3;
        motor->saved.motion_magic_expo_kv =
            outcome.plan.desired_motor.motion_magic_expo_kv;
        motor->saved.motion_magic_expo_ka =
            outcome.plan.desired_motor.motion_magic_expo_ka;
        if (motor->requested && *motor->requested == motor->saved) {
          motor->requested.reset();
        }
      }
    } else {
      if (ParamTuningEntry* param =
              FindParam(outcome.plan.subsystem, outcome.plan.param_key)) {
        param->saved_value = outcome.plan.param_value;
        param->requested_value.reset();
      }
    }
    config_sha256_ = saved.sha256;
  }

  return {dwi::kHttpOk, json{{"ok", true},
                             {"path", saved.target_file},
                             {"sha256", saved.sha256},
                             {"toml_patch", saved.toml_patch}}
                            .dump()};
}

ApiResponse DisabledWritesManager::HandlePostTuningSave(std::string_view body,
                                                        std::int64_t now_ns) {
  TuningSavePlan plan;
  if (auto immediate = PrepareTuningSave(body, now_ns, plan)) {
    return *immediate;
  }
  const TuningSaveOutcome outcome = ExecuteTuningSave(std::move(plan));
  return ApplyTuningSaveOutcome(outcome, config_generation_);
}

std::optional<ApiResponse> DisabledWritesManager::StartPostTuningSave(
    std::string_view body, std::int64_t now_ns,
    std::function<void(TuningSaveOutcome, std::uint64_t)> on_done) {
  namespace dwi = disabled_writes_internal;
  if (save_in_flight_) {
    return dwi::JsonError(dwi::kHttpConflict,
                          "another tuning save is already in progress");
  }
  TuningSavePlan plan;
  if (auto immediate = PrepareTuningSave(body, now_ns, plan)) {
    return immediate;
  }
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    if (!save_worker_.joinable()) {
      save_stop_ = false;
      save_worker_ = std::thread([this]() { SaveWorkerLoop(); });
    }
    save_in_flight_ = true;
    pending_save_ = PendingSave{
        .plan = std::move(plan),
        .generation = config_generation_,
        .on_done = std::move(on_done),
    };
  }
  save_cv_.notify_one();
  return std::nullopt;
}

ApiResponse DisabledWritesManager::CompletePostTuningSave(
    const TuningSaveOutcome& outcome, std::uint64_t generation) {
  if (generation == config_generation_) {
    save_in_flight_ = false;
  }
  return ApplyTuningSaveOutcome(outcome, generation);
}

void DisabledWritesManager::SaveWorkerLoop() {
  for (;;) {
    PendingSave task;
    {
      std::unique_lock<std::mutex> lock(save_mutex_);
      save_cv_.wait(
          lock, [this]() { return save_stop_ || pending_save_.has_value(); });
      if (!pending_save_.has_value()) return;
      task = std::move(*pending_save_);
      pending_save_.reset();
    }

    TuningSaveOutcome outcome = ExecuteTuningSave(std::move(task.plan));

    bool stopping = false;
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      stopping = save_stop_;
    }
    if (!stopping && task.on_done) {
      task.on_done(std::move(outcome), task.generation);
    }
  }
}

}  // namespace studio
