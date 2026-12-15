#pragma once

// Package-private helpers and shared HTTP/tuning constants for
// //studio/bridge:disabled_writes.

#include <cstddef>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

#include "studio/bridge/disabled_writes.h"

namespace studio::disabled_writes_internal {

inline constexpr std::size_t kMaxMotorSlotIndex = 2;
inline constexpr std::size_t kMaxRoutineIndex = 255;

inline constexpr int kHttpOk = 200;
inline constexpr int kHttpBadRequest = 400;
inline constexpr int kHttpForbidden = 403;
inline constexpr int kHttpMethodNotAllowed = 405;
inline constexpr int kHttpConflict = 409;
inline constexpr int kHttpNotImplemented = 501;
inline constexpr int kHttpServiceUnavailable = 503;

bool HasActiveRtmsReader(const std::string& segment);

nlohmann::json GateToJson(const DisabledGate& gate);

ApiResponse JsonError(int status, std::string_view message,
                      const DisabledGate* gate = nullptr);

bool ReadFiniteDoubleField(const nlohmann::json& obj, const char* field,
                           double& out);

bool ReadStrictIntField(const nlohmann::json& obj, const char* field, int& out);

}  // namespace studio::disabled_writes_internal
