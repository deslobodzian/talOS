#include "talOS/trajectory/routine_grammar.h"

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/trajectory/choreo.h"

namespace talos::trajectory {
namespace {

bool IsAsciiSpace(char c) noexcept {
  return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' ||
         c == '\f';
}

bool IsAsciiAlphaNumOrUnderscore(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '_';
}

std::vector<std::string_view> SplitTokens(std::string_view text) {
  std::vector<std::string_view> out;
  std::size_t i = 0;
  while (i < text.size()) {
    while (i < text.size() && IsAsciiSpace(text[i])) ++i;
    if (i >= text.size()) break;
    const std::size_t start = i;
    while (i < text.size() && !IsAsciiSpace(text[i])) ++i;
    out.push_back(text.substr(start, i - start));
  }
  return out;
}

// Strict wait-duration parser matching autonomous ParseStrictSeconds:
// rejects leading '+', '-', whitespace, hex floats (0x...), non-finite values,
// zero, negative durations, sub-precision values < kMinRoutineWait_s (1e-5 s),
// and values > kMaxTime_s.
bool ParseStrictPositiveSeconds(std::string_view token, double& out) noexcept {
  if (token.empty()) return false;
  const char first = token.front();
  if (!(first == '.' || (first >= '0' && first <= '9'))) {
    return false;
  }
  if (token.size() >= 2 && token[0] == '0' &&
      (token[1] == 'x' || token[1] == 'X')) {
    return false;
  }
  const std::string buf(token);
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(buf.c_str(), &end);
  if (errno == ERANGE || end != buf.c_str() + buf.size() || !std::isfinite(v) ||
      !(v >= kMinRoutineWait_s) || v > kMaxTime_s) {
    return false;
  }
  out = v;
  return true;
}

bool ParseStrictSizeT(std::string_view token, std::size_t& out) noexcept {
  if (token.empty()) return false;
  std::size_t value = 0;
  for (const char c : token) {
    if (c < '0' || c > '9') return false;
    const auto digit = static_cast<std::size_t>(c - '0');
    if (value > (std::numeric_limits<std::size_t>::max() - digit) / 10U) {
      return false;
    }
    value = value * 10U + digit;
  }
  out = value;
  return true;
}

std::string FormatPositiveSeconds(double v) {
  if (!(std::isfinite(v) && v >= kMinRoutineWait_s && v <= kMaxTime_s)) {
    throw std::invalid_argument(
        "FormatRoutineStep: wait_s must be finite in [1e-5, kMaxTime_s]");
  }
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), "%.6f", v);
  if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
    throw std::invalid_argument("FormatRoutineStep: wait_s formatting error");
  }
  std::string s(buf, static_cast<std::size_t>(n));
  if (const auto dot = s.find('.'); dot != std::string::npos) {
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
  }
  if (s.empty() || s == "0" || s == "-0") {
    throw std::invalid_argument(
        "FormatRoutineStep: wait_s underflows formatting precision");
  }
  return s;
}

RoutineStepParseResult FailStep(std::string error) {
  return {std::nullopt, std::move(error)};
}

}  // namespace

bool IsValidRoutineIdentifier(std::string_view token) noexcept {
  if (token.empty() || !IsAsciiAlphaNumOrUnderscore(token.front())) {
    return false;
  }
  for (const char c : token) {
    if (!IsAsciiAlphaNumOrUnderscore(c) && c != '-' && c != '.') {
      return false;
    }
  }
  return true;
}

bool IsValidRoutineSegment(std::string_view token) noexcept {
  constexpr std::size_t kMaxSegmentBytes = 24;
  if (token.empty() || token.size() > kMaxSegmentBytes) {
    return false;
  }
  if (token.front() < 'a' || token.front() > 'z') {
    return false;
  }
  if (token.back() == '_') {
    return false;
  }
  bool prev_underscore = false;
  for (const char c : token) {
    const bool valid =
        (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
    if (!valid) {
      return false;
    }
    if (c == '_' && prev_underscore) {
      return false;
    }
    prev_underscore = (c == '_');
  }
  return true;
}

RoutineStepParseResult ParseRoutineStep(std::string_view text) {
  const std::vector<std::string_view> tokens = SplitTokens(text);
  if (tokens.empty()) {
    return FailStep("empty routine step");
  }

  const std::string_view verb = tokens[0];

  if (verb == "mpcc" || verb == "drive_to" || verb == "do" || verb == "start") {
    if (tokens.size() != 2) {
      return FailStep(std::string("'") + std::string(verb) +
                      "' expects exactly 1 argument");
    }
    if (!IsValidRoutineIdentifier(tokens[1])) {
      return FailStep(std::string("'") + std::string(verb) +
                      "' has invalid identifier '" + std::string(tokens[1]) +
                      "'");
    }
    RoutineStep step;
    if (verb == "mpcc") {
      step.kind = RoutineStepKind::kMpcc;
    } else if (verb == "drive_to") {
      step.kind = RoutineStepKind::kDriveTo;
    } else if (verb == "do") {
      step.kind = RoutineStepKind::kDo;
    } else {
      step.kind = RoutineStepKind::kStart;
    }
    step.target = std::string(tokens[1]);
    return {std::move(step), {}};
  }

  if (verb == "follow") {
    if (tokens.size() != 2 && tokens.size() != 4) {
      return FailStep(
          "'follow' expects '<trajectory>' or '<trajectory> split <index>'");
    }
    if (!IsValidRoutineIdentifier(tokens[1])) {
      return FailStep("'follow' has invalid trajectory identifier '" +
                      std::string(tokens[1]) + "'");
    }
    RoutineStep step;
    step.kind = RoutineStepKind::kFollow;
    step.target = std::string(tokens[1]);
    if (tokens.size() == 4) {
      if (tokens[2] != "split") {
        return FailStep("'follow' expected keyword 'split', got '" +
                        std::string(tokens[2]) + "'");
      }
      std::size_t split_idx = 0;
      if (!ParseStrictSizeT(tokens[3], split_idx)) {
        return FailStep("'follow' split index must be a non-negative integer");
      }
      step.split_index = split_idx;
    }
    return {std::move(step), {}};
  }

  if (verb == "wait") {
    if (tokens.size() != 2) {
      return FailStep("'wait' expects exactly 1 duration argument in seconds");
    }
    double seconds = 0.0;
    if (!ParseStrictPositiveSeconds(tokens[1], seconds)) {
      return FailStep(
          "'wait' duration must be a finite number in [1e-5, 3600] s");
    }
    RoutineStep step;
    step.kind = RoutineStepKind::kWait;
    step.wait_s = seconds;
    return {std::move(step), {}};
  }

  if (verb == "stop") {
    if (tokens.size() != 2) {
      return FailStep("'stop' expects '<subsystem>' or '<subsystem>:<source>'");
    }
    const std::string_view arg = tokens[1];
    const std::size_t colon = arg.find(':');
    RoutineStep step;
    step.kind = RoutineStepKind::kStop;
    if (colon == std::string_view::npos) {
      if (!IsValidRoutineSegment(arg)) {
        return FailStep("'stop' has invalid subsystem segment '" +
                        std::string(arg) + "'");
      }
      step.target = std::string(arg);
    } else {
      const std::string_view sub = arg.substr(0, colon);
      const std::string_view src = arg.substr(colon + 1);
      if (src.find(':') != std::string_view::npos) {
        return FailStep(
            "'stop' expects at most one ':' in '<subsystem>:<source>'");
      }
      if (!IsValidRoutineSegment(sub)) {
        return FailStep("'stop' has invalid subsystem segment '" +
                        std::string(sub) + "'");
      }
      if (!IsValidRoutineSegment(src)) {
        return FailStep("'stop' has invalid source segment '" +
                        std::string(src) + "'");
      }
      step.target = std::string(sub);
      step.source = std::string(src);
    }
    return {std::move(step), {}};
  }

  return FailStep("unknown routine step verb '" + std::string(verb) + "'");
}

std::string FormatRoutineStep(const RoutineStep& step) {
  switch (step.kind) {
    case RoutineStepKind::kMpcc:
      if (!IsValidRoutineIdentifier(step.target)) {
        throw std::invalid_argument("FormatRoutineStep: invalid mpcc path");
      }
      return "mpcc " + step.target;
    case RoutineStepKind::kFollow:
      if (!IsValidRoutineIdentifier(step.target)) {
        throw std::invalid_argument(
            "FormatRoutineStep: invalid follow trajectory");
      }
      if (step.split_index) {
        return "follow " + step.target + " split " +
               std::to_string(*step.split_index);
      }
      return "follow " + step.target;
    case RoutineStepKind::kDriveTo:
      if (!IsValidRoutineIdentifier(step.target)) {
        throw std::invalid_argument("FormatRoutineStep: invalid drive_to pose");
      }
      return "drive_to " + step.target;
    case RoutineStepKind::kWait:
      return "wait " + FormatPositiveSeconds(step.wait_s);
    case RoutineStepKind::kDo:
      if (!IsValidRoutineIdentifier(step.target)) {
        throw std::invalid_argument("FormatRoutineStep: invalid do action");
      }
      return "do " + step.target;
    case RoutineStepKind::kStart:
      if (!IsValidRoutineIdentifier(step.target)) {
        throw std::invalid_argument("FormatRoutineStep: invalid start action");
      }
      return "start " + step.target;
    case RoutineStepKind::kStop:
      if (!IsValidRoutineSegment(step.target)) {
        throw std::invalid_argument(
            "FormatRoutineStep: invalid stop subsystem");
      }
      if (step.source) {
        if (!IsValidRoutineSegment(*step.source)) {
          throw std::invalid_argument("FormatRoutineStep: invalid stop source");
        }
        return "stop " + step.target + ":" + *step.source;
      }
      return "stop " + step.target;
  }
  throw std::invalid_argument("FormatRoutineStep: unknown RoutineStepKind");
}

}  // namespace talos::trajectory
