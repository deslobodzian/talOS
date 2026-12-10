#include "frc/trajectory/json_parse_internal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace frc::trajectory::detail {
namespace {

constexpr int kJsonNumberOverflowErrorId = 406;  // out_of_range.406
constexpr std::size_t kMaxErrorPathBytes = kMaxJsonEchoBytes * 2U;

// The parser's reason for `ex`, without the token it was reading: nlohmann's
// own message ends in "; last read: '<token>'" (a syntax error) or is
// "number overflow parsing '<token>'", and that token can be the rest of
// the file.
std::string ParseReason(const Json::exception& ex) {
  if (ex.id == kJsonNumberOverflowErrorId) return "number overflow";
  std::string_view what = ex.what();
  // "[json.exception.parse_error.101] parse error at line 1, column 5: ..."
  if (const auto end = what.find("] "); end != std::string_view::npos) {
    what.remove_prefix(end + 2);
  }
  if (what.starts_with("parse error")) {
    if (const auto end = what.find(": "); end != std::string_view::npos) {
      what.remove_prefix(end + 2);
    }
  }
  return std::string{what.substr(0, what.find("; last read"))};
}

void AppendTruncated(std::string& out, std::string_view text) {
  out.append(text.substr(0, kMaxJsonEchoBytes));
  if (text.size() > kMaxJsonEchoBytes) out.append("...");
}

std::string FormatParseErrorAtByte(std::string_view json, std::size_t byte,
                                   std::string_view reason) {
  const std::size_t before = std::min(byte == 0 ? 0 : byte - 1, json.size());
  const std::string_view read = json.substr(0, before);
  const auto line = 1 + std::count(read.begin(), read.end(), '\n');
  const std::size_t newline = read.rfind('\n');
  const std::size_t column =
      newline == std::string_view::npos ? before + 1 : before - newline;
  return "invalid JSON at line " + std::to_string(line) + ", column " +
         std::to_string(column) + ": " + std::string{reason};
}

// Single-pass SAX validator enforcing unique keys per JSON object, finite
// numbers, and bounded container nesting depth while recording exact
// byte/reason for syntax or number-overflow parse errors.
class StrictJsonChecker final : public nlohmann::json_sax<Json> {
 public:
  bool null() override {
    FinishValue();
    return true;
  }
  bool boolean(bool /*val*/) override {
    FinishValue();
    return true;
  }
  bool number_integer(number_integer_t /*val*/) override {
    FinishValue();
    return true;
  }
  bool number_unsigned(number_unsigned_t /*val*/) override {
    FinishValue();
    return true;
  }
  bool number_float(number_float_t val, const string_t& /*s*/) override {
    if (!std::isfinite(val)) {
      const std::string loc = FormatPathLocation();
      error_ = loc.empty() ? "JSON number must be finite"
                           : (loc + ": must be finite");
      return false;
    }
    FinishValue();
    return true;
  }
  bool string(string_t& /*val*/) override {
    FinishValue();
    return true;
  }
  bool binary(binary_t& /*val*/) override {
    FinishValue();
    return true;
  }
  bool start_object(std::size_t /*elements*/) override {
    if (frames_.size() >= kMaxJsonNestingDepth) {
      error_ = FormatNestingError();
      return false;
    }
    frames_.push_back(Frame{.is_object = true});
    return true;
  }
  bool key(string_t& val) override {
    if (frames_.empty() || !frames_.back().is_object) return true;
    Frame& frame = frames_.back();
    auto [it, inserted] = frame.keys.insert(val);
    if (!inserted) {
      error_ = "duplicate JSON key \"";
      AppendTruncated(error_, val);
      error_.push_back('"');
      return false;
    }
    frame.current_key = val;
    return true;
  }
  bool end_object() override {
    if (!frames_.empty()) frames_.pop_back();
    FinishValue();
    return true;
  }
  bool start_array(std::size_t /*elements*/) override {
    if (frames_.size() >= kMaxJsonNestingDepth) {
      error_ = FormatNestingError();
      return false;
    }
    frames_.push_back(Frame{.is_object = false});
    return true;
  }
  bool end_array() override {
    if (!frames_.empty()) frames_.pop_back();
    FinishValue();
    return true;
  }
  bool parse_error(std::size_t position, const std::string& /*last_token*/,
                   const Json::exception& ex) override {
    parse_error_byte_ = position;
    parse_error_reason_ = ParseReason(ex);
    return false;
  }

  const std::string& error() const { return error_; }
  std::size_t parse_error_byte() const { return parse_error_byte_; }
  const std::string& parse_error_reason() const { return parse_error_reason_; }

 private:
  struct Frame {
    bool is_object = false;
    std::unordered_set<std::string> keys;
    std::string current_key;
    std::size_t array_index = 0;
  };

  void FinishValue() {
    if (!frames_.empty() && !frames_.back().is_object) {
      ++frames_.back().array_index;
    }
  }

  std::string FormatPathLocation() const {
    std::size_t last_obj = frames_.size();
    for (std::size_t i = frames_.size(); i > 0; --i) {
      if (frames_[i - 1].is_object && !frames_[i - 1].current_key.empty()) {
        last_obj = i - 1;
        break;
      }
    }
    if (last_obj == frames_.size()) return {};
    if (last_obj == 0) {
      std::string out = "\"";
      AppendTruncated(out, frames_[0].current_key);
      out.push_back('"');
      return out;
    }
    std::string path;
    for (std::size_t i = 0; i <= last_obj; ++i) {
      if (frames_[i].is_object) {
        if (!path.empty()) path.push_back('.');
        AppendTruncated(path, frames_[i].current_key);
      } else {
        path.push_back('[');
        path.append(std::to_string(frames_[i].array_index));
        path.push_back(']');
      }
      if (path.size() >= kMaxErrorPathBytes) {
        path.resize(kMaxErrorPathBytes);
        path.append("...");
        break;
      }
    }
    return path;
  }

  std::string FormatNestingError() const {
    const std::string loc = FormatPathLocation();
    return loc.empty() ? "JSON nesting depth exceeds limit"
                       : (loc + ": JSON nesting depth exceeds limit");
  }

  std::vector<Frame> frames_;
  std::string error_;
  std::size_t parse_error_byte_ = 0;
  std::string parse_error_reason_ = "unknown parse error";
};

}  // namespace

std::string FormatJsonError(std::string_view source, std::string_view problem) {
  constexpr std::string_view kCut = "...";
  std::string out;
  out.append(source).append(": ");
  if (problem.size() <= kMaxJsonProblemBytes) {
    out.append(problem);
  } else {
    out.append(problem.substr(0, kMaxJsonProblemBytes - kCut.size()))
        .append(kCut);
  }
  return out;
}

FormatError FieldError(std::string_view where, const char* key,
                       std::string_view problem) {
  std::string message{where};
  message.append(".").append(key).append(": ").append(problem);
  return FormatError(message);
}

const Json& Member(const Json& object, const char* key,
                   std::string_view where) {
  const auto it = object.find(key);
  if (it == object.end()) {
    std::string message{where};
    message.append(": missing \"").append(key).append("\"");
    throw FormatError(message);
  }
  return *it;
}

const Json& Object(const Json& object, const char* key,
                   std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_object()) throw FieldError(where, key, "expected an object");
  return value;
}

const Json& Array(const Json& object, const char* key, std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_array()) throw FieldError(where, key, "expected an array");
  return value;
}

double FiniteNumber(const Json& object, const char* key,
                    std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_number()) throw FieldError(where, key, "expected a number");
  const double v = value.get<double>();
  if (!std::isfinite(v)) throw FieldError(where, key, "must be finite");
  return v;
}

std::optional<double> OptionalFiniteNumber(const Json& object, const char* key,
                                           std::string_view where) {
  const auto it = object.find(key);
  if (it == object.end()) return std::nullopt;
  if (!it->is_number()) throw FieldError(where, key, "expected a number");
  const double v = it->get<double>();
  if (!std::isfinite(v)) throw FieldError(where, key, "must be finite");
  return v;
}

void CheckIntegerVersion(const Json& root, int min_version, int max_version,
                         std::string_view format_name) {
  const std::string supported = (min_version == max_version)
                                    ? std::to_string(min_version)
                                    : (std::to_string(min_version) + " to " +
                                       std::to_string(max_version));
  const Json& version = Member(root, "version", "file");
  if (!version.is_number_integer()) {
    // type_name(), never dump(): dump() recurses, and a deeply nested or huge
    // value would overflow the stack or the message.
    throw FormatError(
        std::string("\"version\" must be an integer, not ") +
        (version.is_number() ? "a fraction" : version.type_name()) +
        " (supported: " + supported + ")");
  }
  if (version.is_number_unsigned()) {
    const auto major = version.get<std::uint64_t>();
    if (major < static_cast<std::uint64_t>(min_version) ||
        major > static_cast<std::uint64_t>(max_version)) {
      throw FormatError("unsupported " + std::string{format_name} +
                        " version " + std::to_string(major) +
                        " (supported: " + supported + ")");
    }
    return;
  }
  const auto major = version.get<std::int64_t>();
  if (major < min_version || major > max_version) {
    throw FormatError("unsupported " + std::string{format_name} + " version " +
                      std::to_string(major) + " (supported: " + supported +
                      ")");
  }
}

Json ParseJsonObjectStrict(std::string_view json) {
  StrictJsonChecker checker;
  if (!Json::sax_parse(json.begin(), json.end(), &checker)) {
    if (!checker.error().empty()) {
      throw FormatError(checker.error());
    }
    throw FormatError(FormatParseErrorAtByte(json, checker.parse_error_byte(),
                                             checker.parse_error_reason()));
  }
  Json root = Json::parse(json.begin(), json.end(), nullptr,
                          /*allow_exceptions=*/false);
  if (root.is_discarded()) {
    throw FormatError(FormatParseErrorAtByte(json, checker.parse_error_byte(),
                                             checker.parse_error_reason()));
  }
  if (!root.is_object()) {
    throw FormatError("expected a JSON object");
  }
  return root;
}

std::string ReadFileText(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw FormatError("cannot open file");
  std::string text{std::istreambuf_iterator<char>(in),
                   std::istreambuf_iterator<char>()};
  if (in.bad()) throw FormatError("read failed");
  return text;
}

}  // namespace frc::trajectory::detail
