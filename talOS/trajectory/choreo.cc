#include "talOS/trajectory/choreo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/trajectory/trajectory.h"

namespace talos::trajectory {
namespace {

using Json = nlohmann::json;

// A problem with the file's content; the message names the JSON location.
class FormatError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// "<where>.<key>: <problem>".
FormatError FieldError(std::string_view where, const char* key,
                       std::string_view problem) {
  std::string message{where};
  message.append(".").append(key).append(": ").append(problem);
  return FormatError(message);
}

// `where` is a string_view, not a std::string, so call sites passing a
// literal create no temporary for the returned reference to outlive (GCC's
// -Wdangling-reference).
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

double Number(const Json& object, const char* key, std::string_view where) {
  const Json& value = Member(object, key, where);
  if (!value.is_number()) throw FieldError(where, key, "expected a number");
  return value.get<double>();
}

// The number at `key`, nullopt when absent; a present non-number is an
// error.
std::optional<double> OptionalNumber(const Json& object, const char* key,
                                     std::string_view where) {
  const auto it = object.find(key);
  if (it == object.end()) return std::nullopt;
  if (!it->is_number()) throw FieldError(where, key, "expected a number");
  return it->get<double>();
}

// A short description of `value` for an error: a string, quoted and capped
// at 64 bytes, otherwise its JSON type. Never dump(), which recurses (a
// deeply nested value overflows the stack) and copies the whole value.
std::string Describe(const Json& value) {
  if (!value.is_string()) {
    return std::string("(a JSON ") + value.type_name() + ")";
  }
  constexpr std::size_t kMaxEcho = 64;
  const auto& text = value.get_ref<const std::string&>();
  std::string out = "\"" + text.substr(0, kMaxEcho);
  if (text.size() > kMaxEcho) out += "...";
  return out + "\"";
}

void CheckVersion(const Json& root) {
  const std::string supported = std::to_string(kChoreoMinVersion) + " to " +
                                std::to_string(kChoreoMaxVersion);
  const Json& version = Member(root, "version", "file");
  if (!version.is_number_integer()) {
    // type_name(), never dump(): dump() recurses, and a deeply nested or
    // huge value would overflow the stack or the message.
    throw FormatError(
        std::string("\"version\" must be an integer, not ") +
        (version.is_number() ? "a fraction" : version.type_name()) +
        " (supported: " + supported + ")");
  }
  if (version.is_number_unsigned()) {
    const auto major = version.get<std::uint64_t>();
    if (major < static_cast<std::uint64_t>(kChoreoMinVersion) ||
        major > static_cast<std::uint64_t>(kChoreoMaxVersion)) {
      throw FormatError("unsupported Choreo trajectory version " +
                        std::to_string(major) + " (supported: " + supported +
                        ")");
    }
    return;
  }
  const auto major = version.get<std::int64_t>();
  if (major < kChoreoMinVersion || major > kChoreoMaxVersion) {
    throw FormatError("unsupported Choreo trajectory version " +
                      std::to_string(major) + " (supported: " + supported +
                      ")");
  }
}

struct Samples {
  std::vector<TrajectorySample> samples;
  Interpolation interpolation = Interpolation::kConstantAcceleration;
  std::string note;
};

void CheckPlausible(const TrajectorySample& sample,
                    const TrajectorySample* previous,
                    const std::string& where) {
  if (!(std::abs(sample.x_m) <= kMaxCoordinate_m &&
        std::abs(sample.y_m) <= kMaxCoordinate_m)) {
    throw FormatError(where + ": x or y beyond " +
                      std::to_string(kMaxCoordinate_m) + " m");
  }
  if (!(sample.t_s >= 0 && sample.t_s <= kMaxTime_s)) {
    throw FormatError(where + ".t: outside 0 to " + std::to_string(kMaxTime_s) +
                      " s");
  }
  if (previous != nullptr && !(sample.t_s > previous->t_s)) {
    throw FormatError(where + ".t: not after the previous sample's");
  }
}

Samples ReadSamples(const Json& trajectory) {
  const Json& samples = Array(trajectory, "samples", "trajectory");
  if (samples.empty()) {
    throw FormatError(
        "trajectory.samples: empty (generate the path in Choreo first)");
  }
  Samples out;
  out.samples.reserve(samples.size());
  std::size_t without_accelerations = 0;
  std::size_t first_without = 0;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const std::string where = "trajectory.samples[" + std::to_string(i) + "]";
    const Json& s = samples[i];
    if (!s.is_object()) throw FormatError(where + ": expected an object");
    TrajectorySample sample;
    sample.t_s = Number(s, "t", where);
    sample.x_m = Number(s, "x", where);
    sample.y_m = Number(s, "y", where);
    sample.heading_rad = Number(s, "heading", where);
    sample.vx_mps = Number(s, "vx", where);
    sample.vy_mps = Number(s, "vy", where);
    sample.omega_radps = Number(s, "omega", where);
    const std::optional<double> ax = OptionalNumber(s, "ax", where);
    const std::optional<double> ay = OptionalNumber(s, "ay", where);
    const std::optional<double> alpha = OptionalNumber(s, "alpha", where);
    if (ax && ay && alpha) {
      sample.ax_mps2 = *ax;
      sample.ay_mps2 = *ay;
      sample.alpha_radps2 = *alpha;
    } else if (without_accelerations++ == 0) {
      first_without = i;
    }
    CheckPlausible(sample, out.samples.empty() ? nullptr : &out.samples.back(),
                   where);
    out.samples.push_back(sample);
  }
  if (without_accelerations > 0) {
    out.interpolation = Interpolation::kHermite;
    out.note = std::to_string(without_accelerations) + " of " +
               std::to_string(samples.size()) +
               " samples lack ax/ay/alpha (first: trajectory.samples[" +
               std::to_string(first_without) +
               "]): the whole file is interpolated with cubic Hermite, not "
               "Choreo's constant acceleration";
  }
  return out;
}

std::vector<std::size_t> ReadSplits(const Json& trajectory,
                                    std::size_t sample_count) {
  std::vector<std::size_t> splits;
  const auto it = trajectory.find("splits");
  if (it == trajectory.end() || it->is_null()) return splits;
  if (!it->is_array()) {
    throw FormatError("trajectory.splits: expected an array");
  }
  for (std::size_t i = 0; i < it->size(); ++i) {
    const Json& index = (*it)[i];
    const std::string where = "trajectory.splits[" + std::to_string(i) + "]";
    if (!index.is_number_unsigned()) {
      throw FormatError(where + ": expected a sample index below " +
                        std::to_string(sample_count));
    }
    const auto idx = index.get<std::size_t>();
    if (idx >= sample_count) {
      throw FormatError(where + ": expected a sample index below " +
                        std::to_string(sample_count));
    }
    if (i > 0 && idx <= splits.back()) {
      throw FormatError(where + ": must be strictly increasing");
    }
    splits.push_back(idx);
  }
  return splits;
}

struct Events {
  std::vector<EventMarker> markers;
  std::size_t dropped = 0;
};

// A Choreo event is anchored to a waypoint: its time is from.targetTimestamp
// (the waypoint's time; null while the event is attached to none) plus
// from.offset.val. Like ChoreoLib, an event without a numeric time, with a
// negative time or with an empty name is dropped, not an error; a time past
// the end is kept.
Events ReadEvents(const Json& root) {
  Events out;
  const auto it = root.find("events");
  if (it == root.end() || it->is_null()) return out;
  if (!it->is_array()) throw FormatError("events: expected an array");
  for (const Json& event : *it) {
    if (!event.is_object()) {
      ++out.dropped;
      continue;
    }
    const auto name = event.find("name");
    const auto from = event.find("from");
    if (name == event.end() || !name->is_string() ||
        name->get_ref<const std::string&>().empty() || from == event.end() ||
        !from->is_object()) {
      ++out.dropped;
      continue;
    }
    const auto target = from->find("targetTimestamp");
    if (target == from->end() || !target->is_number()) {
      ++out.dropped;
      continue;
    }
    double t_s = target->get<double>();
    const auto offset = from->find("offset");
    if (offset != from->end() && offset->is_object()) {
      const auto val = offset->find("val");
      if (val != offset->end() && val->is_number()) t_s += val->get<double>();
    }
    if (!std::isfinite(t_s) || t_s < 0) {
      ++out.dropped;
      continue;
    }
    out.markers.push_back({name->get<std::string>(), t_s});
  }
  return out;
}

LoadResult Parse(const Json& root) {
  if (!root.is_object()) throw FormatError("expected a JSON object");
  CheckVersion(root);
  const Json& trajectory = Object(root, "trajectory", "file");
  if (const auto type = trajectory.find("sampleType");
      type != trajectory.end() && !type->is_null() && *type != "Swerve") {
    throw FormatError("trajectory.sampleType " + Describe(*type) +
                      " is not supported: holonomic (\"Swerve\") only");
  }
  Samples samples = ReadSamples(trajectory);
  std::vector<std::size_t> splits =
      ReadSplits(trajectory, samples.samples.size());
  Events events = ReadEvents(root);
  LoadResult result;
  result.trajectory =
      Trajectory{std::move(samples.samples), samples.interpolation,
                 std::move(events.markers), std::move(splits)};
  result.dropped_event_count = events.dropped;
  result.note = std::move(samples.note);
  return result;
}

// Every error is "<source>: <problem>", the problem cut to this many bytes
// (README "Choreo files"), whatever path produced it.
constexpr std::size_t kMaxProblemBytes = 200;

LoadResult Fail(std::string_view source, std::string_view problem) {
  constexpr std::string_view kCut = "...";
  LoadResult result;
  result.error.append(source).append(": ");
  if (problem.size() <= kMaxProblemBytes) {
    result.error.append(problem);
  } else {
    result.error.append(problem.substr(0, kMaxProblemBytes - kCut.size()))
        .append(kCut);
  }
  return result;
}

// The parser's reason for `ex`, without the token it was reading: nlohmann's
// own message ends in "; last read: '<token>'" (a syntax error) or is
// "number overflow parsing '<token>'", and that token can be the rest of
// the file.
std::string ParseReason(const Json::exception& ex) {
  constexpr int kNumberOverflow = 406;  // out_of_range.406
  if (ex.id == kNumberOverflow) return "number overflow";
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

// Records the first parse error of a SAX pass and accepts every value
// without storing it.
class ErrorLocator final : public nlohmann::json_sax<Json> {
 public:
  bool null() override { return true; }
  bool boolean(bool /*val*/) override { return true; }
  bool number_integer(number_integer_t /*val*/) override { return true; }
  bool number_unsigned(number_unsigned_t /*val*/) override { return true; }
  bool number_float(number_float_t /*val*/, const string_t& /*s*/) override {
    return true;
  }
  bool string(string_t& /*val*/) override { return true; }
  bool binary(binary_t& /*val*/) override { return true; }
  bool start_object(std::size_t /*elements*/) override { return true; }
  bool key(string_t& /*val*/) override { return true; }
  bool end_object() override { return true; }
  bool start_array(std::size_t /*elements*/) override { return true; }
  bool end_array() override { return true; }
  bool parse_error(std::size_t position, const std::string& /*last_token*/,
                   const Json::exception& ex) override {
    byte_ = position;
    reason_ = ParseReason(ex);
    return false;
  }

  // 1-based index of the last byte read; json.size() + 1 at the end.
  std::size_t byte() const { return byte_; }
  const std::string& reason() const { return reason_; }

 private:
  std::size_t byte_ = 0;
  std::string reason_ = "unknown parse error";
};

// "invalid JSON at line L, column C: <reason>" for text Json::parse
// refused. A second, SAX pass finds the position, since nlohmann's
// number-overflow error carries none; it runs only on this error path.
std::string DescribeParseError(std::string_view json) {
  ErrorLocator locator;
  Json::sax_parse(json.begin(), json.end(), &locator);
  const std::size_t before =
      std::min(locator.byte() == 0 ? 0 : locator.byte() - 1, json.size());
  const std::string_view read = json.substr(0, before);
  const auto line = 1 + std::count(read.begin(), read.end(), '\n');
  const std::size_t newline = read.rfind('\n');
  const std::size_t column =
      newline == std::string_view::npos ? before + 1 : before - newline;
  return "invalid JSON at line " + std::to_string(line) + ", column " +
         std::to_string(column) + ": " + locator.reason();
}

}  // namespace

LoadResult ParseChoreo(std::string_view json, std::string_view source) {
  try {
    Json root = Json::parse(json.begin(), json.end(), nullptr,
                            /*allow_exceptions=*/false);
    if (root.is_discarded()) return Fail(source, DescribeParseError(json));
    return Parse(root);
  } catch (const std::exception& e) {
    // FormatError, Trajectory's own validation (std::invalid_argument) or
    // an allocation failure; Fail caps whatever the text is.
    return Fail(source, e.what());
  }
}

LoadResult LoadChoreoFile(const std::filesystem::path& path) {
  const std::string source = path.string();
  try {
    std::ifstream in(path, std::ios::binary);
    if (!in) return Fail(source, "cannot open file");
    const std::string text{std::istreambuf_iterator<char>(in),
                           std::istreambuf_iterator<char>()};
    if (in.bad()) return Fail(source, "read failed");
    return ParseChoreo(text, source);
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

}  // namespace talos::trajectory
