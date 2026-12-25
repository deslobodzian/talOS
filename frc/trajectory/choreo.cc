#include "frc/trajectory/choreo.h"

#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/json_parse_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory {
namespace {

using detail::Array;
using detail::CheckIntegerVersion;
using detail::FiniteNumber;
using detail::FormatError;
using detail::FormatJsonError;
using detail::Json;
using detail::kMaxJsonEchoBytes;
using detail::Object;
using detail::OptionalFiniteNumber;
using detail::ParseJsonObjectStrict;
using detail::ReadFileText;

// A short description of `value` for an error: a string, quoted and capped
// at kMaxJsonEchoBytes, otherwise its JSON type. Never dump(), which recurses
// (a deeply nested value overflows the stack) and copies the whole value.
std::string Describe(const Json& value) {
  if (!value.is_string()) {
    return std::string("(a JSON ") + value.type_name() + ")";
  }
  const auto& text = value.get_ref<const std::string&>();
  std::string out = "\"" + text.substr(0, kMaxJsonEchoBytes);
  if (text.size() > kMaxJsonEchoBytes) out += "...";
  return out + "\"";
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
    sample.t_s = FiniteNumber(s, "t", where);
    sample.x_m = FiniteNumber(s, "x", where);
    sample.y_m = FiniteNumber(s, "y", where);
    sample.heading_rad = FiniteNumber(s, "heading", where);
    sample.vx_mps = FiniteNumber(s, "vx", where);
    sample.vy_mps = FiniteNumber(s, "vy", where);
    sample.omega_radps = FiniteNumber(s, "omega", where);
    const std::optional<double> ax = OptionalFiniteNumber(s, "ax", where);
    const std::optional<double> ay = OptionalFiniteNumber(s, "ay", where);
    const std::optional<double> alpha = OptionalFiniteNumber(s, "alpha", where);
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

// Turns samples from Choreo's Blue-corner frame to the field frame. Headings
// stay unwrapped, so interpolation between samples is unaffected.
void ToFieldFrame(std::vector<TrajectorySample>& samples,
                  const FieldDimensions& field) {
  for (TrajectorySample& s : samples) {
    s.x_m = 0.5 * field.length_m - s.x_m;
    s.y_m = 0.5 * field.width_m - s.y_m;
    s.heading_rad += std::numbers::pi;
    s.vx_mps = -s.vx_mps;
    s.vy_mps = -s.vy_mps;
    s.ax_mps2 = -s.ax_mps2;
    s.ay_mps2 = -s.ay_mps2;
  }
}

LoadResult Parse(const Json& root, const FieldDimensions& field) {
  if (!IsValidFieldDimensions(field)) {
    throw FormatError(
        "field dimensions must be finite and positive to place a Choreo path");
  }
  CheckIntegerVersion(root, kChoreoMinVersion, kChoreoMaxVersion,
                      "Choreo trajectory");
  const Json& trajectory = Object(root, "trajectory", "file");
  if (const auto type = trajectory.find("sampleType");
      type != trajectory.end() && !type->is_null() && *type != "Swerve") {
    throw FormatError("trajectory.sampleType " + Describe(*type) +
                      " is not supported: holonomic (\"Swerve\") only");
  }
  Samples samples = ReadSamples(trajectory);
  ToFieldFrame(samples.samples, field);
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

LoadResult Fail(std::string_view source, std::string_view problem) {
  LoadResult result;
  result.error = FormatJsonError(source, problem);
  return result;
}

}  // namespace

LoadResult ParseChoreo(std::string_view json, std::string_view source,
                       const FieldDimensions& field) {
  try {
    const Json root = ParseJsonObjectStrict(json);
    return Parse(root, field);
  } catch (const std::exception& e) {
    // FormatError, Trajectory's own validation (std::invalid_argument) or
    // an allocation failure; Fail caps whatever the text is.
    return Fail(source, e.what());
  }
}

LoadResult LoadChoreoFile(const std::filesystem::path& path,
                          const FieldDimensions& field) {
  const std::string source = path.string();
  try {
    return ParseChoreo(ReadFileText(path), source, field);
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

}  // namespace frc::trajectory
