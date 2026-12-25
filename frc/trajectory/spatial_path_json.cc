#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "frc/trajectory/json_parse_internal.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/spatial_path_internal.h"
#include "frc/trajectory/trajectory.h"

namespace frc::trajectory {
namespace {

using detail::Array;
using detail::CheckIntegerVersion;
using detail::FieldError;
using detail::FiniteNumber;
using detail::FormatError;
using detail::FormatJsonError;
using detail::Json;
using detail::kMaxJsonEchoBytes;
using detail::kMaxSpecScalarValue;
using detail::kMinPositiveSpecValue;
using detail::Member;
using detail::OptionalFiniteNumber;
using detail::ParseJsonObjectStrict;
using detail::ReadFileText;

void RejectUnknownKeys(const Json& object,
                       std::initializer_list<std::string_view> allowed,
                       std::string_view where) {
  for (auto it = object.begin(); it != object.end(); ++it) {
    bool found = false;
    for (const std::string_view key : allowed) {
      if (it.key() == key) {
        found = true;
        break;
      }
    }
    if (!found) {
      const std::string& k = it.key();
      std::string msg{where};
      msg.append(": unknown key \"").append(k.substr(0, kMaxJsonEchoBytes));
      if (k.size() > kMaxJsonEchoBytes) msg.append("...");
      msg.append("\"");
      throw FormatError(msg);
    }
  }
}

void ValidateSpecPositive(double v, std::string_view where, const char* key) {
  if (!(v >= kMinPositiveSpecValue && v <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [1e-5, 1e6]");
  }
}

void ValidateSpecNonNegative(double v, std::string_view where,
                             const char* key) {
  if (!(v >= 0.0 && v <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [0, 1e6]");
  }
}

void ValidateSpecAngle(double v, std::string_view where, const char* key) {
  if (!(std::abs(v) <= kMaxSpecScalarValue)) {
    throw FieldError(where, key, "must be in [-1e6, 1e6]");
  }
}

std::optional<std::string> OptionalString(const Json& obj, const char* key,
                                          std::string_view where) {
  const auto it = obj.find(key);
  if (it == obj.end()) return std::nullopt;
  if (!it->is_string()) throw FieldError(where, key, "expected a string");
  return it->get<std::string>();
}

std::string RequiredNonEmptyString(const Json& obj, const char* key,
                                   std::string_view where) {
  const Json& val = Member(obj, key, where);
  if (!val.is_string() || val.get_ref<const std::string&>().empty()) {
    throw FieldError(where, key, "expected a non-empty string");
  }
  return val.get<std::string>();
}

std::optional<double> OptionalPositiveSpec(const Json& obj, const char* key,
                                           std::string_view where) {
  const auto v = OptionalFiniteNumber(obj, key, where);
  if (v) ValidateSpecPositive(*v, where, key);
  return v;
}

std::optional<double> OptionalExclusivePositive(const Json& obj,
                                                const char* key_a,
                                                const char* key_b,
                                                std::string_view where) {
  const auto a = OptionalFiniteNumber(obj, key_a, where);
  const auto b = OptionalFiniteNumber(obj, key_b, where);
  if (a && b) {
    throw FormatError(std::string(where) + ": specify at most one of \"" +
                      key_a + "\" or \"" + key_b + "\"");
  }
  if (a) {
    ValidateSpecPositive(*a, where, key_a);
    return a;
  }
  if (b) {
    ValidateSpecPositive(*b, where, key_b);
    return b;
  }
  return std::nullopt;
}

double ParseZoneBound(const Json& obj, const char* key_m, const char* key_frac,
                      double total_length_m, std::string_view where) {
  const auto m = OptionalFiniteNumber(obj, key_m, where);
  const auto frac = OptionalFiniteNumber(obj, key_frac, where);
  if (m.has_value() == frac.has_value()) {
    throw FormatError(std::string(where) + ": specify exactly one of \"" +
                      key_m + "\" or \"" + key_frac + "\"");
  }
  if (m) {
    if (!(*m >= 0.0)) throw FieldError(where, key_m, "must be non-negative");
    return *m;
  }
  if (!(*frac >= 0.0 && *frac <= 1.0)) {
    throw FieldError(where, key_frac, "must be in [0, 1]");
  }
  return *frac * total_length_m;
}

std::string FormatFixed6Trimmed(double v, const char* what) {
  if (!std::isfinite(v)) {
    throw std::invalid_argument(std::string("SerializeSpatialPathSpec: ") +
                                what + " must be finite");
  }
  if (std::abs(v) < 5e-7) v = 0.0;
  char buf[64];
  const int n = std::snprintf(buf, sizeof(buf), "%.6f", v);
  if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
    throw std::invalid_argument(std::string("SerializeSpatialPathSpec: ") +
                                what + " formatting overflow");
  }
  std::string s(buf, static_cast<std::size_t>(n));
  if (const auto dot = s.find('.'); dot != std::string::npos) {
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
  }
  if (s == "-0") s = "0";
  return s;
}

std::string QuoteJsonString(const std::string& s) { return Json(s).dump(); }

// The last schema drawn from the Blue corner (kSpatialPathSchemaVersion).
constexpr int kBlueCornerSchemaVersion = 1;
constexpr std::size_t kInitialJsonReserveBytes = 512;
constexpr std::size_t kBytesPerWaypointEstimate = 128;

// Compact canonical JSON writer producing one-object-per-line arrays so a
// single waypoint/zone/obstacle/event edit produces a 1-line git diff.
struct JsonWriter {
  std::string out;
  bool first = true;

  void Field(std::string_view k, std::string_view v) {
    out.append(first ? "\"" : ", \"").append(k).append("\": ").append(v);
    first = false;
  }
  void Num(std::string_view k, double v, const char* what) {
    Field(k, FormatFixed6Trimmed(v, what));
  }
  void Opt(std::string_view k, std::optional<double> v, const char* what) {
    if (v) Num(k, *v, what);
  }
  void Top(std::string_view k, std::string_view v) {
    out.append("  \"").append(k).append("\": ").append(v).append(",\n");
  }
  template <typename Range, typename Fn>
  void Arr(std::string_view k, const Range& items, bool comma, const Fn& fn) {
    out.append("  \"").append(k).append("\": [");
    if (!items.empty()) out += '\n';
    for (std::size_t i = 0; i < items.size(); ++i) {
      out += "    {";
      first = true;
      fn(items[i]);
      out += (i + 1 < items.size()) ? "},\n" : "}\n";
    }
    out += items.empty() ? "]" : "  ]";
    out += comma ? ",\n" : "\n";
  }
};

SpatialPathSpecLoadResult FailSpec(std::string_view source,
                                   std::string_view problem) {
  SpatialPathSpecLoadResult result;
  result.error = FormatJsonError(source, problem);
  return result;
}

SpatialPathLoadResult Fail(std::string_view source, std::string_view problem) {
  SpatialPathLoadResult result;
  result.error = FormatJsonError(source, problem);
  return result;
}

}  // namespace

SpatialPathSpecLoadResult ParseSpatialPathSpec(std::string_view json,
                                               std::string_view source) {
  try {
    const Json root = ParseJsonObjectStrict(json);

    RejectUnknownKeys(
        root,
        {"version", "name", "sample_spacing_m", "default_corridor_m",
         "default_max_speed_mps", "default_max_accel_mps2", "waypoints",
         "zones", "obstacles", "markers", "events", "gates"},
        "file");
    if (const auto it = root.find("version"); it != root.end() &&
                                              it->is_number_integer() &&
                                              *it == kBlueCornerSchemaVersion) {
      throw FormatError(
          "version 1 paths use the pre-2027 Blue-corner field frame; convert "
          "the file with tools/convert_path_to_field_centre.py");
    }
    CheckIntegerVersion(root, kSpatialPathSchemaVersion,
                        kSpatialPathSchemaVersion, "spatial path");

    SpatialPathSpec spec;
    if (auto name = OptionalString(root, "name", "file")) {
      spec.name = std::move(*name);
    }
    if (const auto v = OptionalFiniteNumber(root, "sample_spacing_m", "file")) {
      if (!(*v >= kMinSampleSpacing_m && *v <= kMaxSpecScalarValue)) {
        throw FieldError("file", "sample_spacing_m", "must be in [0.005, 1e6]");
      }
      spec.sample_spacing_m = *v;
    }
    if (const auto v = OptionalPositiveSpec(root, "default_corridor_m", "file"))
      spec.default_corridor_m = *v;
    if (const auto v =
            OptionalPositiveSpec(root, "default_max_speed_mps", "file"))
      spec.default_max_speed_mps = *v;
    if (const auto v =
            OptionalPositiveSpec(root, "default_max_accel_mps2", "file"))
      spec.default_max_accel_mps2 = *v;

    const Json& wp_array = Array(root, "waypoints", "file");
    if (wp_array.size() < 2) {
      throw FormatError("waypoints: at least 2 waypoints required");
    }
    spec.waypoints.reserve(wp_array.size());
    std::vector<SpatialWaypoint> geom_waypoints;
    geom_waypoints.reserve(wp_array.size());

    for (std::size_t i = 0; i < wp_array.size(); ++i) {
      const std::string where = "waypoints[" + std::to_string(i) + "]";
      const Json& w = wp_array[i];
      if (!w.is_object()) throw FormatError(where + ": expected an object");
      RejectUnknownKeys(
          w,
          {"x_m", "y_m", "yaw_rad", "heading_rad", "corridor_m", "tangent_rad",
           "tangent_strength", "stop", "stop_dwell_s", "provenance"},
          where);
      SpatialWaypointSpec wp;
      wp.x_m = FiniteNumber(w, "x_m", where);
      wp.y_m = FiniteNumber(w, "y_m", where);
      if (std::abs(wp.x_m) > kMaxCoordinate_m ||
          std::abs(wp.y_m) > kMaxCoordinate_m) {
        throw FormatError(where + ": x_m or y_m beyond " +
                          std::to_string(kMaxCoordinate_m) + " m");
      }
      const auto yaw_opt = OptionalFiniteNumber(w, "yaw_rad", where);
      const auto hdg_opt = OptionalFiniteNumber(w, "heading_rad", where);
      if (yaw_opt.has_value() == hdg_opt.has_value()) {
        if (yaw_opt.has_value()) {
          throw FormatError(
              where + ": specify only one of \"yaw_rad\" or \"heading_rad\"");
        }
        throw FormatError(where + ": missing \"yaw_rad\"");
      }
      wp.yaw_rad = yaw_opt.has_value() ? *yaw_opt : *hdg_opt;
      ValidateSpecAngle(wp.yaw_rad, where,
                        yaw_opt.has_value() ? "yaw_rad" : "heading_rad");

      wp.corridor_m = OptionalPositiveSpec(w, "corridor_m", where);
      if (const auto tr = OptionalFiniteNumber(w, "tangent_rad", where)) {
        ValidateSpecAngle(*tr, where, "tangent_rad");
        wp.tangent_rad = tr;
      }
      wp.tangent_strength = OptionalPositiveSpec(w, "tangent_strength", where);
      if (const auto stop_it = w.find("stop"); stop_it != w.end()) {
        if (!stop_it->is_boolean()) {
          throw FieldError(where, "stop", "expected a boolean");
        }
        wp.stop = stop_it->get<bool>();
      }
      if (const auto dwell = OptionalFiniteNumber(w, "stop_dwell_s", where)) {
        ValidateSpecNonNegative(*dwell, where, "stop_dwell_s");
        if (*dwell > 0.0 && !wp.stop) {
          throw FieldError(where, "stop_dwell_s",
                           "requires \"stop\": true when positive");
        }
        wp.stop_dwell_s = dwell;
      }
      if (const auto prov_it = w.find("provenance"); prov_it != w.end()) {
        const std::string pwhere = where + ".provenance";
        if (!prov_it->is_object()) {
          throw FormatError(pwhere + ": expected an object");
        }
        RejectUnknownKeys(*prov_it, {"source", "timestamp_iso", "pose_std_m"},
                          pwhere);
        WaypointProvenance prov;
        prov.source = RequiredNonEmptyString(*prov_it, "source", pwhere);
        const Json& ts_iso = Member(*prov_it, "timestamp_iso", pwhere);
        if (!ts_iso.is_string()) {
          throw FieldError(pwhere, "timestamp_iso", "expected a string");
        }
        prov.timestamp_iso = ts_iso.get<std::string>();
        prov.pose_std_m = FiniteNumber(*prov_it, "pose_std_m", pwhere);
        ValidateSpecNonNegative(prov.pose_std_m, pwhere, "pose_std_m");
        wp.provenance = std::move(prov);
      }

      SpatialWaypoint gw;
      gw.x_m = wp.x_m;
      gw.y_m = wp.y_m;
      gw.yaw_rad = wp.yaw_rad;
      gw.corridor_m = wp.corridor_m.value_or(spec.default_corridor_m);
      gw.tangent_rad = wp.tangent_rad;
      gw.stop = wp.stop;
      gw.tangent_strength = wp.tangent_strength;
      gw.stop_dwell_s = wp.stop_dwell_s.value_or(0.0);
      geom_waypoints.push_back(gw);
      spec.waypoints.push_back(std::move(wp));
    }

    // Fit spline first to know exact total_length_m for fractional zones and
    // relative markers.
    detail::ValidateWaypoints(geom_waypoints);
    const detail::BuiltSpline built = detail::FitSpline(geom_waypoints);
    const double total_length_m = built.total_length_m;

    if (const auto zones_it = root.find("zones"); zones_it != root.end()) {
      if (!zones_it->is_array()) {
        throw FieldError("file", "zones", "expected an array");
      }
      spec.zones.reserve(zones_it->size());
      for (std::size_t i = 0; i < zones_it->size(); ++i) {
        const std::string where = "zones[" + std::to_string(i) + "]";
        const Json& z = (*zones_it)[i];
        if (!z.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(
            z,
            {"name", "s_start_m", "s_start_frac", "s_end_m", "s_end_frac",
             "max_linear_mps", "max_speed_mps", "max_linear_accel_mps2",
             "max_accel_mps2", "corridor_m"},
            where);
        SpatialZoneSpec zone;
        if (auto name = OptionalString(z, "name", where)) {
          zone.name = std::move(*name);
        }
        zone.s_start_m = ParseZoneBound(z, "s_start_m", "s_start_frac",
                                        total_length_m, where);
        zone.s_end_m =
            ParseZoneBound(z, "s_end_m", "s_end_frac", total_length_m, where);
        if (!(zone.s_end_m - zone.s_start_m >= kMinPositiveSpecValue)) {
          throw FormatError(where + ": zone span must be at least 1e-5 m");
        }
        zone.max_linear_mps = OptionalExclusivePositive(z, "max_linear_mps",
                                                        "max_speed_mps", where);
        zone.max_linear_accel_mps2 = OptionalExclusivePositive(
            z, "max_linear_accel_mps2", "max_accel_mps2", where);
        zone.corridor_m = OptionalPositiveSpec(z, "corridor_m", where);
        spec.zones.push_back(std::move(zone));
      }
    }

    if (const auto obs_it = root.find("obstacles"); obs_it != root.end()) {
      if (!obs_it->is_array()) {
        throw FieldError("file", "obstacles", "expected an array");
      }
      spec.obstacles.reserve(obs_it->size());
      for (std::size_t i = 0; i < obs_it->size(); ++i) {
        const std::string where = "obstacles[" + std::to_string(i) + "]";
        const Json& o = (*obs_it)[i];
        if (!o.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(o, {"name", "x_m", "y_m", "radius_m"}, where);
        SpatialObstacle obs;
        if (auto name = OptionalString(o, "name", where)) {
          obs.name = std::move(*name);
        }
        obs.x_m = FiniteNumber(o, "x_m", where);
        obs.y_m = FiniteNumber(o, "y_m", where);
        obs.radius_m = FiniteNumber(o, "radius_m", where);
        if (std::abs(obs.x_m) > kMaxCoordinate_m ||
            std::abs(obs.y_m) > kMaxCoordinate_m) {
          throw FormatError(where + ": x_m or y_m beyond " +
                            std::to_string(kMaxCoordinate_m) + " m");
        }
        ValidateSpecPositive(obs.radius_m, where, "radius_m");
        spec.obstacles.push_back(std::move(obs));
      }
    }

    const auto mk_it = root.find("markers");
    const auto ev_it = root.find("events");
    if (mk_it != root.end() && ev_it != root.end()) {
      throw FormatError(
          "file: specify at most one of \"markers\" or \"events\"");
    }
    const auto list_it = (mk_it != root.end()) ? mk_it : ev_it;
    const char* list_key = (mk_it != root.end()) ? "markers" : "events";
    if (list_it != root.end()) {
      if (!list_it->is_array()) {
        throw FieldError("file", list_key, "expected an array");
      }
      spec.events.reserve(list_it->size());
      for (std::size_t i = 0; i < list_it->size(); ++i) {
        const std::string where =
            std::string(list_key) + "[" + std::to_string(i) + "]";
        const Json& mk = (*list_it)[i];
        if (!mk.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(mk,
                          {"name", "s_m", "at_s_m", "at_frac",
                           "at_distance_before_end_m", "action"},
                          where);
        std::string ev_name = RequiredNonEmptyString(mk, "name", where);
        std::string action;
        if (auto act = OptionalString(mk, "action", where)) {
          action = std::move(*act);
          if (!detail::IsValidSpatialEventAction(action)) {
            throw FieldError(
                where, "action",
                "must be a valid routine identifier or start/stop/do step");
          }
        }
        const auto s_m_key = OptionalFiniteNumber(mk, "s_m", where);
        const auto at_s_m = OptionalFiniteNumber(mk, "at_s_m", where);
        const auto at_frac = OptionalFiniteNumber(mk, "at_frac", where);
        const auto at_before_end =
            OptionalFiniteNumber(mk, "at_distance_before_end_m", where);
        const int pos_keys = static_cast<int>(s_m_key.has_value()) +
                             static_cast<int>(at_s_m.has_value()) +
                             static_cast<int>(at_frac.has_value()) +
                             static_cast<int>(at_before_end.has_value());
        if (pos_keys != 1) {
          throw FormatError(
              where +
              ": specify exactly one of \"s_m\", \"at_s_m\", \"at_frac\", or "
              "\"at_distance_before_end_m\"");
        }
        double s_m = 0.0;
        if (s_m_key) {
          if (!(*s_m_key >= 0.0)) {
            throw FieldError(where, "s_m", "must be non-negative");
          }
          s_m = *s_m_key;
        } else if (at_s_m) {
          if (!(*at_s_m >= 0.0)) {
            throw FieldError(where, "at_s_m", "must be non-negative");
          }
          s_m = *at_s_m;
        } else if (at_frac) {
          if (!(*at_frac >= 0.0 && *at_frac <= 1.0)) {
            throw FieldError(where, "at_frac", "must be in [0, 1]");
          }
          s_m = *at_frac * total_length_m;
        } else if (at_before_end) {
          if (!(*at_before_end >= 0.0 && *at_before_end <= total_length_m)) {
            throw FieldError(where, "at_distance_before_end_m",
                             "outside [0, total_length_m]");
          }
          s_m = total_length_m - *at_before_end;
        }
        spec.events.push_back({std::move(ev_name), s_m, std::move(action)});
      }
    }

    if (const auto gates_it = root.find("gates"); gates_it != root.end()) {
      if (!gates_it->is_array()) {
        throw FieldError("file", "gates", "expected an array");
      }
      spec.gates.reserve(gates_it->size());
      for (std::size_t i = 0; i < gates_it->size(); ++i) {
        const std::string where = "gates[" + std::to_string(i) + "]";
        const Json& g = (*gates_it)[i];
        if (!g.is_object()) throw FormatError(where + ": expected an object");
        RejectUnknownKeys(
            g,
            {"name", "entry_x_m", "entry_y_m", "exit_x_m", "exit_y_m",
             "corridor_left_m", "corridor_right_m", "allowed_headings_rad",
             "heading_tolerance_rad", "max_linear_mps", "pre_entry_align_m"},
            where);
        SpatialGateSpec gate;
        if (auto name = OptionalString(g, "name", where)) {
          gate.name = std::move(*name);
        }
        gate.entry_x_m = FiniteNumber(g, "entry_x_m", where);
        gate.entry_y_m = FiniteNumber(g, "entry_y_m", where);
        gate.exit_x_m = FiniteNumber(g, "exit_x_m", where);
        gate.exit_y_m = FiniteNumber(g, "exit_y_m", where);
        if (std::abs(gate.entry_x_m) > kMaxCoordinate_m ||
            std::abs(gate.entry_y_m) > kMaxCoordinate_m ||
            std::abs(gate.exit_x_m) > kMaxCoordinate_m ||
            std::abs(gate.exit_y_m) > kMaxCoordinate_m) {
          throw FormatError(where + ": endpoint coordinate beyond " +
                            std::to_string(kMaxCoordinate_m) + " m");
        }
        gate.corridor_left_m = FiniteNumber(g, "corridor_left_m", where);
        ValidateSpecPositive(gate.corridor_left_m, where, "corridor_left_m");
        gate.corridor_right_m = FiniteNumber(g, "corridor_right_m", where);
        ValidateSpecPositive(gate.corridor_right_m, where, "corridor_right_m");

        const Json& h_arr = Array(g, "allowed_headings_rad", where);
        if (h_arr.empty()) {
          throw FieldError(where, "allowed_headings_rad",
                           "must contain at least one heading");
        }
        gate.allowed_headings_rad.reserve(h_arr.size());
        for (std::size_t hi = 0; hi < h_arr.size(); ++hi) {
          const Json& h_val = h_arr[hi];
          if (!h_val.is_number()) {
            throw FieldError(where, "allowed_headings_rad",
                             "every element must be a finite number");
          }
          const double h = h_val.get<double>();
          if (!std::isfinite(h)) {
            throw FieldError(where, "allowed_headings_rad",
                             "every element must be a finite number");
          }
          ValidateSpecAngle(h, where, "allowed_headings_rad");
          gate.allowed_headings_rad.push_back(h);
        }

        if (const auto tol =
                OptionalFiniteNumber(g, "heading_tolerance_rad", where)) {
          if (!(*tol >= 0.0 && *tol <= std::numbers::pi)) {
            throw FieldError(where, "heading_tolerance_rad",
                             "must be in [0, pi]");
          }
          gate.heading_tolerance_rad = *tol;
        }
        gate.max_linear_mps = OptionalPositiveSpec(g, "max_linear_mps", where);
        if (const auto align =
                OptionalFiniteNumber(g, "pre_entry_align_m", where)) {
          ValidateSpecNonNegative(*align, where, "pre_entry_align_m");
          gate.pre_entry_align_m = align;
        }
        spec.gates.push_back(std::move(gate));
      }
    }

    // Validate complete spec by constructing the SpatialPath once so invalid
    // zone/event/gate bounds are caught at parse time.
    (void)SpatialPath::FromSpec(spec);

    SpatialPathSpecLoadResult result;
    result.spec = std::move(spec);
    return result;
  } catch (const std::exception& e) {
    return FailSpec(source, e.what());
  }
}

std::string SerializeSpatialPathSpec(const SpatialPathSpec& spec) {
  JsonWriter w;
  w.out.reserve(kInitialJsonReserveBytes +
                spec.waypoints.size() * kBytesPerWaypointEstimate);
  w.out += "{\n";
  w.Top("version", std::to_string(kSpatialPathSchemaVersion));
  w.Top("name", QuoteJsonString(spec.name));
  w.Top("sample_spacing_m",
        FormatFixed6Trimmed(spec.sample_spacing_m, "sample_spacing_m"));
  w.Top("default_corridor_m",
        FormatFixed6Trimmed(spec.default_corridor_m, "default_corridor_m"));
  w.Top("default_max_speed_mps", FormatFixed6Trimmed(spec.default_max_speed_mps,
                                                     "default_max_speed_mps"));
  w.Top("default_max_accel_mps2",
        FormatFixed6Trimmed(spec.default_max_accel_mps2,
                            "default_max_accel_mps2"));

  w.Arr("waypoints", spec.waypoints, true, [&](const SpatialWaypointSpec& wp) {
    w.Num("x_m", wp.x_m, "waypoints.x_m");
    w.Num("y_m", wp.y_m, "waypoints.y_m");
    w.Num("yaw_rad", wp.yaw_rad, "waypoints.yaw_rad");
    w.Opt("corridor_m", wp.corridor_m, "waypoints.corridor_m");
    w.Opt("tangent_rad", wp.tangent_rad, "waypoints.tangent_rad");
    w.Opt("tangent_strength", wp.tangent_strength,
          "waypoints.tangent_strength");
    if (wp.stop) w.Field("stop", "true");
    w.Opt("stop_dwell_s", wp.stop_dwell_s, "waypoints.stop_dwell_s");
    if (wp.provenance) {
      w.Field("provenance", "{");
      w.first = true;
      w.Field("source", QuoteJsonString(wp.provenance->source));
      w.Field("timestamp_iso", QuoteJsonString(wp.provenance->timestamp_iso));
      w.Num("pose_std_m", wp.provenance->pose_std_m,
            "waypoints.provenance.pose_std_m");
      w.out += '}';
      w.first = false;
    }
  });
  w.Arr("zones", spec.zones, true, [&](const SpatialZoneSpec& z) {
    if (!z.name.empty()) w.Field("name", QuoteJsonString(z.name));
    w.Num("s_start_m", z.s_start_m, "zones.s_start_m");
    w.Num("s_end_m", z.s_end_m, "zones.s_end_m");
    w.Opt("max_linear_mps", z.max_linear_mps, "zones.max_linear_mps");
    w.Opt("max_linear_accel_mps2", z.max_linear_accel_mps2,
          "zones.max_linear_accel_mps2");
    w.Opt("corridor_m", z.corridor_m, "zones.corridor_m");
  });
  w.Arr("obstacles", spec.obstacles, true, [&](const SpatialObstacle& o) {
    if (!o.name.empty()) w.Field("name", QuoteJsonString(o.name));
    w.Num("x_m", o.x_m, "obstacles.x_m");
    w.Num("y_m", o.y_m, "obstacles.y_m");
    w.Num("radius_m", o.radius_m, "obstacles.radius_m");
  });
  w.Arr("events", spec.events, !spec.gates.empty(),
        [&](const SpatialEventSpec& ev) {
          w.Field("name", QuoteJsonString(ev.name));
          w.Num("s_m", ev.s_m, "events.s_m");
          if (!ev.action.empty()) w.Field("action", QuoteJsonString(ev.action));
        });
  if (!spec.gates.empty()) {
    w.Arr("gates", spec.gates, false, [&](const SpatialGateSpec& g) {
      if (!g.name.empty()) w.Field("name", QuoteJsonString(g.name));
      w.Num("entry_x_m", g.entry_x_m, "gates.entry_x_m");
      w.Num("entry_y_m", g.entry_y_m, "gates.entry_y_m");
      w.Num("exit_x_m", g.exit_x_m, "gates.exit_x_m");
      w.Num("exit_y_m", g.exit_y_m, "gates.exit_y_m");
      w.Num("corridor_left_m", g.corridor_left_m, "gates.corridor_left_m");
      w.Num("corridor_right_m", g.corridor_right_m, "gates.corridor_right_m");
      std::string headings = "[";
      for (std::size_t i = 0; i < g.allowed_headings_rad.size(); ++i) {
        if (i > 0) headings += ", ";
        headings += FormatFixed6Trimmed(g.allowed_headings_rad[i],
                                        "gates.allowed_headings_rad");
      }
      headings += ']';
      w.Field("allowed_headings_rad", headings);
      w.Num("heading_tolerance_rad", g.heading_tolerance_rad,
            "gates.heading_tolerance_rad");
      w.Opt("max_linear_mps", g.max_linear_mps, "gates.max_linear_mps");
      w.Opt("pre_entry_align_m", g.pre_entry_align_m,
            "gates.pre_entry_align_m");
    });
  }
  w.out += "}\n";
  return std::move(w.out);
}

SpatialPathLoadResult ParseSpatialPath(std::string_view json,
                                       std::string_view source) {
  SpatialPathSpecLoadResult parsed = ParseSpatialPathSpec(json, source);
  if (!parsed) {
    SpatialPathLoadResult failed;
    failed.error = std::move(parsed.error);
    return failed;
  }
  try {
    SpatialPathLoadResult result;
    result.path = SpatialPath::FromSpec(parsed.spec);
    return result;
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

SpatialPathLoadResult LoadSpatialPathFile(const std::filesystem::path& path) {
  const std::string source = path.string();
  try {
    return ParseSpatialPath(ReadFileText(path), source);
  } catch (const std::exception& e) {
    return Fail(source, e.what());
  }
}

}  // namespace frc::trajectory
