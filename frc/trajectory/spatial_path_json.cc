#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <initializer_list>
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
         "zones", "obstacles", "markers", "events"},
        "file");
    CheckIntegerVersion(root, kSpatialPathSchemaVersion,
                        kSpatialPathSchemaVersion, "spatial path");

    SpatialPathSpec spec;
    if (const auto it = root.find("name"); it != root.end()) {
      if (!it->is_string()) {
        throw FieldError("file", "name", "expected a string");
      }
      spec.name = it->get<std::string>();
    }
    if (const auto v = OptionalFiniteNumber(root, "sample_spacing_m", "file")) {
      if (!(*v >= kMinSampleSpacing_m && *v <= kMaxSpecScalarValue)) {
        throw FieldError("file", "sample_spacing_m", "must be in [0.005, 1e6]");
      }
      spec.sample_spacing_m = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_corridor_m", "file")) {
      ValidateSpecPositive(*v, "file", "default_corridor_m");
      spec.default_corridor_m = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_max_speed_mps", "file")) {
      ValidateSpecPositive(*v, "file", "default_max_speed_mps");
      spec.default_max_speed_mps = *v;
    }
    if (const auto v =
            OptionalFiniteNumber(root, "default_max_accel_mps2", "file")) {
      ValidateSpecPositive(*v, "file", "default_max_accel_mps2");
      spec.default_max_accel_mps2 = *v;
    }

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

      if (const auto corr = OptionalFiniteNumber(w, "corridor_m", where)) {
        ValidateSpecPositive(*corr, where, "corridor_m");
        wp.corridor_m = corr;
      }
      if (const auto tr = OptionalFiniteNumber(w, "tangent_rad", where)) {
        ValidateSpecAngle(*tr, where, "tangent_rad");
        wp.tangent_rad = tr;
      }
      if (const auto ts = OptionalFiniteNumber(w, "tangent_strength", where)) {
        ValidateSpecPositive(*ts, where, "tangent_strength");
        wp.tangent_strength = ts;
      }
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
        const Json& src = Member(*prov_it, "source", pwhere);
        if (!src.is_string() || src.get_ref<const std::string&>().empty()) {
          throw FieldError(pwhere, "source", "expected a non-empty string");
        }
        prov.source = src.get<std::string>();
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
        if (const auto nit = z.find("name"); nit != z.end()) {
          if (!nit->is_string()) {
            throw FieldError(where, "name", "expected a string");
          }
          zone.name = nit->get<std::string>();
        }
        const auto s_start_m = OptionalFiniteNumber(z, "s_start_m", where);
        const auto s_start_frac =
            OptionalFiniteNumber(z, "s_start_frac", where);
        if (s_start_m.has_value() == s_start_frac.has_value()) {
          throw FormatError(where +
                            ": specify exactly one of \"s_start_m\" or "
                            "\"s_start_frac\"");
        }
        const auto s_end_m = OptionalFiniteNumber(z, "s_end_m", where);
        const auto s_end_frac = OptionalFiniteNumber(z, "s_end_frac", where);
        if (s_end_m.has_value() == s_end_frac.has_value()) {
          throw FormatError(where +
                            ": specify exactly one of \"s_end_m\" or "
                            "\"s_end_frac\"");
        }
        if (s_start_m) {
          if (!(*s_start_m >= 0.0)) {
            throw FieldError(where, "s_start_m", "must be non-negative");
          }
          zone.s_start_m = *s_start_m;
        } else {
          if (!(*s_start_frac >= 0.0 && *s_start_frac <= 1.0)) {
            throw FieldError(where, "s_start_frac", "must be in [0, 1]");
          }
          zone.s_start_m = *s_start_frac * total_length_m;
        }
        if (s_end_m) {
          if (!(*s_end_m >= 0.0)) {
            throw FieldError(where, "s_end_m", "must be non-negative");
          }
          zone.s_end_m = *s_end_m;
        } else {
          if (!(*s_end_frac >= 0.0 && *s_end_frac <= 1.0)) {
            throw FieldError(where, "s_end_frac", "must be in [0, 1]");
          }
          zone.s_end_m = *s_end_frac * total_length_m;
        }
        if (!(zone.s_end_m - zone.s_start_m >= kMinPositiveSpecValue)) {
          throw FormatError(where + ": zone span must be at least 1e-5 m");
        }
        const auto max_lin = OptionalFiniteNumber(z, "max_linear_mps", where);
        const auto max_spd = OptionalFiniteNumber(z, "max_speed_mps", where);
        if (max_lin && max_spd) {
          throw FormatError(where +
                            ": specify at most one of \"max_linear_mps\" or "
                            "\"max_speed_mps\"");
        }
        if (max_lin) {
          ValidateSpecPositive(*max_lin, where, "max_linear_mps");
          zone.max_linear_mps = max_lin;
        } else if (max_spd) {
          ValidateSpecPositive(*max_spd, where, "max_speed_mps");
          zone.max_linear_mps = max_spd;
        }

        const auto max_la =
            OptionalFiniteNumber(z, "max_linear_accel_mps2", where);
        const auto max_ac = OptionalFiniteNumber(z, "max_accel_mps2", where);
        if (max_la && max_ac) {
          throw FormatError(where +
                            ": specify at most one of "
                            "\"max_linear_accel_mps2\" or \"max_accel_mps2\"");
        }
        if (max_la) {
          ValidateSpecPositive(*max_la, where, "max_linear_accel_mps2");
          zone.max_linear_accel_mps2 = max_la;
        } else if (max_ac) {
          ValidateSpecPositive(*max_ac, where, "max_accel_mps2");
          zone.max_linear_accel_mps2 = max_ac;
        }
        if (const auto zcorr = OptionalFiniteNumber(z, "corridor_m", where)) {
          ValidateSpecPositive(*zcorr, where, "corridor_m");
          zone.corridor_m = zcorr;
        }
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
        if (const auto nit = o.find("name"); nit != o.end()) {
          if (!nit->is_string()) {
            throw FieldError(where, "name", "expected a string");
          }
          obs.name = nit->get<std::string>();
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
        const Json& name_val = Member(mk, "name", where);
        if (!name_val.is_string() ||
            name_val.get_ref<const std::string&>().empty()) {
          throw FieldError(where, "name", "expected a non-empty string");
        }
        std::string action;
        if (const auto act_it = mk.find("action"); act_it != mk.end()) {
          if (!act_it->is_string()) {
            throw FieldError(where, "action", "expected a string");
          }
          action = act_it->get<std::string>();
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
        spec.events.push_back(
            {name_val.get<std::string>(), s_m, std::move(action)});
      }
    }

    // Validate complete spec by constructing the SpatialPath once so invalid
    // zone/event bounds are caught at parse time.
    (void)SpatialPath::FromSpec(spec);

    SpatialPathSpecLoadResult result;
    result.spec = std::move(spec);
    return result;
  } catch (const std::exception& e) {
    return FailSpec(source, e.what());
  }
}

std::string SerializeSpatialPathSpec(const SpatialPathSpec& spec) {
  std::string out;
  out.reserve(512 + spec.waypoints.size() * 128);
  out += "{\n";
  out += "  \"version\": " + std::to_string(kSpatialPathSchemaVersion) + ",\n";
  out += "  \"name\": " + QuoteJsonString(spec.name) + ",\n";
  out += "  \"sample_spacing_m\": " +
         FormatFixed6Trimmed(spec.sample_spacing_m, "sample_spacing_m") + ",\n";
  out += "  \"default_corridor_m\": " +
         FormatFixed6Trimmed(spec.default_corridor_m, "default_corridor_m") +
         ",\n";
  out +=
      "  \"default_max_speed_mps\": " +
      FormatFixed6Trimmed(spec.default_max_speed_mps, "default_max_speed_mps") +
      ",\n";
  out += "  \"default_max_accel_mps2\": " +
         FormatFixed6Trimmed(spec.default_max_accel_mps2,
                             "default_max_accel_mps2") +
         ",\n";

  // Waypoints: one compact object per line so a 1-waypoint edit = 1-line diff.
  out += "  \"waypoints\": [";
  if (!spec.waypoints.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.waypoints.size(); ++i) {
    const SpatialWaypointSpec& wp = spec.waypoints[i];
    out += "    {\"x_m\": " + FormatFixed6Trimmed(wp.x_m, "waypoints.x_m") +
           ", \"y_m\": " + FormatFixed6Trimmed(wp.y_m, "waypoints.y_m") +
           ", \"yaw_rad\": " +
           FormatFixed6Trimmed(wp.yaw_rad, "waypoints.yaw_rad");
    if (wp.corridor_m) {
      out += ", \"corridor_m\": " +
             FormatFixed6Trimmed(*wp.corridor_m, "waypoints.corridor_m");
    }
    if (wp.tangent_rad) {
      out += ", \"tangent_rad\": " +
             FormatFixed6Trimmed(*wp.tangent_rad, "waypoints.tangent_rad");
    }
    if (wp.tangent_strength) {
      out += ", \"tangent_strength\": " +
             FormatFixed6Trimmed(*wp.tangent_strength,
                                 "waypoints.tangent_strength");
    }
    if (wp.stop) {
      out += ", \"stop\": true";
    }
    if (wp.stop_dwell_s) {
      out += ", \"stop_dwell_s\": " +
             FormatFixed6Trimmed(*wp.stop_dwell_s, "waypoints.stop_dwell_s");
    }
    if (wp.provenance) {
      out += ", \"provenance\": {\"source\": " +
             QuoteJsonString(wp.provenance->source) + ", \"timestamp_iso\": " +
             QuoteJsonString(wp.provenance->timestamp_iso) +
             ", \"pose_std_m\": " +
             FormatFixed6Trimmed(wp.provenance->pose_std_m,
                                 "waypoints.provenance.pose_std_m") +
             "}";
    }
    out += "}";
    if (i + 1 < spec.waypoints.size()) out += ",";
    out += "\n";
  }
  out += spec.waypoints.empty() ? "],\n" : "  ],\n";

  // Zones: one compact object per line.
  out += "  \"zones\": [";
  if (!spec.zones.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.zones.size(); ++i) {
    const SpatialZoneSpec& z = spec.zones[i];
    out += "    {";
    bool first = true;
    auto sep = [&]() {
      if (!first) out += ", ";
      first = false;
    };
    if (!z.name.empty()) {
      sep();
      out += "\"name\": " + QuoteJsonString(z.name);
    }
    sep();
    out +=
        "\"s_start_m\": " + FormatFixed6Trimmed(z.s_start_m, "zones.s_start_m");
    sep();
    out += "\"s_end_m\": " + FormatFixed6Trimmed(z.s_end_m, "zones.s_end_m");
    if (z.max_linear_mps) {
      sep();
      out += "\"max_linear_mps\": " +
             FormatFixed6Trimmed(*z.max_linear_mps, "zones.max_linear_mps");
    }
    if (z.max_linear_accel_mps2) {
      sep();
      out += "\"max_linear_accel_mps2\": " +
             FormatFixed6Trimmed(*z.max_linear_accel_mps2,
                                 "zones.max_linear_accel_mps2");
    }
    if (z.corridor_m) {
      sep();
      out += "\"corridor_m\": " +
             FormatFixed6Trimmed(*z.corridor_m, "zones.corridor_m");
    }
    out += "}";
    if (i + 1 < spec.zones.size()) out += ",";
    out += "\n";
  }
  out += spec.zones.empty() ? "],\n" : "  ],\n";

  // Obstacles: one compact object per line.
  out += "  \"obstacles\": [";
  if (!spec.obstacles.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.obstacles.size(); ++i) {
    const SpatialObstacle& o = spec.obstacles[i];
    out += "    {";
    if (!o.name.empty()) {
      out += "\"name\": " + QuoteJsonString(o.name) + ", ";
    }
    out += "\"x_m\": " + FormatFixed6Trimmed(o.x_m, "obstacles.x_m") +
           ", \"y_m\": " + FormatFixed6Trimmed(o.y_m, "obstacles.y_m") +
           ", \"radius_m\": " +
           FormatFixed6Trimmed(o.radius_m, "obstacles.radius_m") + "}";
    if (i + 1 < spec.obstacles.size()) out += ",";
    out += "\n";
  }
  out += spec.obstacles.empty() ? "],\n" : "  ],\n";

  // Events: one compact object per line.
  out += "  \"events\": [";
  if (!spec.events.empty()) out += "\n";
  for (std::size_t i = 0; i < spec.events.size(); ++i) {
    const SpatialEventSpec& ev = spec.events[i];
    out += "    {\"name\": " + QuoteJsonString(ev.name) +
           ", \"s_m\": " + FormatFixed6Trimmed(ev.s_m, "events.s_m");
    if (!ev.action.empty()) {
      out += ", \"action\": " + QuoteJsonString(ev.action);
    }
    out += "}";
    if (i + 1 < spec.events.size()) out += ",";
    out += "\n";
  }
  out += spec.events.empty() ? "]\n" : "  ]\n";
  out += "}\n";
  return out;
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
