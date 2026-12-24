#include "talOS/configuration/field_keepouts.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_set>
#include <utility>
#include <vector>

#include "toml.hpp"

namespace talos::config {

namespace {

constexpr std::array<std::string_view, 4> kBoundsKeys = {"x_min_m", "x_max_m",
                                                         "y_min_m", "y_max_m"};
constexpr std::array<std::string_view, 5> kCenterKeys = {
    "x_m", "y_m", "length_m", "width_m", "yaw_rad"};
constexpr std::size_t kVertexCoordinateCount = 2;

void RejectUnknownKeys(const toml::table& tbl,
                       const std::unordered_set<std::string_view>& allowed,
                       std::string_view context) {
  for (auto&& [k, v] : tbl) {
    (void)v;
    const std::string_view key = k.str();
    if (!allowed.contains(key)) {
      throw std::invalid_argument(std::string(context) + ": unknown key '" +
                                  std::string(key) + "'");
    }
  }
}

double ReadRequiredFiniteNumber(const toml::table& tbl, std::string_view key,
                                std::string_view context) {
  const auto* node = tbl.get(key);
  if (node == nullptr) {
    throw std::invalid_argument(std::string(context) + ": missing key '" +
                                std::string(key) + "'");
  }
  const auto value = node->value<double>();
  if (!value || !std::isfinite(*value)) {
    throw std::invalid_argument(std::string(context) + ": key '" +
                                std::string(key) + "' must be a finite number");
  }
  return *value;
}

double ReadOptionalFiniteNumber(const toml::table& tbl, std::string_view key,
                                double default_value,
                                std::string_view context) {
  const auto* node = tbl.get(key);
  if (node == nullptr) return default_value;
  const auto value = node->value<double>();
  if (!value || !std::isfinite(*value)) {
    throw std::invalid_argument(std::string(context) + ": key '" +
                                std::string(key) + "' must be a finite number");
  }
  return *value;
}

FieldKeepout ParseBoxKeepout(const toml::table& tbl, std::string name,
                             std::string_view entry_ctx,
                             std::string_view named_ctx) {
  bool has_any_bounds = false;
  for (const std::string_view key : kBoundsKeys) {
    if (tbl.contains(key)) has_any_bounds = true;
  }
  bool has_any_center = false;
  for (const std::string_view key : kCenterKeys) {
    if (tbl.contains(key)) has_any_center = true;
  }
  if (has_any_bounds && has_any_center) {
    throw std::invalid_argument(
        std::string(named_ctx) +
        ": box keepout cannot mix bounds keys (x_min_m/x_max_m/y_min_m/"
        "y_max_m) with center keys (x_m/y_m/length_m/width_m/yaw_rad)");
  }
  if (!has_any_bounds && !has_any_center) {
    throw std::invalid_argument(
        std::string(named_ctx) +
        ": box keepout must specify either (x_min_m, x_max_m, y_min_m, "
        "y_max_m) or (x_m, y_m, length_m, width_m[, yaw_rad])");
  }

  FieldKeepout out;
  out.name = std::move(name);
  out.kind = FieldKeepoutKind::kBox;

  if (has_any_bounds) {
    static const std::unordered_set<std::string_view> kAllowedBounds = {
        "name", "kind", "x_min_m", "x_max_m", "y_min_m", "y_max_m"};
    RejectUnknownKeys(tbl, kAllowedBounds, named_ctx);
    const double x_min_m = ReadRequiredFiniteNumber(tbl, "x_min_m", named_ctx);
    const double x_max_m = ReadRequiredFiniteNumber(tbl, "x_max_m", named_ctx);
    const double y_min_m = ReadRequiredFiniteNumber(tbl, "y_min_m", named_ctx);
    const double y_max_m = ReadRequiredFiniteNumber(tbl, "y_max_m", named_ctx);
    const double length_m = x_max_m - x_min_m;
    const double width_m = y_max_m - y_min_m;
    if (!std::isfinite(length_m) || !(length_m > 0.0)) {
      throw std::invalid_argument(
          std::string(named_ctx) +
          ": box requires finite x_max_m > x_min_m (positive extent)");
    }
    if (!std::isfinite(width_m) || !(width_m > 0.0)) {
      throw std::invalid_argument(
          std::string(named_ctx) +
          ": box requires finite y_max_m > y_min_m (positive extent)");
    }
    const double x_m = x_min_m + length_m / 2.0;
    const double y_m = y_min_m + width_m / 2.0;
    if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
      throw std::invalid_argument(std::string(named_ctx) +
                                  ": box center overflows finite range");
    }
    out.x_m = x_m;
    out.y_m = y_m;
    out.length_m = length_m;
    out.width_m = width_m;
    out.yaw_rad = 0.0;
  } else {
    static const std::unordered_set<std::string_view> kAllowedCenter = {
        "name", "kind", "x_m", "y_m", "length_m", "width_m", "yaw_rad"};
    RejectUnknownKeys(tbl, kAllowedCenter, named_ctx);
    out.x_m = ReadRequiredFiniteNumber(tbl, "x_m", named_ctx);
    out.y_m = ReadRequiredFiniteNumber(tbl, "y_m", named_ctx);
    out.length_m = ReadRequiredFiniteNumber(tbl, "length_m", named_ctx);
    out.width_m = ReadRequiredFiniteNumber(tbl, "width_m", named_ctx);
    out.yaw_rad = ReadOptionalFiniteNumber(tbl, "yaw_rad", 0.0, named_ctx);
  }
  ValidateFieldKeepout(out, entry_ctx);
  return out;
}

FieldKeepout ParsePolygonKeepout(const toml::table& tbl, std::string name,
                                 std::string_view entry_ctx,
                                 std::string_view named_ctx) {
  static const std::unordered_set<std::string_view> kAllowedPolygon = {
      "name", "kind", "vertices"};
  RejectUnknownKeys(tbl, kAllowedPolygon, named_ctx);
  const auto* vertices_node = tbl.get("vertices");
  if (vertices_node == nullptr) {
    throw std::invalid_argument(std::string(named_ctx) +
                                ": missing key 'vertices'");
  }
  const auto* vertices_arr = vertices_node->as_array();
  if (vertices_arr == nullptr) {
    throw std::invalid_argument(std::string(named_ctx) +
                                ": key 'vertices' must be an array of "
                                "[x_m, y_m] pairs");
  }
  FieldKeepout out;
  out.name = std::move(name);
  out.kind = FieldKeepoutKind::kPolygon;
  out.vertices.reserve(vertices_arr->size());
  for (std::size_t i = 0; i < vertices_arr->size(); ++i) {
    const std::string v_ctx =
        std::string(named_ctx) + " vertices[" + std::to_string(i) + "]";
    const auto* pair = vertices_arr->get(i)->as_array();
    if (pair == nullptr || pair->size() != kVertexCoordinateCount) {
      throw std::invalid_argument(v_ctx +
                                  ": must be a 2-element array [x_m, y_m]");
    }
    const auto x_m = pair->get(0)->value<double>();
    const auto y_m = pair->get(1)->value<double>();
    if (!x_m || !std::isfinite(*x_m) || !y_m || !std::isfinite(*y_m)) {
      throw std::invalid_argument(v_ctx +
                                  ": vertex coordinates must be finite "
                                  "numbers");
    }
    out.vertices.push_back(FieldPoint2d{.x_m = *x_m, .y_m = *y_m});
  }
  ValidateFieldKeepout(out, entry_ctx);
  return out;
}

std::vector<FieldKeepout> ParseKeepoutsTable(const toml::table& doc,
                                             std::string_view source_label) {
  for (auto&& [k, v] : doc) {
    (void)v;
    const std::string_view key = k.str();
    if (key == "keepout") continue;
    if (key == "keepouts") {
      throw std::invalid_argument(std::string(source_label) +
                                  ": unknown top-level key 'keepouts'; did "
                                  "you mean [[keepout]]?");
    }
    throw std::invalid_argument(std::string(source_label) +
                                ": unknown top-level key '" + std::string(key) +
                                "'");
  }

  std::vector<FieldKeepout> out;
  const auto* keepouts_node = doc.get("keepout");
  if (keepouts_node == nullptr) return out;
  const auto* keepouts_arr = keepouts_node->as_array();
  if (keepouts_arr == nullptr) {
    throw std::invalid_argument(std::string(source_label) +
                                ": 'keepout' must be an array of tables "
                                "([[keepout]])");
  }

  out.reserve(keepouts_arr->size());
  std::unordered_set<std::string> seen_names;
  seen_names.reserve(keepouts_arr->size());
  for (std::size_t i = 0; i < keepouts_arr->size(); ++i) {
    const std::string ctx =
        std::string(source_label) + ": keepout[" + std::to_string(i) + "]";
    const auto* tbl = keepouts_arr->get(i)->as_table();
    if (tbl == nullptr) {
      throw std::invalid_argument(ctx + " must be a table");
    }
    const auto* name_node = tbl->get("name");
    if (name_node == nullptr) {
      throw std::invalid_argument(ctx + ": missing key 'name'");
    }
    const auto name = name_node->value_exact<std::string>();
    if (!name || name->empty()) {
      throw std::invalid_argument(ctx +
                                  ": key 'name' must be a non-empty string");
    }
    if (name->find('\0') != std::string::npos) {
      throw std::invalid_argument(ctx +
                                  ": key 'name' must not contain a NUL byte");
    }
    if (!seen_names.insert(*name).second) {
      throw std::invalid_argument(ctx + ": duplicate keepout name '" + *name +
                                  "'");
    }

    const std::string named_ctx = ctx + " '" + *name + "'";
    const auto* kind_node = tbl->get("kind");
    if (kind_node == nullptr) {
      throw std::invalid_argument(named_ctx + ": missing key 'kind'");
    }
    const auto kind = kind_node->value_exact<std::string>();
    if (!kind) {
      throw std::invalid_argument(named_ctx +
                                  ": key 'kind' must be 'box' or 'polygon'");
    }
    if (*kind == "box") {
      out.push_back(ParseBoxKeepout(*tbl, *name, ctx, named_ctx));
    } else if (*kind == "polygon") {
      out.push_back(ParsePolygonKeepout(*tbl, *name, ctx, named_ctx));
    } else {
      throw std::invalid_argument(
          named_ctx + ": key 'kind' must be 'box' or 'polygon', not '" + *kind +
          "'");
    }
  }
  return out;
}

}  // namespace

std::vector<FieldKeepout> ParseFieldKeepoutsString(
    std::string_view toml_content, std::string_view source_label) {
  toml::table doc;
  try {
    doc = toml::parse(toml_content, source_label);
  } catch (const toml::parse_error& err) {
    throw std::invalid_argument(std::string(source_label) +
                                ": TOML parse error: " + err.what());
  }
  return ParseKeepoutsTable(doc, source_label);
}

std::vector<FieldKeepout> ParseFieldKeepoutsFile(const std::string& path) {
  if (path.find('\0') != std::string::npos) {
    throw std::invalid_argument(
        "field keepouts: invalid path containing NUL byte");
  }
  std::error_code ec;
  if (std::filesystem::is_directory(path, ec)) {
    throw std::invalid_argument(path +
                                ": cannot read field keepouts (is a "
                                "directory)");
  }
  if (!std::filesystem::is_regular_file(path, ec)) {
    std::string message = path + ": no such field keepouts file";
    if (ec) message += " (" + ec.message() + ")";
    throw std::invalid_argument(message);
  }
  std::ifstream input(path);
  if (!input.is_open()) {
    throw std::invalid_argument(path + ": cannot open field keepouts file");
  }
  std::stringstream buffer;
  buffer << input.rdbuf();
  return ParseFieldKeepoutsString(buffer.str(), path);
}

}  // namespace talos::config
