#include "talOS/simulation/mujoco/tag_layout_origin.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace talos::simulation::mujoco {

bool UsesBlueWallOrigin(const nlohmann::json& root, const nlohmann::json& tags,
                        double length_m, double width_m,
                        const std::string& where) {
  constexpr double kInferEpsM = 1e-6;
  const bool has_dims = std::isfinite(length_m) && std::isfinite(width_m) &&
                        length_m > 0.0 && width_m > 0.0;
  if (root.contains("origin")) {
    const nlohmann::json& origin = root.at("origin");
    if (origin == "field_center") return false;
    if (origin != "blue_wall") {
      throw std::invalid_argument(
          where + ": 'origin' must be 'field_center' or 'blue_wall'");
    }
    if (!has_dims) {
      throw std::invalid_argument(
          where + ": origin 'blue_wall' needs the field's length and width");
    }
    return true;
  }
  if (!has_dims) return false;
  bool past_half_extent = false;
  for (const nlohmann::json& tag : tags) {
    // A malformed tag is reported where it is parsed.
    const nlohmann::json* at = &tag;
    for (const char* key : {"pose", "translation"}) {
      if (!at->is_object() || !at->contains(key)) return false;
      at = &at->at(key);
    }
    if (!at->is_object() || !at->contains("x") || !at->contains("y") ||
        !at->at("x").is_number() || !at->at("y").is_number()) {
      return false;
    }
    const double x_m = at->at("x").get<double>();
    const double y_m = at->at("y").get<double>();
    if (x_m < -kInferEpsM || y_m < -kInferEpsM) return false;
    past_half_extent = past_half_extent || x_m > 0.5 * length_m + kInferEpsM ||
                       y_m > 0.5 * width_m + kInferEpsM;
  }
  return past_half_extent;
}

}  // namespace talos::simulation::mujoco
