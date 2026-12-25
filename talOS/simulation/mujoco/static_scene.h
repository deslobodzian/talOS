#pragma once

// Plain descriptions of a compiled field and robot that MujocoPlant reports:
// the field's floor and the static scene exported to sim_scene.json.

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace talos::simulation::mujoco {

// Static primitive geom extracted from the compiled field model for
// sim_scene.json export (REQ-DEV-56).
struct SceneGeom {
  enum class Kind { kBox, kCylinder, kSphere, kCapsule };
  std::string name;
  Kind kind{Kind::kBox};
  std::array<double, 3> pos_m{};
  std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> size_m{};
  std::array<double, 4> rgba{0.5, 0.5, 0.5, 1.0};
};

struct SceneModule {
  std::string name;
  std::array<double, 3> pos_m{};
};

struct SceneRobot {
  std::array<double, 3> frame_m{};
  std::array<double, 3> bumper_m{};
  double bumper_z_m{0.0};
  double wheel_radius_m{0.0508};
  double wheel_width_m{0.038};
  std::vector<SceneModule> modules;
};

// Field floor dimensions, centred on the origin.
struct FieldFloor {
  double length_m{0.0};  // along x
  double width_m{0.0};   // along y
};

struct StaticScene {
  double field_length_m{16.0};
  double field_width_m{8.0};
  bool has_field_dimensions{false};
  std::vector<SceneGeom> field_geoms;
  std::optional<SceneRobot> robot;
};

}  // namespace talos::simulation::mujoco
