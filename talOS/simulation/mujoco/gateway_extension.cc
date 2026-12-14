#include "talOS/simulation/mujoco/gateway_extension.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_set>
#include <utility>
#include <vector>

#include "sim/topics.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/simulation/mujoco/plant_internal.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"

namespace talos::simulation::mujoco {

namespace {

using hardware::sim::PlantMotor;

std::string OwnsChassis(std::string_view key) {
  return std::string(key) +
         ": the robot model's root body has a freejoint, so the model owns "
         "the chassis and its wheels; remove it from a MuJoCo gateway config";
}

constexpr std::size_t kMaxFieldLayoutBytes = std::size_t{4} * 1024 * 1024;
constexpr std::size_t kMaxSceneTags = 256;
constexpr std::size_t kMaxSceneCameras = 16;

// A body's name for a refusal: its own, else its id.
std::string BodyName(const mjModel& model, int body) {
  const char* name = mj_id2name(&model, mjOBJ_BODY, body);
  return name != nullptr && name[0] != '\0' ? std::string(name)
                                            : "body " + std::to_string(body);
}

std::string ReadBoundedFile(const std::string& path, std::size_t max_bytes,
                            std::string_view label) {
  std::error_code ec;
  const auto status = std::filesystem::status(path, ec);
  if (ec || !std::filesystem::is_regular_file(status)) {
    throw std::invalid_argument(std::string(label) + ": cannot read '" + path +
                                "'");
  }
  const auto size = std::filesystem::file_size(path, ec);
  if (ec || size > max_bytes) {
    throw std::invalid_argument(std::string(label) + ": '" + path +
                                "' exceeds maximum size");
  }
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    throw std::invalid_argument(std::string(label) + ": failed to open '" +
                                path + "'");
  }
  std::string contents(static_cast<std::size_t>(size), '\0');
  if (size > 0 &&
      !in.read(contents.data(), static_cast<std::streamsize>(size))) {
    throw std::invalid_argument(std::string(label) + ": failed to read '" +
                                path + "'");
  }
  return contents;
}

double RequireJsonFiniteNumber(const nlohmann::json& obj, const char* key,
                               const std::string& where) {
  if (!obj.is_object() || !obj.contains(key)) {
    throw std::invalid_argument(where + ": missing '" + key + "'");
  }
  const auto& v = obj.at(key);
  if (!v.is_number() || v.is_boolean()) {
    throw std::invalid_argument(where + ": '" + key + "' must be a number");
  }
  const double d = v.get<double>();
  if (!std::isfinite(d)) {
    throw std::invalid_argument(where + ": '" + key + "' must be finite");
  }
  return d;
}

std::optional<double> ReadOptionalTomlNumber(const toml::table* table,
                                             std::string_view key,
                                             const std::string& where) {
  if (table == nullptr) return std::nullopt;
  const toml::node* node = table->get(key);
  if (node == nullptr) return std::nullopt;
  if (!node->is_number()) {
    throw std::invalid_argument(where + " must be a finite number");
  }
  const auto value = node->value<double>();
  if (!value || !std::isfinite(*value)) {
    throw std::invalid_argument(where + " must be a finite number");
  }
  return value;
}

const char* SceneGeomKindName(SceneGeom::Kind kind) {
  switch (kind) {
    case SceneGeom::Kind::kBox:
      return "box";
    case SceneGeom::Kind::kCylinder:
      return "cylinder";
    case SceneGeom::Kind::kSphere:
      return "sphere";
    case SceneGeom::Kind::kCapsule:
      return "capsule";
  }
  return "box";
}

nlohmann::json SceneGeomToJson(const SceneGeom& g) {
  return nlohmann::json{
      {"name", g.name},     {"kind", SceneGeomKindName(g.kind)},
      {"pos_m", g.pos_m},   {"quat_wxyz", g.quat_wxyz},
      {"size_m", g.size_m}, {"rgba", g.rgba},
  };
}

void WriteAtomicTextFile(const std::string& path, std::string_view text) {
  const std::filesystem::path target(path);
  const std::filesystem::path tmp(path + ".tmp");
  std::error_code ec;
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
      throw std::runtime_error("mujoco_gateway: cannot open '" + tmp.string() +
                               "' for writing sim scene");
    }
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    out.flush();
    if (!out.good()) {
      out.close();
      std::filesystem::remove(tmp, ec);
      throw std::runtime_error("mujoco_gateway: failed writing '" +
                               tmp.string() + "'");
    }
  }
  std::filesystem::rename(tmp, target, ec);
  if (ec) {
    std::error_code rm_ec;
    std::filesystem::remove(tmp, rm_ec);
    throw std::runtime_error("mujoco_gateway: cannot rename '" + tmp.string() +
                             "' to '" + path + "': " + ec.message());
  }
}

}  // namespace

MujocoGatewayExtension::MujocoGatewayExtension(Options options)
    : options_(std::move(options)) {}

MujocoGatewayExtension::~MujocoGatewayExtension() = default;

void MujocoGatewayExtension::SetPerturbations(
    const hardware::sim::PlantPerturbations& perturbations) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::SetPerturbations called reentrantly");
  }
  if (plant_ != nullptr) {
    throw std::logic_error(
        "MujocoGatewayExtension::SetPerturbations: already configured");
  }
  hardware::sim::ValidatePlantPerturbations(perturbations, "mujoco_gateway");
  perturbations_ = perturbations;
}

void MujocoGatewayExtension::SetSimSceneOut(std::string_view path) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::SetSimSceneOut called reentrantly");
  }
  if (plant_ != nullptr) {
    throw std::logic_error(
        "MujocoGatewayExtension::SetSimSceneOut: already configured");
  }
  if (path.empty() || path.find('\0') != std::string_view::npos) {
    throw std::invalid_argument(
        "mujoco_gateway: --sim-scene-out path must be non-empty");
  }
  sim_scene_out_.assign(path);
}

void MujocoGatewayExtension::Configure(
    const config::RobotConfig& config,
    const hardware::sim::PhysicsOptions& options,
    hardware::sim::PhysicsSimBackend& backend) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::Configure called reentrantly");
  }
  if (plant_ != nullptr) {
    throw std::logic_error(
        "MujocoGatewayExtension::Configure: already configured");
  }
  internal::ScopedHook guard(in_hook_);
  if (!config.simulation.mujoco) {
    throw std::invalid_argument(
        "[simulation.mujoco] robot_model: the config sets no robot model; "
        "the MuJoCo gateway simulates one (sim_gateway runs a config without "
        "[simulation.mujoco])");
  }
  const config::SimulationMujocoConfig& model = *config.simulation.mujoco;

  // The motors as the backend will bind them (config.hardware carries the
  // same local motor types the gateway hands SetLocalMotorTypes): one source
  // for the gear and winding constants the model's damping G^2*b_m is
  // compiled from, and that Bind then compares exactly. Their names view
  // into `config`, which outlives MakePlant; the plant keeps no name.
  const std::vector<PlantMotor> motors =
      hardware::sim::PhysicsSimBackend::PlantMotors(config.hardware);

  const std::string field_xml =
      !model.field_model.empty()
          ? model.field_model
          : (options_.default_field ? options_.default_field() : std::string());

  // Build all owned state in locals first (new_plant declared after new_rules
  // and new_game so exception unwind destroys new_plant before the rules it
  // references), and commit only once every check and publisher succeeds.
  std::vector<std::unique_ptr<WorldRules>> new_rules;
  std::unique_ptr<GameRules> new_game;
  ScriptedShooters* new_shooters = nullptr;
  std::unique_ptr<MujocoPlant> new_plant =
      MakePlant(PlantModel{.field_xml = field_xml,
                           .robot_xml = model.robot_model,
                           .start_x_m = options.start_x_m,
                           .start_y_m = options.start_y_m,
                           .start_yaw_rad = options.start_yaw_rad,
                           .sleeping = model.sleeping,
                           .perturbations = perturbations_},
                motors);

  const mjModel& compiled = *new_plant->model();
  if (config.simulation.start_pose) {
    const int centre = mj_name2id(&compiled, mjOBJ_SITE, "field_centre");
    if (centre >= 0 && compiled.site_bodyid[centre] == 0) {
      const mjtNum* pos =
          compiled.site_pos + static_cast<std::ptrdiff_t>(3) * centre;
      if (std::isfinite(pos[0]) && pos[0] > 0.0 && std::isfinite(pos[1]) &&
          pos[1] > 0.0) {
        const auto check_extent = [&](const char* key, double value,
                                      double extent_m) {
          if (!(value >= 0.0 && value <= extent_m)) {
            std::ostringstream message;
            message << "[simulation.start_pose] " << key << " = " << value
                    << " is off the field, whose floor spans " << key
                    << " 0 to " << extent_m;
            throw std::invalid_argument(message.str());
          }
        };
        check_extent("x_m", config.simulation.start_pose->x_m, 2.0 * pos[0]);
        check_extent("y_m", config.simulation.start_pose->y_m, 2.0 * pos[1]);
      }
    }
  }

  if (new_plant->chassis()) {
    const toml::node_view<const toml::node> simulation =
        config.toml_data["simulation"];
    if (simulation["wheel_radius_m"]) {
      throw std::invalid_argument(OwnsChassis("[simulation] wheel_radius_m"));
    }
    if (!config.simulation.swerve_modules.empty()) {
      throw std::invalid_argument(OwnsChassis("[[simulation.swerve_modules]]"));
    }
    // [simulation.chassis] is also read by autonomous (SwerveDynamicModel) and
    // Studio Auto from robot.toml; accept it and note that MuJoCo's freejoint
    // model owns simulated chassis dynamics rather than PhysicsSimBackend.
    if (config.simulation.chassis && options_.log != nullptr) {
      *options_.log << "sim_gateway: freejoint MuJoCo model owns simulated "
                       "chassis physics; [simulation.chassis] applies only to "
                       "controller/planner nodes\n";
    }
    if (options.wheel_radius_error_frac != 0.0) {
      throw std::invalid_argument(OwnsChassis("--wheel-radius-error"));
    }
    if (options.wheel_slip_gain != 0.0) {
      throw std::invalid_argument(OwnsChassis("--wheel-slip-gain"));
    }
  }

  // The game pieces: every free body but the robot's root (the robot's
  // other bodies hang below it and have no free joint), in body order, at
  // most kMaxGamePieces, all of one bounding radius.
  std::vector<int> new_piece_bodies;
  for (int body = 1; body < compiled.nbody; ++body) {
    if (body == new_plant->robot_root_body() ||
        compiled.body_jntnum[body] < 1) {
      continue;
    }
    const int jnt = compiled.body_jntadr[body];
    if (jnt < 0 || jnt >= compiled.njnt ||
        compiled.jnt_type[jnt] != mjJNT_FREE) {
      continue;
    }
    new_piece_bodies.push_back(body);
  }
  if (new_piece_bodies.size() > kMaxGamePieces) {
    throw std::invalid_argument(
        "[simulation.mujoco] field_model = '" + field_xml +
        "': the model has " + std::to_string(new_piece_bodies.size()) +
        " game pieces (free bodies besides the robot), more than the " +
        std::to_string(kMaxGamePieces) + " /sim/telemetry/pieces carries");
  }
  const auto radius_of = [&compiled](int body) {
    if (compiled.body_geomnum[body] <= 0) return 0.0F;
    const int geom = compiled.body_geomadr[body];
    if (geom < 0 || geom >= compiled.ngeom) return 0.0F;
    return static_cast<float>(compiled.geom_rbound[geom]);
  };
  const float first_radius =
      new_piece_bodies.empty() ? 0.0F : radius_of(new_piece_bodies.front());
  for (const int body : new_piece_bodies) {
    const float radius = radius_of(body);
    if (!std::isfinite(radius) || radius < 0.0F) {
      throw std::invalid_argument(
          "[simulation.mujoco] field_model = '" + field_xml + "': game piece " +
          BodyName(compiled, body) + " has a non-finite or negative radius");
    }
    if (radius != first_radius) {
      throw std::invalid_argument(
          "[simulation.mujoco] field_model = '" + field_xml +
          "': game pieces " + BodyName(compiled, new_piece_bodies.front()) +
          " and " + BodyName(compiled, body) +
          " differ in radius; /sim/telemetry/pieces carries one");
    }
  }
  ::sim::GamePieces new_pieces{};
  new_pieces.mutate_pieces_count(
      static_cast<uint32_t>(new_piece_bodies.size()));
  new_pieces.mutate_radius_m(first_radius);

  std::vector<hardware::sim::PhysicsSimBackend::WorldInput> inputs;
  for (const hardware::DigitalInputConfig& input :
       config.hardware.digital_inputs) {
    if (input.sim_sensor.sensor.empty()) continue;
    inputs.push_back({.input = input.name.str(),
                      .sensor = input.sim_sensor.sensor,
                      .closed_reads = input.sim_sensor.closed_reads});
  }
  // World rules, before the plant's first step: the robot's scripted
  // shooters, then the field's game, so a piece a shooter launches in a step
  // is judged at its exit in that step. A bad contract throws
  // std::invalid_argument naming the element: a config refusal.
  std::unique_ptr<WorldRules> shooters =
      MakeScriptedShooters(*new_plant->model());
  if (shooters != nullptr) {
    auto* typed = dynamic_cast<ScriptedShooters*>(shooters.get());
    new_plant->AddRules(*shooters);
    new_rules.push_back(std::move(shooters));
    new_shooters = typed;
  }
  if (options_.make_rules) {
    new_game = options_.make_rules(GameOptions{.seed = model.seed});
    if (new_game != nullptr) {
      new_plant->AddRules(*new_game);
    }
  }
  // Parse [simulation.mujoco.vision] if configured: WPILib AprilTag field
  // layout JSON and camera mount extrinsics from each configured camera
  // subsystem (REQ-DEV-54).
  bool new_vision_enabled = false;
  std::vector<VisionCamera> new_vision_cameras;
  std::vector<VisionTag> new_vision_tags;
  bool layout_has_dims = false;
  double layout_length_m = 0.0;
  double layout_width_m = 0.0;
  if (model.vision.has_value()) {
    const config::SimulationMujocoVisionConfig& vision_cfg = *model.vision;
    constexpr std::string_view kVisionLabel = "[simulation.mujoco.vision]";
    if (vision_cfg.cameras.size() > kMaxVisionCameras) {
      throw std::invalid_argument(
          std::string(kVisionLabel) + " cameras lists " +
          std::to_string(vision_cfg.cameras.size()) +
          " cameras, more than the " + std::to_string(kMaxVisionCameras) +
          " /sim/state/vision carries");
    }
    if (!std::isfinite(vision_cfg.tag_size_m) ||
        !(vision_cfg.tag_size_m > 0.0)) {
      throw std::invalid_argument(std::string(kVisionLabel) +
                                  " tag_size_m must be finite and positive");
    }
    if (vision_cfg.field_layout.empty()) {
      throw std::invalid_argument(std::string(kVisionLabel) +
                                  " field_layout must be a non-empty path");
    }
    const std::string layout_text =
        ReadBoundedFile(vision_cfg.field_layout, kMaxFieldLayoutBytes,
                        "[simulation.mujoco.vision] field_layout");
    nlohmann::json root;
    try {
      root = nlohmann::json::parse(layout_text);
    } catch (const std::exception& e) {
      throw std::invalid_argument("[simulation.mujoco.vision] field_layout '" +
                                  vision_cfg.field_layout +
                                  "': JSON parse error: " + e.what());
    }
    if (!root.is_object()) {
      throw std::invalid_argument("[simulation.mujoco.vision] field_layout '" +
                                  vision_cfg.field_layout +
                                  "': root must be a JSON object");
    }
    const nlohmann::json* dims = nullptr;
    if (root.contains("field-dimensions") &&
        root.at("field-dimensions").is_object()) {
      dims = &root.at("field-dimensions");
    } else if (root.contains("field") && root.at("field").is_object()) {
      dims = &root.at("field");
    }
    if (dims != nullptr && dims->contains("length") &&
        dims->contains("width") && dims->at("length").is_number() &&
        !dims->at("length").is_boolean() && dims->at("width").is_number() &&
        !dims->at("width").is_boolean()) {
      const double len = dims->at("length").get<double>();
      const double wid = dims->at("width").get<double>();
      if (std::isfinite(len) && len > 0.0 && std::isfinite(wid) && wid > 0.0) {
        layout_length_m = len;
        layout_width_m = wid;
        layout_has_dims = true;
      }
    }
    const nlohmann::json* tags_arr = nullptr;
    if (root.contains("tags") && root.at("tags").is_array()) {
      tags_arr = &root.at("tags");
    } else if (root.contains("field-tags") &&
               root.at("field-tags").is_array()) {
      tags_arr = &root.at("field-tags");
    }
    if (tags_arr == nullptr || tags_arr->empty()) {
      throw std::invalid_argument(
          "[simulation.mujoco.vision] field_layout '" +
          vision_cfg.field_layout +
          "': missing non-empty 'tags' or 'field-tags' array");
    }
    std::unordered_set<int> seen_tag_ids;
    new_vision_tags.reserve(tags_arr->size());
    for (std::size_t idx = 0; idx < tags_arr->size(); ++idx) {
      const std::string where =
          "[simulation.mujoco.vision] field_layout tags[" +
          std::to_string(idx) + "]";
      const auto& item = (*tags_arr)[idx];
      if (!item.is_object() || !item.contains("ID") || !item.contains("pose")) {
        throw std::invalid_argument(where + ": missing 'ID' or 'pose'");
      }
      const auto& id_node = item.at("ID");
      if (!id_node.is_number_integer() || id_node.is_boolean()) {
        throw std::invalid_argument(where + ": 'ID' must be an integer");
      }
      const int64_t raw_id = id_node.get<int64_t>();
      if (raw_id < 1 || raw_id > std::numeric_limits<int>::max()) {
        throw std::invalid_argument(where + ": 'ID' must be >= 1");
      }
      const int tag_id = static_cast<int>(raw_id);
      if (!seen_tag_ids.insert(tag_id).second) {
        throw std::invalid_argument(where + ": duplicate tag ID " +
                                    std::to_string(tag_id));
      }
      const auto& pose = item.at("pose");
      if (!pose.is_object() || !pose.contains("translation") ||
          !pose.contains("rotation")) {
        throw std::invalid_argument(where +
                                    ": pose missing translation or rotation");
      }
      const auto& tr = pose.at("translation");
      const auto& rot = pose.at("rotation");
      if (!rot.is_object() || !rot.contains("quaternion")) {
        throw std::invalid_argument(where + ": rotation missing quaternion");
      }
      const auto& q = rot.at("quaternion");
      const double tx =
          RequireJsonFiniteNumber(tr, "x", where + ".translation");
      const double ty =
          RequireJsonFiniteNumber(tr, "y", where + ".translation");
      const double tz =
          RequireJsonFiniteNumber(tr, "z", where + ".translation");
      double qw = RequireJsonFiniteNumber(q, "W", where + ".quaternion");
      double qx = RequireJsonFiniteNumber(q, "X", where + ".quaternion");
      double qy = RequireJsonFiniteNumber(q, "Y", where + ".quaternion");
      double qz = RequireJsonFiniteNumber(q, "Z", where + ".quaternion");
      const double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
      if (!std::isfinite(qn) || !(qn > 1e-9)) {
        throw std::invalid_argument(where + ": quaternion has zero norm");
      }
      qw /= qn;
      qx /= qn;
      qy /= qn;
      qz /= qn;
      double tag_size = vision_cfg.tag_size_m;
      if (item.contains("size")) {
        tag_size = RequireJsonFiniteNumber(item, "size", where);
        if (!(tag_size > 0.0)) {
          throw std::invalid_argument(where + ": 'size' must be positive");
        }
      }

      // WPILib tag frame: local +X is outward face normal; local Y and Z span
      // the tag square [-h, +h] x [-h, +h].
      const std::array<double, 3> col_x = {
          1.0 - 2.0 * (qy * qy + qz * qz),
          2.0 * (qx * qy + qw * qz),
          2.0 * (qx * qz - qw * qy),
      };
      const std::array<double, 3> col_y = {
          2.0 * (qx * qy - qw * qz),
          1.0 - 2.0 * (qx * qx + qz * qz),
          2.0 * (qy * qz + qw * qx),
      };
      const std::array<double, 3> col_z = {
          2.0 * (qx * qz + qw * qy),
          2.0 * (qy * qz - qw * qx),
          1.0 - 2.0 * (qx * qx + qy * qy),
      };
      const double h = 0.5 * tag_size;
      const auto corner = [&](double sy, double sz) {
        return std::array<double, 3>{
            tx + sy * h * col_y[0] + sz * h * col_z[0],
            ty + sy * h * col_y[1] + sz * h * col_z[1],
            tz + sy * h * col_y[2] + sz * h * col_z[2],
        };
      };
      VisionTag tag;
      tag.id = tag_id;
      tag.size_m = tag_size;
      tag.half_diagonal_m = 0.5 * std::numbers::sqrt2 * tag_size;
      tag.pos_m = {tx, ty, tz};
      tag.quat_wxyz = {qw, qx, qy, qz};
      tag.normal = col_x;
      tag.points = {
          std::array<double, 3>{tx, ty, tz},
          corner(-1.0, -1.0),
          corner(1.0, -1.0),
          corner(1.0, 1.0),
          corner(-1.0, 1.0),
      };
      new_vision_tags.push_back(tag);
    }

    std::unordered_set<uint32_t> seen_camera_ids;
    new_vision_cameras.reserve(vision_cfg.cameras.size());
    constexpr double kDefaultHfovRad = 1.2248;  // ~2*atan(1280/(2*910.5))
    constexpr double kDefaultVfovRad = 0.7532;  // ~2*atan(720/(2*910.5))
    for (const std::string& cam_name : vision_cfg.cameras) {
      const toml::table* sub = config.GetSubsystemTable(cam_name);
      if (sub == nullptr) {
        throw std::invalid_argument(
            "[simulation.mujoco.vision] cameras names '" + cam_name +
            "', which is not declared under [subsystems]");
      }
      const toml::table* cam_tbl = (*sub)["camera"].as_table();
      const toml::table* mount_tbl = (*sub)["mount"].as_table();
      const auto require_mount = [&](const char* leaf) -> double {
        const std::string cam_where =
            "[subsystems." + cam_name + ".camera] " + leaf;
        const std::string mount_where =
            "[subsystems." + cam_name + ".mount] " + leaf;
        const auto cam_val = ReadOptionalTomlNumber(cam_tbl, leaf, cam_where);
        const auto mount_val =
            ReadOptionalTomlNumber(mount_tbl, leaf, mount_where);
        if (cam_val.has_value()) return *cam_val;
        if (mount_val.has_value()) return *mount_val;
        throw std::invalid_argument(
            "[simulation.mujoco.vision] cameras: [subsystems." + cam_name +
            "] is missing camera." + leaf + " (or mount." + leaf + ")");
      };
      const auto opt_param = [&](const char* leaf) -> std::optional<double> {
        const std::string cam_where =
            "[subsystems." + cam_name + ".camera] " + leaf;
        const std::string mount_where =
            "[subsystems." + cam_name + ".mount] " + leaf;
        const auto cam_val = ReadOptionalTomlNumber(cam_tbl, leaf, cam_where);
        const auto mount_val =
            ReadOptionalTomlNumber(mount_tbl, leaf, mount_where);
        return cam_val.has_value() ? cam_val : mount_val;
      };

      VisionCamera cam;
      cam.name = cam_name;
      cam.camera_id = VisionCameraId(cam_name);
      if (!seen_camera_ids.insert(cam.camera_id).second) {
        throw std::invalid_argument(
            "[simulation.mujoco.vision] cameras: camera_id hash collision on "
            "'" +
            cam_name + "'");
      }
      cam.pos_m = {require_mount("x_m"), require_mount("y_m"),
                   require_mount("z_m")};
      cam.rpy_rad = {require_mount("roll_rad"), require_mount("pitch_rad"),
                     require_mount("yaw_rad")};

      const auto max_range = opt_param("max_range_m");
      if (max_range.has_value() && !(*max_range > 0.0)) {
        throw std::invalid_argument("[subsystems." + cam_name +
                                    "] max_range_m must be positive");
      }
      cam.max_range_m = max_range.value_or(8.0);

      const auto hfov_opt = opt_param("hfov_rad");
      const auto vfov_opt = opt_param("vfov_rad");
      const auto fx_opt = opt_param("fx");
      const auto fy_opt = opt_param("fy");
      const auto width_opt = opt_param("width");
      const auto height_opt = opt_param("height");
      if (hfov_opt.has_value()) {
        if (!(*hfov_opt > 0.0 && *hfov_opt < std::numbers::pi)) {
          throw std::invalid_argument("[subsystems." + cam_name +
                                      "] hfov_rad must be in (0, pi)");
        }
        cam.hfov_rad = *hfov_opt;
      } else if (fx_opt.has_value() && width_opt.has_value() && *fx_opt > 0.0 &&
                 *width_opt > 0.0) {
        cam.hfov_rad = std::clamp(2.0 * std::atan(*width_opt / (2.0 * *fx_opt)),
                                  0.01, std::numbers::pi - 0.01);
      } else {
        cam.hfov_rad = kDefaultHfovRad;
      }
      if (vfov_opt.has_value()) {
        if (!(*vfov_opt > 0.0 && *vfov_opt < std::numbers::pi)) {
          throw std::invalid_argument("[subsystems." + cam_name +
                                      "] vfov_rad must be in (0, pi)");
        }
        cam.vfov_rad = *vfov_opt;
      } else if (fy_opt.has_value() && height_opt.has_value() &&
                 *fy_opt > 0.0 && *height_opt > 0.0) {
        cam.vfov_rad =
            std::clamp(2.0 * std::atan(*height_opt / (2.0 * *fy_opt)), 0.01,
                       std::numbers::pi - 0.01);
      } else {
        cam.vfov_rad = kDefaultVfovRad;
      }
      // Precompute camera-local axes (+X forward, +Y left, +Z up) in robot
      // frame from intrinsic Z-Y'-X'' Euler angles, plus half-FOV trig for
      // division-free frustum culling in PublishVision.
      const double cr = std::cos(cam.rpy_rad[0]);
      const double sr = std::sin(cam.rpy_rad[0]);
      const double cp = std::cos(cam.rpy_rad[1]);
      const double sp = std::sin(cam.rpy_rad[1]);
      const double cy = std::cos(cam.rpy_rad[2]);
      const double sy = std::sin(cam.rpy_rad[2]);
      cam.fwd_robot = {cy * cp, sy * cp, -sp};
      cam.left_robot = {cy * sp * sr - sy * cr, sy * sp * sr + cy * cr,
                        cp * sr};
      cam.up_robot = {cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr};
      cam.sin_half_hfov = std::sin(0.5 * cam.hfov_rad);
      cam.cos_half_hfov = std::cos(0.5 * cam.hfov_rad);
      cam.sin_half_vfov = std::sin(0.5 * cam.vfov_rad);
      cam.cos_half_vfov = std::cos(0.5 * cam.vfov_rad);
      new_vision_cameras.push_back(std::move(cam));
    }
    new_vision_enabled = true;
  }

  // Export static scene JSON once at Configure when --sim-scene-out is set,
  // strictly capped at kMaxSimSceneBytes (256 KiB) and written atomically
  // (REQ-DEV-56).
  if (!sim_scene_out_.empty()) {
    const StaticScene scene = new_plant->ExtractStaticScene();
    double field_length_m = 16.0;
    double field_width_m = 8.0;
    if (config.field.has_value()) {
      field_length_m = config.field->length_m;
      field_width_m = config.field->width_m;
    } else if (layout_has_dims) {
      field_length_m = layout_length_m;
      field_width_m = layout_width_m;
    } else if (scene.has_field_dimensions) {
      field_length_m = scene.field_length_m;
      field_width_m = scene.field_width_m;
    }

    nlohmann::json robot_json = nullptr;
    if (scene.robot.has_value()) {
      const SceneRobot& r = *scene.robot;
      nlohmann::json modules_json = nlohmann::json::array();
      for (const SceneModule& mod : r.modules) {
        modules_json.push_back(
            nlohmann::json{{"name", mod.name}, {"pos_m", mod.pos_m}});
      }
      robot_json = nlohmann::json{
          {"frame_m", r.frame_m},
          {"bumper_m", r.bumper_m},
          {"bumper_z_m", r.bumper_z_m},
          {"wheel_radius_m", r.wheel_radius_m},
          {"wheel_width_m", r.wheel_width_m},
          {"modules", std::move(modules_json)},
      };
    }

    nlohmann::json cameras_json = nlohmann::json::array();
    for (std::size_t i = 0;
         i < new_vision_cameras.size() && i < kMaxSceneCameras; ++i) {
      const VisionCamera& cam = new_vision_cameras[i];
      cameras_json.push_back(nlohmann::json{
          {"name", cam.name},
          {"camera_id", cam.camera_id},
          {"pos_m", cam.pos_m},
          {"rpy_rad", cam.rpy_rad},
          {"hfov_rad", cam.hfov_rad},
          {"vfov_rad", cam.vfov_rad},
          {"max_range_m", cam.max_range_m},
      });
    }

    nlohmann::json tags_json = nlohmann::json::array();
    for (std::size_t i = 0; i < new_vision_tags.size() && i < kMaxSceneTags;
         ++i) {
      const VisionTag& tag = new_vision_tags[i];
      tags_json.push_back(nlohmann::json{
          {"id", tag.id},
          {"pos_m", tag.pos_m},
          {"quat_wxyz", tag.quat_wxyz},
          {"size_m", tag.size_m},
      });
    }

    const auto build_scene_json = [&](std::size_t geom_count) {
      nlohmann::json geoms_json = nlohmann::json::array();
      for (std::size_t i = 0; i < geom_count; ++i) {
        geoms_json.push_back(SceneGeomToJson(scene.field_geoms[i]));
      }
      return nlohmann::json{
          {"version", 1},
          {"field",
           {
               {"length_m", field_length_m},
               {"width_m", field_width_m},
               {"geoms", std::move(geoms_json)},
           }},
          {"robot", robot_json},
          {"cameras", cameras_json},
          {"tags", tags_json},
      }
          .dump();
    };

    std::string serialized = build_scene_json(scene.field_geoms.size());
    if (serialized.size() > kMaxSimSceneBytes) {
      // Trim trailing field geoms via binary search so the exported scene
      // stays strictly within the 256 KiB cap.
      std::size_t lo = 0;
      std::size_t hi = scene.field_geoms.size();
      std::string best = build_scene_json(0);
      if (best.size() > kMaxSimSceneBytes) {
        throw std::runtime_error(
            "mujoco_gateway: sim_scene.json exceeds 256 KiB cap even without "
            "field geoms (" +
            std::to_string(best.size()) + " bytes)");
      }
      while (lo < hi) {
        const std::size_t mid = lo + (hi - lo + 1) / 2;
        std::string candidate = build_scene_json(mid);
        if (candidate.size() <= kMaxSimSceneBytes) {
          lo = mid;
          best = std::move(candidate);
        } else {
          hi = mid - 1;
        }
      }
      serialized = std::move(best);
    }
    WriteAtomicTextFile(sim_scene_out_, serialized);
  }

  const uint32_t new_pieces_every = PiecesEveryTicks(config.hardware.period_us);
  const uint32_t new_vision_every =
      options_.vision_every_ticks > 0
          ? options_.vision_every_ticks
          : VisionEveryTicks(config.hardware.period_us);
  std::optional<ipc::Publisher<::sim::MatchState>> new_publisher;
  std::optional<ipc::Publisher<::sim::GamePieces>> new_pieces_publisher;
  std::optional<ipc::Publisher<::sim::WheelContacts>> new_wheels_publisher;
  std::optional<ipc::Publisher<::sim::VisionVisibility>> new_vision_publisher;
  if (!options_.tests_only_skip_writes) {
    new_publisher.emplace(::sim::topics::kMatchState);
    new_pieces_publisher.emplace(
        ::sim::topics::kPieces,
        RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                    .read_mode = ReadMode::SEQUENCE},
        hardware::sim::kPiecesSlots);
    if (new_plant->wheel_count() > 0) {
      new_wheels_publisher.emplace(::sim::topics::kWheels);
    }
    if (new_vision_enabled) {
      new_vision_publisher.emplace(::sim::topics::kVision);
    }
  }

  // Commit: nothing below throws.
  backend.SetPlant(new_plant.get());
  backend.SetWorldInputs(std::move(inputs));
  rules_ = std::move(new_rules);
  game_ = std::move(new_game);
  shooters_ = new_shooters;
  plant_ = std::move(new_plant);
  piece_bodies_ = std::move(new_piece_bodies);
  pieces_ = new_pieces;
  pieces_every_ = new_pieces_every;
  vision_every_ = new_vision_every;
  vision_rays_cast_ = 0;
  publisher_ = std::move(new_publisher);
  pieces_publisher_ = std::move(new_pieces_publisher);
  wheels_publisher_ = std::move(new_wheels_publisher);
  vision_enabled_ = new_vision_enabled;
  vision_cameras_ = std::move(new_vision_cameras);
  vision_tags_ = std::move(new_vision_tags);
  vision_publisher_ = std::move(new_vision_publisher);
  // The gateway's Reconfigure binds the plant next; a refusal there exits 1
  // naming the key and the motor or input.
  backend_ = &backend;
}

}  // namespace talos::simulation::mujoco
