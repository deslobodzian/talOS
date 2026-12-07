#include "talOS/simulation/mujoco/gateway_extension.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

#include "sim/sim_descriptor.h"
#include "sim/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/plant_clock.h"

namespace talos::simulation::mujoco {

namespace {

using hardware::sim::PlantMotor;

// The game message a packet carries is the game's, whole.
static_assert(std::tuple_size_v<decltype(FmsReport::game_specific_message)> ==
              driver_station::kMaxGameMessageLength);

std::string OwnsChassis(std::string_view key) {
  return std::string(key) +
         ": the robot model's root body has a freejoint, so the model owns "
         "the chassis and its wheels; remove it from a MuJoCo gateway config";
}

constexpr int64_t kReportPeriodNs = 1'000'000'000;
constexpr double kVisionBackingClearanceM = 0.02;
constexpr std::size_t kMaxFieldLayoutBytes = std::size_t{4} * 1024 * 1024;
constexpr std::size_t kMaxSceneTags = 256;
constexpr std::size_t kMaxSceneCameras = 16;

// sim.GamePieces's three coordinate arrays and its in-play flags hold
// kMaxGamePieces entries after its 16 B header.
static_assert(sizeof(::sim::GamePieces) == 16 + kMaxGamePieces * 13);
static_assert(sizeof(::sim::WheelContacts) == 144);
static_assert(sizeof(::sim::VisionVisibility) == 112);

// A body's name for a refusal: its own, else its id.
std::string BodyName(const mjModel& model, int body) {
  const char* name = mj_id2name(&model, mjOBJ_BODY, body);
  return name != nullptr && name[0] != '\0' ? std::string(name)
                                            : "body " + std::to_string(body);
}

struct ScopedHook {
  explicit ScopedHook(bool& active) : active_(active) { active_ = true; }
  ~ScopedHook() { active_ = false; }
  ScopedHook(const ScopedHook&) = delete;
  ScopedHook& operator=(const ScopedHook&) = delete;
  bool& active_;
};

void ValidatePerturbations(const hardware::sim::PlantPerturbations& p) {
  if (!std::isfinite(p.friction_scale) || !(p.friction_scale > 0.0)) {
    throw std::invalid_argument(
        "mujoco_gateway: friction_scale must be finite and positive");
  }
  if (!std::isfinite(p.mass_scale) || !(p.mass_scale > 0.0)) {
    throw std::invalid_argument(
        "mujoco_gateway: mass_scale must be finite and positive");
  }
  if (!std::isfinite(p.cg_offset_x_m) || !std::isfinite(p.cg_offset_y_m) ||
      !std::isfinite(p.cg_offset_z_m)) {
    throw std::invalid_argument(
        "mujoco_gateway: cg_offset_m coordinates must be finite");
  }
  if (!std::isfinite(p.wheel_radius_scale) || !(p.wheel_radius_scale > 0.0)) {
    throw std::invalid_argument(
        "mujoco_gateway: wheel_radius_scale must be finite and positive");
  }
  if (!std::isfinite(p.battery_voltage_offset_v)) {
    throw std::invalid_argument(
        "mujoco_gateway: battery_voltage_offset_v must be finite");
  }
  if (!std::isfinite(p.battery_resistance_scale) ||
      !(p.battery_resistance_scale > 0.0)) {
    throw std::invalid_argument(
        "mujoco_gateway: battery_resistance_scale must be finite and positive");
  }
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
  ValidatePerturbations(perturbations);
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
  ScopedHook guard(in_hook_);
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
    if (config.simulation.chassis) {
      throw std::invalid_argument(OwnsChassis("[simulation.chassis]"));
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

void MujocoGatewayExtension::ReportClock(std::string_view why) {
  if (options_.log == nullptr || backend_ == nullptr) return;
  std::array<char, 96> clock{};
  FormatPlantClock(clock, backend_->plant_time());
  char line[256];
  const char* ptr = why.empty() ? "" : why.data();
  const int len = static_cast<int>(std::min(why.size(), sizeof(line)));
  std::snprintf(line, sizeof(line), "mujoco_gateway: %.*s: %s\n", len, ptr,
                clock.data());
  *options_.log << line << std::flush;
}

event::Manifest MujocoGatewayExtension::Topics() const {
  return {
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kMatchState,
          .message_bytes = sizeof(::sim::MatchState),
          .alignment = alignof(::sim::MatchState),
          .schema = schema::Of<::sim::MatchState>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kPieces,
          .message_bytes = sizeof(::sim::GamePieces),
          .alignment = alignof(::sim::GamePieces),
          .schema = schema::Of<::sim::GamePieces>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kWheels,
          .message_bytes = sizeof(::sim::WheelContacts),
          .alignment = alignof(::sim::WheelContacts),
          .schema = schema::Of<::sim::WheelContacts>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kVision,
          .message_bytes = sizeof(::sim::VisionVisibility),
          .alignment = alignof(::sim::VisionVisibility),
          .schema = schema::Of<::sim::VisionVisibility>(),
      },
  };
}

uint32_t MujocoGatewayExtension::TopicSlots(std::size_t index) const {
  return index == 1 ? static_cast<uint32_t>(hardware::sim::kPiecesSlots) : 0;
}

void MujocoGatewayExtension::Counts(std::span<TopicCount> out) const {
  if (!out.empty()) out[0] = match_count_;
  if (out.size() > 1) out[1] = pieces_count_;
  if (out.size() > 2) out[2] = wheels_count_;
  if (out.size() > 3) out[3] = vision_count_;
}

void MujocoGatewayExtension::BeforeTick(const TickInput& tick) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::BeforeTick called reentrantly");
  }
  ScopedHook guard(in_hook_);
  if (plant_ != nullptr) plant_->SetMatchInput(MatchInputOf(tick));
}

void MujocoGatewayExtension::Stamp(FmsStamp& fms) {
  if (game_ == nullptr) return;
  const FmsReport report = game_->Fms();
  fms.match_time_s =
      std::isfinite(report.match_time_s) ? report.match_time_s : 0.0F;
  static_assert(sizeof(report.game_specific_message) ==
                sizeof(fms.game_specific_message));
  fms.game_specific_message = report.game_specific_message;
}

MatchInput MatchInputOf(const TickInput& tick) {
  MatchInput input;
  if (tick.driver_station != nullptr) {
    namespace ds = driver_station;
    const uint32_t flags = tick.driver_station->fms.flags;
    // The gateway's own enable, and the mode a Driver Station shows (its
    // bits only while one is attached).
    input.enabled = ds::GatewayEnabled(flags);
    const uint32_t shown = ds::ShownFlags(flags);
    if ((shown & ds::kTest) != 0) {
      input.mode = MatchInput::Mode::kTest;
    } else if ((shown & ds::kAutonomous) != 0) {
      input.mode = MatchInput::Mode::kAutonomous;
    } else if ((shown & ds::kTeleop) != 0) {
      input.mode = MatchInput::Mode::kTeleop;
    }
    input.red_alliance =
        tick.driver_station->fms.alliance == ds::Alliance::kRed;
  }
  input.scheduled = tick.schedule_us.has_value();
  input.schedule_us = tick.schedule_us.value_or(0);
  return input;
}

void MujocoGatewayExtension::AfterTick(uint64_t now_us) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::AfterTick called reentrantly");
  }
  if (plant_ == nullptr || backend_ == nullptr) return;
  ScopedHook guard(in_hook_);
  if (!table_printed_) {  // the first tick, after the gateway bound the plant
    if (options_.log != nullptr) {
      *options_.log << plant_->binding_table() << std::flush;
    }
    table_printed_ = true;
  }
  if (const std::string_view failure = plant_->failure(); !failure.empty()) {
    ReportClock("the world failed");
    throw std::runtime_error("mujoco_gateway: " + std::string(failure));
  }
  PublishMatch(now_us);
  if (shooters_ != nullptr && options_.log != nullptr) {
    shooters_->ReportHolds(*plant_->model(), *options_.log);
  }
  if (ticks_ % pieces_every_ == 0) {
    PublishPieces(now_us);
    if (plant_->wheel_count() > 0) PublishWheels(now_us);
  }
  if (vision_enabled_) PublishVision(now_us);
  ++ticks_;
  const auto& time = backend_->plant_time();
  if (time.dropped_us > reported_dropped_us_) {
    const int64_t now_ns =
        options_.wall_clock_ns ? options_.wall_clock_ns() : int64_t{0};
    if (!dilation_logged_ ||
        (now_ns >= dilation_logged_ns_ &&
         now_ns - dilation_logged_ns_ >= kReportPeriodNs)) {
      ReportClock("time dilation, the host ran slower than real time");
      reported_dropped_us_ = time.dropped_us;
      dilation_logged_ns_ = now_ns;
      dilation_logged_ = true;
    }
  }
  const uint64_t excursions = plant_->overspeed_excursions();
  if (excursions > reported_excursions_) {
    const int64_t now_ns =
        options_.wall_clock_ns ? options_.wall_clock_ns() : int64_t{0};
    if (!overspeed_logged_ ||
        (now_ns >= overspeed_logged_ns_ &&
         now_ns - overspeed_logged_ns_ >= kReportPeriodNs)) {
      if (options_.log != nullptr) {
        *options_.log << "mujoco_gateway: " << excursions
                      << " overspeed excursions so far (a bound rotor above "
                      << hardware::Gateway::kMaxRotorRps
                      << " rps; check the model's inertia and gear)\n"
                      << std::flush;
      }
      reported_excursions_ = excursions;
      overspeed_logged_ns_ = now_ns;
      overspeed_logged_ = true;
    }
  }
}

void MujocoGatewayExtension::PublishMatch(uint64_t now_us) {
  match_ = ::sim::MatchState{};
  if (game_ != nullptr) game_->Report(match_);
  // The tick's node-clock time, the clock /sim/state is stamped on.
  const uint64_t sample_time_ns = now_us * 1000;
  match_.mutate_sample_time_ns(sample_time_ns);
  const uint64_t shots = shooters_ != nullptr ? shooters_->shots() : 0;
  match_.mutate_shots_count(static_cast<uint32_t>(
      std::min<uint64_t>(shots, std::numeric_limits<uint32_t>::max())));
  if (!publisher_) return;
  const auto status = publisher_->write(match_);
  if (status == WriteResult::SUCCESS) {
    ++match_count_.samples;
    match_count_.sequence = status.sequence;
    match_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++match_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishPieces(uint64_t now_us) {
  const mjData& data = *plant_->data();
  const uint64_t sample_time_ns = now_us * 1000;
  pieces_.mutate_sample_time_ns(sample_time_ns);
  auto& x = *pieces_.mutable_x_m();
  auto& y = *pieces_.mutable_y_m();
  auto& z = *pieces_.mutable_z_m();
  auto& in_play = *pieces_.mutable_in_play();
  for (std::size_t i = 0; i < piece_bodies_.size(); ++i) {
    const int body = piece_bodies_[i];
    const mjtNum* at = data.xpos + static_cast<std::ptrdiff_t>(body) * 3;
    const auto index = static_cast<flatbuffers::uoffset_t>(i);
    x.Mutate(index, static_cast<float>(at[0]));
    y.Mutate(index, static_cast<float>(at[1]));
    z.Mutate(index, static_cast<float>(at[2]));
    in_play.Mutate(index, game_ == nullptr || game_->InPlay(body));
  }
  if (!pieces_publisher_) return;
  const auto status = pieces_publisher_->write(pieces_);
  if (status == WriteResult::SUCCESS) {
    ++pieces_count_.samples;
    pieces_count_.sequence = status.sequence;
    pieces_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++pieces_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishWheels(uint64_t now_us) {
  std::array<WheelContactSample, kMaxWheelModules> samples{};
  const std::size_t count = plant_->QueryWheelContacts(samples);
  const uint64_t sample_time_ns = now_us * 1000;
  wheels_ = ::sim::WheelContacts{};
  wheels_.mutate_sample_time_ns(sample_time_ns);
  wheels_.mutate_wheel_count(static_cast<uint32_t>(count));
  auto& steer = *wheels_.mutable_steer_rad();
  auto& speed = *wheels_.mutable_wheel_speed_rps();
  auto& normal = *wheels_.mutable_normal_force_n();
  auto& slip = *wheels_.mutable_slip_mps();
  for (std::size_t i = 0; i < count; ++i) {
    const auto idx = static_cast<flatbuffers::uoffset_t>(i);
    steer.Mutate(idx, samples[i].steer_rad);
    speed.Mutate(idx, samples[i].wheel_speed_rps);
    normal.Mutate(idx, samples[i].normal_force_n);
    slip.Mutate(idx, samples[i].slip_mps);
  }
  if (!wheels_publisher_) return;
  const auto status = wheels_publisher_->write(wheels_);
  if (status == WriteResult::SUCCESS) {
    ++wheels_count_.samples;
    wheels_count_.sequence = status.sequence;
    wheels_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++wheels_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishVision(uint64_t now_us) {
  const mjData& data = *plant_->data();
  const int root = plant_->robot_root_body();
  const mjtNum* root_pos = data.xpos + static_cast<std::ptrdiff_t>(3) * root;
  const mjtNum* root_mat = data.xmat + static_cast<std::ptrdiff_t>(9) * root;

  const uint64_t sample_time_ns = now_us * 1000;
  vision_ = ::sim::VisionVisibility{};
  vision_.mutate_sample_time_ns(sample_time_ns);
  const std::size_t cam_count =
      std::min(vision_cameras_.size(), kMaxVisionCameras);
  vision_.mutate_camera_count(static_cast<uint32_t>(cam_count));
  vision_.mutate_tag_count(static_cast<uint32_t>(vision_tags_.size()));
  auto& ids = *vision_.mutable_camera_id();
  auto& masks = *vision_.mutable_visible_tag_mask();
  for (std::size_t c = 0; c < cam_count; ++c) {
    const VisionCamera& cam = vision_cameras_[c];
    const std::array<double, 3> cam_field = {
        root_pos[0] + root_mat[0] * cam.pos_m[0] + root_mat[1] * cam.pos_m[1] +
            root_mat[2] * cam.pos_m[2],
        root_pos[1] + root_mat[3] * cam.pos_m[0] + root_mat[4] * cam.pos_m[1] +
            root_mat[5] * cam.pos_m[2],
        root_pos[2] + root_mat[6] * cam.pos_m[0] + root_mat[7] * cam.pos_m[1] +
            root_mat[8] * cam.pos_m[2],
    };
    uint64_t mask = 0;
    for (const VisionTag& tag : vision_tags_) {
      if (tag.id < 1 || tag.id > 64) continue;
      const double facing = tag.normal[0] * (cam_field[0] - tag.pos_m[0]) +
                            tag.normal[1] * (cam_field[1] - tag.pos_m[1]) +
                            tag.normal[2] * (cam_field[2] - tag.pos_m[2]);
      if (!(facing > 1e-6)) continue;
      bool clear = true;
      for (const auto& pt : tag.points) {
        if (!plant_->IsRayClear(cam_field.data(), pt.data(),
                                kVisionBackingClearanceM, root)) {
          clear = false;
          break;
        }
      }
      if (clear) {
        mask |= (uint64_t{1} << static_cast<unsigned>(tag.id - 1));
      }
    }
    const auto idx = static_cast<flatbuffers::uoffset_t>(c);
    ids.Mutate(idx, cam.camera_id);
    masks.Mutate(idx, mask);
  }
  if (!vision_publisher_) return;
  const auto status = vision_publisher_->write(vision_);
  if (status == WriteResult::SUCCESS) {
    ++vision_count_.samples;
    vision_count_.sequence = status.sequence;
    vision_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++vision_count_.dropped;
  }
}

void MujocoGatewayExtension::Finish() {
  if (plant_ == nullptr || backend_ == nullptr || options_.summary == nullptr) {
    return;
  }
  std::array<char, 96> clock{};
  FormatPlantClock(clock, backend_->plant_time());
  const char* period = ::sim::EnumNameMatchPeriod(match_.period());
  char line[256];
  std::snprintf(line, sizeof(line),
                "mujoco_gateway: %s overspeed_excursions=%llu period=%s "
                "blue_points=%u red_points=%u shots=%u\n",
                clock.data(),
                static_cast<unsigned long long>(plant_->overspeed_excursions()),
                period != nullptr ? period : "Unknown",
                match_.blue_points_count(), match_.red_points_count(),
                match_.shots_count());
  *options_.summary << line << std::flush;
}

}  // namespace talos::simulation::mujoco
