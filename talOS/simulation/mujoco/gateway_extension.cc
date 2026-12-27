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
#include "talOS/configuration/config_toml.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/simulation/mujoco/plant_internal.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/mujoco/tag_layout_origin.h"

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
  ManipulatorRules* new_manipulators = nullptr;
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
  // Read even without a start pose: it refuses a model in another frame.
  const std::optional<FieldFloor> floor = new_plant->field_floor();
  if (floor && config.simulation.start_pose) {
    const auto check_extent = [](const char* key, double value,
                                 double extent_m) {
      const double half_extent_m = 0.5 * extent_m;
      if (!(std::abs(value) <= half_extent_m)) {
        std::ostringstream message;
        message << "[simulation.start_pose] " << key << " = " << value
                << " is off the field, whose floor spans " << key << " "
                << -half_extent_m << " to " << half_extent_m;
        throw std::invalid_argument(message.str());
      }
    };
    check_extent("x_m", config.simulation.start_pose->x_m, floor->length_m);
    check_extent("y_m", config.simulation.start_pose->y_m, floor->width_m);
  }

  if (new_plant->chassis()) {
    const toml::node_view<const toml::node> simulation =
        talos::config::TomlData(config)["simulation"];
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

  // Resolve any configured simulated robot bodies before collecting free-body
  // game pieces so a free-joint opponent robot is tracked as a robot target
  // rather than mistaken for a game piece.
  std::unordered_set<int> configured_robot_bodies;
  std::vector<SyntheticTarget> new_detection_targets;
  if (model.vision.has_value()) {
    CollectConfiguredDetectionTargets(*model.vision, *new_plant,
                                      configured_robot_bodies,
                                      new_detection_targets);
  }

  // The game pieces: every free body but the robot's root (and configured
  // simulated robot bodies), in body order, at most kMaxGamePieces. Supports
  // heterogeneous piece shapes and bounding radii (e.g. Coral + Algae).
  std::vector<int> new_piece_bodies;
  for (int body = 1; body < compiled.nbody; ++body) {
    if (body == new_plant->robot_root_body() ||
        configured_robot_bodies.contains(body) ||
        configured_robot_bodies.contains(compiled.body_rootid[body]) ||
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
  constexpr uint32_t kDefaultPieceRgbaMask = 0xF2C94CFFU;
  const auto pack_rgba = [](const float* rgba) -> uint32_t {
    const auto to_byte = [](float c) -> uint32_t {
      if (!std::isfinite(c)) return 255U;
      const double clamped = std::clamp(static_cast<double>(c), 0.0, 1.0);
      return static_cast<uint32_t>(std::lround(clamped * 255.0));
    };
    return (to_byte(rgba[0]) << 24U) | (to_byte(rgba[1]) << 16U) |
           (to_byte(rgba[2]) << 8U) | to_byte(rgba[3]);
  };
  struct PieceGeomInfo {
    float rbound_m{0.0F};
    ::sim::PieceShape shape{::sim::PieceShape::Sphere};
    float shape_radius_m{0.0F};
    float half_length_m{0.0F};
    uint32_t rgba_mask{kDefaultPieceRgbaMask};
  };
  constexpr int kMinTubeWallStaveCount = 6;
  const auto piece_info_of = [&compiled,
                              &pack_rgba](int body) -> PieceGeomInfo {
    PieceGeomInfo info;
    if (compiled.body_geomnum[body] <= 0) return info;
    const int first = compiled.body_geomadr[body];
    const int count = compiled.body_geomnum[body];
    float max_r = 0.0F;
    int primary_geom = -1;
    int visual_cylinder_geom = -1;
    int colliding_geom_count = 0;
    for (int g = first; g >= 0 && g < first + count && g < compiled.ngeom;
         ++g) {
      if (primary_geom < 0) primary_geom = g;
      const float r = static_cast<float>(compiled.geom_rbound[g]);
      if (!std::isfinite(r) || r < 0.0F) {
        info.rbound_m = r;
        return info;
      }
      if (r > max_r) max_r = r;
      const int contype = compiled.geom_contype[g];
      const int conaffinity = compiled.geom_conaffinity[g];
      if (contype == 0 && conaffinity == 0 &&
          compiled.geom_type[g] == mjGEOM_CYLINDER &&
          visual_cylinder_geom < 0) {
        visual_cylinder_geom = g;
      }
      if (contype != 0) {
        ++colliding_geom_count;
      }
    }
    info.rbound_m = max_r;
    // Detect hollow-walled tubular piece bodies (visual cylinder + wall staves)
    // automatically so Studio renders an open-ended hollow pipe mesh.
    const bool is_hollow_tube = visual_cylinder_geom >= 0 &&
                                colliding_geom_count >= kMinTubeWallStaveCount;
    const int descriptor_geom =
        is_hollow_tube ? visual_cylinder_geom : primary_geom;
    if (descriptor_geom >= 0) {
      const int geom_type = compiled.geom_type[descriptor_geom];
      const mjtNum* gsize =
          compiled.geom_size + static_cast<std::ptrdiff_t>(descriptor_geom) * 3;
      if (is_hollow_tube || geom_type == mjGEOM_CYLINDER) {
        info.shape = is_hollow_tube ? ::sim::PieceShape::Tube
                                    : ::sim::PieceShape::Cylinder;
        info.shape_radius_m = (std::isfinite(gsize[0]) && gsize[0] > 0.0)
                                  ? static_cast<float>(gsize[0])
                                  : max_r;
        info.half_length_m = (std::isfinite(gsize[1]) && gsize[1] > 0.0)
                                 ? static_cast<float>(gsize[1])
                                 : 0.0F;
      } else {
        info.shape = ::sim::PieceShape::Sphere;
        info.shape_radius_m = (geom_type == mjGEOM_SPHERE &&
                               std::isfinite(gsize[0]) && gsize[0] > 0.0)
                                  ? static_cast<float>(gsize[0])
                                  : max_r;
        info.half_length_m = 0.0F;
      }
      const int matid = compiled.geom_matid[descriptor_geom];
      const float* raw_rgba =
          (matid >= 0 && matid < compiled.nmat)
              ? (compiled.mat_rgba + static_cast<std::ptrdiff_t>(matid) * 4)
              : (compiled.geom_rgba +
                 static_cast<std::ptrdiff_t>(descriptor_geom) * 4);
      info.rgba_mask = pack_rgba(raw_rgba);
    }
    return info;
  };
  struct PieceClassKey {
    ::sim::PieceShape shape{::sim::PieceShape::Sphere};
    int radius_mm{0};
    int half_length_mm{0};
    uint32_t rgba_mask{0};
    ::sim::PieceClass descriptor{};
  };
  std::vector<PieceClassKey> seen_classes;
  std::vector<PieceMetadata> new_piece_metadata;
  new_piece_metadata.reserve(new_piece_bodies.size());
  for (const int body : new_piece_bodies) {
    const PieceGeomInfo info = piece_info_of(body);
    if (!std::isfinite(info.rbound_m) || info.rbound_m < 0.0F ||
        !std::isfinite(info.shape_radius_m) || info.shape_radius_m < 0.0F ||
        !std::isfinite(info.half_length_m) || info.half_length_m < 0.0F) {
      throw std::invalid_argument(
          "[simulation.mujoco] field_model = '" + field_xml + "': game piece " +
          BodyName(compiled, body) + " has a non-finite or negative radius");
    }
    const int radius_mm =
        static_cast<int>(std::lround(info.shape_radius_m * 1000.0F));
    const int half_length_mm =
        static_cast<int>(std::lround(info.half_length_m * 1000.0F));
    uint8_t class_id = 0;
    bool found = false;
    for (std::size_t c = 0; c < seen_classes.size(); ++c) {
      if (seen_classes[c].shape == info.shape &&
          seen_classes[c].radius_mm == radius_mm &&
          seen_classes[c].half_length_mm == half_length_mm &&
          seen_classes[c].rgba_mask == info.rgba_mask) {
        class_id = static_cast<uint8_t>(c);
        found = true;
        break;
      }
    }
    if (!found) {
      if (seen_classes.size() < kMaxPieceClasses) {
        class_id = static_cast<uint8_t>(seen_classes.size());
        seen_classes.push_back(PieceClassKey{
            .shape = info.shape,
            .radius_mm = radius_mm,
            .half_length_mm = half_length_mm,
            .rgba_mask = info.rgba_mask,
            .descriptor = ::sim::PieceClass{info.shape, info.shape_radius_m,
                                            info.half_length_m, info.rgba_mask},
        });
      } else {
        class_id = static_cast<uint8_t>(kMaxPieceClasses - 1);
      }
    }
    new_piece_metadata.push_back(PieceMetadata{
        .body_id = body,
        .radius_m = info.rbound_m,
        .class_id = class_id,
        .shape = info.shape,
        .shape_radius_m = info.shape_radius_m,
        .half_length_m = info.half_length_m,
        .rgba_mask = info.rgba_mask,
    });
  }
  const float representative_radius =
      new_piece_metadata.empty() ? 0.0F : new_piece_metadata.front().radius_m;
  ::sim::GamePieces new_pieces{};
  new_pieces.mutate_pieces_count(
      static_cast<uint32_t>(new_piece_bodies.size()));
  new_pieces.mutate_radius_m(representative_radius);
  new_pieces.mutate_classes_count(static_cast<uint8_t>(seen_classes.size()));
  auto& classes_arr = *new_pieces.mutable_classes();
  for (std::size_t c = 0; c < seen_classes.size(); ++c) {
    classes_arr.Mutate(static_cast<flatbuffers::uoffset_t>(c),
                       seen_classes[c].descriptor);
  }
  auto& class_ids = *new_pieces.mutable_class_id();
  auto& qw_init = *new_pieces.mutable_qw_frac();
  constexpr int16_t kQuatIdentityW = 32767;
  for (std::size_t i = 0; i < new_piece_metadata.size(); ++i) {
    const auto idx = static_cast<flatbuffers::uoffset_t>(i);
    class_ids.Mutate(idx, new_piece_metadata[i].class_id);
    qw_init.Mutate(idx, kQuatIdentityW);
  }
  constexpr double kFallbackPieceRadiusM = 0.075;
  for (const PieceMetadata& pm : new_piece_metadata) {
    const double target_radius_m = pm.radius_m > 0.0F
                                       ? static_cast<double>(pm.radius_m)
                                       : kFallbackPieceRadiusM;
    new_detection_targets.push_back(SyntheticTarget{
        .kind = SyntheticTarget::Kind::kPiece,
        .body_id = pm.body_id,
        .target_ignore_body_id = pm.body_id,
        .object_class = world::ObjectClass::GamePiece,
        // From 1: a detection's 0 is "type unknown", which the world tracker
        // lets join a track of any type.
        .class_id = pm.class_id + 1U,
        .radius_m = target_radius_m,
    });
  }

  std::vector<hardware::sim::PhysicsSimBackend::WorldInput> inputs;
  for (const hardware::DigitalInputConfig& input :
       config.hardware.digital_inputs) {
    if (input.sim_sensor.sensor.empty()) continue;
    inputs.push_back({.input = input.name.str(),
                      .sensor = input.sim_sensor.sensor,
                      .closed_reads = input.sim_sensor.closed_reads});
  }
  std::vector<hardware::sim::PhysicsSimBackend::WorldRange> ranges;
  for (const hardware::SensorConfig& sensor : config.hardware.sensors) {
    if (sensor.sim_sensor.sensor.empty()) continue;
    ranges.push_back(
        {.range = sensor.name.str(), .sensor = sensor.sim_sensor.sensor});
  }
  // World rules, before the plant's first step: manipulators first (so a piece
  // handed off to a shooter inlet is launched in the same step), then the
  // robot's scripted shooters, then the field's game (so a launched piece is
  // judged at its exit in that step, and preloads placed in GameRules::Attach
  // are claimed by ManipulatorRules::BeforeStep before step 1 integrates). A
  // bad contract throws std::invalid_argument naming the element.
  std::unique_ptr<WorldRules> manipulators = MakeManipulatorRules(
      *new_plant->model(), new_plant->robot_root_body(), model.manipulators);
  if (manipulators != nullptr) {
    auto* typed = dynamic_cast<ManipulatorRules*>(manipulators.get());
    new_plant->AddRules(*manipulators);
    new_rules.push_back(std::move(manipulators));
    new_manipulators = typed;
  }
  std::unique_ptr<WorldRules> shooters =
      MakeScriptedShooters(*new_plant->model(), motors);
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
  bool new_detections_enabled = false;
  SyntheticDetectionConfig new_detection_cfg{.seed = model.seed};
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
    if (vision_cfg.detection_hz.has_value() &&
        (!std::isfinite(*vision_cfg.detection_hz) ||
         !(*vision_cfg.detection_hz > 0.0))) {
      throw std::invalid_argument(std::string(kVisionLabel) +
                                  " detection_hz must be finite and positive");
    }
    if (!std::isfinite(vision_cfg.pixel_noise_std_px) ||
        vision_cfg.pixel_noise_std_px < 0.0) {
      throw std::invalid_argument(
          std::string(kVisionLabel) +
          " pixel_noise_std_px must be finite and non-negative");
    }
    if (!std::isfinite(vision_cfg.depth_noise_std_m) ||
        vision_cfg.depth_noise_std_m < 0.0) {
      throw std::invalid_argument(
          std::string(kVisionLabel) +
          " depth_noise_std_m must be finite and non-negative");
    }
    if (!std::isfinite(vision_cfg.dropout_prob) ||
        vision_cfg.dropout_prob < 0.0 || vision_cfg.dropout_prob >= 1.0) {
      throw std::invalid_argument(std::string(kVisionLabel) +
                                  " dropout_prob must be finite in [0, 1)");
    }
    new_detections_enabled = vision_cfg.publish_detections;
    new_detection_cfg.simulate_monocular_depth =
        vision_cfg.simulate_monocular_depth;
    new_detection_cfg.pixel_noise_std_px = vision_cfg.pixel_noise_std_px;
    new_detection_cfg.depth_noise_std_m = vision_cfg.depth_noise_std_m;
    new_detection_cfg.dropout_prob = vision_cfg.dropout_prob;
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
    const bool blue_wall_origin =
        UsesBlueWallOrigin(root, *tags_arr, layout_length_m, layout_width_m,
                           "[simulation.mujoco.vision] field_layout '" +
                               vision_cfg.field_layout + "'");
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
      constexpr int64_t kMaxVisionTagId = 64;
      const int64_t raw_id = id_node.get<int64_t>();
      if (raw_id < 1 || raw_id > kMaxVisionTagId) {
        throw std::invalid_argument(
            where +
            ": 'ID' must be in [1, 64] to fit sim.VisionVisibility's 64-bit "
            "tag mask");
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
      double tx = RequireJsonFiniteNumber(tr, "x", where + ".translation");
      double ty = RequireJsonFiniteNumber(tr, "y", where + ".translation");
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
      if (blue_wall_origin) {
        // Half a turn about the field's centre: that frame's +X points at the
        // Blue wall, this one's away from it.
        tx = 0.5 * layout_length_m - tx;
        ty = 0.5 * layout_width_m - ty;
        const std::array<double, 4> q_wall = {qw, qx, qy, qz};
        qw = -q_wall[3];
        qx = -q_wall[2];
        qy = q_wall[1];
        qz = q_wall[0];
      }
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
    for (const std::string& cam_name : vision_cfg.cameras) {
      VisionCamera cam = ParseVisionCameraConfig(config, cam_name);
      if (!seen_camera_ids.insert(cam.camera_id).second) {
        throw std::invalid_argument(
            "[simulation.mujoco.vision] cameras: camera_id hash collision on "
            "'" +
            cam_name + "'");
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

  const uint32_t new_pieces_every =
      options_.pieces_every_ticks > 0
          ? options_.pieces_every_ticks
          : (model.pieces_every_ticks > 0
                 ? model.pieces_every_ticks
                 : PiecesEveryTicks(config.hardware.period_us));
  const uint32_t new_vision_every =
      options_.vision_every_ticks > 0
          ? options_.vision_every_ticks
          : VisionEveryTicks(config.hardware.period_us);
  const uint32_t new_detections_every = DetectionsEveryTicks(
      config.hardware.period_us,
      model.vision ? model.vision->detection_hz : std::nullopt);
  std::vector<DetectionCandidate> new_detection_candidates;
  new_detection_candidates.reserve(new_detection_targets.size());
  std::optional<ipc::Publisher<::sim::MatchState>> new_publisher;
  std::optional<ipc::Publisher<::sim::GamePieces>> new_pieces_publisher;
  std::optional<ipc::Publisher<::sim::WheelContacts>> new_wheels_publisher;
  std::optional<ipc::Publisher<::sim::VisionVisibility>> new_vision_publisher;
  std::optional<ipc::Publisher<world::ObjectDetectionFrame>>
      new_detections_publisher;
  if (!options_.tests_only_skip_writes && !options_.sink) {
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
    if (new_detections_enabled) {
      new_detections_publisher.emplace(std::string(kSimDetectionsTopic));
    }
  }

  // Commit: nothing below throws.
  backend.SetPlant(new_plant.get());
  backend.SetWorldInputs(std::move(inputs));
  backend.SetWorldRanges(std::move(ranges));
  rules_ = std::move(new_rules);
  game_ = std::move(new_game);
  manipulators_ = new_manipulators;
  shooters_ = new_shooters;
  plant_ = std::move(new_plant);
  piece_bodies_ = std::move(new_piece_bodies);
  piece_metadata_ = std::move(new_piece_metadata);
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
  detections_enabled_ = new_detections_enabled;
  detections_every_ = new_detections_every;
  detection_rays_cast_ = 0;
  detection_cfg_ = new_detection_cfg;
  detection_targets_ = std::move(new_detection_targets);
  detection_candidates_ = std::move(new_detection_candidates);
  detections_publisher_ = std::move(new_detections_publisher);
  last_detection_frames_ = {};
  detection_sequences_ = {};
  last_detection_frame_count_ = 0;
  detections_count_ = {};
  // The gateway's Reconfigure binds the plant next; a refusal there exits 1
  // naming the key and the motor or input.
  backend_ = &backend;
}

}  // namespace talos::simulation::mujoco
