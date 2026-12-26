#pragma once

// The GatewayExtension that makes RunSimGateway the MuJoCo gateway
// (README.md): at Configure it assembles the MuJoCo world from the robot
// config's [simulation.mujoco] with any pre-compile perturbations, exports
// bounded sim_scene.json when requested, and attaches the plant to the physics
// backend; after each tick it ends the program when the plant has failed,
// reports time dilation and held scripted launches, and publishes
// /sim/state/match, /sim/state/vision (when [simulation.mujoco.vision] is
// configured), and (every PiecesEveryTicks ticks) /sim/telemetry/pieces and
// /sim/state/wheels (when the robot has swerve wheels); at the end it prints
// the plant's clock.
// A library so a component test drives the program's assembly without a
// process.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <ostream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "sim/sim_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/manifest.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/hardware/sim_plant.h"
#include "talOS/hardware/sim_vision_id.h"
#include "talOS/ipc/publisher.h"
#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/manipulator.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/mujoco/synthetic_detections.h"
#include "talOS/simulation/mujoco/world_rules.h"
#include "world/world_generated.h"

namespace talos::simulation::mujoco {

// The most game pieces /sim/telemetry/pieces carries (sim.GamePieces's
// arrays); Configure refuses a field with more.
inline constexpr uint32_t kMaxGamePieces = 640;

// The most distinct visual game-piece classes /sim/telemetry/pieces carries
// (sim.GamePieces::classes).
inline constexpr uint8_t kMaxPieceClasses = 8;

// The most cameras /sim/state/vision carries (sim.VisionVisibility's arrays).
inline constexpr std::size_t kMaxVisionCameras = 8;

// Maximum byte size of an exported sim_scene.json document (256 KiB; matches
// studio/bridge/main.cc kMaxSimSceneBytes and studio/src/data/sim_scene.ts).
inline constexpr std::size_t kMaxSimSceneBytes = std::size_t{256} * 1024;

// Deterministic FNV-1a 32-bit camera ID derived from a camera subsystem's
// talOS node name (shared contract with simulated camera nodes; REQ-DEV-54).
constexpr uint32_t VisionCameraId(std::string_view name) noexcept {
  return hardware::sim::VisionCameraId(name);
}

// Target /sim/state/vision publish period (~60 Hz: every 3rd tick at 200 Hz).
inline constexpr uint64_t kVisionPeriodUs = 16'667;

// How many gateway ticks of `period_us` apart /sim/telemetry/pieces is
// written: round(50 ms / period), at least 1, so 10 at a 5 ms tick (20 Hz)
// and 16.7 to 23.3 Hz (period 14286 us, every 3rd tick) over the gateway's
// 1 to 20 ms periods.
constexpr uint32_t PiecesEveryTicks(uint32_t period_us) {
  if (period_us == 0) return 1;
  const uint64_t every =
      (uint64_t{50'000} + static_cast<uint64_t>(period_us) / 2) / period_us;
  return every == 0 ? 1 : static_cast<uint32_t>(every);
}

// How many gateway ticks of `period_us` apart /sim/state/vision is written:
// round(kVisionPeriodUs / period_us), at least 1, so 3 at a 5 ms tick
// (~66.7 Hz), 2 at 10 ms (50 Hz), and 1 at >= 12 ms.
constexpr uint32_t VisionEveryTicks(uint32_t period_us) {
  if (period_us == 0) return 1;
  const uint64_t every =
      (kVisionPeriodUs + static_cast<uint64_t>(period_us) / 2) / period_us;
  return every == 0 ? 1 : static_cast<uint32_t>(every);
}

// The match input a tick shows the world rules: the Driver Station's mode
// (its mode bits only while one is attached; test before autonomous before
// teleop), the gateway's enable (driver_station::GatewayEnabled: attached,
// enabled and not e-stopped), the FMS alliance, and the schedule clock once
// it has started.
MatchInput MatchInputOf(const TickInput& tick);

class MujocoGatewayExtension final : public GatewayExtension {
 public:
  struct Options {
    // Default field MJCF path when [simulation.mujoco] field_model is empty;
    // empty or null uses the built-in flat carpet.
    std::function<std::string()> default_field;
    // Optional game-rules factory injected by talos_mujoco_gateway.
    GameRulesFactory make_rules;
    // Monotonic nanoseconds. Only the dilation and overspeed reports read it,
    // to print at most one line of each per second; nothing that steps the
    // world does.
    std::function<int64_t()> wall_clock_ns;
    std::ostream* log{nullptr};      // stderr
    std::ostream* summary{nullptr};  // stdout, after the gateway's summary
    // Optional override for /sim/telemetry/pieces and /sim/state/wheels tick
    // cadence (0 = config's [simulation.mujoco] pieces_every_ticks, or
    // automatic PiecesEveryTicks(period_us) when both are 0).
    uint32_t pieces_every_ticks{0};
    // Optional override for /sim/state/vision tick cadence (0 = automatic from
    // VisionEveryTicks(period_us), defaulting to 3 ticks at 200 Hz).
    uint32_t vision_every_ticks{0};
    // Tests only; a program never sets it. RTMS gives a topic one writer, so
    // a test holding several assemblies in one process lets all but one skip
    // writing /sim/state/match and /sim/telemetry/pieces; match_state() and
    // game_pieces() still hold the messages. Topics() declares both either
    // way.
    bool tests_only_skip_writes{false};
    // Set, takes every message (topic, bytes) in place of the shared-memory
    // publishers, which are then not opened: the stepped simulator's topics
    // live in its own process (stepped_sim.h).
    std::function<void(std::string_view, std::span<const std::byte>)> sink;
  };

  explicit MujocoGatewayExtension(Options options);
  ~MujocoGatewayExtension() override;
  MujocoGatewayExtension(const MujocoGatewayExtension&) = delete;
  MujocoGatewayExtension& operator=(const MujocoGatewayExtension&) = delete;
  MujocoGatewayExtension(MujocoGatewayExtension&&) = delete;
  MujocoGatewayExtension& operator=(MujocoGatewayExtension&&) = delete;

  // Pre-compile physical perturbations applied to the robot mjSpec before
  // mj_compile in Configure (REQ-DEV-53). Throws std::invalid_argument on
  // invalid bounds, std::logic_error if called after Configure.
  void SetPerturbations(
      const hardware::sim::PlantPerturbations& perturbations) override;
  bool SupportsPush() const override { return true; }
  // Path for exporting the bounded (<= kMaxSimSceneBytes) static scene JSON
  // once at Configure (REQ-DEV-56). Throws std::invalid_argument if empty or
  // containing NUL, std::logic_error if called after Configure.
  void SetSimSceneOut(std::string_view path) override;
  // Per-piece metadata collected at Configure (supports heterogeneous multi-
  // piece fields such as cylinder and sphere game pieces).
  struct PieceMetadata {
    int body_id{-1};
    float radius_m{0.0F};
    uint8_t class_id{0};
    ::sim::PieceShape shape{::sim::PieceShape::Sphere};
    float shape_radius_m{0.0F};
    float half_length_m{0.0F};
    uint32_t rgba_mask{0xF2C94CFFU};
  };

  // Assembles the world (README.md "The MuJoCo gateway") and attaches it to
  // `backend`, which binds it at the gateway's Reconfigure. The game pieces
  // are the model's free bodies but the robot's root, in body order. Throws
  // std::invalid_argument naming the key, flag, file, element or actuator it
  // refuses, and for a field of more than kMaxGamePieces pieces.
  void Configure(const config::RobotConfig& config,
                 const hardware::sim::PhysicsOptions& options,
                 hardware::sim::PhysicsSimBackend& backend) override;
  // Gives the plant this tick's match input (MatchInputOf), which every rule
  // sees during the tick's steps.
  void BeforeTick(const TickInput& tick) override;
  // After the tick's steps: the game's Fms(), so a Driver Station packet
  // carries the match as of the tick it is sent on; no game, the stamp stays
  // zero.
  void Stamp(FmsStamp& fms) override;
  // Prints the binding table on the first tick. Throws std::runtime_error
  // with the plant's failure() once it has failed, after logging the plant's
  // clock. Otherwise writes /sim/state/match: the game's Report() (all zero,
  // period None, without a game), sample_time_ns the tick's node-clock time,
  // shots_count the scripted shooters' launches; then logs the scripted
  // shooters' held launches (ScriptedShooters::ReportHolds). On the first
  // tick and every PiecesEveryTicks(period) after it, writes
  // /sim/telemetry/pieces (and /sim/state/wheels when the robot has swerve
  // wheels). When [simulation.mujoco.vision] is configured, on the first tick
  // and every vision_every_ticks after it, applies analytical backface, range,
  // and frustum culling, evaluates 5-ray CPU occlusion per surviving tag, and
  // writes /sim/state/vision.
  void AfterTick(uint64_t now_us) override;
  // /sim/state/match, /sim/telemetry/pieces, /sim/state/wheels,
  // /sim/state/vision, and /sim/event/detections, whatever the config, so
  // --describe's probe and the run declare the same endpoints.
  event::Manifest Topics() const override;
  // /sim/telemetry/pieces's ring: hardware::sim::kPiecesSlots; all others 0
  // (MAX_SLOTS).
  uint32_t TopicSlots(std::size_t index) const override;
  void Counts(std::span<TopicCount> out) const override;
  void Finish() override;

  // After Configure; it outlives the backend's use of it.
  const MujocoPlant* plant() const { return plant_.get(); }
  // Configured manipulator rules when [[simulation.mujoco.manipulators]] is
  // non-empty, else nullptr.
  const ManipulatorRules* manipulators() const { return manipulators_; }
  // The last /sim/state/match message AfterTick built.
  const ::sim::MatchState& match_state() const { return match_; }
  // The last /sim/telemetry/pieces message AfterTick built, and the AfterTick
  // calls so far (the first is tick 0).
  const ::sim::GamePieces& game_pieces() const { return pieces_; }
  // Per-piece bounding radius and shape-class metadata in piece order.
  std::span<const PieceMetadata> piece_metadata() const {
    return piece_metadata_;
  }
  // The last /sim/state/wheels message AfterTick built (valid when the robot
  // has swerve wheels).
  const ::sim::WheelContacts& wheel_contacts() const { return wheels_; }
  // The last /sim/state/vision message AfterTick built (valid when
  // [simulation.mujoco.vision] is configured).
  const ::sim::VisionVisibility& vision_visibility() const { return vision_; }
  uint32_t pieces_every_ticks() const { return pieces_every_; }
  uint32_t vision_every_ticks() const { return vision_every_; }
  uint64_t vision_rays_cast() const { return vision_rays_cast_; }
  bool detections_enabled() const { return detections_enabled_; }
  uint32_t detections_every_ticks() const { return detections_every_; }
  uint64_t detection_rays_cast() const { return detection_rays_cast_; }
  std::size_t last_detection_frame_count() const {
    return last_detection_frame_count_;
  }
  const world::ObjectDetectionFrame& last_detection_frame(
      std::size_t index = 0) const {
    return last_detection_frames_.at(index);
  }
  uint64_t ticks() const { return ticks_; }

 private:
  struct VisionTag {
    int id{0};
    double size_m{0.1651};
    double half_diagonal_m{0.0};
    std::array<double, 3> pos_m{};
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> normal{};
    std::array<std::array<double, 3>, 5> points{};
  };

  void ReportClock(std::string_view why);
  // Hands `message` to Options::sink and counts it; false without one.
  template <class Message>
  bool Sink(std::string_view topic, const Message& message, uint64_t now_us,
            TopicCount& count);
  void PublishMatch(uint64_t now_us);
  void PublishPieces(uint64_t now_us);
  void PublishWheels(uint64_t now_us);
  void PublishVision(uint64_t now_us);
  void PublishDetections(uint64_t now_us);

  Options options_;
  hardware::sim::PlantPerturbations perturbations_{};
  std::string sim_scene_out_;
  // The rules the plant runs, which outlive its steps.
  std::vector<std::unique_ptr<WorldRules>> rules_;
  std::unique_ptr<GameRules> game_;
  ManipulatorRules* manipulators_{nullptr};  // in rules_
  ScriptedShooters* shooters_{nullptr};      // in rules_
  std::unique_ptr<MujocoPlant> plant_;
  std::optional<ipc::Publisher<::sim::MatchState>> publisher_;
  ::sim::MatchState match_{};
  TopicCount match_count_;
  std::vector<int> piece_bodies_;  // the pieces' body ids, in piece order
  std::vector<PieceMetadata> piece_metadata_;
  std::optional<ipc::Publisher<::sim::GamePieces>> pieces_publisher_;
  ::sim::GamePieces pieces_{};
  TopicCount pieces_count_;
  std::optional<ipc::Publisher<::sim::WheelContacts>> wheels_publisher_;
  ::sim::WheelContacts wheels_{};
  TopicCount wheels_count_;
  bool vision_enabled_{false};
  std::vector<VisionCamera> vision_cameras_;
  std::vector<VisionTag> vision_tags_;
  std::optional<ipc::Publisher<::sim::VisionVisibility>> vision_publisher_;
  ::sim::VisionVisibility vision_{};
  TopicCount vision_count_;
  bool detections_enabled_{false};
  uint32_t detections_every_{1};
  uint64_t detection_rays_cast_{0};
  SyntheticDetectionConfig detection_cfg_{};
  std::vector<SyntheticTarget> detection_targets_;
  std::vector<DetectionCandidate> detection_candidates_;
  std::optional<ipc::Publisher<world::ObjectDetectionFrame>>
      detections_publisher_;
  std::array<world::ObjectDetectionFrame, kMaxVisionCameras>
      last_detection_frames_{};
  std::array<uint32_t, kMaxVisionCameras> detection_sequences_{};
  std::size_t last_detection_frame_count_{0};
  TopicCount detections_count_{};
  uint32_t pieces_every_{1};
  uint32_t vision_every_{1};
  uint64_t vision_rays_cast_{0};
  uint64_t ticks_{0};
  const hardware::sim::PhysicsSimBackend* backend_{nullptr};
  uint64_t reported_dropped_us_{0};
  uint64_t reported_excursions_{0};
  int64_t dilation_logged_ns_{0};
  int64_t overspeed_logged_ns_{0};
  bool dilation_logged_{false};
  bool overspeed_logged_{false};
  bool table_printed_{false};
  bool in_hook_{false};
};

}  // namespace talos::simulation::mujoco
