// Component tier, REQ-DEV-43: /sim/telemetry/pieces as the MuJoCo gateway's
// extension builds it, ticked in process as RunSimGateway ticks it, against
// the model it steps. On the test arena, with a robot whose scripted shooter
// launches a preload that ArenaRules scores and parks, every published message
// carries each piece at its body's position in the MuJoCo data (the float of
// xpos, exactly), the arena's 16 pieces in index order with their radius, a
// piece out of play exactly when the rules hold it (scored and parked, or a
// reserve), and goes out on the first tick and every 10th 5 ms tick after;
// two runs give the same bytes. A free-root robot on the flat carpet is no
// piece, and a field of more than 640 pieces or of two radii is refused.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "sim/sim_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/simulation/mujoco/arena/rules.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {
namespace {

namespace ds = driver_station;
using hardware::Mode;
using hardware::MotorRequest;

constexpr uint64_t kBootId = 0x9ce5;

static_assert(PiecesEveryTicks(0) == 1);
static_assert(PiecesEveryTicks(1000) == 50);
static_assert(PiecesEveryTicks(5000) == 10);
static_assert(PiecesEveryTicks(20000) == 3);
static_assert(PiecesEveryTicks(100000) == 1);

// A robot welded at the arena's blue target bin, its flywheel's exit inside
// blue_goal facing down, one preload on a tray above it: the shooter launches
// the preload once the flywheel turns forward, and ArenaRules scores and parks
// it in that step.
constexpr std::string_view kShooterModel = R"(<mujoco><compiler angle="radian"/>
<default><geom contype="4" conaffinity="21"/></default>
<worldbody>
  <body name="shooter_frame">
    <inertial pos="0 0 4" mass="10" diaginertia="1 1 1"/>
    <geom name="shooter_tray" type="box" size="0.15 0.15 0.01" pos="0 0 3.9"/>
    <site name="preload_0" pos="0 0 3.99"/>
    <site name="flywheel_inlet" type="box" size="0.12 0.12 0.12" pos="0 0 4"/>
    <site name="flywheel_exit" pos="0 0 1.36" xyaxes="0 0 -1 0 1 0"/>
    <body name="shooter_wheel" pos="0.5 0 4">
      <joint name="flywheel_joint" type="hinge" axis="0 0 1" armature="0.0005"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.002 0.002 0.0025"/>
    </body>
  </body>
</worldbody>
<custom><numeric name="flywheel_shooter" data="0.5 0.0508"/></custom>
<actuator><motor name="flywheel" joint="flywheel_joint"/></actuator>
</mujoco>)";

constexpr double kGoalX = 4.6;
constexpr double kGoalY = 4.0;
constexpr std::size_t kArenaPieces = 16;

std::string FieldXml() {
  std::string error;
  const std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* path = std::getenv("FIELD_XML");
  if (!runfiles || path == nullptr) {
    throw std::runtime_error("runfiles: " + error + ", FIELD_XML unset");
  }
  return runfiles->Rlocation(path);
}

// A config in its own directory: `robot` as robot.xml, optional field copied as
// field.xml when `field_source` is non-empty.
config::RobotConfig WriteConfig(const std::string& name, std::string_view robot,
                                const std::string& field_source,
                                std::string_view motors) {
  const std::filesystem::path dir =
      std::filesystem::path(::testing::TempDir()) / name;
  std::filesystem::create_directories(dir);
  {
    std::ofstream xml(dir / "robot.xml");
    xml << robot;
    if (!xml.good()) {
      throw std::runtime_error("failed to write " +
                               (dir / "robot.xml").string());
    }
  }
  if (!field_source.empty()) {
    std::filesystem::remove(dir / "field.xml");
    std::filesystem::copy_file(field_source, dir / "field.xml");
  }
  {
    std::ofstream toml(dir / "robot.toml");
    toml << "[robot]\nname = \"" << name
         << "\"\nperiod_us = 5000\ncommand_timeout_us = 100000\n\n"
         << (motors.empty() ? std::string_view{"[subsystems]\n"} : motors)
         << "\n[simulation.mujoco]\nrobot_model = \"robot.xml\"\n"
         << (field_source.empty() ? "" : "field_model = \"field.xml\"\n");
    if (!toml.good()) {
      throw std::runtime_error("failed to write " +
                               (dir / "robot.toml").string());
    }
  }
  return config::ParseRobotConfig((dir / "robot.toml").string());
}

constexpr std::string_view kFlywheel =
    "[subsystems.shooter.motors.flywheel]\ncan_id = 1\n"
    "supply_limit_a = 60.0\nstator_limit_a = 100.0\n";

// Disabled, then AUTO: the flywheel turns, the shooter launches.
constexpr int kAutoFromTick = 10;
constexpr int kTicks = 200;

// The program's assembly as RunSimGateway ticks it: BeforeTick, the
// gateway's tick, AfterTick. It writes no topic: two assemblies run in one
// process, and RTMS gives a topic one writer.
struct Assembly {
  explicit Assembly(const config::RobotConfig& config,
                    GameRulesFactory make_rules = &MakeArenaRules,
                    hardware::sim::PhysicsOptions physics =
                        {.start_x_m = kGoalX, .start_y_m = kGoalY})
      : options(physics),
        backend(options),
        extension({.make_rules = std::move(make_rules),
                   .wall_clock_ns = [] { return int64_t{0}; },
                   .log = &log,
                   .summary = &log,
                   .tests_only_skip_writes = true}) {
    hardware::Config hw = config.hardware;
    hw.commissioned = true;
    InstallMujocoProcessHandlers();
    backend.SetLocalMotorTypes(hw);
    extension.Configure(config, options, backend);
    gateway = std::make_unique<hardware::Gateway>(backend, kBootId);
    EXPECT_TRUE(gateway->Reconfigure(hw));
    has_motor = !hw.motors.empty();
    if (has_motor) flywheel = hw.motors.at(0).id;
  }

  void Tick(int index, uint64_t now_us) {
    ds::DriverStationData station;
    station.fms.flags = index < kAutoFromTick
                            ? ds::kDsAttached
                            : ds::kDsAttached | ds::kEnabled | ds::kAutonomous;
    extension.BeforeTick({.now_us = now_us,
                          .schedule_us = now_us - kStartUs,
                          .driver_station = &station});
    const hardware::State snap = gateway->snapshot();
    hardware::Command command{};
    command.config_id = snap.config_id;
    command.boot_id = snap.boot_id;
    command.epoch = snap.epoch;
    command.observed_time_us = snap.sample_time_us;
    command.count = has_motor ? 1 : 0;
    command.motors[0] = MotorRequest{flywheel, Mode::kVoltage, 0,
                                     index >= kAutoFromTick ? 1.5 : 0.0, 0.0};
    gateway->Accept(command, sequence++, last_us);
    gateway->Tick(now_us, index >= kAutoFromTick);
    extension.AfterTick(now_us);
    last_us = now_us;
  }

  static constexpr uint64_t kStartUs = 1000;
  std::ostringstream log;
  hardware::sim::PhysicsOptions options;
  hardware::sim::PhysicsSimBackend backend;
  MujocoGatewayExtension extension;
  std::unique_ptr<hardware::Gateway> gateway;
  uint16_t flywheel{};
  bool has_motor{false};
  uint64_t sequence = 1;
  uint64_t last_us = 0;
};

using Bytes = std::array<uint8_t, sizeof(::sim::GamePieces)>;

Bytes BytesOf(const ::sim::GamePieces& pieces) {
  Bytes out{};
  std::memcpy(out.data(), &pieces, out.size());
  return out;
}

// REQ-DEV-43
TEST(MujocoGatewayPieces, MessageIsTheModelsBodiesAndTheGamesPlay) {
  const config::RobotConfig config =
      WriteConfig("pieces", kShooterModel, FieldXml(), kFlywheel);
  Assembly a(config);
  // A second run of the same ticks, for identical bytes.
  Assembly b(config);
  const mjModel& model = *a.extension.plant()->model();
  const mjData& data = *a.extension.plant()->data();
  std::vector<int> piece_bodies;
  for (int k = 0;; ++k) {
    std::array<char, 24> name{};
    std::snprintf(name.data(), name.size(), "piece_%02d", k);
    const int body = mj_name2id(&model, mjOBJ_BODY, name.data());
    if (body < 0) break;
    piece_bodies.push_back(body);
  }
  ASSERT_EQ(piece_bodies.size(), kArenaPieces);
  EXPECT_EQ(PiecesEveryTicks(5000), 10u);

  uint64_t published_ns = 0;
  int publications = 0;
  bool scored_seen = false;
  std::vector<bool> was_in_play(piece_bodies.size(), false);
  bool transitioned_out_of_play = false;
  std::vector<float> first_x;
  int moved = 0;
  for (int i = 0; i < kTicks; ++i) {
    const uint64_t now_us =
        Assembly::kStartUs + 5000 * static_cast<uint64_t>(i);
    a.Tick(i, now_us);
    b.Tick(i, now_us);
    const ::sim::GamePieces& pieces = a.extension.game_pieces();
    ASSERT_EQ(BytesOf(pieces), BytesOf(b.extension.game_pieces()))
        << "tick " << i;
    // Written on tick 0 and every 10th after; between, it holds the last.
    if (i % 10 == 0) published_ns = now_us * 1000;
    ASSERT_EQ(pieces.sample_time_ns(), published_ns) << "tick " << i;
    if (i % 10 != 0) continue;
    ++publications;
    ASSERT_EQ(pieces.pieces_count(), kArenaPieces);
    EXPECT_EQ(pieces.radius_m(),
              static_cast<float>(
                  model.geom_rbound[model.body_geomadr[piece_bodies[0]]]));
    uint32_t in_play = 0;
    for (std::size_t k = 0; k < piece_bodies.size(); ++k) {
      const mjtNum* at =
          data.xpos + static_cast<std::ptrdiff_t>(3 * piece_bodies[k]);
      const auto i_k = static_cast<flatbuffers::uoffset_t>(k);
      ASSERT_EQ(pieces.x_m()->Get(i_k), static_cast<float>(at[0])) << k;
      ASSERT_EQ(pieces.y_m()->Get(i_k), static_cast<float>(at[1])) << k;
      ASSERT_EQ(pieces.z_m()->Get(i_k), static_cast<float>(at[2])) << k;
      // ArenaRules parks held and reserve pieces at y <= -2.0 m; every piece
      // on the field (y >= 0) is in play.
      const bool piece_in_play = pieces.in_play()->Get(i_k);
      EXPECT_EQ(piece_in_play, at[1] > -1.0) << "piece " << k;
      if (was_in_play[k] && !piece_in_play) transitioned_out_of_play = true;
      if (piece_in_play) was_in_play[k] = true;
      in_play += piece_in_play ? 1 : 0;
    }
    // The rules' own count of pieces in play, in the same tick.
    EXPECT_EQ(in_play, a.extension.match_state().pieces_in_play_count());
    if (a.extension.match_state().blue_points_count() > 0) scored_seen = true;
    if (first_x.empty()) {
      for (std::size_t k = 0; k < piece_bodies.size(); ++k) {
        first_x.push_back(
            pieces.x_m()->Get(static_cast<flatbuffers::uoffset_t>(k)));
      }
    }
  }
  for (std::size_t k = 0; k < piece_bodies.size(); ++k) {
    moved += a.extension.game_pieces().x_m()->Get(
                 static_cast<flatbuffers::uoffset_t>(k)) != first_x[k];
  }
  EXPECT_EQ(publications, kTicks / 10);
  EXPECT_TRUE(scored_seen) << "no piece was scored: the case needs a held one";
  EXPECT_TRUE(transitioned_out_of_play)
      << "no in-play piece transitioned out of play in /sim/telemetry/pieces";
  EXPECT_GT(moved, 0) << "no piece moved: the case needs a moving one";
  // The reserve the robot did not preload is out of play throughout.
  EXPECT_FALSE(a.extension.game_pieces().in_play()->Get(15));
}

// REQ-DEV-43: the robot is never a piece, even with a free root; the flat
// carpet has none.
TEST(MujocoGatewayPieces, AFreeRobotIsNoPiece) {
  constexpr std::string_view kBox = R"(<mujoco><worldbody>
  <body name="box" pos="0 0 0.06"><freejoint name="box_root"/>
    <geom type="box" size="0.2 0.2 0.05" mass="10" contype="4" conaffinity="21"/>
  </body></worldbody></mujoco>)";
  Assembly a(WriteConfig("pieces_free", kBox, "", ""), {},
             {.start_x_m = 2.0, .start_y_m = 2.0});
  a.Tick(0, Assembly::kStartUs);
  EXPECT_EQ(a.extension.game_pieces().pieces_count(), 0u);
  EXPECT_EQ(a.extension.game_pieces().radius_m(), 0.0F);
  EXPECT_EQ(a.extension.game_pieces().sample_time_ns(),
            Assembly::kStartUs * 1000);
}

// A field of `count` free spheres, the first `count - 1` of radius 0.05 m
// and the last of `last_radius_m`.
std::string SphereField(const std::string& name, int count,
                        double last_radius_m) {
  const std::filesystem::path path =
      std::filesystem::path(::testing::TempDir()) / (name + ".xml");
  std::ofstream file(path);
  file << "<mujoco><worldbody>\n";
  for (int i = 0; i < count; ++i) {
    const int row = i / 40;
    file << "<body name=\"ball_" << i << "\" pos=\"" << (i % 40) * 0.2 << ' '
         << row * 0.2 << " 0.1\"><freejoint/><geom type=\"sphere\" size=\""
         << (i + 1 == count ? last_radius_m : 0.05) << "\"/></body>\n";
  }
  file << "</worldbody></mujoco>\n";
  if (!file.good()) {
    throw std::runtime_error("failed to write " + path.string());
  }
  return path.string();
}

constexpr std::string_view kWelded = R"(<mujoco><worldbody>
  <body name="post" pos="0 0 0.5">
    <geom type="box" size="0.1 0.1 0.5" contype="4" conaffinity="21"/>
  </body></worldbody></mujoco>)";

// REQ-DEV-43: Configure refuses >640 pieces (the wire capacity), accepts 640,
// and supports heterogeneous multi-piece fields (e.g., cylinder + sphere
// pieces) with exact per-piece metadata.
TEST(MujocoGatewayPieces, RefusesMoreThan640AndAcceptsHeterogeneousPieces) {
  try {
    Assembly a(WriteConfig("pieces_641", kWelded,
                           SphereField("balls_641", 641, 0.05), ""),
               &MakeArenaRules, {});
    FAIL() << "641 pieces accepted";
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find("641 game pieces"), std::string::npos)
        << e.what();
  }
  // Heterogeneous field: cylinder (r=0.057, h=0.15) + sphere (r=0.206) loads
  // cleanly without throwing, recording distinct per-piece bounding radii,
  // shape classes, RGBA colors, and quantized quaternions.
  {
    const std::filesystem::path hetero_path =
        std::filesystem::path(::testing::TempDir()) / "hetero_pieces.xml";
    std::ofstream file(hetero_path);
    file << R"(<mujoco><compiler angle="radian"/><worldbody>
      <body name="cylinder_0" pos="2 2 0.2" euler="1.5707963 0 0"><freejoint/>
        <geom type="cylinder" size="0.057 0.15" mass="0.3" rgba="0.94 0.96 0.98 1"/></body>
      <body name="sphere_0" pos="3 2 0.25"><freejoint/>
        <geom type="sphere" size="0.206" mass="0.68" rgba="0.08 0.72 0.65 1"/></body>
      <body name="cylinder_1" pos="4 2 0.2"><freejoint/>
        <geom type="cylinder" size="0.057 0.15" mass="0.3" rgba="0.94 0.96 0.98 1"/></body>
    </worldbody></mujoco>)";
    file.close();
    Assembly a(WriteConfig("pieces_hetero", kWelded, hetero_path.string(), ""),
               {}, {.start_x_m = 0.0, .start_y_m = 0.0});
    a.Tick(0, Assembly::kStartUs);
    const ::sim::GamePieces& pieces = a.extension.game_pieces();
    EXPECT_EQ(pieces.pieces_count(), 3u);
    EXPECT_EQ(pieces.classes_count(), 2u);
    EXPECT_EQ(pieces.classes()->Get(0)->shape(), ::sim::PieceShape::Cylinder);
    EXPECT_NEAR(pieces.classes()->Get(0)->radius_m(), 0.057F, 1e-5F);
    EXPECT_NEAR(pieces.classes()->Get(0)->half_length_m(), 0.15F, 1e-5F);
    EXPECT_EQ(pieces.classes()->Get(0)->rgba_mask(), 0xF0F5FAFFU);
    EXPECT_EQ(pieces.classes()->Get(1)->shape(), ::sim::PieceShape::Sphere);
    EXPECT_NEAR(pieces.classes()->Get(1)->radius_m(), 0.206F, 1e-5F);
    EXPECT_EQ(pieces.classes()->Get(1)->half_length_m(), 0.0F);
    EXPECT_EQ(pieces.classes()->Get(1)->rgba_mask(), 0x14B8A6FFU);
    EXPECT_EQ(pieces.class_id()->Get(0), 0u);
    EXPECT_EQ(pieces.class_id()->Get(1), 1u);
    EXPECT_EQ(pieces.class_id()->Get(2), 0u);
    // cylinder_0 is rotated +90 deg about +X: (w, x, y, z) ~ (0.7071, 0.7071,
    // 0, 0).
    const double inv_sqrt2 = 0.5 * std::numbers::sqrt2;
    EXPECT_NEAR(static_cast<double>(pieces.qw_frac()->Get(0)) / 32767.0,
                inv_sqrt2, 1e-2);
    EXPECT_NEAR(static_cast<double>(pieces.qx_frac()->Get(0)) / 32767.0,
                inv_sqrt2, 1e-2);
    EXPECT_NEAR(static_cast<double>(pieces.qw_frac()->Get(2)) / 32767.0, 1.0,
                1e-2);
    const auto meta = a.extension.piece_metadata();
    ASSERT_EQ(meta.size(), 3u);
    EXPECT_NEAR(meta[0].radius_m, std::hypot(0.057, 0.15), 1e-3F);
    EXPECT_NEAR(meta[1].radius_m, 0.206F, 1e-4F);
    EXPECT_EQ(meta[0].class_id, meta[2].class_id);
    EXPECT_NE(meta[0].class_id, meta[1].class_id);
    EXPECT_EQ(meta[0].shape, ::sim::PieceShape::Cylinder);
    EXPECT_EQ(meta[1].shape, ::sim::PieceShape::Sphere);
  }
  // 640 pass the pieces' checks: what refuses them is ArenaRules, which this
  // model does not meet.
  try {
    Assembly a(WriteConfig("pieces_640", kWelded,
                           SphereField("balls_640", 640, 0.05), ""),
               &MakeArenaRules, {});
    FAIL() << "640-piece sphere field unexpectedly passed arena rules";
  } catch (const std::invalid_argument& e) {
    EXPECT_EQ(std::string(e.what()).find("game pieces"), std::string::npos)
        << e.what();
    EXPECT_NE(std::string(e.what()).find("arena rules:"), std::string::npos)
        << e.what();
  }
}

// REQ-DEV-43: a piece body with a visual-only cylinder geom (contype == 0 &&
// conaffinity == 0) and at least 6 colliding geoms (hollow wall staves) is
// classified as PieceShape::Tube using the visual cylinder's radius,
// half-length, and RGBA color, regardless of geom order, while single
// colliding cylinders and <6 stave bodies stay PieceShape::Cylinder.
TEST(MujocoGatewayPieces,
     ClassifiesHollowTubeBodiesSeparatelyFromSolidCylindersAndSpheres) {
  constexpr double kOuterRadiusM = 0.05715;
  constexpr double kInnerRadiusM = 0.05077;
  constexpr double kMidRadiusM = 0.5 * (kOuterRadiusM + kInnerRadiusM);
  constexpr double kHalfLengthM = 0.1508125;
  constexpr double kRadialHalfThickM = 0.5 * (kOuterRadiusM - kInnerRadiusM);
  constexpr double kTangHalfWidthM = 0.0138;
  constexpr int kTubeStaveCount = 12;
  constexpr int kFewStaveCount = 5;
  constexpr int kMinTubeStaveCount = 6;
  constexpr double kSphereRadiusM = 0.2032;

  const auto stave_geoms = [&](int count, double mass_kg) {
    std::ostringstream oss;
    for (int k = 0; k < count; ++k) {
      const double theta_rad =
          (2.0 * std::numbers::pi * static_cast<double>(k)) /
          static_cast<double>(count);
      const double px = kMidRadiusM * std::cos(theta_rad);
      const double py = kMidRadiusM * std::sin(theta_rad);
      oss << "<geom type=\"box\" pos=\"" << px << ' ' << py
          << " 0\" euler=\"0 0 " << theta_rad << "\" size=\""
          << kRadialHalfThickM << ' ' << kTangHalfWidthM << ' ' << kHalfLengthM
          << "\" mass=\"" << (mass_kg / static_cast<double>(count))
          << "\" contype=\"2\" conaffinity=\"27\"/>\n";
    }
    return oss.str();
  };

  const std::filesystem::path field_path =
      std::filesystem::path(::testing::TempDir()) / "hollow_tube_pieces.xml";
  {
    std::ofstream file(field_path);
    file << "<mujoco><compiler angle=\"radian\"/><worldbody>\n";
    // 0: Hollow tube with visual cylinder first + 12 colliding staves.
    file << "<body name=\"tube_0\" pos=\"2 2 0.25\"><freejoint/>\n"
         << "<geom type=\"cylinder\" size=\"" << kOuterRadiusM << ' '
         << kHalfLengthM
         << "\" contype=\"0\" conaffinity=\"0\" mass=\"0\" "
            "rgba=\"0.94 0.96 0.98 1\"/>\n"
         << stave_geoms(kTubeStaveCount, 0.65) << "</body>\n";
    // 1: Solid single colliding cylinder -> PieceShape::Cylinder.
    file << "<body name=\"solid_cyl_0\" pos=\"3 2 0.25\"><freejoint/>\n"
         << "<geom type=\"cylinder\" size=\"" << kOuterRadiusM << ' '
         << kHalfLengthM
         << "\" contype=\"2\" conaffinity=\"27\" mass=\"0.65\" "
            "rgba=\"0.94 0.96 0.98 1\"/>\n</body>\n";
    // 2: Visual cylinder + only 5 colliding staves (< 6) -> Cylinder.
    file << "<body name=\"few_staves_0\" pos=\"4 2 0.25\"><freejoint/>\n"
         << "<geom type=\"cylinder\" size=\"" << kOuterRadiusM << ' '
         << kHalfLengthM
         << "\" contype=\"0\" conaffinity=\"0\" mass=\"0\" "
            "rgba=\"0.94 0.96 0.98 1\"/>\n"
         << stave_geoms(kFewStaveCount, 0.65) << "</body>\n";
    // 3: Sphere -> PieceShape::Sphere.
    file << "<body name=\"sphere_0\" pos=\"5 2 0.25\"><freejoint/>\n"
         << "<geom type=\"sphere\" size=\"" << kSphereRadiusM
         << "\" contype=\"2\" conaffinity=\"27\" mass=\"0.60\" "
            "rgba=\"0.08 0.72 0.65 1\"/>\n</body>\n";
    // 4: 6 colliding staves listed BEFORE visual cylinder -> still Tube and
    // deduplicated into the same class as tube_0.
    file << "<body name=\"tube_visual_last\" pos=\"6 2 0.25\"><freejoint/>\n"
         << stave_geoms(kMinTubeStaveCount, 0.65)
         << "<geom type=\"cylinder\" size=\"" << kOuterRadiusM << ' '
         << kHalfLengthM
         << "\" contype=\"0\" conaffinity=\"0\" mass=\"0\" "
            "rgba=\"0.94 0.96 0.98 1\"/>\n</body>\n";
    file << "</worldbody></mujoco>\n";
  }

  Assembly a(
      WriteConfig("pieces_hollow_tube", kWelded, field_path.string(), ""), {},
      {.start_x_m = 0.0, .start_y_m = 0.0});
  a.Tick(0, Assembly::kStartUs);
  const ::sim::GamePieces& pieces = a.extension.game_pieces();
  ASSERT_EQ(pieces.pieces_count(), 5u);
  ASSERT_EQ(pieces.classes_count(), 3u);

  const uint8_t tube_cid = pieces.class_id()->Get(0);
  const uint8_t cyl_cid = pieces.class_id()->Get(1);
  const uint8_t sphere_cid = pieces.class_id()->Get(3);
  EXPECT_NE(tube_cid, cyl_cid);
  EXPECT_NE(tube_cid, sphere_cid);
  EXPECT_EQ(pieces.class_id()->Get(2), cyl_cid);
  EXPECT_EQ(pieces.class_id()->Get(4), tube_cid);

  const ::sim::PieceClass* tube_cls = pieces.classes()->Get(tube_cid);
  ASSERT_NE(tube_cls, nullptr);
  EXPECT_EQ(tube_cls->shape(), ::sim::PieceShape::Tube);
  EXPECT_NEAR(tube_cls->radius_m(), static_cast<float>(kOuterRadiusM), 1e-5F);
  EXPECT_NEAR(tube_cls->half_length_m(), static_cast<float>(kHalfLengthM),
              1e-5F);
  EXPECT_EQ(tube_cls->rgba_mask(), 0xF0F5FAFFU);

  const ::sim::PieceClass* cyl_cls = pieces.classes()->Get(cyl_cid);
  ASSERT_NE(cyl_cls, nullptr);
  EXPECT_EQ(cyl_cls->shape(), ::sim::PieceShape::Cylinder);

  const ::sim::PieceClass* sphere_cls = pieces.classes()->Get(sphere_cid);
  ASSERT_NE(sphere_cls, nullptr);
  EXPECT_EQ(sphere_cls->shape(), ::sim::PieceShape::Sphere);
  EXPECT_NEAR(sphere_cls->radius_m(), static_cast<float>(kSphereRadiusM),
              1e-5F);

  const auto meta = a.extension.piece_metadata();
  ASSERT_EQ(meta.size(), 5u);
  EXPECT_EQ(meta[0].shape, ::sim::PieceShape::Tube);
  EXPECT_EQ(meta[1].shape, ::sim::PieceShape::Cylinder);
  EXPECT_EQ(meta[2].shape, ::sim::PieceShape::Cylinder);
  EXPECT_EQ(meta[3].shape, ::sim::PieceShape::Sphere);
  EXPECT_EQ(meta[4].shape, ::sim::PieceShape::Tube);
}

}  // namespace
}  // namespace talos::simulation::mujoco
