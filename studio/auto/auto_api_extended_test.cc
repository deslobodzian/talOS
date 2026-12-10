// Extended unit and loopback HTTP tests for //studio/auto:auto_builder covering
// corridor_m/stop_dwell lossless round-trip, time-accurate evaluation & warning
// arc lengths, offline C++/manifest/AprilTag/footprint discovery, path CRUD
// (delete/rename/Choreo import), routine validate/save/evaluate, and security
// boundaries (REQ-SAFE-35, REQ-DEV-13, REQ-DEV-14, REQ-DEV-15).

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/http/loopback_test_util.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;
using studio::http::testing::LoopbackHttpReply;
using studio::http::testing::ResolveTestRunfile;
using studio::http::testing::ScopedServerProcess;
using studio::http::testing::SendLoopbackHttp;
using studio::http::testing::TestRunfilesEnvVars;

std::atomic<std::uint64_t> g_workspace_seq{0};

void WriteTextFile(const fs::path& path, std::string_view content) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.good()) << path;
  out.write(content.data(), static_cast<std::streamsize>(content.size()));
  ASSERT_TRUE(out.good()) << path;
}

std::string ReadTextFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

fs::path ResolveRunfile(const char* env_name) {
  return ResolveTestRunfile(env_name);
}

fs::path CreateWorkspace(const std::string& label) {
  const std::uint64_t seq = ++g_workspace_seq;
  const fs::path root = fs::path(testing::TempDir()) /
                        ("auto_ext_" + label + "_" + std::to_string(seq));
  fs::remove_all(root);
  const fs::path cfg = root / "main_processor" / "configuration";

  WriteTextFile(cfg / "robot.toml",
                "[robot]\n"
                "name = \"test_swerve\"\n"
                "period_us = 5000\n"
                "command_timeout_us = 100000\n"
                "commissioned = false\n"
                "\n"
                "[field]\n"
                "length_m = 16.5\n"
                "width_m = 8.2\n"
                "\n"
                "[simulation]\n"
                "wheel_radius_m = 0.0508\n"
                "[simulation.chassis]\n"
                "mass_kg = 58.0\n"
                "moment_of_inertia_kg_m2 = 6.0\n"
                "traction_coefficient = 1.1\n"
                "cg_height_m = 0.25\n"
                "[simulation.battery]\n"
                "nominal_voltage_v = 12.4\n"
                "internal_resistance_ohm = 0.02\n"
                "base_current_a = 12.0\n"
                "brownout_voltage_v = 6.75\n"
                "\n"
                "[[simulation.swerve_modules]]\n"
                "drive = \"front_left_drive\"\n"
                "steer = \"front_left_steer\"\n"
                "x_m = 0.32\n"
                "y_m = 0.28\n"
                "\n"
                "[[simulation.swerve_modules]]\n"
                "drive = \"front_right_drive\"\n"
                "steer = \"front_right_steer\"\n"
                "x_m = 0.32\n"
                "y_m = -0.28\n"
                "\n"
                "[[simulation.swerve_modules]]\n"
                "drive = \"rear_left_drive\"\n"
                "steer = \"rear_left_steer\"\n"
                "x_m = -0.32\n"
                "y_m = 0.28\n"
                "\n"
                "[[simulation.swerve_modules]]\n"
                "drive = \"rear_right_drive\"\n"
                "steer = \"rear_right_steer\"\n"
                "x_m = -0.32\n"
                "y_m = -0.28\n"
                "\n"
                "[[subsystems]]\n"
                "name = \"autonomous\"\n"
                "path = \"subsystems/autonomous.toml\"\n"
                "\n"
                "[[subsystems]]\n"
                "name = \"drivetrain\"\n"
                "path = \"subsystems/drivetrain.toml\"\n");

  WriteTextFile(cfg / "subsystems" / "drivetrain.toml",
                "[subsystem]\n"
                "name = \"drivetrain\"\n"
                "node = \"//main_processor/drivetrain:node\"\n"
                "period_us = 5000\n"
                "max_steer_radps = 24.0\n"
                "\n"
                "[motors.front_left_drive]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 1\n"
                "supply_limit_a = 45.0\n"
                "stator_limit_a = 80.0\n"
                "max_voltage = 12.0\n"
                "sensor_to_mechanism_ratio = 6.75\n"
                "[motors.front_left_steer]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 2\n"
                "[motors.front_right_drive]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 3\n"
                "[motors.front_right_steer]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 4\n"
                "[motors.rear_left_drive]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 5\n"
                "[motors.rear_left_steer]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 6\n"
                "[motors.rear_right_drive]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 7\n"
                "[motors.rear_right_steer]\n"
                "type = \"TalonFX\"\n"
                "bus = \"rio\"\n"
                "can_id = 8\n");

  WriteTextFile(cfg / "subsystems" / "autonomous.toml",
                "# Top comment preserved.\n"
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "routines = [\"center_auto\"]\n"
                "poses = [\"score_pose\"]\n"
                "actions = [\"intake_on\"]\n"
                "\n"
                "[trajectories]\n"
                "sample_path = \"../trajectories/sample_path.path.json\"\n"
                "\n"
                "[subsystem.pose.score_pose]\n"
                "x_m = 2.0\n"
                "y_m = 4.0\n"
                "yaw_rad = 0.0\n"
                "\n"
                "[subsystem.action.intake_on]\n"
                "subsystem = \"intake\"\n"
                "source = \"auto\"\n"
                "summary = \"Spin intake roller\"\n"
                "\n"
                "[subsystem.action.custom_cpp_decl]\n"
                "kind = \"cpp\"\n"
                "subsystem = \"arm\"\n"
                "source = \"auto\"\n"
                "summary = \"Declared C++ action\"\n"
                "default_timeout_s = 1.25\n"
                "\n"
                "# Keep routine comment verbatim.\n"
                "[subsystem.routine.center_auto]\n"
                "start_x_m = 1.800\n"
                "start_y_m = 4.100\n"
                "start_yaw_rad = 0.0000\n"
                "steps = [\n"
                "  \"mpcc sample_path\",\n"
                "  \"wait 0.25\",\n"
                "]\n"
                "# Keep trailing comment verbatim.\n");

  WriteTextFile(
      cfg / "trajectories" / "sample_path.path.json",
      "{\n"
      "  \"version\": 1,\n"
      "  \"name\": \"sample_path\",\n"
      "  \"sample_spacing_m\": 0.1,\n"
      "  \"default_corridor_m\": 0.35,\n"
      "  \"default_max_speed_mps\": 3.8,\n"
      "  \"default_max_accel_mps2\": 4.0,\n"
      "  \"waypoints\": [\n"
      "    {\"x_m\": 1.8, \"y_m\": 4.1, \"yaw_rad\": 0, \"corridor_m\": 0.15, "
      "\"stop\": true, \"stop_dwell_s\": 0.4},\n"
      "    {\"x_m\": 5.2, \"y_m\": 5.4, \"yaw_rad\": 0.4},\n"
      "    {\"x_m\": 7.6, \"y_m\": 3.2, \"yaw_rad\": 0, \"corridor_m\": 0.22, "
      "\"stop\": true, \"stop_dwell_s\": 0.3}\n"
      "  ],\n"
      "  \"zones\": [\n"
      "    {\"name\": \"slow_entry\", \"s_start_m\": 1.0, \"s_end_m\": 3.0, "
      "\"max_linear_mps\": 2.2}\n"
      "  ],\n"
      "  \"obstacles\": [\n"
      "    {\"name\": \"pillar\", \"x_m\": 5.0, \"y_m\": 3.5, \"radius_m\": "
      "0.4}\n"
      "  ],\n"
      "  \"events\": [\n"
      "    {\"name\": \"deploy\", \"s_m\": 1.5, \"action\": \"intake_on\"}\n"
      "  ]\n"
      "}\n");

  return root;
}

std::string MakeSampleChoreoTrajJson() {
  json samples = json::array();
  constexpr int kNumSamples = 11;
  constexpr double kDt_s = 0.2;
  for (int i = 0; i < kNumSamples; ++i) {
    const double t = static_cast<double>(i) * kDt_s;
    const double x = 1.5 + 0.5 * static_cast<double>(i);
    const double y = 2.0 + 0.3 * std::sin(0.5 * static_cast<double>(i));
    const double v = (i == 0 || i == 5 || i == kNumSamples - 1) ? 0.0 : 2.5;
    samples.push_back({
        {"t", t},
        {"x", x},
        {"y", y},
        {"heading", 0.1 * static_cast<double>(i)},
        {"vx", v},
        {"vy", 0.0},
        {"omega", 0.0},
        {"ax", 0.0},
        {"ay", 0.0},
        {"alpha", 0.0},
    });
  }
  const json doc = {
      {"name", "choreo_split_path"},
      {"version", 1},
      {"trajectory",
       {
           {"sampleType", "Swerve"},
           {"samples", std::move(samples)},
           {"splits", json::array({0, 5})},
       }},
      {"events",
       json::array({
           {{"name", "intake_on"},
            {"from", {{"targetTimestamp", 0.4}, {"offset", {{"val", 0.0}}}}}},
           {{"name", "launch_piece"},
            {"from", {{"targetTimestamp", 1.6}, {"offset", {{"val", 0.0}}}}}},
       })},
  };
  return doc.dump();
}

using HttpReply = LoopbackHttpReply;

HttpReply SendHttp(std::uint16_t port, const std::string& method,
                   const std::string& target, const std::string& body = "",
                   const std::string& extra_headers = "",
                   const std::string& content_type = "application/json") {
  return SendLoopbackHttp(port, {.method = method,
                                 .target = target,
                                 .body = body,
                                 .extra_headers = extra_headers,
                                 .content_type = content_type});
}

// REQ-DEV-13
TEST(AutoApiExtendedTest, CorridorAndStopDwellLosslessRoundTrip) {
  const fs::path root = CreateWorkspace("corridor");
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);

  const json proj = json::parse(api.GetProject().body);
  ASSERT_EQ(proj["paths"].size(), 1U);
  const json& p0 = proj["paths"][0];
  EXPECT_TRUE(p0.contains("canonical_json"));
  EXPECT_FALSE(p0["canonical_json"].get<std::string>().empty());

  json spec = p0["spec"];
  ASSERT_EQ(spec["waypoints"].size(), 3U);
  EXPECT_DOUBLE_EQ(spec["waypoints"][0]["corridor_m"].get<double>(), 0.15);
  EXPECT_DOUBLE_EQ(spec["waypoints"][0]["stop_dwell_s"].get<double>(), 0.4);
  EXPECT_FALSE(spec["waypoints"][1].contains("corridor_m"));
  EXPECT_DOUBLE_EQ(spec["waypoints"][2]["corridor_m"].get<double>(), 0.22);
  EXPECT_DOUBLE_EQ(spec["waypoints"][2]["stop_dwell_s"].get<double>(), 0.3);

  spec["waypoints"][1]["corridor_m"] = 0.19;
  const Response save_res = api.PostPathSave(json{
      {"file_path", "trajectories/sample_path.path.json"},
      {"spec", spec}}.dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json saved = json::parse(save_res.body);
  ASSERT_TRUE(saved["ok"].get<bool>());

  // Reload from disk into a fresh AutoApi and confirm lossless persistence.
  AutoApi reloaded(opts);
  const json proj2 = json::parse(reloaded.GetProject().body);
  const json& wp = proj2["paths"][0]["spec"]["waypoints"];
  EXPECT_DOUBLE_EQ(wp[0]["corridor_m"].get<double>(), 0.15);
  EXPECT_DOUBLE_EQ(wp[0]["stop_dwell_s"].get<double>(), 0.4);
  EXPECT_DOUBLE_EQ(wp[1]["corridor_m"].get<double>(), 0.19);
  EXPECT_DOUBLE_EQ(wp[2]["corridor_m"].get<double>(), 0.22);
  EXPECT_DOUBLE_EQ(wp[2]["stop_dwell_s"].get<double>(), 0.3);
  EXPECT_EQ(proj2["paths"][0]["canonical_json"], saved["canonical_json"]);

  fs::remove_all(root);
}

// REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest, EvaluateStopDwellNotDoubleCountedAndTimeAccurate) {
  const fs::path root = CreateWorkspace("eval_time");
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  json spec_with_dwell = proj["paths"][0]["spec"];
  json spec_no_dwell = spec_with_dwell;
  spec_no_dwell["waypoints"][0].erase("stop_dwell_s");
  spec_no_dwell["waypoints"][2].erase("stop_dwell_s");

  const json r_dwell = json::parse(
      api.PostEvaluate(
             json{{"spec", spec_with_dwell}, {"alliance", "blue"}}.dump())
          .body);
  const json r_plain = json::parse(
      api.PostEvaluate(
             json{{"spec", spec_no_dwell}, {"alliance", "blue"}}.dump())
          .body);
  ASSERT_TRUE(r_dwell["ok"].get<bool>()) << r_dwell.dump();
  ASSERT_TRUE(r_plain["ok"].get<bool>()) << r_plain.dump();

  // Configured stop dwells are 0.4 s + 0.3 s = 0.7 s (never double-counted).
  EXPECT_NEAR(
      r_dwell["duration_s"].get<double>() - r_plain["duration_s"].get<double>(),
      0.7, 1e-3);
  ASSERT_FALSE(r_dwell["samples"].empty());
  EXPECT_NEAR(r_dwell["samples"].back()["t_s"].get<double>(),
              r_dwell["duration_s"].get<double>(), 1e-6);

  double prev_t = -1.0;
  for (const auto& s : r_dwell["samples"]) {
    ASSERT_TRUE(s.contains("t_s"));
    ASSERT_TRUE(s.contains("accel_mps2"));
    ASSERT_TRUE(s.contains("omega_radps"));
    const double t = s["t_s"].get<double>();
    EXPECT_GE(t, prev_t);
    prev_t = t;
  }
  ASSERT_EQ(r_dwell["markers"].size(), 1U);
  EXPECT_GT(r_dwell["markers"][0]["t_s"].get<double>(), 0.0);
  EXPECT_EQ(r_dwell["markers"][0]["action"], "intake_on");

  // Alliance flip: rotate vs mirror.
  const json r_rot = json::parse(api.PostEvaluate(json{{"spec", spec_no_dwell},
                                                       {"alliance", "red"},
                                                       {"flip", "rotate"}}
                                                      .dump())
                                     .body);
  const json r_mir = json::parse(api.PostEvaluate(json{{"spec", spec_no_dwell},
                                                       {"alliance", "red"},
                                                       {"flip", "mirror"}}
                                                      .dump())
                                     .body);
  ASSERT_TRUE(r_rot["ok"].get<bool>());
  ASSERT_TRUE(r_mir["ok"].get<bool>());
  const double bx = r_plain["samples"][0]["x_m"].get<double>();
  const double by = r_plain["samples"][0]["y_m"].get<double>();
  EXPECT_NEAR(bx + r_rot["samples"][0]["x_m"].get<double>(), 16.5, 1e-3);
  EXPECT_NEAR(by + r_rot["samples"][0]["y_m"].get<double>(), 8.2, 1e-3);
  EXPECT_NEAR(bx + r_mir["samples"][0]["x_m"].get<double>(), 16.5, 1e-3);
  EXPECT_NEAR(by, r_mir["samples"][0]["y_m"].get<double>(), 1e-3);

  const json r_bad_flip =
      json::parse(api.PostEvaluate(json{{"spec", spec_no_dwell},
                                        {"alliance", "red"},
                                        {"flip", "diagonal"}}
                                       .dump())
                      .body);
  EXPECT_FALSE(r_bad_flip["ok"].get<bool>());

  // Warning arc lengths must be real (non-zero when obstacle/clamp is inland).
  json colliding_spec = spec_no_dwell;
  colliding_spec["default_max_speed_mps"] = 6.5;
  colliding_spec["obstacles"] = {
      {{"name", "mid_blocker"}, {"x_m", 5.2}, {"y_m", 5.4}, {"radius_m", 0.5}},
  };
  const json r_warn = json::parse(
      api.PostEvaluate(
             json{{"spec", colliding_spec}, {"alliance", "blue"}}.dump())
          .body);
  ASSERT_TRUE(r_warn["ok"].get<bool>());
  bool saw_collision = false;
  bool saw_clamp = false;
  for (const auto& w : r_warn["warnings"]) {
    if (w["kind"] == "obstacle_collision") {
      saw_collision = true;
      EXPECT_GT(w["s_m"].get<double>(), 1.0);
    } else if (w["kind"] == "speed_clamped") {
      saw_clamp = true;
      EXPECT_GT(w["s_m"].get<double>(), 0.0);
    }
  }
  EXPECT_TRUE(saw_collision);
  EXPECT_TRUE(saw_clamp);

  fs::remove_all(root);
}

TEST(AutoApiExtendedTest, DemoRoutinesValidateWithZeroErrorsAndWarnings) {
  Options demo_opts;
  demo_opts.demo = true;
  AutoApi api(demo_opts);

  const json proj = json::parse(api.GetProject().body);
  EXPECT_EQ(proj["mode"], "demo");
  ASSERT_FALSE(proj["subsystems"].empty());
  EXPECT_DOUBLE_EQ(proj["robot_footprint"]["length_m"].get<double>(), 0.88);
  EXPECT_EQ(proj["robot_footprint"]["modules"].size(), 4U);
  EXPECT_TRUE(proj["apriltags"].is_array());
  EXPECT_TRUE(proj["load_warnings"].empty());

  for (const auto& routine : proj["routines"]) {
    json req = {
        {"name", routine["name"]},
        {"steps", routine["steps"]},
    };
    if (routine.contains("start_pose"))
      req["start_pose"] = routine["start_pose"];
    const Response res = api.PostRoutineValidate(req.dump());
    ASSERT_EQ(res.status, 200) << res.body;
    const json val = json::parse(res.body);
    EXPECT_TRUE(val["ok"].get<bool>()) << routine["name"] << ": " << val.dump();
    EXPECT_TRUE(val["errors"].empty()) << val.dump();
    EXPECT_TRUE(val["warnings"].empty()) << val.dump();
  }
}

TEST(AutoApiExtendedTest,
     DiscoveryOfCppActionsManifestTagsFootprintAndWarnings) {
  const fs::path root = CreateWorkspace("discovery");
  const fs::path cfg = root / "main_processor" / "configuration";

  // Configure a vision subsystem referencing an AprilTag field layout JSON.
  WriteTextFile(cfg / "vision" / "tags.json",
                "{\n"
                "  \"tags\": [\n"
                "    {\"ID\": 7, \"pose\": {\"translation\": {\"x\": 14.0, "
                "\"y\": 4.0, \"z\": 1.2}, \"rotation\": {\"quaternion\": "
                "{\"W\": 0.70710678, \"X\": 0.0, \"Y\": 0.0, "
                "\"Z\": 0.70710678}}}},\n"
                "    {\"ID\": 1, \"pose\": {\"translation\": {\"x\": 2.0, "
                "\"y\": 1.0, \"z\": 1.3}, \"rotation\": {\"quaternion\": "
                "{\"W\": 1.0, \"X\": 0.0, \"Y\": 0.0, \"Z\": 0.0}}}}\n"
                "  ]\n"
                "}\n");
  WriteTextFile(cfg / "subsystems" / "vision.toml",
                "[subsystem]\n"
                "name = \"vision\"\n"
                "node = \"//main_processor/vision:node\"\n"
                "period_us = 20000\n"
                "field_layout = \"../vision/tags.json\"\n");
  {
    std::ofstream append_cfg(cfg / "robot.toml", std::ios::app);
    append_cfg << "\n[[subsystems]]\n"
                  "name = \"vision\"\n"
                  "path = \"subsystems/vision.toml\"\n";
  }

  // Exported auto_actions.json (ActionRegistry::ExportManifestJson schema).
  WriteTextFile(cfg / "auto_actions.json",
                "{\n"
                "  \"schema_version\": 1,\n"
                "  \"actions\": [\n"
                "    {\"name\": \"manifest_score\", \"summary\": \"Score from "
                "manifest\", "
                "\"kind\": \"cpp\", \"subsystem\": \"launcher\", "
                "\"default_timeout_s\": 1.75}\n"
                "  ]\n"
                "}\n");

  // Student C++ actions source (including comments, raw strings, and tests).
  WriteTextFile(
      root / "main_processor" / "autonomous" / "actions.cc",
      "// registry.Register(\"commented_out\", \"ignore\", act);\n"
      "/* actions->RegisterInstant(\"block_commented\", \"ignore\", fn); */\n"
      "void SetupActions() {\n"
      "  const char* s = \"reg.Register(\\\"string_fake\\\", \\\"no\\\", "
      "x)\";\n"
      "  registry.Register(\"score_high\", \"Move arm and score\",\n"
      "                    std::make_unique<ScoreAction>(), \"arm\", 2.5);\n"
      "  actions->RegisterInstant(\"drop_piece\", \"Release game piece\",\n"
      "                           [&]() { intake.Drop(); }, \"intake\");\n"
      "  reg.RegisterFn(\"climb_seq\", \"Climb sequence\",\n"
      "                 on_start, on_step, on_cancel, \"climber\", 3.0);\n"
      "}\n");
  WriteTextFile(
      root / "main_processor" / "autonomous" / "actions_test.cc",
      "void TestOnly() { reg.Register(\"unit_test_fake\", \"skip\", act); }\n");

  // Symlink inside main_processor/autonomous/ must be skipped safely.
  const fs::path outside = root / "outside_actions.cc";
  WriteTextFile(
      outside,
      "void Evil() { reg.Register(\"symlink_fake\", \"skip\", act); }\n");
  fs::create_symlink(outside,
                     root / "main_processor" / "autonomous" / "link.cc");

  // Malformed .path.json must surface in load_warnings (not silently dropped).
  WriteTextFile(cfg / "trajectories" / "broken.path.json", "{not valid json");

  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);

  const json proj = json::parse(api.GetProject().body);
  // Subsystems sorted from robot.toml.
  ASSERT_EQ(proj["subsystems"],
            json::array({"autonomous", "drivetrain", "vision"}));

  // Robot footprint from swerve_modules (±0.32 x ±0.28 + 0.14 m bumper margin).
  EXPECT_NEAR(proj["robot_footprint"]["length_m"].get<double>(), 0.92, 1e-6);
  EXPECT_NEAR(proj["robot_footprint"]["width_m"].get<double>(), 0.84, 1e-6);
  ASSERT_EQ(proj["robot_footprint"]["modules"].size(), 4U);
  EXPECT_EQ(proj["robot_footprint"]["modules"][0]["name"], "front_left");

  // AprilTags sorted by ID with accurate yaw from quaternion.
  ASSERT_EQ(proj["apriltags"].size(), 2U);
  EXPECT_EQ(proj["apriltags"][0]["id"], 1);
  EXPECT_NEAR(proj["apriltags"][0]["yaw_rad"].get<double>(), 0.0, 1e-5);
  EXPECT_EQ(proj["apriltags"][1]["id"], 7);
  EXPECT_NEAR(proj["apriltags"][1]["yaw_rad"].get<double>(),
              0.5 * std::numbers::pi, 1e-5);

  // Malformed .path.json reported in load_warnings.
  bool saw_broken_warning = false;
  for (const auto& w : proj["load_warnings"]) {
    if (w.get<std::string>().find("broken.path.json") != std::string::npos) {
      saw_broken_warning = true;
    }
  }
  EXPECT_TRUE(saw_broken_warning) << proj["load_warnings"].dump();

  // Actions discovered from TOML + manifest + C++ scan without false positives.
  std::map<std::string, json> by_name;
  for (const auto& a : proj["actions"]) {
    by_name[a["name"].get<std::string>()] = a;
  }
  ASSERT_TRUE(by_name.contains("intake_on"));
  EXPECT_EQ(by_name["intake_on"]["kind"], "toml");
  ASSERT_TRUE(by_name.contains("custom_cpp_decl"));
  EXPECT_EQ(by_name["custom_cpp_decl"]["kind"], "cpp");
  EXPECT_DOUBLE_EQ(
      by_name["custom_cpp_decl"]["default_timeout_s"].get<double>(), 1.25);

  ASSERT_TRUE(by_name.contains("manifest_score"));
  EXPECT_EQ(by_name["manifest_score"]["kind"], "cpp");
  EXPECT_DOUBLE_EQ(by_name["manifest_score"]["default_timeout_s"].get<double>(),
                   1.75);

  ASSERT_TRUE(by_name.contains("score_high"));
  EXPECT_EQ(by_name["score_high"]["kind"], "cpp");
  EXPECT_EQ(by_name["score_high"]["subsystem"], "arm");
  EXPECT_DOUBLE_EQ(by_name["score_high"]["default_timeout_s"].get<double>(),
                   2.5);
  EXPECT_EQ(by_name["score_high"]["file_path"],
            "main_processor/autonomous/actions.cc");
  EXPECT_EQ(by_name["score_high"]["line"], 5);

  ASSERT_TRUE(by_name.contains("drop_piece"));
  EXPECT_EQ(by_name["drop_piece"]["subsystem"], "intake");
  EXPECT_EQ(by_name["drop_piece"]["line"], 7);

  ASSERT_TRUE(by_name.contains("climb_seq"));
  EXPECT_EQ(by_name["climb_seq"]["subsystem"], "climber");
  EXPECT_DOUBLE_EQ(by_name["climb_seq"]["default_timeout_s"].get<double>(),
                   3.0);
  EXPECT_EQ(by_name["climb_seq"]["line"], 9);

  EXPECT_FALSE(by_name.contains("commented_out"));
  EXPECT_FALSE(by_name.contains("block_commented"));
  EXPECT_FALSE(by_name.contains("string_fake"));
  EXPECT_FALSE(by_name.contains("unit_test_fake"));
  EXPECT_FALSE(by_name.contains("symlink_fake"));

  fs::remove_all(root);
}

// REQ-SAFE-35
TEST(AutoApiExtendedTest, PathDeleteAndRenameWorkflowAndSecurity) {
  // Demo refuses delete and rename with 403 demo_readonly.
  {
    Options demo_opts;
    demo_opts.demo = true;
    AutoApi demo_api(demo_opts);
    const Response del_r = demo_api.PostPathDelete(
        json{{"file_path", "trajectories/center_cycle.path.json"}}.dump());
    EXPECT_EQ(del_r.status, 403);
    EXPECT_EQ(json::parse(del_r.body)["code"], "demo_readonly");

    const Response ren_r = demo_api.PostPathRename(json{
        {"from_file_path", "trajectories/center_cycle.path.json"},
        {"to_file_path",
         "trajectories/other.path.json"}}.dump());
    EXPECT_EQ(ren_r.status, 403);
    EXPECT_EQ(json::parse(ren_r.body)["code"], "demo_readonly");
  }

  const fs::path root = CreateWorkspace("crud");
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  const json spec = proj["paths"][0]["spec"];

  // Save a second path, then rename it, test 409 conflict, then delete it.
  ASSERT_EQ(
      api.PostPathSave(json{{"file_path", "trajectories/temp_a.path.json"},
                            {"spec", spec}}
                           .dump())
          .status,
      200);

  const Response ren_res = api.PostPathRename(json{
      {"from_file_path", "trajectories/temp_a.path.json"},
      {"to_file_path", "trajectories/temp_b.path.json"},
      {"name", "temp_b"}}.dump());
  ASSERT_EQ(ren_res.status, 200) << ren_res.body;
  const json ren = json::parse(ren_res.body);
  ASSERT_TRUE(ren["ok"].get<bool>());
  EXPECT_EQ(ren["name"], "temp_b");
  EXPECT_FALSE(fs::exists(api.trajectories_dir() / "temp_a.path.json"));
  EXPECT_TRUE(fs::exists(api.trajectories_dir() / "temp_b.path.json"));
  EXPECT_EQ(ReadTextFile(api.trajectories_dir() / "temp_b.path.json"),
            ren["canonical_json"].get<std::string>());

  // Conflict (409) when destination already exists and differs.
  const Response conflict = api.PostPathRename(json{
      {"from_file_path", "trajectories/temp_b.path.json"},
      {"to_file_path",
       "trajectories/sample_path.path.json"}}.dump());
  EXPECT_EQ(conflict.status, 409);
  EXPECT_EQ(json::parse(conflict.body)["code"], "conflict");
  EXPECT_TRUE(fs::exists(api.trajectories_dir() / "temp_b.path.json"));

  // Delete succeeds and subsequent delete returns 404.
  const Response del_res = api.PostPathDelete(
      json{{"file_path", "trajectories/temp_b.path.json"}}.dump());
  ASSERT_EQ(del_res.status, 200) << del_res.body;
  EXPECT_FALSE(fs::exists(api.trajectories_dir() / "temp_b.path.json"));

  const Response del_missing = api.PostPathDelete(
      json{{"file_path", "trajectories/temp_b.path.json"}}.dump());
  EXPECT_EQ(del_missing.status, 404);

  // Traversal & symlink refusal on delete and rename.
  const fs::path outside_file = root / "outside.path.json";
  WriteTextFile(outside_file,
                ReadTextFile(api.trajectories_dir() / "sample_path.path.json"));
  const fs::path link = api.trajectories_dir() / "escape.path.json";
  fs::create_symlink(outside_file, link);

  EXPECT_EQ(
      api.PostPathDelete(json{{"file_path", "../outside.path.json"}}.dump())
          .status,
      400);
  EXPECT_EQ(api.PostPathDelete(
                   json{{"file_path", "trajectories/escape.path.json"}}.dump())
                .status,
            400);
  EXPECT_EQ(api.PostPathRename(
                   json{{"from_file_path", "trajectories/escape.path.json"},
                        {"to_file_path", "trajectories/stolen.path.json"}}
                       .dump())
                .status,
            400);
  EXPECT_TRUE(fs::exists(outside_file));

  fs::remove_all(root);
}

// REQ-DEV-15
TEST(AutoApiExtendedTest, ChoreoImportWorksInDemoAndWorkspaceAndRejectsBad) {
  const std::string traj_json = MakeSampleChoreoTrajJson();
  for (const bool is_demo : {true, false}) {
    const fs::path root = is_demo ? fs::path{} : CreateWorkspace("choreo");
    Options opts;
    opts.demo = is_demo;
    opts.robot_dir = root;
    AutoApi api(opts);

    const Response res = api.PostPathImportChoreo(json{
        {"choreo_json", traj_json},
        {"name", "imported_lane"},
        {"max_waypoint_spacing_m", 1.2},
        {"corridor_m", 0.30}}.dump());
    ASSERT_EQ(res.status, 200) << res.body;
    const json body = json::parse(res.body);
    ASSERT_TRUE(body["ok"].get<bool>());
    EXPECT_EQ(body["spec"]["name"], "imported_lane");
    EXPECT_DOUBLE_EQ(body["spec"]["default_corridor_m"].get<double>(), 0.30);
    EXPECT_EQ(body["split_count"], 2U);
    EXPECT_EQ(body["event_count"], 2U);
    EXPECT_NEAR(body["source_duration_s"].get<double>(), 2.0, 1e-6);
    EXPECT_EQ(Sha256Hex(body["canonical_json"].get<std::string>()),
              body["sha256"].get<std::string>());

    // Imported spec evaluates cleanly via C++ solver.
    const Response ev = api.PostEvaluate(
        json{{"spec", body["spec"]}, {"alliance", "blue"}}.dump());
    ASSERT_EQ(ev.status, 200);
    EXPECT_TRUE(json::parse(ev.body)["ok"].get<bool>());

    // Bad inputs return 400.
    EXPECT_EQ(api.PostPathImportChoreo(json{{"choreo_json", "{invalid"}}.dump())
                  .status,
              400);
    EXPECT_EQ(
        api.PostPathImportChoreo(
               json{{"choreo_json", traj_json}, {"corridor_m", -0.1}}.dump())
            .status,
        400);
    if (!is_demo) fs::remove_all(root);
  }
}

// REQ-SAFE-35, REQ-DEV-14
TEST(AutoApiExtendedTest, RoutineValidateSaveAndSecurityBoundaries) {
  // Demo refuses routine save with 403 demo_readonly.
  {
    Options demo_opts;
    demo_opts.demo = true;
    AutoApi demo_api(demo_opts);
    const Response r = demo_api.PostRoutineSave(
        json{{"name", "demo_new"}, {"steps", {"wait 0.2"}}}.dump());
    EXPECT_EQ(r.status, 403);
    EXPECT_EQ(json::parse(r.body)["code"], "demo_readonly");
  }

  const fs::path root = CreateWorkspace("routine_save");
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);
  const std::string initial_sha = api.config_sha256();
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";

  // Reject TOML injection names and malformed start_pose on validate & save.
  for (const char* bad_name : {"evil]\n[hack", "has space", "", "bad\"quote"}) {
    EXPECT_EQ(api.PostRoutineValidate(
                     json{{"name", bad_name}, {"steps", {"wait 0.2"}}}.dump())
                  .status,
              400)
        << bad_name;
    EXPECT_EQ(api.PostRoutineSave(
                     json{{"name", bad_name}, {"steps", {"wait 0.2"}}}.dump())
                  .status,
              400)
        << bad_name;
  }
  EXPECT_EQ(api.PostRoutineValidate(
                   json{{"name", "center_auto"},
                        {"steps", {"wait 0.2"}},
                        {"start_pose",
                         {{"x_m", "NaN"}, {"y_m", 0.0}, {"yaw_rad", 0.0}}}}
                       .dump())
                .status,
            400);

  // Compound steps, `do ... timeout`, bare action/subsystem `stop`, and
  // allow_unregistered_actions warning vs error modes.
  const json compound_val = json::parse(
      api.PostRoutineValidate(
             json{{"name", "center_auto"},
                  {"steps",
                   {"parallel mpcc sample_path & do intake_on timeout 1.5",
                    "deadline wait 0.5 & start intake_on",
                    "race wait 0.2 & do custom_cpp_decl", "stop intake_on",
                    "stop drivetrain", "stop intake:auto"}}}
                 .dump())
          .body);
  EXPECT_TRUE(compound_val["ok"].get<bool>()) << compound_val.dump();
  EXPECT_TRUE(compound_val["errors"].empty());

  const json dual_motion = json::parse(
      api
          .PostRoutineValidate(json{
              {"name", "center_auto"},
              {"steps", {"parallel mpcc sample_path & drive_to score_pose"}}}
                                   .dump())
          .body);
  EXPECT_FALSE(dual_motion["ok"].get<bool>());

  const json strict_unknown =
      json::parse(api.PostRoutineValidate(json{{"name", "center_auto"},
                                               {"steps", {"do future_action"}}}
                                              .dump())
                      .body);
  EXPECT_FALSE(strict_unknown["ok"].get<bool>());

  const json warn_unknown = json::parse(api
                                            .PostRoutineValidate(json{
                                                {"name", "center_auto"},
                                                {"steps", {"do future_action"}},
                                                {"allow_unregistered_actions",
                                                 true}}.dump())
                                            .body);
  EXPECT_TRUE(warn_unknown["ok"].get<bool>());
  ASSERT_EQ(warn_unknown["warnings"].size(), 1U);
  EXPECT_EQ(warn_unknown["warnings"][0]["kind"], "unregistered_action");

  // Save new routine atomically, preserving comments and updating routines=[].
  const Response save_res = api.PostRoutineSave(json{
      {"name", "left_auto"},
      {"start_pose", {{"x_m", 1.8}, {"y_m", 6.2}, {"yaw_rad", 0.0}}},
      {"steps", {"parallel mpcc sample_path & start intake_on", "wait 0.3"}}}
                                                    .dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json saved = json::parse(save_res.body);
  ASSERT_TRUE(saved["ok"].get<bool>());
  EXPECT_EQ(saved["routines"].size(), 2U);
  EXPECT_NE(saved["config_sha256"].get<std::string>(), initial_sha);
  const std::string disk_toml = ReadTextFile(auto_toml);
  EXPECT_NE(disk_toml.find("# Top comment preserved."), std::string::npos);
  EXPECT_NE(disk_toml.find("# Keep routine comment verbatim."),
            std::string::npos);
  EXPECT_NE(disk_toml.find("routines = [\"center_auto\", \"left_auto\"]"),
            std::string::npos);
  EXPECT_NE(disk_toml.find("[subsystem.routine.left_auto]"), std::string::npos);

  // Rename routine and check conflict refusal (409).
  const Response conflict_ren = api.PostRoutineSave(json{
      {"name", "center_auto"},
      {"rename_from", "left_auto"},
      {"steps", {"wait 0.2"}}}.dump());
  EXPECT_EQ(conflict_ren.status, 409);

  const Response ren_res = api.PostRoutineSave(json{
      {"name", "right_auto"},
      {"rename_from", "left_auto"},
      {"steps", {"wait 0.2"}}}.dump());
  ASSERT_EQ(ren_res.status, 200) << ren_res.body;
  EXPECT_NE(ReadTextFile(auto_toml).find(
                "routines = [\"center_auto\", \"right_auto\"]"),
            std::string::npos);

  // Delete routine and verify 404 on second delete.
  const Response del_res = api.PostRoutineSave(
      json{{"name", "right_auto"}, {"op", "delete"}}.dump());
  ASSERT_EQ(del_res.status, 200) << del_res.body;
  EXPECT_EQ(json::parse(del_res.body)["routines"].size(), 1U);
  EXPECT_EQ(
      api.PostRoutineSave(json{{"name", "right_auto"}, {"op", "delete"}}.dump())
          .status,
      404);

  // Syntax error refused with 400 without mutating disk.
  const std::string before_bad = ReadTextFile(auto_toml);
  EXPECT_EQ(
      api.PostRoutineSave(
             json{{"name", "center_auto"}, {"steps", {"bogus 123"}}}.dump())
          .status,
      400);
  EXPECT_EQ(ReadTextFile(auto_toml), before_bad);

  // Symlinked autonomous.toml refused with 400 without touching outside file.
  const fs::path outside_toml = root / "outside_auto.toml";
  WriteTextFile(outside_toml, "# untouched\n");
  fs::remove(auto_toml);
  fs::create_symlink(outside_toml, auto_toml);
  EXPECT_EQ(
      api.PostRoutineSave(
             json{{"name", "center_auto"}, {"steps", {"wait 0.5"}}}.dump())
          .status,
      400);
  EXPECT_EQ(ReadTextFile(outside_toml), "# untouched\n");

  fs::remove_all(root);
}

// REQ-DEV-14
TEST(AutoApiExtendedTest, RoutineEvaluateTimelineDiscontinuitiesAndOverrides) {
  const fs::path root = CreateWorkspace("routine_eval");
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);

  // Discontinuity triggered when start_pose is 2.0 m from sample_path start.
  const Response res = api.PostRoutineEvaluate(json{
      {"name", "full_test"},
      {"start_pose", {{"x_m", 3.8}, {"y_m", 4.1}, {"yaw_rad", 0.0}}},
      {"steps",
       {"start intake_on", "mpcc sample_path", "drive_to score_pose",
        "wait 0.4", "do custom_cpp_decl", "do intake_on timeout 0.9",
        "do unknown_future",
        "parallel wait 0.8 & do custom_cpp_decl timeout 0.3",
        "deadline wait 0.2 & wait 0.9", "race wait 0.9 & wait 0.25",
        "stop intake_on"}}}.dump());
  ASSERT_EQ(res.status, 200) << res.body;
  const json ev = json::parse(res.body);
  ASSERT_TRUE(ev["ok"].get<bool>()) << ev.dump();
  ASSERT_EQ(ev["step_timings"].size(), 11U);

  // Verify exact timing semantics for wait, do, parallel, deadline, race.
  EXPECT_NEAR(ev["step_timings"][3]["duration_s"].get<double>(), 0.4, 1e-6);
  EXPECT_NEAR(ev["step_timings"][4]["duration_s"].get<double>(), 1.25, 1e-6);
  EXPECT_FALSE(ev["step_timings"][4]["estimated"].get<bool>());
  EXPECT_NEAR(ev["step_timings"][5]["duration_s"].get<double>(), 0.9, 1e-6);
  EXPECT_FALSE(ev["step_timings"][5]["estimated"].get<bool>());
  EXPECT_DOUBLE_EQ(ev["step_timings"][6]["duration_s"].get<double>(), 0.0);
  EXPECT_TRUE(ev["step_timings"][6]["estimated"].get<bool>());
  EXPECT_NEAR(ev["step_timings"][7]["duration_s"].get<double>(), 0.8, 1e-6);
  EXPECT_NEAR(ev["step_timings"][8]["duration_s"].get<double>(), 0.2, 1e-6);
  EXPECT_NEAR(ev["step_timings"][9]["duration_s"].get<double>(), 0.25, 1e-6);

  // Segments include mpcc and drive_to; discontinuity detected on step 1.
  ASSERT_EQ(ev["segments"].size(), 2U);
  EXPECT_EQ(ev["segments"][0]["kind"], "mpcc");
  EXPECT_EQ(ev["segments"][1]["kind"], "drive_to");
  ASSERT_EQ(ev["discontinuities"].size(), 1U);
  EXPECT_EQ(ev["discontinuities"][0]["step_index"], 1U);
  EXPECT_NEAR(ev["discontinuities"][0]["gap_m"].get<double>(), 2.0, 1e-3);

  // Path override + red mirror flip evaluates cleanly with 0 discontinuities.
  json short_spec = proj["paths"][0]["spec"];
  short_spec["waypoints"] = {
      {{"x_m", 1.8}, {"y_m", 4.1}, {"heading_rad", 0.0}, {"stop", true}},
      {{"x_m", 3.8}, {"y_m", 4.1}, {"heading_rad", 0.0}, {"stop", true}},
  };
  short_spec["zones"] = json::array();
  short_spec["obstacles"] = json::array();
  short_spec["events"] = json::array();
  const json ov_ev = json::parse(
      api
          .PostRoutineEvaluate(json{
              {"name", "override_test"},
              {"alliance", "red"},
              {"flip", "mirror"},
              {"start_pose", {{"x_m", 1.8}, {"y_m", 4.1}, {"yaw_rad", 0.0}}},
              {"steps", {"mpcc sample_path"}},
              {"path_overrides", {{"sample_path", short_spec}}}}
                                   .dump())
          .body);
  ASSERT_TRUE(ov_ev["ok"].get<bool>()) << ov_ev.dump();
  EXPECT_TRUE(ov_ev["discontinuities"].empty());
  EXPECT_NEAR(ov_ev["segments"][0]["total_length_m"].get<double>(), 2.0, 1e-2);

  fs::remove_all(root);
}

// REQ-SAFE-35
TEST(AutoApiExtendedTest, LoopbackBinaryRoutesAllNewPostEndpointsAnd409) {
  const fs::path root = CreateWorkspace("binary_ext");
  const fs::path bin = ResolveRunfile("TALOS_AUTO_BUILDER");
  ASSERT_FALSE(bin.empty());

  ScopedServerProcess server;
  ASSERT_TRUE(server.Start(
      {.args = {bin.string(), "--robot-dir", root.string(), "--port", "0"},
       .set_env = TestRunfilesEnvVars()}))
      << server.listening_line();
  ASSERT_TRUE(server.listening_line().starts_with("listening 127.0.0.1:"))
      << server.listening_line();
  const std::uint16_t port = server.port();

  // 1. POST /api/path/import-choreo
  const HttpReply imp = SendHttp(
      port, "POST", "/api/path/import-choreo",
      json{{"choreo_json", MakeSampleChoreoTrajJson()}, {"name", "http_imp"}}
          .dump());
  ASSERT_EQ(imp.status, 200) << imp.body;
  const json imp_j = json::parse(imp.body);
  ASSERT_TRUE(imp_j["ok"].get<bool>());

  // Save imported path, rename conflict (real HTTP 409!), rename, delete.
  ASSERT_EQ(SendHttp(port, "POST", "/api/path/save",
                     json{{"file_path", "trajectories/http_imp.path.json"},
                          {"spec", imp_j["spec"]}}
                         .dump())
                .status,
            200);
  const HttpReply conflict =
      SendHttp(port, "POST", "/api/path/rename",
               json{{"from_file_path", "trajectories/http_imp.path.json"},
                    {"to_file_path", "trajectories/sample_path.path.json"}}
                   .dump());
  EXPECT_EQ(conflict.status, 409) << conflict.headers;

  const HttpReply renamed =
      SendHttp(port, "POST", "/api/path/rename",
               json{{"from_file_path", "trajectories/http_imp.path.json"},
                    {"to_file_path", "trajectories/http_imp2.path.json"},
                    {"name", "http_imp2"}}
                   .dump());
  ASSERT_EQ(renamed.status, 200) << renamed.body;

  // CSRF guard on new POST endpoints (non-loopback Origin -> 403, text -> 415).
  EXPECT_EQ(
      SendHttp(port, "POST", "/api/path/delete",
               json{{"file_path", "trajectories/http_imp2.path.json"}}.dump(),
               "Origin: http://evil.example\r\n")
          .status,
      403);
  EXPECT_EQ(SendHttp(port, "POST", "/api/routine/save",
                     json{{"name", "x"}, {"steps", {"wait 0.2"}}}.dump(), "",
                     "text/plain")
                .status,
            415);

  const HttpReply deleted =
      SendHttp(port, "POST", "/api/path/delete",
               json{{"file_path", "trajectories/http_imp2.path.json"}}.dump());
  ASSERT_EQ(deleted.status, 200) << deleted.body;

  // POST /api/routine/evaluate & POST /api/routine/save over HTTP.
  const HttpReply rev =
      SendHttp(port, "POST", "/api/routine/evaluate",
               json{{"name", "center_auto"},
                    {"steps", {"mpcc sample_path", "wait 0.25"}}}
                   .dump());
  ASSERT_EQ(rev.status, 200) << rev.body;
  EXPECT_TRUE(json::parse(rev.body)["ok"].get<bool>());

  const HttpReply rsave = SendHttp(
      port, "POST", "/api/routine/save",
      json{{"name", "http_auto"}, {"steps", {"mpcc sample_path", "wait 0.5"}}}
          .dump());
  ASSERT_EQ(rsave.status, 200) << rsave.body;
  EXPECT_TRUE(json::parse(rsave.body)["ok"].get<bool>());

  (void)server.Stop();
  fs::remove_all(root);
}

// REQ-SAFE-35, REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest,
     RoutineDottedNamesRejectedControlCharsEscapedAndStepsCanonicalized) {
  const fs::path root = CreateWorkspace("routine_toml_hardening");
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const std::string before_toml = ReadTextFile(auto_toml);

  // Dotted and non-bare-key routine names must be rejected with 400 on
  // validate, save, and rename_from without mutating autonomous.toml.
  for (const char* bad_name :
       {"evil.dotted", "a.b.c", ".lead", "-dash", "bad]key"}) {
    EXPECT_EQ(api.PostRoutineValidate(
                     json{{"name", bad_name}, {"steps", {"wait 0.5"}}}.dump())
                  .status,
              400)
        << bad_name;
    EXPECT_EQ(api.PostRoutineSave(
                     json{{"name", bad_name}, {"steps", {"wait 0.5"}}}.dump())
                  .status,
              400)
        << bad_name;
    EXPECT_EQ(api.PostRoutineSave(json{{"name", "clean_name"},
                                       {"rename_from", bad_name},
                                       {"steps", {"wait 0.5"}}}
                                      .dump())
                  .status,
              400)
        << bad_name;
  }
  EXPECT_EQ(ReadTextFile(auto_toml), before_toml);

  // Newlines and control chars in steps fail validation, remain safely escaped
  // in toml_snippet & unified_diff (never corrupting TOML), and fail save 400.
  const std::string ctrl_step = std::string("wait\t") + '\x01' + "1.0\r\n";
  const Response bad_val = api.PostRoutineValidate(json{
      {"name", "center_auto"},
      {"steps", {"wait\n1.0", ctrl_step, std::string("wait 1.0") + '\x7f'}}}
                                                       .dump());
  ASSERT_EQ(bad_val.status, 200) << bad_val.body;
  const json bad_j = json::parse(bad_val.body);
  EXPECT_FALSE(bad_j["ok"].get<bool>());
  EXPECT_EQ(bad_j["errors"].size(), 3U);
  const std::string bad_snip = bad_j["toml_snippet"].get<std::string>();
  EXPECT_NE(bad_snip.find("\"wait\\n1.0\""), std::string::npos) << bad_snip;
  EXPECT_NE(bad_snip.find("\\t\\u00011.0\\r\\n"), std::string::npos)
      << bad_snip;
  EXPECT_NE(bad_snip.find("\\u007f"), std::string::npos) << bad_snip;
  EXPECT_FALSE(bad_j["unified_diff"].get<std::string>().empty());

  const Response bad_save = api.PostRoutineSave(
      json{{"name", "center_auto"}, {"steps", {"wait\n1.0"}}}.dump());
  EXPECT_EQ(bad_save.status, 400);
  EXPECT_EQ(json::parse(bad_save.body)["code"], "invalid_step");
  EXPECT_EQ(ReadTextFile(auto_toml), before_toml);

  // Valid steps with irregular whitespace/trailing zeroes are canonicalized via
  // FormatRoutineStep in validate snippets, diffs, and saved autonomous.toml.
  const Response val_res = api.PostRoutineValidate(
      json{{"name", "center_auto"},
           {"steps",
            {"  mpcc\tsample_path  ",
             "  parallel  wait   0.50000  &  start   intake_on  "}}}
          .dump());
  ASSERT_EQ(val_res.status, 200) << val_res.body;
  const json val_j = json::parse(val_res.body);
  ASSERT_TRUE(val_j["ok"].get<bool>()) << val_j.dump();
  EXPECT_NE(val_j["toml_snippet"].get<std::string>().find(
                "  \"mpcc sample_path\",\n"
                "  \"parallel wait 0.5 & start intake_on\",\n"),
            std::string::npos)
      << val_j["toml_snippet"];
  EXPECT_NE(val_j["unified_diff"].get<std::string>().find(
                "+  \"parallel wait 0.5 & start intake_on\","),
            std::string::npos)
      << val_j["unified_diff"];

  const Response save_res = api.PostRoutineSave(
      json{{"name", "center_auto"},
           {"steps",
            {"  mpcc\tsample_path  ",
             "  parallel  wait   0.50000  &  start   intake_on  "}}}
          .dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json saved_j = json::parse(save_res.body);
  ASSERT_TRUE(saved_j["ok"].get<bool>());
  ASSERT_EQ(saved_j["routines"].size(), 1U);
  EXPECT_EQ(
      saved_j["routines"][0]["steps"],
      json::array({"mpcc sample_path", "parallel wait 0.5 & start intake_on"}));
  EXPECT_NE(ReadTextFile(auto_toml).find(
                "  \"parallel wait 0.5 & start intake_on\","),
            std::string::npos);

  // Reloading AutoApi succeeds cleanly with the canonicalized routine.
  AutoApi reloaded(opts);
  const json proj = json::parse(reloaded.GetProject().body);
  ASSERT_EQ(proj["routines"].size(), 1U);
  EXPECT_EQ(proj["routines"][0]["name"], "center_auto");

  fs::remove_all(root);
}

// REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest, TrajectoriesTableSyncsAcrossPathCrudAndRoutineSave) {
  // 1. Standard layout: autonomous.toml under subsystems/ ->
  // "../trajectories/".
  const fs::path root = CreateWorkspace("traj_sync");
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  json spec = proj["paths"][0]["spec"];

  // Save a valid NAMING.md segment stem: auto-registered in [trajectories].
  spec["name"] = "score_left";
  const Response save_valid = api.PostPathSave(json{
      {"file_path", "trajectories/score_left.path.json"},
      {"spec", spec}}.dump());
  ASSERT_EQ(save_valid.status, 200) << save_valid.body;
  const std::string after_save_toml = ReadTextFile(auto_toml);
  EXPECT_NE(after_save_toml.find("# Top comment preserved."),
            std::string::npos);
  EXPECT_NE(after_save_toml.find(
                "score_left = \"../trajectories/score_left.path.json\""),
            std::string::npos)
      << after_save_toml;
  {
    AutoApi reloaded(opts);
    EXPECT_EQ(reloaded.config_sha256(),
              json::parse(save_valid.body)["config_sha256"].get<std::string>());
  }

  // Save an invalid NAMING.md segment stem (uppercase + hyphen): saved on disk,
  // NOT added to [trajectories] so ResolveRobotConfig never rejects it.
  spec["name"] = "Draft-Path";
  const Response save_nonseg = api.PostPathSave(json{
      {"file_path", "trajectories/Draft-Path.path.json"},
      {"spec", spec}}.dump());
  ASSERT_EQ(save_nonseg.status, 200) << save_nonseg.body;
  EXPECT_EQ(ReadTextFile(auto_toml).find("Draft-Path"), std::string::npos);
  {
    AutoApi reloaded(opts);
    EXPECT_EQ(json::parse(reloaded.GetProject().body)["paths"].size(), 3U);
  }

  // Rename score_left.path.json -> score_right.path.json updates [trajectories]
  // atomically so reloading via ResolveRobotConfig succeeds cleanly.
  const Response ren_res = api.PostPathRename(json{
      {"from_file_path", "trajectories/score_left.path.json"},
      {"to_file_path", "trajectories/score_right.path.json"},
      {"name", "score_right"}}.dump());
  ASSERT_EQ(ren_res.status, 200) << ren_res.body;
  const std::string after_ren_toml = ReadTextFile(auto_toml);
  EXPECT_NE(after_ren_toml.find(
                "score_left = \"../trajectories/score_right.path.json\""),
            std::string::npos)
      << after_ren_toml;
  {
    AutoApi reloaded(opts);
    EXPECT_EQ(reloaded.config_sha256(),
              json::parse(ren_res.body)["config_sha256"].get<std::string>());
  }

  // Delete both score_right.path.json and original sample_path.path.json:
  // both [trajectories] entries are removed while preserving comments, and
  // reloading via ResolveRobotConfig succeeds (never crashes no-such-file).
  ASSERT_EQ(
      api.PostPathDelete(
             json{{"file_path", "trajectories/score_right.path.json"}}.dump())
          .status,
      200);
  ASSERT_EQ(
      api.PostPathDelete(
             json{{"file_path", "trajectories/sample_path.path.json"}}.dump())
          .status,
      200);
  const std::string after_del_toml = ReadTextFile(auto_toml);
  EXPECT_NE(after_del_toml.find("# Top comment preserved."), std::string::npos);
  EXPECT_EQ(after_del_toml.find("score_left ="), std::string::npos);
  EXPECT_EQ(after_del_toml.find("sample_path ="), std::string::npos);
  {
    AutoApi reloaded(opts);
    const json rproj = json::parse(reloaded.GetProject().body);
    EXPECT_EQ(rproj["paths"].size(), 1U);
    EXPECT_EQ(rproj["paths"][0]["name"], "Draft-Path");
  }
  fs::remove_all(root);

  // 2. Root-level autonomous.toml with NO initial [trajectories] section:
  // saving a routine referencing `mpcc pickup_run` creates [trajectories] with
  // `"trajectories/pickup_run.path.json"` (matching RebaseTrajectories).
  const fs::path root2 =
      fs::path(testing::TempDir()) /
      ("auto_ext_root_toml_" + std::to_string(++g_workspace_seq));
  fs::remove_all(root2);
  const fs::path cfg2 = root2 / "configuration";
  WriteTextFile(cfg2 / "robot.toml",
                "[robot]\n"
                "name = \"root_toml_bot\"\n"
                "period_us = 5000\n"
                "command_timeout_us = 100000\n"
                "commissioned = false\n"
                "[field]\n"
                "length_m = 16.5\n"
                "width_m = 8.2\n"
                "[[subsystems]]\n"
                "name = \"autonomous\"\n"
                "path = \"autonomous.toml\"\n");
  WriteTextFile(cfg2 / "autonomous.toml",
                "# Root autonomous comment.\n"
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "routines = [\"idle\"]\n"
                "\n"
                "# Routine comment.\n"
                "[subsystem.routine.idle]\n"
                "steps = [\n"
                "  \"wait 0.2\",\n"
                "]\n");

  Options opts2;
  opts2.robot_dir = root2;
  AutoApi api2(opts2);
  spec["name"] = "pickup_run";
  ASSERT_EQ(
      api2.PostPathSave(json{{"file_path", "trajectories/pickup_run.path.json"},
                             {"spec", spec}}
                            .dump())
          .status,
      200);
  // No [trajectories] section existed yet, so PostPathSave left autonomous.toml
  // unchanged; PostRoutineSave creates [trajectories] for `mpcc pickup_run`.
  EXPECT_EQ(ReadTextFile(cfg2 / "autonomous.toml").find("[trajectories]"),
            std::string::npos);

  const Response rval = api2.PostRoutineValidate(json{
      {"name", "score_auto"},
      {"steps",
       {"parallel mpcc pickup_run & wait 0.4"}}}.dump());
  ASSERT_EQ(rval.status, 200) << rval.body;
  EXPECT_NE(json::parse(rval.body)["unified_diff"].get<std::string>().find(
                "+pickup_run = \"trajectories/pickup_run.path.json\""),
            std::string::npos);

  const Response rsave = api2.PostRoutineSave(json{
      {"name", "score_auto"},
      {"steps",
       {"parallel mpcc pickup_run & wait 0.4"}}}.dump());
  ASSERT_EQ(rsave.status, 200) << rsave.body;
  const std::string root_toml = ReadTextFile(cfg2 / "autonomous.toml");
  EXPECT_NE(root_toml.find("# Root autonomous comment."), std::string::npos);
  EXPECT_NE(root_toml.find("# Routine comment."), std::string::npos);
  EXPECT_NE(
      root_toml.find("[trajectories]\n"
                     "pickup_run = \"trajectories/pickup_run.path.json\""),
      std::string::npos)
      << root_toml;

  // Fresh reload via ResolveRobotConfig resolves
  // `trajectories/pickup_run.path.json`.
  AutoApi reloaded2(opts2);
  const json rproj2 = json::parse(reloaded2.GetProject().body);
  EXPECT_EQ(rproj2["routines"].size(), 2U);

  fs::remove_all(root2);
}

TEST(AutoApiExtendedTest, EvaluateExposesSwerveModuleAnglesAndStaticPngMime) {
  Options opts;
  opts.demo = true;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  ASSERT_FALSE(proj["paths"].empty());

  // Evaluate a pure left-strafe path: robot heading stays 0 while moving +Y.
  json spec = proj["paths"][0]["spec"];
  spec["waypoints"] = json::array({
      {{"x_m", 2.0}, {"y_m", 1.5}, {"heading_rad", 0.0}},
      {{"x_m", 2.0}, {"y_m", 4.5}, {"heading_rad", 0.0}},
  });
  spec["zones"] = json::array();
  spec["obstacles"] = json::array();
  spec["events"] = json::array();

  const Response eval_resp =
      api.PostEvaluate(json{{"spec", spec}, {"alliance", "blue"}}.dump());
  ASSERT_EQ(eval_resp.status, 200) << eval_resp.body;
  const json eval = json::parse(eval_resp.body);
  ASSERT_TRUE(eval["ok"].get<bool>());
  const auto& samples = eval["samples"];
  ASSERT_GT(samples.size(), 5U);
  const auto& mid = samples[samples.size() / 2];
  ASSERT_TRUE(mid.contains("module_angles_rad"));
  ASSERT_TRUE(mid.contains("module_speeds_mps"));
  ASSERT_EQ(mid["module_angles_rad"].size(), 4U);
  ASSERT_EQ(mid["module_speeds_mps"].size(), 4U);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(mid["module_angles_rad"][i].get<double>(),
                std::numbers::pi * 0.5, 1e-2);
    EXPECT_GT(mid["module_speeds_mps"][i].get<double>(), 0.5);
  }

  // StaticFile serves PNG field images with image/png MIME type.
  const fs::path tmp_root = fs::path(testing::TempDir()) / "auto_api_png_mime";
  fs::remove_all(tmp_root);
  fs::create_directories(tmp_root / "fields");
  WriteTextFile(tmp_root / "fields/2026.png", "\x89PNG\r\n\x1a\n");
  const Response png_resp = StaticFile(tmp_root, "/fields/2026.png");
  EXPECT_EQ(png_resp.status, 200);
  EXPECT_EQ(png_resp.content_type, "image/png");
  fs::remove_all(tmp_root);
}

// REQ-DEV-14, REQ-SAFE-35
TEST(AutoApiExtendedTest, DynamicAutonomousPeriodBudgetFromConfig) {
  const fs::path root = CreateWorkspace("auto_period_budget");
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";

  auto budget_msg = [](const json& eval) -> std::string {
    for (const auto& w : eval["warnings"]) {
      if (w["kind"] == "cycle_over_budget") return w["message"];
    }
    return {};
  };

  // 1. Omitted autonomous_period_us falls back to 15.00 s budget.
  AutoApi api(Options{.robot_dir = root});
  auto eval_r = [&](std::string_view step) {
    return json::parse(
        api.PostRoutineEvaluate(json{{"steps", {step}}}.dump()).body);
  };
  auto eval_p = [&](const json& spec) {
    return json::parse(
        api.PostEvaluate(json{{"spec", spec}, {"alliance", "blue"}}.dump())
            .body);
  };

  const json proj_default = json::parse(api.GetProject().body);
  EXPECT_DOUBLE_EQ(proj_default["autonomous_period_s"].get<double>(), 15.0);
  EXPECT_NE(budget_msg(eval_r("wait 18.0")).find("15.00 s"), std::string::npos);

  json long_spec = proj_default["paths"][0]["spec"];
  long_spec["waypoints"] = json::array({
      {{"x_m", 1.5},
       {"y_m", 2.0},
       {"heading_rad", 0.0},
       {"stop", true},
       {"stop_dwell_s", 16.5}},
      {{"x_m", 3.5},
       {"y_m", 2.0},
       {"heading_rad", 0.0},
       {"stop", true},
       {"stop_dwell_s", 0.0}},
  });
  long_spec["zones"] = json::array();
  long_spec["obstacles"] = json::array();
  long_spec["events"] = json::array();
  EXPECT_NE(budget_msg(eval_p(long_spec)).find("15.00 s"), std::string::npos);

  // 2. autonomous_period_us = 20000000 -> 20.00 s budget on reload.
  std::string toml_text = ReadTextFile(auto_toml);
  const std::size_t pos = toml_text.find("period_us = 20000\n");
  ASSERT_NE(pos, std::string::npos);
  toml_text.insert(pos + std::string("period_us = 20000\n").size(),
                   "autonomous_period_us = 20000000\n");
  WriteTextFile(auto_toml, toml_text);

  const Response r20 = api.HandleRequest("POST", "/api/reload", "", "{}");
  ASSERT_EQ(r20.status, 200) << r20.body;
  EXPECT_DOUBLE_EQ(json::parse(r20.body)["autonomous_period_s"].get<double>(),
                   20.0);
  EXPECT_TRUE(budget_msg(eval_r("wait 18.0")).empty());
  EXPECT_NE(budget_msg(eval_r("wait 21.0")).find("20.00 s"), std::string::npos);
  EXPECT_TRUE(budget_msg(eval_p(long_spec)).empty());
  long_spec["waypoints"][0]["stop_dwell_s"] = 20.5;
  EXPECT_NE(budget_msg(eval_p(long_spec)).find("20.00 s"), std::string::npos);

  // 3. Invalid autonomous_period_us (0) falls back to 15.00 s with warning.
  std::string bad = ReadTextFile(auto_toml);
  bad.replace(bad.find("20000000"), std::string("20000000").size(), "0");
  WriteTextFile(auto_toml, bad);
  const json proj_bad =
      json::parse(api.HandleRequest("POST", "/api/reload", "", "{}").body);
  EXPECT_DOUBLE_EQ(proj_bad["autonomous_period_s"].get<double>(), 15.0);
  EXPECT_FALSE(proj_bad["load_warnings"].empty());

  fs::remove_all(root);
}

}  // namespace
}  // namespace studio::auto_builder
