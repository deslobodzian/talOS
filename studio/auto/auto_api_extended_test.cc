// Extended unit and loopback HTTP tests for //studio/auto:auto_builder covering
// corridor_m/stop_dwell lossless round-trip, time-accurate evaluation & warning
// arc lengths, offline C++/manifest/AprilTag/footprint discovery, path CRUD
// (delete/rename/Choreo import), routine validate/save/evaluate, and security
// boundaries (REQ-SAFE-35, REQ-DEV-13, REQ-DEV-14, REQ-DEV-15).

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_test_util.h"
#include "studio/auto/auto_toml.h"
#include "studio/http/loopback_test_util.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/process/test_support.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;
using studio::auto_builder::testing::CreateTempWorkspace;
using studio::auto_builder::testing::SendHttp;
using studio::auto_builder::testing::WorkspaceShape;
using studio::http::testing::LoopbackHttpReply;
using studio::http::testing::ResolveTestRunfile;
using studio::http::testing::ScopedServerProcess;
using studio::http::testing::SendLoopbackHttp;
using studio::http::testing::TestRunfilesEnvVars;
using talos::testing::ReadTextFile;
using talos::testing::ScopedTempDir;
using talos::testing::WriteTextFile;

using HttpReply = LoopbackHttpReply;

ScopedTempDir MakeWorkspace() {
  return CreateTempWorkspace(WorkspaceShape::kSwerve);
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

// REQ-DEV-13
TEST(AutoApiExtendedTest, CorridorAndStopDwellLosslessRoundTrip) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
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
}

// REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest, EvaluateStopDwellNotDoubleCountedAndTimeAccurate) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  // Above every speed asked for here, so only the drivetrain model clamps.
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";
  std::string auto_text = ReadTextFile(auto_toml);
  const std::string table = "[subsystem]\n";
  const std::size_t at = auto_text.find(table);
  ASSERT_NE(at, std::string::npos);
  auto_text.insert(at + table.size(), "max_linear_mps = 20.0\n");
  WriteTextFile(auto_toml, auto_text);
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
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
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
                "manifest\", \"kind\": \"cpp\", \"subsystem\": \"launcher\", "
                "\"default_timeout_s\": 1.75},\n"
                "    {\"name\": \"score_high\", \"summary\": \"Move arm and "
                "score\", \"kind\": \"cpp\", \"subsystem\": \"arm\", "
                "\"default_timeout_s\": 2.5},\n"
                "    {\"name\": \"drop_piece\", \"summary\": \"Release game "
                "piece\", \"kind\": \"python\", \"subsystem\": \"intake\"},\n"
                "    {\"name\": \"climb_seq\", \"summary\": \"Climb "
                "sequence\", \"kind\": \"cpp\", \"subsystem\": \"climber\", "
                "\"default_timeout_s\": 3.0}\n"
                "  ]\n"
                "}\n");

  // Symlinked auto_actions.json at robot root must be refused safely.
  const fs::path outside = root / "outside_actions.json";
  WriteTextFile(outside,
                "{\"schema_version\": 1, \"actions\": "
                "[{\"name\": \"symlink_fake\", \"subsystem\": \"arm\"}]}\n");
  fs::create_symlink(outside, root / "auto_actions.json");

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

  // Actions discovered from TOML + auto_actions.json without symlink escape.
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

  ASSERT_TRUE(by_name.contains("drop_piece"));
  EXPECT_EQ(by_name["drop_piece"]["kind"], "python");
  EXPECT_EQ(by_name["drop_piece"]["subsystem"], "intake");

  ASSERT_TRUE(by_name.contains("climb_seq"));
  EXPECT_EQ(by_name["climb_seq"]["kind"], "cpp");
  EXPECT_EQ(by_name["climb_seq"]["subsystem"], "climber");
  EXPECT_DOUBLE_EQ(by_name["climb_seq"]["default_timeout_s"].get<double>(),
                   3.0);

  EXPECT_FALSE(by_name.contains("symlink_fake"));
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

  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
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
}

// REQ-DEV-15
TEST(AutoApiExtendedTest, ChoreoImportWorksInDemoAndWorkspaceAndRejectsBad) {
  const std::string traj_json = MakeSampleChoreoTrajJson();
  for (const bool is_demo : {true, false}) {
    std::optional<ScopedTempDir> ws;
    if (!is_demo) ws.emplace(MakeWorkspace());
    Options opts;
    opts.demo = is_demo;
    opts.robot_dir = ws ? ws->path() : fs::path{};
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

  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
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
}

// REQ-DEV-14
TEST(AutoApiExtendedTest, RoutineEvaluateTimelineDiscontinuitiesAndOverrides) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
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
}

// REQ-SAFE-35
TEST(AutoApiExtendedTest, LoopbackBinaryRoutesAllNewPostEndpointsAnd409) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path bin = ResolveTestRunfile("TALOS_AUTO_BUILDER");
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
      SendLoopbackHttp(
          port,
          {.method = "POST",
           .target = "/api/path/delete",
           .body =
               json{{"file_path", "trajectories/http_imp2.path.json"}}.dump(),
           .extra_headers = "Origin: http://evil.example\r\n"})
          .status,
      403);
  EXPECT_EQ(
      SendLoopbackHttp(
          port, {.method = "POST",
                 .target = "/api/routine/save",
                 .body = json{{"name", "x"}, {"steps", {"wait 0.2"}}}.dump(),
                 .content_type = "text/plain"})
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
}

// REQ-SAFE-35, REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest,
     RoutineDottedNamesRejectedControlCharsEscapedAndStepsCanonicalized) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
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
}

// REQ-DEV-13, REQ-DEV-14
TEST(AutoApiExtendedTest, TrajectoriesTableSyncsAcrossPathCrudAndRoutineSave) {
  // 1. Standard layout: autonomous.toml under subsystems/ ->
  // "../trajectories/".
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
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

  // 2. Root-level autonomous.toml with NO initial [trajectories] section:
  // saving a routine referencing `mpcc pickup_run` creates [trajectories] with
  // `"trajectories/pickup_run.path.json"` (matching RebaseTrajectories).
  const ScopedTempDir ws2;
  const fs::path& root2 = ws2.path();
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
  const ScopedTempDir tmp_dir;
  const fs::path& tmp_root = tmp_dir.path();
  WriteTextFile(tmp_root / "fields/2026.png", "\x89PNG\r\n\x1a\n");
  const Response png_resp = StaticFile(tmp_root, "/fields/2026.png");
  EXPECT_EQ(png_resp.status, 200);
  EXPECT_EQ(png_resp.content_type, "image/png");
}

// REQ-DEV-14, REQ-SAFE-35
TEST(AutoApiExtendedTest, DynamicAutonomousPeriodBudgetFromConfig) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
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
}

// REQ-SAFE-35: abrupt peer TCP RST during /api/robot/manifest fetch and early
// client disconnect never kill auto_builder with SIGPIPE; manifest returns a
// graceful JSON error and the server stays alive for subsequent API calls.
TEST(AutoApiExtendedTest, ManifestPeerResetAndClientAbortNeverKillServer) {
  // Local loopback listener that accepts `expected_conns` connections and
  // immediately resets each with SO_LINGER{1, 0} without reading.
  const int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  ASSERT_GE(listen_fd, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  socklen_t len = sizeof(addr);
  ASSERT_EQ(::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)),
            0);
  ASSERT_EQ(::getsockname(listen_fd, reinterpret_cast<sockaddr*>(&addr), &len),
            0);
  ASSERT_EQ(::listen(listen_fd, 8), 0);
  const std::uint16_t rst_port = ntohs(addr.sin_port);
  const std::string rst_target = "127.0.0.1:" + std::to_string(rst_port);

  std::atomic<bool> stop_accept{false};
  std::thread rst_thread([listen_fd, &stop_accept]() {
    while (!stop_accept.load(std::memory_order_acquire)) {
      const int client = ::accept(listen_fd, nullptr, nullptr);
      if (client < 0) break;
      const linger rst{1, 0};
      (void)::setsockopt(client, SOL_SOCKET, SO_LINGER, &rst, sizeof(rst));
      ::close(client);
    }
  });

  // 1. Direct FetchRobotManifestRaw survives abrupt peer reset cleanly.
  for (int i = 0; i < 4; ++i) {
    const RawManifestFetch fetched = FetchRobotManifestRaw(rst_target, 1500);
    EXPECT_FALSE(fetched.ok);
    EXPECT_FALSE(fetched.error.empty());
  }

  // 2. Live auto_builder binary survives manifest peer resets and an aborted
  //    client socket, returning graceful JSON error and remaining healthy.
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path bin = ResolveTestRunfile("TALOS_AUTO_BUILDER");
  ASSERT_FALSE(bin.empty());
  ScopedServerProcess server;
  ASSERT_TRUE(server.Start(
      {.args = {bin.string(), "--robot-dir", ws.path().string(), "--port", "0"},
       .set_env = TestRunfilesEnvVars()}))
      << server.listening_line();
  const std::uint16_t port = server.port();

  for (int i = 0; i < 4; ++i) {
    const HttpReply rep =
        SendHttp(port, "GET", "/api/robot/manifest?target=" + rst_target);
    ASSERT_EQ(rep.status, 200) << rep.body;
    const json body = json::parse(rep.body);
    EXPECT_FALSE(body["ok"].get<bool>());
    EXPECT_FALSE(body["error"].get<std::string>().empty());
  }

  // Abruptly reset a client socket right after sending GET /api/project.
  const int raw_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  ASSERT_GE(raw_fd, 0);
  sockaddr_in srv{};
  srv.sin_family = AF_INET;
  srv.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  srv.sin_port = htons(port);
  ASSERT_EQ(::connect(raw_fd, reinterpret_cast<sockaddr*>(&srv), sizeof(srv)),
            0);
  const std::string req =
      "GET /api/project HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port) +
      "\r\nConnection: close\r\n\r\n";
  (void)::send(raw_fd, req.data(), req.size(), 0);
  const linger rst{1, 0};
  (void)::setsockopt(raw_fd, SOL_SOCKET, SO_LINGER, &rst, sizeof(rst));
  ::close(raw_fd);

  const HttpReply healthy = SendHttp(port, "GET", "/api/project");
  EXPECT_EQ(healthy.status, 200) << healthy.body;
  EXPECT_TRUE(json::parse(healthy.body).contains("routines"));

  (void)server.Stop();
  stop_accept.store(true, std::memory_order_release);
  const int wake_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (wake_fd >= 0) {
    (void)::connect(wake_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    ::close(wake_fd);
  }
  rst_thread.join();
  ::close(listen_fd);
}

// REQ-SAFE-35, REQ-DEV-14: BuildUnifiedDiff bounds its LCS DP cell count and
// falls back gracefully to a linear unified diff when inputs exceed the cap.
TEST(AutoApiExtendedTest, BuildUnifiedDiffBoundsLcsAndFallsBackLinearly) {
  // 800 x 800 differing span -> 641,601 DP cells (> 250,000 cap).
  constexpr int kLineCount = 800;
  std::string before;
  std::string after;
  before.reserve(static_cast<std::size_t>(kLineCount) * 16U);
  after.reserve(static_cast<std::size_t>(kLineCount) * 16U);
  for (int i = 0; i < kLineCount; ++i) {
    if (i == 0 || i == kLineCount / 2 || i == kLineCount - 1) {
      before += "old_line_" + std::to_string(i) + "\n";
      after += "new_line_" + std::to_string(i) + "\n";
    } else {
      const std::string shared = "same_line_" + std::to_string(i) + "\n";
      before += shared;
      after += shared;
    }
  }

  const std::string diff =
      internal::BuildUnifiedDiff("subsystems/autonomous.toml", before, after);
  EXPECT_TRUE(diff.starts_with(
      "--- a/subsystems/autonomous.toml\n+++ b/subsystems/autonomous.toml\n"));
  EXPECT_NE(diff.find("@@ "), std::string::npos);
  EXPECT_NE(diff.find("-old_line_0\n+new_line_0\n"), std::string::npos);
  EXPECT_NE(diff.find("-old_line_400\n+new_line_400\n"), std::string::npos);
  EXPECT_NE(diff.find("-old_line_799\n+new_line_799\n"), std::string::npos);
  // Localized linear hunks omit untouched distant interior lines.
  EXPECT_EQ(diff.find("same_line_200"), std::string::npos);

  // Fully distinct unequal-length large inputs (600 vs 650 lines) also produce
  // an exact valid unified diff without OOM.
  std::string big_a;
  std::string big_b;
  for (int i = 0; i < 600; ++i) big_a += "a_" + std::to_string(i) + "\n";
  for (int i = 0; i < 650; ++i) big_b += "b_" + std::to_string(i) + "\n";
  const std::string big_diff =
      internal::BuildUnifiedDiff("subsystems/autonomous.toml", big_a, big_b);
  EXPECT_NE(big_diff.find("@@ -1,600 +1,650 @@\n"), std::string::npos);
  EXPECT_NE(big_diff.find("-a_0\n"), std::string::npos);
  EXPECT_NE(big_diff.find("+b_649\n"), std::string::npos);
}

// REQ-DEV-13, REQ-DEV-14: Path and routine evaluation compute exact oriented
// rectangular robot-to-circle obstacle clearance and honor `robot_footprint`
// length/width overrides independently while rejecting malformed dimensions.
TEST(AutoApiExtendedTest, RectangularFootprintObstacleClearanceAndOverride) {
  Options demo_opts;
  demo_opts.demo = true;
  AutoApi api(demo_opts);

  auto make_line_spec = [](double heading_rad) {
    return json{
        {"version", 1},
        {"name", "side_pass"},
        {"sample_spacing_m", 0.05},
        {"default_corridor_m", 0.3},
        {"default_max_speed_mps", 3.0},
        {"default_max_accel_mps2", 3.0},
        {"waypoints", json::array({
                          {{"x_m", 2.0},
                           {"y_m", 4.0},
                           {"heading_rad", heading_rad},
                           {"stop", true}},
                          {{"x_m", 6.0},
                           {"y_m", 4.0},
                           {"heading_rad", heading_rad},
                           {"stop", true}},
                      })},
        {"zones", json::array()},
        {"obstacles", json::array({{{"name", "side_post"},
                                    {"x_m", 4.0},
                                    {"y_m", 5.0},
                                    {"radius_m", 0.4}}})},
        {"events", json::array()},
    };
  };
  auto eval_fp = [&](double heading_rad, const json& fp) {
    return json::parse(api
                           .PostEvaluate(json{
                               {"spec", make_line_spec(heading_rad)},
                               {"alliance", "blue"},
                               {"robot_footprint",
                                fp}}.dump())
                           .body);
  };

  // Heading 0 (+X): long-narrow (1.40 x 0.60 m) has 0.30 m side clearance.
  const json long_narrow = eval_fp(0.0, {{"length_m", 1.4}, {"width_m", 0.6}});
  ASSERT_TRUE(long_narrow["ok"].get<bool>()) << long_narrow.dump();
  EXPECT_NEAR(long_narrow["obstacles"][0]["min_clearance_m"].get<double>(), 0.3,
              1e-3);
  EXPECT_FALSE(long_narrow["obstacles"][0]["collided"].get<bool>());
  EXPECT_DOUBLE_EQ(long_narrow["robot_footprint"]["length_m"].get<double>(),
                   1.4);
  EXPECT_DOUBLE_EQ(long_narrow["robot_footprint"]["width_m"].get<double>(),
                   0.6);

  // Widening width to 1.40 m (0.60 x 1.40 m) causes a -0.10 m side collision.
  const json short_wide = eval_fp(0.0, {{"length_m", 0.6}, {"width_m", 1.4}});
  ASSERT_TRUE(short_wide["ok"].get<bool>()) << short_wide.dump();
  EXPECT_NEAR(short_wide["obstacles"][0]["min_clearance_m"].get<double>(), -0.1,
              1e-3);
  EXPECT_TRUE(short_wide["obstacles"][0]["collided"].get<bool>());
  bool saw_collision = false;
  for (const auto& w : short_wide["warnings"]) {
    if (w["kind"] == "obstacle_collision") {
      saw_collision = true;
      // Front bumper reaches x=4.0 at s=2.0-0.3=1.7 m; side edge holds -0.10 m
      // clearance across s in [1.7, 2.3] m.
      EXPECT_GE(w["s_m"].get<double>(), 1.65);
      EXPECT_LE(w["s_m"].get<double>(), 2.35);
    }
  }
  EXPECT_TRUE(saw_collision) << short_wide["warnings"].dump();

  // Rotating heading to +pi/2 turns the 1.40 m length toward the side post.
  const json rotated =
      eval_fp(0.5 * std::numbers::pi, {{"length_m", 1.4}, {"width_m", 0.6}});
  ASSERT_TRUE(rotated["ok"].get<bool>()) << rotated.dump();
  EXPECT_NEAR(rotated["obstacles"][0]["min_clearance_m"].get<double>(), -0.1,
              1e-3);
  EXPECT_TRUE(rotated["obstacles"][0]["collided"].get<bool>());

  // Invalid `robot_footprint` overrides are rejected cleanly.
  for (const json& bad_fp :
       {json(42), json{{"length_m", 0.0}}, json{{"width_m", -0.5}},
        json{{"length_m", "wide"}}}) {
    EXPECT_FALSE(eval_fp(0.0, bad_fp)["ok"].get<bool>()) << bad_fp.dump();
  }

  // Routine evaluation applies `robot_footprint` override and rejects invalid.
  const auto eval_routine_fp = [&](const json& fp) {
    return api.PostRoutineEvaluate(
        json{{"name", "side_check"},
             {"steps", json::array({"mpcc side_pass"})},
             {"alliance", "blue"},
             {"robot_footprint", fp},
             {"path_overrides", {{"side_pass", make_line_spec(0.0)}}}}
            .dump());
  };
  const json rt_clear =
      json::parse(eval_routine_fp({{"length_m", 1.4}, {"width_m", 0.6}}).body);
  ASSERT_TRUE(rt_clear["ok"].get<bool>()) << rt_clear.dump();
  EXPECT_TRUE(rt_clear["warnings"].empty()) << rt_clear["warnings"].dump();

  const json rt_hit =
      json::parse(eval_routine_fp({{"length_m", 0.6}, {"width_m", 1.4}}).body);
  ASSERT_TRUE(rt_hit["ok"].get<bool>()) << rt_hit.dump();
  ASSERT_FALSE(rt_hit["warnings"].empty());
  EXPECT_EQ(rt_hit["warnings"][0]["kind"], "obstacle_collision");
  EXPECT_EQ(eval_routine_fp({{"width_m", -1.0}}).status, 400);
}

}  // namespace
}  // namespace studio::auto_builder
