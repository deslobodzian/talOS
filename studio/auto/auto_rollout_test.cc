// Unit and loopback HTTP tests for //studio/auto:auto_builder covering
// `[field] keepouts` discovery (`REQ-DEV-51`), exact oriented-bumper wall and
// perimeter clearance across both alliances (`REQ-DEV-57`), per-sample
// asymmetric corridor widths, spatial gates save/load & traversals, and
// closed-loop MPCC `/api/rollout` (`REQ-CONTRACT-29`, `REQ-DEV-15`,
// `REQ-SAFE-35`).

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <string>
#include <string_view>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_test_util.h"
#include "studio/http/loopback_test_util.h"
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

constexpr double kPi = std::numbers::pi;
constexpr double kQuarterPi = 0.25 * std::numbers::pi;

void WriteKeepoutsWorkspace(const fs::path& root,
                            std::string_view keepouts_toml,
                            std::string_view extra_auto_params = "") {
  const fs::path cfg = root / "main_processor" / "configuration";
  WriteTextFile(cfg / "field_keepouts.toml", std::string(keepouts_toml));
  std::string robot_toml = ReadTextFile(cfg / "robot.toml");
  const std::string field_needle = "[field]\nlength_m = 16.5\nwidth_m = 8.2\n";
  const std::size_t pos = robot_toml.find(field_needle);
  ASSERT_NE(pos, std::string::npos);
  robot_toml.replace(pos, field_needle.size(),
                     "[field]\nlength_m = 16.5\nwidth_m = 8.2\n"
                     "keepouts = \"field_keepouts.toml\"\n");
  WriteTextFile(cfg / "robot.toml", robot_toml);

  if (!extra_auto_params.empty()) {
    std::string auto_toml =
        ReadTextFile(cfg / "subsystems" / "autonomous.toml");
    const std::string period_needle = "period_us = 20000\n";
    const std::size_t apos = auto_toml.find(period_needle);
    ASSERT_NE(apos, std::string::npos);
    auto_toml.insert(apos + period_needle.size(),
                     std::string(extra_auto_params));
    WriteTextFile(cfg / "subsystems" / "autonomous.toml", auto_toml);
  }
}

json MakeLineSpec(double x0_m, double y0_m, double x1_m, double y1_m,
                  double heading_rad = 0.0, double sample_spacing_m = 0.05) {
  return {
      {"version", 2},
      {"name", "line_test"},
      {"sample_spacing_m", sample_spacing_m},
      {"default_corridor_m", 0.35},
      {"default_max_speed_mps", 3.0},
      {"default_max_accel_mps2", 3.5},
      {"waypoints", json::array({
                        {{"x_m", x0_m},
                         {"y_m", y0_m},
                         {"heading_rad", heading_rad},
                         {"stop", true}},
                        {{"x_m", x1_m},
                         {"y_m", y1_m},
                         {"heading_rad", heading_rad},
                         {"stop", true}},
                    })},
      {"zones", json::array()},
      {"obstacles", json::array()},
      {"events", json::array()},
      {"gates", json::array()},
  };
}

// REQ-DEV-51, REQ-CONTRACT-29
TEST(AutoRolloutTest, ProjectExposesFieldKeepoutsAndAutoDriveLimits) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  WriteKeepoutsWorkspace(
      ws.path(),
      "[[keepout]]\n"
      "name = \"west_barrier\"\n"
      "kind = \"box\"\n"
      "x_min_m = -4.25\n"
      "x_max_m = -3.25\n"
      "y_min_m = -2.1\n"
      "y_max_m = -1.1\n\n"
      "[[keepout]]\n"
      "name = \"angled_diverter\"\n"
      "kind = \"box\"\n"
      "x_m = 0.0\n"
      "y_m = 0.0\n"
      "length_m = 1.6\n"
      "width_m = 0.4\n"
      "yaw_rad = 0.7853981633974483\n\n"
      "[[keepout]]\n"
      "name = \"l_partition\"\n"
      "kind = \"polygon\"\n"
      "vertices = [[1.75, -3.1], [3.75, -3.1], [3.75, -2.1], [2.75, -2.1], "
      "[2.75, -1.1], [1.75, -1.1]]\n",
      "max_linear_mps = 3.2\n"
      "max_linear_accel_mps2 = 4.5\n"
      "max_angular_radps = 5.0\n"
      "max_angular_accel_radps2 = 10.0\n"
      "position_tolerance_m = 0.08\n"
      "yaw_tolerance_rad = 0.04\n"
      "delay_compensation_s = 0.02\n"
      "velocity_lag_compensation_s = 0.03\n");

  Options opts;
  opts.robot_dir = ws.path();
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);

  const Response proj_res = api.GetProject();
  ASSERT_EQ(proj_res.status, 200);
  const json proj = json::parse(proj_res.body);

  ASSERT_TRUE(proj.contains("field_keepouts"));
  const json& kos = proj["field_keepouts"];
  ASSERT_EQ(kos.size(), 3U);

  EXPECT_EQ(kos[0]["name"], "west_barrier");
  EXPECT_EQ(kos[0]["kind"], "box");
  EXPECT_DOUBLE_EQ(kos[0]["x_m"].get<double>(), -3.75);
  EXPECT_DOUBLE_EQ(kos[0]["y_m"].get<double>(), -1.6);
  EXPECT_DOUBLE_EQ(kos[0]["length_m"].get<double>(), 1.0);
  EXPECT_DOUBLE_EQ(kos[0]["width_m"].get<double>(), 1.0);
  EXPECT_DOUBLE_EQ(kos[0]["yaw_rad"].get<double>(), 0.0);

  EXPECT_EQ(kos[1]["name"], "angled_diverter");
  EXPECT_EQ(kos[1]["kind"], "box");
  EXPECT_DOUBLE_EQ(kos[1]["x_m"].get<double>(), 0.0);
  EXPECT_DOUBLE_EQ(kos[1]["y_m"].get<double>(), 0.0);
  EXPECT_DOUBLE_EQ(kos[1]["length_m"].get<double>(), 1.6);
  EXPECT_DOUBLE_EQ(kos[1]["width_m"].get<double>(), 0.4);
  EXPECT_NEAR(kos[1]["yaw_rad"].get<double>(), kQuarterPi, 1e-9);

  EXPECT_EQ(kos[2]["name"], "l_partition");
  EXPECT_EQ(kos[2]["kind"], "polygon");
  ASSERT_EQ(kos[2]["vertices"].size(), 6U);
  EXPECT_DOUBLE_EQ(kos[2]["vertices"][0][0].get<double>(), 1.75);
  EXPECT_DOUBLE_EQ(kos[2]["vertices"][0][1].get<double>(), -3.1);

  ASSERT_TRUE(proj.contains("auto_drive_limits"));
  const json& lim = proj["auto_drive_limits"];
  EXPECT_DOUBLE_EQ(lim["max_linear_mps"].get<double>(), 3.2);
  EXPECT_DOUBLE_EQ(lim["max_linear_accel_mps2"].get<double>(), 4.5);
  EXPECT_DOUBLE_EQ(lim["max_angular_radps"].get<double>(), 5.0);
  EXPECT_DOUBLE_EQ(lim["max_angular_accel_radps2"].get<double>(), 10.0);
  EXPECT_DOUBLE_EQ(lim["position_tolerance_m"].get<double>(), 0.08);
  EXPECT_DOUBLE_EQ(lim["yaw_tolerance_rad"].get<double>(), 0.04);
  EXPECT_DOUBLE_EQ(lim["period_s"].get<double>(), 0.02);
  EXPECT_DOUBLE_EQ(lim["delay_compensation_s"].get<double>(), 0.02);
  EXPECT_DOUBLE_EQ(lim["velocity_lag_compensation_s"].get<double>(), 0.03);
  EXPECT_EQ(proj["config_sha256"].get<std::string>().size(), 64U);
}

// REQ-DEV-15, REQ-CONTRACT-29
TEST(AutoRolloutTest, EvaluateEmitsPerSampleCorridorWidthsAndGateTraversals) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);

  json spec = MakeLineSpec(-6.25, -0.1, 0.75, -0.1, 0.0, 0.05);
  spec["default_corridor_m"] = 0.40;
  spec["zones"] = json::array({
      {{"name", "tight_zone"},
       {"s_start_m", 0.5},
       {"s_end_m", 1.5},
       {"corridor_m", 0.14}},
  });
  spec["gates"] = json::array({
      {{"name", "narrow_lane"},
       {"entry_x_m", -3.75},
       {"entry_y_m", -0.1},
       {"exit_x_m", -1.75},
       {"exit_y_m", -0.1},
       {"corridor_left_m", 0.08},
       {"corridor_right_m", 0.30},
       {"allowed_headings_rad", json::array({0.0, kPi})},
       {"heading_tolerance_rad", 0.06},
       {"max_linear_mps", 1.8},
       {"pre_entry_align_m", 0.5}},
  });

  const json blue = json::parse(
      api.PostEvaluate(json{{"spec", spec}, {"alliance", "blue"}}.dump()).body);
  ASSERT_TRUE(blue["ok"].get<bool>()) << blue.dump();
  ASSERT_TRUE(blue.contains("gate_traversals"));
  ASSERT_EQ(blue["gate_traversals"].size(), 1U);
  const json& gt = blue["gate_traversals"][0];
  EXPECT_EQ(gt["gate_index"].get<std::size_t>(), 0U);
  EXPECT_EQ(gt["name"], "narrow_lane");
  EXPECT_TRUE(gt["forward"].get<bool>());
  EXPECT_NEAR(gt["s_enter_m"].get<double>(), 2.5, 0.1);
  EXPECT_NEAR(gt["s_exit_m"].get<double>(), 4.5, 0.1);
  EXPECT_NEAR(gt["selected_heading_rad"].get<double>(), 0.0, 1e-6);

  bool saw_zone_corridor = false;
  bool saw_blue_asymmetric_gate = false;
  for (const json& s : blue["samples"]) {
    ASSERT_TRUE(s.contains("corridor_left_m"));
    ASSERT_TRUE(s.contains("corridor_right_m"));
    const double s_m = s["s_m"].get<double>();
    const double cl = s["corridor_left_m"].get<double>();
    const double cr = s["corridor_right_m"].get<double>();
    if (s_m >= 0.7 && s_m <= 1.3) {
      EXPECT_NEAR(cl, 0.14, 1e-6);
      EXPECT_NEAR(cr, 0.14, 1e-6);
      saw_zone_corridor = true;
    }
    if (s_m >= 2.8 && s_m <= 4.2) {
      EXPECT_NEAR(cl, 0.08, 1e-6);
      EXPECT_NEAR(cr, 0.30, 1e-6);
      saw_blue_asymmetric_gate = true;
    }
  }
  EXPECT_TRUE(saw_zone_corridor);
  EXPECT_TRUE(saw_blue_asymmetric_gate);

  // Under kMirror, left/right asymmetric corridor walls swap on Red.
  const json red_mirror = json::parse(
      api.PostEvaluate(
             json{{"spec", spec}, {"alliance", "red"}, {"flip", "mirror"}}
                 .dump())
          .body);
  ASSERT_TRUE(red_mirror["ok"].get<bool>()) << red_mirror.dump();
  ASSERT_EQ(red_mirror["gate_traversals"].size(), 1U);
  bool saw_swapped_gate = false;
  for (const json& s : red_mirror["samples"]) {
    const double s_m = s["s_m"].get<double>();
    if (s_m >= 2.8 && s_m <= 4.2) {
      EXPECT_NEAR(s["corridor_left_m"].get<double>(), 0.30, 1e-6);
      EXPECT_NEAR(s["corridor_right_m"].get<double>(), 0.08, 1e-6);
      saw_swapped_gate = true;
    }
  }
  EXPECT_TRUE(saw_swapped_gate);
}

// REQ-DEV-57
TEST(AutoRolloutTest,
     EvaluateWallClearanceCollisionLowMarginOrientedBumperAndBothAlliances) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  // west_barrier: x in [-4.25, -3.25], y in [-2.1, -1.1]
  // angled_diverter: center (-0.25, 1.4), 2.0 x 0.4 m tilted +45 deg
  // red_only_wall: x in [3.75, 4.75], y in [-0.6, 0.4] (asymmetric Red-side)
  WriteKeepoutsWorkspace(ws.path(),
                         "[[keepout]]\n"
                         "name = \"west_barrier\"\n"
                         "kind = \"box\"\n"
                         "x_min_m = -4.25\n"
                         "x_max_m = -3.25\n"
                         "y_min_m = -2.1\n"
                         "y_max_m = -1.1\n\n"
                         "[[keepout]]\n"
                         "name = \"angled_diverter\"\n"
                         "kind = \"box\"\n"
                         "x_m = -0.25\n"
                         "y_m = 1.4\n"
                         "length_m = 2.0\n"
                         "width_m = 0.4\n"
                         "yaw_rad = 0.7853981633974483\n\n"
                         "[[keepout]]\n"
                         "name = \"red_only_wall\"\n"
                         "kind = \"box\"\n"
                         "x_min_m = 3.75\n"
                         "x_max_m = 4.75\n"
                         "y_min_m = -0.6\n"
                         "y_max_m = 0.4\n");

  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);

  // 1. 40 cm wall intrusion: 0.80 x 0.80 m bumper at y = -1.10 m overlaps
  //    west_barrier (y_max = -1.1) by exactly 0.40 m -> wall_collision.
  const json hit_spec = MakeLineSpec(-5.25, -1.1, -2.25, -1.1, 0.0);
  const json hit_eval =
      json::parse(api.PostEvaluate(json{{"spec", hit_spec},
                                        {"alliance", "blue"},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(hit_eval["ok"].get<bool>()) << hit_eval.dump();
  const json& hit_wc = hit_eval["wall_clearance"];
  EXPECT_TRUE(hit_wc["collided"].get<bool>());
  EXPECT_TRUE(hit_wc["below_margin"].get<bool>());
  EXPECT_NEAR(hit_wc["min_clearance_m"].get<double>(), -0.40, 1e-3);
  EXPECT_DOUBLE_EQ(hit_wc["margin_m"].get<double>(), 0.05);
  EXPECT_EQ(hit_wc["structure_name"], "west_barrier");
  const std::size_t hit_worst_idx =
      hit_wc["worst_sample_index"].get<std::size_t>();
  ASSERT_LT(hit_worst_idx, hit_eval["samples"].size());
  ASSERT_FALSE(hit_wc["low_clearance_spans"].empty());
  EXPECT_TRUE(hit_wc["low_clearance_spans"][0]["collided"].get<bool>());
  EXPECT_EQ(hit_wc["low_clearance_spans"][0]["structure_name"], "west_barrier");
  bool saw_wall_collision = false;
  for (const json& w : hit_eval["warnings"]) {
    if (w["kind"] == "wall_collision" &&
        w["structure_name"] == "west_barrier") {
      saw_wall_collision = true;
      EXPECT_NEAR(w["clearance_m"].get<double>(), -0.40, 1e-3);
    }
  }
  EXPECT_TRUE(saw_wall_collision) << hit_eval["warnings"].dump();

  // 2. Tight clearance < 5 cm: y = -0.67 m with 0.80 m wide bumper ->
  //    clearance = -0.67 - 0.40 + 1.10 = 0.03 m -> wall_low_clearance.
  const json tight_spec = MakeLineSpec(-5.25, -0.67, -2.25, -0.67, 0.0);
  const json tight_eval =
      json::parse(api.PostEvaluate(json{{"spec", tight_spec},
                                        {"alliance", "blue"},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(tight_eval["ok"].get<bool>()) << tight_eval.dump();
  const json& tight_wc = tight_eval["wall_clearance"];
  EXPECT_FALSE(tight_wc["collided"].get<bool>());
  EXPECT_TRUE(tight_wc["below_margin"].get<bool>());
  EXPECT_NEAR(tight_wc["min_clearance_m"].get<double>(), 0.03, 1e-3);
  EXPECT_EQ(tight_wc["structure_name"], "west_barrier");
  bool saw_low_clearance = false;
  bool saw_active_collision = false;
  for (const json& w : tight_eval["warnings"]) {
    if (w["kind"] == "wall_low_clearance" &&
        w["structure_name"] == "west_barrier") {
      saw_low_clearance = true;
    }
    if (w["kind"] == "wall_collision" && !w.value("opposite_alliance", false)) {
      saw_active_collision = true;
    }
  }
  EXPECT_TRUE(saw_low_clearance) << tight_eval["warnings"].dump();
  EXPECT_FALSE(saw_active_collision);

  // Lowering clearance_margin_m to 0.02 clears below_margin for 0.03 m gap.
  const json tight_relaxed =
      json::parse(api.PostEvaluate(json{{"spec", tight_spec},
                                        {"alliance", "blue"},
                                        {"clearance_margin_m", 0.02},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(tight_relaxed["ok"].get<bool>());
  EXPECT_FALSE(tight_relaxed["wall_clearance"]["below_margin"].get<bool>());
  EXPECT_DOUBLE_EQ(tight_relaxed["wall_clearance"]["margin_m"].get<double>(),
                   0.02);

  // 3. Oriented-rectangle clear pass where AABB would falsely collide:
  //    angled_diverter sits at (-0.25, 1.4) with width 0.4 m tilted +45 deg
  //    (normal = (-sin 45, cos 45)). A 1.40 x 0.40 m bumper also at +45 deg
  //    offset by d = 0.50 m along that normal has exact clearance
  //    0.50 - 0.20 - 0.20 = 0.10 m, whereas both AABBs overlap deeply.
  const double offset_d = 0.50;
  const double nx = -std::sin(kQuarterPi);
  const double ny = std::cos(kQuarterPi);
  const double tx = std::cos(kQuarterPi);
  const double ty = std::sin(kQuarterPi);
  const double cx = -0.25 + offset_d * nx;
  const double cy = 1.4 + offset_d * ny;
  const json angled_spec = MakeLineSpec(
      cx - 0.6 * tx, cy - 0.6 * ty, cx + 0.6 * tx, cy + 0.6 * ty, kQuarterPi);
  const json angled_eval =
      json::parse(api.PostEvaluate(json{{"spec", angled_spec},
                                        {"alliance", "blue"},
                                        {"robot_footprint",
                                         {{"length_m", 1.4}, {"width_m", 0.4}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(angled_eval["ok"].get<bool>()) << angled_eval.dump();
  EXPECT_FALSE(angled_eval["wall_clearance"]["collided"].get<bool>());
  EXPECT_FALSE(angled_eval["wall_clearance"]["below_margin"].get<bool>());
  EXPECT_NEAR(angled_eval["wall_clearance"]["min_clearance_m"].get<double>(),
              0.10, 1e-3);

  // 4. Both alliances checked: Blue path at x in [-5.25, -3.25], y = 0.1 is
  // clear
  //    of all Blue-side structures, but under kRotate lands at
  //    x in [3.25, 5.25], y = -0.1 and collides with red_only_wall!
  const json asym_spec = MakeLineSpec(-5.25, 0.1, -3.25, 0.1, 0.0);
  const json asym_eval =
      json::parse(api.PostEvaluate(json{{"spec", asym_spec},
                                        {"alliance", "blue"},
                                        {"flip", "rotate"},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(asym_eval["ok"].get<bool>()) << asym_eval.dump();
  const json& asym_wc = asym_eval["wall_clearance"];
  EXPECT_FALSE(asym_wc["collided"].get<bool>());
  EXPECT_FALSE(asym_wc["alliance_checks"]["blue"]["collided"].get<bool>());
  EXPECT_TRUE(asym_wc["alliance_checks"]["red"]["collided"].get<bool>());
  EXPECT_EQ(asym_wc["alliance_checks"]["red"]["structure_name"],
            "red_only_wall");
  bool saw_opp_warning = false;
  for (const json& w : asym_eval["warnings"]) {
    if (w["kind"] == "wall_collision" && w.value("opposite_alliance", false) &&
        w["alliance"] == "red" && w["structure_name"] == "red_only_wall") {
      saw_opp_warning = true;
    }
  }
  EXPECT_TRUE(saw_opp_warning) << asym_eval["warnings"].dump();

  // 5. Field perimeter check: path at y = -3.85 m with 0.80 m wide bumper
  //    intrudes 0.15 m past field_perimeter_y_min.
  const json perim_spec = MakeLineSpec(-6.25, -3.85, -4.75, -3.85, 0.0);
  const json perim_eval =
      json::parse(api.PostEvaluate(json{{"spec", perim_spec},
                                        {"alliance", "blue"},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(perim_eval["ok"].get<bool>());
  EXPECT_TRUE(perim_eval["wall_clearance"]["collided"].get<bool>());
  EXPECT_EQ(perim_eval["wall_clearance"]["structure_name"],
            "field_perimeter_y_min");
  EXPECT_NEAR(perim_eval["wall_clearance"]["min_clearance_m"].get<double>(),
              -0.15, 1e-3);
}

// REQ-CONTRACT-29, REQ-DEV-57
TEST(AutoRolloutTest, RolloutClosedLoopMpccWithLagWallClearanceAndTickBound) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  WriteKeepoutsWorkspace(ws.path(),
                         "[[keepout]]\n"
                         "name = \"center_wall\"\n"
                         "kind = \"box\"\n"
                         "x_min_m = -4.25\n"
                         "x_max_m = -3.25\n"
                         "y_min_m = -2.1\n"
                         "y_max_m = -1.1\n\n"
                         "[[keepout]]\n"
                         "name = \"red_only_box\"\n"
                         "kind = \"box\"\n"
                         "x_min_m = 3.75\n"
                         "x_max_m = 4.75\n"
                         "y_min_m = -0.5\n"
                         "y_max_m = 0.5\n",
                         "max_linear_mps = 3.0\n"
                         "max_linear_accel_mps2 = 4.0\n");

  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);

  // 1. Default rollout (velocity_lag_s = 0.03, delay_s = 0.0) finishes cleanly.
  const json clear_spec = MakeLineSpec(-6.25, 1.4, -2.25, 1.4, 0.0);
  const Response rollout_res = api.PostRollout(json{
      {"spec", clear_spec},
      {"alliance", "blue"},
      {"robot_footprint",
       {{"length_m", 0.8}, {"width_m", 0.8}}}}.dump());
  ASSERT_EQ(rollout_res.status, 200) << rollout_res.body;
  const json ro = json::parse(rollout_res.body);
  ASSERT_TRUE(ro["ok"].get<bool>()) << ro.dump();
  EXPECT_TRUE(ro["finished"].get<bool>());
  EXPECT_FALSE(ro["any_fallback"].get<bool>());
  EXPECT_GT(ro["duration_s"].get<double>(), 1.0);
  EXPECT_GT(ro["ticks"].get<int>(), 20);
  EXPECT_GT(ro["max_linear_speed_mps"].get<double>(), 1.0);
  EXPECT_LT(ro["final_pos_err_m"].get<double>(), 0.12);
  EXPECT_LT(ro["final_yaw_err_rad"].get<double>(), 0.08);
  EXPECT_DOUBLE_EQ(ro["delay_s"].get<double>(), 0.0);
  EXPECT_DOUBLE_EQ(ro["velocity_lag_s"].get<double>(), 0.03);
  EXPECT_TRUE(ro["lag_is_assumption"].get<bool>());
  ASSERT_FALSE(ro["samples"].empty());
  const json& s0 = ro["samples"][0];
  for (const char* key :
       {"t_s", "x_m", "y_m", "heading_rad", "vx_mps", "vy_mps", "omega_radps",
        "progress_s_m", "contour_error_m", "heading_error_rad", "clearance_m",
        "collided", "below_margin"}) {
    EXPECT_TRUE(s0.contains(key)) << "missing key " << key;
  }
  EXPECT_FALSE(ro["wall_clearance"]["collided"].get<bool>());
  EXPECT_FALSE(
      ro["wall_clearance"]["alliance_checks"]["blue"]["collided"].get<bool>());
  EXPECT_FALSE(
      ro["wall_clearance"]["alliance_checks"]["red"]["collided"].get<bool>());

  // 2. Rollout detects active-alliance and opposite-alliance wall collisions.
  const json hit_spec = MakeLineSpec(-5.25, -1.1, -2.25, -1.1, 0.0);
  const json ro_hit =
      json::parse(api.PostRollout(json{{"spec", hit_spec},
                                       {"alliance", "blue"},
                                       {"velocity_lag_s", 0.05},
                                       {"delay_s", 0.02},
                                       {"robot_footprint",
                                        {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                      .dump())
                      .body);
  ASSERT_TRUE(ro_hit["ok"].get<bool>()) << ro_hit.dump();
  EXPECT_DOUBLE_EQ(ro_hit["velocity_lag_s"].get<double>(), 0.05);
  EXPECT_DOUBLE_EQ(ro_hit["delay_s"].get<double>(), 0.02);
  EXPECT_TRUE(ro_hit["wall_clearance"]["collided"].get<bool>());
  EXPECT_EQ(ro_hit["wall_clearance"]["structure_name"], "center_wall");
  bool saw_rollout_collision = false;
  for (const json& w : ro_hit["warnings"]) {
    if (w["kind"] == "rollout_wall_collision" &&
        w["structure_name"] == "center_wall") {
      saw_rollout_collision = true;
    }
  }
  EXPECT_TRUE(saw_rollout_collision) << ro_hit["warnings"].dump();

  // Opposite-alliance-only rollout collision check.
  const json opp_spec = MakeLineSpec(-5.25, 0.0, -3.25, 0.0, 0.0);
  const json ro_opp =
      json::parse(api.PostRollout(json{{"spec", opp_spec},
                                       {"alliance", "blue"},
                                       {"flip", "rotate"},
                                       {"robot_footprint",
                                        {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                      .dump())
                      .body);
  ASSERT_TRUE(ro_opp["ok"].get<bool>()) << ro_opp.dump();
  EXPECT_FALSE(ro_opp["wall_clearance"]["collided"].get<bool>());
  EXPECT_TRUE(ro_opp["wall_clearance"]["alliance_checks"]["red"]["collided"]
                  .get<bool>());
  bool saw_opp_rollout_warn = false;
  for (const json& w : ro_opp["warnings"]) {
    if (w["kind"] == "rollout_wall_collision" &&
        w.value("opposite_alliance", false) && w["alliance"] == "red") {
      saw_opp_rollout_warn = true;
    }
  }
  EXPECT_TRUE(saw_opp_rollout_warn) << ro_opp["warnings"].dump();

  // 3. Bounding max_ticks stops rollout early and emits rollout_did_not_finish.
  const json ro_short = json::parse(
      api.PostRollout(
             json{{"spec", clear_spec}, {"alliance", "blue"}, {"max_ticks", 10}}
                 .dump())
          .body);
  ASSERT_TRUE(ro_short["ok"].get<bool>()) << ro_short.dump();
  EXPECT_FALSE(ro_short["finished"].get<bool>());
  EXPECT_EQ(ro_short["ticks"].get<int>(), 10);
  bool saw_dnf = false;
  for (const json& w : ro_short["warnings"]) {
    if (w["kind"] == "rollout_did_not_finish") saw_dnf = true;
  }
  EXPECT_TRUE(saw_dnf) << ro_short["warnings"].dump();

  // 4. POST /api/evaluate with include_rollout: true matches POST /api/rollout.
  const json eval_with_ro = json::parse(
      api
          .PostEvaluate(json{
              {"spec", clear_spec},
              {"alliance", "blue"},
              {"include_rollout", true},
              {"rollout_options", {{"velocity_lag_s", 0.03}, {"delay_s", 0.0}}},
              {"robot_footprint", {{"length_m", 0.8}, {"width_m", 0.8}}}}
                            .dump())
          .body);
  ASSERT_TRUE(eval_with_ro["ok"].get<bool>()) << eval_with_ro.dump();
  ASSERT_TRUE(eval_with_ro.contains("rollout"));
  EXPECT_DOUBLE_EQ(eval_with_ro["rollout"]["duration_s"].get<double>(),
                   ro["duration_s"].get<double>());
  EXPECT_EQ(eval_with_ro["rollout"]["ticks"].get<int>(),
            ro["ticks"].get<int>());

  // 5. Subsampling > 1200 rollout samples caps output to <= 1200 while
  //    preserving worst_sample_index pose alignment and in-bounds spans.
  const json long_hit_spec = MakeLineSpec(-6.75, -1.1, 3.25, -1.1, 0.0);
  const json ro_dense =
      json::parse(api.PostRollout(json{{"spec", long_hit_spec},
                                       {"alliance", "blue"},
                                       {"cmd_dt_s", 0.002},
                                       {"max_ticks", 1400},
                                       {"robot_footprint",
                                        {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                      .dump())
                      .body);
  ASSERT_TRUE(ro_dense["ok"].get<bool>()) << ro_dense.dump();
  EXPECT_EQ(ro_dense["ticks"].get<int>(), 1400);
  EXPECT_LE(ro_dense["samples"].size(), 1200U);
  EXPECT_TRUE(ro_dense["wall_clearance"]["collided"].get<bool>());
  const std::size_t widx =
      ro_dense["wall_clearance"]["worst_sample_index"].get<std::size_t>();
  ASSERT_LT(widx, ro_dense["samples"].size());
  EXPECT_NEAR(ro_dense["samples"][widx]["x_m"].get<double>(),
              ro_dense["wall_clearance"]["worst_pose"]["x_m"].get<double>(),
              1e-9);
  EXPECT_NEAR(ro_dense["samples"][widx]["y_m"].get<double>(),
              ro_dense["wall_clearance"]["worst_pose"]["y_m"].get<double>(),
              1e-9);
  ASSERT_FALSE(ro_dense["wall_clearance"]["low_clearance_spans"].empty());
  for (const json& span : ro_dense["wall_clearance"]["low_clearance_spans"]) {
    const std::size_t s0 = span["start_index"].get<std::size_t>();
    const std::size_t sw = span["worst_sample_index"].get<std::size_t>();
    const std::size_t s1 = span["end_index"].get<std::size_t>();
    EXPECT_LE(s0, sw);
    EXPECT_LE(sw, s1);
    EXPECT_LT(s1, ro_dense["samples"].size());
  }

  // Subsampling > 1200 path samples in /api/evaluate preserves worst pose too.
  const json fine_hit_spec = MakeLineSpec(-6.75, -1.1, 2.25, -1.1, 0.0, 0.006);
  const json eval_dense =
      json::parse(api.PostEvaluate(json{{"spec", fine_hit_spec},
                                        {"alliance", "blue"},
                                        {"robot_footprint",
                                         {{"length_m", 0.8}, {"width_m", 0.8}}}}
                                       .dump())
                      .body);
  ASSERT_TRUE(eval_dense["ok"].get<bool>()) << eval_dense.dump();
  EXPECT_LE(eval_dense["samples"].size(), 1200U);
  EXPECT_TRUE(eval_dense["wall_clearance"]["collided"].get<bool>());
  const std::size_t eval_widx =
      eval_dense["wall_clearance"]["worst_sample_index"].get<std::size_t>();
  ASSERT_LT(eval_widx, eval_dense["samples"].size());
  EXPECT_NEAR(eval_dense["samples"][eval_widx]["x_m"].get<double>(),
              eval_dense["wall_clearance"]["worst_pose"]["x_m"].get<double>(),
              1e-9);
  EXPECT_NEAR(eval_dense["samples"][eval_widx]["y_m"].get<double>(),
              eval_dense["wall_clearance"]["worst_pose"]["y_m"].get<double>(),
              1e-9);
}

// REQ-CONTRACT-29, REQ-DEV-57
TEST(AutoRolloutTest, RejectsInvalidRolloutAndEvaluateParametersFailClosed) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);
  const json valid_spec = MakeLineSpec(-6.25, -0.1, -4.25, -0.1, 0.0);

  // Malformed or missing spec on /api/rollout.
  EXPECT_EQ(api.PostRollout("not json").status, 400);
  EXPECT_EQ(api.PostRollout("{}").status, 400);

  // Out-of-bounds or wrong-type options on /api/rollout must fail closed.
  const json bad_rollout_requests[] = {
      {{"spec", valid_spec}, {"max_ticks", 0}},
      {{"spec", valid_spec}, {"max_ticks", -10}},
      {{"spec", valid_spec}, {"max_ticks", 1501}},
      {{"spec", valid_spec}, {"max_ticks", 12.5}},
      {{"spec", valid_spec}, {"max_ticks", "100"}},
      {{"spec", valid_spec}, {"delay_s", -0.01}},
      {{"spec", valid_spec}, {"delay_s", 1.5}},
      {{"spec", valid_spec}, {"delay_s", "zero"}},
      {{"spec", valid_spec}, {"velocity_lag_s", -0.01}},
      {{"spec", valid_spec}, {"velocity_lag_s", 2.5}},
      {{"spec", valid_spec}, {"cmd_dt_s", 0.0}},
      {{"spec", valid_spec}, {"cmd_dt_s", 0.9}},
      {{"spec", valid_spec}, {"clearance_margin_m", -0.05}},
      {{"spec", valid_spec}, {"clearance_margin_m", "tight"}},
      {{"spec", valid_spec}, {"alliance", "green"}},
      {{"spec", valid_spec}, {"flip", "diagonal"}},
      {{"spec", valid_spec}, {"robot_footprint", {{"length_m", -1.0}}}},
  };
  for (const json& bad_req : bad_rollout_requests) {
    const Response res = api.PostRollout(bad_req.dump());
    EXPECT_EQ(res.status, 400) << bad_req.dump() << " -> " << res.body;
    const json body = json::parse(res.body);
    EXPECT_FALSE(body["ok"].get<bool>()) << bad_req.dump();
  }

  // Bad clearance_margin_m / include_rollout / rollout_options on
  // /api/evaluate.
  const json bad_eval_requests[] = {
      {{"spec", valid_spec}, {"clearance_margin_m", -0.1}},
      {{"spec", valid_spec}, {"include_rollout", "yes"}},
      {{"spec", valid_spec}, {"rollout_options", 42}},
      {{"spec", valid_spec},
       {"include_rollout", true},
       {"rollout_options", {{"max_ticks", 5000}}}},
  };
  for (const json& bad_req : bad_eval_requests) {
    const Response res = api.PostEvaluate(bad_req.dump());
    EXPECT_EQ(res.status, 400) << bad_req.dump() << " -> " << res.body;
    const json body = json::parse(res.body);
    EXPECT_FALSE(body["ok"].get<bool>()) << bad_req.dump();
  }
}

// REQ-DEV-15, REQ-CONTRACT-29
TEST(AutoRolloutTest, GatesRoundTripThroughSaveAndReload) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);

  json spec = MakeLineSpec(-6.25, -0.1, -0.25, -0.1, 0.0);
  spec["name"] = "gated_path";
  spec["gates"] = json::array({
      {{"name", "main_gate"},
       {"entry_x_m", -4.25},
       {"entry_y_m", -0.1},
       {"exit_x_m", -2.75},
       {"exit_y_m", -0.1},
       {"corridor_left_m", 0.09},
       {"corridor_right_m", 0.28},
       {"allowed_headings_rad", json::array({0.0, kPi})},
       {"heading_tolerance_rad", 0.07},
       {"max_linear_mps", 2.1},
       {"pre_entry_align_m", 0.45}},
      {{"name", "secondary_gate"},
       {"entry_x_m", -2.05},
       {"entry_y_m", -0.1},
       {"exit_x_m", -1.05},
       {"exit_y_m", -0.1},
       {"corridor_left_m", 0.15},
       {"corridor_right_m", 0.15},
       {"allowed_headings_rad", json::array({0.0})},
       {"heading_tolerance_rad", 0.08}},
  });

  const Response save_res = api.PostPathSave(json{
      {"file_path", "trajectories/gated_path.path.json"},
      {"spec", spec}}.dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json saved = json::parse(save_res.body);
  ASSERT_TRUE(saved["ok"].get<bool>()) << saved.dump();

  // Reload from disk into a fresh AutoApi instance and verify exact round-trip.
  AutoApi reloaded(opts);
  const json proj = json::parse(reloaded.GetProject().body);
  const json* found = nullptr;
  for (const json& p : proj["paths"]) {
    if (p["name"] == "gated_path") {
      found = &p;
      break;
    }
  }
  ASSERT_NE(found, nullptr);
  const json& reloaded_gates = (*found)["spec"]["gates"];
  ASSERT_EQ(reloaded_gates.size(), 2U);
  EXPECT_EQ(reloaded_gates[0]["name"], "main_gate");
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["entry_x_m"].get<double>(), -4.25);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["exit_x_m"].get<double>(), -2.75);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["corridor_left_m"].get<double>(), 0.09);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["corridor_right_m"].get<double>(), 0.28);
  ASSERT_EQ(reloaded_gates[0]["allowed_headings_rad"].size(), 2U);
  EXPECT_NEAR(reloaded_gates[0]["allowed_headings_rad"][1].get<double>(), kPi,
              1e-5);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["heading_tolerance_rad"].get<double>(),
                   0.07);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["max_linear_mps"].get<double>(), 2.1);
  EXPECT_DOUBLE_EQ(reloaded_gates[0]["pre_entry_align_m"].get<double>(), 0.45);

  EXPECT_EQ(reloaded_gates[1]["name"], "secondary_gate");
  EXPECT_FALSE(reloaded_gates[1].contains("max_linear_mps"));
  EXPECT_FALSE(reloaded_gates[1].contains("pre_entry_align_m"));

  // Legacy compatibility: saving a path with empty gates omits "gates" on disk
  // while SpecToUiJson returns an empty array [].
  json plain_spec = MakeLineSpec(-6.25, -0.1, -3.25, -0.1, 0.0);
  plain_spec["name"] = "plain_path";
  const Response plain_save = reloaded.PostPathSave(json{
      {"file_path", "trajectories/plain_path.path.json"},
      {"spec", plain_spec}}.dump());
  ASSERT_EQ(plain_save.status, 200) << plain_save.body;
  const std::string plain_disk =
      ReadTextFile(ws.path() / "main_processor" / "configuration" /
                   "trajectories" / "plain_path.path.json");
  EXPECT_EQ(plain_disk.find("\"gates\""), std::string::npos);

  AutoApi reloaded2(opts);
  const json proj2 = json::parse(reloaded2.GetProject().body);
  for (const json& p : proj2["paths"]) {
    if (p["name"] == "plain_path") {
      ASSERT_TRUE(p["spec"].contains("gates"));
      EXPECT_TRUE(p["spec"]["gates"].is_array());
      EXPECT_TRUE(p["spec"]["gates"].empty());
    }
  }
}

// REQ-SAFE-35, REQ-CONTRACT-29
TEST(AutoRolloutTest, LoopbackHttpRolloutRouteAndSecurityGuards) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  const fs::path bin = ResolveTestRunfile("TALOS_AUTO_BUILDER");
  ASSERT_FALSE(bin.empty());
  ScopedServerProcess srv;
  ASSERT_TRUE(srv.Start({
      .args = {bin.string(), "--robot-dir", ws.path().string(), "--port", "0"},
      .set_env = TestRunfilesEnvVars(),
  }));

  const json rollout_req = {
      {"spec", MakeLineSpec(-6.25, -0.1, -3.25, -0.1, 0.0)},
      {"alliance", "blue"},
  };
  const LoopbackHttpReply ok_reply =
      SendHttp(srv.port(), "POST", "/api/rollout", rollout_req.dump());
  ASSERT_EQ(ok_reply.status, 200) << ok_reply.body;
  const json ok_json = json::parse(ok_reply.body);
  EXPECT_TRUE(ok_json["ok"].get<bool>()) << ok_json.dump();
  EXPECT_TRUE(ok_json["finished"].get<bool>());

  // Non-JSON Content-Type refused with HTTP 415.
  const LoopbackHttpReply bad_ct =
      SendLoopbackHttp(srv.port(), {.method = "POST",
                                    .target = "/api/rollout",
                                    .body = rollout_req.dump(),
                                    .content_type = "text/plain"});
  EXPECT_EQ(bad_ct.status, 415);

  // Disallowed Origin refused with HTTP 403.
  const LoopbackHttpReply bad_origin = SendLoopbackHttp(
      srv.port(), {.method = "POST",
                   .target = "/api/rollout",
                   .body = rollout_req.dump(),
                   .extra_headers = "Origin: http://evil.example:5806\r\n"});
  EXPECT_EQ(bad_origin.status, 403);
}

// REQ-DEV-57, REQ-DEV-15: Every built-in --demo path must stay inside the
// center-origin field with positive oriented-bumper wall clearance on both Blue
// and Red alliances (rotate and mirror), and demo routines evaluate cleanly
// with zero discontinuities.
TEST(AutoRolloutTest, DemoPathsHavePositiveWallClearanceAndZeroDiscontinuity) {
  Options demo_opts;
  demo_opts.demo = true;
  AutoApi api(demo_opts);

  const json proj = json::parse(api.GetProject().body);
  ASSERT_FALSE(proj["paths"].empty());

  for (const auto& path_entry : proj["paths"]) {
    const std::string name = path_entry["name"].get<std::string>();
    for (const char* alliance : {"blue", "red"}) {
      for (const char* flip : {"rotate", "mirror"}) {
        const Response res = api.PostEvaluate(json{
            {"spec", path_entry["spec"]},
            {"alliance", alliance},
            {"flip", flip}}.dump());
        ASSERT_EQ(res.status, 200) << name << " " << res.body;
        const json eval = json::parse(res.body);
        ASSERT_TRUE(eval["ok"].get<bool>()) << name << ": " << eval.dump();
        ASSERT_TRUE(eval.contains("wall_clearance")) << name;
        const json& wc = eval["wall_clearance"];
        EXPECT_FALSE(wc["collided"].get<bool>())
            << name << " (" << alliance << "/" << flip << "): " << wc.dump();
        EXPECT_FALSE(wc["below_margin"].get<bool>())
            << name << " (" << alliance << "/" << flip << "): " << wc.dump();
        EXPECT_GT(wc["min_clearance_m"].get<double>(), 0.0)
            << name << " (" << alliance << "/" << flip << "): " << wc.dump();
        for (const auto& obs : eval["obstacles"]) {
          EXPECT_FALSE(obs["collided"].get<bool>())
              << name << " obstacle: " << obs.dump();
        }
      }
    }
  }

  for (const auto& routine : proj["routines"]) {
    json req = {{"name", routine["name"]}, {"steps", routine["steps"]}};
    if (routine.contains("start_pose"))
      req["start_pose"] = routine["start_pose"];
    const Response eval_res = api.PostRoutineEvaluate(req.dump());
    ASSERT_EQ(eval_res.status, 200) << eval_res.body;
    const json r_eval = json::parse(eval_res.body);
    EXPECT_TRUE(r_eval["ok"].get<bool>())
        << routine["name"] << ": " << r_eval.dump();
    EXPECT_TRUE(r_eval["discontinuities"].empty())
        << routine["name"] << ": " << r_eval["discontinuities"].dump();
  }
}

// REQ-DEV-14: Routine evaluation ignores invalid path_overrides entries that
// are not referenced by the routine while still rejecting invalid referenced
// paths.
TEST(AutoRolloutTest, RoutineEvaluateIgnoresUnrelatedInvalidPathOverrides) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  Options opts;
  opts.robot_dir = ws.path();
  AutoApi api(opts);

  const json valid_spec = MakeLineSpec(-6.0, 0.0, -4.0, 0.0, 0.0);
  const json broken_spec = {
      {"version", 2},
      {"name", "unrelated_broken"},
      {"sample_spacing_m", 0.1},
      {"default_corridor_m", 0.35},
      {"default_max_speed_mps", 3.0},
      {"default_max_accel_mps2", 3.0},
      {"waypoints",
       json::array({{{"x_m", 0.0}, {"y_m", 0.0}, {"heading_rad", 0.0}}})},
      {"zones", json::array()},
      {"obstacles", json::array()},
      {"events", json::array()},
  };

  const Response ok_res = api.PostRoutineEvaluate(json{
      {"name", "unrelated_override_test"},
      {"steps", {"mpcc sample_path"}},
      {"path_overrides",
       {{"sample_path", valid_spec},
        {"unrelated_broken", broken_spec}}}}.dump());
  ASSERT_EQ(ok_res.status, 200) << ok_res.body;
  const json ok_ev = json::parse(ok_res.body);
  ASSERT_TRUE(ok_ev["ok"].get<bool>()) << ok_ev.dump();
  EXPECT_NEAR(ok_ev["segments"][0]["total_length_m"].get<double>(), 2.0, 1e-2);

  const Response bad_res = api.PostRoutineEvaluate(json{
      {"name", "referenced_broken_test"},
      {"steps", {"mpcc unrelated_broken"}},
      {"path_overrides",
       {{"unrelated_broken", broken_spec}}}}.dump());
  ASSERT_EQ(bad_res.status, 200) << bad_res.body;
  EXPECT_FALSE(json::parse(bad_res.body)["ok"].get<bool>());
}

// A routine's paths take as long as the controller is predicted to take, the
// same time /api/rollout gives, rather than the plan's. REQ-CONTRACT-29
TEST(AutoRolloutTest, RoutineEvaluateTimesDrivesByPrediction) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  AutoApi api(Options{.robot_dir = ws.path()});
  const json spec = MakeLineSpec(1.0, 1.0, 3.0, 1.0);
  const auto evaluate = [&](const json& predict) {
    json req{{"name", "r"},
             {"alliance", "blue"},
             {"steps", {"mpcc line_test", "wait 0.5", "mpcc line_test"}},
             {"path_overrides", {{"line_test", spec}}}};
    if (!predict.is_null()) req["predict_drives"] = predict;
    const Response res = api.PostRoutineEvaluate(req.dump());
    EXPECT_EQ(res.status, 200) << res.body;
    return json::parse(res.body);
  };
  const auto rollout_s = [&](double lag_s) {
    return json::parse(api.PostRollout(json{{"spec", spec},
                                            {"alliance", "blue"},
                                            {"velocity_lag_s", lag_s}}
                                           .dump())
                           .body)["duration_s"]
        .get<double>();
  };

  const json planned = evaluate(nullptr);
  ASSERT_TRUE(planned["ok"].get<bool>()) << planned.dump();
  EXPECT_FALSE(planned["step_timings"][0]["predicted"].get<bool>());
  const double planned_s = planned["step_timings"][0]["duration_s"];

  constexpr double kShortLagS = 0.03;
  constexpr double kLongLagS = 0.3;
  for (const double lag_s : {kShortLagS, kLongLagS, kShortLagS}) {
    const json predicted = evaluate({{"velocity_lag_s", lag_s}});
    ASSERT_TRUE(predicted["ok"].get<bool>()) << predicted.dump();
    const json& first = predicted["step_timings"][0];
    EXPECT_TRUE(first["predicted"].get<bool>());
    EXPECT_FALSE(first["estimated"].get<bool>());
    EXPECT_NEAR(first["duration_s"].get<double>(), rollout_s(lag_s), 1e-9);
    EXPECT_NE(first["duration_s"].get<double>(), planned_s);
    // Later steps start after the predicted time, and the total adds it up.
    EXPECT_NEAR(predicted["total_duration_s"].get<double>(),
                2.0 * rollout_s(lag_s) + 0.5, 1e-9);
  }
  EXPECT_NE(rollout_s(kShortLagS), rollout_s(kLongLagS));

  // A drive that does not finish keeps the plan's time and says so.
  const json stuck = evaluate({{"max_ticks", 1}});
  EXPECT_NEAR(stuck["step_timings"][0]["duration_s"].get<double>(), planned_s,
              1e-9);
  EXPECT_TRUE(stuck["step_timings"][0]["estimated"].get<bool>());
  EXPECT_EQ(stuck["warnings"][0]["kind"], "drive_did_not_finish");

  for (const json& bad : {json("yes"), json{{"velocity_lag_s", -1.0}}}) {
    EXPECT_EQ(
        api.PostRoutineEvaluate(
               json{{"steps", json::array()}, {"predict_drives", bad}}.dump())
            .status,
        400);
  }
}

// REQ-CONTRACT-29
TEST(AutoRolloutTest, ReloadForgetsPredictionsMadeWithTheOldLimits) {
  const ScopedTempDir ws = CreateTempWorkspace(WorkspaceShape::kSwerve);
  AutoApi api(Options{.robot_dir = ws.path()});
  const auto duration_s = [&api] {
    return json::parse(
               api
                   .PostRoutineEvaluate(json{
                       {"steps", {"mpcc line_test"}},
                       {"path_overrides",
                        {{"line_test", MakeLineSpec(1.0, 1.0, 3.0, 1.0)}}},
                       {"predict_drives",
                        json::object()}}.dump())
                   .body)["total_duration_s"]
        .get<double>();
  };
  const double before_s = duration_s();
  WriteKeepoutsWorkspace(ws.path(), "",
                         "max_linear_mps = 1.0\n"
                         "max_linear_accel_mps2 = 4.5\n"
                         "max_angular_radps = 5.0\n"
                         "max_angular_accel_radps2 = 10.0\n");
  ASSERT_EQ(api.HandleRequest("POST", "/api/reload", "", "{}").status, 200);
  EXPECT_GT(duration_s(), before_s + 0.5);
}

}  // namespace
}  // namespace studio::auto_builder
