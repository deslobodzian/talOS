// Tests for Wave 3 Studio Auto Python (`.py`) action scanning, C++ constexpr
// constant + SetRequirements scanning, requirements TOML/manifest round-trip,
// and PostRoutineValidate parallel/deadline/race requirement conflict
// detection.

#include "studio/auto/auto_actions_scan.h"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_actions_py_scan.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

std::atomic<int> g_tmp_seq{0};

void WriteTextFile(const fs::path& path, const std::string& content) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << "cannot write " << path;
  out << content;
}

fs::path CreateRobotWorkspace(const std::string& tag,
                              const std::string& extra_robot_toml = "",
                              const std::string& extra_auto_toml = "") {
  const fs::path root =
      fs::path(testing::TempDir()) /
      ("auto_py_scan_" + tag + "_" + std::to_string(++g_tmp_seq));
  fs::remove_all(root);
  const fs::path cfg = root / "main_processor" / "configuration";

  WriteTextFile(cfg / "robot.toml",
                "[robot]\n"
                "name = \"py_scan_bot\"\n"
                "period_us = 10000\n"
                "command_timeout_us = 100000\n"
                "status_hz = 50.0\n"
                "commissioned = false\n"
                "\n"
                "[field]\n"
                "length_m = 16.5\n"
                "width_m = 8.2\n"
                "\n"
                "[[subsystems]]\n"
                "name = \"drivetrain\"\n"
                "path = \"subsystems/drivetrain.toml\"\n"
                "\n"
                "[[subsystems]]\n"
                "name = \"autonomous\"\n"
                "path = \"subsystems/autonomous.toml\"\n" +
                    extra_robot_toml);

  WriteTextFile(cfg / "subsystems" / "drivetrain.toml",
                "[subsystem]\n"
                "name = \"drivetrain\"\n"
                "node = \"//main_processor/drivetrain:node\"\n"
                "period_us = 10000\n");

  WriteTextFile(cfg / "subsystems" / "autonomous.toml",
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "routines = [\"main_auto\"]\n"
                "poses = [\"score_pose\"]\n"
                "\n"
                "[trajectories]\n"
                "leg_a = \"../trajectories/leg_a.path.json\"\n"
                "\n"
                "[subsystem.pose.score_pose]\n"
                "x_m = 2.0\n"
                "y_m = 4.0\n"
                "yaw_rad = 0.0\n"
                "\n"
                "[subsystem.routine.main_auto]\n"
                "steps = [\n"
                "  \"mpcc leg_a\",\n"
                "]\n" +
                    extra_auto_toml);

  WriteTextFile(cfg / "trajectories" / "leg_a.path.json",
                "{\n"
                "  \"version\": 1,\n"
                "  \"name\": \"leg_a\",\n"
                "  \"sample_spacing_m\": 0.1,\n"
                "  \"default_corridor_m\": 0.35,\n"
                "  \"default_max_speed_mps\": 3.5,\n"
                "  \"default_max_accel_mps2\": 3.5,\n"
                "  \"waypoints\": [\n"
                "    {\"x_m\": 1.5, \"y_m\": 4.0, \"yaw_rad\": 0.0},\n"
                "    {\"x_m\": 4.5, \"y_m\": 4.0, \"yaw_rad\": 0.0}\n"
                "  ],\n"
                "  \"zones\": [],\n"
                "  \"obstacles\": [],\n"
                "  \"events\": []\n"
                "}\n");

  return root;
}

std::map<std::string, internal::LoadedAction> IndexByName(
    const std::vector<internal::LoadedAction>& actions) {
  std::map<std::string, internal::LoadedAction> out;
  for (const auto& a : actions) out[a.name] = a;
  return out;
}

// REQ-OPS-51, REQ-CONTRACT-03
TEST(AutoActionsPyScanTest,
     DiscoversDynamicActionSpecDictsRegisterAndFileLocalConstants) {
  const std::string py_src = R"PY(
"""Module docstring ignored:
DynamicActionSpec(name="fake_docstring_spec", subsystem="intake", target={})
reg.register("fake_docstring_reg", "skip", fn, "arm")
"""
# DynamicActionSpec(name="fake_comment_spec", subsystem="intake", target={})
'''reg.register_instant("fake_single_triple", "skip", fn)'''

class DynamicActionSpec:
    pass

NAME = "intake_run"
SUBSYS: str = "intake"
TIMEOUT: float = 2.5
REQS = ["intake", "superstructure"]

def build_specs(node):
    spec_kw = DynamicActionSpec(
        name=NAME,
        subsystem=SUBSYS,
        target={"roller_v": 6.0},
        source="auto",
        default_timeout_s=TIMEOUT,
        requirements=REQS,
    )
    spec_pos = talos.DynamicActionSpec(
        r"arm_stow",
        'arm',
        {"angle_rad": 0.0},
    )
    bad_fstring = DynamicActionSpec(
        name=f"dynamic_{NAME}",
        subsystem="intake",
        target={},
    )
    bad_concat = DynamicActionSpec(
        name=NAME + "_suffix",
        subsystem="intake",
        target={},
    )
    actions = talos.DynamicActions(node, [
        spec_kw,
        spec_pos,
        {
            "name": "feeder_pulse",
            "subsystem": "feeder",
            "summary": "Pulse feeder rollers",
            "target": {"duty": 0.7},
            "default_timeout_s": 0.75,
            "requirements": ["feeder", "shooter"],
        },
        DynamicActionSpec("inline_nested", "climber", {"height_m": 0.5}),
    ])
    return actions

DICT_SPECS = [
    {"name": "from_const_list", "subsystem": "wrist", "target": {"rad": 1.0}},
]

def setup_registry(node, reg):
    DynamicActions(node, DICT_SPECS)
    DynamicActions(node, ({"name": "from_tuple_dict", "subsystem": "turret", "target": {}},))
    # Snippet round-trip matching generatePythonActionSnippet output:
    spec = DynamicActionSpec(
        name="snippet_roundtrip",
        subsystem="elevator",
        target={"setpoint": 1.0},
        source="auto",
    )
    DynamicActions(node, [spec])
    reg.register("py_reg_full", "Full registered action", do_work, "elevator", 1.25)
    act_id = reg.register_instant("py_instant", "Instant trigger", fire_fn, "launcher")
    reg.set_requirements(act_id, ["launcher", "superstructure"])
    reg.register_fn(
        "py_three_cb",
        "Three callback action",
        on_start,
        on_step,
        on_cancel,
        "climber",
        3.5,
    )
    reg.register_fn(
        name="py_kw_fn",
        summary="Keyword registered",
        subsystem="intake",
        timeout_s=1.8,
        requirements=("intake", "arm"),
    )
    # Non-string first arg (e.g. atexit.register) must be ignored.
    atexit.register(cleanup_fn)
)PY";

  std::vector<internal::LoadedAction> actions;
  internal::ScanPythonSourceForActions(
      py_src, "main_processor/autonomous/actions.py", actions);
  const auto by_name = IndexByName(actions);

  // Docstrings, comments, class definitions, f-strings, concat, and non-string
  // register calls must not produce false positives.
  EXPECT_FALSE(by_name.contains("fake_docstring_spec"));
  EXPECT_FALSE(by_name.contains("fake_docstring_reg"));
  EXPECT_FALSE(by_name.contains("fake_comment_spec"));
  EXPECT_FALSE(by_name.contains("fake_single_triple"));
  EXPECT_FALSE(by_name.contains("dynamic_intake_run"));
  EXPECT_FALSE(by_name.contains("intake_run_suffix"));

  ASSERT_TRUE(by_name.contains("intake_run"));
  EXPECT_EQ(by_name.at("intake_run").kind, internal::ActionKind::kPython);
  EXPECT_EQ(by_name.at("intake_run").subsystem, "intake");
  ASSERT_TRUE(by_name.at("intake_run").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("intake_run").default_timeout_s, 2.5);
  EXPECT_EQ(by_name.at("intake_run").requirements,
            (std::vector<std::string>{"intake", "superstructure"}));
  EXPECT_EQ(by_name.at("intake_run").file_path,
            "main_processor/autonomous/actions.py");
  EXPECT_GT(by_name.at("intake_run").line, 0);

  ASSERT_TRUE(by_name.contains("arm_stow"));
  EXPECT_EQ(by_name.at("arm_stow").kind, internal::ActionKind::kPython);
  EXPECT_EQ(by_name.at("arm_stow").subsystem, "arm");
  EXPECT_EQ(internal::EffectiveActionRequirements(by_name.at("arm_stow")),
            (std::vector<std::string>{"arm"}));

  ASSERT_TRUE(by_name.contains("feeder_pulse"));
  EXPECT_EQ(by_name.at("feeder_pulse").subsystem, "feeder");
  EXPECT_EQ(by_name.at("feeder_pulse").summary, "Pulse feeder rollers");
  ASSERT_TRUE(by_name.at("feeder_pulse").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("feeder_pulse").default_timeout_s, 0.75);
  EXPECT_EQ(by_name.at("feeder_pulse").requirements,
            (std::vector<std::string>{"feeder", "shooter"}));

  ASSERT_TRUE(by_name.contains("inline_nested"));
  EXPECT_EQ(by_name.at("inline_nested").subsystem, "climber");

  ASSERT_TRUE(by_name.contains("from_const_list"));
  EXPECT_EQ(by_name.at("from_const_list").subsystem, "wrist");

  ASSERT_TRUE(by_name.contains("from_tuple_dict"));
  EXPECT_EQ(by_name.at("from_tuple_dict").subsystem, "turret");

  ASSERT_TRUE(by_name.contains("snippet_roundtrip"));
  EXPECT_EQ(by_name.at("snippet_roundtrip").subsystem, "elevator");

  ASSERT_TRUE(by_name.contains("py_reg_full"));
  EXPECT_EQ(by_name.at("py_reg_full").subsystem, "elevator");
  ASSERT_TRUE(by_name.at("py_reg_full").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("py_reg_full").default_timeout_s, 1.25);

  ASSERT_TRUE(by_name.contains("py_instant"));
  EXPECT_EQ(by_name.at("py_instant").requirements,
            (std::vector<std::string>{"launcher", "superstructure"}));

  ASSERT_TRUE(by_name.contains("py_three_cb"));
  EXPECT_EQ(by_name.at("py_three_cb").subsystem, "climber");
  ASSERT_TRUE(by_name.at("py_three_cb").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("py_three_cb").default_timeout_s, 3.5);

  ASSERT_TRUE(by_name.contains("py_kw_fn"));
  EXPECT_EQ(by_name.at("py_kw_fn").subsystem, "intake");
  EXPECT_EQ(by_name.at("py_kw_fn").requirements,
            (std::vector<std::string>{"intake", "arm"}));
  ASSERT_TRUE(by_name.at("py_kw_fn").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("py_kw_fn").default_timeout_s, 1.8);
}

// REQ-OPS-51
TEST(AutoActionsPyScanTest,
     EnforcesSkipsSymlinkRefusalDepthSizeAndFileCountBounds) {
  const fs::path root = fs::path(testing::TempDir()) /
                        ("auto_py_bounds_" + std::to_string(++g_tmp_seq));
  fs::remove_all(root);
  const fs::path auto_dir = root / "main_processor" / "autonomous";

  // Valid Python file + sibling subsystem Python file + robot.toml node dir.
  WriteTextFile(auto_dir / "valid.py",
                "DynamicActionSpec(name='valid_auto_act', subsystem='intake', "
                "target={})\n");
  WriteTextFile(root / "main_processor" / "intake" / "node.py",
                "DynamicActionSpec(name='sibling_subsys_act', "
                "subsystem='intake', target={})\n");
  WriteTextFile(root / "py_nodes" / "arm_node.py",
                "DynamicActionSpec(name='node_target_act', subsystem='arm', "
                "target={})\n");

  // Skipped test files and build/cache directories.
  WriteTextFile(auto_dir / "actions_test.py",
                "DynamicActionSpec(name='skip_suffix_test', subsystem='arm', "
                "target={})\n");
  WriteTextFile(auto_dir / "test_actions.py",
                "DynamicActionSpec(name='skip_prefix_test', subsystem='arm', "
                "target={})\n");
  WriteTextFile(
      auto_dir / "__pycache__" / "cached.py",
      "DynamicActionSpec(name='skip_pycache', subsystem='arm', target={})\n");
  WriteTextFile(
      auto_dir / ".git" / "hook.py",
      "DynamicActionSpec(name='skip_git', subsystem='arm', target={})\n");
  WriteTextFile(
      auto_dir / "bazel-out" / "gen.py",
      "DynamicActionSpec(name='skip_bazel', subsystem='arm', target={})\n");

  // Symlinked file & symlinked directory must be refused.
  const fs::path outside_file = root / "outside.py";
  WriteTextFile(outside_file,
                "DynamicActionSpec(name='skip_symlink_file', subsystem='arm', "
                "target={})\n");
  fs::create_symlink(outside_file, auto_dir / "linked.py");

  const fs::path outside_dir = root / "outside_dir";
  WriteTextFile(outside_dir / "sneaky.py",
                "DynamicActionSpec(name='skip_symlink_dir', subsystem='arm', "
                "target={})\n");
  fs::create_symlink(outside_dir, auto_dir / "linked_dir");

  // Depth boundary: depth 4 scanned, depth 5 skipped.
  WriteTextFile(
      auto_dir / "d1" / "d2" / "d3" / "d4" / "ok_depth.py",
      "DynamicActionSpec(name='depth4_ok', subsystem='arm', target={})\n");
  WriteTextFile(
      auto_dir / "d1" / "d2" / "d3" / "d4" / "d5" / "too_deep.py",
      "DynamicActionSpec(name='depth5_skip', subsystem='arm', target={})\n");

  // Oversized file (> 256 KiB) must be skipped with a warning.
  std::string huge_py(std::size_t{260} << 10, ' ');
  huge_py +=
      "\nDynamicActionSpec(name='oversized_skip', subsystem='arm', "
      "target={})\n";
  WriteTextFile(auto_dir / "huge.py", huge_py);

  std::vector<internal::LoadedAction> actions;
  std::vector<std::string> warnings;
  internal::DiscoverPythonActions(
      root, {"//py_nodes:arm", "@external//foo:bar"}, actions, warnings);
  const auto by_name = IndexByName(actions);

  EXPECT_TRUE(by_name.contains("valid_auto_act"));
  EXPECT_TRUE(by_name.contains("sibling_subsys_act"));
  EXPECT_TRUE(by_name.contains("node_target_act"));
  EXPECT_TRUE(by_name.contains("depth4_ok"));

  EXPECT_FALSE(by_name.contains("skip_suffix_test"));
  EXPECT_FALSE(by_name.contains("skip_prefix_test"));
  EXPECT_FALSE(by_name.contains("skip_pycache"));
  EXPECT_FALSE(by_name.contains("skip_git"));
  EXPECT_FALSE(by_name.contains("skip_bazel"));
  EXPECT_FALSE(by_name.contains("skip_symlink_file"));
  EXPECT_FALSE(by_name.contains("skip_symlink_dir"));
  EXPECT_FALSE(by_name.contains("depth5_skip"));
  EXPECT_FALSE(by_name.contains("oversized_skip"));

  bool saw_huge_warning = false;
  for (const std::string& w : warnings) {
    if (w.find("huge.py") != std::string::npos) saw_huge_warning = true;
  }
  EXPECT_TRUE(saw_huge_warning);

  // Verify 64-file cap independently.
  const fs::path cap_root = fs::path(testing::TempDir()) /
                            ("auto_py_cap_" + std::to_string(++g_tmp_seq));
  fs::remove_all(cap_root);
  constexpr int kTotalFiles = 70;
  for (int i = 0; i < kTotalFiles; ++i) {
    char name_buf[32];
    std::snprintf(name_buf, sizeof(name_buf), "f_%02d.py", i);
    WriteTextFile(cap_root / "autonomous" / name_buf,
                  "DynamicActionSpec(name='act_" + std::to_string(i) +
                      "', subsystem='intake', target={})\n");
  }
  std::vector<internal::LoadedAction> cap_actions;
  std::vector<std::string> cap_warnings;
  internal::DiscoverPythonActions(cap_root, {}, cap_actions, cap_warnings);
  EXPECT_EQ(cap_actions.size(), 64U);

  fs::remove_all(root);
  fs::remove_all(cap_root);
}

// REQ-OPS-51
TEST(AutoActionsCppScanTest,
     ResolvesConstexprConstantsAndExtractsSetRequirements) {
  const std::string cpp_src = R"CPP(
    namespace {
    constexpr const char* kScoreAction = "score_high";
    inline constexpr std::string_view kScoreSummary = "Raise arm and release";
    constexpr std::string_view kArmSubsys{"arm"};
    constexpr const char kSuperSubsys[] = "superstructure";
    constexpr double kScoreTimeout = 2.25;
    constexpr float kDropTimeout(0.75f);
    }  // namespace

    void RegisterAutoActions(frc::autonomous::ActionRegistry& actions) {
      const auto score_id = actions.Register(kScoreAction, kScoreSummary,
                                             std::make_unique<ScoreAction>(),
                                             kArmSubsys, kScoreTimeout);
      actions.SetRequirements(score_id, {kArmSubsys, kSuperSubsys});

      actions.SetRequirements(actions.RegisterInstant(
                                  "drop_piece", "Drop game piece", [&]() {},
                                  "intake", kDropTimeout),
                              {"intake", "wrist"});

      constexpr std::string_view kStow = "stow_all";
      actions.RegisterFn(kStow, "Stow mechanisms", on_start, on_step, on_cancel,
                         "elevator", 1.5);
      if (auto found = actions.Find(kStow)) {
        actions.SetRequirements(*found, {"elevator", kSuperSubsys});
      }

      const auto no_req_id = actions.RegisterInstant(
          "led_flash", "Flash status LEDs", [&]() {}, "leds");
      actions.SetRequirements(no_req_id, {});

      const auto dyn_id = actions.RegisterInstant(
          "dyn_req_act", "Dynamic requirement test", [&]() {}, "arm");
      actions.SetRequirements(dyn_id, {runtime_subsystem_name()});
    }
  )CPP";

  std::vector<internal::LoadedAction> actions;
  internal::ScanCppSourceForActions(
      cpp_src, "main_processor/autonomous/actions.cc", actions);
  const auto by_name = IndexByName(actions);

  ASSERT_TRUE(by_name.contains("score_high"));
  EXPECT_EQ(by_name.at("score_high").kind, internal::ActionKind::kCpp);
  EXPECT_EQ(by_name.at("score_high").summary, "Raise arm and release");
  EXPECT_EQ(by_name.at("score_high").subsystem, "arm");
  ASSERT_TRUE(by_name.at("score_high").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("score_high").default_timeout_s, 2.25);
  EXPECT_EQ(by_name.at("score_high").requirements,
            (std::vector<std::string>{"arm", "superstructure"}));

  ASSERT_TRUE(by_name.contains("drop_piece"));
  ASSERT_TRUE(by_name.at("drop_piece").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("drop_piece").default_timeout_s, 0.75);
  EXPECT_EQ(by_name.at("drop_piece").requirements,
            (std::vector<std::string>{"intake", "wrist"}));

  ASSERT_TRUE(by_name.contains("stow_all"));
  EXPECT_EQ(by_name.at("stow_all").requirements,
            (std::vector<std::string>{"elevator", "superstructure"}));

  // Explicit empty SetRequirements(id, {}) clears implicit subsystem
  // requirement.
  ASSERT_TRUE(by_name.contains("led_flash"));
  EXPECT_TRUE(by_name.at("led_flash").has_explicit_requirements);
  EXPECT_TRUE(
      internal::EffectiveActionRequirements(by_name.at("led_flash")).empty());

  // Unresolvable dynamic requirement fails closed (keeps implicit subsystem).
  ASSERT_TRUE(by_name.contains("dyn_req_act"));
  EXPECT_FALSE(by_name.at("dyn_req_act").has_explicit_requirements);
  EXPECT_EQ(internal::EffectiveActionRequirements(by_name.at("dyn_req_act")),
            (std::vector<std::string>{"arm"}));
}

// REQ-OPS-51, REQ-CONTRACT-03
TEST(AutoActionsEndToEndTest,
     TomlManifestPyRoundTripPrecedenceAndCompoundRequirementConflicts) {
  const std::string extra_auto =
      "\n"
      "[subsystem.action.toml_intake]\n"
      "subsystem = \"intake\"\n"
      "summary = \"TOML intake action\"\n"
      "requirements = [\"intake\", \"superstructure\"]\n"
      "\n"
      "[subsystem.action.py_declared]\n"
      "kind = \"python\"\n"
      "subsystem = \"arm\"\n"
      "summary = \"Declared Python arm action\"\n"
      "requirements = [\"arm\", \"superstructure\"]\n"
      "\n"
      "[subsystem.action.py_short_kind]\n"
      "kind = \"py\"\n"
      "subsystem = \"launcher\"\n"
      "summary = \"Short py kind action\"\n"
      "\n"
      "[subsystem.action.drive_align]\n"
      "kind = \"cpp\"\n"
      "subsystem = \"drivetrain\"\n"
      "summary = \"Vision drivetrain align\"\n";

  const fs::path root = CreateRobotWorkspace("e2e", "", extra_auto);
  const fs::path cfg = root / "main_processor" / "configuration";

  WriteTextFile(
      cfg / "auto_actions.json",
      "{\n"
      "  \"schema_version\": 1,\n"
      "  \"actions\": [\n"
      "    {\"name\": \"manifest_py_act\", \"kind\": \"python\", "
      "\"subsystem\": \"elevator\", \"summary\": \"Manifest Python\", "
      "\"requirements\": [\"elevator\", \"superstructure\"]},\n"
      "    {\"name\": \"manifest_empty_reqs\", \"kind\": \"py\", "
      "\"subsystem\": \"leds\", \"summary\": \"LED signal\", "
      "\"requirements\": []}\n"
      "  ]\n"
      "}\n");

  // Python file defines a new action AND attempts to redeclare `toml_intake`
  // (must not overwrite explicit TOML kind/requirements!).
  WriteTextFile(
      root / "main_processor" / "autonomous" / "py_actions.py",
      "DynamicActionSpec(name='toml_intake', subsystem='other', target={})\n"
      "DynamicActionSpec(\n"
      "    name='py_intake_spin',\n"
      "    subsystem='intake',\n"
      "    target={'v': 6.0},\n"
      "    summary='Spin Python intake',\n"
      ")\n");

  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);

  const json proj = json::parse(api.GetProject().body);
  std::map<std::string, json> by_name;
  for (const auto& a : proj["actions"]) {
    by_name[a["name"].get<std::string>()] = a;
  }

  ASSERT_TRUE(by_name.contains("toml_intake"));
  EXPECT_EQ(by_name["toml_intake"]["kind"], "toml");
  EXPECT_EQ(by_name["toml_intake"]["requirements"],
            json::array({"intake", "superstructure"}));

  ASSERT_TRUE(by_name.contains("py_declared"));
  EXPECT_EQ(by_name["py_declared"]["kind"], "python");
  EXPECT_EQ(by_name["py_declared"]["requirements"],
            json::array({"arm", "superstructure"}));

  ASSERT_TRUE(by_name.contains("py_short_kind"));
  EXPECT_EQ(by_name["py_short_kind"]["kind"], "python");
  EXPECT_EQ(by_name["py_short_kind"]["requirements"],
            json::array({"launcher"}));

  ASSERT_TRUE(by_name.contains("manifest_py_act"));
  EXPECT_EQ(by_name["manifest_py_act"]["kind"], "python");
  EXPECT_EQ(by_name["manifest_py_act"]["requirements"],
            json::array({"elevator", "superstructure"}));

  ASSERT_TRUE(by_name.contains("manifest_empty_reqs"));
  EXPECT_EQ(by_name["manifest_empty_reqs"]["kind"], "python");
  EXPECT_EQ(by_name["manifest_empty_reqs"]["requirements"], json::array());

  ASSERT_TRUE(by_name.contains("py_intake_spin"));
  EXPECT_EQ(by_name["py_intake_spin"]["kind"], "python");
  EXPECT_EQ(by_name["py_intake_spin"]["subsystem"], "intake");
  EXPECT_EQ(by_name["py_intake_spin"]["requirements"], json::array({"intake"}));
  EXPECT_EQ(by_name["py_intake_spin"]["file_path"],
            "main_processor/autonomous/py_actions.py");

  auto validate = [&](const std::vector<std::string>& steps) {
    return json::parse(
        api.PostRoutineValidate(
               json{{"name", "main_auto"}, {"steps", steps}}.dump())
            .body);
  };

  // Disjoint requirements in parallel / deadline / race pass cleanly.
  const json ok_res = validate({
      "parallel mpcc leg_a & do py_intake_spin & do py_short_kind",
      "deadline do py_declared & do py_short_kind",
      "race do toml_intake & do manifest_empty_reqs",
      "do toml_intake",
      "do py_intake_spin",
  });
  EXPECT_TRUE(ok_res["ok"].get<bool>()) << ok_res.dump();
  EXPECT_TRUE(ok_res["errors"].empty());

  // Parallel shared explicit requirement (`superstructure`) caught with
  // structured error naming step, actions, and shared subsystem.
  const json par_conflict =
      validate({"parallel do py_declared & do manifest_py_act"});
  EXPECT_FALSE(par_conflict["ok"].get<bool>());
  ASSERT_EQ(par_conflict["errors"].size(), 1U);
  EXPECT_EQ(par_conflict["errors"][0]["step_index"], 0);
  EXPECT_EQ(par_conflict["errors"][0]["kind"], "requirement_conflict");
  EXPECT_EQ(par_conflict["errors"][0]["subsystem"], "superstructure");
  EXPECT_EQ(par_conflict["errors"][0]["actions"],
            json::array({"py_declared", "manifest_py_act"}));
  EXPECT_NE(par_conflict["errors"][0]["message"].get<std::string>().find(
                "superstructure"),
            std::string::npos);

  // Deadline cross-language conflict (TOML + Python both requiring `intake`).
  const json deadline_conflict =
      validate({"deadline do toml_intake & start py_intake_spin"});
  EXPECT_FALSE(deadline_conflict["ok"].get<bool>());
  ASSERT_EQ(deadline_conflict["errors"].size(), 1U);
  EXPECT_EQ(deadline_conflict["errors"][0]["subsystem"], "intake");

  // Race duplicate action conflict.
  const json race_dup =
      validate({"race do py_intake_spin & do py_intake_spin"});
  EXPECT_FALSE(race_dup["ok"].get<bool>());
  ASSERT_EQ(race_dup["errors"].size(), 1U);
  EXPECT_EQ(race_dup["errors"][0]["kind"], "duplicate_action");

  // Motion branch + action requiring `drivetrain` conflict.
  const json drive_conflict =
      validate({"parallel mpcc leg_a & do drive_align"});
  EXPECT_FALSE(drive_conflict["ok"].get<bool>());
  ASSERT_EQ(drive_conflict["errors"].size(), 1U);
  EXPECT_EQ(drive_conflict["errors"][0]["subsystem"], "drivetrain");

  // Two motion branches in parallel block conflict on `drivetrain`.
  const json dual_motion =
      validate({"parallel mpcc leg_a & drive_to score_pose"});
  EXPECT_FALSE(dual_motion["ok"].get<bool>());
  ASSERT_EQ(dual_motion["errors"].size(), 1U);
  EXPECT_EQ(dual_motion["errors"][0]["subsystem"], "drivetrain");

  fs::remove_all(root);
}

}  // namespace
}  // namespace studio::auto_builder
