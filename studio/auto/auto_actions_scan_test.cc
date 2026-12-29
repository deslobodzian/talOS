// Unit and integration tests for `DiscoverActionManifest` (`auto_actions.json`
// v1 manifest discovery), duplicate/precedence merging, malformed/symlink
// refusal, TOML/manifest requirements round-trip, and PostRoutineValidate
// compound requirement conflict detection.

#include "studio/auto/auto_actions_scan.h"

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_toml.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

std::atomic<int> g_tmp_seq{0};

fs::path MakeTempDir(const std::string& tag) {
  const fs::path root =
      fs::path(testing::TempDir()) /
      ("auto_manifest_" + tag + "_" + std::to_string(++g_tmp_seq));
  fs::remove_all(root);
  fs::create_directories(root);
  return root;
}

void WriteTextFile(const fs::path& path, const std::string& content) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << "cannot write " << path;
  out << content;
}

fs::path CreateRobotWorkspace(const std::string& tag,
                              const std::string& extra_robot_toml = "",
                              const std::string& extra_auto_toml = "") {
  const fs::path root = MakeTempDir(tag);
  const fs::path cfg = root / "main_processor" / "configuration";

  WriteTextFile(cfg / "robot.toml",
                "[robot]\n"
                "name = \"manifest_bot\"\n"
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
                "  \"version\": 2,\n"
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
TEST(AutoActionManifestTest,
     ParsesValidCppAndPythonActionsAndSkipsInvalidEntries) {
  const fs::path root = MakeTempDir("valid");
  const fs::path manifest = root / "auto_actions.json";
  WriteTextFile(
      manifest,
      "{\n"
      "  \"schema_version\": 1,\n"
      "  \"actions\": [\n"
      "    {\n"
      "      \"name\": \"cpp_score\",\n"
      "      \"kind\": \"cpp\",\n"
      "      \"subsystem\": \"arm\",\n"
      "      \"summary\": \"Raise arm and release\",\n"
      "      \"source\": \"auto\",\n"
      "      \"default_timeout_s\": 2.25,\n"
      "      \"requirements\": [\"arm\", \"superstructure\", \"arm\", \"\"]\n"
      "    },\n"
      "    {\n"
      "      \"name\": \"py_intake\",\n"
      "      \"kind\": \"python\",\n"
      "      \"subsystem\": \"intake\",\n"
      "      \"summary\": \"Run intake rollers\",\n"
      "      \"default_timeout_s\": 1.5\n"
      "    },\n"
      "    {\n"
      "      \"name\": \"py_led_signal\",\n"
      "      \"kind\": \"py\",\n"
      "      \"subsystem\": \"leds\",\n"
      "      \"summary\": \"Flash status LEDs\",\n"
      "      \"requirements\": []\n"
      "    },\n"
      "    {\n"
      "      \"name\": \"unknown_kind_act\",\n"
      "      \"kind\": \"custom\",\n"
      "      \"subsystem\": \"climber\",\n"
      "      \"default_timeout_s\": -1.0\n"
      "    },\n"
      "    \"not_an_object\",\n"
      "    {\"summary\": \"missing name\"},\n"
      "    {\"name\": 123, \"subsystem\": \"arm\"},\n"
      "    {\"name\": \"bad name with spaces\", \"subsystem\": \"arm\"}\n"
      "  ]\n"
      "}\n");

  std::vector<internal::LoadedAction> actions;
  std::vector<std::string> warnings;
  internal::DiscoverActionManifest(manifest, actions, warnings);

  EXPECT_TRUE(warnings.empty());
  const auto by_name = IndexByName(actions);
  ASSERT_EQ(by_name.size(), 4U);

  ASSERT_TRUE(by_name.contains("cpp_score"));
  EXPECT_EQ(by_name.at("cpp_score").kind, internal::ActionKind::kCpp);
  EXPECT_EQ(by_name.at("cpp_score").subsystem, "arm");
  EXPECT_EQ(by_name.at("cpp_score").summary, "Raise arm and release");
  ASSERT_TRUE(by_name.at("cpp_score").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("cpp_score").default_timeout_s, 2.25);
  EXPECT_TRUE(by_name.at("cpp_score").has_explicit_requirements);
  EXPECT_EQ(by_name.at("cpp_score").requirements,
            (std::vector<std::string>{"arm", "superstructure"}));

  ASSERT_TRUE(by_name.contains("py_intake"));
  EXPECT_EQ(by_name.at("py_intake").kind, internal::ActionKind::kPython);
  EXPECT_EQ(by_name.at("py_intake").subsystem, "intake");
  ASSERT_TRUE(by_name.at("py_intake").default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*by_name.at("py_intake").default_timeout_s, 1.5);
  EXPECT_FALSE(by_name.at("py_intake").has_explicit_requirements);
  EXPECT_EQ(internal::EffectiveActionRequirements(by_name.at("py_intake")),
            (std::vector<std::string>{"intake"}));

  ASSERT_TRUE(by_name.contains("py_led_signal"));
  EXPECT_EQ(by_name.at("py_led_signal").kind, internal::ActionKind::kPython);
  EXPECT_TRUE(by_name.at("py_led_signal").has_explicit_requirements);
  EXPECT_TRUE(internal::EffectiveActionRequirements(by_name.at("py_led_signal"))
                  .empty());

  ASSERT_TRUE(by_name.contains("unknown_kind_act"));
  EXPECT_EQ(by_name.at("unknown_kind_act").kind,
            internal::ActionKind::kManifest);
  EXPECT_FALSE(by_name.at("unknown_kind_act").default_timeout_s.has_value());

  fs::remove_all(root);
}

// REQ-OPS-51
TEST(AutoActionManifestTest,
     MergesDuplicatesWithoutOverwritingExplicitMetadata) {
  const fs::path root = MakeTempDir("dups");
  const fs::path manifest = root / "auto_actions.json";
  WriteTextFile(manifest,
                "{\n"
                "  \"schema_version\": 1,\n"
                "  \"actions\": [\n"
                "    {\n"
                "      \"name\": \"intake_run\",\n"
                "      \"kind\": \"manifest\",\n"
                "      \"summary\": \"Primary summary\"\n"
                "    },\n"
                "    {\n"
                "      \"name\": \"intake_run\",\n"
                "      \"kind\": \"python\",\n"
                "      \"subsystem\": \"intake\",\n"
                "      \"summary\": \"Ignored duplicate summary\",\n"
                "      \"default_timeout_s\": 1.25,\n"
                "      \"requirements\": [\"intake\", \"feeder\"]\n"
                "    },\n"
                "    {\n"
                "      \"name\": \"intake_run\",\n"
                "      \"kind\": \"cpp\",\n"
                "      \"subsystem\": \"other\",\n"
                "      \"default_timeout_s\": 9.0,\n"
                "      \"requirements\": [\"other\"]\n"
                "    }\n"
                "  ]\n"
                "}\n");

  std::vector<internal::LoadedAction> actions;
  std::vector<std::string> warnings;
  internal::DiscoverActionManifest(manifest, actions, warnings);

  EXPECT_TRUE(warnings.empty());
  ASSERT_EQ(actions.size(), 1U);
  EXPECT_EQ(actions[0].name, "intake_run");
  EXPECT_EQ(actions[0].summary, "Primary summary");
  EXPECT_EQ(actions[0].subsystem, "intake");
  EXPECT_EQ(actions[0].kind, internal::ActionKind::kPython);
  ASSERT_TRUE(actions[0].default_timeout_s.has_value());
  EXPECT_DOUBLE_EQ(*actions[0].default_timeout_s, 1.25);
  EXPECT_EQ(actions[0].requirements,
            (std::vector<std::string>{"intake", "feeder"}));

  fs::remove_all(root);
}

// REQ-OPS-51, REQ-SAFE-35
TEST(AutoActionManifestTest,
     RejectsMalformedJsonInvalidSchemaMissingFieldsAndSymlinks) {
  const fs::path root = MakeTempDir("errors");

  // 1. Missing manifest is a silent no-op (no warning).
  {
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(root / "missing.json", actions, warnings);
    EXPECT_TRUE(actions.empty());
    EXPECT_TRUE(warnings.empty());
  }

  // 2. Malformed JSON and non-object root produce warnings.
  for (const std::pair<std::string, std::string>& bad :
       std::vector<std::pair<std::string, std::string>>{
           {"bad.json", "{not valid json"},
           {"array.json", "[]"},
       }) {
    const fs::path p = root / bad.first;
    WriteTextFile(p, bad.second);
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(p, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
    EXPECT_NE(warnings[0].find("invalid JSON"), std::string::npos);
  }

  // 3. Unsupported schema_version (wrong integer or non-integer).
  for (const std::pair<std::string, std::string>& bad_ver :
       std::vector<std::pair<std::string, std::string>>{
           {"v2.json", "{\"schema_version\": 2, \"actions\": []}"},
           {"v0.json", "{\"schema_version\": 0, \"actions\": []}"},
           {"vstr.json", "{\"schema_version\": \"1\", \"actions\": []}"},
       }) {
    const fs::path p = root / bad_ver.first;
    WriteTextFile(p, bad_ver.second);
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(p, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
    EXPECT_NE(warnings[0].find("unsupported schema_version"),
              std::string::npos);
  }

  // 4. Missing or non-array `actions` field.
  for (const std::pair<std::string, std::string>& no_act :
       std::vector<std::pair<std::string, std::string>>{
           {"missing_actions.json", "{\"schema_version\": 1}"},
           {"bad_actions.json", "{\"schema_version\": 1, \"actions\": {}}"},
       }) {
    const fs::path p = root / no_act.first;
    WriteTextFile(p, no_act.second);
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(p, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
    EXPECT_NE(warnings[0].find("missing 'actions' array"), std::string::npos);
  }

  // 5. Path confinement / symlink & non-regular refusal.
  {
    const fs::path outside = root / "outside.json";
    WriteTextFile(outside,
                  "{\"schema_version\": 1, \"actions\": "
                  "[{\"name\": \"escaped\", \"subsystem\": \"arm\"}]}\n");
    const fs::path link = root / "symlink_actions.json";
    fs::create_symlink(outside, link);

    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(link, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
  }
  {
    const fs::path dir_path = root / "dir_actions.json";
    fs::create_directories(dir_path);
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(dir_path, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
  }

  // 6. Oversized manifest (> 1 MiB) is refused fail-closed.
  {
    const fs::path huge = root / "huge_actions.json";
    std::string payload = "{\"schema_version\": 1, \"actions\": []}";
    payload.append(std::size_t{1} << 20, ' ');
    WriteTextFile(huge, payload);
    std::vector<internal::LoadedAction> actions;
    std::vector<std::string> warnings;
    internal::DiscoverActionManifest(huge, actions, warnings);
    EXPECT_TRUE(actions.empty());
    ASSERT_EQ(warnings.size(), 1U);
  }

  fs::remove_all(root);
}

// REQ-OPS-51, REQ-CONTRACT-03
TEST(AutoActionManifestEndToEndTest,
     TomlAndManifestRoundTripPrecedenceAndCompoundRequirementConflicts) {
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

  // Authoritative v1 auto_actions.json manifest: includes Python & C++ actions
  // and attempts to redeclare `toml_intake` (must not overwrite TOML
  // kind/requirements).
  WriteTextFile(
      cfg / "auto_actions.json",
      "{\n"
      "  \"schema_version\": 1,\n"
      "  \"actions\": [\n"
      "    {\"name\": \"toml_intake\", \"kind\": \"python\", "
      "\"subsystem\": \"other\", \"summary\": \"Should not overwrite\"},\n"
      "    {\"name\": \"manifest_py_act\", \"kind\": \"python\", "
      "\"subsystem\": \"elevator\", \"summary\": \"Manifest Python\", "
      "\"requirements\": [\"elevator\", \"superstructure\"]},\n"
      "    {\"name\": \"manifest_empty_reqs\", \"kind\": \"py\", "
      "\"subsystem\": \"leds\", \"summary\": \"LED signal\", "
      "\"requirements\": []},\n"
      "    {\"name\": \"py_intake_spin\", \"kind\": \"python\", "
      "\"subsystem\": \"intake\", \"summary\": \"Spin Python intake\"}\n"
      "  ]\n"
      "}\n");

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

  // PostRoutineSave must enforce the exact same compound conflict rules and
  // leave autonomous.toml untouched on disk when conflicts are present.
  const fs::path auto_toml_path = cfg / "subsystems" / "autonomous.toml";
  auto read_disk = [&]() {
    std::ifstream in(auto_toml_path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
  };
  const std::string disk_before = read_disk();

  struct ConflictSaveCase {
    const char* label;
    std::string step;
    const char* expected_kind;
    const char* expected_subsystem;
  };
  const std::vector<ConflictSaveCase> conflict_cases = {
      {"shared_explicit", "parallel do py_declared & do manifest_py_act",
       "requirement_conflict", "superstructure"},
      {"cross_lang_implicit", "deadline do toml_intake & start py_intake_spin",
       "requirement_conflict", "intake"},
      {"duplicate_action", "race do py_intake_spin & do py_intake_spin",
       "duplicate_action", ""},
      {"motion_drivetrain", "parallel mpcc leg_a & do drive_align",
       "requirement_conflict", "drivetrain"},
      {"dual_motion", "parallel mpcc leg_a & drive_to score_pose",
       "requirement_conflict", "drivetrain"},
  };
  for (const ConflictSaveCase& c : conflict_cases) {
    SCOPED_TRACE(c.label);
    const Response r = api.PostRoutineSave(
        json{{"name", "main_auto"}, {"steps", {c.step}}}.dump());
    EXPECT_EQ(r.status, 400) << r.body;
    const json body = json::parse(r.body);
    EXPECT_FALSE(body["ok"].get<bool>());
    EXPECT_EQ(body["code"], "invalid_step");
    ASSERT_FALSE(body["errors"].empty());
    EXPECT_EQ(body["errors"][0]["kind"], c.expected_kind);
    if (c.expected_subsystem[0] != '\0') {
      EXPECT_EQ(body["errors"][0]["subsystem"], c.expected_subsystem);
    }
  }
  EXPECT_EQ(read_disk(), disk_before);

  // Disjoint compound steps still save cleanly with HTTP 200.
  const Response ok_save = api.PostRoutineSave(json{
      {"name", "main_auto"},
      {"steps", {"parallel mpcc leg_a & do py_intake_spin & do py_short_kind"}}}
                                                   .dump());
  EXPECT_EQ(ok_save.status, 200) << ok_save.body;
  EXPECT_TRUE(json::parse(ok_save.body)["ok"].get<bool>());

  fs::remove_all(root);
}

// The page opens on the routine the robot starts on. REQ-DEV-14
TEST(AutoProjectTest, NamesTheDefaultRoutine) {
  const fs::path root = CreateRobotWorkspace("default_routine");
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";
  std::string without;
  {
    std::ifstream in(auto_toml, std::ios::binary);
    without.assign(std::istreambuf_iterator<char>(in), {});
  }
  ASSERT_EQ(without.find("default_routine"), std::string::npos);
  AutoApi api(Options{.robot_dir = root});
  EXPECT_EQ(json::parse(api.GetProject().body)["default_routine"], "");

  const std::string header = "period_us = 20000\n";
  std::string with = without;
  const std::size_t pos = with.find(header);
  ASSERT_NE(pos, std::string::npos);
  with.insert(pos + header.size(), "default_routine = \"score_two\"\n");
  const auto reload = [&api] {
    return json::parse(api.HandleRequest("POST", "/api/reload", "", "{}").body);
  };
  WriteTextFile(auto_toml, with);
  EXPECT_EQ(reload()["default_routine"], "score_two");

  // A reload forgets one that is gone.
  WriteTextFile(auto_toml, without);
  EXPECT_EQ(reload()["default_routine"], "");
  fs::remove_all(root);
}

}  // namespace
}  // namespace studio::auto_builder
