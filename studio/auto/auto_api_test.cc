// Unit and loopback HTTP tests for //studio/auto:auto_builder and AutoApi.

#include "studio/auto/auto_api.h"

#include <gtest/gtest.h>
#include <sys/stat.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <numbers>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_test_util.h"
#include "studio/http/loopback_test_util.h"
#include "talOS/process/test_support.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;
using studio::auto_builder::testing::CreateTempWorkspace;
using studio::auto_builder::testing::LocalTcpServer;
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
  return CreateTempWorkspace(WorkspaceShape::kOneDriveMotor);
}

// REQ-SAFE-35
TEST(AutoApiSecurityTest, AllowedHostOriginAndContentTypeGuardLoopback) {
  EXPECT_TRUE(studio::http::AllowedHost("127.0.0.1:5806", 5806));
  EXPECT_TRUE(studio::http::AllowedHost("localhost:5806", 5806));
  EXPECT_TRUE(studio::http::AllowedHost("[::1]:5806", 5806));
  EXPECT_TRUE(studio::http::AllowedHost("localhost", 80));

  EXPECT_FALSE(studio::http::AllowedHost("127.0.0.1:5807", 5806));
  EXPECT_FALSE(studio::http::AllowedHost("attacker.example:5806", 5806));
  EXPECT_FALSE(studio::http::AllowedHost("127.0.0.1:05806", 5806));
  EXPECT_FALSE(studio::http::AllowedHost("", 5806));

  EXPECT_EQ(studio::http::AllowedOrigin("http://127.0.0.1:5174"),
            "http://127.0.0.1:5174");
  EXPECT_EQ(studio::http::AllowedOrigin("http://localhost:5800"),
            "http://localhost:5800");
  EXPECT_EQ(studio::http::AllowedOrigin("http://[::1]:5806"),
            "http://[::1]:5806");
  EXPECT_TRUE(studio::http::AllowedOrigin("https://127.0.0.1:5806").empty());
  EXPECT_TRUE(studio::http::AllowedOrigin("http://evil.example:5806").empty());
  EXPECT_TRUE(studio::http::AllowedOrigin("*").empty());
  EXPECT_TRUE(studio::http::AllowedOrigin("null").empty());

  EXPECT_TRUE(studio::http::IsJsonContentType("application/json"));
  EXPECT_TRUE(
      studio::http::IsJsonContentType("APPLICATION/JSON; charset=utf-8"));
  EXPECT_TRUE(
      studio::http::IsJsonContentType(" application/json ; charset=utf-8 "));
  EXPECT_FALSE(studio::http::IsJsonContentType(""));
  EXPECT_FALSE(studio::http::IsJsonContentType("text/plain"));
  EXPECT_FALSE(
      studio::http::IsJsonContentType("application/x-www-form-urlencoded"));
  EXPECT_FALSE(studio::http::IsJsonContentType("application/json+extra"));
}

TEST(AutoApiWorkspaceTest, ProjectEvaluateSaveAndValidateRoundTrip) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);

  // 1. GET /api/project
  const Response proj_res = api.GetProject();
  ASSERT_EQ(proj_res.status, 200);
  const json proj = json::parse(proj_res.body);
  EXPECT_EQ(proj["mode"], "workspace");
  EXPECT_EQ(proj["field"]["length_m"], 16.5);
  EXPECT_EQ(proj["field"]["width_m"], 8.2);
  EXPECT_DOUBLE_EQ(proj["dynamics"]["mass_kg"], 58.0);
  EXPECT_DOUBLE_EQ(proj["dynamics"]["cg_height_m"], 0.25);
  EXPECT_DOUBLE_EQ(proj["dynamics"]["drive_gear_ratio"], 6.75);
  EXPECT_EQ(proj["config_sha256"].get<std::string>().size(), 64u);
  ASSERT_EQ(proj["paths"].size(), 1u);
  EXPECT_EQ(proj["paths"][0]["name"], "sample_path");
  EXPECT_EQ(proj["routines"].size(), 1u);
  EXPECT_EQ(proj["poses"].size(), 1u);
  EXPECT_EQ(proj["actions"].size(), 1u);

  // 2. POST /api/evaluate (Blue vs Red flip + dynamics_override)
  const json blue_req = {{"spec", proj["paths"][0]["spec"]},
                         {"alliance", "blue"}};
  const Response blue_res = api.PostEvaluate(blue_req.dump());
  ASSERT_EQ(blue_res.status, 200);
  const json blue = json::parse(blue_res.body);
  ASSERT_TRUE(blue["ok"].get<bool>()) << blue.dump();
  EXPECT_EQ(blue["solver_source"], "cpp");
  EXPECT_GT(blue["duration_s"].get<double>(), 1.0);
  ASSERT_GT(blue["samples"].size(), 10u);
  EXPECT_EQ(blue["samples"][0]["wheel_grip"].size(), 4u);

  const json red_req = {
      {"spec", proj["paths"][0]["spec"]},
      {"alliance", "red"},
      {"dynamics_override", {{"traction_coefficient", 0.65}}},
  };
  const Response red_res = api.PostEvaluate(red_req.dump());
  ASSERT_EQ(red_res.status, 200);
  const json red = json::parse(red_res.body);
  ASSERT_TRUE(red["ok"].get<bool>()) << red.dump();
  EXPECT_NEAR(blue["samples"][0]["x_m"].get<double>() +
                  red["samples"][0]["x_m"].get<double>(),
              0.0, 1e-3);
  EXPECT_GT(red["duration_s"].get<double>(), blue["duration_s"].get<double>());

  // 3. POST /api/path/save canonical round-trip + updated config_sha256
  const std::string initial_cfg_sha = proj["config_sha256"].get<std::string>();
  json edited_spec = proj["paths"][0]["spec"];
  edited_spec["waypoints"][1]["x_m"] = 5.6;
  const Response save_res = api.PostPathSave(json{
      {"file_path", "trajectories/sample_path.path.json"},
      {"spec", edited_spec}}.dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json saved = json::parse(save_res.body);
  ASSERT_TRUE(saved["ok"].get<bool>()) << saved.dump();
  const std::string disk_text =
      ReadTextFile(root / "main_processor" / "configuration" / "trajectories" /
                   "sample_path.path.json");
  EXPECT_EQ(disk_text, saved["canonical_json"].get<std::string>());
  EXPECT_EQ(Sha256Hex(disk_text), saved["sha256"].get<std::string>());
  EXPECT_EQ(saved["config_sha256"].get<std::string>().size(), 64u);
  EXPECT_NE(saved["config_sha256"].get<std::string>(), initial_cfg_sha);

  // Canonical serialization idempotence: re-saving yields identical bytes.
  const Response save2_res = api.PostPathSave(json{
      {"file_path", "trajectories/sample_path.path.json"},
      {"spec", edited_spec}}.dump());
  ASSERT_EQ(save2_res.status, 200);
  EXPECT_EQ(json::parse(save2_res.body)["canonical_json"],
            saved["canonical_json"]);

  // 4. POST /api/routine/validate preserves comments and never writes disk
  const std::string orig_toml =
      ReadTextFile(root / "main_processor" / "configuration" / "subsystems" /
                   "autonomous.toml");
  const Response val_res = api.PostRoutineValidate(json{
      {"name", "center_auto"},
      {"steps",
       {"start intake_on", "mpcc sample_path", "drive_to score_pose",
        "wait 0.4", "stop intake:auto"}},
      {"start_pose", {{"x_m", 1.8}, {"y_m", 4.1}, {"yaw_rad", 0.0}}},
  }
                                                       .dump());
  ASSERT_EQ(val_res.status, 200);
  const json val = json::parse(val_res.body);
  EXPECT_TRUE(val["ok"].get<bool>()) << val.dump();
  const std::string diff = val["unified_diff"].get<std::string>();
  EXPECT_NE(val["toml_snippet"].get<std::string>().find("start_x_m = 1.800"),
            std::string::npos);
  EXPECT_NE(diff.find("+  \"start intake_on\","), std::string::npos);
  EXPECT_NE(diff.find(" # Keep trailing comment verbatim."), std::string::npos);
  EXPECT_EQ(diff.find("-# Keep routine comment verbatim."), std::string::npos);
  EXPECT_EQ(ReadTextFile(root / "main_processor" / "configuration" /
                         "subsystems" / "autonomous.toml"),
            orig_toml);

  const Response bad_val = api.PostRoutineValidate(json{
      {"name", "center_auto"},
      {"steps", {"mpcc missing_path", "bogus 1"}}}.dump());
  const json bad_j = json::parse(bad_val.body);
  EXPECT_FALSE(bad_j["ok"].get<bool>());
  EXPECT_EQ(bad_j["errors"].size(), 2u);
}

TEST(AutoApiWorkspaceTest, RelativeConfigPathResolvesAndHashesConfig) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path orig_cwd = fs::current_path();
  struct RestoreCwd {
    fs::path prev;
    ~RestoreCwd() {
      std::error_code ec;
      fs::current_path(prev, ec);
    }
  } guard{orig_cwd};

  fs::current_path(root / "main_processor" / "configuration");
  Options opts;
  opts.config_path = fs::path("robot.toml");
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);

  const json proj = json::parse(api.GetProject().body);
  EXPECT_EQ(proj["mode"], "workspace");
  EXPECT_FALSE(proj["robot_dir"].get<std::string>().empty());
  EXPECT_EQ(proj["config_sha256"].get<std::string>().size(), 64u);

  fs::current_path(orig_cwd);
}

TEST(AutoApiSaveSafetyTest, RefusesDemoTraversalSymlinkAndPermissionDenied) {
  // Demo mode strictly refuses writes with 403 demo_readonly.
  {
    Options demo_opts;
    demo_opts.demo = true;
    AutoApi demo_api(demo_opts);
    const json proj = json::parse(demo_api.GetProject().body);
    const Response r = demo_api.PostPathSave(json{
        {"file_path", "trajectories/x.path.json"},
        {"spec", proj["paths"][0]["spec"]}}.dump());
    EXPECT_EQ(r.status, 403);
    const json j = json::parse(r.body);
    EXPECT_FALSE(j["ok"].get<bool>());
    EXPECT_EQ(j["code"], "demo_readonly");
  }

  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  const json spec = proj["paths"][0]["spec"];

  // Path traversal & out-of-directory paths must be refused (400 invalid_path).
  for (const char* bad_path :
       {"../escape.path.json", "trajectories/../escape.path.json",
        "/tmp/abs.path.json", "subsystems/wrong_dir.path.json",
        "trajectories/not_a_path.txt", "trajectories\\win.path.json"}) {
    const Response r =
        api.PostPathSave(json{{"file_path", bad_path}, {"spec", spec}}.dump());
    EXPECT_EQ(r.status, 400) << bad_path;
    const json j = json::parse(r.body);
    EXPECT_EQ(j["code"], "invalid_path") << bad_path;
  }

  // Symlink escaping trajectories/ must be refused.
  const fs::path outside = root / "outside_dir";
  fs::create_directories(outside);
  const fs::path link = api.trajectories_dir() / "escape_link.path.json";
  fs::create_symlink(outside / "pwn.path.json", link);
  {
    const Response r = api.PostPathSave(json{
        {"file_path", "trajectories/escape_link.path.json"},
        {"spec", spec}}.dump());
    EXPECT_EQ(r.status, 400);
    EXPECT_EQ(json::parse(r.body)["code"], "invalid_path");
    EXPECT_FALSE(fs::exists(outside / "pwn.path.json"));
  }
  fs::remove(link);

  // Permission denied on read-only trajectories/ returns 403 permission_denied.
  if (::geteuid() != 0) {
    ASSERT_EQ(::chmod(api.trajectories_dir().c_str(), 0555), 0);
    const Response r = api.PostPathSave(json{
        {"file_path", "trajectories/readonly_test.path.json"},
        {"spec", spec}}.dump());
    EXPECT_EQ(r.status, 403) << r.body;
    EXPECT_EQ(json::parse(r.body)["code"], "permission_denied");
    ASSERT_EQ(::chmod(api.trajectories_dir().c_str(), 0755), 0);
  }

  // Symlinked trajectories/ directory itself pointing outside config_dir_ must
  // be refused so saves cannot redirect out of configuration root.
  fs::remove_all(api.trajectories_dir());
  fs::create_symlink(outside, api.trajectories_dir());
  {
    const Response r = api.PostPathSave(json{
        {"file_path", "trajectories/redirected.path.json"},
        {"spec", spec}}.dump());
    EXPECT_EQ(r.status, 400) << r.body;
    EXPECT_EQ(json::parse(r.body)["code"], "invalid_path");
    EXPECT_FALSE(fs::exists(outside / "redirected.path.json"));
  }
}

// REQ-SAFE-35
TEST(AutoApiSaveSafetyTest, RejectsEmptyStemDotfilesAndSubdirectories) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  const json spec = proj["paths"][0]["spec"];

  for (const char* bad_path : {
           "trajectories/.path.json",
           ".path.json",
           "trajectories/.hidden.path.json",
           ".hidden.path.json",
           "trajectories/..path.json",
           "trajectories/-leading_dash.path.json",
           "trajectories/has space.path.json",
           "trajectories/sub/nested.path.json",
           "trajectories/a/b/deep.path.json",
       }) {
    const Response save_r =
        api.PostPathSave(json{{"file_path", bad_path}, {"spec", spec}}.dump());
    EXPECT_EQ(save_r.status, 400) << bad_path;
    EXPECT_EQ(json::parse(save_r.body)["code"], "invalid_path") << bad_path;

    const Response del_r =
        api.PostPathDelete(json{{"file_path", bad_path}}.dump());
    EXPECT_EQ(del_r.status, 400) << bad_path;
    EXPECT_EQ(json::parse(del_r.body)["code"], "invalid_path") << bad_path;

    const Response ren_r = api.PostPathRename(json{
        {"from_file_path", "trajectories/sample_path.path.json"},
        {"to_file_path", bad_path}}.dump());
    EXPECT_EQ(ren_r.status, 400) << bad_path;
    EXPECT_EQ(json::parse(ren_r.body)["code"], "invalid_path") << bad_path;
  }

  EXPECT_FALSE(fs::exists(api.trajectories_dir() / ".path.json"));
  EXPECT_FALSE(fs::exists(api.trajectories_dir() / ".hidden.path.json"));
  EXPECT_FALSE(fs::exists(api.trajectories_dir() / "sub"));
  EXPECT_TRUE(fs::exists(api.trajectories_dir() / "sample_path.path.json"));
}

// REQ-DEV-13
TEST(AutoApiWorkspaceTest,
     InformationalEventMarkerKeepsEmptyActionOnRoundTrip) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path path_file = root / "main_processor" / "configuration" /
                             "trajectories" / "sample_path.path.json";
  WriteTextFile(
      path_file,
      "{\n"
      "  \"version\": 2,\n"
      "  \"name\": \"sample_path\",\n"
      "  \"sample_spacing_m\": 0.1,\n"
      "  \"default_corridor_m\": 0.35,\n"
      "  \"default_max_speed_mps\": 3.8,\n"
      "  \"default_max_accel_mps2\": 4.0,\n"
      "  \"waypoints\": [\n"
      "    {\"x_m\": 1.8, \"y_m\": 4.1, \"yaw_rad\": 0, \"stop\": true},\n"
      "    {\"x_m\": 5.2, \"y_m\": 5.4, \"yaw_rad\": 0.4},\n"
      "    {\"x_m\": 7.6, \"y_m\": 3.2, \"yaw_rad\": 0, \"stop\": true}\n"
      "  ],\n"
      "  \"events\": [\n"
      "    {\"name\": \"checkpoint_note\", \"s_m\": 1.0, \"action\": \"\"},\n"
      "    {\"name\": \"deploy\", \"s_m\": 2.0, \"action\": \"intake_on\"}\n"
      "  ]\n"
      "}\n");

  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);
  const json proj = json::parse(api.GetProject().body);
  ASSERT_EQ(proj["paths"].size(), 1u);
  const json& events = proj["paths"][0]["spec"]["events"];
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0]["name"], "checkpoint_note");
  EXPECT_EQ(events[0]["action"], "");
  EXPECT_EQ(events[1]["name"], "deploy");
  EXPECT_EQ(events[1]["action"], "intake_on");

  // Re-saving the UI spec must keep the informational marker action empty.
  const Response save_res = api.PostPathSave(json{
      {"file_path", "trajectories/sample_path.path.json"},
      {"spec", proj["paths"][0]["spec"]}}.dump());
  ASSERT_EQ(save_res.status, 200) << save_res.body;

  AutoApi reloaded(opts);
  const json proj2 = json::parse(reloaded.GetProject().body);
  const json& events2 = proj2["paths"][0]["spec"]["events"];
  ASSERT_EQ(events2.size(), 2u);
  EXPECT_EQ(events2[0]["name"], "checkpoint_note");
  EXPECT_EQ(events2[0]["action"], "");
  EXPECT_EQ(events2[1]["action"], "intake_on");
}

TEST(AutoApiManifestTest, ThreeStateComparisonRedirectRefusalAndOneMiBCap) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveTestRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);
  const std::string local_sha = api.config_sha256();
  ASSERT_EQ(local_sha.size(), 64u);

  // 1. Matches
  {
    const std::string body =
        json{{"config_sha256", local_sha},
             {"declared_subsystems", {"drivetrain", "autonomous"}}}
            .dump();
    LocalTcpServer srv(
        "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
        "Content-Length: " +
        std::to_string(body.size()) + "\r\n\r\n" + body);
    const Response res = api.GetRobotManifest("target=" + srv.target());
    ASSERT_EQ(res.status, 200);
    const json j = json::parse(res.body);
    ASSERT_TRUE(j["ok"].get<bool>()) << j.dump();
    EXPECT_EQ(j["config_status"], "matches");
    EXPECT_EQ(j["config_sha256"], local_sha);
  }

  // 2. Differs
  {
    const std::string other_sha(64, 'f');
    const std::string body = json{{"config_sha256", other_sha}}.dump();
    LocalTcpServer srv(
        "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
        "Content-Length: " +
        std::to_string(body.size()) + "\r\n\r\n" + body);
    const Response res = api.GetRobotManifest("target=" + srv.target());
    const json j = json::parse(res.body);
    ASSERT_TRUE(j["ok"].get<bool>());
    EXPECT_EQ(j["config_status"], "differs");
  }

  // 3. Unknown (empty config_sha256 on //:sim / source launch)
  {
    const std::string body = json{{"config_sha256", ""}}.dump();
    LocalTcpServer srv(
        "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
        "Content-Length: " +
        std::to_string(body.size()) + "\r\n\r\n" + body);
    const Response res = api.GetRobotManifest("target=" + srv.target());
    const json j = json::parse(res.body);
    ASSERT_TRUE(j["ok"].get<bool>());
    EXPECT_EQ(j["config_status"], "unknown");
  }

  // 4. Redirect refused (302)
  {
    LocalTcpServer srv(
        "HTTP/1.0 302 Found\r\nLocation: http://127.0.0.1:9/evil\r\n\r\n");
    const Response res = api.GetRobotManifest("target=" + srv.target());
    const json j = json::parse(res.body);
    EXPECT_FALSE(j["ok"].get<bool>());
    EXPECT_NE(j["error"].get<std::string>().find("redirect refused"),
              std::string::npos);
  }

  // 5. > 1 MiB cap rejected
  {
    const std::string huge(kMaxManifestResponseBytes + 4096, 'a');
    LocalTcpServer srv(
        "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
        "\r\n" +
        huge);
    const Response res = api.GetRobotManifest("target=" + srv.target());
    const json j = json::parse(res.body);
    EXPECT_FALSE(j["ok"].get<bool>());
    EXPECT_NE(j["error"].get<std::string>().find("1 MiB"), std::string::npos);
  }

  // 6. Invalid target syntax rejected
  {
    const Response res =
        api.GetRobotManifest("target=http%3A%2F%2F127.0.0.1%3A5800%2Ffoo");
    const json j = json::parse(res.body);
    EXPECT_FALSE(j["ok"].get<bool>());
  }
}

// REQ-SAFE-35
TEST(AutoBuilderLoopbackBinaryTest, ServesBuiltUiEnforcesCsrfAndAsyncManifest) {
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
  ASSERT_GT(port, 0);

  // Built UI served at / and /auto.
  const HttpReply index = SendHttp(port, "GET", "/");
  EXPECT_EQ(index.status, 200);
  EXPECT_NE(index.body.find("Autonomous Path Builder"), std::string::npos);

  const HttpReply alias = SendHttp(port, "GET", "/auto");
  EXPECT_EQ(alias.status, 200);
  EXPECT_EQ(alias.body, index.body);

  // DNS-rebinding Host check rejects non-loopback Host and duplicate Host.
  const HttpReply bad_host =
      SendLoopbackHttp(port, {.method = "GET",
                              .target = "/api/project",
                              .host = "evil.example:" + std::to_string(port)});
  EXPECT_EQ(bad_host.status, 403);

  const HttpReply dup_host = SendLoopbackHttp(
      port,
      {.method = "GET",
       .target = "/api/project",
       .extra_headers = "Host: 127.0.0.1:" + std::to_string(port) + "\r\n"});
  EXPECT_EQ(dup_host.status, 400);

  // Cross-origin CSRF checks refuse non-loopback or duplicate Origin on
  // GET /api/project, POST /api/path/save, and GET /api/robot/manifest.
  const HttpReply bad_origin_get = SendLoopbackHttp(
      port, {.method = "GET",
             .target = "/api/project",
             .extra_headers = "Origin: http://evil.example\r\n"});
  EXPECT_EQ(bad_origin_get.status, 403);

  const HttpReply dup_origin = SendLoopbackHttp(
      port, {.method = "GET",
             .target = "/api/project",
             .extra_headers = "Origin: http://127.0.0.1:5174\r\n"
                              "Origin: http://127.0.0.1:5174\r\n"});
  EXPECT_EQ(dup_origin.status, 403);

  const HttpReply bad_origin_manifest = SendLoopbackHttp(
      port, {.method = "GET",
             .target = "/api/robot/manifest?target=127.0.0.1:1",
             .extra_headers = "Origin: http://evil.example\r\n"});
  EXPECT_EQ(bad_origin_manifest.status, 403);

  // Loopback /api/project + /api/evaluate round-trip over HTTP.
  const HttpReply proj_rep = SendHttp(port, "GET", "/api/project");
  ASSERT_EQ(proj_rep.status, 200);
  const json proj = json::parse(proj_rep.body);
  EXPECT_EQ(proj["mode"], "workspace");
  const std::string local_sha = proj["config_sha256"].get<std::string>();
  EXPECT_EQ(local_sha.size(), 64u);

  const std::string save_payload = json{
      {"file_path", "trajectories/csrf_probe.path.json"},
      {"spec",
       proj["paths"][0]["spec"]}}.dump();
  const fs::path probe_path = root / "main_processor" / "configuration" /
                              "trajectories" / "csrf_probe.path.json";

  // Non-loopback Origin on POST /api/path/save -> 403, nothing written.
  const HttpReply csrf_save = SendLoopbackHttp(
      port, {.method = "POST",
             .target = "/api/path/save",
             .body = save_payload,
             .extra_headers = "Origin: https://evil.example\r\n"});
  EXPECT_EQ(csrf_save.status, 403);
  EXPECT_FALSE(fs::exists(probe_path));

  // Simple-request Content-Type: text/plain on POST -> 415, nothing written.
  const HttpReply text_save =
      SendLoopbackHttp(port, {.method = "POST",
                              .target = "/api/path/save",
                              .body = save_payload,
                              .content_type = "text/plain"});
  EXPECT_EQ(text_save.status, 415);
  EXPECT_FALSE(fs::exists(probe_path));

  // Loopback Origin + application/json; charset=utf-8 -> 200 + CORS echo.
  const HttpReply ok_save = SendLoopbackHttp(
      port, {.method = "POST",
             .target = "/api/path/save",
             .body = save_payload,
             .extra_headers = "Origin: http://127.0.0.1:5174\r\n",
             .content_type = "application/json; charset=utf-8"});
  ASSERT_EQ(ok_save.status, 200) << ok_save.body;
  EXPECT_NE(ok_save.headers.find(
                "Access-Control-Allow-Origin: http://127.0.0.1:5174"),
            std::string::npos);
  EXPECT_TRUE(fs::exists(probe_path));

  // Re-fetch local config_sha256 after save for manifest comparison below.
  const json proj_after_save =
      json::parse(SendHttp(port, "GET", "/api/project").body);
  const std::string updated_sha =
      proj_after_save["config_sha256"].get<std::string>();
  ASSERT_EQ(updated_sha.size(), 64u);

  // Offloaded /api/robot/manifest must not block the uWS event loop while
  // waiting on a slow/hung target: hold the mock server open and prove
  // POST /api/evaluate answers 200 before the mock server releases.
  const std::string manifest_body = json{{"config_sha256", updated_sha}}.dump();
  LocalTcpServer hold_srv(
      "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
      "Content-Length: " +
          std::to_string(manifest_body.size()) + "\r\n\r\n" + manifest_body,
      LocalTcpServer::Reply::kAfterRelease);
  HttpReply manifest_rep;
  std::thread manifest_client([&]() {
    manifest_rep = SendHttp(port, "GET",
                            "/api/robot/manifest?target=" + hold_srv.target());
  });
  hold_srv.WaitUntilAccepted();

  const HttpReply eval_rep = SendHttp(
      port, "POST", "/api/evaluate",
      json{{"spec", proj["paths"][0]["spec"]}, {"alliance", "blue"}}.dump());
  ASSERT_EQ(eval_rep.status, 200);
  const json eval = json::parse(eval_rep.body);
  ASSERT_TRUE(eval["ok"].get<bool>());
  EXPECT_EQ(eval["solver_source"], "cpp");

  hold_srv.Release();
  manifest_client.join();
  ASSERT_EQ(manifest_rep.status, 200) << manifest_rep.body;
  const json manifest_json = json::parse(manifest_rep.body);
  ASSERT_TRUE(manifest_json["ok"].get<bool>()) << manifest_json.dump();
  EXPECT_EQ(manifest_json["config_status"], "matches");

  // Unsupported method returns 405.
  const HttpReply del_rep = SendHttp(port, "DELETE", "/api/project");
  EXPECT_EQ(del_rep.status, 405);

  (void)server.Stop();
}

// Guards: Studio Auto discovers drive motor_type (kraken_x44 / falcon_500 /
// kraken_x60), tightest drive max_velocity_rps (ignoring steer motors), and
// autonomous.toml max_linear_mps/max_angular_radps; exposes exact module speed
// peaks and limits in /api/project and /api/evaluate; honors
// dynamics_override.max_module_speed_mps; and warns when exceeding
// autonomous.toml max_linear_mps.
// REQ-DEV-15
TEST(AutoApiWorkspaceTest,
     DiscoversMotorTypeWheelRpsAutonomousCapsAndOverrides) {
  constexpr double kTau = 2.0 * std::numbers::pi;
  constexpr double kWheelRadiusM = 0.0508;
  constexpr double kGearRatio = 6.75;

  // 1. Default workspace (kraken_x60, uncapped max_wheel_rps, no auto caps).
  const ScopedTempDir base_ws = MakeWorkspace();
  const fs::path& base_root = base_ws.path();
  {
    Options opts;
    opts.robot_dir = base_root;
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    const json& dyn = proj["dynamics"];
    EXPECT_EQ(dyn["motor_type"], "kraken_x60");
    EXPECT_DOUBLE_EQ(dyn["max_wheel_rps"].get<double>(), 0.0);
    const double expected_x60 = kTau * kWheelRadiusM * (100.0 / kGearRatio);
    EXPECT_NEAR(dyn["max_module_speed_mps"].get<double>(), expected_x60, 1e-6);
    EXPECT_FALSE(dyn.contains("auto_max_linear_mps"));
    EXPECT_FALSE(dyn.contains("auto_max_angular_radps"));
  }

  // 2. Kraken X44 + tightest drive max_velocity_rps (ignoring steer 100 rps)
  //    + autonomous.toml max_linear_mps / max_angular_radps.
  const ScopedTempDir x44_ws = MakeWorkspace();
  const fs::path& x44_root = x44_ws.path();
  const fs::path cfg = x44_root / "main_processor" / "configuration";
  WriteTextFile(cfg / "subsystems" / "drivetrain.toml",
                "[subsystem]\n"
                "name = \"drivetrain\"\n"
                "node = \"//main_processor/drivetrain:node\"\n"
                "period_us = 5000\n"
                "max_steer_radps = 24.0\n"
                "\n"
                "[motors.front_left_drive]\n"
                "type = \"TalonFX\"\n"
                "motor_type = \"kraken_x44\"\n"
                "bus = \"can_s2\"\n"
                "can_id = 1\n"
                "supply_limit_a = 45.0\n"
                "stator_limit_a = 80.0\n"
                "max_voltage = 12.0\n"
                "sensor_to_mechanism_ratio = 6.75\n"
                "max_velocity_rps = 14.5\n"
                "\n"
                "[motors.front_right_drive]\n"
                "type = \"TalonFX\"\n"
                "motor_type = \"kraken_x44\"\n"
                "bus = \"can_s2\"\n"
                "can_id = 3\n"
                "supply_limit_a = 45.0\n"
                "stator_limit_a = 80.0\n"
                "max_voltage = 12.0\n"
                "sensor_to_mechanism_ratio = 6.75\n"
                "max_velocity_rps = 12.0\n"
                "\n"
                "[motors.front_left_steer]\n"
                "type = \"TalonFX\"\n"
                "bus = \"can_s2\"\n"
                "can_id = 2\n"
                "max_velocity_rps = 100.0\n");

  WriteTextFile(cfg / "subsystems" / "autonomous.toml",
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "max_linear_mps = 2.4\n"
                "max_angular_radps = 5.5\n"
                "routines = [\"center_auto\"]\n"
                "\n"
                "[trajectories]\n"
                "sample_path = \"../trajectories/sample_path.path.json\"\n"
                "\n"
                "[subsystem.routine.center_auto]\n"
                "steps = [\"mpcc sample_path\"]\n");

  {
    Options opts;
    opts.robot_dir = x44_root;
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    const json& dyn = proj["dynamics"];
    EXPECT_EQ(dyn["motor_type"], "kraken_x44");
    EXPECT_DOUBLE_EQ(dyn["max_wheel_rps"].get<double>(), 12.0);
    const double expected_capped = kTau * kWheelRadiusM * 12.0;
    EXPECT_NEAR(dyn["max_module_speed_mps"].get<double>(), expected_capped,
                1e-6);
    ASSERT_TRUE(dyn.contains("auto_max_linear_mps"));
    ASSERT_TRUE(dyn.contains("auto_max_angular_radps"));
    EXPECT_DOUBLE_EQ(dyn["auto_max_linear_mps"].get<double>(), 2.4);
    EXPECT_DOUBLE_EQ(dyn["auto_max_angular_radps"].get<double>(), 5.5);

    // Evaluate fast path: peak_module_speed_mps bounded by hardware cap and
    // auto_speed_cap_exceeded notice emitted for autonomous.toml
    // max_linear_mps.
    const json fast_spec = proj["paths"][0]["spec"];
    const json fast_eval = json::parse(
        api.PostEvaluate(json{{"spec", fast_spec}, {"alliance", "blue"}}.dump())
            .body);
    ASSERT_TRUE(fast_eval["ok"].get<bool>()) << fast_eval.dump();
    EXPECT_NEAR(fast_eval["hardware_max_module_speed_mps"].get<double>(),
                expected_capped, 1e-6);
    EXPECT_GT(fast_eval["peak_module_speed_mps"].get<double>(), 2.4);
    EXPECT_LE(fast_eval["peak_module_speed_mps"].get<double>(),
              expected_capped + 1e-3);
    // the time is the robot's, held to 2.4 m/s, not the author's.
    EXPECT_GE(fast_eval["duration_s"].get<double>(),
              fast_eval["total_length_m"].get<double>() / 2.4);
    bool saw_auto_cap_warn = false;
    for (const auto& w : fast_eval["warnings"]) {
      if (w["kind"] == "auto_speed_cap_exceeded") {
        saw_auto_cap_warn = true;
        EXPECT_NE(w["message"].get<std::string>().find(
                      "autonomous.toml max_linear_mps"),
                  std::string::npos);
      }
    }
    EXPECT_TRUE(saw_auto_cap_warn) << fast_eval["warnings"].dump();

    // Slower path staying below 2.4 m/s does not emit auto_speed_cap_exceeded.
    json slow_spec = fast_spec;
    slow_spec["default_max_speed_mps"] = 2.0;
    const json slow_eval = json::parse(
        api.PostEvaluate(json{{"spec", slow_spec}, {"alliance", "blue"}}.dump())
            .body);
    ASSERT_TRUE(slow_eval["ok"].get<bool>()) << slow_eval.dump();
    for (const auto& w : slow_eval["warnings"]) {
      EXPECT_NE(w["kind"], "auto_speed_cap_exceeded");
    }

    // dynamics_override.max_module_speed_mps clamps module speed & slows path.
    const json ov_eval =
        json::parse(api.PostEvaluate(json{{"spec", fast_spec},
                                          {"alliance", "blue"},
                                          {"dynamics_override",
                                           {{"max_module_speed_mps", 2.0}}}}
                                         .dump())
                        .body);
    ASSERT_TRUE(ov_eval["ok"].get<bool>()) << ov_eval.dump();
    EXPECT_NEAR(ov_eval["hardware_max_module_speed_mps"].get<double>(), 2.0,
                1e-6);
    EXPECT_LE(ov_eval["peak_module_speed_mps"].get<double>(), 2.0 + 1e-3);
    EXPECT_GT(ov_eval["duration_s"].get<double>(),
              fast_eval["duration_s"].get<double>());

    // Invalid max_module_speed_mps override fails closed.
    for (const json& bad_val : {json(0.0), json(-2.0), json("fast")}) {
      const json bad_eval = json::parse(
          api.PostEvaluate(json{{"spec", fast_spec},
                                {"alliance", "blue"},
                                {"dynamics_override",
                                 {{"max_module_speed_mps", bad_val}}}}
                               .dump())
              .body);
      EXPECT_FALSE(bad_eval["ok"].get<bool>()) << bad_val.dump();
    }
  }

  // 3. Falcon 500 without max_velocity_rps exposes Falcon 500 free speed.
  const ScopedTempDir f500_ws = MakeWorkspace();
  const fs::path& f500_root = f500_ws.path();
  WriteTextFile(f500_root / "main_processor" / "configuration" / "subsystems" /
                    "drivetrain.toml",
                "[subsystem]\n"
                "name = \"drivetrain\"\n"
                "node = \"//main_processor/drivetrain:node\"\n"
                "period_us = 5000\n"
                "\n"
                "[motors.front_left_drive]\n"
                "type = \"TalonFX\"\n"
                "motor_type = \"falcon_500\"\n"
                "bus = \"can_s2\"\n"
                "can_id = 1\n"
                "supply_limit_a = 45.0\n"
                "stator_limit_a = 80.0\n"
                "max_voltage = 12.0\n"
                "sensor_to_mechanism_ratio = 6.75\n");
  {
    Options opts;
    opts.robot_dir = f500_root;
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    const json& dyn = proj["dynamics"];
    EXPECT_EQ(dyn["motor_type"], "falcon_500");
    EXPECT_DOUBLE_EQ(dyn["max_wheel_rps"].get<double>(), 0.0);
    const double expected_f500 =
        kTau * kWheelRadiusM * ((6380.0 / 60.0) / kGearRatio);
    EXPECT_NEAR(dyn["max_module_speed_mps"].get<double>(), expected_f500, 1e-6);
  }
}

// Guards: PatchAutonomousToml patches existing `[subsystem.routine.<name>]`
// sections in place so saving, renaming, clearing start_pose, or emptying
// `steps` preserves all non-Studio keys and comments verbatim without
// duplicating Studio-owned keys.
// REQ-DEV-14, REQ-SAFE-35
TEST(AutoApiWorkspaceTest,
     RoutineUpsertRenameAndClearStartPosePreserveCustomKeysAndComments) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path auto_toml = root / "main_processor" / "configuration" /
                             "subsystems" / "autonomous.toml";

  WriteTextFile(auto_toml,
                "# Top file comment.\n"
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "routines = [\"center_auto\", \"partial_auto\", "
                "\"no_steps_auto\"]\n"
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
                "\n"
                "# Routine header banner.\n"
                "[subsystem.routine.center_auto]  # primary match auto\n"
                "# Shooter and feeder tuning\n"
                "shooter_velocity_rps = 72.5\n"
                "intake_velocity_rps = 45.0\n"
                "feed_velocity_rps = 30.0\n"
                "feed_duration_us = 450000\n"
                "\n"
                "# Start pose note\n"
                "start_x_m = 1.800  # alliance origin\n"
                "start_y_m = 4.100\n"
                "start_yaw_rad = 0.0000\n"
                "# Routine steps\n"
                "steps = [\n"
                "  \"mpcc sample_path\",\n"
                "  \"wait 0.25\",\n"
                "]\n"
                "# Post-step timeout overrides\n"
                "spinup_timeout_s = 1.5\n"
                "drive_timeout_s = 3.25\n"
                "\n"
                "[subsystem.routine.partial_auto]\n"
                "start_x_m = 1.000\n"
                "drive_timeout_s = 2.0\n"
                "custom_tags = [\n"
                "  \"alpha\",\n"
                "  \"beta\",\n"
                "]\n"
                "notes = \"\"\"\n"
                "start_x_m = 99.0\n"
                "steps = []\n"
                "\"\"\"\n"
                "'steps' = [\"wait 0.2\"]\n"
                "\n"
                "[subsystem.routine.no_steps_auto]\n"
                "# Custom-only routine before Studio adds steps\n"
                "shooter_velocity_rps = 60.0\n"
                "# Trailing file comment.\n");

  Options opts;
  opts.robot_dir = root;
  AutoApi api(opts);

  // 1. Validate diff and upsert existing routine: custom keys + comments +
  //    header/inline comments preserved verbatim in original order.
  const std::string upsert_req =
      json{
          {"name", "center_auto"},
          {"start_pose", {{"x_m", 2.1}, {"y_m", 4.4}, {"yaw_rad", 0.25}}},
          {"steps", {"start intake_on", "mpcc sample_path", "wait 0.5"}},
      }
          .dump();
  const Response val_res = api.PostRoutineValidate(upsert_req);
  ASSERT_EQ(val_res.status, 200) << val_res.body;
  const json val = json::parse(val_res.body);
  ASSERT_TRUE(val["ok"].get<bool>()) << val.dump();
  const std::string diff = val["unified_diff"].get<std::string>();
  EXPECT_EQ(diff.find("-shooter_velocity_rps"), std::string::npos) << diff;
  EXPECT_EQ(diff.find("-feed_duration_us"), std::string::npos) << diff;
  EXPECT_EQ(diff.find("-drive_timeout_s"), std::string::npos) << diff;
  EXPECT_EQ(diff.find("-# Shooter and feeder tuning"), std::string::npos)
      << diff;

  const Response save_res = api.PostRoutineSave(upsert_req);
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const std::string after_upsert = ReadTextFile(auto_toml);
  EXPECT_NE(after_upsert.find(
                "[subsystem.routine.center_auto]  # primary match auto"),
            std::string::npos)
      << after_upsert;
  EXPECT_NE(after_upsert.find("# Shooter and feeder tuning\n"
                              "shooter_velocity_rps = 72.5\n"
                              "intake_velocity_rps = 45.0\n"
                              "feed_velocity_rps = 30.0\n"
                              "feed_duration_us = 450000\n"
                              "\n"
                              "# Start pose note\n"
                              "start_x_m = 2.100  # alliance origin\n"
                              "start_y_m = 4.400\n"
                              "start_yaw_rad = 0.2500\n"
                              "# Routine steps\n"
                              "steps = [\n"
                              "  \"start intake_on\",\n"
                              "  \"mpcc sample_path\",\n"
                              "  \"wait 0.5\",\n"
                              "]\n"
                              "# Post-step timeout overrides\n"
                              "spinup_timeout_s = 1.5\n"
                              "drive_timeout_s = 3.25\n"),
            std::string::npos)
      << after_upsert;

  // 2. Rename routine: rewrites routines=[...] and table header (preserving
  //    header comment) while preserving every custom key and comment verbatim.
  const Response ren_res = api.PostRoutineSave(json{
      {"name", "center_score"},
      {"rename_from", "center_auto"},
      {"start_pose", {{"x_m", 2.1}, {"y_m", 4.4}, {"yaw_rad", 0.25}}},
      {"steps", {"mpcc sample_path", "wait 0.6"}},
  }
                                                   .dump());
  ASSERT_EQ(ren_res.status, 200) << ren_res.body;
  const std::string after_ren = ReadTextFile(auto_toml);
  EXPECT_NE(after_ren.find("routines = [\"center_score\", \"partial_auto\", "
                           "\"no_steps_auto\"]"),
            std::string::npos)
      << after_ren;
  EXPECT_EQ(after_ren.find("[subsystem.routine.center_auto]"),
            std::string::npos);
  EXPECT_NE(
      after_ren.find("[subsystem.routine.center_score]  # primary match auto"),
      std::string::npos)
      << after_ren;
  EXPECT_NE(after_ren.find("shooter_velocity_rps = 72.5"), std::string::npos);
  EXPECT_NE(after_ren.find("feed_duration_us = 450000"), std::string::npos);
  EXPECT_NE(after_ren.find("spinup_timeout_s = 1.5"), std::string::npos);
  EXPECT_NE(after_ren.find("drive_timeout_s = 3.25"), std::string::npos);
  EXPECT_NE(after_ren.find("# Routine header banner."), std::string::npos);
  EXPECT_NE(after_ren.find("# Post-step timeout overrides"), std::string::npos);

  // 3. Clear start_pose (null) with multi-line steps, then clear steps to [].
  const Response clear_pose_res = api.PostRoutineSave(json{
      {"name", "center_score"},
      {"start_pose", nullptr},
      {"steps", {"mpcc sample_path", "wait 0.75"}},
  }
                                                          .dump());
  ASSERT_EQ(clear_pose_res.status, 200) << clear_pose_res.body;
  const std::string after_clear_pose = ReadTextFile(auto_toml);
  const std::size_t score_pos =
      after_clear_pose.find("[subsystem.routine.center_score]");
  const std::size_t partial_pos =
      after_clear_pose.find("[subsystem.routine.partial_auto]");
  ASSERT_NE(score_pos, std::string::npos);
  ASSERT_NE(partial_pos, std::string::npos);
  const std::string score_sec =
      after_clear_pose.substr(score_pos, partial_pos - score_pos);
  EXPECT_EQ(score_sec.find("start_x_m"), std::string::npos) << score_sec;
  EXPECT_EQ(score_sec.find("start_y_m"), std::string::npos) << score_sec;
  EXPECT_EQ(score_sec.find("start_yaw_rad"), std::string::npos) << score_sec;
  EXPECT_NE(score_sec.find("shooter_velocity_rps = 72.5"), std::string::npos);
  EXPECT_NE(score_sec.find("feed_duration_us = 450000"), std::string::npos);
  EXPECT_NE(score_sec.find("drive_timeout_s = 3.25"), std::string::npos);
  EXPECT_NE(score_sec.find("steps = [\n"
                           "  \"mpcc sample_path\",\n"
                           "  \"wait 0.75\",\n"
                           "]\n"),
            std::string::npos)
      << score_sec;

  const Response empty_steps_res = api.PostRoutineSave(json{
      {"name", "center_score"},
      {"steps", json::array()},
  }
                                                           .dump());
  ASSERT_EQ(empty_steps_res.status, 200) << empty_steps_res.body;
  const std::string after_empty = ReadTextFile(auto_toml);
  const std::size_t score_pos2 =
      after_empty.find("[subsystem.routine.center_score]");
  const std::size_t partial_pos2 =
      after_empty.find("[subsystem.routine.partial_auto]");
  ASSERT_NE(score_pos2, std::string::npos);
  ASSERT_NE(partial_pos2, std::string::npos);
  const std::string score_sec2 =
      after_empty.substr(score_pos2, partial_pos2 - score_pos2);
  EXPECT_NE(score_sec2.find("# Routine steps\n"
                            "steps = []\n"
                            "# Post-step timeout overrides\n"
                            "spinup_timeout_s = 1.5\n"
                            "drive_timeout_s = 3.25\n"),
            std::string::npos)
      << score_sec2;
  EXPECT_EQ(score_sec2.find("mpcc sample_path"), std::string::npos)
      << score_sec2;
  const json empty_saved = json::parse(empty_steps_res.body);
  ASSERT_EQ(empty_saved["routines"].size(), 3U);
  EXPECT_TRUE(empty_saved["routines"][0]["steps"].empty());
  EXPECT_FALSE(empty_saved["routines"][0].contains("start_pose"));

  // 4. Re-adding start_pose and steps after `steps = []` plus brand-new empty
  //    routine, partial start_*, quoted `'steps'`, multi-line non-Studio
  //    values, and missing `steps`.
  const Response restore_res = api.PostRoutineSave(json{
      {"name", "center_score"},
      {"start_pose", {{"x_m", 1.5}, {"y_m", 3.5}, {"yaw_rad", 0.1}}},
      {"steps", {"wait 0.4"}},
  }
                                                       .dump());
  ASSERT_EQ(restore_res.status, 200) << restore_res.body;

  const Response partial_res = api.PostRoutineSave(json{
      {"name", "partial_auto"},
      {"start_pose", {{"x_m", 2.5}, {"y_m", 3.5}, {"yaw_rad", 0.5}}},
      {"steps", {"wait 0.8"}},
  }
                                                       .dump());
  ASSERT_EQ(partial_res.status, 200) << partial_res.body;

  const Response no_steps_res = api.PostRoutineSave(json{
      {"name", "no_steps_auto"},
      {"steps", {"wait 0.3"}},
  }
                                                        .dump());
  ASSERT_EQ(no_steps_res.status, 200) << no_steps_res.body;

  const Response brand_new_empty = api.PostRoutineSave(json{
      {"name", "empty_new"},
      {"steps", json::array()},
  }
                                                           .dump());
  ASSERT_EQ(brand_new_empty.status, 200) << brand_new_empty.body;

  const std::string final_toml = ReadTextFile(auto_toml);
  EXPECT_NE(final_toml.find("# Routine steps\n"
                            "steps = [\n"
                            "  \"wait 0.4\",\n"
                            "]\n"
                            "# Post-step timeout overrides\n"
                            "spinup_timeout_s = 1.5\n"
                            "drive_timeout_s = 3.25\n"
                            "start_x_m = 1.500\n"
                            "start_y_m = 3.500\n"
                            "start_yaw_rad = 0.1000\n"),
            std::string::npos)
      << final_toml;
  EXPECT_NE(final_toml.find("start_x_m = 2.500\n"
                            "start_y_m = 3.500\n"
                            "start_yaw_rad = 0.5000\n"
                            "drive_timeout_s = 2.0\n"
                            "custom_tags = [\n"
                            "  \"alpha\",\n"
                            "  \"beta\",\n"
                            "]\n"
                            "notes = \"\"\"\n"
                            "start_x_m = 99.0\n"
                            "steps = []\n"
                            "\"\"\"\n"
                            "steps = [\n"
                            "  \"wait 0.8\",\n"
                            "]\n"),
            std::string::npos)
      << final_toml;
  EXPECT_NE(final_toml.find("[subsystem.routine.no_steps_auto]\n"
                            "# Custom-only routine before Studio adds steps\n"
                            "shooter_velocity_rps = 60.0\n"
                            "steps = [\n"
                            "  \"wait 0.3\",\n"
                            "]\n"
                            "# Trailing file comment.\n"
                            "\n"
                            "[subsystem.routine.empty_new]\n"
                            "steps = []\n"),
            std::string::npos)
      << final_toml;

  // Reloading AutoApi verifies the patched TOML is valid and lossless.
  AutoApi reloaded(opts);
  const json proj = json::parse(reloaded.GetProject().body);
  ASSERT_EQ(proj["routines"].size(), 4U);
  EXPECT_EQ(proj["routines"][0]["name"], "center_score");
  EXPECT_EQ(proj["routines"][0]["steps"], json::array({"wait 0.4"}));
  EXPECT_DOUBLE_EQ(proj["routines"][0]["start_pose"]["x_m"].get<double>(), 1.5);
  EXPECT_EQ(proj["routines"][1]["name"], "partial_auto");
  EXPECT_DOUBLE_EQ(proj["routines"][1]["start_pose"]["x_m"].get<double>(), 2.5);
  EXPECT_EQ(proj["routines"][1]["steps"], json::array({"wait 0.8"}));
  EXPECT_EQ(proj["routines"][2]["name"], "no_steps_auto");
  EXPECT_EQ(proj["routines"][2]["steps"], json::array({"wait 0.3"}));
  EXPECT_EQ(proj["routines"][3]["name"], "empty_new");
  EXPECT_TRUE(proj["routines"][3]["steps"].empty());
  EXPECT_FALSE(proj["routines"][3].contains("start_pose"));
}

// REQ-SAFE-35, REQ-DEV-14
TEST(AutoApiTest, DiskConflictReloadAndForceOverwrite) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();
  const fs::path cfg = root / "main_processor" / "configuration";
  const fs::path path_file = cfg / "trajectories" / "sample_path.path.json";
  const fs::path auto_toml = cfg / "subsystems" / "autonomous.toml";

  AutoApi api(Options{.robot_dir = root});
  const json proj0 = json::parse(api.GetProject().body);
  const std::string orig_path_sha = proj0["paths"][0]["sha256"];
  const std::string orig_toml_sha = proj0["autonomous_toml_sha256"];
  json edited = proj0["paths"][0]["spec"];
  edited["default_max_speed_mps"] = 2.9;

  auto save_path = [&](bool force) {
    json req = {{"file_path", "trajectories/sample_path.path.json"},
                {"spec", edited}};
    if (force) req["force"] = true;
    return api.PostPathSave(req.dump());
  };
  auto save_routine = [&](std::vector<std::string> steps, bool force) {
    json req = {{"name", "center_auto"}, {"steps", std::move(steps)}};
    if (force) req["force"] = true;
    return api.PostRoutineSave(req.dump());
  };

  // 1. External edit to .path.json -> HTTP 409 Conflict, disk untouched.
  const std::string ext_path = ReadTextFile(path_file) + "\n";
  WriteTextFile(path_file, ext_path);
  const Response p_res = save_path(false);
  ASSERT_EQ(p_res.status, 409) << p_res.body;
  const json pbody = json::parse(p_res.body);
  EXPECT_FALSE(pbody["ok"].get<bool>());
  EXPECT_EQ(pbody["code"], "disk_conflict");
  EXPECT_EQ(pbody["path"], "trajectories/sample_path.path.json");
  EXPECT_EQ(pbody["expected_sha256"], orig_path_sha);
  EXPECT_EQ(pbody["actual_sha256"], Sha256Hex(ext_path));
  EXPECT_EQ(ReadTextFile(path_file), ext_path);

  // 2. External edit to autonomous.toml -> HTTP 409 Conflict, disk untouched.
  const std::string ext_toml =
      ReadTextFile(auto_toml) + "# external VS Code edit\n";
  WriteTextFile(auto_toml, ext_toml);
  const Response t_res = save_routine({"mpcc sample_path", "wait 0.5"}, false);
  ASSERT_EQ(t_res.status, 409) << t_res.body;
  const json tbody = json::parse(t_res.body);
  EXPECT_FALSE(tbody["ok"].get<bool>());
  EXPECT_EQ(tbody["code"], "disk_conflict");
  EXPECT_EQ(tbody["path"], "subsystems/autonomous.toml");
  EXPECT_EQ(tbody["expected_sha256"], orig_toml_sha);
  EXPECT_EQ(tbody["actual_sha256"], Sha256Hex(ext_toml));
  EXPECT_EQ(ReadTextFile(auto_toml), ext_toml);

  // 3. POST /api/reload refreshes state & disk hashes -> clean saves succeed.
  const Response r_res = api.HandleRequest("POST", "/api/reload", "", "{}");
  ASSERT_EQ(r_res.status, 200) << r_res.body;
  const json reloaded = json::parse(r_res.body);
  EXPECT_TRUE(reloaded["ok"].get<bool>());
  EXPECT_EQ(reloaded["paths"][0]["sha256"], Sha256Hex(ext_path));
  EXPECT_EQ(reloaded["autonomous_toml_sha256"], Sha256Hex(ext_toml));
  ASSERT_EQ(save_path(false).status, 200);
  ASSERT_EQ(save_routine({"mpcc sample_path", "wait 0.5"}, false).status, 200);

  // 4. Subsequent external edits + explicit force: true overwrite cleanly.
  WriteTextFile(path_file, ReadTextFile(path_file) + " ");
  WriteTextFile(auto_toml, ReadTextFile(auto_toml) + "# second edit\n");
  edited["default_max_speed_mps"] = 3.1;
  ASSERT_EQ(save_path(true).status, 200);
  EXPECT_NE(ReadTextFile(path_file).find("3.1"), std::string::npos);
  ASSERT_EQ(save_routine({"wait 1.25"}, true).status, 200);
  EXPECT_NE(ReadTextFile(auto_toml).find("wait 1.25"), std::string::npos);

  // 5. Corrupted robot.toml on POST /api/reload returns structured JSON error
  //    (reload_failed) while leaving the previous loaded workspace intact.
  const fs::path robot_toml = cfg / "robot.toml";
  const std::string valid_robot_toml = ReadTextFile(robot_toml);
  WriteTextFile(robot_toml, "[robot\nbroken = !!!\n");
  const Response bad_reload =
      api.HandleRequest("POST", "/api/reload", "", "{}");
  EXPECT_EQ(bad_reload.status, 500);
  const json bad_reload_j = json::parse(bad_reload.body);
  EXPECT_FALSE(bad_reload_j["ok"].get<bool>());
  EXPECT_EQ(bad_reload_j["code"], "reload_failed");
  EXPECT_FALSE(bad_reload_j["error"].get<std::string>().empty());
  WriteTextFile(robot_toml, valid_robot_toml);
  EXPECT_EQ(api.HandleRequest("POST", "/api/reload", "", "{}").status, 200);
}

// Guards: ComputeConfigSha256 uses posix_spawn with isolated envp (no fork +
// setenv race) and bounds/kills hanging bundle_builder subprocesses.
// REQ-SAFE-35
TEST(AutoApiTest, SpawnedConfigSha256IsolatesEnvAndTimesOutHangingChild) {
  const ScopedTempDir ws = MakeWorkspace();
  const fs::path& root = ws.path();

  const fs::path good_stub = root / "bundle_builder_ok.sh";
  WriteTextFile(good_stub,
                "#!/bin/sh\n"
                "printf '%064d\\n' \"${TALOS_TEST_ENV_DIGIT:-0}\"\n");
  ASSERT_EQ(::chmod(good_stub.c_str(), 0700), 0);

  constexpr int kThreads = 4;
  std::atomic<int> failures{0};
  std::vector<std::thread> workers;
  workers.reserve(kThreads);
  for (int t = 0; t < kThreads; ++t) {
    workers.emplace_back([&, t]() {
      Options opts;
      opts.robot_dir = root;
      opts.bundle_builder_path = good_stub;
      opts.bundle_builder_env.emplace_back("TALOS_TEST_ENV_DIGIT",
                                           std::to_string(t + 1));
      AutoApi api(opts);
      const json proj = json::parse(api.GetProject().body);
      const std::string expected = std::string(63, '0') + std::to_string(t + 1);
      if (proj.value("config_sha256", std::string{}) != expected) {
        failures.fetch_add(1);
      }
    });
  }
  for (auto& w : workers) w.join();
  EXPECT_EQ(failures.load(), 0);
  EXPECT_EQ(::getenv("TALOS_TEST_ENV_DIGIT"), nullptr);

  const fs::path pid_file = root / "hanging_child.pid";
  const fs::path hang_stub = root / "bundle_builder_hang.sh";
  WriteTextFile(hang_stub,
                "#!/bin/sh\n"
                "echo $$ > \"" +
                    pid_file.string() +
                    "\"\n"
                    "exec sleep 60\n");
  ASSERT_EQ(::chmod(hang_stub.c_str(), 0700), 0);

  Options hang_opts;
  hang_opts.robot_dir = root;
  hang_opts.bundle_builder_path = hang_stub;
  AutoApi hang_api(hang_opts);

  const json hang_proj = json::parse(hang_api.GetProject().body);
  EXPECT_EQ(hang_proj.value("config_sha256", std::string{}), "");

  ASSERT_TRUE(fs::exists(pid_file));
  const int child_pid = std::stoi(ReadTextFile(pid_file));
  ASSERT_GT(child_pid, 1);
  EXPECT_EQ(::kill(child_pid, 0), -1);
  EXPECT_EQ(errno, ESRCH);
}

// REQ-DEV-13: Auto Builder discovers rectangular module footprints from
// `[subsystems.drivetrain.geometry].modules` when `[simulation].swerve_modules`
// is absent, honors adjacent `robot_params.toml`, and gives
// `[simulation.chassis]` `length_m`/`width_m` highest precedence.
TEST(AutoApiTest, DrivetrainGeometryAndChassisFootprintPrecedence) {
  const ScopedTempDir ws;
  const fs::path& root = ws.path();
  const fs::path cfg = root / "main_processor" / "configuration";

  WriteTextFile(cfg / "subsystems" / "autonomous.toml",
                "[subsystem]\n"
                "name = \"autonomous\"\n"
                "node = \"//main_processor/autonomous:node\"\n"
                "period_us = 20000\n"
                "default_routine = \"taxi\"\n"
                "routines = [\"taxi\"]\n"
                "[subsystem.routine.taxi]\n"
                "steps = [\"wait 0.5\"]\n");
  WriteTextFile(cfg / "subsystems" / "drivetrain.toml",
                "[subsystem]\n"
                "name = \"drivetrain\"\n"
                "node = \"//main_processor/drivetrain:node\"\n"
                "period_us = 4000\n"
                "[geometry]\n"
                "wheel_radius_m = 0.05045075\n"
                "modules = [\n"
                "  { name = \"back_left\", x_m = -0.3175, y_m = 0.2413 },\n"
                "  { name = \"back_right\", x_m = -0.3175, y_m = -0.2413 },\n"
                "  { name = \"front_left\", x_m = 0.3175, y_m = 0.2413 },\n"
                "  { name = \"front_right\", x_m = 0.3175, y_m = -0.2413 },\n"
                "]\n");

  const std::string base_robot_toml =
      "[robot]\n"
      "name = \"rect_bot\"\n"
      "period_us = 4000\n"
      "command_timeout_us = 100000\n"
      "commissioned = false\n"
      "[field]\n"
      "length_m = 16.5\n"
      "width_m = 8.2\n"
      "[[subsystems]]\n"
      "name = \"autonomous\"\n"
      "path = \"subsystems/autonomous.toml\"\n"
      "[[subsystems]]\n"
      "name = \"drivetrain\"\n"
      "path = \"subsystems/drivetrain.toml\"\n";
  WriteTextFile(cfg / "robot.toml", base_robot_toml);

  Options opts;
  opts.robot_dir = root;

  // 1. Modules from `[subsystems.drivetrain.geometry]` (+ 0.14 m bumper
  // margin per side) yield a true non-square rectangle and real wheel radius.
  {
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    EXPECT_NEAR(proj["dynamics"]["wheel_radius_m"].get<double>(), 0.05045075,
                1e-7);
    EXPECT_NEAR(proj["robot_footprint"]["length_m"].get<double>(), 0.915, 1e-6);
    EXPECT_NEAR(proj["robot_footprint"]["width_m"].get<double>(), 0.7626, 1e-6);
    ASSERT_EQ(proj["robot_footprint"]["modules"].size(), 4U);
    EXPECT_EQ(proj["robot_footprint"]["modules"][0]["name"], "back_left");
    EXPECT_NEAR(proj["robot_footprint"]["modules"][0]["x_m"].get<double>(),
                -0.3175, 1e-6);
    EXPECT_NEAR(proj["robot_footprint"]["modules"][0]["y_m"].get<double>(),
                0.2413, 1e-6);
  }

  // 2. Adjacent `robot_params.toml` next to `[simulation.mujoco].robot_model`
  // overrides the module-margin estimate with exact frame + 2 * bumpers.
  WriteTextFile(cfg / "mujoco" / "robot.xml", "<mujoco/>\n");
  WriteTextFile(cfg / "mujoco" / "robot_params.toml",
                "[frame]\n"
                "length_m = 0.639\n"
                "width_m = 0.791\n"
                "[bumpers]\n"
                "thickness_m = 0.057\n");
  WriteTextFile(cfg / "robot.toml", base_robot_toml +
                                        "[simulation.mujoco]\n"
                                        "robot_model = \"mujoco/robot.xml\"\n");
  {
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    EXPECT_NEAR(proj["robot_footprint"]["length_m"].get<double>(), 0.753, 1e-6);
    EXPECT_NEAR(proj["robot_footprint"]["width_m"].get<double>(), 0.905, 1e-6);
  }

  // 3. Explicit `[simulation.chassis]` `length_m`/`width_m` take highest
  // precedence over both `robot_params.toml` and module extents.
  WriteTextFile(cfg / "robot.toml", base_robot_toml +
                                        "[simulation.chassis]\n"
                                        "mass_kg = 58.0\n"
                                        "length_m = 0.96\n"
                                        "width_m = 0.72\n"
                                        "[simulation.mujoco]\n"
                                        "robot_model = \"mujoco/robot.xml\"\n");
  {
    AutoApi api(opts);
    const json proj = json::parse(api.GetProject().body);
    EXPECT_NEAR(proj["robot_footprint"]["length_m"].get<double>(), 0.96, 1e-6);
    EXPECT_NEAR(proj["robot_footprint"]["width_m"].get<double>(), 0.72, 1e-6);
  }
}

}  // namespace
}  // namespace studio::auto_builder
