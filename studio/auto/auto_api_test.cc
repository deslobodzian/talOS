// Unit and loopback HTTP tests for //studio/auto:auto_builder and AutoApi.

#include "studio/auto/auto_api.h"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "nlohmann/json.hpp"
#include "rules_cc/cc/runfiles/runfiles.h"

namespace studio::auto_builder {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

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
  std::string err;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> rf(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &err));
  if (rf == nullptr) return {};
  const char* val = std::getenv(env_name);
  if (val == nullptr) return {};
  return rf->Rlocation(val);
}

fs::path CreateTempWorkspace(const std::string& suffix) {
  const fs::path root =
      fs::path(testing::TempDir()) /
      ("auto_builder_test_" + suffix + "_" + std::to_string(::getpid()));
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
                "sensor_to_mechanism_ratio = 6.75\n");

  WriteTextFile(cfg / "subsystems" / "autonomous.toml",
                "# Keep this top comment verbatim.\n"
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
      "    {\"x_m\": 1.8, \"y_m\": 4.1, \"yaw_rad\": 0, \"stop\": true},\n"
      "    {\"x_m\": 5.2, \"y_m\": 5.4, \"yaw_rad\": 0.4},\n"
      "    {\"x_m\": 7.6, \"y_m\": 3.2, \"yaw_rad\": 0, \"stop\": true}\n"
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

// One-shot mock TCP HTTP server for testing FetchRobotManifestRaw / endpoint.
class OneShotTcpServer {
 public:
  explicit OneShotTcpServer(std::string raw_response)
      : response_(std::move(raw_response)) {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT_GE(listen_fd_, 0);
    int yes = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    EXPECT_EQ(
        ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)),
        0);
    socklen_t len = sizeof(addr);
    EXPECT_EQ(
        ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    port_ = ntohs(addr.sin_port);
    EXPECT_EQ(::listen(listen_fd_, 4), 0);
    thread_ = std::thread([this]() { Serve(); });
  }

  ~OneShotTcpServer() {
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
    }
    if (thread_.joinable()) thread_.join();
  }

  std::uint16_t port() const noexcept { return port_; }
  std::string target() const { return "127.0.0.1:" + std::to_string(port_); }

 private:
  void Serve() {
    const int client = ::accept(listen_fd_, nullptr, nullptr);
    if (client < 0) return;
    char req_buf[2048];
    (void)::recv(client, req_buf, sizeof(req_buf), 0);
    std::size_t off = 0;
    while (off < response_.size()) {
      const ssize_t n =
          ::send(client, response_.data() + off, response_.size() - off, 0);
      if (n <= 0) break;
      off += static_cast<std::size_t>(n);
    }
    ::close(client);
  }

  int listen_fd_ = -1;
  std::uint16_t port_ = 0;
  std::string response_;
  std::thread thread_;
};

struct HttpReply {
  int status = 0;
  std::string headers;
  std::string body;
};

HttpReply SendHttp(std::uint16_t port, const std::string& method,
                   const std::string& target, const std::string& body = "",
                   const std::string& host_override = "",
                   const std::string& extra_headers = "") {
  HttpReply reply;
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return reply;
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    ::close(fd);
    return reply;
  }
  const std::string host = host_override.empty()
                               ? ("127.0.0.1:" + std::to_string(port))
                               : host_override;
  std::string req = method + " " + target + " HTTP/1.1\r\nHost: " + host +
                    "\r\nConnection: close\r\n" + extra_headers;
  if (!body.empty()) {
    req += "Content-Type: application/json\r\nContent-Length: " +
           std::to_string(body.size()) + "\r\n";
  }
  req += "\r\n" + body;
  std::size_t sent = 0;
  while (sent < req.size()) {
    const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, 0);
    if (n <= 0) break;
    sent += static_cast<std::size_t>(n);
  }
  std::string raw;
  char buf[8192];
  while (true) {
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    raw.append(buf, static_cast<std::size_t>(n));
  }
  ::close(fd);
  const std::size_t hdr_end = raw.find("\r\n\r\n");
  if (hdr_end == std::string::npos) return reply;
  reply.status = std::stoi(raw.substr(9, 3));
  reply.headers = raw.substr(0, hdr_end);
  reply.body = raw.substr(hdr_end + 4);
  return reply;
}

TEST(AutoApiSecurityTest, AllowedHostAndOriginRejectDnsRebinding) {
  EXPECT_TRUE(AllowedHost("127.0.0.1:5806", 5806));
  EXPECT_TRUE(AllowedHost("localhost:5806", 5806));
  EXPECT_TRUE(AllowedHost("[::1]:5806", 5806));
  EXPECT_TRUE(AllowedHost("localhost", 80));

  EXPECT_FALSE(AllowedHost("127.0.0.1:5807", 5806));
  EXPECT_FALSE(AllowedHost("attacker.example:5806", 5806));
  EXPECT_FALSE(AllowedHost("127.0.0.1:05806", 5806));
  EXPECT_FALSE(AllowedHost("", 5806));

  EXPECT_EQ(AllowedOrigin("http://127.0.0.1:5174"), "http://127.0.0.1:5174");
  EXPECT_EQ(AllowedOrigin("http://localhost:5800"), "http://localhost:5800");
  EXPECT_EQ(AllowedOrigin("http://[::1]:5806"), "http://[::1]:5806");
  EXPECT_TRUE(AllowedOrigin("https://127.0.0.1:5806").empty());
  EXPECT_TRUE(AllowedOrigin("http://evil.example:5806").empty());
  EXPECT_TRUE(AllowedOrigin("*").empty());
}

TEST(AutoApiWorkspaceTest, ProjectEvaluateSaveAndValidateRoundTrip) {
  const fs::path root = CreateTempWorkspace("roundtrip");
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveRunfile("TALOS_BUNDLE_BUILDER");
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
              16.5, 1e-3);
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

  fs::remove_all(root);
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

  const fs::path root = CreateTempWorkspace("safety");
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

  fs::remove_all(root);
}

TEST(AutoApiManifestTest, ThreeStateComparisonRedirectRefusalAndOneMiBCap) {
  const fs::path root = CreateTempWorkspace("manifest");
  Options opts;
  opts.robot_dir = root;
  opts.bundle_builder_path = ResolveRunfile("TALOS_BUNDLE_BUILDER");
  AutoApi api(opts);
  const std::string local_sha = api.config_sha256();
  ASSERT_EQ(local_sha.size(), 64u);

  // 1. Matches
  {
    const std::string body =
        json{{"config_sha256", local_sha},
             {"declared_subsystems", {"drivetrain", "autonomous"}}}
            .dump();
    OneShotTcpServer srv(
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
    OneShotTcpServer srv(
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
    OneShotTcpServer srv(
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
    OneShotTcpServer srv(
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
    OneShotTcpServer srv(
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

  fs::remove_all(root);
}

TEST(AutoBuilderLoopbackBinaryTest, ServesBuiltUiEndpointsAndEnforcesHost) {
  const fs::path root = CreateTempWorkspace("binary");
  const fs::path bin = ResolveRunfile("TALOS_AUTO_BUILDER");
  ASSERT_FALSE(bin.empty());

  std::string rf_err;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> rf(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &rf_err));
  ASSERT_NE(rf, nullptr) << rf_err;

  int pipefd[2];
  ASSERT_EQ(::pipe(pipefd), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    for (const auto& [k, v] : rf->EnvVars()) {
      ::setenv(k.c_str(), v.c_str(), 1);
    }
    ::dup2(pipefd[1], STDOUT_FILENO);
    ::close(pipefd[0]);
    ::close(pipefd[1]);
    const std::string dir_str = root.string();
    ::execl(bin.c_str(), bin.c_str(), "--robot-dir", dir_str.c_str(), "--port",
            "0", static_cast<char*>(nullptr));
    ::_exit(127);
  }
  ::close(pipefd[1]);

  std::string line;
  char ch = 0;
  while (::read(pipefd[0], &ch, 1) == 1) {
    if (ch == '\n') break;
    line.push_back(ch);
  }
  ::close(pipefd[0]);

  ASSERT_TRUE(line.starts_with("listening 127.0.0.1:")) << line;
  const auto port = static_cast<std::uint16_t>(
      std::stoul(line.substr(std::string_view("listening 127.0.0.1:").size())));
  ASSERT_GT(port, 0);

  // Built UI served at / and /auto.
  const HttpReply index = SendHttp(port, "GET", "/");
  EXPECT_EQ(index.status, 200);
  EXPECT_NE(index.body.find("Autonomous Path Builder"), std::string::npos);

  const HttpReply alias = SendHttp(port, "GET", "/auto");
  EXPECT_EQ(alias.status, 200);
  EXPECT_EQ(alias.body, index.body);

  // DNS-rebinding Host check rejects non-loopback Host.
  const HttpReply bad_host = SendHttp(port, "GET", "/api/project", "",
                                      "evil.example:" + std::to_string(port));
  EXPECT_EQ(bad_host.status, 403);

  // Loopback /api/project + /api/evaluate round-trip over HTTP.
  const HttpReply proj_rep = SendHttp(port, "GET", "/api/project");
  ASSERT_EQ(proj_rep.status, 200);
  const json proj = json::parse(proj_rep.body);
  EXPECT_EQ(proj["mode"], "workspace");
  EXPECT_EQ(proj["config_sha256"].get<std::string>().size(), 64u);

  const HttpReply eval_rep = SendHttp(
      port, "POST", "/api/evaluate",
      json{{"spec", proj["paths"][0]["spec"]}, {"alliance", "blue"}}.dump());
  ASSERT_EQ(eval_rep.status, 200);
  const json eval = json::parse(eval_rep.body);
  ASSERT_TRUE(eval["ok"].get<bool>());
  EXPECT_EQ(eval["solver_source"], "cpp");

  // Unsupported method returns 405.
  const HttpReply del_rep = SendHttp(port, "DELETE", "/api/project");
  EXPECT_EQ(del_rep.status, 405);

  ::kill(child, SIGTERM);
  int status = 0;
  while (::waitpid(child, &status, 0) < 0 && errno == EINTR) {
  }
  fs::remove_all(root);
}

}  // namespace
}  // namespace studio::auto_builder
