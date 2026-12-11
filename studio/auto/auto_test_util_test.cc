// auto_test_util against what it stands in for: both workspace shapes load
// in AutoApi as the robots they describe, and LocalTcpServer answers once,
// at once or only after Release(). No REQ row: test infrastructure.

#include "studio/auto/auto_test_util.h"

#include <gtest/gtest.h>

#include <atomic>
#include <string>
#include <thread>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/http/loopback_test_util.h"

namespace studio::auto_builder::testing {
namespace {

using nlohmann::json;
using studio::http::testing::SendRawLoopbackHttp;

constexpr std::string_view kRequest = "GET /manifest.json HTTP/1.0\r\n\r\n";
constexpr std::string_view kResponse =
    "HTTP/1.0 200 OK\r\nContent-Length: 2\r\n\r\n{}";

json Project(const talos::testing::ScopedTempDir& workspace) {
  Options options;
  options.robot_dir = workspace.path();
  AutoApi api{options};
  const Response response = api.GetProject();
  EXPECT_EQ(response.status, 200) << response.body;
  return json::parse(response.body);
}

TEST(AutoTestUtil, EachWorkspaceShapeLoadsAsTheRobotItDescribes) {
  const json one = Project(CreateTempWorkspace(WorkspaceShape::kOneDriveMotor));
  EXPECT_EQ(one["mode"], "workspace");
  ASSERT_EQ(one["paths"].size(), 1U);
  EXPECT_EQ(one["paths"][0]["name"], "sample_path");
  EXPECT_EQ(one["routines"].size(), 1U);
  EXPECT_EQ(one["actions"].size(), 1U);
  EXPECT_FALSE(one["paths"][0]["spec"]["waypoints"][0].contains("corridor_m"));

  const json swerve = Project(CreateTempWorkspace(WorkspaceShape::kSwerve));
  EXPECT_EQ(swerve["actions"].size(), 2U) << "intake_on and custom_cpp_decl";
  EXPECT_TRUE(
      swerve["paths"][0]["spec"]["waypoints"][0].contains("stop_dwell_s"));
}

TEST(AutoTestUtil, AWorkspaceIsRemovedWithItsDirectory) {
  std::filesystem::path root;
  {
    const auto workspace = CreateTempWorkspace(WorkspaceShape::kOneDriveMotor);
    root = workspace.path();
    EXPECT_TRUE(std::filesystem::exists(
        root / "main_processor/configuration/robot.toml"));
  }
  EXPECT_FALSE(std::filesystem::exists(root));
}

TEST(LocalTcpServer, AnswersOneRequestVerbatim) {
  const LocalTcpServer server{std::string{kResponse}};
  EXPECT_EQ(server.target(), "127.0.0.1:" + std::to_string(server.port()));
  EXPECT_EQ(SendRawLoopbackHttp(server.port(), kRequest), kResponse);
}

TEST(LocalTcpServer, AHeldServerAnswersOnlyAfterRelease) {
  LocalTcpServer server{std::string{kResponse},
                        LocalTcpServer::Reply::kAfterRelease};
  std::atomic<bool> answered{false};
  std::string reply;
  std::thread client{[&] {
    reply = SendRawLoopbackHttp(server.port(), kRequest);
    answered = true;
  }};
  server.WaitUntilAccepted();
  // The server has read the request and sends nothing before Release(), so
  // the client cannot have its answer yet: no timing involved.
  EXPECT_FALSE(answered);
  server.Release();
  client.join();
  EXPECT_EQ(reply, kResponse);
}

TEST(LocalTcpServer, ADestructorDoesNotWaitForAClientThatNeverCame) {
  const LocalTcpServer at_once{std::string{kResponse}};
  const LocalTcpServer held{std::string{kResponse},
                            LocalTcpServer::Reply::kAfterRelease};
}

}  // namespace
}  // namespace studio::auto_builder::testing
