// Unit tests for studio_bridge opt-in disabled-only writes:
// DisabledGateTracker, WriteSecurity checks, DisabledWritesManager REST API
// handlers, and comment-preserving surgical TOML patching.

#include "studio/bridge/disabled_writes.h"

#include <gtest/gtest.h>
#include <sys/mman.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "studio/bridge/toml_patch.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/node/handles.h"

namespace studio {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;

constexpr std::uint32_t kTestTimeoutUs = 100'000;
constexpr std::int64_t kTestTimeoutNs =
    static_cast<std::int64_t>(kTestTimeoutUs) * 1000;
constexpr std::int64_t kBaseTimeNs = 5'000'000'000LL;
constexpr std::uint16_t kTestPort = 5800;

struct TempDir {
  fs::path path;

  explicit TempDir(std::string_view suffix) {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const char* tmpdir = std::getenv("TEST_TMPDIR");
    fs::path base = tmpdir != nullptr && *tmpdir != '\0'
                        ? fs::path{tmpdir}
                        : fs::temp_directory_path();
    path = base / (std::string{"disabled_writes_test_"} +
                   (info != nullptr ? info->name() : "case") + "_" +
                   std::string{suffix});
    std::error_code ec;
    fs::remove_all(path, ec);
    fs::create_directories(path);
  }

  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

void WriteTextFile(const fs::path& path, std::string_view text) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << path;
  out.write(text.data(), static_cast<std::streamsize>(text.size()));
  ASSERT_TRUE(out.good()) << path;
}

std::string ReadTextFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  EXPECT_TRUE(in.is_open()) << path;
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

talos::hardware::State MakeHwState(bool configured, bool enabled) {
  talos::hardware::State state{};
  if (configured) state.flags |= talos::hardware::kConfigured;
  if (enabled) state.flags |= talos::hardware::kEnabled;
  return state;
}

talos::driver_station::DriverStationData MakeDsState(bool connected,
                                                     bool enabled) {
  talos::driver_station::DriverStationData ds{};
  if (connected) ds.fms.flags |= talos::driver_station::kDsAttached;
  if (enabled) ds.fms.flags |= talos::driver_station::kEnabled;
  return ds;
}

std::string MakeSingleFileRobotToml() {
  return R"toml(# Top-level robot comment must survive tuning saves
[robot]
name = "test_bot"
period_us = 10000
command_timeout_us = 100000
commissioned = false # safety flag must never change

[studio]
allow_disabled_writes = true

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["DoNothing", "TwoPieceCenter"]
default_routine = "TwoPieceCenter"

[subsystems.autonomous.routine.TwoPieceCenter]
start_x_m = 1.5
start_y_m = 2.25
start_yaw_rad = 0.5

[subsystems.arm]
node = "//example/arm:node"
period_us = 10000
setpoint_rad = 0.75 # keep setpoint comment

[subsystems.arm.limits]
max_speed_rps = 25.0 # nested param comment

[subsystems.arm.motors.shoulder]
type = "TalonFX"
bus = "can_s2"
can_id = 11 # hardware CAN ID must never change
max_velocity_rps = 80.0
slot0 = { p = 1.5, i = 0.0, d = 0.1, s = 0.2, v = 0.12, a = 0.01, g = 0.35, gravity_type = "ElevatorStatic" } # inline slot0 comment
cruise_velocity_rps = 40.0 # cruise comment
acceleration_rps2 = 80.0

[subsystems.arm.motors.shoulder_follower]
type = "TalonFX"
bus = "can_s2"
can_id = 12
follow = "shoulder"
max_velocity_rps = 80.0

[subsystems.arm.motors.wrist]
type = "TalonFXS"
motor_arrangement = "minion_jst"
bus = "can_s2"
can_id = 13
max_velocity_rps = 60.0

[subsystems.arm.motors.wrist.slot0]
p = 2.0 # wrist p comment
d = 0.05
gravity_type = "ArmCosine"
)toml";
}

// REQ-SAFE-35, REQ-SAFE-49: DisabledGateTracker fails closed on every unsafe
// condition and opens only when writes_enabled, fresh, configured, connected,
// and disabled on BOTH hardware and driver station.
TEST(DisabledGateTest, TransitionsAndExactTimeoutBoundary) {
  DisabledGateTracker gate(/*writes_enabled=*/false, kTestTimeoutUs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "writes disabled");
    EXPECT_FALSE(g.hw_fresh);
    EXPECT_FALSE(g.ds_fresh);
  }

  gate.Configure(/*writes_enabled=*/true, kTestTimeoutUs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "hw state stale");
    EXPECT_FALSE(g.hw_fresh);
    EXPECT_FALSE(g.ds_fresh);
  }

  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + 1000);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "ds state stale");
    EXPECT_TRUE(g.hw_fresh);
    EXPECT_FALSE(g.ds_fresh);
  }

  // Unconfigured hardware must fail closed even when DS is connected+disabled.
  gate.ObserveHardwareState(
      MakeHwState(/*configured=*/false, /*enabled=*/false), kBaseTimeNs);
  gate.ObserveDriverStation(MakeDsState(/*connected=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + 1000);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "hw not configured");
    EXPECT_TRUE(g.hw_fresh);
    EXPECT_TRUE(g.ds_fresh);
    EXPECT_TRUE(g.ds_connected);
  }

  // Disconnected DS must fail closed even when HW is configured+disabled.
  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  gate.ObserveDriverStation(MakeDsState(/*connected=*/false, /*enabled=*/false),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + 1000);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "ds disconnected");
    EXPECT_FALSE(g.ds_connected);
  }

  // Enabled on hardware alone -> refused.
  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/true),
                            kBaseTimeNs);
  gate.ObserveDriverStation(MakeDsState(/*connected=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + 1000);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "robot enabled");
    EXPECT_TRUE(g.hw_enabled);
    EXPECT_FALSE(g.ds_enabled);
  }

  // Enabled on DS alone -> refused.
  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  gate.ObserveDriverStation(MakeDsState(/*connected=*/true, /*enabled=*/true),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + 1000);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "robot enabled");
    EXPECT_FALSE(g.hw_enabled);
    EXPECT_TRUE(g.ds_enabled);
  }

  // Fresh + configured + connected + disabled on both -> allowed.
  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  gate.ObserveDriverStation(MakeDsState(/*connected=*/true, /*enabled=*/false),
                            kBaseTimeNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + kTestTimeoutNs - 1);
    EXPECT_TRUE(g.allowed);
    EXPECT_EQ(g.reason, "");
    EXPECT_TRUE(g.hw_fresh);
    EXPECT_TRUE(g.ds_fresh);
    EXPECT_TRUE(g.ds_connected);
    EXPECT_FALSE(g.hw_enabled);
    EXPECT_FALSE(g.ds_enabled);
  }

  // Exact timeout boundary: age == timeout_ns is stale.
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + kTestTimeoutNs);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "hw state stale");
    EXPECT_FALSE(g.hw_fresh);
    EXPECT_FALSE(g.ds_fresh);
  }

  // Hardware fresh while DS stale -> ds state stale.
  gate.ObserveHardwareState(MakeHwState(/*configured=*/true, /*enabled=*/false),
                            kBaseTimeNs + kTestTimeoutNs);
  {
    const DisabledGate g = gate.Evaluate(kBaseTimeNs + kTestTimeoutNs + 1);
    EXPECT_FALSE(g.allowed);
    EXPECT_EQ(g.reason, "ds state stale");
    EXPECT_TRUE(g.hw_fresh);
    EXPECT_FALSE(g.ds_fresh);
  }
}

// REQ-SAFE-49: FNV-1a 64-bit parameter key hash matches "<subsystem>.<key>".
TEST(WriteSecurityTest, TuningParamKeyIdMatchesFnv1a64) {
  auto reference_fnv1a = [](std::string_view full) -> std::uint64_t {
    std::uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned char c : full) {
      h ^= c;
      h *= 0x100000001b3ull;
    }
    return h;
  };
  EXPECT_EQ(TuningParamKeyId("arm", "setpoint_rad"),
            reference_fnv1a("arm.setpoint_rad"));
  EXPECT_EQ(TuningParamKeyId("arm", "limits.max_speed_rps"),
            reference_fnv1a("arm.limits.max_speed_rps"));
  EXPECT_NE(TuningParamKeyId("arm", "x"), TuningParamKeyId("arm_x", ""));
}

// REQ-SAFE-35, REQ-SAFE-49: HTTP write security guards validate Host, Origin,
// and Content-Type strictly.
TEST(WriteSecurityTest, ValidatesHostOriginAndContentType) {
  using H = std::pair<std::string_view, std::string_view>;

  // Valid loopback browser request.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:5800"},
        {"origin", "http://127.0.0.1:5173"},
        {"content-type", "application/json; charset=utf-8"},
    };
    const auto res =
        CheckWriteRequestHeaders(headers, kTestPort, /*loopback_only=*/true,
                                 /*require_json_content_type=*/true);
    EXPECT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.allowed_origin, "http://127.0.0.1:5173");
  }

  // Non-browser client without Origin on matching Host is allowed.
  {
    const std::vector<H> headers{
        {"host", "localhost:5800"},
        {"content-type", "Application/JSON"},
    };
    const auto res =
        CheckWriteRequestHeaders(headers, kTestPort, /*loopback_only=*/true,
                                 /*require_json_content_type=*/true);
    EXPECT_TRUE(res.ok) << res.error;
    EXPECT_EQ(res.allowed_origin, "");
  }

  // Missing Host -> 403.
  {
    const std::vector<H> headers{{"content-type", "application/json"}};
    const auto res = CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
  }

  // Duplicate Host -> 403.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:5800"},
        {"host", "127.0.0.1:5800"},
        {"content-type", "application/json"},
    };
    const auto res = CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
  }

  // Wrong port -> 403.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:9999"},
        {"content-type", "application/json"},
    };
    const auto res = CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
  }

  // Non-loopback Host rejected when loopback_only=true, accepted when false.
  {
    const std::vector<H> headers{
        {"host", "10.0.0.2:5800"},
        {"origin", "http://10.0.0.2:5800"},
        {"content-type", "application/json"},
    };
    EXPECT_FALSE(CheckWriteRequestHeaders(headers, kTestPort, true, true).ok);
    EXPECT_EQ(CheckWriteRequestHeaders(headers, kTestPort, true, true).status,
              403);
    const auto non_loopback =
        CheckWriteRequestHeaders(headers, kTestPort, false, true);
    EXPECT_TRUE(non_loopback.ok) << non_loopback.error;
    EXPECT_EQ(non_loopback.allowed_origin, "http://10.0.0.2:5800");
  }

  // Cross-origin browser request -> 403.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:5800"},
        {"origin", "https://evil.example"},
        {"content-type", "application/json"},
    };
    const auto res = CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
    EXPECT_EQ(AllowedCorsOriginForHeaders(headers), "");
  }

  // Duplicate Origin -> 403.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:5800"},
        {"origin", "http://127.0.0.1:5173"},
        {"origin", "http://localhost:5173"},
        {"content-type", "application/json"},
    };
    const auto res = CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
  }

  // Wrong Content-Type -> 415 when required, allowed for OPTIONS.
  {
    const std::vector<H> headers{
        {"host", "127.0.0.1:5800"},
        {"origin", "http://127.0.0.1:5173"},
        {"content-type", "text/plain"},
    };
    const auto post_res =
        CheckWriteRequestHeaders(headers, kTestPort, true, true);
    EXPECT_FALSE(post_res.ok);
    EXPECT_EQ(post_res.status, 415);
    const auto opt_res =
        CheckWriteRequestHeaders(headers, kTestPort, true, false);
    EXPECT_TRUE(opt_res.ok);
  }
}

// REQ-SAFE-35, REQ-SAFE-49: DisabledWritesManager in default read-only mode
// returns 405 on all write endpoints and exposes read-only metadata on GET.
TEST(DisabledWritesManagerTest, ReadOnlyDefaultModeRefusesAllWrites) {
  TempDir dir("readonly");
  const fs::path cfg_path = dir.path / "robot.toml";
  WriteTextFile(cfg_path, MakeSingleFileRobotToml());
  const auto robot_cfg = talos::config::ParseRobotConfig(cfg_path.string());

  DisabledWritesManager mgr;
  mgr.Configure({.writes_enabled = false,
                 .config_path = cfg_path.string(),
                 .config_write_root = "",
                 .open_rtms = false},
                &robot_cfg);

  const auto caps = mgr.HandleGetCapabilities(kBaseTimeNs);
  ASSERT_EQ(caps.status, 200);
  const json caps_doc = json::parse(caps.body);
  EXPECT_FALSE(caps_doc["writes_enabled"].get<bool>());
  EXPECT_FALSE(caps_doc["auto_selector_available"].get<bool>());
  EXPECT_FALSE(caps_doc["tuning_available"].get<bool>());
  EXPECT_FALSE(caps_doc["save_toml_supported"].get<bool>());
  EXPECT_FALSE(caps_doc["disabled_gate"]["allowed"].get<bool>());
  EXPECT_EQ(caps_doc["disabled_gate"]["reason"], "writes disabled");

  EXPECT_EQ(
      mgr.HandlePostAutoSelect(R"({"routine_index":0})", kBaseTimeNs).status,
      405);
  EXPECT_EQ(
      mgr.HandlePostTuningApply(
             R"({"kind":"param","subsystem":"arm","key":"setpoint_rad","value":1.0})",
             kBaseTimeNs)
          .status,
      405);
  EXPECT_EQ(mgr.HandlePostTuningReset(
                   R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})",
                   kBaseTimeNs)
                .status,
            405);
  EXPECT_EQ(mgr.HandlePostTuningPatch(
                   R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})")
                .status,
            405);
  EXPECT_EQ(mgr.HandlePostTuningSave(
                   R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})",
                   kBaseTimeNs)
                .status,
            405);
}

// REQ-SAFE-49: Opt-in manager validates motors/params/auto, tracks
// requested/actual/dirty, supports patch without save_toml_supported, and
// refuses save with 501 unless --config-write-root is configured.
TEST(DisabledWritesManagerTest, OptInValidationStatusPatchAndSaveLifecycle) {
  TempDir dir("optin");
  const fs::path cfg_path = dir.path / "robot.toml";
  WriteTextFile(cfg_path, MakeSingleFileRobotToml());
  const auto robot_cfg = talos::config::ParseRobotConfig(cfg_path.string());

  // First configure without --config-write-root (bundle / read-only checkout).
  DisabledWritesManager ro_save_mgr;
  ro_save_mgr.Configure({.writes_enabled = true,
                         .config_path = cfg_path.string(),
                         .config_write_root = "",
                         .open_rtms = false},
                        &robot_cfg);
  ro_save_mgr.ObserveHardwareState(MakeHwState(true, false), kBaseTimeNs);
  ro_save_mgr.ObserveDriverStation(MakeDsState(true, false), kBaseTimeNs);

  const json ro_caps =
      json::parse(ro_save_mgr.HandleGetCapabilities(kBaseTimeNs + 1000).body);
  EXPECT_TRUE(ro_caps["writes_enabled"].get<bool>());
  EXPECT_TRUE(ro_caps["auto_selector_available"].get<bool>());
  EXPECT_TRUE(ro_caps["tuning_available"].get<bool>());
  EXPECT_FALSE(ro_caps["save_toml_supported"].get<bool>());
  EXPECT_TRUE(ro_caps["disabled_gate"]["allowed"].get<bool>());

  // Patch preview still succeeds (200) even when save_toml_supported == false.
  const auto patch_res = ro_save_mgr.HandlePostTuningPatch(
      R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})");
  ASSERT_EQ(patch_res.status, 200) << patch_res.body;
  const json patch_doc = json::parse(patch_res.body);
  EXPECT_TRUE(patch_doc["ok"].get<bool>());
  EXPECT_NE(patch_doc["toml_patch"].get<std::string>().find("setpoint_rad"),
            std::string::npos);

  // Save returns 501 when save_toml_supported == false.
  const auto save_501 = ro_save_mgr.HandlePostTuningSave(
      R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})",
      kBaseTimeNs + 1000);
  EXPECT_EQ(save_501.status, 501) << save_501.body;

  // Protected keys always return 403 even on patch/save.
  EXPECT_EQ(
      ro_save_mgr
          .HandlePostTuningPatch(
              R"({"kind":"param","subsystem":"arm","key":"commissioned"})")
          .status,
      403);
  EXPECT_EQ(ro_save_mgr
                .HandlePostTuningSave(
                    R"({"kind":"param","subsystem":"arm","key":"can_id"})",
                    kBaseTimeNs + 1000)
                .status,
            403);

  // Now configure with writable --config-write-root.
  DisabledWritesManager mgr;
  mgr.Configure({.writes_enabled = true,
                 .config_path = cfg_path.string(),
                 .config_write_root = dir.path.string(),
                 .open_rtms = false},
                &robot_cfg);

  // Before observing HW/DS -> 409 stale.
  EXPECT_EQ(
      mgr.HandlePostAutoSelect(R"({"routine_index":1})", kBaseTimeNs).status,
      409);

  // Feed fresh configured disabled HW + connected disabled DS + Auto state.
  mgr.ObserveHardwareState(MakeHwState(true, false), kBaseTimeNs);
  mgr.ObserveDriverStation(MakeDsState(true, false), kBaseTimeNs);
  ::autonomous::AutonomousState auto_state(::autonomous::Phase::IDLE, 1, 0);
  mgr.ObserveAutonomousState(auto_state, kBaseTimeNs);

  const json auto_doc = json::parse(mgr.HandleGetAuto(kBaseTimeNs + 1000).body);
  EXPECT_EQ(auto_doc["default_index"], 1);
  EXPECT_EQ(auto_doc["active_index"], 1);
  EXPECT_TRUE(auto_doc["active_fresh"].get<bool>());
  EXPECT_EQ(auto_doc["phase"], "IDLE");
  ASSERT_EQ(auto_doc["routines"].size(), 2u);
  EXPECT_TRUE(auto_doc["routines"][0]["start_pose"].is_null());
  EXPECT_DOUBLE_EQ(auto_doc["routines"][1]["start_pose"]["x_m"], 1.5);
  EXPECT_DOUBLE_EQ(auto_doc["routines"][1]["start_pose"]["y_m"], 2.25);
  EXPECT_DOUBLE_EQ(auto_doc["routines"][1]["start_pose"]["yaw_rad"], 0.5);

  // Out-of-range auto routine -> 400.
  EXPECT_EQ(
      mgr.HandlePostAutoSelect(R"({"routine_index":99})", kBaseTimeNs + 1000)
          .status,
      400);
  EXPECT_EQ(
      mgr.HandlePostAutoSelect(R"({"routine_index":1.5})", kBaseTimeNs + 1000)
          .status,
      400);

  // Valid auto select with seed_pose.
  const auto sel_res = mgr.HandlePostAutoSelect(
      R"({"routine_index":0,"seed_pose":true})", kBaseTimeNs + 1000);
  ASSERT_EQ(sel_res.status, 200) << sel_res.body;
  const json sel_doc = json::parse(sel_res.body);
  EXPECT_TRUE(sel_doc["ok"].get<bool>());
  EXPECT_EQ(sel_doc["requested_index"], 0);
  EXPECT_TRUE(sel_doc["seed_pose"].get<bool>());
  EXPECT_GT(sel_doc["request_id"].get<int>(), 0);
  // GET /api/auto must serialize requested_index as a JSON integer scalar
  // (never a 1-element array from nlohmann::json{scalar}).
  const json auto_after_sel =
      json::parse(mgr.HandleGetAuto(kBaseTimeNs + 1000).body);
  ASSERT_TRUE(auto_after_sel["requested_index"].is_number_integer())
      << auto_after_sel.dump();
  EXPECT_EQ(auto_after_sel["requested_index"].get<int>(), 0);

  // Resolve assigned motor IDs for shoulder and shoulder_follower.
  const json initial_tuning =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  std::uint16_t shoulder_id = 0;
  std::uint16_t follower_id = 0;
  for (const auto& m : initial_tuning["motors"]) {
    if (m["motor_name"] == "shoulder")
      shoulder_id = m["id"].get<std::uint16_t>();
    if (m["motor_name"] == "shoulder_follower") {
      follower_id = m["id"].get<std::uint16_t>();
      EXPECT_TRUE(m["is_follower"].get<bool>());
    }
  }
  ASSERT_GT(shoulder_id, 0u);
  ASSERT_GT(follower_id, 0u);

  // Motor validation refusals: follower motor, negative p,
  // cruise_velocity > max_velocity_rps (80.0), unknown motor.
  EXPECT_EQ(mgr.HandlePostTuningApply(json{{"kind", "motor"},
                                           {"motor_id", follower_id},
                                           {"slot", 0},
                                           {"gains", {{"p", 1.0}}}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            400);
  EXPECT_EQ(mgr.HandlePostTuningApply(json{{"kind", "motor"},
                                           {"motor_id", shoulder_id},
                                           {"slot", 0},
                                           {"gains", {{"p", -1.0}}}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            400);
  EXPECT_EQ(mgr.HandlePostTuningApply(json{{"kind", "motor"},
                                           {"motor_id", shoulder_id},
                                           {"slot", 0},
                                           {"cruise_velocity_rps", 999.0}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            400);
  EXPECT_EQ(
      mgr.HandlePostTuningApply(
             R"({"kind":"motor","motor_id":999,"slot":0,"gains":{"p":1.0}})",
             kBaseTimeNs + 1000)
          .status,
      400);

  // Valid motor apply on shoulder.
  const auto apply_motor =
      mgr.HandlePostTuningApply(json{{"kind", "motor"},
                                     {"motor_id", shoulder_id},
                                     {"slot", 0},
                                     {"gains",
                                      {{"p", 3.25},
                                       {"i", 0.01},
                                       {"d", 0.2},
                                       {"s", 0.25},
                                       {"v", 0.14},
                                       {"a", 0.02},
                                       {"g", 0.4},
                                       {"gravity_type", "arm_cosine"}}},
                                     {"cruise_velocity_rps", 50.0},
                                     {"acceleration_rps2", 100.0},
                                     {"jerk_rps3", 200.0},
                                     {"motion_magic_expo_kv", 0.15},
                                     {"motion_magic_expo_ka", 0.05}}
                                    .dump(),
                                kBaseTimeNs + 1000);
  ASSERT_EQ(apply_motor.status, 200) << apply_motor.body;
  const std::uint32_t motor_req_id =
      json::parse(apply_motor.body)["request_id"].get<std::uint32_t>();

  // Observe OK MotorTuningStatus -> populates actual.
  const ::tuning::MotorTuningStatus ok_status(
      motor_req_id, shoulder_id, 0, ::tuning::TuningStatus::OK,
      ::tuning::GravityKind::ARM_COSINE, 3.25, 0.01, 0.2, 0.25, 0.14, 0.02, 0.4,
      50.0, 100.0, 200.0, 0.15, 0.05);
  mgr.ObserveTuningStatus(ok_status);

  // Subsequent REFUSED_ENABLED status updates last_status without clobbering
  // the previously applied actual gains with zeros.
  const ::tuning::MotorTuningStatus refused_status(
      motor_req_id + 1, shoulder_id, 0, ::tuning::TuningStatus::REFUSED_ENABLED,
      ::tuning::GravityKind::ELEVATOR_STATIC, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 0.0, 0.0);
  mgr.ObserveTuningStatus(refused_status);

  const json tuning_doc =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  const std::string initial_sha = tuning_doc["config_sha256"];
  ASSERT_FALSE(initial_sha.empty());
  bool found_shoulder = false;
  for (const auto& m : tuning_doc["motors"]) {
    if (m["id"] == shoulder_id) {
      found_shoulder = true;
      EXPECT_TRUE(m["dirty"].get<bool>());
      EXPECT_EQ(m["last_status"], "REFUSED_ENABLED");
      EXPECT_EQ(m["last_request_id"], motor_req_id + 1);
      EXPECT_DOUBLE_EQ(m["actual"]["slots"][0]["p"], 3.25);
      EXPECT_EQ(m["actual"]["slots"][0]["gravity_type"], "arm_cosine");
      EXPECT_DOUBLE_EQ(m["requested"]["slots"][0]["p"], 3.25);
    }
  }
  EXPECT_TRUE(found_shoulder);

  // Stale expected_sha256 -> 409 conflict.
  const auto conflict_res =
      mgr.HandlePostTuningSave(json{{"kind", "motor"},
                                    {"motor_id", shoulder_id},
                                    {"slot", 0},
                                    {"expected_sha256", "0000"}}
                                   .dump(),
                               kBaseTimeNs + 1000);
  ASSERT_EQ(conflict_res.status, 409) << conflict_res.body;
  EXPECT_EQ(json::parse(conflict_res.body)["code"], "disk_conflict");

  // Save with matching expected_sha256 -> 200, clears dirty, preserves
  // comments.
  const auto save_res =
      mgr.HandlePostTuningSave(json{{"kind", "motor"},
                                    {"motor_id", shoulder_id},
                                    {"slot", 0},
                                    {"expected_sha256", initial_sha}}
                                   .dump(),
                               kBaseTimeNs + 1000);
  ASSERT_EQ(save_res.status, 200) << save_res.body;
  const json save_doc = json::parse(save_res.body);
  EXPECT_TRUE(save_doc["ok"].get<bool>());
  EXPECT_NE(save_doc["sha256"].get<std::string>(), initial_sha);

  const std::string updated_toml = ReadTextFile(cfg_path);
  EXPECT_NE(updated_toml.find("# Top-level robot comment must survive"),
            std::string::npos);
  EXPECT_NE(updated_toml.find("# inline slot0 comment"), std::string::npos);
  EXPECT_NE(updated_toml.find("commissioned = false"), std::string::npos);
  EXPECT_NE(updated_toml.find("can_id = 11"), std::string::npos);

  // Round-trip parse through authoritative ParseRobotConfig.
  const auto reparsed = talos::config::ParseRobotConfig(cfg_path.string());
  bool found_reparsed = false;
  for (const auto& m : reparsed.hardware.motors) {
    if (m.id == shoulder_id) {
      found_reparsed = true;
      EXPECT_DOUBLE_EQ(m.slots[0].p, 3.25);
      EXPECT_EQ(m.slots[0].gravity_type,
                talos::hardware::GravityType::kArmCosine);
      EXPECT_DOUBLE_EQ(m.cruise_velocity_rps, 50.0);
      EXPECT_DOUBLE_EQ(m.acceleration_rps2, 100.0);
      EXPECT_DOUBLE_EQ(m.jerk_rps3, 200.0);
      EXPECT_DOUBLE_EQ(m.motion_magic_expo_kv, 0.15);
      EXPECT_DOUBLE_EQ(m.motion_magic_expo_ka, 0.05);
    }
  }
  EXPECT_TRUE(found_reparsed);

  // Register arm as a live /talos/command/param listener so param apply +
  // reset succeed and clear dirty.
  talos::introspect::NodeSnapshot arm_node;
  arm_node.name = "arm";
  arm_node.alive = true;
  arm_node.sources.push_back(talos::introspect::SourceSnapshot{
      .kind = talos::event::SourceKind::WATCHER,
      .name = std::string{::tuning::topics::kParamCommand},
  });
  const std::vector<talos::introspect::NodeSnapshot> arm_nodes{arm_node};
  mgr.ObserveRegistryNodes(arm_nodes);

  // Param apply + reset clears dirty.
  const auto apply_param = mgr.HandlePostTuningApply(
      R"({"kind":"param","subsystem":"arm","key":"limits.max_speed_rps","value":32.5})",
      kBaseTimeNs + 1000);
  ASSERT_EQ(apply_param.status, 200) << apply_param.body;
  // GET /api/tuning must serialize requested_value as a JSON number scalar
  // (never a 1-element array from nlohmann::json{scalar}).
  const json after_param =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  for (const auto& p : after_param["params"]) {
    if (p["subsystem"] == "arm" && p["key"] == "limits.max_speed_rps") {
      ASSERT_TRUE(p["requested_value"].is_number()) << p.dump();
      EXPECT_DOUBLE_EQ(p["requested_value"].get<double>(), 32.5);
      EXPECT_TRUE(p["dirty"].get<bool>());
      EXPECT_TRUE(p["live_tunable"].get<bool>());
    }
  }
  const auto reset_param = mgr.HandlePostTuningReset(
      R"({"kind":"param","subsystem":"arm","key":"limits.max_speed_rps"})",
      kBaseTimeNs + 1000);
  ASSERT_EQ(reset_param.status, 200) << reset_param.body;
  const json after_reset =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  for (const auto& p : after_reset["params"]) {
    if (p["subsystem"] == "arm" && p["key"] == "limits.max_speed_rps") {
      EXPECT_FALSE(p["dirty"].get<bool>());
      EXPECT_TRUE(p["requested_value"].is_null());
    }
  }

  // Robot enabled -> 409 on apply/reset/save.
  mgr.ObserveHardwareState(MakeHwState(true, true), kBaseTimeNs + 2000);
  EXPECT_EQ(
      mgr.HandlePostTuningApply(
             R"({"kind":"param","subsystem":"arm","key":"setpoint_rad","value":1.2})",
             kBaseTimeNs + 2500)
          .status,
      409);
  EXPECT_EQ(
      mgr.HandlePostTuningReset(
             json{{"kind", "motor"}, {"motor_id", shoulder_id}, {"slot", 0}}
                 .dump(),
             kBaseTimeNs + 2500)
          .status,
      409);
  EXPECT_EQ(mgr.HandlePostTuningSave(
                   R"({"kind":"param","subsystem":"arm","key":"setpoint_rad"})",
                   kBaseTimeNs + 2500)
                .status,
            409);
}

// REQ-SAFE-49: Surgical TOML patch preserves comments for subtable slots,
// creates missing slot subtables, and handles multi-file [[subsystems]]
// layouts.
TEST(TomlPatchTest, SubtableAndMultiFileCommentPreservingPatch) {
  TempDir dir("multifile");
  const fs::path root_toml = dir.path / "robot.toml";
  const fs::path arm_toml = dir.path / "subsystems" / "arm.toml";

  WriteTextFile(root_toml, R"toml(# Multi-file root
[robot]
name = "multi_bot"
period_us = 10000
command_timeout_us = 100000
commissioned = false

[[subsystems]]
name = "arm"
path = "subsystems/arm.toml"
)toml");

  WriteTextFile(arm_toml, R"toml(# Arm subsystem comment
[subsystem]
name = "arm"
node = "//example/arm:node"
period_us = 10000
hold_rad = 0.5 # keep hold comment

[limits]
max_speed_rps = 12.0 # nested comment

[motors.wrist]
type = "TalonFXS"
motor_arrangement = "minion_jst"
bus = "can_s2"
can_id = 21 # keep can_id comment
max_velocity_rps = 50.0

[motors.wrist.slot0]
p = 1.0 # keep wrist p
d = 0.1
gravity_type = "ElevatorStatic"
)toml");

  const auto cfg = talos::config::ParseRobotConfig(root_toml.string());
  ASSERT_EQ(cfg.hardware.motors.size(), 1u);
  const auto& wrist = cfg.hardware.motors[0];
  MotorTuningSnapshot saved;
  saved.slots = wrist.slots;
  saved.cruise_velocity_rps = wrist.cruise_velocity_rps;
  saved.acceleration_rps2 = wrist.acceleration_rps2;
  saved.jerk_rps3 = wrist.jerk_rps3;
  saved.motion_magic_expo_kv = wrist.motion_magic_expo_kv;
  saved.motion_magic_expo_ka = wrist.motion_magic_expo_ka;

  // Patch slot 0 inside subtable + MotionMagic fields.
  MotorTuningSnapshot desired = saved;
  desired.slots[0].p = 4.5;
  desired.slots[0].g = 0.6;
  desired.slots[0].gravity_type = talos::hardware::GravityType::kArmCosine;
  desired.cruise_velocity_rps = 20.0;
  desired.acceleration_rps2 = 40.0;

  const std::string initial_sha = ComputeConfigSha256(root_toml.string());
  ASSERT_FALSE(initial_sha.empty());

  const TomlPatchResult motor_save =
      SaveMotorTomlPatch(root_toml.string(), dir.path, "arm", "wrist", 0,
                         desired, saved, initial_sha);
  ASSERT_TRUE(motor_save.ok) << motor_save.error;
  EXPECT_EQ(fs::weakly_canonical(motor_save.target_file),
            fs::weakly_canonical(arm_toml));

  // Patch nested parameter [subsystem.limits] max_speed_rps.
  const TomlPatchResult param_save =
      SaveParamTomlPatch(root_toml.string(), dir.path, "arm",
                         "limits.max_speed_rps", 18.5, motor_save.sha256);
  ASSERT_TRUE(param_save.ok) << param_save.error;

  const std::string arm_text = ReadTextFile(arm_toml);
  EXPECT_NE(arm_text.find("# Arm subsystem comment"), std::string::npos);
  EXPECT_NE(arm_text.find("# keep hold comment"), std::string::npos);
  EXPECT_NE(arm_text.find("# nested comment"), std::string::npos);
  EXPECT_NE(arm_text.find("# keep can_id comment"), std::string::npos);
  EXPECT_NE(arm_text.find("# keep wrist p"), std::string::npos);
  EXPECT_NE(arm_text.find("can_id = 21"), std::string::npos);

  // Patch slot 1 (newly created subtable) on top of the updated file.
  MotorTuningSnapshot desired_slot1 = desired;
  desired_slot1.slots[1].p = 0.8;
  desired_slot1.slots[1].v = 0.11;
  const TomlPatchResult slot1_save =
      SaveMotorTomlPatch(root_toml.string(), dir.path, "arm", "wrist", 1,
                         desired_slot1, desired, param_save.sha256);
  ASSERT_TRUE(slot1_save.ok) << slot1_save.error;

  const auto reparsed = talos::config::ParseRobotConfig(root_toml.string());
  ASSERT_EQ(reparsed.hardware.motors.size(), 1u);
  EXPECT_DOUBLE_EQ(reparsed.hardware.motors[0].slots[0].p, 4.5);
  EXPECT_DOUBLE_EQ(reparsed.hardware.motors[0].slots[0].g, 0.6);
  EXPECT_EQ(reparsed.hardware.motors[0].slots[0].gravity_type,
            talos::hardware::GravityType::kArmCosine);
  EXPECT_DOUBLE_EQ(reparsed.hardware.motors[0].slots[1].p, 0.8);
  EXPECT_DOUBLE_EQ(reparsed.hardware.motors[0].slots[1].v, 0.11);
  EXPECT_DOUBLE_EQ(reparsed.hardware.motors[0].cruise_velocity_rps, 20.0);
  EXPECT_DOUBLE_EQ(talos::config::TomlData(
                       reparsed)["subsystems"]["arm"]["limits"]["max_speed_rps"]
                       .value_or(0.0),
                   18.5);
}

// REQ-SAFE-49: Disk modification between read and save triggers 409
// disk_conflict without touching disk; protected keys, symlinks, and path
// escapes outside --config-write-root are refused with 403.
TEST(TomlPatchTest, RefusesConflictsProtectedKeysSymlinksAndPathEscape) {
  TempDir dir("security");
  const fs::path write_root = dir.path / "root";
  const fs::path outside_dir = dir.path / "outside";
  fs::create_directories(write_root);
  fs::create_directories(outside_dir);

  const fs::path cfg_path = write_root / "robot.toml";
  WriteTextFile(cfg_path, MakeSingleFileRobotToml());

  const std::string sha1 = ComputeConfigSha256(cfg_path.string());
  ASSERT_FALSE(sha1.empty());

  // Protected key refusal (403).
  EXPECT_TRUE(IsForbiddenTuningParamKey("commissioned"));
  EXPECT_TRUE(IsForbiddenTuningParamKey("can_id"));
  EXPECT_TRUE(IsForbiddenTuningParamKey("nested.can_id"));
  EXPECT_TRUE(IsForbiddenTuningParamKey("period_us"));
  {
    const auto res = SaveParamTomlPatch(cfg_path.string(), write_root, "arm",
                                        "commissioned", 1.0, sha1);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403);
  }

  // Concurrent disk edit triggers 409 disk_conflict and preserves external
  // edit.
  {
    const std::string edited =
        ReadTextFile(cfg_path) + "\n# external user edit\n";
    WriteTextFile(cfg_path, edited);
    const auto res = SaveParamTomlPatch(cfg_path.string(), write_root, "arm",
                                        "setpoint_rad", 1.25, sha1);
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 409);
    EXPECT_EQ(res.error_code, "disk_conflict");
    EXPECT_EQ(res.expected_sha256, sha1);
    EXPECT_FALSE(res.sha256.empty());
    EXPECT_NE(res.sha256, sha1);
    EXPECT_NE(ReadTextFile(cfg_path).find("# external user edit"),
              std::string::npos);
  }

  // Path escape via ../outside.toml in [[subsystems]] -> 403.
  {
    const fs::path outside_sub = outside_dir / "escape.toml";
    WriteTextFile(outside_sub, R"toml([subsystem]
name = "escape"
node = "//example/escape:node"
gain_ratio = 1.0
)toml");
    const fs::path escape_root_cfg = write_root / "escape_robot.toml";
    WriteTextFile(escape_root_cfg, R"toml([robot]
name = "escape_bot"
period_us = 10000
command_timeout_us = 100000
[[subsystems]]
name = "escape"
path = "../outside/escape.toml"
)toml");
    const auto res = SaveParamTomlPatch(escape_root_cfg.string(), write_root,
                                        "escape", "gain_ratio", 2.0, "");
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403) << res.error;
    EXPECT_NE(ReadTextFile(outside_sub).find("gain_ratio = 1.0"),
              std::string::npos);
  }

  // Symlink leaf inside write_root pointing to another file -> 403.
  {
    const fs::path real_target = outside_dir / "real_sub.toml";
    WriteTextFile(real_target, R"toml([subsystem]
name = "linked"
node = "//example/linked:node"
gain_ratio = 1.0
)toml");
    const fs::path symlink_sub = write_root / "linked.toml";
    fs::create_symlink(real_target, symlink_sub);
    const fs::path sym_root_cfg = write_root / "sym_robot.toml";
    WriteTextFile(sym_root_cfg, R"toml([robot]
name = "sym_bot"
period_us = 10000
command_timeout_us = 100000
[[subsystems]]
name = "linked"
path = "linked.toml"
)toml");
    const auto res = SaveParamTomlPatch(sym_root_cfg.string(), write_root,
                                        "linked", "gain_ratio", 2.0, "");
    EXPECT_FALSE(res.ok);
    EXPECT_EQ(res.status, 403) << res.error;
    EXPECT_NE(ReadTextFile(real_target).find("gain_ratio = 1.0"),
              std::string::npos);
  }
}

// REQ-SAFE-49: Studio tuning never reports unregistered or static mechanism
// parameters as live-tunable, refuses POST /api/tuning/apply on them, and
// supports direct TOML patch/save with explicit values for restart-required
// parameters.
TEST(DisabledWritesManagerTest,
     LiveTunableHonestyRefusesPhantomApplyAndSupportsTomlOnlySave) {
  TempDir dir("live_tunable_honesty");
  const fs::path cfg_path = dir.path / "robot.toml";
  WriteTextFile(cfg_path, R"toml([robot]
name = "honest_bot"
period_us = 10000
command_timeout_us = 100000
commissioned = false

[studio]
allow_disabled_writes = true

[subsystems.elevator]
node = "//example/elevator:node"
period_us = 10000

[subsystems.elevator.lift]
tolerance_rot = 0.1
min_rot = 0.0
max_rot = 12.0
homing_v = -3.0

[subsystems.elevator.motors.lift]
type = "TalonFX"
bus = "can_s2"
can_id = 2
max_velocity_rps = 11.0

[subsystems.drivetrain]
node = "//example/drivetrain:node"
period_us = 10000
wheelbase_m = 0.6
)toml");

  const auto robot_cfg = talos::config::ParseRobotConfig(cfg_path.string());
  DisabledWritesManager mgr;
  mgr.Configure({.writes_enabled = true,
                 .config_path = cfg_path.string(),
                 .config_write_root = dir.path.string(),
                 .open_rtms = false},
                &robot_cfg);
  mgr.ObserveHardwareState(MakeHwState(true, false), kBaseTimeNs);
  mgr.ObserveDriverStation(MakeDsState(true, false), kBaseTimeNs);

  // Without any observed listener, every param fails closed
  // (live_tunable=false) and /api/tuning/apply is refused with 400.
  const std::string phantom_body =
      R"({"kind":"param","subsystem":"drivetrain","key":"wheelbase_m","value":0.7})";
  const auto phantom =
      mgr.HandlePostTuningApply(phantom_body, kBaseTimeNs + 1000);
  EXPECT_EQ(phantom.status, 400) << phantom.body;
  EXPECT_NE(phantom.body.find("not live-tunable"), std::string::npos);

  // Observe registry: elevator listens to /talos/command/param, drivetrain does
  // not.
  talos::introspect::NodeSnapshot elevator_node;
  elevator_node.name = "elevator";
  elevator_node.alive = true;
  elevator_node.sources.push_back(talos::introspect::SourceSnapshot{
      .kind = talos::event::SourceKind::WATCHER,
      .name = std::string{::tuning::topics::kParamCommand},
  });
  talos::introspect::NodeSnapshot drive_node;
  drive_node.name = "drivetrain";
  drive_node.alive = true;
  const std::vector<talos::introspect::NodeSnapshot> nodes{elevator_node,
                                                           drive_node};
  mgr.ObserveRegistryNodes(nodes);

  const json tuning = json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  auto find_live = [&](std::string_view sub, std::string_view key) -> bool {
    for (const auto& p : tuning["params"]) {
      if (p["subsystem"] == sub && p["key"] == key) {
        return p["live_tunable"].get<bool>();
      }
    }
    ADD_FAILURE() << "missing param " << sub << "." << key;
    return false;
  };
  EXPECT_TRUE(find_live("elevator", "lift.tolerance_rot"));
  EXPECT_FALSE(find_live("elevator", "lift.min_rot"));
  EXPECT_FALSE(find_live("elevator", "lift.max_rot"));
  EXPECT_FALSE(find_live("elevator", "lift.homing_v"));
  EXPECT_FALSE(find_live("drivetrain", "wheelbase_m"));

  // Live-tunable mechanism param accepts apply & reset.
  EXPECT_EQ(mgr.HandlePostTuningApply(json{{"kind", "param"},
                                           {"subsystem", "elevator"},
                                           {"key", "lift.tolerance_rot"},
                                           {"value", 0.2}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            200);
  EXPECT_EQ(mgr.HandlePostTuningReset(json{{"kind", "param"},
                                           {"subsystem", "elevator"},
                                           {"key", "lift.tolerance_rot"}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            200);

  // Static mechanism param and non-listening subsystem param refuse apply &
  // reset.
  EXPECT_EQ(mgr.HandlePostTuningApply(json{{"kind", "param"},
                                           {"subsystem", "elevator"},
                                           {"key", "lift.max_rot"},
                                           {"value", 15.0}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            400);
  EXPECT_EQ(mgr.HandlePostTuningReset(json{{"kind", "param"},
                                           {"subsystem", "drivetrain"},
                                           {"key", "wheelbase_m"}}
                                          .dump(),
                                      kBaseTimeNs + 1000)
                .status,
            400);

  // Restart-required (TOML-only) param still supports patch + save with an
  // explicit finite value, and rejects non-numeric values.
  const std::string bad_patch_body =
      R"({"kind":"param","subsystem":"drivetrain","key":"wheelbase_m","value":"bad"})";
  EXPECT_EQ(mgr.HandlePostTuningPatch(bad_patch_body).status, 400);
  const std::string ok_patch_body =
      R"({"kind":"param","subsystem":"drivetrain","key":"wheelbase_m","value":0.65})";
  const auto patch = mgr.HandlePostTuningPatch(ok_patch_body);
  ASSERT_EQ(patch.status, 200) << patch.body;
  const std::string toml_patch = json::parse(patch.body)["toml_patch"];
  EXPECT_NE(toml_patch.find("0.65"), std::string::npos);

  const std::string sha = tuning["config_sha256"];
  const std::string save_body =
      std::string{
          R"({"kind":"param","subsystem":"drivetrain","key":"wheelbase_m","value":0.65,"expected_sha256":")"} +
      sha + R"("})";
  const auto save = mgr.HandlePostTuningSave(save_body, kBaseTimeNs + 1000);
  ASSERT_EQ(save.status, 200) << save.body;
  EXPECT_NE(ReadTextFile(cfg_path).find("wheelbase_m = 0.65"),
            std::string::npos);
}

// REQ-SAFE-49: DisabledWritesManager must use talos::kMessageAlignment (8 B)
// for talos::Node-owned topics (/autonomous/state, /autonomous/command/select,
// /talos/command/param) across RTMS opens and introspection metadata, while
// keeping alignof(T) for hardware_node-owned ipc:: topics (/hw/* and
// /talos/{command,status}/tuning).
TEST(DisabledWritesManagerTest, AutonomousTopicsUseNodeMessageAlignment) {
  struct ScopedRtmsUnlink {
    std::vector<std::string> topics;
    explicit ScopedRtmsUnlink(std::vector<std::string> t)
        : topics(std::move(t)) {
      UnlinkAll();
    }
    ~ScopedRtmsUnlink() { UnlinkAll(); }
    void UnlinkAll() const {
      for (const std::string& topic : topics) {
        ::shm_unlink(ShmObjectName(topic).c_str());
      }
    }
  };

  // Verify described, registered, and self-reported endpoint alignments match
  // each topic's authoritative owner.
  const auto check_alignment = [](std::string_view topic,
                                  std::uint32_t alignment) {
    if (topic == ::autonomous::topics::kState ||
        topic == ::autonomous::topics::kSelect ||
        topic == ::tuning::topics::kParamCommand) {
      EXPECT_EQ(alignment, static_cast<std::uint32_t>(talos::kMessageAlignment))
          << topic;
    } else if (topic == talos::hardware::kStateTopic ||
               topic == talos::hardware::kDriverStationTopic) {
      EXPECT_EQ(alignment,
                static_cast<std::uint32_t>(alignof(talos::hardware::Packet)))
          << topic;
    } else if (topic == ::tuning::topics::kMotorCommand) {
      EXPECT_EQ(alignment, static_cast<std::uint32_t>(
                               alignof(::tuning::MotorTuningCommand)))
          << topic;
    } else if (topic == ::tuning::topics::kMotorStatus) {
      EXPECT_EQ(alignment, static_cast<std::uint32_t>(
                               alignof(::tuning::MotorTuningStatus)))
          << topic;
    }
  };
  for (const auto& src : DisabledWritesManager::DescribedSources()) {
    check_alignment(src.name, src.alignment);
  }

  TempDir dir("auto_alignment");
  const fs::path cfg_path = dir.path / "robot.toml";
  WriteTextFile(cfg_path, R"toml([robot]
name = "auto_align_bot"
period_us = 10000
command_timeout_us = 100000
commissioned = false

[studio]
allow_disabled_writes = true

[subsystems.autonomous]
node = "//frc/autonomous:node"
routines = ["DoNothing", "TwoPieceCenter"]
default_routine = "DoNothing"
)toml");
  const auto robot_cfg = talos::config::ParseRobotConfig(cfg_path.string());

  ScopedRtmsUnlink cleanup({
      std::string{talos::hardware::kStateTopic},
      std::string{talos::hardware::kDriverStationTopic},
      std::string{::tuning::topics::kMotorStatus},
      std::string{::tuning::topics::kMotorCommand},
      std::string{::tuning::topics::kParamCommand},
      std::string{::autonomous::topics::kState},
      std::string{::autonomous::topics::kSelect},
  });

  const RTMSOptions pub_opts{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
      .publisher = true,
      .session_owner = false,
  };
  const RTMSOptions sub_opts{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
      .publisher = false,
      .session_owner = false,
  };

  {
    // Create /autonomous/state and /autonomous/command/select using the exact
    // talos::kMessageAlignment layout that talos::Node creates, and /hw/* using
    // hardware_node's ipc::Publisher<Packet> layout (alignof(Packet)).
    RTMSQueue hw_pub(
        talos::hardware::kStateTopic, sizeof(talos::hardware::Packet),
        alignof(talos::hardware::Packet),
        talos::schema::Of<talos::hardware::Packet>(), MAX_SLOTS, pub_opts);
    RTMSQueue ds_pub(
        talos::hardware::kDriverStationTopic, sizeof(talos::hardware::Packet),
        alignof(talos::hardware::Packet),
        talos::schema::Of<talos::hardware::Packet>(), MAX_SLOTS, pub_opts);
    RTMSQueue auto_state_pub(::autonomous::topics::kState,
                             sizeof(::autonomous::AutonomousState),
                             talos::kMessageAlignment,
                             talos::schema::Of<::autonomous::AutonomousState>(),
                             MAX_SLOTS, pub_opts);
    RTMSQueue auto_select_sub(
        ::autonomous::topics::kSelect, sizeof(::autonomous::AutonomousSelect),
        talos::kMessageAlignment,
        talos::schema::Of<::autonomous::AutonomousSelect>(), MAX_SLOTS,
        sub_opts);
    const auto auto_select_reader = auto_select_sub.register_reader();
    ASSERT_TRUE(auto_select_reader.has_value());

    RTMSQueue param_cmd_sub(
        ::tuning::topics::kParamCommand, sizeof(::tuning::ParamTuningCommand),
        talos::kMessageAlignment,
        talos::schema::Of<::tuning::ParamTuningCommand>(), MAX_SLOTS, sub_opts);
    const auto param_reader = param_cmd_sub.register_reader();
    ASSERT_TRUE(param_reader.has_value());

    DisabledWritesManager mgr;
    ASSERT_NO_THROW(mgr.Configure({.writes_enabled = true,
                                   .config_path = cfg_path.string(),
                                   .config_write_root = "",
                                   .open_rtms = true},
                                  &robot_cfg));

    talos::event::Manifest reg_manifest;
    std::vector<talos::introspect::EndpointAttribute> reg_attrs;
    mgr.AppendRegistration(reg_manifest, reg_attrs, /*first_id=*/0);
    for (const auto& reg : reg_manifest) {
      check_alignment(reg.name, reg.alignment);
    }
    talos::introspect::NodeSnapshot self_node;
    mgr.AppendSelfSources(self_node, /*first_id=*/0);
    for (const auto& src : self_node.sources) {
      check_alignment(src.name, src.alignment);
    }

    ::testing::internal::CaptureStderr();
    mgr.CheckSegments(std::nullopt);
    const std::string attach_stderr = ::testing::internal::GetCapturedStderr();
    EXPECT_EQ(attach_stderr.find("layout mismatch"), std::string::npos)
        << attach_stderr;

    // Publish configured+disabled HW state, connected+disabled DS state, and an
    // AutonomousState distinct from default_routine (index 0) and IDLE.
    talos::hardware::Packet hw_pkt{};
    hw_pkt.size = static_cast<std::uint32_t>(talos::hardware::Encode(
        MakeHwState(/*configured=*/true, /*enabled=*/false), hw_pkt.data));
    ASSERT_EQ(hw_pub.write(std::as_bytes(std::span{&hw_pkt, 1}), kBaseTimeNs),
              WriteResult::SUCCESS);

    talos::hardware::Packet ds_pkt{};
    ds_pkt.size = static_cast<std::uint32_t>(talos::driver_station::Encode(
        MakeDsState(/*connected=*/true, /*enabled=*/false), ds_pkt.data));
    ASSERT_EQ(ds_pub.write(std::as_bytes(std::span{&ds_pkt, 1}), kBaseTimeNs),
              WriteResult::SUCCESS);

    const ::autonomous::AutonomousState state(::autonomous::Phase::DRIVE,
                                              /*_routine_index=*/1,
                                              /*_step_index=*/0);
    ASSERT_EQ(
        auto_state_pub.write(std::as_bytes(std::span{&state, 1}), kBaseTimeNs),
        WriteResult::SUCCESS);

    constexpr std::int64_t kPollOffsetNs = 1'000;
    const std::int64_t poll_ns = kBaseTimeNs + kPollOffsetNs;
    mgr.Poll(poll_ns);

    const auto auto_res = mgr.HandleGetAuto(poll_ns);
    ASSERT_EQ(auto_res.status, 200) << auto_res.body;
    const json auto_doc = json::parse(auto_res.body);
    EXPECT_TRUE(auto_doc["active_fresh"].get<bool>()) << auto_res.body;
    EXPECT_EQ(auto_doc["default_index"].get<int>(), 0);
    EXPECT_EQ(auto_doc["active_index"].get<int>(), 1);
    EXPECT_EQ(auto_doc["phase"], "DRIVE");
    EXPECT_TRUE(auto_doc["disabled_gate"]["allowed"].get<bool>())
        << auto_res.body;

    // POST /api/auto/select writes a valid AutonomousSelect readable by the
    // talos::kMessageAlignment reader.
    const auto sel_res = mgr.HandlePostAutoSelect(
        R"({"routine_index":1,"seed_pose":true})", poll_ns);
    ASSERT_EQ(sel_res.status, 200) << sel_res.body;
    const json sel_doc = json::parse(sel_res.body);
    ASSERT_TRUE(sel_doc["ok"].get<bool>());
    const std::uint32_t expected_req_id =
        sel_doc["request_id"].get<std::uint32_t>();

    std::vector<std::byte> rx_buf(sizeof(::autonomous::AutonomousSelect));
    MessageInfo info{};
    ASSERT_EQ(auto_select_sub.read_next(*auto_select_reader, rx_buf, info),
              ReadResult::OK);
    ::autonomous::AutonomousSelect rx_cmd{};
    std::memcpy(&rx_cmd, rx_buf.data(), sizeof(rx_cmd));
    EXPECT_EQ(rx_cmd.routine_index(), 1u);
    EXPECT_EQ(rx_cmd.request_id(), expected_req_id);
    EXPECT_TRUE(rx_cmd.seed_pose());

    auto_select_sub.release_reader(*auto_select_reader);
    param_cmd_sub.release_reader(*param_reader);
    mgr.Detach();
  }

  // Also verify the reverse startup order: studio_bridge creates
  // /autonomous/command/select first, and a talos::Node-layout reader attaches
  // afterwards without layout mismatch.
  {
    DisabledWritesManager bridge_first;
    ASSERT_NO_THROW(bridge_first.Configure({.writes_enabled = true,
                                            .config_path = cfg_path.string(),
                                            .config_write_root = "",
                                            .open_rtms = true},
                                           &robot_cfg));
    bridge_first.ObserveHardwareState(MakeHwState(true, false), kBaseTimeNs);
    bridge_first.ObserveDriverStation(MakeDsState(true, false), kBaseTimeNs);
    std::optional<RTMSQueue> late_select_sub;
    ASSERT_NO_THROW(late_select_sub.emplace(
        ::autonomous::topics::kSelect, sizeof(::autonomous::AutonomousSelect),
        talos::kMessageAlignment,
        talos::schema::Of<::autonomous::AutonomousSelect>(), MAX_SLOTS,
        sub_opts));
    const auto late_reader = late_select_sub->register_reader();
    ASSERT_TRUE(late_reader.has_value());
    constexpr std::int64_t kPollOffsetNs = 1'000;
    const auto late_sel = bridge_first.HandlePostAutoSelect(
        R"({"routine_index":0,"seed_pose":false})",
        kBaseTimeNs + kPollOffsetNs);
    ASSERT_EQ(late_sel.status, 200) << late_sel.body;
    std::vector<std::byte> rx_buf(sizeof(::autonomous::AutonomousSelect));
    MessageInfo info{};
    ASSERT_EQ(late_select_sub->read_next(*late_reader, rx_buf, info),
              ReadResult::OK);
    ::autonomous::AutonomousSelect rx_cmd{};
    std::memcpy(&rx_cmd, rx_buf.data(), sizeof(rx_cmd));
    EXPECT_EQ(rx_cmd.routine_index(), 0u);
    EXPECT_EQ(rx_cmd.request_id(),
              json::parse(late_sel.body)["request_id"].get<std::uint32_t>());
    EXPECT_FALSE(rx_cmd.seed_pose());
    late_select_sub->release_reader(*late_reader);
    bridge_first.Detach();
  }
}

// REQ-RT-20, REQ-OPS-34, REQ-SAFE-35
TEST(DisabledWritesManagerTest,
     AsyncTuningSaveSerializesAndExternalRegistrySyncTracksAvailability) {
  TempDir dir("async_save");
  const fs::path cfg_path = dir.path / "robot.toml";
  WriteTextFile(cfg_path, MakeSingleFileRobotToml());
  const auto robot_cfg = talos::config::ParseRobotConfig(cfg_path.string());

  DisabledWritesManager mgr;
  mgr.Configure({.writes_enabled = true,
                 .config_path = cfg_path.string(),
                 .config_write_root = dir.path.string(),
                 .open_rtms = false},
                &robot_cfg);
  mgr.SetExternalRegistrySync(true);
  mgr.ObserveHardwareState(MakeHwState(true, false), kBaseTimeNs);
  mgr.ObserveDriverStation(MakeDsState(true, false), kBaseTimeNs);

  // External registry sync drives param live_tunable without RegistryReader.
  talos::introspect::NodeSnapshot arm_node;
  arm_node.name = "arm";
  arm_node.alive = true;
  arm_node.sources.push_back(
      {.kind = talos::event::SourceKind::WATCHER,
       .name = std::string{::tuning::topics::kParamCommand}});
  mgr.ObserveRegistryNodes(
      std::span<const talos::introspect::NodeSnapshot>{&arm_node, 1});
  const json tuning_with_reg =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 1000).body);
  ASSERT_FALSE(tuning_with_reg["params"].empty());
  EXPECT_TRUE(tuning_with_reg["params"][0]["live_tunable"].get<bool>());
  mgr.ObserveRegistryUnavailable(kBaseTimeNs + 2000);
  const json tuning_no_reg =
      json::parse(mgr.HandleGetTuning(kBaseTimeNs + 2000).body);
  EXPECT_FALSE(tuning_no_reg["params"][0]["live_tunable"].get<bool>());

  // StartPostTuningSave offloads file I/O to worker thread, rejects concurrent
  // save with 409, and applies state in CompletePostTuningSave on caller
  // thread.
  std::promise<
      std::pair<DisabledWritesManager::TuningSaveOutcome, std::uint64_t>>
      done_promise;
  auto done_future = done_promise.get_future();
  std::thread::id worker_tid{};
  const auto caller_tid = std::this_thread::get_id();
  const auto immediate = mgr.StartPostTuningSave(
      R"({"kind":"param","subsystem":"arm","key":"setpoint_rad","value":2.75})",
      kBaseTimeNs + 3000,
      [&](DisabledWritesManager::TuningSaveOutcome outcome, std::uint64_t gen) {
        worker_tid = std::this_thread::get_id();
        done_promise.set_value({std::move(outcome), gen});
      });
  ASSERT_FALSE(immediate.has_value());

  const auto concurrent = mgr.StartPostTuningSave(
      R"({"kind":"param","subsystem":"arm","key":"setpoint_rad","value":3.0})",
      kBaseTimeNs + 3000,
      [](const DisabledWritesManager::TuningSaveOutcome&, std::uint64_t) {});
  ASSERT_TRUE(concurrent.has_value());
  EXPECT_EQ(concurrent->status, 409);

  auto [outcome, gen] = done_future.get();
  EXPECT_NE(worker_tid, caller_tid);
  const ApiResponse reply = mgr.CompletePostTuningSave(outcome, gen);
  ASSERT_EQ(reply.status, 200) << reply.body;
  const json saved_doc = json::parse(reply.body);
  EXPECT_TRUE(saved_doc["ok"].get<bool>());
  EXPECT_NE(ReadTextFile(cfg_path).find("2.75"), std::string::npos);

  // After completion, another save succeeds cleanly.
  std::promise<
      std::pair<DisabledWritesManager::TuningSaveOutcome, std::uint64_t>>
      second_promise;
  auto second_future = second_promise.get_future();
  ASSERT_FALSE(
      mgr.StartPostTuningSave(
             R"({"kind":"param","subsystem":"arm","key":"setpoint_rad","value":3.25})",
             kBaseTimeNs + 4000,
             [&](DisabledWritesManager::TuningSaveOutcome o, std::uint64_t g) {
               second_promise.set_value({std::move(o), g});
             })
          .has_value());
  auto [o2, g2] = second_future.get();
  EXPECT_EQ(mgr.CompletePostTuningSave(o2, g2).status, 200);
  mgr.Detach();
}

}  // namespace
}  // namespace studio
