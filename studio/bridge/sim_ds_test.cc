// Unit tests for studio_bridge simulation-only Virtual Driver Station client
// and field GLB reader (REQ-DEV-05, REQ-DEV-42, REQ-SAFE-35).

#include "studio/bridge/sim_ds.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <vector>

#include "studio/http/scoped_fd.h"
#include "studio/http/static_files.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/driver_station/virtual_ds_wire.h"

namespace studio {
namespace {

namespace ds = talos::driver_station;
namespace fs = std::filesystem;
using nlohmann::json;

constexpr std::int64_t kBaseTimeNs = 10'000'000'000LL;
constexpr std::int64_t kOneMsNs = 1'000'000LL;
constexpr int kRecvTimeoutUs = 500'000;

struct TempDir {
  fs::path path;

  explicit TempDir(std::string_view suffix) {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const char* tmpdir = std::getenv("TEST_TMPDIR");
    fs::path base = (tmpdir != nullptr && *tmpdir != '\0')
                        ? fs::path{tmpdir}
                        : fs::temp_directory_path();
    path = base / (std::string{"sim_ds_test_"} +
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

struct LoopbackUdpReceiver {
  studio::http::ScopedFd fd;
  std::uint16_t port{0};

  void Open() {
    const int raw = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(raw, 0);
    fd = studio::http::ScopedFd{raw};
    ASSERT_EQ(::fcntl(fd.get(), F_SETFD, FD_CLOEXEC), 0);

    timeval tv{};
    tv.tv_usec = kRecvTimeoutUs;
    ASSERT_EQ(::setsockopt(fd.get(), SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)),
              0);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    ASSERT_EQ(::bind(fd.get(), reinterpret_cast<const sockaddr*>(&addr),
                     sizeof(addr)),
              0);

    sockaddr_in bound{};
    socklen_t len = sizeof(bound);
    ASSERT_EQ(
        ::getsockname(fd.get(), reinterpret_cast<sockaddr*>(&bound), &len), 0);
    port = ntohs(bound.sin_port);
    ASSERT_GT(port, 0u);
  }

  bool RecvPacket(ds::VirtualDsPacket& out) {
    std::array<std::uint8_t, ds::kVirtualDsMaxBytes + 16> buf{};
    const ssize_t n = ::recv(fd.get(), buf.data(), buf.size(), 0);
    if (n <= 0) return false;
    return ds::DecodeVirtualDs(
        std::span<const std::uint8_t>{buf.data(), static_cast<std::size_t>(n)},
        out);
  }
};

void WriteBinaryFile(const fs::path& path, std::string_view bytes) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << path;
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  ASSERT_TRUE(out.good()) << path;
}

std::string MakeMinimalGlbBytes(std::size_t pad_bytes = 0) {
  std::string data = "glTF";
  // Version 2 little-endian + length placeholder + dummy chunk bytes.
  data.append("\x02\x00\x00\x00\x14\x00\x00\x00", 8);
  data.append(8 + pad_bytes, 'A');
  return data;
}

// REQ-SAFE-35: Non-simulation SimDsClient opens zero UDP sockets, refuses POST
// with 405, and serializes scalar status fields cleanly.
TEST(SimDsClientTest, RealRobotModeOpensNoSocketAndRefusesPost) {
  SimDsClient client;
  client.Configure({.simulation = false, .port = 12345, .port_file = "/tmp/p"});
  EXPECT_FALSE(client.simulation());
  EXPECT_FALSE(client.configured());
  EXPECT_FALSE(client.has_socket());
  EXPECT_EQ(client.ResolvePort(), 0u);

  const ApiResponse get_res = client.HandleGetSimDs(kBaseTimeNs);
  ASSERT_EQ(get_res.status, 200);
  const json get_doc = json::parse(get_res.body);
  ASSERT_TRUE(get_doc["simulation"].is_boolean());
  ASSERT_TRUE(get_doc["sim_ds_enabled"].is_boolean());
  ASSERT_TRUE(get_doc["port_ready"].is_boolean());
  ASSERT_TRUE(get_doc["reset_pose_available"].is_boolean());
  ASSERT_TRUE(get_doc["last_sequence"].is_number_integer());
  EXPECT_FALSE(get_doc["simulation"].get<bool>());
  EXPECT_FALSE(get_doc["sim_ds_enabled"].get<bool>());
  EXPECT_FALSE(get_doc["port_ready"].get<bool>());
  EXPECT_FALSE(get_doc["reset_pose_available"].get<bool>());
  EXPECT_EQ(get_doc["last_sequence"].get<std::uint64_t>(), 0u);
  EXPECT_TRUE(get_doc["last_sent_age_ms"].is_null());

  const ApiResponse post_res = client.HandlePostSimDs(
      R"({"mode":"teleop","enabled":true})", kBaseTimeNs);
  EXPECT_EQ(post_res.status, 405);
  const ApiResponse reset_res = client.HandlePostResetPose(
      R"({"x_m":2.0,"y_m":4.0,"yaw_rad":0.0})", kBaseTimeNs);
  EXPECT_EQ(reset_res.status, 405);
  EXPECT_FALSE(client.has_socket());
}

// REQ-DEV-05, REQ-SAFE-35: SimDsClient forwards valid VirtualDsPackets over
// loopback 127.0.0.1 UDP, enforces fail-closed disabled/E-Stop rules, and
// tracks monotonic sequence numbers and age.
TEST(SimDsClientTest, ForwardsValidPacketsAndEnforcesFailClosedModes) {
  LoopbackUdpReceiver rx;
  ASSERT_NO_FATAL_FAILURE(rx.Open());

  SimDsClient client;
  client.Configure({.simulation = true, .port = rx.port, .port_file = ""});
  EXPECT_TRUE(client.simulation());
  EXPECT_TRUE(client.configured());
  EXPECT_EQ(client.ResolvePort(), rx.port);

  // 1. Enabled teleop with red alliance, station 2, and joystick 0 inputs.
  const std::string teleop_body =
      json{
          {"mode", "teleop"},
          {"enabled", true},
          {"alliance", "red"},
          {"station", 2},
          {"override_joysticks", true},
          {"joysticks", json::array({{
                            {"port", 0},
                            {"connected", true},
                            {"axes", json::array({0.25, -1.0005, 0.5})},
                            {"buttons", 0x80000005u},
                            {"povs", json::array({90, -1})},
                        }})},
      }
          .dump();

  const ApiResponse res1 = client.HandlePostSimDs(teleop_body, kBaseTimeNs);
  ASSERT_EQ(res1.status, 200) << res1.body;
  const json doc1 = json::parse(res1.body);
  ASSERT_TRUE(doc1["ok"].is_boolean());
  ASSERT_TRUE(doc1["sequence"].is_number_integer());
  ASSERT_TRUE(doc1["port"].is_number_integer());
  EXPECT_TRUE(doc1["ok"].get<bool>());
  EXPECT_EQ(doc1["sequence"].get<std::uint64_t>(), 1u);
  EXPECT_EQ(doc1["port"].get<std::uint16_t>(), rx.port);

  ds::VirtualDsPacket pkt1{};
  ASSERT_TRUE(rx.RecvPacket(pkt1));
  EXPECT_EQ(pkt1.sequence, 1u);
  EXPECT_EQ(pkt1.control_flags, ds::kVirtualDsControlOverrideJoysticks);
  EXPECT_EQ(pkt1.data.fms.flags, ds::kDsAttached | ds::kTeleop | ds::kEnabled);
  EXPECT_EQ(pkt1.data.fms.alliance, ds::Alliance::kRed);
  EXPECT_EQ(pkt1.data.fms.station, 2u);
  EXPECT_GT(pkt1.data.mode_since_us, 0u);
  ASSERT_TRUE(pkt1.data.joysticks[0].connected);
  EXPECT_EQ(pkt1.data.joysticks[0].axis_count, 3u);
  EXPECT_FLOAT_EQ(pkt1.data.joysticks[0].axes[0], 0.25f);
  EXPECT_FLOAT_EQ(pkt1.data.joysticks[0].axes[1], -1.0f);
  EXPECT_FLOAT_EQ(pkt1.data.joysticks[0].axes[2], 0.5f);
  EXPECT_EQ(pkt1.data.joysticks[0].buttons, 0x80000005u);
  EXPECT_EQ(pkt1.data.joysticks[0].pov_count, 2u);
  EXPECT_EQ(pkt1.data.joysticks[0].povs[0], 90);
  EXPECT_EQ(pkt1.data.joysticks[0].povs[1], -1);

  // 2. Disabled mode with enabled=true MUST force enabled=false.
  const ApiResponse res2 = client.HandlePostSimDs(
      R"({"mode":"disabled","enabled":true})", kBaseTimeNs + 10 * kOneMsNs);
  ASSERT_EQ(res2.status, 200) << res2.body;
  ds::VirtualDsPacket pkt2{};
  ASSERT_TRUE(rx.RecvPacket(pkt2));
  EXPECT_EQ(pkt2.sequence, 2u);
  EXPECT_EQ(pkt2.data.fms.flags, ds::kDsAttached);
  EXPECT_EQ(pkt2.data.fms.alliance, ds::Alliance::kBlue);
  EXPECT_EQ(pkt2.data.fms.station, 1u);

  // 3. E-Stop with enabled=true MUST set kEStop and clear kEnabled.
  const ApiResponse res3 = client.HandlePostSimDs(
      R"({"mode":"autonomous","enabled":true,"estop":true})",
      kBaseTimeNs + 20 * kOneMsNs);
  ASSERT_EQ(res3.status, 200) << res3.body;
  ds::VirtualDsPacket pkt3{};
  ASSERT_TRUE(rx.RecvPacket(pkt3));
  EXPECT_EQ(pkt3.sequence, 3u);
  EXPECT_EQ(pkt3.data.fms.flags,
            ds::kDsAttached | ds::kAutonomous | ds::kEStop);

  // 4. Clear E-Stop + Release control flags.
  const ApiResponse res4 = client.HandlePostSimDs(
      R"({"mode":"disabled","clear_estop":true,"release":true})",
      kBaseTimeNs + 30 * kOneMsNs);
  ASSERT_EQ(res4.status, 200) << res4.body;
  ds::VirtualDsPacket pkt4{};
  ASSERT_TRUE(rx.RecvPacket(pkt4));
  EXPECT_EQ(pkt4.sequence, 4u);
  EXPECT_EQ(pkt4.control_flags,
            ds::kVirtualDsControlClearEStop | ds::kVirtualDsControlRelease);

  // 5. GET /api/sim/ds reports scalar age_ms and last_sequence.
  const ApiResponse status = client.HandleGetSimDs(kBaseTimeNs + 55 * kOneMsNs);
  ASSERT_EQ(status.status, 200);
  const json status_doc = json::parse(status.body);
  ASSERT_TRUE(status_doc["simulation"].is_boolean());
  ASSERT_TRUE(status_doc["sim_ds_enabled"].is_boolean());
  ASSERT_TRUE(status_doc["port_ready"].is_boolean());
  ASSERT_TRUE(status_doc["reset_pose_available"].is_boolean());
  ASSERT_TRUE(status_doc["last_sequence"].is_number_integer());
  ASSERT_TRUE(status_doc["last_sent_age_ms"].is_number());
  EXPECT_TRUE(status_doc["port_ready"].get<bool>());
  EXPECT_TRUE(status_doc["reset_pose_available"].get<bool>());
  EXPECT_EQ(status_doc["last_sequence"].get<std::uint64_t>(), 4u);
  EXPECT_DOUBLE_EQ(status_doc["last_sent_age_ms"].get<double>(), 25.0);
}

// REQ-DEV-05: Port-file resolution handles late startup, gateway restarts to a
// new port, invalid port files, and symlink refusal.
TEST(SimDsClientTest, PortFileResolutionHandlesStartupAndRestart) {
  TempDir dir("portfile");
  const fs::path port_file = dir.path / "sim_ds_port";

  LoopbackUdpReceiver rx1;
  LoopbackUdpReceiver rx2;
  ASSERT_NO_FATAL_FAILURE(rx1.Open());
  ASSERT_NO_FATAL_FAILURE(rx2.Open());

  SimDsClient client;
  client.Configure(
      {.simulation = true, .port = 0, .port_file = port_file.string()});
  EXPECT_TRUE(client.configured());

  // Port file not created yet -> port_ready=false, POST returns 503.
  EXPECT_EQ(client.ResolvePort(), 0u);
  EXPECT_FALSE(
      json::parse(client.HandleGetSimDs(kBaseTimeNs).body)["port_ready"]
          .get<bool>());
  const ApiResponse not_ready =
      client.HandlePostSimDs(R"({"mode":"disabled"})", kBaseTimeNs);
  EXPECT_EQ(not_ready.status, 503);
  EXPECT_EQ(client.last_sequence(), 0u);

  // sim_gateway writes port 1 -> POST delivers to rx1.
  WriteBinaryFile(port_file, std::to_string(rx1.port) + "\n");
  EXPECT_EQ(client.ResolvePort(), rx1.port);
  const ApiResponse ok1 = client.HandlePostSimDs(
      R"({"mode":"test","enabled":true})", kBaseTimeNs + kOneMsNs);
  ASSERT_EQ(ok1.status, 200) << ok1.body;
  ds::VirtualDsPacket pkt1{};
  ASSERT_TRUE(rx1.RecvPacket(pkt1));
  EXPECT_EQ(pkt1.sequence, 1u);
  EXPECT_EQ(pkt1.data.fms.flags, ds::kDsAttached | ds::kTest | ds::kEnabled);

  // sim_gateway restarts and atomically writes port 2 -> POST delivers to rx2.
  WriteBinaryFile(port_file, std::to_string(rx2.port) + "\n");
  const ApiResponse ok2 = client.HandlePostSimDs(
      R"({"mode":"teleop","enabled":true})", kBaseTimeNs + 2 * kOneMsNs);
  ASSERT_EQ(ok2.status, 200) << ok2.body;
  EXPECT_EQ(json::parse(ok2.body)["port"].get<std::uint16_t>(), rx2.port);
  ds::VirtualDsPacket pkt2{};
  ASSERT_TRUE(rx2.RecvPacket(pkt2));
  EXPECT_EQ(pkt2.sequence, 2u);

  // Invalid port contents (0, out-of-range, garbage) and symlinks fail closed.
  for (const std::string_view bad : {"0\n", "70000\n", "abc\n", ""}) {
    WriteBinaryFile(port_file, bad);
    EXPECT_EQ(client.ResolvePort(), 0u) << bad;
    EXPECT_EQ(
        client.HandlePostSimDs(R"({"mode":"disabled"})", kBaseTimeNs).status,
        503);
  }
  const fs::path real_file = dir.path / "real_port";
  WriteBinaryFile(real_file, std::to_string(rx1.port) + "\n");
  fs::remove(port_file);
  fs::create_symlink(real_file, port_file);
  EXPECT_EQ(client.ResolvePort(), 0u);
}

// REQ-DEV-05: Steady-state 60 Hz POSTs reuse the cached port from `port_file`
// without re-opening the file on disk while mtime/metadata stay unchanged, and
// immediately re-read when the file changes or fail closed if replaced by a
// symlink.
TEST(SimDsClientTest, PortFileCacheSkipsDiskReadsUntilMetadataChanges) {
  TempDir dir("portfile_cache");
  const fs::path port_file = dir.path / "sim_ds_port";

  LoopbackUdpReceiver rx1;
  LoopbackUdpReceiver rx2;
  ASSERT_NO_FATAL_FAILURE(rx1.Open());
  ASSERT_NO_FATAL_FAILURE(rx2.Open());

  WriteBinaryFile(port_file, std::to_string(rx1.port) + "\n");
  // Backdate mtime past the coarse-mtime settle window so caching engages.
  fs::last_write_time(
      port_file, fs::file_time_type::clock::now() - std::chrono::seconds{2});

  SimDsClient client;
  client.Configure(
      {.simulation = true, .port = 0, .port_file = port_file.string()});
  EXPECT_EQ(client.port_file_reads(), 0u);

  for (int i = 0; i < 10; ++i) {
    const ApiResponse res = client.HandlePostSimDs(
        R"({"mode":"teleop","enabled":true})", kBaseTimeNs + i * kOneMsNs);
    ASSERT_EQ(res.status, 200) << res.body;
    ds::VirtualDsPacket pkt{};
    ASSERT_TRUE(rx1.RecvPacket(pkt));
    EXPECT_EQ(pkt.sequence, static_cast<std::uint64_t>(i + 1));
  }
  EXPECT_EQ(client.port_file_reads(), 1u);

  // Overwriting port_file updates mtime -> cache invalidates and picks up rx2.
  WriteBinaryFile(port_file, std::to_string(rx2.port) + "\n");
  const ApiResponse res_restarted = client.HandlePostSimDs(
      R"({"mode":"teleop","enabled":true})", kBaseTimeNs + 20 * kOneMsNs);
  ASSERT_EQ(res_restarted.status, 200) << res_restarted.body;
  EXPECT_EQ(json::parse(res_restarted.body)["port"].get<std::uint16_t>(),
            rx2.port);
  EXPECT_EQ(client.port_file_reads(), 2u);
  ds::VirtualDsPacket pkt2{};
  ASSERT_TRUE(rx2.RecvPacket(pkt2));
  EXPECT_EQ(pkt2.sequence, 11u);

  // Replacing with a symlink fails closed via lstat without reading the target.
  const fs::path target = dir.path / "target_port";
  WriteBinaryFile(target, std::to_string(rx1.port) + "\n");
  fs::remove(port_file);
  fs::create_symlink(target, port_file);
  EXPECT_EQ(client.ResolvePort(), 0u);
  EXPECT_EQ(client.port_file_reads(), 2u);
}

// REQ-DEV-05, REQ-SAFE-35: Malformed JSON, wrong types, out-of-range axes,
// invalid ports/stations/POVs are rejected with 400 without advancing sequence.
TEST(SimDsClientTest, RejectsMalformedAndOutOfRangePayloads) {
  LoopbackUdpReceiver rx;
  ASSERT_NO_FATAL_FAILURE(rx.Open());

  SimDsClient client;
  client.Configure({.simulation = true, .port = rx.port, .port_file = ""});

  const std::vector<std::string> bad_bodies = {
      "{not json",
      "[]",
      R"({"mode":"invalid"})",
      R"({"mode":123})",
      R"({"enabled":"yes"})",
      R"({"estop":1})",
      R"({"clear_estop":"no"})",
      R"({"release":0})",
      R"({"override_joysticks":1})",
      R"({"alliance":"green"})",
      R"({"station":0})",
      R"({"station":4})",
      R"({"station":1.5})",
      R"({"station":true})",
      R"({"joysticks":"not-array"})",
      R"({"joysticks":[{}]})",
      R"({"joysticks":[{"port":-1,"connected":true}]})",
      R"({"joysticks":[{"port":6,"connected":true}]})",
      R"({"joysticks":[{"port":0,"connected":true},{"port":0,"connected":true}]})",
      R"({"joysticks":[{"port":0,"connected":"true"}]})",
      R"({"joysticks":[{"port":0,"connected":true,"axes":[1.05]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"axes":[-1.5]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"axes":["0.5"]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"axes":[0,0,0,0,0,0,0,0,0,0,0,0,0]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"buttons":-1}]})",
      R"({"joysticks":[{"port":0,"connected":true,"buttons":4294967296}]})",
      R"({"joysticks":[{"port":0,"connected":true,"buttons":1.5}]})",
      R"({"joysticks":[{"port":0,"connected":true,"povs":[-2]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"povs":[360]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"povs":[90.5]}]})",
      R"({"joysticks":[{"port":0,"connected":true,"povs":[0,90,180,270,0]}]})",
  };

  for (const auto& body : bad_bodies) {
    SCOPED_TRACE(body);
    const ApiResponse res = client.HandlePostSimDs(body, kBaseTimeNs);
    EXPECT_EQ(res.status, 400) << res.body;
    const json parsed = json::parse(res.body);
    ASSERT_TRUE(parsed["ok"].is_boolean());
    EXPECT_FALSE(parsed["ok"].get<bool>());
  }
  EXPECT_EQ(client.last_sequence(), 0u);
}

// REQ-DEV-05, REQ-SAFE-35: POST /api/sim/reset_pose validates finite pose
// coordinates and bounds, refuses with 409 when enabled or e-stopped (via both
// Virtual-DS state and DisabledGate), and forwards monotonic reset-pose UDP
// packets over 127.0.0.1 while disabled.
TEST(SimDsClientTest, ResetPoseValidatesBoundsRefusesEnabledAndForwardsUdp) {
  LoopbackUdpReceiver rx;
  ASSERT_NO_FATAL_FAILURE(rx.Open());

  SimDsClient client;
  client.Configure({.simulation = true,
                    .port = rx.port,
                    .port_file = "",
                    .field_length_m = 16.0,
                    .field_width_m = 8.0});

  const json get_doc = json::parse(client.HandleGetSimDs(kBaseTimeNs).body);
  EXPECT_TRUE(get_doc["reset_pose_available"].get<bool>());

  // 1. Malformed JSON, missing/non-numeric fields, and out-of-field bounds ->
  // 400 without advancing sequence or nonce.
  const std::vector<std::string> bad_bodies = {
      "{bad",
      "[]",
      R"({"x_m":2.0,"y_m":4.0})",
      R"({"x_m":"2.0","y_m":4.0,"yaw_rad":0.0})",
      R"({"x_m":true,"y_m":4.0,"yaw_rad":0.0})",
      R"({"x_m":-8.1,"y_m":0.0,"yaw_rad":0.0})",
      R"({"x_m":8.1,"y_m":0.0,"yaw_rad":0.0})",
      R"({"x_m":2.0,"y_m":-4.5,"yaw_rad":0.0})",
      R"({"x_m":2.0,"y_m":4.5,"yaw_rad":0.0})",
  };
  for (const auto& body : bad_bodies) {
    SCOPED_TRACE(body);
    const ApiResponse res = client.HandlePostResetPose(body, kBaseTimeNs);
    EXPECT_EQ(res.status, 400) << res.body;
    EXPECT_FALSE(json::parse(res.body)["ok"].get<bool>());
  }
  EXPECT_EQ(client.last_sequence(), 0u);
  EXPECT_EQ(client.last_reset_nonce(), 0u);

  // 2. Refused with 409 when authoritative DisabledGate reports enabled.
  DisabledGate hw_enabled_gate{.allowed = false, .hw_enabled = true};
  EXPECT_EQ(client
                .HandlePostResetPose(R"({"x_m":2.0,"y_m":4.0,"yaw_rad":0.5})",
                                     kBaseTimeNs, &hw_enabled_gate)
                .status,
            409);
  DisabledGate ds_enabled_gate{.allowed = false, .ds_enabled = true};
  EXPECT_EQ(client
                .HandlePostResetPose(R"({"x_m":2.0,"y_m":4.0,"yaw_rad":0.5})",
                                     kBaseTimeNs, &ds_enabled_gate)
                .status,
            409);

  // 3. Refused with 409 when Virtual-DS is enabled, allowed once disabled.
  ASSERT_EQ(client
                .HandlePostSimDs(R"({"mode":"autonomous","enabled":true})",
                                 kBaseTimeNs)
                .status,
            200);
  ds::VirtualDsPacket drain{};
  ASSERT_TRUE(rx.RecvPacket(drain));
  EXPECT_EQ(client
                .HandlePostResetPose(R"({"x_m":2.0,"y_m":4.0,"yaw_rad":0.5})",
                                     kBaseTimeNs + 10 * kOneMsNs)
                .status,
            409);

  ASSERT_EQ(client
                .HandlePostSimDs(R"({"mode":"disabled","enabled":false})",
                                 kBaseTimeNs + 20 * kOneMsNs)
                .status,
            200);
  ASSERT_TRUE(rx.RecvPacket(drain));

  // 4. Disabled + safe gate -> 200 OK and loopback UDP packet with monotonic
  // reset_nonce and pose-only flags.
  DisabledGate disabled_gate{.allowed = true,
                             .ds_connected = true,
                             .ds_enabled = false,
                             .hw_enabled = false,
                             .hw_fresh = true,
                             .ds_fresh = true};
  const ApiResponse ok1 = client.HandlePostResetPose(
      R"({"x_m":-6.0,"y_m":-2.5,"yaw_rad":-1.57079632679})",
      kBaseTimeNs + 30 * kOneMsNs, &disabled_gate);
  ASSERT_EQ(ok1.status, 200) << ok1.body;
  const json ok1_doc = json::parse(ok1.body);
  EXPECT_TRUE(ok1_doc["ok"].get<bool>());
  EXPECT_EQ(ok1_doc["reset_nonce"].get<std::uint64_t>(), 1u);
  EXPECT_EQ(ok1_doc["sequence"].get<std::uint64_t>(), 3u);
  EXPECT_EQ(ok1_doc["port"].get<std::uint16_t>(), rx.port);
  EXPECT_DOUBLE_EQ(ok1_doc["pose"]["x_m"].get<double>(), -6.0);
  EXPECT_DOUBLE_EQ(ok1_doc["pose"]["y_m"].get<double>(), -2.5);
  EXPECT_NEAR(ok1_doc["pose"]["yaw_rad"].get<double>(), -1.57079632679, 1e-12);

  ds::VirtualDsPacket pkt1{};
  ASSERT_TRUE(rx.RecvPacket(pkt1));
  EXPECT_EQ(pkt1.sequence, 3u);
  EXPECT_EQ(pkt1.control_flags, ds::kVirtualDsControlResetPose);
  EXPECT_EQ(pkt1.data.fms.flags, 0u);
  EXPECT_EQ(pkt1.reset_pose.nonce, 1u);
  EXPECT_DOUBLE_EQ(pkt1.reset_pose.x_m, -6.0);
  EXPECT_DOUBLE_EQ(pkt1.reset_pose.y_m, -2.5);
  EXPECT_NEAR(pkt1.reset_pose.yaw_rad, -1.57079632679, 1e-12);

  // 5. E-Stop latches and blocks reset_pose even after disabled packets until
  // explicit clear_estop arrives.
  ASSERT_EQ(client
                .HandlePostSimDs(R"({"mode":"disabled","estop":true})",
                                 kBaseTimeNs + 40 * kOneMsNs)
                .status,
            200);
  ASSERT_TRUE(rx.RecvPacket(drain));
  EXPECT_EQ(
      client
          .HandlePostResetPose(R"({"x_m":2.0,"y_m":2.0,"yaw_rad":0.0})",
                               kBaseTimeNs + 50 * kOneMsNs, &disabled_gate)
          .status,
      409);

  ASSERT_EQ(client
                .HandlePostSimDs(R"({"mode":"disabled","enabled":false})",
                                 kBaseTimeNs + 60 * kOneMsNs)
                .status,
            200);
  ASSERT_TRUE(rx.RecvPacket(drain));
  EXPECT_EQ(
      client
          .HandlePostResetPose(R"({"x_m":2.0,"y_m":2.0,"yaw_rad":0.0})",
                               kBaseTimeNs + 70 * kOneMsNs, &disabled_gate)
          .status,
      409);

  ASSERT_EQ(client
                .HandlePostSimDs(R"({"mode":"disabled","clear_estop":true})",
                                 kBaseTimeNs + 80 * kOneMsNs)
                .status,
            200);
  ASSERT_TRUE(rx.RecvPacket(drain));

  const ApiResponse ok2 =
      client.HandlePostResetPose(R"({"x_m":2.0,"y_m":2.0,"yaw_rad":0.0})",
                                 kBaseTimeNs + 90 * kOneMsNs, &disabled_gate);
  ASSERT_EQ(ok2.status, 200) << ok2.body;
  EXPECT_EQ(json::parse(ok2.body)["reset_nonce"].get<std::uint64_t>(), 2u);
  ds::VirtualDsPacket pkt2{};
  ASSERT_TRUE(rx.RecvPacket(pkt2));
  EXPECT_EQ(pkt2.reset_pose.nonce, 2u);

  // 6. Without configured field bounds, sanity bounds [-100, 100] m apply.
  SimDsClient unbounded;
  unbounded.Configure({.simulation = true, .port = rx.port, .port_file = ""});
  EXPECT_EQ(unbounded
                .HandlePostResetPose(R"({"x_m":101.0,"y_m":0.0,"yaw_rad":0.0})",
                                     kBaseTimeNs)
                .status,
            400);
  EXPECT_EQ(unbounded
                .HandlePostResetPose(R"({"x_m":-5.0,"y_m":12.0,"yaw_rad":0.0})",
                                     kBaseTimeNs)
                .status,
            200);
  ASSERT_TRUE(rx.RecvPacket(pkt2));
  EXPECT_DOUBLE_EQ(pkt2.reset_pose.x_m, -5.0);
}

// REQ-DEV-42, REQ-SAFE-35: Field GLB reader follows Bazel runfiles symlinks,
// enforces glTF magic and size bounds, maps .glb MIME type, and enriches
// /api/capabilities cleanly.
TEST(FieldGlbTest, ValidatesMagicFollowsSymlinksAndEnforcesSizeBounds) {
  TempDir dir("glb");
  const fs::path real_glb = dir.path / "field.glb";
  const fs::path link_glb = dir.path / "runfiles_field.glb";
  const fs::path bad_magic = dir.path / "bad.glb";
  const fs::path too_short = dir.path / "short.glb";
  const fs::path over_cap = dir.path / "over.glb";

  const std::string glb_bytes = MakeMinimalGlbBytes(16);
  WriteBinaryFile(real_glb, glb_bytes);
  fs::create_symlink(real_glb, link_glb);
  WriteBinaryFile(bad_magic, "NOPE0123456789ABCDEF");
  WriteBinaryFile(too_short, "glTF123");
  WriteBinaryFile(over_cap, MakeMinimalGlbBytes(128));

  EXPECT_EQ(studio::http::MimeType("assets/field.glb"), "model/gltf-binary");
  EXPECT_EQ(studio::http::MimeType("assets/robot.glb"), "model/gltf-binary");

  // Regular file and symlink both succeed.
  const auto reg = ReadFieldGlb(real_glb, 64);
  EXPECT_EQ(reg.status, studio::http::BoundedFileStatus::kOk);
  EXPECT_EQ(reg.body, glb_bytes);
  EXPECT_TRUE(FieldGlbAvailable(real_glb, 64));

  const auto sym = ReadFieldGlb(link_glb, 64);
  EXPECT_EQ(sym.status, studio::http::BoundedFileStatus::kOk);
  EXPECT_EQ(sym.body, glb_bytes);
  EXPECT_TRUE(FieldGlbAvailable(link_glb, 64));

  // Bad magic, too short, missing, empty path -> 404 / unavailable.
  EXPECT_EQ(ReadFieldGlb(bad_magic, 64).status,
            studio::http::BoundedFileStatus::kNotFound);
  EXPECT_FALSE(FieldGlbAvailable(bad_magic, 64));

  EXPECT_EQ(ReadFieldGlb(too_short, 64).status,
            studio::http::BoundedFileStatus::kNotFound);
  EXPECT_FALSE(FieldGlbAvailable(too_short, 64));

  EXPECT_EQ(ReadFieldGlb(dir.path / "missing.glb", 64).status,
            studio::http::BoundedFileStatus::kNotFound);
  EXPECT_FALSE(FieldGlbAvailable(dir.path / "missing.glb", 64));
  EXPECT_FALSE(FieldGlbAvailable("", 64));

  // Oversized -> 413 / unavailable.
  EXPECT_EQ(ReadFieldGlb(over_cap, 64).status,
            studio::http::BoundedFileStatus::kTooLarge);
  EXPECT_FALSE(FieldGlbAvailable(over_cap, 64));

  // Capabilities enrichment preserves base keys and serializes scalars cleanly.
  const std::string enriched_on = EnrichCapabilitiesJson(
      R"({"writes_enabled":false})", /*simulation=*/true,
      /*sim_ds_enabled=*/true, /*field_glb_available=*/true,
      /*robot_glb_available=*/true);
  const json on_doc = json::parse(enriched_on);
  ASSERT_TRUE(on_doc["writes_enabled"].is_boolean());
  ASSERT_TRUE(on_doc["simulation"].is_boolean());
  ASSERT_TRUE(on_doc["sim_ds_enabled"].is_boolean());
  ASSERT_TRUE(on_doc["field_glb"].is_string());
  ASSERT_TRUE(on_doc["robot_glb"].is_string());
  EXPECT_FALSE(on_doc["writes_enabled"].get<bool>());
  EXPECT_TRUE(on_doc["simulation"].get<bool>());
  EXPECT_TRUE(on_doc["sim_ds_enabled"].get<bool>());
  EXPECT_EQ(on_doc["field_glb"].get<std::string>(), "/field.glb");
  EXPECT_EQ(on_doc["robot_glb"].get<std::string>(), "/robot.glb");
  EXPECT_FALSE(on_doc.contains("viewers"));

  // A page refused at the viewer limit reads the count here (REQ-OPS-23).
  const json viewers_doc = json::parse(EnrichCapabilitiesJson(
      "{}", /*simulation=*/true, /*sim_ds_enabled=*/true,
      /*field_glb_available=*/false, /*robot_glb_available=*/false,
      ViewerCount{.connected = 2, .limit = 3}));
  EXPECT_EQ(viewers_doc["viewers"]["connected"], 2);
  EXPECT_EQ(viewers_doc["viewers"]["limit"], 3);

  const std::string enriched_robot_only = EnrichCapabilitiesJson(
      R"({"writes_enabled":false})", /*simulation=*/true,
      /*sim_ds_enabled=*/false, /*field_glb_available=*/false,
      /*robot_glb_available=*/true);
  const json robot_only_doc = json::parse(enriched_robot_only);
  EXPECT_TRUE(robot_only_doc["field_glb"].is_null());
  ASSERT_TRUE(robot_only_doc["robot_glb"].is_string());
  EXPECT_EQ(robot_only_doc["robot_glb"].get<std::string>(), "/robot.glb");

  const std::string enriched_off = EnrichCapabilitiesJson(
      R"({"writes_enabled":false})", /*simulation=*/false,
      /*sim_ds_enabled=*/false, /*field_glb_available=*/false,
      /*robot_glb_available=*/false);
  const json off_doc = json::parse(enriched_off);
  EXPECT_FALSE(off_doc["simulation"].get<bool>());
  EXPECT_FALSE(off_doc["sim_ds_enabled"].get<bool>());
  EXPECT_TRUE(off_doc["field_glb"].is_null());
  EXPECT_TRUE(off_doc["robot_glb"].is_null());
}

}  // namespace
}  // namespace studio
