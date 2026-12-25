#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/launcher/file_digest.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_process_test_support.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/process/test_support.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::DescribingStub;
using ::talos::launcher::testing::ExpectPreProbeRefusal;
using ::talos::launcher::testing::FixtureTomlText;
using ::talos::launcher::testing::GraphErrors;
using ::talos::launcher::testing::GraphFindings;
using ::talos::launcher::testing::ReadIfExists;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::SessionEnv;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::testing::ReadTextFile;
using ::talos::testing::ScopedTempDir;

TEST(LauncherBundleTest, ResolveBinaryPrefersOverrideThenBazelBin) {
  std::map<std::string, std::string> overrides;
  overrides["//example/alpha:node"] = "/bin/alpha";
  overrides["@override_mod//:node"] = "/bin/override_mod";
  EXPECT_EQ(ResolveBinary("//example/alpha:node", overrides), "/bin/alpha");
  EXPECT_EQ(ResolveBinary("@override_mod//:node", overrides),
            "/bin/override_mod");
  EXPECT_EQ(ResolveBinary("//example/beta:node", overrides),
            "bazel-bin/example/beta/node");
  EXPECT_EQ(ResolveBinary("@wrist//:node", overrides),
            "bazel-bin/external/wrist+/node");
  EXPECT_EQ(ResolveBinary("@wrist//pkg:node", overrides),
            "bazel-bin/external/wrist+/pkg/node");
  EXPECT_EQ(ResolveBinary("@@wrist+//:node", overrides),
            "bazel-bin/external/wrist+/node");
  EXPECT_EQ(ResolveBinary("@@wrist+//pkg:node", overrides),
            "bazel-bin/external/wrist+/pkg/node");
  overrides["@@wrist+//:node"] = "/opt/talos/bundles/current/bin/wrist";
  EXPECT_EQ(ResolveBinary("@wrist//:node", overrides),
            "/opt/talos/bundles/current/bin/wrist");
  EXPECT_EQ(ResolveBinary("@@wrist+//:node", overrides),
            "/opt/talos/bundles/current/bin/wrist");
}

TEST(LauncherBundleTest, RepoMappingResolvesCustomApparentAndCanonicalNames) {
  const RepoMapping mapping = ParseRepoMapping(
      ",my_talos,talos+\n"
      ",legacy_talos,talos~\n"
      ",robot,_main\n"
      "talos+,rules_cc,rules_cc+\n"
      "malformed_line\n");
  ASSERT_EQ(mapping.size(), 3U);
  EXPECT_EQ(mapping.at("my_talos"), "talos+");
  EXPECT_EQ(mapping.at("legacy_talos"), "talos~");
  EXPECT_EQ(mapping.at("robot"), "_main");

  const std::map<std::string, std::string> empty;
  EXPECT_EQ(ResolveBinary("@my_talos//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos+/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@legacy_talos//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos~/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@@talos~//talOS/teleop:node", empty, mapping),
            "bazel-bin/external/talos~/talOS/teleop/node");
  EXPECT_EQ(ResolveBinary("@@plain_canon//pkg:node", empty, mapping),
            "bazel-bin/external/plain_canon/pkg/node");
  EXPECT_EQ(ResolveBinary("@robot//gate:node", empty, mapping),
            "bazel-bin/gate/node");
  EXPECT_EQ(ResolveBinary("@@//gate:node", empty, mapping),
            "bazel-bin/gate/node");
  EXPECT_EQ(ResolveBinary("@@_main//gate:node", empty, mapping),
            "bazel-bin/gate/node");

  EXPECT_EQ(NormalizeTargetKey("@my_talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos+//talOS/teleop:node", mapping));
  EXPECT_EQ(NormalizeTargetKey("@legacy_talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos~//talOS/teleop:node", mapping));
  EXPECT_NE(NormalizeTargetKey("@talos//talOS/teleop:node", mapping),
            NormalizeTargetKey("@@talos+//talOS/teleop:node", mapping));
  EXPECT_EQ(NormalizeTargetKey("@robot//gate:node", mapping), "//gate:node");
  EXPECT_EQ(NormalizeTargetKey("@@//gate:node", mapping), "//gate:node");
  EXPECT_EQ(NormalizeTargetKey("@@_main//gate:node", mapping), "//gate:node");

  std::map<std::string, std::string> overrides{
      {"@@talos+//talOS/teleop:node", "/bundle/bin/teleop"},
      {"@@talos~//talOS/telemetry:node", "/bundle/bin/telemetry"}};
  EXPECT_EQ(ResolveBinary("@my_talos//talOS/teleop:node", overrides, mapping),
            "/bundle/bin/teleop");
  EXPECT_EQ(
      ResolveBinary("@legacy_talos//talOS/telemetry:node", overrides, mapping),
      "/bundle/bin/telemetry");

  ScopedTempDir dir;
  dir.write("launcher.runfiles/_repo_mapping", ",custom_talos,talos+\n");
  const RepoMapping loaded = LoadRepoMapping(dir.file("launcher").string());
  ASSERT_EQ(loaded.size(), 1U);
  EXPECT_EQ(loaded.at("custom_talos"), "talos+");
}

TEST(LauncherBundleTest, LoadBundleParsesManifestAndOverrides) {
  ScopedTempDir dir;
  const std::string bundle_dir = dir.path().string();
  const std::string cfg_body =
      "[robot]\nname = \"bundle_bot\"\nperiod_us = 5000\n";
  const std::string cfg_path =
      dir.write("config/robot.toml", cfg_body).string();
  Sha256 cfg_hash;
  std::string staged_header = "robot.toml";
  staged_header.push_back('\0');
  staged_header += std::to_string(cfg_body.size());
  staged_header.push_back('\0');
  cfg_hash.Update(staged_header);
  cfg_hash.Update(cfg_body);
  const std::string expected_cfg_sha = cfg_hash.HexDigest();

  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n"
            "config_sha256 = \"" +
                expected_cfg_sha +
                "\"\n\n[[nodes]]\nname = \"alpha\"\n"
                "targets = [\"//example/alpha:node\", "
                "\"//example/alpha:alias\"]\n"
                "binary = \"bin/alpha\"\nlanguage = \"cpp\"\n");
  WriteStub(dir, "bin/alpha", "#!/bin/sh\nexit 0\n");

  LauncherOptions options;
  options.bundle_dir = bundle_dir;
  std::string error;
  EXPECT_TRUE(LoadBundle(options, error)) << error;
  EXPECT_EQ(options.config_path, cfg_path);
  EXPECT_EQ(options.binary_overrides["//example/alpha:node"],
            bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.binary_overrides["alpha"], bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.binary_overrides["//example/alpha:alias"],
            bundle_dir + "/bin/alpha");
  EXPECT_EQ(options.bundle_config_sha256, expected_cfg_sha);

  dir.write("bundle_manifest.toml", "nodes = [\n");
  LauncherOptions broken;
  broken.bundle_dir = bundle_dir;
  EXPECT_FALSE(LoadBundle(broken, error));
}

// REQ-OPS-25
TEST(LauncherBundleTest, LoadBundleAndManifestCarryTalosRevisionWhenPresent) {
  ScopedTempDir dir;
  dir.write("config/robot.toml", "[robot]\n");
  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n"
            "git_revision = \"1111aaaa\"\ngit_dirty = false\n"
            "talos_git_revision = \"2222bbbb\"\ntalos_git_dirty = true\n");

  LauncherOptions options;
  options.bundle_dir = dir.path().string();
  std::string error;
  ASSERT_TRUE(LoadBundle(options, error)) << error;
  EXPECT_EQ(options.bundle_git_revision, "1111aaaa");
  EXPECT_FALSE(options.bundle_git_dirty);
  EXPECT_EQ(options.bundle_talos_git_revision, "2222bbbb");
  EXPECT_TRUE(options.bundle_talos_git_dirty);

  SessionManifest dual;
  dual.git_revision = options.bundle_git_revision;
  dual.git_dirty = options.bundle_git_dirty;
  dual.talos_git_revision = options.bundle_talos_git_revision;
  dual.talos_git_dirty = options.bundle_talos_git_dirty;
  const std::string dual_json = dual.ToJson();
  EXPECT_NE(dual_json.find("\"talos_git_revision\": \"2222bbbb\""),
            std::string::npos);
  EXPECT_NE(dual_json.find("\"talos_git_dirty\": true"), std::string::npos);

  SessionManifest single;
  single.git_revision = "1111aaaa";
  const std::string single_json = single.ToJson();
  EXPECT_EQ(single_json.find("talos_git_revision"), std::string::npos);
  EXPECT_EQ(single_json.find("talos_git_dirty"), std::string::npos);
}

// REQ-OPS-30
TEST(LauncherBundleTest, BundledStudioResolvesThroughTheStudioKeys) {
  ScopedTempDir dir;
  const std::string bundle_dir = dir.path().string();
  dir.write("config/robot.toml", "[robot]\n");
  std::filesystem::create_directories(dir.file("studio/webroot"));
  const std::string bridge =
      WriteStub(dir, "studio/studio_bridge", "#!/bin/sh\nexit 0\n");
  const auto write_manifest = [&](bool studio) {
    std::string text =
        "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n";
    if (studio) {
      text +=
          "\n[studio]\nbridge = \"studio/studio_bridge\"\n"
          "targets = [\"//viewer:bridge\"]\nwebroot = \"studio/webroot\"\n";
    }
    dir.write("bundle_manifest.toml", text);
  };

  write_manifest(true);
  LauncherOptions options;
  options.bundle_dir = bundle_dir;
  options.start_studio_bridge = true;
  std::string error;
  ASSERT_TRUE(LoadBundle(options, error)) << error;

  config::RobotConfig robot;
  robot.studio.bridge = "//viewer:bridge";
  EXPECT_EQ(MakeNodeSpec(kStudioBridgeName, robot.studio.bridge, options, true)
                .binary_path,
            bridge);
  EXPECT_EQ(MakeNodeSpec(kStudioBridgeName, "//studio/bridge:studio_bridge",
                         options, true)
                .binary_path,
            bridge);
  EXPECT_EQ(std::filesystem::path{EffectiveStudioWebroot(robot, options)},
            std::filesystem::absolute(bundle_dir + "/studio/webroot")
                .lexically_normal());
  robot.studio.webroot = "/srv/studio";
  EXPECT_EQ(EffectiveStudioWebroot(robot, options), "/srv/studio");

  write_manifest(false);
  LauncherOptions bare;
  bare.bundle_dir = bundle_dir;
  bare.start_studio_bridge = true;
  ASSERT_TRUE(LoadBundle(bare, error)) << error;
  const auto nodes =
      DiscoverNodes(config::ParseRobotConfigString(FixtureTomlText()), bare);
  EXPECT_EQ(std::count_if(
                nodes.begin(), nodes.end(),
                [](const NodeSpec& n) { return n.name == kStudioBridgeName; }),
            0);
}

TEST(LauncherBundleTest, FileSha256MatchesTheStandardDigest) {
  ScopedTempDir dir;
  const auto digest = [&](std::string_view bytes) {
    return FileSha256(dir.write("input", bytes).string());
  };
  EXPECT_EQ(digest(""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(digest("abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(digest("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  EXPECT_EQ(digest(std::string(1000000, 'a')),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  EXPECT_EQ(FileSha256(dir.file("missing").string()), "");
}

// REQ-OPS-30
TEST(LauncherBundleTest, LauncherRunsFromBundleDirectoryWithDescribeOnly) {
  ScopedTempDir dir;
  dir.write("config/robot.toml",
            "[robot]\nname = \"bundle_robot\"\nperiod_us = 5000\n"
            "[subsystems.alpha]\nnode = \"//bundle/alpha:node\"\n"
            "period_us = 5000\n"
            "[subsystems.alpha.motors.m1]\ntype = \"TalonFX\"\n"
            "bus = \"can_s2\"\ncan_id = 1\n");
  std::filesystem::create_directories(dir.file("bin"));
  WriteStub(
      dir, "bin/alpha",
      DescribingStub("alpha", "//bundle/alpha:node", {Sender("/alpha/state")}));
  WriteStub(dir, "bin/hardware_node",
            DescribingStub("hardware_node", "//talOS/bridge:hardware_node",
                           {Watcher("/alpha/state")}));
  dir.write("bundle_manifest.toml",
            "bundle_version = 1\nconfig_path = \"config/robot.toml\"\n\n"
            "[[nodes]]\nname = \"hardware_node\"\n"
            "targets = [\"//talOS/bridge:hardware_node\"]\n"
            "binary = \"bin/hardware_node\"\nlanguage = \"cpp\"\n\n"
            "[[nodes]]\nname = \"alpha\"\n"
            "targets = [\"//bundle/alpha:node\"]\n"
            "binary = \"bin/alpha\"\nlanguage = \"cpp\"\n\n"
            "[studio]\nbridge = \"studio/studio_bridge\"\n"
            "targets = [\"//studio/bridge:studio_bridge\"]\n"
            "webroot = \"studio/webroot\"\n");
  std::filesystem::create_directories(dir.file("studio/webroot"));
  WriteStub(dir, "studio/studio_bridge",
            "#!/bin/sh\necho 'cannot load libstudio' >&2\nexit 127\n");

  LauncherOptions options;
  options.bundle_dir = dir.path().string();
  options.describe_only = true;
  options.start_studio_bridge = true;
  options.output_dir = dir.file("logs").string();
  options.session_id = 1;

  EXPECT_EQ(Launcher{options}.Run(), 0);
  const std::string graph = ReadTextFile(dir.file("logs/1/graph.json"));
  EXPECT_EQ(GraphErrors(graph), std::vector<std::string>{}) << graph;
  EXPECT_EQ(GraphFindings(graph, "warning", "studio_bridge").size(), 1u)
      << graph;
}

// REQ-SAFE-20
TEST(LauncherRemoteTest, SimulationRefusesPhysicalEffectiveRemote) {
  struct Row {
    const char* name;
    const char* remote_flag;
    const char* controller_address;
  };
  for (const Row row : {Row{"--remote", "10.12.34.2", nullptr},
                        Row{"controller_address", "", "10.56.87.2"}}) {
    SCOPED_TRACE(row.name);
    ExpectPreProbeRefusal([&](SessionEnv& env) {
      if (row.controller_address != nullptr) {
        env.SetConfig(std::string{"controller_address = \""} +
                      row.controller_address + "\"\n");
      }
      env.options.simulation = true;
      env.options.remote = row.remote_flag;
    });
  }
}

// REQ-OPS-25
TEST(LauncherRemoteTest, BridgeProbeGetsTheEffectiveRemote) {
  SessionEnv env{1};
  env.SetConfig("controller_address = \"10.56.87.2\"\n");
  const std::string stub =
      DescribingStub("hardware_node", "//talOS/bridge:hardware_node");
  constexpr std::string_view kShebang = "#!/bin/sh\n";
  env.options.binary_overrides["//talOS/bridge:hardware_node"] = WriteStub(
      env.dir, "probe_remote_hw.sh",
      std::string{kShebang} +
          "remote=\"\"\nprev=\"\"\n"
          "for arg in \"$@\"; do\n"
          "  if [ \"$prev\" = \"--remote\" ]; then remote=\"$arg\"; fi\n"
          "  prev=\"$arg\"\n"
          "done\n"
          "if [ \"$remote\" != \"127.0.0.1\" ]; then\n"
          "  echo \"--sim requires --remote 127.0.0.1, got '$remote'\" >&2\n"
          "  exit 1\n"
          "fi\n" +
          stub.substr(kShebang.size()));
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  const std::string graph = env.graph_json();
  EXPECT_EQ(graph.find("\"described\": false"), std::string::npos) << graph;
}

// REQ-OPS-25, REQ-RT-22
TEST(LauncherRemoteTest, LocalAddressResolvesAndForwardsToBridge) {
  {
    const auto unset = config::ParseRobotConfigString(FixtureTomlText());
    LauncherOptions options;
    EXPECT_EQ(EffectiveLocalAddress(unset, options), "");
    const auto unset_args = ControllerArgs(unset, options);
    EXPECT_EQ(
        std::find(unset_args.begin(), unset_args.end(), "--local-address"),
        unset_args.end());

    const auto configured = config::ParseRobotConfigString(
        FixtureTomlText("local_address = \"10.56.87.5\"\n"));
    const auto expect_flag = [](const std::vector<std::string>& args,
                                std::string_view expected) {
      const auto it = std::find(args.begin(), args.end(), "--local-address");
      ASSERT_NE(it, args.end());
      ASSERT_NE(std::next(it), args.end());
      EXPECT_EQ(*std::next(it), expected);
    };
    EXPECT_EQ(EffectiveLocalAddress(configured, options), "10.56.87.5");
    expect_flag(ControllerArgs(configured, options), "10.56.87.5");

    options.local_address = "10.0.0.37";
    EXPECT_EQ(EffectiveLocalAddress(configured, options), "10.0.0.37");
    expect_flag(ControllerArgs(configured, options), "10.0.0.37");
  }

  for (const char* bad : {"not-an-ip", "10.0.0.999", "010.0.0.1"}) {
    SCOPED_TRACE(bad);
    ExpectPreProbeRefusal(
        [&](SessionEnv& env) { env.options.local_address = bad; });
  }

  struct SimLocalRow {
    const char* name;
    const char* cli_local;
    const char* config_local;
  };
  for (const SimLocalRow row :
       {SimLocalRow{"--local-address", "10.56.87.5", nullptr},
        SimLocalRow{"config local_address", "", "10.56.87.5"}}) {
    SCOPED_TRACE(row.name);
    ExpectPreProbeRefusal([&](SessionEnv& env) {
      if (row.config_local != nullptr) {
        env.SetConfig(std::string{"local_address = \""} + row.config_local +
                      "\"\n");
      }
      env.options.simulation = true;
      env.options.local_address = row.cli_local;
    });
  }

  const auto run_bridge_case = [](bool bound) {
    SessionEnv env{1};
    const std::string args_file = env.dir.file("bridge_args").string();
    const std::string base =
        DescribingStub("hardware_node", "//talOS/bridge:hardware_node");
    constexpr std::string_view kShebang = "#!/bin/sh\n";
    env.options.binary_overrides["//talOS/bridge:hardware_node"] =
        WriteStub(env.dir, "hw_rec.sh",
                  std::string{kShebang} + "printf '%s\\n' \"$*\" >> '" +
                      args_file + "'\n" + base.substr(kShebang.size()));
    env.options.max_restarts = 0;
    if (bound) {
      env.SetConfig(
          "controller_address = \"10.56.87.2\"\n"
          "local_address = \"10.56.87.5\"\n");
      env.options.simulation = true;
      env.options.remote = "127.0.0.1";
      env.options.local_address = "127.0.0.1";
    }
    ASSERT_EQ(Launcher{env.options}.Run(), 0);
    const std::string recorded = ReadIfExists(args_file);
    std::vector<std::string> probe_lines;
    std::vector<std::string> runtime_lines;
    std::istringstream lines{recorded};
    for (std::string line; std::getline(lines, line);) {
      if (line.empty()) continue;
      (line.find("--describe") != std::string::npos ? probe_lines
                                                    : runtime_lines)
          .push_back(std::move(line));
    }
    ASSERT_EQ(probe_lines.size(), 1u) << recorded;
    ASSERT_EQ(runtime_lines.size(), 1u) << recorded;
    for (const std::string& invocation : {probe_lines[0], runtime_lines[0]}) {
      EXPECT_NE(invocation.find("--remote 127.0.0.1"), std::string::npos)
          << invocation;
      if (bound) {
        EXPECT_NE(invocation.find("--local-address 127.0.0.1"),
                  std::string::npos)
            << invocation;
        EXPECT_EQ(invocation.find("10.56.87.2"), std::string::npos)
            << invocation;
        EXPECT_EQ(invocation.find("10.56.87.5"), std::string::npos)
            << invocation;
      } else {
        EXPECT_EQ(invocation.find("--local-address"), std::string::npos)
            << invocation;
      }
    }
    const std::string talos_log = ReadTextFile(env.out_dir + "/talos.log");
    const std::string_view expected_log =
        bound ? "[launcher] Controller 127.0.0.1:5802 (local 127.0.0.1:5803)"
              : "[launcher] Controller 127.0.0.1:5802 (local port 5803)";
    EXPECT_NE(talos_log.find(expected_log), std::string::npos) << talos_log;
  };
  run_bridge_case(/*bound=*/true);
  run_bridge_case(/*bound=*/false);
}

// REQ-OPS-25
TEST(LauncherRemoteTest, DescribeOnlyWarnsWhenLocalAddressUnsetOnNonLoopback) {
  struct Row {
    const char* name;
    const char* controller_address;
    const char* config_local_address;
    const char* cli_remote;
    const char* cli_local_address;
    bool simulation;
    bool expect_warning;
  };
  for (const Row row : {
           Row{"non_loopback_config_unset", "10.56.87.2", nullptr, "", "",
               false, true},
           Row{"non_loopback_cli_unset", "127.0.0.1", nullptr, "10.56.87.2", "",
               false, true},
           Row{"non_loopback_config_local_set", "10.56.87.2", "10.56.87.5", "",
               "", false, false},
           Row{"non_loopback_cli_local_set", "127.0.0.1", nullptr, "10.56.87.2",
               "10.56.87.5", false, false},
           Row{"loopback_unset", "127.0.0.1", nullptr, "", "", false, false},
           Row{"sim_override_unset", "10.56.87.2", nullptr, "127.0.0.1", "",
               true, false},
       }) {
    SCOPED_TRACE(row.name);
    SessionEnv env{1};
    std::string extra = std::string{"controller_address = \""} +
                        row.controller_address + "\"\n";
    if (row.config_local_address != nullptr) {
      extra +=
          std::string{"local_address = \""} + row.config_local_address + "\"\n";
    }
    env.SetConfig(extra);
    env.options.remote = row.cli_remote;
    env.options.local_address = row.cli_local_address;
    env.options.simulation = row.simulation;
    env.options.describe_only = true;
    EXPECT_EQ(Launcher{env.options}.Run(), 0);
    const std::string graph = env.graph_json();
    const bool has_warning =
        graph.find(
            "\"severity\": \"warning\", \"subject\": \"hardware_node\", "
            "\"message\": \"[robot] local_address is unset") !=
        std::string::npos;
    EXPECT_EQ(has_warning, row.expect_warning) << graph;
  }
}

}  // namespace
}  // namespace talos::launcher
