// Adversarial and boundary tests of the launcher that run in process:
// bundle loading, the watchdog interval, a probe's timeout bound and JSON
// UTF-8 escaping. Cases that spawn processes are in
// launcher_adversarial_process_test.cc (the integration lane).

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/launcher/describe_graph.h"
#include "talOS/launcher/file_digest.h"
#include "talOS/launcher/launcher_adversarial_test_support.h"
#include "talOS/launcher/roster.h"
#include "talOS/launcher/service_notifier.h"
#include "talOS/launcher/session.h"

namespace talos::launcher {
namespace {

namespace fs = std::filesystem;
using testing::FreshDir;

// REQ-OPS-25, REQ-OPS-34: LoadBundle must return false cleanly on hostile
// filesystem paths (symlink loops, overlong names, regular files) instead of
// throwing uncaught filesystem_error, and refuse manifest entries that escape
// the bundle root via absolute paths or `..` traversal.
TEST(LauncherAdversarial, LoadBundleHandlesFilesystemErrorsAndPathTraversal) {
  const fs::path dir = FreshDir("bundle");

  // Symlink loop (ELOOP) must fail cleanly without throwing.
  const fs::path loop_a = dir / "loop_a";
  const fs::path loop_b = dir / "loop_b";
  fs::create_symlink(loop_b, loop_a);
  fs::create_symlink(loop_a, loop_b);
  {
    LauncherOptions options;
    options.bundle_dir = loop_a.string();
    std::string error;
    EXPECT_NO_THROW({ EXPECT_FALSE(LoadBundle(options, error)); });
    EXPECT_FALSE(error.empty());
  }

  // Overlong component (ENAMETOOLONG) must fail cleanly without throwing.
  {
    LauncherOptions options;
    options.bundle_dir = (dir / std::string(4096, 'a')).string();
    std::string error;
    EXPECT_NO_THROW({ EXPECT_FALSE(LoadBundle(options, error)); });
    EXPECT_FALSE(error.empty());
  }

  // A regular file as bundle_dir is not a directory.
  const fs::path regular = dir / "not_a_dir";
  std::ofstream{regular} << "hello\n";
  {
    LauncherOptions options;
    options.bundle_dir = regular.string();
    std::string error;
    EXPECT_FALSE(LoadBundle(options, error));
    EXPECT_FALSE(error.empty());
  }

  // Hostile bundle_manifest.toml entries attempting path traversal or absolute
  // escapes out of the bundle root must be refused.
  const fs::path bundle = dir / "hostile_bundle";
  fs::create_directories(bundle);
  // Each names a config, so only the entry under test is hostile.
  const std::string named_config = "config_path = \"config/robot.toml\"\n";
  const std::vector<std::string> hostile_manifests{
      "config_path = \"/etc/passwd\"\n",
      "config_path = \"../../outside.toml\"\n",
      named_config + "[[nodes]]\nname = \"alpha\"\nbinary = \"/bin/sh\"\n",
      named_config + "[[nodes]]\nname = \"alpha\"\nbinary = \"../escape\"\n",
      named_config +
          "[studio]\nbridge = \"/bin/sh\"\nwebroot = \"studio/webroot\"\n",
      named_config +
          "[studio]\nbridge = \"studio/bridge\"\nwebroot = \"/etc\"\n",
      named_config +
          "[studio]\nbridge = \"studio/bridge\"\nwebroot = \"../../etc\"\n",
  };
  for (std::size_t i = 0; i < hostile_manifests.size(); ++i) {
    SCOPED_TRACE("manifest " + std::to_string(i));
    std::ofstream{bundle / "bundle_manifest.toml"} << hostile_manifests[i];
    LauncherOptions options;
    options.bundle_dir = bundle.string();
    std::string error;
    EXPECT_FALSE(LoadBundle(options, error)) << hostile_manifests[i];
    EXPECT_FALSE(error.empty());
  }

  std::error_code ec;
  fs::remove_all(dir, ec);
}

// REQ-OPS-25: a bundle is a directory with a bundle_manifest.toml (every
// talos_bundle writes one). --bundle names a missing directory, a file, a
// directory without a manifest, a manifest naming no config, or a manifest
// that is a directory or a dangling link each with its own refusal, and an
// access error on the manifest is refused with its reason.
TEST(LauncherAdversarial, ABundleWithoutAReadableManifestIsRefusedForWhy) {
  const fs::path dir = FreshDir("bundle_manifest_kinds");
  const auto refusal = [](const fs::path& bundle) {
    LauncherOptions options;
    options.bundle_dir = bundle.string();
    std::string error;
    EXPECT_FALSE(LoadBundle(options, error)) << bundle;
    EXPECT_TRUE(options.config_path.empty()) << bundle;
    return error;
  };

  EXPECT_EQ(refusal(dir / "absent"),
            "bundle directory does not exist: " + (dir / "absent").string());
  std::ofstream{dir / "file"} << "hello\n";
  EXPECT_EQ(refusal(dir / "file"),
            "bundle path is not a directory: " + (dir / "file").string());

  // A directory holding a config but no manifest is not a bundle.
  const fs::path bare = dir / "bare";
  fs::create_directories(bare / "config");
  std::ofstream{bare / "config" / "robot.toml"} << "[robot]\n";
  EXPECT_EQ(refusal(bare),
            "not a talOS bundle: no bundle_manifest.toml in " + bare.string());

  // Every talos_bundle names its config: a manifest that does not was not
  // written by one, whatever the directory holds.
  const fs::path unnamed = dir / "unnamed";
  fs::create_directories(unnamed / "config");
  std::ofstream{unnamed / "config" / "robot.toml"} << "[robot]\n";
  std::ofstream{unnamed / "bundle_manifest.toml"} << "bundle_version = 1\n";
  EXPECT_EQ(refusal(unnamed), (unnamed / "bundle_manifest.toml").string() +
                                  " names no config_path: not written by "
                                  "talos_bundle");
  std::ofstream{unnamed / "bundle_manifest.toml"} << "config_path = 1\n";
  EXPECT_EQ(refusal(unnamed), (unnamed / "bundle_manifest.toml").string() +
                                  " names no config_path: not written by "
                                  "talos_bundle");

  const fs::path as_dir = dir / "manifest_dir";
  fs::create_directories(as_dir / "bundle_manifest.toml");
  EXPECT_EQ(refusal(as_dir), (as_dir / "bundle_manifest.toml").string() +
                                 " is not a regular file");

  const fs::path dangling = dir / "dangling";
  fs::create_directories(dangling);
  fs::create_symlink(dangling / "gone.toml", dangling / "bundle_manifest.toml");
  EXPECT_EQ(refusal(dangling), (dangling / "bundle_manifest.toml").string() +
                                   " is a symlink to a file that does not "
                                   "exist");

  // Permission checks do not bind root.
  if (geteuid() != 0) {
    const fs::path sealed = dir / "sealed";
    fs::create_directories(sealed);
    std::ofstream{sealed / "bundle_manifest.toml"} << "bundle_version = 1\n";
    fs::permissions(sealed, fs::perms::owner_read);
    EXPECT_EQ(refusal(sealed), "cannot access " +
                                   (sealed / "bundle_manifest.toml").string() +
                                   ": Permission denied");
    fs::permissions(sealed, fs::perms::owner_all);

    const fs::path unreadable = dir / "unreadable";
    fs::create_directories(unreadable);
    std::ofstream{unreadable / "bundle_manifest.toml"}
        << "bundle_version = 1\n";
    fs::permissions(unreadable / "bundle_manifest.toml", fs::perms::none);
    EXPECT_TRUE(
        refusal(unreadable)
            .starts_with("cannot read " +
                         (unreadable / "bundle_manifest.toml").string()));
  }

  std::error_code ec;
  fs::remove_all(dir, ec);
}

// Without --bundle, a bundle_manifest.toml in the working directory makes the
// launch a bundle launch. Only a working directory with no such name in it is
// no bundle; a manifest that is there but cannot be used (a dangling link) is
// refused with the --bundle refusal naming it, rather than launching
// something else. A working directory the launcher may not search cannot
// tell: --config then names the launch, and without it the error is the
// refusal (not "--config PATH or --bundle PATH is required").
// REQ-OPS-25
TEST(LauncherAdversarial, AnUnusableManifestInTheWorkingDirectoryIsRefused) {
  const fs::path dir = FreshDir("cwd_manifest");
  const fs::path previous = fs::current_path();
  const auto load = [](std::string config, std::string& error) {
    LauncherOptions options;
    options.config_path = std::move(config);
    error.clear();
    const bool ok = LoadBundle(options, error);
    return std::make_pair(ok, options.bundle_dir);
  };
  std::string error;

  const fs::path plain = dir / "plain";
  fs::create_directories(plain);
  fs::current_path(plain);
  EXPECT_EQ(load("robot.toml", error), std::make_pair(true, std::string{}));
  EXPECT_EQ(error, "");

  const fs::path dangling = dir / "dangling";
  fs::create_directories(dangling);
  fs::create_symlink(dangling / "gone.toml", dangling / "bundle_manifest.toml");
  fs::current_path(dangling);
  EXPECT_FALSE(load("robot.toml", error).first);
  EXPECT_EQ(
      error,
      "./bundle_manifest.toml is a symlink to a file that does not exist");

  // Permission checks do not bind root.
  if (geteuid() != 0) {
    const fs::path sealed = dir / "sealed";
    fs::create_directories(sealed);
    std::ofstream{sealed / "bundle_manifest.toml"} << "bundle_version = 1\n";
    fs::current_path(sealed);
    fs::permissions(sealed, fs::perms::owner_read);
    EXPECT_FALSE(load("", error).first);
    EXPECT_EQ(error,
              "cannot access ./bundle_manifest.toml: Permission denied; pass "
              "--bundle or --config");
    EXPECT_EQ(load("/robot/robot.toml", error),
              std::make_pair(true, std::string{}));
    EXPECT_EQ(error, "");
    fs::permissions(sealed, fs::perms::owner_all);
  }

  fs::current_path(previous);
  std::error_code ec;
  fs::remove_all(dir, ec);
}

// REQ-OPS-07: huge WATCHDOG_USEC (up to INT64_MAX) must not overflow
// steady_clock::time_point (nanoseconds) when scheduling the next watchdog
// deadline via ServiceNotifier::NextDeadline().
TEST(LauncherAdversarial, HugeWatchdogUsecDoesNotOverflowNanoseconds) {
  const char* prev_sock = std::getenv("NOTIFY_SOCKET");
  const char* prev_wd = std::getenv("WATCHDOG_USEC");
  const std::string saved_sock = prev_sock ? prev_sock : "";
  const std::string saved_wd = prev_wd ? prev_wd : "";

  ASSERT_EQ(::setenv("NOTIFY_SOCKET", "/tmp/talos_test_wd_unused.sock", 1), 0);
  ASSERT_EQ(::setenv("WATCHDOG_USEC", "9223372036854775807", 1), 0);
  {
    const ServiceNotifier notifier;
    const auto interval = notifier.watchdog_interval();
    ASSERT_TRUE(interval.has_value());
    EXPECT_EQ(*interval, std::chrono::microseconds{
                             std::numeric_limits<int64_t>::max() / 2});
    const std::chrono::steady_clock::time_point now{
        std::chrono::seconds{1'000'000}};
    const auto wake = ServiceNotifier::NextDeadline(now, *interval);
    EXPECT_EQ(wake, std::chrono::steady_clock::time_point::max());
    EXPECT_GT(wake, now);
    // Normal intervals still add accurately.
    EXPECT_EQ(
        ServiceNotifier::NextDeadline(now, std::chrono::microseconds{500000}),
        now + std::chrono::microseconds{500000});
  }

  if (prev_sock) {
    ::setenv("NOTIFY_SOCKET", saved_sock.c_str(), 1);
  } else {
    ::unsetenv("NOTIFY_SOCKET");
  }
  if (prev_wd) {
    ::setenv("WATCHDOG_USEC", saved_wd.c_str(), 1);
  } else {
    ::unsetenv("WATCHDOG_USEC");
  }
}

// REQ-OPS-01: a non-positive describe timeout is refused before anything
// is spawned, rather than read as poll()'s "wait forever".
TEST(LauncherAdversarial, ProbeDescribeRefusesANonPositiveTimeout) {
  for (const auto timeout :
       {std::chrono::milliseconds{0}, std::chrono::milliseconds{-1}}) {
    SCOPED_TRACE(timeout.count());
    introspect::Description out;
    std::string error;
    EXPECT_FALSE(
        ProbeDescribe({"/bin/sh", "-c", "exit 0"}, timeout, out, error, 0, -1));
    EXPECT_NE(error.find("must be positive"), std::string::npos) << error;
  }
}

// REQ-OPS-08: Quoted() in session.cc must escape invalid UTF-8 bytes so
// manifest.json / graph.json / last_refusal.json always stay valid UTF-8 JSON.
TEST(LauncherAdversarial, QuotedEscapesInvalidUtf8Bytes) {
  const std::string encoded = Quoted(std::string_view{"ok\xff\xfe", 4});
  EXPECT_EQ(encoded, "\"ok\\u00ff\\u00fe\"");
  // Valid multibyte UTF-8 passes through unchanged.
  EXPECT_EQ(Quoted("a\xc3\xa9"), "\"a\xc3\xa9\"");
}

// REQ-OPS-25: LoadBundle fails closed when config_sha256,
// nodes[].binary_sha256, or [studio].bridge_sha256 disagrees with the staged
// bundle files, uses canonical hash_staged_config_bytes over sorted config/
// files, and never mutates LauncherOptions on refusal.
TEST(LauncherAdversarial, LoadBundleVerifiesConfigNodeAndBridgeSha256) {
  const fs::path dir = FreshDir("bundle_sha256");
  const fs::path bundle = dir / "bundle";
  fs::create_directories(bundle / "config" / "subsystems");
  fs::create_directories(bundle / "bin");
  fs::create_directories(bundle / "studio" / "webroot");

  const std::string robot_toml = "[robot]\nname = \"sha_bot\"\n";
  const std::string arm_toml = "[subsystem]\nname = \"arm\"\n";
  const std::string alpha_bin = "#!/bin/sh\nexit 0\n";
  const std::string bridge_bin = "#!/bin/sh\nexit 0\n";
  std::ofstream{bundle / "config" / "robot.toml"} << robot_toml;
  std::ofstream{bundle / "config" / "subsystems" / "arm.toml"} << arm_toml;
  std::ofstream{bundle / "bin" / "alpha"} << alpha_bin;
  std::ofstream{bundle / "studio" / "bridge"} << bridge_bin;

  const auto hash_entry = [](Sha256& h, std::string_view rel,
                             std::string_view bytes) {
    std::string hdr(rel);
    hdr.push_back('\0');
    hdr += std::to_string(bytes.size());
    hdr.push_back('\0');
    h.Update(hdr);
    h.Update(bytes);
  };
  Sha256 cfg_hash;
  // Sorted POSIX paths: "robot.toml" < "subsystems/arm.toml".
  hash_entry(cfg_hash, "robot.toml", robot_toml);
  hash_entry(cfg_hash, "subsystems/arm.toml", arm_toml);
  const std::string valid_cfg_sha = cfg_hash.HexDigest();
  const std::string valid_alpha_sha =
      FileSha256((bundle / "bin" / "alpha").string());
  const std::string valid_bridge_sha =
      FileSha256((bundle / "studio" / "bridge").string());
  ASSERT_EQ(valid_cfg_sha.size(), 64u);
  ASSERT_EQ(valid_alpha_sha.size(), 64u);
  ASSERT_EQ(valid_bridge_sha.size(), 64u);

  const auto write_manifest = [&](std::string_view cfg_sha,
                                  std::string_view alpha_sha,
                                  std::string_view bridge_sha) {
    std::ofstream out(bundle / "bundle_manifest.toml", std::ios::trunc);
    out << "bundle_version = 1\n"
        << "config_path = \"config/robot.toml\"\n"
        << "config_sha256 = \"" << cfg_sha << "\"\n\n"
        << "[[nodes]]\n"
        << "name = \"alpha\"\n"
        << "binary = \"bin/alpha\"\n"
        << "binary_sha256 = \"" << alpha_sha << "\"\n\n"
        << "[studio]\n"
        << "bridge = \"studio/bridge\"\n"
        << "bridge_sha256 = \"" << bridge_sha << "\"\n"
        << "webroot = \"studio/webroot\"\n";
  };

  // Matching multi-file config, node binary, and studio bridge hashes succeed.
  write_manifest(valid_cfg_sha, valid_alpha_sha, valid_bridge_sha);
  {
    LauncherOptions options;
    options.bundle_dir = bundle.string();
    std::string error;
    EXPECT_TRUE(LoadBundle(options, error)) << error;
    EXPECT_EQ(options.bundle_config_sha256, valid_cfg_sha);
    EXPECT_TRUE(options.bundle_has_studio);
  }

  const auto expect_refused = [&](std::string_view needle) {
    LauncherOptions options;
    options.bundle_dir = bundle.string();
    std::string error;
    EXPECT_FALSE(LoadBundle(options, error));
    EXPECT_NE(error.find(needle), std::string::npos) << error;
    EXPECT_TRUE(options.config_path.empty());
    EXPECT_TRUE(options.binary_overrides.empty());
    EXPECT_FALSE(options.bundle_has_studio);
  };

  // Invalid config_sha256 hex format (or single-file hash) fails closed.
  write_manifest("abc123", valid_alpha_sha, valid_bridge_sha);
  expect_refused("config_sha256");
  write_manifest(FileSha256((bundle / "config" / "robot.toml").string()),
                 valid_alpha_sha, valid_bridge_sha);
  expect_refused("config_sha256 mismatch");

  // Tampered node binary or mismatched binary_sha256 fails closed.
  write_manifest(valid_cfg_sha, std::string(64, '0'), valid_bridge_sha);
  expect_refused("binary_sha256 mismatch");

  // Tampered studio bridge binary or mismatched bridge_sha256 fails closed.
  write_manifest(valid_cfg_sha, valid_alpha_sha, std::string(64, 'f'));
  expect_refused("bridge_sha256 mismatch");

  // Tampering a config file under bundle_dir/config/ invalidates config_sha256.
  write_manifest(valid_cfg_sha, valid_alpha_sha, valid_bridge_sha);
  std::ofstream{bundle / "config" / "subsystems" / "arm.toml"}
      << "[subsystem]\nname = \"arm_tampered\"\n";
  expect_refused("config_sha256 mismatch");

  std::error_code ec;
  fs::remove_all(dir, ec);
}

}  // namespace
}  // namespace talos::launcher
