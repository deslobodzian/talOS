// Adversarial and boundary tests of the launcher that run in process:
// bundle loading, the watchdog interval, a probe's timeout bound and JSON
// UTF-8 escaping. Cases that spawn processes are in
// launcher_adversarial_process_test.cc (the integration lane).

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/launcher/describe_graph.h"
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
  const std::vector<std::string> hostile_manifests{
      "config_path = \"/etc/passwd\"\n",
      "config_path = \"../../outside.toml\"\n",
      "[[nodes]]\nname = \"alpha\"\nbinary = \"/bin/sh\"\n",
      "[[nodes]]\nname = \"alpha\"\nbinary = \"../escape\"\n",
      "[studio]\nbridge = \"/bin/sh\"\nwebroot = \"studio/webroot\"\n",
      "[studio]\nbridge = \"studio/bridge\"\nwebroot = \"/etc\"\n",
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

}  // namespace
}  // namespace talos::launcher
