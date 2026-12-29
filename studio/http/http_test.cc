// Unit tests for //studio/http (:files, :loopback, :uws_loopback) covering
// hardened bounded file reading, directory confinement across ancestor
// symlinks, loopback Host/Origin checks, strict fail-closed query parsing,
// RFC 9110 status lines, and duplicate-Host / parameterized CORS enforcement
// (REQ-SAFE-35, REQ-OPS-34, REQ-OPS-41, REQ-OPS-42).

#include <App.h>
#include <HttpParser.h>
#include <gtest/gtest.h>
#include <sys/stat.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/http/atomic_write.h"
#include "studio/http/bounded_file.h"
#include "studio/http/loopback.h"
#include "studio/http/path_confinement.h"
#include "studio/http/scoped_fd.h"
#include "studio/http/static_files.h"
#include "studio/http/toml_editor.h"
#include "studio/http/toml_text_util.h"
#include "studio/http/uws_loopback.h"

namespace studio::http {
namespace {

namespace fs = std::filesystem;

std::atomic<std::uint64_t> g_tmp_seq{0};

struct ScopedTempDir {
  fs::path path;
  explicit ScopedTempDir(std::string_view tag) {
    const std::uint64_t seq = ++g_tmp_seq;
    path = fs::path(testing::TempDir()) /
           (std::string{tag} + "_" + std::to_string(seq));
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~ScopedTempDir() {
    std::error_code ignored;
    fs::remove_all(path, ignored);
  }
  ScopedTempDir(const ScopedTempDir&) = delete;
  ScopedTempDir& operator=(const ScopedTempDir&) = delete;
};

// REQ-SAFE-35, REQ-OPS-42
TEST(BoundedFileTest, EnforcesSizeCapNoFollowFifoNonBlockingAndEmptyPolicy) {
  ScopedTempDir tmp("studio_http_bf");
  const fs::path exact = tmp.path / "exact.bin";
  const fs::path over = tmp.path / "over.bin";
  const fs::path empty = tmp.path / "empty.bin";
  const fs::path link = tmp.path / "link.bin";
#ifndef _WIN32
  const fs::path fifo = tmp.path / "pipe.fifo";
#endif
  const fs::path subdir = tmp.path / "subdir";

  std::ofstream(exact, std::ios::binary) << std::string(64, 'a');
  std::ofstream(over, std::ios::binary) << std::string(65, 'b');
  {
    std::ofstream out(empty, std::ios::binary);
    out.close();
  }
  fs::create_symlink(exact, link);
#ifndef _WIN32
  ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0);
#endif
  fs::create_directories(subdir);

  const auto exact_res = ReadBoundedFile(exact, 64);
  EXPECT_EQ(exact_res.status, BoundedFileStatus::kOk);
  EXPECT_EQ(exact_res.body.size(), 64u);

  const auto over_res = ReadBoundedFile(over, 64);
  EXPECT_EQ(over_res.status, BoundedFileStatus::kTooLarge);
  EXPECT_FALSE(over_res.error.empty());

  EXPECT_EQ(ReadBoundedFile(empty, 64, {.allow_empty = true}).status,
            BoundedFileStatus::kOk);
  EXPECT_EQ(ReadBoundedFile(empty, 64, {.allow_empty = false}).status,
            BoundedFileStatus::kNotFound);

  // Default fails closed on symlinks (O_NOFOLLOW); opt-in follows symlinks.
  EXPECT_EQ(ReadBoundedFile(link, 64).status, BoundedFileStatus::kNotFound);
  const auto followed = ReadBoundedFile(link, 64, {.follow_symlinks = true});
  EXPECT_EQ(followed.status, BoundedFileStatus::kOk);
  EXPECT_EQ(followed.body.size(), 64u);

  // Non-regular files (FIFO and directory) fail closed without blocking.
#ifndef _WIN32
  EXPECT_EQ(ReadBoundedFile(fifo, 64).status, BoundedFileStatus::kNotFound);
#endif
  EXPECT_EQ(ReadBoundedFile(subdir, 64).status, BoundedFileStatus::kNotFound);
  EXPECT_EQ(ReadBoundedFile(tmp.path / "missing", 64).status,
            BoundedFileStatus::kNotFound);
  EXPECT_EQ(ReadBoundedFile({}, 64).status, BoundedFileStatus::kNotFound);
}

// REQ-SAFE-35, REQ-OPS-42
TEST(PathConfinementTest, HandlesAncestorSymlinksAndRejectsEscapes) {
  ScopedTempDir tmp("studio_http_confine");
  const fs::path real_parent = tmp.path / "private_root";
  const fs::path alias_parent = tmp.path / "var_alias";
  const fs::path root = real_parent / "workspace";
  const fs::path sibling = real_parent / "workspace_sibling";
  fs::create_directories(root / "sub");
  fs::create_directories(sibling);
  fs::create_directory_symlink(real_parent, alias_parent);

  std::ofstream(root / "base.toml") << "ok = true\n";
  std::ofstream(root / "sub" / "child.toml") << "ok = true\n";
  std::ofstream(sibling / "secret.toml") << "secret = true\n";
  fs::create_symlink(sibling / "secret.toml", root / "escape_file.toml");
  fs::create_directory_symlink(sibling, root / "escape_dir");
  fs::create_directory_symlink(root / "sub", root / "internal_link");

  // Tolerates OS-level ancestor symlinks above `root` (like /var ->
  // /private/var on macOS), whether candidate uses the alias or real prefix.
  const fs::path aliased_root = alias_parent / "workspace";
  const auto ok_rel = ConfinePathUnderDir(
      aliased_root, "sub/child.toml", {.require_existing_regular_file = true});
  ASSERT_TRUE(ok_rel.has_value());
  EXPECT_EQ(*ok_rel, fs::canonical(root / "sub" / "child.toml"));

  const auto ok_canon_cand =
      ConfinePathUnderDir(aliased_root, fs::canonical(root / "base.toml"),
                          {.require_existing_regular_file = true});
  ASSERT_TRUE(ok_canon_cand.has_value());
  EXPECT_EQ(*ok_canon_cand, fs::canonical(root / "base.toml"));

  // Normalized `sub/../base.toml` stays inside `root`.
  const auto ok_parent_norm =
      ConfinePathUnderDir(aliased_root, "sub/../base.toml",
                          {.require_existing_regular_file = true});
  ASSERT_TRUE(ok_parent_norm.has_value());
  EXPECT_EQ(*ok_parent_norm, fs::canonical(root / "base.toml"));

  // Missing save targets allowed when require_existing_regular_file == false.
  const auto ok_new = ConfinePathUnderDir(
      aliased_root, aliased_root / "new_dir" / "new_path.path.json",
      {.require_existing_regular_file = false});
  ASSERT_TRUE(ok_new.has_value());
  EXPECT_EQ(*ok_new, fs::canonical(root) / "new_dir" / "new_path.path.json");
  EXPECT_FALSE(ConfinePathUnderDir(aliased_root, "new_dir/missing.toml",
                                   {.require_existing_regular_file = true})
                   .has_value());

  // Sibling prefix, root itself, traversal, and symlinks inside `root` fail.
  EXPECT_FALSE(
      ConfinePathUnderDir(aliased_root, sibling / "secret.toml").has_value());
  EXPECT_FALSE(ConfinePathUnderDir(aliased_root, aliased_root).has_value());
  EXPECT_FALSE(
      ConfinePathUnderDir(aliased_root, "../workspace_sibling/x").has_value());
  EXPECT_FALSE(
      ConfinePathUnderDir(aliased_root, "escape_file.toml").has_value());
  EXPECT_FALSE(
      ConfinePathUnderDir(aliased_root, "escape_dir/secret.toml").has_value());
  EXPECT_FALSE(
      ConfinePathUnderDir(aliased_root, "escape_dir/../base.toml").has_value());
  EXPECT_FALSE(ConfinePathUnderDir(aliased_root, "internal_link/child.toml")
                   .has_value());
}

// REQ-SAFE-35, REQ-OPS-41
TEST(LoopbackTest, ValidatesHostOriginAndStrictQueryParsing) {
  EXPECT_EQ(LoopbackPort("127.0.0.1:5805"), 5805);
  EXPECT_EQ(LoopbackPort("localhost:80"), 80);
  EXPECT_EQ(LoopbackPort("[::1]:65535"), 65535);
  EXPECT_EQ(LoopbackPort("127.0.0.1:0"), -1);
  EXPECT_EQ(LoopbackPort("127.0.0.1:05805"), -1);
  EXPECT_EQ(LoopbackPort("127.0.0.1:65536"), -1);
  EXPECT_EQ(LoopbackPort("evil.example:5805"), -1);

  EXPECT_TRUE(AllowedHost("127.0.0.1:5806", 5806));
  EXPECT_TRUE(AllowedHost("localhost", 80));
  EXPECT_FALSE(AllowedHost("localhost", 5806));
  EXPECT_FALSE(AllowedHost("127.0.0.1:5807", 5806));

  EXPECT_EQ(AllowedOrigin("http://127.0.0.1:5174"), "http://127.0.0.1:5174");
  EXPECT_EQ(AllowedOrigin("http://[::1]:5800"), "http://[::1]:5800");
  EXPECT_TRUE(AllowedOrigin("https://127.0.0.1:5800").empty());
  EXPECT_TRUE(AllowedOrigin("http://127.0.0.1").empty());
  EXPECT_TRUE(AllowedOrigin("http://evil.example:5800").empty());

  // Unified LoopbackOriginPolicy: explicit opt-in for https, default ports,
  // and matching request Host (used by studio_bridge).
  const LoopbackOriginPolicy https_policy{.allow_https = true,
                                          .allow_default_port = true};
  EXPECT_TRUE(IsAllowedLoopbackOrigin("https://127.0.0.1:5800", https_policy));
  EXPECT_TRUE(IsAllowedLoopbackOrigin("https://localhost", https_policy));
  EXPECT_EQ(AllowedOrigin("https://[::1]:5800", https_policy),
            "https://[::1]:5800");
  EXPECT_FALSE(IsAllowedLoopbackOrigin("https://evil.example", https_policy));

  const LoopbackOriginPolicy bridge_policy{
      .allow_https = true,
      .allow_default_port = true,
      .matching_host = std::string_view{"10.0.0.2:5800"},
  };
  EXPECT_TRUE(IsAllowedLoopbackOrigin("http://10.0.0.2:5800", bridge_policy));
  EXPECT_TRUE(IsAllowedLoopbackOrigin("https://10.0.0.2:5173", bridge_policy));
  EXPECT_TRUE(IsAllowedLoopbackOrigin("http://localhost:5173", bridge_policy));
  EXPECT_FALSE(
      IsAllowedLoopbackOrigin("http://evil.example:5800", bridge_policy));
  // Fail closed when matching_host is set but empty or malformed.
  EXPECT_FALSE(IsAllowedLoopbackOrigin(
      "http://localhost:5800",
      {.allow_https = true, .allow_default_port = true, .matching_host = ""}));
  EXPECT_FALSE(IsAllowedLoopbackOrigin("http://localhost:5800",
                                       {.allow_https = true,
                                        .allow_default_port = true,
                                        .matching_host = "bad host:5800"}));

  // Strict authority parsing & port extraction.
  const auto v6 = ParseAuthority("[FE80::1]:5800");
  ASSERT_TRUE(v6.has_value());
  EXPECT_EQ(v6->host, "[fe80::1]");
  EXPECT_EQ(v6->port, std::optional<std::uint16_t>{5800});
  EXPECT_EQ(ExtractAuthorityPort("[::1]:5800"),
            std::optional<std::uint16_t>{5800});
  EXPECT_EQ(ExtractAuthorityPort("localhost"), std::nullopt);
  EXPECT_EQ(ExtractAuthorityPort("localhost:05800"), std::nullopt);
  EXPECT_FALSE(ParseAuthority("localhost:0").has_value());
  EXPECT_FALSE(ParseAuthority("localhost@evil.example").has_value());
  EXPECT_TRUE(IsLoopbackHost("127.0.0.1"));
  EXPECT_TRUE(IsLoopbackHost("localhost"));
  EXPECT_TRUE(IsLoopbackHost("[::1]"));
  EXPECT_FALSE(IsLoopbackHost("10.0.0.2"));

  // Unified CheckWriteOriginHeaders and AllowedCorsOriginForHeaders.
  using H = std::pair<std::string_view, std::string_view>;
  const std::vector<H> ok_write{
      {"host", "127.0.0.1:5800"},
      {"origin", "https://127.0.0.1:5173"},
      {"content-type", "application/json; charset=utf-8"},
  };
  const auto write_https_ok =
      CheckWriteOriginHeaders(ok_write, {.bound_port = 5800,
                                         .loopback_only = true,
                                         .require_json_content_type = true,
                                         .allow_https_origin = true});
  EXPECT_TRUE(write_https_ok.ok) << write_https_ok.error;
  EXPECT_EQ(write_https_ok.allowed_origin, "https://127.0.0.1:5173");
  EXPECT_EQ(AllowedCorsOriginForHeaders(ok_write), "https://127.0.0.1:5173");

  const auto write_http_only_fail =
      CheckWriteOriginHeaders(ok_write, {.bound_port = 5800,
                                         .loopback_only = true,
                                         .require_json_content_type = true,
                                         .allow_https_origin = false});
  EXPECT_FALSE(write_http_only_fail.ok);
  EXPECT_EQ(write_http_only_fail.status, 403);
  EXPECT_EQ(AllowedCorsOriginForHeaders(ok_write, /*allow_https=*/false), "");

  // Bare Host without port defaults to 80 and fails closed when bound_port!=80.
  const std::vector<H> bare_host{
      {"host", "127.0.0.1"},
      {"origin", "http://127.0.0.1:5800"},
      {"content-type", "application/json"},
  };
  const auto bare_rejected =
      CheckWriteOriginHeaders(bare_host, {.bound_port = 5800,
                                          .loopback_only = true,
                                          .require_json_content_type = true});
  EXPECT_FALSE(bare_rejected.ok);
  EXPECT_EQ(bare_rejected.status, 403);

  const std::vector<H> bare_host_port80{
      {"host", "localhost"},
      {"origin", "http://localhost:80"},
      {"content-type", "application/json"},
  };
  EXPECT_TRUE(CheckWriteOriginHeaders(bare_host_port80,
                                      {.bound_port = 80,
                                       .loopback_only = true,
                                       .require_json_content_type = true})
                  .ok);

  EXPECT_TRUE(IsJsonContentType("application/json"));
  EXPECT_TRUE(IsJsonContentType("APPLICATION/JSON; charset=utf-8"));
  EXPECT_TRUE(IsJsonContentType(" application/json ; charset=utf-8 "));
  EXPECT_FALSE(IsJsonContentType(""));
  EXPECT_FALSE(IsJsonContentType("text/plain"));
  EXPECT_FALSE(IsJsonContentType("application/json+extra"));

  std::vector<std::pair<std::string, std::string>> params;
  ASSERT_TRUE(ParseQuery("a=1%202&b+c=foo%2Fbar&&flag", params));
  ASSERT_EQ(params.size(), 3u);
  EXPECT_EQ(params[0], std::pair(std::string{"a"}, std::string{"1 2"}));
  EXPECT_EQ(params[1], std::pair(std::string{"b c"}, std::string{"foo/bar"}));
  EXPECT_EQ(params[2], std::pair(std::string{"flag"}, std::string{}));

  EXPECT_EQ(QueryParam("target=127.0.0.1%3A5800&x=1", "target"),
            "127.0.0.1:5800");
  EXPECT_EQ(QueryParam("t%61rget=127.0.0.1:5800", "target"), "127.0.0.1:5800");
  EXPECT_FALSE(QueryParam("a=1", "target").has_value());

  // Malformed percent-escapes fail closed in both ParseQuery and QueryParam.
  for (const std::string_view bad :
       {"target=127.0.0.1%", "target=127.0.0.1%2", "target=127.0.0.1%ZZ",
        "bad%key=1", "ok=1&broken=%2G"}) {
    SCOPED_TRACE(bad);
    EXPECT_FALSE(ParseQuery(bad, params));
    EXPECT_TRUE(params.empty());
    EXPECT_FALSE(QueryParam(bad, "target").has_value());
    EXPECT_FALSE(QueryParam(bad, "ok").has_value());
  }
}

// REQ-SAFE-35, REQ-OPS-34, REQ-OPS-41
TEST(UwsLoopbackTest, StatusLinesPortsDuplicateHostAndCorsPolicies) {
  EXPECT_STREQ(StatusLine(200), "200 OK");
  EXPECT_STREQ(StatusLine(413), "413 Content Too Large");
  EXPECT_STREQ(StatusLine(422), "422 Unprocessable Content");
  EXPECT_STREQ(StatusLine(999), "500 Internal Server Error");

  std::uint16_t port = 0;
  EXPECT_TRUE(ParsePort("0", port));
  EXPECT_EQ(port, 0u);
  EXPECT_TRUE(ParsePort("5805", port));
  EXPECT_EQ(port, 5805u);
  EXPECT_FALSE(ParsePort("65536", port));
  EXPECT_FALSE(ParsePort("-1", port));
  EXPECT_FALSE(ParsePort("", port));

  const LoopbackHeaderPolicy review_policy{
      .server_name = "studio_review",
      .cors = CorsPolicy::kReadOnlyLoopback,
      .allow_methods = "GET",
  };
  const LoopbackHeaderPolicy auto_policy{
      .server_name = "auto_builder",
      .cors = CorsPolicy::kStrictCsrfLoopback,
      .allow_methods = "GET, POST, OPTIONS",
      .cors_allow_headers = "Content-Type",
  };

  // Duplicate Host header is rejected with 400 under BOTH policies.
  const std::vector<std::pair<std::string_view, std::string_view>> dup_host{
      {"host", "127.0.0.1:5805"},
      {"host", "evil.example"},
  };
  EXPECT_FALSE(CheckLoopbackHeaders(dup_host, 5805, review_policy).ok);
  EXPECT_EQ(CheckLoopbackHeaders(dup_host, 5805, review_policy).error_status,
            400);
  EXPECT_FALSE(CheckLoopbackHeaders(dup_host, 5805, auto_policy).ok);
  EXPECT_EQ(CheckLoopbackHeaders(dup_host, 5805, auto_policy).error_status,
            400);

  // Cross-origin Origin: omitted (allowed) for read-only review, 403 for auto.
  const std::vector<std::pair<std::string_view, std::string_view>> evil_origin{
      {"host", "127.0.0.1:5805"},
      {"origin", "http://evil.example"},
  };
  const auto rev_evil = CheckLoopbackHeaders(evil_origin, 5805, review_policy);
  EXPECT_TRUE(rev_evil.ok);
  EXPECT_TRUE(rev_evil.allowed_origin.empty());
  const auto auto_evil = CheckLoopbackHeaders(evil_origin, 5805, auto_policy);
  EXPECT_FALSE(auto_evil.ok);
  EXPECT_EQ(auto_evil.error_status, 403);

  // Duplicate Origin: omitted for review, 403 for auto.
  const std::vector<std::pair<std::string_view, std::string_view>> dup_origin{
      {"host", "127.0.0.1:5805"},
      {"origin", "http://127.0.0.1:5174"},
      {"origin", "http://127.0.0.1:5174"},
  };
  const auto rev_dup = CheckLoopbackHeaders(dup_origin, 5805, review_policy);
  EXPECT_TRUE(rev_dup.ok);
  EXPECT_TRUE(rev_dup.allowed_origin.empty());
  const auto auto_dup = CheckLoopbackHeaders(dup_origin, 5805, auto_policy);
  EXPECT_FALSE(auto_dup.ok);
  EXPECT_EQ(auto_dup.error_status, 403);

  // CheckLoopbackRequest over a live uWS::HttpParser-parsed request.
  uWS::HttpParser parser;
  const std::string raw =
      "GET /api/project HTTP/1.1\r\nHost: 127.0.0.1:5806\r\n"
      "Origin: http://localhost:5174\r\n\r\n";
  std::vector<char> buf(raw.size() + uWS::MINIMUM_HTTP_POST_PADDING, '\0');
  std::memcpy(buf.data(), raw.data(), raw.size());
  int user = 1;
  bool invoked = false;
  parser.consumePostPadded(
      buf.data(), static_cast<unsigned int>(raw.size()), &user, nullptr,
      [&](void* u, uWS::HttpRequest* req) -> void* {
        invoked = true;
        const auto checked = CheckLoopbackRequest(req, 5806, auto_policy);
        EXPECT_TRUE(checked.ok);
        EXPECT_EQ(checked.allowed_origin, "http://localhost:5174");
        return u;
      },
      [](void* u, std::string_view, bool) -> void* { return u; });
  EXPECT_TRUE(invoked);
}

// REQ-SAFE-35, REQ-SAFE-49
TEST(TomlTextUtilTest, QuotesCommentsHeadersAndLinesRoundTrip) {
  EXPECT_EQ(AsciiLowerCopy("Can_ID-0"), "can_id-0");
  EXPECT_EQ(TrimAsciiView(" \t hello \r "), "hello");
  EXPECT_EQ(FindUnquotedChar("a = \"x#y=z\" # tail", '#'), 12u);
  EXPECT_EQ(FindUnquotedChar("a = 'x=y' = 2", '='), 2u);
  EXPECT_EQ(ExtractInlineCommentSuffix("k = 1   # note"), "   # note");
  EXPECT_EQ(ExtractInlineCommentSuffix("k = \"#not\""), "");
  EXPECT_EQ(StripTomlLineComment("  [subsystem] # hdr"), "[subsystem]");
  EXPECT_TRUE(IsTableHeaderLine(" [motors.drive] # ok"));
  EXPECT_FALSE(IsTableHeaderLine("key = \"[not_header]\""));

  bool trailing_nl = false;
  const std::vector<std::string> lines =
      SplitLines("a = 1\r\nb = 2\n", &trailing_nl);
  EXPECT_TRUE(trailing_nl);
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "a = 1");
  EXPECT_EQ(lines[1], "b = 2");
  EXPECT_EQ(JoinLines(lines, true), "a = 1\nb = 2\n");
  EXPECT_EQ(JoinLines(lines, false), "a = 1\nb = 2");
}

// REQ-SAFE-35, REQ-SAFE-49
TEST(AtomicWriteTest, WritesAtomicallyRefusesSymlinksAndHonorsNoOverwrite) {
  ScopedTempDir tmp("studio_http_aw");
  const fs::path target = tmp.path / "config.toml";
  const fs::path link = tmp.path / "link.toml";

  // require_existing_regular_file rejects missing files and symlinks.
  EXPECT_FALSE(AtomicWriteRegularFile(target, "a = 1\n",
                                      {.require_existing_regular_file = true})
                   .ok);
  const auto created =
      AtomicWriteRegularFile(target, "a = 1\n", {.refuse_overwrite = true});
  ASSERT_TRUE(created.ok) << created.error;
  EXPECT_EQ(ReadBoundedFile(target, 1024).body, "a = 1\n");

  // refuse_overwrite returns EEXIST when destination already exists.
  const auto dup =
      AtomicWriteRegularFile(target, "a = 2\n", {.refuse_overwrite = true});
  EXPECT_FALSE(dup.ok);
  EXPECT_EQ(dup.err_no, EEXIST);
  EXPECT_EQ(ReadBoundedFile(target, 1024).body, "a = 1\n");

  // Symlink rejected when require_existing_regular_file is set.
  fs::create_symlink(target, link);
  EXPECT_FALSE(AtomicWriteRegularFile(link, "evil\n",
                                      {.require_existing_regular_file = true})
                   .ok);

  // Regular overwrite preserves content update atomically.
  const auto updated = AtomicWriteRegularFile(
      target, "a = 3\n",
      {.require_existing_regular_file = true, .preserve_existing_mode = true});
  ASSERT_TRUE(updated.ok) << updated.error;
  EXPECT_EQ(ReadBoundedFile(target, 1024).body, "a = 3\n");
}

// REQ-SAFE-35, REQ-SAFE-49
TEST(TomlEditorTest, SectionsUpsertsMultiLineValuesAndOptimisticSha256) {
  EXPECT_EQ(LeadingIndent("  \tkey = 1"), "  \t");
  EXPECT_EQ(FormatTomlFloat(-0.0), "0.0");
  EXPECT_EQ(FormatTomlFloat(4.0), "4.0");
  EXPECT_EQ(FormatTomlFloat(1.25), "1.25");
  EXPECT_THROW(FormatTomlFloat(std::numeric_limits<double>::quiet_NaN()),
               std::invalid_argument);
  EXPECT_THROW(FormatTomlFloat(std::numeric_limits<double>::infinity()),
               std::invalid_argument);
  EXPECT_THROW(FormatTomlFloat(-std::numeric_limits<double>::infinity()),
               std::invalid_argument);
  EXPECT_EQ(EscapeTomlString("a\"b\\c\n"), "a\\\"b\\\\c\\n");

  const auto header = ParseTomlTableHeader("[subsystems.arm.\"slot0\"] # ok");
  ASSERT_TRUE(header.has_value());
  EXPECT_EQ(*header, (std::vector<std::string>{"subsystems", "arm", "slot0"}));
  EXPECT_FALSE(ParseTomlTableHeader("[[subsystems]]").has_value());
  EXPECT_EQ(ExtractTomlSingleKey("'steps' = [\"wait 0.1\"]"),
            std::optional<std::string>{"steps"});

  const std::string doc =
      "# header\n"
      "[subsystem]\n"
      "name = \"auto\"\n"
      "routines = [\n"
      "  \"a\",\n"
      "  \"b\",\n"
      "]\n"
      "notes = \"\"\"\n"
      "p = 99.0\n"
      "\"\"\"\n"
      "p = 1.0 # keep\n"
      "\n"
      "# next banner\n"
      "[trajectories]\n"
      "old = \"a.json\"\n"
      "keep = \"b.json\" # keep traj\n";
  std::vector<std::string> lines = SplitLines(doc);

  TomlSectionRange sub = FindTomlSection(lines, "[subsystem]");
  ASSERT_TRUE(sub.found);
  // Upsert skips the fake `p = 99.0` inside triple-quoted `notes`.
  EXPECT_TRUE(UpsertTomlValueInSection(lines, sub, "p", "2.5", false));
  EXPECT_TRUE(UpsertTomlValueInSection(lines, sub, "routines", "[\"c\"]", false,
                                       /*preserve_inline_comment=*/false));
  EXPECT_TRUE(UpsertTomlValueInSection(lines, sub, "added", "3.0", true));

  const TomlSectionRange traj = FindTomlSection(lines, "[trajectories]");
  ASSERT_TRUE(traj.found);
  PatchTomlSectionEntries(lines, traj,
                          {{"keep", "\"b2.json\""}, {"n", "\"c\""}}, {"old"});

  const std::string out = JoinLines(lines, true);
  EXPECT_NE(out.find("routines = [\"c\"]\nnotes = \"\"\"\np = 99.0\n\"\"\"\n"
                     "p = 2.5 # keep\nadded = 3.0\n"),
            std::string::npos)
      << out;
  EXPECT_EQ(out.find("old = "), std::string::npos);
  EXPECT_NE(out.find("keep = \"b2.json\" # keep traj\nn = \"c\"\n"),
            std::string::npos)
      << out;

  // Optimistic SHA-256 read & conflict detection.
  ScopedTempDir tmp("studio_http_toml_sha");
  const fs::path f = tmp.path / "robot.toml";
  const auto fake_hash = [](std::string_view s) {
    return "len:" + std::to_string(s.size());
  };
  EXPECT_EQ(ReadRegularFileWithSha256Check(
                f, "", fake_hash, {.allow_missing_when_expected_empty = true})
                .status,
            OptimisticReadStatus::kMissingOk);
  EXPECT_EQ(ReadRegularFileWithSha256Check(f, "len:5", fake_hash).status,
            OptimisticReadStatus::kConflictMissing);

  std::ofstream(f, std::ios::binary) << "k = 1\n";
  const auto ok = ReadRegularFileWithSha256Check(f, "len:6", fake_hash);
  EXPECT_EQ(ok.status, OptimisticReadStatus::kOk);
  EXPECT_EQ(ok.body, "k = 1\n");

  const auto conflict = ReadRegularFileWithSha256Check(f, "len:9", fake_hash);
  EXPECT_EQ(conflict.status, OptimisticReadStatus::kConflictChanged);
  EXPECT_EQ(conflict.actual_sha256, "len:6");

  const auto alt_ok = ReadRegularFileWithSha256Check(
      f, "composite", fake_hash, {.alternate_live_sha256 = "composite"});
  EXPECT_EQ(alt_ok.status, OptimisticReadStatus::kOk);
}

// Guards: FindTomlSection and FinishSectionRange skip triple-quoted and literal
// multi-line strings and bracketed arrays so `[spoof]` headers inside values
// cannot spoof section boundaries or get truncated by trailing-comment trims.
// REQ-SAFE-35
TEST(TomlEditorTest, IgnoresSpoofedSectionHeadersInsideMultiLineValues) {
  const std::string doc =
      "[intro]\n"
      "banner = \"\"\"\n"
      "[trajectories]\n"
      "fake = true\n"
      "\"\"\"\n"
      "literal_note = '''\n"
      "[subsystem]\n"
      "# keep comment line inside multiline\n"
      "'''\n"
      "tags = [\n"
      "  \"[trajectories]\",\n"
      "]\n"
      "\n"
      "[subsystem]\n"
      "real_key = \"\"\"\n"
      "[trajectories]\n"
      "\"\"\"\n"
      "real_num = 1.0\n"
      "\n"
      "[trajectories]\n"
      "path = \"a.json\"\n";
  std::vector<std::string> lines = SplitLines(doc);

  const TomlSectionRange intro = FindTomlSection(lines, "[intro]");
  ASSERT_TRUE(intro.found);
  EXPECT_EQ(lines[intro.next_section], "[subsystem]");
  EXPECT_EQ(intro.body_end, 12u);

  TomlSectionRange sub = FindTomlSection(lines, "[subsystem]");
  ASSERT_TRUE(sub.found);
  EXPECT_EQ(lines[sub.header_idx], "[subsystem]");
  EXPECT_EQ(lines[sub.next_section], "[trajectories]");
  EXPECT_TRUE(UpsertTomlValueInSection(lines, sub, "real_num", "2.0", false));

  const TomlSectionRange array_spoof = FindTomlSection(lines, "[[missing]]");
  EXPECT_FALSE(array_spoof.found);
  EXPECT_FALSE(FindTomlSection(lines, "[fake_nonexistent]").found);

  const TomlSectionRange traj = FindTomlSection(lines, "[trajectories]");
  ASSERT_TRUE(traj.found);
  EXPECT_EQ(traj.header_idx, 19u);
  EXPECT_EQ(lines[traj.header_idx + 1], "path = \"a.json\"");
  EXPECT_TRUE(UpsertTomlValueInSection(lines, sub, "added", "true", true));
  const std::string out = JoinLines(lines, true);
  EXPECT_NE(out.find("real_num = 2.0\nadded = true\n\n[trajectories]"),
            std::string::npos)
      << out;
}

// REQ-OPS-34, REQ-SAFE-35
TEST(StaticFilesTest, MimeCacheControlCanonicalAndLexicalContainment) {
  EXPECT_EQ(MimeType("index.html"), "text/html; charset=utf-8");
  EXPECT_EQ(MimeType("app.js"), "text/javascript");
  EXPECT_EQ(MimeType("field.glb"), "model/gltf-binary");
  EXPECT_EQ(CacheControl("assets/app-Ab12_cd-.js"), kImmutableCacheControl);
  EXPECT_EQ(CacheControl("index.html"), kRevalidateCacheControl);

  ScopedTempDir tmp("studio_http_static_files");
  const fs::path root = tmp.path / "webroot";
  fs::create_directories(root / "assets");
  std::ofstream(root / "index.html") << "hello";
  std::ofstream(tmp.path / "outside.txt") << "secret";
  fs::create_symlink(tmp.path / "outside.txt", root / "link.txt");

  const StaticFileResult ok = ReadStaticFile(root, "/index.html");
  EXPECT_EQ(ok.status, 200);
  EXPECT_EQ(ok.content_type, "text/html; charset=utf-8");
  EXPECT_EQ(ok.cache_control, kRevalidateCacheControl);
  EXPECT_EQ(ok.body, "hello");

  // Canonical containment rejects escaping symlinks; lexical allows Bazel
  // runfiles symlinks while still blocking traversal and bad characters.
  EXPECT_EQ(ReadStaticFile(root, "/link.txt").status, 404);
  EXPECT_EQ(
      ReadStaticFile(root, "/link.txt", {.containment = Containment::kLexical})
          .status,
      200);
  EXPECT_EQ(ReadStaticFile(root, "/../outside.txt",
                           {.containment = Containment::kLexical})
                .status,
            404);
  EXPECT_EQ(ReadStaticFile(root, "/%2e%2e/outside.txt").status, 400);
  EXPECT_FALSE(LinkedOut(root, "link.txt").empty());
  EXPECT_TRUE(LinkedOut(root, "index.html").empty());
}

}  // namespace
}  // namespace studio::http
