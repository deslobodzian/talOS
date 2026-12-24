#include "talOS/configuration/field_keepouts.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_test_support.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/configuration/field_config.h"

namespace talos::config {
namespace {

constexpr double kTightEps = 1e-12;

// REQ-DEV-51: Field keep-outs parser loads axis-aligned bounds boxes, oriented
// center boxes (with default and explicit yaw_rad), convex polygons, concave
// polygons (both CCW and CW winding), integer coordinates, and empty files.
TEST(FieldKeepoutsTest, ParsesBoxesAndPolygonsInBlueOriginFrame) {
  EXPECT_TRUE(ParseFieldKeepoutsString("", "empty.toml").empty());
  EXPECT_TRUE(
      ParseFieldKeepoutsString("keepout = []\n", "empty_arr.toml").empty());

  const auto keepouts = ParseFieldKeepoutsString(R"(
[[keepout]]
name = "south_corridor_block"
kind = "box"
x_min_m = 4.0287
x_max_m = 5.2225
y_min_m = 1.2786
y_max_m = 3.0

[[keepout]]
name = "angled_diverter"
kind = "box"
x_m = 8
y_m = 4
length_m = 1.5
width_m = 0.5
yaw_rad = 0.7853981633974483

[[keepout]]
name = "default_yaw_box"
kind = "box"
x_m = 12.0
y_m = 2.0
length_m = 1.0
width_m = 2.0

[[keepout]]
name = "convex_triangle"
kind = "polygon"
vertices = [[1.0, 1.0], [2.5, 1.0], [1.5, 2.2]]

[[keepout]]
name = "concave_l_cw"
kind = "polygon"
vertices = [[6, 5], [6, 7], [7, 7], [7, 6], [8, 6], [8, 5]]
)",
                                                 "arena_keepouts.toml");

  ASSERT_EQ(keepouts.size(), 5u);

  // Bounds-form box converts cleanly to center/extent representation.
  EXPECT_EQ(keepouts[0].name, "south_corridor_block");
  EXPECT_EQ(keepouts[0].kind, FieldKeepoutKind::kBox);
  EXPECT_NEAR(keepouts[0].x_m, 4.6256, kTightEps);
  EXPECT_NEAR(keepouts[0].y_m, 2.1393, kTightEps);
  EXPECT_NEAR(keepouts[0].length_m, 1.1938, kTightEps);
  EXPECT_NEAR(keepouts[0].width_m, 1.7214, kTightEps);
  EXPECT_DOUBLE_EQ(keepouts[0].yaw_rad, 0.0);
  EXPECT_TRUE(keepouts[0].vertices.empty());

  // Center-form oriented box accepts integers and explicit yaw_rad.
  EXPECT_EQ(keepouts[1].name, "angled_diverter");
  EXPECT_EQ(keepouts[1].kind, FieldKeepoutKind::kBox);
  EXPECT_DOUBLE_EQ(keepouts[1].x_m, 8.0);
  EXPECT_DOUBLE_EQ(keepouts[1].y_m, 4.0);
  EXPECT_DOUBLE_EQ(keepouts[1].length_m, 1.5);
  EXPECT_DOUBLE_EQ(keepouts[1].width_m, 0.5);
  EXPECT_NEAR(keepouts[1].yaw_rad, std::numbers::pi / 4.0, kTightEps);

  // Center-form box defaults yaw_rad to 0.0.
  EXPECT_EQ(keepouts[2].name, "default_yaw_box");
  EXPECT_DOUBLE_EQ(keepouts[2].yaw_rad, 0.0);

  // Convex polygon preserves vertices verbatim.
  EXPECT_EQ(keepouts[3].name, "convex_triangle");
  EXPECT_EQ(keepouts[3].kind, FieldKeepoutKind::kPolygon);
  ASSERT_EQ(keepouts[3].vertices.size(), 3u);
  EXPECT_EQ(keepouts[3].vertices[0], (FieldPoint2d{1.0, 1.0}));
  EXPECT_EQ(keepouts[3].vertices[1], (FieldPoint2d{2.5, 1.0}));
  EXPECT_EQ(keepouts[3].vertices[2], (FieldPoint2d{1.5, 2.2}));

  // Concave CW polygon parses cleanly.
  EXPECT_EQ(keepouts[4].name, "concave_l_cw");
  EXPECT_EQ(keepouts[4].kind, FieldKeepoutKind::kPolygon);
  ASSERT_EQ(keepouts[4].vertices.size(), 6u);
}

// REQ-DEV-51: Field keep-outs parser rejects unknown keys, duplicate names,
// mixed box representations, non-finite values, non-positive extents,
// degenerate polygons, and self-intersecting boundaries, naming the file and
// offending key.
TEST(FieldKeepoutsTest, RejectsInvalidKeepoutSchemasFailClosed) {
  struct BadCase {
    const char* label;
    const char* toml;
    std::vector<const char*> expected_parts;
  };
  const std::vector<BadCase> cases = {
      {"unknown top-level key", "extra = 1\n", {"arena.toml", "extra"}},
      {"plural keepouts typo",
       "[[keepouts]]\nname = \"a\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = 1\n",
       {"arena.toml", "keepouts", "[[keepout]]"}},
      {"keepout not array", "keepout = 42\n", {"arena.toml", "keepout"}},
      {"keepout entry not table",
       "keepout = [1]\n",
       {"arena.toml", "keepout[0]"}},
      {"missing name",
       "[[keepout]]\nkind = \"box\"\nx_m = 1\ny_m = 1\n"
       "length_m = 1\nwidth_m = 1\n",
       {"arena.toml", "name"}},
      {"empty name",
       "[[keepout]]\nname = \"\"\nkind = \"box\"\nx_m = 1\ny_m = 1\n"
       "length_m = 1\nwidth_m = 1\n",
       {"arena.toml", "name"}},
      {"name with NUL",
       "[[keepout]]\nname = \"a\\u0000b\"\nkind = \"box\"\nx_m = 1\ny_m = 1\n"
       "length_m = 1\nwidth_m = 1\n",
       {"arena.toml", "name"}},
      {"duplicate name",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = 1\n"
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 3\ny_m = 1\nlength_m = 1\nwidth_m = 1\n",
       {"arena.toml", "duplicate", "wall"}},
      {"missing kind",
       "[[keepout]]\nname = \"wall\"\nx_m = 1\ny_m = 1\n"
       "length_m = 1\nwidth_m = 1\n",
       {"arena.toml", "kind"}},
      {"unknown kind",
       "[[keepout]]\nname = \"wall\"\nkind = \"circle\"\nradius_m = 1.0\n",
       {"arena.toml", "kind", "circle"}},
      {"box with no geometry",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n",
       {"arena.toml", "wall"}},
      {"box mixing bounds and center keys",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_min_m = 1\nx_max_m = 2\ny_min_m = 1\ny_max_m = 2\nyaw_rad = 0.2\n",
       {"arena.toml", "wall", "mix"}},
      {"box bounds missing y_max_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_min_m = 1\nx_max_m = 2\ny_min_m = 1\n",
       {"arena.toml", "y_max_m"}},
      {"box bounds inverted x",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_min_m = 2\nx_max_m = 2\ny_min_m = 1\ny_max_m = 2\n",
       {"arena.toml", "x_max_m"}},
      {"box bounds inverted y",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_min_m = 1\nx_max_m = 2\ny_min_m = 3\ny_max_m = 2\n",
       {"arena.toml", "y_max_m"}},
      {"box bounds extent overflow",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_min_m = -1e308\nx_max_m = 1e308\ny_min_m = 0\ny_max_m = 1\n",
       {"arena.toml", "x_max_m"}},
      {"box center missing width_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\n",
       {"arena.toml", "width_m"}},
      {"box center non-positive length_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 0\nwidth_m = 1\n",
       {"arena.toml", "length_m"}},
      {"box center negative width_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = -0.5\n",
       {"arena.toml", "width_m"}},
      {"box center NaN yaw_rad",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = 1\nyaw_rad = nan\n",
       {"arena.toml", "yaw_rad"}},
      {"box center Inf x_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = inf\ny_m = 1\nlength_m = 1\nwidth_m = 1\n",
       {"arena.toml", "x_m"}},
      {"box center boolean width_m",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = true\n",
       {"arena.toml", "width_m"}},
      {"box unknown key",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = 1\nheight_m = 2.0\n",
       {"arena.toml", "height_m"}},
      {"box carrying vertices",
       "[[keepout]]\nname = \"wall\"\nkind = \"box\"\n"
       "x_m = 1\ny_m = 1\nlength_m = 1\nwidth_m = 1\n"
       "vertices = [[0, 0], [1, 0], [0, 1]]\n",
       {"arena.toml", "vertices"}},
      {"polygon missing vertices",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n",
       {"arena.toml", "vertices"}},
      {"polygon unknown key",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [1, 0], [0, 1]]\nyaw_rad = 0.0\n",
       {"arena.toml", "yaw_rad"}},
      {"polygon fewer than 3 vertices",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [1, 0]]\n",
       {"arena.toml", "vertices", "3"}},
      {"polygon vertex wrong arity",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0, 0], [1, 0], [0, 1]]\n",
       {"arena.toml", "vertices[0]"}},
      {"polygon vertex non-finite",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [nan, 0], [0, 1]]\n",
       {"arena.toml", "vertices[1]"}},
      {"polygon zero-length edge",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [0, 0], [1, 0], [0, 1]]\n",
       {"arena.toml", "zero-length"}},
      {"polygon collinear zero area",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [1, 0], [2, 0]]\n",
       {"arena.toml", "degenerate"}},
      {"polygon near-zero sliver area",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [1, 0], [0.5, 1e-13]]\n",
       {"arena.toml", "degenerate"}},
      {"polygon 180-degree spike fold-back",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [2, 0], [1, 0], [1, 1], [0, 1]]\n",
       {"arena.toml", "self-intersects"}},
      {"polygon self-intersecting symmetric bowtie",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [2, 2], [2, 0], [0, 2]]\n",
       {"arena.toml", "self-intersects"}},
      {"polygon self-intersecting asymmetric bowtie",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [3, 2], [2, 0], [0, 1]]\n",
       {"arena.toml", "self-intersects"}},
      {"polygon pinched figure-8 touching non-adjacent vertex",
       "[[keepout]]\nname = \"poly\"\nkind = \"polygon\"\n"
       "vertices = [[0, 0], [2, 0], [1, 1], [2, 2], [0, 2], [1, 1]]\n",
       {"arena.toml", "self-intersects"}},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.label);
    ExpectInvalidNamingRange(
        [&] { (void)ParseFieldKeepoutsString(c.toml, "arena.toml"); },
        c.expected_parts);
  }
}

// REQ-DEV-51: ParseFieldKeepoutsFile rejects missing files, directories, and
// NUL-containing paths fail-closed, naming the file path.
TEST(FieldKeepoutsTest, RejectsMissingDirectoryAndNulFilePaths) {
  ScopedTempDir tmp;
  const std::string missing = (tmp.path() / "missing.toml").string();
  ExpectInvalidNaming([&] { (void)ParseFieldKeepoutsFile(missing); },
                      {missing});
  ExpectInvalidNaming(
      [&] { (void)ParseFieldKeepoutsFile(tmp.path().string()); },
      {tmp.path().string(), "directory"});
  const std::string with_nul = std::string("bad") + '\0' + ".toml";
  ExpectInvalidNaming([&] { (void)ParseFieldKeepoutsFile(with_nul); }, {"NUL"});
}

// REQ-DEV-51: `[field] keepouts` resolves relative to the file that sets it
// (including through `include`), emits to ResolveRobotConfig's `data` callback,
// honors child `[field]` whole-table override (both replacing and clearing
// base keepouts), and fails closed on missing or invalid keepout files.
TEST_F(ManifestTest, FieldKeepoutsResolveOverrideAndValidateThroughConfig) {
  Write("base/fields/base_keepouts.toml", R"(
[[keepout]]
name = "base_pillar"
kind = "box"
x_min_m = 4.0
x_max_m = 5.0
y_min_m = 1.5
y_max_m = 2.5
)");
  Write("base/robot.toml", R"(
[field]
length_m = 16.0
width_m = 8.0
keepouts = "fields/base_keepouts.toml"
)" + std::string(kMotor));
  Write("robot.toml", "include = \"base/robot.toml\"\n");

  // 1. Inherited from include: rebased against base/robot.toml, emitted to
  //    `data`, and loaded into RobotConfig::field->keepouts.
  std::vector<std::pair<std::string, std::string>> data_files;
  const toml::table resolved =
      ResolveRobotConfig(Robot(), detail::ParseTomlFile,
                         [&](const std::string& p, const std::string& label) {
                           data_files.emplace_back(p, label);
                         });
  const std::string expected_base_path =
      (dir_ / "base" / "fields" / "base_keepouts.toml")
          .lexically_normal()
          .string();
  EXPECT_EQ(resolved["field"]["keepouts"].value_or(std::string{}),
            expected_base_path);
  ASSERT_EQ(data_files.size(), 1u);
  EXPECT_EQ(data_files[0].first, expected_base_path);
  EXPECT_NE(data_files[0].second.find("base/robot.toml"), std::string::npos);
  EXPECT_NE(data_files[0].second.find("[field] keepouts"), std::string::npos);

  const RobotConfig cfg = ParseFile();
  ASSERT_TRUE(cfg.field.has_value());
  EXPECT_DOUBLE_EQ(cfg.field->length_m, 16.0);
  EXPECT_DOUBLE_EQ(cfg.field->width_m, 8.0);
  EXPECT_EQ(cfg.field->keepouts_path, expected_base_path);
  ASSERT_EQ(cfg.field->keepouts.size(), 1u);
  EXPECT_EQ(cfg.field->keepouts[0].name, "base_pillar");

  // 2. Child `[field]` WITHOUT `keepouts` replaces base's whole `[field]`,
  //    clearing base's keepouts (and not requiring base's keepouts file!).
  std::filesystem::remove(dir_ / "base" / "fields" / "base_keepouts.toml");
  Write("robot.toml", R"(
include = "base/robot.toml"
[field]
length_m = 10.0
width_m = 5.0
)");
  data_files.clear();
  (void)ResolveRobotConfig(Robot(), detail::ParseTomlFile,
                           [&](const std::string& p, const std::string& label) {
                             data_files.emplace_back(p, label);
                           });
  EXPECT_TRUE(data_files.empty());
  const RobotConfig cleared_cfg = ParseFile();
  ASSERT_TRUE(cleared_cfg.field.has_value());
  EXPECT_EQ(*cleared_cfg.field, (FieldConfig{10.0, 5.0}));

  // 3. Child `[field]` WITH `keepouts` overrides base's `[field]` and rebases
  //    against robot.toml.
  Write("override_keepouts.toml", R"(
[[keepout]]
name = "child_poly"
kind = "polygon"
vertices = [[1.0, 1.0], [2.0, 1.0], [1.5, 2.0]]
)");
  Write("robot.toml", R"(
include = "base/robot.toml"
[field]
length_m = 12.0
width_m = 6.0
keepouts = "override_keepouts.toml"
)");
  const RobotConfig overridden_cfg = ParseFile();
  ASSERT_TRUE(overridden_cfg.field.has_value());
  EXPECT_DOUBLE_EQ(overridden_cfg.field->length_m, 12.0);
  EXPECT_DOUBLE_EQ(overridden_cfg.field->width_m, 6.0);
  ASSERT_EQ(overridden_cfg.field->keepouts.size(), 1u);
  EXPECT_EQ(overridden_cfg.field->keepouts[0].name, "child_poly");
  EXPECT_EQ(overridden_cfg.field->keepouts[0].kind, FieldKeepoutKind::kPolygon);

  // 4. ParseRobotConfigString loads keepouts from a valid path and fails
  //    closed on missing path.
  const std::string override_abs =
      (dir_ / "override_keepouts.toml").generic_string();
  const RobotConfig from_string = Parse(
      "[field]\nlength_m = 12.0\n"
      "width_m = 6.0\nkeepouts = \"" +
      override_abs + "\"\n");
  ASSERT_TRUE(from_string.field.has_value());
  ASSERT_EQ(from_string.field->keepouts.size(), 1u);
  EXPECT_EQ(from_string.field->keepouts[0].name, "child_poly");

  ExpectRejectedNaming(
      "[field]\nlength_m = 12.0\nwidth_m = 6.0\nkeepouts = \"missing.toml\"\n",
      {"config: [field] keepouts", "missing.toml"});
}

// REQ-DEV-51: `[field] keepouts` refuses non-strings, empty strings, NUL
// bytes, non-.toml paths, missing files, invalid keepout contents, and still
// refuses any unknown key in `[field]`.
TEST_F(ManifestTest, FieldKeepoutsRefusalsNameFileAndKey) {
  Write("bad_keepouts.toml",
        "[[keepout]]\nname = \"x\"\nkind = \"box\"\n"
        "x_m = 1\ny_m = 1\nlength_m = -1\nwidth_m = 1\n");
  ExpectOverlayRefusals({
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = \"\"\n",
       nullptr,
       {"robot.toml", "[field]", "keepouts"}},
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = 123\n",
       nullptr,
       {"robot.toml", "[field]", "keepouts"}},
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = "
       "\"a\\u0000b.toml\"\n",
       nullptr,
       {"robot.toml", "[field]", "keepouts", "NUL"}},
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = \"walls.json\"\n",
       nullptr,
       {"robot.toml", "[field]", "keepouts", ".toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = \"missing.toml\"\n",
       nullptr,
       {"robot.toml", "[field] keepouts", "missing.toml"}},
      {"include = \"base.toml\"\n",
       "[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = \"missing.toml\"\n",
       {"base.toml", "[field] keepouts", "missing.toml"}},
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = "
       "\"bad_keepouts.toml\"\n",
       nullptr,
       {"bad_keepouts.toml", "length_m"}},
      // Unknown keys in [field] remain refused even with keepouts allowed.
      {"[field]\nlength_m = 10.0\nwidth_m = 5.0\nkeepouts = "
       "\"bad_keepouts.toml\"\n"
       "extra_key = 1\n",
       nullptr,
       {"robot.toml", "[field]", "'extra_key'"}},
  });
}

}  // namespace
}  // namespace talos::config
