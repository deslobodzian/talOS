// `.path.json` schema versions: a version 1 file measures from the Blue corner,
// so it is refused rather than read in the centre-origin field frame.

#include <gtest/gtest.h>

#include <string>

#include "frc/trajectory/spatial_path.h"

namespace frc::trajectory {
namespace {

std::string DocOfVersion(int version) {
  return R"({"version":)" + std::to_string(version) +
         R"(,"waypoints":[{"x_m":0,"y_m":0,"yaw_rad":0},)"
         R"({"x_m":2,"y_m":0,"yaw_rad":0}]})";
}

// Read as version 2, a version 1 file would drive half a field away.
// REQ-DEV-13
TEST(SpatialPathVersionTest, RefusesVersion1NamingTheConverter) {
  ASSERT_TRUE(ParseSpatialPath(DocOfVersion(2), "new.path.json"));

  const SpatialPathLoadResult blue_corner =
      ParseSpatialPath(DocOfVersion(1), "old.path.json");
  EXPECT_FALSE(blue_corner);
  EXPECT_TRUE(blue_corner.path.empty());
  EXPECT_NE(blue_corner.error.find("convert_path_to_field_centre.py"),
            std::string::npos)
      << blue_corner.error;
}

}  // namespace
}  // namespace frc::trajectory
