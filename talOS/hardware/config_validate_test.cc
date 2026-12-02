#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"

namespace talos::hardware {
namespace {

// A configuration that arrives in a datagram is decoded and then validated
// (ConfigAssembler, Gateway::Reconfigure), not parsed: the decoder refuses a
// non-finite status_hz and otherwise reads it unchecked, so Validate's own
// (0, 1000] check, which config load's parser shadows, is what refuses a
// finite rate past it. Each such rate decodes, and IsValid and Validate
// refuse it naming the key; the edge, 1000, is accepted.
// REQ-CONTRACT-17
TEST(ConfigValidate, DecodedStatusRateOutsideItsRangeIsRefused) {
  Config edge;
  edge.status_hz = 1000;
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(SerializeConfig(edge), decoded));
  EXPECT_TRUE(IsValid(decoded));
  EXPECT_NO_THROW(Validate(decoded));
  for (const double status_hz :
       {std::nextafter(1000.0, 2000.0), 1e9, 0.0, -0.0, -200.0}) {
    SCOPED_TRACE(status_hz);
    Config config;
    config.status_hz = status_hz;
    ASSERT_TRUE(DeserializeConfig(SerializeConfig(config), decoded));
    EXPECT_FALSE(IsValid(decoded));
    EXPECT_EQ(TryConfigurationId(decoded), 0u);
    try {
      Validate(decoded);
      ADD_FAILURE() << "status_hz " << status_hz << " validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("status_hz"), std::string::npos) << what;
    }
  }
  for (const double status_hz : {std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity()}) {
    Config config;
    config.status_hz = status_hz;
    EXPECT_FALSE(DeserializeConfig(SerializeConfig(config), decoded))
        << status_hz;
  }
}

}  // namespace
}  // namespace talos::hardware
