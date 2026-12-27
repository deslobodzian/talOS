#include "talOS/node/params.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using testing::Sim;

constexpr std::string_view kConfig = R"(
[robot]
period_us = 10000
command_timeout_us = 250000

[subsystems.shoulder]
finite_ok = -3.25
zero_val = 0.0
neg_val = -1.5
pos_val = 4.5
in_range_val = 0.75
out_of_range_val = 1.5
pos_int = 7
zero_int = 0
neg_int = -2
slot_zero = 0
slot_two = 2
slot_neg = -1
slot_high = 3
label = "arm"
empty_label = ""
dwell_us = 25000
neg_us = -10
huge_us = 9223372036854776

[subsystems.shoulder.nested]
k_p = 12.5
pid_slot = 1

[subsystems.shoulder.nested.deep]
scale = -2.0
)";

template <class Fn>
void ExpectInvalidArgumentNaming(Fn&& fn,
                                 std::initializer_list<const char*> parts) {
  try {
    fn();
    FAIL() << "expected std::invalid_argument";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    for (const char* part : parts) {
      EXPECT_NE(what.find(part), std::string::npos) << part << " in " << what;
    }
  }
}

// REQ-DEV-03, REQ-CONTRACT-18: free validated readers accept valid values,
// apply fallbacks, reject invalid values/fallbacks fail-closed, and register
// every read key with --describe.
TEST(NodeParams, FreeFunctionsValidateValuesAndFallbacks) {
  struct Probe {
    explicit Probe(Node& node) {
      EXPECT_DOUBLE_EQ(ReadFinite(node, "finite_ok"), -3.25);
      EXPECT_DOUBLE_EQ(ReadFinite(node, "missing_finite", 1.25), 1.25);
      ExpectInvalidArgumentNaming(
          [&] {
            (void)ReadFinite(node, "missing_nan",
                             std::numeric_limits<double>::quiet_NaN());
          },
          {"shoulder", "missing_nan", "must be finite",
           "[subsystems.shoulder]"});

      EXPECT_DOUBLE_EQ(ReadPositive(node, "pos_val"), 4.5);
      EXPECT_DOUBLE_EQ(ReadPositive(node, "missing_pos", 2.0), 2.0);
      ExpectInvalidArgumentNaming([&] { (void)ReadPositive(node, "zero_val"); },
                                  {"shoulder", "zero_val", "must be > 0"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadPositive(node, "neg_val", 1.0); },
          {"shoulder", "neg_val", "must be > 0"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadPositive(node, "missing_bad_pos", 0.0); },
          {"shoulder", "missing_bad_pos", "must be > 0"});

      EXPECT_DOUBLE_EQ(ReadNonNegative(node, "zero_val"), 0.0);
      EXPECT_DOUBLE_EQ(ReadNonNegative(node, "pos_val", 1.0), 4.5);
      EXPECT_DOUBLE_EQ(ReadNonNegative(node, "missing_nonneg", 0.0), 0.0);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonNegative(node, "neg_val", 0.0); },
          {"shoulder", "neg_val", "must be >= 0"});

      EXPECT_DOUBLE_EQ(ReadNonZero(node, "neg_val"), -1.5);
      EXPECT_DOUBLE_EQ(ReadNonZero(node, "pos_val", 1.0), 4.5);
      EXPECT_DOUBLE_EQ(ReadNonZero(node, "missing_nonzero", -0.5), -0.5);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonZero(node, "zero_val", 1.0); },
          {"shoulder", "zero_val", "must be nonzero"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonZero(node, "missing_zero_fb", 0.0); },
          {"shoulder", "missing_zero_fb", "must be nonzero"});

      EXPECT_DOUBLE_EQ(ReadInRange(node, "in_range_val", 0.0, 1.0), 0.75);
      EXPECT_DOUBLE_EQ(ReadInRange(node, "missing_range", 0.0, 1.0, 0.5), 0.5);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadInRange(node, "out_of_range_val", 0.0, 1.0, 0.5); },
          {"shoulder", "out_of_range_val", "must be within"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadInRange(node, "in_range_val", 2.0, 1.0, 0.5); },
          {"shoulder", "in_range_val", "invalid range bounds"});

      EXPECT_EQ(ReadOptionalFinite(node, "finite_ok"), std::optional{-3.25});
      EXPECT_EQ(ReadOptionalFinite(node, "missing_opt"), std::nullopt);
      EXPECT_EQ(ReadOptionalPositive(node, "pos_val"), std::optional{4.5});
      EXPECT_EQ(ReadOptionalPositive(node, "missing_opt_pos"), std::nullopt);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadOptionalPositive(node, "zero_val"); },
          {"shoulder", "zero_val", "must be > 0"});

      EXPECT_EQ(ReadPositiveInt(node, "pos_int"), 7);
      EXPECT_EQ(ReadPositiveInt(node, "missing_pos_int", 3), 3);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadPositiveInt(node, "zero_int", 1); },
          {"shoulder", "zero_int", "must be > 0"});

      EXPECT_EQ(ReadNonNegativeInt(node, "zero_int"), 0);
      EXPECT_EQ(ReadNonNegativeInt(node, "missing_nonneg_int", 0), 0);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonNegativeInt(node, "neg_int", 0); },
          {"shoulder", "neg_int", "must be >= 0"});

      EXPECT_EQ(ReadBoundedInt(node, "pos_int", 1, 10), 7);
      EXPECT_EQ(ReadBoundedInt(node, "missing_bounded", 1, 10, 4), 4);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadBoundedInt(node, "pos_int", 1, 5, 2); },
          {"shoulder", "pos_int", "must be within [1, 5]"});

      EXPECT_EQ(ReadSlot(node, "slot_zero"), 0);
      EXPECT_EQ(ReadSlot(node, "slot_two", 0), 2);
      EXPECT_EQ(ReadSlot(node, "missing_slot", 1), 1);
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadSlot(node, "slot_neg", 0); },
          {"shoulder", "slot_neg", "must be 0, 1, or 2"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadSlot(node, "slot_high", 0); },
          {"shoulder", "slot_high", "must be 0, 1, or 2"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadSlot(node, "missing_bad_slot", 3); },
          {"shoulder", "missing_bad_slot", "must be 0, 1, or 2"});

      EXPECT_EQ(ReadNonEmptyString(node, "label"), "arm");
      EXPECT_EQ(ReadNonEmptyString(node, "missing_label", "fallback"),
                "fallback");
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonEmptyString(node, "empty_label", "fallback"); },
          {"shoulder", "empty_label", "must not be empty"});
      ExpectInvalidArgumentNaming(
          [&] { (void)ReadNonEmptyString(node, "missing_empty_fb", ""); },
          {"shoulder", "missing_empty_fb", "must not be empty"});

      EXPECT_EQ(ReadMicros(node, "dwell_us"), 25ms);
      EXPECT_EQ(ReadMicros(node, "missing_us", 5000), 5ms);
      ExpectInvalidArgumentNaming([&] { (void)ReadMicros(node, "neg_us", 0); },
                                  {"shoulder", "neg_us", "must be >= 0"});
      ExpectInvalidArgumentNaming([&] { (void)ReadMicros(node, "huge_us", 0); },
                                  {"shoulder", "huge_us", "is out of range"});

      const auto& reads = detail::NodeAccess::params_read(node);
      auto has_read = [&](std::string_view key) {
        for (const auto& r : reads) {
          if (r.subsystem == "shoulder" && r.key == key) return true;
        }
        return false;
      };
      EXPECT_TRUE(has_read("finite_ok"));
      EXPECT_TRUE(has_read("slot_two"));
      EXPECT_TRUE(has_read("missing_slot"));
    }
  };

  auto sim = Sim::FromToml(kConfig);
  sim.add<Probe>("shoulder");
}

// REQ-DEV-03, REQ-CONTRACT-18: scoped Params normalizes prefixes, nests
// sections cleanly, and records full dotted keys for --describe.
TEST(NodeParams, ScopedParamsAndSections) {
  struct Probe {
    explicit Probe(Node& node) {
      const Params root(node);
      EXPECT_DOUBLE_EQ(root.finite("finite_ok"), -3.25);
      EXPECT_EQ(root.slot("slot_two"), 2);

      const Params nested(node, "nested.");
      EXPECT_EQ(nested.key("k_p"), "nested.k_p");
      EXPECT_DOUBLE_EQ(nested.positive("k_p", 1.0), 12.5);
      EXPECT_EQ(nested.slot("pid_slot", 0), 1);

      const Params deep = root.section("nested").section("deep");
      EXPECT_EQ(deep.key("scale"), "nested.deep.scale");
      EXPECT_DOUBLE_EQ(deep.non_zero("scale", 1.0), -2.0);
      ExpectInvalidArgumentNaming([&] { deep.fail("scale", "is bad"); },
                                  {"shoulder", "nested.deep.scale", "is bad"});

      const auto& reads = detail::NodeAccess::params_read(node);
      auto has_read = [&](std::string_view key) {
        for (const auto& r : reads) {
          if (r.subsystem == "shoulder" && r.key == key) return true;
        }
        return false;
      };
      EXPECT_TRUE(has_read("nested.k_p"));
      EXPECT_TRUE(has_read("nested.pid_slot"));
      EXPECT_TRUE(has_read("nested.deep.scale"));
    }
  };

  auto sim = Sim::FromToml(kConfig);
  sim.add<Probe>("shoulder");
}

}  // namespace
}  // namespace talos
