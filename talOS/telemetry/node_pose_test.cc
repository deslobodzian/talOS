#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "geometry/geometry_generated.h"
#include "schema_test/shapes_generated.h"
#include "sim/sim_generated.h"
#include "sim/topics.h"
#include "talOS/node/access.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/node.h"
#include "talOS/telemetry/node_test_support.h"

// matrix: n/a 1, 3, 9, 12 (pose extraction tests; node matrix in node_test.cc)

namespace talos::telemetry {
namespace {

using namespace std::chrono_literals;
using test_support::DecodeChannels;
using test_support::DictionaryMap;
using test_support::EstimatorNode;
using test_support::ExpectZeroChassis;
using test_support::LatestFrame;
using test_support::ShapesNode;
using test_support::Sub;
using test_support::TelemetryToml;
using testing::Sim;
using testing::ThrowsContaining;

TEST(TelemetryTest, PoseTopicExtraction) {
  Sim sim = Sim::FromToml(TelemetryToml(
      {.pose_topic = "/pose_estimator/state",
       .subsystems = {Sub("pose_estimator", "//estimator:node", "m")}}));
  auto& estimator = sim.add<EstimatorNode>("pose_estimator");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const auto dict = DictionaryMap(telemetry);
  ASSERT_TRUE(dict.contains("pose/valid"));

  ::geometry::PoseEstimate estimate{
      0,
      ::geometry::Pose2d{3.25, 1.5, 0.75},
      ::geometry::Twist2d{0.0, 0.0, 0.0},
      true,
      true,
      0,
      0,
  };
  estimator.pose_.send(estimate);

  sim.step(20ms);

  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  ASSERT_NE(frame->chassis(), nullptr);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 3.25);
  EXPECT_DOUBLE_EQ(frame->chassis()->y(), 1.5);
  EXPECT_DOUBLE_EQ(frame->chassis()->yaw(), 0.75);

  const auto channels = DecodeChannels(telemetry, frame);
  EXPECT_DOUBLE_EQ(channels.at("pose/valid"), 1.0);

  // Send invalid pose
  estimate = ::geometry::PoseEstimate{
      0,
      ::geometry::Pose2d{3.25, 1.5, 0.75},
      ::geometry::Twist2d{0.0, 0.0, 0.0},
      false,
      true,
      0,
      0,
  };
  estimator.pose_.send(estimate);
  sim.step(20ms);

  const auto invalid_frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(invalid_frame, nullptr);
  EXPECT_DOUBLE_EQ(invalid_frame->chassis()->x(), 0.0);
  EXPECT_DOUBLE_EQ(invalid_frame->chassis()->y(), 0.0);
  EXPECT_DOUBLE_EQ(invalid_frame->chassis()->yaw(), 0.0);
  const auto invalid_channels = DecodeChannels(telemetry, invalid_frame);
  EXPECT_DOUBLE_EQ(invalid_channels.at("pose/valid"), 0.0);
}

TEST(TelemetryTest, PoseTopicMissingErrors) {
  Sim sim1 =
      Sim::FromToml(TelemetryToml({.pose_topic = "/absent/state",
                                   .subsystems = {Sub("demo", "", "m_demo")}}));
  EXPECT_THROW(sim1.add<Telemetry>("telemetry"), std::invalid_argument);

  Sim sim2 = Sim::FromToml(
      TelemetryToml({.pose_topic = "/demo/state",
                     .subsystems = {Sub("demo", "//demo:node", "m")}}));
  sim2.add<ShapesNode>("demo");
  EXPECT_THROW(sim2.add<Telemetry>("telemetry"), std::invalid_argument);
}

TEST(TelemetryTest, AllSourcesStaleEmitsOneClearingFrameThenResumes) {
  Sim sim = Sim::FromToml(TelemetryToml(
      {.pose_topic = "/pose_estimator/state",
       .subsystems = {Sub("pose_estimator", "//estimator:node", "m_est"),
                      Sub("demo", "//demo:node", "m_demo")},
       .telemetry_keys = "stale_timeout_us = 50000\n"}));
  auto& estimator = sim.add<EstimatorNode>("pose_estimator");
  auto& shapes = sim.add<ShapesNode>("demo");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  ::geometry::PoseEstimate estimate{
      0,
      ::geometry::Pose2d{2.0, 3.0, 1.0},
      ::geometry::Twist2d{0.0, 0.0, 0.0},
      true,
      true,
      0,
      0,
  };
  estimator.pose_.send(estimate);
  sim.step(40ms);

  auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 2.0);
  auto channels = DecodeChannels(telemetry, frame);
  EXPECT_DOUBLE_EQ(channels.at("pose/valid"), 1.0);
  const auto fresh_sequence = frame->sequence_id();

  // Advance time past stale_timeout_us (50ms) without sending new pose
  sim.step(100ms);
  // The last fresh source becoming stale emits one clearing frame, even when
  // there is no other source left to trigger normal publication.
  frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  const auto stale_sequence = frame->sequence_id();
  EXPECT_EQ(stale_sequence, fresh_sequence + 1);
  ExpectZeroChassis(frame.get());
  // Every other channel is absent: a keyframe carries only pose/valid.
  const auto cleared = DecodeChannels(telemetry, frame);
  ASSERT_EQ(cleared.size(), 1u);
  EXPECT_DOUBLE_EQ(cleared.at("pose/valid"), 0.0);
  sim.step(100ms);
  frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  EXPECT_EQ(frame->sequence_id(), stale_sequence);

  // Publish arrays on demo node so telemetry produces a new frame while pose is
  // stale
  schema_test::Arrays arrays{};
  shapes.arrays_.send(arrays);
  sim.step(20ms);

  frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  EXPECT_GT(frame->sequence_id(), stale_sequence);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->y(), 0.0);
  EXPECT_DOUBLE_EQ(frame->chassis()->yaw(), 0.0);
  channels = DecodeChannels(telemetry, frame);
  EXPECT_DOUBLE_EQ(channels.at("pose/valid"), 0.0);
  // Pose estimator channels are absent (not carried) when stale
  EXPECT_FALSE(channels.contains("pose_estimator/state/twist/vx_mps"));
}

// Builds a minimal verified reflection schema containing `geometry.Pose2d`
// (at object index 0) and `pose_test.Estimate` (at object index 1, sorted by
// name for FlatBuffers LookupByKey) with configurable pose field type and
// optional `valid` offset.
std::string CraftPoseSchema(reflection::BaseType pose_field_type,
                            std::uint16_t pose_field_bytes, bool include_valid,
                            std::uint16_t valid_offset) {
  flatbuffers::FlatBufferBuilder fbb;

  auto make_field = [&](const char* name, reflection::BaseType base,
                        std::int32_t obj_index, std::uint16_t id,
                        std::uint16_t offset) {
    const auto type =
        reflection::CreateType(fbb, base, reflection::BaseType::None, obj_index,
                               /*fixed_length=*/0, /*base_size=*/1,
                               /*element_size=*/1);
    return reflection::CreateFieldDirect(fbb, name, type, id, offset);
  };

  std::vector<flatbuffers::Offset<reflection::Field>> pose_fields;
  pose_fields.push_back(make_field("x_m", pose_field_type, -1, 0, 0));
  pose_fields.push_back(
      make_field("y_m", pose_field_type, -1, 1, pose_field_bytes));
  pose_fields.push_back(
      make_field("yaw_rad", pose_field_type, -1, 2,
                 static_cast<std::uint16_t>(pose_field_bytes * 2)));
  const auto pose_obj = reflection::CreateObjectDirect(
      fbb, "geometry.Pose2d", &pose_fields, /*is_struct=*/true,
      /*minalign=*/pose_field_bytes,
      /*bytesize=*/pose_field_bytes * 3);

  std::vector<flatbuffers::Offset<reflection::Field>> est_fields;
  est_fields.push_back(
      make_field("pose", reflection::BaseType::Obj, /*obj_index=*/0, 0, 0));
  if (include_valid) {
    est_fields.push_back(
        make_field("valid", reflection::BaseType::Bool, -1, 1, valid_offset));
  }
  const std::int32_t est_bytes =
      include_valid
          ? std::max<std::int32_t>(pose_field_bytes * 3, valid_offset + 1)
          : pose_field_bytes * 3;
  const auto est_obj = reflection::CreateObjectDirect(
      fbb, "pose_test.Estimate", &est_fields, /*is_struct=*/true,
      /*minalign=*/pose_field_bytes, /*bytesize=*/est_bytes);

  std::vector<flatbuffers::Offset<reflection::Object>> objects{pose_obj,
                                                               est_obj};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return {reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
}

class FloatPoseTopicNode {
 public:
  explicit FloatPoseTopicNode(talos::Node& node) {
    using talos::detail::NodeAccess;
    const std::string bfbs =
        CraftPoseSchema(reflection::BaseType::Float, sizeof(float), false, 0);
    NodeAccess::add_publisher(
        node, "/pose_estimator/state", 24, 8,
        talos::schema::Identity{"pose_test.Estimate", 111, bfbs});
  }
};

class TruncatedPoseTopicNode {
 public:
  explicit TruncatedPoseTopicNode(talos::Node& node) {
    using talos::detail::NodeAccess;
    NodeAccess::add_publisher(node, "/pose_estimator/state", 16, 8,
                              talos::schema::Of<::geometry::PoseEstimate>());
  }
};

class OutOfBoundsValidPoseTopicNode {
 public:
  explicit OutOfBoundsValidPoseTopicNode(talos::Node& node) {
    using talos::detail::NodeAccess;
    const std::string bfbs =
        CraftPoseSchema(reflection::BaseType::Double, sizeof(double), true, 24);
    NodeAccess::add_publisher(
        node, "/pose_estimator/state", 24, 8,
        talos::schema::Identity{"pose_test.Estimate", 222, bfbs});
  }
};

// REQ-OPS-22: SetupPoseExtraction must verify field base types (Double for
// x_m/y_m/yaw_rad, Bool for valid) and message_bytes bounds before recording
// offsets read by memcpy in update().
TEST(TelemetryTest, PoseExtractionRefusesWrongTypesAndOutOfBoundsOffsets) {
  const std::string kConfig = TelemetryToml(
      {.pose_topic = "/pose_estimator/state",
       .subsystems = {Sub("pose_estimator", "//pose_estimator:node", "m")}});

  // 1. Float fields inside geometry.Pose2d instead of Double.
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<FloatPoseTopicNode>("pose_estimator");
    EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
  }

  // 2. Valid Double fields, but declared message_bytes truncates yaw_rad.
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<TruncatedPoseTopicNode>("pose_estimator");
    EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
  }

  // 3. Valid Double geometry.Pose2d fits in 24 bytes, but Bool `valid` sits at
  // offset 24 (past message_bytes = 24).
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<OutOfBoundsValidPoseTopicNode>("pose_estimator");
    EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
  }
}

// Publishes `/pose_estimator/state` with a verified reflection.Schema whose
// `objects` vector is empty (0 objects) or omitted.
class EmptyObjectsPoseTopicNode {
 public:
  explicit EmptyObjectsPoseTopicNode(talos::Node& node) {
    flatbuffers::FlatBufferBuilder fbb;
    std::vector<flatbuffers::Offset<reflection::Object>> objects;
    std::vector<flatbuffers::Offset<reflection::Enum>> enums;
    reflection::FinishSchemaBuffer(
        fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
    talos::detail::NodeAccess::add_publisher(
        node, "/pose_estimator/state", 24, 8,
        talos::schema::Identity{"pose_test.EmptySchema", 333, bfbs});
  }
};

class OmittedObjectsPoseTopicNode {
 public:
  explicit OmittedObjectsPoseTopicNode(talos::Node& node) {
    flatbuffers::FlatBufferBuilder fbb;
    const auto start = fbb.StartTable();
    const flatbuffers::Offset<reflection::Schema> empty{fbb.EndTable(start)};
    reflection::FinishSchemaBuffer(fbb, empty);
    const std::string bfbs{
        reinterpret_cast<const char*>(fbb.GetBufferPointer()), fbb.GetSize()};
    talos::detail::NodeAccess::add_publisher(
        node, "/pose_estimator/state", 24, 8,
        talos::schema::Identity{"pose_test.OmittedObjects", 334, bfbs});
  }
};

// REQ-OPS-22, REQ-CONTRACT-20: a schema with empty or omitted `objects()` must
// be refused with std::invalid_argument naming the schema and/or pose topic,
// never dereferenced.
TEST(TelemetryTest, PoseExtractionRefusesSchemaWithEmptyOrOmittedObjects) {
  const std::string kConfig = TelemetryToml(
      {.pose_topic = "/pose_estimator/state",
       .subsystems = {Sub("pose_estimator", "//pose_estimator:node")}});
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<EmptyObjectsPoseTopicNode>("pose_estimator");
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); },
        {"pose_test.EmptySchema", "/pose_estimator/state"}));
  }
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<OmittedObjectsPoseTopicNode>("pose_estimator");
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<Telemetry>("telemetry"); }, "/pose_estimator/state"));
  }
}

class ChassisPoseNode {
 public:
  explicit ChassisPoseNode(talos::Node& node)
      : pose_{node.publish<::sim::ChassisPose>(::sim::topics::kChassis)} {}

  talos::Publisher<::sim::ChassisPose> pose_;
};

// REQ-DEV-56: Telemetry extracts full 6-DoF chassis pose from top-level
// (x_m, y_m, z_m, roll_rad, pitch_rad, yaw_rad) fields on `/sim/state/chassis`,
// guards finiteness across all 6 axes, and performs zero heap allocations in
// update().
TEST(TelemetryTest, SixDofChassisPoseExtractsAllAxesGuardsFinitenessNoAlloc) {
  Sim sim = Sim::FromToml(
      TelemetryToml({.pose_topic = "/sim/state/chassis",
                     .subsystems = {Sub("sim_node", "//sim_node:node")}}));
  auto& pub = sim.add<ChassisPoseNode>("sim_node");
  auto& telemetry = sim.add<Telemetry>("telemetry");

  const ::sim::ChassisPose sample{100'000, 4.25, 2.5,  0.18, 0.09, -0.12, 1.35,
                                  1.1,     -0.2, 0.05, 0.3,  -0.4, 0.7};
  pub.pose_.send(sample);
  sim.step(20ms);

  const auto frame = LatestFrame(sim, "/talos/telemetry");
  ASSERT_NE(frame, nullptr);
  ASSERT_NE(frame->chassis(), nullptr);
  EXPECT_DOUBLE_EQ(frame->chassis()->x(), 4.25);
  EXPECT_DOUBLE_EQ(frame->chassis()->y(), 2.5);
  EXPECT_DOUBLE_EQ(frame->chassis()->z(), 0.18);
  EXPECT_DOUBLE_EQ(frame->chassis()->roll(), 0.09);
  EXPECT_DOUBLE_EQ(frame->chassis()->pitch(), -0.12);
  EXPECT_DOUBLE_EQ(frame->chassis()->yaw(), 1.35);
  EXPECT_DOUBLE_EQ(DecodeChannels(telemetry, frame).at("pose/valid"), 1.0);

  // Non-finite z_m, roll_rad, or pitch_rad invalidates pose/valid and zeroes
  // every axis of Frame.chassis.
  for (int axis = 0; axis < 3; ++axis) {
    SCOPED_TRACE(axis);
    ::sim::ChassisPose bad{
        200'000,
        4.25,
        2.5,
        axis == 0 ? std::numeric_limits<double>::quiet_NaN() : 0.18,
        axis == 1 ? std::numeric_limits<double>::infinity() : 0.09,
        axis == 2 ? -std::numeric_limits<double>::infinity() : -0.12,
        1.35,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0};
    pub.pose_.send(bad);
    sim.step(20ms);
    const auto bad_frame = LatestFrame(sim, "/talos/telemetry");
    ExpectZeroChassis(bad_frame.get());
    EXPECT_DOUBLE_EQ(DecodeChannels(telemetry, bad_frame).at("pose/valid"),
                     0.0);
  }

  // Zero allocation in steady-state update() with 6-DoF pose extraction.
  if (talos::testing::AllocationProbe::Unsupported().empty()) {
    pub.pose_.send(sample);
    sim.step(1050ms);  // warm through sequence 100 dictionary resend
    talos::testing::AllocationProbe probe;
    probe.start();
    for (int i = 0; i < 20; ++i) {
      pub.pose_.send(sample);
      sim.step(10ms);
    }
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

std::string CraftHybridPoseSchema(reflection::BaseType z_type,
                                  std::uint16_t z_offset,
                                  std::int32_t est_bytes) {
  flatbuffers::FlatBufferBuilder fbb;
  auto make_field = [&](const char* name, reflection::BaseType base,
                        std::int32_t obj_index, std::uint16_t id,
                        std::uint16_t offset) {
    const auto type = reflection::CreateType(
        fbb, base, reflection::BaseType::None, obj_index, 0, 1, 1);
    return reflection::CreateFieldDirect(fbb, name, type, id, offset);
  };
  std::vector<flatbuffers::Offset<reflection::Field>> pose_fields{
      make_field("x_m", reflection::BaseType::Double, -1, 0, 0),
      make_field("y_m", reflection::BaseType::Double, -1, 1, 8),
      make_field("yaw_rad", reflection::BaseType::Double, -1, 2, 16),
  };
  const auto pose_obj = reflection::CreateObjectDirect(
      fbb, "geometry.Pose2d", &pose_fields, true, 8, 24);
  std::vector<flatbuffers::Offset<reflection::Field>> est_fields{
      make_field("pose", reflection::BaseType::Obj, 0, 0, 0),
      make_field("z_m", z_type, -1, 1, z_offset),
  };
  const auto est_obj = reflection::CreateObjectDirect(
      fbb, "pose_test.Hybrid", &est_fields, true, 8, est_bytes);
  std::vector<flatbuffers::Offset<reflection::Object>> objects{pose_obj,
                                                               est_obj};
  std::vector<flatbuffers::Offset<reflection::Enum>> enums;
  reflection::FinishSchemaBuffer(
      fbb, reflection::CreateSchemaDirect(fbb, &objects, &enums));
  return std::string{reinterpret_cast<const char*>(fbb.GetBufferPointer()),
                     fbb.GetSize()};
}

template <reflection::BaseType ZType, std::uint16_t ZOffset>
class HybridPoseNode {
 public:
  explicit HybridPoseNode(talos::Node& node)
      : bfbs_{CraftHybridPoseSchema(ZType, ZOffset, 32)} {
    talos::detail::NodeAccess::add_publisher(
        node, "/crafted/state", 32, 8,
        talos::schema::Identity{"pose_test.Hybrid", 4242, bfbs_});
  }

 private:
  std::string bfbs_;
};

// REQ-DEV-56: SetupPoseExtraction accepts optional 3D double fields (z_m,
// roll_rad, pitch_rad) alongside a nested geometry.Pose2d, defaults absent 3D
// axes to 0, and fails closed when an optional 3D field has the wrong type or
// exceeds message_bytes.
TEST(TelemetryTest, SixDofOptionalFieldsValidateTypeAndBounds) {
  const std::string kConfig =
      TelemetryToml({.pose_topic = "/crafted/state",
                     .subsystems = {Sub("crafted", "//crafted:node")}});

  // Wrong type (float instead of double) for z_m is refused.
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<HybridPoseNode<reflection::BaseType::Float, 24>>("crafted");
    EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
  }
  // Out-of-bounds offset for z_m is refused.
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<HybridPoseNode<reflection::BaseType::Double, 28>>("crafted");
    EXPECT_THROW(sim.add<Telemetry>("telemetry"), std::invalid_argument);
  }
  // Valid hybrid schema (Pose2d + z_m, without roll_rad/pitch_rad) constructs.
  {
    Sim sim = Sim::FromToml(kConfig);
    sim.add<HybridPoseNode<reflection::BaseType::Double, 24>>("crafted");
    EXPECT_NO_THROW(sim.add<Telemetry>("telemetry"));
  }
}

}  // namespace
}  // namespace talos::telemetry
