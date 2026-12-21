// Unit tests for talOS/rtms_udp .bfbs TimestampPatchPlan compiler and
// zero-allocation in-place rewriter (REQ-RT-06, REQ-CONTRACT-03).

#include "talOS/rtms_udp/timestamp_rewriter.h"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection_generated.h"
#include "geometry/geometry_descriptor.h"
#include "geometry/geometry_generated.h"
#include "rtms_udp/rtms_udp_message_descriptor.h"
#include "rtms_udp/rtms_udp_message_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/schema/identity.h"
#include "world/world_descriptor.h"
#include "world/world_generated.h"

namespace talos::rtms_udp {
namespace {

template <typename T>
std::span<std::byte> MutableBytes(T& obj) {
  return std::as_writable_bytes(std::span<T, 1>{&obj, 1});
}

std::vector<std::uint8_t> BuildSyntheticSchema(
    std::string_view root_name, bool root_is_struct, std::int32_t bytesize,
    reflection::BaseType time_base, std::string_view time_field_name,
    reflection::BaseType count_base, bool include_count_field,
    std::uint16_t max_elems) {
  flatbuffers::FlatBufferBuilder fbb;

  // Element struct (16 bytes): { last_seen_ns: time_base, value: uint }
  std::vector<flatbuffers::Offset<reflection::Field>> elem_fields;
  {
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(time_base);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString(time_field_name);
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_id(0);
    fb.add_offset(0);
    elem_fields.push_back(fb.Finish());
  }
  {
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(reflection::BaseType::UInt);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString("tag_id");
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_id(1);
    fb.add_offset(8);
    elem_fields.push_back(fb.Finish());
  }
  const auto elem_fvec = fbb.CreateVector(elem_fields);
  const auto elem_name = fbb.CreateString("synth.Entry");
  reflection::ObjectBuilder elem_ob(fbb);
  elem_ob.add_name(elem_name);
  elem_ob.add_fields(elem_fvec);
  elem_ob.add_is_struct(true);
  elem_ob.add_minalign(8);
  elem_ob.add_bytesize(16);
  const auto elem_obj = elem_ob.Finish();

  // Root struct: { sample_time_ns: time_base @ 0, [entry_count: count_base @
  // 8],
  //                entries: [synth.Entry : max_elems] @ 16 }
  std::vector<flatbuffers::Offset<reflection::Field>> root_fields;
  std::uint16_t fid = 0;
  {
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(time_base);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString("sample_time_ns");
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_id(fid++);
    fb.add_offset(0);
    root_fields.push_back(fb.Finish());
  }
  if (include_count_field) {
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(count_base);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString("entry_count");
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_id(fid++);
    fb.add_offset(8);
    root_fields.push_back(fb.Finish());
  }
  {
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(reflection::BaseType::Array);
    tb.add_element(reflection::BaseType::Obj);
    tb.add_index(0);  // synth.Entry
    tb.add_fixed_length(max_elems);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString("entries");
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_id(fid++);
    fb.add_offset(16);
    root_fields.push_back(fb.Finish());
  }
  const auto root_fvec = fbb.CreateVector(root_fields);
  const auto rname = fbb.CreateString(root_name);
  reflection::ObjectBuilder root_ob(fbb);
  root_ob.add_name(rname);
  root_ob.add_fields(root_fvec);
  root_ob.add_is_struct(root_is_struct);
  root_ob.add_minalign(8);
  root_ob.add_bytesize(bytesize);
  const auto root_obj = root_ob.Finish();

  const std::vector<flatbuffers::Offset<reflection::Object>> objs = {elem_obj,
                                                                     root_obj};
  const auto ovec = fbb.CreateVector(objs);
  const auto evec =
      fbb.CreateVector(std::vector<flatbuffers::Offset<reflection::Enum>>{});
  reflection::SchemaBuilder sb(fbb);
  sb.add_objects(ovec);
  sb.add_enums(evec);
  reflection::FinishSchemaBuffer(fbb, sb.Finish());
  return {fbb.GetBufferPointer(), fbb.GetBufferPointer() + fbb.GetSize()};
}

// REQ-RT-06: Compile & rewrite real talOS/msgs schemas + RtmsUdpStatus.
TEST(RtmsUdpTimestampRewriterTest, RealTalosMessagesSchemas) {
  constexpr std::int64_t kOffsetUs = 2'500;
  constexpr std::uint64_t kOffsetNs = 2'500'000ULL;

  // geometry.PoseObservation (64 B)
  {
    const auto plan = TimestampPatchPlan::Compile(
        Descriptor<geometry::PoseObservation>::kBfbs,
        Descriptor<geometry::PoseObservation>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(),
              sizeof(geometry::PoseObservation));
    EXPECT_FALSE(plan->empty());
    geometry::PoseObservation msg{};
    msg.mutate_sample_time_ns(10'000'000ULL);
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.sample_time_ns(), 10'000'000ULL + kOffsetNs);
  }

  // geometry.PoseEstimate (72 B)
  {
    const auto plan =
        TimestampPatchPlan::Compile(Descriptor<geometry::PoseEstimate>::kBfbs,
                                    Descriptor<geometry::PoseEstimate>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(), sizeof(geometry::PoseEstimate));
    geometry::PoseEstimate msg{};
    msg.mutate_sample_time_ns(50'000'000ULL);
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), -1'000));
    EXPECT_EQ(msg.sample_time_ns(), 49'000'000ULL);
  }

  // geometry.OdometrySample (56 B)
  {
    const auto plan = TimestampPatchPlan::Compile(
        Descriptor<geometry::OdometrySample>::kBfbs,
        Descriptor<geometry::OdometrySample>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(), sizeof(geometry::OdometrySample));
    geometry::OdometrySample msg{};
    msg.mutate_sample_time_ns(0);  // unset sentinel preserved
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.sample_time_ns(), 0u);
  }

  // world.Pose3d (112 B)
  {
    const auto plan = TimestampPatchPlan::Compile(
        Descriptor<world::Pose3d>::kBfbs, Descriptor<world::Pose3d>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(), sizeof(world::Pose3d));
    world::Pose3d msg{};
    msg.mutate_sample_time_ns(123'456'789ULL);
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.sample_time_ns(), 123'456'789ULL + kOffsetNs);
  }

  // world.ObjectDetectionFrame (1432 B)
  {
    const auto plan = TimestampPatchPlan::Compile(
        Descriptor<world::ObjectDetectionFrame>::kBfbs,
        Descriptor<world::ObjectDetectionFrame>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(),
              sizeof(world::ObjectDetectionFrame));
    EXPECT_TRUE(plan->array_plans().empty());
    world::ObjectDetectionFrame msg{};
    msg.mutate_sample_time_ns(77'000'000ULL);
    msg.mutate_detection_count(2);
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.sample_time_ns(), 77'000'000ULL + kOffsetNs);
  }

  // world.WorldState (2072 B): sample_time_ns +
  // objects[0..object_count-1].last_seen_ns
  {
    const auto plan =
        TimestampPatchPlan::Compile(Descriptor<world::WorldState>::kBfbs,
                                    Descriptor<world::WorldState>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(), sizeof(world::WorldState));
    ASSERT_EQ(plan->array_plans().size(), 1u);
    EXPECT_EQ(plan->array_plans()[0].max_elements, 32u);
    EXPECT_EQ(plan->array_plans()[0].count_field_bytes, 4u);
    EXPECT_FALSE(plan->array_plans()[0].count_is_signed);

    world::WorldState msg{};
    msg.mutate_sample_time_ns(10'000'000ULL);
    msg.mutate_object_count(2);
    msg.mutable_objects()->Mutate(
        0, world::WorldObject{20'000'000ULL, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                              world::ObjectClass::GamePiece,
                              world::TrackingState::Confirmed,
                              world::DepthSource::MonocularDepth});
    // Zero sentinel inside active slice must remain 0.
    msg.mutable_objects()->Mutate(
        1, world::WorldObject{0ULL, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                              world::ObjectClass::GamePiece,
                              world::TrackingState::Confirmed,
                              world::DepthSource::MonocularDepth});
    // Inactive slot [2] beyond object_count must remain untouched.
    msg.mutable_objects()->Mutate(
        2, world::WorldObject{99'000'000ULL, 3, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                              world::ObjectClass::GamePiece,
                              world::TrackingState::Empty,
                              world::DepthSource::None});

    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.sample_time_ns(), 10'000'000ULL + kOffsetNs);
    EXPECT_EQ(msg.objects()->Get(0)->last_seen_ns(), 20'000'000ULL + kOffsetNs);
    EXPECT_EQ(msg.objects()->Get(1)->last_seen_ns(), 0ULL);
    EXPECT_EQ(msg.objects()->Get(2)->last_seen_ns(), 99'000'000ULL);

    // Corrupt object_count > max_elements (32) clamps safely to 32.
    msg.mutate_object_count(999);
    msg.mutable_objects()->Mutate(
        31, world::WorldObject{50'000'000ULL, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               0, world::ObjectClass::Unknown,
                               world::TrackingState::Confirmed,
                               world::DepthSource::None});
    ASSERT_TRUE(plan->RewriteInPlace(MutableBytes(msg), kOffsetUs));
    EXPECT_EQ(msg.objects()->Get(31)->last_seen_ns(),
              50'000'000ULL + kOffsetNs);
  }

  // rtms_udp.RtmsUdpStatus (168 B): no *_ns fields -> empty plan, no-op true.
  {
    const auto plan = TimestampPatchPlan::Compile(
        Descriptor<::rtms_udp::RtmsUdpStatus>::kBfbs,
        Descriptor<::rtms_udp::RtmsUdpStatus>::kName);
    ASSERT_TRUE(plan.has_value());
    EXPECT_EQ(plan->expected_message_bytes(),
              sizeof(::rtms_udp::RtmsUdpStatus));
    EXPECT_TRUE(plan->empty());
    ::rtms_udp::RtmsUdpStatus status{};
    status.mutate_clock_offset_us(1234);
    EXPECT_TRUE(plan->RewriteInPlace(MutableBytes(status), 9999));
    EXPECT_EQ(status.clock_offset_us(), 1234);
  }
}

// Handles unaligned .bfbs input, signed/unsigned bounds clamping, negative
// signed counts, missing sibling count, and int64 *_ns fields.
TEST(RtmsUdpTimestampRewriterTest,
     UnalignedBfbsSignedCountsSentinelsAndClamping) {
  constexpr std::uint16_t kMaxElems = 4;
  constexpr std::int32_t kMsgBytes = 16 + kMaxElems * 16;

  // Signed Int64 timestamps + signed Int8 count.
  const auto bfbs_signed = BuildSyntheticSchema(
      "synth.SignedMsg", true, kMsgBytes, reflection::BaseType::Long,
      "last_seen_ns", reflection::BaseType::Byte, true, kMaxElems);

  // Copy into unaligned buffer (+1 byte offset).
  std::vector<std::uint8_t> unaligned(bfbs_signed.size() + 1);
  std::memcpy(unaligned.data() + 1, bfbs_signed.data(), bfbs_signed.size());
  std::string err;
  const auto plan_signed = TimestampPatchPlan::Compile(
      std::span<const std::uint8_t>{unaligned.data() + 1, bfbs_signed.size()},
      "synth.SignedMsg", &err);
  ASSERT_TRUE(plan_signed.has_value()) << err;
  ASSERT_EQ(plan_signed->array_plans().size(), 1u);
  EXPECT_EQ(plan_signed->array_plans()[0].count_field_bytes, 1u);
  EXPECT_TRUE(plan_signed->array_plans()[0].count_is_signed);

  std::vector<std::byte> buf(kMsgBytes);
  auto write_i64 = [&](std::size_t off, std::int64_t v) {
    std::memcpy(buf.data() + off, &v, sizeof(v));
  };
  auto read_i64 = [&](std::size_t off) {
    std::int64_t v = 0;
    std::memcpy(&v, buf.data() + off, sizeof(v));
    return v;
  };

  // Negative signed count (-3) clamps to 0 active elements.
  write_i64(0, 1'000'000);
  buf[8] = static_cast<std::byte>(static_cast<std::uint8_t>(-3));
  write_i64(16, 2'000'000);
  ASSERT_TRUE(plan_signed->RewriteInPlace(buf, 500));
  EXPECT_EQ(read_i64(0), 1'500'000);
  EXPECT_EQ(read_i64(16), 2'000'000);  // untouched because count < 0

  // Underflow and overflow clamping on int64 without UBSan signed overflow.
  write_i64(0, 500'000);
  buf[8] = std::byte{2};
  write_i64(16, 2'000'000);
  write_i64(32, 0);  // zero sentinel preserved
  ASSERT_TRUE(plan_signed->RewriteInPlace(buf, -1'000));
  EXPECT_EQ(read_i64(0), 0);  // clamped at 0
  EXPECT_EQ(read_i64(16), 1'000'000);
  write_i64(16, std::numeric_limits<std::int64_t>::max() - 100);
  ASSERT_TRUE(plan_signed->RewriteInPlace(buf, 1'000));
  EXPECT_EQ(read_i64(16), std::numeric_limits<std::int64_t>::max());
  EXPECT_EQ(read_i64(32), 0);

  // Uint64 overflow & underflow clamping + array without sibling count.
  const auto bfbs_nocount = BuildSyntheticSchema(
      "synth.NoCountMsg", true, kMsgBytes, reflection::BaseType::ULong,
      "last_seen_ns", reflection::BaseType::UInt, false, kMaxElems);
  const auto plan_nocount =
      TimestampPatchPlan::Compile(bfbs_nocount, "synth.NoCountMsg", &err);
  ASSERT_TRUE(plan_nocount.has_value()) << err;
  ASSERT_EQ(plan_nocount->array_plans().size(), 1u);
  EXPECT_EQ(plan_nocount->array_plans()[0].count_field_bytes, 0u);

  std::fill(buf.begin(), buf.end(), std::byte{0});
  auto write_u64 = [&](std::size_t off, std::uint64_t v) {
    std::memcpy(buf.data() + off, &v, sizeof(v));
  };
  auto read_u64 = [&](std::size_t off) {
    std::uint64_t v = 0;
    std::memcpy(&v, buf.data() + off, sizeof(v));
    return v;
  };
  write_u64(0, std::numeric_limits<std::uint64_t>::max() - 100);
  write_u64(16 + 3 * 16, 400'000ULL);
  ASSERT_TRUE(plan_nocount->RewriteInPlace(buf, 1'000));
  EXPECT_EQ(read_u64(0), std::numeric_limits<std::uint64_t>::max());
  EXPECT_EQ(read_u64(16 + 3 * 16), 1'400'000ULL);
  ASSERT_TRUE(plan_nocount->RewriteInPlace(buf, -5'000));
  EXPECT_EQ(read_u64(16 + 3 * 16), 0ULL);
}

TEST(RtmsUdpTimestampRewriterTest,
     RejectsEnvelopesTablesCyclesAndShortPayloads) {
  std::string err;
  const auto bfbs = Descriptor<world::WorldState>::kBfbs;

  // Reject TargetEnvelope.
  EXPECT_FALSE(TimestampPatchPlan::Compile(
      bfbs, "talos.TargetEnvelope<world.WorldState>", &err));
  EXPECT_FALSE(err.empty());

  // Reject empty or unknown schema_name.
  EXPECT_FALSE(TimestampPatchPlan::Compile(bfbs, "", &err));
  EXPECT_FALSE(TimestampPatchPlan::Compile(bfbs, "world.DoesNotExist", &err));

  // Reject empty or corrupt bfbs.
  EXPECT_FALSE(TimestampPatchPlan::Compile({}, "world.WorldState", &err));
  const std::array<std::uint8_t, 12> garbage{1, 2, 3, 4,  5,  6,
                                             7, 8, 9, 10, 11, 12};
  EXPECT_FALSE(TimestampPatchPlan::Compile(garbage, "world.WorldState", &err));

  // Reject table (is_struct == false).
  const auto table_bfbs = BuildSyntheticSchema(
      "synth.TableMsg", false, 80, reflection::BaseType::ULong, "last_seen_ns",
      reflection::BaseType::UInt, true, 4);
  EXPECT_FALSE(TimestampPatchPlan::Compile(table_bfbs, "synth.TableMsg", &err));

  // Reject cyclic struct.
  {
    flatbuffers::FlatBufferBuilder fbb;
    reflection::TypeBuilder tb(fbb);
    tb.add_base_type(reflection::BaseType::Obj);
    tb.add_index(0);
    const auto ft = tb.Finish();
    const auto fn = fbb.CreateString("self");
    reflection::FieldBuilder fb(fbb);
    fb.add_name(fn);
    fb.add_type(ft);
    fb.add_offset(0);
    const auto field = fb.Finish();
    const auto fvec = fbb.CreateVector(&field, 1);
    const auto oname = fbb.CreateString("synth.Cycle");
    reflection::ObjectBuilder ob(fbb);
    ob.add_name(oname);
    ob.add_fields(fvec);
    ob.add_is_struct(true);
    ob.add_minalign(8);
    ob.add_bytesize(8);
    const auto obj = ob.Finish();
    const auto ovec = fbb.CreateVector(&obj, 1);
    const auto evec =
        fbb.CreateVector(std::vector<flatbuffers::Offset<reflection::Enum>>{});
    reflection::SchemaBuilder sb(fbb);
    sb.add_objects(ovec);
    sb.add_enums(evec);
    reflection::FinishSchemaBuffer(fbb, sb.Finish());
    const std::span<const std::uint8_t> cyc{fbb.GetBufferPointer(),
                                            fbb.GetSize()};
    EXPECT_FALSE(TimestampPatchPlan::Compile(cyc, "synth.Cycle", &err));
  }

  // Reject short payload in RewriteInPlace.
  const auto plan =
      TimestampPatchPlan::Compile(Descriptor<world::WorldState>::kBfbs,
                                  Descriptor<world::WorldState>::kName);
  ASSERT_TRUE(plan.has_value());
  std::vector<std::byte> short_buf(sizeof(world::WorldState) - 1);
  EXPECT_FALSE(plan->RewriteInPlace(short_buf, 100));
}

// REQ-RT-06: Zero heap allocations during RewriteInPlace.
TEST(RtmsUdpTimestampRewriterTest, ZeroHotPathHeapAllocations) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }

  const auto plan =
      TimestampPatchPlan::Compile(Descriptor<world::WorldState>::kBfbs,
                                  Descriptor<world::WorldState>::kName);
  ASSERT_TRUE(plan.has_value());

  world::WorldState msg{};
  msg.mutate_sample_time_ns(10'000'000ULL);
  msg.mutate_object_count(4);
  for (std::uint32_t i = 0; i < 4; ++i) {
    msg.mutable_objects()->Mutate(
        i, world::WorldObject{10'000'000ULL + i, i + 1, 0, 0, 0, 0, 0, 0, 0, 0,
                              0, 0, 0, world::ObjectClass::GamePiece,
                              world::TrackingState::Confirmed,
                              world::DepthSource::MonocularDepth});
  }

  talos::testing::AllocationProbe probe;
  probe.start();
  const bool ok = plan->RewriteInPlace(MutableBytes(msg), 5'000);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_TRUE(ok);
}

}  // namespace
}  // namespace talos::rtms_udp
