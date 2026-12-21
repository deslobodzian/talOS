#pragma once

// Startup .bfbs schema compiler and zero-allocation in-place timestamp
// rewriter for `*_ns` fields (including bounded struct arrays such as
// WorldState::objects[0..object_count-1].last_seen_ns) (REQ-RT-06).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace talos::rtms_udp {

enum class ScalarTimeKind : std::uint8_t { kUint64Ns, kInt64Ns };

struct TimeFieldOffset {
  std::size_t byte_offset{0};
  ScalarTimeKind kind{ScalarTimeKind::kUint64Ns};
};

struct BoundedStructArrayTimePlan {
  std::size_t count_field_offset{0};
  std::uint8_t count_field_bytes{0};  // 0 (no sibling count), 1, 2, or 4
  bool count_is_signed{false};
  std::size_t array_base_offset{0};
  std::size_t element_stride_bytes{0};
  std::size_t max_elements{0};
  std::vector<TimeFieldOffset> element_time_offsets;  // populated in Compile()
};

class TimestampPatchPlan {
 public:
  // Startup-only compilation from .bfbs reflection schema and qualified struct
  // name (e.g. "world.WorldState", "world.ObjectDetectionFrame"). Rejects
  // TargetEnvelope names, tables, cyclic/deep schemas, and out-of-bounds
  // layouts.
  static std::optional<TimestampPatchPlan> Compile(
      std::span<const std::uint8_t> bfbs_bytes, std::string_view schema_name,
      std::string* error = nullptr);

  std::size_t expected_message_bytes() const noexcept {
    return expected_message_bytes_;
  }
  bool empty() const noexcept {
    return scalar_fields_.empty() && array_plans_.empty();
  }

  const std::vector<TimeFieldOffset>& scalar_fields() const noexcept {
    return scalar_fields_;
  }
  const std::vector<BoundedStructArrayTimePlan>& array_plans() const noexcept {
    return array_plans_;
  }

  // Rewrites all compiled `*_ns` fields in-place by adding
  // `clock_offset_us * 1000` ns. Preserves unset `0` sentinels and clamps
  // underflow/overflow without signed overflow UB. Performs zero allocations.
  bool RewriteInPlace(std::span<std::byte> payload,
                      std::int64_t clock_offset_us) const noexcept;

 private:
  std::size_t expected_message_bytes_{0};
  std::vector<TimeFieldOffset> scalar_fields_;
  std::vector<BoundedStructArrayTimePlan> array_plans_;
};

}  // namespace talos::rtms_udp
