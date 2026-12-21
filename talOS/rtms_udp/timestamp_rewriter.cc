#include "talOS/rtms_udp/timestamp_rewriter.h"

#include <algorithm>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/verify.h"

namespace talos::rtms_udp {
namespace {

constexpr int kMaxNestingDepth = 16;
constexpr std::size_t kMaxStructVisits = 4096;
constexpr std::int64_t kNsPerUs = 1000;
constexpr unsigned kBitsPerByte = 8;

void SetError(std::string* error, std::string_view msg) {
  if (error != nullptr) {
    *error = std::string{msg};
  }
}

bool MatchesCountFieldName(std::string_view array_name,
                           std::string_view candidate) {
  if (candidate == "count") {
    return true;
  }
  constexpr std::string_view kCountSuffix = "_count";
  if (!candidate.ends_with(kCountSuffix)) {
    return false;
  }
  const std::string_view stem =
      candidate.substr(0, candidate.size() - kCountSuffix.size());
  if (stem == array_name) {
    return true;
  }
  if (array_name.ends_with('s') &&
      stem == array_name.substr(0, array_name.size() - 1)) {
    return true;
  }
  if (array_name.ends_with("es") &&
      stem == array_name.substr(0, array_name.size() - 2)) {
    return true;
  }
  if (array_name.ends_with("ies") && stem.size() == array_name.size() - 2 &&
      stem.ends_with('y') &&
      stem.substr(0, stem.size() - 1) ==
          array_name.substr(0, array_name.size() - 3)) {
    return true;
  }
  return false;
}

bool ClassifyCountField(reflection::BaseType base, std::int32_t index,
                        std::uint8_t& bytes_out, bool& signed_out) noexcept {
  if (index >= 0) {
    return false;
  }
  switch (base) {
    case reflection::BaseType::Byte:
      bytes_out = sizeof(std::int8_t);
      signed_out = true;
      return true;
    case reflection::BaseType::UByte:
      bytes_out = sizeof(std::uint8_t);
      signed_out = false;
      return true;
    case reflection::BaseType::Short:
      bytes_out = sizeof(std::int16_t);
      signed_out = true;
      return true;
    case reflection::BaseType::UShort:
      bytes_out = sizeof(std::uint16_t);
      signed_out = false;
      return true;
    case reflection::BaseType::Int:
      bytes_out = sizeof(std::int32_t);
      signed_out = true;
      return true;
    case reflection::BaseType::UInt:
      bytes_out = sizeof(std::uint32_t);
      signed_out = false;
      return true;
    default:
      return false;
  }
}

void FindSiblingCountField(const reflection::Object& enclosing,
                           std::string_view array_name, std::size_t base_offset,
                           BoundedStructArrayTimePlan& plan) {
  if (enclosing.fields() == nullptr) {
    return;
  }
  const auto obj_bytes = static_cast<std::size_t>(enclosing.bytesize());
  for (const reflection::Field* field : *enclosing.fields()) {
    if (field == nullptr || field->name() == nullptr ||
        field->type() == nullptr) {
      continue;
    }
    const std::string_view name = field->name()->string_view();
    if (!MatchesCountFieldName(array_name, name)) {
      continue;
    }
    std::uint8_t count_bytes = 0;
    bool count_signed = false;
    if (!ClassifyCountField(field->type()->base_type(), field->type()->index(),
                            count_bytes, count_signed)) {
      continue;
    }
    const std::size_t offset = field->offset();
    if (offset > obj_bytes || count_bytes > obj_bytes - offset) {
      continue;
    }
    plan.count_field_offset = base_offset + offset;
    plan.count_field_bytes = count_bytes;
    plan.count_is_signed = count_signed;
    return;
  }
}

class Compiler {
 public:
  Compiler(const reflection::Schema& schema, std::string* error)
      : schema_{schema},
        objects_{schema.objects()},
        open_(objects_ != nullptr ? objects_->size() : 0, false),
        error_{error} {}

  bool WalkStruct(std::size_t object_index, std::size_t base_offset, int depth,
                  std::vector<TimeFieldOffset>& out_scalars,
                  std::vector<BoundedStructArrayTimePlan>& out_arrays) {
    if (depth > kMaxNestingDepth) {
      SetError(error_, "timestamp_rewriter: struct nesting exceeds limit");
      return false;
    }
    if (++visits_ > kMaxStructVisits) {
      SetError(error_, "timestamp_rewriter: struct visit bound exceeded");
      return false;
    }
    if (objects_ == nullptr || object_index >= objects_->size()) {
      SetError(error_, "timestamp_rewriter: object index out of range");
      return false;
    }
    const reflection::Object* obj =
        objects_->Get(static_cast<flatbuffers::uoffset_t>(object_index));
    if (obj == nullptr || !obj->is_struct() || obj->bytesize() <= 0 ||
        obj->fields() == nullptr) {
      SetError(error_, "timestamp_rewriter: object is not a valid struct");
      return false;
    }
    const auto obj_bytes = static_cast<std::size_t>(obj->bytesize());
    open_[object_index] = true;

    for (const reflection::Field* field : *obj->fields()) {
      if (field == nullptr || field->name() == nullptr ||
          field->type() == nullptr) {
        open_[object_index] = false;
        SetError(error_, "timestamp_rewriter: incomplete field metadata");
        return false;
      }
      const std::string_view field_name = field->name()->string_view();
      const std::size_t field_offset = field->offset();
      if (field_offset > obj_bytes) {
        open_[object_index] = false;
        SetError(error_, "timestamp_rewriter: field offset out of bounds");
        return false;
      }
      const reflection::Type& type = *field->type();
      const reflection::BaseType base = type.base_type();

      if (base == reflection::BaseType::Obj) {
        const std::int32_t sub_idx_raw = type.index();
        if (sub_idx_raw < 0 ||
            static_cast<std::size_t>(sub_idx_raw) >= objects_->size()) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: invalid nested struct index");
          return false;
        }
        const auto sub_idx = static_cast<std::size_t>(sub_idx_raw);
        if (open_[sub_idx]) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: cyclic struct schema");
          return false;
        }
        const reflection::Object* sub =
            objects_->Get(static_cast<flatbuffers::uoffset_t>(sub_idx));
        if (sub == nullptr || !sub->is_struct() || sub->bytesize() <= 0) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: invalid nested struct");
          return false;
        }
        const auto sub_bytes = static_cast<std::size_t>(sub->bytesize());
        if (sub_bytes > obj_bytes - field_offset) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: nested struct exceeds bounds");
          return false;
        }
        if (!WalkStruct(sub_idx, base_offset + field_offset, depth + 1,
                        out_scalars, out_arrays)) {
          open_[object_index] = false;
          return false;
        }
        continue;
      }

      if (base == reflection::BaseType::Array) {
        const std::size_t max_elements = type.fixed_length();
        if (max_elements == 0) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: zero-length fixed array");
          return false;
        }
        const reflection::BaseType elem_base = type.element();
        if (elem_base == reflection::BaseType::Obj) {
          const std::int32_t sub_idx_raw = type.index();
          if (sub_idx_raw < 0 ||
              static_cast<std::size_t>(sub_idx_raw) >= objects_->size()) {
            open_[object_index] = false;
            SetError(error_, "timestamp_rewriter: invalid array struct index");
            return false;
          }
          const auto sub_idx = static_cast<std::size_t>(sub_idx_raw);
          if (open_[sub_idx]) {
            open_[object_index] = false;
            SetError(error_, "timestamp_rewriter: cyclic struct array schema");
            return false;
          }
          const reflection::Object* sub =
              objects_->Get(static_cast<flatbuffers::uoffset_t>(sub_idx));
          if (sub == nullptr || !sub->is_struct() || sub->bytesize() <= 0) {
            open_[object_index] = false;
            SetError(error_, "timestamp_rewriter: invalid array struct");
            return false;
          }
          const auto elem_stride = static_cast<std::size_t>(sub->bytesize());
          if (elem_stride > (obj_bytes - field_offset) / max_elements) {
            open_[object_index] = false;
            SetError(error_, "timestamp_rewriter: struct array exceeds bounds");
            return false;
          }
          std::vector<TimeFieldOffset> elem_scalars;
          std::vector<BoundedStructArrayTimePlan> nested_arrays;
          if (!WalkStruct(sub_idx, 0, depth + 1, elem_scalars, nested_arrays)) {
            open_[object_index] = false;
            return false;
          }
          if (!nested_arrays.empty()) {
            open_[object_index] = false;
            SetError(error_,
                     "timestamp_rewriter: nested struct arrays with *_ns "
                     "fields are unsupported");
            return false;
          }
          if (!elem_scalars.empty()) {
            BoundedStructArrayTimePlan plan;
            plan.array_base_offset = base_offset + field_offset;
            plan.element_stride_bytes = elem_stride;
            plan.max_elements = max_elements;
            plan.element_time_offsets = std::move(elem_scalars);
            FindSiblingCountField(*obj, field_name, base_offset, plan);
            out_arrays.push_back(std::move(plan));
          }
          continue;
        }

        std::size_t elem_size = 0;
        if (!schema::ValueSize(schema_, elem_base, type.index(), elem_size) ||
            elem_size > (obj_bytes - field_offset) / max_elements) {
          open_[object_index] = false;
          SetError(error_, "timestamp_rewriter: invalid scalar array");
          return false;
        }
        if (field_name.ends_with("_ns") && type.index() < 0 &&
            (elem_base == reflection::BaseType::Long ||
             elem_base == reflection::BaseType::ULong)) {
          const ScalarTimeKind kind = elem_base == reflection::BaseType::ULong
                                          ? ScalarTimeKind::kUint64Ns
                                          : ScalarTimeKind::kInt64Ns;
          for (std::size_t i = 0; i < max_elements; ++i) {
            out_scalars.push_back(TimeFieldOffset{
                base_offset + field_offset + i * elem_size, kind});
          }
        }
        continue;
      }

      std::size_t field_size = 0;
      if (!schema::ValueSize(schema_, base, type.index(), field_size) ||
          field_size > obj_bytes - field_offset) {
        open_[object_index] = false;
        SetError(error_, "timestamp_rewriter: invalid scalar field");
        return false;
      }
      if (field_name.ends_with("_ns") && type.index() < 0 &&
          (base == reflection::BaseType::Long ||
           base == reflection::BaseType::ULong)) {
        const ScalarTimeKind kind = base == reflection::BaseType::ULong
                                        ? ScalarTimeKind::kUint64Ns
                                        : ScalarTimeKind::kInt64Ns;
        out_scalars.push_back(
            TimeFieldOffset{base_offset + field_offset, kind});
      }
    }

    open_[object_index] = false;
    return true;
  }

 private:
  const reflection::Schema& schema_;
  const flatbuffers::Vector<flatbuffers::Offset<reflection::Object>>* objects_;
  std::vector<bool> open_;
  std::size_t visits_{0};
  std::string* error_{nullptr};
};

std::uint64_t ReadLeU64(const std::byte* ptr) noexcept {
  std::uint64_t value = 0;
  for (std::size_t i = 0; i < sizeof(std::uint64_t); ++i) {
    value |= std::to_integer<std::uint64_t>(ptr[i]) << (i * kBitsPerByte);
  }
  return value;
}

void WriteLeU64(std::byte* ptr, std::uint64_t value) noexcept {
  for (std::size_t i = 0; i < sizeof(std::uint64_t); ++i) {
    ptr[i] = static_cast<std::byte>(value >> (i * kBitsPerByte));
  }
}

std::size_t ReadLeCount(const std::byte* ptr, std::uint8_t bytes,
                        bool is_signed) noexcept {
  std::uint64_t raw = 0;
  for (std::size_t i = 0; i < bytes; ++i) {
    raw |= std::to_integer<std::uint64_t>(ptr[i]) << (i * kBitsPerByte);
  }
  if (!is_signed) {
    return static_cast<std::size_t>(raw);
  }
  std::int64_t signed_val = 0;
  if (bytes == sizeof(std::int8_t)) {
    signed_val = static_cast<std::int8_t>(raw);
  } else if (bytes == sizeof(std::int16_t)) {
    signed_val = static_cast<std::int16_t>(raw);
  } else if (bytes == sizeof(std::int32_t)) {
    signed_val = static_cast<std::int32_t>(raw);
  }
  return signed_val <= 0 ? 0 : static_cast<std::size_t>(signed_val);
}

void RewriteTimeScalar(std::byte* base, std::size_t offset, ScalarTimeKind kind,
                       __int128 offset_ns) noexcept {
  std::byte* const ptr = base + offset;
  const std::uint64_t raw_u64 = ReadLeU64(ptr);
  if (raw_u64 == 0) {
    return;  // Preserve unset 0 sentinel.
  }
  if (kind == ScalarTimeKind::kUint64Ns) {
    const __int128 sum = static_cast<__int128>(raw_u64) + offset_ns;
    std::uint64_t clamped = 0;
    if (sum <= 0) {
      clamped = 0;
    } else if (sum >= static_cast<__int128>(
                          std::numeric_limits<std::uint64_t>::max())) {
      clamped = std::numeric_limits<std::uint64_t>::max();
    } else {
      clamped = static_cast<std::uint64_t>(sum);
    }
    WriteLeU64(ptr, clamped);
    return;
  }

  const auto raw_i64 = static_cast<std::int64_t>(raw_u64);
  const __int128 sum = static_cast<__int128>(raw_i64) + offset_ns;
  std::int64_t clamped = 0;
  if (sum <= 0) {
    clamped = 0;
  } else if (sum >=
             static_cast<__int128>(std::numeric_limits<std::int64_t>::max())) {
    clamped = std::numeric_limits<std::int64_t>::max();
  } else {
    clamped = static_cast<std::int64_t>(sum);
  }
  WriteLeU64(ptr, static_cast<std::uint64_t>(clamped));
}

}  // namespace

std::optional<TimestampPatchPlan> TimestampPatchPlan::Compile(
    std::span<const std::uint8_t> bfbs_bytes, std::string_view schema_name,
    std::string* error) {
  if (error != nullptr) {
    error->clear();
  }
  if (schema_name.empty() || schema_name.find('\0') != std::string_view::npos) {
    SetError(error, "timestamp_rewriter: empty or malformed schema_name");
    return std::nullopt;
  }
  if (!schema::EnvelopeInner(schema_name).empty()) {
    SetError(error, "timestamp_rewriter: TargetEnvelope schemas are refused");
    return std::nullopt;
  }
  if (bfbs_bytes.empty()) {
    SetError(error, "timestamp_rewriter: empty bfbs_bytes");
    return std::nullopt;
  }

  std::vector<flatbuffers::uoffset_t> aligned_storage;
  std::string_view bfbs_view;
  if (reinterpret_cast<std::uintptr_t>(bfbs_bytes.data()) %
          alignof(flatbuffers::uoffset_t) !=
      0) {
    const std::size_t word_count =
        (bfbs_bytes.size() + sizeof(flatbuffers::uoffset_t) - 1) /
        sizeof(flatbuffers::uoffset_t);
    aligned_storage.resize(word_count);
    std::memcpy(aligned_storage.data(), bfbs_bytes.data(), bfbs_bytes.size());
    bfbs_view =
        std::string_view{reinterpret_cast<const char*>(aligned_storage.data()),
                         bfbs_bytes.size()};
  } else {
    bfbs_view = std::string_view{
        reinterpret_cast<const char*>(bfbs_bytes.data()), bfbs_bytes.size()};
  }

  const reflection::Schema* schema = schema::VerifySchema(bfbs_view);
  if (schema == nullptr || schema->objects() == nullptr) {
    SetError(error, "timestamp_rewriter: invalid .bfbs reflection schema");
    return std::nullopt;
  }

  const auto* objects = schema->objects();
  std::optional<std::size_t> root_index;
  const reflection::Object* root_obj = nullptr;
  for (flatbuffers::uoffset_t i = 0; i < objects->size(); ++i) {
    const reflection::Object* obj = objects->Get(i);
    if (obj != nullptr && obj->name() != nullptr &&
        obj->name()->string_view() == schema_name) {
      root_index = static_cast<std::size_t>(i);
      root_obj = obj;
      break;
    }
  }
  if (!root_index.has_value() || root_obj == nullptr ||
      !root_obj->is_struct() || root_obj->bytesize() <= 0) {
    SetError(error,
             "timestamp_rewriter: schema_name not found as a positive-sized "
             "struct");
    return std::nullopt;
  }

  TimestampPatchPlan plan;
  plan.expected_message_bytes_ = static_cast<std::size_t>(root_obj->bytesize());
  Compiler compiler{*schema, error};
  if (!compiler.WalkStruct(*root_index, 0, 0, plan.scalar_fields_,
                           plan.array_plans_)) {
    return std::nullopt;
  }
  return plan;
}

bool TimestampPatchPlan::RewriteInPlace(
    std::span<std::byte> payload, std::int64_t clock_offset_us) const noexcept {
  if (payload.size() < expected_message_bytes_) {
    return false;
  }
  const __int128 offset_ns =
      static_cast<__int128>(clock_offset_us) * static_cast<__int128>(kNsPerUs);
  std::byte* const base = payload.data();

  for (const TimeFieldOffset& field : scalar_fields_) {
    RewriteTimeScalar(base, field.byte_offset, field.kind, offset_ns);
  }

  for (const BoundedStructArrayTimePlan& arr : array_plans_) {
    std::size_t active_elements = arr.max_elements;
    if (arr.count_field_bytes != 0) {
      const std::size_t raw_count =
          ReadLeCount(base + arr.count_field_offset, arr.count_field_bytes,
                      arr.count_is_signed);
      active_elements = std::min(raw_count, arr.max_elements);
    }
    for (std::size_t i = 0; i < active_elements; ++i) {
      const std::size_t elem_base =
          arr.array_base_offset + i * arr.element_stride_bytes;
      for (const TimeFieldOffset& tf : arr.element_time_offsets) {
        RewriteTimeScalar(base, elem_base + tf.byte_offset, tf.kind, offset_ns);
      }
    }
  }
  return true;
}

}  // namespace talos::rtms_udp
