#include "studio/bridge/pieces.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace studio {
namespace detail {

bool Millimetres(float metres, std::int32_t& out) {
  const double mm = std::round(static_cast<double>(metres) * 1000.0);
  if (!(mm >= -2147483648.0 && mm <= 2147483647.0)) return false;
  out = static_cast<std::int32_t>(mm);
  return true;
}

void PutU16(char* at, std::uint16_t value) {
  at[0] = static_cast<char>(value & 0xFFU);
  at[1] = static_cast<char>(value >> 8U);
}

void PutU32(char* at, std::uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    at[i] =
        static_cast<char>((value >> (8U * static_cast<unsigned>(i))) & 0xFFU);
  }
}

void PutU64(char* at, std::uint64_t value) {
  for (int i = 0; i < 8; ++i) {
    at[i] =
        static_cast<char>((value >> (8U * static_cast<unsigned>(i))) & 0xFFU);
  }
}

}  // namespace detail

bool IngestPieces(PiecesState& state, const ::sim::GamePieces& message) {
  const std::uint32_t count = message.pieces_count();
  const float radius = message.radius_m();
  const std::uint8_t classes_count = message.classes_count();
  if (count > kMaxPieces || !std::isfinite(radius) || radius < 0.0F ||
      classes_count > kMaxPieceClasses) {
    return false;
  }
  std::array<PieceClassState, kMaxPieceClasses> classes{};
  for (std::uint8_t c = 0; c < classes_count; ++c) {
    const ::sim::PieceClass* cls =
        message.classes()->Get(static_cast<flatbuffers::uoffset_t>(c));
    if (cls == nullptr) return false;
    const ::sim::PieceShape shape = cls->shape();
    if (shape != ::sim::PieceShape::Sphere &&
        shape != ::sim::PieceShape::Cylinder &&
        shape != ::sim::PieceShape::Tube) {
      return false;
    }
    const float cr = cls->radius_m();
    const float ch = cls->half_length_m();
    if (!std::isfinite(cr) || cr < 0.0F || !std::isfinite(ch) || ch < 0.0F) {
      return false;
    }
    classes[c] = PieceClassState{
        .shape = static_cast<std::uint8_t>(shape),
        .radius_m = cr == 0.0F ? 0.0F : cr,
        .half_length_m = ch == 0.0F ? 0.0F : ch,
        .rgba_mask = cls->rgba_mask(),
    };
  }
  std::array<std::int32_t, std::size_t{3} * kMaxPieces> mm{};
  std::array<std::uint8_t, kMaxPieces> class_id{};
  std::array<std::int16_t, std::size_t{4} * kMaxPieces> quat{};
  for (std::size_t i = 0; i < count; ++i) {
    const auto at = static_cast<flatbuffers::uoffset_t>(i);
    if (!detail::Millimetres(message.x_m()->Get(at), mm[3 * i]) ||
        !detail::Millimetres(message.y_m()->Get(at), mm[3 * i + 1]) ||
        !detail::Millimetres(message.z_m()->Get(at), mm[3 * i + 2])) {
      return false;
    }
    const std::uint8_t cid = message.class_id()->Get(at);
    if (classes_count > 0 && cid >= classes_count) return false;
    class_id[i] = cid;
    std::int16_t qw = message.qw_frac()->Get(at);
    const std::int16_t qx = message.qx_frac()->Get(at);
    const std::int16_t qy = message.qy_frac()->Get(at);
    const std::int16_t qz = message.qz_frac()->Get(at);
    if (qw == 0 && qx == 0 && qy == 0 && qz == 0) {
      qw = kQuatIdentityW;
    }
    quat[4 * i] = qw;
    quat[4 * i + 1] = qx;
    quat[4 * i + 2] = qy;
    quat[4 * i + 3] = qz;
  }
  state.mm = mm;
  state.class_id = class_id;
  state.quat = quat;
  for (std::uint32_t i = 0; i < kMaxPieces; ++i) {
    state.in_play[i] = i < count && message.in_play()->Get(
                                        static_cast<flatbuffers::uoffset_t>(i))
                           ? 1
                           : 0;
  }
  state.count = count;
  state.radius_m = radius == 0.0F ? 0.0F : radius;
  state.classes_count = classes_count;
  state.classes = classes;
  state.sample_time_ns = message.sample_time_ns();
  state.has = true;
  ++state.generation;
  return true;
}

PiecesFeed::PiecesFeed() {
  message_.reserve(kMaxPiecesMessageBytes);
  changed_.reserve(kMaxPieces);
}

std::size_t PiecesFeed::Owed(const PiecesState& state) {
  if (!state.has) {
    has_ = false;
    prepared_ = false;
    return 0;
  }
  if (state.count > kMaxPieces || !std::isfinite(state.radius_m) ||
      state.radius_m < 0.0F || state.classes_count > kMaxPieceClasses ||
      !ClassesValid(state) || (has_ && generation_ == state.generation)) {
    return 0;
  }
  if (!prepared_ || prepared_generation_ != state.generation) {
    Prepare(state);
  }
  if (!keyframe_ && changed_.empty()) {
    generation_ = state.generation;  // it holds this message already
    return 0;
  }
  const bool v2 = UsesV2(state);
  const std::size_t class_table_bytes =
      (v2 && keyframe_) ? std::size_t{state.classes_count} * kPieceClassBytes
                        : 0;
  const std::size_t record_bytes = v2 ? kPiece2RecordBytes : kPieceRecordBytes;
  return EgressBudget::framed(kPiecesHeaderBytes + class_table_bytes +
                              changed_.size() * record_bytes);
}

bool PiecesFeed::UsesV2(const PiecesState& state) {
  return state.classes_count > 1 ||
         (state.classes_count == 1 &&
          state.classes[0].shape !=
              static_cast<std::uint8_t>(::sim::PieceShape::Sphere));
}

bool PiecesFeed::ClassesValid(const PiecesState& state) {
  for (std::uint8_t c = 0; c < state.classes_count; ++c) {
    const PieceClassState& cls = state.classes[c];
    if (cls.shape > static_cast<std::uint8_t>(::sim::PieceShape::Tube) ||
        !std::isfinite(cls.radius_m) || cls.radius_m < 0.0F ||
        !std::isfinite(cls.half_length_m) || cls.half_length_m < 0.0F) {
      return false;
    }
  }
  return true;
}

bool PiecesFeed::ClassesEqual(const PiecesState& state) const {
  if (classes_count_ != state.classes_count) return false;
  for (std::uint8_t c = 0; c < state.classes_count; ++c) {
    if (!(classes_[c] == state.classes[c])) return false;
  }
  return true;
}

void PiecesFeed::Prepare(const PiecesState& state) {
  const float radius = state.radius_m == 0.0F ? 0.0F : state.radius_m;
  const bool v2 = UsesV2(state);
  const std::size_t count = std::min<std::size_t>(state.count, kMaxPieces);
  keyframe_ = !has_ || v2_ != v2 || count_ != state.count ||
              radius_m_ != radius || ((v2 || v2_) && !ClassesEqual(state));
  changed_.clear();
  for (std::size_t i = 0; i < count; ++i) {
    const std::uint8_t in_play =
        state.in_play[i] != 0 ? std::uint8_t{1} : std::uint8_t{0};
    const bool base_changed = keyframe_ || in_play_[i] != in_play ||
                              mm_[3 * i] != state.mm[3 * i] ||
                              mm_[3 * i + 1] != state.mm[3 * i + 1] ||
                              mm_[3 * i + 2] != state.mm[3 * i + 2];
    const bool v2_changed = v2 && (class_id_[i] != state.class_id[i] ||
                                   quat_[4 * i] != state.quat[4 * i] ||
                                   quat_[4 * i + 1] != state.quat[4 * i + 1] ||
                                   quat_[4 * i + 2] != state.quat[4 * i + 2] ||
                                   quat_[4 * i + 3] != state.quat[4 * i + 3]);
    if (base_changed || v2_changed) {
      changed_.push_back(static_cast<std::uint16_t>(i));
    }
  }
  prepared_ = true;
  prepared_generation_ = state.generation;
}

bool PiecesFeed::Allowance(std::size_t bytes, double rate,
                           std::int64_t now_ns) {
  if (started_ && now_ns > updated_ns_) {
    const double dt_ns =
        (updated_ns_ >= 0 || now_ns <= kNeverNs + updated_ns_)
            ? static_cast<double>(now_ns - updated_ns_)
            : static_cast<double>(now_ns) - static_cast<double>(updated_ns_);
    tokens_ = std::min(static_cast<double>(kPiecesAllowanceBytes),
                       tokens_ + dt_ns * 1e-9 * rate);
  }
  if (!started_ || now_ns > updated_ns_) updated_ns_ = now_ns;
  started_ = true;
  return tokens_ >= static_cast<double>(bytes);
}

void PiecesFeed::RecordAllowanceWait(std::size_t framed, double rate,
                                     std::int64_t now_ns) {
  const double wait =
      std::ceil((static_cast<double>(framed) - tokens_) / rate * 1e9);
  if (std::isfinite(wait) && wait >= 0.0 &&
      wait < static_cast<double>(kNeverNs)) {
    const auto wait_i64 =
        std::max<std::int64_t>(1, static_cast<std::int64_t>(wait));
    if (now_ns <= 0 || wait_i64 <= kNeverNs - now_ns) {
      wait_ns_ = wait_i64;
    }
  }
}

void PiecesFeed::Encode(const PiecesState& state, bool keyframe) {
  const bool v2 = UsesV2(state);
  const std::size_t class_table_bytes =
      (v2 && keyframe) ? std::size_t{state.classes_count} * kPieceClassBytes
                       : 0;
  const std::size_t record_bytes = v2 ? kPiece2RecordBytes : kPieceRecordBytes;
  message_.resize(kPiecesHeaderBytes + class_table_bytes +
                  changed_.size() * record_bytes);
  char* out = message_.data();
  const std::string_view magic = v2 ? kPieces2Magic : kPiecesMagic;
  for (std::size_t i = 0; i < magic.size(); ++i) {
    out[i] = magic[i];
  }
  out[4] = static_cast<char>(keyframe ? kPiecesKeyframe : 0);
  out[5] = static_cast<char>(v2 ? state.classes_count : 0);
  detail::PutU16(out + 6, static_cast<std::uint16_t>(changed_.size()));
  detail::PutU32(out + 8, state.count);
  const float radius = state.radius_m == 0.0F ? 0.0F : state.radius_m;
  detail::PutU32(out + 12, std::bit_cast<std::uint32_t>(radius));
  detail::PutU64(out + 16, state.sample_time_ns);
  char* cursor = out + kPiecesHeaderBytes;
  if (v2 && keyframe) {
    for (std::uint8_t c = 0; c < state.classes_count; ++c) {
      const PieceClassState& cls = state.classes[c];
      cursor[0] = static_cast<char>(cls.shape);
      cursor[1] = 0;
      cursor[2] = 0;
      cursor[3] = 0;
      const float r = cls.radius_m == 0.0F ? 0.0F : cls.radius_m;
      const float h = cls.half_length_m == 0.0F ? 0.0F : cls.half_length_m;
      detail::PutU32(cursor + 4, std::bit_cast<std::uint32_t>(r));
      detail::PutU32(cursor + 8, std::bit_cast<std::uint32_t>(h));
      detail::PutU32(cursor + 12, cls.rgba_mask);
      cursor += kPieceClassBytes;
    }
  }
  for (const std::size_t i : changed_) {
    detail::PutU16(cursor, static_cast<std::uint16_t>(i));
    cursor[2] = static_cast<char>(state.in_play[i] != 0 ? kPieceInPlay : 0);
    cursor[3] = static_cast<char>(v2 ? state.class_id[i] : 0);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      detail::PutU32(cursor + 4 + 4 * axis,
                     static_cast<std::uint32_t>(state.mm[3 * i + axis]));
    }
    if (v2) {
      for (std::size_t q = 0; q < 4; ++q) {
        detail::PutU16(cursor + 16 + 2 * q,
                       static_cast<std::uint16_t>(state.quat[4 * i + q]));
      }
    }
    cursor += record_bytes;
  }
}

void PiecesFeed::CommitSent(const PiecesState& state, std::size_t framed) {
  tokens_ -= static_cast<double>(framed);
  for (const std::size_t i : changed_) {
    in_play_[i] = state.in_play[i] != 0 ? std::uint8_t{1} : std::uint8_t{0};
    class_id_[i] = state.class_id[i];
    for (std::size_t axis = 0; axis < 3; ++axis) {
      mm_[3 * i + axis] = state.mm[3 * i + axis];
    }
    for (std::size_t q = 0; q < 4; ++q) {
      quat_[4 * i + q] = state.quat[4 * i + q];
    }
  }
  if (keyframe_) {
    for (std::size_t i = state.count; i < kMaxPieces; ++i) {
      in_play_[i] = 0;
      class_id_[i] = 0;
      mm_[3 * i] = 0;
      mm_[3 * i + 1] = 0;
      mm_[3 * i + 2] = 0;
      quat_[4 * i] = kQuatIdentityW;
      quat_[4 * i + 1] = 0;
      quat_[4 * i + 2] = 0;
      quat_[4 * i + 3] = 0;
    }
  }
  has_ = true;
  v2_ = UsesV2(state);
  count_ = state.count;
  radius_m_ = state.radius_m == 0.0F ? 0.0F : state.radius_m;
  classes_count_ = state.classes_count;
  classes_ = state.classes;
  generation_ = state.generation;
  prepared_ = false;
}

std::size_t PiecesRoom(const ClientFeeds& feeds,
                       const TelemetryState& telemetry, PiecesFeed& pieces,
                       const PiecesState& state) {
  if (!feeds.PiecesMayGo(telemetry)) return 0;
  return pieces.Owed(state);
}

}  // namespace studio
