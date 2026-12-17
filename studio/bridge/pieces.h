#pragma once

/*
 * Game pieces for Studio's 3D viewport (REQ-DEV-43): the bridge's side of the
 * MuJoCo gateway's /sim/telemetry/pieces (sim.GamePieces,
 * talOS/hardware/sim.fbs).
 *
 * - IngestPieces keeps the latest message, its positions quantised to whole
 *   millimetres and orientations quantised as int16 unit quaternions.
 * - PiecesFeed sends one programmer client what brings it to that latest
 *   message: PCS1 for uniform spheres, PCS2 for heterogeneous or non-sphere
 *   pieces (carrying the class table on keyframes and 24 B records with
 *   class_id + quaternion).
 * - PumpPieces offers a client its pieces from an allowance of a quarter
 *   of its rate (kPiecesShare), after any pending graph message, dictionary
 *   page or telemetry keyframe; while a pieces message is owed, telemetry
 *   updates leave room for it (PiecesRoom). Bounds at PumpPieces.
 */

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "sim/sim_generated.h"
#include "studio/bridge/telemetry.h"
#include "talOS/telemetry/wire.h"

namespace studio {

// sim.GamePieces's arrays (MujocoGatewayExtension's kMaxGamePieces).
inline constexpr std::uint32_t kMaxPieces = 640;
inline constexpr std::uint8_t kMaxPieceClasses = 8;
inline constexpr std::int16_t kQuatIdentityW = 32767;
static_assert(kMaxPieces <= std::numeric_limits<std::uint16_t>::max(),
              "piece indices and record counts must fit u16");
static_assert(sizeof(::sim::GamePieces) == 14232);

inline constexpr std::string_view kPiecesMagic = "PCS1";
inline constexpr std::string_view kPieces2Magic = "PCS2";
inline constexpr std::uint8_t kPiecesKeyframe = 1;
inline constexpr std::uint8_t kPieceInPlay = 1;
inline constexpr std::size_t kPiecesHeaderBytes = 24;
inline constexpr std::size_t kPieceClassBytes = 16;
inline constexpr std::size_t kPieceRecordBytes = 16;
inline constexpr std::size_t kPiece2RecordBytes = 24;
// A PCS1 keyframe of 640 pieces: 10,264 B, 10,274 framed.
inline constexpr std::size_t kMaxPiecesV1MessageBytes =
    kPiecesHeaderBytes + kMaxPieces * kPieceRecordBytes;
// Worst-case PCS2 keyframe (8 classes + 640 pieces): 15,512 B, 15,522 framed.
inline constexpr std::size_t kMaxPiecesMessageBytes =
    kPiecesHeaderBytes + std::size_t{kMaxPieceClasses} * kPieceClassBytes +
    kMaxPieces * kPiece2RecordBytes;
static_assert(EgressBudget::framed(kMaxPiecesMessageBytes) <=
                  talos::telemetry_wire::kClientBurstBytes,
              "the largest pieces message must fit a client's burst");

struct PieceClassState {
  std::uint8_t shape{0};
  float radius_m{0.0F};
  float half_length_m{0.0F};
  std::uint32_t rgba_mask{0};
  bool operator==(const PieceClassState&) const = default;
};

// The latest message, positions in whole millimetres and unit quaternions
// quantized to signed 16-bit integers.
struct PiecesState {
  bool has{false};
  std::uint64_t sample_time_ns{0};
  std::uint32_t count{0};
  float radius_m{0.0F};
  std::uint8_t classes_count{0};
  std::array<PieceClassState, kMaxPieceClasses> classes{};
  std::array<std::int32_t, std::size_t{3} * kMaxPieces>
      mm{};  // x, y, z per piece
  std::array<std::uint8_t, kMaxPieces> in_play{};
  std::array<std::uint8_t, kMaxPieces> class_id{};
  std::array<std::int16_t, std::size_t{4} * kMaxPieces>
      quat{};  // w, x, y, z per piece
  // Advances with each message ingested, so a feed that sent this one skips
  // the comparison.
  std::uint64_t generation{0};
};

namespace detail {

// `metres` to the nearest millimetre; false when that is no int32.
bool Millimetres(float metres, std::int32_t& out);
void PutU16(char* at, std::uint16_t value);
void PutU32(char* at, std::uint32_t value);
void PutU64(char* at, std::uint64_t value);

}  // namespace detail

// Takes `message` as the latest, quantised. False, leaving `state` as it
// was, for one Studio cannot draw: more than kMaxPieces pieces, a radius
// that is not finite or negative, invalid class descriptors/ids, or a
// coordinate that is not finite or past an int32 of millimetres.
bool IngestPieces(PiecesState& state, const ::sim::GamePieces& message);

// A programmer client's pieces allowance: pieces accrue kPiecesShare of
// the client's rate, up to one framed keyframe of kMaxPieces
// (kPiecesAllowanceBytes), so the first keyframe goes at once and deltas
// never bank more than one keyframe.
inline constexpr double kPiecesShare = 0.25;
inline constexpr std::size_t kPiecesAllowanceBytes =
    EgressBudget::framed(kMaxPiecesMessageBytes);
// While a pieces message is owed, a telemetry update must fit the client's
// bucket beside it (PiecesRoom).
static_assert(talos::telemetry_wire::kMaxUpdateBytes + kPiecesAllowanceBytes <=
                  talos::telemetry_wire::kClientBurstBytes,
              "the largest update and pieces message must fit one burst");
static_assert(static_cast<double>(talos::telemetry_wire::kMaxUpdateBytes +
                                  kPiecesAllowanceBytes) <=
                  EgressBudget::kBurstBytes,
              "the largest update and pieces message must fit one burst");

// What one client has been sent of the pieces, and its allowance.
class PiecesFeed {
 public:
  PiecesFeed();

  std::size_t Owed(const PiecesState& state);

  template <class Afford, class Send>
  bool Pump(const PiecesState& state, std::int64_t now_ns, double client_rate,
            Afford&& afford, Send&& send) {
    wait_ns_ = kNeverNs;
    const std::size_t framed = Owed(state);
    if (framed == 0 || framed > kPiecesAllowanceBytes) return false;
    if (!std::isfinite(client_rate) || client_rate <= 0.0) return false;
    const double rate = kPiecesShare * client_rate;
    if (!std::isfinite(rate) || rate <= 0.0) return false;
    if (!Allowance(framed, rate, now_ns)) {
      RecordAllowanceWait(framed, rate, now_ns);
      return false;
    }
    if (!afford(framed)) return false;
    Encode(state, keyframe_);
    if (!send(std::string_view{message_})) {
      has_ = false;
      prepared_ = false;
      return false;
    }
    CommitSent(state, framed);
    return true;
  }

  std::int64_t wait_ns() const { return wait_ns_; }
  void Decline() { wait_ns_ = kNeverNs; }

 private:
  static bool UsesV2(const PiecesState& state);
  static bool ClassesValid(const PiecesState& state);
  bool ClassesEqual(const PiecesState& state) const;
  void Prepare(const PiecesState& state);
  bool Allowance(std::size_t bytes, double rate, std::int64_t now_ns);
  void RecordAllowanceWait(std::size_t framed, double rate,
                           std::int64_t now_ns);
  void Encode(const PiecesState& state, bool keyframe);
  void CommitSent(const PiecesState& state, std::size_t framed);

  bool has_{false};
  bool v2_{false};
  std::uint32_t count_{0};
  float radius_m_{0.0F};
  std::uint8_t classes_count_{0};
  std::array<PieceClassState, kMaxPieceClasses> classes_{};
  std::uint64_t generation_{0};
  std::array<std::int32_t, std::size_t{3} * kMaxPieces> mm_{};
  std::array<std::uint8_t, kMaxPieces> in_play_{};
  std::array<std::uint8_t, kMaxPieces> class_id_{};
  std::array<std::int16_t, std::size_t{4} * kMaxPieces> quat_{};
  bool prepared_{false};
  bool keyframe_{false};
  std::uint64_t prepared_generation_{0};
  std::vector<std::uint16_t> changed_;
  std::string message_;
  double tokens_{static_cast<double>(kPiecesAllowanceBytes)};
  std::int64_t updated_ns_{0};
  bool started_{false};
  std::int64_t wait_ns_{kNeverNs};
};

std::size_t PiecesRoom(const ClientFeeds& feeds,
                       const TelemetryState& telemetry, PiecesFeed& pieces,
                       const PiecesState& state);

template <class Afford, class Send>
bool PumpPieces(const ClientFeeds& feeds, const TelemetryState& telemetry,
                PiecesFeed& pieces, const PiecesState& state,
                std::int64_t now_ns, double client_rate, Afford&& afford,
                Send&& send) {
  if (!feeds.PiecesMayGo(telemetry)) {
    pieces.Decline();
    return false;
  }
  return pieces.Pump(state, now_ns, client_rate, std::forward<Afford>(afford),
                     std::forward<Send>(send));
}

}  // namespace studio
