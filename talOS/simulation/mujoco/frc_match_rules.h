#pragma once

// Reusable FRC match-period clock FSM, base GameRules implementation, and
// MuJoCo game-piece helpers shared across arena and season game rules
// (REQ-DEV-40, REQ-DEV-43). No MuJoCo headers leak into this public header.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "sim/sim_generated.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {

inline constexpr uint64_t kMicrosPerSecond = 1'000'000;
inline constexpr uint64_t kDefaultAutoDurationUs = 20 * kMicrosPerSecond;
inline constexpr uint64_t kDefaultTeleopDurationUs = 140 * kMicrosPerSecond;
inline constexpr int kDefaultMaxPreloads = 8;

// Standard FRC match-period state machine phases.
enum class MatchPhase : uint8_t {
  kBefore,
  kAuto,
  kBetween,
  kTeleop,
  kEnded,
};

// Configurable period durations for FrcMatchClock / FrcMatchRulesBase.
struct MatchTimingConfig {
  uint64_t auto_duration_us{kDefaultAutoDurationUs};
  uint64_t teleop_duration_us{kDefaultTeleopDurationUs};
};

// Optional observer receiving period-transition callbacks at the exact moment
// each transition commits (so compound kAuto -> kBetween -> kTeleop transitions
// invoke OnAutoEnd() while phase() == kBetween before OnTeleopStart()).
class MatchClockObserver {
 public:
  virtual ~MatchClockObserver() = default;
  virtual void OnAutoStart() {}
  virtual void OnAutoEnd() {}
  virtual void OnTeleopStart() {}
  virtual void OnTeleopEnd() {}
};

// Deterministic, zero-allocation FRC match-period clock FSM.
class FrcMatchClock {
 public:
  struct Transitions {
    bool auto_started{false};
    bool auto_ended{false};
    bool teleop_started{false};
    bool teleop_ended{false};
  };

  explicit FrcMatchClock(MatchTimingConfig timing = {});

  void Reset() noexcept;
  Transitions Advance(const MatchInput& input,
                      MatchClockObserver* observer = nullptr);

  MatchPhase phase() const noexcept { return phase_; }
  uint64_t now_us() const noexcept { return now_us_; }
  uint64_t auto_start_us() const noexcept { return auto_start_us_; }
  uint64_t auto_end_us() const noexcept { return auto_end_us_; }
  uint64_t teleop_start_us() const noexcept { return teleop_start_us_; }
  uint64_t teleop_end_us() const noexcept { return teleop_end_us_; }
  bool teleop_started() const noexcept { return teleop_started_; }
  const MatchTimingConfig& timing() const noexcept { return timing_; }

  ::sim::MatchPeriod Period() const noexcept;
  uint64_t PeriodRemainingUs() const noexcept;
  double TimeRemainingS() const noexcept;
  FmsReport Fms(std::string_view game_specific_message = {}) const noexcept;
  void PopulateMatchState(::sim::MatchState& match, uint32_t blue_points_count,
                          uint32_t red_points_count,
                          uint16_t pieces_in_play_count) const noexcept;

 private:
  void BeginTeleop(uint64_t start_us, MatchClockObserver* observer);

  MatchTimingConfig timing_{};
  MatchPhase phase_{MatchPhase::kBefore};
  uint64_t now_us_{0};
  uint64_t auto_start_us_{0};
  uint64_t auto_end_us_{0};
  uint64_t teleop_start_us_{0};
  uint64_t teleop_end_us_{0};
  bool teleop_started_{false};
};

// Base GameRules implementing the standard FRC match-period FSM, deterministic
// SplitMix64 RNG, FmsReport computation, and sim::MatchState population with
// zero heap allocation after Attach().
class FrcMatchRulesBase : public GameRules {
 public:
  explicit FrcMatchRulesBase(const GameOptions& options,
                             MatchTimingConfig timing = {});

  bool ObserveMatch(const MatchInput& input) override;
  std::string_view failure() const override { return {}; }
  void Report(::sim::MatchState& match) const override;
  FmsReport Fms() const override;

 protected:
  // Period-transition hooks invoked from AdvanceClock().
  virtual void OnAutoStart() {}
  virtual void OnAutoEnd() {}
  virtual void OnTeleopStart() {}
  virtual void OnTeleopEnd() {}

  // Subclasses returning a Driver Station game-specific message override this.
  virtual std::string_view GameSpecificMessage() const { return {}; }

  void AdvanceClock(const MatchInput& input);
  void ResetMatchClock() noexcept { clock_.Reset(); }
  void ResetRandom() noexcept { random_ = SplitMix64(seed_); }
  void ResetRandom(uint64_t seed) noexcept {
    random_ = SplitMix64(seed == 0 ? seed_ : seed);
  }
  void ResetMatchState() noexcept;

  MatchPhase phase() const noexcept { return clock_.phase(); }
  uint64_t now_us() const noexcept { return clock_.now_us(); }
  uint64_t auto_start_us() const noexcept { return clock_.auto_start_us(); }
  uint64_t auto_end_us() const noexcept { return clock_.auto_end_us(); }
  uint64_t teleop_start_us() const noexcept { return clock_.teleop_start_us(); }
  uint64_t teleop_end_us() const noexcept { return clock_.teleop_end_us(); }
  bool teleop_started() const noexcept { return clock_.teleop_started(); }
  const MatchTimingConfig& timing() const noexcept { return clock_.timing(); }
  ::sim::MatchPeriod match_period() const noexcept { return clock_.Period(); }
  uint64_t period_remaining_us() const noexcept {
    return clock_.PeriodRemainingUs();
  }
  double time_remaining_s() const noexcept { return clock_.TimeRemainingS(); }

  uint64_t seed() const noexcept { return seed_; }
  SplitMix64& random() noexcept { return random_; }

  uint32_t blue_points_count() const noexcept { return blue_points_count_; }
  uint32_t red_points_count() const noexcept { return red_points_count_; }
  uint32_t blue_scored_count() const noexcept { return blue_scored_count_; }
  uint32_t red_scored_count() const noexcept { return red_scored_count_; }
  uint16_t pieces_in_play_count() const noexcept {
    return pieces_in_play_count_;
  }

  void SetBluePointsCount(uint32_t count) noexcept {
    blue_points_count_ = count;
  }
  void SetRedPointsCount(uint32_t count) noexcept { red_points_count_ = count; }
  void AddBluePoints(uint32_t delta) noexcept { blue_points_count_ += delta; }
  void AddRedPoints(uint32_t delta) noexcept { red_points_count_ += delta; }
  void SetBlueScoredCount(uint32_t count) noexcept {
    blue_scored_count_ = count;
  }
  void SetRedScoredCount(uint32_t count) noexcept { red_scored_count_ = count; }
  void AddBlueScored(uint32_t delta) noexcept { blue_scored_count_ += delta; }
  void AddRedScored(uint32_t delta) noexcept { red_scored_count_ += delta; }
  void SetPiecesInPlayCount(uint16_t count) noexcept {
    pieces_in_play_count_ = count;
  }

  void PopulateMatchState(::sim::MatchState& match, uint32_t blue_points_count,
                          uint32_t red_points_count,
                          uint16_t pieces_in_play_count) const noexcept {
    clock_.PopulateMatchState(match, blue_points_count, red_points_count,
                              pieces_in_play_count);
  }
  FmsReport BuildFmsReport(
      std::string_view game_specific_message = {}) const noexcept {
    return clock_.Fms(game_specific_message);
  }

 private:
  uint64_t seed_;
  SplitMix64 random_;
  FrcMatchClock clock_;
  uint32_t blue_points_count_{0};
  uint32_t red_points_count_{0};
  uint32_t blue_scored_count_{0};
  uint32_t red_scored_count_{0};
  uint16_t pieces_in_play_count_{0};
};

// Free-joint body addresses for one MuJoCo game piece.
struct PieceBody {
  int body_id{-1};
  int qpos{-1};
  int dof{-1};
};

// Resolved game-piece bodies, body_id -> piece index map (-1 for non-pieces),
// and the validated bounding radius of piece 0.
struct PieceBodies {
  std::vector<PieceBody> pieces;
  std::vector<int> piece_of_body;
  double radius_m{0.0};
};

// Returns true iff every element in [values, values + count) is finite.
// Returns false if count > 0 and values is null.
inline bool AllFinite(const double* values, std::size_t count) noexcept {
  if (count > 0 && values == nullptr) return false;
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) return false;
  }
  return true;
}

// Looks up a named site attached to the model's world body (body 0).
// Throws std::invalid_argument if missing or not on body 0.
int FindWorldSite(const mjModel_& model, std::string_view name,
                  std::string_view context = "frc match rules");

// Resolves `count` sequentially named free bodies (`<prefix><0..count-1>`,
// zero-padded to `index_width` digits when > 0). Validates that each body has
// one free joint and at least one geom, and that piece 0 has a positive finite
// bounding radius. Throws std::invalid_argument on any violation.
PieceBodies FindPieceBodies(const mjModel_& model, std::string_view prefix,
                            int count, int index_width = 0,
                            std::string_view context = "frc match rules");

// Validates up to `max_preloads` optional `<site_prefix><0..max_preloads-1>`
// sites (capped at `reserve_pieces.size()`) and places the corresponding
// reserve pieces at rest on those sites. Validates every matching site and
// target joint address before mutating `data` (fail-closed). Returns the number
// of reserve pieces placed.
std::size_t PlacePreloads(const mjModel_& model, mjData_& data,
                          std::span<const PieceBody> reserve_pieces,
                          int max_preloads = kDefaultMaxPreloads,
                          std::string_view site_prefix = "preload_",
                          std::string_view context = "frc match rules");

// Moves a free-joint piece to (x_m, y_m, z_m) with identity orientation and
// zero linear/angular velocity. Does nothing if any coordinate is non-finite.
void ParkPiece(mjData_& data, int qpos, int dof, double x_m, double y_m,
               double z_m) noexcept;

// Converts a positive finite delay in seconds to a step count >= 1 for the
// model's timestep. Throws std::invalid_argument if timestep or delay is not
// positive/finite or overflows safe bounds.
uint64_t ComputeDelaySteps(const mjModel_& model, double delay_s,
                           std::string_view context = "frc match rules");

}  // namespace talos::simulation::mujoco
