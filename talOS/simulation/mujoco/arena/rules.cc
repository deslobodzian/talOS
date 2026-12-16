#include "talOS/simulation/mujoco/arena/rules.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/simulation/mujoco/frc_match_rules.h"

namespace talos::simulation::mujoco {

namespace {

constexpr std::string_view kArenaContext = "arena rules";
constexpr int kPieceCount = 16;
constexpr int kPieceIndexWidth = 2;
constexpr int kReserveFirst = 8;
constexpr int kReserveCount = 8;
constexpr int kMaxPreloads = 8;
constexpr int kVec3Stride = 3;
constexpr int kMat3Stride = 9;
constexpr int kFreeJointDofCount = 6;
constexpr double kDegreesPerHalfTurn = 180.0;
constexpr double kReturnDelayS = 0.5;
constexpr double kMinReleaseMps = 3.0;
constexpr double kMaxReleaseMps = 5.0;
constexpr double kMaxReleaseYawRad =
    20.0 * std::numbers::pi / kDegreesPerHalfTurn;
constexpr double kParkX0M = 0.5;
constexpr double kParkY0M = -2.6;
constexpr double kParkPitchM = 0.2;
constexpr double kParkLiftM = 0.0005;
constexpr double kMinHeadingNorm = 1e-6;
constexpr double kGameLetterSplit = 0.5;

template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(std::string(kArenaContext) + ": " + message);
}

enum class Status : uint8_t { kInPlay, kHeld, kReserve };

class ArenaRules final : public FrcMatchRulesBase {
 public:
  explicit ArenaRules(const GameOptions& options)
      : FrcMatchRulesBase(options) {}

  void Attach(const mjModel& model, mjData& data) override;
  bool AfterStep(mjModel& model, mjData& data, uint64_t step,
                 const MatchInput& input) override;
  void Reset(const mjModel& model, mjData& data, uint64_t seed = 0) override;
  bool InPlay(int body) const override {
    if (body < 0 || static_cast<std::size_t>(body) >= piece_of_body_.size()) {
      return true;
    }
    const int piece = piece_of_body_[static_cast<std::size_t>(body)];
    return piece < 0 ||
           status_[static_cast<std::size_t>(piece)] == Status::kInPlay;
  }

 protected:
  void OnTeleopStart() override {
    game_letter_ = random().Uniform() < kGameLetterSplit ? 'A' : 'B';
  }

  std::string_view GameSpecificMessage() const override {
    if (!teleop_started()) return {};
    return std::string_view(&game_letter_, 1);
  }

 private:
  bool InGoal(const mjtNum* centre) const;
  void SetStatus(std::size_t piece, Status next);
  void Park(mjData& data, std::size_t piece) const;
  bool ExitOccupied(const mjData& data) const;
  void Release(mjData& data, uint64_t step);

  std::array<PieceBody, kPieceCount> pieces_{};
  std::array<Status, kPieceCount> status_{};
  std::array<uint64_t, kPieceCount> scored_step_{};
  std::array<uint16_t, kPieceCount> waiting_{};
  std::size_t waiting_head_{0};
  std::size_t waiting_size_{0};
  std::vector<int> piece_of_body_;
  std::array<double, kVec3Stride> goal_at_{};
  std::array<double, kMat3Stride> goal_axes_{};
  double goal_radius_m_{0.0};
  double goal_half_height_m_{0.0};
  std::array<double, kVec3Stride> exit_at_{};
  std::array<double, 2> exit_heading_{};
  double radius_m_{0.0};
  uint64_t delay_steps_{1};
  uint16_t in_play_{0};
  char game_letter_{'\0'};
};

void ArenaRules::Attach(const mjModel& model, mjData& data) {
  PieceBodies resolved = FindPieceBodies(model, "piece_", kPieceCount,
                                         kPieceIndexWidth, kArenaContext);
  std::array<PieceBody, kPieceCount> pieces{};
  std::copy_n(resolved.pieces.begin(), kPieceCount, pieces.begin());
  std::array<Status, kPieceCount> status{};
  status.fill(Status::kInPlay);
  for (int k = kReserveFirst; k < kReserveFirst + kReserveCount; ++k) {
    status[static_cast<std::size_t>(k)] = Status::kReserve;
  }

  const int goal = FindWorldSite(model, "blue_goal", kArenaContext);
  if (model.site_type[goal] != mjGEOM_CYLINDER) {
    Refuse("site 'blue_goal' is not a cylinder");
  }
  const mjtNum* goal_xpos = At(data.site_xpos, kVec3Stride, goal);
  const mjtNum* goal_xmat = At(data.site_xmat, kMat3Stride, goal);
  if (!AllFinite(goal_xpos, kVec3Stride) ||
      !AllFinite(goal_xmat, kMat3Stride)) {
    Refuse("site 'blue_goal' has a non-finite pose");
  }
  std::array<double, kVec3Stride> goal_at{};
  std::array<double, kMat3Stride> goal_axes{};
  std::copy_n(goal_xpos, kVec3Stride, goal_at.begin());
  std::copy_n(goal_xmat, kMat3Stride, goal_axes.begin());
  const double goal_radius_m = At(model.site_size, kVec3Stride, goal)[0];
  const double goal_half_height_m = At(model.site_size, kVec3Stride, goal)[1];
  if (!(goal_radius_m > 0.0) || !std::isfinite(goal_radius_m) ||
      !(goal_half_height_m > 0.0) || !std::isfinite(goal_half_height_m)) {
    Refuse("site 'blue_goal' has non-positive or non-finite size");
  }

  const int exit = FindWorldSite(model, "blue_goal_exit", kArenaContext);
  const mjtNum* exit_xpos = At(data.site_xpos, kVec3Stride, exit);
  const mjtNum* exit_xmat = At(data.site_xmat, kMat3Stride, exit);
  if (!AllFinite(exit_xpos, kVec3Stride) ||
      !AllFinite(exit_xmat, kMat3Stride)) {
    Refuse("site 'blue_goal_exit' has a non-finite pose");
  }
  const double hx = exit_xmat[0];
  const double hy = exit_xmat[kVec3Stride];
  const double norm = std::hypot(hx, hy);
  if (!(norm > kMinHeadingNorm) || !std::isfinite(norm)) {
    Refuse("site 'blue_goal_exit' has a vertical +x axis");
  }
  const std::array<double, kVec3Stride> exit_at = {exit_xpos[0], exit_xpos[1],
                                                   exit_xpos[2]};
  const std::array<double, 2> exit_heading = {hx / norm, hy / norm};

  const uint64_t delay_steps =
      ComputeDelaySteps(model, kReturnDelayS, kArenaContext);

  const std::size_t preloads_placed = PlacePreloads(
      model, data,
      std::span<const PieceBody>(pieces).subspan(kReserveFirst, kReserveCount),
      kMaxPreloads, "preload_", kArenaContext);
  for (std::size_t placed = 0; placed < preloads_placed; ++placed) {
    status[static_cast<std::size_t>(kReserveFirst) + placed] = Status::kInPlay;
  }

  ResetRandom();
  ResetMatchState();
  pieces_ = pieces;
  status_ = status;
  scored_step_.fill(0);
  waiting_.fill(0);
  waiting_head_ = 0;
  waiting_size_ = 0;
  piece_of_body_ = std::move(resolved.piece_of_body);
  goal_at_ = goal_at;
  goal_axes_ = goal_axes;
  goal_radius_m_ = goal_radius_m;
  goal_half_height_m_ = goal_half_height_m;
  exit_at_ = exit_at;
  exit_heading_ = exit_heading;
  radius_m_ = resolved.radius_m;
  delay_steps_ = delay_steps;
  in_play_ = static_cast<uint16_t>(
      std::count(status_.begin(), status_.end(), Status::kInPlay));
  SetPiecesInPlayCount(in_play_);
  game_letter_ = '\0';
}

void ArenaRules::Reset(const mjModel& model, mjData& data, uint64_t seed) {
  status_.fill(Status::kInPlay);
  for (int k = kReserveFirst; k < kReserveFirst + kReserveCount; ++k) {
    status_[static_cast<std::size_t>(k)] = Status::kReserve;
  }
  const std::size_t preloads_placed = PlacePreloads(
      model, data,
      std::span<const PieceBody>(pieces_).subspan(kReserveFirst, kReserveCount),
      kMaxPreloads, "preload_", kArenaContext);
  for (std::size_t placed = 0; placed < preloads_placed; ++placed) {
    status_[static_cast<std::size_t>(kReserveFirst) + placed] = Status::kInPlay;
  }
  ResetRandom(seed);
  ResetMatchState();
  scored_step_.fill(0);
  waiting_.fill(0);
  waiting_head_ = 0;
  waiting_size_ = 0;
  in_play_ = static_cast<uint16_t>(
      std::count(status_.begin(), status_.end(), Status::kInPlay));
  SetPiecesInPlayCount(in_play_);
  game_letter_ = '\0';
}

bool ArenaRules::InGoal(const mjtNum* centre) const {
  if (!AllFinite(centre, kVec3Stride)) return false;
  const std::array<double, kVec3Stride> d = {centre[0] - goal_at_[0],
                                             centre[1] - goal_at_[1],
                                             centre[2] - goal_at_[2]};
  const auto& r = goal_axes_;
  const double x = r[0] * d[0] + r[3] * d[1] + r[6] * d[2];
  const double y = r[1] * d[0] + r[4] * d[1] + r[7] * d[2];
  const double z = r[2] * d[0] + r[5] * d[1] + r[8] * d[2];
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
         std::fabs(z) <= goal_half_height_m_ &&
         x * x + y * y < goal_radius_m_ * goal_radius_m_;
}

void ArenaRules::SetStatus(std::size_t piece, Status next) {
  const Status was = status_[piece];
  if (was == next) return;
  if (was == Status::kInPlay) --in_play_;
  if (next == Status::kInPlay) ++in_play_;
  status_[piece] = next;
  SetPiecesInPlayCount(in_play_);
}

void ArenaRules::Park(mjData& data, std::size_t piece) const {
  ParkPiece(data, pieces_[piece].qpos, pieces_[piece].dof,
            kParkX0M + kParkPitchM * static_cast<double>(piece), kParkY0M,
            radius_m_ + kParkLiftM);
}

bool ArenaRules::ExitOccupied(const mjData& data) const {
  const double clear = 2.0 * radius_m_;
  for (const PieceBody& piece : pieces_) {
    const mjtNum* p = data.qpos + piece.qpos;
    if (!AllFinite(p, kVec3Stride)) continue;
    const double dx = p[0] - exit_at_[0];
    const double dy = p[1] - exit_at_[1];
    const double dz = p[2] - exit_at_[2];
    if (dx * dx + dy * dy + dz * dz < clear * clear) return true;
  }
  return false;
}

void ArenaRules::Release(mjData& data, uint64_t step) {
  if (waiting_size_ == 0) return;
  const std::size_t piece = waiting_[waiting_head_];
  if (step < scored_step_[piece] || step - scored_step_[piece] < delay_steps_) {
    return;
  }
  if (ExitOccupied(data)) return;
  const double speed =
      kMinReleaseMps + (kMaxReleaseMps - kMinReleaseMps) * random().Uniform();
  const double yaw = (2.0 * random().Uniform() - 1.0) * kMaxReleaseYawRad;
  waiting_head_ = (waiting_head_ + 1) % waiting_.size();
  --waiting_size_;
  ParkPiece(data, pieces_[piece].qpos, pieces_[piece].dof, exit_at_[0],
            exit_at_[1], exit_at_[2]);
  mjtNum* v = data.qvel + pieces_[piece].dof;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  v[0] = speed * (c * exit_heading_[0] - s * exit_heading_[1]);
  v[1] = speed * (s * exit_heading_[0] + c * exit_heading_[1]);
  SetStatus(piece, Status::kInPlay);
}

bool ArenaRules::AfterStep(mjModel& /*model*/, mjData& data, uint64_t step,
                           const MatchInput& input) {
  AdvanceClock(input);
  for (std::size_t k = 0; k < pieces_.size(); ++k) {
    if (status_[k] != Status::kInPlay) continue;
    const mjtNum* velocity = data.qvel + pieces_[k].dof;
    if (!AllFinite(velocity, kFreeJointDofCount) || !(velocity[2] < 0.0)) {
      continue;
    }
    const mjtNum* centre = data.qpos + pieces_[k].qpos;
    if (!InGoal(centre)) continue;
    AddBlueScored(1);
    if (phase() == MatchPhase::kAuto || phase() == MatchPhase::kTeleop) {
      AddBluePoints(1);
    }
    Park(data, k);
    SetStatus(k, Status::kHeld);
    scored_step_[k] = step;
    waiting_[(waiting_head_ + waiting_size_) % waiting_.size()] =
        static_cast<uint16_t>(k);
    ++waiting_size_;
  }
  Release(data, step);
  return true;
}

}  // namespace

std::unique_ptr<GameRules> MakeArenaRules(const GameOptions& options) {
  return std::make_unique<ArenaRules>(options);
}

std::unique_ptr<GameRules> MakeGatewayGameRules(const GameOptions& options) {
  return MakeArenaRules(options);
}

}  // namespace talos::simulation::mujoco
