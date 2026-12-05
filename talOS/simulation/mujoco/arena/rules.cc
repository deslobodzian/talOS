#include "talOS/simulation/mujoco/arena/rules.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace talos::simulation::mujoco {

namespace {

constexpr int kPieceCount = 16;
constexpr int kReserveFirst = 8;
constexpr int kReserveCount = 8;
constexpr int kMaxPreloads = 8;
constexpr uint64_t kSecondUs = 1'000'000;
constexpr uint64_t kAutoUs = 20 * kSecondUs;
constexpr uint64_t kTeleopUs = 140 * kSecondUs;
constexpr double kReturnDelayS = 0.5;
constexpr double kMinReleaseMps = 3.0;
constexpr double kMaxReleaseMps = 5.0;
constexpr double kMaxReleaseYawRad = 20.0 * std::numbers::pi / 180.0;
constexpr double kParkX0M = 0.5;
constexpr double kParkY0M = -2.6;
constexpr double kParkPitchM = 0.2;
constexpr double kParkLiftM = 0.0005;

template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument("arena rules: " + message);
}

bool AllFinite(const mjtNum* values, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) return false;
  }
  return true;
}

int WorldSite(const mjModel& model, const std::string& name) {
  const int id = mj_name2id(&model, mjOBJ_SITE, name.c_str());
  if (id < 0) Refuse("the model has no site '" + name + "'");
  if (model.site_bodyid[id] != 0) {
    Refuse("site '" + name + "' is not on the world body");
  }
  return id;
}

enum class Status : uint8_t { kInPlay, kHeld, kReserve };
enum class Phase : uint8_t { kBefore, kAuto, kBetween, kTeleop, kEnded };

class ArenaRules final : public GameRules {
 public:
  explicit ArenaRules(const GameOptions& options)
      : seed_(options.seed), random_(options.seed) {}

  void Attach(const mjModel& model, mjData& data) override;
  bool ObserveMatch(const MatchInput& input) override {
    Advance(input);
    return true;
  }
  bool AfterStep(mjModel& model, mjData& data, uint64_t step,
                 const MatchInput& input) override;
  std::string_view failure() const override { return {}; }
  void Report(::sim::MatchState& match) const override;
  FmsReport Fms() const override;
  bool InPlay(int body) const override {
    if (body < 0 || static_cast<std::size_t>(body) >= piece_of_body_.size()) {
      return true;
    }
    const int piece = piece_of_body_[static_cast<std::size_t>(body)];
    return piece < 0 ||
           status_[static_cast<std::size_t>(piece)] == Status::kInPlay;
  }

 private:
  struct Piece {
    int qpos{-1};
    int dof{-1};
  };

  bool InGoal(const mjtNum* centre) const;
  void Advance(const MatchInput& input);
  void StartTeleop(uint64_t now_us);
  void SetStatus(std::size_t piece, Status next);
  void Park(mjData& data, std::size_t piece) const;
  bool ExitOccupied(const mjData& data) const;
  void Release(mjData& data, uint64_t step);

  uint64_t seed_;
  SplitMix64 random_;
  std::array<Piece, kPieceCount> pieces_{};
  std::array<Status, kPieceCount> status_{};
  std::array<uint64_t, kPieceCount> scored_step_{};
  std::array<uint16_t, kPieceCount> waiting_{};
  std::size_t waiting_head_{0};
  std::size_t waiting_size_{0};
  std::vector<int> piece_of_body_;
  std::array<double, 3> goal_at_{};
  std::array<double, 9> goal_axes_{};
  double goal_radius_m_{0.0};
  double goal_half_height_m_{0.0};
  std::array<double, 3> exit_at_{};
  std::array<double, 2> exit_heading_{};
  double radius_m_{0.0};
  uint64_t delay_steps_{1};
  uint32_t blue_points_{0};
  uint32_t blue_scored_{0};
  uint32_t in_play_{0};
  uint32_t held_{0};

  Phase phase_{Phase::kBefore};
  uint64_t now_us_{0};
  uint64_t auto_start_us_{0};
  uint64_t teleop_start_us_{0};
  bool teleop_started_{false};
  char game_letter_{'\0'};
};

void ArenaRules::Attach(const mjModel& model, mjData& data) {
  std::array<Piece, kPieceCount> pieces{};
  std::array<Status, kPieceCount> status{};
  status.fill(Status::kInPlay);
  std::vector<int> piece_of_body(static_cast<std::size_t>(model.nbody), -1);
  double radius_m = 0.0;
  for (int k = 0; k < kPieceCount; ++k) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "piece_%02d", k);
    const int body = mj_name2id(&model, mjOBJ_BODY, name.data());
    if (body < 0) {
      Refuse("the model has no piece body '" + std::string(name.data()) + "'");
    }
    if (model.body_jntnum[body] != 1 ||
        model.jnt_type[model.body_jntadr[body]] != mjJNT_FREE ||
        model.body_geomnum[body] < 1) {
      Refuse("piece body '" + std::string(name.data()) +
             "' is not a free body with one free joint and a geom");
    }
    const int joint = model.body_jntadr[body];
    piece_of_body[static_cast<std::size_t>(body)] = k;
    pieces[static_cast<std::size_t>(k)] = {model.jnt_qposadr[joint],
                                           model.jnt_dofadr[joint]};
    if (k == 0) {
      radius_m = model.geom_rbound[model.body_geomadr[body]];
      if (!(radius_m > 0.0) || !std::isfinite(radius_m)) {
        Refuse("piece body '" + std::string(name.data()) +
               "' has a non-positive or non-finite bounding radius");
      }
    }
  }
  for (int k = kReserveFirst; k < kReserveFirst + kReserveCount; ++k) {
    status[static_cast<std::size_t>(k)] = Status::kReserve;
  }

  const int goal = WorldSite(model, "blue_goal");
  if (model.site_type[goal] != mjGEOM_CYLINDER) {
    Refuse("site 'blue_goal' is not a cylinder");
  }
  const mjtNum* goal_xpos = At(data.site_xpos, 3, goal);
  const mjtNum* goal_xmat = At(data.site_xmat, 9, goal);
  if (!AllFinite(goal_xpos, 3) || !AllFinite(goal_xmat, 9)) {
    Refuse("site 'blue_goal' has a non-finite pose");
  }
  std::array<double, 3> goal_at{};
  std::array<double, 9> goal_axes{};
  std::copy_n(goal_xpos, 3, goal_at.begin());
  std::copy_n(goal_xmat, 9, goal_axes.begin());
  const double goal_radius_m = At(model.site_size, 3, goal)[0];
  const double goal_half_height_m = At(model.site_size, 3, goal)[1];
  if (!(goal_radius_m > 0.0) || !std::isfinite(goal_radius_m) ||
      !(goal_half_height_m > 0.0) || !std::isfinite(goal_half_height_m)) {
    Refuse("site 'blue_goal' has non-positive or non-finite size");
  }

  const int exit = WorldSite(model, "blue_goal_exit");
  const mjtNum* exit_xpos = At(data.site_xpos, 3, exit);
  const mjtNum* exit_xmat = At(data.site_xmat, 9, exit);
  if (!AllFinite(exit_xpos, 3) || !AllFinite(exit_xmat, 9)) {
    Refuse("site 'blue_goal_exit' has a non-finite pose");
  }
  const double hx = exit_xmat[0];
  const double hy = exit_xmat[3];
  const double norm = std::hypot(hx, hy);
  if (!(norm > 1e-6) || !std::isfinite(norm)) {
    Refuse("site 'blue_goal_exit' has a vertical +x axis");
  }
  const std::array<double, 3> exit_at = {exit_xpos[0], exit_xpos[1],
                                         exit_xpos[2]};
  const std::array<double, 2> exit_heading = {hx / norm, hy / norm};

  const double step_s = model.opt.timestep;
  if (!(step_s > 0.0) || !std::isfinite(step_s)) {
    Refuse("model timestep is not positive and finite");
  }
  const double raw_delay = kReturnDelayS / step_s;
  constexpr double kMaxDelaySteps = 1e15;
  if (!std::isfinite(raw_delay) || raw_delay > kMaxDelaySteps) {
    Refuse("model timestep is too small for the return delay");
  }
  const uint64_t delay_steps =
      static_cast<uint64_t>(std::max(1.0, std::ceil(raw_delay - 1e-9)));

  std::vector<int> preload_sites;
  preload_sites.reserve(kMaxPreloads);
  for (int i = 0; i < kMaxPreloads; ++i) {
    const std::string name = "preload_" + std::to_string(i);
    const int site = mj_name2id(&model, mjOBJ_SITE, name.c_str());
    if (site < 0) continue;
    if (!AllFinite(At(data.site_xpos, 3, site), 3)) {
      Refuse("site '" + name + "' has a non-finite position");
    }
    preload_sites.push_back(site);
  }
  for (std::size_t placed = 0; placed < preload_sites.size(); ++placed) {
    const auto k = static_cast<std::size_t>(kReserveFirst) + placed;
    mjtNum* q = data.qpos + pieces[k].qpos;
    std::copy_n(At(data.site_xpos, 3, preload_sites[placed]), 3, q);
    q[3] = 1.0;
    q[4] = q[5] = q[6] = 0.0;
    std::fill_n(data.qvel + pieces[k].dof, 6, 0.0);
    status[k] = Status::kInPlay;
  }

  random_ = SplitMix64(seed_);
  pieces_ = pieces;
  status_ = status;
  scored_step_.fill(0);
  waiting_.fill(0);
  waiting_head_ = 0;
  waiting_size_ = 0;
  piece_of_body_ = std::move(piece_of_body);
  goal_at_ = goal_at;
  goal_axes_ = goal_axes;
  goal_radius_m_ = goal_radius_m;
  goal_half_height_m_ = goal_half_height_m;
  exit_at_ = exit_at;
  exit_heading_ = exit_heading;
  radius_m_ = radius_m;
  delay_steps_ = delay_steps;
  blue_points_ = 0;
  blue_scored_ = 0;
  in_play_ = static_cast<uint32_t>(
      std::count(status_.begin(), status_.end(), Status::kInPlay));
  held_ = 0;
  phase_ = Phase::kBefore;
  now_us_ = 0;
  auto_start_us_ = 0;
  teleop_start_us_ = 0;
  teleop_started_ = false;
  game_letter_ = '\0';
}

bool ArenaRules::InGoal(const mjtNum* centre) const {
  if (!AllFinite(centre, 3)) return false;
  const std::array<double, 3> d = {centre[0] - goal_at_[0],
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

void ArenaRules::StartTeleop(uint64_t now_us) {
  phase_ = Phase::kTeleop;
  teleop_start_us_ = now_us;
  teleop_started_ = true;
  game_letter_ = random_.Uniform() < 0.5 ? 'A' : 'B';
}

void ArenaRules::Advance(const MatchInput& input) {
  if (input.scheduled && input.schedule_us > now_us_) {
    now_us_ = input.schedule_us;
  }
  const bool starts = input.scheduled && input.enabled;
  using Mode = MatchInput::Mode;
  switch (phase_) {
    case Phase::kBefore:
      if (starts && input.mode == Mode::kAutonomous) {
        phase_ = Phase::kAuto;
        auto_start_us_ = now_us_;
      } else if (starts && input.mode == Mode::kTeleop) {
        StartTeleop(now_us_);
      }
      break;
    case Phase::kAuto: {
      const uint64_t elapsed = now_us_ - auto_start_us_;
      if (input.mode != Mode::kAutonomous || elapsed >= kAutoUs) {
        phase_ = Phase::kBetween;
        if (starts && input.mode == Mode::kTeleop) StartTeleop(now_us_);
      }
      break;
    }
    case Phase::kBetween:
      if (starts && input.mode == Mode::kTeleop) StartTeleop(now_us_);
      break;
    case Phase::kTeleop:
      if (now_us_ - teleop_start_us_ >= kTeleopUs) {
        phase_ = Phase::kEnded;
      }
      break;
    case Phase::kEnded:
      break;
  }
}

void ArenaRules::SetStatus(std::size_t piece, Status next) {
  const Status was = status_[piece];
  if (was == next) return;
  if (was == Status::kInPlay) --in_play_;
  if (was == Status::kHeld) --held_;
  if (next == Status::kInPlay) ++in_play_;
  if (next == Status::kHeld) ++held_;
  status_[piece] = next;
}

void ArenaRules::Park(mjData& data, std::size_t piece) const {
  mjtNum* q = data.qpos + pieces_[piece].qpos;
  q[0] = kParkX0M + kParkPitchM * static_cast<double>(piece);
  q[1] = kParkY0M;
  q[2] = radius_m_ + kParkLiftM;
  q[3] = 1.0;
  q[4] = q[5] = q[6] = 0.0;
  std::fill_n(data.qvel + pieces_[piece].dof, 6, 0.0);
}

bool ArenaRules::ExitOccupied(const mjData& data) const {
  const double clear = 2.0 * radius_m_;
  for (const Piece& piece : pieces_) {
    const mjtNum* p = data.qpos + piece.qpos;
    if (!AllFinite(p, 3)) continue;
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
      kMinReleaseMps + (kMaxReleaseMps - kMinReleaseMps) * random_.Uniform();
  const double yaw = (2.0 * random_.Uniform() - 1.0) * kMaxReleaseYawRad;
  waiting_head_ = (waiting_head_ + 1) % waiting_.size();
  --waiting_size_;
  mjtNum* q = data.qpos + pieces_[piece].qpos;
  q[0] = exit_at_[0];
  q[1] = exit_at_[1];
  q[2] = exit_at_[2];
  q[3] = 1.0;
  q[4] = q[5] = q[6] = 0.0;
  mjtNum* v = data.qvel + pieces_[piece].dof;
  std::fill_n(v, 6, 0.0);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  v[0] = speed * (c * exit_heading_[0] - s * exit_heading_[1]);
  v[1] = speed * (s * exit_heading_[0] + c * exit_heading_[1]);
  SetStatus(piece, Status::kInPlay);
}

bool ArenaRules::AfterStep(mjModel& /*model*/, mjData& data, uint64_t step,
                           const MatchInput& input) {
  Advance(input);
  for (std::size_t k = 0; k < pieces_.size(); ++k) {
    if (status_[k] != Status::kInPlay) continue;
    const mjtNum* velocity = data.qvel + pieces_[k].dof;
    if (!AllFinite(velocity, 6) || !(velocity[2] < 0.0)) continue;
    const mjtNum* centre = data.qpos + pieces_[k].qpos;
    if (!InGoal(centre)) continue;
    ++blue_scored_;
    if (phase_ == Phase::kAuto || phase_ == Phase::kTeleop) {
      ++blue_points_;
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

void ArenaRules::Report(::sim::MatchState& match) const {
  uint64_t remaining_us = 0;
  ::sim::MatchPeriod period = ::sim::MatchPeriod::None;
  switch (phase_) {
    case Phase::kBefore:
    case Phase::kBetween:
      break;
    case Phase::kAuto: {
      period = ::sim::MatchPeriod::Autonomous;
      const uint64_t elapsed =
          now_us_ >= auto_start_us_ ? now_us_ - auto_start_us_ : 0;
      remaining_us = elapsed < kAutoUs ? kAutoUs - elapsed : 0;
      break;
    }
    case Phase::kTeleop: {
      period = ::sim::MatchPeriod::Teleop;
      const uint64_t elapsed =
          now_us_ >= teleop_start_us_ ? now_us_ - teleop_start_us_ : 0;
      remaining_us = elapsed < kTeleopUs ? kTeleopUs - elapsed : 0;
      break;
    }
    case Phase::kEnded:
      period = ::sim::MatchPeriod::Ended;
      break;
  }
  match = ::sim::MatchState(
      match.sample_time_ns(), now_us_, remaining_us, blue_points_,
      /*red_points_count=*/0, /*blue_auto_points_count=*/0,
      /*red_auto_points_count=*/0, blue_scored_, /*red_scored_count=*/0,
      /*shots_count=*/0, static_cast<uint16_t>(in_play_),
      static_cast<uint16_t>(held_), period, /*stage_index=*/0,
      phase_ == Phase::kAuto || phase_ == Phase::kTeleop,
      /*red_scoring_active=*/false, /*blue_inactive_first=*/false,
      /*tie_drawn=*/false);
}

FmsReport ArenaRules::Fms() const {
  ::sim::MatchState match{};
  Report(match);
  FmsReport report;
  report.match_time_s =
      static_cast<float>(static_cast<double>(match.period_remaining_us()) /
                         static_cast<double>(kSecondUs));
  if (teleop_started_) {
    report.game_specific_message[0] = game_letter_;
  }
  return report;
}

}  // namespace

std::unique_ptr<GameRules> MakeArenaRules(const GameOptions& options) {
  return std::make_unique<ArenaRules>(options);
}

std::unique_ptr<GameRules> MakeGatewayGameRules(const GameOptions& options) {
  return MakeArenaRules(options);
}

}  // namespace talos::simulation::mujoco
