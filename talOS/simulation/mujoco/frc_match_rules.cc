#include "talOS/simulation/mujoco/frc_match_rules.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace talos::simulation::mujoco {

static_assert(std::is_same_v<mjtNum, double>,
              "FrcMatchRules helpers assume double-precision MuJoCo (mjtNum)");

namespace {

constexpr int kPositionComponents = 3;
constexpr int kFreeJointQposSize = 7;
constexpr int kFreeJointDofSize = 6;
constexpr int kQuatWOffset = 3;
constexpr int kQuatXOffset = 4;
constexpr int kQuatYOffset = 5;
constexpr int kQuatZOffset = 6;
constexpr double kMaxDelaySteps = 1e15;
constexpr double kDelayStepRoundEps = 1e-9;

[[noreturn]] void Refuse(std::string_view context, const std::string& message) {
  throw std::invalid_argument(std::string(context) + ": " + message);
}

std::string FormatIndexedName(std::string_view prefix, int index,
                              int index_width) {
  std::string digits = std::to_string(index);
  std::string out(prefix);
  if (index_width > 0 && static_cast<int>(digits.size()) < index_width) {
    out.append(static_cast<std::size_t>(index_width) - digits.size(), '0');
  }
  out.append(digits);
  return out;
}

}  // namespace

FrcMatchClock::FrcMatchClock(MatchTimingConfig timing) : timing_(timing) {
  if (timing_.auto_duration_us == 0 || timing_.teleop_duration_us == 0) {
    throw std::invalid_argument(
        "frc match clock: auto and teleop durations must be positive");
  }
}

void FrcMatchClock::Reset() noexcept {
  phase_ = MatchPhase::kBefore;
  now_us_ = 0;
  auto_start_us_ = 0;
  auto_end_us_ = 0;
  teleop_start_us_ = 0;
  teleop_end_us_ = 0;
  teleop_started_ = false;
}

void FrcMatchClock::BeginTeleop(uint64_t start_us,
                                MatchClockObserver* observer) {
  phase_ = MatchPhase::kTeleop;
  teleop_start_us_ = start_us;
  teleop_started_ = true;
  if (observer != nullptr) observer->OnTeleopStart();
}

FrcMatchClock::Transitions FrcMatchClock::Advance(
    const MatchInput& input, MatchClockObserver* observer) {
  Transitions transitions{};
  if (input.scheduled && input.schedule_us > now_us_) {
    now_us_ = input.schedule_us;
  }
  const bool starts = input.scheduled && input.enabled;
  using Mode = MatchInput::Mode;
  switch (phase_) {
    case MatchPhase::kBefore:
      if (starts && input.mode == Mode::kAutonomous) {
        phase_ = MatchPhase::kAuto;
        auto_start_us_ = now_us_;
        transitions.auto_started = true;
        if (observer != nullptr) observer->OnAutoStart();
      } else if (starts && input.mode == Mode::kTeleop) {
        transitions.teleop_started = true;
        BeginTeleop(now_us_, observer);
      }
      break;
    case MatchPhase::kAuto: {
      const uint64_t elapsed = now_us_ - auto_start_us_;
      if (input.mode != Mode::kAutonomous ||
          elapsed >= timing_.auto_duration_us) {
        auto_end_us_ = elapsed >= timing_.auto_duration_us
                           ? auto_start_us_ + timing_.auto_duration_us
                           : now_us_;
        phase_ = MatchPhase::kBetween;
        transitions.auto_ended = true;
        if (observer != nullptr) observer->OnAutoEnd();
        if (starts && input.mode == Mode::kTeleop) {
          transitions.teleop_started = true;
          BeginTeleop(now_us_, observer);
        }
      }
      break;
    }
    case MatchPhase::kBetween:
      if (starts && input.mode == Mode::kTeleop) {
        transitions.teleop_started = true;
        BeginTeleop(now_us_, observer);
      }
      break;
    case MatchPhase::kTeleop:
      if (now_us_ - teleop_start_us_ >= timing_.teleop_duration_us) {
        teleop_end_us_ = teleop_start_us_ + timing_.teleop_duration_us;
        phase_ = MatchPhase::kEnded;
        transitions.teleop_ended = true;
        if (observer != nullptr) observer->OnTeleopEnd();
      }
      break;
    case MatchPhase::kEnded:
      break;
  }
  return transitions;
}

::sim::MatchPeriod FrcMatchClock::Period() const noexcept {
  switch (phase_) {
    case MatchPhase::kBefore:
    case MatchPhase::kBetween:
      return ::sim::MatchPeriod::None;
    case MatchPhase::kAuto:
      return ::sim::MatchPeriod::Autonomous;
    case MatchPhase::kTeleop:
      return ::sim::MatchPeriod::Teleop;
    case MatchPhase::kEnded:
      return ::sim::MatchPeriod::Ended;
  }
  return ::sim::MatchPeriod::None;
}

uint64_t FrcMatchClock::PeriodRemainingUs() const noexcept {
  switch (phase_) {
    case MatchPhase::kBefore:
    case MatchPhase::kBetween:
    case MatchPhase::kEnded:
      return 0;
    case MatchPhase::kAuto: {
      const uint64_t elapsed =
          now_us_ >= auto_start_us_ ? now_us_ - auto_start_us_ : 0;
      return elapsed < timing_.auto_duration_us
                 ? timing_.auto_duration_us - elapsed
                 : 0;
    }
    case MatchPhase::kTeleop: {
      const uint64_t elapsed =
          now_us_ >= teleop_start_us_ ? now_us_ - teleop_start_us_ : 0;
      return elapsed < timing_.teleop_duration_us
                 ? timing_.teleop_duration_us - elapsed
                 : 0;
    }
  }
  return 0;
}

double FrcMatchClock::TimeRemainingS() const noexcept {
  return static_cast<double>(PeriodRemainingUs()) /
         static_cast<double>(kMicrosPerSecond);
}

FmsReport FrcMatchClock::Fms(
    std::string_view game_specific_message) const noexcept {
  FmsReport report;
  report.match_time_s = static_cast<float>(TimeRemainingS());
  const std::size_t length = std::min(game_specific_message.size(),
                                      report.game_specific_message.size());
  std::copy_n(game_specific_message.data(), length,
              report.game_specific_message.begin());
  return report;
}

void FrcMatchClock::PopulateMatchState(
    ::sim::MatchState& match, uint32_t blue_points_count,
    uint32_t red_points_count, uint16_t pieces_in_play_count) const noexcept {
  match = ::sim::MatchState(
      match.sample_time_ns(), now_us_, PeriodRemainingUs(), blue_points_count,
      red_points_count, /*shots_count=*/0, pieces_in_play_count, Period());
}

FrcMatchRulesBase::FrcMatchRulesBase(const GameOptions& options,
                                     MatchTimingConfig timing)
    : seed_(options.seed), random_(options.seed), clock_(timing) {}

bool FrcMatchRulesBase::ObserveMatch(const MatchInput& input) {
  AdvanceClock(input);
  return true;
}

void FrcMatchRulesBase::Report(::sim::MatchState& match) const {
  PopulateMatchState(match, blue_points_count_, red_points_count_,
                     pieces_in_play_count_);
}

FmsReport FrcMatchRulesBase::Fms() const {
  return BuildFmsReport(GameSpecificMessage());
}

void FrcMatchRulesBase::AdvanceClock(const MatchInput& input) {
  class Bridge final : public MatchClockObserver {
   public:
    explicit Bridge(FrcMatchRulesBase& rules) : rules_(rules) {}
    void OnAutoStart() override { rules_.OnAutoStart(); }
    void OnAutoEnd() override { rules_.OnAutoEnd(); }
    void OnTeleopStart() override { rules_.OnTeleopStart(); }
    void OnTeleopEnd() override { rules_.OnTeleopEnd(); }

   private:
    FrcMatchRulesBase& rules_;
  };
  Bridge bridge(*this);
  clock_.Advance(input, &bridge);
}

void FrcMatchRulesBase::ResetMatchState() noexcept {
  clock_.Reset();
  blue_points_count_ = 0;
  red_points_count_ = 0;
  blue_scored_count_ = 0;
  red_scored_count_ = 0;
  pieces_in_play_count_ = 0;
}

int FindWorldSite(const mjModel_& model, std::string_view name,
                  std::string_view context) {
  const std::string name_str(name);
  const int id = mj_name2id(&model, mjOBJ_SITE, name_str.c_str());
  if (id < 0) Refuse(context, "the model has no site '" + name_str + "'");
  if (model.site_bodyid[id] != 0) {
    Refuse(context, "site '" + name_str + "' is not on the world body");
  }
  return id;
}

PieceBodies FindPieceBodies(const mjModel_& model, std::string_view prefix,
                            int count, int index_width,
                            std::string_view context) {
  if (count < 0) Refuse(context, "piece count must be non-negative");
  if (index_width < 0)
    Refuse(context, "piece index width must be non-negative");
  if (model.nbody < 0) Refuse(context, "model has negative body count");

  PieceBodies result;
  result.pieces.resize(static_cast<std::size_t>(count));
  result.piece_of_body.assign(static_cast<std::size_t>(model.nbody), -1);
  for (int k = 0; k < count; ++k) {
    const std::string name = FormatIndexedName(prefix, k, index_width);
    const int body = mj_name2id(&model, mjOBJ_BODY, name.c_str());
    if (body < 0) {
      Refuse(context, "the model has no piece body '" + name + "'");
    }
    if (model.body_jntnum[body] != 1 ||
        model.jnt_type[model.body_jntadr[body]] != mjJNT_FREE ||
        model.body_geomnum[body] < 1) {
      Refuse(context, "piece body '" + name +
                          "' is not a free body with one free joint and a "
                          "geom");
    }
    const int joint = model.body_jntadr[body];
    result.piece_of_body[static_cast<std::size_t>(body)] = k;
    result.pieces[static_cast<std::size_t>(k)] = {
        body, model.jnt_qposadr[joint], model.jnt_dofadr[joint]};
    if (k == 0) {
      result.radius_m = model.geom_rbound[model.body_geomadr[body]];
      if (!(result.radius_m > 0.0) || !std::isfinite(result.radius_m)) {
        Refuse(context, "piece body '" + name +
                            "' has a non-positive or non-finite bounding "
                            "radius");
      }
    }
  }
  return result;
}

std::size_t PlacePreloads(const mjModel_& model, mjData_& data,
                          std::span<const PieceBody> reserve_pieces,
                          int max_preloads, std::string_view site_prefix,
                          std::string_view context) {
  if (max_preloads < 0) {
    Refuse(context, "max_preloads must be non-negative");
  }
  const std::size_t limit =
      std::min(static_cast<std::size_t>(max_preloads), reserve_pieces.size());
  std::vector<int> preload_sites;
  preload_sites.reserve(limit);
  for (int i = 0; i < max_preloads && preload_sites.size() < limit; ++i) {
    const std::string name = std::string(site_prefix) + std::to_string(i);
    const int site = mj_name2id(&model, mjOBJ_SITE, name.c_str());
    if (site < 0) continue;
    const mjtNum* site_pos =
        data.site_xpos +
        static_cast<std::ptrdiff_t>(kPositionComponents) * site;
    if (!AllFinite(site_pos, kPositionComponents)) {
      Refuse(context, "site '" + name + "' has a non-finite position");
    }
    preload_sites.push_back(site);
  }
  for (std::size_t placed = 0; placed < preload_sites.size(); ++placed) {
    const PieceBody& piece = reserve_pieces[placed];
    if (piece.qpos < 0 || piece.qpos + kFreeJointQposSize > model.nq ||
        piece.dof < 0 || piece.dof + kFreeJointDofSize > model.nv) {
      Refuse(context, "reserve piece has out-of-range joint addresses");
    }
  }
  for (std::size_t placed = 0; placed < preload_sites.size(); ++placed) {
    const mjtNum* pos =
        data.site_xpos + static_cast<std::ptrdiff_t>(kPositionComponents) *
                             preload_sites[placed];
    ParkPiece(data, reserve_pieces[placed].qpos, reserve_pieces[placed].dof,
              pos[0], pos[1], pos[2]);
  }
  return preload_sites.size();
}

void ParkPiece(mjData_& data, int qpos, int dof, double x_m, double y_m,
               double z_m) noexcept {
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(z_m)) {
    return;
  }
  mjtNum* q = data.qpos + qpos;
  q[0] = x_m;
  q[1] = y_m;
  q[2] = z_m;
  q[kQuatWOffset] = 1.0;
  q[kQuatXOffset] = 0.0;
  q[kQuatYOffset] = 0.0;
  q[kQuatZOffset] = 0.0;
  std::fill_n(data.qvel + dof, kFreeJointDofSize, 0.0);
}

uint64_t ComputeDelaySteps(const mjModel_& model, double delay_s,
                           std::string_view context) {
  if (!(delay_s > 0.0) || !std::isfinite(delay_s)) {
    Refuse(context, "delay is not positive and finite");
  }
  const double step_s = model.opt.timestep;
  if (!(step_s > 0.0) || !std::isfinite(step_s)) {
    Refuse(context, "model timestep is not positive and finite");
  }
  const double raw_delay = delay_s / step_s;
  if (!std::isfinite(raw_delay) || raw_delay > kMaxDelaySteps) {
    Refuse(context, "model timestep is too small for the return delay");
  }
  return static_cast<uint64_t>(
      std::max(1.0, std::ceil(raw_delay - kDelayStepRoundEps)));
}

}  // namespace talos::simulation::mujoco
