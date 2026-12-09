#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

#include "sim/sim_descriptor.h"
#include "sim/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/sim_rings.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/plant_clock.h"

namespace talos::simulation::mujoco {

namespace {

// The game message a packet carries is the game's, whole.
static_assert(std::tuple_size_v<decltype(FmsReport::game_specific_message)> ==
              driver_station::kMaxGameMessageLength);

constexpr int64_t kReportPeriodNs = 1'000'000'000;
constexpr double kVisionBackingClearanceM = 0.02;

// sim.GamePieces's three coordinate arrays and its in-play flags hold
// kMaxGamePieces entries after its 16 B header.
static_assert(sizeof(::sim::GamePieces) == 16 + kMaxGamePieces * 13);
static_assert(sizeof(::sim::WheelContacts) == 144);
static_assert(sizeof(::sim::VisionVisibility) == 112);

struct ScopedHook {
  explicit ScopedHook(bool& active) : active_(active) { active_ = true; }
  ~ScopedHook() { active_ = false; }
  ScopedHook(const ScopedHook&) = delete;
  ScopedHook& operator=(const ScopedHook&) = delete;
  bool& active_;
};

}  // namespace

void MujocoGatewayExtension::ReportClock(std::string_view why) {
  if (options_.log == nullptr || backend_ == nullptr) return;
  std::array<char, 96> clock{};
  FormatPlantClock(clock, backend_->plant_time());
  char line[256];
  const char* ptr = why.empty() ? "" : why.data();
  const int len = static_cast<int>(std::min(why.size(), sizeof(line)));
  std::snprintf(line, sizeof(line), "mujoco_gateway: %.*s: %s\n", len, ptr,
                clock.data());
  *options_.log << line << std::flush;
}

event::Manifest MujocoGatewayExtension::Topics() const {
  return {
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kMatchState,
          .message_bytes = sizeof(::sim::MatchState),
          .alignment = alignof(::sim::MatchState),
          .schema = schema::Of<::sim::MatchState>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kPieces,
          .message_bytes = sizeof(::sim::GamePieces),
          .alignment = alignof(::sim::GamePieces),
          .schema = schema::Of<::sim::GamePieces>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kWheels,
          .message_bytes = sizeof(::sim::WheelContacts),
          .alignment = alignof(::sim::WheelContacts),
          .schema = schema::Of<::sim::WheelContacts>(),
      },
      {
          .kind = event::SourceKind::SENDER,
          .name = ::sim::topics::kVision,
          .message_bytes = sizeof(::sim::VisionVisibility),
          .alignment = alignof(::sim::VisionVisibility),
          .schema = schema::Of<::sim::VisionVisibility>(),
      },
  };
}

uint32_t MujocoGatewayExtension::TopicSlots(std::size_t index) const {
  return index == 1 ? static_cast<uint32_t>(hardware::sim::kPiecesSlots) : 0;
}

void MujocoGatewayExtension::Counts(std::span<TopicCount> out) const {
  if (!out.empty()) out[0] = match_count_;
  if (out.size() > 1) out[1] = pieces_count_;
  if (out.size() > 2) out[2] = wheels_count_;
  if (out.size() > 3) out[3] = vision_count_;
}

void MujocoGatewayExtension::BeforeTick(const TickInput& tick) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::BeforeTick called reentrantly");
  }
  ScopedHook guard(in_hook_);
  if (plant_ != nullptr) plant_->SetMatchInput(MatchInputOf(tick));
}

void MujocoGatewayExtension::Stamp(FmsStamp& fms) {
  if (game_ == nullptr) return;
  const FmsReport report = game_->Fms();
  fms.match_time_s =
      std::isfinite(report.match_time_s) ? report.match_time_s : 0.0F;
  static_assert(sizeof(report.game_specific_message) ==
                sizeof(fms.game_specific_message));
  fms.game_specific_message = report.game_specific_message;
}

MatchInput MatchInputOf(const TickInput& tick) {
  MatchInput input;
  if (tick.driver_station != nullptr) {
    namespace ds = driver_station;
    const uint32_t flags = tick.driver_station->fms.flags;
    // The gateway's own enable, and the mode a Driver Station shows (its
    // bits only while one is attached).
    input.enabled = ds::GatewayEnabled(flags);
    const uint32_t shown = ds::ShownFlags(flags);
    if ((shown & ds::kTest) != 0) {
      input.mode = MatchInput::Mode::kTest;
    } else if ((shown & ds::kAutonomous) != 0) {
      input.mode = MatchInput::Mode::kAutonomous;
    } else if ((shown & ds::kTeleop) != 0) {
      input.mode = MatchInput::Mode::kTeleop;
    }
    input.red_alliance =
        tick.driver_station->fms.alliance == ds::Alliance::kRed;
  }
  input.scheduled = tick.schedule_us.has_value();
  input.schedule_us = tick.schedule_us.value_or(0);
  return input;
}

void MujocoGatewayExtension::AfterTick(uint64_t now_us) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::AfterTick called reentrantly");
  }
  if (plant_ == nullptr || backend_ == nullptr) return;
  ScopedHook guard(in_hook_);
  if (!table_printed_) {  // the first tick, after the gateway bound the plant
    if (options_.log != nullptr) {
      *options_.log << plant_->binding_table() << std::flush;
    }
    table_printed_ = true;
  }
  if (const std::string_view failure = plant_->failure(); !failure.empty()) {
    ReportClock("the world failed");
    throw std::runtime_error("mujoco_gateway: " + std::string(failure));
  }
  PublishMatch(now_us);
  if (shooters_ != nullptr && options_.log != nullptr) {
    shooters_->ReportHolds(*plant_->model(), *options_.log);
  }
  if (ticks_ % pieces_every_ == 0) {
    PublishPieces(now_us);
    if (plant_->wheel_count() > 0) PublishWheels(now_us);
  }
  if (vision_enabled_) PublishVision(now_us);
  ++ticks_;
  const auto& time = backend_->plant_time();
  if (time.dropped_us > reported_dropped_us_) {
    const int64_t now_ns =
        options_.wall_clock_ns ? options_.wall_clock_ns() : int64_t{0};
    if (!dilation_logged_ ||
        (now_ns >= dilation_logged_ns_ &&
         now_ns - dilation_logged_ns_ >= kReportPeriodNs)) {
      ReportClock("time dilation, the host ran slower than real time");
      reported_dropped_us_ = time.dropped_us;
      dilation_logged_ns_ = now_ns;
      dilation_logged_ = true;
    }
  }
  const uint64_t excursions = plant_->overspeed_excursions();
  if (excursions > reported_excursions_) {
    const int64_t now_ns =
        options_.wall_clock_ns ? options_.wall_clock_ns() : int64_t{0};
    if (!overspeed_logged_ ||
        (now_ns >= overspeed_logged_ns_ &&
         now_ns - overspeed_logged_ns_ >= kReportPeriodNs)) {
      if (options_.log != nullptr) {
        *options_.log << "mujoco_gateway: " << excursions
                      << " overspeed excursions so far (a bound rotor above "
                      << hardware::Gateway::kMaxRotorRps
                      << " rps; check the model's inertia and gear)\n"
                      << std::flush;
      }
      reported_excursions_ = excursions;
      overspeed_logged_ns_ = now_ns;
      overspeed_logged_ = true;
    }
  }
}

void MujocoGatewayExtension::PublishMatch(uint64_t now_us) {
  match_ = ::sim::MatchState{};
  if (game_ != nullptr) game_->Report(match_);
  // The tick's node-clock time, the clock /sim/state is stamped on.
  const uint64_t sample_time_ns = now_us * 1000;
  match_.mutate_sample_time_ns(sample_time_ns);
  const uint64_t shots = shooters_ != nullptr ? shooters_->shots() : 0;
  match_.mutate_shots_count(static_cast<uint32_t>(
      std::min<uint64_t>(shots, std::numeric_limits<uint32_t>::max())));
  if (!publisher_) return;
  const auto status = publisher_->write(match_);
  if (status == WriteResult::SUCCESS) {
    ++match_count_.samples;
    match_count_.sequence = status.sequence;
    match_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++match_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishPieces(uint64_t now_us) {
  const mjData& data = *plant_->data();
  const uint64_t sample_time_ns = now_us * 1000;
  pieces_.mutate_sample_time_ns(sample_time_ns);
  auto& x = *pieces_.mutable_x_m();
  auto& y = *pieces_.mutable_y_m();
  auto& z = *pieces_.mutable_z_m();
  auto& in_play = *pieces_.mutable_in_play();
  for (std::size_t i = 0; i < piece_bodies_.size(); ++i) {
    const int body = piece_bodies_[i];
    const mjtNum* at = data.xpos + static_cast<std::ptrdiff_t>(body) * 3;
    const auto index = static_cast<flatbuffers::uoffset_t>(i);
    x.Mutate(index, static_cast<float>(at[0]));
    y.Mutate(index, static_cast<float>(at[1]));
    z.Mutate(index, static_cast<float>(at[2]));
    in_play.Mutate(index, game_ == nullptr || game_->InPlay(body));
  }
  if (!pieces_publisher_) return;
  const auto status = pieces_publisher_->write(pieces_);
  if (status == WriteResult::SUCCESS) {
    ++pieces_count_.samples;
    pieces_count_.sequence = status.sequence;
    pieces_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++pieces_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishWheels(uint64_t now_us) {
  std::array<WheelContactSample, kMaxWheelModules> samples{};
  const std::size_t count = plant_->QueryWheelContacts(samples);
  const uint64_t sample_time_ns = now_us * 1000;
  wheels_ = ::sim::WheelContacts{};
  wheels_.mutate_sample_time_ns(sample_time_ns);
  wheels_.mutate_wheel_count(static_cast<uint32_t>(count));
  auto& steer = *wheels_.mutable_steer_rad();
  auto& speed = *wheels_.mutable_wheel_speed_rps();
  auto& normal = *wheels_.mutable_normal_force_n();
  auto& slip = *wheels_.mutable_slip_mps();
  for (std::size_t i = 0; i < count; ++i) {
    const auto idx = static_cast<flatbuffers::uoffset_t>(i);
    steer.Mutate(idx, samples[i].steer_rad);
    speed.Mutate(idx, samples[i].wheel_speed_rps);
    normal.Mutate(idx, samples[i].normal_force_n);
    slip.Mutate(idx, samples[i].slip_mps);
  }
  if (!wheels_publisher_) return;
  const auto status = wheels_publisher_->write(wheels_);
  if (status == WriteResult::SUCCESS) {
    ++wheels_count_.samples;
    wheels_count_.sequence = status.sequence;
    wheels_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++wheels_count_.dropped;
  }
}

void MujocoGatewayExtension::PublishVision(uint64_t now_us) {
  const mjData& data = *plant_->data();
  const int root = plant_->robot_root_body();
  const mjtNum* root_pos = data.xpos + static_cast<std::ptrdiff_t>(3) * root;
  const mjtNum* root_mat = data.xmat + static_cast<std::ptrdiff_t>(9) * root;

  const uint64_t sample_time_ns = now_us * 1000;
  vision_ = ::sim::VisionVisibility{};
  vision_.mutate_sample_time_ns(sample_time_ns);
  const std::size_t cam_count =
      std::min(vision_cameras_.size(), kMaxVisionCameras);
  vision_.mutate_camera_count(static_cast<uint32_t>(cam_count));
  vision_.mutate_tag_count(static_cast<uint32_t>(vision_tags_.size()));
  auto& ids = *vision_.mutable_camera_id();
  auto& masks = *vision_.mutable_visible_tag_mask();
  for (std::size_t c = 0; c < cam_count; ++c) {
    const VisionCamera& cam = vision_cameras_[c];
    const std::array<double, 3> cam_field = {
        root_pos[0] + root_mat[0] * cam.pos_m[0] + root_mat[1] * cam.pos_m[1] +
            root_mat[2] * cam.pos_m[2],
        root_pos[1] + root_mat[3] * cam.pos_m[0] + root_mat[4] * cam.pos_m[1] +
            root_mat[5] * cam.pos_m[2],
        root_pos[2] + root_mat[6] * cam.pos_m[0] + root_mat[7] * cam.pos_m[1] +
            root_mat[8] * cam.pos_m[2],
    };
    uint64_t mask = 0;
    for (const VisionTag& tag : vision_tags_) {
      if (tag.id < 1 || tag.id > 64) continue;
      const double facing = tag.normal[0] * (cam_field[0] - tag.pos_m[0]) +
                            tag.normal[1] * (cam_field[1] - tag.pos_m[1]) +
                            tag.normal[2] * (cam_field[2] - tag.pos_m[2]);
      if (!(facing > 1e-6)) continue;
      bool clear = true;
      for (const auto& pt : tag.points) {
        if (!plant_->IsRayClear(cam_field.data(), pt.data(),
                                kVisionBackingClearanceM, root)) {
          clear = false;
          break;
        }
      }
      if (clear) {
        mask |= (uint64_t{1} << static_cast<unsigned>(tag.id - 1));
      }
    }
    const auto idx = static_cast<flatbuffers::uoffset_t>(c);
    ids.Mutate(idx, cam.camera_id);
    masks.Mutate(idx, mask);
  }
  if (!vision_publisher_) return;
  const auto status = vision_publisher_->write(vision_);
  if (status == WriteResult::SUCCESS) {
    ++vision_count_.samples;
    vision_count_.sequence = status.sequence;
    vision_count_.last_ns = static_cast<int64_t>(sample_time_ns);
  } else {
    ++vision_count_.dropped;
  }
}

void MujocoGatewayExtension::Finish() {
  if (plant_ == nullptr || backend_ == nullptr || options_.summary == nullptr) {
    return;
  }
  std::array<char, 96> clock{};
  FormatPlantClock(clock, backend_->plant_time());
  const char* period = ::sim::EnumNameMatchPeriod(match_.period());
  char line[256];
  std::snprintf(line, sizeof(line),
                "mujoco_gateway: %s overspeed_excursions=%llu period=%s "
                "blue_points=%u red_points=%u shots=%u\n",
                clock.data(),
                static_cast<unsigned long long>(plant_->overspeed_excursions()),
                period != nullptr ? period : "Unknown",
                match_.blue_points_count(), match_.red_points_count(),
                match_.shots_count());
  *options_.summary << line << std::flush;
}

}  // namespace talos::simulation::mujoco
