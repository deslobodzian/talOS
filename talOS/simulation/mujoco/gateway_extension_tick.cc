#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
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
#include "talOS/simulation/mujoco/plant_internal.h"
#include "talOS/simulation/mujoco/scripted_shooter.h"
#include "talOS/simulation/plant_clock.h"
#include "world/world_descriptor.h"

namespace talos::simulation::mujoco {

namespace {

// The game message a packet carries is the game's, whole.
static_assert(std::tuple_size_v<decltype(FmsReport::game_specific_message)> ==
              driver_station::kMaxGameMessageLength);

constexpr int64_t kReportPeriodNs = 1'000'000'000;
constexpr uint64_t kNsPerUs = 1000;
constexpr int kMaxVisionTagId = 64;
constexpr double kVisionBackingClearanceM = 0.02;
constexpr double kVisionMinFacingM = 1e-6;
// Real AprilTag quad detectors drop detections at steep grazing incidence
// (beyond ~75 deg off the tag surface normal).
constexpr double kDegreesPerHalfTurn = 180.0;
constexpr double kVisionMaxIncidenceDeg = 75.0;
constexpr double kVisionMaxIncidenceRad =
    kVisionMaxIncidenceDeg * std::numbers::pi / kDegreesPerHalfTurn;
// Generous multiplier on each tag's half-diagonal bounding radius
// (sqrt(2)/2 * size_m) so grazing tags with any corner inside the camera
// frustum or range never suffer false culls.
constexpr double kVisionFrustumMarginScale = 1.5;

std::array<double, 3> RotateByRowMajor(const mjtNum* mat,
                                       const std::array<double, 3>& vec) {
  return {
      mat[0] * vec[0] + mat[1] * vec[1] + mat[2] * vec[2],
      mat[3] * vec[0] + mat[4] * vec[1] + mat[5] * vec[2],
      mat[6] * vec[0] + mat[7] * vec[1] + mat[8] * vec[2],
  };
}

double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool AllFinite(const mjtNum* values, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) return false;
  }
  return true;
}

static_assert(sizeof(::sim::GamePieces) == 14232);
static_assert(sizeof(::sim::WheelContacts) == 144);
static_assert(sizeof(::sim::VisionVisibility) == 112);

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
      {
          .kind = event::SourceKind::SENDER,
          .name = std::string(kSimDetectionsTopic),
          .message_bytes = sizeof(world::ObjectDetectionFrame),
          .alignment = alignof(world::ObjectDetectionFrame),
          .schema = schema::Of<world::ObjectDetectionFrame>(),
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
  if (out.size() > 4) out[4] = detections_count_;
}

void MujocoGatewayExtension::BeforeTick(const TickInput& tick) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::BeforeTick called reentrantly");
  }
  internal::ScopedHook guard(in_hook_);
  if (plant_ == nullptr) return;
  plant_->SetMatchInput(MatchInputOf(tick));
  plant_->SetPush(tick.push);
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

template <class Message>
bool MujocoGatewayExtension::Sink(std::string_view topic,
                                  const Message& message, uint64_t now_us,
                                  TopicCount& count) {
  if (!options_.sink) return false;
  options_.sink(topic, std::as_bytes(std::span{&message, std::size_t{1}}));
  count.sequence = count.samples++;
  count.last_ns = static_cast<int64_t>(now_us * kNsPerUs);
  return true;
}

void MujocoGatewayExtension::AfterTick(uint64_t now_us) {
  if (in_hook_) {
    throw std::logic_error(
        "MujocoGatewayExtension::AfterTick called reentrantly");
  }
  if (plant_ == nullptr || backend_ == nullptr) return;
  internal::ScopedHook guard(in_hook_);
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
  if (vision_enabled_ && ticks_ % vision_every_ == 0) PublishVision(now_us);
  if (detections_enabled_ && ticks_ % detections_every_ == 0) {
    PublishDetections(now_us);
  }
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
  if (excursions < reported_excursions_) {
    // Match restart reset plant_->overspeed_excursions() back to 0.
    reported_excursions_ = 0;
    overspeed_logged_ = false;
  }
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
  if (Sink(::sim::topics::kMatchState, match_, now_us, match_count_)) return;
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
  constexpr double kQuatQuantizeScale = 32767.0;
  constexpr double kMinQuatNorm = 1e-9;
  const auto quantize_quat = [](double component) -> int16_t {
    return static_cast<int16_t>(
        std::lround(std::clamp(component, -1.0, 1.0) * kQuatQuantizeScale));
  };
  const mjData& data = *plant_->data();
  const uint64_t sample_time_ns = now_us * 1000;
  pieces_.mutate_sample_time_ns(sample_time_ns);
  auto& x = *pieces_.mutable_x_m();
  auto& y = *pieces_.mutable_y_m();
  auto& z = *pieces_.mutable_z_m();
  auto& in_play = *pieces_.mutable_in_play();
  auto& qw = *pieces_.mutable_qw_frac();
  auto& qx = *pieces_.mutable_qx_frac();
  auto& qy = *pieces_.mutable_qy_frac();
  auto& qz = *pieces_.mutable_qz_frac();
  for (std::size_t i = 0; i < piece_bodies_.size(); ++i) {
    const int body = piece_bodies_[i];
    const mjtNum* at = data.xpos + static_cast<std::ptrdiff_t>(body) * 3;
    const mjtNum* quat = data.xquat + static_cast<std::ptrdiff_t>(body) * 4;
    const auto index = static_cast<flatbuffers::uoffset_t>(i);
    x.Mutate(index, static_cast<float>(at[0]));
    y.Mutate(index, static_cast<float>(at[1]));
    z.Mutate(index, static_cast<float>(at[2]));
    in_play.Mutate(index, game_ == nullptr || game_->InPlay(body));
    double qw_val = 1.0;
    double qx_val = 0.0;
    double qy_val = 0.0;
    double qz_val = 0.0;
    if (AllFinite(quat, 4)) {
      const double norm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] +
                                    quat[2] * quat[2] + quat[3] * quat[3]);
      if (std::isfinite(norm) && norm > kMinQuatNorm) {
        qw_val = quat[0] / norm;
        qx_val = quat[1] / norm;
        qy_val = quat[2] / norm;
        qz_val = quat[3] / norm;
      }
    }
    qw.Mutate(index, quantize_quat(qw_val));
    qx.Mutate(index, quantize_quat(qx_val));
    qy.Mutate(index, quantize_quat(qy_val));
    qz.Mutate(index, quantize_quat(qz_val));
  }
  if (Sink(::sim::topics::kPieces, pieces_, now_us, pieces_count_)) return;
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
  if (Sink(::sim::topics::kWheels, wheels_, now_us, wheels_count_)) return;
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
  const bool pose_finite = AllFinite(root_pos, 3) && AllFinite(root_mat, 9);
  for (std::size_t c = 0; c < cam_count; ++c) {
    const VisionCamera& cam = vision_cameras_[c];
    uint64_t mask = 0;
    if (pose_finite) {
      const std::array<double, 3> cam_offset =
          RotateByRowMajor(root_mat, cam.pos_m);
      const std::array<double, 3> cam_field = {
          root_pos[0] + cam_offset[0],
          root_pos[1] + cam_offset[1],
          root_pos[2] + cam_offset[2],
      };
      const std::array<double, 3> cam_fwd =
          RotateByRowMajor(root_mat, cam.fwd_robot);
      const std::array<double, 3> cam_left =
          RotateByRowMajor(root_mat, cam.left_robot);
      const std::array<double, 3> cam_up =
          RotateByRowMajor(root_mat, cam.up_robot);
      const double min_cos_incidence = std::cos(kVisionMaxIncidenceRad);
      const double min_cos_incidence_sq = min_cos_incidence * min_cos_incidence;
      for (const VisionTag& tag : vision_tags_) {
        if (tag.id < 1 || tag.id > kMaxVisionTagId) continue;
        const std::array<double, 3> to_tag = {
            tag.pos_m[0] - cam_field[0],
            tag.pos_m[1] - cam_field[1],
            tag.pos_m[2] - cam_field[2],
        };
        // Tag outward normal points away from the wall; front-facing requires
        // dot(tag.normal, cam_field - tag.pos_m) > kVisionMinFacingM and
        // incidence angle <= kVisionMaxIncidenceDeg.
        const double facing_m = -Dot3(tag.normal, to_tag);
        if (!(facing_m > kVisionMinFacingM)) continue;

        const double margin_m = kVisionFrustumMarginScale * tag.half_diagonal_m;
        const double max_dist_m = cam.max_range_m + margin_m;
        const double dist_sq_m2 = Dot3(to_tag, to_tag);
        if (!(dist_sq_m2 > 0.0) || !(dist_sq_m2 <= max_dist_m * max_dist_m)) {
          continue;
        }
        if (!(facing_m * facing_m >= min_cos_incidence_sq * dist_sq_m2)) {
          continue;
        }

        // Project tag center into camera frame (+X forward, +Y left, +Z up)
        // and test sphere of radius `margin_m` against near and FOV planes.
        const double cam_x_m = Dot3(cam_fwd, to_tag);
        if (!(cam_x_m + margin_m > 0.0)) continue;
        const double cam_y_m = Dot3(cam_left, to_tag);
        if (!(std::fabs(cam_y_m) * cam.cos_half_hfov -
                  cam_x_m * cam.sin_half_hfov <=
              margin_m)) {
          continue;
        }
        const double cam_z_m = Dot3(cam_up, to_tag);
        if (!(std::fabs(cam_z_m) * cam.cos_half_vfov -
                  cam_x_m * cam.sin_half_vfov <=
              margin_m)) {
          continue;
        }

        bool clear = true;
        for (const auto& pt : tag.points) {
          ++vision_rays_cast_;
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
    }
    const auto idx = static_cast<flatbuffers::uoffset_t>(c);
    ids.Mutate(idx, cam.camera_id);
    masks.Mutate(idx, mask);
  }
  if (Sink(::sim::topics::kVision, vision_, now_us, vision_count_)) return;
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

void MujocoGatewayExtension::PublishDetections(uint64_t now_us) {
  const uint64_t sample_time_ns = now_us * kNsPerUs;
  const std::size_t cam_count =
      std::min(vision_cameras_.size(), kMaxVisionCameras);
  last_detection_frame_count_ = cam_count;
  for (std::size_t c = 0; c < cam_count; ++c) {
    const uint32_t seq = ++detection_sequences_[c];
    GenerateCameraDetections(*plant_, vision_cameras_[c], c, ticks_,
                             sample_time_ns, seq, detection_cfg_, game_.get(),
                             detection_targets_, detection_candidates_,
                             detection_rays_cast_, last_detection_frames_[c]);
    if (Sink(kSimDetectionsTopic, last_detection_frames_[c], now_us,
             detections_count_)) {
      continue;
    }
    if (!detections_publisher_) continue;
    const auto status = detections_publisher_->write(last_detection_frames_[c]);
    if (status == WriteResult::SUCCESS) {
      ++detections_count_.samples;
      detections_count_.sequence = status.sequence;
      detections_count_.last_ns = static_cast<int64_t>(sample_time_ns);
    } else {
      ++detections_count_.dropped;
    }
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
