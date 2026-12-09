#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "drivetrain/drive_message_generated.h"
#include "geometry/geometry_generated.h"
#include "pose_estimator/pose_estimator_message_generated.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/time.h"
#include "talOS/schema/identity.h"

namespace {

static_assert(sizeof(pose_estimator::PoseEstimatorStatus) == 24,
              "PoseEstimatorStatus wire layout changed");

using namespace std::chrono_literals;

constexpr std::uint64_t kSessionId = 42;
constexpr talos::event::MonotonicTime kOrigin =
    talos::event::MonotonicTime::from_nanos(10'000'000'000);
constexpr auto kStep = 20ms;
constexpr int kSteps = 50;

struct ModuleOffset {
  double x_m;
  double y_m;
};

// Synthetic swerve geometry for generated replay sessions: BL, BR, FL, FR.
constexpr ModuleOffset kModules[4] = {
    {-0.276225, 0.276225},
    {-0.276225, -0.276225},
    {0.276225, 0.276225},
    {0.276225, -0.276225},
};

template <class Message>
talos::event::Manifest SingleSenderManifest(std::string_view topic,
                                            std::string_view timer_name) {
  talos::event::Registration sender{};
  sender.id = 0;
  sender.kind = talos::event::SourceKind::SENDER;
  sender.name = std::string{topic};
  sender.message_bytes = sizeof(Message);
  sender.alignment = alignof(Message);
  sender.schema = talos::schema::Of<Message>();

  talos::event::Registration timer{};
  timer.id = 1;
  timer.kind = talos::event::SourceKind::TIMER;
  timer.name = std::string{timer_name};
  timer.period_ns = std::chrono::nanoseconds{kStep}.count();
  timer.offset_ns = std::chrono::nanoseconds{kStep}.count();
  timer.armed = true;

  return {std::move(sender), std::move(timer)};
}

template <class Message>
std::span<const std::byte> AsBytes(const Message& msg) {
  return {reinterpret_cast<const std::byte*>(&msg), sizeof(Message)};
}

int CommandGenerate(std::string_view session_dir) {
  std::filesystem::create_directories(session_dir);

  talos::event::log::LogWriterOptions opts;
  opts.background = false;
  talos::event::log::LogWriter dt_writer{
      std::string(session_dir) + "/drivetrain.tlog", "drivetrain", opts,
      kSessionId};
  talos::event::log::LogWriter cam_writer{
      std::string(session_dir) + "/front_camera.tlog", "front_camera", opts,
      kSessionId};

  dt_writer.start(SingleSenderManifest<drivetrain::DrivetrainState>(
                      "/drivetrain/state", "dt_tick"),
                  kOrigin);
  cam_writer.start(SingleSenderManifest<geometry::PoseObservation>(
                       "/front_camera/state", "cam_tick"),
                   kOrigin);

  double true_x_m = 0.0;
  double true_y_m = 0.0;
  double true_yaw_rad = 0.0;
  double mod_dist_m[4]{0.0, 0.0, 0.0, 0.0};
  double mod_ang_rad[4]{0.0, 0.0, 0.0, 0.0};
  std::uint64_t delayed_obs_time_ns = 0;
  double delayed_obs_truth_x_m = 0.0;
  double delayed_obs_truth_y_m = 0.0;
  std::uint64_t dt_seq = 0;
  std::uint64_t cam_seq = 0;

  for (int step = 1; step <= kSteps; ++step) {
    const auto now = kOrigin + step * kStep;
    const double dt_s = 0.02;
    const double vx_mps = 1.0;
    const double vy_mps = 0.0;
    const double omega_rad_s = (step > 20) ? 1.0 : 0.0;  // Turn after step 20.
    const double slip = 0.85;  // Wheel odometry falls behind true x.

    if (omega_rad_s == 0.0) {
      true_x_m += vx_mps * dt_s;
    } else {
      const double yaw_next_rad = true_yaw_rad + omega_rad_s * dt_s;
      true_x_m += (vx_mps * (std::sin(yaw_next_rad) - std::sin(true_yaw_rad))) /
                  omega_rad_s;
      true_y_m += (vx_mps * (std::cos(true_yaw_rad) - std::cos(yaw_next_rad))) /
                  omega_rad_s;
      true_yaw_rad = yaw_next_rad;
    }

    for (int i = 0; i < 4; ++i) {
      const double wx_mps = vx_mps - omega_rad_s * kModules[i].y_m;
      const double wy_mps = vy_mps + omega_rad_s * kModules[i].x_m;
      const double speed_mps = std::hypot(wx_mps, wy_mps);
      if (speed_mps > 0.0) mod_ang_rad[i] = std::atan2(wy_mps, wx_mps);
      mod_dist_m[i] += speed_mps * dt_s * slip;
    }

    const std::uint64_t sample_time_ns =
        static_cast<std::uint64_t>(now.nanos());
    if (step == 10) {
      delayed_obs_time_ns = sample_time_ns;
      delayed_obs_truth_x_m = true_x_m;
      delayed_obs_truth_y_m = true_y_m;
    }

    talos::event::Context dt_ctx{};
    dt_ctx.kind = talos::event::EventKind::TIMER;
    dt_ctx.source_id = 1;
    dt_ctx.dispatch_index = static_cast<std::uint64_t>(step);
    dt_ctx.event_time = now;
    dt_ctx.now = now;
    dt_ctx.sequence = 1;
    dt_writer.dispatch(dt_ctx, {});

    const drivetrain::DrivetrainState dt_msg{
        sample_time_ns,
        /*enabled=*/false,
        /*modules_valid=*/true,
        /*yaw_valid=*/true,
        vx_mps,
        vy_mps,
        omega_rad_s,
        true_yaw_rad,
        geometry::SwerveModulePosition{mod_dist_m[0], mod_ang_rad[0]},
        geometry::SwerveModulePosition{mod_dist_m[1], mod_ang_rad[1]},
        geometry::SwerveModulePosition{mod_dist_m[2], mod_ang_rad[2]},
        geometry::SwerveModulePosition{mod_dist_m[3], mod_ang_rad[3]},
    };
    dt_writer.send(dt_ctx, /*source_id=*/0, AsBytes(dt_msg), /*status=*/0,
                   ++dt_seq);

    talos::event::Context cam_ctx{};
    cam_ctx.kind = talos::event::EventKind::TIMER;
    cam_ctx.source_id = 1;
    cam_ctx.dispatch_index = static_cast<std::uint64_t>(step);
    cam_ctx.event_time = now;
    cam_ctx.now = now;
    cam_ctx.sequence = 1;
    cam_writer.dispatch(cam_ctx, {});

    if (step == 18) {
      // 1. Delayed valid observation of the true pose from step 10 (160ms ago).
      const geometry::PoseObservation obs{
          delayed_obs_time_ns,
          geometry::Pose2d{delayed_obs_truth_x_m, delayed_obs_truth_y_m, 0.0},
          /*x_std_m=*/0.01,
          /*y_std_m=*/0.01,
          /*yaw_std_rad=*/0.01,
          /*tag_count=*/2,
          /*valid=*/true,
      };
      cam_writer.send(cam_ctx, /*source_id=*/0, AsBytes(obs), /*status=*/0,
                      ++cam_seq);
    } else if (step == 19) {
      // 2. Stale observation (2 seconds in the past, older than
      // max_observation_age_us).
      const geometry::PoseObservation obs{
          static_cast<std::uint64_t>((now - 2s).nanos()),
          geometry::Pose2d{5.0, 5.0, 1.0},
          /*x_std_m=*/0.01,
          /*y_std_m=*/0.01,
          /*yaw_std_rad=*/0.01,
          /*tag_count=*/2,
          /*valid=*/true,
      };
      cam_writer.send(cam_ctx, /*source_id=*/0, AsBytes(obs), /*status=*/0,
                      ++cam_seq);
    } else if (step == 20) {
      // 3. Invalid observation.
      const geometry::PoseObservation obs{
          sample_time_ns,       geometry::Pose2d{10.0, 8.0, 2.0},
          /*x_std_m=*/0.01,
          /*y_std_m=*/0.01,
          /*yaw_std_rad=*/0.01,
          /*tag_count=*/2,
          /*valid=*/false,
      };
      cam_writer.send(cam_ctx, /*source_id=*/0, AsBytes(obs), /*status=*/0,
                      ++cam_seq);
    }
  }

  const auto end_now = kOrigin + kSteps * kStep;
  talos::event::Context exit_ctx{};
  exit_ctx.kind = talos::event::EventKind::EXIT;
  exit_ctx.dispatch_index = static_cast<std::uint64_t>(kSteps) + 1;
  exit_ctx.event_time = end_now;
  exit_ctx.now = end_now;
  dt_writer.finish(exit_ctx);
  dt_writer.flush();
  cam_writer.finish(exit_ctx);
  cam_writer.flush();

  std::cout << "generated session in " << session_dir << '\n';
  return 0;
}

int CommandEstimates(std::string_view log_path) {
  talos::event::log::LogReader reader{log_path};
  std::optional<std::uint16_t> state_source_id;

  for (const auto& reg : reader.manifest()) {
    if (reg.kind == talos::event::SourceKind::SENDER &&
        reg.name == "/pose_estimator/state") {
      state_source_id = reg.id;
      break;
    }
  }

  if (!state_source_id.has_value()) {
    std::cerr << "error: /pose_estimator/state sender not found in manifest\n";
    return 1;
  }

  talos::event::log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind !=
            static_cast<std::uint16_t>(talos::event::EventKind::SEND) ||
        record.header.source_id != *state_source_id) {
      continue;
    }

    if (record.payload.size() < sizeof(geometry::PoseEstimate)) {
      std::cerr << "error: payload too small for PoseEstimate: "
                << record.payload.size() << " vs "
                << sizeof(geometry::PoseEstimate) << '\n';
      return 1;
    }

    const auto* est =
        reinterpret_cast<const geometry::PoseEstimate*>(record.payload.data());

    std::cout << std::setprecision(17)
              << "{\"sample_time_ns\": " << est->sample_time_ns()
              << ", \"pose_x_m\": " << est->pose().x_m()
              << ", \"pose_y_m\": " << est->pose().y_m()
              << ", \"pose_yaw_rad\": " << est->pose().yaw_rad()
              << ", \"velocity_vx_mps\": " << est->velocity().vx_mps()
              << ", \"velocity_vy_mps\": " << est->velocity().vy_mps()
              << ", \"velocity_omega_radps\": " << est->velocity().omega_radps()
              << ", \"valid\": " << (est->valid() ? "true" : "false")
              << ", \"localized\": " << (est->localized() ? "true" : "false")
              << ", \"observation_accepted_count\": "
              << est->observation_accepted_count()
              << ", \"observation_rejected_count\": "
              << est->observation_rejected_count() << "}\n";
  }

  return 0;
}

int CommandRecords(std::string_view log_path) {
  talos::event::log::LogReader reader{log_path};
  talos::event::log::LogReader::Record record;

  while (reader.next(record)) {
    std::cout << "rec " << record.header.kind << " " << record.header.source_id
              << " " << record.header.dispatch_index << " "
              << record.header.event_time_ns << " " << record.header.now_ns
              << " " << record.header.sequence << " " << record.header.aux
              << " " << record.header.payload_bytes << " hex=";
    for (std::byte b : record.payload) {
      std::cout << std::hex << std::setw(2) << std::setfill('0')
                << static_cast<unsigned int>(static_cast<unsigned char>(b));
    }
    std::cout << std::dec << '\n';
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: replay_session_tool <generate DIR|estimates "
                 "LOG|records LOG>\n";
    return 1;
  }

  const std::string_view cmd = argv[1];
  const std::string_view arg = argv[2];

  if (cmd == "generate") {
    return CommandGenerate(arg);
  }
  if (cmd == "estimates") {
    return CommandEstimates(arg);
  }
  if (cmd == "records") {
    return CommandRecords(arg);
  }

  std::cerr << "unknown subcommand: " << cmd << '\n';
  return 1;
}
