// Hermetic RTMS test peer for disabled_writes_integration_test.py
// (REQ-SAFE-35, REQ-SAFE-49).
//
// Publishes /hw/state, /hw/state/driver_station, /talos/status/tuning, and
// /autonomous/state on command from stdin, and reads back commands published by
// studio_bridge on /autonomous/command/select, /talos/command/tuning, and
// /talos/command/param.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/handles.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace {

using nlohmann::json;

template <typename T>
RTMSQueue OpenTopicWriter(const char* topic, std::size_t alignment) {
  const RTMSOptions opts{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
      .publisher = true,
      .session_owner = false,
  };
  return RTMSQueue(topic, sizeof(T), alignment, talos::schema::Of<T>(),
                   MAX_SLOTS, opts);
}

template <typename T>
struct TopicReader {
  std::optional<RTMSQueue> queue;
  std::size_t slot{0};
  std::vector<std::byte> buf;

  void Attach(const char* topic, std::size_t alignment) {
    const RTMSOptions opts{
        .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
        .read_mode = ReadMode::SEQUENCE,
        .publisher = false,
        .session_owner = false,
    };
    queue.emplace(topic, sizeof(T), alignment, talos::schema::Of<T>(),
                  MAX_SLOTS, opts);
    const auto claimed = queue->register_reader();
    if (!claimed) throw std::runtime_error("failed to register RTMS reader");
    slot = *claimed;
    buf.resize(sizeof(T));
  }

  std::optional<T> ReadNext() {
    if (!queue) return std::nullopt;
    MessageInfo info{};
    const ReadResult res = queue->read_next(slot, buf, info);
    if (res != ReadResult::OK) return std::nullopt;
    T msg{};
    std::memcpy(&msg, buf.data(), sizeof(T));
    return msg;
  }

  void Detach() noexcept {
    if (queue) {
      queue->release_reader(slot);
      queue.reset();
    }
  }
};

template <typename T>
bool WriteMsg(RTMSQueue& q, const T& msg) {
  return q.write(std::as_bytes(std::span<const T, 1>{&msg, 1})) ==
         WriteResult::SUCCESS;
}

}  // namespace

int main() {
  try {
    // Match real process layouts: hardware_node opens /hw/* and
    // /talos/{command,status}/tuning with alignof(T), while talos::Node opens
    // /autonomous/* and /talos/command/param with talos::kMessageAlignment.
    RTMSQueue hw_pub = OpenTopicWriter<talos::hardware::Packet>(
        talos::hardware::kStateTopic, alignof(talos::hardware::Packet));
    RTMSQueue ds_pub = OpenTopicWriter<talos::hardware::Packet>(
        talos::hardware::kDriverStationTopic, alignof(talos::hardware::Packet));
    RTMSQueue tuning_status_pub = OpenTopicWriter<::tuning::MotorTuningStatus>(
        ::tuning::topics::kMotorStatus, alignof(::tuning::MotorTuningStatus));
    RTMSQueue auto_state_pub = OpenTopicWriter<::autonomous::AutonomousState>(
        ::autonomous::topics::kState, talos::kMessageAlignment);

    TopicReader<::autonomous::AutonomousSelect> auto_select_sub;
    TopicReader<::tuning::MotorTuningCommand> motor_tuning_sub;
    TopicReader<::tuning::ParamTuningCommand> param_tuning_sub;

    std::cout << "ready\n" << std::flush;

    std::string line;
    while (std::getline(std::cin, line)) {
      std::istringstream iss(line);
      std::string cmd;
      if (!(iss >> cmd)) continue;

      if (cmd == "quit") {
        break;
      } else if (cmd == "hw") {
        int configured = 0;
        int enabled = 0;
        iss >> configured >> enabled;
        talos::hardware::State state{};
        if (configured != 0) state.flags |= talos::hardware::kConfigured;
        if (enabled != 0) state.flags |= talos::hardware::kEnabled;
        talos::hardware::Packet pkt{};
        pkt.size = static_cast<std::uint32_t>(
            talos::hardware::Encode(state, pkt.data));
        std::cout << (WriteMsg(hw_pub, pkt) ? "ok\n" : "err\n") << std::flush;
      } else if (cmd == "ds") {
        int connected = 0;
        int enabled = 0;
        iss >> connected >> enabled;
        talos::driver_station::DriverStationData ds{};
        if (connected != 0) ds.fms.flags |= talos::driver_station::kDsAttached;
        if (enabled != 0) ds.fms.flags |= talos::driver_station::kEnabled;
        talos::hardware::Packet pkt{};
        pkt.size = static_cast<std::uint32_t>(
            talos::driver_station::Encode(ds, pkt.data));
        std::cout << (WriteMsg(ds_pub, pkt) ? "ok\n" : "err\n") << std::flush;
      } else if (cmd == "auto_state") {
        int routine_index = 0;
        int phase_int = 0;
        iss >> routine_index >> phase_int;
        const ::autonomous::AutonomousState msg(
            static_cast<::autonomous::Phase>(phase_int),
            static_cast<std::uint8_t>(routine_index), /*_step_index=*/0);
        std::cout << (WriteMsg(auto_state_pub, msg) ? "ok\n" : "err\n")
                  << std::flush;
      } else if (cmd == "tuning_status") {
        std::uint32_t req_id = 0;
        std::uint16_t motor_id = 0;
        int slot = 0;
        int status_int = 0;
        int gravity_int = 0;
        double kp = 0, ki = 0, kd = 0, ks = 0, kv = 0, ka = 0, kg = 0;
        double cruise = 0, accel = 0, jerk = 0, expo_kv = 0, expo_ka = 0;
        iss >> req_id >> motor_id >> slot >> status_int >> gravity_int >> kp >>
            ki >> kd >> ks >> kv >> ka >> kg >> cruise >> accel >> jerk >>
            expo_kv >> expo_ka;
        const ::tuning::MotorTuningStatus msg(
            req_id, motor_id, static_cast<std::uint8_t>(slot),
            static_cast<::tuning::TuningStatus>(status_int),
            static_cast<::tuning::GravityKind>(gravity_int), kp, ki, kd, ks, kv,
            ka, kg, cruise, accel, jerk, expo_kv, expo_ka);
        std::cout << (WriteMsg(tuning_status_pub, msg) ? "ok\n" : "err\n")
                  << std::flush;
      } else if (cmd == "attach_readers") {
        auto_select_sub.Attach(::autonomous::topics::kSelect,
                               talos::kMessageAlignment);
        motor_tuning_sub.Attach(::tuning::topics::kMotorCommand,
                                alignof(::tuning::MotorTuningCommand));
        param_tuning_sub.Attach(::tuning::topics::kParamCommand,
                                talos::kMessageAlignment);
        std::cout << "ok\n" << std::flush;
      } else if (cmd == "read_auto_select") {
        if (const auto msg = auto_select_sub.ReadNext()) {
          std::cout << json{{"routine_index", msg->routine_index()},
                            {"request_id", msg->request_id()},
                            {"seed_pose", msg->seed_pose()}}
                           .dump()
                    << "\n"
                    << std::flush;
        } else {
          std::cout << "empty\n" << std::flush;
        }
      } else if (cmd == "read_motor_tuning") {
        if (const auto msg = motor_tuning_sub.ReadNext()) {
          std::cout << json{{"request_id", msg->request_id()},
                            {"motor_id", msg->motor_id()},
                            {"slot_index", msg->slot_index()},
                            {"gravity_type",
                             static_cast<int>(msg->gravity_type())},
                            {"kp_ratio", msg->kp_ratio()},
                            {"ki_ratio", msg->ki_ratio()},
                            {"kd_ratio", msg->kd_ratio()},
                            {"ks_ratio", msg->ks_ratio()},
                            {"kv_ratio", msg->kv_ratio()},
                            {"ka_ratio", msg->ka_ratio()},
                            {"kg_ratio", msg->kg_ratio()},
                            {"cruise_velocity_rps", msg->cruise_velocity_rps()},
                            {"acceleration_rps2", msg->acceleration_rps2()},
                            {"jerk_ratio", msg->jerk_ratio()},
                            {"expo_kv_ratio", msg->expo_kv_ratio()},
                            {"expo_ka_ratio", msg->expo_ka_ratio()}}
                           .dump()
                    << "\n"
                    << std::flush;
        } else {
          std::cout << "empty\n" << std::flush;
        }
      } else if (cmd == "read_param_tuning") {
        if (const auto msg = param_tuning_sub.ReadNext()) {
          std::cout << json{{"request_id", msg->request_id()},
                            {"key_id", std::to_string(msg->key_id())},
                            {"value_ratio", msg->value_ratio()},
                            {"reset_to_saved", msg->reset_to_saved()}}
                           .dump()
                    << "\n"
                    << std::flush;
        } else {
          std::cout << "empty\n" << std::flush;
        }
      } else {
        std::cout << "unknown\n" << std::flush;
      }
    }

    auto_select_sub.Detach();
    motor_tuning_sub.Detach();
    param_tuning_sub.Detach();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "disabled_writes_rtms_peer error: " << e.what() << "\n";
    return 1;
  }
}
