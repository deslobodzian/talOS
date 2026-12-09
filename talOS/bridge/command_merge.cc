#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "talOS/bridge/node.h"
#include "talOS/bridge/node_internal.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware {
namespace {

constexpr uint8_t kMaxMotorSlot = 2;

// Whether a subsystem's partial request drives no actuator: every addressed
// motor is kNeutral with valid slot and zero demand and feedforward, every
// digital output is false, and every PWM output is kOff (a pulse of 0 is the
// centre pulse, which drives). Mirrors Gateway's DrivesNothing for a single
// subsystem's partial request.
bool RequestDrivesNothing(const Command& partial) {
  for (std::size_t i = 0; i < partial.count; ++i) {
    const auto& r = partial.motors[i];
    if (r.mode != Mode::kNeutral || r.slot > kMaxMotorSlot || r.demand != 0.0 ||
        r.feedforward_v != 0.0) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
    if (partial.digital_outputs[i].value) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
    if (partial.pwm_outputs[i].mode != PwmMode::kOff) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool HardwareNode::Impl::HasRequestIdentity(const SubsystemTracker& tracker,
                                            const Command& partial) const {
  if ((state_accepted_ && latest_state_.config_id != config_id_) ||
      partial.config_id != config_id_ || partial.boot_id != last_boot_id_ ||
      partial.epoch != last_epoch_) {
    return false;
  }
  return tracker.merge.Admits(partial.observed_time_us, last_sample_time_us_,
                              config_.command_timeout_us);
}

bool HardwareNode::Impl::IsSupersededNeutral(const SubsystemTracker& tracker,
                                             const Command& partial) const {
  return (!state_accepted_ || latest_state_.config_id == config_id_) &&
         partial.config_id == config_id_ && partial.boot_id == last_boot_id_ &&
         partial.epoch != 0 && partial.epoch < last_epoch_ &&
         !tracker.merge.seen &&
         tracker.merge.Admits(partial.observed_time_us, last_sample_time_us_,
                              config_.command_timeout_us) &&
         OwnsRequestDevices(tracker, partial) && RequestDrivesNothing(partial);
}

bool HardwareNode::Impl::OwnsRequestDevices(const SubsystemTracker& tracker,
                                            const Command& partial) const {
  const auto owns = [](const auto& owned, uint16_t id) {
    return std::find(owned.begin(), owned.end(), id) != owned.end();
  };
  for (std::size_t i = 0; i < partial.count; ++i) {
    if (!owns(tracker.devices.motors, partial.motors[i].id)) return false;
  }
  for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
    if (!owns(tracker.devices.digital_outputs, partial.digital_outputs[i].id)) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
    if (!owns(tracker.devices.pwm_outputs, partial.pwm_outputs[i].id)) {
      return false;
    }
  }
  return true;
}

void HardwareNode::Impl::NeutralizeSubsystem(const SubsystemTracker& tracker) {
  for (auto j : tracker.motor_slots) {
    full_cmd_.motors[j] = MotorRequest{.id = full_cmd_.motors[j].id};
  }
  for (auto j : tracker.digital_output_slots) {
    full_cmd_.digital_outputs[j].value = false;
  }
  for (auto j : tracker.pwm_output_slots) {
    full_cmd_.pwm_outputs[j] = PwmRequest{.id = full_cmd_.pwm_outputs[j].id};
  }
}

void HardwareNode::Impl::NeutralizeAll() {
  for (std::size_t j = 0; j < full_cmd_.count; ++j) {
    full_cmd_.motors[j] = MotorRequest{.id = full_cmd_.motors[j].id};
  }
  for (std::size_t j = 0; j < full_cmd_.digital_output_count; ++j) {
    full_cmd_.digital_outputs[j].value = false;
  }
  for (std::size_t j = 0; j < full_cmd_.pwm_output_count; ++j) {
    full_cmd_.pwm_outputs[j] = PwmRequest{.id = full_cmd_.pwm_outputs[j].id};
  }
}

void HardwareNode::Impl::InvalidateRequests(uint64_t now_us) {
  NeutralizeAll();
  for (auto& [name, tracker] : subsystems_) {
    tracker.merge.Reset();
    // The owner's requests in flight carry the old identity and are
    // refused, so its next accepted one comes up to a period later: its
    // silence restarts here, once per accepted request (or its first
    // received one), unless it was already silent (a transition must not
    // hide that).
    if (!tracker.transition_since_accepted && !OwnerSilent(tracker, now_us)) {
      tracker.silence_from_us = now_us;
      tracker.transition_since_accepted = true;
    }
  }
  // Force the next merged command onto the wire even if its demands happen
  // to equal the pre-transition ones: the identity headers differ, but the
  // heartbeat timer must not get a vote on the first post-transition send.
  have_last_sent_ = false;
  last_sent_had_active_subsystem_ = false;
}

uint64_t HardwareNode::Impl::CommandDueUs(uint64_t now_us) const {
  if (!have_last_sent_) return now_us;
  bool changed = full_cmd_ != last_sent_cmd_;
  // While the gateway cannot take a command (GatewayReady false), a newer
  // observation alone waits for the heartbeat instead of sending every owner
  // phase; demand, output, or identity changes still send immediately.
  if (changed && !GatewayReady(latest_state_)) {
    Command unobserved = full_cmd_;
    unobserved.observed_time_us = last_sent_cmd_.observed_time_us;
    changed = unobserved != last_sent_cmd_;
  }
  return changed ? now_us : SaturatingAdd(last_send_us_, heartbeat_us_);
}

void HardwareNode::Impl::MergeAndPublishCommands(uint64_t now_us) {
  bool any_subsystem_active = false;
  for (auto& [name, tracker] : subsystems_) {
    // An owner-timeout episode starts on OwnerSilent's rising edge. Taken
    // before the read, so an episode the request read below ends is
    // counted even when no Tick fell inside it.
    const bool silent = OwnerSilent(tracker, now_us);
    if (silent && !tracker.silent) ++tracker.timeouts;
    tracker.silent = silent;

    std::optional<ipc::Received<talos::hardware::Packet>> received;
    if (tracker.subscriber) received = tracker.subscriber->read_next();

    if (received) {
      ++tracker.requests;
      ++tick_requests_;
      tracker.stall_guard.reset();
      tracker.requests_skipped += received->dropped;
      // Heard from its first request, accepted, refused or undecodable
      // alike: the topic is this subsystem's alone, written only by its
      // node's devices-layer flush (talOS/NAMING.md "Topics"). Until one is
      // accepted its silence counts from this one.
      if (!tracker.heard) {
        tracker.heard = true;
        tracker.silence_from_us = now_us;
        tracker.transition_since_accepted = false;
      }
      Command partial{};
      if (Decode(received->message.bytes(), partial)) {
        // Trust gates, in this order: an obsolete request must never merge,
        // and a current one must still own every device it addresses. Either
        // rejection drops the whole request without proving liveness, so a
        // stream of bad requests still times the subsystem out, in the merge
        // and on /hw/status alike.
        if (!HasRequestIdentity(tracker, partial)) {
          // A superseded all-neutral request racing a controller transition
          // (e.g. an enable edge) before any request is accepted in the new
          // epoch is still dropped without merging or refreshing silence, but
          // does not increment identity_rejected_ (REQ-OPS-20).
          if (!IsSupersededNeutral(tracker, partial)) {
            ++identity_rejected_;
          }
        } else if (!OwnsRequestDevices(tracker, partial)) {
          ++ownership_rejected_;
        } else {
          // A request replaces this subsystem's whole desired output, not
          // just the addressed devices. Omitted outputs are neutral.
          NeutralizeSubsystem(tracker);
          for (std::size_t i = 0; i < partial.count; ++i) {
            const auto& pm = partial.motors[i];
            if (auto it = motor_index_.find(pm.id); it != motor_index_.end()) {
              full_cmd_.motors[it->second] = pm;
            }
          }
          for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
            const auto& pd = partial.digital_outputs[i];
            if (auto it = digital_output_index_.find(pd.id);
                it != digital_output_index_.end()) {
              full_cmd_.digital_outputs[it->second] = pd;
            }
          }
          for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
            const auto& pp = partial.pwm_outputs[i];
            if (auto it = pwm_output_index_.find(pp.id);
                it != pwm_output_index_.end()) {
              full_cmd_.pwm_outputs[it->second] = pp;
            }
          }
          // Adopt the request's identity words. The merged observed header is
          // recomputed below as the minimum over active subsystems so one
          // subsystem cannot refresh another's stale demand.
          full_cmd_.config_id = partial.config_id;
          full_cmd_.boot_id = partial.boot_id;
          full_cmd_.epoch = partial.epoch;
          tracker.merge.Accept(now_us, partial.observed_time_us);
          tracker.silence_from_us = now_us;
          tracker.transition_since_accepted = false;
          tracker.silent = false;
        }
      }
    }

    // Owner timeout, on the bridge clock since the last accepted request.
    if (tracker.merge.Expire(now_us)) {
      NeutralizeSubsystem(tracker);
    } else {
      any_subsystem_active = true;
    }
  }

  // The merged observation is the oldest demand still driving the command:
  // the minimum accepted observed_time_us over live subsystems. A fresh
  // subsystem must not make a quiet one's cached demand look current, and a
  // timed-out subsystem stops pinning the merge once neutralized.
  if (const auto merged = MergedObservationUs(
          subsystems_, [](const auto& entry) -> const MergeOwner& {
            return entry.second.merge;
          })) {
    full_cmd_.observed_time_us = *merged;
  }
  if (!any_subsystem_active && last_sent_had_active_subsystem_) {
    full_cmd_.observed_time_us = latest_state_.sample_time_us;
  }

  // Send unified command if we have observed state. Active demands retain
  // their request observation; only the final timeout's fully neutral command
  // adopts the latest state so the gateway accepts it. Publication is
  // change-driven with a bounded heartbeat (CommandDueUs).
  if (last_boot_id_ != 0 &&
      (any_subsystem_active || last_sent_had_active_subsystem_)) {
    if (now_us >= CommandDueUs(now_us)) {
      talos::hardware::Packet cmd_pkt{};
      cmd_pkt.size = static_cast<uint32_t>(Encode(full_cmd_, cmd_pkt.data));
      if (cmd_pkt.size > 0) {
        if (SendToGateway(protocol::FrameType::kHardwareCommand, now_us,
                          cmd_pkt.data.data(),
                          cmd_pkt.size) == protocol::UdpStatus::kOk) {
          if (cmd_pub_) Publish(*cmd_pub_, kCommandSourceId, cmd_pkt, now_us);
          ++commands_sent_;
          last_sent_cmd_ = full_cmd_;
          last_send_us_ = now_us;
          have_last_sent_ = true;
          last_sent_had_active_subsystem_ = any_subsystem_active;
        }
      }
    }
  }
}

bool HardwareNode::SendShutdownNeutral(uint64_t now_us) {
  Impl& s = *impl_;
  if (s.last_boot_id_ == 0 || !s.StateFresh(now_us) ||
      s.latest_state_.config_id != s.config_id_ ||
      !GatewayReady(s.latest_state_) ||
      (!s.peer_.IsOpen() &&
       (s.frame_sink == nullptr || s.frame_sink->send == nullptr))) {
    return false;
  }
  s.NeutralizeAll();
  s.full_cmd_.config_id = s.config_id_;
  s.full_cmd_.boot_id = s.last_boot_id_;
  s.full_cmd_.epoch = s.last_epoch_;
  s.full_cmd_.observed_time_us = s.last_sample_time_us_;
  talos::hardware::Packet cmd_pkt{};
  cmd_pkt.size = static_cast<uint32_t>(Encode(s.full_cmd_, cmd_pkt.data));
  if (cmd_pkt.size == 0) return false;
  if (s.SendToGateway(protocol::FrameType::kHardwareCommand, now_us,
                      cmd_pkt.data.data(),
                      cmd_pkt.size) != protocol::UdpStatus::kOk) {
    return false;
  }
  if (s.cmd_pub_) s.Publish(*s.cmd_pub_, kCommandSourceId, cmd_pkt, now_us);
  ++s.commands_sent_;
  s.last_sent_cmd_ = s.full_cmd_;
  s.last_send_us_ = now_us;
  s.have_last_sent_ = true;
  s.last_sent_had_active_subsystem_ = false;
  return true;
}

}  // namespace talos::hardware
