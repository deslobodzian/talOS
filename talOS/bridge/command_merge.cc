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
         OwnsRequestDevices(tracker, partial) && CommandDrivesNothing(partial);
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
  for (std::size_t i = 0; i < partial.led_count; ++i) {
    if (!owns(tracker.devices.leds, partial.leds[i].id)) return false;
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
  for (auto j : tracker.led_slots) {
    full_cmd_.leds[j] = LedRequest{.id = full_cmd_.leds[j].id};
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
  for (std::size_t j = 0; j < full_cmd_.led_count; ++j) {
    full_cmd_.leds[j] = LedRequest{.id = full_cmd_.leds[j].id};
  }
}

void HardwareNode::Impl::InvalidateRequests(uint64_t now_us) {
  NeutralizeAll();
  for (auto& tracker : subsystems_) {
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
  coalesce_pending_since_us_.reset();
  owner_expired_since_send_ = false;
}

uint64_t HardwareNode::Impl::CommandDueUs(uint64_t now_us) const {
  if (!have_last_sent_ || owner_expired_since_send_) return now_us;
  bool changed = full_cmd_ != last_sent_cmd_;
  const bool ready = GatewayReady(latest_state_);
  // While the gateway cannot take a command (GatewayReady false), a newer
  // observation alone waits for the heartbeat instead of sending every owner
  // phase; demand, output, or identity changes still send immediately.
  if (changed && !ready) {
    Command unobserved = full_cmd_;
    unobserved.observed_time_us = last_sent_cmd_.observed_time_us;
    changed = unobserved != last_sent_cmd_;
  }
  const uint64_t heartbeat_due_us = SaturatingAdd(last_send_us_, heartbeat_us_);
  if (!changed) return heartbeat_due_us;
  if (!ready) return now_us;

  // Multi-owner UDP TX coalescing (REQ-RT-06, REQ-RT-20): when multiple owners
  // are active and the gateway is ready, hold staggered updates for a fresh
  // State up to kCommandCoalesceWindowUs until all active owners have observed
  // latest_state_.sample_time_us, sending immediately once all report or when
  // the coalescing or heartbeat deadline elapses.
  std::size_t active_owner_count = 0;
  bool all_active_observed_current = true;
  for (const auto& tracker : subsystems_) {
    if (tracker.merge.timed_out) continue;
    ++active_owner_count;
    if (tracker.merge.last_observed_time_us < latest_state_.sample_time_us) {
      all_active_observed_current = false;
    }
  }
  if (active_owner_count <= 1 || all_active_observed_current) {
    return now_us;
  }
  const uint64_t pending_since_us = coalesce_pending_since_us_.value_or(now_us);
  const uint64_t coalesce_due_us =
      SaturatingAdd(pending_since_us, kCommandCoalesceWindowUs);
  return std::min(coalesce_due_us, heartbeat_due_us);
}

void HardwareNode::Impl::MergeAndPublishCommands(uint64_t now_us) {
  std::size_t active_owner_count = 0;
  bool all_active_observed_current = true;
  for (auto& tracker : subsystems_) {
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
            if (const auto slot = LookupActuatorSlot(motor_index_, pm.id)) {
              full_cmd_.motors[*slot] = pm;
            }
          }
          for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
            const auto& pd = partial.digital_outputs[i];
            if (const auto slot =
                    LookupActuatorSlot(digital_output_index_, pd.id)) {
              full_cmd_.digital_outputs[*slot] = pd;
            }
          }
          for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
            const auto& pp = partial.pwm_outputs[i];
            if (const auto slot =
                    LookupActuatorSlot(pwm_output_index_, pp.id)) {
              full_cmd_.pwm_outputs[*slot] = pp;
            }
          }
          for (std::size_t i = 0; i < partial.led_count; ++i) {
            const auto& pl = partial.leds[i];
            if (const auto slot = LookupActuatorSlot(led_index_, pl.id)) {
              full_cmd_.leds[*slot] = pl;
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
    const bool was_active = !tracker.merge.timed_out;
    if (tracker.merge.Expire(now_us)) {
      NeutralizeSubsystem(tracker);
      if (was_active) owner_expired_since_send_ = true;
    } else {
      ++active_owner_count;
      if (tracker.merge.last_observed_time_us < latest_state_.sample_time_us) {
        all_active_observed_current = false;
      }
    }
  }
  const bool any_subsystem_active = active_owner_count > 0;

  // The merged observation is the oldest demand still driving the command:
  // the minimum accepted observed_time_us over live subsystems. A fresh
  // subsystem must not make a quiet one's cached demand look current, and a
  // timed-out subsystem stops pinning the merge once neutralized.
  if (const auto merged = MergedObservationUs(
          subsystems_,
          [](const SubsystemTracker& tracker) -> const MergeOwner& {
            return tracker.merge;
          })) {
    full_cmd_.observed_time_us = *merged;
  }
  if (!any_subsystem_active && last_sent_had_active_subsystem_) {
    full_cmd_.observed_time_us = latest_state_.sample_time_us;
  }

  // Send unified command if we have observed state. Active demands retain
  // their request observation; only the final timeout's fully neutral command
  // adopts the latest state so the gateway accepts it. Publication is
  // change-driven with multi-owner coalescing and a bounded heartbeat
  // (CommandDueUs).
  if (last_boot_id_ != 0 &&
      (any_subsystem_active || last_sent_had_active_subsystem_)) {
    const bool ready = GatewayReady(latest_state_);
    const bool changed = full_cmd_ != last_sent_cmd_;
    if (!have_last_sent_ || owner_expired_since_send_ || !changed || !ready ||
        active_owner_count <= 1 || all_active_observed_current) {
      coalesce_pending_since_us_.reset();
    } else if (!coalesce_pending_since_us_.has_value()) {
      coalesce_pending_since_us_ = now_us;
    }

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
          owner_expired_since_send_ = false;
          coalesce_pending_since_us_.reset();
        }
      }
    }
  } else {
    coalesce_pending_since_us_.reset();
    owner_expired_since_send_ = false;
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
  s.owner_expired_since_send_ = false;
  s.coalesce_pending_since_us_.reset();
  return true;
}

}  // namespace talos::hardware
