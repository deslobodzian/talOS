#include "talOS/devices/driver_station.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/devices/access.h"
#include "talOS/hardware/boot_history.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"

namespace talos {
namespace {

static_assert(std::string_view{hardware::kDriverStationTopic} ==
                  introspect::naming::kDriverStationTopic,
              "hardware::kDriverStationTopic must match "
              "introspect::naming::kDriverStationTopic");

using hardware::Packet;

}  // namespace

namespace detail {

// One node's subscription to the forwarded Driver Station packet, shared by
// its DriverStation handles. The bridge owns the topic's layout
// (hardware::Packet, aligned as the bridge registers it), so it is
// subscribed raw rather than as a talos message.
class DriverStationLink {
 public:
  explicit DriverStationLink(Node& node) : node_{node} {
    subscription_ = NodeAccess::add_internal_driver_station_subscription(
        node, hardware::kDriverStationTopic, sizeof(Packet), alignof(Packet),
        schema::Of<Packet>(), [this](const void* data) { OnPacket(data); });
  }

  // A listener runs as each packet arrives, so the packet's publications
  // wake the node; without one the link is drained before the node's timers.
  void Listen(std::function<void()> on_packet) {
    NodeAccess::require_immediate_delivery(node_, subscription_);
    listeners_.push_back(std::move(on_packet));
  }

  bool Connected() const {
    return have_ && (data_.fms.flags & driver_station::kDsAttached) != 0 &&
           node_.now() - published_ < NodeAccess::freshness_timeout(node_);
  }
  const driver_station::DriverStationData& data() const { return data_; }

  DsMode Mode() const {
    return Connected() ? DsModeOf(data_.fms.flags) : DsMode::kNone;
  }
  // The sampler's mode generation while there is a mode, else 0.
  std::uint64_t Generation() const {
    return Mode() != DsMode::kNone ? data_.mode_since_us : 0;
  }
  std::uint64_t Recoveries() const { return recoveries_; }

 private:
  // Sample and mode times run on the sampling gateway's boot clock, so they
  // order packets only within one boot. A boot never seen is a reboot (its
  // clock restarted low): take it and start the ordering over. A boot left
  // recently is a packet delayed across that reboot: never go back to it.
  void OnPacket(const void* data) {
    Packet packet{};
    std::memcpy(&packet, data, sizeof packet);
    driver_station::DriverStationData next{};
    if (!driver_station::Decode(packet.bytes(), next)) return;
    if (boots_.retired(next.boot_id)) return;
    if (!boots_.current(next.boot_id)) {
      boots_.Enter(next.boot_id);
    } else if ((data_.sample_time_us > 0 &&
                next.sample_time_us <= data_.sample_time_us) ||
               (data_.mode_since_us > 0 &&
                next.mode_since_us < data_.mode_since_us)) {
      return;
    }
    const Time published =
        node_.now() - NodeAccess::subscription_age(node_, subscription_);
    // The link was stale in between, whether or not anyone sampled it then.
    if (have_ &&
        published - published_ >= NodeAccess::freshness_timeout(node_)) {
      ++recoveries_;
    }
    data_ = next;
    have_ = true;
    published_ = published;
    for (const auto& listener : listeners_) listener();
  }

  Node& node_;
  driver_station::DriverStationData data_{};
  bool have_ = false;
  hardware::BootHistory boots_;
  Time published_{};
  std::uint64_t recoveries_ = 0;
  std::size_t subscription_ = 0;
  std::vector<std::function<void()>> listeners_;
};

DsMode DsModeOf(std::uint32_t flags) {
  const std::uint32_t key = driver_station::ModeKey(flags);
  if ((key & driver_station::kDsAttached) == 0 ||
      (key & driver_station::kEnabled) == 0 ||
      (key & driver_station::kEStop) != 0) {
    return DsMode::kNone;
  }
  if ((key & driver_station::kAutonomous) != 0) return DsMode::kAutonomous;
  if ((key & driver_station::kTeleop) != 0) return DsMode::kTeleop;
  if ((key & driver_station::kTest) != 0) return DsMode::kTest;
  return DsMode::kNone;
}

namespace {

DriverStationLink& RequireDriverStationLink(DriverStationLink* link) {
  if (link == nullptr) {
    throw std::logic_error("DriverStation handle is not bound to a Node");
  }
  return *link;
}

}  // namespace

DriverStation DriverStationAccess::internal(Node& node) {
  return DriverStation{&node.extension<DriverStationLink>()};
}
DsMode DriverStationAccess::mode(const DriverStation& ds) {
  return RequireDriverStationLink(ds.link_).Mode();
}
std::uint64_t DriverStationAccess::generation(const DriverStation& ds) {
  return RequireDriverStationLink(ds.link_).Generation();
}
std::uint64_t DriverStationAccess::recoveries(const DriverStation& ds) {
  return RequireDriverStationLink(ds.link_).Recoveries();
}

}  // namespace detail

double Joystick::axis(int index) const {
  if (index < 0 ||
      index >= std::min<int>(data_.axis_count, driver_station::kMaxAxes)) {
    return 0.0;
  }
  // The decoder accepts any finite float; the range holds here
  // (REQ-CONTRACT-44).
  const double value = data_.axes[static_cast<std::size_t>(index)];
  return std::isfinite(value) ? std::clamp(value, -1.0, 1.0) : 0.0;
}

bool Joystick::button(int number) const {
  if (number < 1 || number > std::min<int>(data_.button_count, 32)) {
    return false;
  }
  return ((data_.buttons >> (number - 1)) & 1u) != 0;
}

int Joystick::pov(int index) const {
  if (index < 0 ||
      index >= std::min<int>(data_.pov_count, driver_station::kMaxPovs)) {
    return -1;
  }
  // The decoder accepts any int16; anything but a direction reads centred
  // (REQ-CONTRACT-44).
  const int value = data_.povs[static_cast<std::size_t>(index)];
  return value >= 0 && value < 360 ? value : -1;
}

std::string_view Joystick::name() const {
  const char* end =
      std::find(std::begin(data_.name), std::end(data_.name), '\0');
  return {data_.name, static_cast<std::size_t>(end - data_.name)};
}

namespace {

detail::DriverStationLink* AttachPublicDriverStation(Node& node) {
  // Mark (and check REQ-SAFE-14 if already started) BEFORE attaching the
  // extension so a refused late construction leaves no DriverStationLink on
  // the node.
  detail::NodeAccess::mark_driver_station_reader(node);
  return &node.extension<detail::DriverStationLink>();
}

}  // namespace

DriverStation::DriverStation(Node& node)
    : link_{AttachPublicDriverStation(node)} {}

DriverStation::DriverStation(Node& node, std::function<void()> on_packet)
    : DriverStation{node} {
  if (on_packet) link_->Listen(std::move(on_packet));
}

bool DriverStation::connected() const {
  return detail::RequireDriverStationLink(link_).Connected();
}
bool DriverStation::flag(driver_station::DsFlags flag) const {
  return connected() &&
         (detail::RequireDriverStationLink(link_).data().fms.flags & flag) != 0;
}
bool DriverStation::enabled() const { return flag(driver_station::kEnabled); }
bool DriverStation::autonomous() const {
  return flag(driver_station::kAutonomous);
}
bool DriverStation::teleop() const { return flag(driver_station::kTeleop); }
bool DriverStation::test() const { return flag(driver_station::kTest); }
bool DriverStation::estop() const { return flag(driver_station::kEStop); }
bool DriverStation::fms_attached() const {
  return flag(driver_station::kFmsAttached);
}

driver_station::Alliance DriverStation::alliance() const {
  // The decoder accepts any byte; one outside the enum reads as unknown
  // (REQ-CONTRACT-44).
  const auto alliance =
      detail::RequireDriverStationLink(link_).data().fms.alliance;
  switch (alliance) {
    case driver_station::Alliance::kRed:
    case driver_station::Alliance::kBlue:
      return alliance;
    case driver_station::Alliance::kUnknown:
      break;
  }
  return driver_station::Alliance::kUnknown;
}
int DriverStation::station() const {
  // The decoder accepts any byte; one outside 1-3 reads as unknown
  // (REQ-CONTRACT-44).
  const int station =
      detail::RequireDriverStationLink(link_).data().fms.station;
  return station >= 1 && station <= 3 ? station : 0;
}
double DriverStation::match_time() const {
  return detail::RequireDriverStationLink(link_).data().fms.match_time_s;
}

std::string_view DriverStation::game_specific_message() const noexcept {
  if (link_ == nullptr) return {};
  const char* message = link_->data().fms.game_specific_message;
  return {message, strnlen(message, driver_station::kMaxGameMessageLength)};
}

std::uint16_t DriverStation::match_number() const noexcept {
  if (link_ == nullptr) return 0;
  return link_->data().fms.match_number;
}

driver_station::MatchType DriverStation::match_type() const noexcept {
  if (link_ == nullptr) return driver_station::MatchType::kNone;
  const auto match_type = link_->data().fms.match_type;
  switch (match_type) {
    case driver_station::MatchType::kPractice:
    case driver_station::MatchType::kQualification:
    case driver_station::MatchType::kElimination:
      return match_type;
    case driver_station::MatchType::kNone:
      break;
  }
  return driver_station::MatchType::kNone;
}

std::string_view DriverStation::event_name() const noexcept {
  if (link_ == nullptr) return {};
  const char* name = link_->data().fms.event_name;
  return {name, strnlen(name, driver_station::kMaxEventNameLength)};
}

std::uint8_t DriverStation::replay_number() const noexcept {
  if (link_ == nullptr) return 0;
  return link_->data().fms.replay_number;
}

float DriverStation::match_time_s() const noexcept {
  if (link_ == nullptr) return 0.0f;
  const float time_s = link_->data().fms.match_time_s;
  return std::isfinite(time_s) ? time_s : 0.0f;
}

Joystick DriverStation::joystick(std::size_t port) const {
  if (port >= driver_station::kMaxJoysticks) {
    throw std::out_of_range("no Driver Station joystick port " +
                            std::to_string(port) + " (ports are 0-" +
                            std::to_string(driver_station::kMaxJoysticks - 1) +
                            ")");
  }
  if (!connected()) return Joystick{};
  return Joystick{
      detail::RequireDriverStationLink(link_).data().joysticks[port]};
}

const driver_station::DriverStationData& DriverStation::data() const {
  return detail::RequireDriverStationLink(link_).data();
}

}  // namespace talos
