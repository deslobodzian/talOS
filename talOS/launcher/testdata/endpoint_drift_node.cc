// supervision_test's endpoint check fixture, run as `alpha`. It always
// publishes /alpha/state and reads /beta/state (optional, latest-only: the
// loop flags it, the probe does not), so a well-behaved run publishes ends
// that must compare equal to its probe's. With `drift = 1` in its subsystem
// table it also publishes /alpha/event, but only when not describing: the
// endpoint mismatch Node::describing() must never cause.
//
// With `lane` set it also writes beta's `teleop` target lane, with an
// OperatorArming opened in the probe and the run alike (the lane and the
// arming share one Driver Station watcher, internal_driver_station). `lane`
// says what the run changes:
//   "armed"               nothing: the lane opened with the arming
//                         (operator_arming) in both;
//   "armed_in_probe"      the run's lane is opened without it;
//   "armed_live"          only the run's lane is opened with it;
//   "driver_station_live" armed in both, and the run also reads the Driver
//                         Station itself, so its watcher is not internal.
// Each run differs from its probe in that one attribute of one end.

#include <optional>
#include <string>

#include "continuity_test/continuity_message_generated.h"
#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/target.h"
#include "talOS/node/node.h"

class EndpointDrift {
 public:
  explicit EndpointDrift(talos::Node& node)
      : state_{node.publish<continuity_test::Count>("/alpha/state")},
        peer_{node.subscribe<continuity_test::Count>("/beta/state",
                                                     {.optional = true})} {
    // Read while describing too, so the probe declares the key.
    const bool drift = node.param<int>("drift", 0) != 0;
    if (!node.describing() && drift) {
      drift_ = node.publish<continuity_test::Count>("/alpha/event");
    }
    const auto lane = node.param<std::string>("lane", "");
    if (lane.empty()) return;
    const bool live = !node.describing();
    arming_.emplace(node);
    bool armed = true;
    if (lane == "armed_in_probe") armed = !live;
    if (lane == "armed_live") armed = live;
    if (armed) {
      lane_.emplace(node, "beta", "teleop", *arming_);
    } else {
      lane_.emplace(node, "beta", "teleop");
    }
    if (lane == "driver_station_live" && live) {
      driver_station_ = talos::DriverStation{node};
    }
  }

  void update() {
    state_.send(continuity_test::Count{peer_.has_value() ? 1u : 0u, 0u});
  }

 private:
  talos::Publisher<continuity_test::Count> state_;
  talos::Subscription<continuity_test::Count> peer_;
  talos::Publisher<continuity_test::Count> drift_;
  std::optional<talos::OperatorArming> arming_;
  std::optional<talos::TargetLane<control::VelocityTarget>> lane_;
  talos::DriverStation driver_station_;
};

TALOS_NODE(EndpointDrift)
