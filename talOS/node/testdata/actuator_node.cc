// A node shaped like an actuator with a network dependency, for the
// --describe tests. It registers the endpoints the devices layer registers
// for a motor (its hardware request, and a subscription to /hw/state;
// talOS/node cannot depend on talOS/devices, so they carry a stand-in
// message), reads parameters of several kinds (one only when another is set,
// one only under --sim, one from another subsystem's table), and binds a UDP
// socket on its `port` unless it is being described, as the node development
// guide tells a node that opens a device to do. A run that cannot bind exits
// 1 naming the port. Its first update() prints every key its constructor read
// and stops the node: what the running node read, to hold its probe to.

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#include "node_test/node_test_message_generated.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/process/process.h"

class Actuator {
 public:
  explicit Actuator(talos::Node& node)
      : node_{node},
        gain_{node.param<double>("gain")},
        label_{node.param<std::string>("label", "none")},
        state_{node.subscribe<node_test::Count>("/hw/state")},
        output_{node.publish<node_test::Count>("/actuator_node/state")} {
    using talos::detail::NodeAccess;
    NodeAccess::add_hardware_request(node, sizeof(node_test::Count),
                                     alignof(node_test::Count),
                                     talos::schema::Of<node_test::Count>());
    if (node.param<bool>("homing", false)) {
      homing_speed_rps_ = node.param<double>("homing_speed_rps");
    }
    if (node.simulation()) {
      sim_lag_ms_ = node.param<std::int64_t>("sim_lag_ms", 0);
    }
    ratio_ = node.param_of<double>("mechanism", "ratio", 1.0);
    const auto port = node.param<std::int64_t>("port");
    if (!node.describing()) Bind(port);
  }
  ~Actuator() {
    if (socket_ >= 0) ::close(socket_);
  }
  Actuator(const Actuator&) = delete;
  Actuator& operator=(const Actuator&) = delete;
  Actuator(Actuator&&) = delete;
  Actuator& operator=(Actuator&&) = delete;

  void update() {
    std::string line = "params read:";
    for (const auto& read : talos::detail::NodeAccess::params_read(node_)) {
      line += " " + read.subsystem + "." + read.key;
    }
    std::printf("%s\n", line.c_str());
    std::fflush(stdout);
    const double sum = gain_ + ratio_ + homing_speed_rps_;
    output_.send(node_test::Count{static_cast<std::int64_t>(sum) + sim_lag_ms_,
                                  static_cast<std::int64_t>(label_.size())});
    talos::process::stop_requested.store(true);
  }

 private:
  void Bind(std::int64_t port) {
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    if (socket_ < 0 || ::bind(socket_, reinterpret_cast<sockaddr*>(&address),
                              sizeof address) != 0) {
      const int error = errno;
      if (socket_ >= 0) ::close(socket_);
      socket_ = -1;
      throw std::runtime_error("actuator_node: cannot bind UDP port " +
                               std::to_string(port) + ": " +
                               std::strerror(error));
    }
  }

  talos::Node& node_;
  double gain_;
  std::string label_;
  double homing_speed_rps_ = 0.0;
  std::int64_t sim_lag_ms_ = 0;
  double ratio_ = 1.0;
  int socket_ = -1;
  talos::Subscription<node_test::Count> state_;
  talos::Publisher<node_test::Count> output_;
};

TALOS_NODE(Actuator)
