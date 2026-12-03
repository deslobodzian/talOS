// An exported C++ node, plus where the framework it calls lives, for
// cpp_node_test.py.
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

#include "python/talos_test_message_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/hardware/gateway.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"

namespace {

// Its update() is C++, which cpp_node_test's describe case reads back.
struct Probe {
  explicit Probe(talos::Node&) {}
  void update() { ++ticks; }
  int ticks = 0;
};

// Always fails construction with a specific parameter diagnostic so
// cpp_node_test can verify HostCppNode propagates e.what() via
// talos_last_error.
struct FailingProbe {
  explicit FailingProbe(talos::Node& node) {
    (void)node.param<double>("required_gain");
  }
};

// Calls into a ThrowingProbe after its construction failed: each would run
// on a destroyed object.
int g_orphan_calls = 0;
void CountOrphanCall(const void* /*object*/) { ++g_orphan_calls; }

// Registers a timer, a subscription callback and an after_update hook, each
// capturing this, then fails construction.
struct ThrowingProbe {
  explicit ThrowingProbe(talos::Node& node) {
    using namespace std::chrono_literals;
    node.every(10ms, [this] { CountOrphanCall(this); });
    node.subscribe<demo::Goal>(
        "/test/state", [this](const demo::Goal&) { CountOrphanCall(this); });
    node.after_update([this] { CountOrphanCall(this); });
    throw std::runtime_error("ThrowingProbe refused after registering");
  }
};

// Which hosted update() ran, in order: 1 for FirstCounter, 2 for
// SecondCounter (at most kUpdateLogSize entries).
constexpr int kUpdateLogSize = 64;
int g_update_log[kUpdateLogSize] = {};
int g_update_log_size = 0;
void LogUpdate(int which) {
  if (g_update_log_size < kUpdateLogSize) {
    g_update_log[g_update_log_size++] = which;
  }
}

// Two hosted classes with an update() each, for one node to host both.
struct FirstCounter {
  explicit FirstCounter(talos::Node&) {}
  void update() { LogUpdate(1); }
};
struct SecondCounter {
  explicit SecondCounter(talos::Node&) {}
  void update() { LogUpdate(2); }
};

// A pointer to a non-virtual member function under the Itanium C++ ABI
// (Linux and macOS): the function's address, then the this-adjustment.
struct MemberFunction {
  const void* address;
  std::ptrdiff_t adjustment;
};

}  // namespace

TALOS_EXPORT_NODE(probe, Probe)
TALOS_EXPORT_NODE(failing_probe, FailingProbe)
TALOS_EXPORT_NODE(throwing_probe, ThrowingProbe)
TALOS_EXPORT_NODE(first_counter, FirstCounter)
TALOS_EXPORT_NODE(second_counter, SecondCounter)

extern "C" int talos_probe_orphan_calls() { return g_orphan_calls; }
extern "C" int talos_probe_update_log_size() { return g_update_log_size; }
extern "C" int talos_probe_update_log_at(int index) {
  return index >= 0 && index < g_update_log_size ? g_update_log[index] : 0;
}
extern "C" void talos_probe_update_log_clear() { g_update_log_size = 0; }

// The node and devices functions this library calls, as resolved from it.
extern "C" const void* talos_probe_node_function() {
  return reinterpret_cast<const void*>(
      &talos::detail::NodeAccess::add_extension);
}
extern "C" const void* talos_probe_devices_function() {
  return reinterpret_cast<const void*>(&talos::robot_enabled);
}
// A framework function node_api itself never calls: it is in
// libtalos_node.so only because that library links the hardware package
// whole, and this library does not link without it.
extern "C" const void* talos_probe_hardware_function() {
  return std::bit_cast<MemberFunction>(&talos::hardware::Gateway::Reconfigure)
      .address;
}
