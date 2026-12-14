#pragma once

// Shared helpers for the realtime event loop integration test targets
// (realtime_event_loop_test and realtime_event_loop_delivery_test): isolated
// topic names, prompt ON_PUBLISH options, an external sensor writer, and the
// hang-bounded await helper.

#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <thread>

#include "events_test/events_test_message_generated.h"
#include "talOS/events/callback.h"
#include "talOS/events/delivery.h"
#include "talOS/events/realtime_event_loop.h"
#include "talOS/events/test_robot.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos::event::realtime_test {

// macOS caps shared-memory object names at 31 characters, so these stay short.
// The pid keeps concurrent test runs from colliding on the same objects.
inline testing::Topics realtime_topics() {
  const std::string pid = std::to_string(::getpid());
  return testing::Topics{"/ts_" + pid, "/tp_" + pid, "/tc_" + pid};
}

// How long a wait for an event, or a run that ends on one, may take before the
// test fails: it only bounds a hang (docs/TESTING.md §6.3), and is far below
// the 30 s backstop of on_publish(), so no delivery can wait for that.
inline constexpr std::chrono::seconds kHangBound{10};

inline std::uint16_t register_sensor_watcher(RealtimeEventLoop<>& loop,
                                             const std::string& topic,
                                             Thunk callback = Thunk{}) {
  return loop.register_watcher(topic, sizeof(EventsTest::SensorMessage),
                               alignof(EventsTest::SensorMessage),
                               talos::schema::Of<EventsTest::SensorMessage>(),
                               callback);
}

// A loop that sleeps until a publication on a prompt watcher wakes it. The
// backstop is far beyond every test's bound, so a delivery that waited for
// it fails the test instead of passing late.
inline RealtimeEventLoop<>::Options on_publish() {
  RealtimeEventLoop<>::Options options;
  options.delivery = Delivery::ON_PUBLISH;
  options.wake_backstop = std::chrono::seconds{30};
  return options;
}

// The writer end of a sensor topic, for tests that publish from outside the
// loop. It claims the topic when constructed, so the wake a writer taking
// over a topic sends its readers happens then, not at a publication a test
// times.
class SensorWriter {
 public:
  explicit SensorWriter(const std::string& topic)
      : queue_{topic,
               sizeof(EventsTest::SensorMessage),
               alignof(EventsTest::SensorMessage),
               talos::schema::Of<EventsTest::SensorMessage>(),
               MAX_SLOTS,
               RTMSOptions{.publisher = true}} {}
  bool publish(int value) {
    const EventsTest::SensorMessage message{value, 0.0F, 0.0F};
    return queue_.write(std::span<const std::byte>{
               reinterpret_cast<const std::byte*>(&message),
               sizeof(message)}) == WriteResult::SUCCESS;
  }

 private:
  RTMSQueue queue_;
};

// Spins (yielding) until `ready`, for at most kHangBound; false on giving up,
// so a loop that never gets there fails its test instead of hanging it.
template <typename Ready>
bool await(Ready ready) {
  const auto give_up = std::chrono::steady_clock::now() + kHangBound;
  while (!ready()) {
    if (std::chrono::steady_clock::now() > give_up) return false;
    std::this_thread::yield();
  }
  return true;
}

}  // namespace talos::event::realtime_test
