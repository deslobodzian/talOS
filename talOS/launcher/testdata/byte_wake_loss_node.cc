// supervision_test's lost-wake fixture, run as `alpha`: it loses one wake
// notification on its byte topic, /alpha/telemetry (Node::publish_bytes),
// which its loop does not write. Its constructor lowers the descriptor limit
// right before WakeSender::open() inside publish_bytes() so the shared wake
// socket fails with EMFILE and degrades gracefully, then holds a reader armed
// on a wake receiver of its own; its first tick publishes, triggering
// WakeOutcome::FAILED and counting wake_failures == 1. Under --describe it only
// declares the topic.

#include <fcntl.h>
#include <sys/resource.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <stdexcept>

#include "talOS/node/node.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"
#include "talOS/schema/identity.h"

namespace {

constexpr std::size_t kMessageBytes = 8;

talos::BytePublisher MakePublisher(talos::Node& node) {
  if (node.describing()) {
    return node.publish_bytes("/alpha/telemetry", kMessageBytes);
  }
  rlimit saved{};
  if (::getrlimit(RLIMIT_NOFILE, &saved) != 0) {
    throw std::runtime_error("cannot read RLIMIT_NOFILE");
  }
  struct Guard {
    rlimit saved;
    bool restore{true};
    ~Guard() {
      talos::detail::before_wake_open_for_testing = nullptr;
      if (restore) (void)::setrlimit(RLIMIT_NOFILE, &saved);
    }
  } guard{saved};
  talos::detail::before_wake_open_for_testing = [] {
    const int lowest = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
    rlimit current{};
    if (lowest >= 0 && ::close(lowest) == 0 &&
        ::getrlimit(RLIMIT_NOFILE, &current) == 0) {
      const rlimit lowered{.rlim_cur = static_cast<rlim_t>(lowest),
                           .rlim_max = current.rlim_max};
      (void)::setrlimit(RLIMIT_NOFILE, &lowered);
    }
  };
  auto publisher = node.publish_bytes("/alpha/telemetry", kMessageBytes);
  talos::detail::before_wake_open_for_testing = nullptr;
  guard.restore = false;
  if (::setrlimit(RLIMIT_NOFILE, &saved) != 0) {
    throw std::runtime_error("cannot raise the descriptor limit again");
  }
  return publisher;
}

class ByteWakeLoss {
 public:
  explicit ByteWakeLoss(talos::Node& node) : frames_{MakePublisher(node)} {
    if (node.describing()) return;
    reader_.emplace(
        "/alpha/telemetry", kMessageBytes, talos::kMessageAlignment,
        talos::schema::Bytes(), talos::BytePublishOptions{}.slots,
        RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                    .read_mode = ReadMode::SEQUENCE});
    reader_id_ = reader_->register_reader();
    if (!reader_id_) throw std::runtime_error("no reader slot");
    reader_->set_reader_wake(*reader_id_, receiver_.id());
    if (!reader_->arm_wake(*reader_id_))
      throw std::runtime_error("the reader could not arm");
  }

  void update() {
    if (sent_ || !reader_) return;
    sent_ = true;
    const std::array<std::byte, kMessageBytes> frame{};
    frames_.send(frame);
  }

 private:
  talos::BytePublisher frames_;
  std::optional<RTMSQueue> reader_;
  std::optional<std::size_t> reader_id_;
  talos::WakeReceiver receiver_;
  bool sent_ = false;
};

}  // namespace

TALOS_NODE(ByteWakeLoss)
