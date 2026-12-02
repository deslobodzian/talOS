#include <gtest/gtest.h>
#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/process/process.h"
#include "talOS/vision/capture/avfoundation_source.h"
#include "talOS/vision/capture/v4l2_source.h"

namespace talos::vision {
namespace {
TEST(Capture, TimestampKindsConvertAtOneBoundary) {
  // exposure 200, readout 50, latency offset 300: each kind's geometry, then
  // the camera's measured offset, which applies to every kind.
  EXPECT_EQ(
      CaptureMidpoint(1000, TimestampKind::kStartOfExposure, 200, 50, 300),
      800);
  EXPECT_EQ(CaptureMidpoint(1000, TimestampKind::kEndOfFrame, 200, 50, 300),
            550);
  for (auto kind : {TimestampKind::kExposure, TimestampKind::kDelivery,
                    TimestampKind::kPresentation}) {
    EXPECT_EQ(CaptureMidpoint(1000, kind, 200, 50, 300), 700);
    EXPECT_FALSE(CaptureMidpoint(299, kind, 200, 50, 300));
  }
  EXPECT_FALSE(
      CaptureMidpoint(199, TimestampKind::kStartOfExposure, 200, 50, 300));
  EXPECT_FALSE(
      CaptureMidpoint(UINT64_MAX, TimestampKind::kStartOfExposure, 200, 0, 0));
  EXPECT_FALSE(CaptureMidpoint(449, TimestampKind::kEndOfFrame, 200, 50, 300));
}

#if defined(__linux__)
TEST(Capture, LinuxTimestampFlagsRetainSourceMeaning) {
  EXPECT_EQ(V4L2TimestampKind(V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
                              V4L2_BUF_FLAG_TSTAMP_SRC_SOE),
            TimestampKind::kStartOfExposure);
  EXPECT_EQ(V4L2TimestampKind(V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
                              V4L2_BUF_FLAG_TSTAMP_SRC_EOF),
            TimestampKind::kEndOfFrame);
  EXPECT_EQ(V4L2TimestampKind(V4L2_BUF_FLAG_TSTAMP_SRC_SOE),
            TimestampKind::kDelivery);
  EXPECT_EQ(V4L2TimestampKind(V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
                                  V4L2_BUF_FLAG_TSTAMP_SRC_SOE,
                              "uvcvideo"),
            TimestampKind::kDelivery);
}

TEST(Capture, LinuxDriverTimestampSanityChecksZeroFutureAndStale) {
  constexpr uint32_t kMonoSoe =
      V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
  constexpr int64_t kDeliveryNs = 100'000'000'000LL;      // 100.0 s
  constexpr int64_t kNodeDeliveryNs = 200'000'000'000LL;  // 200.0 s

  // Valid driver timestamp 12 ms before delivery: mapped into node clock.
  {
    const timeval tv{99, 988'000};
    const auto r = ResolveV4L2Timestamp(kMonoSoe, tv, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs - 12'000'000LL);
    EXPECT_EQ(r.raw_timestamp_ns, 99'988'000'000LL);
    EXPECT_EQ(r.kind, TimestampKind::kStartOfExposure);
  }
  // The window is (delivery - 5 s, delivery]. Its closed end, age == 0:
  // accepted.
  {
    const timeval tv{100, 0};
    const auto r = ResolveV4L2Timestamp(kMonoSoe, tv, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kStartOfExposure);
  }
  // Inside its open end, 1 us (the timestamp's resolution) short of 5 s:
  // accepted.
  {
    const timeval tv{95, 1};
    const auto r = ResolveV4L2Timestamp(kMonoSoe, tv, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs - 4'999'999'000LL);
    EXPECT_EQ(r.raw_timestamp_ns, 95'000'001'000LL);
    EXPECT_EQ(r.kind, TimestampKind::kStartOfExposure);
  }
  // Zero driver timestamp (even when delivery_ns < 5 s): falls back.
  {
    const timeval zero{0, 0};
    const auto r =
        ResolveV4L2Timestamp(kMonoSoe, zero, 2'000'000'000LL, 2'000'000'000LL);
    EXPECT_EQ(r.capture_time_ns, 2'000'000'000LL);
    EXPECT_EQ(r.raw_timestamp_ns, 2'000'000'000LL);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
  // Future driver timestamp (1 us ahead of delivery): falls back.
  {
    const timeval future{100, 1};
    const auto r = ResolveV4L2Timestamp(kMonoSoe, future, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
  // Stale driver timestamp (exactly 5 s old or 10 s old): falls back.
  for (const timeval stale : {timeval{95, 0}, timeval{90, 0}}) {
    const auto r = ResolveV4L2Timestamp(kMonoSoe, stale, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
  // Negative or malformed tv_usec: falls back.
  for (const timeval bad :
       {timeval{-1, 0}, timeval{99, -1}, timeval{99, 1'000'000}}) {
    const auto r = ResolveV4L2Timestamp(kMonoSoe, bad, kDeliveryNs,
                                        kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
  // A stamp not in CLOCK_MONOTONIC (type UNKNOWN, or COPY: a memory-to-memory
  // device's copy of its output buffer's stamp) falls back, though it lies in
  // the window.
  for (const uint32_t type :
       {V4L2_BUF_FLAG_TIMESTAMP_UNKNOWN, V4L2_BUF_FLAG_TIMESTAMP_COPY}) {
    SCOPED_TRACE(testing::Message() << "timestamp type " << type);
    const timeval tv{99, 990'000};
    const auto r = ResolveV4L2Timestamp(type | V4L2_BUF_FLAG_TSTAMP_SRC_SOE, tv,
                                        kDeliveryNs, kNodeDeliveryNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
}

// The driver stamp is whole microseconds, but the monotonic reading it is
// judged against is nanoseconds: the window (delivery - 5 s, delivery] holds
// to the nanosecond at both ends.
TEST(Capture, LinuxDriverTimestampWindowHoldsToTheNanosecond) {
  constexpr uint32_t kMonoSoe =
      V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
  constexpr timeval kStamp{100, 0};
  constexpr int64_t kStampNs = 100'000'000'000LL;
  constexpr int64_t kNodeDeliveryNs = 200'000'000'000LL;
  const struct {
    int64_t age_ns;  // delivery_ns - the driver's stamp.
    bool accepted;
  } cases[] = {
      {-1, false},  // The monotonic read 1 ns before the stamp.
      {0, true},
      {kMaxV4L2DriverTimestampAgeNs - 1, true},
      {kMaxV4L2DriverTimestampAgeNs, false},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(testing::Message() << "age_ns " << c.age_ns);
    const auto r = ResolveV4L2Timestamp(kMonoSoe, kStamp, kStampNs + c.age_ns,
                                        kNodeDeliveryNs, "rkisp1");
    if (c.accepted) {
      EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs - c.age_ns);
      EXPECT_EQ(r.raw_timestamp_ns, kStampNs);
      EXPECT_EQ(r.kind, TimestampKind::kStartOfExposure);
    } else {
      EXPECT_EQ(r.capture_time_ns, kNodeDeliveryNs);
      EXPECT_EQ(r.raw_timestamp_ns, kStampNs + c.age_ns);
      EXPECT_EQ(r.kind, TimestampKind::kDelivery);
    }
  }
}

// The node clock is read apart from the monotonic one and may read less than
// the stamp's age (just after boot, or a node clock behind it). The mapped
// time is then never negative: down to an age equal to the node reading the
// stamp maps, to 0 at that edge; 1 ns more falls back to the readings.
TEST(Capture, LinuxDriverTimestampNeverMapsBeforeTheNodeClocksZero) {
  constexpr uint32_t kMonoSoe =
      V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
  constexpr timeval kStamp{100, 0};
  constexpr int64_t kStampNs = 100'000'000'000LL;
  constexpr int64_t kAgeNs = 30'000'000;
  constexpr int64_t kDeliveryNs = kStampNs + kAgeNs;
  {
    const auto r =
        ResolveV4L2Timestamp(kMonoSoe, kStamp, kDeliveryNs, kAgeNs, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, 0);
    EXPECT_EQ(r.raw_timestamp_ns, kStampNs);
    EXPECT_EQ(r.kind, TimestampKind::kStartOfExposure);
  }
  {
    const auto r = ResolveV4L2Timestamp(kMonoSoe, kStamp, kDeliveryNs,
                                        kAgeNs - 1, "rkisp1");
    EXPECT_EQ(r.capture_time_ns, kAgeNs - 1);
    EXPECT_EQ(r.raw_timestamp_ns, kDeliveryNs);
    EXPECT_EQ(r.kind, TimestampKind::kDelivery);
  }
}

struct FakeV4L2State {
  static constexpr uint32_t kWidth = 64;
  static constexpr uint32_t kHeight = 48;
  static constexpr uint32_t kFps = 30;
  static constexpr size_t kBufSize = static_cast<size_t>(kWidth) * kHeight;

  std::mutex mu;
  int open_fds{0};
  int active_mmaps{0};
  int streamon_count{0};
  int streamoff_count{0};
  int next_fd{100};
  std::vector<uint8_t> backing[2]{std::vector<uint8_t>(kBufSize, 0x55),
                                  std::vector<uint8_t>(kBufSize, 0x55)};

  V4L2Syscalls Syscalls(std::function<int(pollfd*, nfds_t, int)> poll_fn) {
    V4L2Syscalls sys;
    sys.open_fn = [this](const char*, int) {
      std::lock_guard lock(mu);
      ++open_fds;
      return next_fd++;
    };
    sys.close_fn = [this](int) {
      std::lock_guard lock(mu);
      --open_fds;
      return 0;
    };
    // NOLINTNEXTLINE(google-runtime-int): glibc ioctl request type
    sys.ioctl_fn = [this](int, unsigned long req, void* arg) -> int {
      switch (req) {
        case VIDIOC_QUERYCAP: {
          auto* c = static_cast<v4l2_capability*>(arg);
          c->capabilities = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
          std::strncpy(reinterpret_cast<char*>(c->driver), "fakev4l2",
                       sizeof(c->driver) - 1);
          return 0;
        }
        case VIDIOC_ENUM_FMT: {
          auto* f = static_cast<v4l2_fmtdesc*>(arg);
          if (f->index > 0) {
            errno = EINVAL;
            return -1;
          }
          f->pixelformat = V4L2_PIX_FMT_GREY;
          return 0;
        }
        case VIDIOC_ENUM_FRAMESIZES: {
          auto* s = static_cast<v4l2_frmsizeenum*>(arg);
          if (s->index > 0) {
            errno = EINVAL;
            return -1;
          }
          s->type = V4L2_FRMSIZE_TYPE_DISCRETE;
          s->discrete.width = kWidth;
          s->discrete.height = kHeight;
          return 0;
        }
        case VIDIOC_ENUM_FRAMEINTERVALS: {
          auto* iv = static_cast<v4l2_frmivalenum*>(arg);
          if (iv->index > 0) {
            errno = EINVAL;
            return -1;
          }
          iv->type = V4L2_FRMIVAL_TYPE_DISCRETE;
          iv->discrete.numerator = 1;
          iv->discrete.denominator = kFps;
          return 0;
        }
        case VIDIOC_S_FMT: {
          auto* fmt = static_cast<v4l2_format*>(arg);
          fmt->fmt.pix.bytesperline = kWidth;
          fmt->fmt.pix.sizeimage = kBufSize;
          return 0;
        }
        case VIDIOC_S_PARM: {
          auto* p = static_cast<v4l2_streamparm*>(arg);
          p->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
          p->parm.capture.timeperframe = {1, kFps};
          return 0;
        }
        case VIDIOC_QUERYCTRL: {
          errno = EINVAL;
          return -1;
        }
        case VIDIOC_REQBUFS: {
          auto* r = static_cast<v4l2_requestbuffers*>(arg);
          r->count = 2;
          return 0;
        }
        case VIDIOC_QUERYBUF: {
          auto* b = static_cast<v4l2_buffer*>(arg);
          b->length = kBufSize;
          b->m.offset = b->index * 4096;
          return 0;
        }
        case VIDIOC_QBUF:
          return 0;
        case VIDIOC_STREAMON: {
          std::lock_guard lock(mu);
          ++streamon_count;
          return 0;
        }
        case VIDIOC_STREAMOFF: {
          std::lock_guard lock(mu);
          ++streamoff_count;
          return 0;
        }
        default:
          errno = EINVAL;
          return -1;
      }
    };
    sys.mmap_fn = [this](void*, size_t, int, int, int, off_t offset) -> void* {
      std::lock_guard lock(mu);
      ++active_mmaps;
      const size_t idx = static_cast<size_t>(offset / 4096) % 2;
      return backing[idx].data();
    };
    sys.munmap_fn = [this](void*, size_t) {
      std::lock_guard lock(mu);
      --active_mmaps;
      return 0;
    };
    sys.poll_fn = std::move(poll_fn);
    return sys;
  }
};

TEST(Capture, LinuxDisconnectReleasesDeviceAllowsSelfStopAndSetMode) {
  CameraSourceConfig config;
  config.device_path = "/dev/fakevideo0";
  config.width = FakeV4L2State::kWidth;
  config.height = FakeV4L2State::kHeight;
  config.fps = FakeV4L2State::kFps;
  config.format = PixelFormat::kGray8;

  // Case 1: POLLHUP unplug releases fd and mmaps BEFORE invoking the
  // disconnect callback, and calling Stop() inside the disconnect callback on
  // the worker thread does not self-join.
  {
    FakeV4L2State state;
    auto source = CreateV4L2CameraSourceForTest(
        config, state.Syscalls([](pollfd* fds, nfds_t, int) {
          fds[0].revents = POLLHUP;
          return 1;
        }));
    std::mutex mu;
    std::condition_variable cv;
    bool disconnected = false;
    int open_fds_in_cb = -1;
    int active_mmaps_in_cb = -1;
    bool running_in_cb = true;
    source->SetConnectionCallback([&](ConnectionState conn, std::string_view) {
      if (conn != ConnectionState::kDisconnected) return;
      {
        std::lock_guard lock(state.mu);
        open_fds_in_cb = state.open_fds;
        active_mmaps_in_cb = state.active_mmaps;
      }
      running_in_cb = source->IsRunning();
      source->Stop();
      {
        std::lock_guard lock(mu);
        disconnected = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnected; }));
    }
    EXPECT_EQ(open_fds_in_cb, 0);
    EXPECT_EQ(active_mmaps_in_cb, 0);
    EXPECT_FALSE(running_in_cb);
    EXPECT_FALSE(source->IsRunning());
    EXPECT_FALSE(source->IsConnected());
    source->Stop();
  }

  // Case 2: After worker exits on disconnect WITHOUT calling Stop(), SetMode()
  // and SetControls() join the exited worker and succeed.
  {
    FakeV4L2State state;
    auto source = CreateV4L2CameraSourceForTest(
        config, state.Syscalls([](pollfd* fds, nfds_t, int) {
          fds[0].revents = POLLHUP;
          return 1;
        }));
    std::mutex mu;
    std::condition_variable cv;
    bool disconnected = false;
    source->SetConnectionCallback([&](ConnectionState conn, std::string_view) {
      if (conn != ConnectionState::kDisconnected) return;
      {
        std::lock_guard lock(mu);
        disconnected = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnected; }));
    }
    EXPECT_FALSE(source->IsRunning());
    EXPECT_TRUE(source->SetMode({128, 96, 60.0, PixelFormat::kGray8}));
    EXPECT_TRUE(source->SetControls({.exposure_ms = 2.0, .gain = 5.0}));
    EXPECT_EQ(source->CurrentMode().width, 128u);
    EXPECT_DOUBLE_EQ(source->GetControls().exposure_ms, 2.0);
    {
      std::lock_guard lock(state.mu);
      EXPECT_EQ(state.open_fds, 0);
      EXPECT_EQ(state.active_mmaps, 0);
    }
  }

  // Case 3: Calling Stop() from FrameCallback on the worker thread must not
  // self-join and must not close fd_/unmap buffers before Capture() finishes
  // VIDIOC_QBUF and exits cleanly.
  {
    FakeV4L2State state;
    std::atomic<int> poll_calls{0};
    auto sys = state.Syscalls([&](pollfd* fds, nfds_t, int) {
      if (poll_calls.fetch_add(1) == 0) {
        fds[0].revents = POLLIN;
        return 1;
      }
      return 0;
    });
    auto base_ioctl = sys.ioctl_fn;
    std::atomic<bool> qbuf_saw_closed_device{false};
    std::atomic<int> qbuf_after_frame{0};
    std::atomic<bool> frame_delivered{false};
    sys.ioctl_fn = [&, base_ioctl](int fd, unsigned long req, void* arg) {
      if (req == VIDIOC_DQBUF) {
        auto* b = static_cast<v4l2_buffer*>(arg);
        b->index = 0;
        b->bytesused = FakeV4L2State::kBufSize;
        b->flags = 0;
        return 0;
      }
      if (req == VIDIOC_QBUF && frame_delivered.load()) {
        std::lock_guard lock(state.mu);
        if (state.open_fds <= 0 || state.active_mmaps <= 0) {
          qbuf_saw_closed_device.store(true);
        }
        qbuf_after_frame.fetch_add(1);
      }
      return base_ioctl(fd, req, arg);
    };
    auto source = CreateV4L2CameraSourceForTest(config, std::move(sys));
    std::mutex mu;
    std::condition_variable cv;
    bool cb_ran = false;
    bool set_mode_in_frame_cb = true;
    int open_fds_after_self_stop = -1;
    int active_mmaps_after_self_stop = -1;
    source->SetFrameCallback([&](const Frame&) {
      frame_delivered.store(true);
      source->Stop();
      set_mode_in_frame_cb =
          source->SetMode({160, 120, 60.0, PixelFormat::kGray8});
      {
        std::lock_guard lock(state.mu);
        open_fds_after_self_stop = state.open_fds;
        active_mmaps_after_self_stop = state.active_mmaps;
      }
      {
        std::lock_guard lock(mu);
        cb_ran = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(
          cv.wait_for(lock, std::chrono::seconds{10}, [&] { return cb_ran; }));
    }
    EXPECT_FALSE(set_mode_in_frame_cb);
    EXPECT_GT(open_fds_after_self_stop, 0);
    EXPECT_GT(active_mmaps_after_self_stop, 0);
    // External Stop() joins the retired worker after Capture() finishes
    // VIDIOC_QBUF and releases the device.
    source->Stop();
    EXPECT_EQ(qbuf_after_frame.load(), 1);
    EXPECT_FALSE(qbuf_saw_closed_device.load());
    {
      std::lock_guard lock(state.mu);
      EXPECT_EQ(state.open_fds, 0);
      EXPECT_EQ(state.active_mmaps, 0);
    }
  }

  // Case 4: External Stop() overlapping FrameCallback invoking Stop() must
  // never AB-BA deadlock on lifecycle_mutex_ vs worker_.join().
  {
    FakeV4L2State state;
    std::atomic<int> poll_calls{0};
    auto sys = state.Syscalls([&](pollfd* fds, nfds_t, int) {
      if (poll_calls.fetch_add(1) == 0) {
        fds[0].revents = POLLIN;
        return 1;
      }
      return 0;
    });
    auto base_ioctl = sys.ioctl_fn;
    sys.ioctl_fn = [base_ioctl](int fd, unsigned long req, void* arg) {
      if (req == VIDIOC_DQBUF) {
        auto* b = static_cast<v4l2_buffer*>(arg);
        b->index = 0;
        b->bytesused = FakeV4L2State::kBufSize;
        b->flags = 0;
        return 0;
      }
      return base_ioctl(fd, req, arg);
    };
    auto source = CreateV4L2CameraSourceForTest(config, std::move(sys));
    std::mutex mu;
    std::condition_variable cv;
    bool in_callback = false;
    bool external_stop_started = false;
    source->SetFrameCallback([&](const Frame&) {
      {
        std::lock_guard lock(mu);
        in_callback = true;
      }
      cv.notify_one();
      {
        std::unique_lock lock(mu);
        cv.wait_for(lock, std::chrono::seconds{5},
                    [&] { return external_stop_started; });
      }
      // Concurrent self-Stop() while external Stop() is joining worker_.
      source->Stop();
    });
    ASSERT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return in_callback; }));
    }
    std::thread stopper([&] {
      {
        std::lock_guard lock(mu);
        external_stop_started = true;
      }
      cv.notify_one();
      source->Stop();
    });
    stopper.join();
    EXPECT_FALSE(source->IsRunning());
    {
      std::lock_guard lock(state.mu);
      EXPECT_EQ(state.open_fds, 0);
      EXPECT_EQ(state.active_mmaps, 0);
    }
  }

  // Case 5: Calling SetMode() and SetControls() directly inside the
  // kDisconnected callback (without calling Stop() first) succeeds on the
  // worker thread after the device has been released.
  {
    FakeV4L2State state;
    auto source = CreateV4L2CameraSourceForTest(
        config, state.Syscalls([](pollfd* fds, nfds_t, int) {
          fds[0].revents = POLLHUP;
          return 1;
        }));
    std::mutex mu;
    std::condition_variable cv;
    bool disconnected = false;
    bool set_mode_ok = false;
    bool set_controls_ok = false;
    source->SetConnectionCallback([&](ConnectionState conn, std::string_view) {
      if (conn != ConnectionState::kDisconnected) return;
      set_mode_ok = source->SetMode({160, 120, 60.0, PixelFormat::kGray8});
      set_controls_ok = source->SetControls({.exposure_ms = 3.5, .gain = 7.0});
      {
        std::lock_guard lock(mu);
        disconnected = true;
      }
      cv.notify_one();
    });
    ASSERT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return disconnected; }));
    }
    EXPECT_TRUE(set_mode_ok);
    EXPECT_TRUE(set_controls_ok);
    EXPECT_EQ(source->CurrentMode().width, 160u);
    EXPECT_EQ(source->CurrentMode().height, 120u);
    EXPECT_DOUBLE_EQ(source->CurrentMode().fps, 60.0);
    EXPECT_DOUBLE_EQ(source->GetControls().exposure_ms, 3.5);
    EXPECT_DOUBLE_EQ(source->GetControls().gain, 7.0);
    source->Stop();
    {
      std::lock_guard lock(state.mu);
      EXPECT_EQ(state.open_fds, 0);
      EXPECT_EQ(state.active_mmaps, 0);
    }
  }
}

// What a dequeued buffer becomes: a frame of the driver's padded row stride
// and pixels, stamped from the driver's monotonic timestamp (not the time the
// capture thread dequeued it), or a counted drop when the driver flags the
// buffer as errored. Each buffer's stamp is judged against a CLOCK_MONOTONIC
// read made after its own dequeue and mapped onto the node clock read with
// it; one whose stamp is after that read is still delivered, at the node
// clock's reading, as a delivery stamp. Frames the driver lost before the
// dequeue: LinuxDriverSequenceGapsCountAsDropped.
TEST(Capture, LinuxDeliveredFrameKeepsDriverStrideStampAndCountsErrors) {
  constexpr uint32_t kStride = FakeV4L2State::kWidth + 16;  // Row padding.
  constexpr size_t kPaddedSize =
      static_cast<size_t>(kStride) * FakeV4L2State::kHeight;
  // Every buffer carries the driver stamp 99.97 s. The monotonic clock reads
  // 30 ms and 123 ns after it at the first two dequeues and 1 ns before it
  // at the third; the node clock reads 200 s, 201 s and 202 s.
  constexpr int64_t kDriverNs = 99'970'000'000;
  constexpr int64_t kMonotonicNs[3] = {kDriverNs + 30'000'123,
                                       kDriverNs + 30'000'123, kDriverNs - 1};
  constexpr int64_t kNodeNs[3] = {200'000'000'000, 201'000'000'000,
                                  202'000'000'000};
  CameraSourceConfig config;
  config.device_path = "/dev/fakevideo0";
  config.width = FakeV4L2State::kWidth;
  config.height = FakeV4L2State::kHeight;
  config.fps = FakeV4L2State::kFps;
  config.format = PixelFormat::kGray8;

  FakeV4L2State state;
  std::vector<uint8_t> padded(kPaddedSize);
  for (size_t i = 0; i < padded.size(); ++i) {
    padded[i] = static_cast<uint8_t>(7 * i + 1);
  }
  std::atomic<int> polls{0};
  auto sys = state.Syscalls([&](pollfd* fds, nfds_t, int) {
    if (polls.fetch_add(1) < 3) {
      fds[0].revents = POLLIN;
      return 1;
    }
    return 0;
  });
  auto base_ioctl = sys.ioctl_fn;
  std::atomic<int> dequeues{0};
  // NOLINTNEXTLINE(google-runtime-int): glibc ioctl request type
  sys.ioctl_fn = [&, base_ioctl](int fd, unsigned long req, void* arg) {
    if (req == VIDIOC_DQBUF) {
      auto* b = static_cast<v4l2_buffer*>(arg);
      const int n = dequeues.fetch_add(1);
      b->index = 0;
      b->bytesused = kPaddedSize;
      b->flags =
          V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
      if (n == 1) b->flags |= V4L2_BUF_FLAG_ERROR;  // The second is errored.
      b->timestamp.tv_sec = static_cast<time_t>(kDriverNs / 1'000'000'000);
      b->timestamp.tv_usec =
          static_cast<suseconds_t>(kDriverNs % 1'000'000'000 / 1'000);
      return 0;
    }
    const int result = base_ioctl(fd, req, arg);
    if (req == VIDIOC_S_FMT) {
      auto* format = static_cast<v4l2_format*>(arg);
      format->fmt.pix.bytesperline = kStride;
      format->fmt.pix.sizeimage = kPaddedSize;
    } else if (req == VIDIOC_QUERYBUF) {
      static_cast<v4l2_buffer*>(arg)->length = kPaddedSize;
    }
    return result;
  };
  // Both clocks are read on the capture thread, after each DQBUF.
  std::atomic<int> clock_reads{0};
  std::atomic<int> node_reads{0};
  std::atomic<bool> other_clock_read{false};
  sys.clock_gettime_fn = [&](clockid_t clock, timespec* now) {
    if (clock != CLOCK_MONOTONIC) other_clock_read = true;
    const int64_t ns = kMonotonicNs[std::min(clock_reads.fetch_add(1), 2)];
    now->tv_sec = static_cast<time_t>(ns / 1'000'000'000);
    now->tv_nsec = static_cast<decltype(now->tv_nsec)>(ns % 1'000'000'000);
    return 0;
  };
  sys.node_now_ns_fn = [&] {
    return kNodeNs[std::min(node_reads.fetch_add(1), 2)];
  };
  sys.mmap_fn = [&](void*, size_t, int, int, int, off_t) -> void* {
    std::lock_guard lock(state.mu);
    ++state.active_mmaps;
    return padded.data();
  };
  struct Received {
    FrameMetadata metadata;
    std::vector<uint8_t> pixels;
  };
  std::mutex mu;
  std::condition_variable cv;
  std::vector<Received> received;
  auto source = CreateV4L2CameraSourceForTest(config, std::move(sys));
  source->SetFrameCallback([&](const Frame& frame) {
    Received r{frame.metadata(),
               std::vector<uint8_t>(frame.data(), frame.data() + frame.size())};
    {
      std::lock_guard lock(mu);
      received.push_back(std::move(r));
    }
    cv.notify_one();
  });
  ASSERT_TRUE(source->Start());
  {
    std::unique_lock lock(mu);
    ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                            [&] { return received.size() == 2; }));
  }
  source->Stop();

  EXPECT_EQ(source->dropped_frames(), 1u);
  EXPECT_EQ(clock_reads.load(), 3);
  EXPECT_EQ(node_reads.load(), 3);
  EXPECT_FALSE(other_clock_read.load());
  std::lock_guard lock(mu);
  ASSERT_EQ(received.size(), 2u);
  for (size_t i = 0; i < 2; ++i) {
    const Received& r = received[i];
    EXPECT_EQ(r.metadata.sequence_number, i);
    EXPECT_EQ(r.metadata.width, FakeV4L2State::kWidth);
    EXPECT_EQ(r.metadata.stride, kStride);
    EXPECT_EQ(r.pixels, padded);
    EXPECT_EQ(r.metadata.mapping_quality, TimestampMappingQuality::kEstimated);
  }
  // In the window: the driver's stamp, placed 30 ms and 123 ns before the
  // node clock's reading.
  EXPECT_EQ(received[0].metadata.raw_timestamp_ns, kDriverNs);
  EXPECT_EQ(received[0].metadata.capture_time.nanos(), kNodeNs[0] - 30'000'123);
  EXPECT_EQ(received[0].metadata.timestamp_kind,
            TimestampKind::kStartOfExposure);
  // 1 ns after the monotonic read: the two reads themselves.
  EXPECT_EQ(received[1].metadata.raw_timestamp_ns, kMonotonicNs[2]);
  EXPECT_EQ(received[1].metadata.capture_time.nanos(), kNodeNs[2]);
  EXPECT_EQ(received[1].metadata.timestamp_kind, TimestampKind::kDelivery);
}

// The source's dropped_frames() after it dequeues, in each stream (one
// Start() to Stop()), buffers carrying the given driver sequence numbers,
// every one delivered.
uint64_t DroppedOverSequences(
    const std::vector<std::vector<uint32_t>>& streams) {
  CameraSourceConfig config;
  config.device_path = "/dev/fakevideo0";
  config.width = FakeV4L2State::kWidth;
  config.height = FakeV4L2State::kHeight;
  config.fps = FakeV4L2State::kFps;
  config.format = PixelFormat::kGray8;
  FakeV4L2State state;
  std::vector<uint32_t> script;
  for (const auto& stream : streams) {
    script.insert(script.end(), stream.begin(), stream.end());
  }
  std::atomic<size_t> queued{0};
  std::atomic<size_t> dequeued{0};
  auto sys = state.Syscalls([&](pollfd* fds, nfds_t, int) {
    if (dequeued.load() < queued.load()) {
      fds[0].revents = POLLIN;
      return 1;
    }
    return 0;
  });
  auto base_ioctl = sys.ioctl_fn;
  // NOLINTNEXTLINE(google-runtime-int): glibc ioctl request type
  sys.ioctl_fn = [&, base_ioctl](int fd, unsigned long req, void* arg) {
    if (req == VIDIOC_DQBUF) {
      auto* b = static_cast<v4l2_buffer*>(arg);
      b->index = 0;
      b->bytesused = FakeV4L2State::kBufSize;
      b->flags = 0;
      b->sequence = script.at(dequeued.fetch_add(1));
      return 0;
    }
    return base_ioctl(fd, req, arg);
  };
  auto source = CreateV4L2CameraSourceForTest(config, std::move(sys));
  std::mutex mu;
  std::condition_variable cv;
  size_t received = 0;
  source->SetFrameCallback([&](const Frame&) {
    {
      std::lock_guard lock(mu);
      ++received;
    }
    cv.notify_one();
  });
  for (const auto& stream : streams) {
    queued.fetch_add(stream.size());
    EXPECT_TRUE(source->Start());
    {
      std::unique_lock lock(mu);
      EXPECT_TRUE(cv.wait_for(lock, std::chrono::seconds{10},
                              [&] { return received == queued.load(); }));
    }
    source->Stop();
  }
  return source->dropped_frames();
}

// VISION-7 (no REQ row covers capture drop counts; talOS/vision is robot
// library code, REQUIREMENTS.md "Package scope"): a frame the driver
// lost before the dequeue, a gap in v4l2_buffer.sequence, counts as dropped.
// Where no gap can be inferred nothing counts: the first buffer of a stream,
// a driver that numbers every buffer 0, the count wrapping at 2^32, and a
// count that restarts (in the stream, or with a new stream).
TEST(Capture, LinuxDriverSequenceGapsCountAsDropped) {
  EXPECT_EQ(DroppedOverSequences({{5, 6, 9}}), 2u);
  EXPECT_EQ(DroppedOverSequences({{1000}}), 0u);
  EXPECT_EQ(DroppedOverSequences({{0, 0, 0}}), 0u);
  EXPECT_EQ(DroppedOverSequences({{0xFFFFFFFE, 0xFFFFFFFF, 0}}), 0u);
  EXPECT_EQ(DroppedOverSequences({{0xFFFFFFFF, 2}}), 2u);
  EXPECT_EQ(DroppedOverSequences({{7, 8, 0, 1}}), 0u);
  EXPECT_EQ(DroppedOverSequences({{100, 101}, {500, 501}}), 0u);
}

// FIELD-4 (no REQ row covers live capture modes yet): a live camera opens
// only the configured size and rate. Scenario: an Arducam OV9281 (uvcvideo)
// offers YUYV 1280x800 at 20/15 fps and 640x480 at 30/20 fps; asked for
// 640x480 at 25 fps the source opened, reported 25 fps and delivered 30, and
// asked for 1280x800 at 120 fps it reported 120 and delivered nothing.
TEST(Capture, LinuxOpensOnlyAnOfferedSizeAndRate) {
  // As uvcvideo enumerates them: intervals in 100 ns units.
  const auto mode = [](uint32_t format, uint32_t w, uint32_t h,
                       uint32_t interval_100ns) {
    return V4L2Mode{format, w, h, interval_100ns, 10000000};
  };
  const V4L2Mode offered[] = {
      mode(V4L2_PIX_FMT_YUYV, 1280, 800, 500000),
      mode(V4L2_PIX_FMT_YUYV, 1280, 800, 666666),
      mode(V4L2_PIX_FMT_YUYV, 640, 480, 333333),
      mode(V4L2_PIX_FMT_YUYV, 640, 480, 500000),
      mode(V4L2_PIX_FMT_GREY, 640, 480, 500000),
  };
  const struct {
    uint32_t width, height;
    double fps;
    std::optional<V4L2Mode> expected;
  } cases[] = {
      {640, 480, 30, offered[2]},
      // GREY needs no conversion: preferred over YUYV at the same mode.
      {640, 480, 20, offered[4]},
      {1280, 800, 20, offered[0]},
      {1280, 800, 15, offered[1]},
      {640, 480, 25, std::nullopt},
      {1280, 800, 30, std::nullopt},
      {1280, 720, 20, std::nullopt},
      {640, 480, 30.01, std::nullopt},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(testing::Message()
                 << c.width << "x" << c.height << "@" << c.fps);
    EXPECT_EQ(SelectV4L2Mode(c.width, c.height, c.fps, offered), c.expected);
  }
  // What the driver grants after S_FMT/S_PARM must be what was selected.
  const V4L2Mode selected = offered[2];
  EXPECT_TRUE(V4L2Granted(selected, selected));
  EXPECT_TRUE(V4L2Granted(selected, {V4L2_PIX_FMT_YUYV, 640, 480, 1, 30}));
  EXPECT_FALSE(V4L2Granted(selected, offered[3]));
  EXPECT_FALSE(V4L2Granted(selected, {V4L2_PIX_FMT_GREY, 640, 480, 1, 30}));
  EXPECT_FALSE(V4L2Granted(selected, {V4L2_PIX_FMT_YUYV, 640, 400, 1, 30}));
}

// FIELD-4: an OV9281 offers 1280x800 above 20 fps only as MJPG, a colour
// (4:2:2 YCbCr) JPEG with zero padding after its end marker. A frame decodes
// to the mode's gray image; one cut short on the bus, or of another size, is
// refused rather than delivered as a partial or wrong image.
TEST(Capture, LinuxMjpegFramesDecodeToGrayOrAreRefused) {
  cv::Mat bgr(80, 128, CV_8UC3);
  for (int y = 0; y < bgr.rows; ++y) {
    for (int x = 0; x < bgr.cols; ++x) {
      const auto v = static_cast<uint8_t>(x + y);
      bgr.at<cv::Vec3b>(y, x) = {v, v, v};
    }
  }
  std::vector<uint8_t> jpeg;
  ASSERT_TRUE(cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 95}));
  cv::Mat expected;
  cv::cvtColor(bgr, expected, cv::COLOR_BGR2GRAY);
  std::vector<uint8_t> padded = jpeg;
  padded.resize(jpeg.size() + 64, 0);
  std::vector<uint8_t> gray(size_t{128} * 80, 0);
  ASSERT_TRUE(DecodeMjpegGray(padded.data(), padded.size(), 128, 80, gray));
  const cv::Mat decoded(80, 128, CV_8UC1, gray.data());
  EXPECT_LE(cv::norm(decoded, expected, cv::NORM_INF), 4.0);

  std::vector<uint8_t> truncated(jpeg.begin(), jpeg.end() - 200);
  EXPECT_FALSE(
      DecodeMjpegGray(truncated.data(), truncated.size(), 128, 80, gray));
  std::vector<uint8_t> other_size(size_t{64} * 80, 0);
  EXPECT_FALSE(DecodeMjpegGray(jpeg.data(), jpeg.size(), 64, 80, other_size));

  // Null input, zero dimensions, or dimensions exceeding INT_MAX must be
  // rejected before indexing `data` or constructing cv::Mat.
  EXPECT_FALSE(DecodeMjpegGray(nullptr, 16, 128, 80, gray));
  EXPECT_FALSE(DecodeMjpegGray(nullptr, 0, 128, 80, gray));
  std::vector<uint8_t> empty;
  EXPECT_FALSE(DecodeMjpegGray(jpeg.data(), jpeg.size(), 0, 80, empty));
  EXPECT_FALSE(DecodeMjpegGray(jpeg.data(), jpeg.size(), 128, 0, empty));
  constexpr uint32_t kOverIntMax =
      static_cast<uint32_t>(std::numeric_limits<int>::max()) + 1u;
  EXPECT_FALSE(
      DecodeMjpegGray(jpeg.data(), jpeg.size(), kOverIntMax, 1, empty));
  EXPECT_FALSE(
      DecodeMjpegGray(jpeg.data(), jpeg.size(), 1, kOverIntMax, empty));
}

// An Arducam OV9281's controls as uvcvideo reports them: auto_exposure menu
// {1 manual, 3 aperture priority}, exposure_time_absolute 1..5000 (100 us),
// exposure_dynamic_framerate, gain 0..100, no gain_automatic.
class FakeControls final : public V4L2ControlDevice {
 public:
  struct Control {
    Range range;
    std::vector<int32_t> menu;
    int32_t value{0};
    bool refuse{false};
    int32_t holds_instead{-1};  // A device that keeps another value.
  };
  std::map<uint32_t, Control> controls{
      {V4L2_CID_EXPOSURE_AUTO, {{0, 3}, {1, 3}, 3}},
      {V4L2_CID_EXPOSURE_ABSOLUTE, {{1, 5000}, {}, 157}},
      {V4L2_CID_EXPOSURE_AUTO_PRIORITY, {{0, 1}, {}, 1}},
      {V4L2_CID_GAIN, {{0, 100}, {}, 0}},
  };
  std::optional<Range> Query(uint32_t id) override {
    const auto it = controls.find(id);
    if (it == controls.end()) return std::nullopt;
    return it->second.range;
  }
  bool MenuHas(uint32_t id, int32_t value) override {
    const auto& menu = controls.at(id).menu;
    return std::find(menu.begin(), menu.end(), value) != menu.end();
  }
  bool Set(uint32_t id, int32_t value) override {
    auto& control = controls.at(id);
    if (control.refuse) return false;
    control.value = control.holds_instead >= 0 ? control.holds_instead : value;
    return true;
  }
  std::optional<int32_t> Get(uint32_t id) override {
    return controls.at(id).value;
  }
};

// FIELD-4 / PLATFORM-1: the configured exposure and gain reach the device in
// its units and are read back, or the open fails naming the control.
// Scenario: on an OV9281 the old writer requested auto exposure as mode 0
// (the camera offers only 1 and 3) and auto gain through a control it does
// not have, and a camera holding another value than the one set went
// unnoticed; capture continued with controls_applied false.
TEST(Capture, LinuxControlsReachTheDeviceOrNameTheOneRefused) {
  {
    FakeControls device;
    CameraControls manual{.exposure_ms = 4.5, .gain = 12};
    EXPECT_EQ(ApplyV4L2Controls(manual, device), "");
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_AUTO].value,
              V4L2_EXPOSURE_MANUAL);
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_ABSOLUTE].value, 45);
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_AUTO_PRIORITY].value, 0);
    EXPECT_EQ(device.controls[V4L2_CID_GAIN].value, 12);
  }
  {
    FakeControls device;
    CameraControls automatic{.exposure_ms = 4.5, .auto_exposure = true};
    EXPECT_EQ(ApplyV4L2Controls(automatic, device), "");
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_AUTO].value,
              V4L2_EXPOSURE_APERTURE_PRIORITY);
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_ABSOLUTE].value, 157);
    EXPECT_EQ(device.controls[V4L2_CID_EXPOSURE_AUTO_PRIORITY].value, 0);
  }
  const struct {
    const char* name;
    CameraControls controls;
    void (*setup)(FakeControls&);
    const char* control;
  } failures[] = {
      {"auto gain without gain_automatic",
       {.exposure_ms = 4.5, .gain = 0, .auto_gain = true},
       [](FakeControls&) {},
       "gain_automatic"},
      {"exposure beyond the range",
       {.exposure_ms = 600, .gain = 0},
       [](FakeControls&) {},
       "exposure_time_absolute"},
      {"gain beyond the range",
       {.exposure_ms = 4.5, .gain = 150},
       [](FakeControls&) {},
       "gain"},
      {"mode refused",
       {.exposure_ms = 4.5, .gain = 0},
       [](FakeControls& d) {
         d.controls[V4L2_CID_EXPOSURE_AUTO].refuse = true;
       },
       "auto_exposure"},
      {"exposure held at another value",
       {.exposure_ms = 4.5, .gain = 0},
       [](FakeControls& d) {
         d.controls[V4L2_CID_EXPOSURE_ABSOLUTE].holds_instead = 50;
       },
       "exposure_time_absolute"},
      {"no automatic exposure mode",
       {.exposure_ms = 0, .gain = 0, .auto_exposure = true},
       [](FakeControls& d) {
         d.controls[V4L2_CID_EXPOSURE_AUTO].menu = {V4L2_EXPOSURE_MANUAL};
       },
       "auto_exposure"},
  };
  for (const auto& failure : failures) {
    SCOPED_TRACE(failure.name);
    FakeControls device;
    failure.setup(device);
    const auto error = ApplyV4L2Controls(failure.controls, device);
    EXPECT_EQ(error.rfind(failure.control, 0), 0u) << error;
  }
}

TEST(Capture, LinuxControlsRejectNonFiniteAndHugeFiniteValues) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const struct {
    const char* name;
    CameraControls controls;
    const char* control;
  } cases[] = {
      {"NaN exposure_ms",
       {.exposure_ms = nan, .gain = 0},
       "exposure_time_absolute"},
      {"-inf exposure_ms",
       {.exposure_ms = -inf, .gain = 0},
       "exposure_time_absolute"},
      {"+inf exposure_ms",
       {.exposure_ms = inf, .gain = 0},
       "exposure_time_absolute"},
      {"huge finite exposure_ms",
       {.exposure_ms = 1e30, .gain = 0},
       "exposure_time_absolute"},
      {"NaN gain", {.exposure_ms = 0, .gain = nan}, "gain"},
      {"-inf gain", {.exposure_ms = 0, .gain = -inf}, "gain"},
      {"+inf gain", {.exposure_ms = 0, .gain = inf}, "gain"},
      {"huge finite gain", {.exposure_ms = 0, .gain = 1e30}, "gain"},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    FakeControls device;
    std::feclearexcept(FE_ALL_EXCEPT);
    const auto error = ApplyV4L2Controls(c.controls, device);
    EXPECT_EQ(std::fetestexcept(FE_INVALID), 0);
    EXPECT_EQ(error.rfind(c.control, 0), 0u) << error;
  }
}

// The nice value this test process started at, read before any test runs.
// Started at kBackgroundNice or above (`nice -n 10`), every thread is
// background from its creation, so a thread lowering itself is not seen.
const int kStartNice = []() noexcept {
  errno = 0;
  const int nice = ::getpriority(PRIO_PROCESS, 0);
  return errno == 0 ? nice : 0;
}();

// REQ-RT-10: the capture thread runs below every loop thread. Start() may be
// called from a node's SCHED_FIFO loop thread, whose policy a new thread
// inherits, so the thread lowers itself before it touches the device: its
// first poll, before any dequeue, and the frame callback, both run on it,
// already see background priority.
TEST(Capture, LinuxCaptureThreadRunsAtBackgroundPriority) {
  // A fresh thread is not background, so the checks below can fail.
  bool plain_thread_background = true;
  std::thread baseline{
      [&] { plain_thread_background = talos::process::ThreadIsBackground(); }};
  baseline.join();
  if (plain_thread_background &&
      kStartNice >= talos::process::kBackgroundNice) {
    GTEST_SKIP() << "the process started at nice " << kStartNice
                 << ", already background: the capture thread lowering "
                    "itself cannot be seen";
  }
  ASSERT_FALSE(plain_thread_background)
      << "fresh std::thread already runs at background priority";

  CameraSourceConfig config;
  config.device_path = "/dev/fakevideo0";
  config.width = FakeV4L2State::kWidth;
  config.height = FakeV4L2State::kHeight;
  config.fps = FakeV4L2State::kFps;
  config.format = PixelFormat::kGray8;
  FakeV4L2State state;
  std::atomic<int> polls{0};
  std::atomic<bool> first_poll_background{false};
  std::thread::id polling_thread;
  // One frame is ready at the first poll; later polls time out.
  auto sys = state.Syscalls([&](pollfd* fds, nfds_t, int) {
    if (polls.fetch_add(1) == 0) {
      polling_thread = std::this_thread::get_id();
      first_poll_background = talos::process::ThreadIsBackground();
      fds[0].revents = POLLIN;
      return 1;
    }
    return 0;
  });
  auto base_ioctl = sys.ioctl_fn;
  // NOLINTNEXTLINE(google-runtime-int): glibc ioctl request type
  sys.ioctl_fn = [base_ioctl](int fd, unsigned long req, void* arg) {
    if (req == VIDIOC_DQBUF) {
      auto* b = static_cast<v4l2_buffer*>(arg);
      b->index = 0;
      b->bytesused = FakeV4L2State::kBufSize;
      return 0;
    }
    return base_ioctl(fd, req, arg);
  };
  std::mutex mu;
  std::condition_variable cv;
  bool delivered = false;
  bool frame_background = false;
  std::thread::id delivering_thread;
  auto source = CreateV4L2CameraSourceForTest(config, std::move(sys));
  source->SetFrameCallback([&](const Frame&) {
    const bool background = talos::process::ThreadIsBackground();
    {
      std::lock_guard lock(mu);
      if (delivered) return;
      frame_background = background;
      delivering_thread = std::this_thread::get_id();
      delivered = true;
    }
    cv.notify_one();
  });
  ASSERT_TRUE(source->Start());
  {
    std::unique_lock lock(mu);
    ASSERT_TRUE(
        cv.wait_for(lock, std::chrono::seconds{10}, [&] { return delivered; }));
  }
  source->Stop();

  std::lock_guard lock(mu);
  EXPECT_NE(delivering_thread, std::this_thread::get_id());
  EXPECT_EQ(polling_thread, delivering_thread);
  EXPECT_TRUE(first_poll_background.load())
      << "the capture thread polled the device before lowering itself";
  EXPECT_TRUE(frame_background);
}
#endif
// AVFoundation's PTS age, in double seconds, is accepted in [0 s, 5 s) and
// mapped back from the node clock read after the host clock; anything else
// falls back to the node clock read when the frame was built. Every age here
// is exactly representable (0, 2^-30, 1/4, 5 - 2^-50, 5, the smallest
// subnormal), so each expected nanosecond is exact.
TEST(Capture, AVFoundationPresentationAgeWindowHoldsAtBothEnds) {
  constexpr int64_t kNodeNowNs = 10'000'000'000;
  constexpr int64_t kNodeDeliveryNs = 9'990'000'000;
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const struct {
    const char* what;
    bool host_mapped;
    double age_s;
    std::optional<int64_t> capture_time_ns;  // nullopt: falls back.
  } cases[] = {
      {"same instant", true, 0.0, kNodeNowNs},
      // 2^-30 s is 0.93 ns: the product truncates, it does not round.
      {"under 1 ns", true, 0x1p-30, kNodeNowNs},
      {"quarter second", true, 0.25, kNodeNowNs - 250'000'000},
      // (5 - 2^-50) * 1e9 rounds to 5e9 - 2^-20, which truncates.
      {"just under 5 s", true, std::nextafter(5.0, 0.0),
       kNodeNowNs - 4'999'999'999},
      {"5 s", true, kMaxAVFoundationPresentationAgeS, std::nullopt},
      {"PTS one step ahead", true, -std::numeric_limits<double>::denorm_min(),
       std::nullopt},
      {"NaN", true, kNan, std::nullopt},
      {"+inf", true, kInf, std::nullopt},
      {"-inf", true, -kInf, std::nullopt},
      {"no host mapping", false, 0.25, std::nullopt},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.what);
    const auto r = ResolveAVFoundationTimestamp(c.host_mapped, c.age_s,
                                                kNodeNowNs, kNodeDeliveryNs);
    if (c.capture_time_ns) {
      EXPECT_EQ(r, (AVFoundationResolvedTimestamp{
                       *c.capture_time_ns, TimestampKind::kPresentation,
                       TimestampMappingQuality::kInterpolated}));
    } else {
      EXPECT_EQ(r, (AVFoundationResolvedTimestamp{
                       kNodeDeliveryNs, TimestampKind::kDelivery,
                       TimestampMappingQuality::kEstimated}));
    }
  }
}
// The node clock is read apart from the host clock and may read less than
// the PTS's age (a node clock near its zero: in a test, or just after boot,
// since macOS's mach_continuous_time-based reading is otherwise large). The
// mapped time is then never negative: down to an age equal to the node
// reading the PTS maps, to 0 at that edge; 1 ns more falls back to the
// delivery reading, as the V4L2 path does.
TEST(Capture, AVFoundationStampNeverMapsBeforeTheNodeClocksZero) {
  constexpr double kAgeS = 0.25;
  constexpr int64_t kAgeNs = 250'000'000;
  constexpr int64_t kNodeDeliveryNs = 200'000'000;
  EXPECT_EQ(
      ResolveAVFoundationTimestamp(true, kAgeS, kAgeNs, kNodeDeliveryNs),
      (AVFoundationResolvedTimestamp{0, TimestampKind::kPresentation,
                                     TimestampMappingQuality::kInterpolated}));
  EXPECT_EQ(
      ResolveAVFoundationTimestamp(true, kAgeS, kAgeNs - 1, kNodeDeliveryNs),
      (AVFoundationResolvedTimestamp{kNodeDeliveryNs, TimestampKind::kDelivery,
                                     TimestampMappingQuality::kEstimated}));
}
TEST(Capture, FrameDurationIsOneTheRangeAccepts) {
  // An Arducam OV9281 (UVC) reports single-rate ranges through AVFoundation,
  // measured: 1 / fps itself (1000 / 60000) is refused with an exception.
  struct Range {
    double min_fps, max_fps;
    FrameDuration shortest, longest;
  };
  constexpr FrameDuration k30{1000000, 30000030}, k60{1000000, 60000240},
      k120{1000000, 120000480}, k100{1000000, 100000000};
  const Range uvc30{30.000030000030002, 30.000030000030002, k30, k30};
  const Range uvc60{60.000240000960005, 60.000240000960005, k60, k60};
  const Range uvc120{120.00048000192001, 120.00048000192001, k120, k120};
  const Range uvc100{100, 100, k100, k100};
  // A continuous range; its slow end is 3.75 fps as a UVC interval.
  const Range wide{3.7500009375002343, 30, {1, 30}, {2666666, 10000000}};
  const struct {
    double fps;
    Range range;
    std::optional<FrameDuration> expected;
  } cases[] = {
      {30, uvc30, k30},
      {60, uvc60, k60},
      {120, uvc120, k120},
      {100, uvc100, k100},
      {60, uvc30, std::nullopt},
      {59.9, uvc60, std::nullopt},
      {120.1, uvc120, std::nullopt},
      {15, wide, FrameDuration{1000, 15000}},
      {30, wide, FrameDuration{1, 30}},
      {3.75, wide, FrameDuration{2666666, 10000000}},
      // 1 / fps would be 1000 / 3750, longer than the range allows.
      {3.7504, wide, FrameDuration{2666666, 10000000}},
      {3.7, wide, std::nullopt},
      {31, wide, std::nullopt},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(testing::Message() << c.fps << " fps in [" << c.range.min_fps
                                    << ", " << c.range.max_fps << "]");
    EXPECT_EQ(FrameDurationFor(c.fps, c.range.min_fps, c.range.max_fps,
                               c.range.shortest, c.range.longest),
              c.expected);
  }

  // Non-positive or non-finite rates and non-positive timescales are rejected,
  // and tiny positive interior rates never yield timescale == 0.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(FrameDurationFor(1e-5, 0.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(0.0, 0.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(-1.0, 1.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(15.0, -1.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(15.0, 1.0, 0.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(nan, 1.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(inf, 1.0, 30.0, {1, 30}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(30.0, 1.0, 30.0, {1, 0}, {1, 1}), std::nullopt);
  EXPECT_EQ(FrameDurationFor(1.0, 1.0, 30.0, {1, 30}, {1, 0}), std::nullopt);

  const auto slow = FrameDurationFor(1e-4, 1e-5, 30.0, {1, 30}, {100000, 1});
  ASSERT_TRUE(slow.has_value());
  EXPECT_GE(slow->timescale, 1);
  EXPECT_GT(slow->value, 0);
  EXPECT_GE(slow->seconds(), (FrameDuration{1, 30}.seconds()));
  EXPECT_LE(slow->seconds(), (FrameDuration{100000, 1}.seconds()));
}
TEST(Capture, MissingDeviceFailsAndStopIsIdempotent) {
  CameraSourceConfig config;
  config.device_path = "/talos-nonexistent-camera-device";
  auto source = CreatePlatformCameraSource(config);
  if (!source) return;  // Unsupported platforms have no capture implementation.
  EXPECT_FALSE(source->IsRunning());
  source->Stop();
  EXPECT_FALSE(source->Start());
  EXPECT_FALSE(source->IsRunning());
  source->Stop();
  source->Stop();
  EXPECT_FALSE(source->Start());
  source->Stop();
}

TEST(Capture, ConnectionCallbackCanReplaceItselfWhileInvoked) {
  CameraSourceConfig config;
  config.device_path = "/talos-nonexistent-camera-device";
  auto source = CreatePlatformCameraSource(config);
  if (!source) return;  // Unsupported platforms have no capture implementation.
  auto token = std::make_shared<int>(42);
  std::weak_ptr<int> weak = token;
  bool invoked = false;
  bool expired_during_callback = true;
  source->SetConnectionCallback(
      [&source, &invoked, &expired_during_callback, weak,
       owned = std::move(token)](ConnectionState, std::string_view) {
        (void)owned;
        invoked = true;
        source->SetConnectionCallback({});
        expired_during_callback = weak.expired();
      });
  EXPECT_FALSE(source->Start());
  EXPECT_TRUE(invoked);
  EXPECT_FALSE(expired_during_callback);
}

#if defined(__APPLE__)
// VISION-7 (no REQ row covers capture drop counts; talOS/vision is robot
// library code, REQUIREMENTS.md "Package scope"): a frame AVFoundation
// discards before delivering it (late, with alwaysDiscardsLateVideoFrames
// set; out of buffers; a discontinuity) counts as dropped whatever reason it
// carries, as a buffer the source cannot read does, and a delivered frame
// does not. The source's own capture delegate is called as AVFoundation
// calls it, with made sample buffers and no camera.
TEST(Capture, MacFramesAVFoundationDiscardsCountAsDropped) {
  using Event = AVFoundationDelegateEvent;
  using Tally = AVFoundationDelegateTally;
  EXPECT_EQ(AVFoundationDelegateTallyForTesting({Event::kDelivered}),
            (Tally{.delivered = 1, .dropped = 0}));
  EXPECT_EQ(AVFoundationDelegateTallyForTesting({Event::kUnreadable}),
            (Tally{.delivered = 0, .dropped = 1}));
  EXPECT_EQ(AVFoundationDelegateTallyForTesting({Event::kDiscarded}),
            (Tally{.delivered = 0, .dropped = 1}));
  EXPECT_EQ(AVFoundationDelegateTallyForTesting({Event::kDiscardedLate}),
            (Tally{.delivered = 0, .dropped = 1}));
  EXPECT_EQ(AVFoundationDelegateTallyForTesting(
                {Event::kDelivered, Event::kDiscardedLate, Event::kDelivered,
                 Event::kDiscarded, Event::kUnreadable, Event::kDelivered}),
            (Tally{.delivered = 3, .dropped = 3}));
}
#endif
}  // namespace
}  // namespace talos::vision
