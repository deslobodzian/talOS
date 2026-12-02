#include "talOS/vision/frame_mailbox.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include "talOS/vision/frame.h"

namespace talos::vision {
namespace {

constexpr uint32_t kWidth = 64;
constexpr uint32_t kHeight = 8;

// A borrowed frame whose every byte is the low byte of its sequence number.
Frame Borrowed(std::vector<uint8_t>& bytes, uint64_t sequence) {
  std::fill(bytes.begin(), bytes.end(), static_cast<uint8_t>(sequence));
  return Frame(
      0, 1, sequence,
      talos::event::MonotonicTime::from_nanos(static_cast<int64_t>(sequence)),
      kWidth, kHeight, kWidth, PixelFormat::kGray8, bytes.data(), bytes.size());
}

bool Uniform(const Frame& frame, uint8_t value) {
  const uint8_t* data = frame.data();
  return frame.holds_image() &&
         std::all_of(data, data + frame.size(),
                     [value](uint8_t byte) { return byte == value; });
}

// The consumer gets the producer's frame whole: every metadata field (the
// timestamp's kind, clock and mapping quality decide its capture midpoint)
// and every row of a padded image. Each field is set through the structured
// binding, so a field added to FrameMetadata fails to compile here until it is
// given a value of its own.
TEST(FrameMailboxTest, TakenFrameCarriesEveryMetadataFieldAndPaddedRows) {
  FrameMetadata published;
  auto& [camera_id, session_id, sequence_number, capture_time, raw_timestamp_ns,
         clock_domain, timestamp_kind, mapping_quality, width, height, stride,
         format] = published;
  camera_id = 3;
  session_id = 41;
  sequence_number = 59;
  capture_time = talos::event::MonotonicTime::from_nanos(2'653'589'793);
  raw_timestamp_ns = -238'462'643;
  clock_domain = ClockDomain::kSystemRealtime;
  timestamp_kind = TimestampKind::kEndOfFrame;
  mapping_quality = TimestampMappingQuality::kUnsynchronized;
  width = 5;
  height = 3;
  stride = 16;  // Row padding past width * 2 bytes of YUYV.
  format = PixelFormat::kYuyv;
  ASSERT_NE(published, FrameMetadata{});

  std::vector<uint8_t> driver(std::size_t{16} * 3);
  for (std::size_t i = 0; i < driver.size(); ++i) {
    driver[i] = static_cast<uint8_t>(7 * i + 1);
  }
  Frame frame(0, 0, 0, talos::event::MonotonicTime::from_nanos(0), 0, 0, 0,
              PixelFormat::kGray8, driver.data(), driver.size());
  frame.set_metadata(published);

  FrameMailbox mailbox;
  ASSERT_TRUE(mailbox.Publish(frame));
  const Frame* taken = mailbox.TakeNewest();
  ASSERT_NE(taken, nullptr);
  EXPECT_EQ(taken->metadata(), published);
  EXPECT_EQ(taken->timestamp_kind(), TimestampKind::kEndOfFrame);
  EXPECT_EQ(taken->stride(), 16u);
  ASSERT_TRUE(taken->holds_image());
  EXPECT_TRUE(std::equal(driver.begin(), driver.end(), taken->data()));
}

// A producer faster than a consumer that is still processing: the processed
// frame is never overwritten, the next take is the newest frame, and each
// replaced frame is counted.
TEST(FrameMailboxTest, SlowConsumerGetsNewestFrameAndDropsAreCounted) {
  FrameMailbox mailbox;
  mailbox.Reserve(std::size_t{kWidth} * kHeight);
  std::vector<uint8_t> driver(std::size_t{kWidth} * kHeight);
  EXPECT_EQ(mailbox.TakeNewest(), nullptr);

  ASSERT_TRUE(mailbox.Publish(Borrowed(driver, 1)));
  const Frame* processing = mailbox.TakeNewest();
  ASSERT_NE(processing, nullptr);
  for (uint64_t sequence = 2; sequence <= 6; ++sequence) {
    ASSERT_TRUE(mailbox.Publish(Borrowed(driver, sequence)));
  }
  // The driver buffer was reused five times; the frame being processed holds
  // its own copy, untouched by the later publications.
  EXPECT_EQ(processing->sequence_number(), 1u);
  EXPECT_TRUE(Uniform(*processing, 1));

  const Frame* newest = mailbox.TakeNewest();
  ASSERT_NE(newest, nullptr);
  EXPECT_EQ(newest->sequence_number(), 6u);
  EXPECT_EQ(newest->capture_time().nanos(), 6);
  EXPECT_TRUE(Uniform(*newest, 6));
  EXPECT_EQ(mailbox.dropped(), 4u);  // Frames 2 to 5 were never taken.
  EXPECT_EQ(mailbox.TakeNewest(), nullptr);

  // A frame without an image, and a ready frame discarded with its capture
  // session, are drops too.
  EXPECT_FALSE(mailbox.Publish(Frame()));
  ASSERT_TRUE(mailbox.Publish(Borrowed(driver, 7)));
  mailbox.DiscardReady();
  EXPECT_EQ(mailbox.TakeNewest(), nullptr);
  EXPECT_EQ(mailbox.dropped(), 6u);
}

// Concurrent producer and consumer: no frame is torn, frames arrive in order,
// and every published frame is either taken or counted as dropped.
TEST(FrameMailboxTest, ConcurrentHandoffNeverTearsOrLosesCount) {
  constexpr uint64_t kFrames = 5000;
  FrameMailbox mailbox;
  mailbox.Reserve(std::size_t{kWidth} * kHeight);
  std::atomic<bool> done{false};
  std::thread producer([&] {
    std::vector<uint8_t> driver(std::size_t{kWidth} * kHeight);
    for (uint64_t sequence = 1; sequence <= kFrames; ++sequence) {
      mailbox.Publish(Borrowed(driver, sequence));
    }
    done.store(true, std::memory_order_release);
  });
  uint64_t taken = 0;
  uint64_t last = 0;
  bool torn = false;
  bool reordered = false;
  for (;;) {
    const bool finished = done.load(std::memory_order_acquire);
    while (const Frame* frame = mailbox.TakeNewest()) {
      ++taken;
      reordered |= frame->sequence_number() <= last;
      last = frame->sequence_number();
      torn |= !Uniform(*frame, static_cast<uint8_t>(last));
    }
    if (finished) break;
  }
  producer.join();
  EXPECT_FALSE(torn);
  EXPECT_FALSE(reordered);
  EXPECT_EQ(last, kFrames);
  EXPECT_EQ(taken + mailbox.dropped(), kFrames);
}

TEST(FrameMailboxTest,
     RetainedShallowCopySurvivesSubsequentPublishesAndDestruction) {
  Frame kept;
  {
    FrameMailbox mailbox;
    mailbox.Reserve(std::size_t{kWidth} * kHeight);
    std::vector<uint8_t> driver(std::size_t{kWidth} * kHeight);

    ASSERT_TRUE(mailbox.Publish(Borrowed(driver, 1)));
    const Frame* first = mailbox.TakeNewest();
    ASSERT_NE(first, nullptr);
    kept = *first;  // Shallow copy sharing slot storage.
    ASSERT_TRUE(kept.is_shared());
    ASSERT_TRUE(Uniform(kept, 1));

    // Rotate through all three slots, including a larger frame that would
    // reallocate the underlying vector if the slot were not detached.
    std::vector<uint8_t> bigger(std::size_t{kWidth} * kHeight * 4, 0xAB);
    const Frame big_frame(0, 1, 99, talos::event::MonotonicTime::from_nanos(99),
                          kWidth, kHeight * 4, kWidth, PixelFormat::kGray8,
                          bigger.data(), bigger.size());
    for (uint64_t seq = 2; seq <= 8; ++seq) {
      ASSERT_TRUE(
          mailbox.Publish(seq == 5 ? big_frame : Borrowed(driver, seq)));
      const Frame* taken = mailbox.TakeNewest();
      ASSERT_NE(taken, nullptr);
    }

    EXPECT_EQ(kept.sequence_number(), 1u);
    EXPECT_EQ(kept.width(), kWidth);
    EXPECT_EQ(kept.height(), kHeight);
    EXPECT_TRUE(Uniform(kept, 1));
  }
  // Retained copy still owns its shared_ptr after mailbox destruction.
  EXPECT_TRUE(Uniform(kept, 1));
}

}  // namespace
}  // namespace talos::vision
