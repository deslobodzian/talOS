#include "talOS/simulation/gamepad.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

#ifdef __linux__
#include <fcntl.h>
#include <linux/joystick.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace talos::simulation {
namespace {

namespace ds = talos::driver_station;

// REQ-DEV-05: ParseGamepadSpec accepts none, auto, and explicit paths while
// refusing empty, NUL-containing, or non-path tokens naming --gamepad.
TEST(GamepadTest, ParseGamepadSpecValidatesInputs) {
  EXPECT_EQ(ParseGamepadSpec("none"), (GamepadConfig{GamepadMode::kNone, ""}));
  EXPECT_EQ(ParseGamepadSpec("auto"), (GamepadConfig{GamepadMode::kAuto, ""}));
  EXPECT_EQ(ParseGamepadSpec("/dev/input/js0"),
            (GamepadConfig{GamepadMode::kDevicePath, "/dev/input/js0"}));
  EXPECT_EQ(ParseGamepadSpec("./fake_js0"),
            (GamepadConfig{GamepadMode::kDevicePath, "./fake_js0"}));

  EXPECT_THROW(ParseGamepadSpec(""), std::invalid_argument);
  EXPECT_THROW(ParseGamepadSpec("bogus"), std::invalid_argument);
  EXPECT_THROW(ParseGamepadSpec(std::string_view{"/dev/input/js0\0bad", 18}),
               std::invalid_argument);
}

// REQ-DEV-05: ApplyLinuxJsEvent normalizes int16_t axes to finite [-1, 1],
// tracks axis_count/button_count, maps buttons 0..31, and strips JS_EVENT_INIT.
TEST(GamepadTest, ApplyLinuxJsEventNormalizesAxesAndButtons) {
  ds::JoystickData state{};
  EXPECT_FALSE(state.connected);

  // Full negative int16_t (-32768) clamps to -1.0f cleanly.
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventAxis | kJsEventInit, 0,
                                std::numeric_limits<int16_t>::min(), state));
  EXPECT_TRUE(state.connected);
  EXPECT_EQ(state.axis_count, 1U);
  EXPECT_TRUE(std::isfinite(state.axes[0]));
  EXPECT_FLOAT_EQ(state.axes[0], -1.0F);

  // Full positive int16_t (32767) maps to +1.0f; zero maps to 0.0f.
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventAxis, 2,
                                std::numeric_limits<int16_t>::max(), state));
  EXPECT_EQ(state.axis_count, 3U);
  EXPECT_FLOAT_EQ(state.axes[2], 1.0F);

  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventAxis, 2, 0, state));
  EXPECT_FLOAT_EQ(state.axes[2], 0.0F);

  // Mid-scale value normalizes accurately.
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventAxis, 1, -16384, state));
  EXPECT_NEAR(state.axes[1], -16384.0F / kJsAxisMaxCount, 1e-6F);

  // Buttons 0, 5, and 31 set and clear bits cleanly without disturbing others.
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventButton | kJsEventInit, 0, 1, state));
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventButton, 5, 1, state));
  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventButton, 31, 1, state));
  EXPECT_EQ(state.button_count, 32U);
  EXPECT_EQ(state.buttons,
            (uint32_t{1} << 0) | (uint32_t{1} << 5) | (uint32_t{1} << 31));

  EXPECT_TRUE(ApplyLinuxJsEvent(kJsEventButton, 5, 0, state));
  EXPECT_EQ(state.buttons, (uint32_t{1} << 0) | (uint32_t{1} << 31));
}

// REQ-DEV-05: ApplyLinuxJsEvent ignores unknown event types and out-of-range
// axis/button indices without mutating state.
TEST(GamepadTest, ApplyLinuxJsEventIgnoresInvalidEvents) {
  ds::JoystickData state{};
  EXPECT_FALSE(ApplyLinuxJsEvent(kJsEventAxis, ds::kMaxAxes, 1000, state));
  EXPECT_FALSE(ApplyLinuxJsEvent(kJsEventButton, ds::kMaxButtons, 1, state));
  EXPECT_FALSE(ApplyLinuxJsEvent(0x00, 0, 1, state));
  EXPECT_FALSE(ApplyLinuxJsEvent(kJsEventInit, 0, 1, state));
  EXPECT_FALSE(ApplyLinuxJsEvent(0x03, 0, 1, state));
  EXPECT_FALSE(state.connected);
  EXPECT_EQ(state.axis_count, 0U);
  EXPECT_EQ(state.button_count, 0U);
  EXPECT_EQ(state.buttons, 0U);
}

// REQ-DEV-05: GamepadMode::kNone stays disconnected and leaves existing
// joystick data untouched.
TEST(GamepadTest, NoneModeLeavesJoysticksUntouched) {
  GamepadReader reader{GamepadConfig{.mode = GamepadMode::kNone}};
  reader.Poll(0);
  reader.Poll(kGamepadProbePeriodUs);
  EXPECT_EQ(reader.connected_mask(), 0U);

  std::array<ds::JoystickData, ds::kMaxJoysticks> sticks{};
  sticks[0].connected = true;
  sticks[0].axis_count = 1;
  sticks[0].axes[0] = 0.5F;
  EXPECT_EQ(reader.ApplyTo(sticks), 0U);
  EXPECT_TRUE(sticks[0].connected);
  EXPECT_FLOAT_EQ(sticks[0].axes[0], 0.5F);
}

#ifdef __linux__
// REQ-DEV-05: On Linux, GamepadReader opens an explicit path non-blocking,
// decodes full and partial js_event writes, handles EAGAIN cleanly, disconnects
// on EOF, and honors kGamepadProbePeriodUs before reprobing.
TEST(GamepadTest, LinuxFifoReadsEventsDisconnectsOnEofAndReprobes) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} / "gamepad_fifo_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const std::string fifo_path = (dir / "fake_js0").string();
  ASSERT_EQ(::mkfifo(fifo_path.c_str(), 0600), 0);

  // Open write end first (RDWR|NONBLOCK) so the reader never sees immediate EOF
  // before the first write.
  int write_fd = ::open(fifo_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  ASSERT_GE(write_fd, 0);

  GamepadReader reader{GamepadConfig{.mode = GamepadMode::kDevicePath,
                                     .device_path = fifo_path}};

  // Initial poll connects immediately and tolerates EAGAIN with zero events.
  reader.Poll(10'000);
  EXPECT_EQ(reader.connected_mask(), 0x01U);

  // Write one axis event and one button event.
  const auto write_event = [](int fd, uint8_t type, uint8_t number,
                              int16_t value) {
    js_event ev{};
    ev.time = 1;
    ev.value = value;
    ev.type = type;
    ev.number = number;
    ASSERT_EQ(::write(fd, &ev, sizeof(ev)), static_cast<ssize_t>(sizeof(ev)));
  };
  write_event(write_fd, JS_EVENT_AXIS, 1, -16384);
  write_event(write_fd, JS_EVENT_BUTTON, 3, 1);

  // Also test partial byte reassembly (3 bytes, poll, remaining 5 bytes).
  js_event split_ev{};
  split_ev.time = 2;
  split_ev.value = 32767;
  split_ev.type = JS_EVENT_AXIS;
  split_ev.number = 0;
  std::array<uint8_t, sizeof(js_event)> raw{};
  std::memcpy(raw.data(), &split_ev, sizeof(split_ev));
  ASSERT_EQ(::write(write_fd, raw.data(), 3), 3);

  reader.Poll(15'000);
  EXPECT_EQ(reader.connected_mask(), 0x01U);
  EXPECT_NEAR(reader.slot(0).axes[1], -16384.0F / kJsAxisMaxCount, 1e-6F);
  EXPECT_EQ(reader.slot(0).buttons, uint32_t{1} << 3);
  EXPECT_FLOAT_EQ(reader.slot(0).axes[0], 0.0F);

  ASSERT_EQ(::write(write_fd, raw.data() + 3, raw.size() - 3),
            static_cast<ssize_t>(raw.size() - 3));
  reader.Poll(20'000);

  std::array<ds::JoystickData, ds::kMaxJoysticks> sticks{};
  EXPECT_EQ(reader.ApplyTo(sticks), 0x01U);
  EXPECT_TRUE(sticks[0].connected);
  EXPECT_FLOAT_EQ(sticks[0].axes[0], 1.0F);
  EXPECT_NEAR(sticks[0].axes[1], -16384.0F / kJsAxisMaxCount, 1e-6F);
  EXPECT_EQ(sticks[0].buttons, uint32_t{1} << 3);

  // Close writer -> EOF disconnects cleanly and clears slot state.
  ::close(write_fd);
  reader.Poll(25'000);
  EXPECT_EQ(reader.connected_mask(), 0U);
  EXPECT_FALSE(reader.slot(0).connected);
  EXPECT_EQ(reader.slot(0).buttons, 0U);

  // Reopen writer: before kGamepadProbePeriodUs elapses since last probe
  // (10'000), Poll does not reprobe yet; once elapsed, it reconnects.
  write_fd = ::open(fifo_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  ASSERT_GE(write_fd, 0);
  reader.Poll(10'000 + kGamepadProbePeriodUs - 1);
  EXPECT_EQ(reader.connected_mask(), 0U);

  reader.Poll(10'000 + kGamepadProbePeriodUs);
  EXPECT_EQ(reader.connected_mask(), 0x01U);

  ::close(write_fd);
  std::filesystem::remove_all(dir);
}
#endif

}  // namespace
}  // namespace talos::simulation
