#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctre/phoenix6/controls/ColorFlowAnimation.hpp>
#include <ctre/phoenix6/controls/EmptyAnimation.hpp>
#include <ctre/phoenix6/controls/LarsonAnimation.hpp>
#include <ctre/phoenix6/controls/RainbowAnimation.hpp>
#include <ctre/phoenix6/controls/SingleFadeAnimation.hpp>
#include <ctre/phoenix6/controls/SolidColor.hpp>
#include <ctre/phoenix6/controls/StrobeAnimation.hpp>
#include <ctre/phoenix6/signals/RGBWColor.hpp>

#include "PhoenixBackend.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr int kCandleOnboardLedCount = 8;
constexpr int kCandleAnimationSlot = 0;
constexpr double kMaxLedByte = 255.0;
// Phoenix 6 animation frame-rate bounds (controls/*Animation.hpp).
constexpr double kStrobeMinHz = 1.0;
constexpr double kStrobeMaxHz = 500.0;
constexpr double kAnimMinHz = 2.0;
constexpr double kAnimMaxHz = 1000.0;

hw::LedRequest CanonicalizeLedRequest(const hw::LedConfig& cfg,
                                      const hw::LedRequest& raw,
                                      bool unavailable) {
  if (unavailable || raw.mode == hw::LedMode::kOff ||
      raw.mode > hw::kLastLedMode) {
    return hw::LedRequest{cfg.id};
  }
  const uint32_t total_leds =
      static_cast<uint32_t>(kCandleOnboardLedCount) + cfg.led_count;
  if (raw.start_index >= total_leds ||
      (raw.count != 0 &&
       static_cast<uint32_t>(raw.start_index) + raw.count > total_leds)) {
    return hw::LedRequest{cfg.id};
  }
  const bool animated = raw.mode != hw::LedMode::kSolid;
  if (animated && (!std::isfinite(raw.rate_hz) || raw.rate_hz <= 0.0f)) {
    return hw::LedRequest{cfg.id};
  }
  hw::LedRequest out = raw;
  out.id = cfg.id;
  if (!animated) out.rate_hz = 0.0f;
  return out;
}

bool SendLedOff(ph::hardware::CANdle& led, int full_end) {
  const auto clear_status = led.SetControl(
      ph::controls::EmptyAnimation{kCandleAnimationSlot}.WithUpdateFreqHz(
          0_Hz));
  const auto blank_status =
      led.SetControl(ph::controls::SolidColor{0, full_end}.WithColor(
          ph::signals::RGBWColor{0, 0, 0, 0}));
  return clear_status.IsOK() && blank_status.IsOK();
}

}  // namespace

void PhoenixBackend::ApplyLedRequest(std::size_t index,
                                     const hw::LedRequest& raw_request) {
  if (index >= leds_.size() || index >= config_.leds.size() ||
      index >= applied_leds_.size()) {
    return;
  }
  const auto& cfg = config_.leds[index];
  const bool unavailable = std::find(unavailable_.begin(), unavailable_.end(),
                                     cfg.id) != unavailable_.end();
  const hw::LedRequest req =
      CanonicalizeLedRequest(cfg, raw_request, unavailable);
  if (applied_leds_[index].has_value() && *applied_leds_[index] == req) {
    return;
  }
  auto& led = *leds_[index];
  const int total_leds =
      kCandleOnboardLedCount + static_cast<int>(cfg.led_count);
  const int full_end = total_leds - 1;
  bool ok = false;
  if (req.mode == hw::LedMode::kOff) {
    ok = SendLedOff(led, full_end);
  } else {
    const int start = static_cast<int>(req.start_index);
    const int end =
        req.count == 0 ? full_end : start + static_cast<int>(req.count) - 1;
    const double scale = static_cast<double>(req.brightness) / kMaxLedByte;
    const ph::signals::RGBWColor color =
        ph::signals::RGBWColor{req.r, req.g, req.b, req.w} * scale;
    switch (req.mode) {
      case hw::LedMode::kSolid: {
        const auto clear = led.SetControl(
            ph::controls::EmptyAnimation{kCandleAnimationSlot}.WithUpdateFreqHz(
                0_Hz));
        const auto solid = led.SetControl(
            ph::controls::SolidColor{start, end}.WithColor(color));
        ok = clear.IsOK() && solid.IsOK();
        break;
      }
      case hw::LedMode::kStrobe: {
        const double hz = std::clamp(static_cast<double>(req.rate_hz),
                                     kStrobeMinHz, kStrobeMaxHz);
        ok = led.SetControl(ph::controls::StrobeAnimation{start, end}
                                .WithSlot(kCandleAnimationSlot)
                                .WithColor(color)
                                .WithFrameRate(units::hertz_t{hz}))
                 .IsOK();
        break;
      }
      case hw::LedMode::kRainbow: {
        const double hz = std::clamp(static_cast<double>(req.rate_hz),
                                     kAnimMinHz, kAnimMaxHz);
        ok = led.SetControl(ph::controls::RainbowAnimation{start, end}
                                .WithSlot(kCandleAnimationSlot)
                                .WithBrightness(scale)
                                .WithFrameRate(units::hertz_t{hz}))
                 .IsOK();
        break;
      }
      case hw::LedMode::kSingleFade: {
        const double hz = std::clamp(static_cast<double>(req.rate_hz),
                                     kAnimMinHz, kAnimMaxHz);
        ok = led.SetControl(ph::controls::SingleFadeAnimation{start, end}
                                .WithSlot(kCandleAnimationSlot)
                                .WithColor(color)
                                .WithFrameRate(units::hertz_t{hz}))
                 .IsOK();
        break;
      }
      case hw::LedMode::kLarson: {
        const double hz = std::clamp(static_cast<double>(req.rate_hz),
                                     kAnimMinHz, kAnimMaxHz);
        ok = led.SetControl(ph::controls::LarsonAnimation{start, end}
                                .WithSlot(kCandleAnimationSlot)
                                .WithColor(color)
                                .WithFrameRate(units::hertz_t{hz}))
                 .IsOK();
        break;
      }
      case hw::LedMode::kColorFlow: {
        const double hz = std::clamp(static_cast<double>(req.rate_hz),
                                     kAnimMinHz, kAnimMaxHz);
        ok = led.SetControl(ph::controls::ColorFlowAnimation{start, end}
                                .WithSlot(kCandleAnimationSlot)
                                .WithColor(color)
                                .WithFrameRate(units::hertz_t{hz}))
                 .IsOK();
        break;
      }
      case hw::LedMode::kOff:
      default:
        ok = SendLedOff(led, full_end);
        break;
    }
  }
  if (ok) {
    applied_leds_[index] = req;
  } else {
    applied_leds_[index].reset();
  }
}

void PhoenixBackend::NeutralLeds() {
  for (std::size_t i = 0;
       i < leds_.size() && i < config_.leds.size() && i < applied_leds_.size();
       ++i) {
    const hw::LedRequest off_req{config_.leds[i].id};
    if (applied_leds_[i].has_value() && *applied_leds_[i] == off_req) continue;
    const int full_end = kCandleOnboardLedCount +
                         static_cast<int>(config_.leds[i].led_count) - 1;
    if (SendLedOff(*leds_[i], full_end)) {
      applied_leds_[i] = off_req;
    } else {
      applied_leds_[i].reset();
    }
  }
}

void PhoenixBackend::WatchdogNeutralLeds() {
  for (std::size_t i = 0; i < leds_.size() && i < config_.leds.size(); ++i) {
    const int full_end = kCandleOnboardLedCount +
                         static_cast<int>(config_.leds[i].led_count) - 1;
    SendLedOff(*leds_[i], full_end);
  }
}
