// PhoenixTestSupport.h on CTRE's Phoenix 6 simulator: a motor configured,
// made ready, and driven through the harness alone, and the helpers that
// need no device. No REQ row: test infrastructure.
#include "PhoenixTestSupport.h"

#include <gtest/gtest.h>

#include <array>

#include "PhoenixBackend.h"
#include "RioLog.h"
#include "hardware/config.h"
#include "hardware/messages.h"

namespace {

namespace hw = talos::hardware;
namespace rt = talos::rio::testing;

// A CAN id no other desktop test's simulated device takes.
constexpr int kHarnessCanId = 60;
constexpr uint16_t kMotorId = 1;
constexpr double kDemandV = 6.0;
// Well under kDemandV, so a sagging simulated battery still clears it.
constexpr double kDrivenV = 3.0;

TEST(PhoenixTestSupport, ConfiguresWaitsForAndDrivesASimulatedMotor) {
  const rt::EnabledDs enabled;
  hw::Config config;
  config.motors.push_back(
      rt::MakeMotorConfig(kMotorId, "harness", kHarnessCanId));
  PhoenixBackend backend(true);
  ASSERT_TRUE(rt::ConfigureReady(backend, config));
  const std::array commands{
      rt::MakeCommand(kMotorId, hw::Mode::kVoltage, kDemandV)};
  hw::State state;
  rt::PumpReads(backend, state, commands);
  ASSERT_TRUE(state.motors[0].valid);
  EXPECT_GT(state.motors[0].voltage, kDrivenV);
  EXPECT_TRUE(
      rt::ReadUntil(backend, state, [&] { return state.motors[0].valid; }));
}

TEST(PhoenixTestSupport, DeviceFreeHelpers) {
  using ctre::phoenix::StatusCode;
  EXPECT_TRUE(rt::IsTransportTimeout(StatusCode::RxTimeout));
  EXPECT_FALSE(rt::IsTransportTimeout(StatusCode::OK));
  int calls = 0;
  constexpr int kDroppedRequests = 2;
  const auto answered = rt::AwaitAnswer([&] {
    return ++calls <= kDroppedRequests ? StatusCode::TxFailed : StatusCode::OK;
  });
  EXPECT_EQ(answered, StatusCode::OK);
  EXPECT_EQ(calls, kDroppedRequests + 1) << "a transport timeout is sent again";

  const auto fxs = rt::MakeFxsMotorConfig(kMotorId, "fxs", kHarnessCanId,
                                          hw::MotorArrangement::kMinionJst);
  EXPECT_EQ(fxs.controller, hw::ControllerKind::kTalonFXS);
  EXPECT_EQ(fxs.bus.view(), "rio");
  constexpr double kOffsetRot = 0.25;
  const auto duty = rt::MakeDutyEncoderConfig(kMotorId, "duty", 0, kOffsetRot);
  EXPECT_EQ(duty.kind, hw::EncoderKind::kDutyCycle);
  EXPECT_EQ(duty.offset_rot, kOffsetRot);
  EXPECT_EQ(duty.dio_b, -1);

  rt::CapturedConsole console;
  talos::rio::LogEvent event;
  event.index = talos::rio::kConfigureFailedMessage;
  event.SetText("harness line one");
  ASSERT_TRUE(console.log()->Post(event));
  EXPECT_EQ(console.Lines({"harness", "one"}).size(), 1U);
  EXPECT_TRUE(console.Lines({"harness", "two"}).empty());
}

}  // namespace
