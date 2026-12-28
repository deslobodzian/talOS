#include "talOS/systemcore/can_fd_setup.h"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace talos::systemcore {
namespace {

TEST(CanFdSetupTest, ImmediateSuccessMakesOneAttemptWithNoSleeps) {
  int calls = 0;
  int probe_calls = 0;
  std::vector<int> sleeps_ms;

  const auto out = RunCanS2FdSetup(
      [&]() -> CanFdAttemptResult {
        ++calls;
        return {.ok = true, .vendor_status = 0, .status_name = "OK"};
      },
      [&]() -> CanBusOwnershipProbe {
        ++probe_calls;
        return {};
      },
      [&](int delay_ms) { sleeps_ms.push_back(delay_ms); });

  EXPECT_TRUE(out.ok);
  EXPECT_EQ(out.attempts, 1);
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(probe_calls, 0);
  EXPECT_TRUE(sleeps_ms.empty());
}

TEST(CanFdSetupTest, RetriesColdBootStartupRaceUntilCanbusconfigReady) {
  int calls = 0;
  std::vector<int> sleeps_ms;

  const auto out = RunCanS2FdSetup(
      [&]() -> CanFdAttemptResult {
        ++calls;
        if (calls < 4) {
          return {.ok = false,
                  .vendor_status = kStatusCodeFailedSettingBusSpeed,
                  .status_name = "FailedSettingBusSpeed"};
        }
        return {.ok = true, .vendor_status = 0, .status_name = "OK"};
      },
      []() -> CanBusOwnershipProbe {
        return {.service_published = false, .owner = ""};
      },
      [&](int delay_ms) { sleeps_ms.push_back(delay_ms); });

  EXPECT_TRUE(out.ok);
  EXPECT_EQ(out.attempts, 4);
  EXPECT_EQ(calls, 4);
  ASSERT_EQ(sleeps_ms.size(), 3u);
  for (int d : sleeps_ms) EXPECT_EQ(d, kCanFdSetupRetryDelayMs);
}

TEST(CanFdSetupTest, FailsImmediatelyWhenCtreCanfdIpkMissing) {
  int calls = 0;
  std::vector<int> sleeps_ms;

  const auto out = RunCanS2FdSetup(
      [&]() -> CanFdAttemptResult {
        ++calls;
        return {.ok = false,
                .vendor_status = kStatusCodeFailedEnablingFd,
                .status_name = "FailedEnablingFD"};
      },
      []() -> CanBusOwnershipProbe {
        return {.service_published = true, .owner = "CTRE"};
      },
      [&](int delay_ms) { sleeps_ms.push_back(delay_ms); });

  EXPECT_FALSE(out.ok);
  EXPECT_EQ(out.attempts, 1);
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(sleeps_ms.empty());
  EXPECT_EQ(out.vendor_status, kStatusCodeFailedEnablingFd);
  EXPECT_NE(out.diagnostic.find("ctre-canfd IPK"), std::string::npos);
}

TEST(CanFdSetupTest, FailsImmediatelyWhenForeignOwnerHoldsBus) {
  int calls = 0;
  std::vector<int> sleeps_ms;

  const auto out = RunCanS2FdSetup(
      [&]() -> CanFdAttemptResult {
        ++calls;
        return {.ok = false,
                .vendor_status = kStatusCodeFailedSettingBusSpeed,
                .status_name = "FailedSettingBusSpeed"};
      },
      []() -> CanBusOwnershipProbe {
        return {.service_published = true, .owner = "OtherVendor"};
      },
      [&](int delay_ms) { sleeps_ms.push_back(delay_ms); });

  EXPECT_FALSE(out.ok);
  EXPECT_EQ(out.attempts, 1);
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(sleeps_ms.empty());
  EXPECT_NE(out.diagnostic.find("OtherVendor"), std::string::npos);
}

TEST(CanFdSetupTest, ExhaustedBootRaceNamesCanbusconfigService) {
  int calls = 0;
  std::vector<int> sleeps_ms;

  const auto out = RunCanS2FdSetup(
      [&]() -> CanFdAttemptResult {
        ++calls;
        return {.ok = false,
                .vendor_status = kStatusCodeFailedSettingBusSpeed,
                .status_name = "FailedSettingBusSpeed"};
      },
      []() -> CanBusOwnershipProbe {
        return {.service_published = false, .owner = ""};
      },
      [&](int delay_ms) { sleeps_ms.push_back(delay_ms); },
      /*max_attempts=*/3, /*retry_delay_ms=*/100);

  EXPECT_FALSE(out.ok);
  EXPECT_EQ(out.attempts, 3);
  EXPECT_EQ(calls, 3);
  ASSERT_EQ(sleeps_ms.size(), 2u);
  EXPECT_NE(out.diagnostic.find("limelight_canbusconfig.service"),
            std::string::npos);
}

TEST(CanFdSetupTest, ExhaustedTimeoutWithPublishedServiceReportsTimeout) {
  const auto out = RunCanS2FdSetup(
      []() -> CanFdAttemptResult {
        return {.ok = false,
                .vendor_status = kStatusCodeFailedSettingBusSpeed,
                .status_name = "FailedSettingBusSpeed"};
      },
      []() -> CanBusOwnershipProbe {
        return {.service_published = true, .owner = ""};
      },
      [](int) {},
      /*max_attempts=*/2, /*retry_delay_ms=*/50);

  EXPECT_FALSE(out.ok);
  EXPECT_EQ(out.attempts, 2);
  EXPECT_NE(out.diagnostic.find("timed out or refused"), std::string::npos);
}

// REQ-DEV-34
TEST(CanFdSetupTest, WaitForCanS2BusReadyPollsUntilStatusOkOrExhausted) {
  int calls = 0;
  std::vector<int> sleeps_ms;
  const int ready_on = WaitForCanS2BusReady(
      [&]() { return ++calls >= 4; },
      [&](int ms) { sleeps_ms.push_back(ms); },
      /*max_attempts=*/6, /*delay_ms=*/50);
  EXPECT_EQ(ready_on, 4);
  EXPECT_EQ(calls, 4);
  ASSERT_EQ(sleeps_ms.size(), 3u);
  for (int d : sleeps_ms) EXPECT_EQ(d, 50);

  sleeps_ms.clear();
  const int never_ready = WaitForCanS2BusReady(
      []() { return false; },
      [&](int ms) { sleeps_ms.push_back(ms); },
      /*max_attempts=*/3, /*delay_ms=*/25);
  EXPECT_EQ(never_ready, 0);
  EXPECT_EQ(sleeps_ms.size(), 2u);
}

}  // namespace
}  // namespace talos::systemcore
