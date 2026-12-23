#include <cstdint>
#include <memory>
#include <span>
#include <string>

#include "talOS/hardware/gateway.h"
#include "talOS/systemcore/hal_interface.h"

namespace talos::systemcore {
namespace {

class FailClosedHostBackend final : public hardware::Backend {
 public:
  bool Configure(const hardware::Config& /*config*/) override { return false; }
  bool Read(hardware::State& /*state*/) override { return false; }
  bool Apply(std::span<const hardware::MotorRequest> /*requests*/) override {
    return false;
  }
  std::span<const uint16_t> ApplyFailedDevices() const override { return {}; }
  void Neutral() override {}
};

// Fail-closed host backend used on non-SystemCore build hosts (macOS / x86_64)
// so `hardware_node --describe` and host graph tests run cleanly without Linux
// aarch64 SystemCore shared libraries.
class HostStubSystemCoreHal final : public SystemCoreHal {
 public:
  bool Init(std::string* error_out) override {
    if (error_out != nullptr) {
      *error_out =
          "systemcore_node was built without --config=systemcore; rebuild with "
          "`--config=release --config=systemcore` to link WPILib HAL + Phoenix "
          "6 for WPILib SystemCore hardware";
    }
    return false;
  }

  bool PollDriverStation(RawDsSnapshot& /*out*/) override { return false; }
  hardware::Backend& backend() override { return backend_; }
  void Shutdown() override {}

 private:
  FailClosedHostBackend backend_;
};

}  // namespace

std::unique_ptr<SystemCoreHal> CreatePlatformSystemCoreHal() {
  return std::make_unique<HostStubSystemCoreHal>();
}

}  // namespace talos::systemcore
