// Test-only reference driver node composing driver::TeleopDrive.
// Robot repos own their own driver node with team-specific buttons, curves,
// slow-mode triggers, and aim-assist overrides.

#include "drivetrain/drive_message_generated.h"
#include "frc/driver/teleop_drive.h"
#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"

namespace {

class DriverFixture {
 public:
  explicit DriverFixture(talos::Node& node)
      : drive_{node},
        rezero_button_id_{
            driver::ValidateJoystickButtonParam(node, "rezero_button_id", 1)},
        chassis_{node, "drivetrain", "teleop", drive_.arming()},
        ds_{node, [this] { OnDriver(); }} {}

  void update() { drive_.OnTick(ds_.connected()).Apply(chassis_); }

 private:
  void OnDriver() {
    const talos::Joystick stick = ds_.joystick(0);
    drive_
        .Step({
            .ds_enabled = ds_.enabled(),
            .ds_teleop = ds_.teleop(),
            .stick_connected = stick.connected(),
            .stick = {-stick.axis(1), -stick.axis(0), -stick.axis(2)},
            .rezero_pressed =
                rezero_button_id_ > 0 && stick.button(rezero_button_id_),
        })
        .Apply(chassis_);
  }

  driver::TeleopDrive drive_;
  int rezero_button_id_;
  talos::TargetLane<drivetrain::ChassisTarget> chassis_;
  talos::DriverStation ds_;
};

}  // namespace

TALOS_NODE(DriverFixture)
