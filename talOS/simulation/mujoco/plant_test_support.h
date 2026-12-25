#pragma once

// Shared MJCF builders, motor constants, and plant construction helpers for the
// split MujocoPlant unit test targets in //talOS/simulation/mujoco.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco::plant_test {

inline constexpr double kStepS = kDefaultTimestepS;  // the option table's step
// A Kraken X60's winding (the design note's numbers) and a nonzero no-load
// drag, so the compiled damping G²·b_m is part of every closed form.
inline constexpr double kWindingResistanceOhm = 0.0328;
inline constexpr double kTorqueConstantNmPerA = 0.01937;
inline constexpr double kBackEmfConstantVPerRadS = 0.01899;
inline constexpr double kNoLoadDragNmPerRadS = 2e-4;

inline hardware::sim::PlantMotor Motor(std::string_view name,
                                       double gear = 1.0) {
  return hardware::sim::PlantMotor{
      name,
      gear,
      kTorqueConstantNmPerA,
      kBackEmfConstantVPerRadS,
      kWindingResistanceOhm,
      kNoLoadDragNmPerRadS,
  };
}

// Everything in `m`, as MuJoCo saves it: for asserting that nothing changed the
// model. Its raw buffer has padding between the arrays, which MuJoCo poisons
// under AddressSanitizer, so that cannot be copied whole.
inline std::vector<std::byte> ModelBytes(const mjModel* m) {
  std::vector<std::byte> bytes(static_cast<std::size_t>(mj_sizeModel(m)));
  mj_saveModel(m, nullptr, bytes.data(), static_cast<mjtSize>(bytes.size()));
  return bytes;
}

// The `index`th group of `stride` entries of a MuJoCo array.
template <typename T>
inline const T* At(const T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

inline std::unique_ptr<MujocoPlant> Make(
    const std::string& name, const std::string& robot_xml,
    std::span<const hardware::sim::PlantMotor> motors, PlantModel model = {},
    const std::string& field_xml = "") {
  InstallMujocoProcessHandlers();
  testing::ScopedTempDir tmp;
  model.robot_xml = tmp.write(name + "_robot.xml", robot_xml).string();
  if (!field_xml.empty()) {
    model.field_xml = tmp.write(name + "_field.xml", field_xml).string();
  }
  return MakePlant(model, motors);
}

// Binds `motors` and `inputs`; returns which motors the plant owns.
inline std::vector<bool> Bind(
    MujocoPlant& plant, std::span<const hardware::sim::PlantMotor> motors,
    std::span<const hardware::sim::PlantInput> inputs = {}) {
  std::unique_ptr<bool[]> owned(new bool[motors.size() + 1]());
  hardware::ConfigError error;
  EXPECT_TRUE(plant.Bind(motors, inputs,
                         std::span<bool>(owned.get(), motors.size()), error))
      << FormatConfigError(error);
  return std::vector<bool>(owned.get(), owned.get() + motors.size());
}

inline std::string RobotXml(std::string_view worldbody,
                            std::string_view after_world = "",
                            std::string_view before_world = "") {
  return std::string(R"(<mujoco><compiler angle="radian"/>)") +
         std::string(before_world) + "<worldbody>" + std::string(worldbody) +
         "</worldbody>" + std::string(after_world) + "</mujoco>";
}

inline std::string FieldXml(std::string_view extra_world = "",
                            std::string_view before_world = "",
                            bool dual_carpet = false) {
  const std::string_view carpet =
      dual_carpet
          ? R"(<geom name="carpet_piece" type="plane" pos="8 4 0" size="11 7 0.1" contype="8" conaffinity="0" condim="6" friction="0.8 0.001 0.01" group="0"/>)"
            R"(<geom name="carpet_robot" type="plane" pos="8 4 0" size="11 7 0.1" contype="16" conaffinity="0" condim="3" friction="0.8 0.005 0.0001" group="3"/>)"
          : R"(<geom name="carpet_robot" type="plane" size="5 5 0.1" contype="16" conaffinity="0"/>)";
  return std::string("<mujoco>") + std::string(before_world) + "<worldbody>" +
         std::string(carpet) + std::string(extra_world) +
         "</worldbody></mujoco>";
}

// A robot whose welded root holds one hinge `joint` about z, of inertia
// `inertia` about it, driven by <motor name="arm">.
inline std::string HingeRobot(double inertia,
                              std::string_view joint_extra = "") {
  const std::string j = std::to_string(inertia);
  return RobotXml(
      R"(<body name="base" pos="0 0 0.5">
    <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
    <body name="arm">
      <joint name="arm_joint" type="hinge" axis="0 0 1" )" +
          std::string(joint_extra) + R"(/>
      <inertial pos="0 0 0" mass="1" diaginertia=")" +
          j + " " + j + " " + j + R"("/>
    </body>
  </body>)",
      R"(<actuator><motor name="arm" joint="arm_joint"/></actuator>)");
}

}  // namespace talos::simulation::mujoco::plant_test
