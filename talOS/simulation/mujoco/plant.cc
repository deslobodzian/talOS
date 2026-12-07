#include "talOS/simulation/mujoco/plant.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "talOS/hardware/gateway.h"

namespace talos::simulation::mujoco {

namespace {

using hardware::sim::PlantMotor;

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// Section E's option table: the only solver settings a MujocoPlant steps
// with, whatever the field or robot MJCF says.
constexpr double kTimestepS = 0.005;
constexpr int kIterations = 20;
constexpr double kTolerance = 1e-8;
// MuJoCo 3.17's own default (engine_init.c), written so a field's value does
// not win; it matters only with sleeping on.
constexpr double kSleepTolerance = 1e-3;
constexpr mjtSize kArenaBytes = mjtSize{64} << 20;

// The robot-geom collision bits (README.md, "Collision contract"), and a
// visual geom's.
constexpr int kRobotContype = 4;
constexpr int kRobotConaffinity = 21;

// What mjs_attach warns on every attach with an empty prefix (3.17.0
// user_api.cc), which MakePlant does by design.
constexpr std::string_view kEmptyPrefixWarning =
    "Attaching a spec with an empty prefix";

// The warnings after which the world is not trusted (D). mjWARN_INERTIA is
// left to MuJoCo, which prints its first occurrence.
constexpr std::array<int, 6> kFatalWarnings = {
    mjWARN_CONTACTFULL, mjWARN_CNSTRFULL, mjWARN_BADQPOS,
    mjWARN_BADQVEL,     mjWARN_BADQACC,   mjWARN_BADCTRL,
};

struct SpecDeleter {
  void operator()(mjSpec* spec) const { mj_deleteSpec(spec); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

struct ScopedHook {
  explicit ScopedHook(bool& active) : active_(active) { active_ = true; }
  ~ScopedHook() { active_ = false; }
  ScopedHook(const ScopedHook&) = delete;
  ScopedHook& operator=(const ScopedHook&) = delete;
  bool& active_;
};

// The `index`th group of `stride` entries of a MuJoCo array.
template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

// Heading, roll, and pitch of a body quaternion (w, x, y, z): intrinsic ZYX
// Euler angles (Rz(yaw) * Ry(pitch) * Rx(roll)).
double Yaw(const mjtNum* q) {
  return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                    1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}

double Roll(const mjtNum* q) {
  return std::atan2(2.0 * (q[0] * q[1] + q[2] * q[3]),
                    1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
}

double Pitch(const mjtNum* q) {
  const double sinp = 2.0 * (q[0] * q[2] - q[3] * q[1]);
  return std::asin(std::clamp(sinp, -1.0, 1.0));
}

double Dot3(const mjtNum* a, const mjtNum* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void Cross3(const mjtNum* a, const mjtNum* b, mjtNum out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

bool IsUnitZAxis(const double axis[3]) {
  const double norm =
      std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  return std::isfinite(norm) && norm > 1e-9 && std::fabs(axis[2]) / norm > 0.9;
}

bool IsHorizontalAxis(const double axis[3]) {
  const double norm =
      std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  return std::isfinite(norm) && norm > 1e-9 && std::fabs(axis[2]) / norm < 0.1;
}

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(message);
}

void ValidatePerturbations(const hardware::sim::PlantPerturbations& p,
                           const std::string& file) {
  if (!std::isfinite(p.friction_scale) || !(p.friction_scale > 0.0)) {
    Refuse(file + ": friction_scale must be finite and positive");
  }
  if (!std::isfinite(p.mass_scale) || !(p.mass_scale > 0.0)) {
    Refuse(file + ": mass_scale must be finite and positive");
  }
  if (!std::isfinite(p.cg_offset_x_m) || !std::isfinite(p.cg_offset_y_m) ||
      !std::isfinite(p.cg_offset_z_m)) {
    Refuse(file + ": cg_offset_m coordinates must be finite");
  }
  if (!std::isfinite(p.wheel_radius_scale) || !(p.wheel_radius_scale > 0.0)) {
    Refuse(file + ": wheel_radius_scale must be finite and positive");
  }
  if (!std::isfinite(p.battery_voltage_offset_v)) {
    Refuse(file + ": battery_voltage_offset_v must be finite");
  }
  if (!std::isfinite(p.battery_resistance_scale) ||
      !(p.battery_resistance_scale > 0.0)) {
    Refuse(file + ": battery_resistance_scale must be finite and positive");
  }
}

struct SpecSwerveWheel {
  mjsBody* steer_body{nullptr};
  mjsBody* wheel_body{nullptr};
  mjsGeom* wheel_geom{nullptr};
};

// Finds swerve modules on `robot_root` in declaration order: a child steer body
// with a single vertical Z hinge, a child wheel body with a single horizontal
// hinge, and a colliding sphere wheel geom.
std::vector<SpecSwerveWheel> FindSpecSwerveWheels(mjsBody* robot_root) {
  std::vector<SpecSwerveWheel> wheels;
  if (robot_root == nullptr) return wheels;
  for (mjsElement* steer_el = mjs_firstChild(robot_root, mjOBJ_BODY, 0);
       steer_el != nullptr; steer_el = mjs_nextChild(robot_root, steer_el, 0)) {
    mjsBody* steer = mjs_asBody(steer_el);
    if (steer == nullptr) continue;
    mjsElement* steer_jnt_el = mjs_firstChild(steer, mjOBJ_JOINT, 0);
    if (steer_jnt_el == nullptr ||
        mjs_nextChild(steer, steer_jnt_el, 0) != nullptr) {
      continue;
    }
    const mjsJoint* steer_jnt = mjs_asJoint(steer_jnt_el);
    if (steer_jnt == nullptr || steer_jnt->type != mjJNT_HINGE ||
        !IsUnitZAxis(steer_jnt->axis)) {
      continue;
    }
    for (mjsElement* wheel_el = mjs_firstChild(steer, mjOBJ_BODY, 0);
         wheel_el != nullptr; wheel_el = mjs_nextChild(steer, wheel_el, 0)) {
      mjsBody* wheel = mjs_asBody(wheel_el);
      if (wheel == nullptr) continue;
      mjsElement* drive_jnt_el = mjs_firstChild(wheel, mjOBJ_JOINT, 0);
      if (drive_jnt_el == nullptr ||
          mjs_nextChild(wheel, drive_jnt_el, 0) != nullptr) {
        continue;
      }
      const mjsJoint* drive_jnt = mjs_asJoint(drive_jnt_el);
      if (drive_jnt == nullptr || drive_jnt->type != mjJNT_HINGE ||
          !IsHorizontalAxis(drive_jnt->axis)) {
        continue;
      }
      for (mjsElement* geom_el = mjs_firstChild(wheel, mjOBJ_GEOM, 0);
           geom_el != nullptr; geom_el = mjs_nextChild(wheel, geom_el, 0)) {
        mjsGeom* geom = mjs_asGeom(geom_el);
        if (geom == nullptr || geom->type != mjGEOM_SPHERE ||
            geom->contype == 0 || !std::isfinite(geom->size[0]) ||
            !(geom->size[0] > 0.0)) {
          continue;
        }
        wheels.push_back(SpecSwerveWheel{steer, wheel, geom});
        break;
      }
    }
  }
  return wheels;
}

// Applies pre-compile physical perturbations directly to `robot` before attach
// and mj_compile so mj_setConst recomputes all derived mjModel quantities
// cleanly (REQ-DEV-53). Identity perturbations make zero mutations so
// unperturbed compiles stay bit-for-bit unchanged.
void ApplyPerturbations(mjSpec* robot, mjsBody* robot_root,
                        const mjModel* alone_compiled, int alone_root_id,
                        const hardware::sim::PlantPerturbations& p,
                        const std::string& file) {
  const bool has_cg = p.cg_offset_x_m != 0.0 || p.cg_offset_y_m != 0.0 ||
                      p.cg_offset_z_m != 0.0;
  const bool has_mass = p.mass_scale != 1.0;
  const bool has_friction = p.friction_scale != 1.0;
  const bool has_wheel_radius = p.wheel_radius_scale != 1.0;
  if (!has_cg && !has_mass && !has_friction && !has_wheel_radius) return;

  // 1. Shift robot root inertial ipos by cg_offset (adopting the standalone
  // compiled inertial first if the root inferred its inertial from geoms, so
  // mj_compile does not overwrite ipos).
  if (has_cg) {
    if (!std::isfinite(robot_root->ipos[0])) {
      if (alone_compiled == nullptr || alone_root_id <= 0 ||
          alone_root_id >= alone_compiled->nbody) {
        Refuse(file +
               ": cannot apply cg_offset_m: robot root inertial unavailable");
      }
      robot_root->explicitinertial = 1;
      robot_root->mass = alone_compiled->body_mass[alone_root_id];
      const mjtNum* ipos = At(alone_compiled->body_ipos, 3, alone_root_id);
      const mjtNum* iquat = At(alone_compiled->body_iquat, 4, alone_root_id);
      const mjtNum* inertia =
          At(alone_compiled->body_inertia, 3, alone_root_id);
      for (int k = 0; k < 3; ++k) {
        robot_root->ipos[k] = ipos[k];
        robot_root->inertia[k] = inertia[k];
      }
      for (int k = 0; k < 4; ++k) robot_root->iquat[k] = iquat[k];
      robot_root->fullinertia[0] = std::numeric_limits<double>::quiet_NaN();
      mjs_defaultOrientation(&robot_root->ialt);
      if (robot->compiler.inertiafromgeom == mjINERTIAFROMGEOM_TRUE) {
        robot->compiler.inertiafromgeom = mjINERTIAFROMGEOM_AUTO;
      }
    }
    robot_root->ipos[0] += p.cg_offset_x_m;
    robot_root->ipos[1] += p.cg_offset_y_m;
    robot_root->ipos[2] += p.cg_offset_z_m;
  }

  // 2. Scale robot subtree body masses and inertia tensors proportionally.
  if (has_mass) {
    mjsBody* world = mjs_findBody(robot, "world");
    for (mjsElement* el = mjs_firstElement(robot, mjOBJ_BODY); el != nullptr;
         el = mjs_nextElement(robot, el)) {
      mjsBody* body = mjs_asBody(el);
      if (body == nullptr || body == world) continue;
      if (body->explicitinertial || std::isfinite(body->ipos[0])) {
        body->mass *= p.mass_scale;
        if (std::isfinite(body->fullinertia[0])) {
          for (double& entry : body->fullinertia) entry *= p.mass_scale;
        } else {
          for (double& entry : body->inertia) entry *= p.mass_scale;
        }
      } else {
        for (mjsElement* g_el = mjs_firstChild(body, mjOBJ_GEOM, 0);
             g_el != nullptr; g_el = mjs_nextChild(body, g_el, 0)) {
          mjsGeom* geom = mjs_asGeom(g_el);
          if (geom == nullptr) continue;
          if (std::isfinite(geom->mass) && geom->mass > 0.0) {
            geom->mass *= p.mass_scale;
          } else if (!std::isfinite(geom->mass) &&
                     std::isfinite(geom->density) && geom->density > 0.0) {
            geom->density *= p.mass_scale;
          }
        }
      }
    }
  }

  const std::vector<SpecSwerveWheel> swerve_wheels =
      (has_friction || has_wheel_radius) ? FindSpecSwerveWheels(robot_root)
                                         : std::vector<SpecSwerveWheel>{};

  // 3. Scale sliding friction on high-priority wheel geoms (MuJoCo 3.17.0
  // mj_contactParam takes friction exclusively from the higher-priority geom).
  if (has_friction) {
    if (!swerve_wheels.empty()) {
      for (const SpecSwerveWheel& wheel : swerve_wheels) {
        wheel.wheel_geom->friction[0] *= p.friction_scale;
        if (wheel.wheel_geom->priority <= 0) {
          wheel.wheel_geom->priority = 1;
        }
      }
    } else {
      for (mjsElement* g_el = mjs_firstElement(robot, mjOBJ_GEOM);
           g_el != nullptr; g_el = mjs_nextElement(robot, g_el)) {
        mjsGeom* geom = mjs_asGeom(g_el);
        if (geom == nullptr || geom->contype == 0 || geom->priority <= 0) {
          continue;
        }
        geom->friction[0] *= p.friction_scale;
      }
    }
  }

  // 4. Scale swerve wheel sphere radius and shift each module mount pos[2] by
  // delta_r so wheel bottoms remain grounded on the carpet.
  if (has_wheel_radius) {
    for (const SpecSwerveWheel& wheel : swerve_wheels) {
      const double old_r = wheel.wheel_geom->size[0];
      const double new_r = old_r * p.wheel_radius_scale;
      if (!std::isfinite(new_r) || !(new_r > 0.0)) {
        Refuse(file +
               ": wheel_radius_scale produces a non-finite or non-positive "
               "wheel radius");
      }
      const double delta_r = new_r - old_r;
      wheel.wheel_geom->size[0] = new_r;
      wheel.steer_body->pos[2] += delta_r;
    }
  }
}

std::string NameOf(mjsElement* element) {
  const char* name = mjs_getString(mjs_getName(element));
  return name == nullptr ? std::string() : std::string(name);
}

std::string TypeName(mjtObj type) {
  if (type == mjOBJ_FRAME) return "frame";
  const char* name = mju_type2Str(type);
  return name == nullptr ? std::string("element") : std::string(name);
}

// "geom 'wheel'", or "unnamed geom in body 'chassis'".
std::string Describe(mjsElement* element, mjtObj type) {
  const std::string name = NameOf(element);
  if (!name.empty()) return TypeName(type) + " '" + name + "'";
  std::string out = "unnamed " + TypeName(type);
  if (mjsBody* parent = mjs_getParent(element); parent != nullptr) {
    out += " in body '" + NameOf(parent->element) + "'";
  }
  return out;
}

SpecPtr Parse(const std::string& path, std::string_view role) {
  std::array<char, 1024> error{};
  SpecPtr spec(mj_parseXML(path.c_str(), nullptr, error.data(),
                           static_cast<int>(error.size())));
  if (!spec) {
    Refuse(std::string(role) + " model '" + path + "': " + error.data());
  }
  return spec;
}

// Two coincident carpet planes with the collision contract's bits and
// frictions (README.md "Collision contract"), and nothing else.
SpecPtr FlatCarpet() {
  SpecPtr spec(mj_makeSpec());
  if (!spec) Refuse("flat carpet: mj_makeSpec failed");
  mjsBody* world = mjs_findBody(spec.get(), "world");
  if (world == nullptr) Refuse("flat carpet: no worldbody");
  // Generic 16 x 8 m centre; a plane collides over its whole extent, so its
  // position and size are only rendering.
  constexpr double kCentreX = 8.0;
  constexpr double kCentreY = 4.0;
  struct Carpet {
    const char* name;
    int contype;
    int condim;
    std::array<double, 3> friction;
    int group;
  };
  constexpr std::array<Carpet, 2> kCarpets = {{
      {"carpet_piece", 8, 6, {0.8, 0.001, 0.01}, 0},
      {"carpet_robot", 16, 3, {0.8, 0.005, 0.0001}, 3},
  }};
  for (const Carpet& carpet : kCarpets) {
    mjsGeom* geom = mjs_addGeom(world, nullptr);
    if (geom == nullptr) Refuse("flat carpet: mjs_addGeom failed");
    geom->type = mjGEOM_PLANE;
    geom->pos[0] = kCentreX;
    geom->pos[1] = kCentreY;
    geom->pos[2] = 0.0;
    geom->size[0] = 11.0;
    geom->size[1] = 7.0;
    geom->size[2] = 0.1;
    geom->contype = carpet.contype;
    geom->conaffinity = 0;
    geom->condim = carpet.condim;
    std::copy(carpet.friction.begin(), carpet.friction.end(), geom->friction);
    geom->group = carpet.group;
    mjs_setName(geom->element, carpet.name);
  }
  return spec;
}

// Writes section E's table into the assembled spec, after attach (which has
// already dropped the robot's <option> and <size>) and before compile, so
// the field's solver settings give way too; its other options stay.
void ApplyOptionTable(mjSpec* spec, bool sleeping) {
  mjOption& option = spec->option;
  option.timestep = kTimestepS;
  option.solver = mjSOL_CG;
  option.iterations = kIterations;
  option.tolerance = kTolerance;
  option.cone = mjCONE_ELLIPTIC;
  option.integrator = mjINT_IMPLICITFAST;
  if (sleeping) {
    option.enableflags |= static_cast<int>(mjENBL_SLEEP);
  } else {
    option.enableflags &= ~static_cast<int>(mjENBL_SLEEP);
  }
  option.sleep_tolerance = kSleepTolerance;
  option.disableflags |= static_cast<int>(mjDSBL_AUTORESET);
  spec->memory = kArenaBytes;
}

const PlantMotor* FindMotor(std::span<const PlantMotor> motors,
                            std::string_view name) {
  for (const PlantMotor& motor : motors) {
    if (motor.name == name) return &motor;
  }
  return nullptr;
}

bool IsLimited(mjtLimited limited, const double range[2]) {
  return limited == mjLIMITED_TRUE || range[0] != 0.0 || range[1] != 0.0;
}

// Every actuator of `spec` names a motor and is a plain <motor> on a hinge or
// slide joint or a tendon (A, H.5).
void CheckActuators(mjSpec* spec, const std::string& file,
                    std::span<const PlantMotor> motors) {
  for (mjsElement* element = mjs_firstElement(spec, mjOBJ_ACTUATOR);
       element != nullptr; element = mjs_nextElement(spec, element)) {
    mjsActuator* actuator = mjs_asActuator(element);
    const std::string where =
        file + ": " + Describe(element, mjOBJ_ACTUATOR) + ": ";
    if (actuator == nullptr) Refuse(where + "is not a valid actuator element");
    const std::string name = NameOf(element);
    const PlantMotor* motor = nullptr;
    for (const PlantMotor& candidate : motors) {
      if (candidate.name != name) continue;
      if (motor != nullptr) {
        Refuse(where + "matches more than one configured motor");
      }
      motor = &candidate;
    }
    if (motor == nullptr) {
      Refuse(where +
             "names no configured motor; every actuator binds the motor of "
             "its name");
    }
    if (!std::isfinite(motor->gear) || !(motor->gear > 0.0)) {
      Refuse(where + "motor gear must be finite and positive");
    }
    if (!std::isfinite(motor->no_load_damping_nm_per_radps) ||
        motor->no_load_damping_nm_per_radps < 0.0) {
      Refuse(where + "motor no-load damping must be finite and non-negative");
    }
    if (actuator->type != mjACTUATOR_MOTOR) {
      Refuse(where + "is not a <motor>; a bound actuator is a plain <motor>");
    }
    if (actuator->gaintype != mjGAIN_FIXED || actuator->gainprm[0] != 1.0 ||
        actuator->biastype != mjBIAS_NONE || actuator->dyntype != mjDYN_NONE) {
      Refuse(where +
             "has a gain, bias or dynamics of its own; a bound actuator is a "
             "plain <motor>");
    }
    if (IsLimited(actuator->ctrllimited, actuator->ctrlrange)) {
      Refuse(where + "has a ctrlrange; the backend limits the voltage");
    }
    if (IsLimited(actuator->forcelimited, actuator->forcerange)) {
      Refuse(where +
             "has a forcerange; the plant writes the motor's torque limits");
    }
    if (actuator->delay != 0.0 || actuator->nsample != 0) {
      Refuse(where + "has a delay or nsample; a bound actuator acts at once");
    }
    const char* target_name = mjs_getString(actuator->target);
    const std::string target = target_name == nullptr ? "" : target_name;
    // What changes the force after the plant's law (an actuator force range
    // on the joint or tendon, which would clamp behind the backend's reported
    // current, or gravity compensation routed through actuators) is refused.
    const std::string behind =
        "; the force a bound actuator applies is the motor's law alone";
    if (actuator->trntype == mjTRN_JOINT) {
      mjsElement* target_element =
          mjs_findElement(spec, mjOBJ_JOINT, target.c_str());
      if (const mjsJoint* joint =
              target_element ? mjs_asJoint(target_element) : nullptr) {
        if (joint->type != mjJNT_HINGE && joint->type != mjJNT_SLIDE) {
          Refuse(where + "drives joint '" + target +
                 "', which is neither a hinge nor a slide");
        }
        if (IsLimited(joint->actfrclimited, joint->actfrcrange)) {
          Refuse(where + "drives joint '" + target +
                 "', which has an actuatorfrcrange" + behind);
        }
        if (joint->actgravcomp) {
          Refuse(where + "drives joint '" + target +
                 "', which has actuatorgravcomp" + behind);
        }
      }
    } else if (actuator->trntype == mjTRN_TENDON) {
      mjsElement* target_element =
          mjs_findElement(spec, mjOBJ_TENDON, target.c_str());
      if (const mjsTendon* tendon =
              target_element ? mjs_asTendon(target_element) : nullptr;
          tendon != nullptr &&
          IsLimited(tendon->actfrclimited, tendon->actfrcrange)) {
        Refuse(where + "drives tendon '" + target +
               "', which has an actuatorfrcrange" + behind);
      }
    } else {
      Refuse(where +
             "transmission is not a joint or a tendon; a bound actuator "
             "drives a hinge, a slide or a tendon");
    }
  }
}

// H.2: one root body, nothing else of the robot's own in its worldbody, and
// every geom on the field's robot bits or visual. Returns the root.
mjsBody* CheckRobot(mjSpec* robot, const std::string& file) {
  mjsBody* world = mjs_findBody(robot, "world");
  if (world == nullptr) Refuse(file + ": no worldbody");
  for (const mjtObj type : {mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_JOINT, mjOBJ_CAMERA,
                            mjOBJ_LIGHT, mjOBJ_FRAME}) {
    if (mjsElement* own = mjs_firstChild(world, type, 0); own != nullptr) {
      Refuse(file + ": " + Describe(own, type) +
             " is in the worldbody; a robot model's worldbody holds only its "
             "root body (the field is the world)");
    }
  }
  mjsBody* root = nullptr;
  for (mjsElement* body = mjs_firstChild(world, mjOBJ_BODY, 0); body != nullptr;
       body = mjs_nextChild(world, body, 0)) {
    if (root != nullptr) {
      Refuse(file + ": the worldbody holds " +
             Describe(root->element, mjOBJ_BODY) + " and " +
             Describe(body, mjOBJ_BODY) +
             "; a robot model has exactly one root body");
    }
    root = mjs_asBody(body);
  }
  if (root == nullptr) Refuse(file + ": the worldbody holds no body");

  for (mjsElement* element = mjs_firstElement(robot, mjOBJ_GEOM);
       element != nullptr; element = mjs_nextElement(robot, element)) {
    const mjsGeom* geom = mjs_asGeom(element);
    const bool robot_bits = geom->contype == kRobotContype &&
                            geom->conaffinity == kRobotConaffinity;
    const bool visual = geom->contype == 0 && geom->conaffinity == 0;
    if (!robot_bits && !visual) {
      Refuse(
          file + ": " + Describe(element, mjOBJ_GEOM) + " has contype " +
          std::to_string(geom->contype) + " and conaffinity " +
          std::to_string(geom->conaffinity) +
          "; a robot geom collides as (4, 21) or is visual (0, 0), per "
          "the field's collision contract (fix: <default><geom contype=\"4\" "
          "conaffinity=\"21\"/></default>)");
    }
  }

  // MuJoCo 3.17 aligns a free joint with its body's inertial frame only on a
  // body with that one joint and no child body (user_objects.cc,
  // mjCBody::Compile). Aligned, the root's frame would move to its centre of
  // mass and turn to its principal axes, and the chassis reported from it.
  mjsElement* joint = mjs_firstChild(root, mjOBJ_JOINT, 0);
  const bool single_free = joint != nullptr &&
                           mjs_nextChild(root, joint, 0) == nullptr &&
                           mjs_asJoint(joint)->type == mjJNT_FREE &&
                           mjs_firstChild(root, mjOBJ_BODY, 0) == nullptr;
  if (single_free) {
    const mjtAlignFree align = mjs_asJoint(joint)->align;
    if (align == mjALIGNFREE_TRUE ||
        (align == mjALIGNFREE_AUTO && robot->compiler.alignfree)) {
      Refuse(file + ": " + Describe(joint, mjOBJ_JOINT) +
             " would be aligned with the root's centre of mass (align / "
             "alignfree), which moves and turns the reported chassis frame "
             "away from the model's origin; set align=\"false\"");
    }
  }
  return root;
}

constexpr std::array<mjtObj, 24> kNamedTypes = {
    mjOBJ_BODY,     mjOBJ_JOINT,   mjOBJ_GEOM,     mjOBJ_SITE,   mjOBJ_CAMERA,
    mjOBJ_LIGHT,    mjOBJ_FRAME,   mjOBJ_FLEX,     mjOBJ_MESH,   mjOBJ_SKIN,
    mjOBJ_HFIELD,   mjOBJ_TEXTURE, mjOBJ_MATERIAL, mjOBJ_PAIR,   mjOBJ_EXCLUDE,
    mjOBJ_EQUALITY, mjOBJ_TENDON,  mjOBJ_ACTUATOR, mjOBJ_SENSOR, mjOBJ_NUMERIC,
    mjOBJ_TEXT,     mjOBJ_TUPLE,   mjOBJ_KEY,      mjOBJ_PLUGIN,
};

// H.3: attached with no prefix, a robot name equal to a field name of any
// type is refused here, naming both (MuJoCo refuses only one of the same
// type, at compile).
void CheckNames(mjSpec* field, const std::string& field_file, mjSpec* robot,
                const std::string& robot_file) {
  std::unordered_map<std::string, mjtObj> field_names;
  for (const mjtObj type : kNamedTypes) {
    for (mjsElement* element = mjs_firstElement(field, type);
         element != nullptr; element = mjs_nextElement(field, element)) {
      std::string name = NameOf(element);
      if (!name.empty() && name != "world") {
        field_names.emplace(std::move(name), type);
      }
    }
  }
  for (const mjtObj type : kNamedTypes) {
    for (mjsElement* element = mjs_firstElement(robot, type);
         element != nullptr; element = mjs_nextElement(robot, element)) {
      const std::string name = NameOf(element);
      if (name.empty() || name == "world") continue;
      if (const auto it = field_names.find(name); it != field_names.end()) {
        Refuse(robot_file + ": " + TypeName(type) + " '" + name +
               "' has the name of " + field_file + "'s " +
               TypeName(it->second) +
               "; robot and field names are not prefixed, so they must "
               "differ");
      }
    }
  }
}

std::string JointOrTendon(const mjModel* m, int actuator) {
  if (actuator < 0 || actuator >= m->nactuator) return "joint ''";
  const int id = *At(m->actuator_trnid, 2, actuator);
  const bool tendon = m->actuator_trntype[actuator] == mjTRN_TENDON;
  const char* name = nullptr;
  if (id >= 0 && id < (tendon ? m->ntendon : m->njnt)) {
    name = mj_id2name(m, tendon ? mjOBJ_TENDON : mjOBJ_JOINT, id);
  }
  return std::string(tendon ? "tendon '" : "joint '") +
         (name == nullptr ? "" : name) + "'";
}

// Elements of `type` in `spec`, the world body included for mjOBJ_BODY.
int CountElements(mjSpec* spec, mjtObj type) {
  int count = 0;
  for (mjsElement* element = mjs_firstElement(spec, type); element != nullptr;
       element = mjs_nextElement(spec, element)) {
    ++count;
  }
  return count;
}

// The joint whose qpos block holds `address` (joints are numbered in qpos
// order), or -1.
int JointOfQpos(const mjModel* m, int address) {
  if (address < 0 || address >= m->nq) return -1;
  int joint = -1;
  for (int j = 0; j < m->njnt && m->jnt_qposadr[j] <= address; ++j) {
    joint = j;
  }
  return joint;
}

// MuJoCo's log handler before InstallMujocoProcessHandlers replaced it.
std::atomic<mjfLogHandler> previous_log_handler{nullptr};

// Errors end the process naming the plant (MuJoCo requires an error handler
// not to return); the warning every MakePlant raises by design is dropped;
// everything else goes to MuJoCo's own handler, set to the console only.
void GatewayLogHandler(const mjLogMessage* message) {
  if (message == nullptr) return;
  if (message->level == mjLOG_ERROR) {
    std::fprintf(stderr, "mujoco plant: MuJoCo error%s%s: %s\n",
                 message->func != nullptr ? " in " : "",
                 message->func != nullptr ? message->func : "",
                 message->subject);
    std::fflush(stderr);
    std::exit(1);
  }
  if (message->level == mjLOG_WARNING &&
      std::string_view(message->subject).find(kEmptyPrefixWarning) !=
          std::string_view::npos) {
    return;
  }
  if (const mjfLogHandler previous =
          previous_log_handler.load(std::memory_order_acquire);
      previous != nullptr) {
    previous(message);
  }
}

const char* WarningName(int warning) {
  switch (warning) {
    case mjWARN_INERTIA:
      return "mjWARN_INERTIA";
    case mjWARN_CONTACTFULL:
      return "mjWARN_CONTACTFULL";
    case mjWARN_CNSTRFULL:
      return "mjWARN_CNSTRFULL";
    case mjWARN_BADQPOS:
      return "mjWARN_BADQPOS";
    case mjWARN_BADQVEL:
      return "mjWARN_BADQVEL";
    case mjWARN_BADQACC:
      return "mjWARN_BADQACC";
    case mjWARN_BADCTRL:
      return "mjWARN_BADCTRL";
    default:
      return "mjWARN_?";
  }
}

}  // namespace

static_assert(mjNWARNING == 7,
              "MujocoPlant::warnings_ holds one count per mjtWarning");

void InstallMujocoProcessHandlers() {
  mjLogConfig config = mju_getLogConfig();
  config.logto_console = 1;
  config.logto_file = 0;
  mju_setLogConfig(config);
  const mjfLogHandler previous = mju_setLogHandler(GatewayLogHandler);
  if (previous != GatewayLogHandler) {
    previous_log_handler.store(previous, std::memory_order_release);
  }
}

void MujocoPlant::ModelDeleter::operator()(mjModel_* model) const {
  mj_deleteModel(model);
}
void MujocoPlant::DataDeleter::operator()(mjData_* data) const {
  mj_deleteData(data);
}

MujocoPlant::~MujocoPlant() = default;

std::unique_ptr<MujocoPlant> MakePlant(const PlantModel& model,
                                       std::span<const PlantMotor> motors) {
  const std::string& robot_file = model.robot_xml;
  const std::string field_file = model.field_xml.empty()
                                     ? std::string("the flat carpet")
                                     : model.field_xml;
  if (!std::isfinite(model.start_x_m) || !std::isfinite(model.start_y_m) ||
      !std::isfinite(model.start_yaw_rad)) {
    Refuse(robot_file + ": start_pose coordinates and yaw must be finite");
  }
  ValidatePerturbations(model.perturbations, robot_file);
  SpecPtr world =
      model.field_xml.empty() ? FlatCarpet() : Parse(model.field_xml, "field");
  SpecPtr robot = Parse(robot_file, "robot");

  mjsBody* robot_root = CheckRobot(robot.get(), robot_file);
  CheckActuators(world.get(), field_file, motors);
  CheckActuators(robot.get(), robot_file, motors);
  CheckNames(world.get(), field_file, robot.get(), robot_file);

  // A robot model is self-contained: it compiles on its own and names no
  // field element, so one model runs on every field and on the flat carpet.
  // Compiling it alone also catches what mjs_attach would drop without an
  // error, a robot element whose reference does not resolve (a misspelt
  // joint, tendon or site), with MuJoCo naming the reference; below, every
  // element it holds must arrive in the world. (A second parse: mj_copySpec
  // drops such an element too.) Its compile warnings print here; some (a
  // deprecated <compiler> or <statistic> attribute) only here, since attach
  // drops those settings, so they are not silenced.
  std::unique_ptr<mjModel, MujocoPlant::ModelDeleter> alone_compiled;
  int alone_root_id = -1;
  {
    SpecPtr alone = Parse(robot_file, "robot");
    mjsBody* alone_world = mjs_findBody(alone.get(), "world");
    mjsElement* alone_root = alone_world != nullptr
                                 ? mjs_firstChild(alone_world, mjOBJ_BODY, 0)
                                 : nullptr;
    alone_compiled.reset(mj_compile(alone.get(), nullptr));
    if (!alone_compiled) {
      Refuse(robot_file +
             ": a robot model is self-contained (it compiles on its own and "
             "names no field element, so it runs on every field and on the "
             "flat carpet), and this one does not compile alone: " +
             mjs_getError(alone.get()));
    }
    if (alone_root != nullptr) alone_root_id = mjs_getId(alone_root);
  }
  ApplyPerturbations(robot.get(), robot_root, alone_compiled.get(),
                     alone_root_id, model.perturbations, robot_file);
  alone_compiled.reset();
  std::array<int, kNamedTypes.size()> expected{};
  for (std::size_t t = 0; t < kNamedTypes.size(); ++t) {
    expected[t] = CountElements(world.get(), kNamedTypes[t]) +
                  CountElements(robot.get(), kNamedTypes[t]);
  }

  // H.4: the root body on a frame at the start pose; its own pos and quat
  // compose after the frame. A deep copy, so the robot spec can go.
  mjs_setDeepCopy(world.get(), 1);
  mjsBody* world_body = mjs_findBody(world.get(), "world");
  if (world_body == nullptr) Refuse(field_file + ": no worldbody");
  mjsFrame* frame = mjs_addFrame(world_body, nullptr);
  if (frame == nullptr) {
    Refuse(robot_file + ": could not add start-pose frame on " + field_file);
  }
  frame->pos[0] = model.start_x_m;
  frame->pos[1] = model.start_y_m;
  frame->pos[2] = 0.0;
  frame->quat[0] = std::cos(model.start_yaw_rad / 2.0);
  frame->quat[1] = 0.0;
  frame->quat[2] = 0.0;
  frame->quat[3] = std::sin(model.start_yaw_rad / 2.0);
  mjsElement* attached =
      mjs_attach(frame->element, robot_root->element, "", "");
  if (attached == nullptr) {
    Refuse(robot_file + ": attaching to " + field_file + ": " +
           mjs_getError(world.get()));
  }
  for (std::size_t t = 0; t < kNamedTypes.size(); ++t) {
    // The robot's world body stays behind; the start-pose frame is new.
    const int arrived = CountElements(world.get(), kNamedTypes[t]) +
                        (kNamedTypes[t] == mjOBJ_BODY ? 1 : 0) -
                        (kNamedTypes[t] == mjOBJ_FRAME ? 1 : 0);
    if (arrived != expected[t]) {
      Refuse(robot_file + ": the attached model has " +
             std::to_string(expected[t] - arrived) + " fewer " +
             TypeName(kNamedTypes[t]) +
             " element(s) than the robot file: MuJoCo dropped them when "
             "attaching");
    }
  }
  robot.reset();

  // H.5 and A: every actuator (all bind a motor) becomes gain·ctrl +
  // bias₂·velocity, force-limited, with the motor's no-load drag G²·b_m as
  // its own damping. The gain, bias and limits are written per Step; until
  // the first, they are zero.
  std::unique_ptr<MujocoPlant> plant(new MujocoPlant());
  for (mjsElement* element = mjs_firstElement(world.get(), mjOBJ_ACTUATOR);
       element != nullptr; element = mjs_nextElement(world.get(), element)) {
    mjsActuator* actuator = mjs_asActuator(element);
    const PlantMotor* motor = FindMotor(motors, NameOf(element));
    if (actuator == nullptr || motor == nullptr) {
      Refuse(robot_file + ": " + Describe(element, mjOBJ_ACTUATOR) +
             ": actuator has no matching configured motor after attach");
    }
    const double gear = motor->gear;
    actuator->gaintype = mjGAIN_FIXED;
    actuator->biastype = mjBIAS_AFFINE;
    actuator->dyntype = mjDYN_NONE;
    std::fill(std::begin(actuator->gainprm), std::end(actuator->gainprm), 0.0);
    std::fill(std::begin(actuator->biasprm), std::end(actuator->biasprm), 0.0);
    actuator->ctrllimited = mjLIMITED_FALSE;
    actuator->forcelimited = mjLIMITED_TRUE;
    actuator->forcerange[0] = -1.0;
    actuator->forcerange[1] = 1.0;
    actuator->damping[0] += gear * gear * motor->no_load_damping_nm_per_radps;
    MujocoPlant::Actuator entry;
    entry.motor = NameOf(element);
    entry.gear = gear;
    entry.no_load_damping_nm_per_radps = motor->no_load_damping_nm_per_radps;
    plant->actuators_.push_back(std::move(entry));
  }

  ApplyOptionTable(world.get(), model.sleeping);
  plant->model_.reset(mj_compile(world.get(), nullptr));
  if (!plant->model_) {
    Refuse("compiling " + robot_file + " on " + field_file + ": " +
           mjs_getError(world.get()));
  }
  plant->root_body_ = mjs_getId(attached);
  world.reset();
  if (plant->root_body_ <= 0 || plant->root_body_ >= plant->model_->nbody) {
    Refuse(robot_file + ": compiled root body id is out of range");
  }
  // No robot tree sleeps. MuJoCo keeps an actuated tree awake on its own
  // (compile resolves its policy to mjSLEEP_AUTO_NEVER), but not a robot
  // tree with no actuator (a passive mechanism, a model whose motors are all
  // analytic), and a sleeping tree reports a frozen pose and zero velocity
  // to the chassis, the rotors and the sensors until something wakes it.
  // MuJoCo reads the policy each step (engine_sleep.c, treeCanSleep), and
  // only mj_setConst, never called here, resolves a policy again. Every
  // robot body is in the root's subtree.
  {
    mjModel* model_out = plant->model_.get();
    for (int body = 1; body < model_out->nbody; ++body) {
      const int tree = model_out->body_treeid[body];
      if (model_out->body_rootid[body] == plant->root_body_ && tree >= 0 &&
          tree < model_out->ntree) {
        model_out->tree_sleep_policy[tree] = mjSLEEP_NEVER;
      }
    }
  }
  const mjModel* m = plant->model_.get();

  plant->data_.reset(mj_makeData(m));
  if (!plant->data_) {
    Refuse("compiling " + robot_file + ": mj_makeData failed (arena of " +
           std::to_string(kArenaBytes) + " bytes)");
  }
  if (!std::isfinite(m->opt.timestep) || !(m->opt.timestep > 0.0)) {
    Refuse("compiling " + robot_file + ": compiled timestep is not positive");
  }
  const long long raw_step_us = std::llround(m->opt.timestep * 1e6);
  if (raw_step_us <= 0 || raw_step_us % 2 != 0 ||
      raw_step_us > std::numeric_limits<uint32_t>::max()) {
    Refuse("compiling " + robot_file +
           ": compiled timestep must be an even positive number of "
           "microseconds");
  }
  plant->step_us_ = static_cast<uint32_t>(raw_step_us);

  for (MujocoPlant::Actuator& actuator : plant->actuators_) {
    actuator.id = mj_name2id(m, mjOBJ_ACTUATOR, actuator.motor.c_str());
    if (actuator.id < 0 || actuator.id >= m->nactuator) {
      Refuse(robot_file + ": compiled actuator '" + actuator.motor +
             "' is missing or out of range");
    }
    actuator.ctrl = m->actuator_ctrladr[actuator.id];
    actuator.output = m->actuator_outadr[actuator.id];
    if (actuator.ctrl < 0 || actuator.ctrl >= m->nu || actuator.output < 0 ||
        actuator.output >= m->nout) {
      Refuse(robot_file + ": compiled actuator '" + actuator.motor +
             "' has an out-of-range control or output index");
    }
    actuator.target = JointOrTendon(m, actuator.id);
  }
  const int root = plant->root_body_;
  const int root_jnt = m->body_jntadr[root];
  plant->root_free_ = m->body_jntnum[root] > 0 && root_jnt >= 0 &&
                      root_jnt < m->njnt && m->jnt_type[root_jnt] == mjJNT_FREE;

  mjData* d = plant->data_.get();
  mj_forward(m, d);
  // Each actuator's inertia in its own coordinate at the reference pose,
  // 1/(moment·M⁻¹·moment) (as MuJoCo's dampratio uses; actuator_acc0 is
  // |M⁻¹·moment|, not an inertia): mechanism kg·m², armature included.
  const int nv = static_cast<int>(m->nv);
  std::vector<mjtNum> moment(nv > 0 ? static_cast<std::size_t>(nv) : 0);
  std::vector<mjtNum> solved(moment.size());
  for (MujocoPlant::Actuator& actuator : plant->actuators_) {
    if (nv <= 0) {
      actuator.inertia_kg_m2 = std::numeric_limits<double>::quiet_NaN();
      continue;
    }
    const int out = actuator.output;
    mju_sparse2dense(moment.data(), d->actuator_moment, 1, nv,
                     d->moment_rownnz + out, d->moment_rowadr + out,
                     d->moment_colind);
    mj_solveM(m, d, solved.data(), moment.data(), 1);
    const double weight = mju_dot(moment.data(), solved.data(), nv);
    // No moment at the reference pose (a tendon across its sled's travel,
    // say): the inertia there is unknown, not zero.
    actuator.inertia_kg_m2 = std::isfinite(weight) && weight > 0.0
                                 ? 1.0 / weight
                                 : std::numeric_limits<double>::quiet_NaN();
  }
  for (std::size_t w = 0; w < plant->warnings_.size(); ++w) {
    plant->warnings_[w] = d->warning[w].number;
  }
  // Discover swerve modules in deterministic body order (up to
  // kMaxWheelModules), recording their chassis-local wheel center at the
  // initial reference pose.
  {
    const mjtNum* root_pos = At(d->xpos, 3, root);
    const mjtNum* root_mat = At(d->xmat, 9, root);
    for (int b = 1; b < m->nbody && plant->wheels_.size() < kMaxWheelModules;
         ++b) {
      if (m->body_parentid[b] != root || m->body_jntnum[b] != 1) continue;
      const int steer_jnt = m->body_jntadr[b];
      if (steer_jnt < 0 || steer_jnt >= m->njnt ||
          m->jnt_type[steer_jnt] != mjJNT_HINGE) {
        continue;
      }
      const mjtNum* steer_axis = At(m->jnt_axis, 3, steer_jnt);
      if (!IsUnitZAxis(steer_axis)) continue;
      for (int wb = 1;
           wb < m->nbody && plant->wheels_.size() < kMaxWheelModules; ++wb) {
        if (m->body_parentid[wb] != b || m->body_jntnum[wb] != 1) continue;
        const int drive_jnt = m->body_jntadr[wb];
        if (drive_jnt < 0 || drive_jnt >= m->njnt ||
            m->jnt_type[drive_jnt] != mjJNT_HINGE) {
          continue;
        }
        const mjtNum* drive_axis = At(m->jnt_axis, 3, drive_jnt);
        if (!IsHorizontalAxis(drive_axis)) continue;
        int wheel_geom = -1;
        const int g_start = m->body_geomadr[wb];
        const int g_end = g_start + m->body_geomnum[wb];
        for (int g = g_start; g < g_end && g < m->ngeom; ++g) {
          if (g < 0) continue;
          if (m->geom_type[g] == mjGEOM_SPHERE && m->geom_contype[g] != 0 &&
              At(m->geom_size, 3, g)[0] > 0.0) {
            wheel_geom = g;
            break;
          }
        }
        if (wheel_geom < 0) continue;
        const int steer_qpos = m->jnt_qposadr[steer_jnt];
        const int drive_dof = m->jnt_dofadr[drive_jnt];
        if (steer_qpos < 0 || steer_qpos >= m->nq || drive_dof < 0 ||
            drive_dof >= m->nv) {
          continue;
        }
        MujocoPlant::SwerveWheel sw;
        const char* raw_name = mj_id2name(m, mjOBJ_BODY, b);
        if (raw_name != nullptr && raw_name[0] != '\0') {
          sw.name = raw_name;
          constexpr std::string_view kSuffix = "_module";
          if (sw.name.size() > kSuffix.size() && sw.name.ends_with(kSuffix)) {
            sw.name.resize(sw.name.size() - kSuffix.size());
          }
        } else {
          sw.name = "wheel_" + std::to_string(plant->wheels_.size());
        }
        sw.steer_body = b;
        sw.steer_qpos_adr = steer_qpos;
        sw.wheel_body = wb;
        sw.drive_dof_adr = drive_dof;
        sw.wheel_geom = wheel_geom;
        sw.radius_m = At(m->geom_size, 3, wheel_geom)[0];
        const mjtNum* wpos = At(d->geom_xpos, 3, wheel_geom);
        const std::array<mjtNum, 3> delta = {wpos[0] - root_pos[0],
                                             wpos[1] - root_pos[1],
                                             wpos[2] - root_pos[2]};
        // Transform world delta into root_body local frame: R^T * delta.
        sw.mount_pos_m = {
            root_mat[0] * delta[0] + root_mat[3] * delta[1] +
                root_mat[6] * delta[2],
            root_mat[1] * delta[0] + root_mat[4] * delta[1] +
                root_mat[7] * delta[2],
            root_mat[2] * delta[0] + root_mat[5] * delta[1] +
                root_mat[8] * delta[2],
        };
        plant->wheels_.push_back(std::move(sw));
        break;
      }
    }
  }
  // The heading starts at the start pose's turn, not at atan2's branch.
  plant->raw_yaw_rad_ = Yaw(At(d->xquat, 4, root));
  plant->chassis_.yaw_rad =
      model.start_yaw_rad +
      std::remainder(plant->raw_yaw_rad_ - model.start_yaw_rad, kTwoPi);
  plant->Refresh();
  return plant;
}

bool MujocoPlant::Bind(std::span<const hardware::sim::PlantMotor> motors,
                       std::span<const hardware::sim::PlantInput> inputs,
                       std::span<bool> owned, hardware::ConfigError& error) {
  const mjModel* m = model_.get();
  auto refuse = [&error](std::string device, std::string operation,
                         std::string message) {
    error = hardware::ConfigError{};
    error.device_name = std::move(device);
    error.operation = std::move(operation);
    error.message = std::move(message);
    return false;
  };
  if (failed_) {
    return refuse("", "bind_mujoco_plant",
                  "the plant failed: " + std::string(failure()));
  }
  if (in_hook_) {
    return refuse("", "bind_mujoco_plant",
                  "reentrant Bind called from a world rule");
  }
  if (owned.size() != motors.size()) {
    return refuse("", "bind_mujoco_plant",
                  "owned has " + std::to_string(owned.size()) +
                      " entries for " + std::to_string(motors.size()) +
                      " motors");
  }

  std::vector<Bound> bound;
  for (std::size_t a = 0; a < actuators_.size(); ++a) {
    const Actuator& actuator = actuators_[a];
    std::size_t index = motors.size();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (motors[i].name != actuator.motor) continue;
      if (index != motors.size()) {
        return refuse(actuator.motor, "bind_mujoco_actuator",
                      "more than one motor is named '" + actuator.motor + "'");
      }
      index = i;
    }
    if (index == motors.size()) {
      return refuse(actuator.motor, "bind_mujoco_actuator",
                    "actuator '" + actuator.motor +
                        "' of the model names no motor of this config");
    }
    const PlantMotor& motor = motors[index];
    // Exact: the wire carries the ratios as doubles, and both ends compute
    // the gear and the motor type's damping the same way.
    if (motor.gear != actuator.gear ||
        motor.no_load_damping_nm_per_radps !=
            actuator.no_load_damping_nm_per_radps) {
      return refuse(actuator.motor, "bind_mujoco_actuator",
                    "gear or motor type differs from the config the model "
                    "was compiled with (its damping G^2*b_m is compiled in); "
                    "restart the gateway with this config");
    }
    if (!std::isfinite(motor.resistance_ohm) || !(motor.resistance_ohm > 0.0)) {
      return refuse(actuator.motor, "bind_mujoco_actuator",
                    "motor winding resistance must be finite and positive");
    }
    if (!std::isfinite(motor.torque_constant_nm_per_a) ||
        motor.torque_constant_nm_per_a < 0.0) {
      return refuse(actuator.motor, "bind_mujoco_actuator",
                    "motor torque constant must be finite and non-negative");
    }
    if (!std::isfinite(motor.back_emf_v_per_radps) ||
        motor.back_emf_v_per_radps < 0.0) {
      return refuse(actuator.motor, "bind_mujoco_actuator",
                    "motor back-EMF constant must be finite and non-negative");
    }
    Bound entry;
    entry.motor = index;
    entry.actuator = &actuator;
    entry.gear = motor.gear;
    entry.torque_constant_nm_per_a = motor.torque_constant_nm_per_a;
    entry.back_emf_v_per_radps = motor.back_emf_v_per_radps;
    entry.resistance_ohm = motor.resistance_ohm;
    bound.push_back(entry);
  }

  std::vector<Input> bound_inputs;
  for (const hardware::sim::PlantInput& input : inputs) {
    const std::string sensor(input.sensor);
    const std::string device(input.input);
    const int id = mj_name2id(m, mjOBJ_SENSOR, sensor.c_str());
    if (id < 0 || id >= m->nsensor) {
      return refuse(device, "bind_world_input",
                    "the model has no sensor '" + sensor + "'");
    }
    Input entry;
    entry.address = m->sensor_adr[id];
    if (entry.address < 0 || entry.address >= m->nsensordata ||
        m->sensor_dim[id] < 1) {
      return refuse(device, "bind_world_input",
                    "sensor '" + sensor + "' has an out-of-range data address");
    }
    if (m->sensor_type[id] == mjSENS_RANGEFINDER) {
      entry.rangefinder = true;
      entry.cutoff = m->sensor_cutoff[id];
      if (m->sensor_objtype[id] != mjOBJ_SITE || m->sensor_dim[id] != 1) {
        return refuse(device, "bind_world_input",
                      "rangefinder '" + sensor +
                          "' is not one ray from a site measuring dist");
      }
      if (!std::isfinite(entry.cutoff) || !(entry.cutoff > 0.0)) {
        return refuse(device, "bind_world_input",
                      "rangefinder '" + sensor +
                          "' has no finite positive cutoff; it reads closed "
                          "while it sees a surface nearer than its cutoff");
      }
    } else if (m->sensor_type[id] != mjSENS_TOUCH) {
      return refuse(device, "bind_world_input",
                    "sensor '" + sensor +
                        "' is neither a rangefinder nor a touch sensor");
    }
    bound_inputs.push_back(entry);
  }

  // The table: one line per motor, then the light-inertia warnings (Q4).
  std::vector<Binding> bindings;
  std::ostringstream table;
  table << "mujoco binding (step " << step_us_ << " us)\n";
  std::ostringstream warnings;
  const double h = m->opt.timestep;
  for (std::size_t i = 0; i < motors.size(); ++i) {
    const auto it =
        std::find_if(bound.begin(), bound.end(),
                     [i](const Bound& entry) { return entry.motor == i; });
    table << "  " << motors[i].name;
    if (it == bound.end()) {
      table << ": unbound, analytic\n";
      continue;
    }
    const Actuator& actuator = *it->actuator;
    const double j_act = actuator.inertia_kg_m2;
    const double j_rotor = j_act / (it->gear * it->gear);
    table << ": actuator '" << actuator.motor << "' on " << actuator.target
          << ", G " << it->gear;
    if (std::isnan(j_act)) {
      table << ", J_act and J_rotor unknown at the reference pose (no "
               "moment there)\n";
    } else {
      table << ", J_act " << j_act << " kg*m^2, J_rotor " << j_rotor
            << " kg*m^2\n";
    }
    const double b_em = it->torque_constant_nm_per_a *
                        it->back_emf_v_per_radps / it->resistance_ohm;
    const double light = h * b_em / 2.0;
    bindings.push_back(
        Binding{.motor = i,
                .inertia_kg_m2 = j_act,
                .rotor_inertia_kg_m2 = j_rotor,
                .light = !std::isnan(j_rotor) && j_rotor < light});
    if (bindings.back().light) {
      warnings << "  warning: " << motors[i].name << "'s rotor-side inertia "
               << j_rotor << " kg*m^2 is below h*b_em/2 = " << light
               << " kg*m^2: its transients are wrong; add the rotor's "
                  "armature to its actuator\n";
    }
  }

  // Commit.
  std::fill(owned.begin(), owned.end(), false);
  for (const Bound& entry : bound) owned[entry.motor] = true;
  bound_ = std::move(bound);
  inputs_ = std::move(bound_inputs);
  rotors_.assign(motors.size(), hardware::sim::PlantRotor{});
  overspeed_.assign(bound_.size(), false);
  binding_table_ = table.str() + warnings.str();
  bindings_ = std::move(bindings);
  Refresh();
  for (std::size_t b = 0; b < bound_.size(); ++b) {
    overspeed_[b] = std::fabs(rotors_[bound_[b].motor].velocity_rps) >
                    hardware::Gateway::kMaxRotorRps;
  }
  return true;
}

bool MujocoPlant::Step(int steps,
                       std::span<const hardware::sim::PlantDrive> drives) {
  if (failed_) return false;
  if (in_hook_) {
    Fail("reentrant Step from a world rule");
    return false;
  }
  mjModel* m = model_.get();
  mjData* d = data_.get();
  if (steps < 0 || drives.size() < rotors_.size()) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: Step(%d) with %zu drives for %zu motors",
                  steps, drives.size(), rotors_.size());
    failed_ = true;
    return false;
  }

  // Validate every bound motor's drive before writing into mjModel/mjData.
  // -inf/+inf are the open torque limits; NaN, inverted bounds, min = +inf,
  // max = -inf, and any non-finite voltage are refused.
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantDrive& drive = drives[entry.motor];
    const bool bad_volts = !std::isfinite(drive.volts);
    const bool bad_bounds =
        std::isnan(drive.min_torque_nm) || std::isnan(drive.max_torque_nm) ||
        drive.min_torque_nm > drive.max_torque_nm ||
        drive.min_torque_nm == std::numeric_limits<double>::infinity() ||
        drive.max_torque_nm == -std::numeric_limits<double>::infinity();
    if (bad_volts || bad_bounds) {
      std::snprintf(
          failure_.data(), failure_.size(),
          "mujoco plant: invalid drive for actuator '%s' at plant time %.4f s "
          "(volts=%g, torque=[%g, %g])",
          entry.actuator->motor.c_str(), d->time, drive.volts,
          drive.min_torque_nm, drive.max_torque_nm);
      failed_ = true;
      return false;
    }
  }
  if (steps == 0) return true;

  // A: the torque law of PlantDrive, in mechanism units (actuator length is
  // mechanism radians, so rotor speed is G times its velocity):
  //   force = G·k_t/R·volts − G²·k_t·k_e/R·v, clamped to G·[min, max],
  // with the passive G²·b_m·v compiled into the actuator's damping.
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantDrive& drive = drives[entry.motor];
    const Actuator& actuator = *entry.actuator;
    const double g = entry.gear;
    const double kt_over_r =
        entry.torque_constant_nm_per_a / entry.resistance_ohm;
    d->ctrl[actuator.ctrl] = drive.volts;
    mjtNum* gain = At(m->actuator_gainprm, mjNGAIN, actuator.id);
    mjtNum* bias = At(m->actuator_biasprm, mjNBIAS, actuator.id);
    gain[0] = g * kt_over_r;
    bias[0] = 0.0;
    bias[1] = 0.0;
    bias[2] =
        drive.back_emf ? -g * g * kt_over_r * entry.back_emf_v_per_radps : 0.0;
    mjtNum* range = At(m->actuator_forcerange, 2, actuator.id);
    range[0] = g * drive.min_torque_nm;
    range[1] = g * drive.max_torque_nm;
  }

  for (int step = 0; step < steps; ++step) {
    mj_step(m, d);
    ++steps_;
    for (const int warning : kFatalWarnings) {
      if (d->warning[warning].number != warnings_[warning]) {
        Fail(warning, d->warning[warning].lastinfo);
        return false;
      }
    }
    if (rules_.empty()) continue;
    // mj_step leaves the kinematics at the step's start; the rules read them
    // at its end (world_rules.h). Positions and velocities, no more: not
    // mj_forward, whose collision and constraint stages cost a step's worth.
    mj_kinematics(m, d);
    mj_comPos(m, d);
    mj_comVel(m, d);
    // A rule must not throw; one that does fails the plant like one that
    // returns false (no cost while none throws).
    try {
      ScopedHook guard(in_hook_);
      for (WorldRules* rules : rules_) {
        if (!rules->AfterStep(*m, *d, steps_, match_input_)) {
          Fail(rules->failure());
          return false;
        }
        if (failed_) return false;
      }
    } catch (const std::exception& error) {
      Fail(error.what());
      return false;
    } catch (...) {
      Fail("a world rule threw something that is not a std::exception");
      return false;
    }
    // A rule may write qpos/qvel; check them immediately so non-finite or
    // runaway values fail this step instead of leaking into rotor()/chassis().
    mj_checkPos(m, d);
    mj_checkVel(m, d);
    for (const int warning : kFatalWarnings) {
      if (d->warning[warning].number != warnings_[warning]) {
        Fail(warning, d->warning[warning].lastinfo);
        return false;
      }
    }
  }
  Refresh();
  for (const Bound& entry : bound_) {
    const hardware::sim::PlantRotor& r = rotors_[entry.motor];
    if (!std::isfinite(r.position_rot) || !std::isfinite(r.velocity_rps)) {
      std::snprintf(failure_.data(), failure_.size(),
                    "mujoco plant: non-finite rotor state for actuator '%s' at "
                    "plant time %.4f s",
                    entry.actuator->motor.c_str(), d->time);
      failed_ = true;
      return false;
    }
  }
  if (root_free_ &&
      (!std::isfinite(chassis_.x_m) || !std::isfinite(chassis_.y_m) ||
       !std::isfinite(chassis_.z_m) || !std::isfinite(chassis_.roll_rad) ||
       !std::isfinite(chassis_.pitch_rad) || !std::isfinite(chassis_.yaw_rad) ||
       !std::isfinite(chassis_.vx_mps) || !std::isfinite(chassis_.vy_mps) ||
       !std::isfinite(chassis_.vz_mps) || !std::isfinite(chassis_.wx_radps) ||
       !std::isfinite(chassis_.wy_radps) || !std::isfinite(chassis_.wz_radps) ||
       !std::isfinite(chassis_.omega_radps))) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: non-finite chassis state at plant time %.4f s",
                  d->time);
    failed_ = true;
    return false;
  }
  for (std::size_t b = 0; b < bound_.size(); ++b) {
    const bool over = std::fabs(rotors_[bound_[b].motor].velocity_rps) >
                      hardware::Gateway::kMaxRotorRps;
    if (over && !overspeed_[b]) ++overspeed_excursions_;
    overspeed_[b] = over;
  }
  return true;
}

void MujocoPlant::Fail(int warning, int info) {
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  const char* element = nullptr;
  const char* kind = "";
  if (warning == mjWARN_BADQPOS) {
    // Its info is a qpos address, which a free joint (7 of them for 6 dofs)
    // sets apart from a dof.
    if (const int joint = JointOfQpos(m, info); joint >= 0) {
      element = mj_id2name(m, mjOBJ_JOINT, joint);
      kind = "joint";
    }
  } else if (warning == mjWARN_BADQVEL || warning == mjWARN_BADQACC) {
    if (info >= 0 && info < m->nv) {
      const int joint = m->dof_jntid[info];
      if (joint >= 0 && joint < m->njnt) {
        element = mj_id2name(m, mjOBJ_JOINT, joint);
        kind = "joint";
      }
    }
  } else if (warning == mjWARN_BADCTRL) {
    if (info >= 0 && info < m->nu) {
      for (int a = 0; a < m->nactuator; ++a) {
        const int start = m->actuator_ctrladr[a];
        const int count = m->actuator_ctrlnum[a];
        if (info >= start && info < start + count) {
          element = mj_id2name(m, mjOBJ_ACTUATOR, a);
          kind = "actuator";
          break;
        }
      }
    }
  }
  const std::size_t text_info = info < 0 ? 0 : static_cast<std::size_t>(info);
  if (element != nullptr) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco %s at plant time %.4f s (%s '%s'): %s",
                  WarningName(warning), d->time, kind, element,
                  mju_warningText(warning, text_info));
  } else {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco %s at plant time %.4f s: %s", WarningName(warning),
                  d->time, mju_warningText(warning, text_info));
  }
  failed_ = true;
}

void MujocoPlant::Fail(std::string_view text) {
  const char* ptr = text.empty() ? "" : text.data();
  const int len = static_cast<int>(std::min(text.size(), failure_.size()));
  std::snprintf(failure_.data(), failure_.size(),
                "mujoco world rule at plant time %.4f s: %.*s", data_->time,
                len, ptr);
  failed_ = true;
}

void MujocoPlant::AddRules(WorldRules& rules) {
  if (failed_) {
    throw std::logic_error("MujocoPlant::AddRules on a failed plant: " +
                           std::string(failure()));
  }
  if (in_hook_) {
    throw std::logic_error(
        "MujocoPlant::AddRules called reentrantly from a world rule");
  }
  if (steps_ != 0) {
    throw std::logic_error(
        "MujocoPlant::AddRules after the first Step; rules attach before the "
        "world moves");
  }
  if (std::find(rules_.begin(), rules_.end(), &rules) != rules_.end()) {
    throw std::invalid_argument(
        "MujocoPlant::AddRules: this rule is already added; a rule runs once "
        "after each step");
  }
  mjModel* m = model_.get();
  mjData* d = data_.get();
  {
    ScopedHook guard(in_hook_);
    rules.Attach(*m, *d);
  }
  // What Attach placed is the world every reader and the next Attach see,
  // checked as mj_step checks it, so a bad placement is refused here, naming
  // the warning, not blamed on the first Step.
  mj_forward(m, d);
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_checkAcc(m, d);
  for (const int warning : kFatalWarnings) {
    if (d->warning[warning].number != warnings_[warning]) {
      Fail(warning, d->warning[warning].lastinfo);
      throw std::invalid_argument(
          "a world rule's Attach left the world unstable: " +
          std::string(failure()));
    }
  }
  Refresh();
  rules_.push_back(&rules);
}

void MujocoPlant::SetMatchInput(const MatchInput& input) {
  if (failed_) {
    match_input_ = input;
    return;
  }
  if (in_hook_) {
    Fail("reentrant SetMatchInput from a world rule");
    return;
  }
  match_input_ = input;
  // Each rule observes the input now, so what it reports follows the input
  // on a tick whose plant time rounds to no step.
  try {
    ScopedHook guard(in_hook_);
    for (WorldRules* rules : rules_) {
      if (!rules->ObserveMatch(input)) {
        Fail(rules->failure());
        return;
      }
      if (failed_) return;
    }
  } catch (const std::exception& error) {
    Fail(error.what());
  } catch (...) {
    Fail("a world rule threw something that is not a std::exception");
  }
}

void MujocoPlant::Refresh() {
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  // mj_step leaves the derived quantities at the start of its last step;
  // these recompute what the rotors and the chassis read from the new qpos
  // and qvel. The next mj_step recomputes them all before it uses them.
  mj_kinematics(m, d);
  mj_comPos(m, d);
  mj_tendon(m, d);
  mj_transmission(m, d);

  for (const Bound& entry : bound_) {
    const int out = entry.actuator->output;
    double velocity = 0.0;
    const int start = d->moment_rowadr[out];
    for (int k = 0; k < d->moment_rownnz[out]; ++k) {
      velocity +=
          d->actuator_moment[start + k] * d->qvel[d->moment_colind[start + k]];
    }
    hardware::sim::PlantRotor& rotor = rotors_[entry.motor];
    rotor.position_rot = entry.gear *
                         (d->actuator_length[out] - m->actuator_length0[out]) /
                         kTwoPi;
    rotor.velocity_rps = entry.gear * velocity / kTwoPi;
  }

  if (root_free_ || !wheels_.empty()) {
    mj_comVel(m, d);
  }
  if (root_free_) {
    const int root = root_body_;
    std::array<mjtNum, 6> velocity{};
    mj_objectVelocity(m, d, mjOBJ_XBODY, root, velocity.data(), 0);
    const mjtNum* quat = At(d->xquat, 4, root);
    const double raw = Yaw(quat);
    chassis_.yaw_rad += std::remainder(raw - raw_yaw_rad_, kTwoPi);
    raw_yaw_rad_ = raw;
    chassis_.roll_rad = Roll(quat);
    chassis_.pitch_rad = Pitch(quat);
    const mjtNum* position = At(d->xpos, 3, root);
    chassis_.x_m = position[0];
    chassis_.y_m = position[1];
    chassis_.z_m = position[2];
    chassis_.vx_mps = velocity[3];
    chassis_.vy_mps = velocity[4];
    chassis_.vz_mps = velocity[5];
    chassis_.wx_radps = velocity[0];
    chassis_.wy_radps = velocity[1];
    chassis_.wz_radps = velocity[2];
    chassis_.omega_radps = velocity[2];
  }
}

std::size_t MujocoPlant::QueryWheelContacts(
    std::span<WheelContactSample> out) const {
  if (!model_ || !data_ || failed_ || wheels_.empty() || out.empty()) {
    return 0;
  }
  const mjModel* m = model_.get();
  const mjData* d = data_.get();
  const std::size_t count = std::min(out.size(), wheels_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const SwerveWheel& wheel = wheels_[i];
    WheelContactSample sample{};
    sample.steer_rad = static_cast<float>(d->qpos[wheel.steer_qpos_adr]);
    sample.wheel_speed_rps =
        static_cast<float>(d->qvel[wheel.drive_dof_adr] / kTwoPi);
    double total_normal_n = 0.0;
    double weighted_slip = 0.0;
    bool wheel_vel_loaded = false;
    std::array<mjtNum, 6> wheel_vel{};
    for (int c = 0; c < d->ncon; ++c) {
      const mjContact& con = d->contact[c];
      if (con.exclude != 0 || con.efc_address < 0) continue;
      const bool is_g0 = con.geom[0] == wheel.wheel_geom;
      const bool is_g1 = con.geom[1] == wheel.wheel_geom;
      if (!is_g0 && !is_g1) continue;
      std::array<mjtNum, 6> force6{};
      mj_contactForce(m, d, c, force6.data());
      if (!std::isfinite(force6[0]) || !(force6[0] > 0.0)) continue;
      const double fn = force6[0];
      if (!wheel_vel_loaded) {
        mj_objectVelocity(m, d, mjOBJ_XBODY, wheel.wheel_body, wheel_vel.data(),
                          /*flg_local=*/0);
        wheel_vel_loaded = true;
      }
      // Contact normal points from geom[0] toward geom[1], so the lever arm
      // from the sphere wheel center to the contact patch on the wheel surface
      // is +R*n when wheel is geom[0] and -R*n when wheel is geom[1].
      const double sign = is_g0 ? 1.0 : -1.0;
      const std::array<mjtNum, 3> r_wheel = {
          sign * wheel.radius_m * con.frame[0],
          sign * wheel.radius_m * con.frame[1],
          sign * wheel.radius_m * con.frame[2],
      };
      std::array<mjtNum, 3> omega_x_r{};
      Cross3(wheel_vel.data(), r_wheel.data(), omega_x_r.data());
      std::array<mjtNum, 3> v_rel = {
          wheel_vel[3] + omega_x_r[0],
          wheel_vel[4] + omega_x_r[1],
          wheel_vel[5] + omega_x_r[2],
      };
      const int other_geom = is_g0 ? con.geom[1] : con.geom[0];
      const int other_body = (other_geom >= 0 && other_geom < m->ngeom)
                                 ? m->geom_bodyid[other_geom]
                                 : 0;
      if (other_body > 0 && other_body < m->nbody) {
        std::array<mjtNum, 6> other_vel{};
        mj_objectVelocity(m, d, mjOBJ_XBODY, other_body, other_vel.data(),
                          /*flg_local=*/0);
        const mjtNum* other_pos = At(d->xpos, 3, other_body);
        const std::array<mjtNum, 3> r_other = {
            con.pos[0] - other_pos[0],
            con.pos[1] - other_pos[1],
            con.pos[2] - other_pos[2],
        };
        std::array<mjtNum, 3> other_cross{};
        Cross3(other_vel.data(), r_other.data(), other_cross.data());
        for (int k = 0; k < 3; ++k) {
          v_rel[k] -= (other_vel[3 + k] + other_cross[k]);
        }
      }
      const double vt1 = Dot3(v_rel.data(), con.frame + 3);
      const double vt2 = Dot3(v_rel.data(), con.frame + 6);
      const double slip = std::hypot(vt1, vt2);
      total_normal_n += fn;
      if (std::isfinite(slip)) weighted_slip += fn * slip;
    }
    sample.normal_force_n = static_cast<float>(total_normal_n);
    sample.slip_mps = total_normal_n > 0.0
                          ? static_cast<float>(weighted_slip / total_normal_n)
                          : 0.0F;
    out[i] = sample;
  }
  return count;
}

bool MujocoPlant::IsRayClear(const double origin[3], const double target[3],
                             double backing_clearance_m,
                             int ignore_body_id) const {
  if (!model_ || !data_ || failed_ || origin == nullptr || target == nullptr) {
    return false;
  }
  if (!std::isfinite(backing_clearance_m) || backing_clearance_m < 0.0) {
    return false;
  }
  for (int k = 0; k < 3; ++k) {
    if (!std::isfinite(origin[k]) || !std::isfinite(target[k])) return false;
  }
  const double dx = target[0] - origin[0];
  const double dy = target[1] - origin[1];
  const double dz = target[2] - origin[2];
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (!std::isfinite(dist)) return false;
  if (dist <= 1e-9 || dist <= backing_clearance_m) return true;
  const std::array<mjtNum, 3> pnt = {origin[0], origin[1], origin[2]};
  const std::array<mjtNum, 3> unit_dir = {dx / dist, dy / dist, dz / dist};
  // Include groups 0..2 (field structures, pieces, robot); exclude group 3
  // (carpet_robot) and visual groups 4..5.
  constexpr std::array<mjtByte, mjNGROUP> kGeomGroup = {1, 1, 1, 0, 0, 0};
  int geomid = -1;
  const mjtNum hit = mj_ray(model_.get(), data_.get(), pnt.data(),
                            unit_dir.data(), kGeomGroup.data(),
                            /*flg_static=*/1, ignore_body_id, &geomid, nullptr);
  return !(hit >= 0.0 && hit < dist - backing_clearance_m);
}

StaticScene MujocoPlant::ExtractStaticScene() const {
  StaticScene scene;
  if (!model_ || !data_) return scene;
  const mjModel* m = model_.get();
  const mjData* d = data_.get();

  const int centre = mj_name2id(m, mjOBJ_SITE, "field_centre");
  if (centre >= 0 && centre < m->nsite && m->site_bodyid[centre] == 0) {
    const mjtNum* pos = At(m->site_pos, 3, centre);
    if (std::isfinite(pos[0]) && pos[0] > 0.0 && std::isfinite(pos[1]) &&
        pos[1] > 0.0) {
      scene.field_length_m = 2.0 * pos[0];
      scene.field_width_m = 2.0 * pos[1];
      scene.has_field_dimensions = true;
    }
  }

  constexpr std::size_t kMaxSceneGeoms = 1024;
  constexpr std::size_t kMaxNameChars = 256;
  const auto clamp01 = [](double v) {
    if (!std::isfinite(v)) return 0.5;
    return std::clamp(v, 0.0, 1.0);
  };
  for (int g = 0; g < m->ngeom && scene.field_geoms.size() < kMaxSceneGeoms;
       ++g) {
    const int body = m->geom_bodyid[g];
    if (body < 0 || body >= m->nbody) continue;
    if (m->body_rootid[body] == root_body_) continue;
    if (m->body_weldid[body] != 0) continue;
    if ((m->geom_contype[g] & 1) == 0) continue;

    SceneGeom::Kind kind = SceneGeom::Kind::kBox;
    std::array<double, 3> size_m{};
    const mjtNum* gsize = At(m->geom_size, 3, g);
    switch (m->geom_type[g]) {
      case mjGEOM_BOX:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !std::isfinite(gsize[2]) || !(gsize[0] > 0.0) ||
            !(gsize[1] > 0.0) || !(gsize[2] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kBox;
        size_m = {gsize[0], gsize[1], gsize[2]};
        break;
      case mjGEOM_CYLINDER:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !(gsize[0] > 0.0) || !(gsize[1] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kCylinder;
        size_m = {gsize[0], gsize[1], 0.0};
        break;
      case mjGEOM_CAPSULE:
        if (!std::isfinite(gsize[0]) || !std::isfinite(gsize[1]) ||
            !(gsize[0] > 0.0) || !(gsize[1] > 0.0)) {
          continue;
        }
        kind = SceneGeom::Kind::kCapsule;
        size_m = {gsize[0], gsize[1], 0.0};
        break;
      case mjGEOM_SPHERE:
        if (!std::isfinite(gsize[0]) || !(gsize[0] > 0.0)) continue;
        kind = SceneGeom::Kind::kSphere;
        size_m = {gsize[0], 0.0, 0.0};
        break;
      default:
        continue;
    }

    const mjtNum* xpos = At(d->geom_xpos, 3, g);
    const mjtNum* xmat = At(d->geom_xmat, 9, g);
    if (!std::isfinite(xpos[0]) || !std::isfinite(xpos[1]) ||
        !std::isfinite(xpos[2])) {
      continue;
    }
    std::array<mjtNum, 4> quat{1.0, 0.0, 0.0, 0.0};
    mju_mat2Quat(quat.data(), xmat);
    const double qnorm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] +
                                   quat[2] * quat[2] + quat[3] * quat[3]);
    if (!std::isfinite(qnorm) || !(qnorm > 1e-9)) {
      quat = {1.0, 0.0, 0.0, 0.0};
    } else {
      for (mjtNum& qv : quat) qv /= qnorm;
    }

    SceneGeom out;
    const char* raw_name = mj_id2name(m, mjOBJ_GEOM, g);
    out.name = (raw_name != nullptr && raw_name[0] != '\0')
                   ? std::string(raw_name)
                   : "geom_" + std::to_string(g);
    if (out.name.size() > kMaxNameChars) out.name.resize(kMaxNameChars);
    out.kind = kind;
    out.pos_m = {xpos[0], xpos[1], xpos[2]};
    out.quat_wxyz = {quat[0], quat[1], quat[2], quat[3]};
    out.size_m = size_m;
    const int matid = m->geom_matid[g];
    if (matid >= 0 && matid < m->nmat) {
      const float* rgba = At(m->mat_rgba, 4, matid);
      out.rgba = {clamp01(rgba[0]), clamp01(rgba[1]), clamp01(rgba[2]),
                  clamp01(rgba[3])};
    } else {
      const float* rgba = At(m->geom_rgba, 4, g);
      out.rgba = {clamp01(rgba[0]), clamp01(rgba[1]), clamp01(rgba[2]),
                  clamp01(rgba[3])};
    }
    scene.field_geoms.push_back(std::move(out));
  }

  // Extract robot frame/bumper/wheel/module anchors from root_body_ local
  // geoms and discovered swerve wheels.
  struct Aabb {
    bool valid{false};
    std::array<double, 3> lo{};
    std::array<double, 3> hi{};
    void Include(const std::array<double, 3>& center,
                 const std::array<double, 3>& half) {
      for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(center[k]) || !std::isfinite(half[k])) return;
      }
      if (!valid) {
        for (int k = 0; k < 3; ++k) {
          lo[k] = center[k] - half[k];
          hi[k] = center[k] + half[k];
        }
        valid = true;
        return;
      }
      for (int k = 0; k < 3; ++k) {
        lo[k] = std::min(lo[k], center[k] - half[k]);
        hi[k] = std::max(hi[k], center[k] + half[k]);
      }
    }
    std::array<double, 3> Extent() const {
      return {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
    }
  };
  Aabb frame_box;
  Aabb bumper_box;
  Aabb all_box;
  if (root_body_ > 0 && root_body_ < m->nbody) {
    const int g_start = m->body_geomadr[root_body_];
    const int g_end = g_start + m->body_geomnum[root_body_];
    for (int g = g_start; g < g_end && g < m->ngeom; ++g) {
      if (g < 0 || m->geom_contype[g] == 0) continue;
      const mjtNum* gpos = At(m->geom_pos, 3, g);
      const mjtNum* gquat = At(m->geom_quat, 4, g);
      const mjtNum* gsize = At(m->geom_size, 3, g);
      std::array<double, 3> half{};
      if (m->geom_type[g] == mjGEOM_BOX) {
        std::array<mjtNum, 9> rmat{};
        mju_quat2Mat(rmat.data(), gquat);
        for (int r = 0; r < 3; ++r) {
          half[r] = std::fabs(rmat[3 * r + 0]) * gsize[0] +
                    std::fabs(rmat[3 * r + 1]) * gsize[1] +
                    std::fabs(rmat[3 * r + 2]) * gsize[2];
        }
      } else {
        const double rb = m->geom_rbound[g];
        if (!std::isfinite(rb) || !(rb > 0.0)) continue;
        half = {rb, rb, rb};
      }
      const std::array<double, 3> center = {gpos[0], gpos[1], gpos[2]};
      all_box.Include(center, half);
      const char* raw_name = mj_id2name(m, mjOBJ_GEOM, g);
      const std::string_view name = raw_name != nullptr ? raw_name : "";
      if (name.starts_with("bumper_")) {
        bumper_box.Include(center, half);
      } else if (name.starts_with("rail_") || name == "belly") {
        frame_box.Include(center, half);
      }
    }
  }

  if (all_box.valid || !wheels_.empty()) {
    SceneRobot robot;
    const auto ensure_pos = [](std::array<double, 3> v, double min_v) {
      for (double& c : v) {
        if (!std::isfinite(c) || c < min_v) c = min_v;
      }
      return v;
    };
    if (frame_box.valid) {
      robot.frame_m = ensure_pos(frame_box.Extent(), 0.05);
    } else if (all_box.valid) {
      robot.frame_m = ensure_pos(all_box.Extent(), 0.05);
    } else {
      robot.frame_m = {0.6858, 0.6858, 0.12};
    }
    if (bumper_box.valid) {
      robot.bumper_m = ensure_pos(bumper_box.Extent(), 0.05);
      robot.bumper_z_m = 0.5 * (bumper_box.lo[2] + bumper_box.hi[2]);
    } else if (all_box.valid) {
      robot.bumper_m = robot.frame_m;
      robot.bumper_z_m = 0.5 * (all_box.lo[2] + all_box.hi[2]);
    } else {
      robot.bumper_m = {0.85, 0.85, 0.14};
      robot.bumper_z_m = 0.10;
    }
    if (!wheels_.empty()) {
      robot.wheel_radius_m = wheels_.front().radius_m;
      robot.wheel_width_m = 0.038;
      robot.modules.reserve(wheels_.size());
      for (const SwerveWheel& wheel : wheels_) {
        std::string name = wheel.name;
        if (name.size() > kMaxNameChars) name.resize(kMaxNameChars);
        robot.modules.push_back(
            SceneModule{std::move(name), wheel.mount_pos_m});
      }
    }
    scene.robot = std::move(robot);
  }
  return scene;
}

hardware::sim::PlantRotor MujocoPlant::rotor(std::size_t motor) const {
  return motor < rotors_.size() ? rotors_[motor] : hardware::sim::PlantRotor{};
}

std::optional<hardware::sim::PlantChassis> MujocoPlant::chassis() const {
  if (!root_free_) return std::nullopt;
  return chassis_;
}

bool MujocoPlant::input_closed(std::size_t input) const {
  if (input >= inputs_.size()) return false;
  const Input& entry = inputs_[input];
  const double value = data_->sensordata[entry.address];
  if (!std::isfinite(value)) return false;
  return entry.rangefinder ? value >= 0.0 && value < entry.cutoff : value > 0.0;
}

std::string_view MujocoPlant::failure() const {
  return failed_ ? std::string_view(failure_.data()) : std::string_view();
}

}  // namespace talos::simulation::mujoco
