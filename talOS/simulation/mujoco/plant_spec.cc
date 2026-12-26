#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_internal.h"

namespace talos::simulation::mujoco::internal {

namespace {

using hardware::sim::PlantMotor;

// Section E's fixed solver tolerances.
constexpr double kTolerance = 1e-8;
// MuJoCo 3.17's own default (engine_init.c), written so a field's value does
// not win; it matters only with sleeping on.
constexpr double kSleepTolerance = 1e-3;

// The robot-geom collision bits (README.md, "Collision contract"), and a
// visual geom's.
constexpr int kRobotContype = 4;
constexpr int kRobotConaffinity = 21;
// Bits 0-4 are the contract's own. A robot's grip surface answers to the bits
// above them, which a field gives the solids of a piece that only a grip
// touches (a smooth cylinder inside a Coral's ring of boxes, say).
constexpr int kContractBits = 31;
// The bit every piece has, and the piece carpet's.
constexpr int kPieceContype = 2;
constexpr int kPieceCarpetContype = 8;

struct SpecDeleter {
  void operator()(mjSpec* spec) const { mj_deleteSpec(spec); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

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

  // 1. Shift robot root inertial ipos by (M_total / M_root) * cg_offset so the
  // composite multi-body robot subtree_com shifts by the exact requested
  // cg_offset in the robot root frame (adopting the standalone compiled
  // inertial first if the root inferred its inertial from geoms, so mj_compile
  // does not overwrite ipos).
  if (has_cg) {
    if (alone_compiled == nullptr || alone_root_id <= 0 ||
        alone_root_id >= alone_compiled->nbody) {
      Refuse(file +
             ": cannot apply cg_offset_m: robot root inertial unavailable");
    }
    const double root_mass_kg = alone_compiled->body_mass[alone_root_id];
    const double total_mass_kg =
        alone_compiled->body_subtreemass[alone_root_id];
    if (!std::isfinite(root_mass_kg) || !(root_mass_kg > 0.0) ||
        !std::isfinite(total_mass_kg) || !(total_mass_kg >= root_mass_kg)) {
      Refuse(file +
             ": cannot apply cg_offset_m: robot root body must have finite "
             "positive mass");
    }
    if (!std::isfinite(robot_root->ipos[0])) {
      robot_root->explicitinertial = 1;
      robot_root->mass = root_mass_kg;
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
    const double cg_scale = total_mass_kg / root_mass_kg;
    robot_root->ipos[0] += cg_scale * p.cg_offset_x_m;
    robot_root->ipos[1] += cg_scale * p.cg_offset_y_m;
    robot_root->ipos[2] += cg_scale * p.cg_offset_z_m;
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

  // 3. Scale sliding, torsional, and rolling friction proportionally on
  // high-priority wheel geoms (MuJoCo 3.17.0 mj_contactParam takes friction
  // exclusively from the higher-priority geom).
  if (has_friction) {
    if (!swerve_wheels.empty()) {
      for (const SpecSwerveWheel& wheel : swerve_wheels) {
        for (int k = 0; k < 3; ++k) {
          wheel.wheel_geom->friction[k] *= p.friction_scale;
        }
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
        for (int k = 0; k < 3; ++k) {
          geom->friction[k] *= p.friction_scale;
        }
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
  constexpr double kCarpetSolrefTimeconstS = 0.02;
  constexpr double kCarpetSolrefDampratio = 1.0;
  constexpr std::array<double, mjNIMP> kCarpetSolimp = {0.9, 0.95, 0.001, 0.5,
                                                        2.0};
  constexpr double kCarpetSolmix = 1.0;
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
    geom->solref[0] = kCarpetSolrefTimeconstS;
    geom->solref[1] = kCarpetSolrefDampratio;
    std::copy(kCarpetSolimp.begin(), kCarpetSolimp.end(), geom->solimp);
    geom->solmix = kCarpetSolmix;
    geom->margin = 0.0;
    geom->gap = 0.0;
    geom->group = carpet.group;
    mjs_setName(geom->element, carpet.name);
  }
  return spec;
}

// Writes the configured solver and arena options into the assembled spec,
// after attach (which has already dropped the robot's <option> and <size>) and
// before compile, so the field's solver settings give way too; its other
// options (gravity, density, viscosity) stay.
void ApplyOptionTable(mjSpec* spec, const PlantModel& model) {
  mjOption& option = spec->option;
  option.timestep = model.timestep_s;
  option.impratio = model.impratio;
  switch (model.solver) {
    case SolverType::kPgs:
      option.solver = mjSOL_PGS;
      break;
    case SolverType::kCg:
      option.solver = mjSOL_CG;
      break;
    case SolverType::kNewton:
      option.solver = mjSOL_NEWTON;
      break;
  }
  option.iterations = model.iterations;
  option.noslip_iterations = model.noslip_iterations;
  option.tolerance = kTolerance;
  switch (model.cone) {
    case FrictionCone::kPyramidal:
      option.cone = mjCONE_PYRAMIDAL;
      break;
    case FrictionCone::kElliptic:
      option.cone = mjCONE_ELLIPTIC;
      break;
  }
  option.integrator = mjINT_IMPLICITFAST;
  if (model.sleeping) {
    option.enableflags |= static_cast<int>(mjENBL_SLEEP);
  } else {
    option.enableflags &= ~static_cast<int>(mjENBL_SLEEP);
  }
  if (model.enable_energy_diagnostics) {
    option.enableflags |= static_cast<int>(mjENBL_ENERGY);
  } else {
    option.enableflags &= ~static_cast<int>(mjENBL_ENERGY);
  }
  option.sleep_tolerance = kSleepTolerance;
  option.disableflags |= static_cast<int>(mjDSBL_AUTORESET);
  spec->memory = static_cast<mjtSize>(model.arena_bytes);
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

// A surface that pushes on a piece's grip solids: never the first of a pair
// (contype 0), it answers to at least one grip bit, and to neither the piece
// bit (the piece would be pushed twice) nor the piece carpet.
bool IsGripSurface(const mjsGeom& geom) {
  return geom.contype == 0 && geom.conaffinity > kContractBits &&
         (geom.conaffinity & (kPieceContype | kPieceCarpetContype)) == 0;
}

// A grip bit no field geom carries would let every piece fall through the grip
// with nothing said, so a robot with one refuses that field. The flat carpet
// has no pieces, and takes any robot.
void CheckGripBits(mjSpec* field, const std::string& field_file, mjSpec* robot,
                   const std::string& robot_file) {
  int offered = 0;
  for (mjsElement* element = mjs_firstElement(field, mjOBJ_GEOM);
       element != nullptr; element = mjs_nextElement(field, element)) {
    offered |= mjs_asGeom(element)->contype;
  }
  for (mjsElement* element = mjs_firstElement(robot, mjOBJ_GEOM);
       element != nullptr; element = mjs_nextElement(robot, element)) {
    const mjsGeom* geom = mjs_asGeom(element);
    const int missing = geom->conaffinity & ~kContractBits & ~offered;
    if (missing != 0) {
      Refuse(robot_file + ": " + Describe(element, mjOBJ_GEOM) +
             " grips contype bits " + std::to_string(missing) +
             ", which no geom of " + field_file +
             " has; its pieces would pass through the grip");
    }
  }
}

// H.2: one root body, nothing else of the robot's own in its worldbody, and
// every geom on the field's robot bits, a grip surface, or visual. Returns the
// root.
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
    if (!robot_bits && !visual && !IsGripSurface(*geom)) {
      Refuse(
          file + ": " + Describe(element, mjOBJ_GEOM) + " has contype " +
          std::to_string(geom->contype) + " and conaffinity " +
          std::to_string(geom->conaffinity) +
          "; a robot geom collides as (4, 21), grips pieces with contype 0 and "
          "a conaffinity bit above 31 (without bits 2 and 8), or is visual "
          "(0, 0), per the field's collision contract (fix: <default><geom "
          "contype=\"4\" "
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

// Elements of `type` in `spec`, the world body included for mjOBJ_BODY.
int CountElements(mjSpec* spec, mjtObj type) {
  int count = 0;
  for (mjsElement* element = mjs_firstElement(spec, type); element != nullptr;
       element = mjs_nextElement(spec, element)) {
    ++count;
  }
  return count;
}

}  // namespace

CompiledWorld CompileWorld(const PlantModel& model,
                           std::span<const PlantMotor> motors) {
  const std::string& robot_file = model.robot_xml;
  const std::string field_file = model.field_xml.empty()
                                     ? std::string("the flat carpet")
                                     : model.field_xml;
  if (!std::isfinite(model.start_x_m) || !std::isfinite(model.start_y_m) ||
      !std::isfinite(model.start_yaw_rad)) {
    Refuse(robot_file + ": start_pose coordinates and yaw must be finite");
  }
  if (model.arena_bytes < 1024) {
    Refuse(robot_file + ": arena_bytes must be at least 1024 bytes");
  }
  if (!std::isfinite(model.timestep_s) || !(model.timestep_s > 0.0)) {
    Refuse(robot_file + ": timestep_s must be finite and positive");
  }
  if (model.iterations <= 0) {
    Refuse(robot_file + ": solver iterations must be positive");
  }
  if (!std::isfinite(model.impratio) || !(model.impratio > 0.0)) {
    Refuse(robot_file + ": impratio must be finite and positive");
  }
  if (model.noslip_iterations < 0) {
    Refuse(robot_file + ": noslip_iterations must be non-negative");
  }
  if (model.solver_threads < 0 ||
      model.solver_threads > kMaxExplicitSolverThreads) {
    Refuse(robot_file + ": solver_threads must be in [0, " +
           std::to_string(kMaxExplicitSolverThreads) + "]");
  }
  hardware::sim::ValidatePlantPerturbations(model.perturbations, robot_file);
  SpecPtr world =
      model.field_xml.empty() ? FlatCarpet() : Parse(model.field_xml, "field");
  SpecPtr robot = Parse(robot_file, "robot");

  mjsBody* robot_root = CheckRobot(robot.get(), robot_file);
  CheckActuators(world.get(), field_file, motors);
  CheckActuators(robot.get(), robot_file, motors);
  CheckNames(world.get(), field_file, robot.get(), robot_file);
  if (!model.field_xml.empty()) {
    CheckGripBits(world.get(), field_file, robot.get(), robot_file);
  }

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

  // H.5 and A (immutable mjModel): each user actuator has fixed gain = 1 and
  // zero bias so d->ctrl carries the exact clamped net torque (and
  // d->actuator_force reports it unchanged), while an unnamed companion
  // actuator with affine velocity gain (-1) carries the implicit back-EMF
  // damping G²·k_t·k_e/R through d->ctrl into MuJoCo's qDeriv without ever
  // mutating mjModel at runtime. Passive no-load drag G²·b_m is compiled into
  // the user actuator's damping.
  CompiledWorld compiled;
  std::vector<mjsElement*> user_actuators;
  for (mjsElement* element = mjs_firstElement(world.get(), mjOBJ_ACTUATOR);
       element != nullptr; element = mjs_nextElement(world.get(), element)) {
    user_actuators.push_back(element);
  }
  std::vector<mjsElement*> bemf_elements;
  bemf_elements.reserve(user_actuators.size());
  for (mjsElement* element : user_actuators) {
    mjsActuator* actuator = mjs_asActuator(element);
    const PlantMotor* motor = FindMotor(motors, NameOf(element));
    if (actuator == nullptr || motor == nullptr) {
      Refuse(robot_file + ": " + Describe(element, mjOBJ_ACTUATOR) +
             ": actuator has no matching configured motor after attach");
    }
    const double gear = motor->gear;
    actuator->gaintype = mjGAIN_FIXED;
    actuator->biastype = mjBIAS_NONE;
    actuator->dyntype = mjDYN_NONE;
    std::fill(std::begin(actuator->gainprm), std::end(actuator->gainprm), 0.0);
    std::fill(std::begin(actuator->biasprm), std::end(actuator->biasprm), 0.0);
    actuator->gainprm[0] = 1.0;
    actuator->ctrllimited = mjLIMITED_FALSE;
    actuator->forcelimited = mjLIMITED_FALSE;
    actuator->forcerange[0] = 0.0;
    actuator->forcerange[1] = 0.0;
    actuator->damping[0] += gear * gear * motor->no_load_damping_nm_per_radps;

    mjsActuator* bemf = mjs_addActuator(world.get(), nullptr);
    if (bemf == nullptr) {
      Refuse(robot_file + ": could not add implicit back-EMF companion for " +
             Describe(element, mjOBJ_ACTUATOR));
    }
    bemf->type = mjACTUATOR_GENERAL;
    bemf->trntype = actuator->trntype;
    mjs_setString(bemf->target, mjs_getString(actuator->target));
    std::copy(std::begin(actuator->gear), std::end(actuator->gear),
              std::begin(bemf->gear));
    bemf->gaintype = mjGAIN_AFFINE;
    bemf->biastype = mjBIAS_NONE;
    bemf->dyntype = mjDYN_NONE;
    std::fill(std::begin(bemf->gainprm), std::end(bemf->gainprm), 0.0);
    std::fill(std::begin(bemf->biasprm), std::end(bemf->biasprm), 0.0);
    bemf->gainprm[2] = -1.0;
    bemf->ctrllimited = mjLIMITED_FALSE;
    bemf->forcelimited = mjLIMITED_FALSE;
    bemf->actlimited = mjLIMITED_FALSE;
    bemf->forcerange[0] = 0.0;
    bemf->forcerange[1] = 0.0;
    bemf->ctrlrange[0] = 0.0;
    bemf->ctrlrange[1] = 0.0;
    bemf->armature = 0.0;
    bemf->damping[0] = 0.0;
    bemf->damping[1] = 0.0;
    bemf->delay = 0.0;
    bemf->nsample = 0;
    bemf_elements.push_back(bemf->element);

    compiled.actuators.push_back(CompiledActuatorSpec{
        .motor = NameOf(element),
        .gear = gear,
        .no_load_damping_nm_per_radps = motor->no_load_damping_nm_per_radps,
    });
  }

  ApplyOptionTable(world.get(), model);
  compiled.model.reset(mj_compile(world.get(), nullptr));
  if (!compiled.model) {
    Refuse("compiling " + robot_file + " on " + field_file + ": " +
           mjs_getError(world.get()));
  }
  for (std::size_t i = 0; i < compiled.actuators.size(); ++i) {
    compiled.actuators[i].bemf_id = mjs_getId(bemf_elements[i]);
  }
  compiled.root_body = mjs_getId(attached);
  return compiled;
}

}  // namespace talos::simulation::mujoco::internal
