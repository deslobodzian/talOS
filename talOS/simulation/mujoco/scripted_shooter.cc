#include "talOS/simulation/mujoco/scripted_shooter.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace talos::simulation::mujoco {

namespace {

constexpr std::string_view kInlet = "_inlet";
constexpr std::string_view kExit = "_exit";
constexpr std::string_view kNumeric = "_shooter";
// Launch spacing (README.md "Scripted shooter"): the clearance beyond two
// radii a launch keeps from the shooter's previous body in flight, and the
// longest a launch waits after that body's.
constexpr double kSpacingMarginM = 0.01;
constexpr double kMaxSpacingWaitS = 0.5;

// The `index`th group of `stride` entries of a MuJoCo array.
template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(message);
}

std::string NameOf(const mjModel& m, mjtObj type, int id) {
  const char* name = mj_id2name(&m, type, id);
  return name == nullptr ? std::string() : std::string(name);
}

bool EndsWith(std::string_view text, std::string_view suffix) {
  return text.size() > suffix.size() &&
         text.substr(text.size() - suffix.size()) == suffix;
}

bool IsFinite(const mjtNum* values, int count) {
  for (int k = 0; k < count; ++k) {
    if (!std::isfinite(values[k])) return false;
  }
  return true;
}

// Whether `point` lies in the box site `site` (half-sizes in site_size),
// boundary included. xmat is row-major, local to world. Returns false when
// any coordinate or site parameter is non-finite.
bool InsideBox(const mjModel& m, const mjData& d, int site,
               const mjtNum* point) {
  const mjtNum* origin = At(d.site_xpos, 3, site);
  const mjtNum* rotation = At(d.site_xmat, 9, site);
  const mjtNum* half = At(m.site_size, 3, site);
  if (!IsFinite(point, 3) || !IsFinite(origin, 3) || !IsFinite(rotation, 9) ||
      !IsFinite(half, 3)) {
    return false;
  }
  const std::array<mjtNum, 3> delta = {
      point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
  for (int k = 0; k < 3; ++k) {
    const mjtNum local = rotation[k] * delta[0] + rotation[3 + k] * delta[1] +
                         rotation[6 + k] * delta[2];
    if (!(std::fabs(local) <= half[k])) return false;
  }
  return true;
}

// The contract `motor` carries; inlet -1 when it carries none of it. Refuses
// a partial or malformed one.
ScriptedShooters::Shooter FindShooter(
    const mjModel& m, int actuator, const std::string& motor,
    std::span<const hardware::sim::PlantMotor> motors) {
  ScriptedShooters::Shooter shooter;
  const std::string inlet_name = motor + std::string(kInlet);
  const std::string exit_name = motor + std::string(kExit);
  const std::string numeric_name = motor + std::string(kNumeric);
  const int inlet = mj_name2id(&m, mjOBJ_SITE, inlet_name.c_str());
  const int exit = mj_name2id(&m, mjOBJ_SITE, exit_name.c_str());
  const int numeric = mj_name2id(&m, mjOBJ_NUMERIC, numeric_name.c_str());
  if (inlet < 0 && exit < 0 && numeric < 0) return shooter;

  const std::string where = "scripted shooter '" + motor + "': ";
  const std::string contract =
      "; a flywheel motor's scripted shooter is box site '" + inlet_name +
      "', site '" + exit_name + "' and numeric '" + numeric_name +
      "' (efficiency contact_radius_m)";
  std::string missing;
  const auto add = [&missing](const std::string& element) {
    missing += (missing.empty() ? "" : ", ") + element;
  };
  if (inlet < 0) add("site '" + inlet_name + "'");
  if (exit < 0) add("site '" + exit_name + "'");
  if (numeric < 0) add("numeric '" + numeric_name + "'");
  if (!missing.empty()) Refuse(where + "no " + missing + contract);

  if (m.numeric_size[numeric] != 2) {
    Refuse(where + "numeric '" + numeric_name + "' holds " +
           std::to_string(m.numeric_size[numeric]) +
           " value(s); it holds two, efficiency and contact_radius_m");
  }
  const mjtNum* values = m.numeric_data + m.numeric_adr[numeric];
  if (!(values[0] > 0.0 && values[0] <= 1.0)) {
    Refuse(where + "numeric '" + numeric_name + "' has efficiency " +
           std::to_string(values[0]) +
           "; it is the launched body's speed over the flywheel's surface "
           "speed, in (0, 1]");
  }
  if (!(values[1] > 0.0 && std::isfinite(values[1]))) {
    Refuse(where + "numeric '" + numeric_name + "' has contact radius " +
           std::to_string(values[1]) + " m; it is positive");
  }
  if (m.site_type[inlet] != mjGEOM_BOX) {
    Refuse(where + "site '" + inlet_name +
           "' is not a box; the inlet is a box site (type=\"box\")");
  }
  if (m.actuator_trntype[actuator] != mjTRN_JOINT) {
    Refuse(where + "actuator '" + motor + "'" +
           (m.actuator_trntype[actuator] == mjTRN_TENDON
                ? " drives a tendon"
                : " does not drive a joint") +
           "; a scripted shooter's flywheel is a hinge joint");
  }
  const double gear = *At(m.actuator_gear, 6, actuator);
  if (!(gear > 0.0 && std::isfinite(gear))) {
    Refuse(where + "actuator '" + motor + "' has gear " + std::to_string(gear) +
           "; a scripted shooter's flywheel turns forward with its motor, so "
           "its gear is positive and finite");
  }
  const int joint = *At(m.actuator_trnid, 2, actuator);
  if (joint < 0 || joint >= m.njnt || m.jnt_type[joint] != mjJNT_HINGE) {
    Refuse(where + "actuator '" + motor + "' drives joint '" +
           (joint >= 0 && joint < m.njnt ? NameOf(m, mjOBJ_JOINT, joint)
                                         : std::to_string(joint)) +
           "', which is not a hinge; a scripted shooter's flywheel is a hinge "
           "joint");
  }
  const int dof = m.jnt_dofadr[joint];
  if (dof < 0 || dof >= m.nv) {
    Refuse(where + "flywheel joint '" + NameOf(m, mjOBJ_JOINT, joint) +
           "' has invalid dof address " + std::to_string(dof));
  }
  const double inertia = m.dof_M0[dof];
  if (!(inertia > 0.0 && std::isfinite(inertia))) {
    Refuse(where + "flywheel joint '" + NameOf(m, mjOBJ_JOINT, joint) +
           "' has inertia " + std::to_string(inertia) +
           " kg*m^2; it is positive and finite");
  }
  const int root = m.body_rootid[m.jnt_bodyid[joint]];
  for (const int site : {inlet, exit}) {
    if (m.body_rootid[m.site_bodyid[site]] != root) {
      Refuse(where + "site '" + NameOf(m, mjOBJ_SITE, site) +
             "' is not on the robot that holds flywheel joint '" +
             NameOf(m, mjOBJ_JOINT, joint) + "'");
    }
  }
  double direction = 1.0;
  for (const hardware::sim::PlantMotor& plant_motor : motors) {
    if (plant_motor.name == motor) {
      direction = plant_motor.inverted ? -1.0 : 1.0;
      break;
    }
  }
  shooter.motor = motor;
  shooter.inlet = inlet;
  shooter.exit = exit;
  shooter.dof = dof;
  shooter.robot_root = root;
  shooter.efficiency = values[0];
  shooter.contact_radius_m = values[1];
  shooter.inertia_kg_m2 = inertia;
  shooter.direction = direction;
  return shooter;
}

// Whether a body launched from `exit` at `velocity` would come within
// `clearance` of `leader`, launched earlier, before the leader falls back to
// the exit's height. Both move under gravity alone, which cancels in their
// difference: the gap is linear in time, its closest approach closed-form.
bool MeetsInFlight(const mjModel& m, const mjData& d, int leader_qpos,
                   int leader_dof, const mjtNum* exit,
                   const std::array<mjtNum, 3>& velocity, double clearance) {
  const mjtNum* at = d.qpos + leader_qpos;
  const mjtNum* moving = d.qvel + leader_dof;  // world frame
  if (!IsFinite(at, 3) || !IsFinite(moving, 3) || !IsFinite(exit, 3) ||
      !IsFinite(velocity.data(), 3) ||
      !(clearance > 0.0 && std::isfinite(clearance))) {
    return false;
  }
  std::array<mjtNum, 3> gap{};
  std::array<mjtNum, 3> closing{};
  for (int k = 0; k < 3; ++k) {
    gap[k] = exit[k] - at[k];
    closing[k] = velocity[k] - moving[k];
  }
  if (!IsFinite(gap.data(), 3) || !IsFinite(closing.data(), 3)) return false;
  // How long the leader stays above the exit's height; without gravity it
  // never falls back.
  double horizon_s = mjMAXVAL;
  if (IsFinite(m.opt.gravity, 3)) {
    const double g = mju_norm3(m.opt.gravity);
    if (g > 0.0 && std::isfinite(g)) {
      double height = 0.0;  // the leader's, over the exit, and its rise rate
      double rising = 0.0;
      for (int k = 0; k < 3; ++k) {
        height += gap[k] * m.opt.gravity[k] / g;
        rising -= moving[k] * m.opt.gravity[k] / g;
      }
      const double discriminant = rising * rising + 2.0 * g * height;
      if (!(discriminant >= 0.0)) return false;
      horizon_s = (rising + std::sqrt(discriminant)) / g;
      if (!(horizon_s > 0.0)) return false;
      if (!std::isfinite(horizon_s)) horizon_s = mjMAXVAL;
    }
  }
  const double rate = mju_dot3(closing.data(), closing.data());
  double when_s = 0.0;
  if (rate > 0.0 && std::isfinite(rate)) {
    const double proj = -mju_dot3(gap.data(), closing.data());
    if (std::isfinite(proj)) {
      when_s = proj / rate;
      if (!std::isfinite(when_s) || when_s < 0.0) {
        when_s = 0.0;
      } else if (when_s > horizon_s) {
        when_s = horizon_s;
      }
    }
  }
  std::array<mjtNum, 3> nearest{};
  for (int k = 0; k < 3; ++k) nearest[k] = gap[k] + closing[k] * when_s;
  const double dist2 = mju_dot3(nearest.data(), nearest.data());
  return std::isfinite(dist2) && dist2 < clearance * clearance;
}

constexpr int kNoOverlap = -2;
constexpr int kNotFinite = -1;

// Whether the segment from `from` to `from + along` enters geom `geom`, by
// MuJoCo's ray casts (mj_rayMesh, mj_rayHfield, mju_rayGeom), whose
// distance is in units of `along`. A plane (a half-space to the capsule
// query) and an SDF (no public ray cast) are not cast.
bool SegmentEnters(const mjModel& m, const mjData& d, int geom,
                   const mjtNum* from, const mjtNum* along) {
  mjtNum x = -1.0;
  switch (m.geom_type[geom]) {
    case mjGEOM_MESH:
      x = mj_rayMesh(&m, &d, geom, from, along, nullptr);
      break;
    case mjGEOM_HFIELD:
      x = mj_rayHfield(&m, &d, geom, from, along, nullptr);
      break;
    case mjGEOM_SPHERE:
    case mjGEOM_CAPSULE:
    case mjGEOM_ELLIPSOID:
    case mjGEOM_CYLINDER:
    case mjGEOM_BOX:
      x = mju_rayGeom(At(d.geom_xpos, 3, geom), At(d.geom_xmat, 9, geom),
                      At(m.geom_size, 3, geom), from, along, m.geom_type[geom],
                      nullptr);
      break;
    default:
      return false;
  }
  return x >= 0.0 && x <= 1.0;
}

// A segment from `from` to `from + along`; null `from`: none.
struct Segment {
  const mjtNum* from{nullptr};
  const mjtNum* along{nullptr};
};

// The first geom, in id order, that geom `own` of `body`, posed where
// d.geom_xpos and d.geom_xmat put it now with bounding radius `own_bound`
// about `centre`, would overlap (a signed distance below zero,
// mj_geomDistance), or that `path` would enter (SegmentEnters), among those
// it collides with by MuJoCo's contype/conaffinity filter that are neither
// the body's own nor on the robot whose root is `robot_root`; kNoOverlap
// when none.
int FirstOverlap(const mjModel& m, mjData& d, int own, int body, int robot_root,
                 const std::array<mjtNum, 3>& centre, mjtNum own_bound,
                 Segment path = {}) {
  const int type = m.geom_contype[own];
  const int affinity = m.geom_conaffinity[own];
  for (int other = 0; other < m.ngeom; ++other) {
    const int other_body = m.geom_bodyid[other];
    if (other_body == body || m.body_rootid[other_body] == robot_root) {
      continue;
    }
    if ((type & m.geom_conaffinity[other]) == 0 &&
        (m.geom_contype[other] & affinity) == 0) {
      continue;
    }
    // MuJoCo's own bounding-sphere filter; a plane's bound is 0 (infinite).
    const mjtNum other_bound = m.geom_rbound[other];
    if (own_bound > 0.0 && other_bound > 0.0) {
      const mjtNum* at = At(d.geom_xpos, 3, other);
      const mjtNum reach = own_bound + other_bound;
      const mjtNum dx = at[0] - centre[0];
      const mjtNum dy = at[1] - centre[1];
      const mjtNum dz = at[2] - centre[2];
      if (dx * dx + dy * dy + dz * dz > reach * reach) continue;
    }
    if (path.from != nullptr &&
        SegmentEnters(m, d, other, path.from, path.along)) {
      return other;
    }
    if (mj_geomDistance(&m, &d, own, other, 0.0, nullptr) < 0.0) return other;
  }
  return kNoOverlap;
}

// FirstOverlap of the volume geom `own`'s bounding sphere sweeps over
// `travel` from where d.geom_xpos puts it now: a capsule of the bounding
// radius whose axis is that path. Exact for a sphere geom, larger
// than the swept geom for any other. The geom is made that capsule for the
// queries, in the model (type, size, bounding radius) and the data (pose),
// and put back bit for bit. The axis is also cast as a ray: MuJoCo's
// capsule-box distance misses a thin box the axis pierces (deep inside the
// capsule), and the ray finds every geom the axis enters. kNoOverlap when
// the geom has no bounding radius or the travel is zero or not finite.
int SweptOverlap(mjModel& m, mjData& d, int own, int body, int robot_root,
                 const mjtNum* travel) {
  const mjtNum radius = m.geom_rbound[own];
  const mjtNum length = mju_norm3(travel);
  if (!(radius > 0.0 && std::isfinite(radius)) ||
      !(length > 0.0 && std::isfinite(length))) {
    return kNoOverlap;
  }
  mjtNum* pose = At(d.geom_xpos, 3, own);
  mjtNum* frame = At(d.geom_xmat, 9, own);
  mjtNum* size = At(m.geom_size, 3, own);
  const int saved_type = m.geom_type[own];
  const mjtNum saved_bound = m.geom_rbound[own];
  std::array<mjtNum, 3> saved_pose{};
  std::array<mjtNum, 9> saved_frame{};
  std::array<mjtNum, 3> saved_size{};
  std::copy_n(pose, 3, saved_pose.begin());
  std::copy_n(frame, 9, saved_frame.begin());
  std::copy_n(size, 3, saved_size.begin());

  std::array<mjtNum, 3> middle{};
  for (int k = 0; k < 3; ++k) middle[k] = saved_pose[k] + travel[k] / 2.0;
  if (!IsFinite(middle.data(), 3)) return kNotFinite;
  std::array<mjtNum, 4> turn{};
  mju_quatZ2Vec(turn.data(), travel);  // a capsule's axis is its local z
  m.geom_type[own] = mjGEOM_CAPSULE;
  size[0] = radius;
  size[1] = length / 2.0;
  m.geom_rbound[own] = radius + length / 2.0;
  std::copy(middle.begin(), middle.end(), pose);
  mju_quat2Mat(frame, turn.data());
  const int overlaps =
      FirstOverlap(m, d, own, body, robot_root, middle, m.geom_rbound[own],
                   Segment{saved_pose.data(), travel});
  m.geom_type[own] = saved_type;
  m.geom_rbound[own] = saved_bound;
  std::copy(saved_size.begin(), saved_size.end(), size);
  std::copy(saved_pose.begin(), saved_pose.end(), pose);
  std::copy(saved_frame.begin(), saved_frame.end(), frame);
  return overlaps;
}

// Whether `body`, its frame's origin moved to `exit` with its orientation
// kept (as a launch moves it), would overlap a geom it collides with by
// MuJoCo's contype/conaffinity filter that is neither its own nor on the
// robot whose root is `robot_root` (a field element, the floor, another
// body), there or on its first step from there, `travel` (SweptOverlap: a
// geom thinner than the step is crossed, not met at either end). The
// robot's own geoms are the model's to keep clear of the exit (README.md
// "Scripted shooter").
//
// mj_geomDistance reads poses from d.geom_xpos and d.geom_xmat, so each of
// the body's geoms is moved there for its queries and put back bit for bit
// before returning, as is what SweptOverlap changes; it uses only the
// arena's stack besides. Nothing else of the world is written, and the next
// step recomputes every geom's pose from qpos anyway. Called only when a
// launch is otherwise due, not every step. Returns the geom it would
// overlap, kNoOverlap when none, or kNotFinite when a pose is not finite.
int ExitOverlapsWorld(mjModel& m, mjData& d, int robot_root, int body,
                      const mjtNum* exit, const mjtNum* travel) {
  if ((m.opt.disableflags & (mjDSBL_CONTACT | mjDSBL_CONSTRAINT)) != 0) {
    return kNoOverlap;  // nothing would push the body out
  }
  const mjtNum* origin = At(d.xpos, 3, body);
  if (!IsFinite(origin, 3) || !IsFinite(exit, 3)) return kNotFinite;
  const int first = m.body_geomadr[body];
  const int count = m.body_geomnum[body];
  if (first < 0 || count <= 0) return kNoOverlap;
  for (int own = first; own < first + count && own < m.ngeom; ++own) {
    if (m.geom_contype[own] == 0 && m.geom_conaffinity[own] == 0) continue;
    mjtNum* pose = At(d.geom_xpos, 3, own);
    const std::array<mjtNum, 3> saved = {pose[0], pose[1], pose[2]};
    std::array<mjtNum, 3> moved{};
    for (int k = 0; k < 3; ++k) moved[k] = saved[k] + (exit[k] - origin[k]);
    if (!IsFinite(moved.data(), 3)) return kNotFinite;
    for (int k = 0; k < 3; ++k) pose[k] = moved[k];
    int overlaps =
        FirstOverlap(m, d, own, body, robot_root, moved, m.geom_rbound[own]);
    if (overlaps == kNoOverlap) {
      overlaps = SweptOverlap(m, d, own, body, robot_root, travel);
    }
    for (int k = 0; k < 3; ++k) pose[k] = saved[k];
    if (overlaps != kNoOverlap) return overlaps;
  }
  return kNoOverlap;
}

}  // namespace

ScriptedShooters::ScriptedShooters(std::vector<Shooter> shooters)
    : shooters_(std::move(shooters)),
      last_(shooters_.size()),
      holds_(shooters_.size()) {}

void ScriptedShooters::Attach(const mjModel& model, mjData& data) {
  for (const Shooter& shooter : shooters_) {
    const std::string where = "scripted shooter '" + shooter.motor + "': ";
    if (shooter.inlet < 0 || shooter.inlet >= model.nsite) {
      Refuse(where + "inlet site id " + std::to_string(shooter.inlet) +
             " is out of range for model with " + std::to_string(model.nsite) +
             " sites");
    }
    if (model.site_type[shooter.inlet] != mjGEOM_BOX) {
      Refuse(where + "inlet site '" + NameOf(model, mjOBJ_SITE, shooter.inlet) +
             "' is not a box");
    }
    if (shooter.exit < 0 || shooter.exit >= model.nsite) {
      Refuse(where + "exit site id " + std::to_string(shooter.exit) +
             " is out of range for model with " + std::to_string(model.nsite) +
             " sites");
    }
    if (shooter.dof < 0 || shooter.dof >= model.nv) {
      Refuse(where + "flywheel dof " + std::to_string(shooter.dof) +
             " is out of range for model with " + std::to_string(model.nv) +
             " dofs");
    }
    if (shooter.robot_root < 0 || shooter.robot_root >= model.nbody) {
      Refuse(where + "robot root body " + std::to_string(shooter.robot_root) +
             " is out of range for model with " + std::to_string(model.nbody) +
             " bodies");
    }
    if (!(shooter.efficiency > 0.0 && shooter.efficiency <= 1.0)) {
      Refuse(where + "efficiency " + std::to_string(shooter.efficiency) +
             " must be in (0, 1]");
    }
    if (!(shooter.contact_radius_m > 0.0 &&
          std::isfinite(shooter.contact_radius_m))) {
      Refuse(where + "contact radius " +
             std::to_string(shooter.contact_radius_m) +
             " m must be positive and finite");
    }
    if (!(shooter.inertia_kg_m2 > 0.0 &&
          std::isfinite(shooter.inertia_kg_m2))) {
      Refuse(where + "inertia " + std::to_string(shooter.inertia_kg_m2) +
             " kg*m^2 must be positive and finite");
    }
    if (shooter.direction != 1.0 && shooter.direction != -1.0) {
      Refuse(where + "direction " + std::to_string(shooter.direction) +
             " must be +1 or -1");
    }
    const mjtNum* exit_pos = At(data.site_xpos, 3, shooter.exit);
    if (!IsFinite(At(data.site_xpos, 3, shooter.inlet), 3) ||
        !IsFinite(exit_pos, 3)) {
      Refuse(where + "inlet or exit site pose is non-finite");
    }
    if (InsideBox(model, data, shooter.inlet, exit_pos)) {
      Refuse(where + "site '" + shooter.motor + std::string(kExit) +
             "' lies inside site '" + shooter.motor + std::string(kInlet) +
             "', so every launch would trigger again; place the exit outside "
             "the inlet");
    }
  }

  std::vector<Body> bodies;
  for (int b = 1; b < model.nbody; ++b) {
    if (model.body_jntnum[b] < 1 ||
        model.jnt_type[model.body_jntadr[b]] != mjJNT_FREE) {
      continue;
    }
    const int joint = model.body_jntadr[b];
    const int qpos = model.jnt_qposadr[joint];
    const int dof = model.jnt_dofadr[joint];
    if (qpos < 0 || static_cast<std::int64_t>(qpos) + 7 > model.nq || dof < 0 ||
        static_cast<std::int64_t>(dof) + 6 > model.nv) {
      continue;
    }
    Body body;
    body.body = b;
    body.qpos = qpos;
    body.dof = dof;
    body.root = model.body_rootid[b];
    const double mass = model.body_mass[b];
    body.mass_kg = (mass > 0.0 && std::isfinite(mass)) ? mass : 0.0;
    double radius = 0.0;
    if (model.body_geomnum[b] > 0) {
      const int geom = model.body_geomadr[b];
      if (geom >= 0 && geom < model.ngeom) {
        const double r = model.geom_rbound[geom];
        if (r > 0.0 && std::isfinite(r)) radius = r;
      }
    }
    body.radius_m = radius;
    const mjtNum* inertia = At(model.body_inertia, 3, b);
    const double mean = (inertia[0] + inertia[1] + inertia[2]) / 3.0;
    const double mr2 = body.mass_kg * body.radius_m * body.radius_m;
    const double beta =
        (std::isfinite(mean) && mean > 0.0 && std::isfinite(mr2) && mr2 > 0.0)
            ? mean / mr2
            : 0.0;
    body.beta = std::isfinite(beta) ? beta : 0.0;
    bodies.push_back(body);
  }
  bodies_ = std::move(bodies);
  launched_.assign(bodies_.size(), LaunchMark{});
  last_.assign(shooters_.size(), Last{});
  holds_.assign(shooters_.size(), Hold{});
  shots_ = 0;
  blocked_exits_ = 0;
}

bool ScriptedShooters::AfterStep(mjModel& model, mjData& data, uint64_t step,
                                 const MatchInput& /*input*/) {
  const bool valid_dt =
      model.opt.timestep > 0.0 && std::isfinite(model.opt.timestep);
  for (std::size_t s = 0; s < shooters_.size(); ++s) {
    const Shooter& shooter = shooters_[s];
    int held_body = -1;
    int held_geom = kNotFinite;
    bool launched = false;
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
      const Body& body = bodies_[i];
      // A body launched this step (by any shooter) waits for the next.
      if (body.root == shooter.robot_root ||
          (launched_[i].launched && launched_[i].step == step)) {
        continue;
      }
      if (!InsideBox(model, data, shooter.inlet, data.qpos + body.qpos)) {
        continue;
      }
      int leader = -1;
      if (valid_dt && last_[s].body >= 0 &&
          last_[s].body != static_cast<int>(i) && step >= last_[s].step) {
        const double since_s =
            static_cast<double>(step - last_[s].step) * model.opt.timestep;
        if (since_s < kMaxSpacingWaitS) leader = last_[s].body;
      }
      int blocked_geom = kNoOverlap;
      if (Launch(model, data, shooter, body, leader, blocked_geom)) {
        launched_[i] = LaunchMark{true, step};
        last_[s] = Last{static_cast<int>(i), step};
        ++shots_;
        launched = true;
      } else if (blocked_geom != kNoOverlap) {
        held_body = body.body;
        held_geom = blocked_geom;
      }
    }
    // A hold lasts while some body waits on the world at the exit.
    Hold& hold = holds_[s];
    if (held_body >= 0) {
      if (!hold.held) {
        hold.held = true;
        ++hold.holds;
        hold.since_step = step;
      }
      hold.body = held_body;
      hold.geom = held_geom;
    } else if (hold.held) {
      hold.held = false;
      hold.end_step = step;
      hold.ended_launched = launched;
    }
  }
  return true;
}

void ScriptedShooters::ReportHolds(const mjModel& model, std::ostream& log) {
  bool wrote = false;
  for (std::size_t s = 0; s < shooters_.size(); ++s) {
    Hold& hold = holds_[s];
    const std::string& motor = shooters_[s].motor;
    const std::string body = hold.body >= 0 && hold.body < model.nbody
                                 ? NameOf(model, mjOBJ_BODY, hold.body)
                                 : std::string();
    if (hold.holds != hold.reported_holds) {
      // A hold began since the last report (one that also ended is
      // reported as ended below); an open one it replaced ended unseen.
      log << "scripted shooter '" << motor << "': launch held from step "
          << hold.since_step << ": body '"
          << (body.empty() ? std::to_string(hold.body) : body)
          << "' at the exit would overlap ";
      if (hold.geom >= 0 && hold.geom < model.ngeom) {
        const std::string geom = NameOf(model, mjOBJ_GEOM, hold.geom);
        log << "geom '" << (geom.empty() ? std::to_string(hold.geom) : geom)
            << "'";
      } else {
        log << "the world (a pose that is not finite)";
      }
      if (hold.holds - hold.reported_holds > 1) {
        log << " (" << hold.holds - hold.reported_holds
            << " holds since the last report)";
      }
      log << "; it waits until the exit is clear\n";
      hold.reported_holds = hold.holds;
      hold.reported_open = true;
      wrote = true;
    }
    if (hold.reported_open && !hold.held) {
      log << "scripted shooter '" << motor << "': launch hold ended at step "
          << hold.end_step << " after " << hold.end_step - hold.since_step
          << " steps; the shooter "
          << (hold.ended_launched ? "launched" : "has not launched") << '\n';
      hold.reported_open = false;
      wrote = true;
    }
  }
  if (wrote) log << std::flush;
}

bool ScriptedShooters::Launch(mjModel& model, mjData& data,
                              const Shooter& shooter, const Body& body,
                              int leader, int& blocked_geom) {
  // A flywheel at rest or turning opposite its commanded forward polarity
  // launches nothing: the body stays where the contacts hold it, and goes when
  // the flywheel turns forward (`shooter.direction * qvel > 0`, where
  // `direction` is +1 normally and -1 when the bound PlantMotor is inverted).
  // MJCF actuator gear remains positive (enforced in MakeScriptedShooters).
  const double speed_radps = shooter.direction * data.qvel[shooter.dof];
  if (!(speed_radps > 0.0 && std::isfinite(speed_radps))) return false;
  const mjtNum* exit = At(data.site_xpos, 3, shooter.exit);
  const mjtNum* frame = At(data.site_xmat, 9, shooter.exit);
  const mjtNum* body_pos = data.qpos + body.qpos;
  if (!IsFinite(exit, 3) || !IsFinite(frame, 9) || !IsFinite(body_pos + 3, 4)) {
    return false;
  }
  // One body at a time: it waits while another's centre is nearer the exit
  // than their two radii (the launched one has not cleared it yet).
  for (const Body& other : bodies_) {
    if (other.body == body.body || other.root == shooter.robot_root) continue;
    const mjtNum* centre = data.qpos + other.qpos;
    const double clear = body.radius_m + other.radius_m;
    const double dx = centre[0] - exit[0];
    const double dy = centre[1] - exit[1];
    const double dz = centre[2] - exit[2];
    if (dx * dx + dy * dy + dz * dz < clear * clear) return false;
  }

  // The body rolls between the flywheel and a fixed hood: the flywheel's
  // share of the impulse is (1 + beta)/2 m v, at the contact radius, so the
  // flywheel loses k v, k = (1 + beta)/2 m r_c / J. The body leaves at the
  // speed the flywheel is left with, v = eta r_c (w - k v):
  //   v = eta r_c w / (1 + eta r_c k),  w' = w / (1 + eta r_c k).
  // Writing w' = w / (1 + eta r_c k) avoids inf * 0 = NaN if k overflows and
  // guarantees w' >= 0. The momentum the launch carries is what the flywheel
  // loses, the flywheel never reverses, and the body's energy, linear and
  // rolling, is at most eta times what the flywheel loses.
  const double eta_r = shooter.efficiency * shooter.contact_radius_m;
  const double k = (1.0 + body.beta) / 2.0 * body.mass_kg *
                   shooter.contact_radius_m / shooter.inertia_kg_m2;
  const double denom = 1.0 + eta_r * k;
  if (!(denom >= 1.0)) return false;
  const double launch_mps = eta_r * speed_radps / denom;
  const double speed_after = speed_radps / denom;
  if (!std::isfinite(launch_mps) || !std::isfinite(speed_after)) return false;

  const std::array<mjtNum, 3> x_axis = {frame[0], frame[3], frame[6]};
  const std::array<mjtNum, 3> y_axis = {frame[1], frame[4], frame[7]};
  // The exit's own velocity, world frame: [angular, linear] at the site.
  std::array<mjtNum, 6> exit_velocity{};
  mj_objectVelocity(&model, &data, mjOBJ_SITE, shooter.exit,
                    exit_velocity.data(), 0);
  if (!IsFinite(exit_velocity.data(), 6)) return false;

  std::array<mjtNum, 3> leaves{};
  for (int axis = 0; axis < 3; ++axis) {
    leaves[axis] = exit_velocity[3 + axis] + launch_mps * x_axis[axis];
  }
  // Rolling spin about the exit's y axis on top of the exit's own turn; a
  // free joint's angular velocity is in the body's frame.
  const double spin_radps =
      body.radius_m > 0.0 ? launch_mps / body.radius_m : 0.0;
  if (!std::isfinite(spin_radps)) return false;
  std::array<mjtNum, 3> spin_world{};
  for (int axis = 0; axis < 3; ++axis) {
    spin_world[axis] = exit_velocity[axis] + spin_radps * y_axis[axis];
  }
  if (!IsFinite(leaves.data(), 3) || !IsFinite(spin_world.data(), 3)) {
    return false;
  }
  // Spaced from the shooter's previous launch: it waits while the two would
  // meet in flight (on one arc, near the apex, where the first moves at only
  // v·cos(theta)).
  if (leader >= 0) {
    const Body& first = bodies_[static_cast<std::size_t>(leader)];
    if (MeetsInFlight(model, data, first.qpos, first.dof, exit, leaves,
                      first.radius_m + body.radius_m + kSpacingMarginM)) {
      return false;
    }
  }
  // Not into the world: it waits while its geoms at the exit would overlap
  // one it collides with off this robot (a field element over a robot driving
  // under it, the floor), which MuJoCo would throw it out of, or its first
  // step from the exit would cross one (a plate thinner than the step it
  // would pass through). The step as MuJoCo integrates a free body in
  // flight, velocity first: x' = x + (v + g h) h.
  std::array<mjtNum, 3> travel{};
  const double h = model.opt.timestep;
  if (h > 0.0 && std::isfinite(h)) {
    const bool gravity = (model.opt.disableflags & mjDSBL_GRAVITY) == 0 &&
                         IsFinite(model.opt.gravity, 3);
    for (int axis = 0; axis < 3; ++axis) {
      travel[axis] =
          (leaves[axis] + (gravity ? model.opt.gravity[axis] * h : 0.0)) * h;
    }
  }
  if (const int geom = ExitOverlapsWorld(model, data, shooter.robot_root,
                                         body.body, exit, travel.data());
      geom != kNoOverlap) {
    blocked_geom = geom;
    ++blocked_exits_;
    return false;
  }

  mjtNum* position = data.qpos + body.qpos;
  mjtNum* velocity = data.qvel + body.dof;
  for (int axis = 0; axis < 3; ++axis) {
    position[axis] = exit[axis];
    velocity[axis] = leaves[axis];
  }
  std::array<mjtNum, 4> inverse{};
  mju_negQuat(inverse.data(), position + 3);
  mju_rotVecQuat(velocity + 3, spin_world.data(), inverse.data());

  data.qvel[shooter.dof] = shooter.direction * speed_after;
  return true;
}

std::unique_ptr<WorldRules> MakeScriptedShooters(
    const mjModel& model, std::span<const hardware::sim::PlantMotor> motors) {
  std::vector<ScriptedShooters::Shooter> shooters;
  for (int a = 0; a < model.nu; ++a) {
    const std::string motor = NameOf(model, mjOBJ_ACTUATOR, a);
    if (motor.empty()) continue;
    ScriptedShooters::Shooter shooter = FindShooter(model, a, motor, motors);
    if (shooter.inlet >= 0) shooters.push_back(std::move(shooter));
  }
  // An inlet or a numeric whose flywheel motor is no actuator.
  const auto orphan = [&model](mjtObj type, int count, std::string_view suffix,
                               std::string_view what) {
    for (int id = 0; id < count; ++id) {
      const std::string name = NameOf(model, type, id);
      if (!EndsWith(name, suffix)) continue;
      const std::string motor = name.substr(0, name.size() - suffix.size());
      if (mj_name2id(&model, mjOBJ_ACTUATOR, motor.c_str()) < 0) {
        Refuse("scripted shooter '" + motor + "': " + std::string(what) + " '" +
               name + "' names flywheel motor '" + motor +
               "', which is no actuator; the contract's motor is a <motor> "
               "actuator of that name");
      }
    }
  };
  orphan(mjOBJ_SITE, static_cast<int>(model.nsite), kInlet, "site");
  orphan(mjOBJ_NUMERIC, static_cast<int>(model.nnumeric), kNumeric, "numeric");
  if (shooters.empty()) return nullptr;
  return std::make_unique<ScriptedShooters>(std::move(shooters));
}

}  // namespace talos::simulation::mujoco
