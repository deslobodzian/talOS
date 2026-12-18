#include "talOS/simulation/mujoco/model_audit.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/plant_internal.h"

namespace talos::simulation::mujoco {

namespace {

using internal::At;

constexpr double kSolrefDtScale = 2.0;
constexpr double kSolrefEpsS = 1e-12;
constexpr double kInertiaTriangleRelEps = 1e-12;
constexpr double kDegreesPerHalfTurn = 180.0;
constexpr double kDefaultGravityMps2 = 9.81;
constexpr double kSlabHalfHeightM = 1.0;
constexpr double kSlabHalfWidthM = 1.0;
constexpr double kSlabCenterXM = 1.0;
constexpr double kSlabCenterZM = 1.0;
constexpr double kLaunchStartOffsetM = 0.35;
constexpr double kSlabSolrefTimeconstS = 0.01;
constexpr double kSlabSolrefDampratio = 1.0;
constexpr double kPieceSolrefTimeconstS = 0.01;
constexpr double kPieceSolrefDampratio = 1.0;
constexpr double kTiltBrakeDamping = 500.0;
constexpr double kTiltBrakeArmature = 0.05;

struct ModelDeleter {
  void operator()(mjModel* m) const { mj_deleteModel(m); }
};
struct DataDeleter {
  void operator()(mjData* d) const { mj_deleteData(d); }
};
struct SpecDeleter {
  void operator()(mjSpec* s) const { mj_deleteSpec(s); }
};

using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

std::string ObjName(const mjModel& m, mjtObj type, int id) {
  const char* raw = mj_id2name(&m, type, id);
  if (raw != nullptr && raw[0] != '\0') return std::string(raw);
  return "#" + std::to_string(id);
}

int TotalWarnings(const mjData& d) {
  int total = 0;
  for (int w = 0; w < mjNWARNING; ++w) {
    total += d.warning[w].number;
  }
  return total;
}

bool StateAllFinite(const mjModel& m, const mjData& d) {
  for (int i = 0; i < m.nq; ++i) {
    if (!std::isfinite(d.qpos[i])) return false;
  }
  for (int i = 0; i < m.nv; ++i) {
    if (!std::isfinite(d.qvel[i])) return false;
  }
  return true;
}

double MaxActivePenetrationM(const mjData& d) {
  double max_pen = 0.0;
  for (int c = 0; c < d.ncon; ++c) {
    const mjContact& con = d.contact[c];
    if (con.exclude != 0) continue;
    if (std::isfinite(con.dist) && con.dist < 0.0) {
      max_pen = std::max(max_pen, -con.dist);
    }
  }
  return max_pen;
}

int FreeJointOfBody(const mjModel& m, int body) {
  if (body <= 0 || body >= m.nbody || m.body_jntnum[body] < 1) return -1;
  const int jnt = m.body_jntadr[body];
  if (jnt < 0 || jnt >= m.njnt || m.jnt_type[jnt] != mjJNT_FREE) return -1;
  return jnt;
}

int StepsForDuration(double duration_s, double dt_s) {
  if (!std::isfinite(duration_s) || !(duration_s > 0.0) ||
      !std::isfinite(dt_s) || !(dt_s > 0.0)) {
    return 0;
  }
  return std::max(1, static_cast<int>(std::ceil(duration_s / dt_s)));
}

double BodySubtreeVerticalNormalForceN(const mjModel& m, const mjData& d,
                                       int target_root) {
  double total_fz_n = 0.0;
  for (int c = 0; c < d.ncon; ++c) {
    const mjContact& con = d.contact[c];
    if (con.exclude != 0 || con.efc_address < 0) continue;
    const int g0 = con.geom[0];
    const int g1 = con.geom[1];
    if (g0 < 0 || g0 >= m.ngeom || g1 < 0 || g1 >= m.ngeom) continue;
    const int b0 = m.geom_bodyid[g0];
    const int b1 = m.geom_bodyid[g1];
    const bool in0 = b0 > 0 && m.body_rootid[b0] == target_root;
    const bool in1 = b1 > 0 && m.body_rootid[b1] == target_root;
    if (in0 == in1) continue;  // Internal or unrelated contact.
    std::array<mjtNum, 6> force6{};
    mj_contactForce(&m, &d, c, force6.data());
    if (!std::isfinite(force6[0])) continue;
    // Contact normal points from geom[0] toward geom[1], and force6[0] is the
    // compressive force acting on geom[1] along +normal (and on geom[0] along
    // -normal). Project the upward (+Z) component acting on the target subtree.
    const double sign = in1 ? 1.0 : -1.0;
    const double world_fz =
        sign * (force6[0] * con.frame[2] + force6[1] * con.frame[5] +
                force6[2] * con.frame[8]);
    if (std::isfinite(world_fz)) total_fz_n += world_fz;
  }
  return total_fz_n;
}

}  // namespace

std::string StaticAuditReport::Summary() const {
  if (findings.empty()) return "ok";
  std::ostringstream out;
  for (std::size_t i = 0; i < findings.size(); ++i) {
    if (i > 0) out << "; ";
    out << findings[i].check << ": " << findings[i].detail;
  }
  return out.str();
}

StaticAuditReport AuditCompiledModel(const mjModel& model,
                                     const StaticAuditOptions& options) {
  StaticAuditReport report;
  const double dt_s = model.opt.timestep;
  if (!std::isfinite(dt_s) || !(dt_s > 0.0)) {
    report.findings.push_back(
        {"option.timestep_positive", "opt.timestep must be finite and > 0"});
  }
  if ((model.opt.enableflags & mjENBL_OVERRIDE) != 0) {
    report.findings.push_back(
        {"option.override_disabled", "mjENBL_OVERRIDE must be disabled"});
  }

  for (int g = 0; g < model.ngeom; ++g) {
    const bool colliding =
        model.geom_contype[g] != 0 || model.geom_conaffinity[g] != 0;
    if (!colliding) continue;
    const std::string gname = ObjName(model, mjOBJ_GEOM, g);
    const mjtNum* solref = At(model.geom_solref, mjNREF, g);
    if (!std::isfinite(solref[0]) || !std::isfinite(solref[1])) {
      report.findings.push_back(
          {"geom.solref_finite", "geom '" + gname + "' has non-finite solref"});
    } else if (solref[0] > 0.0 && std::isfinite(dt_s) && dt_s > 0.0) {
      const double min_timeconst_s = kSolrefDtScale * dt_s;
      if (solref[0] + kSolrefEpsS < min_timeconst_s) {
        report.findings.push_back(
            {"geom.solref_stability_margin",
             "geom '" + gname + "' solref[0]=" + std::to_string(solref[0]) +
                 " s < 2*dt (" + std::to_string(min_timeconst_s) + " s)"});
      }
      if (!(solref[1] > 0.0)) {
        report.findings.push_back(
            {"geom.solref_damping",
             "geom '" + gname + "' has non-positive solref dampratio"});
      }
    }
    if (options.check_zero_margin_gap) {
      if (!std::isfinite(model.geom_margin[g]) || model.geom_margin[g] != 0.0 ||
          !std::isfinite(model.geom_gap[g]) || model.geom_gap[g] != 0.0) {
        report.findings.push_back(
            {"geom.zero_margin_gap",
             "geom '" + gname + "' has non-zero margin (" +
                 std::to_string(model.geom_margin[g]) + ") or gap (" +
                 std::to_string(model.geom_gap[g]) + ")"});
      }
    }
  }

  if (options.check_inertia_triangle) {
    for (int b = 1; b < model.nbody; ++b) {
      if (model.body_weldid[b] == 0 && model.body_dofnum[b] == 0) continue;
      const std::string bname = ObjName(model, mjOBJ_BODY, b);
      const double mass_kg = model.body_mass[b];
      if (!std::isfinite(mass_kg) || !(mass_kg > 0.0)) {
        report.findings.push_back(
            {"body.positive_mass", "body '" + bname +
                                       "' has non-positive mass " +
                                       std::to_string(mass_kg)});
      }
      const mjtNum* in = At(model.body_inertia, 3, b);
      if (!std::isfinite(in[0]) || !std::isfinite(in[1]) ||
          !std::isfinite(in[2]) || !(in[0] > 0.0) || !(in[1] > 0.0) ||
          !(in[2] > 0.0)) {
        report.findings.push_back(
            {"body.positive_inertia",
             "body '" + bname + "' has non-positive diagonal inertia"});
        continue;
      }
      const double max_i = std::max({in[0], in[1], in[2]});
      const double eps = kInertiaTriangleRelEps * max_i;
      if (in[0] + in[1] + eps < in[2] || in[1] + in[2] + eps < in[0] ||
          in[2] + in[0] + eps < in[1]) {
        report.findings.push_back({"body.inertia_triangle",
                                   "body '" + bname +
                                       "' violates principal inertia triangle "
                                       "inequality (" +
                                       std::to_string(in[0]) + ", " +
                                       std::to_string(in[1]) + ", " +
                                       std::to_string(in[2]) + ")"});
      }
    }
  }

  DataPtr data(mj_makeData(&model));
  if (!data) {
    report.findings.push_back(
        {"startup.make_data", "mj_makeData failed for audit"});
    return report;
  }
  std::array<char, 512> err_buf{};
  if (!internal::RunGuardedMjForward(&model, data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.findings.push_back({"startup.forward", std::string(err_buf.data())});
    return report;
  }
  mj_checkPos(&model, data.get());
  mj_checkVel(&model, data.get());
  mj_checkAcc(&model, data.get());
  for (int w = 0; w < mjNWARNING; ++w) {
    if (data->warning[w].number > 0) {
      report.findings.push_back(
          {"startup.zero_warnings",
           internal::FormatWarningMessage(&model, data.get(), w,
                                          data->warning[w].lastinfo, false)});
    }
  }
  report.initial_contact_count = data->ncon;
  report.max_initial_penetration_m = MaxActivePenetrationM(*data);
  if (std::isfinite(options.max_initial_penetration_m) &&
      report.max_initial_penetration_m > options.max_initial_penetration_m) {
    report.findings.push_back(
        {"startup.initial_penetration",
         "initial penetration " +
             std::to_string(report.max_initial_penetration_m) +
             " m exceeds limit " +
             std::to_string(options.max_initial_penetration_m) + " m"});
  }
  return report;
}

DropSettleReport RunDropSettleAudit(const mjModel& model,
                                    const DropSettleOptions& options) {
  DropSettleReport report;
  const int jnt = FreeJointOfBody(model, options.target_body);
  if (jnt < 0) {
    report.failure = "target_body is not a free-joint body";
    return report;
  }
  const int target_root = model.body_rootid[options.target_body];
  const double mass_kg = model.body_subtreemass[target_root];
  const double gravity_mps2 = std::fabs(model.opt.gravity[2]);
  if (!std::isfinite(mass_kg) || !(mass_kg > 0.0) ||
      !std::isfinite(gravity_mps2) || !(gravity_mps2 > 0.0)) {
    report.failure = "target subtree mass or vertical gravity is non-positive";
    return report;
  }
  report.expected_weight_n = mass_kg * gravity_mps2;

  DataPtr data(mj_makeData(&model));
  if (!data) {
    report.failure = "mj_makeData failed";
    return report;
  }
  const int qpos_adr = model.jnt_qposadr[jnt];
  if (std::isfinite(options.drop_height_m) && options.drop_height_m > 0.0) {
    data->qpos[qpos_adr + 2] += options.drop_height_m;
  }
  std::array<char, 512> err_buf{};
  if (!internal::RunGuardedMjForward(&model, data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  const int steps = StepsForDuration(options.duration_s, model.opt.timestep);
  for (int s = 0; s < steps; ++s) {
    if (!internal::RunGuardedMjStep(&model, data.get(), err_buf.data(),
                                    err_buf.size())) {
      report.failure = err_buf.data();
      return report;
    }
    report.max_impact_penetration_m =
        std::max(report.max_impact_penetration_m, MaxActivePenetrationM(*data));
  }
  if (!internal::RunGuardedMjForward(&model, data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  report.settled_penetration_m = MaxActivePenetrationM(*data);
  report.warning_count = TotalWarnings(*data);
  if (!StateAllFinite(model, *data)) {
    report.failure = "non-finite state after drop settle";
    return report;
  }
  std::array<mjtNum, 6> vel{};
  mj_objectVelocity(&model, data.get(), mjOBJ_XBODY, options.target_body,
                    vel.data(), /*flg_local=*/0);
  report.settled_angular_radps = mju_norm3(vel.data());
  report.settled_linear_mps = mju_norm3(vel.data() + 3);
  report.settled_z_m = At(data->xpos, 3, options.target_body)[2];
  report.settled_normal_force_n =
      BodySubtreeVerticalNormalForceN(model, *data, target_root);

  if (report.warning_count > 0) {
    report.failure = "MuJoCo warnings raised during settle";
    return report;
  }
  if (report.max_impact_penetration_m > options.max_impact_penetration_m) {
    report.failure = "max impact penetration " +
                     std::to_string(report.max_impact_penetration_m) + " m > " +
                     std::to_string(options.max_impact_penetration_m) + " m";
    return report;
  }
  if (report.settled_penetration_m > options.max_settled_penetration_m) {
    report.failure = "settled penetration " +
                     std::to_string(report.settled_penetration_m) + " m > " +
                     std::to_string(options.max_settled_penetration_m) + " m";
    return report;
  }
  if (report.settled_linear_mps > options.max_settled_linear_mps ||
      report.settled_angular_radps > options.max_settled_angular_radps) {
    report.failure = "body failed to settle (lin=" +
                     std::to_string(report.settled_linear_mps) + " m/s, ang=" +
                     std::to_string(report.settled_angular_radps) + " rad/s)";
    return report;
  }
  const double rel_err =
      std::fabs(report.settled_normal_force_n - report.expected_weight_n) /
      report.expected_weight_n;
  if (rel_err > options.normal_force_rel_tol) {
    report.failure = "settled normal force " +
                     std::to_string(report.settled_normal_force_n) +
                     " N differs from mg " +
                     std::to_string(report.expected_weight_n) + " N";
    return report;
  }
  report.passed = true;
  return report;
}

TiltSweepReport RunTiltSweepAudit(const mjModel& model,
                                  const TiltSweepOptions& options) {
  TiltSweepReport report;
  const int jnt = FreeJointOfBody(model, options.target_body);
  if (jnt < 0) {
    report.failure = "target_body is not a free-joint body";
    return report;
  }
  if (!std::isfinite(options.max_tilt_deg) || !(options.max_tilt_deg > 0.0) ||
      !std::isfinite(options.step_tilt_deg) || !(options.step_tilt_deg > 0.0)) {
    report.failure = "invalid tilt sweep angles";
    return report;
  }
  ModelPtr m(mj_copyModel(nullptr, &model));
  if (!m) {
    report.failure = "mj_copyModel failed";
    return report;
  }
  // Brake internal articulated joints (e.g., swerve wheels/steer) so the sweep
  // measures tire-ground static friction rather than free-wheeling rollout.
  const int target_root = m->body_rootid[options.target_body];
  if (options.lock_internal_joints) {
    for (int j = 0; j < m->njnt; ++j) {
      if (j == jnt) continue;
      const int jb = m->jnt_bodyid[j];
      if (jb <= 0 || m->body_rootid[jb] != target_root) continue;
      if (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE) {
        continue;
      }
      const int dof = m->jnt_dofadr[j];
      if (dof >= 0 && dof < m->nv) {
        m->dof_damping[dof] = std::max(m->dof_damping[dof], kTiltBrakeDamping);
        m->dof_armature[dof] =
            std::max(m->dof_armature[dof], kTiltBrakeArmature);
      }
    }
  }
  DataPtr data(mj_makeData(m.get()));
  if (!data) {
    report.failure = "mj_makeData failed";
    return report;
  }
  const double g_mag = std::fabs(model.opt.gravity[2]) > 0.0
                           ? std::fabs(model.opt.gravity[2])
                           : kDefaultGravityMps2;
  const int settle_steps = StepsForDuration(options.settle_s, m->opt.timestep);
  const int hold_steps =
      StepsForDuration(options.hold_per_angle_s, m->opt.timestep);
  const int qpos_adr = m->jnt_qposadr[jnt];
  const int dof_adr = m->jnt_dofadr[jnt];
  constexpr std::array<std::array<double, 2>, 4> kDirs = {
      {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}}};

  std::array<char, 512> err_buf{};
  for (std::size_t axis = 0; axis < kDirs.size(); ++axis) {
    mj_resetData(m.get(), data.get());
    m->opt.gravity[0] = 0.0;
    m->opt.gravity[1] = 0.0;
    m->opt.gravity[2] = -g_mag;
    if (!internal::RunGuardedMjForward(m.get(), data.get(), err_buf.data(),
                                       err_buf.size())) {
      report.failure = err_buf.data();
      return report;
    }
    for (int s = 0; s < settle_steps; ++s) {
      if (!internal::RunGuardedMjStep(m.get(), data.get(), err_buf.data(),
                                      err_buf.size())) {
        report.failure = err_buf.data();
        return report;
      }
    }
    const double start_x = data->qpos[qpos_adr + 0];
    const double start_y = data->qpos[qpos_adr + 1];
    double slipped_deg = options.max_tilt_deg;
    constexpr double kTiltStepEpsDeg = 1e-9;
    const double raw_tilt_steps = std::floor(
        (options.max_tilt_deg + kTiltStepEpsDeg) / options.step_tilt_deg);
    if (!std::isfinite(raw_tilt_steps) || raw_tilt_steps < 0.0 ||
        raw_tilt_steps > static_cast<double>(std::numeric_limits<int>::max())) {
      report.failure = "invalid tilt sweep step count";
      return report;
    }
    const int max_tilt_steps = static_cast<int>(raw_tilt_steps);
    for (int step_idx = 1; step_idx <= max_tilt_steps; ++step_idx) {
      const double deg = static_cast<double>(step_idx) * options.step_tilt_deg;
      const double rad = deg * std::numbers::pi / kDegreesPerHalfTurn;
      m->opt.gravity[0] = g_mag * std::sin(rad) * kDirs[axis][0];
      m->opt.gravity[1] = g_mag * std::sin(rad) * kDirs[axis][1];
      m->opt.gravity[2] = -g_mag * std::cos(rad);
      for (int s = 0; s < hold_steps; ++s) {
        if (!internal::RunGuardedMjStep(m.get(), data.get(), err_buf.data(),
                                        err_buf.size())) {
          report.failure = err_buf.data();
          return report;
        }
      }
      if (!StateAllFinite(*m, *data)) {
        report.failure = "non-finite state during tilt sweep";
        return report;
      }
      const double disp =
          (data->qpos[qpos_adr + 0] - start_x) * kDirs[axis][0] +
          (data->qpos[qpos_adr + 1] - start_y) * kDirs[axis][1];
      const double tang_speed = data->qvel[dof_adr + 0] * kDirs[axis][0] +
                                data->qvel[dof_adr + 1] * kDirs[axis][1];
      if (disp >= options.slip_displacement_m ||
          tang_speed >= options.slip_speed_mps) {
        slipped_deg = deg;
        break;
      }
    }
    report.warning_count += TotalWarnings(*data);
    report.slip_angle_deg[axis] = slipped_deg;
    report.implied_mu[axis] =
        std::tan(slipped_deg * std::numbers::pi / kDegreesPerHalfTurn);
  }
  if (report.warning_count > 0) {
    report.failure = "MuJoCo warnings raised during tilt sweep";
    return report;
  }
  report.passed = true;
  return report;
}

PushEnergyReport RunPushAndEnergyAudit(const mjModel& model,
                                       const PushEnergyOptions& options) {
  PushEnergyReport report;
  const int jnt = FreeJointOfBody(model, options.target_body);
  if (jnt < 0) {
    report.failure = "target_body is not a free-joint body";
    return report;
  }
  ModelPtr m(mj_copyModel(nullptr, &model));
  if (!m) {
    report.failure = "mj_copyModel failed";
    return report;
  }
  m->opt.enableflags |= static_cast<int>(mjENBL_ENERGY);
  DataPtr data(mj_makeData(m.get()));
  if (!data) {
    report.failure = "mj_makeData failed";
    return report;
  }
  std::array<char, 512> err_buf{};
  if (!internal::RunGuardedMjForward(m.get(), data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  const int settle_steps = StepsForDuration(options.settle_s, m->opt.timestep);
  for (int s = 0; s < settle_steps; ++s) {
    if (!internal::RunGuardedMjStep(m.get(), data.get(), err_buf.data(),
                                    err_buf.size())) {
      report.failure = err_buf.data();
      return report;
    }
  }

  // Impart pure planar velocity along +X and verify passive dissipation.
  const int dof_adr = m->jnt_dofadr[jnt];
  data->qvel[dof_adr + 0] = options.push_speed_mps;
  data->qvel[dof_adr + 1] = 0.0;
  data->qvel[dof_adr + 2] = 0.0;
  if (!internal::RunGuardedMjForward(m.get(), data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  report.initial_energy_j = data->energy[0] + data->energy[1];
  report.peak_energy_j = report.initial_energy_j;
  report.initial_speed_mps =
      std::hypot(data->qvel[dof_adr + 0], data->qvel[dof_adr + 1]);

  const int steps = StepsForDuration(options.duration_s, m->opt.timestep);
  for (int s = 0; s < steps; ++s) {
    if (!internal::RunGuardedMjStep(m.get(), data.get(), err_buf.data(),
                                    err_buf.size())) {
      report.failure = err_buf.data();
      return report;
    }
    if (!StateAllFinite(*m, *data)) {
      report.failure = "non-finite state during passive push audit";
      return report;
    }
    const double energy_j = data->energy[0] + data->energy[1];
    if (!std::isfinite(energy_j)) {
      report.failure = "non-finite energy during passive push audit";
      return report;
    }
    report.peak_energy_j = std::max(report.peak_energy_j, energy_j);
  }
  if (!internal::RunGuardedMjForward(m.get(), data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  report.final_energy_j = data->energy[0] + data->energy[1];
  report.final_speed_mps =
      std::hypot(data->qvel[dof_adr + 0], data->qvel[dof_adr + 1]);
  report.warning_count = TotalWarnings(*data);

  if (report.warning_count > 0) {
    report.failure = "MuJoCo warnings raised during passive push audit";
    return report;
  }
  if (report.peak_energy_j >
      report.initial_energy_j + options.max_energy_increase_j) {
    report.failure = "passive energy grew from " +
                     std::to_string(report.initial_energy_j) + " J to " +
                     std::to_string(report.peak_energy_j) + " J";
    return report;
  }
  const double expected_max_speed_mps =
      report.initial_speed_mps * (1.0 - options.min_speed_decay_fraction);
  if (report.final_speed_mps > expected_max_speed_mps) {
    report.failure = "pushed body failed to decelerate (initial=" +
                     std::to_string(report.initial_speed_mps) +
                     " m/s, final=" + std::to_string(report.final_speed_mps) +
                     " m/s)";
    return report;
  }
  report.passed = true;
  return report;
}

ArticulationSweepReport RunArticulationSweepAudit(
    const mjModel& model, const ArticulationSweepOptions& options) {
  ArticulationSweepReport report;
  if (options.samples_per_joint < 2) {
    report.failure = "samples_per_joint must be >= 2";
    return report;
  }
  DataPtr data(mj_makeData(&model));
  if (!data) {
    report.failure = "mj_makeData failed";
    return report;
  }
  const int filter_root =
      options.root_body > 0 && options.root_body < model.nbody
          ? model.body_rootid[options.root_body]
          : -1;
  std::array<char, 512> err_buf{};
  for (int j = 0; j < model.njnt; ++j) {
    const int type = model.jnt_type[j];
    if (type != mjJNT_HINGE && type != mjJNT_SLIDE) continue;
    const int body = model.jnt_bodyid[j];
    if (filter_root > 0 && model.body_rootid[body] != filter_root) continue;
    if (model.jnt_limited[j] == 0) continue;
    const mjtNum* range = At(model.jnt_range, 2, j);
    if (!std::isfinite(range[0]) || !std::isfinite(range[1]) ||
        !(range[1] > range[0])) {
      continue;
    }
    const int qpos_adr = model.jnt_qposadr[j];
    ++report.joints_swept;
    for (int sample = 0; sample < options.samples_per_joint; ++sample) {
      mj_resetData(&model, data.get());
      const double frac = static_cast<double>(sample) /
                          static_cast<double>(options.samples_per_joint - 1);
      data->qpos[qpos_adr] = range[0] + frac * (range[1] - range[0]);
      if (!internal::RunGuardedMjForward(&model, data.get(), err_buf.data(),
                                         err_buf.size())) {
        report.failure = err_buf.data();
        return report;
      }
      if (!StateAllFinite(model, *data)) {
        report.failure = "non-finite state while sweeping joint '" +
                         ObjName(model, mjOBJ_JOINT, j) + "'";
        return report;
      }
      report.warning_count += TotalWarnings(*data);
      for (int c = 0; c < data->ncon; ++c) {
        const mjContact& con = data->contact[c];
        if (con.exclude != 0 || !(con.dist < 0.0)) continue;
        const int b0 = model.geom_bodyid[con.geom[0]];
        const int b1 = model.geom_bodyid[con.geom[1]];
        if (b0 <= 0 || b1 <= 0) continue;  // Ignore floor/world contacts.
        if (filter_root > 0 && (model.body_rootid[b0] != filter_root ||
                                model.body_rootid[b1] != filter_root)) {
          continue;
        }
        report.max_self_penetration_m =
            std::max(report.max_self_penetration_m, -con.dist);
      }
    }
  }
  if (report.warning_count > 0) {
    report.failure = "MuJoCo warnings raised during articulation sweep";
    return report;
  }
  if (report.max_self_penetration_m > options.max_self_penetration_m) {
    report.failure = "self-collision penetration " +
                     std::to_string(report.max_self_penetration_m) + " m > " +
                     std::to_string(options.max_self_penetration_m) + " m";
    return report;
  }
  report.passed = true;
  return report;
}

ThinSlabReport RunThinSlabTunnelingAudit(const mjModel& reference_model,
                                         const ThinSlabOptions& options) {
  ThinSlabReport report;
  report.slab_x_m = kSlabCenterXM;
  if (!std::isfinite(options.launch_speed_mps) ||
      !(options.launch_speed_mps > 0.0) ||
      !std::isfinite(options.piece_radius_m) ||
      !(options.piece_radius_m > 0.0) ||
      !std::isfinite(options.piece_mass_kg) || !(options.piece_mass_kg > 0.0) ||
      !std::isfinite(options.slab_thickness_m) ||
      !(options.slab_thickness_m > 0.0)) {
    report.failure = "invalid thin-slab audit options";
    return report;
  }

  SpecPtr spec(mj_makeSpec());
  if (!spec) {
    report.failure = "mj_makeSpec failed";
    return report;
  }
  spec->option = reference_model.opt;
  spec->option.gravity[0] = 0.0;
  spec->option.gravity[1] = 0.0;
  spec->option.gravity[2] = 0.0;
  spec->option.enableflags &= ~static_cast<int>(mjENBL_SLEEP);
  spec->option.disableflags |= static_cast<int>(mjDSBL_AUTORESET);
  spec->memory = reference_model.narena;

  mjsBody* world = mjs_findBody(spec.get(), "world");
  if (world == nullptr) {
    report.failure = "thin-slab spec missing worldbody";
    return report;
  }
  mjsGeom* slab = mjs_addGeom(world, nullptr);
  slab->type = mjGEOM_BOX;
  slab->pos[0] = kSlabCenterXM;
  slab->pos[1] = 0.0;
  slab->pos[2] = kSlabCenterZM;
  slab->size[0] = 0.5 * options.slab_thickness_m;
  slab->size[1] = kSlabHalfWidthM;
  slab->size[2] = kSlabHalfHeightM;
  slab->contype = 1;
  slab->conaffinity = 0;
  slab->solref[0] = kSlabSolrefTimeconstS;
  slab->solref[1] = kSlabSolrefDampratio;
  mjs_setName(slab->element, "thin_slab");

  mjsBody* proj = mjs_addBody(world, nullptr);
  proj->pos[0] = kSlabCenterXM - kLaunchStartOffsetM;
  proj->pos[1] = 0.0;
  proj->pos[2] = kSlabCenterZM;
  mjs_setName(proj->element, "projectile");
  mjsJoint* free_jnt = mjs_addJoint(proj, nullptr);
  free_jnt->type = mjJNT_FREE;
  mjs_setName(free_jnt->element, "projectile_joint");
  mjsGeom* ball = mjs_addGeom(proj, nullptr);
  ball->type = mjGEOM_SPHERE;
  ball->size[0] = options.piece_radius_m;
  ball->mass = options.piece_mass_kg;
  ball->contype = 2;
  ball->conaffinity = 15;
  ball->solref[0] = kPieceSolrefTimeconstS;
  ball->solref[1] = kPieceSolrefDampratio;
  mjs_setName(ball->element, "projectile_geom");

  ModelPtr m(mj_compile(spec.get(), nullptr));
  if (!m) {
    report.failure =
        std::string("thin-slab compile failed: ") + mjs_getError(spec.get());
    return report;
  }
  DataPtr data(mj_makeData(m.get()));
  if (!data) {
    report.failure = "mj_makeData failed";
    return report;
  }
  data->qvel[0] = options.launch_speed_mps;
  std::array<char, 512> err_buf{};
  if (!internal::RunGuardedMjForward(m.get(), data.get(), err_buf.data(),
                                     err_buf.size())) {
    report.failure = err_buf.data();
    return report;
  }
  const int steps = StepsForDuration(options.duration_s, m->opt.timestep);
  double min_rebound_vx = 0.0;
  for (int s = 0; s < steps; ++s) {
    if (!internal::RunGuardedMjStep(m.get(), data.get(), err_buf.data(),
                                    err_buf.size())) {
      report.failure = err_buf.data();
      return report;
    }
    if (!StateAllFinite(*m, *data)) {
      report.failure = "non-finite state during thin-slab impact";
      return report;
    }
    report.max_x_m = std::max(report.max_x_m, data->qpos[0]);
    report.max_penetration_m =
        std::max(report.max_penetration_m, MaxActivePenetrationM(*data));
    if (data->qvel[0] < min_rebound_vx) min_rebound_vx = data->qvel[0];
  }
  report.warning_count = TotalWarnings(*data);
  report.tunneled = report.max_x_m >= kSlabCenterXM;
  report.bounce_ratio = std::fabs(min_rebound_vx) / options.launch_speed_mps;

  if (report.warning_count > 0) {
    report.failure = "MuJoCo warnings raised during thin-slab impact";
    return report;
  }
  if (report.tunneled) {
    report.failure = "projectile tunneled through thin slab (max_x=" +
                     std::to_string(report.max_x_m) +
                     " m >= slab_x=" + std::to_string(kSlabCenterXM) + " m)";
    return report;
  }
  if (report.max_penetration_m > options.max_penetration_m) {
    report.failure = "impact penetration " +
                     std::to_string(report.max_penetration_m) + " m > " +
                     std::to_string(options.max_penetration_m) + " m";
    return report;
  }
  if (report.bounce_ratio > options.max_bounce_ratio) {
    report.failure = "bounce ratio " + std::to_string(report.bounce_ratio) +
                     " > " + std::to_string(options.max_bounce_ratio);
    return report;
  }
  report.passed = true;
  return report;
}

}  // namespace talos::simulation::mujoco
