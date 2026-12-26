#include "talOS/simulation/mujoco/plant.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csetjmp>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <mutex>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "talOS/hardware/gateway.h"
#include "talOS/simulation/mujoco/plant_internal.h"
#include "talOS/simulation/mujoco/world_rules_internal.h"

namespace talos::simulation::mujoco {

namespace {

using hardware::sim::PlantMotor;
using internal::At;
using internal::IsHorizontalAxis;
using internal::IsUnitZAxis;
using internal::kTwoPi;
using internal::Refuse;
using internal::Yaw;

// mjData::qpos and qvel entries of a free joint.
constexpr int kFreeJointQposCount = 7;
constexpr int kFreeJointDofCount = 6;

// What mjs_attach warns on every attach with an empty prefix (3.17.0
// user_api.cc), which MakePlant does by design.
constexpr std::string_view kEmptyPrefixWarning =
    "Attaching a spec with an empty prefix";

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

// MuJoCo's log handler before InstallMujocoProcessHandlers replaced it.
std::atomic<mjfLogHandler> previous_log_handler{nullptr};
std::mutex log_handler_install_mutex;

// Thread-local error trap armed around mj_step / mj_forward so a MuJoCo engine
// error fails only the active MujocoPlant instead of calling std::exit(1) in a
// multi-env / RL process. Unarmed raw mju_error calls still print and exit 1
// as MuJoCo requires (error handlers must not return).
struct ErrorTrap {
  bool active{false};
  std::jmp_buf env{};
  mjData* data{nullptr};
  char* out{nullptr};
  std::size_t cap{0};
};
thread_local ErrorTrap tls_error_trap{};

void GatewayLogHandler(const mjLogMessage* message) {
  if (message == nullptr) return;
  if (message->level == mjLOG_ERROR) {
    const char* func = message->func != nullptr ? message->func : "";
    const char* in_prefix = message->func != nullptr ? " in " : "";
    const char* subject = message->subject;
    std::fprintf(stderr, "mujoco plant: MuJoCo error%s%s: %s\n", in_prefix,
                 func, subject);
    std::fflush(stderr);
    if (tls_error_trap.active) {
      if (tls_error_trap.out != nullptr && tls_error_trap.cap > 0) {
        std::snprintf(tls_error_trap.out, tls_error_trap.cap,
                      "mujoco engine error%s%s: %s", in_prefix, func, subject);
      }
      mjData* const trapped_data = tls_error_trap.data;
      tls_error_trap.active = false;
      tls_error_trap.data = nullptr;
      // If mju_error fired on the calling thread during mju_dispatch, stop and
      // join all MuJoCo worker threads BEFORE longjmp unwinds dispatch's stack
      // frame, ~ScopedSolverOverride() mutates m->opt, or Reset() clears
      // mjData.
      if (trapped_data != nullptr && trapped_data->threadlock != 0) {
        mju_threadpool(trapped_data, 0);
        trapped_data->threadlock = 0;
        trapped_data->pstack = 0;
      }
      std::longjmp(tls_error_trap.env, 1);
    }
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

bool RunGuardedMjCall(void (*fn)(const mjModel*, mjData*), const mjModel* m,
                      mjData* d, char* err_buf, std::size_t err_cap) noexcept {
  if (err_buf != nullptr && err_cap > 0) err_buf[0] = '\0';
  tls_error_trap.data = d;
  tls_error_trap.out = err_buf;
  tls_error_trap.cap = err_cap;
  tls_error_trap.active = true;
  if (setjmp(tls_error_trap.env) != 0) {
    tls_error_trap.active = false;
    tls_error_trap.data = nullptr;
    tls_error_trap.out = nullptr;
    tls_error_trap.cap = 0;
    return false;
  }
  fn(m, d);
  tls_error_trap.active = false;
  tls_error_trap.data = nullptr;
  tls_error_trap.out = nullptr;
  tls_error_trap.cap = 0;
  return true;
}

// RAII guard temporarily overriding m->opt.solver and m->opt.iterations during
// mj_step2 for adaptive large-island CG fallback. Only mutates the mjModel
// option header (m->buffer stays untouched) and unconditionally restores both
// fields on return, including after a guarded mj_step2 longjmp failure.
struct ScopedSolverOverride {
  mjModel* model;
  int saved_solver;
  int saved_iterations;
  ScopedSolverOverride(mjModel* m, int solver, int iterations) noexcept
      : model(m),
        saved_solver(m->opt.solver),
        saved_iterations(m->opt.iterations) {
    m->opt.solver = solver;
    m->opt.iterations = iterations;
  }
  ~ScopedSolverOverride() noexcept {
    model->opt.solver = saved_solver;
    model->opt.iterations = saved_iterations;
  }
  ScopedSolverOverride(const ScopedSolverOverride&) = delete;
  ScopedSolverOverride& operator=(const ScopedSolverOverride&) = delete;
};

}  // namespace

namespace internal {

bool RunGuardedMjStep(const mjModel* m, mjData* d, char* err_buf,
                      std::size_t err_cap) noexcept {
  return RunGuardedMjCall(mj_step, m, d, err_buf, err_cap);
}

AdaptiveStepResult StepSubstepWithAdaptiveFallback(
    mjModel* m, mjData* d, char* err_buf, std::size_t err_cap) noexcept {
  AdaptiveStepResult result{.ok = false,
                            .active_iterations = m->opt.iterations,
                            .used_cg_fallback = false};
  if (m->opt.solver != mjSOL_NEWTON || m->opt.integrator == mjINT_RK4) {
    result.ok = RunGuardedMjCall(mj_step, m, d, err_buf, err_cap);
    return result;
  }
  if (!RunGuardedMjCall(mj_step1, m, d, err_buf, err_cap)) {
    return result;
  }
  int max_island_trees = 0;
  // Constraint rows of the largest island that is big enough for them to
  // matter.
  int max_island_nefc = 0;
  if (d->nisland > 0 && d->island_ntree != nullptr &&
      d->island_nefc != nullptr) {
    for (int island = 0; island < d->nisland; ++island) {
      const int trees = d->island_ntree[island];
      max_island_trees = std::max(max_island_trees, trees);
      if (trees >= kAdaptiveCgMinTreesForConstraints) {
        max_island_nefc = std::max(max_island_nefc, d->island_nefc[island]);
      }
    }
  } else {
    max_island_nefc = d->nefc;
  }
  result.used_cg_fallback = (max_island_trees > kAdaptiveCgMaxIslandTrees) ||
                            (max_island_nefc > kAdaptiveCgMaxConstraints);
  if (result.used_cg_fallback) {
    const int cg_iterations =
        std::min(m->opt.iterations, kAdaptiveCgIterations);
    result.active_iterations = cg_iterations;
    ScopedSolverOverride solver_guard(m, mjSOL_CG, cg_iterations);
    result.ok = RunGuardedMjCall(mj_step2, m, d, err_buf, err_cap);
    return result;
  }
  result.ok = RunGuardedMjCall(mj_step2, m, d, err_buf, err_cap);
  return result;
}

bool RunGuardedMjForward(const mjModel* m, mjData* d, char* err_buf,
                         std::size_t err_cap) noexcept {
  return RunGuardedMjCall(mj_forward, m, d, err_buf, err_cap);
}

}  // namespace internal

void InstallMujocoProcessHandlers() {
  std::lock_guard<std::mutex> lock(log_handler_install_mutex);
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

MujocoPlant::MujocoPlant() = default;
MujocoPlant::~MujocoPlant() {
  if (data_ != nullptr && solver_worker_threads_ > 0) {
    mju_threadpool(data_.get(), 0);
  }
}

std::unique_ptr<MujocoPlant> MakePlant(const PlantModel& model,
                                       std::span<const PlantMotor> motors) {
  InstallMujocoProcessHandlers();
  const std::string& robot_file = model.robot_xml;
  internal::CompiledWorld compiled = internal::CompileWorld(model, motors);

  std::unique_ptr<MujocoPlant> plant(new MujocoPlant());
  plant->model_ = std::move(compiled.model);
  plant->root_body_ = compiled.root_body;
  plant->start_yaw_rad_ = model.start_yaw_rad;
  plant->actuators_.reserve(compiled.actuators.size());
  for (internal::CompiledActuatorSpec& spec_entry : compiled.actuators) {
    MujocoPlant::Actuator entry;
    entry.motor = std::move(spec_entry.motor);
    entry.gear = spec_entry.gear;
    entry.no_load_damping_nm_per_radps =
        spec_entry.no_load_damping_nm_per_radps;
    entry.bemf_id = spec_entry.bemf_id;
    plant->actuators_.push_back(std::move(entry));
  }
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
           std::to_string(model.arena_bytes) + " bytes)");
  }
  // Default (0 or 1) stays single-threaded to avoid MuJoCo's busy-spinning
  // mju_dispatch barrier convoying under host CPU contention; explicit
  // solver_threads > 1 attaches (solver_threads - 1) worker threads.
  if (model.solver_threads > 1) {
    const int worker_threads = model.solver_threads - 1;
    mju_threadpool(plant->data_.get(), worker_threads);
    plant->solver_worker_threads_ = worker_threads;
  }
  plant->contact_filter_ = std::make_unique<internal::ContactFilterState>();
  plant->contact_filter_->Init(*m, plant->data_.get());
  static_assert(std::is_same_v<mjtNum, double>,
                "qpos_snapshot_/qvel_snapshot_ must match mjtNum layout");
  if (m->nq > 0) plant->qpos_snapshot_.resize(static_cast<std::size_t>(m->nq));
  if (m->nv > 0) {
    plant->qvel_snapshot_.resize(static_cast<std::size_t>(m->nv));
    plant->bemf_qfrc_deltas_.reserve(static_cast<std::size_t>(m->nv) +
                                     plant->actuators_.size() * 2);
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
    if (actuator.bemf_id < 0 || actuator.bemf_id >= m->nactuator) {
      Refuse(robot_file + ": compiled back-EMF companion for actuator '" +
             actuator.motor + "' is missing or out of range");
    }
    actuator.ctrl = m->actuator_ctrladr[actuator.id];
    actuator.output = m->actuator_outadr[actuator.id];
    actuator.bemf_ctrl = m->actuator_ctrladr[actuator.bemf_id];
    if (actuator.ctrl < 0 || actuator.ctrl >= m->nu || actuator.output < 0 ||
        actuator.output >= m->nout || actuator.bemf_ctrl < 0 ||
        actuator.bemf_ctrl >= m->nu) {
      Refuse(robot_file + ": compiled actuator '" + actuator.motor +
             "' has an out-of-range control or output index");
    }
    actuator.is_joint = (m->actuator_trntype[actuator.id] == mjTRN_JOINT);
    if (actuator.is_joint) {
      const int jnt = *At(m->actuator_trnid, 2, actuator.id);
      if (jnt < 0 || jnt >= m->njnt) {
        Refuse(robot_file + ": compiled actuator '" + actuator.motor +
               "' has an out-of-range target joint");
      }
      actuator.joint_dof = m->jnt_dofadr[jnt];
      actuator.joint_gear = At(m->actuator_gear, 6, actuator.id)[0];
    } else {
      plant->has_tendon_actuator_ = true;
    }
    actuator.target = JointOrTendon(m, actuator.id);
  }
  const int root = plant->root_body_;
  const int root_jnt = m->body_jntadr[root];
  plant->root_free_ = m->body_jntnum[root] > 0 && root_jnt >= 0 &&
                      root_jnt < m->njnt && m->jnt_type[root_jnt] == mjJNT_FREE;

  mjData* d = plant->data_.get();
  {
    internal::ScopedContactFilter filter_guard(plant->contact_filter_.get(), d);
    std::array<char, 512> err_buf{};
    if (!internal::RunGuardedMjForward(m, d, err_buf.data(), err_buf.size())) {
      Refuse("compiling " + robot_file +
             ": initial mj_forward failed: " + std::string(err_buf.data()));
    }
    mj_checkPos(m, d);
    mj_checkVel(m, d);
    mj_checkAcc(m, d);
  }
  // Fail closed on startup warnings instead of silently absorbing them into
  // the baseline warning counts.
  constexpr std::array<int, 7> kStartupFatalWarnings = {
      mjWARN_INERTIA, mjWARN_CONTACTFULL, mjWARN_CNSTRFULL, mjWARN_BADQPOS,
      mjWARN_BADQVEL, mjWARN_BADQACC,     mjWARN_BADCTRL,
  };
  for (const int warning : kStartupFatalWarnings) {
    if (d->warning[warning].number > 0) {
      Refuse("compiling " + robot_file + ": startup " +
             internal::FormatWarningMessage(
                 m, d, warning, d->warning[warning].lastinfo, false));
    }
  }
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
  plant->UpdateHealthMetrics();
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
  plant->BuildRayIndex();
  plant->BuildLeafFreeBodyIndex();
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
    } else if (input.ranging) {
      return refuse(device, "bind_world_input",
                    "sensor '" + sensor + "' is not a rangefinder");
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

void MujocoPlant::BuildLeafFreeBodyIndex() {
  const mjModel* m = model_.get();
  leaf_free_bodies_.clear();
  qpos_to_leaf_.assign(m->nq > 0 ? static_cast<std::size_t>(m->nq) : 0, -1);
  dof_to_leaf_.assign(m->nv > 0 ? static_cast<std::size_t>(m->nv) : 0, -1);
  if (m->nbody <= 1) return;

  std::vector<uint8_t> disqualified(static_cast<std::size_t>(m->nbody), 0);
  disqualified[0] = 1;
  // Disqualify any body that has child bodies, sites, cameras, or lights.
  for (int b = 1; b < m->nbody; ++b) {
    const int p = m->body_parentid[b];
    if (p > 0 && p < m->nbody) disqualified[static_cast<std::size_t>(p)] = 1;
  }
  for (int s = 0; s < m->nsite; ++s) {
    const int b = m->site_bodyid[s];
    if (b > 0 && b < m->nbody) disqualified[static_cast<std::size_t>(b)] = 1;
  }
  for (int c = 0; c < m->ncam; ++c) {
    const int b = m->cam_bodyid[c];
    if (b > 0 && b < m->nbody) disqualified[static_cast<std::size_t>(b)] = 1;
    const int tb = m->cam_targetbodyid[c];
    if (tb > 0 && tb < m->nbody) disqualified[static_cast<std::size_t>(tb)] = 1;
  }
  for (int l = 0; l < m->nlight; ++l) {
    const int b = m->light_bodyid[l];
    if (b > 0 && b < m->nbody) disqualified[static_cast<std::size_t>(b)] = 1;
    const int tb = m->light_targetbodyid[l];
    if (tb > 0 && tb < m->nbody) disqualified[static_cast<std::size_t>(tb)] = 1;
  }
  for (int w = 0; w < m->nwrap; ++w) {
    const int obj = m->wrap_objid[w];
    if (m->wrap_type[w] == mjWRAP_JOINT && obj >= 0 && obj < m->njnt) {
      const int b = m->jnt_bodyid[obj];
      if (b > 0 && b < m->nbody) disqualified[static_cast<std::size_t>(b)] = 1;
    } else if ((m->wrap_type[w] == mjWRAP_SPHERE ||
                m->wrap_type[w] == mjWRAP_CYLINDER) &&
               obj >= 0 && obj < m->ngeom) {
      const int b = m->geom_bodyid[obj];
      if (b > 0 && b < m->nbody) disqualified[static_cast<std::size_t>(b)] = 1;
    }
  }

  for (int b = 1; b < m->nbody; ++b) {
    if (disqualified[static_cast<std::size_t>(b)]) continue;
    if (m->body_parentid[b] != 0 || m->body_rootid[b] != b) continue;
    if (m->body_jntnum[b] != 1) continue;
    const int jnt = m->body_jntadr[b];
    if (jnt < 0 || jnt >= m->njnt || m->jnt_type[jnt] != mjJNT_FREE) continue;
    const int qpos = m->jnt_qposadr[jnt];
    const int dof = m->jnt_dofadr[jnt];
    if (qpos < 0 || qpos + 7 > m->nq || dof < 0 || dof + 6 > m->nv) continue;
    const int idx = static_cast<int>(leaf_free_bodies_.size());
    leaf_free_bodies_.push_back(LeafFreeBody{
        .body = b,
        .jnt = jnt,
        .qpos = qpos,
        .dof = dof,
        .geom_start = m->body_geomadr[b],
        .geom_num = m->body_geomnum[b],
    });
    for (std::size_t k = 0; k < 7; ++k) {
      qpos_to_leaf_[static_cast<std::size_t>(qpos) + k] = idx;
    }
    for (std::size_t k = 0; k < 6; ++k) {
      dof_to_leaf_[static_cast<std::size_t>(dof) + k] = idx;
    }
  }
  leaf_dirty_.assign(leaf_free_bodies_.size(), 0);
}

bool MujocoPlant::HasFreeRootJoint() const {
  if (!root_free_) return false;
  const mjModel* m = model_.get();
  const int joint = m->body_jntadr[root_body_];
  if (joint < 0 || joint >= m->njnt || m->jnt_type[joint] != mjJNT_FREE) {
    return false;
  }
  const int qpos = m->jnt_qposadr[joint];
  const int dof = m->jnt_dofadr[joint];
  return qpos >= 0 && qpos + kFreeJointQposCount <= m->nq && dof >= 0 &&
         dof + kFreeJointDofCount <= m->nv;
}

void MujocoPlant::PlaceRoot(const ChassisPose& pose) {
  constexpr int kQuatOffset = 3;
  constexpr std::size_t kQuatSize = 4;
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  const int qpos = m->jnt_qposadr[m->body_jntadr[root_body_]];
  // Rotate the compiled initial root quaternion by (yaw - start_yaw_rad_)
  // about +Z.
  d->qpos[qpos] = pose.x_m;
  d->qpos[qpos + 1] = pose.y_m;
  d->qpos[qpos + 2] = m->qpos0[qpos + 2];
  const double half_dyaw = 0.5 * (pose.yaw_rad - start_yaw_rad_);
  const std::array<mjtNum, kQuatSize> q_delta = {std::cos(half_dyaw), 0.0, 0.0,
                                                 std::sin(half_dyaw)};
  mju_mulQuat(d->qpos + qpos + kQuatOffset, q_delta.data(),
              m->qpos0 + qpos + kQuatOffset);
  mju_normalize4(d->qpos + qpos + kQuatOffset);
}

MujocoPlant::WheelAngles MujocoPlant::ReadWheelAngles() const {
  WheelAngles angles;
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    angles.steer_rad[i] = data_->qpos[wheels_[i].steer_qpos_adr];
    angles.drive_rad[i] =
        data_->qpos
            [model_->jnt_qposadr[model_->dof_jntid[wheels_[i].drive_dof_adr]]];
  }
  return angles;
}

void MujocoPlant::SetWheelAngles(const WheelAngles& angles) {
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    data_->qpos[wheels_[i].steer_qpos_adr] = angles.steer_rad[i];
    data_->qpos
        [model_->jnt_qposadr[model_->dof_jntid[wheels_[i].drive_dof_adr]]] =
        angles.drive_rad[i];
  }
}

bool MujocoPlant::Reset(uint64_t seed) { return ResetTo(seed, std::nullopt); }

bool MujocoPlant::RestartMatch(double x_m, double y_m, double yaw_rad) {
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad) ||
      !HasFreeRootJoint()) {
    return false;
  }
  return ResetTo(/*seed=*/0,
                 ChassisPose{.x_m = x_m, .y_m = y_m, .yaw_rad = yaw_rad});
}

bool MujocoPlant::TeleportChassis(double x_m, double y_m, double yaw_rad) {
  if (failed_ || in_hook_ || !root_free_) return false;
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad)) {
    return false;
  }
  if (!HasFreeRootJoint()) return false;
  const mjModel* m = model_.get();
  mjData* d = data_.get();
  constexpr int kBallJointDofCount = 3;
  constexpr int kScalarJointDofCount = 1;
  constexpr std::size_t kQuatSize = 4;
  constexpr std::size_t kEngineErrorBytes = 512;

  PlaceRoot({.x_m = x_m, .y_m = y_m, .yaw_rad = yaw_rad});

  // Zero velocities, accelerations, and solver warmstarts across the robot
  // subtree so residual wheel spin or prior contact impulses never disturb the
  // staged chassis, while preserving child joint qpos (wheel/steer encoders).
  for (int j = 0; j < m->njnt; ++j) {
    const int body = m->jnt_bodyid[j];
    if (body <= 0 || body >= m->nbody || m->body_rootid[body] != root_body_) {
      continue;
    }
    const int j_dof = m->jnt_dofadr[j];
    const int dof_count = m->jnt_type[j] == mjJNT_FREE   ? kFreeJointDofCount
                          : m->jnt_type[j] == mjJNT_BALL ? kBallJointDofCount
                                                         : kScalarJointDofCount;
    for (int k = 0; k < dof_count && j_dof >= 0 && j_dof + k < m->nv; ++k) {
      const int dof = j_dof + k;
      d->qvel[dof] = 0.0;
      d->qacc[dof] = 0.0;
      d->qacc_warmstart[dof] = 0.0;
    }
  }
  for (int u = 0; u < m->nu; ++u) {
    d->ctrl[u] = 0.0;
  }
  bemf_qfrc_deltas_.clear();

  internal::ScopedContactFilter filter_guard(contact_filter_.get(), d);
  std::array<char, kEngineErrorBytes> engine_err{};
  if (!internal::RunGuardedMjForward(m, d, engine_err.data(),
                                     engine_err.size())) {
    std::snprintf(failure_.data(), failure_.size(),
                  "mujoco plant: TeleportChassis mj_forward failed: %s",
                  engine_err.data());
    failed_ = true;
    return false;
  }
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  mj_checkAcc(m, d);
  constexpr std::array<int, 6> kTeleportFatalWarnings = {
      mjWARN_CONTACTFULL, mjWARN_CNSTRFULL, mjWARN_BADQPOS,
      mjWARN_BADQVEL,     mjWARN_BADQACC,   mjWARN_BADCTRL,
  };
  for (const int warning : kTeleportFatalWarnings) {
    if (d->warning[warning].number != warnings_[warning]) {
      Fail(warning, d->warning[warning].lastinfo);
      return false;
    }
  }
  raw_yaw_rad_ = Yaw(At(d->xquat, kQuatSize, root_body_));
  chassis_.yaw_rad = yaw_rad + std::remainder(raw_yaw_rad_ - yaw_rad, kTwoPi);
  Refresh(/*pos_kinematics_fresh=*/true, /*vel_kinematics_fresh=*/true);
  step_kinematics_fresh_ = true;
  for (std::size_t b = 0; b < bound_.size(); ++b) {
    overspeed_[b] = std::fabs(rotors_[bound_[b].motor].velocity_rps) >
                    hardware::Gateway::kMaxRotorRps;
  }
  return true;
}

}  // namespace talos::simulation::mujoco
