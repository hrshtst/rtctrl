#include "rtctrl/arm/sim_arm.hpp"

#include "rtctrl/arm/link_force_log.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace rtctrl::arm {

using model::kCanonicalDof;
using model::kModelDof;
using model::ZVector;

namespace {

double axisInertia(rkChain* chain, int link_id) {
  // The link's moment of inertia about its own joint axis (z in the
  // link frame, roki's revolute convention): I_zz about the COM plus
  // the parallel-axis term. Distal links are not included, which only
  // underestimates — safe for a stability-bounded damping coefficient.
  rkLink* link = rkChainLink(chain, link_id);
  const zMat3D* inertia = rkLinkInertia(link);
  const zVec3D* com = rkLinkCOM(link);
  const double mass = rkLinkMass(link);
  return inertia->c.zz + mass * (com->c.x * com->c.x + com->c.y * com->c.y);
}

// An optional canonical per-joint vector: empty, or exactly 8 finite
// entries, each > 0 (positive) or >= 0 (otherwise).
void checkJointVector(const std::vector<double>& values, const char* name,
                      bool positive) {
  if (values.empty()) return;
  if (static_cast<int>(values.size()) != kCanonicalDof) {
    throw std::invalid_argument(std::string("SimArm: ") + name +
                                " must have 8 entries");
  }
  for (const double value : values) {
    if (!std::isfinite(value) || (positive ? value <= 0.0 : value < 0.0)) {
      throw std::invalid_argument(
          std::string("SimArm: ") + name + " entries must be finite and " +
          (positive ? "positive" : "non-negative"));
    }
  }
}

// a x = b for a small dense system (n <= N) by Gaussian elimination with
// partial pivoting, in place: b becomes x. False on a zero pivot.
template <int N>
bool solveSmall(int n, double (&a)[N][N], double (&b)[N]) {
  for (int k = 0; k < n; ++k) {
    int p = k;
    for (int r = k + 1; r < n; ++r) {
      if (std::fabs(a[r][k]) > std::fabs(a[p][k])) p = r;
    }
    if (a[p][k] == 0.0) return false;
    if (p != k) {
      std::swap(a[p], a[k]);
      std::swap(b[p], b[k]);
    }
    for (int r = k + 1; r < n; ++r) {
      const double m = a[r][k] / a[k][k];
      for (int c = k; c < n; ++c) a[r][c] -= m * a[k][c];
      b[r] -= m * b[k];
    }
  }
  for (int k = n - 1; k >= 0; --k) {
    double s = b[k];
    for (int c = k + 1; c < n; ++c) s -= a[k][c] * b[c];
    b[k] = s / a[k][k];
  }
  return true;
}

}  // namespace

SimArm::SimArm(Options options)
    : options_(std::move(options)),
      model_(options_.model_path),
      map_(model_) {
  if (static_cast<int>(options_.effort_limit8.size()) != kCanonicalDof) {
    throw std::invalid_argument("SimArm: effort_limit8 must have 8 entries");
  }
  checkJointVector(options_.kp8, "kp8", true);
  checkJointVector(options_.kd8, "kd8", false);
  checkJointVector(options_.fc8, "fc8", false);
  checkJointVector(options_.fv8, "fv8", false);
  if (!std::isfinite(options_.friction_v0) || options_.friction_v0 <= 0.0) {
    throw std::invalid_argument(
        "SimArm: friction_v0 must be finite and positive");
  }
  for (int i = 0; i < kCanonicalDof; ++i) {
    kp8_[i] = options_.kp8.empty() ? options_.kp : options_.kp8[i];
    kd8_[i] = options_.kd8.empty() ? options_.kd : options_.kd8[i];
    fc8_[i] = options_.fc8.empty() ? 0.0 : options_.fc8[i];
    fv8_[i] = options_.fv8.empty() ? 0.0 : options_.fv8[i];
  }
  smooth_friction_ = !options_.fc8.empty() || !options_.fv8.empty();
  if (!options_.numeric_damping_ratio8.empty() &&
      static_cast<int>(options_.numeric_damping_ratio8.size()) !=
          kCanonicalDof) {
    throw std::invalid_argument(
        "SimArm: numeric_damping_ratio8 must have 8 entries");
  }
  if (!options_.reflected_inertia8.empty() &&
      static_cast<int>(options_.reflected_inertia8.size()) != kCanonicalDof) {
    throw std::invalid_argument(
        "SimArm: reflected_inertia8 must have 8 entries");
  }
  const std::vector<double>& fs = options_.static_friction8;
  const std::vector<double>& fk = options_.kinetic_friction8;
  if (!fs.empty() || !fk.empty()) {
    if (static_cast<int>(fs.size()) != kCanonicalDof ||
        static_cast<int>(fk.size()) != kCanonicalDof) {
      throw std::invalid_argument(
          "SimArm: static_friction8 and kinetic_friction8 must both have 8 "
          "entries or both be empty");
    }
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (!std::isfinite(fs[i]) || !std::isfinite(fk[i]) || fs[i] < 0.0 ||
          fk[i] < 0.0) {
        throw std::invalid_argument(
            "SimArm: friction entries must be finite and >= 0");
      }
      if (fk[i] > fs[i]) {
        throw std::invalid_argument(
            "SimArm: kinetic_friction8 must not exceed static_friction8");
      }
    }
    if (fs[kCanonicalDof - 1] != 0.0 || fk[kCanonicalDof - 1] != 0.0) {
      throw std::invalid_argument(
          "SimArm: the gripper's friction (entry 7) must be 0");
    }
  }
  // The friction that follows the load: each list empty or 8 entries.
  const std::vector<double>* load_lists[] = {
      &options_.kinetic_lower_friction8, &options_.kinetic_load_lift8,
      &options_.kinetic_load_lower8, &options_.static_load_lift8,
      &options_.static_load_lower8};
  for (const std::vector<double>* list : load_lists) {
    if (list->empty()) continue;
    load_friction_ = true;
    if (static_cast<int>(list->size()) != kCanonicalDof) {
      throw std::invalid_argument(
          "SimArm: kinetic_lower_friction8, kinetic_load_lift8, "
          "kinetic_load_lower8, static_load_lift8 and static_load_lower8 "
          "must each have 8 entries or be empty");
    }
  }
  if (load_friction_) {
    if (fs.empty()) {
      throw std::invalid_argument(
          "SimArm: friction that follows the load needs static_friction8 "
          "and kinetic_friction8");
    }
    // entry i of a list, 0 for an empty one
    auto at = [](const std::vector<double>& list, int i) {
      return list.empty() ? 0.0 : list[i];
    };
    for (int i = 0; i < kCanonicalDof; ++i) {
      const double k_lower = options_.kinetic_lower_friction8.empty()
                                 ? fk[i]
                                 : options_.kinetic_lower_friction8[i];
      const double kl = at(options_.kinetic_load_lift8, i);
      const double kw = at(options_.kinetic_load_lower8, i);
      const double sl = at(options_.static_load_lift8, i);
      const double sw = at(options_.static_load_lower8, i);
      for (const double x : {k_lower, kl, kw, sl, sw}) {
        if (!std::isfinite(x) || x < 0.0) {
          throw std::invalid_argument(
              "SimArm: load-following friction entries must be finite and "
              ">= 0");
        }
      }
      if (k_lower > fs[i] || kl > sl || kw > sw) {
        throw std::invalid_argument(
            "SimArm: a kinetic friction figure exceeds its static one "
            "(kinetic_lower_friction8 / static_friction8, "
            "kinetic_load_lift8 / static_load_lift8, kinetic_load_lower8 / "
            "static_load_lower8)");
      }
      if (fs[i] == 0.0 && (k_lower > 0.0 || kl > 0.0 || kw > 0.0 ||
                           sl > 0.0 || sw > 0.0)) {
        throw std::invalid_argument(
            "SimArm: load-following friction on a joint without static "
            "friction (static_friction8 0)");
      }
    }
  }

  if (!options_.initial_q8.empty()) {
    if (static_cast<int>(options_.initial_q8.size()) != kCanonicalDof) {
      throw std::invalid_argument("SimArm: initial_q8 must have 8 entries");
    }
    ZVector q8(kCanonicalDof);
    for (int i = 0; i < kCanonicalDof; ++i) q8[i] = options_.initial_q8[i];
    map_.expand(q8, q9_);
  }

  mass_mat_ = zMatAllocSqr(kModelDof);
  if (mass_mat_ == nullptr) throw std::bad_alloc();

  auto perJoint = [&](int canonical, int offset, int link_id) {
    limit_lo_[offset] = model_.jointMin(link_id);
    limit_hi_[offset] = model_.jointMax(link_id);
    effort9_[offset] =
        options_.effort_limit8[std::min(canonical, kCanonicalDof - 1)];
    reflected9_[offset] =
        options_.reflected_inertia8.empty()
            ? options_.reflected_inertia
            : options_.reflected_inertia8[std::min(canonical,
                                                   kCanonicalDof - 1)];
    const double damping_ratio =
        options_.numeric_damping_ratio8.empty()
            ? options_.numeric_damping_ratio
            : options_.numeric_damping_ratio8[std::min(canonical,
                                                       kCanonicalDof - 1)];
    damping9_[offset] = damping_ratio *
                        axisInertia(model_.chain(), link_id) /
                        options_.sim_dt;
    if (!fs.empty()) {  // the gripper's entry, and so finger_b's, is 0
      static9_[offset] = fs[std::min(canonical, kCanonicalDof - 1)];
      kinetic9_[offset] = fk[std::min(canonical, kCanonicalDof - 1)];
    }
    // the load-following figures (all 0, and the lowering base kinetic9_'s,
    // unless given; the gripper's entries are 0 since its static one is)
    const int c = std::min(canonical, kCanonicalDof - 1);
    auto at = [c](const std::vector<double>& list) {
      return list.empty() ? 0.0 : list[c];
    };
    kinetic_lower9_[offset] = options_.kinetic_lower_friction8.empty()
                                  ? kinetic9_[offset]
                                  : options_.kinetic_lower_friction8[c];
    kinetic_lift_share9_[offset] = at(options_.kinetic_load_lift8);
    kinetic_lower_share9_[offset] = at(options_.kinetic_load_lower8);
    static_lift_share9_[offset] = at(options_.static_load_lift8);
    static_lower_share9_[offset] = at(options_.static_load_lower8);
  };
  for (int i = 0; i < kCanonicalDof; ++i) {
    perJoint(i, map_.rokiOffset(i), map_.linkId(i));
  }
  perJoint(kCanonicalDof - 1, map_.rokiOffsetFingerB(), map_.linkIdFingerB());

  // All-zero friction entries are no friction: the original path.
  for (int i = 0; i < kModelDof; ++i) {
    if (static9_[i] > 0.0) friction_ = true;
  }
  // Two friction models from two studies: the smooth one (fc8, fv8: a
  // torque added before the solve) and the dry one with sticking
  // (static_friction8: its own integration). Nothing defines their sum.
  if (friction_ && smooth_friction_) {
    throw std::invalid_argument(
        "SimArm: fc8/fv8 (smooth friction) and static_friction8 (dry "
        "friction) cannot be combined");
  }
  // (on the friction path only: without friction there is none to follow)
  load_friction_ = load_friction_ && friction_;
  for (int i = 0; i < kModelDof; ++i) {
    stuck9_[i] = static9_[i] > 0.0 && v9_[i] == 0.0;  // starts at rest
  }
}

SimArm::~SimArm() { zMatFree(mass_mat_); }

double SimArm::fingerBDis() const { return q9_[map_.rokiOffsetFingerB()]; }

bool SimArm::stuck(int canonical) const {
  if (!friction_ || canonical < 0 || canonical >= kCanonicalDof) return false;
  return stuck9_[map_.rokiOffset(canonical)];
}

bool SimArm::activate() {
  // No motion is COMMANDED on activation: position-mode goals snap to
  // the present posture (held); current-mode goals initialize to zero
  // torque, so the simulated arm falls under gravity once stepped —
  // same contract as the hardware.
  for (int i = 0; i < kCanonicalDof; ++i) {
    zVecElemNC(cmd_.q.get(), i) = q9_[map_.rokiOffset(i)];
    zVecElemNC(cmd_.dq.get(), i) = 0.0;
    zVecElemNC(cmd_.tau.get(), i) = 0.0;
    zVecElemNC(cmd_.effort_limit.get(), i) = options_.effort_limit8[i];
  }
  cmd_.mode = mode_;
  active_ = true;
  return true;
}

bool SimArm::deactivate() {
  zVecZero(cmd_.q.get());
  zVecZero(cmd_.dq.get());
  zVecZero(cmd_.tau.get());
  zVecZero(cmd_.effort_limit.get());
  active_ = false;
  return true;
}

bool SimArm::setMode(ControlMode mode) {
  if (active_) return false;  // mode changes only while deactivated
  mode_ = mode;
  return true;
}

bool SimArm::readState(JointState& state, CommandSnapshot* cmds) {
  if (lf_faulted_) return false;  // never expose a rejected state
  for (int i = 0; i < kCanonicalDof; ++i) {
    const int offset = map_.rokiOffset(i);
    zVecElemNC(state.q.get(), i) = q9_[offset];
    zVecElemNC(state.dq.get(), i) = v9_[offset];
    zVecElemNC(state.tau.get(), i) = applied_tau8_[i];
  }
  state.t = time_;
  state.seq = seq_;
  if (cmds != nullptr) {
    cmds->applied = applied_rec_;
    cmds->last_attempt = attempt_rec_;
  }
  return true;
}

bool SimArm::writeCommand(const JointCommand& cmd, CommandReceipt* receipt) {
  if (lf_faulted_ || cmd.mode != mode_) {  // mode is fixed while active
    if (receipt != nullptr) *receipt = {false, 0, time_};
    return false;
  }
  zVecCopyNC(cmd.q.get(), cmd_.q.get());
  zVecCopyNC(cmd.dq.get(), cmd_.dq.get());
  zVecCopyNC(cmd.tau.get(), cmd_.tau.get());
  zVecCopyNC(cmd.effort_limit.get(), cmd_.effort_limit.get());
  cmd_.mode = cmd.mode;
  // Synchronous application: the accepted command IS the actuator goal
  // from the next step, so submit/attempt/apply coincide.
  ++target_seq_;
  attempt_rec_ = {true, target_seq_, time_, true};
  auto& rec = applied_rec_;
  rec.valid = true;
  rec.target_seq = target_seq_;
  rec.first_cycle = rec.latest_cycle = seq_;
  rec.first_time = rec.latest_time = time_;
  rec.mode = static_cast<std::uint8_t>(cmd.mode);
  for (int i = 0; i < kCanonicalDof; ++i) {
    double v = 0.0;
    std::uint8_t flag = 0;
    rec.effort_limit[i] = 0.0;
    switch (cmd.mode) {
      case ControlMode::Position: v = zVecElemNC(cmd.q.get(), i); break;
      case ControlMode::CurrentBasedPosition:
        v = zVecElemNC(cmd.q.get(), i);
        rec.effort_limit[i] = std::clamp(
            std::fabs(zVecElemNC(cmd.effort_limit.get(), i)), 0.0,
            options_.effort_limit8[i]);
        if (rec.effort_limit[i] !=
            std::fabs(zVecElemNC(cmd.effort_limit.get(), i))) {
          flag |= kCmdClamped;
        }
        break;
      case ControlMode::Velocity: v = zVecElemNC(cmd.dq.get(), i); break;
      case ControlMode::Current: {
        const double lim = options_.effort_limit8[i];
        const double raw = zVecElemNC(cmd.tau.get(), i);
        v = std::clamp(raw, -lim, lim);
        if (v != raw) flag |= kCmdClamped;
        break;
      }
    }
    rec.applied[i] = v;
    rec.flags[i] = flag;
  }
  if (receipt != nullptr) *receipt = {true, target_seq_, time_};
  return true;
}

void SimArm::computeTorques() {
  // Canonical torque for each servo-equivalent joint.
  double tau8[kCanonicalDof] = {};
  if (active_) {
    for (int i = 0; i < kCanonicalDof; ++i) {
      const int offset = map_.rokiOffset(i);
      const double q = q9_[offset];
      const double dq = v9_[offset];
      switch (mode_) {
        case ControlMode::Position:
          tau8[i] = kp8_[i] * (zVecElemNC(cmd_.q.get(), i) - q) -
                    kd8_[i] * dq;
          break;
        case ControlMode::CurrentBasedPosition: {
          const double limit = std::clamp(
              std::fabs(zVecElemNC(cmd_.effort_limit.get(), i)), 0.0,
              options_.effort_limit8[i]);
          tau8[i] = std::clamp(
              kp8_[i] * (zVecElemNC(cmd_.q.get(), i) - q) - kd8_[i] * dq,
              -limit, limit);
          break;
        }
        case ControlMode::Velocity:
          tau8[i] = options_.kv * (zVecElemNC(cmd_.dq.get(), i) - dq);
          break;
        case ControlMode::Current:
          tau8[i] = zVecElemNC(cmd_.tau.get(), i);
          break;
      }
      applied_tau8_[i] = tau8[i];
    }
  } else {
    zVecZero(applied_tau8_.get());
  }

  // Fingers: split the commanded gripper effort evenly, then enforce the
  // mimic linkage as a penalty constraint, equal and opposite.
  const int off_a = map_.rokiOffset(kCanonicalDof - 1);
  const int off_b = map_.rokiOffsetFingerB();
  const double couple = -options_.couple_k * (q9_[off_b] - q9_[off_a]) -
                        options_.couple_c * (v9_[off_b] - v9_[off_a]);
  const double grip = 0.5 * tau8[kCanonicalDof - 1];

  for (int i = 0; i < kCanonicalDof - 1; ++i) {
    const int offset = map_.rokiOffset(i);
    tau9_[offset] = tau8[i] + zVecElemNC(disturbance_.get(), i) -
                    damping9_[offset] * v9_[offset];
  }
  tau9_[off_a] = grip - couple +
                 zVecElemNC(disturbance_.get(), kCanonicalDof - 1) -
                 damping9_[off_a] * v9_[off_a];
  tau9_[off_b] = grip + couple + zVecElemNC(disturbance_.get(), kCanonicalDof) -
                 damping9_[off_b] * v9_[off_b];
  if (smooth_friction_) {
    // Joint friction at the substep-start velocity, like the numeric
    // damping, on each canonical joint's model coordinate (the gripper's
    // is finger_a, as for setDisturbance); clamped with the rest below.
    for (int i = 0; i < kCanonicalDof; ++i) {
      const int offset = map_.rokiOffset(i);
      const double v = v9_[offset];
      tau9_[offset] +=
          -fc8_[i] * std::tanh(v / options_.friction_v0) - fv8_[i] * v;
    }
  }

  for (int i = 0; i < kModelDof; ++i) {
    tau9_[i] = std::clamp(tau9_[i], -effort9_[i], effort9_[i]);
  }
}

void SimArm::substep(double dt) {
  computeTorques();

  // Forward dynamics: (M + diag(J_reflected)) qdd = tau - bias.
  // Same equation rkChainFD solves, built manually so the reflected
  // motor inertia can be added to the diagonal.
  rkChain* chain = model_.chain();
  // Keep this a pure state commit even if a diagnostic registered IK state
  // through the public chain() hook: rkChainFK() would silently solve IK.
  rkChainSetJointDisAll(chain, q9_.get());
  rkChainUpdateFK(chain);
  if (load_friction_) {
    // the gravity holding torques of this posture (the friction that
    // follows the load): the inverse dynamics at zero rate and
    // acceleration, on the kinematics just updated (no rkChainFK)
    rkChainSetJointRateAll(chain, zero9_.get(), zero9_.get());
    rkChainUpdateID(chain);
    rkChainGetJointTrqAll(chain, grav9_.get());
  }
  rkChainSetJointVelAll(chain, v9_.get());
  rkChainInertiaMatBiasVecG(chain, mass_mat_, rhs9_.get(), RK_GRAVITY6D);
  for (int i = 0; i < kModelDof; ++i) {
    zMatElemNC(mass_mat_, i, i) += reflected9_[i];
  }
  zVecSubDRC(rhs9_.get(), tau9_.get());   // rhs = bias - tau
  zVecRevDRC(rhs9_.get());                // rhs = tau - bias
  if (friction_) {
    integrateWithFriction(dt);
    time_ += dt;
    return;
  }
  if (zLESolveGauss(mass_mat_, rhs9_.get(), acc9_.get()) == nullptr) {
    zVecZero(acc9_.get());
  }

  // Semi-implicit Euler with inelastic joint stops.
  for (int i = 0; i < kModelDof; ++i) {
    v9_[i] += acc9_[i] * dt;
    q9_[i] += v9_[i] * dt;
    if (q9_[i] < limit_lo_[i]) {
      q9_[i] = limit_lo_[i];
      if (v9_[i] < 0.0) v9_[i] = 0.0;
    } else if (q9_[i] > limit_hi_[i]) {
      q9_[i] = limit_hi_[i];
      if (v9_[i] > 0.0) v9_[i] = 0.0;
    }
  }
  time_ += dt;
}

double SimArm::kineticFriction(int i, double dir) const {
  if (!load_friction_) return kinetic9_[i];
  // lifting: moving in the direction of the gravity holding torque
  const double g = grav9_[i];
  return dir * g > 0.0
             ? kinetic9_[i] + kinetic_lift_share9_[i] * std::fabs(g)
             : kinetic_lower9_[i] + kinetic_lower_share9_[i] * std::fabs(g);
}

double SimArm::staticFriction(int i, double dir) const {
  if (!load_friction_) return static9_[i];
  // pushing up: the impending motion in the direction of the holding torque
  const double g = grav9_[i];
  return static9_[i] + (dir * g > 0.0 ? static_lift_share9_[i]
                                      : static_lower_share9_[i]) *
                           std::fabs(g);
}

void SimArm::integrateWithFriction(double dt) {
  // Dry friction on (M + diag(J_reflected)) qdd = rhs, built by substep()
  // in mass_mat_ and rhs9_ (M below includes the reflected inertia).
  // Sliding joints (v != 0) get the kinetic torque opposing v on rhs.
  // Joints at rest form the held set S: the constraint torques f_S that
  // zero their accelerations in the coupled system solve
  //   Y_SS f_S = -a0_S,  a0 = M^-1 rhs,  Y = M^-1 E_S
  // (one extra solve of M per held joint). The joint whose |f| exceeds
  // its static limit by the largest ratio breaks away: it leaves S with
  // the kinetic torque opposing its impending motion, which is -sign(f)
  // (the constrained inverse inertia is positive), added to a0 through
  // its column of Y; the rest is solved again until every |f| is within
  // its limit. Held joints get qdd = 0 exactly: v stays 0.0 and q is not
  // touched. A joint whose new v reaches or crosses zero against the
  // motion its kinetic torque opposed is caught at v = 0.0; the next
  // substep's constraint test decides whether it stays. With friction
  // that follows the load (Options::kinetic_load_lift8 ...) the kinetic
  // torque and the static limit are those of the motion's direction
  // (impending, for a held joint: -sign(f)) relative to the gravity
  // holding torque, kineticFriction and staticFriction.
  std::array<double, kModelDof> dir{};  // the motion kinetic torque opposes
  std::array<bool, kModelDof> held{};
  int s[kMaxStuck];  // model offsets of the held set, in offset order
  int n = 0;
  for (int i = 0; i < kModelDof; ++i) {
    if (!(static9_[i] > 0.0)) continue;
    if (v9_[i] == 0.0) {
      s[n++] = i;  // only the seven arm joints carry friction
    } else {
      dir[i] = v9_[i] > 0.0 ? 1.0 : -1.0;
      const double kinetic = kineticFriction(i, dir[i]);
      if (kinetic > 0.0) rhs9_[i] -= kinetic * dir[i];
    }
  }

  bool ok = zLESolveGauss(mass_mat_, rhs9_.get(), acc9_.get()) != nullptr;
  for (int c = 0; ok && c < n; ++c) {
    zVecZero(unit9_.get());
    unit9_[s[c]] = 1.0;
    ok = zLESolveGauss(mass_mat_, unit9_.get(), col9_.get()) != nullptr;
    for (int i = 0; i < kModelDof; ++i) held_cols_[c][i] = col9_[i];
  }
  double f[kMaxStuck] = {};
  while (ok && n > 0) {
    double y[kMaxStuck][kMaxStuck];
    for (int r = 0; r < n; ++r) {
      for (int c = 0; c < n; ++c) y[r][c] = held_cols_[c][s[r]];
      f[r] = -acc9_[s[r]];
    }
    ok = solveSmall(n, y, f);
    if (!ok) break;
    int worst = -1;
    double worst_ratio = 0.0;
    for (int r = 0; r < n; ++r) {
      const double limit =
          staticFriction(s[r], f[r] > 0.0 ? -1.0 : 1.0);  // impending
      if (std::fabs(f[r]) > limit && std::fabs(f[r]) / limit > worst_ratio) {
        worst = r;
        worst_ratio = std::fabs(f[r]) / limit;
      }
    }
    if (worst < 0) break;  // every held joint within its static limit
    const int j = s[worst];
    dir[j] = f[worst] > 0.0 ? -1.0 : 1.0;
    const double kinetic = -kineticFriction(j, dir[j]) * dir[j];
    for (int i = 0; i < kModelDof; ++i) {
      acc9_[i] += held_cols_[worst][i] * kinetic;
    }
    for (int r = worst; r + 1 < n; ++r) {
      s[r] = s[r + 1];
      held_cols_[r] = held_cols_[r + 1];
    }
    --n;
  }
  if (ok) {
    for (int c = 0; c < n; ++c) {
      for (int i = 0; i < kModelDof; ++i) acc9_[i] += held_cols_[c][i] * f[c];
    }
  } else {
    zVecZero(acc9_.get());  // as substep(): a failed solve moves nothing
  }
  for (int c = 0; c < n; ++c) {
    held[s[c]] = true;
    acc9_[s[c]] = 0.0;  // exactly, not the solve's residual
  }

  // Semi-implicit Euler with inelastic joint stops, as substep().
  for (int i = 0; i < kModelDof; ++i) {
    if (held[i]) {
      v9_[i] = 0.0;
      stuck9_[i] = true;
      continue;
    }
    v9_[i] += acc9_[i] * dt;
    if (dir[i] != 0.0 && v9_[i] * dir[i] <= 0.0) v9_[i] = 0.0;  // caught
    q9_[i] += v9_[i] * dt;
    if (q9_[i] < limit_lo_[i]) {
      q9_[i] = limit_lo_[i];
      if (v9_[i] < 0.0) v9_[i] = 0.0;
    } else if (q9_[i] > limit_hi_[i]) {
      q9_[i] = limit_hi_[i];
      if (v9_[i] > 0.0) v9_[i] = 0.0;
    }
    stuck9_[i] = static9_[i] > 0.0 && v9_[i] == 0.0;
  }
}

bool SimArm::step() {
  if (!std::isfinite(options_.control_dt) || options_.control_dt <= 0.0 ||
      !std::isfinite(options_.sim_dt) || options_.sim_dt <= 0.0) {
    return false;
  }
  const bool advanced =
      lf_prepared_ || lf_faulted_ ? stepWithLinkForce() : stepPlain();
  // Recording failures never reject physics, but they fail the step.
  if (lf_log_ != nullptr && !lf_log_->write(lf_interval_)) {
    lf_log_failed_ = true;
  }
  return advanced && !lf_log_failed_;
}

bool SimArm::stepPlain() {
  // Without a link-force spec: the original arithmetic, plus interval
  // bookkeeping that reads but never feeds back into the state.
  LinkForceInterval& interval = lf_interval_;
  interval = LinkForceInterval{};
  interval.attempt = lf_attempts_++;
  interval.start_seq = interval.end_seq = seq_;
  interval.start_s = interval.end_s = time_;
  double remaining = options_.control_dt;
  while (remaining > 0.0) {
    const double dt = std::min(options_.sim_dt, remaining);
    const double eval = time_;
    substep(dt);
    ++interval.substeps_completed;
    interval.last_eval_s = eval;
    interval.last_substep_dt = dt;
    interval.end_s = time_;
    for (int i = 0; i < kModelDof; ++i) {
      if (!std::isfinite(q9_[i]) || !std::isfinite(v9_[i])) {
        interval.status = LinkForceStatus::NonFiniteState;
        return false;
      }
    }
    remaining -= dt;
    if (remaining < 1e-15 * options_.control_dt) remaining = 0.0;
  }
  if (log_ != nullptr) {
    log_->frame(options_.control_dt, q9_.get());
  }
  ++seq_;  // one fresh feedback sample per control step
  interval.complete = true;
  interval.end_seq = seq_;
  return true;
}

bool SimArm::stepWithLinkForce() {
  LinkForceInterval& interval = lf_interval_;
  interval = LinkForceInterval{};
  interval.attempt = lf_attempts_++;
  interval.start_seq = interval.end_seq = seq_;
  interval.start_s = interval.end_s = time_;
  interval.prepared = lf_prepared_;
  interval.started = lf_started_;
  if (lf_faulted_) {
    interval.status = LinkForceStatus::FaultLatched;
    return false;
  }
  double remaining = options_.control_dt;
  while (remaining > 0.0) {
    const double dt =
        shortenToProfileBreakpoint(std::min(options_.sim_dt, remaining));
    const LinkForceStatus status = substepWithLinkForce(dt);
    if (status != LinkForceStatus::Ok) {
      // Nothing of the rejected substep was committed: the clock and the
      // state stay at the last completed substep, and the arm latches.
      interval.status = status;
      interval.rejected = true;
      interval.rejected_eval_s = time_;
      interval.end_s = time_;
      lf_faulted_ = true;
      return false;
    }
    remaining -= dt;
    if (remaining < 1e-15 * options_.control_dt) remaining = 0.0;
  }
  if (log_ != nullptr) {
    log_->frame(options_.control_dt, q9_.get());
  }
  ++seq_;
  interval.complete = true;
  interval.end_seq = seq_;
  interval.end_s = time_;
  return true;
}

double SimArm::shortenToProfileBreakpoint(double dt) const {
  // The force is sampled at each substep start, so a profile phase that
  // lies inside one substep would go unsampled. Ending the substep at the
  // first breakpoint inside it (the end of the rise, the end of the hold,
  // the release) samples every phase however short. The onset is not a
  // breakpoint: the force there is zero, and splitting would perturb the
  // force-free motion before the force acts. Breakpoints are compared in
  // sim time, so b > time_ guarantees the shortened substep advances the
  // clock.
  if (!lf_started_ || !(lf_spec_.magnitude_n > 0.0)) return dt;
  const model::ForceProfile& profile = lf_spec_.profile;
  const double rise_end = profile.onset_s + profile.rise_s;
  const double breakpoints[] = {rise_end, rise_end + profile.hold_s,
                                profile.end_s()};
  const double substep_end = time_ + dt;
  for (const double relative : breakpoints) {
    const double b = lf_start_time_ + relative;
    if (time_ < b && b < substep_end) return b - time_;
  }
  return dt;
}

LinkForceStatus SimArm::substepWithLinkForce(double dt) {
  computeTorques();

  rkChain* chain = model_.chain();
  rkChainSetJointDisAll(chain, q9_.get());
  rkChainUpdateFK(chain);
  rkChainSetJointVelAll(chain, v9_.get());

  const double eval = time_;
  const auto point =
      model_.linkPointWorldPos(lf_link_, lf_spec_.point_link_m);
  detail::SubstepFacts facts;
  double scale = 0.0;
  std::array<double, 3> force{};
  std::array<double, 3> force_impulse = lf_interval_.force_impulse_ns;
  std::array<double, kCanonicalDof> joint_impulse =
      lf_interval_.joint_impulse_nms;
  if (lf_started_) {
    scale = lf_spec_.profile.scale(eval - lf_start_time_);
    facts.force_requested = scale * lf_spec_.magnitude_n > 0.0;
  }
  if (facts.force_requested) {
    std::array<double, 3> unit{};
    facts.direction_defined = model::linkForceDirection(lf_spec_, point, &unit);
    if (facts.direction_defined) {
      const double magnitude = scale * lf_spec_.magnitude_n;
      for (int k = 0; k < 3; ++k) force[k] = magnitude * unit[k];
      model_.forceJointTorqueModel(lf_link_, lf_spec_.point_link_m, force,
                                   ext9_.get());
      map_.reduceTorque(ext9_.get(), ext8_.get());
      bool finite = true;
      for (int k = 0; k < 3; ++k) {
        force_impulse[k] += force[k] * dt;
        finite = finite && std::isfinite(point[k]) &&
                 std::isfinite(force[k]) && std::isfinite(force_impulse[k]);
      }
      for (int i = 0; i < kModelDof; ++i) {
        finite = finite && std::isfinite(ext9_[i]);
      }
      for (int i = 0; i < kCanonicalDof; ++i) {
        joint_impulse[i] += ext8_[i] * dt;
        finite = finite && std::isfinite(joint_impulse[i]);
      }
      facts.force_finite = finite;
    }
  }
  LinkForceStatus status = detail::classifySubstep(facts);
  if (status != LinkForceStatus::Ok) return status;

  // The same equation as substep(), with J^T f added after the actuator
  // effort clamp (tau9_ is already clamped).
  rkChainInertiaMatBiasVecG(chain, mass_mat_, rhs9_.get(), RK_GRAVITY6D);
  for (int i = 0; i < kModelDof; ++i) {
    zMatElemNC(mass_mat_, i, i) += reflected9_[i];
  }
  zVecSubDRC(rhs9_.get(), tau9_.get());  // rhs = bias - tau
  zVecRevDRC(rhs9_.get());               // rhs = tau - bias
  if (facts.force_requested) zVecAddDRC(rhs9_.get(), ext9_.get());
  facts.solve_ok =
      zLESolveGauss(mass_mat_, rhs9_.get(), acc9_.get()) != nullptr;
  status = detail::classifySubstep(facts);
  if (status != LinkForceStatus::Ok) return status;

  // Staged semi-implicit Euler with inelastic joint stops: the same
  // operations as substep(), committed only if finite. The acceleration
  // and the unclipped update are checked before the stops, which would
  // otherwise turn an infinite position into a finite limit.
  bool finite = true;
  for (int i = 0; i < kModelDof; ++i) {
    double v = v9_[i] + acc9_[i] * dt;
    double q = q9_[i] + v * dt;
    finite = finite && std::isfinite(acc9_[i]) && std::isfinite(v) &&
             std::isfinite(q);
    if (q < limit_lo_[i]) {
      q = limit_lo_[i];
      if (v < 0.0) v = 0.0;
    } else if (q > limit_hi_[i]) {
      q = limit_hi_[i];
      if (v > 0.0) v = 0.0;
    }
    q_next_[i] = q;
    v_next_[i] = v;
    finite = finite && std::isfinite(q) && std::isfinite(v);
  }
  facts.state_finite = finite;
  status = detail::classifySubstep(facts);
  if (status != LinkForceStatus::Ok) return status;

  for (int i = 0; i < kModelDof; ++i) {
    q9_[i] = q_next_[i];
    v9_[i] = v_next_[i];
  }
  time_ += dt;

  LinkForceInterval& interval = lf_interval_;
  ++interval.substeps_completed;
  interval.last_eval_s = eval;
  interval.last_substep_dt = dt;
  interval.last_scale = scale;
  interval.last_point_world = point;
  interval.end_s = time_;
  if (facts.force_requested) {
    interval.last_force_world = force;
    for (int i = 0; i < kCanonicalDof; ++i) {
      interval.last_joint_torque_nm[i] = ext8_[i];
    }
    interval.force_impulse_ns = force_impulse;
    interval.joint_impulse_nms = joint_impulse;
    interval.active = true;
    if (!lf_applied_) lf_first_applied_ = eval;
    lf_applied_ = true;
    lf_last_applied_ = eval;
  } else {
    interval.last_force_world = {};
    interval.last_joint_torque_nm = {};
  }
  return LinkForceStatus::Ok;
}

void SimArm::setLinkForce(const model::LinkForceSpec& spec) {
  // Joint friction is implemented on the plain path only
  // (substepWithLinkForce has none), so the combination is refused.
  if (friction_) {
    throw std::invalid_argument(
        "SimArm::setLinkForce: not available with joint friction "
        "(static_friction8)");
  }
  model::validateLinkForce(spec);
  const int link = model_.linkIndex(spec.link);
  if (link < 0) {
    throw std::invalid_argument("SimArm::setLinkForce: unknown link '" +
                                spec.link + "'");
  }
  lf_spec_ = spec;
  lf_link_ = link;
  lf_prepared_ = true;
  lf_started_ = false;
}

void SimArm::startLinkForce(double start_time) {
  if (!lf_prepared_) {
    throw std::logic_error("SimArm::startLinkForce: no link force is set");
  }
  if (!std::isfinite(start_time)) {
    throw std::invalid_argument(
        "SimArm::startLinkForce: start time must be finite");
  }
  lf_start_time_ = start_time;
  lf_started_ = true;
}

void SimArm::clearLinkForce() {
  lf_prepared_ = false;
  lf_started_ = false;
  lf_link_ = -1;
}

void SimArm::setDisturbance(int canonical_or_finger_b, double torque) {
  const int index = canonical_or_finger_b < 0 ? kCanonicalDof  // finger_b
                                              : canonical_or_finger_b;
  zVecElemNC(disturbance_.get(), index) = torque;
}

}  // namespace rtctrl::arm
