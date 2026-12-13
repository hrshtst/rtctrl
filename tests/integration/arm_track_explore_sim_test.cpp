// Exploration, hidden (tags "[.]": never run by ctest): all seven arm
// joints follow a taught trajectory at 1 kHz, each under JointPd's law on
// its own reference, with a feedforward along the reference:
//
//   tau = g(q)                                   the gravity term, as today
//       + clamp(ramp (Kp (q_d - q) + Kd (dq_d - v)), +-cap)   per joint
//       + ramp (ID(q_d, dq_d, ddq_d) - g(q_d)    the model's inertia and
//               + J_rotor ddq_d                  coupling, the rotor's,
//               + F tanh(dq_d / blend))          and the sliding friction
//
// This is the inverse-dynamics feedforward form of computed torque that
// ComputedTorque implements, with what the near-1 kHz work found a joint
// needs: the velocity from the position differences (not the servo's
// lagging estimate), a cap on the feedback, the gravity term at the
// measured posture, and the two terms the chain model does not carry (the
// rotor's reflected inertia and the friction).
//
// Nothing here is a controller: the law is local to this file and checked
// against JointPd sample by sample on a hold of seven joints. The gains of
// six of the seven joints have passed no flexible-joint screen; these
// cases only size the problem for a design that goes to the reviewer.
//
// The reference is the operator's private data (a .zvs written by
// x7_teach): its path comes from RTCTRL_TRACK_REFERENCE and the cases skip
// without it.

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "gravity/motion_envelope.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"

using rtctrl::arm::CommandReceipt;
using rtctrl::arm::CommandSnapshot;
using rtctrl::arm::ControlMode;
using rtctrl::arm::CycleObserver;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using rtctrl::model::ZVector;
using x7::gravity::MotionEnvelope;
namespace elbow = rtctrl::arm::tuning::elbow_pd;

namespace {

constexpr int kArm = 7;  // canonical joints 0..6; 7 is the gripper
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr const char* kHandLink = "crane_x7_gripper_base_link";
constexpr double kVelTau = 0.12;      // LaggedArm's servo-style dq lag [s]
constexpr double kEngageS = 0.5;      // the "release marker"
constexpr double kStartAfterS = 1.0;  // the motion starts this long after it
constexpr double kTailS = 1.5;        // watched after the reference's end
constexpr double kFfBlend = 0.02;     // [rad/s] of the friction feedforward
// Breakaway friction [Nm]: the earlier screens' values on six joints and
// the breakaway probe's order of magnitude on the elbow.
constexpr std::array<double, kArm> kStatic{1.5, 1.5, 0.6, 0.65,
                                           0.05, 0.2, 0.2};
// What the arm's own position-mode run of the taught motion suggests
// (2026-09-01, half the difference of the measured torque between the two
// directions of motion, in the vendor-scale torque units): friction on the
// two joints that carry the arm's weight and next to none on the others.
// Whether the servo's current reading shows a small friction at all is
// not established.
constexpr std::array<double, kArm> kStaticLoaded{0.03, 0.75, 0.03, 0.5,
                                                 0.01, 0.07, 0.01};

using Arm7 = std::array<double, kArm>;

// The seven arm columns of a .zvs motion ("dt n ( v1 ... vn )" per
// frame), smoothed (zero-phase moving averages: the frames are whole
// encoder counts) and interpolated: cubic Hermite pieces on the smoothed
// values and their central differences, the acceleration linear between
// the frames' second differences.
struct ArmReference {
  double dt = 0.0;
  std::array<std::vector<double>, kArm> q, dq, ddq;
  std::vector<double> first;  // the first frame, every column [rad]

  std::size_t frames() const { return q[0].size(); }
  double duration() const { return dt * static_cast<double>(frames() - 1); }

  // Offsets from the first frame, rates and accelerations at `s` seconds
  // into the motion played `speed` times faster; at rest outside it.
  void at(double s, double speed, Arm7* off, Arm7* rate, Arm7* acc) const {
    const double u_all = s * speed;
    for (int j = 0; j < kArm; ++j) {
      const std::vector<double>& p = q[j];
      if (u_all <= 0.0) {
        (*off)[j] = 0.0;
        (*rate)[j] = 0.0;
        (*acc)[j] = 0.0;
        continue;
      }
      if (u_all >= duration()) {
        (*off)[j] = p.back() - p.front();
        (*rate)[j] = 0.0;
        (*acc)[j] = 0.0;
        continue;
      }
      const std::size_t i =
          std::min(static_cast<std::size_t>(u_all / dt), p.size() - 2);
      const double u = u_all / dt - static_cast<double>(i);
      const double u2 = u * u, u3 = u2 * u;
      const double v0 = dq[j][i], v1 = dq[j][i + 1];
      const double pos = (2 * u3 - 3 * u2 + 1) * p[i] +
                         (u3 - 2 * u2 + u) * dt * v0 +
                         (-2 * u3 + 3 * u2) * p[i + 1] +
                         (u3 - u2) * dt * v1;
      const double vel = ((6 * u2 - 6 * u) * p[i] +
                          (3 * u2 - 4 * u + 1) * dt * v0 +
                          (-6 * u2 + 6 * u) * p[i + 1] +
                          (3 * u2 - 2 * u) * dt * v1) /
                         dt;
      (*off)[j] = pos - p.front();
      (*rate)[j] = speed * vel;
      (*acc)[j] =
          speed * speed * ((1.0 - u) * ddq[j][i] + u * ddq[j][i + 1]);
    }
  }
};

bool loadReference(const std::string& path, int passes, ArmReference* ref) {
  std::ifstream in(path);
  if (!in) return false;
  std::array<std::vector<double>, kArm> col;
  std::string line;
  while (std::getline(in, line)) {
    for (char& ch : line) {
      if (ch == '(' || ch == ')') ch = ' ';
    }
    std::istringstream ss(line);
    double dt = 0.0;
    int n = 0;
    if (!(ss >> dt >> n) || n < kCanonicalDof) continue;
    std::vector<double> row(static_cast<std::size_t>(n));
    bool ok = true;
    for (int k = 0; k < n; ++k) {
      if (!(ss >> row[static_cast<std::size_t>(k)])) ok = false;
    }
    if (!ok) continue;
    if (col[0].empty()) {
      ref->dt = dt;
      ref->first = row;
    }
    for (int j = 0; j < kArm; ++j) {
      col[j].push_back(row[static_cast<std::size_t>(j)]);
    }
  }
  const int n = static_cast<int>(col[0].size());
  if (n < 8 || !(ref->dt > 0.0)) return false;
  for (int j = 0; j < kArm; ++j) {
    std::vector<double>& c = col[j];
    for (int pass = 0; pass < passes; ++pass) {
      std::vector<double> out(c.size());
      for (int i = 0; i < n; ++i) {
        double sum = 0.0;
        for (int k = -2; k <= 2; ++k) {
          sum += c[static_cast<std::size_t>(std::clamp(i + k, 0, n - 1))];
        }
        out[static_cast<std::size_t>(i)] = sum / 5.0;
      }
      c.swap(out);
    }
    ref->q[j] = c;
    ref->dq[j].assign(c.size(), 0.0);
    ref->ddq[j].assign(c.size(), 0.0);
    for (int i = 1; i + 1 < n; ++i) {
      const std::size_t k = static_cast<std::size_t>(i);
      ref->dq[j][k] = (c[k + 1] - c[k - 1]) / (2.0 * ref->dt);
      ref->ddq[j][k] =
          (c[k + 1] - 2.0 * c[k] + c[k - 1]) / (ref->dt * ref->dt);
    }
  }
  return true;
}

// The motion stop's own measures with limits that never act: its latched
// stop freezes the largest values it reports, so the whole run's 50 ms
// mean speeds come from a second instance.
MotionEnvelope::Limits unlimited() {
  MotionEnvelope::Limits l;
  l.displacement_rad = 1e6;
  l.speed_rad_s = 1e6;
  return l;
}

// JointPd's law on each of the seven arm joints (no hysteresis, no
// residual, deferred engagement), each on a reference that moves: its
// anchor plus an offset, with the offset's rate and acceleration. The
// feedforward is added outside the cap and scaled by the ramp. The
// gripper gets the gravity term alone.
class ArmTrackPd : public rtctrl::arm::Controller {
 public:
  struct Gains {
    Arm7 kp{}, kd{}, cap{};
  };
  struct Feedforward {
    bool dynamics = false;  // ID(q_d, dq_d, ddq_d) - g(q_d), from the model
    Arm7 rotor{};           // [kg m^2] x the reference's acceleration
    Arm7 friction{};        // [Nm] x tanh(reference rate / kFfBlend)
  };
  struct Telemetry {
    Arm7 q_ref{}, dq_ref{}, tau_pd{}, tau_ff{};
    std::array<bool, kArm> clamped{};
  };

  ArmTrackPd(ChainModel& chain, const JointMap& map, const Gains& gains)
      : chain_(chain), map_(map), gains_(gains) {}

  void setVelocityFilterTau(double tau_s) { vel_tau_ = tau_s; }
  void setRampTime(double ramp_s) { ramp_s_ = ramp_s; }
  void setReference(const ArmReference* ref, double speed, double start_s) {
    ref_ = ref;
    speed_ = speed;
    start_s_ = start_s;
  }
  void setFeedforward(const Feedforward& ff) { ff_ = ff; }
  bool engage() {
    if (engaged() || engage_requested_) return false;
    engage_requested_ = true;
    return true;
  }
  bool engaged() const { return t_engage_ >= 0.0; }
  double engageTime() const { return t_engage_; }
  const Telemetry& telemetry() const { return tel_; }
  std::uint64_t clampedUpdates(int j) const { return clamped_updates_[j]; }

  void update(const JointState& state, JointCommand& cmd,
              double t) override {
    cmd.mode = ControlMode::Current;
    if (t_first_ >= 0.0 && !(t > t_last_)) {
      for (int i = 0; i < kCanonicalDof; ++i) cmd.tau[i] = tau_cmd_[i];
      return;
    }
    chain_.gravityTorque(map_, state.q.get(), cmd.tau.get());
    if (t_first_ < 0.0) {
      t_first_ = t;
      for (int j = 0; j < kArm; ++j) {
        anchor_[j] = q_prev_[j] = state.q[j];
        v_[j] = 0.0;
      }
      tel_ = Telemetry{};
      for (int j = 0; j < kArm; ++j) tel_.q_ref[j] = state.q[j];
    } else {
      const double dt = t - t_last_;
      const double alpha = vel_tau_ <= 0.0 ? 1.0 : dt / (vel_tau_ + dt);
      if (!engaged() && engage_requested_) {
        t_engage_ = t;
        for (int j = 0; j < kArm; ++j) anchor_[j] = state.q[j];
      }
      const double since = engaged() ? t - t_engage_ : 0.0;
      const double ramp =
          !engaged() ? 0.0
                     : ramp_s_ <= 0.0 ? 1.0 : std::min(1.0, since / ramp_s_);
      for (int j = 0; j < kArm; ++j) {
        v_[j] += alpha * ((state.q[j] - q_prev_[j]) / dt - v_[j]);
        q_prev_[j] = state.q[j];
      }
      if (!engaged()) {
        tel_ = Telemetry{};
        for (int j = 0; j < kArm; ++j) tel_.q_ref[j] = state.q[j];
      } else {
        Arm7 off{}, rate{}, acc{};
        if (ref_ != nullptr) {
          ref_->at(t - t_engage_ - start_s_, speed_, &off, &rate, &acc);
        }
        Arm7 dyn{};
        if (ff_.dynamics) {
          for (int i = 0; i < kCanonicalDof; ++i) {
            q_d_[i] = i < kArm ? anchor_[i] + off[i] : state.q[i];
            dq_d_[i] = i < kArm ? rate[i] : 0.0;
            ddq_d_[i] = i < kArm ? acc[i] : 0.0;
          }
          chain_.inverseDynamics(map_, q_d_.get(), dq_d_.get(), ddq_d_.get(),
                                 id_.get());
          chain_.gravityTorque(map_, q_d_.get(), g_d_.get());
          for (int j = 0; j < kArm; ++j) dyn[j] = id_[j] - g_d_[j];
        }
        for (int j = 0; j < kArm; ++j) {
          const double q_ref = anchor_[j] + off[j];
          const double pd = ramp * (gains_.kp[j] * (q_ref - state.q[j]) +
                                    gains_.kd[j] * (rate[j] - v_[j]));
          const double capped =
              gains_.cap[j] > 0.0
                  ? std::clamp(pd, -gains_.cap[j], gains_.cap[j])
                  : 0.0;
          const bool clamped = capped != pd && gains_.cap[j] > 0.0;
          if (clamped) ++clamped_updates_[j];
          const double ff =
              ramp * (dyn[j] + ff_.rotor[j] * acc[j] +
                      ff_.friction[j] * std::tanh(rate[j] / kFfBlend));
          cmd.tau[j] += capped + ff;
          tel_.q_ref[j] = q_ref;
          tel_.dq_ref[j] = rate[j];
          tel_.tau_pd[j] = capped;
          tel_.tau_ff[j] = ff;
          tel_.clamped[j] = clamped;
        }
      }
    }
    t_last_ = t;
    for (int i = 0; i < kCanonicalDof; ++i) tau_cmd_[i] = cmd.tau[i];
  }

 private:
  ChainModel& chain_;
  const JointMap& map_;
  const Gains gains_;
  Feedforward ff_;
  double vel_tau_ = 0.003;
  double ramp_s_ = 0.5;
  const ArmReference* ref_ = nullptr;
  double speed_ = 1.0, start_s_ = 0.0;
  bool engage_requested_ = false;
  double t_first_ = -1.0, t_engage_ = -1.0, t_last_ = -1.0;
  Arm7 anchor_{}, q_prev_{}, v_{};
  std::array<std::uint64_t, kArm> clamped_updates_{};
  Telemetry tel_;
  ZVector q_d_{kCanonicalDof}, dq_d_{kCanonicalDof}, ddq_d_{kCanonicalDof};
  ZVector id_{kCanonicalDof}, g_d_{kCanonicalDof};
  double tau_cmd_[kCanonicalDof] = {};
};

// Candidate A on every arm joint: the elbow's gains, verified on the
// elbow alone.
ArmTrackPd::Gains gainsA() {
  ArmTrackPd::Gains g;
  g.kp.fill(elbow::kCandidateA.kp);
  g.kd.fill(elbow::kCandidateA.kd);
  g.cap.fill(elbow::kCandidateATorqueCapNm);
  return g;
}

struct ArmCase {
  ArmTrackPd::Gains gains = gainsA();
  std::array<double, kArm> fs = kStatic;  // breakaway friction [Nm]
  double ratio = 1.0;    // sliding friction over breakaway, every joint
  double rotor = 0.02;   // true reflected inertia, every joint [kg m^2]
  double speed = 1.0;    // playback speed
  bool ff_dynamics = false;
  double ff_rotor = 0.0;      // the feedforward's rotor value [kg m^2]
  double ff_friction = 0.0;   // the feedforward's share of the true sliding
                              // level (1 = exact, 0 = none)
  double model_mass = 1.0;    // the controller's model mass scale
  const char* label = "";
};

struct ArmResult {
  bool done = false;
  rtctrl::arm::RunEnd end = rtctrl::arm::RunEnd::kCycleCap;
  double duration_s = 0.0;
  std::uint64_t samples = 0;
  Arm7 err_max_deg{}, err_rms_deg{}, residual_deg{};  // true minus reference
  Arm7 err_read_max_deg{};   // the reading the PD sees
  Arm7 stuck_share{};        // of the samples with |ref rate| > 0.05 rad/s
  Arm7 peak_tau_pd{}, peak_tau_ff{};
  Arm7 mean_speed_max{};     // the motion stop's 50 ms mean [rad/s]
  Arm7 ref_speed_max{};
  std::array<std::uint64_t, kArm> clamped{};
  double hand_max_mm = 0.0, hand_rms_mm = 0.0, hand_end_mm = 0.0;
  MotionEnvelope::Stop stop;  // the stop as built, as an observer
};

struct ArmProbe : CycleObserver {
  ArmProbe(SimArm& sim, ArmTrackPd& pd, ChainModel& fk, const JointMap& map,
           ArmResult& r)
      : sim_(sim), pd_(pd), fk_(fk), map_(map), r_(r),
        hand_(fk.linkIndex(kHandLink)) {}

  double handError(const JointState& truth, const Arm7& q_ref) {
    for (int i = 0; i < kCanonicalDof; ++i) q8_[i] = truth.q[i];
    map_.expand(q8_.get(), q9_.get());
    fk_.fk(q9_.get());
    const zVec3D a = fk_.linkWorldPos(hand_);
    for (int j = 0; j < kArm; ++j) q8_[j] = q_ref[j];
    map_.expand(q8_.get(), q9_.get());
    fk_.fk(q9_.get());
    const zVec3D b = fk_.linkWorldPos(hand_);
    double sq = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double d = a.e[k] - b.e[k];
      sq += d * d;
    }
    return 1000.0 * std::sqrt(sq);
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      wide_.arm(t, measured);
    } else {
      if (!envelope_.stopped() && envelope_.update(t, measured)) {
        r_.stop = envelope_.stop();
      }
      (void)wide_.update(t, measured);
    }
    const double s = t - pd_.engageTime() - kStartAfterS;
    const ArmTrackPd::Telemetry& tel = pd_.telemetry();
    const bool in_motion = s >= 0.0 && s <= r_.duration_s;
    if (in_motion) {
      ++r_.samples;
      for (int j = 0; j < kArm; ++j) {
        const double err = truth.q[j] - tel.q_ref[j];
        r_.err_max_deg[j] =
            std::max(r_.err_max_deg[j], kRadToDeg * std::fabs(err));
        sum_sq_[j] += err * err;
        r_.err_read_max_deg[j] =
            std::max(r_.err_read_max_deg[j],
                     kRadToDeg * std::fabs(state.q[j] - tel.q_ref[j]));
        r_.peak_tau_pd[j] =
            std::max(r_.peak_tau_pd[j], std::fabs(tel.tau_pd[j]));
        r_.peak_tau_ff[j] =
            std::max(r_.peak_tau_ff[j], std::fabs(tel.tau_ff[j]));
        r_.ref_speed_max[j] =
            std::max(r_.ref_speed_max[j], std::fabs(tel.dq_ref[j]));
        if (std::fabs(tel.dq_ref[j]) > 0.05) {
          ++moving_[j];
          if (sim_.stuck(j)) ++moving_stuck_[j];
        }
      }
      if (r_.samples % 10 == 0) {
        const double h = handError(truth, tel.q_ref);
        r_.hand_max_mm = std::max(r_.hand_max_mm, h);
        hand_sq_ += h * h;
        ++hand_n_;
      }
    }
    if (s < r_.duration_s + kTailS) return true;
    const double n = static_cast<double>(std::max<std::uint64_t>(1, r_.samples));
    for (int j = 0; j < kArm; ++j) {
      r_.residual_deg[j] = kRadToDeg * (truth.q[j] - tel.q_ref[j]);
      r_.err_rms_deg[j] = kRadToDeg * std::sqrt(sum_sq_[j] / n);
      r_.stuck_share[j] =
          moving_[j] == 0 ? 0.0
                          : static_cast<double>(moving_stuck_[j]) /
                                static_cast<double>(moving_[j]);
      r_.clamped[j] = pd_.clampedUpdates(j);
      r_.mean_speed_max[j] = wide_.maxSpeed(j);
    }
    r_.hand_rms_mm =
        std::sqrt(hand_sq_ / static_cast<double>(std::max<std::uint64_t>(
                                 1, hand_n_)));
    r_.hand_end_mm = handError(truth, tel.q_ref);
    r_.done = true;
    return false;
  }

  SimArm& sim_;
  ArmTrackPd& pd_;
  ChainModel& fk_;
  const JointMap& map_;
  ArmResult& r_;
  const int hand_;
  MotionEnvelope envelope_;
  MotionEnvelope wide_{unlimited()};
  bool engage_asked_ = false;
  Arm7 sum_sq_{};
  std::array<std::uint64_t, kArm> moving_{}, moving_stuck_{};
  double hand_sq_ = 0.0;
  std::uint64_t hand_n_ = 0;
  ZVector q8_{kCanonicalDof};
  ZVector q9_{rtctrl::model::kModelDof};
};

ArmResult runArm(const ArmReference& ref, const ArmCase& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    opt.initial_q8[static_cast<std::size_t>(i)] =
        ref.first[static_cast<std::size_t>(i)];
  }
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, c.rotor);
  // every arm joint is a controlled joint here: none borrows the
  // simulator's numeric damping
  opt.numeric_damping_ratio8.assign(kCanonicalDof, 0.0);
  opt.numeric_damping_ratio8[kArm] = opt.numeric_damping_ratio;
  opt.static_friction8.assign(kCanonicalDof, 0.0);
  opt.kinetic_friction8.assign(kCanonicalDof, 0.0);
  for (int j = 0; j < kArm; ++j) {
    opt.static_friction8[static_cast<std::size_t>(j)] = c.fs[j];
    opt.kinetic_friction8[static_cast<std::size_t>(j)] = c.ratio * c.fs[j];
  }
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  if (c.model_mass != 1.0) model.scaleMassProperties(c.model_mass);
  JointMap map{model};
  ChainModel fk{opt.model_path};
  JointMap fk_map{fk};
  ArmTrackPd pd{model, map, c.gains};
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setReference(&ref, c.speed, kStartAfterS);
  ArmTrackPd::Feedforward ff;
  ff.dynamics = c.ff_dynamics;
  ff.rotor.fill(c.ff_rotor);
  for (int j = 0; j < kArm; ++j) {
    ff.friction[j] = c.ff_friction * c.ratio * c.fs[j];
  }
  pd.setFeedforward(ff);

  ArmResult r;
  r.duration_s = ref.duration() / c.speed;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  ArmProbe probe{sim, pd, fk, fk_map, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, r.duration_s + kTailS + 10.0, &probe,
                         &report, rtctrl::arm::replyPaced1kHzPolicy());
  r.end = report.end;
  return r;
}

const char* stopName(MotionEnvelope::Kind k) {
  switch (k) {
    case MotionEnvelope::Kind::kDisplacement: return "displacement";
    case MotionEnvelope::Kind::kSpeed: return "speed";
    default: return "none";
  }
}

void row(const char* name, const Arm7& v, const char* fmt) {
  std::printf("      %-22s", name);
  for (int j = 0; j < kArm; ++j) std::printf(fmt, v[j]);
  std::printf("\n");
}

void print(const ArmCase& c, const ArmResult& r) {
  std::printf(
      "  %-22s x%.1f ratio %.2f rotor %.3f (ff: model %d rotor %.3f friction "
      "%.2f, mass x%.2f) | hand max %6.1f rms %6.1f end %6.1f mm | stop as "
      "built: %s j%d at %.2f s%s\n",
      c.label, c.speed, c.ratio, c.rotor, c.ff_dynamics ? 1 : 0, c.ff_rotor,
      c.ff_friction, c.model_mass, r.hand_max_mm, r.hand_rms_mm,
      r.hand_end_mm, stopName(r.stop.kind), r.stop.joint, r.stop.t,
      r.done ? "" : "  NOT DONE");
  row("error max [deg]", r.err_max_deg, " %7.2f");
  row("error rms [deg]", r.err_rms_deg, " %7.2f");
  row("reading - reference max", r.err_read_max_deg, " %7.2f");
  row("residual [deg]", r.residual_deg, " %+7.2f");
  Arm7 stuck{}, clamp{};
  for (int j = 0; j < kArm; ++j) {
    stuck[j] = 100.0 * r.stuck_share[j];
    clamp[j] = static_cast<double>(r.clamped[j]);
  }
  row("stuck while moving [%]", stuck, " %7.0f");
  row("peak feedback [Nm]", r.peak_tau_pd, " %7.2f");
  row("cap acted [updates]", clamp, " %7.0f");
  row("peak feedforward [Nm]", r.peak_tau_ff, " %7.2f");
  row("50 ms mean speed max", r.mean_speed_max, " %7.2f");
  row("reference speed max", r.ref_speed_max, " %7.2f");
}

bool reference(ArmReference* ref) {
  const char* path = std::getenv("RTCTRL_TRACK_REFERENCE");
  if (path == nullptr || *path == '\0') {
    std::printf("RTCTRL_TRACK_REFERENCE is not set: skipped\n");
    return false;
  }
  if (!loadReference(path, 3, ref)) {
    std::printf("the reference could not be read: skipped\n");
    return false;
  }
  return true;
}

}  // namespace

TEST_CASE("arm track explore: the law is JointPd's on a hold of seven joints",
          "[.][arm_track_explore]") {
  ChainModel model{kModelPath};
  JointMap map{model};
  JointPd pd{model, map};
  const ArmTrackPd::Gains gains = gainsA();
  for (int j = 0; j < kArm; ++j) {
    pd.setJoint(j, gains.kp[j], gains.kd[j], gains.cap[j]);
  }
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  ArmTrackPd copy{model, map, gains};
  copy.setVelocityFilterTau(elbow::kVelocityFilterTau);
  copy.setRampTime(elbow::kRampS);

  const double lsb = x7::LaggedArm::kPosLsb;
  JointState state;
  JointCommand a, b;
  double worst = 0.0;
  std::uint64_t capped = 0;
  double t = 0.0;
  for (int k = 0; k < 4000; ++k) {
    t += 0.001 + 0.0002 * std::sin(0.37 * k);
    for (int i = 0; i < kCanonicalDof; ++i) {
      const double q = 0.1 * i - 0.5 + 0.3 * std::sin(0.004 * k + i) +
                       0.002 * std::sin(0.9 * k + 2 * i);
      state.q[i] = lsb * std::round(q / lsb);
    }
    if (k == 300) {
      REQUIRE(pd.engage());
      REQUIRE(copy.engage());
    }
    pd.update(state, a, t);
    copy.update(state, b, t);
    for (int i = 0; i < kCanonicalDof; ++i) {
      worst = std::max(worst, std::fabs(a.tau[i] - b.tau[i]));
    }
    for (int j = 0; j < kArm; ++j) {
      if (pd.telemetry(j).clamped) ++capped;
    }
  }
  std::printf("law against JointPd over 4000 updates of seven joints: "
              "largest difference %.3g Nm; the cap acted %llu times\n",
              worst, static_cast<unsigned long long>(capped));
  CHECK(worst < 1e-12);
  CHECK(capped > 700);
  for (int j = 0; j < kArm; ++j) {
    CHECK(pd.clampedUpdates(j) == copy.clampedUpdates(j));
  }
}

// What the reference asks of each joint: its range and speed, the
// link-side inertia on its axis along the motion (the mass matrix's
// diagonal, from the inverse dynamics), the gravity torque, and the size
// of the model's dynamic feedforward at each playback speed.
TEST_CASE("arm track explore: what the taught motion asks of each joint",
          "[.][arm_track_explore]") {
  ArmReference ref;
  if (!reference(&ref)) return;
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q{kCanonicalDof}, dq{kCanonicalDof}, ddq{kCanonicalDof};
  ZVector g{kCanonicalDof}, id{kCanonicalDof};
  Arm7 range_lo, range_hi, speed{}, accel{}, m_lo, m_hi, g_max{};
  range_lo.fill(1e9);
  range_hi.fill(-1e9);
  m_lo.fill(1e9);
  m_hi.fill(0.0);
  std::array<Arm7, 3> dyn_max{};
  const double speeds[] = {1.0, 2.0, 3.0};
  for (std::size_t i = 0; i < ref.frames(); i += 5) {
    const double s = ref.dt * static_cast<double>(i);
    for (int k = 0; k < 3; ++k) {
      Arm7 off, rate, acc;
      ref.at(s / speeds[k], speeds[k], &off, &rate, &acc);
      for (int n = 0; n < kCanonicalDof; ++n) {
        q[n] = n < kArm ? ref.q[n].front() + off[n]
                        : ref.first[static_cast<std::size_t>(n)];
        dq[n] = n < kArm ? rate[n] : 0.0;
        ddq[n] = n < kArm ? acc[n] : 0.0;
      }
      model.gravityTorque(map, q.get(), g.get());
      model.inverseDynamics(map, q.get(), dq.get(), ddq.get(), id.get());
      for (int j = 0; j < kArm; ++j) {
        dyn_max[k][j] = std::max(dyn_max[k][j], std::fabs(id[j] - g[j]));
        if (k != 0) continue;
        range_lo[j] = std::min(range_lo[j], q[j]);
        range_hi[j] = std::max(range_hi[j], q[j]);
        speed[j] = std::max(speed[j], std::fabs(rate[j]));
        accel[j] = std::max(accel[j], std::fabs(acc[j]));
        g_max[j] = std::max(g_max[j], std::fabs(g[j]));
      }
    }
    // the mass matrix's diagonal at this frame
    for (int n = 0; n < kCanonicalDof; ++n) dq[n] = 0.0;
    for (int j = 0; j < kArm; ++j) {
      for (int n = 0; n < kCanonicalDof; ++n) ddq[n] = n == j ? 1.0 : 0.0;
      model.inverseDynamics(map, q.get(), dq.get(), ddq.get(), id.get());
      const double m = id[j] - g[j];
      m_lo[j] = std::min(m_lo[j], m);
      m_hi[j] = std::max(m_hi[j], m);
    }
  }
  Arm7 range;
  for (int j = 0; j < kArm; ++j) {
    range[j] = kRadToDeg * (range_hi[j] - range_lo[j]);
  }
  std::printf("reference: %zu frames at %.3f s, %.2f s\n", ref.frames(),
              ref.dt, ref.duration());
  std::printf("      %-22s", "joint");
  for (int j = 0; j < kArm; ++j) std::printf(" %7d", j);
  std::printf("\n");
  row("range [deg]", range, " %7.1f");
  row("peak speed [rad/s]", speed, " %7.2f");
  row("peak accel [rad/s^2]", accel, " %7.1f");
  row("link inertia min", m_lo, " %7.4f");
  row("link inertia max", m_hi, " %7.4f");
  row("gravity max [Nm]", g_max, " %7.2f");
  row("model ff max x1 [Nm]", dyn_max[0], " %7.3f");
  row("model ff max x2 [Nm]", dyn_max[1], " %7.3f");
  row("model ff max x3 [Nm]", dyn_max[2], " %7.3f");

  // the model's cost per update: the law's three evaluations
  const auto t0 = std::chrono::steady_clock::now();
  const int n_eval = 20000;
  for (int k = 0; k < n_eval; ++k) {
    model.gravityTorque(map, q.get(), g.get());
    model.inverseDynamics(map, q.get(), dq.get(), ddq.get(), id.get());
    model.gravityTorque(map, q.get(), g.get());
  }
  const double us =
      std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - t0)
          .count() /
      n_eval;
  std::printf("two gravity terms and one inverse dynamics: %.1f us per "
              "update on this host (unpinned, not real time)\n", us);
}

std::vector<double> playbackSpeeds() {
  const char* only = std::getenv("RTCTRL_TRACK_SPEEDS");
  std::vector<double> speeds{1.0, 2.0, 3.0};
  if (only != nullptr && *only != '\0') {
    speeds.clear();
    std::istringstream ss(only);
    double v = 0.0;
    while (ss >> v) speeds.push_back(v);
  }
  return speeds;
}

// The same with friction on the two weight-carrying joints only: what
// candidate A does on joints that nothing but its own damping slows.
TEST_CASE("arm track explore: seven joints with friction on the loaded joints",
          "[.][arm_track_explore]") {
  ArmReference ref;
  if (!reference(&ref)) return;
  for (double speed : playbackSpeeds()) {
    std::printf("playback x%.1f\n", speed);
    std::vector<ArmCase> cases;
    ArmCase c;
    c.fs = kStaticLoaded;
    c.label = "A alone";
    cases.push_back(c);
    c.label = "A + model + rotor";
    c.ff_dynamics = true;
    c.ff_rotor = c.rotor;
    cases.push_back(c);
    c.label = "A + all";
    c.ff_friction = 1.0;
    cases.push_back(c);
    ArmCase d = c;
    d.label = "all, friction -30%";
    d.ff_friction = 0.7;
    cases.push_back(d);
    d = c;
    d.label = "all, friction +30%";
    d.ff_friction = 1.3;
    cases.push_back(d);
    d = c;
    d.label = "all, rotor 0.005";
    d.rotor = 0.005;
    cases.push_back(d);
    d = c;
    d.label = "all, rotor 0.05";
    d.rotor = 0.05;
    cases.push_back(d);
    d = c;
    d.label = "all, model mass -10%";
    d.model_mass = 0.9;
    cases.push_back(d);
    for (const ArmCase& c0 : cases) {
      ArmCase k = c0;
      k.speed = speed;
      const ArmResult r = runArm(ref, k);
      print(k, r);
      CHECK(r.done);
    }
  }
}

TEST_CASE("arm track explore: seven joints follow the taught motion",
          "[.][arm_track_explore]") {
  ArmReference ref;
  if (!reference(&ref)) return;
  for (double speed : playbackSpeeds()) {
    std::printf("playback x%.1f\n", speed);
    std::vector<ArmCase> cases;
    {
      ArmCase c;
      c.label = "A alone";
      cases.push_back(c);
      c.label = "A + friction";
      c.ff_friction = 1.0;
      cases.push_back(c);
      c.label = "A + friction + model";
      c.ff_dynamics = true;
      cases.push_back(c);
      c.label = "A + all";
      c.ff_rotor = c.rotor;
      cases.push_back(c);
      // what the feedforward does not know
      ArmCase d = c;
      d.label = "all, friction -30%";
      d.ff_friction = 0.7;
      cases.push_back(d);
      d = c;
      d.label = "all, friction +30%";
      d.ff_friction = 1.3;
      cases.push_back(d);
      d = c;
      d.label = "all, sliding 0.5";
      d.ratio = 0.5;
      cases.push_back(d);
      d = c;
      d.label = "all, rotor 0.005";
      d.rotor = 0.005;  // the feedforward keeps 0.02
      cases.push_back(d);
      d = c;
      d.label = "all, rotor 0.05";
      d.rotor = 0.05;
      cases.push_back(d);
      d = c;
      d.label = "all, model mass -10%";
      d.model_mass = 0.9;
      cases.push_back(d);
      d = c;
      d.label = "all, model mass +10%";
      d.model_mass = 1.1;
      cases.push_back(d);
    }
    for (const ArmCase& c0 : cases) {
      ArmCase c = c0;
      c.speed = speed;
      const ArmResult r = runArm(ref, c);
      print(c, r);
      CHECK(r.done);
    }
  }
}

// The model's torques along a motion, one row per frame, to
// RTCTRL_TRACK_TRACE_DIR/model_torques.csv: for comparing a logged run's
// measured torques with the gravity term and the model's dynamic term (the
// motion can be a log's measured positions written as a .zvs).
TEST_CASE("arm track explore: the model's torques along a motion",
          "[.][arm_track_explore]") {
  ArmReference ref;
  if (!reference(&ref)) return;
  const char* dir = std::getenv("RTCTRL_TRACK_TRACE_DIR");
  if (dir == nullptr || *dir == '\0') {
    std::printf("RTCTRL_TRACK_TRACE_DIR is not set: skipped\n");
    return;
  }
  std::FILE* out =
      std::fopen((std::string(dir) + "/model_torques.csv").c_str(), "w");
  REQUIRE(out != nullptr);
  std::fprintf(out, "frame");
  for (int j = 0; j < kArm; ++j) {
    std::fprintf(out, ",q%d,dq%d,ddq%d,g%d,dyn%d", j, j, j, j, j);
  }
  std::fprintf(out, "\n");
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q{kCanonicalDof}, dq{kCanonicalDof}, ddq{kCanonicalDof};
  ZVector g{kCanonicalDof}, id{kCanonicalDof};
  for (std::size_t i = 0; i < ref.frames(); ++i) {
    for (int n = 0; n < kCanonicalDof; ++n) {
      q[n] = n < kArm ? ref.q[n][i] : ref.first[static_cast<std::size_t>(n)];
      dq[n] = n < kArm ? ref.dq[n][i] : 0.0;
      ddq[n] = n < kArm ? ref.ddq[n][i] : 0.0;
    }
    model.gravityTorque(map, q.get(), g.get());
    model.inverseDynamics(map, q.get(), dq.get(), ddq.get(), id.get());
    std::fprintf(out, "%zu", i);
    for (int j = 0; j < kArm; ++j) {
      std::fprintf(out, ",%.6f,%.5f,%.4f,%.5f,%.5f", q[j], dq[j], ddq[j],
                   g[j], id[j] - g[j]);
    }
    std::fprintf(out, "\n");
  }
  std::fclose(out);
  std::printf("%zu frames written\n", ref.frames());
}
