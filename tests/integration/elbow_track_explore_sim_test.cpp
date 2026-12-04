// Exploration, hidden (tags "[.]": never run by ctest): the elbow alone
// follows its own column of a taught trajectory at 1 kHz under candidate
// A's law, against dry friction, the other joints floating on their own
// friction. A first look at what following a recorded motion in current
// mode asks of the law: how far the elbow lags a slow reference when the
// feedback has to break it loose, and what a friction feedforward on the
// reference's direction changes.
//
// Nothing here is a controller: JointPd has no moving reference beyond its
// out-and-back motion and its step, so the law is copied into TrackPd
// below with a reference that is a function of time, and the copy is
// checked against JointPd sample by sample on a hold. What a reference
// interface in JointPd should be is a design question for the reviewer;
// these cases only size the problem.
//
// The reference is the operator's private data (a .zvs written by
// x7_teach): its path comes from RTCTRL_TRACK_REFERENCE and the cases skip
// without it. RTCTRL_TRACK_TRACE_DIR, when set, receives one CSV per run.

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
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
#include "rtctrl/model/trajectory.hpp"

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
using x7::gravity::MotionEnvelope;
namespace elbow = rtctrl::arm::tuning::elbow_pd;

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kPosLsb = x7::LaggedArm::kPosLsb;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr double kVelTau = 0.12;     // LaggedArm's servo-style dq lag [s]
constexpr double kEngageS = 0.5;     // the "release marker"
constexpr double kStartAfterS = 1.0; // the motion starts this long after it
constexpr double kTailS = 1.5;       // watched after the reference's end
// joint_pd_elbow_sim_test's friction on the other arm joints [Nm]
const std::vector<double> kOtherStatic{1.5, 1.5, 0.6, 0.0,
                                       0.05, 0.2, 0.2, 0.0};
const std::vector<double> kOtherKinetic{1.2, 1.2, 0.5, 0.0,
                                        0.04, 0.15, 0.15, 0.0};
constexpr double kOtherRotor = 0.05;  // [kg m^2]

// One joint's column of a .zvs motion ("dt n ( v1 ... vn )" per frame),
// smoothed and interpolated. The frames are a hand-taught recording at the
// encoder's resolution: their differences are steps of whole counts, so
// the column is smoothed (moving averages, zero phase) before it is
// differentiated, and interpolated between frames by cubic Hermite pieces
// on the smoothed values and their central differences.
struct Reference {
  double dt = 0.0;               // [s] between frames
  std::vector<double> first;     // the first frame, every column [rad]
  std::vector<double> q;         // the joint's smoothed column [rad]
  std::vector<double> dq;        // its rate at the frames [rad/s]

  double duration() const {
    return dt * static_cast<double>(q.size() - 1);
  }
  // The offset from the first frame [rad] and its rate [rad/s] at `s`
  // seconds into the motion; at rest on its ends outside it.
  void at(double s, double* off, double* rate) const {
    if (s <= 0.0) {
      *off = 0.0;
      *rate = 0.0;
      return;
    }
    if (s >= duration()) {
      *off = q.back() - q.front();
      *rate = 0.0;
      return;
    }
    const std::size_t i =
        std::min(static_cast<std::size_t>(s / dt), q.size() - 2);
    const double u = s / dt - static_cast<double>(i);
    const double u2 = u * u, u3 = u2 * u;
    const double p = (2 * u3 - 3 * u2 + 1) * q[i] +
                     (u3 - 2 * u2 + u) * dt * dq[i] +
                     (-2 * u3 + 3 * u2) * q[i + 1] +
                     (u3 - u2) * dt * dq[i + 1];
    const double dp = ((6 * u2 - 6 * u) * q[i] +
                       (3 * u2 - 4 * u + 1) * dt * dq[i] +
                       (-6 * u2 + 6 * u) * q[i + 1] +
                       (3 * u2 - 2 * u) * dt * dq[i + 1]) /
                      dt;
    *off = p - q.front();
    *rate = dp;
  }
};

bool loadReference(const std::string& path, int column, int passes,
                   Reference* ref) {
  std::ifstream in(path);
  if (!in) return false;
  std::vector<double> col;
  std::string line;
  while (std::getline(in, line)) {
    for (char& ch : line) {
      if (ch == '(' || ch == ')') ch = ' ';
    }
    std::istringstream ss(line);
    double dt = 0.0;
    int n = 0;
    if (!(ss >> dt >> n) || n <= column) continue;
    std::vector<double> row(static_cast<std::size_t>(n));
    bool ok = true;
    for (int k = 0; k < n; ++k) {
      if (!(ss >> row[static_cast<std::size_t>(k)])) ok = false;
    }
    if (!ok) continue;
    if (col.empty()) {
      ref->dt = dt;
      ref->first = row;
    }
    col.push_back(row[static_cast<std::size_t>(column)]);
  }
  if (col.size() < 8 || !(ref->dt > 0.0)) return false;
  // zero-phase smoothing: `passes` moving averages over five frames, the
  // ends held
  const int n = static_cast<int>(col.size());
  for (int pass = 0; pass < passes; ++pass) {
    std::vector<double> out(col.size());
    for (int i = 0; i < n; ++i) {
      double sum = 0.0;
      for (int k = -2; k <= 2; ++k) {
        sum += col[static_cast<std::size_t>(std::clamp(i + k, 0, n - 1))];
      }
      out[static_cast<std::size_t>(i)] = sum / 5.0;
    }
    col.swap(out);
  }
  ref->q = col;
  ref->dq.assign(col.size(), 0.0);
  for (int i = 1; i + 1 < n; ++i) {
    ref->dq[static_cast<std::size_t>(i)] =
        (col[static_cast<std::size_t>(i + 1)] -
         col[static_cast<std::size_t>(i - 1)]) /
        (2.0 * ref->dt);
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

// JointPd's law on one joint (no hysteresis, no residual, deferred
// engagement), with a reference that moves: the anchor plus an offset and
// its rate, both functions of the run time. A feedforward torque can be
// added outside the cap, as JointPd's bias is. Every other joint gets the
// gravity term alone.
class TrackPd : public rtctrl::arm::Controller {
 public:
  struct Telemetry {
    double q_ref = 0.0, dq_ref = 0.0, v = 0.0;
    double tau_pd = 0.0, tau_ff = 0.0;
    bool clamped = false;
  };
  using Offset = std::function<void(double t, double* off, double* rate)>;

  TrackPd(ChainModel& chain, const JointMap& map, int joint, double kp,
          double kd, double cap)
      : chain_(chain), map_(map), joint_(joint), kp_(kp), kd_(kd), cap_(cap) {}

  void setVelocityFilterTau(double tau_s) { vel_tau_ = tau_s; }
  void setRampTime(double ramp_s) { ramp_s_ = ramp_s; }
  void setReference(Offset offset) { offset_ = std::move(offset); }
  // The feedforward [Nm] as a function of the reference's rate [rad/s]
  // and acceleration [rad/s^2] (the rate's backward difference).
  void setFeedforward(std::function<double(double rate, double acc)> ff) {
    ff_ = std::move(ff);
  }
  bool engage() {
    if (engaged() || engage_requested_) return false;
    engage_requested_ = true;
    return true;
  }
  bool engaged() const { return t_engage_ >= 0.0; }
  double engageTime() const { return t_engage_; }
  double anchor() const { return anchor_; }
  const Telemetry& telemetry() const { return tel_; }
  std::uint64_t clampedUpdates() const { return clamped_updates_; }

  void update(const JointState& state, JointCommand& cmd,
              double t) override {
    cmd.mode = ControlMode::Current;
    if (t_first_ >= 0.0 && !(t > t_last_)) {
      for (int i = 0; i < kCanonicalDof; ++i) {
        zVecElemNC(cmd.tau.get(), i) = tau_cmd_[i];
      }
      return;
    }
    chain_.gravityTorque(map_, state.q.get(), cmd.tau.get());
    const double q = zVecElemNC(state.q.get(), joint_);
    if (t_first_ < 0.0) {
      t_first_ = t;
      anchor_ = q;
      q_prev_ = q;
      v_ = 0.0;
      tel_ = Telemetry{};
      tel_.q_ref = q;
    } else {
      const double dt = t - t_last_;
      const double alpha = vel_tau_ <= 0.0 ? 1.0 : dt / (vel_tau_ + dt);
      const bool engaging = !engaged() && engage_requested_;
      if (engaging) {
        t_engage_ = t;
        anchor_ = q;
      }
      const double since = engaged() ? t - t_engage_ : 0.0;
      const double ramp =
          !engaged() ? 0.0
                     : ramp_s_ <= 0.0 ? 1.0 : std::min(1.0, since / ramp_s_);
      v_ += alpha * ((q - q_prev_) / dt - v_);
      q_prev_ = q;
      if (!engaged()) {
        tel_ = Telemetry{};
        tel_.q_ref = q;
        tel_.v = v_;
      } else {
        double off = 0.0, rate = 0.0;
        if (offset_) offset_(t, &off, &rate);
        const double q_ref = anchor_ + off;
        const double pd = ramp * (kp_ * (q_ref - q) + kd_ * (rate - v_));
        const double capped = std::clamp(pd, -cap_, cap_);
        const bool clamped = capped != pd;
        if (clamped) ++clamped_updates_;
        const double acc = have_rate_ ? (rate - rate_prev_) / dt : 0.0;
        rate_prev_ = rate;
        have_rate_ = true;
        const double ff = ff_ ? ramp * ff_(rate, acc) : 0.0;
        zVecElemNC(cmd.tau.get(), joint_) += capped + ff;
        tel_ = {q_ref, rate, v_, capped, ff, clamped};
      }
    }
    t_last_ = t;
    for (int i = 0; i < kCanonicalDof; ++i) {
      tau_cmd_[i] = zVecElemNC(cmd.tau.get(), i);
    }
  }

 private:
  ChainModel& chain_;
  const JointMap& map_;
  const int joint_;
  const double kp_, kd_, cap_;
  double vel_tau_ = 0.003;
  double ramp_s_ = 0.5;
  Offset offset_;
  std::function<double(double, double)> ff_;
  double rate_prev_ = 0.0;
  bool have_rate_ = false;
  bool engage_requested_ = false;
  double t_first_ = -1.0, t_engage_ = -1.0, t_last_ = -1.0;
  double anchor_ = 0.0, q_prev_ = 0.0, v_ = 0.0;
  std::uint64_t clamped_updates_ = 0;
  Telemetry tel_;
  double tau_cmd_[kCanonicalDof] = {};
};

struct TrackCase {
  double kp = elbow::kCandidateA.kp;
  double kd = elbow::kCandidateA.kd;
  double cap = elbow::kCandidateATorqueCapNm;
  double fs = 0.65;      // the elbow's static friction [Nm]
  double ratio = 1.0;    // its kinetic friction over the static
  double rotor = 0.02;   // reflected inertia on the elbow [kg m^2]
  double speed = 1.0;    // playback speed of the reference
  // Friction feedforward: ff_nm x tanh(reference rate / kFfBlend), outside
  // the cap. 0: none.
  double ff_nm = 0.0;
  // Inertia feedforward: ff_inertia [kg m^2] x the reference's
  // acceleration, outside the cap. 0: none.
  double ff_inertia = 0.0;
  const char* label = "";
};
constexpr double kFfBlend = 0.02;  // [rad/s]

struct TrackResult {
  bool done = false;
  rtctrl::arm::RunEnd end = rtctrl::arm::RunEnd::kCycleCap;
  double duration_s = 0.0;       // of the reference as played
  double ref_peak_speed = 0.0;   // [rad/s]
  double ref_range_deg = 0.0;
  // over the reference's motion (true position against the reference)
  double err_max_deg = 0.0;
  double err_rms_deg = 0.0;
  double err_enc_max_deg = 0.0;  // the reading the PD sees
  double stuck_share = 0.0;      // of the samples with |ref rate| > 0.05
  int slips = 0;                 // stick-to-slip transitions
  double peak_speed = 0.0;       // [rad/s] true
  double peak_tau_pd = 0.0;      // [Nm]
  std::uint64_t clamped = 0;
  std::uint64_t samples = 0;
  // kTailS after the reference's end
  double residual_deg = 0.0;     // true position minus the final reference
  double other_deg = 0.0;        // largest other arm joint displacement
  int other_joint = -1;
  // the motion stop as built (30 degrees from the engagement, 2 rad/s over
  // 50 ms), as an observer: the first stop, had it been running
  MotionEnvelope::Stop stop;
  double stop_speed = 0.0;       // the largest 50 ms mean speed of any
                                 // arm joint over the whole run [rad/s]
};

struct TrackProbe : CycleObserver {
  TrackProbe(SimArm& sim, TrackPd& pd, const Reference& ref,
             const TrackCase& c, TrackResult& r, std::FILE* trace)
      : sim_(sim), pd_(pd), ref_(ref), case_(c), result_(r), trace_(trace) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    const int e = elbow::kJoint;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      wide_.arm(t, measured);
      for (int i = 0; i < kCanonicalDof; ++i) q_engage_[i] = truth.q[i];
    } else {
      if (!envelope_.stopped() && envelope_.update(t, measured)) {
        result_.stop = envelope_.stop();
      }
      (void)wide_.update(t, measured);
    }
    const double t0 = pd_.engageTime() + kStartAfterS;
    const double s = t - t0;
    const TrackPd::Telemetry& tel = pd_.telemetry();
    const double err = truth.q[e] - tel.q_ref;
    const bool stuck = sim_.stuck(e);
    if (trace_ != nullptr) {
      std::fprintf(trace_, "%.4f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",
                   s, tel.q_ref, truth.q[e], state.q[e], tel.dq_ref,
                   truth.dq[e], tel.tau_pd, tel.tau_ff, stuck ? 1 : 0,
                   tel.clamped ? 1 : 0);
    }
    if (s >= 0.0 && s <= result_.duration_s) {
      ++result_.samples;
      result_.err_max_deg =
          std::max(result_.err_max_deg, kRadToDeg * std::fabs(err));
      sum_sq_ += err * err;
      result_.err_enc_max_deg =
          std::max(result_.err_enc_max_deg,
                   kRadToDeg * std::fabs(state.q[e] - tel.q_ref));
      result_.peak_speed =
          std::max(result_.peak_speed, std::fabs(truth.dq[e]));
      result_.peak_tau_pd =
          std::max(result_.peak_tau_pd, std::fabs(tel.tau_pd));
      if (std::fabs(tel.dq_ref) > 0.05) {
        ++moving_;
        if (stuck) ++moving_stuck_;
      }
      if (was_stuck_ && !stuck) ++result_.slips;
    }
    was_stuck_ = stuck;
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      if (i == e) continue;
      const double d = kRadToDeg * std::fabs(truth.q[i] - q_engage_[i]);
      if (d > result_.other_deg) {
        result_.other_deg = d;
        result_.other_joint = i;
      }
    }
    if (s < result_.duration_s + kTailS) return true;
    result_.residual_deg = kRadToDeg * err;
    result_.err_rms_deg =
        kRadToDeg * std::sqrt(sum_sq_ / static_cast<double>(std::max<
                                             std::uint64_t>(1, result_.samples)));
    result_.stuck_share =
        moving_ == 0 ? 0.0
                     : static_cast<double>(moving_stuck_) /
                           static_cast<double>(moving_);
    result_.clamped = pd_.clampedUpdates();
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      result_.stop_speed = std::max(result_.stop_speed, wide_.maxSpeed(i));
    }
    result_.done = true;
    return false;
  }

  SimArm& sim_;
  TrackPd& pd_;
  const Reference& ref_;
  const TrackCase& case_;
  TrackResult& result_;
  std::FILE* trace_;
  MotionEnvelope envelope_;
  MotionEnvelope wide_{unlimited()};
  bool engage_asked_ = false;
  bool was_stuck_ = true;
  double q_engage_[kCanonicalDof] = {};
  double sum_sq_ = 0.0;
  std::uint64_t moving_ = 0, moving_stuck_ = 0;
};

TrackResult runTrack(const Reference& ref, const TrackCase& c,
                     const std::string& trace_path) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  // the reference's first frame: seven arm joints, then the gripper
  opt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    opt.initial_q8[static_cast<std::size_t>(i)] =
        ref.first[static_cast<std::size_t>(i)];
  }
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[elbow::kJoint] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[elbow::kJoint] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[elbow::kJoint] = c.fs;
  opt.kinetic_friction8[elbow::kJoint] = c.ratio * c.fs;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  TrackPd pd{model, map, elbow::kJoint, c.kp, c.kd, c.cap};
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);

  TrackResult r;
  r.duration_s = ref.duration() / c.speed;
  for (std::size_t i = 0; i < ref.q.size(); ++i) {
    r.ref_peak_speed =
        std::max(r.ref_peak_speed, c.speed * std::fabs(ref.dq[i]));
  }
  r.ref_range_deg =
      kRadToDeg * (*std::max_element(ref.q.begin(), ref.q.end()) -
                   *std::min_element(ref.q.begin(), ref.q.end()));
  const double speed = c.speed;
  pd.setReference([&pd, &ref, speed](double t, double* off, double* rate) {
    ref.at(speed * (t - pd.engageTime() - kStartAfterS), off, rate);
    *rate *= speed;
  });
  if (c.ff_nm != 0.0 || c.ff_inertia != 0.0) {
    const double ff = c.ff_nm;
    const double inertia = c.ff_inertia;
    pd.setFeedforward([ff, inertia](double rate, double acc) {
      return ff * std::tanh(rate / kFfBlend) + inertia * acc;
    });
  }
  std::FILE* trace = nullptr;
  if (!trace_path.empty()) {
    trace = std::fopen(trace_path.c_str(), "w");
    if (trace != nullptr) {
      std::fprintf(trace, "s,q_ref,q_true,q_read,dq_ref,dq_true,tau_pd,"
                          "tau_ff,stuck,clamped\n");
    }
  }
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  TrackProbe probe{sim, pd, ref, c, r, trace};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, r.duration_s + kTailS + 10.0, &probe,
                         &report, rtctrl::arm::replyPaced1kHzPolicy());
  r.end = report.end;
  if (trace != nullptr) std::fclose(trace);
  return r;
}

const char* stopName(MotionEnvelope::Kind k) {
  switch (k) {
    case MotionEnvelope::Kind::kDisplacement: return "displacement";
    case MotionEnvelope::Kind::kSpeed: return "speed";
    default: return "none";
  }
}

void print(const TrackCase& c, const TrackResult& r) {
  std::printf(
      "  %-14s Fs %.2f ratio %.2f rotor %.3f x%.1f ff %.2f | err max %5.2f "
      "rms %5.2f deg (read %5.2f) residual %+5.2f | stuck %3.0f %% slips "
      "%3d | peak %.2f rad/s, pd %.2f Nm, cap %5llu of %5llu | stop %s j%d "
      "at %.2f s, mean speed %.2f | other j%d %.2f deg%s\n",
      c.label, c.fs, c.ratio, c.rotor, c.speed, c.ff_nm, r.err_max_deg,
      r.err_rms_deg, r.err_enc_max_deg, r.residual_deg,
      100.0 * r.stuck_share, r.slips, r.peak_speed, r.peak_tau_pd,
      static_cast<unsigned long long>(r.clamped),
      static_cast<unsigned long long>(r.samples), stopName(r.stop.kind),
      r.stop.joint, r.stop.t, r.stop_speed, r.other_joint, r.other_deg,
      r.done ? "" : "  NOT DONE");
}

bool reference(Reference* ref) {
  const char* path = std::getenv("RTCTRL_TRACK_REFERENCE");
  if (path == nullptr || *path == '\0') {
    std::printf("RTCTRL_TRACK_REFERENCE is not set: skipped\n");
    return false;
  }
  if (!loadReference(path, elbow::kJoint, 3, ref)) {
    std::printf("the reference could not be read: skipped\n");
    return false;
  }
  return true;
}

std::string tracePath(const TrackCase& c) {
  const char* dir = std::getenv("RTCTRL_TRACK_TRACE_DIR");
  if (dir == nullptr || *dir == '\0') return "";
  char name[160];
  std::snprintf(name, sizeof name,
                "/track_%s_fs%.2f_r%.2f_j%.3f_x%.1f_ff%.2f_i%.3f.csv", c.label,
                c.fs, c.ratio, c.rotor, c.speed, c.ff_nm, c.ff_inertia);
  return std::string(dir) + name;
}

}  // namespace

TEST_CASE("elbow track explore: the copied law is JointPd's on a hold",
          "[.][elbow_track_explore]") {
  ChainModel model{kModelPath};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(elbow::kJoint, elbow::kCandidateA.kp, elbow::kCandidateA.kd,
              elbow::kCandidateATorqueCapNm);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  TrackPd copy{model, map, elbow::kJoint, elbow::kCandidateA.kp,
               elbow::kCandidateA.kd, elbow::kCandidateATorqueCapNm};
  copy.setVelocityFilterTau(elbow::kVelocityFilterTau);
  copy.setRampTime(elbow::kRampS);

  JointState state;
  JointCommand a, b;
  double worst = 0.0;
  std::uint64_t capped = 0;
  double t = 0.0;
  for (int k = 0; k < 4000; ++k) {
    // uneven intervals, and an elbow that swings far enough for the cap
    t += 0.001 + 0.0002 * std::sin(0.37 * k);
    for (int i = 0; i < kCanonicalDof; ++i) {
      zVecElemNC(state.q.get(), i) = 0.1 * i;
    }
    const double q = -1.4 + 0.3 * std::sin(0.004 * k) +
                     0.002 * std::sin(0.9 * k);
    zVecElemNC(state.q.get(), elbow::kJoint) =
        kPosLsb * std::round(q / kPosLsb);
    if (k == 300) {
      REQUIRE(pd.engage());
      REQUIRE(copy.engage());
    }
    pd.update(state, a, t);
    copy.update(state, b, t);
    for (int i = 0; i < kCanonicalDof; ++i) {
      worst = std::max(worst, std::fabs(zVecElemNC(a.tau.get(), i) -
                                        zVecElemNC(b.tau.get(), i)));
    }
    if (pd.telemetry(elbow::kJoint).clamped) ++capped;
  }
  std::printf("copied law against JointPd over 4000 updates: largest "
              "difference %.3g Nm; the cap acted in %llu\n",
              worst, static_cast<unsigned long long>(capped));
  CHECK(worst < 1e-12);
  CHECK(capped > 100);
  CHECK(pd.clampedUpdates(elbow::kJoint) == copy.clampedUpdates());
}

TEST_CASE("elbow track explore: candidate A follows the taught elbow column",
          "[.][elbow_track_explore]") {
  Reference ref;
  if (!reference(&ref)) return;
  std::printf("reference: %zu frames at %.3f s, %.2f s; the elbow from "
              "%.1f deg, range %.1f deg\n",
              ref.q.size(), ref.dt, ref.duration(),
              kRadToDeg * ref.q.front(),
              kRadToDeg * (*std::max_element(ref.q.begin(), ref.q.end()) -
                           *std::min_element(ref.q.begin(), ref.q.end())));
  const double fss[] = {0.4, 0.65, 0.9};
  const double ratios[] = {1.0, 0.5};
  const double speeds[] = {1.0, 2.0};
  for (double speed : speeds) {
    std::printf("playback x%.1f\n", speed);
    for (double fs : fss) {
      for (double ratio : ratios) {
        // no feedforward; the kinetic level known exactly; 30 % low; 30 %
        // high
        const double ffs[] = {0.0, 1.0, 0.7, 1.3};
        const char* labels[] = {"A", "A+ff", "A+ff-30%", "A+ff+30%"};
        for (int k = 0; k < 4; ++k) {
          TrackCase c;
          c.fs = fs;
          c.ratio = ratio;
          c.speed = speed;
          c.ff_nm = ffs[k] * ratio * fs;
          c.label = labels[k];
          const TrackResult r = runTrack(ref, c, tracePath(c));
          print(c, r);
          CHECK(r.done);
        }
      }
    }
  }
}

// The elbow's link inertia about its axis in the taught postures is near
// joint_pd_elbow_sim_test's 0.031 kg m^2; the rotor's reflected inertia is
// each case's own.
TEST_CASE("elbow track explore: an inertia feedforward beside the friction's",
          "[.][elbow_track_explore]") {
  Reference ref;
  if (!reference(&ref)) return;
  const double speeds[] = {1.0, 2.0, 3.0};
  const double ratios[] = {1.0, 0.5};
  const double rotors[] = {0.005, 0.02, 0.05};
  for (double speed : speeds) {
    std::printf("playback x%.1f\n", speed);
    for (double rotor : rotors) {
      for (double ratio : ratios) {
        for (int k = 0; k < 3; ++k) {
          TrackCase c;
          c.fs = 0.65;
          c.ratio = ratio;
          c.rotor = rotor;
          c.speed = speed;
          c.ff_nm = k >= 1 ? ratio * c.fs : 0.0;
          c.ff_inertia = k >= 2 ? 0.031 + rotor : 0.0;
          c.label = k == 0 ? "A" : k == 1 ? "A+ff" : "A+ff+inertia";
          const TrackResult r = runTrack(ref, c, tracePath(c));
          print(c, r);
          CHECK(r.done);
        }
      }
    }
  }
}

// ---- JointPd's own track (startTrack): the home move from a release
// posture away from the motion's first frame, the arrival, then the elbow's
// column, on the controller itself and not on the copy above. ----
namespace {

// The taught motion as a model::Trajectory of the 8 canonical joints: the
// elbow's smoothed column at a playback speed, every other joint on the
// first frame.
class ElbowMotion : public rtctrl::model::Trajectory {
 public:
  ElbowMotion(const Reference& ref, double speed) : ref_(ref), speed_(speed) {}
  int size() const override { return kCanonicalDof; }
  double duration() const override { return ref_.duration() / speed_; }
  void sample(double s, zVec q, zVec dq, zVec ddq) const override {
    for (int i = 0; i < kCanonicalDof; ++i) {
      zVecElemNC(q, i) = ref_.first[static_cast<std::size_t>(i)];
      if (dq != nullptr) zVecElemNC(dq, i) = 0.0;
      if (ddq != nullptr) zVecElemNC(ddq, i) = 0.0;
    }
    double off = 0.0, rate = 0.0;
    ref_.at(speed_ * s, &off, &rate);
    zVecElemNC(q, elbow::kJoint) = ref_.q.front() + off;
    if (dq != nullptr) zVecElemNC(dq, elbow::kJoint) = speed_ * rate;
    if (ddq != nullptr) {
      const double h = 0.005;
      double o2 = 0.0, r_hi = 0.0, r_lo = 0.0;
      ref_.at(speed_ * s + h, &o2, &r_hi);
      ref_.at(speed_ * s - h, &o2, &r_lo);
      zVecElemNC(ddq, elbow::kJoint) =
          speed_ * speed_ * (r_hi - r_lo) / (2.0 * h);
    }
  }

 private:
  const Reference& ref_;
  double speed_;
};

struct HomeCase {
  double release_deg = 0.0;  // the elbow's release posture from the first
                             // frame [deg]
  double fs = 0.65, ratio = 1.0, rotor = 0.02, speed = 1.0;
  double ff_friction = 0.65;  // [Nm] the feedforward's level
  double ff_rotor = 0.02;     // [kg m^2]
  bool ff_model = true;
  double tol_deg = 1e3;       // arrival tolerance: wide, to see the error
  const char* label = "";
};

struct HomeResult {
  bool done = false;
  JointPd::TrackState state = JointPd::TrackState::kNone;
  double home_T = 0.0;
  double arrive_read_deg = 0.0, arrive_true_deg = 0.0;  // at the deciding
                                                        // update
  double home_err_max_deg = 0.0;   // true position against the reference
  double home_speed = 0.0;         // largest 50 ms mean during the home move
  double err_max_deg = 0.0, err_rms_deg = 0.0, residual_deg = 0.0;
  double run_speed = 0.0;          // largest 50 ms mean, whole run
  double peak_ff = 0.0, peak_pd = 0.0;
  std::uint64_t pd_clamped = 0, ff_clamped = 0;
};

constexpr double kHomePeak = 0.25;   // [rad/s]
constexpr double kHomeRestS = 1.0;   // [s]
constexpr double kFfLimitNm = 1.5;   // [Nm]

struct HomeProbe : CycleObserver {
  HomeProbe(SimArm& sim, JointPd& pd, const ElbowMotion& motion, double first,
            const HomeCase& c, HomeResult& r)
      : sim_(sim), pd_(pd), motion_(motion), first_(first), case_(c), r_(r) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    const int e = elbow::kJoint;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!track_asked_) {
      JointPd::TrackOptions o;
      o.home_peak_speed = kHomePeak;
      o.home_rest_s = kHomeRestS;
      o.arrival_tol = case_.tol_deg / kRadToDeg;
      // the home move starts once the gains have ramped in
      track_asked_ = pd_.startTrack(
          motion_, pd_.engageTime() + elbow::kRampS + 0.5, o);
      REQUIRE(track_asked_);
      r_.home_T = pd_.trackHomeDuration();
    }
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!wide_.armed()) {
      wide_.arm(t, measured);
    } else {
      (void)wide_.update(t, measured);
    }
    const JointPd::Telemetry& tel = pd_.telemetry(e);
    const JointPd::TrackState st = pd_.trackState();
    const double err = truth.q[e] - tel.q_ref;
    r_.peak_ff = std::max(r_.peak_ff, std::fabs(tel.tau_ff));
    r_.peak_pd = std::max(r_.peak_pd, std::fabs(tel.tau_pd));
    if (st == JointPd::TrackState::kHome ||
        st == JointPd::TrackState::kHomeRest) {
      r_.home_err_max_deg =
          std::max(r_.home_err_max_deg, kRadToDeg * std::fabs(err));
      r_.home_speed = wide_.maxSpeed(e);
    }
    if (!decided_ && (st == JointPd::TrackState::kTracking ||
                      st == JointPd::TrackState::kNotArrived)) {
      decided_ = true;
      r_.arrive_read_deg = kRadToDeg * (state.q[e] - first_);
      r_.arrive_true_deg = kRadToDeg * (truth.q[e] - first_);
      t_decided_ = t;
    }
    if (st == JointPd::TrackState::kTracking) {
      ++n_;
      r_.err_max_deg = std::max(r_.err_max_deg, kRadToDeg * std::fabs(err));
      sum_sq_ += err * err;
    }
    const bool over =
        (st == JointPd::TrackState::kDone && t >= t_done_ + kTailS) ||
        (st == JointPd::TrackState::kNotArrived && t >= t_decided_ + kTailS);
    if (st == JointPd::TrackState::kDone && t_done_ > 1e17) t_done_ = t;
    if (!over) return true;
    r_.state = st;
    r_.residual_deg = kRadToDeg * err;
    r_.err_rms_deg = kRadToDeg *
                     std::sqrt(sum_sq_ / static_cast<double>(
                                             std::max<std::uint64_t>(1, n_)));
    r_.run_speed = wide_.maxSpeed(e);
    r_.pd_clamped = pd_.clampedUpdates(e);
    r_.ff_clamped = pd_.ffClampedUpdates(e);
    r_.done = true;
    return false;
  }

  SimArm& sim_;
  JointPd& pd_;
  const ElbowMotion& motion_;
  const double first_;
  const HomeCase& case_;
  HomeResult& r_;
  MotionEnvelope wide_{unlimited()};
  bool engage_asked_ = false, track_asked_ = false, decided_ = false;
  double t_decided_ = 0.0, t_done_ = 1e18;
  double sum_sq_ = 0.0;
  std::uint64_t n_ = 0;
};

HomeResult runHome(const Reference& ref, const HomeCase& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    opt.initial_q8[static_cast<std::size_t>(i)] =
        ref.first[static_cast<std::size_t>(i)];
  }
  opt.initial_q8[elbow::kJoint] += c.release_deg / kRadToDeg;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[elbow::kJoint] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[elbow::kJoint] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[elbow::kJoint] = c.fs;
  opt.kinetic_friction8[elbow::kJoint] = c.ratio * c.fs;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(elbow::kJoint, elbow::kCandidateA.kp, elbow::kCandidateA.kd,
              elbow::kCandidateATorqueCapNm);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  JointPd::TrackFeedforward ff;
  ff.rotor = c.ff_rotor;
  ff.friction = c.ff_friction;
  ff.limit = kFfLimitNm;
  pd.setTrackFeedforward(elbow::kJoint, ff);
  pd.setTrackModelFeedforward(c.ff_model);
  ElbowMotion motion{ref, c.speed};

  HomeResult r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  HomeProbe probe{sim, pd, motion, ref.q.front(), c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, motion.duration() + 60.0, &probe, &report,
                         rtctrl::arm::replyPaced1kHzPolicy());
  return r;
}

const char* trackStateName(JointPd::TrackState s) {
  switch (s) {
    case JointPd::TrackState::kDone: return "done";
    case JointPd::TrackState::kNotArrived: return "NOT ARRIVED";
    case JointPd::TrackState::kTracking: return "tracking";
    default: return "?";
  }
}

void printHome(const HomeCase& c, const HomeResult& r) {
  std::printf(
      "  %-10s release %+5.0f deg Fs %.2f ratio %.2f rotor %.3f x%.0f ff "
      "%.2f Nm | home %.1f s: err max %5.2f, arrives %+5.2f deg (read "
      "%+5.2f), mean speed %.2f | %s: err max %5.2f rms %5.2f resid %+5.2f "
      "deg, mean speed %.2f | pd %.2f ff %.2f Nm, capped %llu / %llu%s\n",
      c.label, c.release_deg, c.fs, c.ratio, c.rotor, c.speed, c.ff_friction,
      r.home_T, r.home_err_max_deg, r.arrive_true_deg, r.arrive_read_deg,
      r.home_speed, trackStateName(r.state), r.err_max_deg, r.err_rms_deg,
      r.residual_deg, r.run_speed, r.peak_pd, r.peak_ff,
      static_cast<unsigned long long>(r.pd_clamped),
      static_cast<unsigned long long>(r.ff_clamped),
      r.done ? "" : "  NOT DONE");
}

}  // namespace

TEST_CASE("elbow track explore: the home move and the arrival on JointPd",
          "[.][elbow_track_explore]") {
  Reference ref;
  if (!reference(&ref)) return;
  std::printf("home move at %.2f rad/s peak, %.1f s of rest; the elbow's "
              "first frame %.1f deg\n",
              kHomePeak, kHomeRestS, kRadToDeg * ref.q.front());
  const double releases[] = {0.0, 5.0, -5.0, 20.0, -20.0, 45.0, -45.0, 60.0};
  std::printf("the feedforward's friction level exact, sliding as breakaway\n");
  for (double fs : {0.4, 0.65, 0.9}) {
    for (double rel : releases) {
      HomeCase c;
      c.release_deg = rel;
      c.fs = fs;
      c.ff_friction = fs;
      c.label = "exact";
      const HomeResult r = runHome(ref, c);
      printHome(c, r);
      CHECK(r.done);
    }
  }
  std::printf("the feedforward's level fixed at 0.5 Nm against the friction "
              "that is there\n");
  for (double fs : {0.4, 0.65, 0.9}) {
    for (double ratio : {1.0, 0.5}) {
      for (double rotor : {0.005, 0.05}) {
        for (double rel : {5.0, -45.0, 60.0}) {
          HomeCase c;
          c.release_deg = rel;
          c.fs = fs;
          c.ratio = ratio;
          c.rotor = rotor;
          c.ff_friction = 0.5;
          c.label = "ff 0.5";
          const HomeResult r = runHome(ref, c);
          printHome(c, r);
          CHECK(r.done);
        }
      }
    }
  }
  std::printf("no friction term at all\n");
  for (double fs : {0.4, 0.65, 0.9}) {
    for (double rel : {5.0, -45.0, 60.0}) {
      HomeCase c;
      c.release_deg = rel;
      c.fs = fs;
      c.ff_friction = 0.0;
      c.label = "no ff";
      const HomeResult r = runHome(ref, c);
      printHome(c, r);
      CHECK(r.done);
    }
  }
}
