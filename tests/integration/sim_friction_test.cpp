// SimArm's dry joint friction (Options::static_friction8 and
// kinetic_friction8): a joint at rest is held by a constraint torque in
// the coupled dynamics while that torque is within its static limit, slips
// beyond it against a constant kinetic torque, and sticks again when its
// velocity returns to zero inside the limit.
//
// Most cases use one posture: the elbow (canonical 3) bent 1.5 rad, the
// forearm near horizontal (1.32 Nm of gravity on the elbow, 1.28 Nm on the
// shoulder tilt), every arm joint with friction (5 Nm static on all but the
// elbow, which gets 0.4 static and 0.3 kinetic), current mode at 1 kHz,
// the command = the model's gravity torque plus a residual on the elbow.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/link_force.hpp"
#include "rtctrl/model/zvector.hpp"

using rtctrl::arm::ControlMode;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointState;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::ForceDirection;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using rtctrl::model::kModelDof;
using rtctrl::model::LinkForceSpec;
using rtctrl::model::ZVector;

namespace {

constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kShoulder = 1;  // shoulder tilt
constexpr int kElbow = 3;
constexpr int kArmJoints = kCanonicalDof - 1;  // canonical 7 is the gripper
constexpr double kControlDt = 0.001;
const std::vector<double> kPosture = {0.0, 0.0, 0.0, -1.5, 0.0, 0.0, 0.0, 0.0};
constexpr double kElbowStatic = 0.4;   // [Nm]
constexpr double kElbowKinetic = 0.3;  // [Nm]
constexpr double kOtherStatic = 5.0;   // [Nm]
constexpr double kOtherKinetic = 4.0;  // [Nm]
constexpr double kReflected = 0.05;    // SimArm's default [kg m^2]

using Torques = std::array<double, kCanonicalDof>;

bool sameBits(double a, double b) {
  std::uint64_t x = 0, y = 0;
  std::memcpy(&x, &a, sizeof x);
  std::memcpy(&y, &b, sizeof y);
  return x == y;
}

SimArm::Options frictionOptions() {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = kPosture;
  opt.control_dt = kControlDt;
  opt.static_friction8.assign(kCanonicalDof, kOtherStatic);
  opt.kinetic_friction8.assign(kCanonicalDof, kOtherKinetic);
  opt.static_friction8[kElbow] = kElbowStatic;
  opt.kinetic_friction8[kElbow] = kElbowKinetic;
  opt.static_friction8[kCanonicalDof - 1] = 0.0;
  opt.kinetic_friction8[kCanonicalDof - 1] = 0.0;
  return opt;
}

// The model's gravity torque at a canonical posture.
class Gravity {
 public:
  Gravity() : model_{kModelPath}, map_{model_} {}
  Torques at(const double* q) {
    for (int i = 0; i < kCanonicalDof; ++i) q8_[i] = q[i];
    model_.gravityTorque(map_, q8_.get(), g8_.get());
    Torques g{};
    for (int i = 0; i < kCanonicalDof; ++i) g[i] = g8_[i];
    return g;
  }
  Torques at(const JointState& s) {
    double q[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) q[i] = s.q[i];
    return at(q);
  }

 private:
  ChainModel model_;
  JointMap map_;
  ZVector q8_{kCanonicalDof};
  ZVector g8_{kCanonicalDof};
};

// Entry (a, b) of the model's link-side mass matrix at a posture (without
// the reflected rotor inertia).
double massMatrix(int a, int b, const std::vector<double>& posture) {
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q8(kCanonicalDof), q9(kModelDof), v9(kModelDof), bias(kModelDof);
  for (int i = 0; i < kCanonicalDof; ++i) q8[i] = posture[i];
  map.expand(q8, q9);
  rkChain* chain = model.chain();
  rkChainSetJointDisAll(chain, q9.get());
  rkChainUpdateFK(chain);
  rkChainSetJointVelAll(chain, v9.get());
  zMat m = zMatAllocSqr(kModelDof);
  REQUIRE(m != nullptr);
  rkChainInertiaMatBiasVecG(chain, m, bias.get(), RK_GRAVITY6D);
  const double value = zMatElemNC(m, map.rokiOffset(a), map.rokiOffset(b));
  zMatFree(m);
  return value;
}

// A current-mode SimArm driven one control step at a time.
struct Plant {
  explicit Plant(const SimArm::Options& opt) : sim{opt} {
    REQUIRE(sim.setMode(ControlMode::Current));
    REQUIRE(sim.activate());
    REQUIRE(sim.readState(state));
    cmd.mode = ControlMode::Current;
  }
  // false if the arm refused the command, the step, or the read
  bool step(const Torques& tau) {
    for (int i = 0; i < kCanonicalDof; ++i) cmd.tau[i] = tau[i];
    return sim.writeCommand(cmd) && sim.step() && sim.readState(state);
  }
  SimArm sim;
  JointCommand cmd;
  JointState state;
};

Torques withElbow(Torques tau, double residual) {
  tau[kElbow] += residual;
  return tau;
}

LinkForceSpec holdingForce() {
  LinkForceSpec s;
  s.link = "crane_x7_tcp_link";
  s.direction = ForceDirection::World;
  s.direction_world = {0.3, 1.0, -0.2};
  s.magnitude_n = 2.0;
  s.profile.onset_s = 0.0;
  s.profile.rise_s = 0.05;
  s.profile.hold_s = 1000.0;
  s.profile.fall_s = 0.05;
  return s;
}

}  // namespace

TEST_CASE("SimArm friction: empty or all-zero friction is the original "
          "arithmetic",
          "[sim_friction]") {
  SimArm::Options base;
  base.model_path = kModelPath;
  base.initial_q8 = kPosture;
  base.control_dt = kControlDt;
  SimArm::Options empty = base;
  empty.static_friction8 = {};
  empty.kinetic_friction8 = {};
  SimArm::Options zeros = base;
  zeros.static_friction8.assign(kCanonicalDof, 0.0);
  zeros.kinetic_friction8.assign(kCanonicalDof, 0.0);
  Plant a{base}, b{empty}, c{zeros};
  bool same = true;
  bool none_stuck = true;
  for (int k = 0; k < 2000; ++k) {
    Torques tau{};
    for (int i = 0; i < kCanonicalDof; ++i) {
      tau[i] = 0.8 * std::sin(0.003 * k * (i + 1)) + (i == kShoulder ? 1.0 : 0.0);
    }
    REQUIRE(a.step(tau));
    REQUIRE(b.step(tau));
    REQUIRE(c.step(tau));
    for (int i = 0; i < kCanonicalDof; ++i) {
      for (const Plant* p : {&b, &c}) {
        same = same && sameBits(a.state.q[i], p->state.q[i]) &&
               sameBits(a.state.dq[i], p->state.dq[i]) &&
               sameBits(a.state.tau[i], p->state.tau[i]);
      }
      none_stuck = none_stuck && !b.sim.stuck(i) && !c.sim.stuck(i);
    }
  }
  CHECK(same);
  CHECK(none_stuck);
  CHECK(sameBits(a.sim.fingerBDis(), c.sim.fingerBDis()));
}

TEST_CASE("SimArm friction: every invalid friction option is refused",
          "[sim_friction]") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CHECK_NOTHROW(SimArm{frictionOptions()});
  auto refused = [](const char* what, auto&& change) {
    SimArm::Options opt = frictionOptions();
    change(opt);
    INFO(what);
    CHECK_THROWS_AS(SimArm{opt}, std::invalid_argument);
  };
  refused("static only", [](SimArm::Options& o) { o.kinetic_friction8 = {}; });
  refused("kinetic only", [](SimArm::Options& o) { o.static_friction8 = {}; });
  refused("7 static entries",
          [](SimArm::Options& o) { o.static_friction8.pop_back(); });
  refused("9 kinetic entries",
          [](SimArm::Options& o) { o.kinetic_friction8.push_back(0.0); });
  refused("NaN static", [&](SimArm::Options& o) { o.static_friction8[2] = nan; });
  refused("NaN kinetic",
          [&](SimArm::Options& o) { o.kinetic_friction8[2] = nan; });
  refused("infinite static",
          [&](SimArm::Options& o) { o.static_friction8[0] = inf; });
  refused("infinite kinetic", [&](SimArm::Options& o) {
    o.static_friction8[0] = inf;
    o.kinetic_friction8[0] = inf;
  });
  refused("negative static", [](SimArm::Options& o) {
    o.static_friction8[4] = -0.1;
    o.kinetic_friction8[4] = 0.0;
  });
  refused("negative kinetic",
          [](SimArm::Options& o) { o.kinetic_friction8[4] = -0.1; });
  refused("kinetic above static",
          [](SimArm::Options& o) { o.kinetic_friction8[kElbow] = 0.41; });
  refused("gripper static",
          [](SimArm::Options& o) { o.static_friction8[7] = 0.1; });
  refused("gripper static and kinetic", [](SimArm::Options& o) {
    o.static_friction8[7] = 0.1;
    o.kinetic_friction8[7] = 0.1;
  });
  // kinetic == static and a joint without friction are valid
  SimArm::Options edge = frictionOptions();
  edge.kinetic_friction8[kElbow] = kElbowStatic;
  edge.static_friction8[6] = 0.0;
  edge.kinetic_friction8[6] = 0.0;
  SimArm arm{edge};
  CHECK(arm.stuck(kElbow));    // starts at rest
  CHECK_FALSE(arm.stuck(6));   // no friction on it
  CHECK_FALSE(arm.stuck(7));   // the gripper never has friction
  CHECK_FALSE(arm.stuck(-1));
  CHECK_FALSE(arm.stuck(kCanonicalDof));
}

TEST_CASE("SimArm friction: inside the static limit every arm joint stays "
          "exactly at rest",
          "[sim_friction]") {
  Gravity gravity;
  const Torques g0 = gravity.at(kPosture.data());
  for (double r : {0.0, 0.1, -0.1, 0.39, -0.39}) {
    Plant p{frictionOptions()};
    const JointState start = p.state;
    bool ran = true;
    bool exact = true;
    for (int k = 0; k < 2000 && ran; ++k) {  // 2 s
      ran = p.step(withElbow(g0, r));
      for (int i = 0; i < kArmJoints; ++i) {
        exact = exact && sameBits(p.state.q[i], start.q[i]) &&
                sameBits(p.state.dq[i], 0.0) && p.sim.stuck(i);
      }
    }
    INFO("elbow residual " << r << " Nm");
    REQUIRE(ran);
    CHECK(p.sim.time() > 2.0 - 1e-9);
    CHECK(exact);
    CHECK(p.sim.stuck(kElbow));
  }
}

TEST_CASE("SimArm friction: beyond the static limit the elbow slips in the "
          "residual's direction while the other joints stay held",
          "[sim_friction]") {
  Gravity gravity;
  const Torques g0 = gravity.at(kPosture.data());
  for (double r : {0.41, -0.41}) {
    Plant p{frictionOptions()};
    const JointState start = p.state;
    bool ran = true;
    bool others_held = true;
    bool elbow_sliding = true;
    for (int k = 0; k < 500 && ran; ++k) {  // 0.5 s
      ran = p.step(withElbow(g0, r));
      for (int i = 0; i < kArmJoints; ++i) {
        if (i == kElbow) continue;
        others_held = others_held && sameBits(p.state.q[i], start.q[i]) &&
                      sameBits(p.state.dq[i], 0.0) && p.sim.stuck(i);
      }
      elbow_sliding = elbow_sliding && !p.sim.stuck(kElbow) &&
                      p.state.dq[kElbow] * r > 0.0;
    }
    const double moved = p.state.q[kElbow] - start.q[kElbow];
    std::printf("sim friction slip: residual %+.2f Nm, elbow moved %+.4f rad "
                "in 0.5 s\n",
                r, moved);
    INFO("elbow residual " << r << " Nm, moved " << moved << " rad");
    REQUIRE(ran);
    CHECK(others_held);
    CHECK(elbow_sliding);
    // 0.11 Nm net past the kinetic level on the elbow (0.081 kg m^2 with
    // the rotor) against SimArm's viscous term (about 1 Nm s/rad at the
    // default ratio): about 0.04 rad in 0.5 s. Without any viscous term it
    // would be 0.5 * 0.11 / 0.081 * 0.25 = 0.17 rad, an upper bound.
    CHECK(moved * r > 0.0);
    CHECK(std::fabs(moved) > 0.01);
    CHECK(std::fabs(moved) < 0.18);
  }
}

TEST_CASE("SimArm friction: a sliding elbow moves as under the residual "
          "minus the kinetic torque",
          "[sim_friction]") {
  // The reference has no friction; its other arm joints are held instead
  // by a reflected inertia of 1e6 kg m^2, and its elbow is commanded the
  // residual minus the kinetic torque. The elbow's own inertia, damping and
  // command path are the same, so the two elbows differ only by what the
  // finite 1e6 lets the reference's other joints move: their reaction
  // torque (about M13 * qdd3 = 0.034 kg m^2 * 3.7 rad/s^2 = 0.13 Nm) over
  // 1e6 kg m^2 moves the shoulder by about 1e-10 rad in 50 ms, which feeds
  // back into the elbow at the relative size M13^2 / (1e6 J3), about 1e-8.
  // On a 4e-3 rad displacement that is about 1e-10 rad; the tolerance
  // 1e-9 rad keeps a factor ten. (Measured when written: 4.4e-11 rad,
  // falling as 1/R down to 4.4e-14 rad at 1e9 kg m^2, so it is the finite
  // holding inertia and not rounding.)
  constexpr double kResidual = 0.6;
  Gravity gravity;
  const Torques g0 = gravity.at(kPosture.data());
  Plant fric{frictionOptions()};
  SimArm::Options ref_opt;
  ref_opt.model_path = kModelPath;
  ref_opt.initial_q8 = kPosture;
  ref_opt.control_dt = kControlDt;
  ref_opt.reflected_inertia8.assign(kCanonicalDof, 1e6);
  ref_opt.reflected_inertia8[kElbow] = kReflected;
  ref_opt.reflected_inertia8[kCanonicalDof - 1] = kReflected;
  Plant ref{ref_opt};
  const double q_start = fric.state.q[kElbow];
  double max_dq_diff = 0.0;
  double max_q_diff = 0.0;
  bool ran = true;
  bool sliding = true;
  for (int k = 0; k < 50 && ran; ++k) {  // 50 ms
    ran = fric.step(withElbow(g0, kResidual)) &&
          ref.step(withElbow(g0, kResidual - kElbowKinetic));
    max_q_diff = std::max(
        max_q_diff, std::fabs(fric.state.q[kElbow] - ref.state.q[kElbow]));
    max_dq_diff = std::max(
        max_dq_diff, std::fabs(fric.state.dq[kElbow] - ref.state.dq[kElbow]));
    sliding = sliding && !fric.sim.stuck(kElbow);
  }
  const double moved = fric.state.q[kElbow] - q_start;
  std::printf("sim friction sliding: elbow moved %.6f rad in 50 ms; vs the "
              "frictionless reference |dq| %.3e rad, |dv| %.3e rad/s\n",
              moved, max_q_diff, max_dq_diff);
  REQUIRE(ran);
  CHECK(sliding);
  // 0.3 Nm net on 0.081 kg m^2, less the viscous term: about 4e-3 rad
  CHECK(moved > 3e-3);
  CHECK(max_q_diff < 1e-9);
  CHECK(max_dq_diff < 1e-7);  // the same bound over 50 ms, per second
}

TEST_CASE("SimArm friction: the elbow sticks again once it stops inside the "
          "static limit",
          "[sim_friction]") {
  // 0.6 Nm for 0.2 s, then 0.1 Nm. Gravity is compensated at the measured
  // posture so the net torque is the residual, the friction and the
  // viscous term alone. The sliding phase gives the elbow at most the
  // impulse (0.6 - 0.3) * 0.2 = 0.06 Nm s; after the switch at least
  // 0.3 - 0.1 = 0.2 Nm removes it, so it stops within 0.3 s of the switch
  // whatever the inertia and damping.
  constexpr int kSwitch = 200;
  Gravity gravity;
  Plant p{frictionOptions()};
  bool ran = true;
  int stop = -1;
  double q_stop = 0.0;
  bool held_after = true;
  bool moved_before = true;
  int k = 0;
  for (; k < 2000 && ran; ++k) {
    const double r = k < kSwitch ? 0.6 : 0.1;
    ran = p.step(withElbow(gravity.at(p.state), r));
    if (stop < 0) {
      if (k >= kSwitch && sameBits(p.state.dq[kElbow], 0.0)) {
        stop = k;
        q_stop = p.state.q[kElbow];
      } else {
        moved_before = moved_before && p.state.dq[kElbow] > 0.0 &&
                       !p.sim.stuck(kElbow);
      }
    } else if (k <= stop + 1000) {
      held_after = held_after && sameBits(p.state.q[kElbow], q_stop) &&
                   sameBits(p.state.dq[kElbow], 0.0) && p.sim.stuck(kElbow);
    }
  }
  const double stop_after = (stop - kSwitch + 1) * kControlDt;
  std::printf("sim friction re-stick: the elbow stopped %.3f s after the "
              "switch at %.4f rad\n",
              stop_after, q_stop);
  REQUIRE(ran);
  REQUIRE(stop >= 0);
  CHECK(moved_before);
  CHECK(stop_after > 0.0);
  CHECK(stop_after <= 0.3 + kControlDt);
  CHECK(stop + 1000 < k);
  CHECK(held_after);
  CHECK(q_stop - kPosture[kElbow] > 0.01);
}

TEST_CASE("SimArm friction: a soft spring pulling the elbow gives stick-slip",
          "[sim_friction]") {
  // The elbow (static 0.4, kinetic 0.1, no viscous term) is pulled by
  // Kp (q_ref - q) with q_ref ramping at 0.06 rad/s, gravity compensated
  // at the measured posture. The undamped Coulomb oscillator: a slip starts
  // at the spring torque Ts = 0.4 Nm and ends when the velocity returns to
  // zero, with the spring then at 2 Tk - Ts = -0.2 Nm (inside the static
  // limit, so it sticks); the ramp needs 2 (Ts - Tk) / (Kp rate) = 1.0 s to
  // load it to Ts again, and each slip moves the elbow by
  // 2 (Ts - Tk) / Kp = 0.06 rad plus the ramp's advance during the slip.
  // The slip lasts (pi + 2 asin(rate / (A w))) / w, A = (Ts - Tk) / Kp,
  // w = sqrt(Kp / J), J = M33 + the rotor's 0.05 kg m^2.
  // Deviations: the 1 kHz zero-order hold of the spring (a half-step delay,
  // about +1% of the 0.03 rad half-amplitude per slip, 3e-4 rad) and the
  // control-step resolution of the slip onset (6e-5 rad of ramp) and of the
  // event boundaries (1 ms of ramp, 6e-5 rad). Tolerances: 1e-3 rad on the
  // slip, 20 ms on the stick (3e-4 rad of spring error is 5 ms of ramp),
  // 3 ms on the slip's duration (a slip ends inside its last counted step,
  // plus the half-step delay).
  constexpr double kKp = 10.0;     // [Nm/rad]
  constexpr double kRate = 0.06;   // [rad/s]
  constexpr double kTs = 0.4;
  constexpr double kTk = 0.1;
  SimArm::Options opt = frictionOptions();
  opt.static_friction8[kElbow] = kTs;
  opt.kinetic_friction8[kElbow] = kTk;
  opt.numeric_damping_ratio8.assign(kCanonicalDof, opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[kElbow] = 0.0;
  Gravity gravity;
  Plant p{opt};
  const double q0 = p.state.q[kElbow];
  struct Slip {
    int first = 0, last = 0;  // control steps that moved
    double from = 0.0, to = 0.0;
  };
  std::vector<Slip> slips;
  bool ran = true;
  bool at_rest_exact = true;  // every step that did not move
  bool others_held = true;
  const JointState start = p.state;
  for (int k = 0; k < 5000 && ran; ++k) {  // 5 s
    const double q_ref = q0 + kRate * k * kControlDt;
    const double before = p.state.q[kElbow];
    ran = p.step(withElbow(gravity.at(p.state),
                           kKp * (q_ref - p.state.q[kElbow])));
    const bool moved = !sameBits(p.state.q[kElbow], before);
    if (moved) {
      if (slips.empty() || slips.back().last != k - 1) {
        slips.push_back({k, k, before, before});
      }
      slips.back().last = k;
      slips.back().to = p.state.q[kElbow];
    } else {
      at_rest_exact = at_rest_exact && sameBits(p.state.dq[kElbow], 0.0) &&
                      p.sim.stuck(kElbow);
    }
    for (int i = 0; i < kArmJoints; ++i) {
      if (i == kElbow) continue;
      others_held = others_held && sameBits(p.state.q[i], start.q[i]);
    }
  }
  REQUIRE(ran);
  CHECK(at_rest_exact);
  CHECK(others_held);
  REQUIRE(slips.size() >= 3);
  // the first slip: the spring passes Ts at q_ref - q0 = Ts / Kp, 0.667 s
  CHECK(std::fabs(slips[0].first * kControlDt - kTs / (kKp * kRate)) <
        2.0 * kControlDt);
  const double slip_base = 2.0 * (kTs - kTk) / kKp;
  const double stick_expected = slip_base / kRate;
  const double w =
      std::sqrt(kKp / (massMatrix(kElbow, kElbow, kPosture) + kReflected));
  const double slip_time =
      (M_PI + 2.0 * std::asin(kRate / (0.5 * slip_base * w))) / w;
  for (std::size_t n = 0; n < slips.size(); ++n) {
    const Slip& s = slips[n];
    const double duration = (s.last - s.first + 1) * kControlDt;
    const double expected = slip_base + kRate * duration;
    std::printf("sim friction stick-slip: slip %zu at %.3f s for %.3f s "
                "(expected %.4f), moved %.5f rad (expected %.5f)",
                n, s.first * kControlDt, duration, slip_time, s.to - s.from,
                expected);
    INFO("slip " << n);
    CHECK(s.to - s.from > 0.0);
    if (n + 1 < slips.size()) {  // complete slips only
      CHECK(std::fabs(duration - slip_time) < 0.003);
      CHECK(std::fabs((s.to - s.from) - expected) < 1e-3);
      const double stick = (slips[n + 1].first - s.last - 1) * kControlDt;
      std::printf(", then stuck %.3f s (expected %.3f)", stick,
                  stick_expected);
      CHECK(std::fabs(stick - stick_expected) < 0.02);
    }
    std::printf("\n");
  }
}

TEST_CASE("SimArm friction: once a pulse ends the sliding elbow only slows "
          "down until it sticks",
          "[sim_friction]") {
  // 0.6 Nm for 0.1 s, then nothing past gravity (compensated at the
  // measured posture): the kinetic torque and the viscous term both oppose
  // the motion, so the speed must fall at every control step. By the
  // impulse argument of the re-stick case it stops within
  // (0.6 - 0.3) * 0.1 / 0.3 = 0.1 s.
  constexpr int kPulse = 100;
  Gravity gravity;
  Plant p{frictionOptions()};
  bool ran = true;
  bool slowing = true;
  bool held_after = true;
  int stop = -1;
  double q_stop = 0.0;
  double speed = 0.0;
  double peak = 0.0;
  for (int k = 0; k < kPulse + 1000 && ran; ++k) {
    const double r = k < kPulse ? 0.6 : 0.0;
    ran = p.step(withElbow(gravity.at(p.state), r));
    const double now = std::fabs(p.state.dq[kElbow]);
    if (k == kPulse - 1) peak = now;
    if (k >= kPulse && stop < 0) {
      slowing = slowing && now <= speed;
      if (p.sim.stuck(kElbow)) {
        stop = k;
        q_stop = p.state.q[kElbow];
      }
    } else if (stop >= 0) {
      held_after = held_after && sameBits(p.state.q[kElbow], q_stop) &&
                   sameBits(p.state.dq[kElbow], 0.0) && p.sim.stuck(kElbow);
    }
    speed = now;
  }
  const double stop_after = (stop - kPulse + 1) * kControlDt;
  std::printf("sim friction energy: %.3f rad/s at the pulse's end, stuck "
              "%.3f s later\n",
              peak, stop_after);
  REQUIRE(ran);
  CHECK(peak > 0.1);
  CHECK(slowing);
  REQUIRE(stop >= 0);
  CHECK(stop_after <= 0.1 + kControlDt);
  CHECK(held_after);
}

TEST_CASE("SimArm friction: the sliding elbow's reaction is held by the "
          "shoulder's static limit and slips a weakly held shoulder",
          "[sim_friction]") {
  // With the elbow accelerating at about 0.3 / 0.081 = 3.7 rad/s^2, holding
  // the shoulder tilt takes about M13 * 3.7 = 0.12 Nm (M13 = 0.034 kg m^2
  // here, the axes parallel): inside 5 Nm, beyond 0.05 Nm. A slipping
  // shoulder moves against the elbow (M13 > 0). Gravity is compensated at
  // the measured posture, so a moving shoulder gets no gravity residual.
  const double m13 = massMatrix(kShoulder, kElbow, kPosture);
  REQUIRE(m13 > 0.02);
  Gravity gravity;
  auto run = [&](double shoulder_static, bool& others_held,
                 bool& shoulder_held, double& shoulder_moved,
                 double& elbow_moved) {
    SimArm::Options opt = frictionOptions();
    if (shoulder_static > 0.0) {
      opt.static_friction8[kShoulder] = shoulder_static;
      opt.kinetic_friction8[kShoulder] = 0.8 * shoulder_static;
    }
    Plant p{opt};
    const JointState start = p.state;
    bool ran = true;
    others_held = true;
    shoulder_held = true;
    for (int k = 0; k < 300 && ran; ++k) {  // 0.3 s
      ran = p.step(withElbow(gravity.at(p.state), 0.6));
      for (int i = 0; i < kArmJoints; ++i) {
        if (i == kElbow || i == kShoulder) continue;
        others_held = others_held && sameBits(p.state.q[i], start.q[i]) &&
                      p.sim.stuck(i);
      }
      shoulder_held = shoulder_held &&
                      sameBits(p.state.q[kShoulder], start.q[kShoulder]) &&
                      sameBits(p.state.dq[kShoulder], 0.0) &&
                      p.sim.stuck(kShoulder);
    }
    shoulder_moved = p.state.q[kShoulder] - start.q[kShoulder];
    elbow_moved = p.state.q[kElbow] - start.q[kElbow];
    return ran;
  };
  bool others = false, shoulder = false;
  double shoulder_moved = 0.0, elbow_moved = 0.0;
  REQUIRE(run(0.0, others, shoulder, shoulder_moved, elbow_moved));
  std::printf("sim friction coupling: shoulder static 5: elbow %+.4f rad, "
              "shoulder %+.3e rad\n",
              elbow_moved, shoulder_moved);
  CHECK(elbow_moved > 0.01);
  CHECK(shoulder);
  CHECK(others);
  REQUIRE(run(0.05, others, shoulder, shoulder_moved, elbow_moved));
  std::printf("sim friction coupling: shoulder static 0.05: elbow %+.4f rad, "
              "shoulder %+.3e rad\n",
              elbow_moved, shoulder_moved);
  CHECK(elbow_moved > 0.01);
  CHECK_FALSE(shoulder);
  CHECK(shoulder_moved < -1e-4);
  CHECK(others);
}

TEST_CASE("SimArm friction: identical runs are bit-identical",
          "[sim_friction]") {
  // breakaway of two coupled joints, sliding, and re-sticking
  auto run = [](std::vector<double>& trace) {
    SimArm::Options opt = frictionOptions();
    opt.static_friction8[kShoulder] = 0.05;
    opt.kinetic_friction8[kShoulder] = 0.04;
    Gravity gravity;
    Plant p{opt};
    for (int k = 0; k < 1000; ++k) {
      const double r = k < 200 ? 0.6 : 0.1;
      if (!p.step(withElbow(gravity.at(p.state), r))) return false;
      for (int i = 0; i < kCanonicalDof; ++i) {
        trace.push_back(p.state.q[i]);
        trace.push_back(p.state.dq[i]);
        trace.push_back(p.sim.stuck(i) ? 1.0 : 0.0);
      }
    }
    return true;
  };
  std::vector<double> a, b;
  REQUIRE(run(a));
  REQUIRE(run(b));
  REQUIRE(a.size() == b.size());
  bool same = true;
  for (std::size_t i = 0; i < a.size(); ++i) same = same && sameBits(a[i], b[i]);
  CHECK(same);
}

TEST_CASE("SimArm friction: a link force is refused while friction is on",
          "[sim_friction]") {
  SimArm fric{frictionOptions()};
  CHECK_THROWS_AS(fric.setLinkForce(holdingForce()), std::invalid_argument);
  CHECK_THROWS_AS(fric.startLinkForce(0.0), std::logic_error);  // none set
  CHECK_FALSE(fric.linkForceFaulted());
  REQUIRE(fric.setMode(ControlMode::Current));
  REQUIRE(fric.activate());
  CHECK(fric.step());  // still the plain path
  // all-zero friction is no friction: the link force is accepted
  SimArm::Options zeros = frictionOptions();
  zeros.static_friction8.assign(kCanonicalDof, 0.0);
  zeros.kinetic_friction8.assign(kCanonicalDof, 0.0);
  SimArm plain{zeros};
  CHECK_NOTHROW(plain.setLinkForce(holdingForce()));
}
