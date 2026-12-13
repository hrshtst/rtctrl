#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rtctrl/arm/arm.hpp"
#include "rtctrl/arm/link_force_interval.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/link_force.hpp"
#include "rtctrl/model/zvector.hpp"
#include "rtctrl/model/zvs_writer.hpp"

namespace rtctrl::arm {

class LinkForceCsvLog;

// Simulated Arm: plain roki forward dynamics (rkChainFD) integrated
// with semi-implicit Euler, no contact machinery.
//
// Why not roki-fd: for this contact-free single chain its solver left
// the chain's per-joint dis/vel as intermediate-stage workspace and the
// cell state showed inconsistent velocities on the low-inertia finger
// joints; plain rkChainFD keeps the state committed by construction.
// roki-fd returns when contact-rich scenes (grasping, tables) do.
//
// Current mode feeds commanded torques straight to the joints;
// Position/Velocity modes emulate the servo's own loop with a PD/P law.
// All applied joint torques are clamped to the URDF effort bounds. The
// mimic finger_b is driven by the penalty coupling torque, equal and
// opposite on both fingers, plus half of the commanded gripper effort.
// Joint limits are enforced inelastically (position clamped, velocity
// zeroed at the stop).
//
// JointState::tau reports the servo-equivalent canonical torque BEFORE
// the model-coordinate effort clamp (and without the setDisturbance,
// numeric-damping and joint-friction terms), so under saturation, and
// whenever friction is configured, it can differ from the effort the
// forward dynamics used. Only the link-force telemetry below is exact
// about what was applied.
//
// Link-force disturbance (setLinkForce): a prescribed external force on
// one link, added to the forward dynamics as J^T f AFTER the actuator
// effort clamp. The controller never sees it except through motion. The
// force is constant over each substep at its value at the substep start,
// and a substep ends early at the profile's rise end, hold end, or release
// so that every phase is sampled. Once a spec is set, every substep is
// accounted strictly (see LinkForceStatus; finiteness is checked before
// the joint stops); the first rejected substep commits nothing and
// latches the arm: readState and writeCommand then fail, every later
// step() fails without advancing, deactivate() still succeeds, and only
// a fresh SimArm clears the latch. Without a spec the arithmetic path is
// unchanged.
class SimArm : public Arm {
 public:
  struct Options {
    std::string model_path = "models/crane_x7/crane_x7.ztk";
    double sim_dt = 1e-4;      // integrator step [s]
    double control_dt = 0.01;  // one step() advances this much [s]
    // Servo-loop gains. The explicit integrator bounds usable gains by
    // the smallest inertia I the joints present, never below
    // reflected_inertia (added to every joint below; the links only add
    // to it): for every joint, sqrt(kp/I)*sim_dt and (kd/I)*sim_dt well
    // under ~2 with I = reflected_inertia, and with friction also
    // (fc/friction_v0 + fv)/I*sim_dt (the smoothed Coulomb slope at
    // rest). The defaults give 0.014 and 0.01 at 1e-4 s; a bare wrist
    // link (~5e-4 kg·m², no reflected inertia) would give 0.14 and 1.0.
    double kp = 1000.0;  // position-mode servo stiffness [Nm/rad]
    double kd = 5.0;     // position-mode damping [Nms/rad]
    double kv = 5.0;     // velocity-mode gain [Nms/rad]
    // Optional per-joint servo gains in canonical order, replacing kp and
    // kd in the position and current-based position modes: exactly 8
    // entries when given, kp8 finite and > 0, kd8 finite and >= 0
    // (otherwise the constructor throws std::invalid_argument); empty =
    // the scalar for every joint. Entry 7 is the gripper servo, whose
    // torque is split over both fingers as with the scalars.
    std::vector<double> kp8;  // [Nm/rad]
    std::vector<double> kd8;  // [Nms/rad]
    // Optional joint friction, off by default (both vectors empty):
    // tau_f = -fc * tanh(v / friction_v0) - fv * v per canonical joint
    // (the gripper's on finger_a, its canonical joint), added to the
    // joint torque with the disturbance and numeric damping before the
    // effort clamp and never reported in JointState::tau. Each vector has
    // exactly 8 finite entries >= 0 when given (an empty one is zero);
    // friction_v0 is finite and > 0 always.
    std::vector<double> fc8;    // Coulomb level [Nm]
    std::vector<double> fv8;    // viscous coefficient [Nms/rad]
    double friction_v0 = 0.05;  // Coulomb smoothing speed [rad/s]
    // Finger coupling: overdamped — relative-velocity damping never
    // resists common-mode motion and is what pulls the pair together
    // through the effort clamp.
    double couple_k = 30.0;  // [Nm/rad]
    double couple_c = 0.2;   // [Nms/rad]
    // Reflected motor inertia added to each joint's mass-matrix
    // diagonal: gear^2 * J_rotor, the dominant inertia a geared servo
    // joint actually presents (~350^2 gearing on the XM series). The
    // value is an engineering estimate pending M7 identification; it is
    // what keeps low-inertia links (fingers: ~3e-5 kg·m² bare) from
    // clamp-driven chatter that no real Dynamixel joint exhibits.
    double reflected_inertia = 0.05;  // [kg·m²]
    // Per-joint override of the above, canonical order (the second finger
    // takes the gripper's value); empty = reflected_inertia on every
    // joint. For sensitivity tests that vary one axis alone.
    std::vector<double> reflected_inertia8;
    // Small inertia-scaled viscous term standing in for the real joints'
    // (unmodeled) friction; keeps a fully limp arm from whipping
    // through the joint limits.
    double numeric_damping_ratio = 0.05;
    // Per-joint override of the ratio, canonical order (the second finger
    // takes the gripper's value); empty = the ratio above on every joint.
    // The coefficient it gives is not small on every joint: at 0.05 the
    // elbow gets about 1 Nm s/rad, several times a PD's damping gain, so
    // an acceptance of a controller's damping must also run with its own
    // joint at 0.
    std::vector<double> numeric_damping_ratio8;
    std::vector<double> initial_q8;  // canonical start pose (default zeros)
    std::vector<double> effort_limit8 = {10.0, 10.0, 4.0, 4.0,
                                         4.0,  4.0,  4.0, 4.0};  // [Nm]
    // Dry joint friction with sticking, canonical order [Nm]. A joint at
    // rest is held by a constraint torque: it stays exactly at rest
    // (velocity 0.0, position unchanged) while the torque that holds it
    // in the coupled dynamics is within +-static. Beyond that it breaks
    // away and slides against a constant kinetic torque opposing its
    // velocity; a sliding joint whose velocity reaches or crosses zero in
    // a substep is caught at rest and tested for sticking again on the
    // next substep. The viscous numeric damping above still applies while
    // sliding. Both empty (or every static entry 0) = no friction and the
    // original arithmetic. Otherwise 8 finite entries each, 0 <= kinetic
    // <= static, and the gripper's (entry 7) 0. Not combinable with a
    // link force (setLinkForce refuses).
    std::vector<double> static_friction8;   // largest torque held at rest
    std::vector<double> kinetic_friction8;  // opposes motion while sliding
    // Friction that follows the load (optional, on top of the friction
    // above), canonical order. g_i is joint i's gravity holding torque at
    // the substep's posture (the torque that holds the chain still there:
    // the inverse dynamics at zero rate and acceleration, the sign of
    // JointPd's gravity term). A sliding joint lifts while it moves in the
    // direction of g_i (v_i g_i > 0) and lowers otherwise; a joint at rest
    // pushes up when its impending motion (the direction its holding
    // constraint torque f_i keeps it from, -sign(f_i)) is that of g_i, and
    // pushes down otherwise. Then
    //   sliding: kinetic_i + (lifting ? kinetic_load_lift_i
    //                                 : kinetic_load_lower_i) |g_i|,
    //   held while |f_i| <= static_i + (pushing up ? static_load_lift_i
    //                                              : static_load_lower_i) |g_i|,
    // with kinetic_i the kinetic_lower_friction8 entry while lowering when
    // that is given (kinetic_friction8's both ways otherwise). Each empty
    // = 0 on every joint; all five empty = the friction above, bit for
    // bit. Otherwise 8 finite entries >= 0 each, the gripper's 0, nonzero
    // only on a joint with static friction, and per direction the kinetic
    // figure not above the static one (kinetic_lower_friction8 not above
    // static_friction8, kinetic_load_lift8 not above static_load_lift8,
    // kinetic_load_lower8 not above static_load_lower8). Needs the
    // friction above (static_friction8 given).
    std::vector<double> kinetic_lower_friction8;  // [Nm] base while lowering
    std::vector<double> kinetic_load_lift8;       // [-] share while lifting
    std::vector<double> kinetic_load_lower8;      // [-] share while lowering
    std::vector<double> static_load_lift8;        // [-] share pushing up
    std::vector<double> static_load_lower8;       // [-] share pushing down
  };

  explicit SimArm(Options options);
  ~SimArm() override;

  SimArm(const SimArm&) = delete;
  SimArm& operator=(const SimArm&) = delete;

  int dof() const override { return model::kCanonicalDof; }
  double dt() const override { return options_.control_dt; }
  bool activate() override;
  bool deactivate() override;
  bool setMode(ControlMode mode) override;
  bool readState(JointState& state,
                 CommandSnapshot* cmds = nullptr) override;
  bool writeCommand(const JointCommand& cmd,
                    CommandReceipt* receipt = nullptr) override;
  bool step() override;

  // Test/diagnostic hooks.
  // Constant external torque on a model joint (by canonical index; -1 =
  // finger_b), e.g. to emulate contact on one finger.
  void setDisturbance(int canonical_or_finger_b, double torque);
  double time() const { return time_; }
  double fingerBDis() const;
  // Whether the joint (canonical) is held by static friction: at rest
  // after the last substep. False without friction and while sliding.
  bool stuck(int canonical) const;
  rkChain* chain() const { return model_.chain(); }
  void logTo(model::ZvsWriter* writer) { log_ = writer; }  // per control step

  // Link-force lifecycle. setLinkForce validates the spec and resolves
  // its link (std::invalid_argument otherwise) and enables strict
  // accounting; the force stays zero until startLinkForce starts the
  // profile clock at start_time (sim time; finite; std::logic_error
  // without a spec). Zero requested force (before onset, after release,
  // magnitude 0) skips the direction evaluation entirely, so a
  // degenerate anchor faults only while force is requested.
  // clearLinkForce removes the spec but never clears a fault latch.
  void setLinkForce(const model::LinkForceSpec& spec);
  void startLinkForce(double start_time);
  void clearLinkForce();
  const LinkForceInterval& lastLinkForceInterval() const {
    return lf_interval_;
  }
  bool linkForceFaulted() const { return lf_faulted_; }
  // Whether a completed substep applied nonzero force, and the first and
  // last such substep start times (NaN before any).
  bool linkForceApplied() const { return lf_applied_; }
  double firstLinkForceTime() const { return lf_first_applied_; }
  double lastLinkForceTime() const { return lf_last_applied_; }
  // Writes one LinkForceInterval row at the end of every step() attempt
  // (rejected and latched ones included). A row that cannot be written
  // does not undo or reject the physics: the interval stays as computed
  // and feedback stays valid, but linkForceLogFailed() latches true and
  // that step() and every later one return false.
  void linkForceLogTo(LinkForceCsvLog* log) { lf_log_ = log; }
  bool linkForceLogFailed() const { return lf_log_failed_; }

 private:
  void computeTorques();
  void substep(double dt);
  void integrateWithFriction(double dt);
  double shortenToProfileBreakpoint(double dt) const;
  LinkForceStatus substepWithLinkForce(double dt);
  bool stepPlain();
  bool stepWithLinkForce();

  Options options_;
  model::ChainModel model_;
  model::JointMap map_;
  bool active_ = false;
  ControlMode mode_ = ControlMode::Position;
  JointCommand cmd_;
  double time_ = 0.0;
  std::uint64_t seq_ = 0;  // control-step counter -> JointState::seq
  std::uint64_t target_seq_ = 0;         // bumps per accepted command
  AppliedTargetRecord applied_rec_;      // synchronous application
  WriteAttemptRecord attempt_rec_;

  model::ZVector q9_{model::kModelDof};    // committed joint positions
  model::ZVector v9_{model::kModelDof};    // committed joint velocities
  model::ZVector tau9_{model::kModelDof};  // torques applied this substep
  model::ZVector applied_tau8_{model::kCanonicalDof};
  model::ZVector acc9_{model::kModelDof};
  model::ZVector rhs9_{model::kModelDof};
  zMat mass_mat_ = nullptr;  // owned; freed in the destructor
  model::ZVector limit_lo_{model::kModelDof};
  model::ZVector limit_hi_{model::kModelDof};
  model::ZVector effort9_{model::kModelDof};
  model::ZVector damping9_{model::kModelDof};
  model::ZVector reflected9_{model::kModelDof};
  model::ZVector disturbance_{model::kCanonicalDof + 1};  // [8] = finger_b
  // Resolved per-joint servo gains (kp8/kd8, else the scalars) and the
  // smooth joint friction of fc8/fv8 (canonical order; smooth_friction_
  // false = the path without it). Not the dry friction below: the two
  // cannot be combined (the constructor refuses it).
  std::array<double, model::kCanonicalDof> kp8_{};
  std::array<double, model::kCanonicalDof> kd8_{};
  bool smooth_friction_ = false;
  std::array<double, model::kCanonicalDof> fc8_{};
  std::array<double, model::kCanonicalDof> fv8_{};
  model::ZvsWriter* log_ = nullptr;

  // Joint friction (see Options::static_friction8), model coordinates.
  // Only the seven arm joints can carry it.
  static constexpr int kMaxStuck = model::kCanonicalDof - 1;
  bool friction_ = false;
  std::array<double, model::kModelDof> static9_{};
  std::array<double, model::kModelDof> kinetic9_{};
  std::array<bool, model::kModelDof> stuck9_{};
  // The friction that follows the load (Options::kinetic_load_lift8 ...):
  // load_friction_ when any of the five is given; the lowering kinetic
  // base (kinetic9_ unless given) and the four shares, model coordinates;
  // grav9_ the gravity holding torques of the substep's posture.
  bool load_friction_ = false;
  std::array<double, model::kModelDof> kinetic_lower9_{};
  std::array<double, model::kModelDof> kinetic_lift_share9_{};
  std::array<double, model::kModelDof> kinetic_lower_share9_{};
  std::array<double, model::kModelDof> static_lift_share9_{};
  std::array<double, model::kModelDof> static_lower_share9_{};
  model::ZVector grav9_{model::kModelDof};
  model::ZVector zero9_{model::kModelDof};
  // Joint i's kinetic friction moving in direction dir (+-1) and its static
  // limit with impending motion in direction dir, at the substep's posture.
  double kineticFriction(int i, double dir) const;
  double staticFriction(int i, double dir) const;
  // M^-1 e_j for each joint held this substep (column per held joint)
  std::array<std::array<double, model::kModelDof>, kMaxStuck> held_cols_{};
  model::ZVector unit9_{model::kModelDof};
  model::ZVector col9_{model::kModelDof};

  // Link-force state (see setLinkForce).
  model::LinkForceSpec lf_spec_;
  int lf_link_ = -1;
  bool lf_prepared_ = false;
  bool lf_started_ = false;
  double lf_start_time_ = 0.0;
  bool lf_faulted_ = false;
  bool lf_applied_ = false;
  double lf_first_applied_ = LinkForceInterval::kNaN;
  double lf_last_applied_ = LinkForceInterval::kNaN;
  std::uint64_t lf_attempts_ = 0;
  LinkForceInterval lf_interval_;
  LinkForceCsvLog* lf_log_ = nullptr;
  bool lf_log_failed_ = false;
  model::ZVector ext9_{model::kModelDof};    // J^T f of the current substep
  model::ZVector ext8_{model::kCanonicalDof};
  model::ZVector q_next_{model::kModelDof};  // staged integration
  model::ZVector v_next_{model::kModelDof};
};

}  // namespace rtctrl::arm
