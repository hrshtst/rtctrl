#pragma once

#include <cmath>

#include "rtctrl/model/joint_map.hpp"

// The CRANE-X7's shipped computed-torque tuning — ONE source of truth
// consumed by the hardware app, the sim twin, and the tests (tests link
// only the library; a copy in apps/ is how the shipped configuration
// once went untested). Every value was set by a logged hardware
// finding; see docs/theory/computed-torque.md ("what the hardware
// taught us") before changing any of them.
namespace rtctrl::arm::tuning {

// PD stiffness/damping [Nm/rad, Nms/rad]. Bounded above by the 50 ms
// PD low-pass: the loop crossover sqrt(Kp/J) must stay below the
// filter pole (Kp ~ 6 at the shoulder's J ~ 0.1 kg m^2 — NOT the 20 an
// ideal rigid sim tolerates).
inline constexpr double kKp = 6.0;
inline constexpr double kKd = 1.0;

// Slow integrator absorbing the ~1 Nm unmodeled friction the modest Kp
// cannot hide; the clamp bounds windup against the torque limits.
inline constexpr double kKi = 6.0;              // [Nm/(rad s)]
inline constexpr double kIntegralClampNm = 1.5;  // [Nm]

// PD-correction low-pass (removes loop gain at the ~13 Hz gear-train
// resonance; the smooth feedforward passes unfiltered).
inline constexpr double kPdFilterTau = 0.05;  // [s]

// Nominal control period — PracticalComputedTorque::setNominalDt (bounds the
// filter/integrator dt at 3x nominal). Matches
// hw::CraneX7::Options::control_cycle_s.
inline constexpr double kNominalDt = 0.01;  // [s]

// Damping gain of the pre-tracking settle phase (gravity comp + light
// filtered damping until quiescence).
inline constexpr double kSettleKd = 0.8;  // [Nms/rad]

// Per-joint PD scale: proximal joints take the full gains; distal
// joints, whose link-side inertia is a small fraction of the
// shoulder's, take a fraction to stay clear of backlash limit cycles.
// The forearm TWIST gets the smallest scale of all: the hand's mass
// sits nearly on its axis (J ~ 1e-3 kg m^2), and at 0.35 it rang at
// ~5 Hz (track5.csv log).
inline constexpr double kGainScale[model::kCanonicalDof] = {
    1.0, 1.0, 0.7, 0.7, 0.1, 0.3, 0.2, 0.2};


// The wrist PD of the reply-paced 1 kHz loop (arm::JointPd on the wrist
// rotation joint; docs/hardware/near-1khz.md). One source for the app, the
// sim acceptance and the tests. The three levels ran on the arm on
// 2026-11-30; the velocity hysteresis was added after that sitting and ran
// on the wrist at all three levels the same day.
namespace wrist_pd {
// Canonical joint 6 (wrist rotation, DXL id 8): the bring-up rule's first
// motion.
inline constexpr int kJoint = 6;
// The gain ladder, softest first: stiffness [Nm/rad] and damping
// [Nm s/rad]. Level 1 is the stiffness the 100 Hz loop used on this joint
// (kKp * kGainScale[6]); level 3 is what K_P = 1000 s^-2, K_V = 50 s^-1
// (Oaki et al. 2026, the same servos at 1 kHz) give on a 5e-3 kg m^2 axis.
struct Level {
  double kp;
  double kd;
};
inline constexpr Level kLevels[] = {{1.2, 0.10}, {2.5, 0.15}, {5.0, 0.25}};
inline constexpr int kLevelCount = 3;
// Bound on the feedback torque [Nm] (the gravity term is not capped).
inline constexpr double kTorqueCapNm = 0.5;
// Low-pass on the host velocity estimate [s].
inline constexpr double kVelocityFilterTau = 0.003;
// The optional velocity estimate (x7_pd --velocity-hysteresis; not the
// default, see below). A hysteresis in front of the velocity difference
// [rad], just over one encoder count (2 pi / 4096): the wrist encoder
// flickers by one count at
// rest, and at 1 kHz the damping term turned that into torque ripple of up
// to 0.19 Nm peak to peak at level 3 (wrist sitting of 2026-11-30). The
// main path of the estimate (3 ms) is blind inside that band, so the part
// the hysteresis holds back is differentiated behind its own, longer
// low-pass [s] and added: motion inside the band stays damped, and a
// flicker is smoothed about eight times more than by the main filter.
// Without that second path the simulated wrist settles its last count
// late or, with the heavy inertia and no friction, never. With it the
// ripple drops to about a fifth, but the simulated margin corner (twice
// the top gain with 5 ms of extra dead time, light inertia) no longer
// settles, which is why the default estimate stays as it ran on the arm
// (joint_pd_1khz_sim_test, docs/hardware/near-1khz.md).
inline constexpr double kVelocityHysteresis = 1.01 * 2.0 * M_PI / 4096.0;
inline constexpr double kVelocityResidualTau = 0.030;
// Gain ramp after the first sample [s].
inline constexpr double kRampS = 0.5;
// The reference motion: out and back [rad], peak reference speed [rad/s]
// (docs/hardware/bringup.md, first motion: about 0.3 rad at <= 0.5 rad/s).
inline constexpr double kMoveAmplitude = 0.3;
inline constexpr double kMovePeakSpeed = 0.5;
}  // namespace wrist_pd

}  // namespace rtctrl::arm::tuning
