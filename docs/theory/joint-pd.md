# The joint PD with gravity and model feedforward

*Implemented in `arm::JointPd` (`include/rtctrl/arm/joint_pd.hpp`), with
its figures in `arm::tuning` (`include/rtctrl/arm/crane_x7_tuning.hpp`)
and its reference in `model::SplineTrajectory`
(`include/rtctrl/model/spline_trajectory.hpp`). It runs in `x7_pd` on the
[near-1 kHz loop](../hardware/near-1khz.md). Prerequisite reading:
[dynamics foundations](dynamics-foundations.md) and
[gravity compensation](gravity-compensation.md).*

## Control law

The arm is modelled as a chain of rigid links,

```math
M(q)\,\ddot q + C(q,\dot q)\,\dot q + g(q) = \tau .
```

The model has no rotor inertia of the geared motors and no joint
friction. Both are large in these servos, so the controller adds them as
separate terms.

For every arm joint $i$ and every feedback sample, the commanded torque
is

```math
\tau_i = g_i(q) + \operatorname{sat}_{E_i}\!\Big(
  \operatorname{sat}_{c_i}\!\big(\rho\,[K_{p,i}(q_{r,i}-q_i)
      + K_{d,i}(\dot q_{r,i}-\hat v_i)]\big)
  + \rho\,\operatorname{sat}_{L_i}\!\big(\tau^{\mathrm{model}}_i
      + J_{r,i}\,\ddot q_{r,i} + F_i\tanh(\dot q_{r,i}/\varepsilon)\big)
\Big)
```

```math
\tau^{\mathrm{model}} = M(q_r)\,\ddot q_r + C(q_r,\dot q_r)\,\dot q_r
 = \operatorname{ID}(q_r,\dot q_r,\ddot q_r) - g(q_r) .
```

Here $\operatorname{sat}_a(x)$ limits $x$ to $[-a, a]$.

| Symbol | Meaning | Where it comes from |
|---|---|---|
| $q$, $\hat v$ | measured joint angles; the velocity estimate | the feedback sample; [below](#velocity-estimate) |
| $q_r, \dot q_r, \ddot q_r$ | the reference and its derivatives | [below](#reference) |
| $g(q)$ | gravity torque at the **measured** posture; not limited | `ChainModel::gravityTorque` |
| $\operatorname{ID}$ | inverse dynamics along the **reference**, all seven joints coupled | `ChainModel::inverseDynamics` |
| $K_{p,i}$, $K_{d,i}$ | stiffness [Nm/rad] and damping [Nm s/rad] | the joint's row of the tuning table, or `--gains` |
| $c_i$ | the cap on the PD feedback [Nm] | the same |
| $J_{r,i}$ | reflected rotor inertia [kg m²] | the same |
| $F_i$ | friction level [Nm]; $\varepsilon = 0.02$ rad/s blends it through zero speed | the same |
| $L_i$ | the bound on the three feedforward terms together [Nm] | the same |
| $E_i$ | the effort limit on feedback plus feedforward [Nm] | the same |
| $\rho$ | the gain ramp: 0 to 1, linear over 0.5 s after engagement | `JointPd::setRampTime` |

The gripper joint receives its gravity torque only. In a hold (no track)
the feedforward is absent and the reference is the posture at engagement.

**The order of the bounds.** The cap acts on the ramped PD sum. The
feedforward bound acts on the three feedforward terms before the ramp.
The effort limit acts on feedback plus feedforward. Gravity is added
outside all three, so the arm does not drop when a bound acts. Last, the
current limiter of `hw::CraneX7` acts on the current itself
([below](#from-torque-to-current)).

## Why this form

The law is a computed-torque controller in its feedforward form: the
model is evaluated on the reference, and the feedback is an independent
PD per joint in torque units. It differs from the feedback-linearising
form of [computed torque](computed-torque.md),
$\tau = M(q)(\ddot q_r + K_v \dot e + K_p e) + h(q,\dot q)$, in four ways:

- **No measured velocity enters the model terms.** The inertial and
  Coriolis torques use the smooth reference. Encoder noise reaches the
  torque through one known gain, $K_d$.
- **Gravity follows the real posture.** With zero feedback the arm
  floats where it is, and the term stays correct when the arm is pushed
  away from its reference.
- **The interaction torque is bounded.** The torque with which a joint
  resists a displacement never exceeds $c_i$, whatever the error. With
  $K_p = 8$ Nm/rad and $c = 1$ Nm the cap is reached at about 7 degrees.
- **Gains are joint torques per radian.** They are not scaled by the
  inertia matrix, so a model error changes the feedforward and not the
  loop gain.

Nothing in `JointPd` stops a run. Its watches (below) end a track in a
powered hold; ending a run on motion is the program's job (`x7_pd`'s
motion stop).

## Velocity estimate

The servo's own velocity reading lags the encoder by about 50 ms, and a
damping term on a signal that late drives the joint instead of damping
it. The controller therefore differentiates the position itself.

One encoder count is $2\pi/4096$ rad (1.53 mrad). In a 1 ms cycle one
count reads 1.53 rad/s, and at rest the reading flickers between two
neighbouring counts up to several hundred times per second. The basic
estimate is a backward difference behind a first-order low-pass with
$T_f = 3$ ms, written with the measured interval $\Delta t_k$:

```math
v_k = v_{k-1} + \frac{\Delta t_k}{T_f + \Delta t_k}
      \Big(\frac{q_k - q_{k-1}}{\Delta t_k} - v_{k-1}\Big).
```

After this filter one count still reads 0.38 rad/s, so every flicker
becomes a torque pulse of $0.38\,K_d$ (0.1 Nm at $K_d = 0.25$). This
bounds the usable damping gain.

With `--velocity-hysteresis` (used in the final settings) a hysteresis
band stands in front of the difference. A held position $h$ follows the
reading only when the reading leaves a band of $w = 1.01$ counts around
it; what the band holds back, $r = q - h$, is differentiated behind a
slower low-pass ($T_r = 30$ ms), so slow motion inside the band is not
lost:

```math
h_k = \min\!\big(\max(h_{k-1},\, q_k - w),\; q_k + w\big),
\qquad r_k = q_k - h_k ,
```

```math
v^{\mathrm{fast}}_k = v^{\mathrm{fast}}_{k-1}
  + \frac{\Delta t_k}{T_f + \Delta t_k}
    \Big(\frac{h_k - h_{k-1}}{\Delta t_k} - v^{\mathrm{fast}}_{k-1}\Big),
\qquad
v^{\mathrm{res}}_k = v^{\mathrm{res}}_{k-1}
  + \frac{\Delta t_k}{T_r + \Delta t_k}
    \Big(\frac{r_k - r_{k-1}}{\Delta t_k} - v^{\mathrm{res}}_{k-1}\Big),
```

```math
\hat v_k = v^{\mathrm{fast}}_k + v^{\mathrm{res}}_k .
```

A one-count flicker then gives exactly zero on the fast path and about
0.05 rad/s on the residual path. On the arm, over a stretch where the
shoulder pan's reference is almost at rest, the estimate's RMS was 0.05
rad/s against 0.16 rad/s for the basic estimate replayed on the same
readings. The band costs some stability margin in simulation; it is an
option, not the default.

## Reference

A recorded motion is a file of postures at even spacing $h$ (10 ms in
the taught motion). `SplineTrajectory` makes a twice-differentiable
reference of it:

1. **Rest frames.** 20 copies of the first posture in front and 20
   copies of the last behind, so the motion starts and ends at rest.
2. **Smoothing.** Three passes of a centred 5-frame moving average, with
   zero phase shift (together one symmetric 13-frame window):

    ```math
    y'_k = \tfrac15 \sum_{d=-2}^{2} y_{k+d} .
    ```

3. **Cubic spline** through the smoothed frames with zero rate at both
   ends. With the spline's second derivatives $m_k$ at the knots, and
   $s = t/h - k$ in frame interval $k$:

    ```math
    q_r(t) = (1-s)\,y_k + s\,y_{k+1}
      + \tfrac{h^2}{6}\big[((1-s)^3-(1-s))\,m_k + (s^3-s)\,m_{k+1}\big],
    ```

    ```math
    \ddot q_r(t) = (1-s)\,m_k + s\,m_{k+1} ,
    ```

    and $\dot q_r$ is the analytic derivative of the same polynomial. No
    finite differences are used.

The reference is sampled at the measured time of each feedback sample:
a 2 ms cycle advances it by 2 ms.

## The sequence of a track

`JointPd` runs the track as a state machine (`pd_track_state` in the
log):

1. **Engagement.** The sample after the caller's `engage()` becomes the
   anchor: every joint's reference is its own reading, so the feedback
   starts at zero. The ramp $\rho$ rises over 0.5 s.
2. **Home move.** After a start delay (3 s in `x7_pd`) a minimum-jerk
   move takes every joint from its anchor $q_a$ to the motion's first
   posture $q_0$ in one common duration $T$:

    ```math
    q_r(t) = q_a + (q_0 - q_a)(10\sigma^3 - 15\sigma^4 + 6\sigma^5),
    \qquad \sigma = t/T ,
    ```

    ```math
    T = \max\!\Big(0.2\ \mathrm{s},\; \max_i \max\!\Big(
      \frac{15}{8}\frac{d_i}{\dot q_{\max}},\;
      \sqrt{\frac{10}{\sqrt3}\frac{d_i}{\ddot q_{\max}}}\Big)\Big),
    \qquad d_i = |q_{0,i} - q_{a,i}| ,
    ```

    with $\dot q_{\max} = 0.25$ rad/s and $\ddot q_{\max} = 1$ rad/s², the
    peak speed and peak acceleration of the minimum-jerk profile.
3. **Rest and arrival.** The reference rests for 1 s. The motion starts
   only if every joint stayed within 5 degrees of the first posture and
   below 0.5 rad/s over the last 0.5 s; otherwise the track ends as
   *not arrived*.
4. **Tracking,** then holding the last posture.

Two watches run through the home move and the motion:

- **Loss.** A joint more than 20 degrees from its reference in every
  update for 0.5 s.
- **Stall** (set by the all-joint mode). A joint whose feedback was at
  its cap on one side in every update for 1 s while its reading travelled
  less than 0.5 degree in the direction the feedback pushes. (Travel, not
  a shrinking error: the reference moves too.)

Either ends the track for every joint in a *hold*: each joint's
reference becomes its own reading of that update, at rest, with the
torque on.

## From torque to current

```math
I_i = \frac{s_i\,\tau_i}{k_{t,i}}, \qquad
n_i = \operatorname{round}\!\Big(\frac{I_i}{2.69\ \mathrm{mA}}\Big).
```

| Servo | $k_t$ [Nm/A] | command scale $s$ | effective [Nm/A] | one count |
|---|---|---|---|---|
| XM430-W350 | 1.783 | 0.810455 | 2.20 | 5.9 mNm |
| XM540-W270 (shoulder tilt) | 2.409 | 0.669167 | 3.60 | 9.7 mNm |

The command scale calibrates the model's torque constant to the vendor's
torque-current curve (`config/crane_x7_vendor_scale.toml`). The current
limiter then bounds each current to

```math
I_{\max,i} = \max\!\Big(0,\; \min\!\Big(\frac{\tau_{\mathrm{lim},i}}{k_{t,i}},\;
  I_{\mathrm{servo},i}\Big) - 0.5\ \mathrm{A}\Big)
```

(the joint's effort limit of the config and the servo's own Current
Limit, less a margin) and sets a current to zero when it would drive a
joint further past a soft position limit. Both actions are flagged in
the log (`clampedN`, `gatedN`).

At small errors the quantisation matters: with $K_p = 8$ Nm/rad, an
error of 0.11 encoder count asks for 1.4 mNm, which rounds to no
current.

## The figures

Two tables in `arm::tuning::arm_pd`:

- `kJoints`: what `x7_pd --level A` uses without `--gains`. The elbow's
  row comes from the elbow's own runs; the other rows began as first
  figures borrowed from the elbow or the wrist.
- `kAllJointTrack`: the settings of the all-joint track as last run on
  the arm (2026-12-10), which the results on the
  [near-1 kHz page](../hardware/near-1khz.md#results-on-the-arm) belong
  to.

| Joint | $K_p$ | $K_d$ | $c$ [Nm] | $E$ [Nm] | $F$ [Nm] | $J_r$ [kg m²] | $L$ [Nm] |
|---|---|---|---|---|---|---|---|
| Shoulder pan | 8 | 0.375 | 1 | 1.5 | 0.03 | 0.02 | 1.0 |
| Shoulder tilt | 12 | 0.5 | 2 | 2.5 | 0.45 | 0.02 | 1.0 |
| Upper-arm twist | 8 | 0.3125 | 1 | 1.5 | 0.03 | 0.02 | 1.0 |
| Elbow | 8 | 0.25 | 1 | 1.5 | 0.30 | 0.02 | 1.0 |
| Forearm twist | 5 | 0.25 | 0.5 | 1.0 | 0.02 | 0.01 | 0.5 |
| Wrist flex | 5 | 0.25 | 0.5 | 1.0 | 0.08 | 0.01 | 0.5 |
| Wrist rotation | 5 | 0.25 | 0.5 | 1.0 | 0.02 | 0.01 | 0.5 |

(`kAllJointTrack`, with the velocity hysteresis on.)

What constrains each figure:

- **$K_d$** is bounded from above by the encoder: each count of flicker
  costs $0.38\,K_d$ of torque without the hysteresis band. It is bounded
  from below by damping: at rest the shoulder pan's damping term
  supplied the larger part of its feedback.
- **$K_p$ and $c$** set how hard a joint resists: $c / K_p$ is the error
  at which the feedback saturates. The shoulder tilt needed 12 Nm/rad
  and 2 Nm: with 8 Nm/rad and 1 Nm it stood still through its motion in
  a loaded posture.
- **$F$** is the joint's sliding friction as the track sees it. The
  levels were set joint by joint from tracking runs on the arm, and they
  belong to this arm and this motion.
- **$E \ge c$**, and $L$ keeps a wrong model or a rough reference from
  commanding a large torque by itself.
- `--gains` accepts each figure only inside the bounds of
  `arm_pd::kGainLimits`.

The [study's record](../records/near-1khz.md) has the run behind each
figure (sittings 13 to 20).

## What the loop rate buys

The same controller was simulated on the taught motion with the loop
period, its one-cycle dead time and its feedback gaps scaled, and every
controller time kept in seconds. With a plant rotor inertia of 0.02
kg m² every rate from 1000 Hz down to 100 Hz completes the motion, and
100 Hz costs the elbow half a degree of RMS error. With 0.005 kg m² the
same gains are unstable at 100 Hz, while 500 Hz and 200 Hz complete.

The rate therefore buys stability margin for the damping term more than
tracking accuracy on a slow motion; the accuracy comes mainly from the
model terms. The simulation is more forgiving than the arm: it
reproduces neither the forearm twist's ring nor the pan's swing.
