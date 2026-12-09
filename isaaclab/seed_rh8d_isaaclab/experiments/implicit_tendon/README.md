# Implicit tendon feasibility (2026-12-08)

Can the RH8D's tendon run as a PhysX fixed tendon with a spool joint per motor, solved
implicitly, so the physics rate can drop from 500 Hz to 120-240 Hz? Index finger only, CPU.

    uv run --extra ovphysx python make_spool_usd.py <assets/data/rh8d_right.usd> rh8d_spool.usd --axis rotZ
    uv run --extra ovphysx python test_spool.py --usd rh8d_spool.usd --hz 240 --device cpu [--motor_model]

Setup: a spool body on the palm with its own revolute joint; a fixed tendon rooted at
`r_wrist_flexion_joint` (gearing 0), spool gearing -1, index joints 1 / 0.65 / 0.4; a lower
length limit 0 makes it one-sided. Springs are PhysX drives aimed past the open stop (as the
ROS sim); the spool is a position servo with the motor's speed and stall limits. Compared with
the ROS sim's reference trace (scripts/reference_trace.py).

## Works

- PhysX builds the tendon (`jointAxis` token `rotZ`, the joints' USD axis).
- One-sided: zero load on the spool while the tendon is slack.
- Stall: the spool drive saturates at the stall tension (0.42 N m) and stops where the
  explicit motor stops (closure 0.975-0.982 vs 0.978).
- Partial closure settles exactly on the ROS sim (0.3: [0.878, 0, 0]; 0.6: [1.57, 0.287, 0]),
  proximal first; release matches within 0.06-0.1 rad.
- Stable and rate-independent at 120, 240 and 500 Hz.

## Does not match (yet)

- Full closure ends in a different contact pose: [1.44, 1.57, 1.0] vs the ROS sim's
  [1.564, 1.345, 1.0] (0.225 rad), and in fast closing the distal joint lags (up to ~0.6 rad
  in transit). Unchanged by: limit stiffness 2 vs 20, the explicit motor model driving the
  spool (spool PD k 20 / c 0.02 = the explicit tendon law), a near-massless spool.
- `limitStiffness` hardly matters: the limit acts practically rigid.
- Tendon `damping` (0.02) breaks it: PhysX damps the length rate also while slack; the finger
  never moves. Keep it 0 - put damping in the spool drive instead.
- Spool joint velocity readings are unreliable while stalled (pinned at the speed limit
  while the position holds).

## Open

- Why the full-closure pose differs (contact + rigid tendon vs compliant explicit tendon);
  which one the real hand resembles is a hardware question.
- Speed on the GPU (needs the GPU free): expected 2-4x from 120-240 Hz physics.
- All fingers + thumb, ring/little on one shared spool, the arm asset.

## All fingers, side by side (2026-12-08)

The implicit model is now built for the whole hand (`scripts/build_implicit_assets.py`,
`actuators/spool.py`, `RH8D_*_IMPLICIT_CFG`) and compared with the explicit one in one scene,
identical motor commands (`scripts/compare_tendon_models.py`, 500 Hz, CPU):

| Finger | 0.3 / 0.6 closure | Full closure alone | Fist (all motors) |
| --- | --- | --- | --- |
| thumb | identical (0.001) | 0.38 rad; implicit thumb wedges in the palm and stays after release | 1.1 rad |
| index | identical | 0.22 rad | identical (0.004) |
| middle | identical | identical (0.002) | identical |
| ring / little (shared spool) | 0 / up to 0.37 rad | 0.33-0.41 rad | 0.28-0.36 rad |

- Release from every pose is identical, except the wedged thumb.
- With collisions off, the thumb settles identically (0.001) and releases normally in both:
  the models agree on statics; they differ in the closing *order* during fast motion. The
  explicit (compliant, damped) tendon pulls all joints at once and the tip curls early; the
  implicit (rigid) one fills the joints strictly by spring threshold - proximal, medial, then
  distal - so the tip curls last and contact outcomes change.
- Not the cause: the spool's speed limit (removed; the motor model caps the command), spool
  inertia, limit stiffness.
- Which order the real hand follows is a hardware question: a slow-motion video of a fast
  full closure (index, thumb) would settle it.

## Wrist disturbance and what is left (2026-12-08, evening)

Training with the implicit model collapsed three times (no contacts, the policy shut its
exploration down). The cause: **the finger motors threw the wrist around.** With only the
flexion motors moving and the wrist servos holding, the wrist was pushed up to 1.6 rad at
13 rad/s (explicit: 0.005 rad). That set off the joint-speed terminations (-50) on almost any
finger motion (`wrist_disturbance.py`; in the task: `task_wrist_disturbance.py`,
`task_speed_limits.py`).

What it was: PhysX's near-rigid tendon limit (`limitStiffness` 20) at 8/0 solver iterations
pumps energy into the light wrist chain. Not the spool's mount or axis (forearm, perpendicular:
unchanged), not the tendon root's force coefficient. Tendons off: 0.

| limit stiffness | iterations | wrist rot / add / flex (rad) | thumb add |
| --- | --- | --- | --- |
| 20 | 8/0 | 1.58 / 0.79 / 0.79 | 0.29 |
| 20 | 32/4 | 1.57 / 0.79 / 0.79 | 0.14 |
| 5 | 16/2 | 0.012 / 0.045 / 0.017 | 0.11 |
| **2** | **12/2** | **0.011 / 0.005 / 0.018** | 0.11 |
| 0.5 | 8/0 | 0.019 / 0.003 / 0.018 | 0.08 |
| explicit, 500 Hz | 8/0 | 0.005 / 0.001 / 0.004 | 0.05 |

Fixed: limit stiffness 2 (`build_implicit_assets.py`) and 12/2 iterations
(`assets.rh8d.IMPLICIT_SOLVER_ITERATIONS`). In the Franka task no joint exceeds its speed
limit any more (worst 1.12x, was 1.5x); grip under gravity: 17/17 held through the lift
(explicit 27/27). Throughput 1825 vs 722 hand-seconds/s (explicit 500 Hz): 2.5x.

**Still wrong, independent of the limit and iterations** (6 configs swept at 150 Hz, GPU):

1. **Closing order.** The implicit finger runs its medial joint ahead of the distal, even at
   a tenth of the motor speed (so it is not a dynamics effect), and even with collisions off
   (where both end in the same pose, [1.57, 1.57, 0.84]). With collisions on, the tip then
   jams into the palm: index full closure [1.57, 1.56, 0.0] vs explicit [1.57, 1.34, 1.0];
   middle and ring/little similar (0.5-0.7 rad). The thumb jams the same way and **stays
   stuck after release** (4 s; the explicit thumb releases). Partial closures (0.3, 0.6) and
   release match within 0.002 rad.
2. **Motor current.** The spool joint's velocity reads as ~-8 rad/s while it stands still,
   so the motor load (k (r - s) + c (dr/dt - ds/dt)) reads 3-4x the tension the fingers
   actually feel: 443 vs 138 mA mid-closure, 686 vs 175 mA at rest (the explicit values
   match the phalanx springs' equilibrium; `spool_tension.py`). The policy observes this current.

Neither is a tuning problem. (1) most likely comes from how PhysX's tendon constraint
distributes motion over the joints (through the solver, not through the joints' springs and
damping as a tension does); (2) from the spool's velocity state under the tendon constraint. The explicit model at 500 Hz stays the reference.
