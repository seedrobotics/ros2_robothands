# seed_rh8d_description

ROS 2 (Jazzy) description package for the [Seed Robotics RH8D](https://www.seedrobotics.com/rh8d-adult-robot-hand)
dexterous robot hand — left and right, with ros2_control and Gazebo (gz-sim
Harmonic) support.

The geometry originates from the [NICOL robot](https://www.inf.uni-hamburg.de/en/inst/ab/wtm/research/neurobotics/nicol.html)
description by Nicolas Frick (MIT license, attribution preserved — see
[LICENSE](LICENSE)); it has been refactored from two 1600-line generated ROS 1
URDFs into parameterized xacro macros.

**Integrating the hand into a full robot? Read [INTEGRATION.md](INTEGRATION.md)**
— mounting macro, Gazebo checklist, the dartsim limit-pinning rule, tuning
knobs.

## Quick start

```bash
colcon build --packages-select seed_rh8d_description
source install/setup.bash
ros2 launch seed_rh8d_description display.launch.py side:=left finger_coupling:=mimic
```

`urdf/rh8d_left.urdf` and `urdf/rh8d_right.urdf` are pre-generated plain URDFs
(default arguments, no ros2_control block) for tools that don't run xacro,
e.g. the Isaac Sim URDF importer or the VSCode URDF visualizer. Regenerate
them after changing the xacros:

```bash
xacro urdf/rh8d.urdf.xacro side:=left use_ros2_control:=false > urdf/rh8d_left.urdf
xacro urdf/rh8d.urdf.xacro side:=right use_ros2_control:=false > urdf/rh8d_right.urdf
```

## Xacro arguments (`urdf/rh8d.urdf.xacro`)

| Argument | Default | Description |
|---|---|---|
| `side` | `left` | `left` / `right`; selects meshes, mirroring, thumb calibration |
| `finger_coupling` | `mimic` | `mimic` / `independent`, see below |
| `couple_ring_little` | `true` | ring + little finger share one actuator (as on the real hand) |
| `use_gazebo` | `false` | emit gz-sim sensors, contact params and the gz_ros2_control plugin |
| `use_ros2_control` | `true` | emit the `<ros2_control>` system block |
| `hardware_plugin` | `mock_components/GenericSystem` | hardware interface for real hardware |
| `controllers_file` | *(no usable default)* | parameters for gz_ros2_control; must be passed with `use_gazebo:=true` — the sim configs live in `seed_rh8d_gazebo`, whose launch passes this automatically |

To mount the hand on a robot, include `urdf/rh8d_macro.xacro` and instantiate
the `rh8d` macro with your own `parent` link and origin instead of using the
top-level file.

## Joint layout

The real RH8D has 8 actuators. Actuated joints (prefix `l_`/`r_`):

| Actuator | Joint(s) |
|---|---|
| Wrist rotation | `*_wrist_rotation_joint` |
| Wrist adduction | `*_wrist_adduction_joint` |
| Wrist flexion | `*_wrist_flexion_joint` |
| Thumb adduction | `*_thumb_adduction_joint` |
| Thumb flexion | `*_thumb_{proximal,medial,distal}_joint` |
| Index flexion | `*_index_{proximal,medial,distal}_joint` |
| Middle flexion | `*_middle_{proximal,medial,distal}_joint` |
| Ring+little flexion | `*_{ring,little}_{proximal,medial,distal}_joint` |

Fixed frames: `*_tool0` (grasp frame), `*_palm_ir` (palm distance sensor),
`*_<finger>_fingertip` (force sensor pads).

## Finger coupling modes

The phalanges of each finger are tendon-driven by a single motor. Two ways
to model this:

- **`mimic`** (default): medial and distal phalanges follow the proximal
  joint linearly, scaled so each reaches its limit together
  (`follower = leader × upper_follower/upper_leader`). 8-DOF command
  interface identical to the real hand. Works with every standard tool
  (joint_state_publisher, ros2_control, gz-sim, Isaac Sim ≥ 4.x mimic import).
- **`independent`**: all hand joints actuated, no mimic tags. Combined with
  the shipped **tendon coupling controller**
  (`scripts/rh8d_coupling_node.py`) this is the most faithful mode: one
  command per real motor, physically correct sequential closing (verified in
  Gazebo: proximal → medial → distal, each engaging only after the previous
  saturates - real limits enforced), and with `adaptive:=true` a contact-aware wrap — when a phalanx
  is blocked by an object (large tracking error at near-zero velocity), the
  remaining motor travel flows to the more distal joints, like the real
  tendon. This is the behavior the mimic-based modes structurally cannot
  express.

### Tendon coupling controller (independent mode)

`rh8d_coupling_node.py` listens on `motor_commands` (sensor_msgs/JointState,
one entry per motor axis: `*_{thumb,index,middle}_flexion_joint`,
`*_ring_little_flexion_joint`, plus the wrist/abduction pass-throughs) and outputs either a `JointTrajectory` for
the `hand_controller` (simulation / hardware) or `joint_states` directly
(RViz demo). Parameters: `prefix`, `couple_ring_little`, `adaptive`,
`blocked_tolerance` (rad), `blocked_velocity` (rad/s), `rate`, `output`,
`normalized_fingers`.

**Units** (`normalized_fingers:=true`, the default): flexion axes take a
closure fraction 0 (open) – 1 (closed); wrist and thumb-abduction axes take
radians. This is the same convention the real hand's aligned interface in
`seed_hand_driver` speaks, so commands are portable between sim and hardware.
`normalized_fingers:=false` restores raw radians of summed tendon travel.

- Gazebo: started automatically by `seed_rh8d_gazebo`'s `gazebo.launch.py` when
  `finger_coupling:=independent` (disable with `use_coupling:=false`;
  adaptive wrap on by default, `adaptive:=false` for strict sequencing).
  Command e.g. `ros2 topic pub /motor_commands sensor_msgs/msg/JointState
  "{name: [l_index_flexion_joint], position: [0.5]}"` (half closed).
- RViz: `display.launch.py finger_coupling:=independent` shows one slider
  per motor (the GUI is fed a generated motor-panel description) driving
  the full 19-joint model through the coupling map.

## Gazebo simulation

Lives in the separate [seed_rh8d_gazebo](../seed_rh8d_gazebo/) package
(world, controller and bridge configs, sim helper nodes):

```bash
ros2 launch seed_rh8d_gazebo gazebo.launch.py side:=left finger_coupling:=mimic
```

The model emits the sim-specific parts (gz sensors, contact params,
gz_ros2_control plugin) only with `use_gazebo:=true`, which that launch sets.

## The hand model in Python (`hand_model`)

The hand's motor axes and joint ranges, for every node in the workspace,
in one copy:

```python
from seed_rh8d_description import hand_model as hm
hm.PASSTHROUGH        # direct axis -> (lower, upper) rad: the wrist, thumb abduction
hm.FLEXION_MOTORS     # flexion axis -> the fingers whose tendons it winds
hm.PHALANX_UPPER      # finger -> (proximal, medial, distal) upper limits
hm.PHALANX_LOWER, hm.LIMIT_MARGIN
hm.MOTOR_AXES, hm.BUS_ORDER, hm.BASE_ID, hm.TICK_MAX
hm.chain('index')     # [('index_proximal_joint', 1.57), ...]
```

The coupling node, the real hand's `aligned_interface`, the simulations'
`driver_interface`, the Isaac model and the glove node all use it.
`test/test_hand_model.py` checks it against the URDF the xacro generates,
so a joint limit changed in the xacro must be changed there too.

## Tests

`colcon test` expands the xacro for all side × coupling combinations
(plus the Gazebo variants) and runs `check_urdf` on the result
(`test/validate_urdf.sh`, also runnable standalone), and checks
`hand_model` against the generated URDF (`test/test_hand_model.py`).

## Changes vs. the original NICOL URDFs

Deliberate fixes, in addition to the restructuring:

- left forearm collision mesh scale corrected (`1 1 1` → `0.001 0.001 0.001`)
- right `jointR3` upper limit outlier unified (`1.57` → `1.0`)
- stray/corrupt XML fragments removed
- sensor pad ("bumper") joints are `fixed` on both sides (the zero-limit
  revolute variant was a Gazebo Classic anti-lumping workaround; gz-sim uses
  `<preserveFixedJoint>`); all five pads share one uniform inertial
- meshes regenerated from the RH8D CAD: high-res visuals and convex
  collision hulls (<= 64 vertices) for every link, all in mm; the full CAD
  thumb base; the fingertip pad link carries the whole sensor pad; finger
  splay from the CAD (see "Meshes" in INTEGRATION.md); unified
  `package://seed_rh8d_description` mesh paths
- ROS 1 remnants removed (`<transmission>`, `libgazebo_ros_control`,
  NICOL laser/F3D plugins → replaced by ros2_control + gz-sim sensors)
- world link and fake `joint_base` removed; the hand mounts via the macro's
  `parent` parameter
