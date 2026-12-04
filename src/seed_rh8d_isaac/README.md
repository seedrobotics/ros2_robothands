# seed_rh8d_isaac

Isaac Sim simulation of the Seed Robotics RH8D with **tendon-driven,
underactuated fingers** and **fingertip 3D force sensors**, behind the same
ROS 2 interface as the real hand and the Gazebo simulation. Only motor
commands go in; how each finger's travel splits over its phalanges is solved
by the physics.

Requires Isaac Sim 6.x (developed against 6.2.0) and ROS 2 Jazzy. Isaac Sim
is not a ROS package: the launch file finds it through `isaac_sim_dir`
(default `$ISAAC_SIM_DIR`, else `~/isaacsim`).

## Quick start

```bash
source install/setup.bash          # the system ROS + this workspace
ros2 launch seed_rh8d_isaac isaac.launch.py side:=right
ros2 launch seed_rh8d_isaac isaac.launch.py side:=right motor_gui:=true rviz:=true
ros2 launch seed_rh8d_isaac isaac.launch.py headless:=true
ros2 launch seed_rh8d_isaac isaac.launch.py livestream:=true   # view over WebRTC, see below

# something to grab, then the unmodified hardware sample:
ros2 launch seed_rh8d_isaac isaac.launch.py side:=right \
    objects:=$(ros2 pkg prefix --share seed_rh8d_isaac)/config/objects_grab_ball.yaml
python3 src/seed_hand_driver/user_samples/user_sample_7_RH8D_R_grab_object.py
```

The first start of each side converts the URDF to USD (a few seconds), cached
in `~/.cache/seed_rh8d_isaac` and redone automatically when the URDF or a
mesh changes.

## Demo

A guided tour of everything above - commanding through each interface,
reading every sensor, reaching for a ball with the palm IR sensor, pressing a
fingertip onto it and grasping it - with the readings printed as it goes:

```bash
ros2 launch seed_rh8d_isaac demo.launch.py side:=right livestream:=true   # sim + demo scene
ros2 run seed_rh8d_isaac rh8d_demo.py --side right                        # second terminal
```

`--ticks` adds a last step that commands through the driver's tick topics;
after it `driver_interface` holds the motors (as the servo bus would), so
restart the simulation before the next run. The demo refuses to start when
something else is commanding the hand, and it only runs against the
simulator - it tilts the wrist into an object.

## What runs

```
                 motor_commands / hand_controller/joint_trajectory
 your code  ───────────────────────────────────────────────►  Isaac Sim
   │  ▲          motor_states, joint_states, fingertip wrenches,  (rh8d_isaac_sim.py)
   │  └───────── palm_ir/range, /clock  ◄──────────────────────     │
   │                                                                │ joint_states
   │  R_speed_position …  ┌──────────────────┐ motor_commands       ▼
   └─────────────────────►│ driver_interface │──────────────►  robot_state_publisher → TF
      R_Joints, R_Main_…  │ (seed_rh8d_gazebo)│◄── motor_states
   ◄──────────────────────└──────────────────┘
```

The Isaac process stands in for the hand **and** seed_hand_driver's
`aligned_interface`, so it speaks the aligned interface directly;
`driver_interface.py` adds the driver's native tick topics on top, exactly
as in Gazebo. Code written against the hardware, the aligned interface or
the Gazebo sim runs unchanged.

`sensor_interface.py` (also from seed_rh8d_gazebo) does the same for the
fingertip sensors: it turns the wrench topics back into the sensor driver's
`<L_|R_>AllSensors`, as `ros2_sensor_pkg`'s `read_publish_sensor_node`
publishes it on the hand. That's 50 Hz, ids 0–4 = thumb…little, integer mN
on the sensor's own axes (the inverse of the hand launch's `axis_map
['z','-y','x']`: pad normal = sensor z, pressing gives negative z), and
abs / pitch / yaw computed as the driver does. The `ros2_sensor_pkg` user
samples run against the simulation unchanged. `sensor_user_command` is
answered in the log: calibrate has no offset to remove, `set_frequency`
changes the rate (1–50 Hz), and a diagnosis request answers with a `#OK` line.
It needs `ros2_sensor_pkg`, a git submodule
(`git submodule update --init src/ros2_sensor_pkg`); without it the launch
says so and skips the node (`sensor_interface:=false` skips it too). Don't
also run `sensor_wrench_adapter` on the simulation: the wrench topics are
already published.

| Topic | Type | |
|---|---|---|
| `motor_commands` | `sensor_msgs/JointState` | in: one entry per motor axis; flexion 0–1 closure, wrist / thumb adduction rad |
| `hand_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | in: motor-axis or phalanx names (closure estimate, as `aligned_interface`) |
| `motor_states` | `sensor_msgs/JointState` | out: motor positions in the same units, velocity, **effort = load (N m)** |
| `joint_states` | `sensor_msgs/JointState` | out: all 19 joints (TF via `robot_state_publisher`) |
| `/rh8d/<side>/fingertip/<finger>/wrench` | `geometry_msgs/WrenchStamped` | out: contact force on the pad, mN, in `<p><finger>_fingertip` |
| `/rh8d/<side>/fingertip/<finger>/wrench_display` | `geometry_msgs/WrenchStamped` | out: the same (the topic `rh8d.rviz` draws) |
| `/rh8d/<side>/palm_ir/range` | `sensor_msgs/Range` | out: palm IR, **0.255 m = nothing in range** |
| `/clock` | `rosgraph_msgs/Clock` | out: simulation time (everything else runs `use_sim_time`) |
| `motor_description` | `std_msgs/String`, latched | slider-panel URDF for `motor_gui:=true` |
| `<L_\|R_>Joints`, `…speed_position`, … | `seed_hand_msgs` | the driver's native topics, from `driver_interface` |
| `<L_\|R_>AllSensors` | `ros2_sensor_pkg/AllSensors` | out: the fingertip sensor driver's stream, from `sensor_interface` (below) |
| `<L_\|R_>sensor_user_command` | `ros2_sensor_pkg/SensorUserCommand` | in: calibrate, set frequency, diagnosis, … (answered in the log) |

Launch arguments: `side`, `couple_ring_little`, `headless`, `livestream`,
`public_ip` (WebRTC media address, below), `isaac_sim_dir`,
`config` (parameters, below), `objects` (scene objects, below), `realtime`
(sim seconds per wall second, 0 = as fast as possible), `driver_interface`, `sensor_interface`,
`motor_gui`, `rviz`, `render_rate` (viewport / stream frame rate cap, 30 Hz).

## The tendon model

Every finger is driven like the real one: a motor reels in a tendon that
runs over all three phalanx joints, and preloaded springs pull the finger
back open. Nothing about the closing order or the wrap is scripted.

- **Tendon** (pull-only, frictionless). With `L = Σ gᵢ (qᵢ − lowerᵢ)` the
  tendon taken up by the finger and `r` the tendon the motor has reeled in:
  `T = k (r − L) + c (ṙ − L̇)` while `r > L`, else 0; every joint of the
  finger gets the torque `gᵢ T`. A finger pushed closed by an object goes
  slack, it is never pushed.
- **Return springs** on every phalanx: a joint rests on its open stop with a
  preload and only flexes once the tendon torque beats it. Preload / gearing
  rising proximal → distal gives the **proximal → medial → distal** closing
  order, with the overlap a real tendon finger has.
- **Underactuation**: when a phalanx is blocked by an object, its joint
  stops and the tension keeps flexing the joints beyond it, so the finger
  wraps around the object. Contacts, joint limits and self-collision all come
  from PhysX.
- **Moment arms** (`gearing`, proximal / medial / distal) decide whether it
  wraps: with equal arms, a finger touching with its medial phalanx gets its
  proximal joint pushed back open by the distal torque ("ejection") and ends
  up holding the object with the fingertips only. `[1.0, 0.65, 0.4]` keeps
  the proximal flexed - chosen to match how the real hand wraps, not taken
  from the CAD (pending).
- **Motor**: a speed-limited position servo with a torque limit
  (`stall_tension`). It approaches its target like a servo's position loop
  (speed ∝ remaining error, `response_time` 40 ms), so a command stream - a
  ramp sent at 50 Hz, the slider panel - moves the finger smoothly; a motor
  jumping to each new target at full speed jerks the tendon taut and slack
  at the command rate, which shows as flicker. A blocked finger stalls it short of its target; a force
  dragging the finger open beyond that back-drives it. Its **shaft position**
  is what `motor_states` and `<L_|R_>Joints.present_position` report, like the
  encoder on the hardware, and its **load** (the tendon tension) is the
  effort — `driver_interface` turns that into `current` with the servo's
  stall current over its stall torque (fingers 1750 mA / 0.42 N m ≈ 4.2 A per
  N m: ~40–180 mA closing in free air, 1750 mA stalled, so `user_sample_7`'s
  300 mA grab threshold separates the two as on the hand).
- **Ring + little**: two tendons on one spool (`couple_ring_little:=true`,
  as on the hand); the spool torque is shared, so one blocked finger does not
  stop the other. `couple_ring_little:=false` gives each its own motor.
- Units: closure 1.0 reels in `Σ gᵢ (upperᵢ − 0.03 − lowerᵢ)` — the same
  "margin-limited full closure" the coupling node and `driver_interface` use,
  so ticks and closures round-trip identically in every simulator.

Why not PhysX fixed tendons: they were the first attempt, and they are solved
as a constraint that does **not** put one common tension on every joint
(measured: a phalanx resisted by 2 N m flexed while one resisted by 0.2 N m
stayed put), which is the opposite of what makes a tendon finger wrap. The
explicit tendon is exactly the model above, and the tension it applies is the
load the motor reports. It is applied once per physics step, hence the 1 kHz
physics rate and the stability notes in the config.

Direct axes (wrist rotation / adduction / flexion, thumb adduction) are stiff
position drives whose target slews at the servo speed.

## Sensors

**Fingertip force** — a perfect single-taxel 3D force sensor per pad: the net
contact force (normal + friction) the world exerts on the pad body, from
PhysX contact reports, rotated into the pad frame `<p><finger>_fingertip`,
averaged over the physics steps of each publish period (100 Hz). No noise,
no tare, no deadband, no hysteresis; torque is 0. Units are **mN**, what the
real sensors are calibrated to and what Gazebo publishes, so `rh8d.rviz`
draws the arrows at the same scale as on the hand. Convention as
in Gazebo and the real sensor adapter: **x is the pad normal**, y/z shear, and the vector points the
way the object pushes on the pad — pressing on a pad gives negative x.
Self-contact (thumb on a curled finger) is measured too.

**Palm IR** — a raycast along the `palm_ir` frame's +x, 3–254 mm, 0.255 m
when nothing is in range (the hardware reports 255, never infinity). It sees
the hand's own fingers, like the real sensor.

## Parameters

`config/rh8d_isaac.yaml` (launch `config:=`) documents every knob: physics
rate, tendon stiffness / damping / gearing, motor speed, stall torque and
stall current, spring stiffness / preload / damping per segment, servo gains,
friction, the palm collision decomposition, palm IR range. The defaults are
in `isaac/rh8d_model.py`.

**Motors** come from the Hitec datasheets at 7.4 V: HS-5087MH on the fingers
and thumb (0.42 N m, 1750 mA stall), HS-7245MH on the wrist (0.63 N m,
9.5 rad/s, 1600 mA stall); thumb abduction is assumed to be an HS-5087MH.
Two assumptions remain until the CAD and the hand's settings are in: a
**transmission ratio of 1** (finger moment arms = spool radius, wrist
linkages 1:1) and the **supply voltage** (at 6.0 V, ~20 % less torque and
~30 % less speed). The firmware current limit (register 71) may stall the
motors well before the datasheet stall; it isn't modelled. The finger motor
speed (2 closure/s) is not from the datasheet: it needs the servo rotation
per closure.

**Springs and tendon geometry are not hardware-calibrated.** The preload
ratios give the closing order; their scale is bounded by the hand's
behaviour that free-air closing stays under the user samples' 300 mA grab
threshold - at the datasheet stall current that puts a closed finger's
springs at ~10 % of the stall torque, so in a grasp the stall torque does
almost all the work and the moment arms (`gearing`) decide the shape. A
lower firmware current limit would make the springs count for more. Spring
damping keeps each joint's damping ratio against the armature: scale it
with √stiffness when changing the springs, or open fingers swing when the
wrist moves.

## Viewing over WebRTC

`livestream:=true` opens no local window; it streams the Isaac UI instead.
Connect with the *Isaac Sim WebRTC Streaming Client* to the machine's IP
(`127.0.0.1` on the same machine). That needs TCP 49100 (signalling) and
UDP 47998 (media) reachable, and only one client can be connected at a time.
The viewport starts aimed at the hand; Play / Stop in the streamed UI work as
in the local window.

From another network, e.g. over Tailscale, the client may connect but show
no picture: WebRTC offered it an address for the media that it can't reach
(typically the LAN IP). `public_ip:=` fixes the address the stream announces:

```bash
ros2 launch seed_rh8d_isaac isaac.launch.py livestream:=true public_ip:=$(tailscale ip -4)
```

and connect the client to that same IP. Leave it empty (the default) on a
LAN or on the same machine.

## Scene objects

`objects:=<yaml>` adds primitives (sphere / box / cylinder, static or with a
mass); `config/objects_grab_ball.yaml` documents the format and puts a ball
on the palm IR ray for `user_sample_7`. The world is the Gazebo one: ground
plane, hand base at the origin, forearm along +z, palm facing −y.

## What is faithful, and what is modelled

- **Faithful**: the 8-motor command interface in every form (aligned units,
  ticks, trajectory topic), sequential and adaptive finger closing from motor
  commands alone, self-collision, motor position as the encoder sees it,
  blocked fingers stalling their motor, palm IR semantics, fingertip force
  direction, frames and units (mN).
- **From datasheets** (with the assumptions above): motor stall torque,
  wrist speed, the current-per-load line.
- **Modelled**: tendon and spring parameters, finger motor speed, how large
  the fingertip forces get.
- **Not simulated**: as in Gazebo, `stiffness` is echoed but has no effect,
  `hw_error_condition` is 0, temperature / torque limit are constants, the
  palm capacitive sensors read 0.

## Running it

- Physics runs at 1 kHz on the CPU, ~0.45 ms per step (headless: ~2× real
  time). With a window or stream the viewport is drawn at up to
  `render_rate` (30 Hz, ~6 ms a frame) from the same loop; if both no longer
  fit in real time the frame rate drops towards 5 Hz (the simulation clock
  wins) and the console says so. Poses go to the renderer once per frame,
  not per physics step. The viewport HUD shows FPS and resolution.
- Isaac's own Stop / Play buttons work: Play after Stop rebuilds the physics
  and resets the hand open.
- `isaac/run_isaac.sh` starts Isaac's `python.sh` so it can be stopped:
  `python.sh` does not `exec` python, so ros2 launch's signal would otherwise
  never reach the simulator. The simulator also shuts down when the launcher
  disappears, however it went.

## Known issues

- **The model's full fist curls the fingertips into the palm.** At closure
  above ~0.72 the index tip meets the palm (checked against the exact palm
  mesh), so a full-closure command ends with the tip on the palm and the
  motor stalled — high current in "free air". The joint ranges in the URDF
  are not hardware-calibrated.
- **`right_palm_collision.stl` and `forearm_collision.stl` are in metres**
  but referenced with `scale="0.001"` (seed_rh8d_description, inherited from
  the original NICOL URDF), so the right palm's collision mesh is ~0.1 mm and
  the forearm's mesh collider is negligible on both sides. Until that is
  fixed, the right hand has no palm collision — in this simulator and in
  Gazebo — and its fingers close past where the left hand's stop on the palm.
- The importer prints "Stiffness and damping not available … actuator will be
  created without gain param" for every joint on first conversion: the drives
  are authored afterwards; harmless.

## Tests

```bash
colcon test --packages-select seed_rh8d_isaac       # model + launch file, no Isaac needed
python3 src/seed_rh8d_isaac/test/test_isaac_sim.py right   # end to end, needs Isaac (~3 min)
colcon build --cmake-args -DSEED_ISAAC_TESTS=ON      # or make colcon run it, both sides
```

| Test | What it covers |
|---|---|
| `test_tendon_model.py` | pull-only tension, stall and back-drive, the shared spool, damping, servos, springs, trajectory semantics, frames |
| `test_launch_files.py` | all 64 argument combinations build the right processes and parameters; a missing Isaac install still starts the ROS side |
| `test_isaac_sim.py` | headless Isaac: clock, names, proximal-first closing from motor commands, tick interface, TF, trajectory topic; with a ball: palm IR, stalled motors over 300 mA, fingertip forces along −x |
