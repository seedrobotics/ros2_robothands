# Integrating seed_rh8d_description into a full robot

Checklist and gotchas for embedding the RH8D in a larger robot description /
bringup. Everything here was learned the hard way during standalone
development — read before wiring things up.

## Copying this package into your repo

Copy the folder **without its `.git/`** (or use `git subtree add` if you want
to keep the history). The folder is a complete ament package; its location in
the repo doesn't matter, colcon finds it by `package.xml`. The `reference/`
folder (original NICOL URDFs) and `.vscode/` are not installed and can be
dropped if you want a leaner tree.

## Mounting the hand on your robot

Do NOT use `urdf/rh8d.urdf.xacro` (that's the standalone file — it creates its
own base/world links and the gz_ros2_control plugin). Instead:

```xml
<xacro:include filename="$(find seed_rh8d_description)/urdf/rh8d_macro.xacro"/>
<xacro:include filename="$(find seed_rh8d_description)/urdf/rh8d.gazebo.xacro"/>
<xacro:include filename="$(find seed_rh8d_description)/urdf/rh8d.ros2_control.xacro"/>

<xacro:rh8d prefix="r_" side="right" parent="your_wrist_flange"
            finger_coupling="mimic" couple_ring_little="true">
  <origin xyz="0 0 0.01" rpy="0 0 0"/>
</xacro:rh8d>

<!-- simulation only -->
<xacro:rh8d_gazebo prefix="r_" side="right"/>

<!-- if the hand joints live in your robot's ros2_control system, list them
     there instead of instantiating this (one <ros2_control> per hardware
     unit; mimic followers must be declared state-only, see
     rh8d.ros2_control.xacro for the exact per-mode joint sets) -->
<xacro:rh8d_ros2_control name="rh8d_right" prefix="r_"
                         finger_coupling="mimic" use_gazebo="true"/>
```

Both hands in one robot: instantiate twice with `l_`/`r_` prefixes — link,
joint, and sensor names are fully prefixed and won't collide.

## Gazebo checklist

- **Physics engine: dartsim only** (the gz default). bullet-featherstone
  corrupts existing articulations whenever a model is inserted at runtime
  (verified: 100 rad/s thrashing from a sphere spawned 0.5 m away) and does
  not enforce joint velocity limits. Your world also needs the `Sensors`
  (with ogre2) and `ForceTorque` systems — see `seed_rh8d_gazebo`'s
  `worlds/rh8d_world.sdf`.
- **One gz_ros2_control plugin per model.** The parent robot's plugin block
  serves the hand too; merge the hand's controller parameters (see
  `seed_rh8d_gazebo`'s `config/rh8d_controllers_*.yaml` for the per-mode
  joint sets) into your
  robot's controllers YAML. Keep `position_proportional_gain` ≥ 0.3 or the
  hand will feel sluggish regardless of joint velocity limits (velocity
  command = gain × error × update_rate).
- **Massless-root trap**: sdformat drops massless root links. The standalone
  file anchors world→base_link with a small mass; your robot presumably has
  a proper base already.
- **Mesh resolution**: append the package share's *parent* directory to
  `GZ_SIM_RESOURCE_PATH` (sdformat rewrites `package://` to `model://`).
- **Bridge config**: `seed_rh8d_gazebo`'s `config/gz_bridge_*.yaml` hardcodes
  the world name
  (`rh8d_world`) and model name (`rh8d_left`/`rh8d_right`) in the
  joint-state bridge entry — adapt both to your world/model names. The
  /clock bridge must stay in the YAML: parameter_bridge ignores
  `config_file` when any positional topic argument is given.
- Reuse `palm_ir_adapter.py` from `seed_rh8d_gazebo` (LaserScan → Range,
  0.255 m no-echo sentinel) and, for independent mode, this package's
  `rh8d_coupling_node.py` (set `prefix`).

## The dartsim limit-pinning rule (IMPORTANT)

A joint parked **exactly on** a position limit gets pinned by dartsim's limit
constraint and stays stuck until physically knocked free. Two protections are
built in: in the Gazebo build (`use_gazebo:=true`) the phalanx joints get
0.05 rad of slack below their real 0 stop, so a finger commanded open (0)
rests strictly inside the range - everywhere else the phalanx minimum is 0,
as on the hand, which can't bend a finger back past straight - and the
shipped command paths (coupling node, GUI bridge) clamp targets
`limit_margin` (0.03 rad) inside the limits. **If you instantiate the `rh8d`
macro in your own robot for Gazebo, pass `phalanx_lower="-0.05"`** (the
macro defaults to 0; `rh8d.urdf.xacro` does this for `use_gazebo:=true`).

**Anything that publishes trajectories directly to the hand's controller
(MoveIt, grasp planners, teleop) bypasses this** — clamp your targets the
same way, or a goal ending exactly at a limit can freeze that joint in sim.

A clamped target is **not sufficient on its own**: a joint given a large step
can *overshoot* into its limit on the way and pin there, even though the
command it was chasing sat well inside the range. Damping is what prevents
that, so **every revolute joint needs a `<dynamics damping=...>`** — an
undamped one will eventually lock up in normal use. `wrist_rotation_joint`
was missing it and pinned after an ordinary ~2 rad step; the third protection
is therefore that all revolute joints carry damping.
`seed_rh8d_gazebo/test/test_sim_joint_limits.py` is the regression test for
this, and steps the axes across their range to provoke exactly that
overshoot.

## Self-collision

The hand collides with itself: a thumb closed across curled fingers stops on
them instead of passing through, and the block shows up as motor current in
`driver_interface`'s model (~1400 mA against ~60 mA in free motion).

It is switched on **at the model level** — `<self_collide>true</self_collide>`
inside the bare `<gazebo>` block in `rh8d.gazebo.xacro`. The per-link
`<self_collide>` tags in `rh8d_link_friction` are *not* what enables it; with
only those set, the thumb sweeps straight through a closed fist. Links joined
by a joint stay exempt, so the phalanx chains do not fight their neighbours.

**Collision volumes near the palm are per-side.** The thumb abduction mount is
calibrated separately for each hand rather than mirrored, so a volume that
clears the palm on the right can sit inside it on the left — where it jams the
abduction axis solid rather than merely blocking it. The base of the thumb
proximal phalanx sits inside the palm at every thumb pose (in the CAD too), so
`thumb_proximal`'s collision is only the part of the phalanx beyond 16 mm from
its joint, shrunk by 1.2 mm. Likewise the palm's collision leaves out its
wrist end (palm frame y < 20 mm), which turns inside the forearm fork with
about a millimetre of clearance. If you change collision geometry anywhere
near the palm, check both sides: drive the axis to both ends and confirm it
reaches them.

With the current geometry no two non-adjacent links touch at q = 0, the
wrist and thumb abduction reach their limits freely, and over random joint
configurations each pair collides about as often as the exact visual meshes
do (the palm pieces register a curled fingertip 1-3 % of configurations
earlier than the exact palm).

Three links carry no collision geometry on purpose: `base_link`, `tool0` and
`palm_ir` are virtual frames.

## Meshes

All meshes are in millimetres (`scale="0.001 0.001 0.001"`) and expressed in
their URDF link frames; left and right share them except the palm.

- `meshes/visual/` — tessellated from the RH8D CAD (STEP) export at 0.1 mm
  chord tolerance: `{right,left}_palm` (palm shell with the four finger
  bases), `palm_axis`, `thumb_base`, `thumb_phalanx`, `phalanx`, `distal`
  (phalanx body and fingertip dome) and `fingertip_sensor` (the whole
  palm-side sensor pad). The dome has the pad, grown by 0.3 mm, cut out of
  it, so the pad always renders on top. The forearm visual stays
  `meshes/forearm.stl`, which includes the mounting flange the CAD forearm
  lacks.
- `meshes/collision/` — convex, at most 64 vertices each (the PhysX / Isaac
  hull limit): one hull per link, and a convex decomposition for the two
  concave links (`{side}_palm_0..15`, `forearm_0..10`, emitted by the
  `rh8d_convex_pieces` macro).
- The other files in `meshes/` and `meshes/high_res/` are the previous
  meshes, no longer referenced by the xacro.

Each link frame was located in the CAD assembly by registering the previous
link mesh onto its CAD part (fit 0.16-0.19 mm for the phalanges, 0.5 mm for
the palm), so the new meshes sit where the old ones did. The finger splay
(mount rotation about the palm normal) is the CAD's. The masses are kept; the
distal, fingertip and thumb base COMs and inertia tensors are computed from
the CAD solids. The meshes and these numbers are generated by
`build_rh8d_assets.py` (kept with the STEP export, outside this package) from
the STEP file.

## Tuning knobs (current values are sim-snappy, not hardware-calibrated)

| What | Where | Value |
|---|---|---|
| Finger speed/strength | `phalanx_velocity` / `phalanx_effort`, urdf/rh8d_finger.xacro | 8 rad/s / 30 |
| Limit slack / margin | `phalanx_lower` (`rh8d` macro; Gazebo build only), `limit_margin` (nodes) | −0.05 / 0.03 |
| Tracking aggressiveness | `position_proportional_gain` (gz plugin block) | 0.3 |
| Contact friction | `mu` arg of `rh8d_link_friction`, urdf/rh8d.gazebo.xacro | 1.2 / pads 1.5 |
| Adaptive wrap sensitivity | `blocked_tolerance` / `blocked_velocity` (coupling node) | 0.12 / 0.05 |

Real-hardware calibration of velocity, wrap thresholds, and the mimic ratios
is still open. Full close currently takes ~0.4 s in sim — likely faster than
the real tendons.

## After changing any xacro

Regenerate the committed plain URDFs (used by Isaac Sim import and the
VSCode URDF visualizer, which can't evaluate the macros' Python expressions):

```bash
xacro urdf/rh8d.urdf.xacro side:=left use_ros2_control:=false > urdf/rh8d_left.urdf
xacro urdf/rh8d.urdf.xacro side:=right use_ros2_control:=false > urdf/rh8d_right.urdf
```

And run `test/validate_urdf.sh` (or `colcon test`) — it checks every
side × coupling × gazebo combination with check_urdf.

## Isaac Sim

`seed_rh8d_isaac` simulates the hand in Isaac Sim 6.x from the
`independent` model, with the fingers tendon-driven (see its README). When
embedding the hand in your own Isaac scene, the same notes apply:

- **Give `base_link` mass** (or mount the hand on a massive parent). A
  massless root is no rigid body, and `wrist_rotation_joint` then hangs off
  the world outside the articulation - no DOF, floating root.
- Use **PhysX**, not Newton (Isaac 6 may auto-switch to Newton), and turn off
  `/physics/updateToUsd` unless you need USD poses: writing them back costs
  ~1.3 ms per step, five times the hand's simulation.
- The palm is concave and dynamic, so it needs a convex decomposition; the
  default one (10 % error) fills the cup in. See `palm_decomposition` in
  `seed_rh8d_isaac/config/rh8d_isaac.yaml`. The forearm gets the same.
- **Filter the palm-forearm pair from collision.** Their convex pieces touch
  at ~0.3 rad of wrist adduction (of the 0.785 the joint allows; Gazebo's
  exact meshes clear), which jams the wrist. The joint limits are the
  wrist's range; `seed_rh8d_isaac` sets a `UsdPhysics.FilteredPairsAPI` on
  the palm.
- PhysX fixed tendons do not put one common tension on every joint, so they
  do not wrap like a tendon finger; `seed_rh8d_isaac` applies the tendon
  explicitly instead.
- The palm and forearm collisions are already split into convex pieces
  (`meshes/collision/`): give each piece a **convex hull**, not a convex
  decomposition. A hull reproduces a convex piece exactly; decomposing the
  27 pieces again made 4096 Franka + hand environments' physics 1.8x
  slower. `seed_rh8d_isaac` uses hulls for split links and decomposes a
  link only when it has a single concave mesh.
