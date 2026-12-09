# seed_rh8d_policy

Runs RH8D manipulation policies trained in Isaac Lab
([`isaaclab/seed_rh8d_isaaclab`](../../isaaclab/seed_rh8d_isaaclab)) on a real
or simulated arm + RH8D. No Isaac Lab on the robot PC: numpy, PyTorch (CPU) and
ROS 2.

## Flow

1. **Train** in Isaac Lab, e.g. the Franka example:
   `isaaclab train --rl_library rsl_rl --task Seed-RH8D-Lift-Franka-v0`
2. **Export** (on the training machine):
   `python isaaclab/seed_rh8d_isaaclab/scripts/export_deploy.py --checkpoint <run>/model_N.pt`
   writes `<run>/deploy/policy.pt` and `deploy.json`, and checks that this
   package's observation builder reproduces the training observation from
   real-world signals (it must print `PASS`).
3. **Run** on the robot:
   ```bash
   pip install torch            # CPU build is enough
   ros2 launch seed_rh8d_policy policy_runner.launch.py deploy_dir:=<run>/deploy params:=<your yaml>
   ros2 service call /rh8d_policy_runner/enable std_srvs/srv/SetBool "{data: true}"
   ```
   The node starts **disabled**: it evaluates the policy at its rate (50 Hz
   for the example) and logs, but sends nothing until enabled.

## What the node needs

| Input | Topic (parameter) | Type |
| --- | --- | --- |
| arm joints | `arm_joint_states` | `sensor_msgs/JointState` with the deploy.json arm joint names |
| hand motor positions | `motor_states` (hand namespace) | `sensor_msgs/JointState`, aligned units (seed_hand_driver `aligned_interface`, or either simulation) |
| hand motor currents | `R_Joints` / `L_Joints` | `seed_hand_msgs/AllJoints`, mA |
| fingertip forces | `/rh8d/<side>/fingertip/<finger>/wrench` | `geometry_msgs/WrenchStamped`, mN, fingertip frames (`sensor_wrench_adapter`) |
| object pose | `object_pose` | `geometry_msgs/PoseStamped`, from your pose estimator; any frame tf2 can bring into `root_frame` |
| target pose | `target_pose` (optional) | `geometry_msgs/PoseStamped`; else `target_position` |

| Output (while enabled) | Topic | Type |
| --- | --- | --- |
| arm | `arm_command` | `std_msgs/Float64MultiArray` (forward position controller) or `trajectory_msgs/JointTrajectory` (`arm_command_type`) |
| hand | `motor_commands` (hand namespace) | `sensor_msgs/JointState`, aligned units |

The hand's interfaces are the ones the real hand, the Gazebo and the Isaac
simulations share, so the same runner drives all three.

## Safety

- Commands stop when any input is older than `stale_timeout` (0.2 s).
- The arm action is clipped to ±`arm_clip` (1.0 = 0.1 rad per 20 ms step for
  the example); in training it is unbounded.
- On enable, the observation history restarts from the present state and the
  hand command starts from the hand's present position.
- Test with the arm's controller in a safe mode first; a policy that has only
  seen simulation will meet differences (motor current offsets, sensor noise,
  latency) - see the integration guide's sim-to-real notes.

## Files

- `seed_rh8d_policy/deploy.py` - observation builder and action mapper (numpy;
  `test/test_deploy.py`)
- `seed_rh8d_policy/policy_runner.py` - the node
- `config/franka_rh8d.yaml` - parameters for the Franka example
