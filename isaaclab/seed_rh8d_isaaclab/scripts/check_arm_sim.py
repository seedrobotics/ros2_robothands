"""An arm + RH8D articulation on the GPU: both actuated, the hand rigidly on the flange.

    cd <IsaacLab> && uv run --extra ovphysx python <this> [--num_envs 16]          # the Franka example
    ... <this> --usd <dir>/ur10_rh8d_right.usd --arm_joints "shoulder_.*,elbow_joint,wrist_.*" \\
        --flange wrist_3_link --home "0 -1.2 1.6 -1.97 -1.57 0" --stiffness 800 --damping 80

For an asset from scripts/build_assets.py --arm-urdf: checks that every hand
joint is there and bound to the hand's actuator groups next to the arm's; the
arm holds its start pose with the hand's weight on it and reaches a commanded
pose while the hand closes; the hand stays rigidly on the flange body (its
forearm fixed in the flange frame) throughout; the hand opens again; all
environments agree and stay finite.
"""
import argparse
import sys
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--num_envs', type=int, default=16)
parser.add_argument('--usd', default='', help='arm + hand USD; default: the Franka example')
parser.add_argument('--arm_joints', default='panda_joint[1-7]', help='comma-separated joint regexes')
parser.add_argument('--flange', default='panda_link7', help='arm body the hand is fixed to')
parser.add_argument('--home', default='', help='arm start pose, rad (space-separated, arm joint order)')
parser.add_argument('--stiffness', type=float, default=400.0)
parser.add_argument('--damping', type=float, default=80.0)
parser.add_argument('--effort', type=float, default=87.0)
parser.add_argument('--prefix', default='r_')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.assets.articulation import ArticulationCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402
from isaaclab.utils.math import quat_apply_inverse  # noqa: E402

from seed_rh8d_isaaclab.assets import FRANKA_RH8D_RIGHT_CFG, PHYSICS_HZ, rh8d_actuators, rh8d_spawn_cfg  # noqa: E402

P = args.prefix
arm_exprs = [e.strip() for e in args.arm_joints.split(',')]
if args.usd:
    robot_cfg = ArticulationCfg(
        prim_path='{ENV_REGEX_NS}/Robot',
        spawn=rh8d_spawn_cfg(args.usd),
        init_state=ArticulationCfg.InitialStateCfg(joint_pos={'.*': 0.0}),
        actuators={'arm': ImplicitActuatorCfg(joint_names_expr=arm_exprs, stiffness=args.stiffness,
                                              damping=args.damping, joint_effort_limit=args.effort),
                   **rh8d_actuators(P)},
        soft_joint_pos_limit_factor=1.0,
    )
else:
    robot_cfg = FRANKA_RH8D_RIGHT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot')


@configclass
class SceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg())
    robot = robot_cfg


sim_cfg = sim_utils.SimulationCfg(dt=1.0 / PHYSICS_HZ, physics=OvPhysxCfg(), device=args.device or 'cuda:0',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=args.num_envs, env_spacing=3.0)
failures = []


def check(ok, msg):
    print(('  PASS  ' if ok else '  FAIL  ') + msg, flush=True)
    if not ok:
        failures.append(msg)


with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    dt = sim.get_physics_dt()
    names = robot.joint_names
    arm, _ = robot.find_joints(arm_exprs, preserve_order=True)
    arm = list(arm)
    hand = [i for i, n in enumerate(names) if n.startswith(P)]
    groups = list(robot.actuators.keys())
    print(f'{args.num_envs} robots at {1.0 / dt:.0f} Hz; arm {[names[i] for i in arm]}; '
          f'{len(hand)} hand joints; groups {groups}', flush=True)
    check(len(hand) == 19, f'all 19 hand joints ({len(hand)})')
    fingers = robot.actuators[f'rh8d_{P}fingers']
    check(len(fingers.joint_names) == 15, 'tendon actuator bound to the 15 phalanx joints')
    check(len(robot.actuators[f'rh8d_{P}servos'].joint_names) == 4, 'servo actuator bound to the 4 direct axes')

    def step(n=1):
        for _ in range(n):
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)

    i_fl, i_fa = robot.body_names.index(args.flange), robot.body_names.index(f'{P}forearm')

    def mount():
        """The hand's forearm in the flange frame (constant if rigidly mounted)."""
        p = robot.data.body_pos_w.torch
        return quat_apply_inverse(robot.data.body_quat_w.torch[:, i_fl], p[:, i_fa] - p[:, i_fl])

    def set_arm(q):
        tgt = robot.data.joint_pos_target.torch.clone()
        tgt[:, arm] = q
        robot.set_joint_position_target_index(target=tgt)

    start = robot.data.default_joint_pos.torch.clone()
    if args.home:
        start[:, arm] = torch.tensor([float(v) for v in args.home.split()], device=sim.device)
    # a bare scene does not write the start pose (an Isaac Lab env's reset event does)
    robot.write_joint_position_to_sim_index(position=start)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(start))
    q_home = start[:, arm].clone()
    set_arm(q_home)
    step(int(1.0 / dt))
    q = robot.data.joint_pos.torch
    check(bool(torch.isfinite(q).all()), 'finite after 1 s')
    drift = (q[:, arm] - q_home).abs().max().item()
    check(drift < 0.02, f'arm holds its start pose with the hand on it ({drift:.4f} rad)')
    m0 = mount()
    print(f'         hand forearm in the {args.flange} frame: {[round(v, 4) for v in m0[0].tolist()]} m', flush=True)

    delta = torch.tensor([0.4, 0.2, 0.0, 0.3, 0.0, -0.2, 0.5][:len(arm)] + [0.0] * max(0, len(arm) - 7),
                         device=sim.device)
    q_goal = q_home + delta
    set_arm(q_goal)
    fingers.motor_target[:] = 1.0
    step(int(2.0 / dt))
    q = robot.data.joint_pos.torch
    check(bool(torch.isfinite(q).all()), 'finite while moving and closing')
    err = (q[:, arm] - q_goal).abs().max().item()
    check(err < 0.03, f'arm reaches the commanded pose ({err:.4f} rad)')
    if err >= 0.03:
        per = (q[:, arm] - q_goal).abs().max(0).values.tolist()
        z = (robot.data.body_pos_w.torch[..., 2]).min(0).values
        low = sorted(zip(z.tolist(), robot.body_names))[:3]
        print(f'         per-joint error {[round(v, 3) for v in per]}; lowest bodies (z, m) '
              f'{[(n, round(v, 3)) for v, n in low]}', flush=True)
    slip = (mount() - m0).norm(dim=-1).max().item()
    check(slip < 1e-3, f'hand rigidly on {args.flange} while the arm moved ({slip * 1000:.3f} mm)')
    flex = q[:, [names.index(f'{P}index_{s}_joint') for s in ('proximal', 'medial', 'distal')]].mean(0).tolist()
    # closed = the tendon taken up, not one joint's angle: in a fist the fingertip meets the palm
    # and its neighbours, and where it ends depends on the collision geometry
    closure = (flex[0] + 0.65 * flex[1] + 0.4 * flex[2]) / (1.54 + 0.65 * 1.54 + 0.4 * 0.97)
    check(closure > 0.9, f'index closed while the arm moved (tendon closure {closure:.3f}; '
                         f'{[round(v, 3) for v in flex]} rad)')
    spread = q.std(0).max().item()
    check(spread < 1e-2, f'all {args.num_envs} robots agree (spread {spread:.5f} rad)')

    set_arm(q_home)
    fingers.motor_target[:] = 0.0
    step(int(2.0 / dt))
    q = robot.data.joint_pos.torch
    opened = q[:, [names.index(n) for n in fingers.joint_names]].abs().max().item()
    check(opened < 0.05, f'hand opens again ({opened:.3f} rad)')
    back = (q[:, arm] - q_home).abs().max().item()
    check(back < 0.03, f'arm back home ({back:.4f} rad)')
    print('ALL CHECKS PASSED' if not failures else f'{len(failures)} FAILURE(S)', flush=True)
sys.exit(1 if failures else 0)
