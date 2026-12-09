"""One RH8D on a fixed base, servos holding still, finger motors driven: how much do the servo joints move?

    uv run --extra ovphysx python wrist_disturbance.py --usd <asset.usd> [--explicit] [--hz 150] [--pattern random|close]

Reports, per servo joint, the largest deviation from its hold target and the peak speed, plus
the index finger's settled pose at motor closure 0.3 (sanity: 0.878 / 0 / 0 with either model).
"""
import argparse
import sys
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument('--usd', default='')
parser.add_argument('--explicit', action='store_true')
parser.add_argument('--hz', type=float, default=150.0)
parser.add_argument('--num_envs', type=int, default=16)
parser.add_argument('--pattern', default='random', choices=('random', 'close'))
parser.add_argument('--iters', default='', help='solver iterations "position velocity", e.g. "32 4"')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.actuators.spool import RH8DImplicitHand  # noqa: E402
from seed_rh8d_isaaclab.assets import RH8D_RIGHT_CFG, RH8D_RIGHT_IMPLICIT_CFG, rh8d_spawn_cfg  # noqa: E402

if args.explicit:
    robot_cfg = RH8D_RIGHT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot')
else:
    robot_cfg = RH8D_RIGHT_IMPLICIT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot')
    if args.usd:
        robot_cfg = robot_cfg.replace(spawn=rh8d_spawn_cfg(args.usd))


if args.iters:
    pi, vi = (int(x) for x in args.iters.split())
    robot_cfg.spawn.articulation_props.solver_position_iteration_count = pi
    robot_cfg.spawn.articulation_props.solver_velocity_iteration_count = vi


@configclass
class SceneCfg(InteractiveSceneCfg):
    # the hand is mounted with its forearm base at z = 0 and the forearm's collider reaches ~1 mm
    # below it: keep the ground clear of it (the ROS Isaac sim filters that pair instead)
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(),
                          init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.01)))
    robot = robot_cfg


sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=OvPhysxCfg(), device=args.device or 'cpu',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=args.num_envs, env_spacing=0.6)

with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    dt = sim.get_physics_dt()
    names = robot.joint_names
    if args.explicit:
        motors, hand = robot.actuators['rh8d_r_fingers'], None
    else:
        hand = motors = RH8DImplicitHand(robot, 'r_')
    servos = [names.index(f'r_{a}') for a in ('wrist_rotation_joint', 'wrist_adduction_joint',
                                               'wrist_flexion_joint', 'thumb_adduction_joint')]
    q0 = robot.data.joint_pos.torch[:, servos].clone()
    torch.manual_seed(0)

    def step(n):
        for _ in range(n):
            if hand is not None:
                hand.step(dt)
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)

    dev = torch.zeros(len(servos), device=sim.device)
    vel = torch.zeros(len(servos), device=sim.device)
    n_switch = int(round(0.3 / dt))
    for k in range(int(round(3.0 / dt))):
        if k % n_switch == 0:
            if args.pattern == 'random':
                motors.motor_target[:] = torch.rand_like(motors.motor_target)
            else:
                motors.motor_target[:] = 1.0 if (k // n_switch) % 2 == 0 else 0.0
        step(1)
        dev = torch.maximum(dev, (robot.data.joint_pos.torch[:, servos] - q0).abs().max(0).values)
        vel = torch.maximum(vel, robot.data.joint_vel.torch[:, servos].abs().max(0).values)
    # sanity: the index alone at closure 0.3, settled
    motors.motor_target[:] = 0.0
    step(int(round(1.0 / dt)))
    motors.motor_target[:, 1] = 0.3
    step(int(round(1.5 / dt)))
    idx = [robot.data.joint_pos.torch[0, names.index(f'r_index_{s}_joint')].item() for s in ('proximal', 'medial', 'distal')]
    # stall: index closed fully against its stops; tendon stretch = spool angle - finger take-up
    stretch_txt = ''
    if hand is not None:
        motors.motor_target[:, 1] = 1.0
        step(int(round(1.5 / dt)))
        L = hand.takeup()[0, hand.geo.fingers.index('index')].item()
        s_ang = robot.data.joint_pos.torch[0, hand.spool_ids[1]].item()
        tension = hand.motor_load[0, 1].item()
        stretch = s_ang - L
        stretch_txt = (f'; stall: spool {s_ang:.4f} take-up {L:.4f} stretch {stretch * 1000:.2f} mrad tension '
                       f'{tension:.3f} N m -> tendon k_eff {tension / max(stretch, 1e-9):.1f} N m/rad')
    tag = 'explicit' if args.explicit else (args.usd.rsplit('/', 1)[-1] if args.usd else 'implicit (package asset)')
    tag += f' iters {args.iters or "8 0"}'
    print(f'RESULT {tag} @ {1 / dt:.0f} Hz: servo deviation [rot add flex thumb_add] '
          f'{[round(v, 3) for v in dev.tolist()]} rad, peak speed {[round(v, 2) for v in vel.tolist()]} rad/s; '
          f'index @0.3 {[round(v, 3) for v in idx]}{stretch_txt}; finite {bool(torch.isfinite(robot.data.joint_pos.torch).all())}',
          flush=True)
sys.exit(0)
