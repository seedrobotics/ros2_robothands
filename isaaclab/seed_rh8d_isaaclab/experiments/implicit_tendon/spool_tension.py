"""What stiffness does PhysX actually give the spool drive? And how much tension reaches the finger?

1) tendons disabled: spool target 1.0 rad, a known feedforward torque on the spool joint ->
   deflection -> the drive's real stiffness (Isaac Lab estimates the motor load with k = 20).
2) tendons enabled, index motor at 0.8 (medial mid-travel, no contact): the medial joint's
   equilibrium gives the tendon tension, compared with the estimated motor load.
"""
import argparse
import sys
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser()
parser.add_argument('--usd', default='')
parser.add_argument('--hz', type=float, default=150.0)
parser.add_argument('--load', type=float, default=0.1)
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.actuators.spool import RH8DImplicitHand  # noqa: E402
from seed_rh8d_isaaclab.assets import RH8D_RIGHT_IMPLICIT_CFG, rh8d_spawn_cfg  # noqa: E402
from seed_rh8d_isaaclab.params import MODEL  # noqa: E402

robot_cfg = RH8D_RIGHT_IMPLICIT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot')
if args.usd:
    it = robot_cfg.spawn.articulation_props
    robot_cfg = robot_cfg.replace(spawn=rh8d_spawn_cfg(args.usd))
    robot_cfg.spawn.articulation_props = it
    robot_cfg.spawn.collision_props = sim_utils.CollisionPropertiesCfg(collision_enabled=False)


@configclass
class SceneCfg(InteractiveSceneCfg):
    # the hand is mounted with its forearm base at z = 0 and the forearm's collider reaches ~1 mm
    # below it: keep the ground clear of it (the ROS Isaac sim filters that pair instead)
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(),
                          init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.01)))
    robot = robot_cfg


sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=OvPhysxCfg(), device=args.device or 'cpu',
                                  use_newton_actuators=False, gravity=(0.0, 0.0, 0.0))
scene_cfg = SceneCfg(num_envs=1, env_spacing=0.6)

with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    dt = sim.get_physics_dt()
    names = robot.joint_names
    hand = RH8DImplicitHand(robot, 'r_')
    si = hand.spool_ids[1]                 # index spool
    print('Isaac Lab spool stiffness', robot.data.joint_stiffness.torch[0, hand.spool_ids].tolist(),
          'damping', robot.data.joint_damping.torch[0, hand.spool_ids].tolist(), flush=True)

    def run(seconds, effort=None):
        for _ in range(int(round(seconds / dt))):
            hand.step(dt)
            if effort is not None:
                e = torch.zeros(1, len(names), device=sim.device)
                e[0, si] = effort
                robot.set_joint_effort_target_index(target=e)
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)

    travel = hand.geo.travel[0, 1].item() if hand.geo.travel.dim() == 2 else hand.geo.travel[1].item()
    hand.motor_target[:, 1] = 0.8
    hand.motor_position[:, 1] = 0.0
    run(3.0)
    q = robot.data.joint_pos.torch[0]
    s = q[si].item()
    r = hand.motor_position[0, 1].item() * travel
    pm = [q[names.index(f'r_index_{x}_joint')].item() for x in ('proximal', 'medial', 'distal')]
    est = hand.motor_load[0, 1].item()
    if args.usd:   # tendons off: the spool alone, then with a known torque
        run(1.0, effort=-args.load)
        s2 = robot.data.joint_pos.torch[0, si].item()
        print(f'RESULT tendons off: spool at {s:.4f} (target {r:.4f}); with {-args.load} N m feedforward -> '
              f'{s2:.4f}: PhysX drive stiffness {args.load / max(s - s2, 1e-9):.2f} N m/rad', flush=True)
    else:
        sp = MODEL['springs']['fingers']
        g = MODEL['tendon']['gearing']
        T_med = (sp['preload'][1] + sp['stiffness'][1] * pm[1]) / g[1]
        L = hand.takeup()[0, hand.geo.fingers.index('index')].item()
        print(f'RESULT motor 0.8: index {[round(v, 3) for v in pm]}; spool {s:.4f}, target {r:.4f}, take-up {L:.4f}; '
              f'tension from the medial spring {T_med:.4f} N m, Isaac Lab motor-load estimate {est:.4f} N m '
              f'(k (r - s) = {20 * (r - s):.4f})', flush=True)
sys.exit(0)
