"""Throughput of the two tendon models: many right hands on the GPU, random motor commands.

    cd <IsaacLab> && uv run --extra ovphysx python <this> --model explicit|implicit [--hz 500] [--num_envs 1024]

Prints physics steps per second and simulated hand-seconds per wall-clock second - the
number that sets training speed, since a policy step needs 1/policy_rate of simulated time
whatever the physics rate. The explicit model below PHYSICS_HZ uses its TENDON_240HZ overrides.
"""
import argparse
import sys
import time
from types import SimpleNamespace

from isaaclab_ov.physics import OvPhysxCfg

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--model', choices=('explicit', 'implicit'), required=True)
parser.add_argument('--hz', type=float, default=250.0)
parser.add_argument('--num_envs', type=int, default=1024)
parser.add_argument('--seconds', type=float, default=2.0, help='simulated seconds to time')
parser.add_argument('--usd', default='', help='diagnostic: another explicit-hand asset (e.g. older meshes)')
add_launcher_args(parser)
args = parser.parse_args()

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import AssetBaseCfg  # noqa: E402
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402

from seed_rh8d_isaaclab.actuators.spool import RH8DImplicitHand  # noqa: E402
from seed_rh8d_isaaclab.assets import (PHYSICS_HZ, RH8D_RIGHT_CFG, RH8D_RIGHT_IMPLICIT_CFG, TENDON_240HZ,  # noqa: E402
                                       rh8d_actuators, rh8d_spawn_cfg)

if args.model == 'explicit':
    robot_cfg = RH8D_RIGHT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot',
                                       actuators=rh8d_actuators('r_', **(TENDON_240HZ if args.hz < PHYSICS_HZ else {})))
    if args.usd:
        robot_cfg = robot_cfg.replace(spawn=rh8d_spawn_cfg(args.usd))
else:
    robot_cfg = RH8D_RIGHT_IMPLICIT_CFG.replace(prim_path='{ENV_REGEX_NS}/Robot')


@configclass
class SceneCfg(InteractiveSceneCfg):
    # the hand is mounted with its forearm base at z = 0 and the forearm's collider reaches ~1 mm
    # below it: keep the ground clear of it (the ROS Isaac sim filters that pair instead)
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(),
                          init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.01)))
    robot = robot_cfg


# PhysX preallocates GPU buffers sized for huge scenes (640 MB of contact pairs alone); a few
# hundred to a few thousand hands need a fraction - and it must fit next to a training run
physics = OvPhysxCfg(gpu_max_rigid_contact_count=2**20, gpu_max_rigid_patch_count=2**16,
                     gpu_found_lost_pairs_capacity=2**20, gpu_found_lost_aggregate_pairs_capacity=2**22,
                     gpu_total_aggregate_pairs_capacity=2**20, gpu_collision_stack_size=2**25)
sim_cfg = sim_utils.SimulationCfg(dt=1.0 / args.hz, physics=physics, device=args.device or 'cuda:0',
                                  use_newton_actuators=False)
scene_cfg = SceneCfg(num_envs=args.num_envs, env_spacing=0.6)

with launch_simulation(SimpleNamespace(sim=sim_cfg, scene=scene_cfg), args):
    sim = SimulationContext(sim_cfg)
    scene = InteractiveScene(scene_cfg)
    sim.reset()
    robot = scene['robot']
    dt = sim.get_physics_dt()
    if args.model == 'explicit':
        motors = robot.actuators['rh8d_r_fingers']
        hand = None
    else:
        hand = RH8DImplicitHand(robot, 'r_')
        motors = hand

    def run(seconds):
        n = int(round(seconds / dt))
        for k in range(n):
            if k % int(round(0.5 / dt)) == 0:
                motors.motor_target[:] = torch.rand_like(motors.motor_target)
            if hand is not None:
                hand.step(dt)
            scene.write_data_to_sim()
            sim.step()
            scene.update(dt)
        return n

    run(0.2)                                       # warm up (kernels, buffers)
    if torch.cuda.is_available() and str(sim.device).startswith("cuda"):
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    n = run(args.seconds)
    if torch.cuda.is_available() and str(sim.device).startswith("cuda"):
        torch.cuda.synchronize()
    wall = time.perf_counter() - t0
    finite = bool(torch.isfinite(robot.data.joint_pos.torch).all())
    print(f'BENCH {args.model:8s} {1 / dt:4.0f} Hz, {args.num_envs} hands: {n / wall:6.0f} physics steps/s, '
          f'{args.seconds * args.num_envs / wall:7.0f} hand-seconds/s, {wall / n * 1000:.2f} ms/step, finite {finite}',
          flush=True)
sys.exit(0)
