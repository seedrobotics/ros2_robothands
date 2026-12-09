"""Only the 4 flexion motors move randomly; arm and direct axes hold. How far are the servo joints pushed?"""
import argparse
import sys
from isaaclab.app import add_launcher_args, launch_simulation
parser = argparse.ArgumentParser()
parser.add_argument('--task', required=True)
parser.add_argument('--num_envs', type=int, default=32)
add_launcher_args(parser)
args = parser.parse_args()
sys.argv = sys.argv[:1]
import seed_rh8d_isaaclab.tasks  # noqa: F401
from isaaclab_tasks.utils import resolve_task_config
cfg, _ = resolve_task_config(args.task, 'rsl_rl_cfg_entry_point')
cfg.scene.num_envs = args.num_envs
cfg.events.conditional_reset.params['buffer_size_per_group'] = 8
cfg.events.conditional_reset.params['oversample_factor'] = 1.0
cfg.events.conditional_reset.params['diversity_feature'] = None
with launch_simulation(cfg, args):
    import gymnasium as gym
    import torch
    torch.manual_seed(0)
    env = gym.make(args.task, cfg=cfg).unwrapped
    env.reset()
    robot = env.scene['robot']
    names = robot.joint_names
    servos = [names.index(f'r_{a}') for a in ('wrist_rotation_joint', 'wrist_adduction_joint', 'wrist_flexion_joint', 'thumb_adduction_joint')]
    q0 = robot.data.joint_pos.torch[:, servos].clone()
    A = env.action_manager.total_action_dim
    dev = torch.zeros(len(servos), device=env.device)
    vel = torch.zeros(len(servos), device=env.device)
    for k in range(150):
        a = torch.zeros(env.num_envs, A, device=env.device)
        a[:, 11:15] = torch.randn(env.num_envs, 4, device=env.device) * 1.5   # flexion motors only
        env.step(a)
        q = robot.data.joint_pos.torch[:, servos]
        dev = torch.maximum(dev, (q - q0).abs().max(0).values)
        vel = torch.maximum(vel, robot.data.joint_vel.torch[:, servos].abs().max(0).values)
    tag = 'implicit' if 'Implicit' in args.task else 'explicit'
    for j, i in enumerate(servos):
        print(f'{tag}: {names[i]:24s} pushed up to {dev[j]:.3f} rad off its hold target, peak speed {vel[j]:.2f} rad/s', flush=True)
sys.exit(0)
