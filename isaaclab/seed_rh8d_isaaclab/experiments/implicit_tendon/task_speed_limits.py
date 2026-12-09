"""Random actions in a lift task: which joints exceed 1.5x their soft velocity limit (the abnormal_robot test)."""
import argparse
import sys
from isaaclab.app import add_launcher_args, launch_simulation
parser = argparse.ArgumentParser()
parser.add_argument('--task', required=True)
parser.add_argument('--num_envs', type=int, default=64)
parser.add_argument('--steps', type=int, default=200)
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
    lim = robot.data.soft_joint_vel_limits.torch
    worst = torch.zeros(len(names), device=env.device)
    count = torch.zeros(len(names), device=env.device)
    A = env.action_manager.total_action_dim
    for k in range(args.steps):
        env.step(torch.randn(env.num_envs, A, device=env.device))
        r = robot.data.joint_vel.torch.abs() / lim
        worst = torch.maximum(worst, r.max(0).values)
        count += (r > 1.5).float().sum(0)
    tag = 'implicit' if 'Implicit' in args.task else 'explicit'
    order = torch.argsort(worst, descending=True)[:8]
    print(f'{tag}: joints closest to / over 1.5x their speed limit ({args.steps} steps x {args.num_envs} envs):', flush=True)
    for i in order.tolist():
        print(f'  {names[i]:28s} limit {lim[0, i]:6.2f} rad/s  worst {worst[i]:5.2f}x  steps over 1.5x: {int(count[i])}', flush=True)
sys.exit(0)
