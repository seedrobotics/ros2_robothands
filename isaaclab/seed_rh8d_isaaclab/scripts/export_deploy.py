"""Export a trained RH8D policy for the ROS 2 runner (seed_rh8d_policy).

    cd <IsaacLab> && uv run --extra rsl-rl --extra ovphysx python <this> \\
        [--task Seed-RH8D-Lift-Franka-v0] [--checkpoint logs/rsl_rl/<exp>/<run>/model_N.pt] [--out DIR]

Writes to DIR (default: <run>/deploy):

  policy.pt     the actor as TorchScript (observation normalization included)
  deploy.json   the actor's observation layout (groups, terms, sizes,
                history, clipping) and its action terms, read from the
                environment the policy was trained in

Then checks the export: runs the policy in the environment and feeds
seed_rh8d_policy's ObservationBuilder the real-world signals (hand motor
positions in aligned units, currents in mA, fingertip forces in mN, poses in
the robot's root frame) - its observation must equal the environment's, and
the TorchScript policy must give the environment policy's actions. The
runner on the robot then sees what the policy saw in training.
"""
import argparse
import glob
import json
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--task', default='Seed-RH8D-Lift-Franka-v0')
parser.add_argument('--checkpoint', default='', help='model_N.pt; default: the latest run of the task')
parser.add_argument('--out', default='', help='output directory; default <run>/deploy')
parser.add_argument('--num_envs', type=int, default=8)
parser.add_argument('--steps', type=int, default=200, help='steps of the observation check')
add_launcher_args(parser)
args = parser.parse_args()

HERE = os.path.dirname(os.path.abspath(__file__))
RUNNER_PKG = os.path.join(HERE, '..', '..', '..', 'src', 'seed_rh8d_policy')
sys.path.insert(0, os.path.abspath(RUNNER_PKG))
from seed_rh8d_policy.deploy import Deployment, ObservationBuilder, Signals  # noqa: E402

from isaaclab_tasks.utils import resolve_task_config  # noqa: E402

import seed_rh8d_isaaclab.tasks  # noqa: E402,F401  (registers the tasks; the isaaclab CLI does this itself)

sys.argv = sys.argv[:1]               # Hydra (inside resolve_task_config) parses argv itself
env_cfg, agent_cfg = resolve_task_config(args.task, 'rsl_rl_cfg_entry_point', play_mode=True)
env_cfg.scene.num_envs = args.num_envs

ckpt = args.checkpoint
if not ckpt:
    runs = sorted(glob.glob(os.path.join('logs', 'rsl_rl', agent_cfg.experiment_name, '*')))
    models = sorted(glob.glob(os.path.join(runs[-1], 'model_*.pt')),
                    key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])) if runs else []
    if not models:
        raise SystemExit(f'no checkpoint under logs/rsl_rl/{agent_cfg.experiment_name}; pass --checkpoint')
    ckpt = models[-1]
ckpt = os.path.abspath(ckpt)
out = os.path.abspath(args.out or os.path.join(os.path.dirname(ckpt), 'deploy'))
os.makedirs(out, exist_ok=True)

with launch_simulation(env_cfg, args):
    import gymnasium as gym
    import numpy as np
    import torch

    from isaaclab_rl.entrypoints.backends.runner_rsl_rl import create_rsl_rl_runner, wrap_rsl_rl_env

    from isaaclab_tasks.core.lift import mdp as lift_mdp

    from seed_rh8d_isaaclab import mdp as rh8d_mdp
    from seed_rh8d_isaaclab.assets.rh8d import HAND

    env = wrap_rsl_rl_env(gym.make(args.task, cfg=env_cfg), agent_cfg)
    task = env.unwrapped
    runner = create_rsl_rl_runner(env, agent_cfg, inference=True)
    runner.load(ckpt, map_location=task.device)
    policy = runner.get_inference_policy(device=task.device)
    runner.export_policy_to_jit(path=out, filename='policy.pt')
    jit = torch.jit.load(os.path.join(out, 'policy.pt'), map_location='cpu').eval()

    # ── deploy.json from the environment's managers ───────────────────────
    om, am = task.observation_manager, task.action_manager
    actor_groups = agent_cfg.obs_groups['actor']
    groups = []
    for g in actor_groups:
        terms = []
        for name, cfg, dims in zip(om.active_terms[g], om._group_obs_term_cfgs[g], om.group_obs_term_dim[g]):
            h = int(cfg.history_length or 0)
            dim = int(np.prod(dims)) // max(1, h) if cfg.flatten_history_dim else int(np.prod(dims[1:]))
            terms.append({'name': name, 'dim': dim, 'history': h,
                          'newest_first': bool(getattr(cfg, 'history_newest_first', False)),
                          'clip': list(cfg.clip) if cfg.clip is not None else None,
                          'scale': (cfg.scale if isinstance(cfg.scale, (int, float)) else
                                    (list(cfg.scale) if cfg.scale is not None else None))})
        groups.append({'name': g, 'time_major': bool(om._group_obs_time_major.get(g, False)), 'terms': terms})

    actions = []
    for name, term in am._terms.items():
        if isinstance(term, rh8d_mdp.RH8DHandAction):
            c = term.cfg
            actions.append({'name': name, 'kind': 'rh8d_hand', 'dim': term.action_dim, 'prefix': c.prefix,
                            'relative': c.relative, 'relative_scale': c.relative_scale, 'smoothing': c.smoothing})
        elif type(term).__name__ == 'RelativeJointPositionAction':
            scale = term._scale
            if isinstance(scale, torch.Tensor):
                if not torch.allclose(scale, scale.flatten()[0]):
                    raise SystemExit(f'action {name}: per-joint scales are not supported by the runner')
                scale = float(scale.flatten()[0])
            actions.append({'name': name, 'kind': 'relative_joint_position', 'dim': term.action_dim,
                            'joints': list(term._joint_names), 'scale': float(scale)})
        else:
            raise SystemExit(f'action term {name} ({type(term).__name__}) has no runner counterpart')

    robot = task.scene['robot']
    hand_term = next(t for t in am._terms.values() if isinstance(t, rh8d_mdp.RH8DHandAction))
    prefix = hand_term.cfg.prefix
    deploy = {
        'task': args.task, 'checkpoint': ckpt, 'policy_dt': float(task.step_dt),
        'root_frame': robot.body_names[0],
        'actor_groups': groups,
        'obs_dim': int(sum(t['dim'] * max(1, t['history']) for g in groups for t in g['terms'])),
        'actions': actions,
        'hand': {'side': 'right' if prefix.startswith('r') else 'left', 'prefix': prefix,
                 'motor_axes': list(HAND['motor_axes']), 'passthrough': HAND['passthrough'],
                 'fingers': list(HAND['fingers'])},
    }
    with open(os.path.join(out, 'deploy.json'), 'w') as f:
        json.dump(deploy, f, indent=2)
    print(f'wrote {out}/policy.pt and deploy.json: {deploy["obs_dim"]} observations, '
          f'{sum(a["dim"] for a in actions)} actions at {1 / task.step_dt:.0f} Hz', flush=True)

    # ── check: the runner's observation from real-world signals ──────────
    dep = Deployment(deploy)
    builder = ObservationBuilder(dep)
    arm_ids = [robot.joint_names.index(j) for j in dep.arm_joints()]
    from seed_rh8d_isaaclab.mdp.hand import rh8d_motors
    fingers = rh8d_motors(task, robot, prefix)          # either tendon model
    hand_cache = rh8d_mdp.observations._hand(task, rh8d_mdp.observations.SceneEntityCfg('robot'), prefix)[2]
    pad_sensors = next(t for g in om._group_obs_term_cfgs.values() for t in g
                       if t.func is rh8d_mdp.fingertip_forces).params['sensor_names']

    def signals(i=0):
        """What a real setup would report for environment i."""
        s = Signals()
        s.object_pos = rh8d_mdp.object_pos_b(task)[i].cpu().numpy()
        s.object_quat = lift_mdp.object_quat_b(task)[i].cpu().numpy()
        s.target_pose = task.command_manager.get_command('object_pose')[i].cpu().numpy()
        s.arm_q = robot.data.joint_pos.torch[i, arm_ids].cpu().numpy()
        s.arm_qd = robot.data.joint_vel.torch[i, arm_ids].cpu().numpy()
        c = hand_cache
        aligned = np.zeros(8)
        aligned[c['direct']] = robot.data.joint_pos.torch[i, c['ids']].cpu().numpy()
        aligned[c['flex']] = fingers.motor_position[i, c['motor']].cpu().numpy()
        s.hand_motor_pos = aligned
        s.hand_motor_current_mA = rh8d_mdp.hand_motor_currents(task, prefix)[i].cpu().numpy() * 1000.0
        s.fingertip_force_mN = rh8d_mdp.fingertip_forces(task, pad_sensors)[i].cpu().numpy().reshape(5, 3) * 1000.0
        return s

    def actor_vec(obs, i=0):
        return torch.cat([obs[g][i] for g in actor_groups]).cpu().numpy()

    obs = env.get_observations()
    builder.reset()
    worst_obs, worst_act, compared = 0.0, 0.0, 0
    for k in range(args.steps):
        with torch.no_grad():
            actions_now = policy(obs)
        # the runner's view of the same state: signals in, observation and action out
        builder.last_action = task.action_manager.action[0].cpu().numpy()
        mine = builder.build(signals())
        worst_obs = max(worst_obs, float(np.abs(mine - actor_vec(obs)).max()))
        with torch.no_grad():
            a_jit = jit(torch.from_numpy(mine)[None])[0].numpy()
        worst_act = max(worst_act, float(np.abs(a_jit - actions_now[0].cpu().numpy()).max()))
        compared += 1
        obs, _, dones, _ = env.step(actions_now)
        if bool(dones[0]):                 # environment 0 started a new episode: so does the runner
            builder.reset()
    ok = worst_obs < 1e-4 and worst_act < 1e-3
    print(f'{"PASS" if ok else "FAIL"}  runner observation over {compared} steps: worst difference '
          f'{worst_obs:.2e}; TorchScript actions on it vs the training policy: {worst_act:.2e}', flush=True)
    env.close()
sys.exit(0 if ok else 1)
