"""RH8D in-hand reorientation: the hand alone, palm up (see env_cfg)."""
import gymnasium as gym

from . import agents

for _id, _env, _runner in (('Seed-RH8D-Reorient-Hand-Yaw-v0', 'RH8DReorientYawEnvCfg', 'RH8DReorientYawPPORunnerCfg'),
                           ('Seed-RH8D-Reorient-Hand-v0', 'RH8DReorientEnvCfg', 'RH8DReorientPPORunnerCfg')):
    gym.register(
        id=_id,
        entry_point='isaaclab.envs:ManagerBasedRLEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': f'{__name__}.env_cfg:{_env}',
            'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:{_runner}',
            'default_agent': 'rsl_rl',
        },
    )
