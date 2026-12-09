"""Franka Panda + RH8D lift and reorient tasks."""
import gymnasium as gym

from . import agents

gym.register(
    id='Seed-RH8D-Lift-Franka-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DLiftEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)

gym.register(
    id='Seed-RH8D-Reorient-Franka-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DReorientEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DReorientPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)

gym.register(
    id='Seed-RH8D-Lift-Franka-Implicit-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DLiftImplicitEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DImplicitPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)

gym.register(
    id='Seed-RH8D-Reorient-Franka-Implicit-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DReorientImplicitEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DReorientImplicitPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)

gym.register(
    id='Seed-RH8D-Lift-Franka-Cartesian-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DLiftCartesianEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DCartesianPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)

gym.register(
    id='Seed-RH8D-Reorient-Franka-Cartesian-v0',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:FrankaRH8DReorientCartesianEnvCfg',
        'rsl_rl_cfg_entry_point': f'{agents.__name__}.rsl_rl_ppo_cfg:FrankaRH8DReorientCartesianPPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)
