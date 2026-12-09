"""PPO (rsl_rl) for the RH8D in-hand reorientation tasks: an asymmetric actor-critic.

The actor gets only what a real setup measures (group policy); the critic also the hand's and the
object's full state (group critic). Exploration as the Franka tasks' (noise capped at its start
value), with the reorient template's long horizon (gamma 0.998).
"""
from isaaclab.utils import configclass, replace

from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg

from ...franka_lift.agents.rsl_rl_ppo_cfg import ALGORITHM, EXPLORATION_STD_RANGE


@configclass
class RH8DReorientYawPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 10000
    save_interval = 250
    experiment_name = 'reorient_rh8d_hand_yaw'
    obs_groups = {'actor': ['policy'], 'critic': ['policy', 'critic']}
    actor = RslRlMLPModelCfg(
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0, std_range=EXPLORATION_STD_RANGE),
        obs_normalization=True, hidden_dims=[512, 256, 128], activation='elu')
    critic = RslRlMLPModelCfg(obs_normalization=True, hidden_dims=[512, 256, 128], activation='elu')
    algorithm = replace(ALGORITHM, gamma=0.998)


@configclass
class RH8DReorientPPORunnerCfg(RH8DReorientYawPPORunnerCfg):
    experiment_name = 'reorient_rh8d_hand'
