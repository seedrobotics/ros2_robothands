"""PPO (rsl_rl) for the Franka + RH8D tasks: an asymmetric actor-critic.

The actor gets only what a real setup measures (observation groups policy and
proprio), so the trained policy deploys as is; the critic also gets the
object point cloud and the privileged hand state.
"""
from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


# Exploration, from the runs of 2026-12-07/08: with entropy_coef 0.005 and no bound the
# action noise kept growing (std 0.86 -> 1.45), fastest on the finger motors, where the
# clipped hand action and the speed-limited motors make noise cheap. Lower bonuses (0.002,
# 0.001) let it collapse within ~100 iterations (0.82 -> 0.47) - the action penalty outweighs
# them while rewards are still rare - before the first chance contacts could teach a grasp.
# So: the template's bonus, and the noise capped at its start value instead.
EXPLORATION_STD_RANGE = (0.05, 1.0)
EXPLORATION_ENTROPY = 0.005

ALGORITHM = RslRlPpoAlgorithmCfg(
    value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=EXPLORATION_ENTROPY,
    num_learning_epochs=5, num_mini_batches=4, learning_rate=1.0e-3, schedule='adaptive',
    gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0)


@configclass
class FrankaRH8DPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 32
    max_iterations = 15000
    save_interval = 250
    experiment_name = 'lift_franka_rh8d'
    obs_groups = {'actor': ['policy', 'proprio'], 'critic': ['policy', 'proprio', 'perception', 'privileged']}
    actor = RslRlMLPModelCfg(
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0, std_range=EXPLORATION_STD_RANGE),
        obs_normalization=True, hidden_dims=[512, 256, 128], activation='elu')
    critic = RslRlMLPModelCfg(obs_normalization=True, hidden_dims=[512, 256, 128], activation='elu')
    algorithm = ALGORITHM


@configclass
class FrankaRH8DReorientPPORunnerCfg(FrankaRH8DPPORunnerCfg):
    experiment_name = 'reorient_franka_rh8d'


@configclass
class FrankaRH8DImplicitPPORunnerCfg(FrankaRH8DPPORunnerCfg):
    experiment_name = 'lift_franka_rh8d_implicit'


@configclass
class FrankaRH8DReorientImplicitPPORunnerCfg(FrankaRH8DImplicitPPORunnerCfg):
    experiment_name = 'reorient_franka_rh8d_implicit'


@configclass
class FrankaRH8DCartesianPPORunnerCfg(FrankaRH8DPPORunnerCfg):
    experiment_name = 'lift_franka_rh8d_cartesian'


@configclass
class FrankaRH8DReorientCartesianPPORunnerCfg(FrankaRH8DPPORunnerCfg):
    experiment_name = 'reorient_franka_rh8d_cartesian'
