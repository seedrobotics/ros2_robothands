"""RH8D in-hand reorientation: the hand alone, palm up, turns an object to commanded orientations.

Built on Isaac Lab's reorient template (isaaclab_tasks.core.reorient - the Allegro / Shadow cube
task: a goal orientation, re-drawn each time it is reached; orientation-tracking, position and
success rewards; the episode ends when the object leaves the hand), with the RH8D's own model
and interfaces as in the Franka lift task:

- the explicit tendon model at PHYSICS_HZ (250 Hz), policy at 50 Hz
- the hand commanded as the real hand is: its 8 bus motors (mdp.RH8DHandAction) - wrist,
  thumb adduction and the four tendon motors
- the actor observes what a real setup measures: the motors' positions and currents, the five
  fingertip force sensors, the object's pose (an in-hand pose estimate) and the goal; the critic
  also gets the phalanx angles, fingertip poses and the object's velocity
- the hand's motor/tendon parameters randomized per environment

The RH8D has far less finger dexterity than an Allegro or Shadow hand (4 flexion motors, ring
and little coupled, no finger abduction), but a 3-axis wrist. Two goal sets:

  Seed-RH8D-Reorient-Hand-Yaw-v0   goals about the palm normal only (spin the object in the palm)
  Seed-RH8D-Reorient-Hand-v0       any orientation (the template's task)
"""
from __future__ import annotations

import math
from collections.abc import Sequence

import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs import mdp
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.markers import VisualizationMarkersCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass, replace
from isaaclab.utils import math as math_utils
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

from isaaclab_isaacsim.sim.schemas import PhysxRigidBodyCfg
from isaaclab_ov.physics import OvPhysxCfg

from isaaclab_tasks.core.lift import mdp as lift_mdp
from isaaclab_tasks.core.reorient import mdp as reorient_mdp
from isaaclab_tasks.core.reorient.mdp.commands import ReorientCommand
from isaaclab_tasks.core.reorient.mdp.commands_cfg import ReorientCommandCfg
from isaaclab_tasks.utils import PresetCfg

from ... import mdp as rh8d_mdp
from ...assets import FINGERS, PHYSICS_HZ, RH8D_RIGHT_CFG

P = 'r_'
DECIMATION = 5                                   # 250 Hz physics -> 50 Hz policy
PAD_SENSORS = [f'{P}{f}_pad' for f in FINGERS]
FINGERTIPS = [f'{P}{f}_fingertip' for f in FINGERS]

# The asset's palm faces its base's -y axis, the fingers point along +z (at the rest pose).
# Mounted with this rotation the palm faces up and the fingers point along world +x.
HAND_POS = (0.0, 0.0, 0.5)
PALM_UP = (-0.5, 0.5, -0.5, 0.5)                 # x y z w
# the object starts 6 cm out of the palm, 6 cm along the fingers (palm frame -0.06, 0.06, 0)
# and drops ~2 cm onto it
OBJECT_POS = (0.244, 0.0, 0.56)
CUBE_SCALE = 1.0                                 # the DexCube: ~5 cm across
SUCCESS_THRESHOLD = 0.4                          # rad (Allegro: 0.2)


##
# Scene
##

CUBE_USD = f'{ISAAC_NUCLEUS_DIR}/Props/Blocks/DexCube/dex_cube_instanceable.usd'


@configclass
class RH8DReorientSceneCfg(InteractiveSceneCfg):
    """The right RH8D alone on a fixed mount, palm up, and an object on its palm."""

    robot = RH8D_RIGHT_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Robot',
        init_state=replace(RH8D_RIGHT_CFG.init_state, pos=HAND_POS, rot=PALM_UP))
    object: RigidObjectCfg = RigidObjectCfg(
        prim_path='{ENV_REGEX_NS}/Object',
        spawn=sim_utils.UsdFileCfg(
            usd_path=CUBE_USD,
            rigid_props=[
                sim_utils.UsdPhysicsRigidBodyCfg(kinematic_enabled=False),
                PhysxRigidBodyCfg(disable_gravity=False, enable_gyroscopic_forces=True,
                                  solver_position_iteration_count=8, solver_velocity_iteration_count=0,
                                  sleep_threshold=0.005, stabilization_threshold=0.0025,
                                  max_depenetration_velocity=1000.0),
            ],
            collision_props=[sim_utils.UsdPhysicsCollisionCfg(),
                             sim_utils.UsdPhysicsMeshCollisionCfg(mesh_approximation_name='convexHull')],
            scale=(CUBE_SCALE, CUBE_SCALE, CUBE_SCALE),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=OBJECT_POS, rot=(0.0, 0.0, 0.0, 1.0)),
    )
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg())
    light = AssetBaseCfg(prim_path='/World/Light',
                         spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75)))

    def __post_init__(self):
        # one sensor per fingertip pad: net force (the real sensor's reading)
        for finger, name in zip(FINGERS, PAD_SENSORS):
            setattr(self, name, ContactSensorCfg(
                prim_path=f'{{ENV_REGEX_NS}}/Robot/.*/{P}{finger}_fingertip',
                filter_prim_paths_expr=['{ENV_REGEX_NS}/Object'],
                track_pose=True,
                history_length=DECIMATION,
            ))


##
# Commands
##

class PalmNormalReorientCommand(ReorientCommand):
    """The template's goal command, drawing goals as rotations about one world axis only."""

    cfg: PalmNormalReorientCommandCfg

    def _resample_command(self, env_ids: Sequence[int]):
        self._success.record_goal_reached(env_ids)
        n = len(range(self.num_envs)[env_ids]) if isinstance(env_ids, slice) else len(env_ids)
        angle = torch.empty(n, device=self.device).uniform_(-math.pi, math.pi)
        axis = torch.tensor(self.cfg.axis, dtype=torch.float32, device=self.device).expand(n, 3)
        quat = math_utils.quat_from_angle_axis(angle, axis)
        self.quat_command_w[env_ids] = math_utils.quat_unique(quat) if self.cfg.make_quat_unique else quat


@configclass
class PalmNormalReorientCommandCfg(ReorientCommandCfg):
    class_type: type = PalmNormalReorientCommand
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    """World axis of the goal rotations: the palm normal, with the hand mounted palm up."""


GOAL_MARKER_CFG = VisualizationMarkersCfg(
    prim_path='/Visuals/goal_marker',
    markers={'goal': sim_utils.UsdFileCfg(usd_path=CUBE_USD, scale=(CUBE_SCALE, CUBE_SCALE, CUBE_SCALE))})


@configclass
class CommandsCfg:
    object_pose = PalmNormalReorientCommandCfg(
        asset_name='object',
        init_pos_offset=(0.0, 0.0, -0.019),      # where the dropped object rests (smoke test: 0.541 m)
        update_goal_on_success=True,
        orientation_success_threshold=SUCCESS_THRESHOLD,
        make_quat_unique=False,
        marker_pos_offset=(0.0, -0.12, 0.05),
        goal_pose_visualizer_cfg=GOAL_MARKER_CFG,
        debug_vis=True,
    )


##
# MDP
##

@configclass
class ActionsCfg:
    hand = rh8d_mdp.RH8DHandActionCfg(asset_name='robot', prefix=P)


def object_quat_b(env, robot_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
                  object_cfg: SceneEntityCfg = SceneEntityCfg('object')) -> torch.Tensor:
    """Object orientation in the hand's root frame (x y z w): an in-hand pose estimate."""
    robot, obj = env.scene[robot_cfg.name], env.scene[object_cfg.name]
    return math_utils.quat_mul(math_utils.quat_inv(robot.data.root_quat_w.torch), obj.data.root_quat_w.torch)


def goal_quat_b(env, command_name: str = 'object_pose',
                robot_cfg: SceneEntityCfg = SceneEntityCfg('robot')) -> torch.Tensor:
    """The goal orientation in the hand's root frame (x y z w)."""
    robot = env.scene[robot_cfg.name]
    goal_w = env.command_manager.get_command(command_name)[:, 3:7]
    return math_utils.quat_mul(math_utils.quat_inv(robot.data.root_quat_w.torch), goal_w)


@configclass
class ObservationsCfg:
    """Actor: what a real setup measures. Critic: also the hand's and object's full state."""

    @configclass
    class PolicyCfg(ObsGroup):
        hand_motor_pos = ObsTerm(func=rh8d_mdp.hand_motor_positions, params={'prefix': P},
                                 noise=Unoise(n_min=-0.005, n_max=0.005))
        hand_motor_current = ObsTerm(func=rh8d_mdp.hand_motor_currents, params={'prefix': P},
                                     noise=Unoise(n_min=-0.02, n_max=0.02))
        fingertip_force = ObsTerm(func=rh8d_mdp.fingertip_forces, params={'sensor_names': PAD_SENSORS},
                                  noise=Unoise(n_min=-0.05, n_max=0.05), clip=(-20.0, 20.0))
        object_pos = ObsTerm(func=rh8d_mdp.object_pos_b, noise=Unoise(n_min=-0.003, n_max=0.003))
        object_quat = ObsTerm(func=object_quat_b)
        goal_quat = ObsTerm(func=goal_quat_b)
        goal_quat_diff = ObsTerm(func=reorient_mdp.goal_quat_diff,
                                 params={'asset_cfg': SceneEntityCfg('object'), 'command_name': 'object_pose',
                                         'make_quat_unique': False})
        last_action = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True
            self.history_length = 3

    @configclass
    class CriticCfg(ObsGroup):
        hand_joint_pos = ObsTerm(func=rh8d_mdp.hand_joint_pos, params={'prefix': P})
        hand_joint_vel = ObsTerm(func=mdp.joint_vel, scale=0.2)
        fingertip_pos = ObsTerm(func=reorient_mdp.fingertip_pos,
                                params={'asset_cfg': SceneEntityCfg('robot', body_names=FINGERTIPS)})
        object_lin_vel = ObsTerm(func=mdp.root_lin_vel_w, params={'asset_cfg': SceneEntityCfg('object')})
        object_ang_vel = ObsTerm(func=mdp.root_ang_vel_w, scale=0.2, params={'asset_cfg': SceneEntityCfg('object')})
        object_contact = ObsTerm(func=lift_mdp.fingers_contact_force_b, params={'contact_sensor_names': PAD_SENSORS},
                                 clip=(-20.0, 20.0))

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class RewardsCfg:
    """The template's terms and weights."""

    track_orientation_inv_l2 = RewTerm(func=reorient_mdp.track_orientation_inv_l2, weight=1.0,
                                       params={'object_cfg': SceneEntityCfg('object'), 'rot_eps': 0.1,
                                               'command_name': 'object_pose'})
    success_bonus = RewTerm(func=reorient_mdp.success_bonus, weight=250.0,
                            params={'object_cfg': SceneEntityCfg('object'), 'command_name': 'object_pose'})
    track_pos_l2 = RewTerm(func=reorient_mdp.track_pos_l2, weight=-10.0,
                           params={'command_name': 'object_pose', 'object_cfg': SceneEntityCfg('object')})
    action_l2 = RewTerm(func=mdp.action_l2, weight=-0.0002)


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    # the RH8D's palm is ~8 cm wide: an object this far from its goal position has left it
    object_out_of_reach = DoneTerm(func=reorient_mdp.object_away_from_goal,
                                   params={'threshold': 0.12, 'command_name': 'object_pose',
                                           'object_cfg': SceneEntityCfg('object')})
    abnormal_robot = DoneTerm(func=rh8d_mdp.joint_vel_abnormal, params={'factor': 1.5})


@configclass
class EventsCfg:
    # the hand's estimated motor/tendon model, randomized per environment
    rh8d_actuator = EventTerm(func=rh8d_mdp.randomize_rh8d_actuator, mode='startup', params={'prefix': P})
    # the object dropped onto the palm, turned about the palm normal (any yaw)
    reset_object = EventTerm(
        func=mdp.reset_root_state_uniform, mode='reset',
        params={'pose_range': {'x': (-0.01, 0.01), 'y': (-0.01, 0.01), 'z': (0.0, 0.01), 'yaw': (-math.pi, math.pi)},
                'velocity_range': {}, 'asset_cfg': SceneEntityCfg('object')})
    # wrist and thumb adduction a little off centre; the fingers' motors restart open (action reset)
    reset_hand = EventTerm(
        func=mdp.reset_joints_by_offset, mode='reset',
        params={'asset_cfg': SceneEntityCfg('robot', joint_names=[f'{P}wrist_.*', f'{P}thumb_adduction_joint']),
                'position_range': (-0.1, 0.1), 'velocity_range': (0.0, 0.0)})


@configclass
class RH8DReorientPhysicsCfg(PresetCfg):
    """PhysX (ovphysx): the tendon actuator is an Isaac Lab model. Buffers for an 8 GB GPU."""

    ovphysx = OvPhysxCfg(gpu_max_rigid_contact_count=2**21, gpu_max_rigid_patch_count=2**19,
                         gpu_found_lost_pairs_capacity=2**21, gpu_found_lost_aggregate_pairs_capacity=2**23,
                         gpu_total_aggregate_pairs_capacity=2**21)
    default = ovphysx


@configclass
class RH8DReorientYawEnvCfg(ManagerBasedRLEnvCfg):
    """Turn the object about the palm normal to commanded angles."""

    scene: RH8DReorientSceneCfg = RH8DReorientSceneCfg(num_envs=4096, env_spacing=0.75)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventsCfg = EventsCfg()

    def __post_init__(self):
        self.decimation = DECIMATION
        self.episode_length_s = 10.0
        self.sim.dt = 1.0 / PHYSICS_HZ
        self.sim.render_interval = self.decimation
        self.sim.physics = RH8DReorientPhysicsCfg()
        self.sim.use_newton_actuators = False
        self.sim.physics_material = sim_utils.RigidBodyMaterialCfg(static_friction=1.0, dynamic_friction=1.0)
        self.viewer.eye = (0.6, -0.5, 0.9)
        self.viewer.lookat = (0.25, 0.0, 0.55)


@configclass
class RH8DReorientEnvCfg(RH8DReorientYawEnvCfg):
    """Turn the object to any commanded orientation (the template's goal set)."""

    def __post_init__(self):
        super().__post_init__()
        self.commands.object_pose.class_type = ReorientCommand      # goals over all of SO(3)
        # the object starts in any orientation, as the template's
        self.events.reset_object = EventTerm(
            func=mdp.reset_root_state_with_random_orientation, mode='reset',
            params={'pose_range': {'x': (-0.01, 0.01), 'y': (-0.01, 0.01), 'z': (0.0, 0.01)},
                    'velocity_range': {}, 'asset_cfg': SceneEntityCfg('object')})
