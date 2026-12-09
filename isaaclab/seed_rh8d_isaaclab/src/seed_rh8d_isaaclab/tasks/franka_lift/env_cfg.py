"""Franka Panda + RH8D: lift (and reorient) objects of varied shape.

Built on Isaac Lab's lift/reorient task (isaaclab_tasks.core.lift - the same
template the Kuka-Allegro example uses: reset-state bank, ADR curriculum,
progress rewards), with the RH8D's own model:

- physics at PHYSICS_HZ = 250 Hz (where the explicit tendon model is validated with
  TENDON_STIFFNESS), policy at 50 Hz; PhysX only, actuators executed by Isaac Lab (use_newton_actuators off)
- the hand commanded as the real hand is: its 8 motors (mdp.RH8DHandAction);
  the arm by relative joint position targets
- the actor observes only what a real setup measures: arm joint states, the
  hand's 8 motor positions and currents, the 5 fingertip force sensors, the
  object pose (a pose estimator) and the target; phalanx angles, fingertip
  poses, object-only contact forces and the object point cloud go to the
  critic alone
- the hand's motor/tendon model randomized per environment

To build your own arm's version, copy this file and swap the robot config,
the arm action and the body names (see the integration guide).
"""
from __future__ import annotations

from isaaclab.assets import AssetBaseCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.controllers.differential_ik_cfg import DifferentialIKControllerCfg
from isaaclab.envs.mdp.actions.actions_cfg import DifferentialInverseKinematicsActionCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

from isaaclab_tasks.core.lift import lift_env_cfg as lift
from isaaclab_tasks.core.lift import mdp

from ... import mdp as rh8d_mdp
from ...assets import FINGERS, FRANKA_RH8D_RIGHT_CFG, FRANKA_RH8D_RIGHT_IMPLICIT_CFG, PHYSICS_HZ

P = 'r_'
DECIMATION = 5                                   # 250 Hz physics -> 50 Hz policy
PAD_SENSORS = [f'{P}{f}_pad' for f in FINGERS]   # thumb..little
THUMB_SENSOR, FINGER_SENSORS = PAD_SENSORS[0], PAD_SENSORS[1:]
HAND_BODIES = [f'{P}palm'] + [f'{P}{f}_fingertip' for f in FINGERS]
TABLE_TOP = 0.255                                # lift template's table surface, m
THUMB_OPPOSED = 0.75                             # rad, thumb adduction near its upper limit
# where closing the hand grasps an object (palm frame: -x out of the palm, +y along the
# fingers): a scripted scan over placements and thumb poses grasped 70-80 % of the
# template's shapes here with the thumb opposed, and almost none 2 cm further out
IN_HAND = {'x': [-0.06, -0.04], 'y': [0.04, 0.08], 'z': [-0.02, 0.02]}


##
# Scene
##


@configclass
class FrankaRH8DSceneCfg(lift.SceneCfg):
    """The lift scene with the Franka + RH8D: base at table height, facing the table (-x)."""

    robot = FRANKA_RH8D_RIGHT_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Robot',
        init_state=replace(
            FRANKA_RH8D_RIGHT_CFG.init_state, pos=(0.0, 0.0, TABLE_TOP), rot=(0.0, 0.0, 1.0, 0.0),
            # thumb opposed: with it un-opposed, closing never puts thumb and fingers on one
            # object (scripted grasp scan); the reset still randomizes it +-0.5 rad
            joint_pos={**FRANKA_RH8D_RIGHT_CFG.init_state.joint_pos, f'{P}thumb_adduction_joint': THUMB_OPPOSED}),
    )

    # The template's table is a kinematic rigid body; its reset writes a velocity to it that
    # PhysX rejects (an error per reset on the CPU pipeline). Same cuboid, static collider.
    table: AssetBaseCfg = AssetBaseCfg(
        prim_path='{ENV_REGEX_NS}/table',
        spawn=replace(lift.TABLE_SPAWN_CFG, rigid_props=None),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(-0.55, 0.0, 0.235), rot=(0.0, 0.0, 0.0, 1.0)),
    )

    def __post_init__(self):
        super().__post_init__()
        # one sensor per fingertip pad: net force (the real sensor) and the object-only part (rewards)
        for finger, name in zip(FINGERS, PAD_SENSORS):
            setattr(self, name, ContactSensorCfg(
                prim_path=f'{{ENV_REGEX_NS}}/Robot/.*/{P}{finger}_fingertip',
                filter_prim_paths_expr=['{ENV_REGEX_NS}/Object'],
                track_pose=True,
                history_length=DECIMATION,
            ))


##
# MDP
##


@configclass
class FrankaRH8DActionsCfg:
    arm = mdp.RelativeJointPositionActionCfg(asset_name='robot', joint_names=['panda_joint.*'], scale=0.1)
    hand = rh8d_mdp.RH8DHandActionCfg(asset_name='robot', prefix=P)


ARM = SceneEntityCfg('robot', joint_names=['panda_joint.*'])


@configclass
class FrankaRH8DObservationsCfg(lift.ObservationsCfg):
    """Actor: policy + proprio (what a real setup measures). Critic: also perception + privileged."""

    @configclass
    class PolicyCfg(lift.ObservationsCfg.PolicyCfg):
        object_pos_b = ObsTerm(func=rh8d_mdp.object_pos_b, noise=Unoise(n_min=-0.005, n_max=0.005))

    @configclass
    class ProprioCfg(ObsGroup):
        # names kept from the template: its curriculum schedules their noise
        joint_pos = ObsTerm(func=mdp.joint_pos, params={'asset_cfg': ARM}, noise=Unoise(n_min=-0.0, n_max=0.0))
        joint_vel = ObsTerm(func=mdp.joint_vel, params={'asset_cfg': ARM}, noise=Unoise(n_min=-0.0, n_max=0.0))
        hand_motor_pos = ObsTerm(func=rh8d_mdp.hand_motor_positions, params={'prefix': P},
                                 noise=Unoise(n_min=-0.005, n_max=0.005))
        hand_motor_current = ObsTerm(func=rh8d_mdp.hand_motor_currents, params={'prefix': P},
                                     noise=Unoise(n_min=-0.02, n_max=0.02))
        fingertip_force = ObsTerm(func=rh8d_mdp.fingertip_forces, params={'sensor_names': PAD_SENSORS},
                                  noise=Unoise(n_min=-0.05, n_max=0.05), clip=(-20.0, 20.0))

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True
            self.history_length = 5

    @configclass
    class PrivilegedCfg(ObsGroup):
        hand_joint_pos = ObsTerm(func=rh8d_mdp.hand_joint_pos, params={'prefix': P})
        hand_tips_state_b = ObsTerm(
            func=mdp.body_state_b, clip=(-2.0, 2.0),
            params={'include_vel': False, 'body_asset_cfg': SceneEntityCfg('robot', body_names=HAND_BODIES),
                    'base_asset_cfg': SceneEntityCfg('robot')})
        object_contact = ObsTerm(func=mdp.fingers_contact_force_b, params={'contact_sensor_names': PAD_SENSORS},
                                 clip=(-20.0, 20.0))

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
    proprio: ProprioCfg = ProprioCfg()
    privileged: PrivilegedCfg = PrivilegedCfg()


@configclass
class FrankaRH8DRewardsCfg(lift.RewardsCfg):
    good_finger_contact = RewTerm(func=mdp.contacts, weight=1.0,
                                  params={'threshold': 0.05, 'thumb_name': THUMB_SENSOR,
                                          'finger_names': FINGER_SENSORS})
    contact_count = RewTerm(func=mdp.contact_count, weight=0.1,
                            params={'threshold': 0.05, 'sensor_names': PAD_SENSORS})

    def __post_init__(self):
        super().__post_init__()
        self.fingers_to_object.params['asset_cfg'] = SceneEntityCfg('robot', body_names=HAND_BODIES)
        for term in (self.fingers_to_object, self.position_tracking, self.orientation_tracking, self.success):
            if term is not None:
                term.params['thumb_name'] = THUMB_SENSOR
                term.params['finger_names'] = FINGER_SENSORS


@configclass
class FrankaRH8DTerminationsCfg(lift.TerminationsCfg):
    # the hand's motors run at their rated speed: only a joint well past it is a failure
    abnormal_robot = DoneTerm(func=rh8d_mdp.joint_vel_abnormal, params={'factor': 1.5})


@configclass
class FrankaRH8DPhysicsCfg(lift.PhysicsCfg):
    """PhysX (ovphysx) by default: the tendon actuator is an Isaac Lab model.

    The contact patch buffer is larger than the template's (655k): the RH8D's palm and
    forearm collide as 27 convex pieces, and 4096 environments needed 1.7M patches on the
    first step. An overflowing buffer drops contacts.
    """

    ovphysx = replace(lift.PhysicsCfg().ovphysx, gpu_max_rigid_patch_count=2**21)
    default = ovphysx


@configclass
class FrankaRH8DMixinCfg:
    scene: FrankaRH8DSceneCfg = FrankaRH8DSceneCfg(num_envs=4096, env_spacing=3)
    observations: FrankaRH8DObservationsCfg = FrankaRH8DObservationsCfg()
    actions: FrankaRH8DActionsCfg = FrankaRH8DActionsCfg()
    rewards: FrankaRH8DRewardsCfg = FrankaRH8DRewardsCfg()
    terminations: FrankaRH8DTerminationsCfg = FrankaRH8DTerminationsCfg()

    def __post_init__(self):
        super().__post_init__()
        self.decimation = DECIMATION
        self.sim.dt = 1.0 / PHYSICS_HZ
        self.sim.render_interval = self.decimation
        self.sim.physics = FrankaRH8DPhysicsCfg()
        self.sim.use_newton_actuators = False

        self.commands.object_pose.body_name = f'{P}palm'
        # the template's targets (world x -0.7..-0.3, z 0.55..0.95) in this robot's root
        # frame: turned to face -x and raised to the table top
        r = self.commands.object_pose.ranges
        r.pos_x, r.pos_y, r.pos_z = (0.3, 0.7), (-0.25, 0.25), (0.55 - TABLE_TOP, 0.95 - TABLE_TOP)
        events = self.events.conditional_reset.params['terms']
        events['reset_robot_wrist_joint'].params['asset_cfg'] = SceneEntityCfg('robot', joint_names='panda_joint7')
        events['reset_object_to_target'].params['target_cfg'] = SceneEntityCfg('robot', body_names=f'{P}palm')
        # in-hand starts: where the closing hand grasps (IN_HAND)
        events['reset_object_to_target'].params['pose_range'] = IN_HAND
        # the template's 0.25: most draws this close to the RH8D's palm interpenetrate and are
        # rejected (about 1 in 11 episodes started in hand); contact-rich starts teach the grasp
        events['reset_object_to_target'].params['probability'] = 0.5
        self.events.conditional_reset.params['valid_criteria']['robot_table_clearance'].body_names = \
            '(?!panda_link0$).*'
        diversity = self.events.conditional_reset.params.get('diversity_feature')
        if diversity is not None:
            diversity.body_names = HAND_BODIES

        # the hand's estimated motor/tendon model, randomized per environment
        self.events.rh8d_actuator = EventTerm(func=rh8d_mdp.randomize_rh8d_actuator, mode='startup',
                                              params={'prefix': P})
        # the fingertip-pose noise schedule belongs to a term the actor no longer has
        if self.curriculum is not None:
            self.curriculum.hand_tips_pos_unoise_min_adr = None
            self.curriculum.hand_tips_pos_unoise_max_adr = None


@configclass
class FrankaRH8DLiftEnvCfg(FrankaRH8DMixinCfg, lift.LiftEnvCfg):
    """Lift an object to a commanded position."""


@configclass
class FrankaRH8DReorientEnvCfg(FrankaRH8DMixinCfg, lift.ReorientEnvCfg):
    """Bring an object to a commanded pose."""


##
# The implicit tendon model (actuators.spool): same task, PhysX-solved tendons, 3x fewer physics steps
##

IMPLICIT_HZ = 150.0
IMPLICIT_DECIMATION = 3                          # 150 Hz physics -> the same 50 Hz policy


@configclass
class FrankaRH8DImplicitSceneCfg(FrankaRH8DSceneCfg):
    robot = FRANKA_RH8D_RIGHT_IMPLICIT_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Robot',
        init_state=replace(
            FRANKA_RH8D_RIGHT_IMPLICIT_CFG.init_state, pos=(0.0, 0.0, TABLE_TOP), rot=(0.0, 0.0, 1.0, 0.0),
            joint_pos={**FRANKA_RH8D_RIGHT_IMPLICIT_CFG.init_state.joint_pos,
                       f'{P}thumb_adduction_joint': THUMB_OPPOSED}),
    )

    def __post_init__(self):
        super().__post_init__()
        for name in PAD_SENSORS:                 # fingertip force: the mean over one policy step
            getattr(self, name).history_length = IMPLICIT_DECIMATION


@configclass
class FrankaRH8DImplicitMixinCfg(FrankaRH8DMixinCfg):
    scene: FrankaRH8DImplicitSceneCfg = FrankaRH8DImplicitSceneCfg(num_envs=4096, env_spacing=3)

    def __post_init__(self):
        super().__post_init__()
        self.decimation = IMPLICIT_DECIMATION
        self.sim.dt = 1.0 / IMPLICIT_HZ
        self.sim.render_interval = self.decimation
        # the template randomizes every joint's PD gains x0.5-2; in this model the hand's spool and
        # spring gains are the tendon and the return springs - randomize_rh8d_actuator covers them
        self.events.joint_stiffness_and_damping.params['asset_cfg'] = SceneEntityCfg(
            'robot', joint_names=['panda_joint.*', f'{P}wrist_.*', f'{P}thumb_adduction_joint'])
        # The spool joints mirror the motors, which reset to 0: excluded from the template's random
        # joint offsets (a spool reset 'reeled in' yanks its fingers closed in the first steps and
        # kicked ~40 % of the in-hand objects away) and reset to exactly 0 instead, before the
        # object placement terms (dict order is execution order; reset_object_to_target stays last)
        terms = self.events.conditional_reset.params['terms']
        terms['reset_robot_joints'].params['asset_cfg'] = SceneEntityCfg('robot', joint_names=['(?!.*_spool_joint$).*'])
        reordered = {}
        for name, term in terms.items():
            reordered[name] = term
            if name == 'reset_robot_joints':
                reordered['reset_spools'] = EventTerm(
                    func=mdp.reset_joints_by_offset, mode='reset',
                    params={'asset_cfg': SceneEntityCfg('robot', joint_names=['.*_spool_joint']),
                            'position_range': (0.0, 0.0), 'velocity_range': (0.0, 0.0)})
        self.events.conditional_reset.params['terms'] = reordered


@configclass
class FrankaRH8DLiftImplicitEnvCfg(FrankaRH8DImplicitMixinCfg, lift.LiftEnvCfg):
    """Lift, with the implicit tendon model."""


@configclass
class FrankaRH8DReorientImplicitEnvCfg(FrankaRH8DImplicitMixinCfg, lift.ReorientEnvCfg):
    """Reorient, with the implicit tendon model."""


##
# Cartesian arm control: the policy moves the hand's grasp point in the robot's root frame (the
# frame of the object and target observations); differential IK turns that into arm joint targets


GRASP_POINT = (-0.05, 0.06, 0.0)
"""Where a grasped object sits, palm frame, m: the centre of IN_HAND. The Cartesian actions move
this point and rotate about it."""
GRASP_BODY = SceneEntityCfg('robot', body_names=f'{P}palm')


@configclass
class FrankaRH8DCartesianActionsCfg:
    # per policy step at most 2 cm and 0.1 rad (1 m/s, 5 rad/s at 50 Hz), accumulated into a target
    # the IK chases (rh8d_mdp.AccumulatedPoseIKAction: Isaac Lab's relative mode re-bases on the
    # lagging current pose); the arm's 7th joint is redundant: adaptive damping near
    # singularities, null-space joint-limit avoidance
    arm = rh8d_mdp.AccumulatedPoseIKActionCfg(
        asset_name='robot', joint_names=['panda_joint.*'], body_name=f'{P}palm',
        body_offset=DifferentialInverseKinematicsActionCfg.OffsetCfg(pos=GRASP_POINT),
        controller=DifferentialIKControllerCfg(command_type='pose', use_relative_mode=True, ik_method='adaptive_dls',
                                               joint_limit_avoidance_gain=0.5),
        scale=(0.02, 0.02, 0.02, 0.1, 0.1, 0.1),
        clip={'pos_.*': (-0.02, 0.02), 'rot_.*': (-0.1, 0.1)})
    hand = rh8d_mdp.RH8DHandActionCfg(asset_name='robot', prefix=P)


@configclass
class FrankaRH8DCartesianObservationsCfg(FrankaRH8DObservationsCfg):
    """As FrankaRH8DObservationsCfg, plus the hand in the object's frame: the grasp point's pose
    (forward kinematics) and the object as seen from it (pose estimate minus forward kinematics)."""

    @configclass
    class PolicyCfg(FrankaRH8DObservationsCfg.PolicyCfg):
        object_pos_grasp_b = ObsTerm(func=rh8d_mdp.object_pos_from_body_point_b,
                                     params={'asset_cfg': GRASP_BODY, 'offset': GRASP_POINT},
                                     noise=Unoise(n_min=-0.005, n_max=0.005))

    @configclass
    class ProprioCfg(FrankaRH8DObservationsCfg.ProprioCfg):
        grasp_pose_b = ObsTerm(func=rh8d_mdp.body_point_pose_b, params={'asset_cfg': GRASP_BODY, 'offset': GRASP_POINT})

    policy: PolicyCfg = PolicyCfg()
    proprio: ProprioCfg = ProprioCfg()


@configclass
class FrankaRH8DCartesianMixinCfg(FrankaRH8DMixinCfg):
    actions: FrankaRH8DCartesianActionsCfg = FrankaRH8DCartesianActionsCfg()
    observations: FrankaRH8DCartesianObservationsCfg = FrankaRH8DCartesianObservationsCfg()


@configclass
class FrankaRH8DLiftCartesianEnvCfg(FrankaRH8DCartesianMixinCfg, lift.LiftEnvCfg):
    """Lift an object to a commanded position, the arm in Cartesian space."""


@configclass
class FrankaRH8DReorientCartesianEnvCfg(FrankaRH8DCartesianMixinCfg, lift.ReorientEnvCfg):
    """Bring an object to a commanded pose, the arm in Cartesian space."""
