"""The RH8D in Isaac Sim (PhysX): scene setup, tendon actuation, sensors.

No ROS in here - rh8d_isaac_sim.py wraps it into the ROS interface, and the
physics tests drive it directly. Import only after SimulationApp started.

What gets authored on top of the imported URDF (independent coupling, i.e.
every phalanx joint free - the tendons do the coupling):

  tendons    one pull-only tendon per finger over its three phalanx joints
             (rh8d_model.TendonMotor). Its tension is applied every physics
             step as a joint torque (gearing x tension) on each phalanx; the
             articulation solver then decides where the travel goes. Ring
             and little get one tendon each; with couple_ring_little both
             hang on one motor spool, as on the hand.

             Not PhysX fixed tendons: those are solved as a constraint that
             does not put one common tension on every joint of the tendon
             (measured: a phalanx resisted by 2 N m flexed while one resisted
             by 0.2 N m stayed put), which is the opposite of what makes a
             tendon finger wrap. The explicit tendon is exactly the model
             documented in rh8d_model, and the tension it applies is the load
             the motor reports.
  springs    every phalanx joint gets a preloaded return spring (a PhysX
             drive with its target past the open stop). The staggered
             preloads set the closing order; nothing is scripted.
  servos     the four direct axes get stiff position drives.
  sensors    fingertip pads report contact (net normal + friction force);
             the palm IR distance is a raycast.
"""
import hashlib
import math
import os
import re
import shutil

import numpy as np

import carb
import omni.kit.app
import omni.physics.core
import omni.physics.tensors as tensors
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

import rh8d_model as model

DEG = 180.0 / math.pi

# Defaults (motor datasheet values and their assumptions included) live in
# rh8d_model so isaac.launch.py can read them; config/rh8d_isaac.yaml
# overrides any of these.
DEFAULTS = model.DEFAULTS
deep_merge = model.deep_merge

# Bump when the import settings change, so cached USD conversions are redone.
IMPORT_VERSION = 'rh8d-isaac-import-1'


# ── URDF -> USD ─────────────────────────────────────────────────────────────

_MASSLESS_BASE = b'<link name="base_link"/>'
_MASSIVE_BASE = (b'<link name="base_link"><inertial><origin rpy="0 0 0" xyz="0 0 0"/>'
                 b'<mass value="0.05"/><inertia ixx="1e-05" ixy="0" ixz="0" '
                 b'iyy="1e-05" iyz="0" izz="1e-05"/></inertial></link>')


def _mesh_stamp(text, package_paths):
    """Size + mtime of every package:// file the URDF references, so editing
    a mesh (not just the URDF) invalidates the cached conversion."""
    stamp = []
    for uri in sorted(set(re.findall(rb'package://([^"\s<>]+)', text))):
        pkg, _, rel = uri.decode().partition('/')
        path = os.path.join(package_paths.get(pkg, ''), rel)
        try:
            st = os.stat(path)
            stamp.append(f'{uri.decode()}:{st.st_size}:{st.st_mtime_ns}')
        except OSError:
            stamp.append(f'{uri.decode()}:missing')
    return '\n'.join(stamp).encode()


def import_urdf(urdf_path, cache_dir, package_paths, log=print):
    """Convert the URDF once and cache it, keyed by its content and meshes."""
    with open(urdf_path, 'rb') as f:
        text = f.read()
    # A massless base_link is no rigid body, so wrist_rotation_joint would
    # hang off the world outside the articulation (no DOF, floating root).
    # Give it mass, as the Gazebo variant does, and fix_base anchors it.
    text = text.replace(_MASSLESS_BASE, _MASSIVE_BASE)
    key = hashlib.sha1(text + _mesh_stamp(text, package_paths)
                       + IMPORT_VERSION.encode()).hexdigest()[:16]
    out_dir = os.path.join(cache_dir, key)
    name = 'rh8d'
    usd = os.path.join(out_dir, name, name + '.usda')
    if os.path.exists(usd):
        log(f'using cached USD conversion {usd}')
        return usd

    log(f'importing {urdf_path} -> {out_dir} (first run only, cached after)')
    tmp_dir = out_dir + '.tmp'
    shutil.rmtree(tmp_dir, ignore_errors=True)
    os.makedirs(tmp_dir)
    src = os.path.join(tmp_dir, name + '.urdf')
    with open(src, 'wb') as f:
        f.write(text)

    em = omni.kit.app.get_app().get_extension_manager()
    em.set_extension_enabled_immediate('omni.scene.optimizer.core', True)
    em.set_extension_enabled_immediate('isaacsim.robot.schema', True)
    from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig

    cfg = URDFImporterConfig(
        urdf_path=src,
        usd_path=tmp_dir,
        merge_fixed_joints=False,      # pads stay separate bodies (contact sensing)
        fix_base=True,
        allow_self_collision=True,
        ros_package_paths=[{'name': n, 'path': p} for n, p in package_paths.items()],
        robot_type='End Effector',
    )
    result = URDFImporter(cfg).import_urdf()
    if not result or not os.path.exists(result):
        raise RuntimeError(f'URDF import failed for {urdf_path}')
    # publish the finished conversion atomically
    shutil.rmtree(out_dir, ignore_errors=True)
    os.rename(tmp_dir, out_dir)
    usd = os.path.join(out_dir, os.path.relpath(result, tmp_dir))
    log(f'imported -> {usd}')
    return usd


# ── The hand ────────────────────────────────────────────────────────────────

def configure_hand_prims(stage, root_path, cfg, prefix, material_scope):
    """Bake the hand's physics settings into an imported robot - the hand on
    its own, or mounted on an arm (only links named <prefix>* are touched):

      collider approximations  convex hulls; the concave palm (a cup the
                               fingers curl into) and forearm (the fork the
                               palm swings in - as one hull it stops wrist
                               adduction at ~0.3 rad) as one hull per convex
                               piece when the description splits them, else
                               a convex decomposition of their one mesh
      contact offsets          cfg['contact'] contact / rest offset
      physics materials        rubber pads vs plastic shells, defined under
                               material_scope (inside the robot when the
                               result is saved as an asset)
      contact reporting        on the five fingertip pads
      palm / forearm filter    their convex pieces touch at ~0.3 rad of wrist
                               adduction (of 0.785) where the exact meshes
                               clear, so that pair doesn't collide; the joint
                               limits are the wrist's range

    Collider approximations live on the colliders, which the importer puts
    inside instanceable prims: everything under root_path is de-instanced.
    cfg: a merged parameter set (rh8d_model.DEFAULTS). Returns (joints,
    links): name -> prim path of every joint / rigid body under root_path.
    """
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        raise RuntimeError(f'robot prim {root_path} missing')
    while True:   # collect first: de-instancing recomposes the stage
        instances = [p for p in Usd.PrimRange(root) if p.IsInstance()]
        if not instances:
            break
        for prim in instances:
            prim.SetInstanceable(False)

    joints, links = {}, {}
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdPhysics.Joint):
            joints[prim.GetName()] = prim.GetPath().pathString
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            links[prim.GetName()] = prim.GetPath().pathString
    hand = {n: p for n, p in links.items() if n.startswith(prefix)}
    if not hand:
        raise RuntimeError(f'no links named {prefix}* under {root_path}')

    c = cfg['contact']

    def material(path, mu):
        mat = UsdShade.Material.Define(stage, path)
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(mu)
        api.CreateDynamicFrictionAttr(mu)
        api.CreateRestitutionAttr(0.0)
        return mat

    shell = material(f'{material_scope}/{prefix}rh8d_shell', c['friction_links'])
    pad = material(f'{material_scope}/{prefix}rh8d_pad', c['friction_pads'])
    pads = {f'{prefix}{f}_fingertip' for f in model.FINGERS}
    concave = {f'{prefix}palm', f'{prefix}forearm'}
    d = c['palm_decomposition']

    def own_colliders(link):
        for sub in Usd.PrimRange(link):
            if sub != link and sub.HasAPI(UsdPhysics.RigidBodyAPI):
                continue        # a child link's colliders are its own
            if sub.HasAPI(UsdPhysics.CollisionAPI):
                yield sub

    for name, path in hand.items():
        link = stage.GetPrimAtPath(path)
        meshes = [s for s in own_colliders(link) if s.IsA(UsdGeom.Mesh)]
        # a concave link whose collision the description already splits into convex pieces
        # (meshes/collision/<link>_0..N): one hull per piece is exact - decomposing each piece
        # again made the Franka task's physics 1.8x slower
        presplit = len(meshes) > 1
        for sub in own_colliders(link):
            if sub.IsA(UsdGeom.Mesh):
                mc = UsdPhysics.MeshCollisionAPI.Apply(sub)
                if name in concave and not presplit:
                    mc.CreateApproximationAttr().Set('convexDecomposition')
                    cd = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(sub)
                    cd.CreateErrorPercentageAttr(float(d['error_percentage']))
                    cd.CreateMaxConvexHullsAttr(int(d['max_hulls']))
                    cd.CreateVoxelResolutionAttr(int(d['voxel_resolution']))
                    cd.CreateShrinkWrapAttr(bool(d['shrink_wrap']))
                else:
                    mc.CreateApproximationAttr().Set('convexHull')
            pc = PhysxSchema.PhysxCollisionAPI.Apply(sub)
            pc.CreateContactOffsetAttr(c['contact_offset'])
            pc.CreateRestOffsetAttr(c['rest_offset'])
            UsdShade.MaterialBindingAPI.Apply(sub).Bind(
                pad if name in pads else shell, UsdShade.Tokens.strongerThanDescendants, 'physics')

    for name in pads:
        if name in links:
            PhysxSchema.PhysxContactReportAPI.Apply(
                stage.GetPrimAtPath(links[name])).CreateThresholdAttr(0.0)

    palm, forearm = f'{prefix}palm', f'{prefix}forearm'
    if palm in links and forearm in links:
        fp = UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(links[palm]))
        fp.CreateFilteredPairsRel().AddTarget(links[forearm])
    return joints, links


class HandSim:

    _fabric_sync = False       # set by configure_app(render=True)

    def __init__(self, cfg, side='right', couple_ring_little=True,
                 prim_path='/World/rh8d', log=print):
        self.cfg = deep_merge(DEFAULTS, cfg)
        self.side = side
        self.p = 'l_' if side == 'left' else 'r_'
        self.couple = couple_ring_little
        self.prim_path = prim_path
        self.log = log
        self.dt = 1.0 / float(self.cfg['physics']['hz'])

        p, c = self.p, self.cfg
        gearing = c['tendon']['gearing']
        self.tendons = {f: model.Tendon(p, f, gearing) for f in model.FINGERS}

        fm = c['flexion_motor']
        motor_fingers = dict(model.FLEXION_MOTORS)
        if not couple_ring_little:
            del motor_fingers['ring_little_flexion_joint']
            motor_fingers['ring_flexion_joint'] = ('ring',)
            motor_fingers['little_flexion_joint'] = ('little',)
        self.motors = {
            p + axis: model.TendonMotor(
                p + axis, [self.tendons[f] for f in fingers],
                c['tendon']['stiffness'], fm['max_speed'], fm['stall_tension'],
                c['tendon']['damping'], fm.get('response_time', 0.0))
            for axis, fingers in motor_fingers.items()}
        self.servos = {
            p + axis: model.DirectServo(
                p + axis, lo, hi, c['servos'][axis]['max_speed'],
                c['servos'][axis]['stiffness'], c['servos'][axis]['damping'],
                c['servos'][axis]['max_effort'])
            for axis, (lo, hi) in model.PASSTHROUGH.items()}

        self.joints = {}       # joint name -> prim path
        self.links = {}        # link name -> prim path
        self.art = None
        self.steps = 0
        self._force_acc = None
        self._force_n = 0

    # ── stage ────────────────────────────────────────────────────────────────

    def build_stage(self, usd_path, ground=True):
        stage = stage_utils.create_new_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, '/World')
        stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))

        scene = UsdPhysics.Scene.Define(stage, '/PhysicsScene')
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
        px.CreateSolverTypeAttr('TGS')
        px.CreateEnableGPUDynamicsAttr(False)
        px.CreateBroadphaseTypeAttr('MBP')
        px.CreateTimeStepsPerSecondAttr(int(round(1.0 / self.dt)))
        px.CreateEnableStabilizationAttr(False)

        if ground:
            from isaacsim.core.experimental.objects import GroundPlane
            GroundPlane('/World/GroundPlane', sizes=[10.0])
        self.ground = ground
        light = UsdLux.DistantLight.Define(stage, '/World/Sun')
        light.CreateIntensityAttr(2500.0)
        UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(30, 20, 0))
        UsdLux.DomeLight.Define(stage, '/World/Sky').CreateIntensityAttr(600.0)

        stage_utils.add_reference_to_stage(usd_path, self.prim_path,
                                           variants=[('Physics', 'physx')])
        self._configure_hand(stage)
        return stage

    def _configure_hand(self, stage):
        self.joints, self.links = configure_hand_prims(
            stage, self.prim_path, self.cfg, self.p, '/World/PhysicsMaterials')
        art_root = next((p for p in Usd.PrimRange(stage.GetPrimAtPath(self.prim_path))
                         if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
        if art_root is None:
            raise RuntimeError('no articulation root in the imported hand')
        self.art_root_path = art_root.GetPath().pathString

        missing = [j for j in self.all_revolute() if j not in self.joints]
        missing += [self.pad_link(f) for f in model.FINGERS
                    if self.pad_link(f) not in self.links]
        if missing:
            raise RuntimeError(f'imported hand lacks {missing} - was the URDF '
                               'generated with finger_coupling:=independent?')

        ph = self.cfg['physics']
        pa = PhysxSchema.PhysxArticulationAPI.Apply(art_root)
        pa.CreateEnabledSelfCollisionsAttr(True)
        pa.CreateSolverPositionIterationCountAttr(int(ph['position_iterations']))
        pa.CreateSolverVelocityIterationCountAttr(int(ph['velocity_iterations']))
        pa.CreateSleepThresholdAttr(0.0)
        pa.CreateStabilizationThresholdAttr(0.0)

        self._author_drives(stage)

        # The hand is mounted with its forearm base at z = 0: keep the ground
        # from grabbing the forearm (its collider reaches just below z = 0).
        if getattr(self, 'ground', False):
            ground = [p.GetPath() for p in Usd.PrimRange(stage.GetPrimAtPath('/World/GroundPlane'))
                      if p.HasAPI(UsdPhysics.CollisionAPI)]
            for link in ('base_link', f'{self.p}forearm'):
                if link in self.links:
                    fp = UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(self.links[link]))
                    fp.CreateFilteredPairsRel().SetTargets(ground)

    def _author_drives(self, stage):
        """USD-side drive values (angular drives are per degree in USD)."""
        for joint, (k, d, target, fmax) in self.drive_params().items():
            prim = stage.GetPrimAtPath(self.joints[joint])
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr().Set(k / DEG)
            drive.CreateDampingAttr().Set(d / DEG)
            drive.CreateTargetPositionAttr().Set(target * DEG)
            drive.CreateMaxForceAttr().Set(fmax)

    def drive_params(self):
        """joint -> (stiffness N m/rad, damping N m s/rad, target rad, max force)."""
        out = {}
        for axis, s in self.servos.items():
            out[axis] = (s.stiffness, s.damping, s.command, s.max_effort)
        for finger in model.FINGERS:
            sp = self.cfg['springs']['thumb' if finger == 'thumb' else 'fingers']
            for i, joint in enumerate(model.phalanx_joints(self.p, finger)):
                k = float(sp['stiffness'][i])
                out[joint] = (k, float(sp['damping'][i]),
                              model.spring_target(k, float(sp['preload'][i])), 1.0e3)
        return out

    # ── names ────────────────────────────────────────────────────────────────

    @property
    def sim_time(self):
        """Simulated seconds; from the step count, so it never drifts."""
        return self.steps * self.dt

    def pad_link(self, finger):
        return f'{self.p}{finger}_fingertip'

    def all_revolute(self):
        return list(self.servos) + [j for f in model.FINGERS
                                    for j in model.phalanx_joints(self.p, f)]

    # ── simulation ───────────────────────────────────────────────────────────

    @staticmethod
    def configure_app(render):
        """Process-wide physics settings; call before playing.

        PhysX writing every body pose back to USD costs ~1.3 ms per step -
        five times the simulation itself - and even to Fabric ~0.17 ms. Nothing
        here reads poses back (all state comes through the tensor API), so
        both are off; when rendering, poses go to Fabric once per frame
        instead (sync_render).
        """
        s = carb.settings.get_settings()
        s.set('/physics/updateToUsd', False)
        s.set('/physics/updateVelocitiesToUsd', False)
        if render:
            SimulationManager.enable_fabric(True)
            # nothing per physics step but poses, and those only until start()
            # (the plugin must see them enabled when physics initialises, or
            # the renderer never follows); then sync_render writes them per frame
            for what in ('Velocities', 'JointStates', 'Points'):
                s.set(f'/physics/fabricUpdate{what}', False)
            s.set('/physics/fabricUpdateTransformations', True)
        HandSim._fabric_sync = render

    def sync_render(self):
        """Push the current physics poses to Fabric for the viewport (~0.2 ms;
        per-step pose updates are off, see configure_app)."""
        try:
            import omni.physxfabric
            s = carb.settings.get_settings()
            s.set('/physics/fabricUpdateTransformations', True)
            omni.physxfabric.get_physx_fabric_interface().update(self.sim_time, self.dt)
            s.set('/physics/fabricUpdateTransformations', False)
        except Exception as e:   # rendering is best effort
            if not getattr(self, '_warned_fabric', False):
                self._warned_fabric = True
                self.log(f'viewport sync unavailable: {e}')

    def start(self):
        """Create the tensor views. Call after the timeline started playing."""
        fabric = carb.settings.get_settings()
        if self._fabric_sync:      # see configure_app
            fabric.set('/physics/fabricUpdateTransformations', True)
        SimulationManager.initialize_physics()   # no-op if play already did it
        stage_id = stage_utils.get_stage_id(stage_utils.get_current_stage(backend='usd'))
        self.view = tensors.create_simulation_view('numpy', stage_id=stage_id,
                                                   backend='physx')
        self.view.set_subspace_roots('/')
        self.art = self.view.create_articulation_view(self.art_root_path)
        if self.art.count != 1:
            raise RuntimeError(f'expected one articulation at {self.art_root_path}, '
                               f'got {self.art.count}')
        meta = self.art.shared_metatype
        self.dof_names = list(meta.dof_names)
        self.link_names = list(meta.link_names)
        self.dof = {n: i for i, n in enumerate(self.dof_names)}
        missing = [j for j in self.all_revolute() if j not in self.dof]
        if missing:
            raise RuntimeError(f'articulation lacks DOFs {missing}')
        self.ndof = len(self.dof_names)
        self.idx = np.array([0], dtype=np.uint32)
        # what SimulationManager.step() calls, minus re-reading the scene's
        # dt from USD every step (~0.14 ms, a fifth of the step)
        self._simulate = omni.physics.core.get_physics_simulation_interface().simulate

        self._efforts = np.zeros((1, self.ndof), dtype=np.float32)
        self._apply_dof_properties()

        pad_paths = [self.links[self.pad_link(f)] for f in model.FINGERS]
        self.contacts = self.view.create_rigid_contact_view(pad_paths, [], 0)
        order = [p.rsplit('/', 1)[-1] for p in self.contacts.sensor_paths]
        self.pad_order = [o[len(self.p):-len('_fingertip')] for o in order]
        self.pad_link_idx = [self.link_names.index(self.pad_link(f))
                             for f in self.pad_order]
        self.ir_link_idx = self.link_names.index(f'{self.p}palm_ir')
        self._force_acc = np.zeros((len(self.pad_order), 3))
        self._force_n = 0

        from omni.physx import get_physx_scene_query_interface
        self.scene_query = get_physx_scene_query_interface()

        self.read_state()
        if self._fabric_sync:      # from here on: poses once per rendered frame
            self.sync_render()
            fabric.set('/physics/fabricUpdateTransformations', False)
        self.log(f'hand up: {self.ndof} DOFs, {len(self.tendons)} tendons on '
                 f'{len(self.motors)} motors, physics {1.0 / self.dt:.0f} Hz')

    def _apply_dof_properties(self):
        """Authoritative SI values through the tensor API (USD was a seed)."""
        k = np.array(self.art.get_dof_stiffnesses(), dtype=np.float32).reshape(1, -1)
        d = np.array(self.art.get_dof_dampings(), dtype=np.float32).reshape(1, -1)
        fmax = np.array(self.art.get_dof_max_forces(), dtype=np.float32).reshape(1, -1)
        arm = np.array(self.art.get_dof_armatures(), dtype=np.float32).reshape(1, -1)
        self._targets = np.zeros((1, self.ndof), dtype=np.float32)
        armature = float(self.cfg['physics']['armature'])
        for joint, (kk, dd, target, ff) in self.drive_params().items():
            i = self.dof[joint]
            k[0, i], d[0, i], fmax[0, i] = kk, dd, ff
            self._targets[0, i] = target
            if model.finger_of(joint, self.p):
                arm[0, i] = armature
        self.art.set_dof_stiffnesses(k, self.idx)
        self.art.set_dof_dampings(d, self.idx)
        self.art.set_dof_max_forces(fmax, self.idx)
        self.art.set_dof_armatures(arm, self.idx)
        self.art.set_dof_position_targets(self._targets, self.idx)

    def reset(self):
        """Hand open, wrist centred, motors at zero."""
        q = np.zeros((1, self.ndof), dtype=np.float32)
        for f in model.FINGERS:
            for j in model.phalanx_joints(self.p, f):
                q[0, self.dof[j]] = model.PHALANX_LOWER
        self.art.set_dof_positions(q, self.idx)
        self.art.set_dof_velocities(np.zeros_like(q), self.idx)
        for m in self.motors.values():
            m.reset(0.0)
        self._motor_sample = (None, {})      # no velocity across the jump
        self._efforts[:] = 0.0
        self.art.set_dof_actuation_forces(self._efforts, self.idx)
        for s in self.servos.values():
            s.reset(0.0)
            self._targets[0, self.dof[s.name]] = 0.0
        self.art.set_dof_position_targets(self._targets, self.idx)
        self.read_state()

    def read_state(self):
        q = np.array(self.art.get_dof_positions()).reshape(-1)
        qd = np.array(self.art.get_dof_velocities()).reshape(-1)
        self.q = {n: float(q[i]) for n, i in self.dof.items()}
        self.qd = {n: float(qd[i]) for n, i in self.dof.items()}

    def set_motor_target(self, axis, value):
        """Aligned units: closure 0..1 for flexion axes, rad for direct axes.
        Returns False for unknown axis names."""
        if axis in self.motors:
            self.motors[axis].set_target(value)
        elif axis in self.servos:
            self.servos[axis].set_target(value)
        elif axis == f'{self.p}ring_little_flexion_joint' and not self.couple:
            self.motors[f'{self.p}ring_flexion_joint'].set_target(value)
            self.motors[f'{self.p}little_flexion_joint'].set_target(value)
        else:
            return False
        return True

    def step(self):
        """One physics step: actuators -> PhysX -> sensors."""
        dt = self.dt
        for s in self.servos.values():
            s.step(dt)
            self._targets[0, self.dof[s.name]] = s.command
        for m in self.motors.values():
            m.step(dt, self.q, self.qd)
            for joint, tau in m.joint_torques().items():
                self._efforts[0, self.dof[joint]] = tau
        self.art.set_dof_position_targets(self._targets, self.idx)
        self.art.set_dof_actuation_forces(self._efforts, self.idx)

        self._simulate(dt, self.sim_time)
        self.steps += 1

        self.read_state()
        self._accumulate_contacts(dt)

    def _accumulate_contacts(self, dt):
        f = (np.array(self.contacts.get_net_normal_contact_forces(dt)).reshape(-1, 3)
             + np.array(self.contacts.get_net_friction_contact_forces(dt)).reshape(-1, 3))
        tf = np.array(self.art.get_link_transforms()).reshape(-1, 7)
        for i, li in enumerate(self.pad_link_idx):
            self._force_acc[i] += model.quat_rotate_inverse(tf[li, 3:7], f[i])
        self._force_n += 1

    # ── outputs ──────────────────────────────────────────────────────────────

    def fingertip_forces(self):
        """finger -> (fx, fy, fz) in N, in the <finger>_fingertip frame.

        The net contact force the world exerts on the pad (normal + friction),
        averaged over the physics steps since the last call - a perfect,
        noise-free single-taxel 3D force sensor. Same direction convention as
        the gz sensor (child_to_parent) and the real-sensor adapter: the
        vector points the way the object pushes on the pad.
        """
        n = max(self._force_n, 1)
        out = {f: tuple(float(c) for c in self._force_acc[i] / n)
               for i, f in enumerate(self.pad_order)}
        self._force_acc[:] = 0.0
        self._force_n = 0
        return out

    def palm_ir_range(self):
        """Distance along the palm_ir frame's +x axis, real-sensor semantics."""
        c = self.cfg['palm_ir']
        tf = np.array(self.art.get_link_transforms()).reshape(-1, 7)[self.ir_link_idx]
        d = model.quat_rotate(tf[3:7], (1.0, 0.0, 0.0))
        lo = float(c['min_range'])
        origin = tuple(float(tf[i] + d[i] * lo) for i in range(3))
        hit = self.scene_query.raycast_closest(origin, tuple(d),
                                               float(c['max_range']) - lo)
        if hit.get('hit'):
            return lo + float(hit['distance'])
        return float(c['no_echo'])

    def joint_states(self):
        """(names, positions, velocities, efforts) of every revolute joint.

        Efforts: servo drive torque for the direct axes, the tendon's torque
        on the joint (gearing x tension) for the phalanges.
        """
        names = self.all_revolute()
        effort = {}
        for s in self.servos.values():
            effort[s.name] = s.effort(self.q[s.name], self.qd[s.name])
        for m in self.motors.values():
            effort.update(m.joint_torques())
        return (names, [self.q[n] for n in names], [self.qd[n] for n in names],
                [effort.get(n, 0.0) for n in names])

    def motor_states(self):
        """(names, positions, velocities, efforts) of the motor axes.

        Flexion: shaft position in closure units (the encoder, not the
        finger), effort = spool torque (sum of tendon tensions, N m), and
        velocity over the time since the previous call - like a speed derived
        from the encoder. (The per-step velocity is useless here: a motor
        following a stepwise target, as driver_interface sends for a slow
        speed profile, catches up within a step and then reads 0.)
        Direct axes: the joint itself in rad, effort = drive torque.
        """
        names, pos, vel, eff = [], [], [], []
        for s in self.servos.values():
            names.append(s.name)
            pos.append(self.q[s.name])
            vel.append(self.qd[s.name])
            eff.append(s.effort(self.q[s.name], self.qd[s.name]))
        last_t, last_pos = getattr(self, '_motor_sample', (None, {}))
        now = self.sim_time
        for m in self.motors.values():
            names.append(m.name)
            pos.append(m.position)
            if last_t is not None and now > last_t and m.name in last_pos:
                vel.append((m.position - last_pos[m.name]) / (now - last_t))
            else:
                vel.append(m.velocity)
            eff.append(m.tension)
        self._motor_sample = (now, {m.name: m.position for m in self.motors.values()})
        return names, pos, vel, eff

    def finger_closure(self, finger):
        """Measured closure of a finger from its joints (0 open .. 1 closed)."""
        t = self.tendons[finger]
        return t.length(self.q) / t.travel
