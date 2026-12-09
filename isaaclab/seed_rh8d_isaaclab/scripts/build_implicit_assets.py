"""Add the implicit tendon model to the generated hand assets (plain USD, no Isaac Sim needed).

    cd <IsaacLab> && uv run --extra ovphysx python <this> [assets ...]
        default: rh8d_right, rh8d_left, franka_rh8d_right (in the package's assets/data)

Writes <asset>_implicit.usd next to each. Per flexion motor a "spool": a small body on the
finger's parent link (the palm, or the thumb base for the thumb) with a revolute joint whose
angle is the tendon reeled in (rad of tendon). Per finger a PhysX fixed tendon over the spool
(gearing -1) and the finger's three joints (the model's gearing), rooted at the joint that
carries the parent link (gearing 0). Its lower length limit 0 makes it one-sided: it pulls
only while the spool has reeled in more than the finger has taken up. Ring and little share
one spool, as on the real hand. The spool joint's drive (actuators.spool) carries the tendon's
compliance, damping and the motor's stall; the tendon itself has no damping (PhysX would damp
the slack tendon too - experiments/implicit_tendon).
"""
import argparse
import json
import math
import os

from pxr import Gf, Sdf, Usd, UsdPhysics

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'seed_rh8d_isaaclab', 'assets', 'data')
SEGMENTS = ('proximal', 'medial', 'distal')
MOTORS = {'thumb': ('thumb',), 'index': ('index',), 'middle': ('middle',), 'ring_little': ('ring', 'little')}
SPOOL_MASS, SPOOL_INERTIA = 0.005, 1.0e-6
# The tendon's length-limit stiffness (PhysX's own scaling). Stiffer limits act as a practically
# rigid constraint whose impulses throw the wrist servos around (up to 1.6 rad at limit stiffness
# 20); at 2, with the articulation solved at 12/2 iterations (assets.rh8d IMPLICIT_SOLVER_ITERATIONS),
# the wrist holds within ~0.02 rad, the tendon is ~37 N m/rad in series with the spool drive and
# the motor still reaches its stall tension (experiments/implicit_tendon/README.md).
LIMIT_STIFFNESS = 2.0

ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
ap.add_argument('assets', nargs='*', default=['rh8d_right', 'rh8d_left', 'franka_rh8d_right'])
ap.add_argument('--data', default=DATA)
ap.add_argument('--out-dir', default='', help='write here instead of --data')
ap.add_argument('--suffix', default='_implicit')
ap.add_argument('--mount', choices=('parent', 'forearm'), default='parent',
                help="spool body on the finger's parent link (palm / thumb base) or on the forearm")
ap.add_argument('--axis', choices=('Z', 'X', 'Y', 'perp'), default='Z',
                help='spool joint axis in the mount link frame; perp: the one most perpendicular to the '
                     "axis of the joint carrying the mount link")
ap.add_argument('--no-tendon', action='store_true', help='diagnostic: tendons authored but disabled')
ap.add_argument('--root-force-coefficient', type=float, default=None,
                help='diagnostic: forceCoefficient on the tendon root (default: its gearing, 0)')
ap.add_argument('--between-force-coefficient', type=float, default=None,
                help='diagnostic: forceCoefficient on the zero-gearing joints between mount and finger')
ap.add_argument('--limit-stiffness', type=float, default=None)
args = ap.parse_args()

with open(os.path.join(args.data, 'rh8d_params.json')) as f:
    PARAMS = json.load(f)
HAND, MODEL = PARAMS['hand'], PARAMS['model']
GEAR = MODEL['tendon']['gearing']


def travel(finger):
    return sum(g * (HAND['phalanx_upper'][finger][i] - HAND['limit_margin'] - HAND['phalanx_lower'])
               for i, g in enumerate(GEAR))


def build(name):
    src = os.path.join(args.data, name + '.usd')
    stage = Usd.Stage.Open(src)
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    prefix = 'l_' if any(n.startswith('l_index') for n in joints) else 'r_'

    def body(joint, which):
        rel = UsdPhysics.Joint(joint).GetBody0Rel() if which == 0 else UsdPhysics.Joint(joint).GetBody1Rel()
        t = rel.GetTargets()
        return t[0] if t else None

    def axis_token(joint):
        a = joint.GetAttribute('physics:axis')
        return 'rot' + (a.Get() if a and a.Get() else 'X')

    def add_axis(prim, tendon, gearing, root=False, force=None):
        prim.AddAppliedSchema(f'PhysxTendonAxis{"Root" if root else ""}API:{tendon}')
        prim.CreateAttribute(f'physxTendon:{tendon}:gearing', Sdf.ValueTypeNames.FloatArray).Set([gearing])
        prim.CreateAttribute(f'physxTendon:{tendon}:forceCoefficient', Sdf.ValueTypeNames.FloatArray).Set(
            [gearing if force is None else force])
        prim.CreateAttribute(f'physxTendon:{tendon}:jointAxis', Sdf.ValueTypeNames.TokenArray).Set(
            [axis_token(prim)])

    def carrier(link):
        return next(j for j in joints.values() if body(j, 1) == link)

    def spool_axis(root, mount):
        if args.axis != 'perp':
            return args.axis
        # the carrying joint's axis in the mount link's frame (its joint frame is localRot1 in body1)
        a = root.GetAttribute('physics:axis').Get() or 'X'
        e = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}[a]
        r = UsdPhysics.Joint(root).GetLocalRot1Attr().Get() or Gf.Quatf(1, 0, 0, 0)
        v = Gf.Rotation(Gf.Quatd(r)).TransformDir(e)
        return min('XYZ', key=lambda c: abs(v['XYZ'.index(c)]))

    summary = []
    for motor, fingers in MOTORS.items():
        prox = joints[f'{prefix}{fingers[0]}_proximal_joint']
        if args.mount == 'parent':
            parent = body(prox, 0)                               # palm, or the thumb base
        else:
            parent = body(joints[f'{prefix}wrist_rotation_joint'], 1)    # the forearm
        root = carrier(parent)
        axis = spool_axis(root, parent)
        # the spool: a small body on the parent link, its own revolute joint
        spool_path = parent.AppendChild(f'{prefix}{motor}_spool')
        spool = stage.DefinePrim(spool_path, 'Xform')
        UsdPhysics.RigidBodyAPI.Apply(spool)
        m = UsdPhysics.MassAPI.Apply(spool)
        m.CreateMassAttr(SPOOL_MASS)
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(SPOOL_INERTIA, SPOOL_INERTIA, SPOOL_INERTIA))
        m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
        jp = root.GetPath().GetParentPath().AppendChild(f'{prefix}{motor}_spool_joint')
        sj = UsdPhysics.RevoluteJoint.Define(stage, jp)
        sj.CreateBody0Rel().SetTargets([parent])
        sj.CreateBody1Rel().SetTargets([spool_path])
        sj.CreateAxisAttr(axis)
        sj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
        sj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        sj.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        span = max(travel(f) for f in fingers)
        sj.CreateLowerLimitAttr(-10.0)                           # degrees (USD)
        sj.CreateUpperLimitAttr(math.degrees(span) + 20.0)
        d = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), 'angular')
        d.CreateTypeAttr('force')
        d.CreateMaxForceAttr(float(MODEL['flexion_motor']['stall_tension']))
        # one tendon per finger
        for f in fingers:
            add_axis(root, f, 0.0, root=True, force=args.root_force_coefficient)
            for attr, v in (('stiffness', 0.0), ('damping', 0.0), ('limitStiffness', args.limit_stiffness or LIMIT_STIFFNESS),
                            ('lowerLimit', 0.0), ('upperLimit', 1.0e6), ('offset', 0.0), ('restLength', 0.0)):
                root.CreateAttribute(f'physxTendon:{f}:{attr}', Sdf.ValueTypeNames.Float).Set(v)
            root.CreateAttribute(f'physxTendon:{f}:tendonEnabled', Sdf.ValueTypeNames.Bool).Set(not args.no_tendon)
            add_axis(sj.GetPrim(), f, -1.0)
            # joints between the mount and the finger (wrist, thumb adduction) join the tendon tree
            # with gearing 0: PhysX builds a tendon along the link tree
            link, between = body(joints[f'{prefix}{f}_proximal_joint'], 0), []
            while link != parent:
                j = carrier(link)
                between.append(j)
                link = body(j, 0)
            for j in between:
                add_axis(j, f, 0.0, force=args.between_force_coefficient)
            for seg, g in zip(SEGMENTS, GEAR):
                add_axis(joints[f'{prefix}{f}_{seg}_joint'], f, g)
        summary.append(f'{motor}: spool on {parent.name} axis {axis}, root {root.GetName()}, via '
                       f'{[j.GetName() for j in between] or "-"}, travel ' + '/'.join(f'{travel(f):.3f}' for f in fingers))
    dst = os.path.join(args.out_dir or args.data, name + args.suffix + '.usd')
    stage.Export(dst)
    print(f'wrote {dst}\n  ' + '\n  '.join(summary), flush=True)


for a in args.assets:
    build(a)
