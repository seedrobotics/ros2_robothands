"""Feasibility: add an index-finger spool joint and a PhysX fixed tendon to a copy of the hand asset.

    python make_spool_usd.py <src rh8d_right.usd> <dst.usd> [--axis rotZ] [--limit_stiffness 20]

Tendon length L = sum(g_i * q_i) - s over the index joints (g = 1, 0.65, 0.4) and the spool
angle s (gearing -1). A lower length limit of 0 with limit stiffness k makes it one-sided:
it pulls the finger closed (and loads the spool) only while the spool has reeled in more
than the finger has taken up, L < 0.
"""
import argparse

from pxr import Gf, Sdf, Usd, UsdPhysics

ap = argparse.ArgumentParser()
ap.add_argument('src')
ap.add_argument('dst')
ap.add_argument('--axis', default='rotZ', help='jointAxis token for the tendon axes')
ap.add_argument('--limit_stiffness', type=float, default=20.0)
ap.add_argument('--tendon_damping', type=float, default=0.0)
args = ap.parse_args()

stage = Usd.Stage.Open(args.src)
joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
bodies = {p.GetName(): p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
palm = bodies['r_palm']


def body1(j):
    t = UsdPhysics.Joint(j).GetBody1Rel().GetTargets()
    return t[0] if t else None


root_joint = next(j for j in joints.values() if body1(j) == palm.GetPath())
print('palm carried by', root_joint.GetName(), '| axis', root_joint.GetAttribute('physics:axis').Get())

# the spool: a small body on the palm, its own revolute joint (angle = tendon reeled in, rad)
spool_path = palm.GetPath().AppendChild('r_index_spool')
spool = stage.DefinePrim(spool_path, 'Xform')
UsdPhysics.RigidBodyAPI.Apply(spool)
mass = UsdPhysics.MassAPI.Apply(spool)
mass.CreateMassAttr(0.005)
mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
mass.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
jpath = root_joint.GetPath().GetParentPath().AppendChild('r_index_spool_joint')
sj = UsdPhysics.RevoluteJoint.Define(stage, jpath)
sj.CreateBody0Rel().SetTargets([palm.GetPath()])
sj.CreateBody1Rel().SetTargets([spool_path])
sj.CreateAxisAttr('Z')
for a in ('CreateLocalPos0Attr', 'CreateLocalPos1Attr'):
    getattr(sj, a)(Gf.Vec3f(0, 0, 0))
for a in ('CreateLocalRot0Attr', 'CreateLocalRot1Attr'):
    getattr(sj, a)(Gf.Quatf(1, 0, 0, 0))
sj.CreateLowerLimitAttr(-10.0)        # degrees (USD)
sj.CreateUpperLimitAttr(200.0)
drive = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), 'angular')
drive.CreateTypeAttr('force')
drive.CreateMaxForceAttr(1.0)

# the tendon "index": root on the palm's joint (gearing 0), spool -1, finger joints 1 / 0.65 / 0.4
name = 'index'


def axis(prim, gearing, root=False):
    prim.AddAppliedSchema(f'PhysxTendonAxis{"Root" if root else ""}API:{name}')
    prim.CreateAttribute(f'physxTendon:{name}:gearing', Sdf.ValueTypeNames.FloatArray).Set([gearing])
    prim.CreateAttribute(f'physxTendon:{name}:forceCoefficient', Sdf.ValueTypeNames.FloatArray).Set([gearing])
    prim.CreateAttribute(f'physxTendon:{name}:jointAxis', Sdf.ValueTypeNames.TokenArray).Set([args.axis])


axis(root_joint, 0.0, root=True)
r = root_joint
for attr, v in (('stiffness', 0.0), ('damping', args.tendon_damping), ('limitStiffness', args.limit_stiffness),
                ('lowerLimit', 0.0), ('upperLimit', 1.0e6), ('offset', 0.0), ('restLength', 0.0)):
    r.CreateAttribute(f'physxTendon:{name}:{attr}', Sdf.ValueTypeNames.Float).Set(v)
r.CreateAttribute(f'physxTendon:{name}:tendonEnabled', Sdf.ValueTypeNames.Bool).Set(True)
axis(sj.GetPrim(), -1.0)
for seg, g in (('proximal', 1.0), ('medial', 0.65), ('distal', 0.4)):
    axis(joints[f'r_index_{seg}_joint'], g)

stage.Export(args.dst)
print('wrote', args.dst)
