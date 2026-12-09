"""Build the extension's robot assets from the ROS description.

Run from a shell with ROS 2 and the ros2_robothands workspace sourced, under
Isaac Sim's Python (it converts URDF to USD):

    ~/isaacsim/python.sh isaaclab/seed_rh8d_isaaclab/scripts/build_assets.py

Writes src/seed_rh8d_isaaclab/assets/data/:

    rh8d_right.usd, rh8d_left.usd   the hand on its own (fixed base)
    franka_rh8d_right.usd           a Franka Panda arm with the right hand on
                                    its flange (panda_link8), one articulation
    rh8d_params.json                the hand's model parameters (the ROS Isaac
                                    sim's rh8d_model.DEFAULTS + hand_model)

Your own arm instead (one articulation, the hand on your flange):

    ~/isaacsim/python.sh .../build_assets.py --arm-urdf my_arm.urdf[.xacro] \
        --arm-flange tool0 --arm-name my_arm [--side right] \
        [--mount-xyz "0 0 0"] [--mount-rpy "0 0 0"] [--out DIR]

writes DIR/my_arm_rh8d_<side>.usd (package:// meshes resolved through the
sourced ROS workspace, or --package name=path). Spawn it with
seed_rh8d_isaaclab.assets.rh8d_spawn_cfg(path) and merge rh8d_actuators()
into your arm's actuators - see the integration guide.

Each USD is flattened and self-contained (meshes included), with the robot as
its default prim, no world anchor (the asset configs set fix_root_link) and the
hand's physics settings baked in
(rh8d_isaac_hand.configure_hand_prims: collider shapes, materials, pad contact
reporting, the palm/forearm filter). Rerun after changing the description or
the model parameters; the assets are generated, not edited by hand.
"""
import argparse
import json
import os
import re
import sys
import tempfile

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                                  'src', 'seed_rh8d_isaaclab', 'assets', 'data'))
parser.add_argument('--franka-mount-xyz', default='0 0 0', help='hand mount offset on panda_link8, m')
parser.add_argument('--franka-mount-rpy', default='0 0 -0.7853981634',
                    help='hand mount rotation on panda_link8, rad (default: as the Franka gripper)')
parser.add_argument('--arm-urdf', default='', help='your arm: URDF or xacro (builds only that asset)')
parser.add_argument('--arm-flange', default='', help='the arm link the hand mounts on')
parser.add_argument('--arm-name', default='arm', help='asset name prefix: <name>_rh8d_<side>.usd')
parser.add_argument('--arm-xacro-arg', action='append', default=[], metavar='NAME:=VALUE',
                    help='xacro argument for --arm-urdf (repeatable)')
parser.add_argument('--side', default='right', choices=('right', 'left'))
parser.add_argument('--mount-xyz', default='0 0 0', help='hand mount offset on the flange, m')
parser.add_argument('--mount-rpy', default='0 0 0', help='hand mount rotation on the flange, rad')
parser.add_argument('--package', action='append', default=[], metavar='NAME=PATH',
                    help='package:// root for the arm meshes (default: the sourced ROS workspace)')
args = parser.parse_args()
if args.arm_urdf and not args.arm_flange:
    parser.error('--arm-urdf needs --arm-flange')
out = os.path.abspath(args.out)
os.makedirs(out, exist_ok=True)

# ── ROS side: description, model parameters ────────────────────────────────
import xacro  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402

DESC = get_package_share_directory('seed_rh8d_description')
ISAAC = os.path.join(get_package_share_directory('seed_rh8d_isaac'), 'isaac')
sys.path.insert(0, ISAAC)
FRANKA = None
for base in (os.path.expanduser('~/isaacsim'), os.environ.get('ISAAC_PATH', '')):
    cand = os.path.join(base, 'exts', 'isaacsim.asset.importer.urdf', 'data', 'urdf', 'robots',
                        'franka_description')
    if os.path.isdir(cand):
        FRANKA = cand
        break

from seed_rh8d_description import hand_model as hm  # noqa: E402
import rh8d_model  # noqa: E402

PARAMS = rh8d_model.DEFAULTS


def hand_urdf(side):
    doc = xacro.process_file(os.path.join(DESC, 'urdf', 'rh8d.urdf.xacro'),
                             mappings={'side': side, 'finger_coupling': 'independent',
                                       'couple_ring_little': 'true', 'use_ros2_control': 'false'})
    return doc.toprettyxml(indent='  ')


def arm_hand_urdf(name, arm_urdf, flange, side, xyz, rpy, xacro_args=()):
    """An arm's URDF (or xacro) with the hand macro on its flange link: one robot."""
    p = hm.joint_prefix(side)
    base_dir = os.path.dirname(os.path.abspath(arm_urdf))
    if arm_urdf.endswith('.xacro'):
        mappings = dict(a.split(':=', 1) for a in xacro_args)
        arm_text = xacro.process_file(arm_urdf, mappings=mappings).toprettyxml(indent='  ')
    else:
        with open(arm_urdf) as f:
            arm_text = f.read()
    # mesh paths relative to the arm's URDF must survive the move into the combined file
    arm_text = re.sub(r'filename="(?!package://|file://|/)([^"]+)"',
                      lambda m: f'filename="{os.path.normpath(os.path.join(base_dir, m.group(1)))}"', arm_text)
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(arm_text)
    arm_urdf = f.name
    text = f'''<?xml version="1.0"?>
<robot name="{name}" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="{os.path.abspath(arm_urdf)}"/>
  <xacro:include filename="{DESC}/urdf/rh8d_macro.xacro"/>
  <xacro:rh8d prefix="{p}" side="{side}" parent="{flange}"
              finger_coupling="independent" couple_ring_little="true">
    <origin xyz="{xyz}" rpy="{rpy}"/>
  </xacro:rh8d>
</robot>
'''
    with tempfile.NamedTemporaryFile('w', suffix='.urdf.xacro', delete=False) as f:
        f.write(text)
    try:
        out = xacro.process_file(f.name).toprettyxml(indent='  ')
    finally:
        os.unlink(f.name)
    if flange not in re.findall(r'<link name="([^"]+)"', out):
        raise SystemExit(f'{arm_urdf} has no link {flange!r} to mount the hand on')
    return out


def franka_hand_urdf(side):
    """Franka's panda_arm.urdf with the hand macro on its flange."""
    if FRANKA is None:
        raise SystemExit("Isaac Sim's franka_description (URDF importer sample data) not found")
    return arm_hand_urdf(f'franka_rh8d_{side}', f'{FRANKA}/robots/panda_arm.urdf', 'panda_link8', side,
                         args.franka_mount_xyz, args.franka_mount_rpy)


def mesh_packages(text, known):
    """package:// roots the URDF needs: --package overrides, else the ROS workspace."""
    out = dict(a.split('=', 1) for a in args.package)
    for pkg in sorted(set(re.findall(r'package://([^/"\s<>]+)/', text))):
        if pkg not in out and pkg not in known:
            try:
                out[pkg] = get_package_share_directory(pkg)
            except Exception:  # noqa: BLE001 - PackageNotFoundError and friends
                raise SystemExit(f'cannot resolve package://{pkg}/ - source its workspace or pass '
                                 f'--package {pkg}=<path>') from None
    return out


def write_params():
    params = {
        'model': PARAMS,
        'hand': {
            'fingers': list(hm.FINGERS), 'segments': list(hm.SEGMENTS),
            'passthrough': {k: list(v) for k, v in hm.PASSTHROUGH.items()},
            'phalanx_upper': {k: list(v) for k, v in hm.PHALANX_UPPER.items()},
            'phalanx_lower': hm.PHALANX_LOWER, 'limit_margin': hm.LIMIT_MARGIN,
            'flexion_motors': {k: list(v) for k, v in hm.FLEXION_MOTORS.items()},
            'motor_axes': list(hm.MOTOR_AXES),
        },
    }
    path = os.path.join(out, 'rh8d_params.json')
    with open(path, 'w') as f:
        json.dump(params, f, indent=2, sort_keys=True)
    print('wrote', path, flush=True)


if args.arm_urdf:
    name = f'{args.arm_name}_rh8d_{args.side}'
    urdfs = {name: (arm_hand_urdf(name, args.arm_urdf, args.arm_flange, args.side, args.mount_xyz,
                                  args.mount_rpy, args.arm_xacro_arg), hm.joint_prefix(args.side))}
else:
    urdfs = {'rh8d_right': (hand_urdf('right'), 'r_'), 'rh8d_left': (hand_urdf('left'), 'l_'),
             'franka_rh8d_right': (franka_hand_urdf('right'), 'r_')}
write_params()

# ── Isaac side: URDF -> USD, the hand's settings, flatten ──────────────────
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True})
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

import rh8d_isaac_hand  # noqa: E402

work = tempfile.mkdtemp(prefix='rh8d_assets_')
for name, (text, prefix) in urdfs.items():
    packages = {'seed_rh8d_description': DESC}
    if FRANKA:
        packages['franka_description'] = FRANKA
    packages.update(mesh_packages(text, packages))
    urdf = os.path.join(work, name + '.urdf')
    with open(urdf, 'w') as f:
        f.write(text)
    usd = rh8d_isaac_hand.import_urdf(urdf, os.path.join(work, 'cache'), packages,
                                      log=lambda *a: print(*a, flush=True))
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = f'/{name}'
    prim = stage.DefinePrim(root, 'Xform')
    prim.GetReferences().AddReference(usd)
    prim.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
    stage.SetDefaultPrim(prim)
    joints, links = rh8d_isaac_hand.configure_hand_prims(
        stage, root, PARAMS, prefix, f'{root}/PhysicsMaterials')
    # The importer anchors the base with a fixed joint to the robot's own root
    # prim. Isaac Lab clones the robot into every environment, where that
    # joint's frame no longer matches (PhysX: "disjointed body transforms") and
    # the clones explode; the spawner's fix_root_link anchors each clone instead.
    for path in joints.values():
        p = stage.GetPrimAtPath(path)
        targets = UsdPhysics.Joint(p).GetBody0Rel().GetTargets()
        if p.IsA(UsdPhysics.FixedJoint) and not all(
                stage.GetPrimAtPath(t).HasAPI(UsdPhysics.RigidBodyAPI) for t in targets):
            p.SetActive(False)
            print(f'  removed the world anchor {p.GetName()} (fix_root_link replaces it)', flush=True)
    if not name.startswith('rh8d_'):
        # A real arm's controller compensates the arm's own weight (Isaac Lab's
        # Franka configs disable its gravity for the same reason); the hand keeps
        # gravity - its fingers' return springs are tuned against it.
        from pxr import PhysxSchema
        arm = [path for link, path in links.items() if not link.startswith(prefix)]
        for path in arm:
            PhysxSchema.PhysxRigidBodyAPI.Apply(stage.GetPrimAtPath(path)).CreateDisableGravityAttr(True)
        print(f'  gravity off on {len(arm)} arm links (compensated by the arm controller)', flush=True)
    target = os.path.join(out, name + '.usd')
    stage.Flatten().Export(target)
    print(f'wrote {target}: {len(links)} bodies, {len(joints)} joints', flush=True)

app.close()
